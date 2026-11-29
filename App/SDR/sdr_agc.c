#include "sdr_agc.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "app_event.h"
#include "board_config.h"
#include "bsp_irq.h"
#include "bsp_log.h"
#include "drv_codec.h"
#include "sdr_am.h"
#include "sdr_common.h"
#include "sdr_config.h"
#include "sdr_spectrum.h"

#define LOG_TAG "app.sdr.agc"

#define SDR_AGC_SAMPLE_RATE_DIVISOR 2u

#define SDR_AGC_SAMPLE_RATE_HZ \
    (BOARD_AUDIO_SAMPLE_RATE_HZ / SDR_AGC_SAMPLE_RATE_DIVISOR)
#define SDR_AGC_BLOCK_SIZE \
    (DRV_CODEC_BLOCK_FRAMES / SDR_AGC_SAMPLE_RATE_DIVISOR)
#define SDR_AGC_BLOCK_RATE \
    ((float)SDR_AGC_SAMPLE_RATE_HZ / (float)SDR_AGC_BLOCK_SIZE)
#define SDR_AGC_MAX_DELAY_BLOCKS    16u
#define SDR_AGC_FADE_BLOCKS         8u

#define SDR_AGC_TARGET_DB           (-6.0f)
#define SDR_AGC_SLOPE               (0.1f)
#define SDR_AGC_GAIN_MIN_DB         (-20.0f)
#define SDR_AGC_GAIN_MAX_DB         (110.0f)
#define SDR_AGC_NOISE_RISE_S        (10.0f)
#define SDR_AGC_NOISE_FALL_S        (1.0f)
#define SDR_AGC_GAIN_FLOOR          (1e-5f)
#define SDR_AGC_OFF_GAIN_DB         (70.0f)
#define SDR_AGC_MIN_NOISE_DB        (-240.0f)

#define SDR_AGC_AUTO_FAST_ATTACK_MS     (1.5f)
#define SDR_AGC_AUTO_FAST_HOLD_MS       (15.0f)
#define SDR_AGC_AUTO_FAST_DECAY_DB_S    (300.0f)
#define SDR_AGC_AUTO_JUMP_DB            (4.0f)
#define SDR_AGC_AUTO_SLOW_DELAY_CW_MS   (20.0f)
#define SDR_AGC_AUTO_SLOW_DELAY_SSB_MS  (70.0f)
#define SDR_AGC_AUTO_SLOW_DELAY_AM_MS   (70.0f)

/* Per-block AGC state log for on-device measurements; off in normal builds. */
#define SDR_AGC_DEBUG_LOG 0


enum sdr_agc_mode_t {
    SDR_AGC_CW,
    SDR_AGC_SSB,
    SDR_AGC_AM,
    SDR_AGC_GROUP_COUNT
};

enum sdr_agc_speed_t {
    SDR_AGC_SPEED_FAST,
    SDR_AGC_SPEED_SLOW,
    SDR_AGC_SPEED_COUNT
};

typedef struct {
    float    attack_alpha;
    float    decay_step_db;
    uint32_t hold_blocks;
    uint32_t delay_blocks;
} SdrAgcTiming;

typedef struct {
    float    gain_db;
    uint32_t hang;
} SdrAgcLoop;

typedef struct {
    SdrAgcLoop fast;
    SdrAgcLoop slow;
    float      latch_min_db;
    uint32_t   delay_count;
    uint32_t   delay_blocks;
} SdrAgcAuto;

/* One entry per modulation group and AGC speed. AM ignores the speed setting. */
static SdrAgcTiming s_timing[SDR_AGC_GROUP_COUNT][SDR_AGC_SPEED_COUNT];
static SdrAgcTiming s_auto_fast_timing;
static uint32_t     s_auto_delay_blocks[SDR_AGC_GROUP_COUNT];

static float    s_off_gain_lin;
static float    s_noise_db;
static float    s_alpha_noise_up;
static float    s_alpha_noise_down;
static float    s_current_gain_lin;

/* Single loop for FAST/SLOW; dual loop for AUTO. */
static SdrAgcLoop s_single;
static SdrAgcAuto s_auto;

static uint32_t s_delay_pos;
static float    s_delay[SDR_AGC_MAX_DELAY_BLOCKS][SDR_AGC_BLOCK_SIZE]
    __attribute__((aligned(32)));
static float    s_input[SDR_AGC_BLOCK_SIZE] __attribute__((aligned(32)));

/* Modulation group of the active timing (SDR_AGC_CW/SSB/AM). */
static uint32_t s_group;

/* Configuration published to the audio ISR. Writes are protected by masking
 * interrupts with Bsp_Irq_SaveLow(); the processing side runs in the audio
 * callback (I2S DMA, priority 1) and only reads these fields. Bsp_Irq_SaveLow()
 * is enough: the FPGA PE10 tick runs at priority 0 and never touches AGC
 * state, so it must not be held off while a configuration is published. */
static bool                  s_agc_enabled;
static float                 s_noise_delta_db;
static const SdrAgcTiming   *s_timing_cur;
static const SdrAgcTiming   *s_auto_timing;
static uint32_t              s_delay_cur;
static uint32_t              s_delay_target;
static uint32_t              s_fade_remaining;
static bool                  s_fade_bypass;

/* Last published configuration: rx_mode arrives through SdrRxCfg and agc_mode
 * through Sdr_AGC_SetMode, so the timing is reapplied when either changes. */
static SdrModulation s_cfg_modulation = SDR_MOD_LSB;
static SdrAgcMode    s_cfg_mode       = SDR_AGC_OFF;

static float agc_alpha_from_blocks(float blocks)
{
    if (blocks <= 0.0f) {
        return 1.0f;
    }
    return 1.0f - expf(-1.0f / blocks);
}

static uint32_t agc_ms_to_blocks(float ms)
{
    return (uint32_t)(ms * SDR_AGC_BLOCK_RATE / 1000.0f + 0.5f);
}

static void agc_timing_init(SdrAgcTiming *t, float attack_ms, float hold_ms,
                            float decay_db_s)
{
    float attack_blocks = attack_ms * SDR_AGC_BLOCK_RATE / 1000.0f;
    uint32_t delay = (uint32_t)ceilf(attack_blocks);

    t->attack_alpha = agc_alpha_from_blocks(attack_blocks);
    t->hold_blocks  = agc_ms_to_blocks(hold_ms);
    t->decay_step_db = decay_db_s / SDR_AGC_BLOCK_RATE;

    if (delay < 1u) {
        delay = 1u;
    } else if (delay > SDR_AGC_MAX_DELAY_BLOCKS) {
        delay = SDR_AGC_MAX_DELAY_BLOCKS;
    }
    t->delay_blocks = delay;
}

/* Gain that brings a block at lvl_db to the target level, limited by the
 * slope so strong signals are not flattened completely. */
static float agc_target_gain_db(float lvl_db, float threshold_db)
{
    float gain_db;

    if (lvl_db <= threshold_db) {
        gain_db = SDR_AGC_TARGET_DB - threshold_db;
    } else {
        gain_db = SDR_AGC_TARGET_DB - lvl_db +
                  SDR_AGC_SLOPE * (lvl_db - threshold_db);
    }

    if (gain_db < SDR_AGC_GAIN_MIN_DB) {
        gain_db = SDR_AGC_GAIN_MIN_DB;
    } else if (gain_db > SDR_AGC_GAIN_MAX_DB) {
        gain_db = SDR_AGC_GAIN_MAX_DB;
    }
    return gain_db;
}

static void agc_loop_update(SdrAgcLoop *loop, float target_db,
                            const SdrAgcTiming *t)
{
    if (target_db < loop->gain_db) {
        loop->gain_db += (target_db - loop->gain_db) * t->attack_alpha;
        loop->hang = t->hold_blocks;
    } else {
        if (loop->hang > 0u) {
            loop->hang--;
        } else {
            loop->gain_db += t->decay_step_db;
            if (loop->gain_db > target_db) {
                loop->gain_db = target_db;
            }
        }
    }
}

/* AUTO: the fast loop always tracks the signal. The slow loop stays idle
 * (attack blocked) until the gain needs to fall by more than the jump
 * threshold for longer than the group's slow delay; then it takes over the
 * fast loop's deepest gain over that window and handles the sustained signal.
 * While idle it still runs its release so it never sticks. */
static void agc_auto_update(float target_fast_db, float target_slow_db)
{
    const SdrAgcTiming *fast_t = &s_auto_fast_timing;
    const SdrAgcTiming *slow_t = s_timing_cur;
    bool active;

    agc_loop_update(&s_auto.fast, target_fast_db, fast_t);

    if (target_slow_db < s_auto.slow.gain_db - SDR_AGC_AUTO_JUMP_DB) {
        if (s_auto.delay_count == 0u) {
            s_auto.latch_min_db = s_auto.fast.gain_db;
        }
        if (s_auto.fast.gain_db < s_auto.latch_min_db) {
            s_auto.latch_min_db = s_auto.fast.gain_db;
        }
        if (s_auto.delay_count < s_auto.delay_blocks) {
            s_auto.delay_count++;
            if (s_auto.delay_count == s_auto.delay_blocks) {
                s_auto.slow.gain_db = fminf(s_auto.slow.gain_db,
                                            s_auto.latch_min_db);
                s_auto.slow.hang    = slow_t->hold_blocks;
            }
        }
    } else if (s_auto.delay_count > 0u) {
        s_auto.delay_count = (s_auto.delay_count > 2u) ?
                             s_auto.delay_count - 2u : 0u;
        if (s_auto.delay_count == 0u) {
            s_auto.latch_min_db = s_auto.fast.gain_db;
        }
    }

    active = s_auto.delay_count >= s_auto.delay_blocks;

    if (active && (target_slow_db < s_auto.slow.gain_db)) {
        s_auto.slow.gain_db += (target_slow_db - s_auto.slow.gain_db) *
                               slow_t->attack_alpha;
        s_auto.slow.hang = slow_t->hold_blocks;
    } else {
        if (s_auto.slow.hang > 0u) {
            s_auto.slow.hang--;
        } else {
            s_auto.slow.gain_db += slow_t->decay_step_db;
            if (s_auto.slow.gain_db > target_slow_db) {
                s_auto.slow.gain_db = target_slow_db;
            }
        }
        if (target_slow_db <= s_auto.slow.gain_db) {
            s_auto.slow.hang = slow_t->hold_blocks;
        }
    }
}

static void agc_configure(SdrModulation modulation, SdrAgcMode mode)
{
    uint32_t group;
    uint32_t speed;
    bool     supported = true;
    bool     enabled;
    const SdrAgcTiming *timing;
    const SdrAgcTiming *auto_timing;
    uint32_t lookahead;
    uint32_t basepri;

    switch (modulation) {
    case SDR_MOD_CW:
    case SDR_MOD_CWR:
        group = SDR_AGC_CW;
        break;
    case SDR_MOD_LSB:
    case SDR_MOD_LSB_D:
    case SDR_MOD_USB:
    case SDR_MOD_USB_D:
        group = SDR_AGC_SSB;
        break;
    case SDR_MOD_AM:
    case SDR_MOD_SAM:
        group = SDR_AGC_AM;
        break;
    default:
        group = 0u;
        supported = false;
        break;
    }

    speed = (mode == SDR_AGC_FAST) ? SDR_AGC_SPEED_FAST : SDR_AGC_SPEED_SLOW;
    enabled = supported && (mode != SDR_AGC_OFF);

    if (enabled) {
        /* AUTO's slow loop reuses the group's SLOW preset; its fast loop is
         * the same for every modulation. */
        auto_timing = (mode == SDR_AGC_AUTO) ? &s_auto_fast_timing : NULL;
        timing = &s_timing[group][(mode == SDR_AGC_AUTO) ?
                                  SDR_AGC_SPEED_SLOW : speed];
        lookahead = (auto_timing != 0) ? auto_timing->delay_blocks :
                                         timing->delay_blocks;
    } else {
        timing = NULL;
        auto_timing = NULL;
        lookahead = 0u;
    }

    basepri = Bsp_Irq_SaveLow();

    if (enabled == s_agc_enabled &&
        (!enabled || (timing == s_timing_cur && auto_timing == s_auto_timing))) {
        Bsp_Irq_RestoreLow(basepri);
        return;
    }

    bool was_enabled = s_agc_enabled;
    s_agc_enabled = enabled;
    s_group       = group;

    if (enabled) {
        s_timing_cur = timing;

        /* Leaving AUTO: continue a single loop from the applied gain. */
        if (s_auto_timing != NULL && auto_timing == NULL) {
            s_single.gain_db = Sdr_Lin2Db(s_current_gain_lin);
        }

        /* Keep the state, but make the new hold setting effective. */
        if (s_single.hang > timing->hold_blocks) {
            s_single.hang = timing->hold_blocks;
        }
        if (s_auto.slow.hang > timing->hold_blocks) {
            s_auto.slow.hang = timing->hold_blocks;
        }

        if (auto_timing != 0) {
            s_auto.delay_blocks = s_auto_delay_blocks[group];

            if (!was_enabled || s_auto_timing == 0) {
                s_auto.fast.gain_db  = Sdr_Lin2Db(s_current_gain_lin);
                s_auto.slow.gain_db  = SDR_AGC_GAIN_MAX_DB;
                s_auto.fast.hang     = 0u;
                s_auto.slow.hang     = 0u;
                s_auto.delay_count   = 0u;
                s_auto.latch_min_db  = s_auto.fast.gain_db;
            } else if (s_auto.delay_count > s_auto.delay_blocks) {
                s_auto.delay_count = s_auto.delay_blocks;
            }
        }

        s_auto_timing = auto_timing;

        if (!was_enabled) {
            /* Crossfade from bypassed audio into the delayed AGC output. */
            s_delay_cur      = 0u;
            s_delay_target   = lookahead;
            s_fade_remaining = SDR_AGC_FADE_BLOCKS;
            s_fade_bypass    = true;
        } else if (s_delay_cur != lookahead) {
            s_delay_target   = lookahead;
            s_fade_remaining = SDR_AGC_FADE_BLOCKS;
            s_fade_bypass    = false;
        } else {
            s_delay_target   = lookahead;
            s_fade_remaining = 0u;
            s_fade_bypass    = false;
        }
    } else {
        s_timing_cur     = NULL;
        s_auto_timing    = NULL;
        s_delay_cur      = 0u;
        s_delay_target   = 0u;
        s_fade_remaining = 0u;
        s_fade_bypass    = false;
    }

    Bsp_Irq_RestoreLow(basepri);
}

static void on_rx_cfg(const SdrRxCfg *cfg, void *user)
{
    (void)user;
    if (cfg->rx_mode == s_cfg_modulation) {
        return;
    }
    s_cfg_modulation = cfg->rx_mode;
    agc_configure(s_cfg_modulation, s_cfg_mode);
}

void Sdr_AGC_Init(void)
{
    agc_timing_init(&s_timing[SDR_AGC_CW][SDR_AGC_SPEED_FAST],
                    1.0f, 25.0f, 75.0f);
    agc_timing_init(&s_timing[SDR_AGC_CW][SDR_AGC_SPEED_SLOW],
                    2.0f, 250.0f, 25.0f);

    agc_timing_init(&s_timing[SDR_AGC_SSB][SDR_AGC_SPEED_FAST],
                    2.0f, 50.0f, 40.0f);
    agc_timing_init(&s_timing[SDR_AGC_SSB][SDR_AGC_SPEED_SLOW],
                    5.0f, 800.0f, 15.0f);

    /* AM ignores the speed setting. */
    agc_timing_init(&s_timing[SDR_AGC_AM][SDR_AGC_SPEED_FAST],
                    4.0f, 150.0f, 6.0f);
    agc_timing_init(&s_timing[SDR_AGC_AM][SDR_AGC_SPEED_SLOW],
                    4.0f, 150.0f, 6.0f);

    agc_timing_init(&s_auto_fast_timing, SDR_AGC_AUTO_FAST_ATTACK_MS,
                    SDR_AGC_AUTO_FAST_HOLD_MS, SDR_AGC_AUTO_FAST_DECAY_DB_S);

    s_auto_delay_blocks[SDR_AGC_CW]  = agc_ms_to_blocks(SDR_AGC_AUTO_SLOW_DELAY_CW_MS);
    s_auto_delay_blocks[SDR_AGC_SSB] = agc_ms_to_blocks(SDR_AGC_AUTO_SLOW_DELAY_SSB_MS);
    s_auto_delay_blocks[SDR_AGC_AM]  = agc_ms_to_blocks(SDR_AGC_AUTO_SLOW_DELAY_AM_MS);

    s_off_gain_lin = Sdr_Db2Lin(SDR_AGC_OFF_GAIN_DB);

    s_noise_db           = 0.0f;
    s_noise_delta_db     = 16.0f;
    s_current_gain_lin   = 1.0f;
    s_alpha_noise_up     = agc_alpha_from_blocks(SDR_AGC_NOISE_RISE_S *
                                                 SDR_AGC_BLOCK_RATE);
    s_alpha_noise_down   = agc_alpha_from_blocks(SDR_AGC_NOISE_FALL_S *
                                                 SDR_AGC_BLOCK_RATE);

    s_single.gain_db = SDR_AGC_GAIN_MAX_DB;
    s_single.hang    = 0u;

    s_auto.fast.gain_db = SDR_AGC_GAIN_MAX_DB;
    s_auto.fast.hang    = 0u;
    s_auto.slow.gain_db = SDR_AGC_GAIN_MAX_DB;
    s_auto.slow.hang    = 0u;
    s_auto.latch_min_db = SDR_AGC_GAIN_MAX_DB;
    s_auto.delay_count  = 0u;
    s_auto.delay_blocks = s_auto_delay_blocks[SDR_AGC_CW];

    s_group = 0u;

    s_agc_enabled    = false;
    s_timing_cur     = NULL;
    s_auto_timing    = NULL;
    s_delay_cur      = 0u;
    s_delay_target   = 0u;
    s_fade_remaining = 0u;
    s_fade_bypass    = false;

    s_delay_pos = 0u;
    memset(s_delay, 0, sizeof(s_delay));

    if (App_Event_SubscribeRxCfg(on_rx_cfg, NULL) != 0) {
        LOG_ERROR("App_Event_SubscribeRxCfg failed");
    }
}

void Sdr_AGC_SetMode(SdrAgcMode mode)
{
    s_cfg_mode = mode;
    agc_configure(s_cfg_modulation, s_cfg_mode);
}

void Sdr_AGC_SetNoiseDeltaDb(float db)
{
    uint32_t basepri;

    if (db < 0.0f) {
        db = 0.0f;
    } else if (db > 50.0f) {
        db = 50.0f;
    }

    basepri = Bsp_Irq_SaveLow();
    s_noise_delta_db = db;
    Bsp_Irq_RestoreLow(basepri);
}

bool Sdr_AGC_IsEnabled(void)
{
    return s_agc_enabled;
}

float Sdr_AGC_Get_Off_Gain_Lin(void)
{
    return s_off_gain_lin;
}

void Sdr_AGC_ResetStats(void)
{
    uint32_t basepri = Bsp_Irq_SaveLow();

    s_auto.delay_count = 0u;
    s_auto.latch_min_db = s_auto.fast.gain_db;

    Bsp_Irq_RestoreLow(basepri);
}

void Sdr_AGC_Process(float *samples, uint32_t size)
{
    float peak = 0.0f;
    float lvl_db;
    float lvl_slow_db;
    float noise_src;
    float threshold_db;
    float target_fast_db;
    float target_slow_db;
    float final_db;
    float target_gain_lin;
    float gain_step_lin;
    const float *tap_cur;
    const float *tap_tgt = NULL;
    bool fade;
    float w = 0.0f;
    uint32_t pos;
    uint32_t i;

    if (samples == 0 || size != SDR_AGC_BLOCK_SIZE) {
        return;
    }

    /* Keep the original block for the delay line even when AGC is bypassed. */
    arm_copy_f32(samples, s_input, size);

    pos = s_delay_pos;

    if (!s_agc_enabled) {
        arm_copy_f32(s_input, s_delay[pos], size);
        s_delay_pos = (pos + 1u) % SDR_AGC_MAX_DELAY_BLOCKS;
        arm_scale_f32(samples, s_off_gain_lin, samples, size);
        return;
    }

    for (i = 0u; i < size; i++) {
        float mag = fabsf(s_input[i]);
        if (mag > peak) {
            peak = mag;
        }
    }

    lvl_db = Sdr_Lin2Db(peak);
    if (lvl_db < SDR_AGC_MIN_NOISE_DB) lvl_db = SDR_AGC_MIN_NOISE_DB;

    lvl_slow_db = lvl_db;
    if (s_group == SDR_AGC_AM) {
        /* The carrier (the DC the demod removes) tracks the signal independently
         * of modulation. When the SAM PLL has not locked it reads too low, so
         * fall back to a fraction of the audio peak (which cannot exceed the
         * carrier for AM). */
        float carrier = fmaxf(Sdr_AM_GetCarrierLevel(), 0.8f * peak);
        lvl_slow_db = Sdr_Lin2Db(carrier);
        if (lvl_slow_db < SDR_AGC_MIN_NOISE_DB) lvl_slow_db = SDR_AGC_MIN_NOISE_DB;
    }

    /* Noise reference: the spectrum estimate (independent of the demodulator).
     * While it is invalid (in TX, during a retune holdoff, or the first frame
     * after a generation change) keep the last value instead of updating. */
    if (Sdr_Spectrum_Is_Noise_Valid()) {
        noise_src = Sdr_Spectrum_Get_Demod_Noise_Est_Db();

        if (noise_src < s_noise_db) {
            s_noise_db += (noise_src - s_noise_db) * s_alpha_noise_down;
        } else {
            s_noise_db += (noise_src - s_noise_db) * s_alpha_noise_up;
        }
    }

    threshold_db = s_noise_db + s_noise_delta_db;

    if (s_auto_timing != NULL) {
        /* In AM the fast loop still follows the audio peak (an impulse lives
         * there) while the slow loop follows the carrier and owns the level. */
        target_fast_db = agc_target_gain_db(lvl_db, threshold_db);
        target_slow_db = (s_group == SDR_AGC_AM) ?
                         agc_target_gain_db(lvl_slow_db, threshold_db) :
                         target_fast_db;
        agc_auto_update(target_fast_db, target_slow_db);
        final_db = fminf(s_auto.fast.gain_db, s_auto.slow.gain_db);
    } else {
        target_fast_db = agc_target_gain_db(lvl_slow_db, threshold_db);
        target_slow_db = target_fast_db;
        agc_loop_update(&s_single, target_fast_db, s_timing_cur);
        final_db = s_single.gain_db;
    }

#if SDR_AGC_DEBUG_LOG
    static uint32_t cnt = 0u;
    if (++cnt >= 128u) {
        cnt = 0u;
        LOG_INFO("fast_t: %f, slow_t: %f, final: %f, single: %f, "
                 "fast: %f, slow: %f, noise: %f",
                 target_fast_db, target_slow_db, final_db, s_single.gain_db,
                 s_auto.fast.gain_db, s_auto.slow.gain_db, s_noise_db);
    }
#endif

    if (s_current_gain_lin < SDR_AGC_GAIN_FLOOR) {
        s_current_gain_lin = SDR_AGC_GAIN_FLOOR;
    }

    target_gain_lin = Sdr_Db2Lin(final_db);
    gain_step_lin = powf(target_gain_lin / s_current_gain_lin,
                         1.0f / (float)size);

    if (s_delay_cur == 0u) {
        tap_cur = s_input;
    } else {
        tap_cur = s_delay[(pos + SDR_AGC_MAX_DELAY_BLOCKS - s_delay_cur) %
                          SDR_AGC_MAX_DELAY_BLOCKS];
    }

    fade = (s_fade_remaining > 0u) && (s_delay_cur != s_delay_target);
    if (fade) {
        if (s_delay_target == 0u) {
            tap_tgt = s_input;
        } else {
            tap_tgt = s_delay[(pos + SDR_AGC_MAX_DELAY_BLOCKS - s_delay_target) %
                              SDR_AGC_MAX_DELAY_BLOCKS];
        }
        uint32_t elapsed = SDR_AGC_FADE_BLOCKS - s_fade_remaining + 1u;
        w = (float)elapsed / (float)SDR_AGC_FADE_BLOCKS;
        if (w > 1.0f) {
            w = 1.0f;
        }
    }

    for (i = 0u; i < size; i++) {
        s_current_gain_lin *= gain_step_lin;
        if (s_current_gain_lin < SDR_AGC_GAIN_FLOOR) {
            s_current_gain_lin = SDR_AGC_GAIN_FLOOR;
        }

        if (fade) {
            if (s_fade_bypass) {
                /* Bypass -> AGC: keep the direct signal out of the gain path. */
                float bypass = s_input[i];
                float agc    = tap_tgt[i] * s_current_gain_lin;
                samples[i] = bypass * (1.0f - w) + agc * w;
            } else {
                samples[i] = (tap_cur[i] * (1.0f - w) +
                              tap_tgt[i] * w) * s_current_gain_lin;
            }
        } else {
            samples[i] = tap_cur[i] * s_current_gain_lin;
        }
    }

    arm_copy_f32(s_input, s_delay[pos], size);
    s_delay_pos = (pos + 1u) % SDR_AGC_MAX_DELAY_BLOCKS;

    if (fade) {
        s_fade_remaining--;
        if (s_fade_remaining == 0u) {
            s_delay_cur   = s_delay_target;
            s_fade_bypass = false;
        }
    }
}
