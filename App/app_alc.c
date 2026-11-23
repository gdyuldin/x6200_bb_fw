#include "app_alc.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "app_atu.h"
#include "app_tx_monitor.h"
#include "board_config.h"
#include "bsp_irq.h"
#include "bsp_log.h"
#include "drv_adc_mon.h"
#include "drv_fpga.h"
#include "sdr_common.h"

#define LOG_TAG "app.alc"

#define APP_ALC_Q15_ONE ((int32_t)32768)

#define APP_ALC_FAST_LIMIT_PERCENT 120u
#define APP_ALC_FAST_HYST_PERCENT 105u
#define APP_ALC_FAST_HOLD_SCANS 16u
#define APP_ALC_ATTACK_DIV 3

#define APP_ALC_RELEASE_STEP ((int32_t)(32768u * 156u / 500000u))
#define APP_ALC_SWR_RELEASE_STEP ((int32_t)(32768u * 156u / 2000000u))

#define APP_ALC_SWR_REF_LIMIT_MW 1000u
#define APP_ALC_SWR_RELEASE_HYST_MW 700u
/* Input power in the normalized IQ domain (mean square of a block), not watts. */
#define APP_ALC_SWR_RELEASE_POW_MIN 0.01f
#define APP_ALC_SWR_HOLD_SCANS 3200u
#define APP_ALC_SWR_ATTACK_COOLDOWN_SCANS 32u

/* External ALC backoff (EXT ALC line): a raw-count profile between the zero
 * anchor and the quantization floor at APP_ALC_EXT_RAW_MIN. Only attenuation is
 * possible, so the power factor is >= 1 and the applied gain never exceeds
 * unity. */
#define APP_ALC_EXT_RAW_ZERO ((3000u * 4096u) / DRV_ADC_MON_VREF_MV)
#define APP_ALC_EXT_RAW_MIN  ((160u * 4096u) / DRV_ADC_MON_VREF_MV)

/* Length of the energy-weighting window for K, in DSP blocks. */
#define APP_ALC_K_WINDOW_BLOCKS 375u
/* Fraction of the completed window estimate that K_est moves by. */
#define APP_ALC_K_WINDOW_BLEND 0.5f
/* Conservative starting transfer estimate. The per-band level calibration makes
 * the real transfer settle at BOARD_TX_MAX_POWER_W; a higher K means more
 * attenuation, so the seeded first blocks are already safe instead of
 * open-loop. */
#define APP_ALC_K_SEED_RATIO 1.2f
#define APP_ALC_K_SEED (BOARD_TX_MAX_POWER_W * APP_ALC_K_SEED_RATIO)

/* Clamp window for the per-band level calibration (dBFS). Guards against a held
 * console key overdriving the PA. */
#define APP_ALC_LEVEL_DB_MIN (-40.0f)
#define APP_ALC_LEVEL_DB_MAX (0.0f)
/* Forward-power floor of the detector's low-count region. Only blocks with a
 * measured fwd at or above it are trustworthy; below it the true output is
 * unknown and smaller, so such blocks are excluded from the K window rather than
 * clamped. Do not lower it into the nonlinear region. */
#define APP_ALC_K_MIN_FWD_W 0.3f
/* Input mean power below which the feed-forward model is not applied. */
#define APP_ALC_MIN_IQ_POW 0.03177f
/* Fast limiter headroom over the setpoint, derived from the percent above so
 * the reactive (measured) and feed-forward (predicted) ceilings stay equal. */
#define APP_ALC_FF_LIMIT_RATIO ((float)APP_ALC_FAST_LIMIT_PERCENT / 100.0f)
#define APP_ALC_TX_RAMP_STEPS 32u
/* Transport delay from the applied drive to the measured forward power, measured
 * on hardware. K compares the current fwd against the prediction from that many
 * blocks ago; this matters only on fast level changes (AM/SSB voice). */
#define APP_ALC_K_DELAY_BLOCKS 6u
/* Blocks of TX drive ignored before the first K update. After the drive was
 * absent the delay line holds no TX data, and dividing the detector floor by a
 * near-zero prediction throws K up by orders of magnitude. */
#define APP_ALC_K_SETTLE_BLOCKS 96u
/* Output-stage settling window after entering TX: the measured forward power is
 * still below its steady state, so a measurement would learn an artificially low
 * transfer. The K window starts accumulating only after this window and the delay
 * line have filled. Measured on hardware; harmless on bands without the droop. */
#define APP_ALC_K_PA_SETTLE_MS 250u

typedef enum {
    ALC_TUNE_NONE = 0,
    ALC_TUNE_ATU,
    ALC_TUNE_SWR_SCAN
} AlcTuneOwner;

/* Per-band TX calibration: reference frequency and drive level offset in dBFS.
 * The band is selected by the real TX frequency, not the BPF index (several
 * bands share one filter). Level is calibrated so the input-to-output transfer
 * settles at BOARD_TX_MAX_POWER_W on every band, which makes K band-independent.
 * The array is writable so trims update it in RAM (no persistence);
 * s_band_default keeps the factory values for a reset. */
typedef struct {
    uint32_t freq_hz;
    float    level_db;
} AlcBandCal;

typedef struct {
    volatile int32_t  g_slow_q15;
    volatile int32_t  g_fast_q15;
    int32_t           fast_clamp_q15;
    int32_t           swr_clamp_q15;
    int32_t           ext_alc_q15;
    volatile uint32_t gain_q15;
    volatile uint8_t  active_layer;
} AlcLayers;

typedef struct {
    volatile uint32_t limit_mw;
    volatile float    k_mod;
} AlcSetpoint;

typedef struct {
    volatile bool active;
    AlcTuneOwner  owner;
    uint32_t      saved_limit_mw;
    float         saved_k_mod;
} AlcTune;

typedef struct {
    volatile float fwd_pep_w;
    volatile float fwd_avg_w;
    volatile float ref_avg_w;
    volatile float iq_pow_pk;
    volatile float p_pred;
    float          iq_pow_avg;
    float          pred_pow_avg;
    float          gain_avg;
} AlcMeasure;

/* Energy-weighted K window: sums of measured fwd and delayed prediction over the
 * trustworthy blocks of the current window. Filled in the I2S DMA ISR; reset
 * from the transition points under the IRQ lock that already covers them. */
typedef struct {
    float    num;
    float    den;
    uint32_t count;
} AlcKWindow;

typedef struct {
    volatile float k_est;
    volatile float k_inst;
    volatile bool  k_valid;
    uint32_t       k_settle;
    float          k_pa_guard_s;
    AlcKWindow     win;
} AlcKState;

typedef struct {
    float    pow[APP_ALC_K_DELAY_BLOCKS];
    uint32_t pos;
} AlcPredDelay;

typedef struct {
    volatile float tx_ramp;
    volatile bool  tx_ramp_active;
} AlcTxRamp;

typedef struct {
    uint32_t          fast_hold;
    uint32_t          swr_hold;
    uint32_t          swr_attack_cooldown;
    volatile uint32_t fast_attacks;
    volatile uint32_t swr_attacks;
    volatile uint32_t slow_blocks;
    volatile uint32_t fast_blocks;
} AlcCounters;

typedef struct {
    uint8_t band_index;
    bool    band_valid;
    float   level_scale;
} AlcBandState;

/* Temporary diagnostic: per-scan applied-gain extremes accumulated in the ADC
 * ISR and drained once per second by App_Alc_TakeGainStats(). Remove together
 * with the debug log in app.housekeeping. */
typedef struct {
    uint32_t gain_min;
    uint32_t gain_max;
    uint32_t gain_sum;
    uint32_t gain_count;
    uint32_t slow_min;
    uint32_t slow_max;
} AlcGainStat;

static const AlcBandCal s_band_default[APP_ALC_BAND_COUNT] = {
    {  1900000u, -17.5f },
    {  3700000u, -19.3f },
    {  5360000u, -18.8f },
    {  7100000u, -19.0f },
    { 10100000u, -17.0f },
    { 14200000u, -17.0f },
    { 18100000u, -17.7f },
    { 21200000u, -18.0f },
    { 24900000u, -15.1f },
    { 28500000u, -10.2f },
    { 51000000u, -7.6f },
};

static AlcBandCal    s_band[APP_ALC_BAND_COUNT];
static AlcBandState  s_band_state;

static AlcLayers     s_layers;
static AlcSetpoint   s_setpoint;
static AlcTune       s_tune;
static AlcMeasure    s_measure;
static AlcKState     s_k;
static AlcPredDelay  s_delay;
static AlcTxRamp     s_tx_ramp;
static AlcCounters   s_counters;

static volatile bool s_bypass;

static volatile AlcGainStat s_gain_stat;

static uint32_t isqrt_u32(uint32_t x) {
    uint32_t res = 0u;
    uint32_t bit = 1u << 30;

    while (bit > x) {
        bit >>= 2;
    }
    while (bit != 0u) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

/* Move toward target with the fixed 1/3 attack rate. Only used above a limit,
 * where target is always below current: never increase the gain here. */
static int32_t alc_attack(int32_t current, int32_t target) {
    int32_t next;

    if (target >= current) {
        return current;
    }
    next = current - (current - target + APP_ALC_ATTACK_DIV - 1) /
                         APP_ALC_ATTACK_DIV;
    if (next < 0) {
        next = 0;
    }
    return next;
}

static uint32_t watts_to_mw(float w) {
    if (!(w > 0.0f)) {
        return 0u;
    }
    return (uint32_t)(w * 1000.0f);
}

static uint8_t alc_level_from_gain(uint32_t gain_q15) {
    float level;

    if (gain_q15 == 0u) {
        return 0u;
    }

    /* 0.5 dB per step, 100 = unity gain (no limitation). */
    level = 100.0f + 40.0f * log10f((float)gain_q15 / 32768.0f);
    if (level <= 0.0f) {
        return 0u;
    }
    if (level >= 100.0f) {
        return 100u;
    }
    return (uint8_t)(level + 0.5f);
}

/* Pure function: safe to call outside the IRQ lock. */
static uint8_t alc_band_from_freq(uint32_t freq_hz) {
    for (uint8_t i = 0u; i + 1u < APP_ALC_BAND_COUNT; i++) {
        uint32_t mid = (s_band[i].freq_hz + s_band[i + 1u].freq_hz) / 2u;

        if (freq_hz < mid) {
            return i;
        }
    }
    return APP_ALC_BAND_COUNT - 1u;
}

/* Called from transition points that already hold the IRQ lock covering the
 * I2S DMA ISR that fills the window. */
static void alc_k_window_reset(void) {
    s_k.win.num   = 0.0f;
    s_k.win.den   = 0.0f;
    s_k.win.count = 0u;
}

static int32_t alc_total_gain(void) {
    int32_t gain;
    uint8_t layer;

    if (s_bypass) {
        return APP_ALC_Q15_ONE;
    }

    gain  = APP_ALC_Q15_ONE;
    layer = APP_ALC_LAYER_NONE;
    /* All layers are absolute gain limits, not multipliers: they never stack.
     * Track which layer produced the result for diagnostics. */
    if (s_layers.g_slow_q15 < gain) {
        gain  = s_layers.g_slow_q15;
        layer = APP_ALC_LAYER_SLOW;
    }
    if (s_layers.g_fast_q15 < gain) {
        gain  = s_layers.g_fast_q15;
        layer = APP_ALC_LAYER_FAST;
    }
    if (s_layers.fast_clamp_q15 < gain) {
        gain  = s_layers.fast_clamp_q15;
        layer = APP_ALC_LAYER_FAST_CLAMP;
    }
    /* The SWR clamp is skipped during a tune mode (ATU/SWR scan): a mismatched
     * network is the normal starting point and would otherwise strangle the tune
     * carrier. */
    if (!s_tune.active && s_layers.swr_clamp_q15 < gain) {
        gain  = s_layers.swr_clamp_q15;
        layer = APP_ALC_LAYER_SWR_CLAMP;
    }
    /* The external ALC line is a power-backoff command from the amplifier (a
     * lower voltage asks for more attenuation). Skipped during a tune mode, like
     * the SWR clamp: the tune carrier must ignore it. */
    if (!s_tune.active && s_layers.ext_alc_q15 < gain) {
        gain  = s_layers.ext_alc_q15;
        layer = APP_ALC_LAYER_EXT;
    }
    s_layers.active_layer = layer;

    gain = (int32_t)((float)gain * s_tx_ramp.tx_ramp);
    if (gain < 0) {
        gain = 0;
    } else if (gain > APP_ALC_Q15_ONE) {
        gain = APP_ALC_Q15_ONE;
    }
    return gain;
}

static void tune_enter(AlcTuneOwner owner, float power_w) {
    float k_mod = sqrtf(power_w / BOARD_TX_MAX_POWER_W);

    if (k_mod > 1.0f) {
        k_mod = 1.0f;
    }
    s_tune.saved_limit_mw = s_setpoint.limit_mw;
    s_tune.saved_k_mod    = s_setpoint.k_mod;
    s_setpoint.limit_mw   = (uint32_t)(power_w * 1000.0f + 0.5f);
    s_setpoint.k_mod      = k_mod;
    s_tune.owner          = owner;
    s_tune.active         = true;
    alc_k_window_reset();
}

static void tune_leave(void) {
    s_setpoint.limit_mw = s_tune.saved_limit_mw;
    s_setpoint.k_mod    = s_tune.saved_k_mod;
    s_tune.owner        = ALC_TUNE_NONE;
    s_tune.active       = false;
    alc_k_window_reset();
}

static void tune_apply_gain_locked(void) {
    int32_t gain = alc_total_gain();

    s_layers.gain_q15 = (uint32_t)gain;
    Drv_Fpga_SetTxGainQ15(gain);
}

void App_Alc_Init(void) {
    s_setpoint.limit_mw     = 0u;
    s_setpoint.k_mod        = 0.0f;
    s_layers.g_slow_q15     = APP_ALC_Q15_ONE;
    s_layers.g_fast_q15     = APP_ALC_Q15_ONE;
    s_layers.fast_clamp_q15 = APP_ALC_Q15_ONE;
    s_layers.swr_clamp_q15  = APP_ALC_Q15_ONE;
    s_layers.ext_alc_q15    = APP_ALC_Q15_ONE;
    s_layers.gain_q15       = 0u;
    s_layers.active_layer   = APP_ALC_LAYER_NONE;
    s_k.k_est               = APP_ALC_K_SEED;
    s_k.k_inst              = 0.0f;
    s_k.k_valid             = false;
    s_k.k_settle            = 0u;
    s_k.k_pa_guard_s        = 0.0f;
    alc_k_window_reset();
    for (uint32_t idx = 0u; idx < APP_ALC_K_DELAY_BLOCKS; idx++) {
        s_delay.pow[idx] = 0.0f;
    }
    s_delay.pos             = 0u;
    s_measure.p_pred        = 0.0f;
    s_measure.iq_pow_pk     = 0.0f;
    s_measure.fwd_pep_w     = 0.0f;
    s_measure.fwd_avg_w     = 0.0f;
    s_measure.ref_avg_w     = 0.0f;
    s_measure.iq_pow_avg    = 0.0f;
    s_measure.pred_pow_avg  = 0.0f;
    s_measure.gain_avg      = 1.0f;
    s_tx_ramp.tx_ramp        = 1.0f;
    s_tx_ramp.tx_ramp_active = false;
    s_gain_stat.gain_min     = UINT32_MAX;
    s_gain_stat.gain_max     = 0u;
    s_gain_stat.gain_sum     = 0u;
    s_gain_stat.gain_count   = 0u;
    s_gain_stat.slow_min     = UINT32_MAX;
    s_gain_stat.slow_max     = 0u;
    s_bypass                 = false;
    s_counters.fast_hold           = 0u;
    s_counters.swr_hold            = 0u;
    s_counters.swr_attack_cooldown = 0u;
    s_counters.fast_attacks        = 0u;
    s_counters.swr_attacks         = 0u;
    s_counters.slow_blocks         = 0u;
    s_counters.fast_blocks         = 0u;
    s_tune.active            = false;
    s_tune.owner             = ALC_TUNE_NONE;
    s_tune.saved_limit_mw    = 0u;
    s_tune.saved_k_mod       = 0.0f;
    s_band_state.band_index  = 0u;
    s_band_state.band_valid  = false;
    s_band_state.level_scale = 1.0f;
    for (uint32_t idx = 0u; idx < APP_ALC_BAND_COUNT; idx++) {
        s_band[idx] = s_band_default[idx];
    }

    Drv_Fpga_SetTxGainQ15(0);
}

void App_Alc_SetPowerLimit(float txpwr_w) {
    float    k_mod = 0.0f;
    uint32_t irq;
    int32_t  gain;

    if (s_bypass) {
        return;
    }

    if (txpwr_w <= 0.0f) {
        txpwr_w = 0.0f;
    } else {
        k_mod = sqrtf(txpwr_w / BOARD_TX_MAX_POWER_W);
        if (k_mod > 1.0f) {
            k_mod = 1.0f;
        }
    }

    irq = Bsp_Irq_Save();
    if (s_tune.active) {
        s_tune.saved_limit_mw = (uint32_t)(txpwr_w * 1000.0f + 0.5f);
        s_tune.saved_k_mod    = k_mod;
        Bsp_Irq_Restore(irq);
        return;
    }
    s_setpoint.limit_mw = (uint32_t)(txpwr_w * 1000.0f + 0.5f);
    s_setpoint.k_mod    = k_mod;

    if (txpwr_w <= 0.0f) {
        /* No power requested: silence the output but keep the learned transfer
         * K and the trim/clamps, so a re-enable does not restart open-loop. K is
         * not updated while the setpoint is 0 (the k_mod > 0 gate). */
        s_layers.gain_q15        = 0u;
        s_measure.p_pred         = 0.0f;
        s_measure.fwd_pep_w      = 0.0f;
        s_measure.fwd_avg_w      = 0.0f;
        s_measure.ref_avg_w      = 0.0f;
        s_tx_ramp.tx_ramp        = 1.0f;
        s_tx_ramp.tx_ramp_active = false;
        alc_k_window_reset();
        Drv_Fpga_SetTxGainQ15(0);
        Bsp_Irq_Restore(irq);
        return;
    }

    gain              = alc_total_gain();
    s_layers.gain_q15 = (uint32_t)gain;
    Drv_Fpga_SetTxGainQ15(gain);
    Bsp_Irq_Restore(irq);
}

void App_Alc_Update(float fwd_peak_w, float fwd_pep_w, float fwd_avg_w,
                    float ref_fast_w, float ref_avg_w, uint16_t ext_alc_raw) {
    uint32_t fwd_peak_mw;
    uint32_t ref_fast_mw;
    uint32_t fast_limit_mw;
    uint32_t ext_raw;
    float    ext_corr;
    int32_t  gain;

    if (s_bypass) {
        s_layers.gain_q15 = (uint32_t)APP_ALC_Q15_ONE;
        Drv_Fpga_SetTxGainQ15(APP_ALC_Q15_ONE);
        return;
    }

    /* External ALC: a lower code asks for more attenuation; ext_corr is a power
     * factor, so the applied amplitude is 1/sqrt(ext_corr). Runs before the 0 W
     * early return so the backoff keeps tracking while silent. */
    ext_raw = ext_alc_raw;
    if (ext_raw > APP_ALC_EXT_RAW_ZERO) {
        ext_raw = APP_ALC_EXT_RAW_ZERO;
    } else if (ext_raw < APP_ALC_EXT_RAW_MIN) {
        ext_raw = APP_ALC_EXT_RAW_MIN;
    }
    ext_corr = 1.0f + 0.005f * (float)(APP_ALC_EXT_RAW_ZERO - ext_raw);
    s_layers.ext_alc_q15 =
        (int32_t)((float)APP_ALC_Q15_ONE / sqrtf(ext_corr) + 0.5f);

    if (s_setpoint.limit_mw == 0u) {
        /* Output stays silent, but K and the clamps are kept so a re-enable does
         * not restart open-loop. */
        s_measure.p_pred         = 0.0f;
        s_measure.fwd_pep_w      = 0.0f;
        s_measure.fwd_avg_w      = 0.0f;
        s_measure.ref_avg_w      = 0.0f;
        s_tx_ramp.tx_ramp        = 1.0f;
        s_tx_ramp.tx_ramp_active = false;
        s_layers.active_layer    = APP_ALC_LAYER_NONE;
        s_layers.gain_q15        = 0u;
        alc_k_window_reset();
        Drv_Fpga_SetTxGainQ15(0);
        return;
    }

    s_measure.fwd_pep_w = fwd_pep_w;
    s_measure.fwd_avg_w = fwd_avg_w;
    s_measure.ref_avg_w = ref_avg_w;

    if (s_tx_ramp.tx_ramp_active) {
        s_tx_ramp.tx_ramp += 1.0f / (float)APP_ALC_TX_RAMP_STEPS;
        if (s_tx_ramp.tx_ramp >= 1.0f) {
            s_tx_ramp.tx_ramp        = 1.0f;
            s_tx_ramp.tx_ramp_active = false;
        }
    }

    fwd_peak_mw = watts_to_mw(fwd_peak_w);
    ref_fast_mw = watts_to_mw(ref_fast_w);

    /* Layer 2: fast protection against a sudden forward-power overshoot. It caps
     * the peak at APP_ALC_FAST_LIMIT_PERCENT of the setpoint; the slow trim
     * settles on the exact setpoint. */
    fast_limit_mw =
        s_setpoint.limit_mw +
        (s_setpoint.limit_mw * (APP_ALC_FAST_LIMIT_PERCENT - 100u)) / 100u;
    if (fwd_peak_mw > fast_limit_mw) {
        /* One attack per hold window: the detector/ADC delay must catch up
         * before the next correction, otherwise the relative target compounds
         * and over-clamps on a key-up transient. */
        if (s_counters.fast_hold != 0u) {
            s_counters.fast_hold--;
        } else {
            uint32_t ratio_q16 =
                (uint32_t)(((uint64_t)fast_limit_mw << 16) / fwd_peak_mw);
            int32_t corr   = (int32_t)isqrt_u32(ratio_q16) << 7;
            int32_t target =
                (int32_t)(((int64_t)s_layers.gain_q15 * corr) >> 15);

            s_layers.fast_clamp_q15 = alc_attack(s_layers.fast_clamp_q15, target);
            s_counters.fast_hold    = APP_ALC_FAST_HOLD_SCANS;
            s_counters.fast_attacks++;
        }
    } else if (s_counters.fast_hold != 0u) {
        s_counters.fast_hold--;
    } else if (fwd_peak_mw <
               (s_setpoint.limit_mw * APP_ALC_FAST_HYST_PERCENT) / 100u) {
        s_layers.fast_clamp_q15 += APP_ALC_RELEASE_STEP;
        if (s_layers.fast_clamp_q15 > APP_ALC_Q15_ONE) {
            s_layers.fast_clamp_q15 = APP_ALC_Q15_ONE;
        }
    }

    /* Layer 3: fast reflected-power clamp on the absolute applied gain, so it does
     * not multiply with the slow trim. Release is gated by the input IQ power
     * average, not the measured forward power: a forward-power release condition
     * would deadlock while the clamp holds the output down. */
    if (s_tune.active) {
        /* Tune mode: the SWR clamp layer is disabled (alc_total_gain skips it);
         * leave its state untouched so it is not wound down by a mismatch. */
    } else if (ref_fast_mw > APP_ALC_SWR_REF_LIMIT_MW) {
        s_counters.swr_hold = APP_ALC_SWR_HOLD_SCANS;
        if (s_counters.swr_attack_cooldown != 0u) {
            s_counters.swr_attack_cooldown--;
        } else {
            uint32_t ratio_q16 = (uint32_t)(((uint64_t)APP_ALC_SWR_REF_LIMIT_MW
                                             << 16) /
                                            ref_fast_mw);
            int32_t corr   = (int32_t)isqrt_u32(ratio_q16) << 7;
            int32_t target =
                (int32_t)(((int64_t)s_layers.gain_q15 * corr) >> 15);

            s_layers.swr_clamp_q15        = alc_attack(s_layers.swr_clamp_q15,
                                                       target);
            s_counters.swr_attack_cooldown = APP_ALC_SWR_ATTACK_COOLDOWN_SCANS;
            s_counters.swr_attacks++;
        }
    } else if (s_counters.swr_hold != 0u) {
        s_counters.swr_hold--;
    } else if (ref_fast_mw < APP_ALC_SWR_RELEASE_HYST_MW &&
               s_measure.iq_pow_avg > APP_ALC_SWR_RELEASE_POW_MIN) {
        s_layers.swr_clamp_q15 += APP_ALC_SWR_RELEASE_STEP;
        if (s_layers.swr_clamp_q15 > APP_ALC_Q15_ONE) {
            s_layers.swr_clamp_q15 = APP_ALC_Q15_ONE;
        }
    }

    if (s_layers.g_slow_q15 < APP_ALC_Q15_ONE) {
        s_counters.slow_blocks++;
    }
    if (s_layers.g_fast_q15 < APP_ALC_Q15_ONE) {
        s_counters.fast_blocks++;
    }

    gain              = alc_total_gain();
    s_layers.gain_q15 = (uint32_t)gain;

    if (!s_tx_ramp.tx_ramp_active) {
        uint32_t g    = (uint32_t)gain;
        uint32_t slow = (uint32_t)s_layers.g_slow_q15;

        if (g < s_gain_stat.gain_min) {
            s_gain_stat.gain_min = g;
        }
        if (g > s_gain_stat.gain_max) {
            s_gain_stat.gain_max = g;
        }
        s_gain_stat.gain_sum += g;
        s_gain_stat.gain_count++;
        if (slow < s_gain_stat.slow_min) {
            s_gain_stat.slow_min = slow;
        }
        if (slow > s_gain_stat.slow_max) {
            s_gain_stat.slow_max = slow;
        }
    }

    Drv_Fpga_SetTxGainQ15(gain);
}

void App_Alc_NotifyTxStart(void) {
    uint32_t irq;

    irq = Bsp_Irq_Save();
    if (s_bypass) {
        s_layers.gain_q15 = (uint32_t)APP_ALC_Q15_ONE;
        Drv_Fpga_SetTxGainQ15(APP_ALC_Q15_ONE);
        Bsp_Irq_Restore(irq);
        return;
    }
    /* Keep K, the slow gain and the IQ average so the feed-forward limiter acts on
     * the first block and a CW/FM key-down starts at the configured level instead
     * of unity. Only the per-transmission transients are reset. */
    s_tx_ramp.tx_ramp        = 0.0f;
    s_tx_ramp.tx_ramp_active = true;
    s_measure.iq_pow_pk      = 0.0f;
    s_k.k_settle             = APP_ALC_K_SETTLE_BLOCKS;
    s_k.k_pa_guard_s         = (float)APP_ALC_K_PA_SETTLE_MS * 0.001f;
    alc_k_window_reset();
    s_counters.fast_hold           = 0u;
    s_counters.swr_hold            = 0u;
    s_counters.swr_attack_cooldown = 0u;
    s_layers.gain_q15              = 0u;
    Drv_Fpga_SetTxGainQ15(0);
    Bsp_Irq_Restore(irq);
}

void App_Alc_SetAtuActive(bool active) {
    uint32_t irq = Bsp_Irq_Save();
    bool     changed;

    if (active) {
        changed = (s_tune.owner == ALC_TUNE_NONE);
        if (changed) {
            tune_enter(ALC_TUNE_ATU, APP_ATU_TUNE_POWER_W);
        }
    } else {
        changed = (s_tune.owner == ALC_TUNE_ATU);
        if (changed) {
            tune_leave();
        }
    }

    if (changed) {
        tune_apply_gain_locked();
    }
    Bsp_Irq_Restore(irq);
}

void App_Alc_SetSwrScanActive(bool active) {
    uint32_t irq = Bsp_Irq_Save();
    bool     changed;

    if (active) {
        changed = (s_tune.owner == ALC_TUNE_NONE);
        if (changed) {
            tune_enter(ALC_TUNE_SWR_SCAN, APP_ALC_SWR_SCAN_POWER_W);
        }
    } else {
        changed = (s_tune.owner == ALC_TUNE_SWR_SCAN);
        if (changed) {
            tune_leave();
        }
    }

    if (changed) {
        tune_apply_gain_locked();
    }
    Bsp_Irq_Restore(irq);
}

void App_Alc_ResetSwrClamp(void) {
    uint32_t irq = Bsp_Irq_Save();

    s_layers.swr_clamp_q15         = APP_ALC_Q15_ONE;
    s_counters.swr_hold            = 0u;
    s_counters.swr_attack_cooldown = 0u;
    Bsp_Irq_Restore(irq);
}

void App_Alc_SetBypass(bool on) {
    uint32_t irq = Bsp_Irq_Save();

    s_bypass = on;
    if (on) {
        s_layers.gain_q15 = (uint32_t)APP_ALC_Q15_ONE;
        Drv_Fpga_SetTxGainQ15(APP_ALC_Q15_ONE);
    } else {
        /* Drop any attenuation a previous transmission left in the clamps so
         * normal operation restarts from a clean state. */
        s_layers.g_fast_q15     = APP_ALC_Q15_ONE;
        s_layers.fast_clamp_q15 = APP_ALC_Q15_ONE;
        s_layers.swr_clamp_q15  = APP_ALC_Q15_ONE;
        s_layers.ext_alc_q15    = APP_ALC_Q15_ONE;
    }
    Bsp_Irq_Restore(irq);
}

void App_Alc_NotifyFrequency(uint32_t freq_hz) {
    uint32_t irq;
    int32_t  gain;
    uint8_t  band = alc_band_from_freq(freq_hz);

    irq = Bsp_Irq_Save();
    if (s_band_state.band_valid && band == s_band_state.band_index) {
        /* QSY inside the same band: keep the learned transfer K, the level and
         * the per-transmission transients. */
        Bsp_Irq_Restore(irq);
        return;
    }

    /* The level offset is the only band-dependent part: K stays
     * band-independent thanks to the per-band calibration, so only the
     * per-transmission transients are reset. */
    s_band_state.band_index  = band;
    s_band_state.band_valid  = true;
    s_band_state.level_scale = Sdr_Db2Lin(s_band[band].level_db);
    App_TxMonitor_NotifyBand(band);
    s_measure.p_pred         = 0.0f;
    s_measure.fwd_avg_w      = 0.0f;
    s_measure.ref_avg_w      = 0.0f;
    s_measure.iq_pow_pk      = 0.0f;
    s_counters.fast_hold           = 0u;
    s_counters.swr_hold            = 0u;
    s_counters.swr_attack_cooldown = 0u;
    alc_k_window_reset();

    if (s_setpoint.limit_mw != 0u) {
        gain              = alc_total_gain();
        s_layers.gain_q15 = (uint32_t)gain;
        Drv_Fpga_SetTxGainQ15(gain);
    }
    Bsp_Irq_Restore(irq);
}

float App_Alc_AdjustLevelDb(float delta_db) {
    uint32_t irq;
    float    level;

    /* delta_db == 0 reads the current value without changing it. */
    irq   = Bsp_Irq_Save();
    level = s_band[s_band_state.band_index].level_db + delta_db;
    if (level < APP_ALC_LEVEL_DB_MIN) {
        level = APP_ALC_LEVEL_DB_MIN;
    } else if (level > APP_ALC_LEVEL_DB_MAX) {
        level = APP_ALC_LEVEL_DB_MAX;
    }
    s_band[s_band_state.band_index].level_db = level;
    s_band_state.level_scale = Sdr_Db2Lin(level);
    Bsp_Irq_Restore(irq);

    return level;
}

float App_Alc_ResetLevelDb(void) {
    uint32_t irq;
    float    level;

    irq   = Bsp_Irq_Save();
    level = s_band_default[s_band_state.band_index].level_db;
    s_band[s_band_state.band_index].level_db = level;
    s_band_state.level_scale = Sdr_Db2Lin(level);
    Bsp_Irq_Restore(irq);

    return level;
}

float App_Alc_GetOutputScale(const float *i, const float *q, uint32_t count) {
    float    peak_sq = 0.0f;
    float    sum_sq  = 0.0f;
    float    count_f;
    float    dt;
    float    iq_pow_pk;
    float    iq_pow_avg_blk;
    float    alpha;
    float    k_mod;
    float    gain;
    float    pred_pow_blk;
    float    pred_pow_dly;
    float    target_w;
    float    fwd;
    float    g_slow;
    float    g_fast;
    float    p_pred;
    uint32_t idx;

    if (s_bypass) {
        return 1.0f;
    }

    if (i == 0 || q == 0 || count == 0u) {
        return s_setpoint.k_mod * s_band_state.level_scale;
    }

    for (idx = 0u; idx < count; ++idx) {
        float ii = i[idx];
        float qq = q[idx];
        float p  = ii * ii + qq * qq;

        if (p > peak_sq) {
            peak_sq = p;
        }
        sum_sq += p;
    }

    /* Everything below works in the power domain: iq_pow_pk is the block peak
     * power and iq_pow_avg_blk the block mean power, both read straight from
     * the IQ sums (i*i + q*q) with no sqrt. */
    count_f        = (float)count;
    iq_pow_pk      = peak_sq;
    iq_pow_avg_blk = sum_sq / count_f;
    dt             = count_f / (float)BOARD_AUDIO_SAMPLE_RATE_HZ;
    s_measure.iq_pow_pk = iq_pow_pk;

    /* The PA settling window counts TX drive time: it freezes while the TX path
     * is not publishing and is reset on each TX entry. */
    if (s_k.k_pa_guard_s > 0.0f) {
        s_k.k_pa_guard_s -= dt;
        if (s_k.k_pa_guard_s < 0.0f) {
            s_k.k_pa_guard_s = 0.0f;
        }
    }

    alpha = 1.0f - expf(-dt / BOARD_TX_AVG_TAU_S);
    s_measure.iq_pow_avg += alpha * (iq_pow_avg_blk - s_measure.iq_pow_avg);

    /* Applied gain, averaged for diagnostics only; K uses the instantaneous
     * gain including the soft-start ramp (alc_total_gain). */
    gain = (float)s_layers.gain_q15 / (float)APP_ALC_Q15_ONE;
    s_measure.gain_avg += alpha * (gain - s_measure.gain_avg);

    k_mod    = s_setpoint.k_mod;
    target_w = (float)s_setpoint.limit_mw * 0.001f;
    fwd      = s_measure.fwd_avg_w;

    /* Predicted output power for this block, K excluded. Average the product
     * (block power * k_mod^2 * gain^2), not the factors: a product of averages
     * would be held up on a keying gap by the slow trim raising gain while the
     * input falls. The soft-start ramp is inside gain_q15. */
    pred_pow_blk  = iq_pow_avg_blk * k_mod * k_mod * gain * gain;
    s_measure.pred_pow_avg += alpha * (pred_pow_blk - s_measure.pred_pow_avg);

    pred_pow_dly = s_delay.pow[s_delay.pos];
    s_delay.pow[s_delay.pos] = s_measure.pred_pow_avg;
    s_delay.pos = (s_delay.pos + 1u) % APP_ALC_K_DELAY_BLOCKS;

    /* Input-to-output transfer K, a power ratio integrated over the same window on
     * both sides, so a modulated envelope does not bias it. Only blocks whose fwd
     * clears the detector floor are accumulated. The applied drive is already in
     * pred_pow_dly, so every gain layer is accounted for. */
    if (s_k.k_settle != 0u) {
        s_k.k_settle--;
    }
    if (!s_tune.active && k_mod > 0.0f && pred_pow_dly > 0.0f &&
        s_k.k_settle == 0u && s_k.k_pa_guard_s <= 0.0f &&
        fwd >= APP_ALC_K_MIN_FWD_W) {
        s_k.win.num += fwd;
        s_k.win.den += pred_pow_dly;
        s_k.win.count++;
        s_k.k_inst = fwd / pred_pow_dly;
    }
    if (s_k.win.count >= APP_ALC_K_WINDOW_BLOCKS) {
        float k_win = s_k.win.num / s_k.win.den;

        if (!s_k.k_valid) {
            s_k.k_est   = k_win;
            s_k.k_valid = true;
        } else {
            s_k.k_est += APP_ALC_K_WINDOW_BLEND * (k_win - s_k.k_est);
        }
        alc_k_window_reset();
    }

    /* g_slow = sqrt(MAX/K) is the residual trim (calibration error, temperature,
     * supply): independent of setpoint and input level, never above 1, so a
     * transfer above nominal is attenuated and a lower one is not boosted.
     * g_fast caps the instantaneous block peak at APP_ALC_FF_LIMIT_RATIO of the
     * setpoint through the same model. */
    g_slow = 1.0f;
    g_fast = 1.0f;
    /* k_est holds the seed until the first measurement, so the correction is
     * active from the first block. */
    if (s_k.k_est > 0.0f && k_mod > 0.0f) {
        g_slow = sqrtf(BOARD_TX_MAX_POWER_W / s_k.k_est);
        if (iq_pow_pk > APP_ALC_MIN_IQ_POW && target_w > 0.0f) {
            float denom = s_k.k_est * iq_pow_pk * k_mod * k_mod;

            if (denom > 0.0f) {
                g_fast = sqrtf(APP_ALC_FF_LIMIT_RATIO * target_w / denom);
            }
        }
    }
    if (!(g_slow > 0.0f)) {
        g_slow = 0.0f;
    } else if (g_slow > 1.0f) {
        g_slow = 1.0f;
    }
    if (!(g_fast > 0.0f)) {
        g_fast = 0.0f;
    } else if (g_fast > 1.0f) {
        g_fast = 1.0f;
    }
    s_layers.g_slow_q15 = (int32_t)(g_slow * (float)APP_ALC_Q15_ONE + 0.5f);
    s_layers.g_fast_q15 = (int32_t)(g_fast * (float)APP_ALC_Q15_ONE + 0.5f);

    /* Predict the PEP for this block before it leaves for the FPGA. K is slow,
     * iq_pow_pk is the instantaneous block peak power. */
    p_pred = 0.0f;
    if (s_k.k_est > 0.0f && k_mod > 0.0f && iq_pow_pk > APP_ALC_MIN_IQ_POW &&
        target_w > 0.0f) {
        p_pred = s_k.k_est * iq_pow_pk * k_mod * k_mod * gain * gain;
    }
    s_measure.p_pred = p_pred;

    return k_mod * s_band_state.level_scale;
}

uint8_t App_Alc_GetLevel(void) {
    return alc_level_from_gain(s_layers.gain_q15);
}

void App_Alc_GetSnapshot(AppAlcSnapshot *out) {
    uint32_t irq;

    if (out == 0) {
        return;
    }

    irq = Bsp_Irq_SaveLow();
    out->limit_mw       = s_setpoint.limit_mw;
    out->k_mod          = s_setpoint.k_mod;
    out->g_slow         = (float)s_layers.g_slow_q15 / (float)APP_ALC_Q15_ONE;
    out->g_fast         = (float)s_layers.g_fast_q15 / (float)APP_ALC_Q15_ONE;
    out->fast_clamp_q15 = s_layers.fast_clamp_q15;
    out->swr_clamp_q15  = s_layers.swr_clamp_q15;
    out->gain_q15       = (int32_t)s_layers.gain_q15;
    out->iq_pow_pk      = s_measure.iq_pow_pk;
    out->iq_pow_avg     = s_measure.iq_pow_avg;
    out->gain_avg       = s_measure.gain_avg;
    out->fwd_avg_w      = s_measure.fwd_avg_w;
    out->k_est          = s_k.k_est;
    out->k_inst         = s_k.k_inst;
    out->k_win          = (s_k.win.count != 0u && s_k.win.den > 0.0f)
                              ? s_k.win.num / s_k.win.den
                              : 0.0f;
    out->k_win_blocks   = s_k.win.count;
    out->k_valid        = s_k.k_valid;
    out->p_pred         = s_measure.p_pred;
    out->tx_ramp        = s_tx_ramp.tx_ramp;
    out->fast_attacks   = s_counters.fast_attacks;
    out->swr_attacks    = s_counters.swr_attacks;
    out->active_layer   = s_layers.active_layer;
    out->slow_blocks    = s_counters.slow_blocks;
    out->fast_blocks    = s_counters.fast_blocks;
    Bsp_Irq_RestoreLow(irq);

    /* log10f is not cheap: keep it outside the IRQ-locked section. */
    out->level = alc_level_from_gain((uint32_t)out->gain_q15);
}

void App_Alc_TakeGainStats(uint32_t *gain_min, uint32_t *gain_max,
                           uint32_t *gain_mean, uint32_t *count,
                           uint32_t *slow_min, uint32_t *slow_max) {
    uint32_t irq;
    uint32_t n;

    irq = Bsp_Irq_SaveLow();
    n   = s_gain_stat.gain_count;
    if (n == 0u) {
        if (gain_min != 0) {
            *gain_min = 0u;
        }
        if (gain_max != 0) {
            *gain_max = 0u;
        }
        if (gain_mean != 0) {
            *gain_mean = 0u;
        }
        if (slow_min != 0) {
            *slow_min = 0u;
        }
        if (slow_max != 0) {
            *slow_max = 0u;
        }
    } else {
        if (gain_min != 0) {
            *gain_min = s_gain_stat.gain_min;
        }
        if (gain_max != 0) {
            *gain_max = s_gain_stat.gain_max;
        }
        if (gain_mean != 0) {
            *gain_mean = s_gain_stat.gain_sum / n;
        }
        if (slow_min != 0) {
            *slow_min = s_gain_stat.slow_min;
        }
        if (slow_max != 0) {
            *slow_max = s_gain_stat.slow_max;
        }
    }
    if (count != 0) {
        *count = n;
    }
    s_gain_stat.gain_min   = UINT32_MAX;
    s_gain_stat.gain_max   = 0u;
    s_gain_stat.gain_sum   = 0u;
    s_gain_stat.gain_count = 0u;
    s_gain_stat.slow_min   = UINT32_MAX;
    s_gain_stat.slow_max   = 0u;
    Bsp_Irq_RestoreLow(irq);
}