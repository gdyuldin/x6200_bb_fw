#include "app_alc.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "app_atu.h"
#include "app_radio_state.h"
#include "app_tx_monitor.h"
#include "board_config.h"
#include "bsp_irq.h"
#include "drv_adc_mon.h"
#include "drv_fpga.h"
#include "sdr_common.h"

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

/* Effective averaging length of the K estimate, in DSP blocks. The window is a
 * leaky (exponentially forgetting) accumulator, so K_est is updated every block
 * and moves smoothly instead of in ~0.5 s steps. */
#define APP_ALC_K_WIN_TAU_BLOCKS 375.0f
#define APP_ALC_K_WIN_DECAY (1.0f - 1.0f / APP_ALC_K_WIN_TAU_BLOCKS)
/* Accumulated weight required before K_est is first published. It is a start
 * gate only: once valid, the window keeps updating while its denominator is
 * positive, so a persistently down-weighted signal cannot freeze K_est. */
#define APP_ALC_K_WIN_TRUST 75.0f
/* Conservative starting transfer estimate. The per-band level calibration makes
 * the real transfer settle at BOARD_TX_MAX_POWER_W; a higher K means more
 * attenuation, so the seeded first blocks are already safe instead of
 * open-loop. Set so the cold-start slow trim opens below the converged operating
 * point: the first transmission ramps up into the target instead of opening from
 * above it. */
#define APP_ALC_K_SEED_RATIO 1.5f
#define APP_ALC_K_SEED (BOARD_TX_MAX_POWER_W * APP_ALC_K_SEED_RATIO)

/* The avg-window estimate may lead the slow drift, but no further than this
 * factor (3 dB, power) from the ramp estimate for the band. */
#define APP_ALC_K_DRIFT_RATIO 2.0f
/* Confidence weighting of the K window. A block's weight falls as its output
 * peak approaches the PA non-linear region (tapering to zero at
 * APP_ALC_K_PEP_HI_RATIO) and as its instantaneous transfer departs from the
 * reference. For a constant envelope the peak is the measured forward power;
 * otherwise it is predicted from the commanded drive and the reference, because
 * the detector's PEP path under-reads fast envelope peaks. First cut, tune on
 * hardware. */
#define APP_ALC_K_PEP_HI_RATIO 1.5f
#define APP_ALC_K_DEV0 0.2f
/* Linear-transfer reference for the K weight: it follows a real transfer
 * increase quickly and a decrease slowly, so compressed blocks cannot drag the
 * reference down with them. */
#define APP_ALC_K_REF_RISE_ALPHA 0.1f
#define APP_ALC_K_REF_FALL_ALPHA (1.0f / 750.0f)
/* Lower bound on the slow feed-forward gain. The upper bound stays at unity:
 * the layers are absolute limits combined by min, so a boost needs a baseline
 * change (out of scope). */
#define APP_ALC_G_SLOW_MIN 0.1f
/* Slew limit of the slow trim, dB per second. K_est moves smoothly, but a band
 * recall or a large level correction can still ask for a step in the applied
 * gain. */
#define APP_ALC_G_SLOW_SLEW_DB_PER_S 20.0f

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
/* Soft-start ramp length in ADC scans. It is the probe excitation: long enough
 * to collect a few aligned samples, short enough to fit inside a CW element. */
#define APP_ALC_TX_RAMP_STEPS 32u
/* Transport delay from the applied drive to the measured forward power, measured
 * on hardware. K compares the current fwd against the prediction from that many
 * blocks ago; this matters only on fast level changes (AM/SSB voice). */
#define APP_ALC_K_DELAY_BLOCKS 6u
/* Blocks of TX drive ignored before the first K update. After the drive was
 * absent the delay line holds no TX data, and dividing the detector floor by a
 * near-zero prediction throws K up by orders of magnitude. */
#define APP_ALC_K_SETTLE_BLOCKS 96u

/* Ramp probe. The soft-start gain ramp is only the excitation: the probe tracks
 * the drive amplitude and the forward amplitude independently in time and takes
 * the ratio of their slopes. The detector is a low-pass, so the forward rise is
 * a ramp with rounded corners; the ratio of the *mid-rise* slopes is the
 * transfer, while the average over the whole window is biased low. All
 * thresholds are first-cut and tune on hardware. */
/* EMA smoothing of the forward rise rate (per scan); smaller is noisier. */
#define APP_ALC_RAMP_RATE_ALPHA 0.4f
/* Peak-input ripple (max-min)/min above which a modulated envelope disqualifies
 * the measurement for modes that are not known constant. */
#define APP_ALC_RAMP_ENV_RIPPLE_MAX 0.5f
/* Fewest samples either slope estimate needs to be trusted. */
#define APP_ALC_RAMP_MIN_SAMPLES 3u
/* Observation cap in ADC scans: bounds the probe when no forward rise appears. */
#define APP_ALC_RAMP_MAX_SCANS 512u

typedef enum {
    ALC_TUNE_NONE = 0,
    ALC_TUNE_ATU,
    ALC_TUNE_SWR_SCAN
} AlcTuneOwner;

/* Per-band TX calibration: reference frequency and drive level offset in dBFS.
 * The band is selected by the real TX frequency, not the BPF index (several
 * bands share one filter). Level is calibrated so the input-to-output transfer
 * settles at BOARD_TX_MAX_POWER_W on every band. The measured transfer still
 * includes this offset, so it is learned and cached per band. The array is
 * writable so trims update it in RAM (no persistence); s_band_default keeps the
 * factory values for a reset. */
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
    volatile float fwd_peak_w;
    volatile float ref_avg_w;
    volatile float iq_pow_pk;
    volatile float p_pred;
    float          iq_pow_avg;
    float          pred_pow_avg;
    float          gain_avg;
} AlcMeasure;

/* Leaky energy-weighted K estimate: exponentially forgetting sums of measured
 * fwd and delayed prediction over the trustworthy blocks, so K_est is the
 * weighted fwd/pred ratio and moves smoothly every block. count tracks the
 * effective number of integrated blocks for diagnostics. Filled in the I2S DMA
 * ISR; reset from the transition points under the IRQ lock that covers them. */
typedef struct {
    float    num;
    float    den;
    float    wsum;
    float    count;
} AlcKWindow;

typedef struct {
    volatile float k_est;
    volatile float k_inst;
    volatile float k_ref;
    volatile bool  k_valid;
    volatile bool  k_ref_valid;
    uint32_t       k_settle;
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

/* Soft-start ramp probe. Filled in the ADC DMA ISR (App_Alc_Update) at the scan
 * rate; reset from the transition points under the IRQ lock that covers it. */
typedef struct {
    volatile bool active;
    bool          const_env;   /* envelope known constant for this mode */
    uint32_t      elapsed;     /* scans since TX start */
    /* Drive-amplitude fit over the ramp scans. */
    uint32_t      d_count;
    float         d_sx;
    float         d_sy;
    float         d_sxx;
    float         d_sxy;
    /* Forward-amplitude mid-rise rate over its own window (independent onset). */
    bool          rise_started;
    uint32_t      f_count;
    float         a_fwd_prev;
    float         f_rate;      /* EMA of the per-scan forward rise */
    float         f_rate_max;  /* peak of the EMA = mid-rise rate */
    /* Input-envelope floor and ceiling over the probe window. Seeded by the first
     * above-floor block so a pre-signal zero cannot pin the minimum. */
    bool          iq_seeded;
    float         iq_min;
    float         iq_max;
} AlcRampProbe;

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

/* Learned transfer per band: the ramp-probe estimate and the avg-window
 * estimate. Kept per band so returning to a tuned band is immediate instead of
 * re-converging through the avg window. Written from the ADC/I2S DMA ISRs and
 * read across them, hence volatile. */
typedef struct {
    volatile float k_ramp;
    volatile bool  k_ramp_valid;
    volatile float k_est;
    volatile bool  k_est_valid;
} AlcBandK;

static const AlcBandCal s_band_default[APP_ALC_BAND_COUNT] = {
    {  1900000u, -18.1f },
    {  3700000u, -20.0f },
    {  5360000u, -19.3f },
    {  7100000u, -18.6f },
    { 10100000u, -16.7f },
    { 14200000u, -17.1f },
    { 18100000u, -18.6f },
    { 21200000u, -18.0f },
    { 24900000u, -17.0f },
    { 28500000u, -15.7f },
    { 51000000u, -8.6f },
};

static AlcBandCal    s_band[APP_ALC_BAND_COUNT];
static AlcBandState  s_band_state;
static AlcBandK      s_band_k[APP_ALC_BAND_COUNT];

static AlcLayers     s_layers;
static AlcSetpoint   s_setpoint;
static AlcTune       s_tune;
static AlcMeasure    s_measure;
static AlcKState     s_k;
static AlcPredDelay  s_delay;
static AlcTxRamp     s_tx_ramp;
static AlcRampProbe  s_ramp;
static AlcCounters   s_counters;

static volatile bool     s_bypass;
static volatile bool     s_tx_const_env;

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

    /* 0.5 dB per step, 0 = unity gain (no limitation). */
    level = -40.0f * log10f((float)gain_q15 / 32768.0f);
    if (level <= 0.0f) {
        return 0u;
    }
    if (level >= 100.0f) {
        return 100u;
    }
    return (uint8_t)(level);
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
    s_k.win.wsum  = 0.0f;
    s_k.win.count = 0.0f;
}

/* Save the current band's avg-window estimate into its per-band slot.
 * Called under the IRQ lock from the band-change transition. */
static void alc_band_k_store(void) {
    uint8_t b = s_band_state.band_index;

    if (s_band_state.band_valid && b < APP_ALC_BAND_COUNT) {
        s_band_k[b].k_est       = s_k.k_est;
        s_band_k[b].k_est_valid = s_k.k_valid;
    }
}

static void alc_band_k_recall(uint8_t band) {
    if (band < APP_ALC_BAND_COUNT && s_band_k[band].k_est_valid) {
        s_k.k_est   = s_band_k[band].k_est;
        s_k.k_valid = true;
    } else {
        s_k.k_est   = APP_ALC_K_SEED;
        s_k.k_valid = false;
    }
    s_k.k_ref_valid = false;
}

/* Linear-transfer reference used by the K weight. Until the first measured
 * block it falls back to the band's ramp estimate, then to the seed. */
static float alc_k_ref_get(void) {
    uint8_t band = s_band_state.band_index;

    if (s_k.k_ref_valid) {
        return s_k.k_ref;
    }
    if (band < APP_ALC_BAND_COUNT && s_band_k[band].k_ramp_valid &&
        s_band_k[band].k_ramp > 0.0f) {
        return s_band_k[band].k_ramp;
    }
    return APP_ALC_K_SEED;
}

static void alc_k_ref_track(float k_inst) {
    if (!(k_inst > 0.0f)) {
        return;
    }
    if (!s_k.k_ref_valid) {
        s_k.k_ref       = k_inst;
        s_k.k_ref_valid = true;
        return;
    }
    if (k_inst > s_k.k_ref) {
        s_k.k_ref += APP_ALC_K_REF_RISE_ALPHA * (k_inst - s_k.k_ref);
    } else {
        s_k.k_ref += APP_ALC_K_REF_FALL_ALPHA * (k_inst - s_k.k_ref);
    }
}

/* Slow feed-forward gain target: sqrt(MAX/K) with K the avg estimate, clamped to
 * [APP_ALC_G_SLOW_MIN, 1]. Until the avg-window estimate is trusted (k_valid) the
 * estimate is bounded ±APP_ALC_K_DRIFT_RATIO (3 dB) around the band's ramp
 * anchor, which keeps the cold-start / open-loop working point sane. Once the
 * measured transfer is trusted it is used directly, so a biased ramp anchor
 * cannot keep over-attenuating a converged steady-carrier mode (CW/AM/NFM). */
static float alc_g_slow_target(float k_mod) {
    uint8_t band   = s_band_state.band_index;
    float   k_used = s_k.k_est;
    float   g;

    if (k_mod <= 0.0f || !(k_used > 0.0f)) {
        return 1.0f;
    }
    if (!s_k.k_valid && band < APP_ALC_BAND_COUNT && s_band_k[band].k_ramp_valid &&
        s_band_k[band].k_ramp > 0.0f) {
        float k_lo = s_band_k[band].k_ramp / APP_ALC_K_DRIFT_RATIO;
        float k_hi = s_band_k[band].k_ramp * APP_ALC_K_DRIFT_RATIO;

        if (k_used < k_lo) {
            k_used = k_lo;
        } else if (k_used > k_hi) {
            k_used = k_hi;
        }
    }
    g = sqrtf(BOARD_TX_MAX_POWER_W / k_used);
    if (!(g > APP_ALC_G_SLOW_MIN)) {
        g = APP_ALC_G_SLOW_MIN;
    } else if (g > 1.0f) {
        g = 1.0f;
    }
    return g;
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

/* Modes whose TX envelope is known constant, so the ramp applicability test can
 * be skipped. Tune and bypass are handled separately (the probe does not run). */
static bool alc_ramp_mode_const_env(SdrModulation mode) {
    switch (mode) {
    case SDR_MOD_CW:
    case SDR_MOD_CWR:
    case SDR_MOD_NFM:
        return true;
    default:
        return false;
    }
}

/* Least-squares slope of y vs x from the running sums; 0 when degenerate. */
static float alc_fit_slope(uint32_t n, float sx, float sy, float sxx,
                           float sxy) {
    float den = (float)n * sxx - sx * sx;

    if (n < 2u || den <= 0.0f) {
        return 0.0f;
    }
    return ((float)n * sxy - sx * sy) / den;
}

/* Arm the ramp probe for a new transmission. Runs under the IRQ lock that
 * covers the ADC DMA ISR that fills it. */
static void alc_ramp_probe_reset(bool const_env) {
    s_ramp.active       = true;
    s_ramp.const_env    = const_env;
    s_ramp.elapsed      = 0u;
    s_ramp.d_count      = 0u;
    s_ramp.d_sx         = 0.0f;
    s_ramp.d_sy         = 0.0f;
    s_ramp.d_sxx        = 0.0f;
    s_ramp.d_sxy        = 0.0f;
    s_ramp.rise_started = false;
    s_ramp.f_count      = 0u;
    s_ramp.a_fwd_prev   = 0.0f;
    s_ramp.f_rate       = 0.0f;
    s_ramp.f_rate_max   = 0.0f;
    s_ramp.iq_seeded    = false;
    s_ramp.iq_min       = 0.0f;
    s_ramp.iq_max       = 0.0f;
}

/* Close the ramp probe: take the ratio of the forward mid-rise rate and the
 * drive ramp slope, apply the applicability test and stash the per-band result.
 * Runs in the ADC DMA ISR (or under the IRQ lock from App_Alc_NotifyTxStop). */
static void alc_ramp_probe_finalize(void) {
    float s_d = alc_fit_slope(s_ramp.d_count, s_ramp.d_sx, s_ramp.d_sy,
                              s_ramp.d_sxx, s_ramp.d_sxy);
    float s_f = s_ramp.f_rate_max;
    float k_ramp = 0.0f;
    float ripple = 0.0f;
    bool  env_ok;
    bool  valid;

    s_ramp.active = false;
    if (s_d > 0.0f && s_f > 0.0f) {
        float ratio = s_f / s_d;
        k_ramp = ratio * ratio;
    }
    if (s_ramp.iq_min > 0.0f) {
        ripple = (s_ramp.iq_max - s_ramp.iq_min) / s_ramp.iq_min;
    }
    env_ok = s_ramp.const_env ||
             (s_ramp.iq_seeded && s_ramp.iq_min > APP_ALC_MIN_IQ_POW &&
              ripple < APP_ALC_RAMP_ENV_RIPPLE_MAX);
    valid = (k_ramp > 0.0f) &&
            (s_ramp.d_count >= APP_ALC_RAMP_MIN_SAMPLES) &&
            (s_ramp.f_count >= APP_ALC_RAMP_MIN_SAMPLES) &&
            env_ok;
    if (valid && s_band_state.band_index < APP_ALC_BAND_COUNT) {
        uint8_t b = s_band_state.band_index;

        s_band_k[b].k_ramp       = k_ramp;
        s_band_k[b].k_ramp_valid = true;
    }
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
    s_k.k_ref               = APP_ALC_K_SEED;
    s_k.k_valid             = false;
    s_k.k_ref_valid         = false;
    s_k.k_settle            = 0u;
    alc_k_window_reset();
    for (uint32_t idx = 0u; idx < APP_ALC_K_DELAY_BLOCKS; idx++) {
        s_delay.pow[idx] = 0.0f;
    }
    s_delay.pos             = 0u;
    s_measure.p_pred        = 0.0f;
    s_measure.iq_pow_pk     = 0.0f;
    s_measure.fwd_pep_w     = 0.0f;
    s_measure.fwd_avg_w     = 0.0f;
    s_measure.fwd_peak_w    = 0.0f;
    s_measure.ref_avg_w     = 0.0f;
    s_measure.iq_pow_avg    = 0.0f;
    s_measure.pred_pow_avg  = 0.0f;
    s_measure.gain_avg      = 1.0f;
    s_tx_ramp.tx_ramp        = 1.0f;
    s_tx_ramp.tx_ramp_active = false;
    s_bypass                 = false;
    s_tx_const_env           = false;
    alc_ramp_probe_reset(false);
    s_ramp.active            = false;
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
        s_band_k[idx].k_ramp       = 0.0f;
        s_band_k[idx].k_ramp_valid = false;
        s_band_k[idx].k_est        = 0.0f;
        s_band_k[idx].k_est_valid  = false;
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
        Drv_Fpga_SetTxGainQ15(0);
        Bsp_Irq_Restore(irq);
        return;
    }

    gain              = alc_total_gain();
    s_layers.gain_q15 = (uint32_t)gain;
    Drv_Fpga_SetTxGainQ15(gain);
    Bsp_Irq_Restore(irq);
}

/* Confidence of one K-window block: unity on a linear block, falling as the
 * block's output peak nears the PA non-linear region and as its instantaneous
 * transfer falls below the reference. Only the low side is weighted: saturation
 * lowers the transfer, while a high outlier is rare and harmless under the
 * energy weighting, and down-weighting the linear blocks relative to a stale
 * reference would stall convergence. For a constant envelope the peak is the
 * measured forward power; otherwise it is predicted from the exact IQ peak
 * (K * iq_pk * k_mod^2 * gain^2), because the detector's PEP path is low-pass
 * (~250-300 Hz) and under-reads fast envelope peaks. k_ref = 0 disables the
 * transfer term. */
static float alc_k_block_weight(float k_inst, float out_peak_w, float k_ref) {
    float w_p;
    float w_k = 1.0f;
    float x   = out_peak_w / BOARD_TX_MAX_POWER_W;

    if (x >= APP_ALC_K_PEP_HI_RATIO) {
        w_p = 0.0f;
    } else if (x > 1.0f) {
        w_p = (APP_ALC_K_PEP_HI_RATIO - x) / (APP_ALC_K_PEP_HI_RATIO - 1.0f);
    } else {
        w_p = 1.0f;
    }
    if (k_ref > 0.0f && k_inst > 0.0f) {
        float lo = (1.0f - APP_ALC_K_DEV0) * k_ref;

        if (k_inst < lo) {
            w_k = k_inst / lo;
        }
    }
    return w_p * w_k;
}

void App_Alc_Update(float fwd_peak_w, float fwd_pep_w, float fwd_avg_w,
                    float ref_fast_w, float ref_avg_w, uint16_t ext_alc_raw) {
    uint32_t fwd_peak_mw;
    uint32_t ref_fast_mw;
    uint32_t fast_limit_mw;
    uint32_t ext_raw;
    float    ext_corr;
    int32_t  gain;
    bool     ramp_active;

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
        Drv_Fpga_SetTxGainQ15(0);
        return;
    }

    s_measure.fwd_pep_w = fwd_pep_w;
    s_measure.fwd_avg_w = fwd_avg_w;
    s_measure.fwd_peak_w = fwd_peak_w;
    s_measure.ref_avg_w = ref_avg_w;

    ramp_active = s_tx_ramp.tx_ramp_active;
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

    /* Soft-start ramp probe: the gain ramp only excites the PA. The probe fits
     * the drive ramp and tracks the forward mid-rise rate on its own window
     * (onset detected from fwd); K_ramp is the squared ratio. The detector's
     * low-pass rounds the forward rise, so the mid-rise rate, not the average,
     * carries the transfer. Tune and bypass are excluded. */
    if (s_ramp.active && !s_tune.active) {
        s_ramp.elapsed++;

        if (ramp_active && s_measure.iq_pow_pk > 0.0f &&
            s_ramp.d_count < APP_ALC_TX_RAMP_STEPS) {
            float k_mod    = s_setpoint.k_mod;
            float gain_amp = (float)s_layers.gain_q15 / (float)APP_ALC_Q15_ONE;
            float a_drive  = sqrtf(s_measure.iq_pow_pk * k_mod * k_mod) * gain_amp;
            float x        = (float)s_ramp.d_count;

            s_ramp.d_sx  += x;
            s_ramp.d_sy  += a_drive;
            s_ramp.d_sxx += x * x;
            s_ramp.d_sxy += x * a_drive;
            s_ramp.d_count++;
        }

        if (!s_ramp.rise_started) {
            if (fwd_peak_w >= APP_ALC_K_MIN_FWD_W) {
                s_ramp.rise_started = true;
                s_ramp.a_fwd_prev   = sqrtf(fwd_peak_w);
            }
        }
        if (s_ramp.rise_started && s_ramp.f_count < APP_ALC_TX_RAMP_STEPS) {
            float a_fwd = sqrtf(fwd_peak_w);
            float da    = a_fwd - s_ramp.a_fwd_prev;

            s_ramp.f_rate += APP_ALC_RAMP_RATE_ALPHA * (da - s_ramp.f_rate);
            if (s_ramp.f_rate > s_ramp.f_rate_max) {
                s_ramp.f_rate_max = s_ramp.f_rate;
            }
            s_ramp.a_fwd_prev = a_fwd;
            s_ramp.f_count++;
        }

        if (!s_ramp.iq_seeded) {
            if (s_measure.iq_pow_pk > APP_ALC_MIN_IQ_POW) {
                s_ramp.iq_min    = s_measure.iq_pow_pk;
                s_ramp.iq_max    = s_measure.iq_pow_pk;
                s_ramp.iq_seeded = true;
            }
        } else {
            if (s_measure.iq_pow_pk < s_ramp.iq_min) {
                s_ramp.iq_min = s_measure.iq_pow_pk;
            }
            if (s_measure.iq_pow_pk > s_ramp.iq_max) {
                s_ramp.iq_max = s_measure.iq_pow_pk;
            }
        }

        if (s_ramp.f_count >= APP_ALC_TX_RAMP_STEPS ||
            s_ramp.elapsed >= APP_ALC_RAMP_MAX_SCANS) {
            alc_ramp_probe_finalize();
        }
    }

    Drv_Fpga_SetTxGainQ15(gain);
}

void App_Alc_NotifyTxStart(void) {
    uint32_t irq;
    bool     const_env = alc_ramp_mode_const_env(App_RadioState_GetTxMode());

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
    s_tx_const_env           = const_env;
    alc_ramp_probe_reset(const_env);
    /* Apply the recalled band's slow trim at once so the soft-start ramp starts
     * from the correct working point (no post-ramp jump on a band change). */
    s_layers.g_slow_q15 = (int32_t)(alc_g_slow_target(s_setpoint.k_mod) *
                                    (float)APP_ALC_Q15_ONE + 0.5f);
    s_counters.fast_hold           = 0u;
    s_counters.swr_hold            = 0u;
    s_counters.swr_attack_cooldown = 0u;
    s_layers.gain_q15              = 0u;
    Drv_Fpga_SetTxGainQ15(0);
    Bsp_Irq_Restore(irq);
}

void App_Alc_NotifyTxStop(void) {
    uint32_t irq;

    irq = Bsp_Irq_Save();
    if (s_ramp.active) {
        alc_ramp_probe_finalize();
    }
    s_tx_ramp.tx_ramp        = 1.0f;
    s_tx_ramp.tx_ramp_active = false;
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

    /* The learned transfer is kept per band: save the band being left, load the
     * new band's cached value so the working point is correct at once instead of
     * re-converging through the avg window. A probe that is still running is
     * closed under the old band; it must not carry its samples into the new one.
     * Only the per-transmission transients are reset. */
    if (s_ramp.active) {
        alc_ramp_probe_finalize();
    }
    alc_band_k_store();
    s_band_state.band_index  = band;
    s_band_state.band_valid  = true;
    s_band_state.level_scale = Sdr_Db2Lin(s_band[band].level_db);
    alc_band_k_recall(band);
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
    float    k_ref;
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

    /* Input-to-output transfer K, a weighted power ratio integrated over the same
     * window on both sides, so a modulated envelope does not bias it. Only blocks
     * whose fwd clears the detector floor are accumulated, each scaled by its
     * confidence (alc_k_block_weight): saturating envelope peaks and anomalous
     * blocks are down-weighted instead of excluded. The applied drive is already
     * in pred_pow_dly, so every gain layer is accounted for. */
    /* The weight reference is an asymmetric tracker: a real transfer increase is
     * followed quickly, a decrease slowly, so compressed blocks cannot drag the
     * reference down. Until the first measured block it falls back to the band's
     * ramp estimate. */
    k_ref = alc_k_ref_get();

    if (s_k.k_settle != 0u) {
        s_k.k_settle--;
    }
    if (!s_tune.active && k_mod > 0.0f && pred_pow_dly > 0.0f &&
        s_k.k_settle == 0u && fwd >= APP_ALC_K_MIN_FWD_W) {
        float k_inst   = fwd / pred_pow_dly;
        float pred_pk  = iq_pow_pk * k_mod * k_mod * gain * gain;
        float out_peak = s_tx_const_env
                             ? s_measure.fwd_peak_w
                             : k_ref * pred_pk;
        float w        = alc_k_block_weight(k_inst, out_peak, k_ref);

        s_k.k_inst   = k_inst;
        s_k.win.num  = APP_ALC_K_WIN_DECAY * s_k.win.num  + w * fwd;
        s_k.win.den  = APP_ALC_K_WIN_DECAY * s_k.win.den  + w * pred_pow_dly;
        s_k.win.wsum = APP_ALC_K_WIN_DECAY * s_k.win.wsum + w;
        s_k.win.count = APP_ALC_K_WIN_DECAY * s_k.win.count + 1.0f;
        alc_k_ref_track(k_inst);
        /* The weight threshold only gates the first publication; afterwards the
         * window keeps following even when a down-weighted signal leaves the
         * accumulated weight below it. */
        if (s_k.win.den > 0.0f &&
            (s_k.k_valid || s_k.win.wsum >= APP_ALC_K_WIN_TRUST)) {
            s_k.k_est   = s_k.win.num / s_k.win.den;
            s_k.k_valid = true;
            if (s_band_state.band_index < APP_ALC_BAND_COUNT) {
                s_band_k[s_band_state.band_index].k_est       = s_k.k_est;
                s_band_k[s_band_state.band_index].k_est_valid = true;
            }
        }
    }

    /* g_slow is the residual trim (calibration error, temperature), independent of
     * setpoint and input level: a transfer above nominal is attenuated and a
     * lower one is boosted up to the cap. g_fast caps the instantaneous block
     * peak at APP_ALC_FF_LIMIT_RATIO of the setpoint through the same model. Both
     * are frozen while the soft-start ramp runs. */
    if (!s_tx_ramp.tx_ramp_active) {
        g_slow = alc_g_slow_target(k_mod);
        g_fast = 1.0f;
        if (s_k.k_est > 0.0f && k_mod > 0.0f) {
            if (iq_pow_pk > APP_ALC_MIN_IQ_POW && target_w > 0.0f) {
                float denom = s_k.k_est * iq_pow_pk * k_mod * k_mod;

                if (denom > 0.0f) {
                    g_fast = sqrtf(APP_ALC_FF_LIMIT_RATIO * target_w / denom);
                }
            }
        }
        /* Slew-limit the slow trim so a band recall or a large level correction
         * does not step the applied gain (0.115129 = ln(10)/20 converts dB to a
         * linear ratio). */
        {
            float g_step = 1.0f +
                APP_ALC_G_SLOW_SLEW_DB_PER_S * dt * 0.11512925f;
            float g_prev = (float)s_layers.g_slow_q15 / (float)APP_ALC_Q15_ONE;

            if (g_slow > g_prev * g_step) {
                g_slow = g_prev * g_step;
            } else if (g_slow < g_prev / g_step) {
                g_slow = g_prev / g_step;
            }
        }
        if (!(g_fast > 0.0f)) {
            g_fast = 0.0f;
        } else if (g_fast > 1.0f) {
            g_fast = 1.0f;
        }
        s_layers.g_slow_q15 = (int32_t)(g_slow * (float)APP_ALC_Q15_ONE + 0.5f);
        s_layers.g_fast_q15 = (int32_t)(g_fast * (float)APP_ALC_Q15_ONE + 0.5f);
    }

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
    out->k_win          = (s_k.win.den > 0.0f)
                              ? s_k.win.num / s_k.win.den
                              : 0.0f;
    out->k_win_blocks   = (uint32_t)s_k.win.count;
    out->k_valid        = s_k.k_valid;
    out->p_pred         = s_measure.p_pred;
    out->tx_ramp        = s_tx_ramp.tx_ramp;
    out->k_ramp         = (s_band_state.band_index < APP_ALC_BAND_COUNT)
                              ? s_band_k[s_band_state.band_index].k_ramp
                              : 0.0f;
    out->ramp_active    = s_ramp.active;
    out->ramp_const_env = s_ramp.const_env;
    out->fast_attacks   = s_counters.fast_attacks;
    out->swr_attacks    = s_counters.swr_attacks;
    out->active_layer   = s_layers.active_layer;
    out->slow_blocks    = s_counters.slow_blocks;
    out->fast_blocks    = s_counters.fast_blocks;
    Bsp_Irq_RestoreLow(irq);

    /* log10f is not cheap: keep it outside the IRQ-locked section. */
    out->level = alc_level_from_gain((uint32_t)out->gain_q15);
}
