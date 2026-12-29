#include "sdr_cessb.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include <arm_math.h>

#include "app_event.h"
#include "bsp_irq.h"
#include "bsp_log.h"
#include "drv_codec.h"
#include "sdr_cessb_filters.h"
#include "sdr_config.h"

#define LOG_TAG "app.sdr.cessb"

#define SDR_CESSB_NUM_TAPS  SDR_CESSB_FILTER_NUM_TAPS
#define SDR_CESSB_DELAY     ((SDR_CESSB_FILTER_NUM_TAPS - 1u) / 2u)
#define SDR_CESSB_BLOCK_SIZE (DRV_CODEC_BLOCK_FRAMES / 4u)

/* Overshoot-controller slope: higher values suppress the stage-1 peak more at
 * the cost of in-band distortion. */
#define SDR_CESSB_OVERSHOOT_K 2.0f

#define SDR_CESSB_DEFAULT_LEVEL_DB 0.0f
#define SDR_CESSB_MIN_LEVEL_DB     0.0f
#define SDR_CESSB_MAX_LEVEL_DB     6.0f

/* Sustained-peak limiter in front of stage 1.  The correction filters pass the
 * clipping products that fall inside the passband, so a signal that keeps
 * stage 1 clipping fills the gaps in its own spectrum.  The limiter tracks the
 * peak across syllables and caps the drive so that a sustained peak stays at
 * SDR_CESSB_DRIVE_LIMIT.  Shorter peaks still reach the clipper.
 *
 * Speech and noise both peak at full scale, so the peak alone cannot tell them
 * apart.  The RMS of a 40 ms window can: at line-in level noise stays above
 * 0.40, while speech does so for 400 ms at most.  So once per transmission,
 * after eight loud windows in a row (320 ms), the tracker rises in 15 ms
 * instead of 0.75 s.  Speech gets there only at the end of a long syllable.
 *
 * Limits from 0.92 to 0.97 pass tests/test_tx_splatter.py and
 * tests/test_cessb_notch.py.  At 0.90 noise loses too much of its crest
 * reduction, at 0.98 too much is left in the notch. */
#define SDR_CESSB_DRIVE_LIMIT      0.95f
#define SDR_CESSB_PEAK_SAMPLES     (SDR_CESSB_RATE_HZ * 40u / 1000u)
#define SDR_CESSB_LOUD_WINDOWS     8u
#define SDR_CESSB_LOUD_RMS         0.40f
#define SDR_CESSB_RISE_ALPHA       (1.0f / (SDR_CESSB_RATE_HZ * 0.75f))
#define SDR_CESSB_FALL_ALPHA       (1.0f / (SDR_CESSB_RATE_HZ * 0.1f))
#define SDR_CESSB_CATCH_ALPHA      (1.0f / (SDR_CESSB_RATE_HZ * 0.015f))

_Static_assert((SDR_CESSB_NUM_TAPS & 1u) == 1u, "taps must be odd");
_Static_assert(SDR_CESSB_DELAY * 2u + 1u == SDR_CESSB_NUM_TAPS,
               "delay must match the FIR group delay");
_Static_assert(DRV_CODEC_BLOCK_FRAMES % 4u == 0u,
               "12 kHz block must divide the codec block");

typedef struct {
    arm_fir_instance_f32 fir1_i;
    arm_fir_instance_f32 fir1_q;
    arm_fir_instance_f32 fir2_i;
    arm_fir_instance_f32 fir2_q;
    const float32_t     *coeffs1_req;
    const float32_t     *coeffs2_req;
    float                state1_i[SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u];
    float                state1_q[SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u];
    float                state2_i[SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u];
    float                state2_q[SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u];
    volatile bool        band_pending;
    volatile bool        bypass_req;
    bool                 bypass;
    float                band_cos_req;
    float                band_sin_req;
    float                band_cos;
    float                band_sin;
    volatile bool        reset_pending; /* task sets, block boundary applies */
    SdrModulation        tx_mode;
    Sdr_Nco              nco;
    float                dly1_i[SDR_CESSB_DELAY];
    float                dly1_q[SDR_CESSB_DELAY];
    float                dly2_i[SDR_CESSB_DELAY];
    float                dly2_q[SDR_CESSB_DELAY];
    uint32_t             dly1_n;
    uint32_t             dly2_n;
    float                s1_prev_i;
    float                s1_prev_q;
    float                env_prev2;
    float                env_prev1;
    float                peak_sq;        /* sustained-peak limiter */
    float                sum_sq;
    uint32_t             peak_count;
    uint32_t             loud_windows;
    float                last_peak;
    float                sustained_peak;
    bool                 catching;
    bool                 caught;
    float                power_up;
    bool                 on;
    bool                 params_pending;
    bool                 on_req;
    float                level_req;
} SdrCessb;

/* Per-sample scratch for one processed block. */
typedef struct {
    float corr_i[SDR_CESSB_BLOCK_SIZE];
    float corr_q[SDR_CESSB_BLOCK_SIZE];
    float fir_i[SDR_CESSB_BLOCK_SIZE];
    float fir_q[SDR_CESSB_BLOCK_SIZE];
    float out_i[SDR_CESSB_BLOCK_SIZE];
    float out_q[SDR_CESSB_BLOCK_SIZE];
} SdrCessbBlock;

static SdrCessb      s_cessb;
static SdrCessbBlock s_block __attribute__((aligned(32)));

static uint32_t cessb_row(uint32_t width_hz, bool *bypass)
{
    uint32_t w = width_hz;
    uint32_t row;

    if (w < SDR_CESSB_FILTER_MIN_WIDTH_HZ) {
        *bypass = true;                     /* correction would exceed the band */
        return 0u;
    }
    *bypass = false;
    if (w > SDR_CESSB_FILTER_MAX_WIDTH_HZ) {
        w = SDR_CESSB_FILTER_MAX_WIDTH_HZ;  /* narrower than the band: safe */
    }

    /* Integer division rounds down, so the chosen row's stopband edge
     * W_tab/2 never exceeds the requested W_req/2. Rounding up would put the
     * correction shelf outside the passband. */
    row = (w - SDR_CESSB_FILTER_MIN_WIDTH_HZ) / SDR_CESSB_FILTER_WIDTH_STEP_HZ;
    if (row >= SDR_CESSB_FILTER_ROWS) {
        row = SDR_CESSB_FILTER_ROWS - 1u;
    }
    return row;
}

static uint32_t cessb_next_row(uint32_t row)
{
    return (row + 1u < SDR_CESSB_FILTER_ROWS) ? row + 1u
                                              : SDR_CESSB_FILTER_ROWS - 1u;
}

static bool cessb_band_shift(uint32_t low_hz, uint32_t high_hz, float *shift_hz)
{
    if (high_hz <= low_hz || high_hz >= SDR_CESSB_RATE_HZ / 2u) {
        return false;
    }
    *shift_hz = 0.5f * ((float)low_hz + (float)high_hz);
    return true;
}

static void cessb_reset(void)
{
    SdrCessb *c = &s_cessb;
    uint32_t  state_len = SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u;

    c->dly1_n = 0u;
    c->dly2_n = 0u;
    Sdr_Nco_Init(&c->nco);
    arm_fill_f32(0.0f, c->state1_i, state_len);
    arm_fill_f32(0.0f, c->state1_q, state_len);
    arm_fill_f32(0.0f, c->state2_i, state_len);
    arm_fill_f32(0.0f, c->state2_q, state_len);
    arm_fill_f32(0.0f, c->dly1_i, SDR_CESSB_DELAY);
    arm_fill_f32(0.0f, c->dly1_q, SDR_CESSB_DELAY);
    arm_fill_f32(0.0f, c->dly2_i, SDR_CESSB_DELAY);
    arm_fill_f32(0.0f, c->dly2_q, SDR_CESSB_DELAY);
    c->s1_prev_i = 0.0f;
    c->s1_prev_q = 0.0f;
    c->env_prev2 = 0.0f;
    c->env_prev1 = 0.0f;
    c->peak_sq        = 0.0f;
    c->sum_sq         = 0.0f;
    c->peak_count     = 0u;
    c->loud_windows   = 0u;
    c->last_peak      = 0.0f;
    c->sustained_peak = 0.0f;
    c->catching       = false;
    c->caught         = false;
}

/* Runs in the main loop; the latch is consumed at the next block boundary. */
static void on_tx_cfg(const SdrTxCfg *cfg, void *user)
{
    SdrCessb *c = &s_cessb;
    uint32_t  key;

    (void)user;
    if (cfg->tx_mode == c->tx_mode) {
        return;
    }
    key = Bsp_Irq_SaveAudio();
    c->tx_mode       = cfg->tx_mode;
    c->reset_pending = true;
    Bsp_Irq_RestoreAudio(key);
}

/* Runs in the main loop; the latch is consumed at the next block boundary. */
static void on_rx_tx(const AppEventRxTxEvent *evt, void *user)
{
    SdrCessb *c = &s_cessb;
    uint32_t  key;

    (void)user;
    if (evt->mode == APP_RADIO_MODE_TX) {
        return;
    }
    key = Bsp_Irq_SaveAudio();
    c->reset_pending = true;
    Bsp_Irq_RestoreAudio(key);
}

void Sdr_Cessb_Init(uint32_t low_hz, uint32_t high_hz)
{
    SdrCessb *c = &s_cessb;
    float shift_hz;
    float d;
    uint32_t width_hz;
    uint32_t row;
    uint32_t row2;
    bool bypass;

    c->band_pending   = false;
    c->bypass_req     = false;
    c->reset_pending  = false;
    c->tx_mode        = SDR_MOD_WFM; /* not an SSB mode: first config resets */
    c->on             = true;
    c->on_req         = true;
    c->params_pending = false;
    c->level_req      = SDR_CESSB_DEFAULT_LEVEL_DB;
    c->power_up       = Sdr_Db2Lin(SDR_CESSB_DEFAULT_LEVEL_DB);
    Sdr_Nco_Init(&c->nco);

    if (!cessb_band_shift(low_hz, high_hz, &shift_hz)) {
        /* Defensive: keep the module usable with a nominal SSB passband. */
        LOG_ERROR("init band invalid (%u..%u Hz)",
                  (unsigned)low_hz, (unsigned)high_hz);
        low_hz   = 300u;
        high_hz  = 3000u;
        shift_hz = 1650.0f;
    }

    width_hz = high_hz - low_hz;
    row      = cessb_row(width_hz, &bypass);
    row2     = cessb_next_row(row);
    c->coeffs1_req = sdr_cessb_coeffs[row];
    c->coeffs2_req = sdr_cessb_coeffs[row2];
    c->bypass      = bypass;
    c->bypass_req  = bypass;

    d = 2.0f * (float)M_PI * shift_hz / (float)SDR_CESSB_RATE_HZ;
    c->band_cos     = cosf(d);
    c->band_sin     = sinf(d);
    c->band_cos_req = c->band_cos;
    c->band_sin_req = c->band_sin;

    arm_fir_init_f32(&c->fir1_i, SDR_CESSB_NUM_TAPS, c->coeffs1_req,
                     c->state1_i, SDR_CESSB_BLOCK_SIZE);
    arm_fir_init_f32(&c->fir1_q, SDR_CESSB_NUM_TAPS, c->coeffs1_req,
                     c->state1_q, SDR_CESSB_BLOCK_SIZE);
    arm_fir_init_f32(&c->fir2_i, SDR_CESSB_NUM_TAPS, c->coeffs2_req,
                     c->state2_i, SDR_CESSB_BLOCK_SIZE);
    arm_fir_init_f32(&c->fir2_q, SDR_CESSB_NUM_TAPS, c->coeffs2_req,
                     c->state2_q, SDR_CESSB_BLOCK_SIZE);
    cessb_reset();

    if (App_Event_SubscribeTxCfg(on_tx_cfg, 0)) {
        LOG_ERROR("subscribe tx cfg failed");
    }
    if (App_Event_SubscribeRxTx(on_rx_tx, 0)) {
        LOG_ERROR("subscribe rx tx failed");
    }

    LOG_INFO("init %u..%u Hz, level %.1f dB, rows %u/%u, K %.1f, %u taps%s",
             (unsigned)low_hz, (unsigned)high_hz,
             (double)SDR_CESSB_DEFAULT_LEVEL_DB, (unsigned)row,
             (unsigned)row2, (double)SDR_CESSB_OVERSHOOT_K,
             (unsigned)SDR_CESSB_NUM_TAPS, bypass ? ", bypass" : "");
}

void Sdr_Cessb_SetParams(bool on, float level_db)
{
    SdrCessb *c = &s_cessb;
    uint32_t  key;

    if (level_db < SDR_CESSB_MIN_LEVEL_DB) {
        level_db = SDR_CESSB_MIN_LEVEL_DB;
    } else if (level_db > SDR_CESSB_MAX_LEVEL_DB) {
        level_db = SDR_CESSB_MAX_LEVEL_DB;
    }

    key = Bsp_Irq_SaveAudio();
    c->on_req         = on;
    c->level_req      = level_db;
    c->params_pending = true;
    Bsp_Irq_RestoreAudio(key);
}

void Sdr_Cessb_SetBand(uint32_t low_hz, uint32_t high_hz)
{
    SdrCessb *c = &s_cessb;
    float shift_hz;
    float d;
    float band_cos;
    float band_sin;
    bool bypass;
    bool was_bypass;
    uint32_t key;
    uint32_t row;
    uint32_t row2;

    if (!cessb_band_shift(low_hz, high_hz, &shift_hz)) {
        LOG_WARN("band %u..%u Hz ignored", (unsigned)low_hz, (unsigned)high_hz);
        return;
    }

    row  = cessb_row(high_hz - low_hz, &bypass);
    row2 = cessb_next_row(row);
    d    = 2.0f * (float)M_PI * shift_hz / (float)SDR_CESSB_RATE_HZ;
    band_cos = cosf(d);
    band_sin = sinf(d);

    was_bypass = c->bypass_req;
    key = Bsp_Irq_SaveAudio();
    c->coeffs1_req   = sdr_cessb_coeffs[row];
    c->coeffs2_req   = sdr_cessb_coeffs[row2];
    c->band_cos_req  = band_cos;
    c->band_sin_req  = band_sin;
    c->bypass_req    = bypass;
    c->band_pending  = true;
    Bsp_Irq_RestoreAudio(key);

    if (bypass && !was_bypass) {
        LOG_WARN("width %u Hz below %u Hz, correction bypassed",
                 (unsigned)(high_hz - low_hz),
                 (unsigned)SDR_CESSB_FILTER_MIN_WIDTH_HZ);
    }
}

static void cessb_apply_pending(void)
{
    SdrCessb *c = &s_cessb;

    if (c->reset_pending) {
        c->reset_pending = false;
        cessb_reset();
    }

    if (c->params_pending) {
        bool was_on = c->on;

        c->on             = c->on_req;
        c->power_up       = Sdr_Db2Lin(c->level_req);
        c->params_pending = false;
        if (!was_on && c->on) {
            cessb_reset();
        }
    }

    if (c->band_pending) {
        c->band_pending   = false;
        c->bypass         = c->bypass_req;
        c->fir1_i.pCoeffs = c->coeffs1_req;
        c->fir1_q.pCoeffs = c->coeffs1_req;
        c->fir2_i.pCoeffs = c->coeffs2_req;
        c->fir2_q.pCoeffs = c->coeffs2_req;
        c->band_cos       = c->band_cos_req;
        c->band_sin       = c->band_sin_req;
        cessb_reset();
    }
}

/* Drive for one modulator sample: the level setting, or less while the
 * sustained peak would exceed SDR_CESSB_DRIVE_LIMIT.  It moves per sample: a
 * step here would not be band-limited by the correction filters. */
static float cessb_drive(float i, float q)
{
    SdrCessb *c     = &s_cessb;
    float     power = i * i + q * q;
    float     alpha = SDR_CESSB_FALL_ALPHA;

    if (power > c->peak_sq) {
        c->peak_sq = power;
    }
    c->sum_sq += power;
    if (++c->peak_count == SDR_CESSB_PEAK_SAMPLES) {
        float rms = sqrtf(c->sum_sq / (float)SDR_CESSB_PEAK_SAMPLES);

        c->last_peak  = sqrtf(c->peak_sq);
        c->peak_sq    = 0.0f;
        c->sum_sq     = 0.0f;
        c->peak_count = 0u;
        if (!c->caught) {
            c->loud_windows = (rms >= SDR_CESSB_LOUD_RMS) ? c->loud_windows + 1u
                                                          : 0u;
            if (c->loud_windows >= SDR_CESSB_LOUD_WINDOWS) {
                c->caught   = true;
                c->catching = true;
            }
        }
    }

    if (c->catching && c->sustained_peak >= c->last_peak * 0.98f) {
        c->catching = false;
    }
    if (c->last_peak > c->sustained_peak) {
        alpha = c->catching ? SDR_CESSB_CATCH_ALPHA : SDR_CESSB_RISE_ALPHA;
    }
    c->sustained_peak += alpha * (c->last_peak - c->sustained_peak);

    if (c->sustained_peak * c->power_up > SDR_CESSB_DRIVE_LIMIT) {
        return SDR_CESSB_DRIVE_LIMIT / c->sustained_peak;
    }
    return c->power_up;
}

static void cessb_stage1_block(float *i, float *q, uint32_t n)
{
    SdrCessb      *c = &s_cessb;
    SdrCessbBlock *b = &s_block;

    for (uint32_t k = 0; k < n; ++k) {
        float wi = i[k];
        float wq = q[k];
        float mag;
        float scale;

        b->out_i[k] = c->dly1_i[c->dly1_n];
        b->out_q[k] = c->dly1_q[c->dly1_n];
        c->dly1_i[c->dly1_n] = wi;
        c->dly1_q[c->dly1_n] = wq;
        if (++c->dly1_n >= SDR_CESSB_DELAY) {
            c->dly1_n = 0u;
        }

        mag   = sqrtf(wi * wi + wq * wq);
        scale = (mag > 1.0f) ? 1.0f / mag : 1.0f;
        b->corr_i[k] = wi * scale - wi;
        b->corr_q[k] = wq * scale - wq;
    }

    arm_fir_f32(&c->fir1_i, b->corr_i, b->fir_i, n);
    arm_fir_f32(&c->fir1_q, b->corr_q, b->fir_q, n);
#ifdef SDR_CESSB_HOST_NO_CORRECTION
    /* Set only by tests/Makefile (tx_chain_harness_nocorr), never by the
     * firmware build: same drive and delay, without the correction. */
    arm_fill_f32(0.0f, b->fir_i, n);
    arm_fill_f32(0.0f, b->fir_q, n);
#endif

    for (uint32_t k = 0; k < n; ++k) {
        b->out_i[k] += b->fir_i[k];
        b->out_q[k] += b->fir_q[k];
    }
}

static void cessb_stage2_block(float *i, float *q, uint32_t n)
{
    SdrCessb      *c = &s_cessb;
    SdrCessbBlock *b = &s_block;

    for (uint32_t k = 0; k < n; ++k) {
        float s1_i = b->out_i[k];
        float s1_q = b->out_q[k];
        float env_cur = sqrtf(s1_i * s1_i + s1_q * s1_q);
        float stretched = c->env_prev2 > c->env_prev1 ? c->env_prev2
                                                       : c->env_prev1;
        float zi = c->s1_prev_i;
        float zq = c->s1_prev_q;
        float inv_div = 1.0f;

        if (env_cur > stretched) {
            stretched = env_cur;
        }
        if (stretched > 1.0f) {
            inv_div = 1.0f / (1.0f +
                              SDR_CESSB_OVERSHOOT_K * (stretched - 1.0f));
        }

        b->corr_i[k] = zi * inv_div - zi;
        b->corr_q[k] = zq * inv_div - zq;

        b->out_i[k] = c->dly2_i[c->dly2_n];
        b->out_q[k] = c->dly2_q[c->dly2_n];
        c->dly2_i[c->dly2_n] = zi;
        c->dly2_q[c->dly2_n] = zq;
        if (++c->dly2_n >= SDR_CESSB_DELAY) {
            c->dly2_n = 0u;
        }

        c->s1_prev_i = s1_i;
        c->s1_prev_q = s1_q;
        c->env_prev2 = c->env_prev1;
        c->env_prev1 = env_cur;
    }

    arm_fir_f32(&c->fir2_i, b->corr_i, b->fir_i, n);
    arm_fir_f32(&c->fir2_q, b->corr_q, b->fir_q, n);
#ifdef SDR_CESSB_HOST_NO_CORRECTION
    /* Host test only, as in stage 1. */
    arm_fill_f32(0.0f, b->fir_i, n);
    arm_fill_f32(0.0f, b->fir_q, n);
#endif

    for (uint32_t k = 0; k < n; ++k) {
        i[k] = b->out_i[k] + b->fir_i[k];
        q[k] = b->out_q[k] + b->fir_q[k];
    }
}

static void cessb_process_block(float *i, float *q, uint32_t n)
{
    cessb_stage1_block(i, q, n);
    cessb_stage2_block(i, q, n);
}

void Sdr_Cessb_Process(Sdr_IQ_Data *iq, bool lower)
{
    SdrCessb *c = &s_cessb;
    Sdr_Nco   out_nco;

    cessb_apply_pending();
    if (!c->on || c->bypass ||
        iq == 0 || iq->i == 0 || iq->q == 0 || iq->size == 0u) {
        return;
    }

    Sdr_Nco_SetStep(&c->nco, c->band_cos,
                    lower ? c->band_sin : -c->band_sin);
    out_nco = c->nco;

    for (uint32_t n = 0; n < iq->size; ++n) {
        float re = c->nco.real;
        float im = c->nco.imag;
        float zi = iq->i[n];
        float zq = iq->q[n];
        float drive = cessb_drive(zi, zq);

        iq->i[n] = (zi * re - zq * im) * drive;
        iq->q[n] = (zi * im + zq * re) * drive;
        Sdr_Nco_Step(&c->nco);
    }

    for (uint32_t off = 0; off < iq->size; off += SDR_CESSB_BLOCK_SIZE) {
        uint32_t n = iq->size - off;

        if (n > SDR_CESSB_BLOCK_SIZE) {
            n = SDR_CESSB_BLOCK_SIZE;
        }
        cessb_process_block(iq->i + off, iq->q + off, n);
    }

    for (uint32_t n = 0; n < iq->size; ++n) {
        float re = out_nco.real;
        float im = out_nco.imag;
        float oi = iq->i[n];
        float oq = iq->q[n];

        iq->i[n] = oi * re + oq * im;
        iq->q[n] = oq * re - oi * im;
        Sdr_Nco_Step(&out_nco);
    }
}
