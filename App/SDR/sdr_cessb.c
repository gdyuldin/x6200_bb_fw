#include "sdr_cessb.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include <arm_math.h>

#include "app_event.h"
#include "bsp_irq.h"
#include "bsp_log.h"
#include "bsp_memory.h"
#include "drv_codec.h"
#include "sdr_cessb_filters.h"
#include "sdr_config.h"

#define LOG_TAG "app.sdr.cessb"

#define SDR_CESSB_NUM_TAPS  SDR_CESSB_FILTER_NUM_TAPS
#define SDR_CESSB_DELAY     ((SDR_CESSB_FILTER_NUM_TAPS - 1u) / 2u)
#define SDR_CESSB_BLOCK_SIZE (DRV_CODEC_BLOCK_FRAMES / 4u)

/* Clip thresholds of the correction passes, in dB relative to the modulator
 * unity amplitude.
 *
 * The correction is low-pass filtered, so each pass leaves an overshoot above
 * its threshold that grows with the overdrive.  Everything above the ALC
 * feed-forward ceiling (APP_ALC_FAST_LIMIT_PERCENT = 120 % of the setpoint
 * power, +0.79 dB in amplitude) is then limited again by the ALC, at 48 kHz
 * and after the last TX filter: its gain steps are not band-limited and land in
 * the adjacent channels.  The thresholds are therefore chosen so that the
 * output peak, overshoot included, stays under +0.79 dB for speech driven up
 * to 6 dB above the first threshold, with 0.3 dB or more to spare at the
 * levels a full-scale line input reaches.  The second pass clips what the
 * first one left; a single pass needs a threshold near -2.4 dB for the same
 * peak, which costs steady signals 2 dB of output.  Steady tones overshoot
 * less than speech and settle 0.5 to 1.5 dB under the ALC ceiling.
 * Checked by tests/test_tx_splatter.py. */
#define SDR_CESSB_PASSES    2u
static const float k_cessb_clip_db[SDR_CESSB_PASSES] = { -1.0f, -0.5f };

#define SDR_CESSB_DEFAULT_LEVEL_DB 2.0f
#define SDR_CESSB_MIN_LEVEL_DB     0.0f
#define SDR_CESSB_MAX_LEVEL_DB     6.0f

_Static_assert((SDR_CESSB_NUM_TAPS & 1u) == 1u, "taps must be odd");
_Static_assert(SDR_CESSB_DELAY * 2u + 1u == SDR_CESSB_NUM_TAPS,
               "delay must match the FIR group delay");
_Static_assert(DRV_CODEC_BLOCK_FRAMES % 4u == 0u,
               "12 kHz block must divide the codec block");

/* One clip-and-filter pass: the delay line that carries the signal the
 * filtered correction is added to, and the correction FIR pair. */
typedef struct {
    arm_fir_instance_f32 fir_i;
    arm_fir_instance_f32 fir_q;
    float                state_i[SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u];
    float                state_q[SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u];
    float                dly_i[SDR_CESSB_DELAY];
    float                dly_q[SDR_CESSB_DELAY];
    uint32_t             dly_n;
    float                clipping_th;
} SdrCessbPass;

typedef struct {
    SdrCessbPass         pass[SDR_CESSB_PASSES];
    const float32_t     *coeffs_req;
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
    float                power_up;
    bool                 on;
    bool                 params_pending;
    bool                 on_req;
    float                level_req;
} SdrCessb;

/* Per-sample scratch for one processed block. */
typedef struct {
    float cos_buf[SDR_CESSB_BLOCK_SIZE];
    float sin_buf[SDR_CESSB_BLOCK_SIZE];
    float corr_i[SDR_CESSB_BLOCK_SIZE];
    float corr_q[SDR_CESSB_BLOCK_SIZE];
    float fir_i[SDR_CESSB_BLOCK_SIZE];
    float fir_q[SDR_CESSB_BLOCK_SIZE];
    float out_i[SDR_CESSB_BLOCK_SIZE];
    float out_q[SDR_CESSB_BLOCK_SIZE];
} SdrCessbBlock;

static SdrCessb      s_cessb BSP_RAM_D1_BSS;
static SdrCessbBlock s_block BSP_RAM_D1_BSS_32;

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

    Sdr_Nco_Init(&c->nco);
    for (uint32_t n = 0; n < SDR_CESSB_PASSES; ++n) {
        SdrCessbPass *p = &c->pass[n];

        p->dly_n = 0u;
        arm_fill_f32(0.0f, p->dly_i, SDR_CESSB_DELAY);
        arm_fill_f32(0.0f, p->dly_q, SDR_CESSB_DELAY);
        arm_fill_f32(0.0f, p->state_i,
                     SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u);
        arm_fill_f32(0.0f, p->state_q,
                     SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u);
    }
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
    key = Bsp_Irq_SaveLow();
    c->tx_mode       = cfg->tx_mode;
    c->reset_pending = true;
    Bsp_Irq_RestoreLow(key);
}

/* Runs in the main loop.  The passes hold 2 * SDR_CESSB_DELAY samples
 * (10.7 ms) of the last transmission at full amplitude; drop them when TX
 * ends so they cannot leave at the next key-down. */
static void on_rx_tx(const AppEventRxTxEvent *evt, void *user)
{
    uint32_t key;

    (void)user;
    if (evt->mode == APP_RADIO_MODE_TX) {
        return;
    }
    key = Bsp_Irq_SaveLow();
    s_cessb.reset_pending = true;
    Bsp_Irq_RestoreLow(key);
}

void Sdr_Cessb_Init(uint32_t low_hz, uint32_t high_hz)
{
    SdrCessb *c = &s_cessb;
    float shift_hz;
    float d;
    uint32_t width_hz;
    uint32_t row;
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
    c->coeffs_req = sdr_cessb_coeffs[row];
    c->bypass     = bypass;
    c->bypass_req = bypass;

    d = 2.0f * (float)M_PI * shift_hz / (float)SDR_CESSB_RATE_HZ;
    c->band_cos     = cosf(d);
    c->band_sin     = sinf(d);
    c->band_cos_req = c->band_cos;
    c->band_sin_req = c->band_sin;

    for (uint32_t n = 0; n < SDR_CESSB_PASSES; ++n) {
        SdrCessbPass *p = &c->pass[n];

        p->clipping_th = Sdr_Db2Lin(k_cessb_clip_db[n]);
        arm_fir_init_f32(&p->fir_i, SDR_CESSB_NUM_TAPS, c->coeffs_req,
                         p->state_i, SDR_CESSB_BLOCK_SIZE);
        arm_fir_init_f32(&p->fir_q, SDR_CESSB_NUM_TAPS, c->coeffs_req,
                         p->state_q, SDR_CESSB_BLOCK_SIZE);
    }
    cessb_reset();

    if (App_Event_SubscribeTxCfg(on_tx_cfg, 0)) {
        LOG_ERROR("subscribe tx cfg failed");
    }
    if (App_Event_SubscribeRxTx(on_rx_tx, 0)) {
        LOG_ERROR("subscribe rx/tx failed");
    }

    LOG_INFO("init %u..%u Hz, level %.1f dB, row %u/%u, %u taps%s",
             (unsigned)low_hz, (unsigned)high_hz,
             (double)SDR_CESSB_DEFAULT_LEVEL_DB, (unsigned)row,
             (unsigned)SDR_CESSB_FILTER_ROWS, (unsigned)SDR_CESSB_NUM_TAPS,
             bypass ? ", bypass" : "");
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

    key = Bsp_Irq_SaveLow();
    c->on_req         = on;
    c->level_req      = level_db;
    c->params_pending = true;
    Bsp_Irq_RestoreLow(key);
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

    if (!cessb_band_shift(low_hz, high_hz, &shift_hz)) {
        LOG_WARN("band %u..%u Hz ignored", (unsigned)low_hz, (unsigned)high_hz);
        return;
    }

    row = cessb_row(high_hz - low_hz, &bypass);
    d   = 2.0f * (float)M_PI * shift_hz / (float)SDR_CESSB_RATE_HZ;
    band_cos = cosf(d);
    band_sin = sinf(d);

    was_bypass = c->bypass_req;
    key = Bsp_Irq_SaveLow();
    c->coeffs_req    = sdr_cessb_coeffs[row];
    c->band_cos_req  = band_cos;
    c->band_sin_req  = band_sin;
    c->bypass_req    = bypass;
    c->band_pending  = true;
    Bsp_Irq_RestoreLow(key);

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
        c->band_pending = false;
        c->bypass       = c->bypass_req;
        for (uint32_t n = 0; n < SDR_CESSB_PASSES; ++n) {
            c->pass[n].fir_i.pCoeffs = c->coeffs_req;
            c->pass[n].fir_q.pCoeffs = c->coeffs_req;
        }
        c->band_cos     = c->band_cos_req;
        c->band_sin     = c->band_sin_req;
        cessb_reset();
    }
}

/* One pass on the shifted, scaled signal in b->out_i/out_q, in place: clip the
 * magnitude, low-pass the clipping error and add it to the delayed signal. */
static void cessb_pass(SdrCessbPass *p, SdrCessbBlock *b, uint32_t n)
{
    for (uint32_t k = 0; k < n; ++k) {
        float wi = b->out_i[k];
        float wq = b->out_q[k];
        float mag;
        float scale;

        /* Delay line carries the signal the correction is added to. */
        b->out_i[k] = p->dly_i[p->dly_n];
        b->out_q[k] = p->dly_q[p->dly_n];
        p->dly_i[p->dly_n] = wi;
        p->dly_q[p->dly_n] = wq;
        if (++p->dly_n >= SDR_CESSB_DELAY) {
            p->dly_n = 0u;
        }

        mag   = sqrtf(wi * wi + wq * wq);
        scale = (mag > p->clipping_th) ? p->clipping_th / mag : 1.0f;
        b->corr_i[k] = wi * scale - wi;
        b->corr_q[k] = wq * scale - wq;
    }

    arm_fir_f32(&p->fir_i, b->corr_i, b->fir_i, n);
    arm_fir_f32(&p->fir_q, b->corr_q, b->fir_q, n);

    for (uint32_t k = 0; k < n; ++k) {
        b->out_i[k] += b->fir_i[k];
        b->out_q[k] += b->fir_q[k];
    }
}

static void cessb_process_block(float *i, float *q, uint32_t n)
{
    SdrCessb      *c = &s_cessb;
    SdrCessbBlock *b = &s_block;

    for (uint32_t k = 0; k < n; ++k) {
        float re = c->nco.real;
        float im = c->nco.imag;
        float zi = i[k];
        float zq = q[k];

        b->cos_buf[k] = re;
        b->sin_buf[k] = im;
        b->out_i[k]   = (zi * re - zq * im) * c->power_up;
        b->out_q[k]   = (zi * im + zq * re) * c->power_up;

        Sdr_Nco_Step(&c->nco);
    }

    for (uint32_t pass = 0; pass < SDR_CESSB_PASSES; ++pass) {
        cessb_pass(&c->pass[pass], b, n);
    }

    for (uint32_t k = 0; k < n; ++k) {
        float oi = b->out_i[k];
        float oq = b->out_q[k];
        float re = b->cos_buf[k];
        float im = b->sin_buf[k];

        i[k] = oi * re + oq * im;
        q[k] = oq * re - oi * im;
    }
}

void Sdr_Cessb_Process(Sdr_IQ_Data *iq, bool lower)
{
    cessb_apply_pending();
    if (!s_cessb.on || s_cessb.bypass ||
        iq == 0 || iq->i == 0 || iq->q == 0 || iq->size == 0u) {
        return;
    }

    Sdr_Nco_SetStep(&s_cessb.nco, s_cessb.band_cos,
                    lower ? s_cessb.band_sin : -s_cessb.band_sin);

    for (uint32_t off = 0; off < iq->size; off += SDR_CESSB_BLOCK_SIZE) {
        uint32_t n = iq->size - off;

        if (n > SDR_CESSB_BLOCK_SIZE) {
            n = SDR_CESSB_BLOCK_SIZE;
        }
        cessb_process_block(iq->i + off, iq->q + off, n);
    }
}