#include "sdr_cessb.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include <arm_math.h>

#include "bsp_irq.h"
#include "bsp_log.h"
#include "bsp_memory.h"
#include "drv_codec.h"

#define LOG_TAG "app.sdr.cessb"

#define SDR_CESSB_NUM_TAPS  101u
#define SDR_CESSB_DELAY     50u
#define SDR_CESSB_BLOCK_SIZE (DRV_CODEC_BLOCK_FRAMES / 4u)

/* Correction threshold above the modulator unity amplitude; higher levels push
 * more of the envelope into the correction path. */
#define SDR_CESSB_CLIP_DB   1.0f

#define SDR_CESSB_DEFAULT_LEVEL_DB 2.0f
#define SDR_CESSB_MIN_LEVEL_DB     0.0f
#define SDR_CESSB_MAX_LEVEL_DB     6.0f

_Static_assert((SDR_CESSB_NUM_TAPS & 1u) == 1u, "taps must be odd");
_Static_assert(SDR_CESSB_DELAY * 2u + 1u == SDR_CESSB_NUM_TAPS,
               "delay must match the FIR group delay");
_Static_assert(DRV_CODEC_BLOCK_FRAMES % 4u == 0u,
               "12 kHz block must divide the codec block");

typedef struct {
    arm_fir_instance_f32 fir_i;
    arm_fir_instance_f32 fir_q;
    float                coeffs[2][SDR_CESSB_NUM_TAPS];
    float                state_i[SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u];
    float                state_q[SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u];
    volatile uint32_t    active_id;
    volatile bool        busy;
    volatile bool        band_pending;
    float                band_cos_req;
    float                band_sin_req;
    float                band_cos;
    float                band_sin;
    Sdr_Nco              nco;
    float                dly_i[SDR_CESSB_DELAY];
    float                dly_q[SDR_CESSB_DELAY];
    uint32_t             dly_n;
    float                power_up;
    float                clipping_th;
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

static void cessb_design_lowpass(float *coeffs, uint32_t taps,
                                 float cutoff_hz, float fs_hz)
{
    const float mid = (float)(taps - 1u) * 0.5f;
    const float fc  = cutoff_hz / fs_hz;
    float sum = 0.0f;
    float scale;

    for (uint32_t k = 0; k < taps; ++k) {
        float x    = (float)k - mid;
        float sinc = (fabsf(x) < 1e-6f) ? 1.0f
                                        : sinf(2.0f * (float)M_PI * fc * x) /
                                          ((float)M_PI * x);
        float win  = 0.54f - 0.46f * cosf(2.0f * (float)M_PI * (float)k /
                                          (float)(taps - 1u));
        coeffs[k] = 2.0f * fc * sinc * win;
        sum += coeffs[k];
    }

    if (fabsf(sum) < 1e-9f) {
        return;
    }
    scale = 1.0f / sum;
    for (uint32_t k = 0; k < taps; ++k) {
        coeffs[k] *= scale;
    }
}

static bool cessb_compute_band(uint32_t low_hz, uint32_t high_hz,
                               float *cutoff_hz, float *shift_hz)
{
    if (high_hz <= low_hz || high_hz >= SDR_CESSB_RATE_HZ / 2u) {
        return false;
    }
    *cutoff_hz = (float)(high_hz - low_hz) * 0.5f;
    *shift_hz  = (float)low_hz + *cutoff_hz;
    return true;
}

static void cessb_reset(void)
{
    SdrCessb *c = &s_cessb;

    c->dly_n = 0u;
    arm_fill_f32(0.0f, c->dly_i, SDR_CESSB_DELAY);
    arm_fill_f32(0.0f, c->dly_q, SDR_CESSB_DELAY);
    arm_fill_f32(0.0f, c->state_i,
                 SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u);
    arm_fill_f32(0.0f, c->state_q,
                 SDR_CESSB_NUM_TAPS + SDR_CESSB_BLOCK_SIZE - 1u);
}

void Sdr_Cessb_Init(uint32_t low_hz, uint32_t high_hz)
{
    SdrCessb *c = &s_cessb;
    float cutoff_hz;
    float shift_hz;
    float d;

    c->active_id      = 0u;
    c->busy           = false;
    c->band_pending   = false;
    c->on             = true;
    c->on_req         = true;
    c->params_pending = false;
    c->level_req      = SDR_CESSB_DEFAULT_LEVEL_DB;
    c->power_up       = Sdr_Db2Lin(SDR_CESSB_DEFAULT_LEVEL_DB);
    c->clipping_th    = Sdr_Db2Lin(SDR_CESSB_CLIP_DB);
    Sdr_Nco_Init(&c->nco);

    if (!cessb_compute_band(low_hz, high_hz, &cutoff_hz, &shift_hz)) {
        /* Defensive: keep the module usable with a nominal SSB passband. */
        LOG_ERROR("init band invalid (%u..%u Hz)",
                  (unsigned)low_hz, (unsigned)high_hz);
        cutoff_hz = 1360.0f;
        shift_hz  = 1540.0f;
    }

    cessb_design_lowpass(c->coeffs[c->active_id], SDR_CESSB_NUM_TAPS,
                         cutoff_hz, (float)SDR_CESSB_RATE_HZ);
    d = 2.0f * (float)M_PI * shift_hz / (float)SDR_CESSB_RATE_HZ;
    c->band_cos = cosf(d);
    c->band_sin = sinf(d);

    arm_fir_init_f32(&c->fir_i, SDR_CESSB_NUM_TAPS, c->coeffs[c->active_id],
                     c->state_i, SDR_CESSB_BLOCK_SIZE);
    arm_fir_init_f32(&c->fir_q, SDR_CESSB_NUM_TAPS, c->coeffs[c->active_id],
                     c->state_q, SDR_CESSB_BLOCK_SIZE);
    cessb_reset();

    LOG_INFO("init %u..%u Hz, level %.1f dB", (unsigned)low_hz,
             (unsigned)high_hz, (double)SDR_CESSB_DEFAULT_LEVEL_DB);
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
    float cutoff_hz;
    float shift_hz;
    float d;
    uint32_t key;
    uint32_t shadow_id;

    if (!cessb_compute_band(low_hz, high_hz, &cutoff_hz, &shift_hz)) {
        LOG_WARN("band %u..%u Hz ignored", (unsigned)low_hz, (unsigned)high_hz);
        return;
    }

    /* Write only the inactive buffer; the ISR cannot switch while busy. */
    key       = Bsp_Irq_SaveLow();
    c->busy   = true;
    shadow_id = c->active_id ^ 1u;
    Bsp_Irq_RestoreLow(key);

    cessb_design_lowpass(c->coeffs[shadow_id], SDR_CESSB_NUM_TAPS,
                         cutoff_hz, (float)SDR_CESSB_RATE_HZ);
    d = 2.0f * (float)M_PI * shift_hz / (float)SDR_CESSB_RATE_HZ;

    key = Bsp_Irq_SaveLow();
    c->band_cos_req   = cosf(d);
    c->band_sin_req   = sinf(d);
    c->busy           = false;
    c->band_pending   = true;
    Bsp_Irq_RestoreLow(key);
}

static void cessb_apply_pending(void)
{
    SdrCessb *c = &s_cessb;

    if (c->params_pending) {
        bool was_on = c->on;

        c->on             = c->on_req;
        c->power_up       = Sdr_Db2Lin(c->level_req);
        c->params_pending = false;
        if (!was_on && c->on) {
            cessb_reset();
        }
    }

    if (c->band_pending && !c->busy) {
        c->band_pending = false;
        c->active_id   ^= 1u;
        c->fir_i.pCoeffs = c->coeffs[c->active_id];
        c->fir_q.pCoeffs = c->coeffs[c->active_id];
        c->band_cos = c->band_cos_req;
        c->band_sin = c->band_sin_req;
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
        float wi = (zi * re - zq * im) * c->power_up;
        float wq = (zi * im + zq * re) * c->power_up;
        float mag;
        float scale;

        b->cos_buf[k] = re;
        b->sin_buf[k] = im;

        /* Delay line carries the scaled signal the correction is added to. */
        b->out_i[k] = c->dly_i[c->dly_n];
        b->out_q[k] = c->dly_q[c->dly_n];
        c->dly_i[c->dly_n] = wi;
        c->dly_q[c->dly_n] = wq;
        if (++c->dly_n >= SDR_CESSB_DELAY) {
            c->dly_n = 0u;
        }

        mag   = sqrtf(wi * wi + wq * wq);
        scale = (mag > c->clipping_th) ? c->clipping_th / mag : 1.0f;
        b->corr_i[k] = wi * scale - wi;
        b->corr_q[k] = wq * scale - wq;

        Sdr_Nco_Step(&c->nco);
    }

    arm_fir_f32(&c->fir_i, b->corr_i, b->fir_i, n);
    arm_fir_f32(&c->fir_q, b->corr_q, b->fir_q, n);

    for (uint32_t k = 0; k < n; ++k) {
        float oi = b->out_i[k] + b->fir_i[k];
        float oq = b->out_q[k] + b->fir_q[k];
        float re = b->cos_buf[k];
        float im = b->sin_buf[k];

        i[k] = oi * re + oq * im;
        q[k] = oq * re - oi * im;
    }
}

void Sdr_Cessb_Process(Sdr_IQ_Data *iq, bool lower)
{
    cessb_apply_pending();
    if (!s_cessb.on || iq == 0 || iq->i == 0 || iq->q == 0 || iq->size == 0u) {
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