#include "sdr_audio_resample.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "arm_math.h"

#include "bsp_irq.h"
#include "sdr_halfband_decim.h"
#include "sdr_resampling_filters.h"

#define SDR_AUDIO_INTERP_FACTOR 2u

_Static_assert(SDR_AUDIO_DECIM_48_STATE_LEN ==
                   SDR_DECIM_48_9_NUM_TAPS + DRV_CODEC_BLOCK_FRAMES - 1u,
               "decim state length must match taps and block size");
_Static_assert(SDR_AUDIO_INTERP_24_STATE_LEN ==
                   SDR_AUDIO_BLOCK_24K +
                       SDR_INTERP_48_9_NUM_TAPS / SDR_AUDIO_INTERP_FACTOR - 1u,
               "24 kHz interp state length must match taps and block size");
_Static_assert(SDR_AUDIO_INTERP_12_STATE_LEN ==
                   SDR_AUDIO_BLOCK_12K +
                       SDR_INTERP_24_5_NUM_TAPS / SDR_AUDIO_INTERP_FACTOR - 1u,
               "12 kHz interp state length must match taps and block size");

static volatile uint32_t s_decim_size_errors;
static volatile uint32_t s_interp_size_errors;

void Sdr_Audio_Decim_Init(SdrAudioDecim *d, float32_t *state)
{
    d->reset_pending = false;
    Sdr_HalfbandDecim_Init(&d->hb, sdr_decim_48_9_coeffs,
                           SDR_DECIM_48_9_NUM_TAPS, state,
                           DRV_CODEC_BLOCK_FRAMES);
}

void Sdr_Audio_Decim_Reset(SdrAudioDecim *d)
{
    uint32_t mask = Bsp_Irq_SaveLow();
    d->reset_pending = true;
    Bsp_Irq_RestoreLow(mask);
}

uint32_t Sdr_Audio_Decim_Process(SdrAudioDecim *d, const float *in,
                                 uint32_t in_size, float *out)
{
    if (in == NULL || out == NULL || in_size != DRV_CODEC_BLOCK_FRAMES) {
        s_decim_size_errors++;
        return 0u;
    }
    if (d->reset_pending) {
        d->reset_pending = false;
        Sdr_HalfbandDecim_Reset(&d->hb);
    }

    Sdr_HalfbandDecim_Process(&d->hb, in, out, DRV_CODEC_BLOCK_FRAMES);
    return SDR_AUDIO_BLOCK_24K;
}

static void interp_init(SdrAudioInterp *r, const float32_t *coeffs,
                        uint32_t num_taps, float32_t *state,
                        uint32_t state_len, uint32_t block_size)
{
    r->state         = state;
    r->state_len     = state_len;
    r->block_size    = block_size;
    r->reset_pending = false;
    (void)arm_fir_interpolate_init_f32(&r->fir, SDR_AUDIO_INTERP_FACTOR,
                                       num_taps, coeffs, state, block_size);
}

void Sdr_Audio_Interp_Init24To48(SdrAudioInterp *r, float32_t *state)
{
    interp_init(r, sdr_interp_48_9_coeffs, SDR_INTERP_48_9_NUM_TAPS, state,
                SDR_AUDIO_INTERP_24_STATE_LEN, SDR_AUDIO_BLOCK_24K);
}

void Sdr_Audio_Interp_Init12To24(SdrAudioInterp *r, float32_t *state)
{
    interp_init(r, sdr_interp_24_5_coeffs, SDR_INTERP_24_5_NUM_TAPS, state,
                SDR_AUDIO_INTERP_12_STATE_LEN, SDR_AUDIO_BLOCK_12K);
}

void Sdr_Audio_Interp_Reset(SdrAudioInterp *r)
{
    uint32_t mask = Bsp_Irq_SaveLow();
    r->reset_pending = true;
    Bsp_Irq_RestoreLow(mask);
}

uint32_t Sdr_Audio_Interp_Process(SdrAudioInterp *r, const float *in,
                                  uint32_t in_size, float *out)
{
    if (in == NULL || out == NULL || in_size != r->block_size) {
        s_interp_size_errors++;
        return 0u;
    }
    if (r->reset_pending) {
        r->reset_pending = false;
        memset(r->state, 0, r->state_len * sizeof(float32_t));
    }

    arm_fir_interpolate_f32(&r->fir, in, out, r->block_size);
    return r->block_size * SDR_AUDIO_INTERP_FACTOR;
}
