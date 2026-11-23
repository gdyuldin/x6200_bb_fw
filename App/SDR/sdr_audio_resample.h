#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <arm_math.h>

#include "drv_codec.h"
#include "sdr_halfband_decim.h"

#define SDR_AUDIO_BLOCK_24K (DRV_CODEC_BLOCK_FRAMES / 2u)
#define SDR_AUDIO_BLOCK_12K (DRV_CODEC_BLOCK_FRAMES / 4u)

/* In float samples, one buffer per instance. */
#define SDR_AUDIO_DECIM_48_STATE_LEN  106u
#define SDR_AUDIO_INTERP_24_STATE_LEN 49u
#define SDR_AUDIO_INTERP_12_STATE_LEN 35u

typedef struct {
    SdrHalfbandDecim hb;
    volatile bool    reset_pending;
} SdrAudioDecim;

typedef struct {
    arm_fir_interpolate_instance_f32 fir;
    float32_t                       *state;
    uint32_t                         state_len;
    uint32_t                         block_size;
    volatile bool                    reset_pending;
} SdrAudioInterp;

/* 48 -> 24 kHz half-band decimator. */
void Sdr_Audio_Decim_Init(SdrAudioDecim *d, float32_t *state);
void Sdr_Audio_Decim_Reset(SdrAudioDecim *d);
uint32_t Sdr_Audio_Decim_Process(SdrAudioDecim *d, const float *in,
                                 uint32_t in_size, float *out);

void Sdr_Audio_Interp_Init24To48(SdrAudioInterp *r, float32_t *state);
void Sdr_Audio_Interp_Init12To24(SdrAudioInterp *r, float32_t *state);
void Sdr_Audio_Interp_Reset(SdrAudioInterp *r);
uint32_t Sdr_Audio_Interp_Process(SdrAudioInterp *r, const float *in,
                                  uint32_t in_size, float *out);
