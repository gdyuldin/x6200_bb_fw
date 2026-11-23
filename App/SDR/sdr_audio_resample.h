#pragma once

#include <stdint.h>

#include "drv_codec.h"

/* Audio-rate resampling for the RX/TX path */

#define SDR_AUDIO_BLOCK_24K (DRV_CODEC_BLOCK_FRAMES / 2u)
#define SDR_AUDIO_BLOCK_12K (DRV_CODEC_BLOCK_FRAMES / 4u)

void Sdr_AudioResample_Init(void);

void Sdr_AudioResample_Reset(void);

uint32_t Sdr_Audio_Decimate_48_24(const float *in, uint32_t in_size, float *out);

/* Second 48 -> 24 kHz decimator with its own state, for the host microphone
 * stream, which carries a different signal than the local receive path. Same
 * contract as Sdr_Audio_Decimate_48_24; the two must not share an instance. */
uint32_t Sdr_Audio_Decimate_48_24_Mic(const float *in, uint32_t in_size, float *out);

uint32_t Sdr_Audio_Interpolate_12_To_24(const float *in, uint32_t in_size, float *out);
uint32_t Sdr_Audio_Interpolate_24_To_48(const float *in, uint32_t in_size, float *out);

/* Second 24 -> 48 kHz interpolator with its own state, for a stream that runs
 * alongside the local receive path (the host playback route). Same contract as
 * Sdr_Audio_Interpolate_24_To_48; the two must not share an instance. */
uint32_t Sdr_Audio_Interpolate_24_To_48_Play(const float *in, uint32_t in_size,
                                             float *out);
