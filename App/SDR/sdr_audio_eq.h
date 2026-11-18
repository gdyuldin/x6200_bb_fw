#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Five-band peaking equalizers for the receive chain, WFM and the transmit
 * microphone. Each profile has its own fixed band centres and filter state;
 * gains are in dB and the host supplies them per profile. */

#define SDR_AUDIO_EQ_BAND_COUNT 5u

typedef enum {
    SDR_AUDIO_EQ_NORMAL = 0,
    SDR_AUDIO_EQ_WFM,
    SDR_AUDIO_EQ_MIC,
    SDR_AUDIO_EQ_PROFILE_COUNT,
} SdrAudioEqProfile;

void Sdr_AudioEq_Init(void);

/* Replace a profile's enable flag and band gains. Trigonometry stays outside
 * the IRQ mask; the coefficient swap and the state reset happen inside it.
 * Called from task context. */
void Sdr_AudioEq_SetProfile(SdrAudioEqProfile profile, bool enabled,
                            const int8_t *gain_db);

/* Clear the filter state of one profile. Called from task context. */
void Sdr_AudioEq_Reset(SdrAudioEqProfile profile);

/* Process a block in place. Runs in the I2S DMA ISR: a bypassed profile
 * returns at once, and entering a different profile clears its state so no
 * tail leaks across modes. */
void Sdr_AudioEq_Process(SdrAudioEqProfile profile, float *samples,
                         uint32_t size);