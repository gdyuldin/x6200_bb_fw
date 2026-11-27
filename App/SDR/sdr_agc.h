#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "sdr_common.h"

typedef enum {
    SDR_AGC_OFF,
    SDR_AGC_SLOW,
    SDR_AGC_FAST,
    SDR_AGC_AUTO
} SdrAgcMode;

void Sdr_AGC_Init(void);
/* Direct setter for the AGC speed; the modulation is taken from SdrRxCfg. */
void Sdr_AGC_SetMode(SdrAgcMode mode);
/* True while the AGC is applying gain: off mode, FM and unsupported modes
 * report false. */
bool Sdr_AGC_IsEnabled(void);
/* Linear gain the AGC applies to the audio while it is off; consumers of the
 * post-AGC audio cancel it to stay in the pre-AGC level domain. */
float Sdr_AGC_Get_Off_Gain_Lin(void);
void Sdr_AGC_ResetStats(void);
void Sdr_AGC_Process(float *samples, uint32_t size);
