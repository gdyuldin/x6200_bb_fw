#pragma once

#include <stdint.h>

/*
 * Two-tone test signal for PA saturation calibration. The tone pair is
 * symmetric around zero with SDR_TWO_TONE_SPACING_HZ between the two tones, so
 * it sums to a single real baseband cosine at half the spacing; the FPGA NCO
 * upconverts it to two RF tones around the carrier. The envelope peak equals
 * the linear amplitude, so 0 dB is full scale (two equal tones of 0.5).
 *
 * The amplitude is set in dB relative to full scale, clamped to
 * SDR_TWO_TONE_DB_MIN..0. Sdr_TwoTone_Reset() restarts the phase and is meant
 * for a fresh TX key-down.
 */

#define SDR_TWO_TONE_DB_MIN (-40.0f)

void  Sdr_TwoTone_Init(void);
void  Sdr_TwoTone_Reset(void);
void  Sdr_TwoTone_SetAmpDb(float db);
float Sdr_TwoTone_GetAmpDb(void);
void  Sdr_TwoTone_Process(uint32_t n, float *out_i, float *out_q);
