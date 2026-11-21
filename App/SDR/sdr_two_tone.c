#include "sdr_two_tone.h"

#include <stdint.h>

#include <arm_math.h>

#include "board_config.h"
#include "sdr_common.h"

/* Symmetric tone pair spacing; the baseband tone sits at half of it. */
#define SDR_TWO_TONE_SPACING_HZ 10000.0f

/* Envelope peak at 0 dB. A hair below unity so the float -> Q1.31 conversion in
 * the TX publish path cannot round up to 2^31 and overflow; the headroom is a
 * few thousandths of a dB, far below the 1 dB step. */
#define SDR_TWO_TONE_FULL_SCALE 0.999f

static uint32_t s_phase;
static float    s_amp_db;
static float    s_amp;

void Sdr_TwoTone_Init(void) {
    s_phase = 0u;
    Sdr_TwoTone_SetAmpDb(SDR_TWO_TONE_DB_MIN);
}

void Sdr_TwoTone_Reset(void) {
    s_phase = 0u;
}

void Sdr_TwoTone_SetAmpDb(float db) {
    if (db > 0.0f) {
        db = 0.0f;
    } else if (db < SDR_TWO_TONE_DB_MIN) {
        db = SDR_TWO_TONE_DB_MIN;
    }
    s_amp_db = db;
    s_amp    = Sdr_Db2Lin(db) * SDR_TWO_TONE_FULL_SCALE;
}

float Sdr_TwoTone_GetAmpDb(void) {
    return s_amp_db;
}

void Sdr_TwoTone_Process(uint32_t n, float *out_i, float *out_q) {
    const uint32_t step = (uint32_t)((0.5f * SDR_TWO_TONE_SPACING_HZ /
        (float)BOARD_AUDIO_SAMPLE_RATE_HZ) * 4294967296.0f + 0.5f);
    const float    rad_per_step = 2.0f * PI / 4294967296.0f;

    for (uint32_t k = 0u; k < n; ++k) {
        s_phase += step;
        out_i[k] = s_amp * arm_cos_f32((float)s_phase * rad_per_step);
        out_q[k] = 0.0f;
    }
}
