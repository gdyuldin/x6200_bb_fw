#include "sdr_audio_eq.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <arm_math.h>

#include "board_config.h"
#include "bsp_irq.h"
#include "sdr_biquad.h"

#define SDR_AUDIO_EQ_NORMAL_FS_HZ (BOARD_AUDIO_SAMPLE_RATE_HZ / 2u)
#define SDR_AUDIO_EQ_AUDIO_FS_HZ  BOARD_AUDIO_SAMPLE_RATE_HZ

#define SDR_AUDIO_EQ_GAIN_MIN_DB (-10)
#define SDR_AUDIO_EQ_GAIN_MAX_DB (10)

typedef struct {
    float fs_hz;
    float q;
    float centers_hz[SDR_AUDIO_EQ_BAND_COUNT];
} SdrAudioEqProfileCfg;

typedef struct {
    SdrBiquadPeak          shape[SDR_AUDIO_EQ_BAND_COUNT];
    float                  coeffs[SDR_AUDIO_EQ_BAND_COUNT * 5];
    float                  state[SDR_AUDIO_EQ_BAND_COUNT * 4]
                               __attribute__((aligned(32)));
    arm_biquad_casd_df1_inst_f32 inst;
    volatile bool          active;
} SdrAudioEqProfileState;

static const SdrAudioEqProfileCfg k_eq_profiles[SDR_AUDIO_EQ_PROFILE_COUNT] = {
    [SDR_AUDIO_EQ_NORMAL] = {
        SDR_AUDIO_EQ_NORMAL_FS_HZ, 1.4f,
        { 300.0f, 500.0f, 900.0f, 1500.0f, 2300.0f },
    },
    [SDR_AUDIO_EQ_WFM] = {
        SDR_AUDIO_EQ_AUDIO_FS_HZ, 0.9f,
        { 70.0f, 300.0f, 1000.0f, 3500.0f, 12000.0f },
    },
    [SDR_AUDIO_EQ_MIC] = {
        SDR_AUDIO_EQ_AUDIO_FS_HZ, 1.4f,
        { 300.0f, 500.0f, 900.0f, 1500.0f, 2300.0f },
    },
};

static SdrAudioEqProfileState s_profiles[SDR_AUDIO_EQ_PROFILE_COUNT];

/* Tracks which profile the ISR last ran, so entering another one clears its
 * state before the first sample and does not carry a tail across modes. */
static SdrAudioEqProfile s_last_profile;
static bool              s_last_profile_valid;

static int8_t clamp_gain(int32_t gain_db) {
    if (gain_db < SDR_AUDIO_EQ_GAIN_MIN_DB) {
        return SDR_AUDIO_EQ_GAIN_MIN_DB;
    }
    if (gain_db > SDR_AUDIO_EQ_GAIN_MAX_DB) {
        return SDR_AUDIO_EQ_GAIN_MAX_DB;
    }
    return (int8_t)gain_db;
}

static void design_profile(SdrAudioEqProfile profile) {
    SdrAudioEqProfileState    *s    = &s_profiles[profile];
    const SdrAudioEqProfileCfg *cfg = &k_eq_profiles[profile];

    for (uint32_t i = 0; i < SDR_AUDIO_EQ_BAND_COUNT; i++) {
        Sdr_BiquadPeak_Shape(&s->shape[i], cfg->centers_hz[i], cfg->fs_hz,
                             cfg->q);
        Sdr_BiquadPeak_Coeffs(&s->shape[i], 0.0f, &s->coeffs[i * 5]);
    }
    arm_biquad_cascade_df1_init_f32(&s->inst, SDR_AUDIO_EQ_BAND_COUNT,
                                    s->coeffs, s->state);
    s->active = false;
}

void Sdr_AudioEq_Init(void) {
    for (uint32_t i = 0; i < SDR_AUDIO_EQ_PROFILE_COUNT; i++) {
        design_profile((SdrAudioEqProfile)i);
    }
    s_last_profile       = SDR_AUDIO_EQ_NORMAL;
    s_last_profile_valid = false;
}

void Sdr_AudioEq_SetProfile(SdrAudioEqProfile profile, bool enabled,
                            const int8_t *gain_db) {
    float  coeffs[SDR_AUDIO_EQ_BAND_COUNT * 5];
    bool   any;
    uint32_t key;
    bool   was_active;

    if (profile >= SDR_AUDIO_EQ_PROFILE_COUNT || gain_db == 0) {
        return;
    }

    any = false;
    for (uint32_t i = 0; i < SDR_AUDIO_EQ_BAND_COUNT; i++) {
        int8_t g = clamp_gain(gain_db[i]);
        float *c = &coeffs[i * 5];

        Sdr_BiquadPeak_Coeffs(&s_profiles[profile].shape[i], (float)g, c);
        if (g != 0) {
            any = true;
        }
    }

    key        = Bsp_Irq_SaveLow();
    was_active = s_profiles[profile].active;
    memcpy(s_profiles[profile].coeffs, coeffs, sizeof(coeffs));
    s_profiles[profile].active = enabled && any;
    if (s_profiles[profile].active && !was_active) {
        arm_fill_f32(0.0f, s_profiles[profile].state,
                     SDR_AUDIO_EQ_BAND_COUNT * 4);
    }
    Bsp_Irq_RestoreLow(key);
}

void Sdr_AudioEq_Reset(SdrAudioEqProfile profile) {
    uint32_t key;

    if (profile >= SDR_AUDIO_EQ_PROFILE_COUNT) {
        return;
    }

    key = Bsp_Irq_SaveLow();
    arm_fill_f32(0.0f, s_profiles[profile].state,
                 SDR_AUDIO_EQ_BAND_COUNT * 4);
    Bsp_Irq_RestoreLow(key);
}

void Sdr_AudioEq_Process(SdrAudioEqProfile profile, float *samples,
                         uint32_t size) {
    SdrAudioEqProfileState *s;

    if (profile >= SDR_AUDIO_EQ_PROFILE_COUNT || samples == 0 || size == 0u) {
        return;
    }

    s = &s_profiles[profile];
    if (!s_last_profile_valid || profile != s_last_profile) {
        arm_fill_f32(0.0f, s->state, SDR_AUDIO_EQ_BAND_COUNT * 4);
        s_last_profile       = profile;
        s_last_profile_valid = true;
    }
    if (!s->active) {
        return;
    }
    arm_biquad_cascade_df1_f32(&s->inst, samples, samples, size);
}