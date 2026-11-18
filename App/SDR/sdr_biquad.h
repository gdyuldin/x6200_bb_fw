#pragma once

#include <math.h>

/*
 * RBJ peaking biquad section shared by the audio equalizers.
 *
 * The shape (cos(w0) and alpha) depends only on the centre frequency, the
 * sample rate and Q, so it is computed once where a gain change only needs the
 * gain-dependent part. Coeffs are written in the CMSIS order
 * {b0, b1, b2, a1, a2}, normalised by a0.
 */

typedef struct {
    float cos_w0;
    float alpha; /* sin(w0) / (2Q) */
} SdrBiquadPeak;

static inline void Sdr_BiquadPeak_Shape(SdrBiquadPeak *shape, float freq_hz,
                                        float fs_hz, float q) {
    float w0 = 2.0f * (float)M_PI * freq_hz / fs_hz;

    shape->cos_w0 = cosf(w0);
    shape->alpha  = sinf(w0) / (2.0f * q);
}

static inline void Sdr_BiquadPeak_Coeffs(const SdrBiquadPeak *shape,
                                         float gain_db, float *coeffs) {
    /* A = 10^(gain/40) puts the centre gain at exactly gain_db. */
    float a  = powf(10.0f, gain_db / 40.0f);
    float b0 = 1.0f + shape->alpha * a;
    float b1 = -2.0f * shape->cos_w0;
    float b2 = 1.0f - shape->alpha * a;
    float a0 = 1.0f + shape->alpha / a;
    float a1 = -2.0f * shape->cos_w0;
    float a2 = 1.0f - shape->alpha / a;

    coeffs[0] = b0 / a0;
    coeffs[1] = b1 / a0;
    coeffs[2] = b2 / a0;
    /* CMSIS DF1 expects negated denominator coefficients. */
    coeffs[3] = -a1 / a0;
    coeffs[4] = -a2 / a0;
}