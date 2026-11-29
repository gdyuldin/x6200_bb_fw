#pragma once

#include <stdbool.h>

#include "sdr_common.h"

/* Spectrum path configuration. The FFT size is selectable at runtime; the
 * accumulation and output buffers are sized for the maximum. Both sizes are
 * powers of two, which the display's circular bin mapping relies on. */
#define SDR_SPECTRUM_FFT_SIZE_512  512u
#define SDR_SPECTRUM_FFT_SIZE_1024 1024u
#define SDR_SPECTRUM_FFT_SIZE_MAX  1024u
#define SDR_SPECTRUM_PERIOD_MS     48u

/* Bin count the noise-floor estimator always runs on, independent of the FFT
 * size: at a larger FFT the spectrum is fed to it decimated, so the sliding
 * window length and its statistical bias stay the ones the calibration was
 * measured with. */
#define SDR_SPECTRUM_NOISE_BINS 512u

/* Maximum number of decimation-by-2 stages the spectrum zoom cascade can run;
 * the zoom exponent (host fftzoomcw) is clamped to this. */
#define SDR_SPECTRUM_ZOOM_MAX_STAGES 4u

/* Noise-floor estimator (an AGC reference, independent of the demodulator).
 * The minimum 32-bin power window inside the central 5%..95% span is taken as
 * the noise reference and scaled to the demodulation passband. */
#define SDR_SPECTRUM_NOISE_WINDOW_BINS 32u
#define SDR_SPECTRUM_NOISE_EDGE_BINS   26u /* ~5% of SDR_SPECTRUM_NOISE_BINS */
#define SDR_SPECTRUM_NOISE_AVG_TAU_S   1.0f
#define SDR_SPECTRUM_NOISE_SKIP_FRAMES 1u
/* Frames to skip after a retune: the front end and passband change, so the
 * first spectrum frames are transitional. ~8 frames * 40 ms = 320 ms. */
#define SDR_SPECTRUM_NOISE_RETUNE_FRAMES 8u

void Sdr_Spectrum_Init(void);

/* Runtime configuration pushed by App_RadioState. Each setter is independent
 * so the owner can push the current configuration without a combined
 * transaction. The filter pair is the RX passband in Hz (low = HPF edge,
 * high = LPF edge). */
void Sdr_Spectrum_SetModulation(SdrModulation modulation);
/* Request the RX fftdec. The display keeps its current bin mapping and filters
 * until the driver commits the matching raw epoch; the active rate is then
 * adopted from Drv_Fpga_GetRawEpoch(). In TX the display keeps the TX fftdec
 * and offset. */
void Sdr_Spectrum_SetFftdec(uint8_t fftdec);
/* Spectrum zoom exponent (host fftzoomcw). The display runs on data decimated by
 * 2^n; n is clamped to SDR_SPECTRUM_ZOOM_MAX_STAGES. Applied only in RX for the
 * CW/CWR modulations; ignored in TX and other modulations. */
void Sdr_Spectrum_SetFftzoomcw(uint8_t n);
void Sdr_Spectrum_SetFilter(int32_t low_hz, int32_t high_hz);

/* Select the display FFT size (SDR_SPECTRUM_FFT_SIZE_512 or _1024); any other
 * value is rejected with -1. Regenerates the window and FFT tables and resets
 * the accumulation and the noise statistics for the new size; leaves the zoom
 * cascade alone, since the input rate is unchanged. Main-loop context only. */
int  Sdr_Spectrum_SetFftSize(uint16_t n);
uint16_t Sdr_Spectrum_Get_Fft_Size(void);

/* Exponents the display bandwidth was last built with:
 * bandwidth = BOARD_AUDIO_SAMPLE_RATE_HZ * DRV_FPGA_SAMPLES_PER_TICK_BASE >>
 * Sdr_Spectrum_Get_Bw_Exp(). */
uint8_t Sdr_Spectrum_Get_Bw_Exp(void);

/* Freeze the noise estimate for a short window after a retune, while the front
 * end and the passband settle. Call from the state-apply path (main loop). */
void Sdr_Spectrum_NotifyRetune(void);

/* Called from the I2S DMA callback after the TX block is filled. Copies new
 * raw I/Q from the FPGA ring into the spectrum accumulation buffer, starting at
 * the epoch's valid_from. In TX mode it returns immediately; the TX signal is
 * fed by Sdr_Spectrum_AppendTx. */
void Sdr_Spectrum_Process(void);

/* Select TX spectrum mode. In TX the display shows the generated TX signal and
 * uses the TX dB offset; the raw ring is not read. On the return to RX the next
 * Process call starts a new accumulation at the epoch's valid_from and resets
 * the zoom cascade. */
void Sdr_Spectrum_SetTxMode(bool tx);

/* Append count float TX I/Q samples (interleaved internally) to the spectrum
 * accumulation buffer. Call from the I2S DMA ISR only while TX mode is active;
 * honors the capture pause and limits count to the free buffer space. */
void Sdr_Spectrum_AppendTx(const float *i, const float *q, uint32_t count);

const float * Sdr_Spectrum_Get_Db(void);

const float Sdr_Spectrum_Get_S_meter(void);

/* Latest noise-floor estimate in the demodulation passband (10*log10 of power,
 * no display offset) and its validity. Valid only in RX while the estimator
 * runs; false in TX and until the first full frame after an epoch change.
 * Written in the spectrum task context, read from the AGC in the I2S ISR. */
float Sdr_Spectrum_Get_Noise_Db(void);
float Sdr_Spectrum_Get_Noise_Lin(void);
bool Sdr_Spectrum_Is_Noise_Valid(void);

/* Noise estimate mapped into the demodulated-audio (peak, 20log) domain for the
 * active modulation: Get_Noise_Db() plus the per-group calibration offset. The
 * AGC and the squelch demods consume this single source; the spectrum maps its
 * own modulation onto a group, so no modulation is passed in. Read from the I2S
 * ISR with the same race tolerance as the raw estimate above. */
float Sdr_Spectrum_Get_Demod_Noise_Est_Db(void);
