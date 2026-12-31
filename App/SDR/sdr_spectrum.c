#include "sdr_spectrum.h"

#include <stdint.h>
#include <string.h>

#include "arm_math.h"
#include "dsp/window_functions.h"

#include "app_scheduler.h"
#include "board_config.h"
#include "bsp_irq.h"
#include "bsp_log.h"
#include "bsp_memory.h"
#include "bsp_prof.h"
#include "drv_codec.h"
#include "drv_fpga.h"
#include "sdr_iir_decim.h"
#include "sdr_resampling_filters.h"

#define LOG_TAG "app.sdr.spectrum"

#define Q31_MAX_INV (1.0f / Q31_ABSMAX)
#define SDR_SPECTRUM_RX_DB_OFFSET (-50.0f)
/* TX display offset, applied after the dB conversion. It is intentionally
 * independent of the RX fftdec-derived offset: the TX branch always runs at
 * 48 kHz. Initial value equals the base RX offset; tune it by measurement on
 * the device. */
#define SDR_SPECTRUM_TX_DB_OFFSET (-50.0f)
/* Per-modulation-group offsets mapping the in-band noise power (dB) onto the
 * demodulated-audio RMS domain, fit on hardware in silence. The AGC and the
 * squelch share this estimate (see Sdr_Spectrum_Get_Demod_Noise_Est_Db). */
#define SDR_SPECTRUM_NOISE_SPEC_OFFSET_CW  (-46.0f)
#define SDR_SPECTRUM_NOISE_SPEC_OFFSET_SSB (-47.0f)
#define SDR_SPECTRUM_NOISE_SPEC_OFFSET_AM  (-58.0f)
#define SDR_SPECTRUM_NOISE_SPEC_OFFSET_SAM  (-53.0f)
/* Per-NFFT level corrections, dB, added to each consumer's level so that a tone
 * or a noise floor does not move when the FFT size changes: the per-bin power
 * of a tone grows with the coherent window sum and that of noise with the
 * noise-power sum, and the estimator additionally normalises over its own bin
 * count. The display and the S-meter track the tone, the noise estimate tracks
 * the noise floor, so the three are independent. They are zero at
 * SDR_SPECTRUM_FFT_SIZE_512, keeping the OEM format unchanged; tune on
 * hardware. */
#define SDR_SPECTRUM_DISPLAY_CORR_1024 (-6.02f)
#define SDR_SPECTRUM_METER_CORR_1024   (-6.02f)
#define SDR_SPECTRUM_NOISE_CORR_1024   (-3.01f)
#define SDR_SPECTRUM_IQ_BUF_FLOATS 4096u

_Static_assert((SDR_SPECTRUM_FFT_SIZE_MAX &
                (SDR_SPECTRUM_FFT_SIZE_MAX - 1u)) == 0u,
               "spectrum FFT size must be a power of two");
_Static_assert((SDR_SPECTRUM_IQ_BUF_FLOATS &
                (SDR_SPECTRUM_IQ_BUF_FLOATS - 1u)) == 0u,
               "spectrum ring size must be a power of two");
/* The ring holds the newest samples: at least two maximum windows so the
 * zero-padded warm-up window never aliases the samples it is built from, and so
 * a window copied out after the write counter snapshot cannot be overwritten
 * by the I2S writer before the copy finishes. */
_Static_assert(SDR_SPECTRUM_IQ_BUF_FLOATS >= SDR_SPECTRUM_FFT_SIZE_MAX * 4u,
               "spectrum ring must hold two maximum windows");
/* Keep the raw read one I2S block behind the FPGA write index so the last,
 * possibly partial, block is never read. */
#define SDR_SPECTRUM_RAW_LAG DRV_CODEC_BLOCK_FRAMES

typedef struct {
    volatile bool     armed;
    volatile bool     ready;
    volatile uint32_t filled;
    volatile uint32_t generation;
} SdrSpectrumBurst;

static float s_fft_buf[SDR_SPECTRUM_FFT_SIZE_MAX * 2u] BSP_RAM_D1_BSS_32;
static float s_hann_window[SDR_SPECTRUM_FFT_SIZE_MAX * 2u] BSP_RAM_D1_BSS_32;
static float s_db[SDR_SPECTRUM_FFT_SIZE_MAX] BSP_RAM_D1_BSS_32;
static float s_raw[SDR_SPECTRUM_FFT_SIZE_MAX] BSP_RAM_D1_BSS_32;
static float s_iq_buf[SDR_SPECTRUM_IQ_BUF_FLOATS] BSP_RAM_D1_BSS_32;
/* Burst capture keeps the raw Q1.31 samples until the window is full, so the
 * DMA ISR only copies and the float conversion happens in the main loop. It
 * stays in DTCM for low-latency access from both contexts. */
static int32_t s_burst_i[SDR_SPECTRUM_FFT_SIZE_MAX];
static int32_t s_burst_q[SDR_SPECTRUM_FFT_SIZE_MAX];
static SdrSpectrumBurst s_burst;

/* Constant driver view of the raw ring; set once in Sdr_Spectrum_Init. */
static const DrvFpgaRawWindow *s_raw_iq;

/* Monotonic count of floats written to the ring since the last flush; the
 * physical index is s_iq_w & (SDR_SPECTRUM_IQ_BUF_FLOATS - 1). Written from the
 * I2S DMA ISR, reset to 0 on an epoch or acquisition change so the first frames
 * warm up from zero. */
static volatile uint32_t s_iq_w;
static uint32_t          s_raw_r_total;
static uint32_t          s_raw_gen_seen;
static bool              s_raw_ready;
/* TX mode: the raw ring is not read; the DMA-side AppendTx fills s_iq_buf with
 * the generated TX signal instead. Set/cleared under Bsp_Irq_SaveAudio. */
static volatile bool     s_tx_mode;
static volatile bool     s_resync_pending;

static float s_meter = -127.0f;

/* Noise-floor estimator state. s_noise_bins is the per-bin power average; the
 * rest is published to the AGC (see Sdr_Spectrum_Get_Noise_Db). */
static float          s_noise_bins[SDR_SPECTRUM_NOISE_BINS] BSP_RAM_D1_BSS_32;
static volatile float s_noise_db;
static volatile float s_noise_lin;
static volatile bool  s_noise_valid;
static volatile uint32_t s_noise_skip;
static uint32_t       s_noise_hold;
static bool           s_noise_warm;
static float          s_noise_alpha;

/* Runtime configuration pushed from App_RadioState. The accumulation path runs
 * from the I2S DMA ISR, so keep the fields volatile until decimation/filtering
 * actually consumes them there. */
static volatile SdrModulation s_modulation;
/* Requested RX fftdec vs the one the display actually runs at. The request is
 * stored without touching the bin mapping; the active value is adopted from the
 * raw epoch on the commit, keeping the scale and filters behind the hardware. */
static uint8_t                s_pending_fftdec;
static volatile uint8_t       s_active_fftdec;
static volatile int32_t       s_filter_low_hz;
static volatile int32_t       s_filter_high_hz;

/* Display FFT size, one of SDR_SPECTRUM_FFT_SIZE_512/_1024. Written from the
 * main loop under the IRQ mask and read by the DMA ISR during burst capture. */
static volatile uint16_t s_fft_size = SDR_SPECTRUM_FFT_SIZE_512;

static uint32_t s_bin_from = 0;
static uint32_t s_bin_to = 1;

static arm_cfft_instance_f32 s_cfft;

/* Spectrum zoom. A cascade of decimation-by-2 IIR stages runs on the raw stream
 * in the append path; s_zoom_active is the number of active stages (0 = no
 * decimation). I and Q are filtered by separate instances that share one scratch
 * buffer, since the stages run one after another. s_zoom_a/s_zoom_b are the
 * ping-pong chain buffers and only need half the input size (the first stage
 * output). */
static volatile uint8_t s_fftzoomcw;
static volatile uint8_t s_zoom_active;
static SdrIirDecim s_zoom_iir[SDR_SPECTRUM_ZOOM_MAX_STAGES][2];
static float s_zoom_state[SDR_SPECTRUM_ZOOM_MAX_STAGES][2]
                         [SDR_SPECTRUM_ZOOM_IIR_SECTIONS * 4u];
static float s_zoom_scratch[DRV_FPGA_RAW_WINDOW_SAMPLES] BSP_RAM_D1_BSS_32;
static float s_zoom_i_in[DRV_FPGA_RAW_WINDOW_SAMPLES] BSP_RAM_D1_BSS_32;
static float s_zoom_q_in[DRV_FPGA_RAW_WINDOW_SAMPLES] BSP_RAM_D1_BSS_32;
static float s_zoom_a[DRV_FPGA_RAW_WINDOW_SAMPLES / 2u] BSP_RAM_D1_BSS_32;
static float s_zoom_b[DRV_FPGA_RAW_WINDOW_SAMPLES / 2u] BSP_RAM_D1_BSS_32;

/* fftdec the display actually runs at: the TX branch is fixed at the maximum
 * fftdec (48 kHz), RX uses the committed RX value. */
static uint8_t effective_fftdec(void) {
    return s_tx_mode ? DRV_FPGA_FFTDEC_MAX : s_active_fftdec;
}

/* Sample rate the display FFT actually runs at: the FPGA rate halved once per
 * active zoom stage. */
static uint32_t effective_rate_hz(void) {
    uint32_t rate = BOARD_AUDIO_SAMPLE_RATE_HZ *
                    (DRV_FPGA_SAMPLES_PER_TICK_BASE >> effective_fftdec());

    return rate >> s_zoom_active;
}

/* Pick the per-NFFT correction for a consumer; zero at the smaller FFT. */
static float nfft_corr(float corr_1024) {
    return (s_fft_size == SDR_SPECTRUM_FFT_SIZE_1024) ? corr_1024 : 0.0f;
}

/* Map a modulation onto the calibration group of its demodulated-audio noise. */
static float noise_spec_offset(SdrModulation modulation) {
    switch (modulation) {
    case SDR_MOD_CW:
    case SDR_MOD_CWR:
        return SDR_SPECTRUM_NOISE_SPEC_OFFSET_CW;
    case SDR_MOD_LSB:
    case SDR_MOD_LSB_D:
    case SDR_MOD_USB:
    case SDR_MOD_USB_D:
        return SDR_SPECTRUM_NOISE_SPEC_OFFSET_SSB;
    case SDR_MOD_AM:
        return SDR_SPECTRUM_NOISE_SPEC_OFFSET_AM;
    case SDR_MOD_SAM:
        return SDR_SPECTRUM_NOISE_SPEC_OFFSET_SAM;
    default:
        return SDR_SPECTRUM_NOISE_SPEC_OFFSET_SSB;
    }
}

/* Fill s_hann_window for a size-n complex FFT: generate the half-window into
 * the first half, then expand it in place from the end. Writing 2*i and 2*i+1
 * while walking downwards never overwrites an element that has not been read
 * yet, so no extra stack buffer is needed. */
static void hann_window_generate(uint16_t n) {
    arm_hanning_f32(s_hann_window, n);
    for (size_t i = (size_t)n; i-- > 0u;) {
        float v = s_hann_window[i];
        s_hann_window[2 * i] = v;
        s_hann_window[2 * i + 1] = v;
    }
}

static void update_filters(void) {
    int32_t bw = (int32_t)effective_rate_hz();
    int32_t freq_from, freq_to;
    int32_t nbfm_half = (s_filter_high_hz - s_filter_low_hz) / 2;
    if (nbfm_half < 0) {
        nbfm_half = -nbfm_half;
    } else if (nbfm_half == 0) {
        nbfm_half = 7500;
    }
    switch (s_modulation)
    {
    case SDR_MOD_LSB:
    case SDR_MOD_LSB_D:
        freq_from = -s_filter_high_hz;
        freq_to = -s_filter_low_hz;
        break;
    case SDR_MOD_USB:
    case SDR_MOD_USB_D:
        freq_from = s_filter_low_hz;
        freq_to = s_filter_high_hz;
        break;

    case SDR_MOD_CW:
    case SDR_MOD_CWR:
        freq_from = s_filter_low_hz;
        freq_to = s_filter_high_hz;
        break;

    case SDR_MOD_AM:
    case SDR_MOD_SAM:
        freq_from = s_filter_low_hz;
        freq_to = s_filter_high_hz;
        break;

    case SDR_MOD_NFM:
        freq_from = -nbfm_half;
        freq_to   = nbfm_half;
        break;

    case SDR_MOD_WFM:
        freq_from = -45000;
        freq_to = 45000;
        break;
    default:
        break;
    }
    s_bin_from = (freq_from * (int32_t)s_fft_size) / bw + s_fft_size / 2;
    s_bin_to = (freq_to * (int32_t)s_fft_size) / bw + s_fft_size / 2;
}

/* Zoom stages the display actually runs: only in RX and only for CW/CWR. */
static uint8_t zoom_effective(void) {
    if (s_tx_mode) {
        return 0u;
    }
    switch (s_modulation) {
    case SDR_MOD_CW:
    case SDR_MOD_CWR:
        return s_fftzoomcw;
    default:
        return 0u;
    }
}

static void zoom_reset_stages(uint8_t from, uint8_t to) {
    for (uint8_t s = from; s < to; ++s) {
        Sdr_IirDecim_Reset(&s_zoom_iir[s][0]);
        Sdr_IirDecim_Reset(&s_zoom_iir[s][1]);
    }
}

static void acquisition_reset_locked(void) {
    s_iq_w           = 0u;
    s_burst.armed    = false;
    s_burst.ready    = false;
    s_burst.filled   = 0u;
}

/* Adopt the effective zoom stage count. Every stage is reset on a change, so
 * a stage re-enabled later cannot resume with state from the old stream. Any
 * change invalidates the accumulated data, which is at the previous rate. */
static void zoom_reconfigure(void) {
    uint8_t  want = zoom_effective();
    uint32_t key;

    if (want == s_zoom_active) {
        return;
    }

    key = Bsp_Irq_SaveAudio();
    zoom_reset_stages(0u, SDR_SPECTRUM_ZOOM_MAX_STAGES);
    s_zoom_active = want;
    acquisition_reset_locked();
    s_noise_skip  = SDR_SPECTRUM_NOISE_SKIP_FRAMES;
    s_noise_warm  = false;
    Bsp_Irq_RestoreAudio(key);

    update_filters();
}

void Sdr_Spectrum_SetModulation(SdrModulation modulation) {
    s_modulation = modulation;
    zoom_reconfigure();
    update_filters();
}

void Sdr_Spectrum_SetFftdec(uint8_t fftdec) {
    if (fftdec > DRV_FPGA_FFTDEC_MAX) {
        fftdec = DRV_FPGA_FFTDEC_MAX;
    }
    /* Effective RX value only, stored as a request: the active rate and the bin
     * mapping change when the driver commits the raw epoch, so the scale never
     * runs ahead of the hardware. In TX the display keeps the TX offset and TX
     * fftdec, so a host rate change while transmitting does not disturb it. */
    if (fftdec != s_pending_fftdec) {
        s_pending_fftdec = fftdec;
    }
}

void Sdr_Spectrum_SetFftzoomcw(uint8_t n) {
    if (n > SDR_SPECTRUM_ZOOM_MAX_STAGES) {
        n = SDR_SPECTRUM_ZOOM_MAX_STAGES;
    }
    s_fftzoomcw = n;
    zoom_reconfigure();
}

void Sdr_Spectrum_SetFilter(int32_t low_hz, int32_t high_hz) {
    s_filter_low_hz  = low_hz;
    s_filter_high_hz = high_hz;
    update_filters();
}

int Sdr_Spectrum_SetFftSize(uint16_t n) {
    uint32_t key;

    if (n != SDR_SPECTRUM_FFT_SIZE_512 && n != SDR_SPECTRUM_FFT_SIZE_1024) {
        return -1;
    }
    if (n == s_fft_size) {
        return 0;
    }

    /* The accumulator and the noise statistics were gathered at the previous
     * window length; drop them. The zoom cascade input rate is unchanged, so
     * its IIR state is kept. */
    key = Bsp_Irq_SaveAudio();
    s_fft_size   = n;
    acquisition_reset_locked();
    s_noise_skip = SDR_SPECTRUM_NOISE_SKIP_FRAMES;
    s_noise_warm = false;
    Bsp_Irq_RestoreAudio(key);

    hann_window_generate(n);
    arm_cfft_init_f32(&s_cfft, n);

    update_filters();
    return 0;
}

uint16_t Sdr_Spectrum_Get_Fft_Size(void) {
    return s_fft_size;
}

uint8_t Sdr_Spectrum_Get_Bw_Exp(void) {
    return (uint8_t)(effective_fftdec() + s_zoom_active);
}

void Sdr_Spectrum_NotifyRetune(void) {
    uint32_t key = Bsp_Irq_SaveAudio();

    s_noise_hold = SDR_SPECTRUM_NOISE_RETUNE_FRAMES;
    if (!s_tx_mode) {
        acquisition_reset_locked();
    }
    Bsp_Irq_RestoreAudio(key);
}

void Sdr_Spectrum_SetTxMode(bool tx) {
    uint32_t key = Bsp_Irq_SaveAudio();

    s_tx_mode = tx;
    acquisition_reset_locked();
    if (tx) {
        /* The TX signal is fed by AppendTx. */
        s_resync_pending = false;
    } else {
        /* The next Process call resyncs to the raw ring write position instead
         * of reading data left over from before TX, with fresh zoom state. */
        zoom_reset_stages(0u, SDR_SPECTRUM_ZOOM_MAX_STAGES);
        s_resync_pending = true;
    }
    Bsp_Irq_RestoreAudio(key);

    /* Zoom is RX/CW-only, so entering or leaving TX changes the effective stage
     * count. Recompute the bin mapping with the new effective fftdec and zoom. */
    zoom_reconfigure();
    update_filters();
}

/* Append one I/Q pair to the ring. It wraps and never drops: the oldest samples
 * are overwritten, which is harmless because only the newest window is read. */
static void iq_ring_write(float i, float q) {
    uint32_t idx = s_iq_w & (SDR_SPECTRUM_IQ_BUF_FLOATS - 1u);

    s_iq_buf[idx] = i;
    s_iq_buf[(idx + 1u) & (SDR_SPECTRUM_IQ_BUF_FLOATS - 1u)] = q;
    s_iq_w += 2u;
}

/* Copy the newest `floats` ring floats ending at the snapshot position `w`
 * into dst, wrapping through the ring. The ring margin covers the copy against
 * concurrent writes; the caller passes a write counter captured under the
 * audio mask. */
static void iq_ring_read_last(float *dst, uint32_t w, uint32_t floats) {
    uint32_t start = (w - floats) & (SDR_SPECTRUM_IQ_BUF_FLOATS - 1u);
    uint32_t first = SDR_SPECTRUM_IQ_BUF_FLOATS - start;

    if (first > floats) {
        first = floats;
    }
    memcpy(dst, &s_iq_buf[start], sizeof(float) * first);
    if (floats > first) {
        memcpy(dst + first, s_iq_buf, sizeof(float) * (floats - first));
    }
}

void Sdr_Spectrum_AppendTx(const float *i, const float *q, uint32_t count) {
    if (!s_tx_mode || i == NULL || q == NULL || count == 0u) {
        return;
    }
    for (uint32_t n = 0; n < count; ++n) {
        iq_ring_write(i[n], q[n]);
    }
}

/* Run one channel through `stages` decimation-by-2 stages. Returns the final
 * decimated buffer; its length is in_size >> stages. The ping-pong buffers are
 * reused between the I and Q passes, so the caller must consume each result
 * before the next call. */
static float *zoom_run_channel(uint8_t channel, uint8_t stages,
                               const float *in, uint32_t in_size) {
    const float *src   = in;
    float       *dst   = s_zoom_a;
    float       *spare = s_zoom_b;
    uint32_t     n     = in_size;

    for (uint8_t s = 0; s < stages; ++s) {
        Sdr_IirDecim_Process(&s_zoom_iir[s][channel], src, dst, n);
        n /= 2u;
        src = dst;
        float *t = dst;
        dst   = spare;
        spare = t;
    }
    return (float *)src;
}

/* Frontend: Q1.31 -> float. Without zoom the raw stream is written straight to
 * the ring; with zoom it is decimated first. */
static void spectrum_append(uint32_t from,
                            uint32_t count) {
    uint32_t stages = s_zoom_active;

    if (stages == 0u) {
        for (uint32_t n = 0; n < count; ++n) {
            uint32_t idx = (from + n) & (DRV_FPGA_RAW_WINDOW_SAMPLES - 1u);

            iq_ring_write((float)s_raw_iq->i[idx] * Q31_MAX_INV,
                          (float)s_raw_iq->q[idx] * Q31_MAX_INV);
        }
        return;
    }

    /* Decimate the whole raw block to keep the IIR state continuous. */
    for (uint32_t n = 0; n < count; ++n) {
        uint32_t idx = (from + n) & (DRV_FPGA_RAW_WINDOW_SAMPLES - 1u);

        s_zoom_i_in[n] = (float)s_raw_iq->i[idx] * Q31_MAX_INV;
        s_zoom_q_in[n] = (float)s_raw_iq->q[idx] * Q31_MAX_INV;
    }

    uint32_t out_len = count >> stages;
    uint32_t base    = s_iq_w;
    const float *out_i = zoom_run_channel(0u, (uint8_t)stages, s_zoom_i_in, count);
    for (uint32_t m = 0; m < out_len; ++m) {
        s_iq_buf[(base + 2u * m) & (SDR_SPECTRUM_IQ_BUF_FLOATS - 1u)] = out_i[m];
    }
    const float *out_q = zoom_run_channel(1u, (uint8_t)stages, s_zoom_q_in, count);
    for (uint32_t m = 0; m < out_len; ++m) {
        s_iq_buf[(base + 2u * m + 1u) & (SDR_SPECTRUM_IQ_BUF_FLOATS - 1u)] = out_q[m];
    }
    s_iq_w = base + 2u * out_len;
}

static void burst_copy(uint32_t from, uint32_t count, uint32_t generation) {
    uint32_t nfft   = s_fft_size;
    uint32_t filled = s_burst.filled;
    uint32_t need   = nfft - filled;

    if (count > need) {
        count = need;
    }
    for (uint32_t n = 0u; n < count; ++n) {
        uint32_t idx = (from + n) & (DRV_FPGA_RAW_WINDOW_SAMPLES - 1u);

        s_burst_i[filled + n] = s_raw_iq->i[idx];
        s_burst_q[filled + n] = s_raw_iq->q[idx];
    }
    filled        += count;
    s_raw_r_total += count;
    if (filled >= nfft) {
        s_burst.filled     = 0u;
        s_burst.armed      = false;
        s_burst.ready      = true;
        s_burst.generation = generation;
        App_Scheduler_Notify(APP_SCHED_EV_SPECTRUM_CALC);
    } else {
        s_burst.filled = filled;
    }
}

void Sdr_Spectrum_Process(void) {
    DrvFpgaRawEpoch epoch;
    uint32_t        delta;
    uint32_t        count;

    /* In TX the raw ring is not updated; the generated TX signal is appended by
     * Sdr_Spectrum_AppendTx from the same DMA callback. */
    if (s_tx_mode) {
        return;
    }

    Drv_Fpga_GetRawEpoch(&epoch);

    if (s_resync_pending || epoch.generation != s_raw_gen_seen) {
        /* New raw epoch, or return from TX: adopt the committed rate, start a
         * fresh accumulation at the first valid sample and drop the zoom IIR
         * state that was gathered at the previous rate. The previous published
         * frame is held until a full window of new data has accumulated. */
        if (epoch.generation != s_raw_gen_seen) {
            s_raw_ready = false;
        }
        s_resync_pending = false;
        s_raw_gen_seen   = epoch.generation;
        s_active_fftdec  = epoch.fftdec;
        s_raw_r_total    = epoch.valid_from;
        acquisition_reset_locked();
        zoom_reset_stages(0u, s_zoom_active);
        /* valid_from already excludes the post-switch transient, so the noise
         * estimator seeds on the first full frame instead of skipping one. */
        s_noise_skip = 0u;
        s_noise_warm = false;
        update_filters();
        return;
    }

    /* valid_from may be ahead of the write position while the RX filter
     * settles; wait until the first valid sample exists. */
    if (!Drv_Fpga_RawEpochReady(&epoch, &s_raw_ready)) {
        return;
    }

    delta = epoch.write_pos - s_raw_r_total;
    if (delta <= SDR_SPECTRUM_RAW_LAG) {
        return;
    }

    count = delta - SDR_SPECTRUM_RAW_LAG;
    if (s_zoom_active == 0u) {
        if (!s_burst.armed) {
            /* Idle: keep the read cursor at the newest valid sample so the next
             * armed capture never starts with data overwritten while waiting. */
            s_raw_r_total += count;
            return;
        }
        burst_copy(s_raw_r_total, count, epoch.generation);
        return;
    }

    /* The zoom cascade decimates by 2 per stage anchored on the block it is
     * handed (Sdr_IirDecim_Process keeps every 2nd sample from the block start),
     * so the decimation grid only stays uniform while each appended block is a
     * multiple of 2^stages. A single sample of block-to-block jitter (lost or
     * doubled FPGA tick) shifts the grid and splatters the FFT. Round the block
     * down and leave the sub-grid remainder in the ring for the next call. */
    count -= count % (1u << s_zoom_active);
    if (count == 0u) {
        return;
    }

    spectrum_append(s_raw_r_total, count);
    s_raw_r_total += count;
}

/* Independent noise-floor estimate from the RX spectrum. Per-bin power is
 * averaged, then the minimum 32-bin window inside the central span is taken as
 * the noise reference, normalised to 1 Hz and scaled to the demodulation
 * passband. Runs in the spectrum task context; the result is published for the
 * AGC (read from the I2S DMA ISR). */
static void noise_update(void) {
    uint32_t bw;
    uint32_t i;
    uint32_t stride = (uint32_t)s_fft_size / SDR_SPECTRUM_NOISE_BINS;
    float    corr;
    float    bin_hz;
    float    band_hz;
    float    sum;
    float    min_sum;
    float    power;
    bool     have;

    if (s_noise_skip > 0u) {
        s_noise_skip--;
        return;
    }

    if (s_noise_hold > 0u) {
        s_noise_hold--;
        return;
    }

    /* Seed on the first frame instead of averaging from zero, so the window
     * minimum is not biased down by untouched bins. The epoch reset sets
     * s_noise_warm, because the first full frame of a new epoch is the first
     * one whose spectrum is representative. */
    if (!s_noise_warm) {
        for (i = 0u; i < SDR_SPECTRUM_NOISE_BINS; i++) {
            s_noise_bins[i] = s_raw[i * stride];
        }
        s_noise_warm = true;
    } else {
        for (i = 0u; i < SDR_SPECTRUM_NOISE_BINS; i++) {
            s_noise_bins[i] +=
                (s_raw[i * stride] - s_noise_bins[i]) * s_noise_alpha;
        }
    }

    sum     = 0.0f;
    min_sum = 0.0f;
    have    = false;
    for (i = SDR_SPECTRUM_NOISE_EDGE_BINS;
         i < SDR_SPECTRUM_NOISE_BINS - SDR_SPECTRUM_NOISE_EDGE_BINS; i++) {
        sum += s_noise_bins[i];
        if (i >= SDR_SPECTRUM_NOISE_EDGE_BINS + SDR_SPECTRUM_NOISE_WINDOW_BINS) {
            sum -= s_noise_bins[i - SDR_SPECTRUM_NOISE_WINDOW_BINS];
        }
        if (i + 1u >= SDR_SPECTRUM_NOISE_EDGE_BINS +
                       SDR_SPECTRUM_NOISE_WINDOW_BINS) {
            if (!have || sum < min_sum) {
                min_sum = sum;
                have    = true;
            }
        }
    }

    if (!have || min_sum <= 0.0f) {
        s_noise_valid = false;
        return;
    }

    bw     = effective_rate_hz();
    /* The estimator sees SDR_SPECTRUM_NOISE_BINS bins spanning the displayed
     * bandwidth, so each of its bins carries that much bandwidth regardless of
     * the FFT size. The passband, by contrast, is measured in display bins. */
    bin_hz  = (float)bw / (float)SDR_SPECTRUM_NOISE_BINS;
    band_hz = (float)(s_bin_to - s_bin_from + 1u) * (float)bw / (float)s_fft_size;
    if (band_hz < bin_hz) {
        band_hz = bin_hz;
    } else if (band_hz > (float)bw) {
        band_hz = (float)bw;
    }

    power = min_sum / ((float)SDR_SPECTRUM_NOISE_WINDOW_BINS * bin_hz) * band_hz;
    corr  = nfft_corr(SDR_SPECTRUM_NOISE_CORR_1024);
    s_noise_db  = Sdr_Pow2Db(power) + corr;
    s_noise_lin = sqrtf(power) * powf(10.0f, corr / 20.0f);
    s_noise_valid = true;
}

static void spectrum_calc(float *buf, bool full) {
    bool  tx     = s_tx_mode;
    /* Each fftdec step and each zoom stage halves the sample rate, so the
     * per-bin power of the decimated stream drops by a factor of two;
     * compensate to keep the displayed level independent of the selected
     * bandwidth. */
    float offset = tx ? SDR_SPECTRUM_TX_DB_OFFSET
                      : SDR_SPECTRUM_RX_DB_OFFSET +
                            3.0f * (float)(s_active_fftdec + s_zoom_active) +
                            nfft_corr(SDR_SPECTRUM_DISPLAY_CORR_1024);

    arm_mult_f32(buf, s_hann_window, buf, s_fft_size * 2u);
    arm_cfft_f32(&s_cfft, buf, 0, 1);
    for (size_t i = 0; i < s_fft_size; i++) {
        float v = buf[2 * i] * buf[2 * i] +
                  buf[2 * i + 1] * buf[2 * i + 1];

        if (v < 1e-12f) {
            v = 1e-12f;
        }
        s_raw[(i + s_fft_size / 2) & (s_fft_size - 1)] = v;

        v = Sdr_Pow2Db(v);
        v += offset;
        s_db[(i + s_fft_size / 2) & (s_fft_size - 1)] = v;
    }
    /* S-meter and noise floor are RX measurements; an incomplete window is for
     * display only and must not pull them down. In TX keep the last RX values
     * and mark the noise estimate invalid for the AGC fallback. */
    if (!tx) {
        if (full) {
            float p = 0.0f;
            for (size_t i = s_bin_from; i <= s_bin_to; i++) {
                p += s_raw[i];
            }
            if (p == 0.0f) {
                p = 1e-4f;
            }
            s_meter = Sdr_Pow2Db(p) + SDR_SPECTRUM_RX_DB_OFFSET +
                      nfft_corr(SDR_SPECTRUM_METER_CORR_1024);

            noise_update();
        }
    } else {
        s_noise_valid = false;
    }
}

/* Main-loop calculation handler. A burst frame is already in the linear
 * buffer; the continuous and TX paths snapshot the newest ring window under a
 * short interrupt mask. An incomplete continuous window is zero-padded for the
 * display and marked not full, so the meter and noise estimate stay untouched. */
static void spectrum_calc_event(void) {
    uint32_t key;
    uint32_t floats;
    bool     publish = false;
    bool     full    = true;

    BSP_PROF_SECTION_BEGIN(BSP_PROF_SECTION_SPECTRUM, prof_start);

    floats = (uint32_t)s_fft_size * 2u;

    if (!s_tx_mode && s_zoom_active == 0u) {
        uint32_t generation;

        key = Bsp_Irq_SaveAudio();
        publish    = s_burst.ready;
        generation = s_burst.generation;
        if (publish) {
            s_burst.ready = false;
        }
        Bsp_Irq_RestoreAudio(key);

        if (publish) {
            DrvFpgaRawEpoch epoch;
            uint32_t        nfft = s_fft_size;

            Drv_Fpga_GetRawEpoch(&epoch);
            if (epoch.generation != generation) {
                publish = false;
            } else {
                for (uint32_t n = 0u; n < nfft; ++n) {
                    s_fft_buf[2u * n] = (float)s_burst_i[n] * Q31_MAX_INV;
                    s_fft_buf[2u * n + 1u] =
                        (float)s_burst_q[n] * Q31_MAX_INV;
                }
            }
        }
    } else if (s_tx_mode) {
        uint32_t w;

        key = Bsp_Irq_SaveAudio();
        w = s_iq_w;
        publish = w >= floats;
        Bsp_Irq_RestoreAudio(key);
        if (publish) {
            iq_ring_read_last(s_fft_buf, w, floats);
        }
    } else {
        DrvFpgaRawEpoch epoch;
        uint32_t        w;
        bool            valid;

        key = Bsp_Irq_SaveAudio();
        w = s_iq_w;
        Drv_Fpga_GetRawEpoch(&epoch);
        valid = (epoch.generation == s_raw_gen_seen);
        Bsp_Irq_RestoreAudio(key);
        if (w >= floats) {
            full = true;
            iq_ring_read_last(s_fft_buf, w, floats);
        } else {
            full = false;
            memset(s_fft_buf, 0, sizeof(float) * (floats - w));
            if (w != 0u) {
                iq_ring_read_last(s_fft_buf + (floats - w), w, w);
            }
        }
        publish = valid;
    }

    if (publish) {
        spectrum_calc(s_fft_buf, full);
        App_Scheduler_Notify(APP_SCHED_EV_SPECTRUM_READY);
    }

    BSP_PROF_SECTION_END(BSP_PROF_SECTION_SPECTRUM, prof_start);
}

/* 48 ms application tick: burst arms the next capture when the previous frame
 * has been consumed; continuous and TX only request a calculation. The window
 * slides by however many samples arrived since the last frame, so when the
 * stream is slower than one window per period consecutive frames overlap. */
static void Sdr_Spectrum_Task(void) {
    BSP_PROF_SECTION_BEGIN(BSP_PROF_SECTION_SPECTRUM, prof_start);

    if (s_tx_mode || s_zoom_active > 0u) {
        App_Scheduler_Notify(APP_SCHED_EV_SPECTRUM_CALC);
    } else {
        uint32_t key = Bsp_Irq_SaveAudio();

        if (!s_burst.armed && !s_burst.ready) {
            s_burst.filled = 0u;
            s_burst.armed  = true;
        }
        Bsp_Irq_RestoreAudio(key);
    }

    BSP_PROF_SECTION_END(BSP_PROF_SECTION_SPECTRUM, prof_start);
}

void Sdr_Spectrum_Init(void) {
    DrvFpgaRawEpoch epoch;

    s_fft_size = SDR_SPECTRUM_FFT_SIZE_512;
    hann_window_generate(s_fft_size);

    arm_cfft_init_f32(&s_cfft, s_fft_size);

    s_raw_iq = Drv_Fpga_GetRawWindow();
    Drv_Fpga_GetRawEpoch(&epoch);
    s_iq_w             = 0u;
    s_burst.armed      = false;
    s_burst.ready      = false;
    s_burst.filled     = 0u;
    s_burst.generation = 0u;
    s_raw_r_total      = epoch.valid_from;
    s_raw_gen_seen     = epoch.generation;
    s_raw_ready        = false;
    s_active_fftdec    = epoch.fftdec;
    s_pending_fftdec   = epoch.fftdec;
    s_tx_mode          = false;
    s_resync_pending   = false;

    s_noise_alpha = 1.0f - expf(-1.0f / (SDR_SPECTRUM_NOISE_AVG_TAU_S *
                                ((float)1000.0f / (float)SDR_SPECTRUM_PERIOD_MS)));
    s_noise_db    = 0.0f;
    s_noise_valid = false;
    s_noise_warm  = false;
    s_noise_skip  = 0u;
    s_noise_hold  = 0u;

    for (uint8_t s = 0u; s < SDR_SPECTRUM_ZOOM_MAX_STAGES; ++s) {
        for (uint8_t ch = 0u; ch < 2u; ++ch) {
            Sdr_IirDecim_Init(&s_zoom_iir[s][ch], sdr_spectrum_zoom_iir_sos,
                              SDR_SPECTRUM_ZOOM_IIR_SECTIONS,
                              s_zoom_state[s][ch], s_zoom_scratch);
        }
    }
    s_fftzoomcw   = 0u;
    s_zoom_active = 0u;

    if (App_Scheduler_Add(Sdr_Spectrum_Task, SDR_SPECTRUM_PERIOD_MS) != 0) {
        LOG_WARN("spectrum task not registered");
    }
    if (App_Scheduler_AddEvent(spectrum_calc_event,
                               APP_SCHED_EV_SPECTRUM_CALC) != 0) {
        LOG_WARN("spectrum calc not registered");
    }
}

const float * Sdr_Spectrum_Get_Db(void) {
    return s_db;
}

const float Sdr_Spectrum_Get_S_meter(void) {
    return s_meter;
}

float Sdr_Spectrum_Get_Noise_Db(void) {
    return s_noise_db;
}

float Sdr_Spectrum_Get_Noise_Lin(void) {
    return s_noise_lin;
}

bool Sdr_Spectrum_Is_Noise_Valid(void) {
    return s_noise_valid;
}

float Sdr_Spectrum_Get_Demod_Noise_Est_Db(void) {
    return s_noise_db + noise_spec_offset(s_modulation);
}
