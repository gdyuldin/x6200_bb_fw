#include "app_radio.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>

#include "app_alc.h"
#include "app_event.h"
#include "app_ptt.h"
#include "app_fpga.h"
#include "app_mic_pre.h"
#include "app_protect.h"
#include "app_radio_rfpath.h"
#include "app_radio_state.h"
#include "app_scheduler.h"
#include "app_stream.h"
#include "app_telemetry.h"
#include "board_config.h"
#include "bsp_irq.h"
#include "bsp_log.h"
#include "bsp_board.h"
#include "drv_codec.h"

#include "arm_math.h"
#include "bsp_gpio.h"
#include "bsp_time.h"
#include "main.h"
#include "drv_fpga.h"
#include "sdr_agc.h"
#include "sdr_am.h"
#include "sdr_audio_eq.h"
#include "sdr_audio_resample.h"
#include "sdr_cw.h"
#include "sdr_nb.h"
#include "sdr_nbfm.h"
#include "sdr_notch.h"
#include "sdr_nr.h"
#include "sdr_resample.h"
#include "sdr_rx.h"
#include "sdr_squelch.h"
#include "sdr_spectrum.h"
#include "sdr_ssb.h"
#include "sdr_tx.h"
#include "sdr_two_tone.h"
#include "sdr_wfm.h"

#include "app_tx_monitor.h"

#define LOG_TAG "app.radio"

#define Q31_SCALE (2147483648.0f)

/* Fixed codec PGA for the host line-in (IN3_R) when TX is keyed by the host
 * `mtx` flag. It is independent of the host gain setting used by the voice_rec
 * loop; tune on hardware. */
#define APP_RADIO_TX_HOST_IN_GAIN 0x00u

/* Time to let the LPF relay sequence and the analog TX path settle after a band
 * change. Used for the FPGA TX mute and for delaying CW generation start. */
#define APP_RADIO_TX_RELAY_SETTLE_MS 120u

/* Host DEMOD stream level normalizer: a slow gain from the spectrum noise
 * estimate so the band noise sits near APP_RADIO_STREAM_NOISE_DBFS, leaving
 * int16 headroom for strong signals. Tune the target and the slew on hardware. */
#define APP_RADIO_STREAM_NOISE_DBFS  (-60.0f)
#define APP_RADIO_STREAM_GAIN_MIN_DB (-60.0f)
#define APP_RADIO_STREAM_GAIN_MAX_DB (60.0f)
#define APP_RADIO_STREAM_SLEW_DB     0.02f
#define APP_RADIO_STREAM_NOISE_DOWN  0.002f
#define APP_RADIO_STREAM_NOISE_UP    0.0005f

static AppRadioMode      s_radio_mode = APP_RADIO_MODE_OFF;

/* TX path settle window, opened at TX entry only when the LPF band changes. */
static uint32_t s_tx_settle_until_ms;

static volatile uint32_t s_aic_samples;

/* TX modulation mode: inactive VFO when split, active VFO otherwise. Only the
 * TX modulator consumes it; RX demodulation and the spectrum keep the
 * active-VFO mode. */
static SdrModulation s_tx_mode = SDR_MOD_LSB;

/* TX request state pushed by the PTT arbiter. The winning source selects the
 * TX audio input; a calibration request also inhibits the TX signal path. Read
 * from the main loop (audio) and the I2S DMA ISR (inhibit). */
static AppPttSource  s_tx_source = APP_PTT_SOURCE_NONE;
static volatile bool s_tx_signal_inhibit;

/* Tune carrier used by the ATU and the SWR scan. The envelope ramps between 0
 * and 1 over APP_RADIO_TUNE_RAMP_MS so a relay blank is a smooth fade rather
 * than a hard gate; carrier_on is the ISR-visible target written by
 * App_Radio_SetTuneCarrier(). */
#define APP_RADIO_TUNE_RAMP_MS 1u

typedef struct {
    volatile bool carrier_on;
    float         env;
    float         env_step;
} AppRadioCarrier;

typedef enum {
    APP_RADIO_TX_IN_NONE = 0,
    APP_RADIO_TX_IN_MIC,
    APP_RADIO_TX_IN_USB,
    APP_RADIO_TX_IN_HOST
} AppRadioTxInput;

static AppRadioCarrier s_carrier;
static AppRadioTxInput s_tx_audio_in = APP_RADIO_TX_IN_NONE;

/* TX publish staging: convert one I2S block of float I/Q to Q1.31 before
 * handing it to the FPGA driver. Small fixed buffers keep the conversion off
 * the stack in the I2S DMA ISR. */
static int32_t  s_tx_pub_i[DRV_CODEC_BLOCK_FRAMES];
static int32_t  s_tx_pub_q[DRV_CODEC_BLOCK_FRAMES];
static float    s_tx_pub_f_i[DRV_CODEC_BLOCK_FRAMES];
static float    s_tx_pub_f_q[DRV_CODEC_BLOCK_FRAMES];
/* Samples rejected by the TX staging ring since the last housekeeping log.
 * Accumulated atomically; never logged from the ISR. */
static volatile uint32_t s_tx_rejected;

static bool     s_hp_initialized;
static bool     s_hp_candidate;
static bool     s_hp_stable;
static uint32_t s_hp_change_ms;
static bool     s_speaker_written;
static bool     s_speaker_last;

/* Codec audio configuration last written by App_Radio_ApplyAudioConfig/ForTx.
 * s_applied_mic is the resolved type (BUILTIN/HANDLE), not the raw micsel. */
static DrvCodecInputL s_applied_input;
static uint8_t        s_applied_gain = 0;
static uint8_t        s_applied_mic;
static uint8_t        s_applied_loutg;
static bool           s_loutg_valid;
static int8_t         s_applied_hpr_gain;
static bool           s_applied_hpr_mute;
static bool           s_hpr_valid;
static DrvCodecInputR s_applied_input_r;
static uint8_t        s_applied_gain_r;
static bool           s_input_r_valid;
static DrvCodecHprSource s_applied_hpr_source;
static bool           s_hpr_source_valid;

static float s_mic_audio[DRV_CODEC_BLOCK_FRAMES] __attribute__((aligned(32)));
static float s_in_audio[DRV_CODEC_BLOCK_FRAMES];
static float s_mon_audio[DRV_CODEC_BLOCK_FRAMES];
static float s_rx_audio[DRV_CODEC_BLOCK_FRAMES];

/* Host stream: the demodulated 24 kHz tap accumulator with its level
 * normalizer, the current sidetone block for the AUDIO tap, and the host
 * playback route staging into the 48 kHz DAC block. */
typedef struct {
    float    noise_db;
    float    gain_db;
    bool     primed;
    uint32_t acc_len;
    float    acc[APP_STREAM_FRAME_SAMPLES];
    const float *sidetone;
} AppRadioStream;

static AppRadioStream s_stream;
static float s_stream_mix24[SDR_AUDIO_BLOCK_24K];
static AppStreamTapPoint s_applied_tap = APP_STREAM_TAP_DEMOD;
static int16_t s_play_i16[SDR_AUDIO_BLOCK_24K];
static float   s_play_f24[SDR_AUDIO_BLOCK_24K];
static float   s_play_48[DRV_CODEC_BLOCK_FRAMES];

/* Host microphone route: raw microphone staged down to 24 kHz and accumulated
 * into a MIC frame; host transmit route: host audio staged up to 48 kHz for
 * the modulator. */
static struct {
    float    f24[SDR_AUDIO_BLOCK_24K];
    int16_t  i16[APP_STREAM_FRAME_SAMPLES];
    uint32_t acc_len;
} s_mic;
static int16_t s_txin_i16[SDR_AUDIO_BLOCK_24K];
static float   s_txin_f24[SDR_AUDIO_BLOCK_24K];
static float   s_txin_48[DRV_CODEC_BLOCK_FRAMES];

static SdrAudioDecim  s_mic_decim;
static float          s_mic_decim_state[SDR_AUDIO_DECIM_48_STATE_LEN]
    __attribute__((aligned(32)));
static SdrAudioInterp s_txin_interp;
static float          s_txin_interp_state[SDR_AUDIO_INTERP_24_STATE_LEN]
    __attribute__((aligned(32)));
static SdrAudioInterp s_play_interp;
static float          s_play_interp_state[SDR_AUDIO_INTERP_24_STATE_LEN]
    __attribute__((aligned(32)));

/* Clamp a normalized float sample to int16 with symmetric full scale. */
static int16_t audio_f32_to_i16(float v) {
    float s = v * 32767.0f;

    if (s > 32767.0f) {
        s = 32767.0f;
    } else if (s < -32768.0f) {
        s = -32768.0f;
    }
    return (int16_t)s;
}

/* Accumulate one 24 kHz block into the host DEMOD frame. Caller owns the
 * route check and the content (raw demod or recording mix). */
static void radio_stream_push_24k(const float *samples) {
    int16_t pcm[APP_STREAM_FRAME_SAMPLES];

    if (s_stream.acc_len + SDR_AUDIO_BLOCK_24K > APP_STREAM_FRAME_SAMPLES) {
        s_stream.acc_len = 0u;
    }
    for (uint32_t i = 0u; i < SDR_AUDIO_BLOCK_24K; i++) {
        s_stream.acc[s_stream.acc_len + i] = samples[i];
    }
    s_stream.acc_len += SDR_AUDIO_BLOCK_24K;
    if (s_stream.acc_len < APP_STREAM_FRAME_SAMPLES) {
        return;
    }
    s_stream.acc_len = 0u;

    for (uint32_t i = 0u; i < APP_STREAM_FRAME_SAMPLES; i++) {
        pcm[i] = audio_f32_to_i16(s_stream.acc[i]);
    }
    App_Stream_SendAudio(APP_STREAM_FRAME_DEMOD, pcm, APP_STREAM_FRAME_SAMPLES);
}

/* Queue silence in the recording stream so the host keeps a continuous
 * timeline while a TX branch has no monitor audio. */
static void radio_stream_push_silence(void) {
    for (uint32_t i = 0u; i < SDR_AUDIO_BLOCK_24K; i++) {
        s_stream_mix24[i] = 0.0f;
    }
    radio_stream_push_24k(s_stream_mix24);
}

/* Slow normalizer gain for the DEMOD stream: the spectrum noise estimate is
 * smoothed, the gain aims the band noise at APP_RADIO_STREAM_NOISE_DBFS and
 * slews toward it. Returns the linear gain. */
static float radio_stream_gain(void) {
    float target_db;
    float step;

    if (Sdr_Spectrum_Is_Noise_Valid()) {
        float nz = Sdr_Spectrum_Get_Demod_Noise_Est_Db();

        if (!s_stream.primed) {
            s_stream.noise_db = nz;
            s_stream.primed   = true;
        } else if (nz < s_stream.noise_db) {
            s_stream.noise_db +=
                (nz - s_stream.noise_db) * APP_RADIO_STREAM_NOISE_DOWN;
        } else {
            s_stream.noise_db +=
                (nz - s_stream.noise_db) * APP_RADIO_STREAM_NOISE_UP;
        }
    }

    target_db = APP_RADIO_STREAM_NOISE_DBFS - s_stream.noise_db;
    if (target_db < APP_RADIO_STREAM_GAIN_MIN_DB) {
        target_db = APP_RADIO_STREAM_GAIN_MIN_DB;
    } else if (target_db > APP_RADIO_STREAM_GAIN_MAX_DB) {
        target_db = APP_RADIO_STREAM_GAIN_MAX_DB;
    }

    step = target_db - s_stream.gain_db;
    if (step > APP_RADIO_STREAM_SLEW_DB) {
        step = APP_RADIO_STREAM_SLEW_DB;
    } else if (step < -APP_RADIO_STREAM_SLEW_DB) {
        step = -APP_RADIO_STREAM_SLEW_DB;
    }
    s_stream.gain_db += step;

    return Sdr_Db2Lin(s_stream.gain_db);
}

/* Demodulated 24 kHz tap: normalizes, accumulates a frame and queues it as a
 * DEMOD frame when the route is enabled. Runs in the I2S DMA ISR. The raw tap
 * is always normalized to a constant noise floor; the processed tap already
 * carries the AGC, so it is normalized only while the AGC is off. Only the
 * processed tap carries the CW sidetone; the raw tap stays clean for host
 * decoding. */
static void radio_demod_tap(SdrRxTapPoint point, const float *samples,
                            uint32_t n, void *ctx) {
    AppRadioStream *st = ctx;
    const float    *sidetone;
    float           gain;

    if (st == 0 || n != SDR_AUDIO_BLOCK_24K) {
        return;
    }
    if ((App_Stream_GetHostAudioRoutes() & APP_STREAM_ROUTE_DEMOD) == 0u) {
        return;
    }
    if (s_radio_mode != APP_RADIO_MODE_RX) {
        return;
    }

    gain = radio_stream_gain();
    if (point == SDR_RX_TAP_AUDIO) {
        if (Sdr_AGC_IsEnabled()) {
            gain = 1.0f;
        } else {
            gain /= Sdr_AGC_Get_Off_Gain_Lin();
        }
    }

    /* The sidetone is a pure tone below the 24 kHz Nyquist, so every other
     * sample is enough; it is not scaled by the stream normalizer. */
    sidetone = (point == SDR_RX_TAP_AUDIO) ? st->sidetone : 0;
    for (uint32_t i = 0u; i < n; i++) {
        s_stream_mix24[i] = samples[i] * gain +
                            (sidetone ? sidetone[2u * i] : 0.0f);
    }
    radio_stream_push_24k(s_stream_mix24);
}

/* Raw microphone tap: the left ADC at 48 kHz, decimated to 24 kHz and
 * accumulated into a MIC frame when the route is enabled and the microphone is
 * the active capture source. Runs in the I2S DMA ISR. */
static void radio_mic_tap(const float *mic48, bool mic_active) {
    if ((App_Stream_GetHostAudioRoutes() & APP_STREAM_ROUTE_MIC) == 0u ||
        !mic_active) {
        s_mic.acc_len = 0u;
        return;
    }

    /* The raw microphone, without the local modulation preamp, so a host codec
     * that feeds it back through the transmit chain does not clip. */
    if (Sdr_Audio_Decim_Process(&s_mic_decim, mic48, DRV_CODEC_BLOCK_FRAMES,
                                s_mic.f24) != SDR_AUDIO_BLOCK_24K) {
        return;
    }
    if (s_mic.acc_len + SDR_AUDIO_BLOCK_24K > APP_STREAM_FRAME_SAMPLES) {
        s_mic.acc_len = 0u;
    }
    for (uint32_t i = 0u; i < SDR_AUDIO_BLOCK_24K; i++) {
        s_mic.i16[s_mic.acc_len + i] = audio_f32_to_i16(s_mic.f24[i]);
    }
    s_mic.acc_len += SDR_AUDIO_BLOCK_24K;
    if (s_mic.acc_len < APP_STREAM_FRAME_SAMPLES) {
        return;
    }
    s_mic.acc_len = 0u;
    App_Stream_SendAudio(APP_STREAM_FRAME_MIC, s_mic.i16, APP_STREAM_FRAME_SAMPLES);
}

/* Host transmit route: read a 24 kHz frame from the host and interpolate it to
 * the 48 kHz modulator input. A shortfall is silence and bumps the underrun
 * counter. Runs in the I2S DMA ISR. */
static void radio_txin_inject(float *in_audio, unsigned n_samples) {
    if (App_Stream_ReadAudio(APP_STREAM_FRAME_TXIN, s_txin_i16,
                             SDR_AUDIO_BLOCK_24K) == SDR_AUDIO_BLOCK_24K) {
        for (uint32_t k = 0u; k < SDR_AUDIO_BLOCK_24K; k++) {
            s_txin_f24[k] = (float)s_txin_i16[k] * (1.0f / 32768.0f);
        }
        Sdr_Audio_Interp_Process(&s_txin_interp, s_txin_f24,
                                 SDR_AUDIO_BLOCK_24K, s_txin_48);
        for (unsigned i = 0u; i < n_samples; i++) {
            in_audio[i] = s_txin_48[i];
        }
    } else {
        for (unsigned i = 0u; i < n_samples; i++) {
            in_audio[i] = 0.0f;
        }
    }
}

/* Read one host PLAY frame and interpolate it to 48 kHz; returns false with no
 * audio on a shortfall. Runs in the I2S DMA ISR. */
static bool radio_play_fetch(float *out48) {
    if (App_Stream_ReadAudio(APP_STREAM_FRAME_PLAY, s_play_i16,
                             SDR_AUDIO_BLOCK_24K) != SDR_AUDIO_BLOCK_24K) {
        return false;
    }
    for (uint32_t k = 0u; k < SDR_AUDIO_BLOCK_24K; k++) {
        s_play_f24[k] = (float)s_play_i16[k] * (1.0f / 32768.0f);
    }
    Sdr_Audio_Interp_Process(&s_play_interp, s_play_f24, SDR_AUDIO_BLOCK_24K,
                             out48);
    return true;
}

/*
 * Publish one modulator output block. Called from the I2S DMA ISR by the future
 * TX modulator. Every float sample goes to the spectrum first (the spectrum
 * shows the generated TX signal, not only the part the driver accepted), then
 * the block is converted to Q1.31 and copied into the FPGA staging ring in
 * chunks. A short acceptance is counted and logged later from housekeeping; no
 * log, block or divide happens here.
 */
void App_Radio_TxPublish(const float *i, const float *q, uint32_t count) {
    uint32_t offset;
    uint32_t accepted;
    float    out_scale;

    if (i == NULL || q == NULL || count == 0u) {
        return;
    }

    Sdr_Spectrum_AppendTx(i, q, count);

    /* The spectrum stays pre-regulation; only the output stage is scaled. The
     * ALC also consumes this block's IQ statistics for its feed-forward path.
     * App_Alc_GetOutputScale() applies k_mod and the per-band level offset once,
     * at the float -> Q1.31 FPGA boundary. */
    out_scale = App_Alc_GetOutputScale(i, q, count) * Q31_SCALE;

    accepted = 0u;
    for (offset = 0u; offset < count; offset += DRV_CODEC_BLOCK_FRAMES) {
        uint32_t n = count - offset;

        if (n > DRV_CODEC_BLOCK_FRAMES) {
            n = DRV_CODEC_BLOCK_FRAMES;
        }
        for (uint32_t k = 0; k < n; ++k) {
            s_tx_pub_i[k] =
                (int32_t)(i[offset + k] * out_scale);
            s_tx_pub_q[k] =
                (int32_t)(q[offset + k] * out_scale);
        }
        /* A full ring rejects the rest of the block; the loop still converts
         * every chunk so the spectrum always sees the complete TX signal. */
        accepted += Drv_Fpga_TxWrite(s_tx_pub_i, s_tx_pub_q, n);
    }

    if (accepted < count) {
        uint32_t key = Bsp_Irq_SaveLow();

        s_tx_rejected += count - accepted;
        Bsp_Irq_RestoreLow(key);
    }
}

void App_Radio_LogTxDrops(void) {
    uint32_t rejected;
    uint32_t key = Bsp_Irq_SaveLow();

    rejected     = s_tx_rejected;
    s_tx_rejected = 0u;
    Bsp_Irq_RestoreLow(key);

    if (rejected != 0u) {
        LOG_WARN("tx staging overflow: %u samples", (unsigned)rejected);
    }
}

/* Fill one block of the tune carrier: a ramped DC envelope on
 * I, zero on Q. Runs in the I2S DMA ISR. */
static void radio_tune_carrier_block(uint32_t n, float *i, float *q) {
    float target = s_carrier.carrier_on ? 1.0f : 0.0f;

    for (uint32_t k = 0u; k < n; ++k) {
        if (s_carrier.env < target) {
            s_carrier.env += s_carrier.env_step;
            if (s_carrier.env > target) {
                s_carrier.env = target;
            }
        } else if (s_carrier.env > target) {
            s_carrier.env -= s_carrier.env_step;
            if (s_carrier.env < target) {
                s_carrier.env = target;
            }
        }
        i[k] = s_carrier.env;
        q[k] = 0.0f;
    }
}

/* Select the single TX audio input. MTX always takes the host line-in, CIVPTT
 * and digital modes take the USB line-in, and voice modes take the microphone.
 * Tune carriers and CW do not use audio. */
static AppRadioTxInput audio_tx_input_select(AppPttSource source, SdrModulation mode) {
    if (source == APP_PTT_SOURCE_ATU_TUNE ||
        source == APP_PTT_SOURCE_SWR_SCAN ||
        source == APP_PTT_SOURCE_TWO_TONE ||
        mode == SDR_MOD_CW || mode == SDR_MOD_CWR) {
        return APP_RADIO_TX_IN_NONE;
    }
    if (source == APP_PTT_SOURCE_MTX) {
        return APP_RADIO_TX_IN_HOST;
    }
    if (source == APP_PTT_SOURCE_CIVPTT ||
        mode == SDR_MOD_LSB_D || mode == SDR_MOD_USB_D) {
        return APP_RADIO_TX_IN_USB;
    }
    return APP_RADIO_TX_IN_MIC;
}

static void radio_block_cb(const int32_t *in_audio_buf, int32_t *out_audio_buf, unsigned n_samples,
                           void *ctx) {
    (void)ctx;

    AppStreamTapPoint tap = App_Stream_GetDemodTap();

    /* Mirror the host tap-point setting into the RX DSP; a no-op when it has
     * not changed. A tap switch changes the stream content, so drop any
     * partial frame. */
    Sdr_Rx_SetAudioTapPoint(tap == APP_STREAM_TAP_AUDIO ? SDR_RX_TAP_AUDIO
                                                        : SDR_RX_TAP_DEMOD);
    if (tap != s_applied_tap) {
        s_applied_tap    = tap;
        s_stream.acc_len = 0u;
    }

    float *sidetone = Sdr_CW_KeyerUpdate();
    s_stream.sidetone = sidetone;

    s_aic_samples += n_samples;

    bool out_filled = false;

    /* The AUDIO tap is the recording stream: it carries the local monitor
     * content in both directions. */
    bool stream_record = tap == APP_STREAM_TAP_AUDIO &&
                         (App_Stream_GetHostAudioRoutes() &
                          APP_STREAM_ROUTE_DEMOD) != 0u &&
                         n_samples == DRV_CODEC_BLOCK_FRAMES;

    /* TX modulation mode: inactive VFO when split, active VFO otherwise. Only
     * the modulator consumes it; RX demodulation and the spectrum keep the
     * active-VFO mode. */
    if (s_radio_mode == APP_RADIO_MODE_TX) {
        SdrModulation tx_mode = App_RadioState_GetTxMode();
        if (tx_mode != s_tx_mode) {
            s_tx_mode = tx_mode;
        }
    }

    /* Build the modulation input from the stereo ADC pair. The PTT source and
     * modulation select one input: MTX takes the host line-in (right ADC),
     * CIVPTT and digital modes take the USB line-in (left ADC), and voice modes
     * take the microphone (left ADC). Tune carriers and CW use no audio. */
    float audio_in_q31_to_f = 1.0f / Q31_SCALE;
    AppRadioTxInput tx_in = s_radio_mode == APP_RADIO_MODE_TX
                             ? s_tx_audio_in
                             : APP_RADIO_TX_IN_NONE;
    float left_in_k  = 0.0f;
    float right_in_k = 0.0f;
    /* Microphone preamp applied to the mic audio after the shared EQ; the raw
     * microphone itself is kept at unity. */
    float mic_pre    = 1.0f;

    switch (tx_in) {
    case APP_RADIO_TX_IN_MIC:
        mic_pre   = 10.0f;
        left_in_k = audio_in_q31_to_f;
        break;
    case APP_RADIO_TX_IN_USB:
        left_in_k = audio_in_q31_to_f;
        break;
    case APP_RADIO_TX_IN_HOST:
        right_in_k = audio_in_q31_to_f;
        break;
    case APP_RADIO_TX_IN_NONE:
    default:
        break;
    }

    /* The microphone is the active capture source for the hand microphone in
     * transmit and for the voice-recording loop in receive. */
    bool mic_active = tx_in == APP_RADIO_TX_IN_MIC ||
                      (s_radio_mode == APP_RADIO_MODE_RX &&
                       App_RadioState_GetVoiceRec());
    if (mic_active) {
        left_in_k = audio_in_q31_to_f;
    }

    for (size_t i = 0; i < n_samples; i++) {
        s_mic_audio[i] = (float)in_audio_buf[2 * i] * left_in_k;
    }

    /* Microphone EQ applies to both microphone branches: transmit and voice
     * recording. The USB and host inputs bypass it. */
    if (mic_active) {
        if (s_applied_mic == (uint8_t)APP_RADIO_MIC_HANDLE) {
            // App_MicPre_Process(s_mic_audio, n_samples);
        }
        Sdr_AudioEq_Process(SDR_AUDIO_EQ_MIC, s_mic_audio, n_samples);
    }

    for (size_t i = 0; i < n_samples; i++) {
        s_in_audio[i] = s_mic_audio[i] * mic_pre +
                        (float)in_audio_buf[2 * i + 1] * right_in_k;
    }

    /* Host audio routes. In transmit, the host input replaces the modulator
     * audio for any audio-carrying source. */
    bool txin_active = s_radio_mode == APP_RADIO_MODE_TX &&
                       tx_in != APP_RADIO_TX_IN_NONE &&
                       (App_Stream_GetHostAudioRoutes() & APP_STREAM_ROUTE_TXIN) != 0u;

    radio_mic_tap(s_mic_audio, mic_active);
    if (txin_active) {
        radio_txin_inject(s_in_audio, n_samples);
    }

    /* One multiplier per DAC per block: left DAC (HPR + host) and
        * right DAC (USB/LOR). No I2C or state reads in the loop. */
    float left_audio_out_k  = App_RadioState_GetLeftDacScale() * Q31_SCALE;
    float right_audio_out_k = App_RadioState_GetRightDacScale() * Q31_SCALE;


    if (s_radio_mode == APP_RADIO_MODE_RX) {
        if (App_RadioState_GetVoiceRec()) {
            /* Voice recording: neither demodulation nor modulation runs. The
             * left ADC (microphone, after the microphone EQ) goes to the left
             * DAC and the right ADC (host line-in) to the right DAC, both with
             * the same block scale as the modulation input. s_in_audio stays a
             * TX-only buffer. */
            if ((App_Stream_GetHostAudioRoutes() & APP_STREAM_ROUTE_PLAY) != 0u) {
                /* Host playback route: the recovered host audio drives the
                 * speaker in place of the local monitor passthrough. */
                bool play_ok = radio_play_fetch(s_play_48);

                for (size_t i = 0; i < n_samples; i++) {
                    float sample = play_ok ? s_play_48[i] : 0.0f;
                    out_audio_buf[2u * i] =
                        clip_q63_to_q31(sample * left_audio_out_k);
                    out_audio_buf[2u * i + 1] =
                        clip_q63_to_q31(sample * right_audio_out_k);
                }
            } else {
                const float mic_k  = 20.0f * left_audio_out_k;
                const float host_k = audio_in_q31_to_f * right_audio_out_k;

                for (size_t i = 0; i < n_samples; i++) {
                    out_audio_buf[2u * i] =
                        clip_q63_to_q31((q63_t)(s_mic_audio[i] * mic_k));
                    out_audio_buf[2u * i + 1] =
                        clip_q63_to_q31((q63_t)((float)in_audio_buf[2 * i + 1] * host_k));
                }
            }
            out_filled = true;
        } else if (Sdr_Rx_Process(s_rx_audio, DRV_CODEC_BLOCK_FRAMES)) {
            bool  play_mode = (App_Stream_GetHostAudioRoutes() &
                               APP_STREAM_ROUTE_PLAY) != 0u;
            bool  play_ok   = false;

            /* Host playback route: replace the local demodulated audio with the
             * host PLAY stream, interpolated 24 -> 48 kHz; a shortfall is
             * silence. Without the route the local audio is used. */
            if (play_mode) {
                play_ok = radio_play_fetch(s_play_48);
            }

            for (size_t i = 0; i < DRV_CODEC_BLOCK_FRAMES; i++) {
                float sample = play_mode ? (play_ok ? s_play_48[i] : 0.0f)
                                         : s_rx_audio[i];
                if (sidetone) {
                    sample += sidetone[i];
                }
                out_audio_buf[2u * i]     = clip_q63_to_q31(sample * left_audio_out_k);
                out_audio_buf[2u * i + 1] = clip_q63_to_q31(sample * right_audio_out_k);
            }
            out_filled = true;
        }
    } else if (s_radio_mode == APP_RADIO_MODE_TX) {
        /*
         * Modulate one block and publish the I/Q to the TX staging ring and the
         * TX spectrum. The tune-carrier branch bypasses the modulator; the TX
         * audio monitor below stays silent.
         */

        if (s_tx_source == APP_PTT_SOURCE_TWO_TONE) {
            /* Two-tone calibration: the generator feeds the publish path
             * directly. The ALC bypass keeps the amplitude open-loop, so the
             * published peak is exactly the commanded IQ amplitude. */
            Sdr_TwoTone_Process(DRV_CODEC_BLOCK_FRAMES, s_tx_pub_f_i,
                                s_tx_pub_f_q);
            App_Radio_TxPublish(s_tx_pub_f_i, s_tx_pub_f_q,
                                DRV_CODEC_BLOCK_FRAMES);
            if (stream_record) {
                radio_stream_push_silence();
            }
        } else if (s_tx_source == APP_PTT_SOURCE_ATU_TUNE ||
            s_tx_source == APP_PTT_SOURCE_SWR_SCAN) {
            /* Tune carrier: no modulator, no monitor audio. The envelope
             * blank (App_Radio_SetTuneCarrier(false)) owns the relay-switch mute
             * instead of s_tx_signal_inhibit. */
            radio_tune_carrier_block(DRV_CODEC_BLOCK_FRAMES, s_tx_pub_f_i,
                                    s_tx_pub_f_q);
            App_Radio_TxPublish(s_tx_pub_f_i, s_tx_pub_f_q,
                                DRV_CODEC_BLOCK_FRAMES);
            if (stream_record) {
                radio_stream_push_silence();
            }
        } else {
            Sdr_Tx_Process(s_in_audio, DRV_CODEC_BLOCK_FRAMES, s_tx_mode,
                           tx_in == APP_RADIO_TX_IN_MIC || txin_active,
                           s_tx_pub_f_i, s_tx_pub_f_q, s_mon_audio);

            if (!s_tx_signal_inhibit) {
                App_Radio_TxPublish(s_tx_pub_f_i, s_tx_pub_f_q,
                                    DRV_CODEC_BLOCK_FRAMES);
            }

            /* Monitor level scales only the modulated-signal monitor; the
             * sidetone keeps the same gain as in the RX/training path. */
            float mon_k = App_RadioState_GetMonitorK();
            for (unsigned i = 0; i < n_samples; ++i) {
                float sample = s_mon_audio[i] * mon_k;
                if (sidetone) {
                    sample += sidetone[i];
                }
                if (stream_record && (i & 1u) == 0u) {
                    s_stream_mix24[i >> 1] = sample;
                }
                out_audio_buf[2u * i] = clip_q63_to_q31(sample * left_audio_out_k);
                out_audio_buf[2u * i + 1] = clip_q63_to_q31(sample * right_audio_out_k);
            }
            if (stream_record) {
                radio_stream_push_24k(s_stream_mix24);
            }
            out_filled = true;
        }
    }

    if (!out_filled) {
        for (unsigned i = 0; i < n_samples; ++i) {
            out_audio_buf[2u * i]     = 0;
            out_audio_buf[2u * i + 1] = 0;
        }
    }

    Sdr_Spectrum_Process();
}

void App_Radio_UpdateSpeaker(void) {
    bool     connected;
    bool     att;
    uint32_t now;

    connected = Bsp_Gpio_Read((BspPin){HEADPHONE_DETECT_GPIO_Port,
                                       HEADPHONE_DETECT_Pin}) == GPIO_PIN_RESET;
    now       = Bsp_Time_GetMs();

    if (!s_hp_initialized) {
        s_hp_candidate   = connected;
        s_hp_stable      = connected;
        s_hp_change_ms   = now;
        s_hp_initialized = true;
    } else if (connected != s_hp_candidate) {
        s_hp_candidate = connected;
        s_hp_change_ms = now;
    } else if (s_hp_candidate != s_hp_stable &&
               (now - s_hp_change_ms) >= 200u) {
        s_hp_stable = s_hp_candidate;
        LOG_DEBUG("headphone %s", s_hp_stable ? "connected" : "disconnected");
    }

    att = !s_hp_stable ? false : App_RadioState_GetSpmode();

    if (!s_speaker_written || att != s_speaker_last) {
        Bsp_Gpio_Write((BspPin){AUDIO_OUT_ATT_GPIO_Port, AUDIO_OUT_ATT_Pin},
                       att ? GPIO_PIN_RESET : GPIO_PIN_SET);
        s_speaker_written = true;
        s_speaker_last    = att;
        LOG_DEBUG("speaker %s (hp %u, spmode %u)", att ? "off" : "on",
                  (unsigned)s_hp_stable,
                  (unsigned)App_RadioState_GetSpmode());
    }
}

static void audio_apply_input_gain(DrvCodecInputL input, uint8_t gain) {
    int rc;

    if (input != s_applied_input) {
        rc = Drv_Codec_SetInputL(input);
        if (rc == 0) {
            s_applied_input = input;
            LOG_DEBUG("audio input %u", (unsigned)input);
        } else {
            LOG_WARN("audio input %u failed (%d)", (unsigned)input, rc);
        }
    }
    if (gain != s_applied_gain) {
        rc = Drv_Codec_SetInGainL(gain);
        if (rc == 0) {
            s_applied_gain = gain;
            LOG_DEBUG("audio gain %u", (unsigned)gain);
        } else {
            LOG_WARN("audio gain %u failed (%d)", (unsigned)gain, rc);
        }
    }
}

static AppRadioMicSel audio_resolve_mic(void) {
    uint8_t sel = App_RadioState_GetMicSel();

    if (sel == (uint8_t)APP_RADIO_MIC_AUTO) {
        return Bsp_Board_IsExtMicConnected() ? APP_RADIO_MIC_HANDLE
                                             : APP_RADIO_MIC_BUILTIN;
    }
    return (AppRadioMicSel)sel;
}

static void audio_apply_mic(void) {
    AppRadioMicSel mic = audio_resolve_mic();

    if (mic == APP_RADIO_MIC_HANDLE) {
        audio_apply_input_gain(DRV_CODEC_IN_L_HMIC, App_RadioState_GetHmicg());
    } else {
        audio_apply_input_gain(DRV_CODEC_IN_L_IMIC, App_RadioState_GetImicg());
    }
    App_MicPre_SetEnabled(mic == APP_RADIO_MIC_HANDLE);
    if (s_applied_mic != (uint8_t)mic) {
        s_applied_mic = (uint8_t)mic;
        LOG_DEBUG("audio mic %u", (unsigned)mic);
    }
}

static void audio_apply_usb(void) {
    App_MicPre_SetEnabled(false);
    audio_apply_input_gain(DRV_CODEC_IN_L_USB, App_RadioState_GetLing());
}

static void audio_apply_loutg(void) {
    uint8_t loutg = App_RadioState_GetLoutg();
    int     rc;

    if (s_loutg_valid && loutg == s_applied_loutg) {
        return;
    }
    rc = Drv_Codec_SetLORGain(true, (int8_t)(loutg - 5));
    if (rc == 0) {
        s_applied_loutg = loutg;
        s_loutg_valid   = true;
        LOG_DEBUG("audio loutg %u", (unsigned)loutg);
    } else {
        LOG_WARN("audio loutg %u failed (%d)", (unsigned)loutg, rc);
    }
}

static void audio_apply_hpr(void) {
    int8_t gain = App_RadioState_GetHprGainDb();
    bool   mute = App_RadioState_IsMuted();
    int    rc;

    if (s_hpr_valid && gain == s_applied_hpr_gain && mute == s_applied_hpr_mute) {
        return;
    }
    rc = Drv_Codec_SetHPRGain(!mute, gain);
    if (rc == 0) {
        s_applied_hpr_gain = gain;
        s_applied_hpr_mute = mute;
        s_hpr_valid        = true;
        LOG_DEBUG("audio hpr gain %d mute %u", (int)gain, (unsigned)mute);
    } else {
        LOG_WARN("audio hpr gain %d failed (%d)", (int)gain, rc);
    }
}

static void audio_apply_input_r(DrvCodecInputR input, uint8_t gain) {
    int rc;

    if (s_input_r_valid && input == s_applied_input_r &&
        gain == s_applied_gain_r) {
        return;
    }
    rc = Drv_Codec_SetInputR(input);
    if (rc != 0) {
        LOG_WARN("audio input r %u failed (%d)", (unsigned)input, rc);
        return;
    }
    rc = Drv_Codec_SetInGainR(gain);
    if (rc != 0) {
        LOG_WARN("audio gain r %u failed (%d)", (unsigned)gain, rc);
        return;
    }
    s_applied_input_r = input;
    s_applied_gain_r  = gain;
    s_input_r_valid   = true;
    LOG_DEBUG("audio input r %u gain %u", (unsigned)input, (unsigned)gain);
}

static void audio_apply_hpr_source(DrvCodecHprSource source) {
    int rc;

    if (s_hpr_source_valid && source == s_applied_hpr_source) {
        return;
    }
    rc = Drv_Codec_SetHprSource(source);
    if (rc == 0) {
        s_applied_hpr_source = source;
        s_hpr_source_valid   = true;
        LOG_DEBUG("audio hpr source %u", (unsigned)source);
    } else {
        LOG_WARN("audio hpr source %u failed (%d)", (unsigned)source, rc);
    }
}

/* Voice recording: microphone to HPL (host), host line-in to HPR and LOR.
 * HPR and LOR share the right DAC, so the host signal also reaches USB. */
static void audio_apply_voice_rec(void) {
    audio_apply_mic();
    audio_apply_input_r(DRV_CODEC_IN_R_HOST, App_RadioState_GetLing());
    audio_apply_hpr_source(DRV_CODEC_HPR_SRC_DACR_P);
}

/* Normal RX: HPR and host share the left DAC, USB/LOR the right DAC. */
static void audio_apply_rx_normal(void) {
    audio_apply_mic();
    audio_apply_input_r(DRV_CODEC_IN_R_NONE, 0u);
    audio_apply_hpr_source(DRV_CODEC_HPR_SRC_DACL_N);
}

static void audio_apply_tx_input(void) {
    AppRadioTxInput input = audio_tx_input_select(s_tx_source,
                                                  App_RadioState_GetTxMode());

    s_tx_audio_in = input;
    switch (input) {
    case APP_RADIO_TX_IN_MIC:
        audio_apply_mic();
        audio_apply_input_r(DRV_CODEC_IN_R_NONE, 0u);
        break;
    case APP_RADIO_TX_IN_USB:
        audio_apply_usb();
        audio_apply_input_r(DRV_CODEC_IN_R_NONE, 0u);
        break;
    case APP_RADIO_TX_IN_HOST:
        audio_apply_input_gain(DRV_CODEC_IN_L_NONE, 0u);
        audio_apply_input_r(DRV_CODEC_IN_R_HOST, APP_RADIO_TX_HOST_IN_GAIN);
        App_MicPre_SetEnabled(false);
        break;
    case APP_RADIO_TX_IN_NONE:
    default:
        audio_apply_input_gain(DRV_CODEC_IN_L_NONE, 0u);
        audio_apply_input_r(DRV_CODEC_IN_R_NONE, 0u);
        App_MicPre_SetEnabled(false);
        break;
    }
}

void App_Radio_ApplyAudioConfig(void) {
    audio_apply_loutg();
    audio_apply_hpr();

    if (App_Radio_GetRadioMode() == APP_RADIO_MODE_TX) {
        audio_apply_tx_input();
    } else if (App_Radio_GetRadioMode() == APP_RADIO_MODE_RX) {
        if (App_RadioState_GetVoiceRec()) {
            audio_apply_voice_rec();
        } else {
            audio_apply_rx_normal();
        }
    }
}

void App_Radio_ApplyAudioForTx(void) {
    audio_apply_tx_input();
}

static void speaker_task(void) {
    App_Radio_UpdateSpeaker();
}

void App_Radio_SetTxSource(AppPttSource source) {
    s_tx_source         = source;
    s_tx_signal_inhibit = (source == APP_PTT_SOURCE_CALIB);
}

void App_Radio_SetTuneCarrier(bool on) {
    uint32_t key = Bsp_Irq_SaveLow();
    s_carrier.carrier_on = on;
    Bsp_Irq_RestoreLow(key);
}

int App_Radio_Init(void) {
    int rc;

    s_radio_mode  = APP_RADIO_MODE_OFF;

    s_carrier.carrier_on = false;
    s_carrier.env        = 0.0f;
    s_carrier.env_step   = 1.0f / ((float)APP_RADIO_TUNE_RAMP_MS *
                               (float)BOARD_AUDIO_SAMPLE_RATE_HZ / 1000.0f);

    Sdr_Resample_Init();
    Sdr_SSB_Init();
    Sdr_CW_Init();
    Sdr_AM_Init();
    Sdr_NBFM_Init();
    Sdr_WFM_Init();
    Sdr_AGC_Init();
    Sdr_NR_Init();
    Sdr_NB_Init();
    Sdr_Audio_Decim_Init(&s_mic_decim, s_mic_decim_state);
    Sdr_Audio_Interp_Init24To48(&s_txin_interp, s_txin_interp_state);
    Sdr_Audio_Interp_Init24To48(&s_play_interp, s_play_interp_state);
    Sdr_AudioEq_Init();
    Sdr_Notch_Init();
    Sdr_Rx_Init();
    Sdr_Rx_SetAudioTap(radio_demod_tap, &s_stream);
    Sdr_Squelch_Init();
    Sdr_Tx_Init();
    Sdr_TwoTone_Init();
    App_MicPre_Init();

    rc = Drv_Codec_Init();
    if (rc != 0) {
        LOG_ERROR("codec init failed (%d)", rc);
        return rc;
    }
    rc = Drv_Codec_SetInputL(DRV_CODEC_IN_L_HMIC);
    // rc = Drv_Codec_SetInputL(DRV_CODEC_IN_L_USB);
    if (rc != 0) {
        LOG_ERROR("set inputs failed (%d)", rc);
        return rc;
    }
    rc = Drv_Codec_SetInGainL(s_applied_gain);
    if (rc != 0) {
        LOG_ERROR("set gain failed (%d)", rc);
        return rc;
    }
    s_applied_input = DRV_CODEC_IN_L_HMIC;
    s_applied_mic   = APP_RADIO_MIC_HANDLE;
    App_MicPre_SetEnabled(true);
    s_applied_loutg = 0u;
    s_loutg_valid   = true;
    s_hpr_valid     = false;
    s_input_r_valid = false;
    s_hpr_source_valid = false;
    rc = Drv_Codec_SetBlockCallback(radio_block_cb, 0);
    if (rc != 0) {
        LOG_ERROR("set block callback failed (%d)", rc);
        return rc;
    }
    rc = Drv_Codec_Start();
    if (rc != 0) {
        LOG_ERROR("codec start failed (%d)", rc);
        return rc;
    }

    // Enable audio out
    Bsp_Gpio_Write((BspPin){AUDIO_OUT_EN_GPIO_Port, AUDIO_OUT_EN_Pin}, GPIO_PIN_SET);

    // Set external mic power (inverted)
    Bsp_Gpio_Write((BspPin){GPIOG, GPIO_PIN_13}, GPIO_PIN_RESET);

    Drv_Codec_SetHPLGain(true, 13); // HOST out
    Drv_Codec_SetLOLGain(false, 15);
    Drv_Codec_SetLORGain(true, -5); // USB out
    audio_apply_hpr();              // SPEAKER/phones, from the initial rxvol

    /* The radio stays APP_RADIO_MODE_OFF until the host configuration commits
     * (App_RadioState_Apply bring-up); no RF relays are driven here. */
    if (App_Scheduler_Add(speaker_task, 10u) != 0) {
        LOG_ERROR("speaker task add failed");
        return -1;
    }
    return 0;
}

int App_Radio_SetRadioMode(AppRadioMode radio_mode) {
    AppRadioMode from = s_radio_mode;

    switch (radio_mode) {
    case APP_RADIO_MODE_RX:
        /* Request the FPGA RX branch first so the analog path switches only
         * after the bus has been handed back to RX. The actual branch changes
         * on the next PE10 tick; the spectrum resyncs on its next Process. */
        Drv_Fpga_SetTxActive(0);
        /* The FPGA TX module keeps the last transmitted sample block and would
         * emit it again at the start of the next transmission (a rectangular
         * burst on the first milliseconds). Reset the module on the way out of
         * TX, while the analog path is already switching back to RX, so the
         * next key-down starts clean. */
        Drv_Fpga_TxReset();
        Sdr_Spectrum_SetTxMode(false);
        /* Return the RF filters to the RX (active VFO) frequency. */
        App_RadioRfPath_SetFreq(App_RadioState_GetRxFreq());
        Drv_Codec_Start();

        // PB4
        Bsp_Board_SetPAPwr(false);
        // PF2
        Bsp_Board_SetPABias(false);
        // PB5
        Bsp_Gpio_Write((BspPin){T_R_RELAY_2_GPIO_Port, T_R_RELAY_2_Pin}, GPIO_PIN_RESET);
        // PF14
        Bsp_Board_SetAccTrx(false);
        // PF4
        Bsp_Board_SetTxRelay(false);
        // PF5
        Bsp_Board_ConnectRxADC(true);

        Bsp_Board_SetStatusLedRed(false);
        Bsp_Board_SetStatusLedGreen(true);

        App_Telemetry_SetTx(false);
        break;
    case APP_RADIO_MODE_TX:
        if (!App_RadioState_IsConfigured()) {
            LOG_WARN("tx refused: host configuration not loaded");
            return -1;
        }
        if (App_Protect_IsTxInhibited()) {
            return -1;
        }
        App_MicPre_Reset();
        App_Radio_ApplyAudioForTx();
        /* Apply the TX frequency (inactive VFO when split). If the LPF band
         * changes, mute the FPGA before the relay sequence starts and open the
         * settle window CW uses to delay its first element. */
        {
            uint32_t tx_freq = App_RadioState_GetTxFreq();
            bool     relay   = App_RadioRfPath_LpfWillChange(tx_freq);

            if (relay) {
                App_Fpga_TxMute(APP_RADIO_TX_RELAY_SETTLE_MS);
            }
            s_tx_settle_until_ms = Bsp_Time_GetMs() +
                                   (relay ? APP_RADIO_TX_RELAY_SETTLE_MS : 0u);
            App_RadioRfPath_SetFreq(tx_freq);
        }
        App_Telemetry_SetTx(true);
        Drv_Codec_Start();
        Bsp_Board_SetStatusLedRed(true);
        Bsp_Board_SetStatusLedGreen(false);

        // PF14
        Bsp_Board_SetAccTrx(true);
        // PB5
        Bsp_Gpio_Write((BspPin){T_R_RELAY_2_GPIO_Port, T_R_RELAY_2_Pin}, GPIO_PIN_SET);
        // PF4
        Bsp_Board_SetTxRelay(true);
        // PF5
        Bsp_Board_ConnectRxADC(false);
        // PB4
        Bsp_Board_SetPAPwr(true);
        // PF2
        Bsp_Board_SetPABias(true);

        /* FPGA last: the analog/relay path is already in TX when the bus asks
         * the FPGA to accept TX I/Q on its next tick. SetTxActive also drops
         * stale staging data so nothing from the previous transmission leaves. */
        App_Alc_NotifyTxStart();
        App_TxMonitor_NotifyTxStart();
        Drv_Fpga_SetTxActive(1);
        Sdr_Spectrum_SetTxMode(true);
        break;
    case APP_RADIO_MODE_OFF:
    default:
        Drv_Fpga_SetTxActive(0);
        Sdr_Spectrum_SetTxMode(false);
        Drv_Codec_Stop();
        /* Return the RF filters to the RX frequency when turning off. */
        App_RadioRfPath_SetFreq(App_RadioState_GetRxFreq());
        break;
    }
    s_radio_mode = radio_mode;
    if (from == APP_RADIO_MODE_TX && radio_mode != APP_RADIO_MODE_TX) {
        App_Alc_NotifyTxStop();
    }
    /* Entering RX re-applies the RX audio route. The mode must already read RX
     * so ApplyAudioConfig picks the RX inputs/outputs, and a held voice_rec
     * flag takes effect here (including the initial OFF -> RX bring-up). */
    if (from != APP_RADIO_MODE_RX && radio_mode == APP_RADIO_MODE_RX) {
        App_Radio_ApplyAudioConfig();
    }
    if (from != radio_mode) {
        Sdr_Audio_Decim_Reset(&s_mic_decim);
        Sdr_Audio_Interp_Reset(&s_txin_interp);
        Sdr_Audio_Interp_Reset(&s_play_interp);
        s_stream.acc_len   = 0u;
        s_stream.sidetone  = 0;
        App_Event_NotifyRxTx(radio_mode);
        if (radio_mode == APP_RADIO_MODE_RX) {
            Sdr_AGC_ResetStats();
        }
    }
    return 0;
}

AppRadioMode App_Radio_GetRadioMode(void) {
    return s_radio_mode;
}

uint32_t App_Radio_TxSettleRemainingFrames(void) {
    uint32_t ms;

    if (s_radio_mode == APP_RADIO_MODE_TX) {
        uint32_t now = Bsp_Time_GetMs();

        ms = (s_tx_settle_until_ms > now) ? (s_tx_settle_until_ms - now) : 0u;
    } else {
        /* Not yet in TX: predict the window that SetRadioMode(TX) will open. */
        ms = App_RadioRfPath_LpfWillChange(App_RadioState_GetTxFreq())
                 ? APP_RADIO_TX_RELAY_SETTLE_MS
                 : 0u;
    }
    return (uint32_t)((uint64_t)ms * BOARD_AUDIO_SAMPLE_RATE_HZ / 1000u);
}

uint32_t App_Radio_GetAicSamples(void) {
    uint32_t basepri = Bsp_Irq_SaveLow();
    uint32_t value   = s_aic_samples;

    s_aic_samples = 0u;
    Bsp_Irq_RestoreLow(basepri);
    return value;
}
