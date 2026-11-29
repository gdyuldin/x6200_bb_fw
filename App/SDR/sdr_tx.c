#include "sdr_tx.h"

#include <stdbool.h>
#include <stdint.h>

#include <arm_math.h>

#include "board_config.h"
#include "bsp_log.h"
#include "bsp_irq.h"
#include "app_event.h"
#include "drv_codec.h"
#include "sdr_audio_resample.h"
#include "sdr_iir.h"
#include "sdr_resample.h"
#include "sdr_am.h"
#include "sdr_ssb.h"
#include "sdr_cessb.h"
#include "sdr_nbfm.h"
#include "sdr_cw.h"
#include "sdr_compressor.h"
#include "sdr_soft_clipper.h"

#define LOG_TAG "app.sdr.tx"

#define SDR_TX_FILTER_NUM_STAGES SDR_IIR_STAGES_4

#define SDR_TX_FILTER_LOW_DEFAULT_HZ  180u
#define SDR_TX_FILTER_HIGH_DEFAULT_HZ 2900u
#define SDR_TX_FILTER_MIN_LOW_HZ      50u
#define SDR_TX_FILTER_MIN_WIDTH_HZ    50u
#define SDR_TX_FILTER_MAX_HIGH_HZ     5900u

_Static_assert(SDR_CESSB_RATE_HZ == SDR_TX_RATE_12K,
               "CESSB must run at the SSB modulator rate");
/* Downstream consumers sample the TX audio at 24 kHz; keep the LPF edge
 * below that Nyquist. */
_Static_assert(SDR_TX_FILTER_MAX_HIGH_HZ < SDR_TX_RATE_48K / 4u,
               "TX LPF edge must stay below the 24 kHz Nyquist");

typedef struct {
    bool     needs_audio;
    uint32_t dsp_rate_hz;   /* modulator sample rate; 48 kHz means no resampling */
} SdrTxPlan;

static const SdrTxPlan k_tx_plans[SDR_MOD_NFM + 1u] = {
    [SDR_MOD_LSB]   = { true,  SDR_TX_RATE_12K },
    [SDR_MOD_LSB_D] = { true,  SDR_TX_RATE_12K },
    [SDR_MOD_USB]   = { true,  SDR_TX_RATE_12K },
    [SDR_MOD_USB_D] = { true,  SDR_TX_RATE_12K },
    /* CW/CWR: no audio, generated directly at 48 kHz by Sdr_CW_Mod. */
    [SDR_MOD_CW]    = { false, SDR_TX_RATE_48K },
    [SDR_MOD_CWR]   = { false, SDR_TX_RATE_48K },
    /* AM/SAM: audio at 48 kHz, real output (Q = 0). */
    [SDR_MOD_AM]    = { true,  SDR_TX_RATE_48K },
    [SDR_MOD_SAM]   = { true,  SDR_TX_RATE_48K },
    /* NBFM: audio at 48 kHz, complex output. */
    [SDR_MOD_NFM]   = { true,  SDR_TX_RATE_48K },
};

static arm_biquad_casd_df1_inst_f32 s_lpf1_inst;
static float s_lpf1_coeffs[2][SDR_TX_FILTER_NUM_STAGES * 5];
static float s_lpf1_state[SDR_TX_FILTER_NUM_STAGES * 4];

static arm_biquad_casd_df1_inst_f32 s_lpf2_inst;
static float s_lpf2_coeffs[2][SDR_TX_FILTER_NUM_STAGES * 5];
static float s_lpf2_state[SDR_TX_FILTER_NUM_STAGES * 4];
static arm_biquad_casd_df1_inst_f32 s_hpf_inst;

static float s_hpf_coeffs[2][SDR_TX_FILTER_NUM_STAGES * 5];
static float s_hpf_state[SDR_TX_FILTER_NUM_STAGES * 4];

static volatile uint32_t s_filter_id;
static volatile bool     s_filter_busy;
static uint32_t s_filter_low_hz  = SDR_TX_FILTER_LOW_DEFAULT_HZ;
static uint32_t s_filter_high_hz = SDR_TX_FILTER_HIGH_DEFAULT_HZ;

static SdrSoftClipperConfig s_clipper_voice_cfg;
static SdrSoftClipperConfig s_clipper_am_cfg;

static float s_audio_bpf[DRV_CODEC_BLOCK_FRAMES] __attribute__((aligned(32)));
static float s_audio_dsp[SDR_AUDIO_BLOCK_24K] __attribute__((aligned(32)));
static float s_iq_i[DRV_CODEC_BLOCK_FRAMES] __attribute__((aligned(32)));
static float s_iq_q[DRV_CODEC_BLOCK_FRAMES] __attribute__((aligned(32)));

static struct {
    AppRadioMode radio_mode;
} s_state;

static struct {
    bool reset_bpf;
    bool filter_switch;
} s_pending;

/* Design into the given coefficient set.  The caller picks the inactive one so
 * the running filters never see a partial design. */
static bool tx_design_bpf(uint32_t id, uint32_t low_hz, uint32_t high_hz)
{
    SdrIirSpec spec = {
        .edge = SDR_IIR_EDGE_NOISE_BW,
        .f_edge_hz = (float)low_hz,
        .fs_hz = (float)SDR_TX_RATE_48K,
        .stages = SDR_TX_FILTER_NUM_STAGES,
        .type  = SDR_IIR_TYPE_HPF,
    };
    uint8_t stages = 0;

    /* Setup HPF */
    if (Sdr_Iir_DesignEllip(&spec, s_hpf_coeffs[id], &stages) != SDR_IIR_OK) {
        LOG_WARN("TX HPF design failed (%u Hz)", (unsigned)low_hz);
        return false;
    }

    /* Setup lpf2 (final) */
    spec.f_edge_hz = (float)high_hz;
    spec.type  = SDR_IIR_TYPE_LPF;
    if (Sdr_Iir_DesignEllip(&spec, s_lpf2_coeffs[id], &stages) != SDR_IIR_OK) {
        LOG_WARN("TX LPF2 design failed (%u Hz)", (unsigned)high_hz);
        return false;
    }

    /* Setup lpf1 (for compression) */
    spec.f_edge_hz = (float)high_hz;
    spec.type  = SDR_IIR_TYPE_LPF;
    if (Sdr_Iir_DesignCheby2(&spec, s_lpf1_coeffs[id], &stages) != SDR_IIR_OK) {
        LOG_WARN("TX LPF1 design failed (%u Hz)", (unsigned)high_hz);
        return false;
    }

    return true;
}

static void reset_bpf(void) {
    arm_fill_f32(0.0f, s_hpf_state, SDR_TX_FILTER_NUM_STAGES * 4);
    arm_fill_f32(0.0f, s_lpf1_state, SDR_TX_FILTER_NUM_STAGES * 4);
    arm_fill_f32(0.0f, s_lpf2_state, SDR_TX_FILTER_NUM_STAGES * 4);
}

static void on_rx_tx(const AppEventRxTxEvent *evt, void *user) {
    (void)user;
    if (evt->mode == APP_RADIO_MODE_RX) {
        // Leaving TX
        uint32_t key = Bsp_Irq_SaveLow();
        s_pending.reset_bpf = true;
        Bsp_Irq_RestoreLow(key);
    }
    s_state.radio_mode = evt->mode;
}

void Sdr_Tx_Init(void)
{
    s_filter_id             = 0u;
    s_filter_busy           = false;
    s_pending.filter_switch = false;

    if (!tx_design_bpf(s_filter_id, s_filter_low_hz, s_filter_high_hz)) {
        LOG_ERROR("TX BPF design failed at init");
    }
    arm_biquad_cascade_df1_init_f32(&s_hpf_inst, SDR_TX_FILTER_NUM_STAGES,
                                    s_hpf_coeffs[s_filter_id], s_hpf_state);
    arm_biquad_cascade_df1_init_f32(&s_lpf2_inst, SDR_TX_FILTER_NUM_STAGES,
                                    s_lpf2_coeffs[s_filter_id], s_lpf2_state);
    arm_biquad_cascade_df1_init_f32(&s_lpf1_inst, SDR_TX_FILTER_NUM_STAGES,
                                    s_lpf1_coeffs[s_filter_id], s_lpf1_state);

    Sdr_Cessb_Init(s_filter_low_hz, s_filter_high_hz);
    Sdr_Compressor_Init();

    // Soft clip voice
    Sdr_SoftClipper_Setup(&s_clipper_voice_cfg, 1.26f, 1.41f, false);
    // Asymmetric clipper for AM
    Sdr_SoftClipper_Setup(&s_clipper_am_cfg, 0.95f, 1.0f, true);

    if (App_Event_SubscribeRxTx(on_rx_tx, NULL)) {
        LOG_ERROR("App_Event_SubscribeRxTx failed");
    }
}

void Sdr_Tx_SetFilterFreq(uint32_t low_hz, uint32_t high_hz)
{
    uint32_t key;
    uint32_t shadow_id;

    if (low_hz < SDR_TX_FILTER_MIN_LOW_HZ ||
        low_hz > SDR_TX_FILTER_MAX_HIGH_HZ ||
        high_hz > SDR_TX_FILTER_MAX_HIGH_HZ ||
        high_hz < low_hz + SDR_TX_FILTER_MIN_WIDTH_HZ) {
        LOG_WARN("TX filter invalid (%u..%u Hz), keeping %u..%u",
                 (unsigned)low_hz, (unsigned)high_hz,
                 (unsigned)s_filter_low_hz, (unsigned)s_filter_high_hz);
        return;
    }
    if (low_hz == s_filter_low_hz && high_hz == s_filter_high_hz) {
        return;
    }

    key           = Bsp_Irq_SaveLow();
    s_filter_busy = true;
    shadow_id     = s_filter_id ^ 1u;
    Bsp_Irq_RestoreLow(key);

    if (!tx_design_bpf(shadow_id, low_hz, high_hz)) {
        LOG_WARN("TX filter design failed (%u..%u Hz), keeping %u..%u",
                 (unsigned)low_hz, (unsigned)high_hz,
                 (unsigned)s_filter_low_hz, (unsigned)s_filter_high_hz);
        key = Bsp_Irq_SaveLow();
        s_filter_busy = false;
        Bsp_Irq_RestoreLow(key);
        return;
    }

    key = Bsp_Irq_SaveLow();
    s_filter_busy           = false;
    s_pending.filter_switch = true;
    s_filter_low_hz         = low_hz;
    s_filter_high_hz        = high_hz;
    Bsp_Irq_RestoreLow(key);

    Sdr_Cessb_SetBand(low_hz, high_hz);
}

bool Sdr_Tx_ModeSupported(SdrModulation mode)
{
    switch (mode) {
    case SDR_MOD_LSB:
    case SDR_MOD_LSB_D:
    case SDR_MOD_USB:
    case SDR_MOD_USB_D:
    case SDR_MOD_CW:
    case SDR_MOD_CWR:
    case SDR_MOD_AM:
    case SDR_MOD_SAM:
    case SDR_MOD_NFM:
        return true;
    default:
        return false;
    }
}

static void apply_pending(void) {
    if (s_pending.filter_switch && !s_filter_busy) {
        s_pending.filter_switch = false;
        s_filter_id ^= 1u;
        s_hpf_inst.pCoeffs  = s_hpf_coeffs[s_filter_id];
        s_lpf1_inst.pCoeffs = s_lpf1_coeffs[s_filter_id];
        s_lpf2_inst.pCoeffs = s_lpf2_coeffs[s_filter_id];
    }
    if (s_pending.reset_bpf) {
        s_pending.reset_bpf = false;
        reset_bpf();
    }
}

void Sdr_Tx_Process(const float *audio48, uint32_t n, SdrModulation mode,
                    bool mic_input, float *out_i, float *out_q,
                    float *monitor)
{
    if (out_i == 0 || out_q == 0) {
        return;
    }

    apply_pending();

    const SdrTxPlan *plan = (mode <= SDR_MOD_NFM) ? &k_tx_plans[mode] : 0;
    bool supported = plan && ((audio48 && plan->needs_audio) || !plan->needs_audio) && (n == DRV_CODEC_BLOCK_FRAMES);

    if (!supported) {
        for (uint32_t i = 0; i < n; i++) {
            out_i[i] = 0.0f;
            out_q[i] = 0.0f;
        }
        return;
    }

    float *audio_dsp = s_audio_bpf;
    uint32_t audio_n = n;

    if (plan->needs_audio) {
        arm_biquad_cascade_df1_f32(&s_hpf_inst, audio48, s_audio_bpf, n);
        /* Voice processing only for the microphone input; host and USB audio
         * bypass the compressor and the voice clipper. */
        if (mic_input) {
            arm_biquad_cascade_df1_f32(&s_lpf1_inst, s_audio_bpf, s_audio_bpf, n);
            /* Copy monitor before compressor due to delay */
            arm_copy_f32(s_audio_bpf, monitor, n);
            Sdr_Compressor_Process(s_audio_bpf, n);
            Sdr_SoftClipper_Process(&s_clipper_voice_cfg, s_audio_bpf,
                                    s_audio_bpf, n);
        }
        arm_biquad_cascade_df1_f32(&s_lpf2_inst, s_audio_bpf, s_audio_bpf, n);
        if (!mic_input) {
            /* Copy full processed audio for line in */
            arm_copy_f32(s_audio_bpf, monitor, n);
        }

        /* Resample the audio down to the modulator rate when needed. */
        if (plan->dsp_rate_hz < SDR_TX_RATE_48K) {
            // Audio already filtered, only decimation
            const uint8_t step = SDR_TX_RATE_48K / plan->dsp_rate_hz;
            for (size_t i = 0; i < n / step; i++) {
                s_audio_dsp[i] = s_audio_bpf[step * i];
            }
            audio_n = n / step;
            audio_dsp = s_audio_dsp;
        }
    } else {
        arm_fill_f32(0.0f, monitor, n);
    }

    Sdr_IQ_Data iq;
    if (plan->dsp_rate_hz < SDR_TX_RATE_48K) {
        iq.i    = s_iq_i;
        iq.q    = s_iq_q;
    } else {
        iq.i    = out_i;
        iq.q    = out_q;

    }
    iq.size = audio_n;

    switch (mode) {
    case SDR_MOD_LSB:
    case SDR_MOD_LSB_D:
        Sdr_LSB_Mod(audio_dsp, &iq);
        Sdr_Cessb_Process(&iq, true);
        break;
    case SDR_MOD_USB:
    case SDR_MOD_USB_D:
        Sdr_USB_Mod(audio_dsp, &iq);
        Sdr_Cessb_Process(&iq, false);
        break;
    case SDR_MOD_CW:
    case SDR_MOD_CWR:
        Sdr_CW_Mod(NULL, &iq);
        break;
    case SDR_MOD_AM:
    case SDR_MOD_SAM:
        /* Amplitude after compressor and voice clipper can be up to +3 dB above 0 */
        arm_scale_f32(audio_dsp, 0.707f, audio_dsp, audio_n);
        Sdr_SoftClipper_Process(&s_clipper_am_cfg, audio_dsp, audio_dsp, n);
        Sdr_AM_Mod(audio_dsp, &iq);
        break;
        case SDR_MOD_NFM:
        /* Amplitude after compressor and voice clipper can be up to +3 dB above 0 */
        arm_scale_f32(audio_dsp, 0.707f, audio_dsp, audio_n);
        Sdr_NBFM_Mod(audio_dsp, &iq);
        break;
    default:
        for (uint32_t i = 0; i < n; i++) {
            out_i[i] = 0.0f;
            out_q[i] = 0.0f;
        }
        return;
    }

    /* Resample the IQ result back to 48 kHz when needed. */
    if (plan->dsp_rate_hz < SDR_TX_RATE_48K) {
        Sdr_IQ_Data up;
        up.i = out_i;
        up.q = out_q;
        Sdr_Interpolate_Process(iq, &up, plan->dsp_rate_hz);
        if (up.size != n) {
            for (uint32_t i = 0; i < n; i++) {
                out_i[i] = 0.0f;
                out_q[i] = 0.0f;
            }
            return;
        }
    }
}
