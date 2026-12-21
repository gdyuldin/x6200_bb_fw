/*
 * Host harness for the SSB transmit chain.
 *
 * Runs the real firmware sources (sdr_tx.c, sdr_cessb.c, sdr_ssb.c,
 * sdr_sideband.c, sdr_resample.c, sdr_iir.c, sdr_compressor.c,
 * sdr_soft_clipper.c, sdr_audio_resample.c, app_alc.c and the CMSIS-DSP
 * kernels they call) block by block, in the order radio_block_cb() and
 * App_Radio_TxPublish() use, and dumps the signal after each stage.  Only the
 * platform edge is stubbed: interrupts, logging, the event bus, the modulators
 * of the modes that are not under test, and the PA with its power detector.
 *
 * sdr_tx.c is included here, not linked, so that the taps can read its static
 * buffers without changing the firmware.
 *
 *   tx_chain_harness <in> <out_prefix> [key=value ...]
 *
 *   in         raw float32 mono.  48 kHz for input=host and input=mic; 24 kHz
 *              for input=txin, which is quantised to int16 and goes through
 *              the firmware's 24 -> 48 kHz interpolator like TXIN frames.
 *   mode=usb|lsb      (usb)
 *   cessb=0|1         (1)   level=<dB> (2.0)
 *   input=host|mic|txin (host)
 *              host: line-in, mic_input = false (HPF and LPF only).
 *              mic, txin: mic_input = true (LPF1, compressor, soft clipper),
 *              as app_radio.c passes it for the microphone and the TXIN route.
 *   comp=0|1          (0)   compressor enable (host cmd25 "cmpe")
 *   low=<Hz> high=<Hz>      TX filter; default is the firmware default
 *   alc=0|1           (0)   run App_Alc_ProcessTxBlock on the output
 *   power=<W>         (1.0) ALC setpoint      freq=<Hz> (14200000)
 *   rekey=<s>         (0)   at this time in the input: RX then TX event, i.e.
 *                           one transmission ends and the next one starts
 *   train=<s>         (2.0) unity carrier sent to the ALC before the audio,
 *                           so that it has learned the PA transfer; 0 leaves
 *                           the ALC in its cold-start state
 *
 * Outputs, raw float32:
 *   <prefix>.audio48  mono, modulator audio after the TX filters (48 kHz)
 *   <prefix>.iq12     I/Q interleaved, 12 kHz, modulator + CESSB output
 *   <prefix>.iq48     I/Q interleaved, 48 kHz, Sdr_Tx_Process output
 *   <prefix>.alc48    I/Q interleaved, 48 kHz, after the ALC (alc=1 only),
 *                     divided by the static drive scale so that an untouched
 *                     signal keeps its amplitude
 *   <prefix>.gain48   mono, 48 kHz, |alc48| / |delayed iq48| (alc=1 only)
 *
 * PA and detector model (alc=1).  The ALC is closed-loop, so it needs a plant.
 * The plant is linear on purpose: forward power = K * drive^2, with K set so
 * that unity IQ gives the setpoint.  Any out-of-band energy in alc48 is then
 * made by the firmware, not by a modelled PA.  The detector is a transport
 * delay of 40 ADC scans, the 30 mW floor of app_tx_monitor.c, and the peak,
 * PEP and average filters of its tx_scan(), repeated here because tx_scan()
 * starts from raw ADC codes.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../App/SDR/sdr_tx.c"

#include "app_alc.h"
#include "drv_adc_mon.h"
#include "sdr_resample.h"

/* ---- platform edge ------------------------------------------------------ */

static AppEventTxCfgFn s_tx_cfg_cb;
static void           *s_tx_cfg_user;

static AppEventRxTxFn  s_rxtx_cb[APP_EVENT_MAX_SUBSCRIBERS];
static void           *s_rxtx_user[APP_EVENT_MAX_SUBSCRIBERS];
static uint32_t        s_rxtx_n;

int App_Event_SubscribeRxTx(AppEventRxTxFn cb, void *user)
{
    if (s_rxtx_n >= APP_EVENT_MAX_SUBSCRIBERS) {
        return -1;
    }
    s_rxtx_cb[s_rxtx_n]   = cb;
    s_rxtx_user[s_rxtx_n] = user;
    s_rxtx_n++;
    return 0;
}

static void notify_rx_tx(AppRadioMode mode)
{
    AppEventRxTxEvent evt = { .mode = mode };

    for (uint32_t n = 0; n < s_rxtx_n; ++n) {
        s_rxtx_cb[n](&evt, s_rxtx_user[n]);
    }
}

int App_Event_SubscribeRxCfg(AppEventRxCfgFn cb, void *user)
{
    (void)cb;
    (void)user;
    return 0;
}

int App_Event_SubscribeTxCfg(AppEventTxCfgFn cb, void *user)
{
    s_tx_cfg_cb   = cb;
    s_tx_cfg_user = user;
    return 0;
}

/* Built with BSP_LOG_MAX_LEVEL=BSP_LOG_WARN: a filter design failure or a
 * rejected band is printed, not lost. */
int Bsp_Log_Print(BspLogLevel level, const char *tag, const char *fmt, ...)
{
    va_list ap;

    fprintf(stderr, "[%u] %s: ", (unsigned)level, tag);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
    return 0;
}

bool  Sdr_Spectrum_Is_Noise_Valid(void) { return false; }
float Sdr_Spectrum_Get_Demod_Noise_Est_Db(void) { return -120.0f; }

static SdrModulation s_tx_mode_stub = SDR_MOD_USB;

SdrModulation App_RadioState_GetTxMode(void) { return s_tx_mode_stub; }
void          App_TxMonitor_NotifyBand(uint8_t band) { (void)band; }

/* Modes outside this test. */
void Sdr_AM_Mod(const float *audio, Sdr_IQ_Data *out) { (void)audio; (void)out; }
void Sdr_NBFM_Mod(const float *audio, Sdr_IQ_Data *out) { (void)audio; (void)out; }
void Sdr_CW_Mod(const float *audio, Sdr_IQ_Data *out) { (void)audio; (void)out; }

/* ---- harness ------------------------------------------------------------ */

static FILE *open_out(const char *prefix, const char *ext)
{
    char  path[1024];
    FILE *f;

    snprintf(path, sizeof(path), "%s.%s", prefix, ext);
    f = fopen(path, "wb");
    if (f == NULL) {
        perror(path);
        exit(2);
    }
    return f;
}

static void write_iq(FILE *f, const float *i, const float *q, uint32_t n)
{
    float pair[2];

    for (uint32_t k = 0; k < n; ++k) {
        pair[0] = i[k];
        pair[1] = q[k];
        fwrite(pair, sizeof(float), 2, f);
    }
}

/* ---- PA and detector model ---------------------------------------------- */

#define PLANT_SCAN_S        ((double)DRV_ADC_MON_SCAN_PERIOD_US * 1.0e-6)
#define PLANT_DELAY_SCANS   40u       /* analysis/fwd_delay.md: about 6.2 ms */
#define PLANT_FLOOR_W       0.03f     /* APP_TX_MON_MIN_OUT_V_RMS^2 / 50 ohm */
#define PLANT_TAU_PEAK_S    0.00017   /* APP_TX_MON_TAU_P_S */
#define PLANT_TAU_PEP_S     0.100     /* APP_TX_MON_TAU_PEP_S */

typedef struct {
    double k_w;                       /* watts per unit drive power */
    double t_s;                       /* time of the next scan */
    double now_s;
    double acc;
    uint32_t acc_n;
    float  line[PLANT_DELAY_SCANS];
    uint32_t pos;
    float  peak, pep, avg;
    float  a_peak, a_pep, a_avg;
} Plant;

static Plant s_plant;

static void plant_init(double k_w)
{
    memset(&s_plant, 0, sizeof(s_plant));
    s_plant.k_w    = k_w;
    s_plant.t_s    = PLANT_SCAN_S;
    s_plant.a_peak = 1.0f - expf(-(float)(PLANT_SCAN_S / PLANT_TAU_PEAK_S));
    s_plant.a_pep  = 1.0f - expf(-(float)(PLANT_SCAN_S / PLANT_TAU_PEP_S));
    s_plant.a_avg  = 1.0f - expf(-(float)(PLANT_SCAN_S / BOARD_TX_AVG_TAU_S));
}

/* One drive sample at 48 kHz; runs App_Alc_Update() on every ADC scan. */
static void plant_sample(float i, float q)
{
    Plant *p = &s_plant;

    p->acc += (double)i * i + (double)q * q;
    p->acc_n++;
    p->now_s += 1.0 / (double)BOARD_AUDIO_SAMPLE_RATE_HZ;
    if (p->now_s < p->t_s) {
        return;
    }
    p->t_s += PLANT_SCAN_S;

    float inst = p->line[p->pos];

    p->line[p->pos] = (float)(p->k_w * p->acc / (double)p->acc_n);
    p->pos = (p->pos + 1u) % PLANT_DELAY_SCANS;
    p->acc   = 0.0;
    p->acc_n = 0u;
    if (inst < PLANT_FLOOR_W) {
        inst = 0.0f;
    }

    if (inst > p->peak) {
        p->peak = inst;
    } else {
        p->peak += p->a_peak * (inst - p->peak);
    }
    if (inst > p->pep) {
        p->pep = inst;
    } else {
        p->pep += p->a_pep * (inst - p->pep);
    }
    p->avg += p->a_avg * (inst - p->avg);

    App_Alc_Update(p->peak, p->pep, p->avg, 0.0f, 0.0f, 0xFFFFu);
}

/* ---- main --------------------------------------------------------------- */

static const char *arg_get(int argc, char **argv, const char *key,
                           const char *def)
{
    size_t n = strlen(key);

    for (int k = 3; k < argc; ++k) {
        if (strncmp(argv[k], key, n) == 0 && argv[k][n] == '=') {
            return argv[k] + n + 1;
        }
    }
    return def;
}

int main(int argc, char **argv)
{
    enum { IN_HOST, IN_MIC, IN_TXIN } input;
    static float     in48[DRV_CODEC_BLOCK_FRAMES];
    static float     in24[SDR_AUDIO_BLOCK_24K];
    static float     out_i[DRV_CODEC_BLOCK_FRAMES];
    static float     out_q[DRV_CODEC_BLOCK_FRAMES];
    static float     pre_i[2][DRV_CODEC_BLOCK_FRAMES];
    static float     pre_q[2][DRV_CODEC_BLOCK_FRAMES];
    static float     gain[DRV_CODEC_BLOCK_FRAMES];
    static float     monitor[DRV_CODEC_BLOCK_FRAMES];
    static float     interp_state[SDR_AUDIO_INTERP_24_STATE_LEN];
    SdrAudioInterp   txin_interp;
    SdrModulation    mode;
    SdrTxCfg         cfg;
    FILE            *fin, *f_audio, *f_iq12, *f_iq48;
    FILE            *f_alc = NULL, *f_gain = NULL;
    const char      *v;
    bool             cessb_on, comp_on, mic_input, alc_on;
    float            level_db, power_w, train_s, drive_scale = 1.0f;
    uint32_t         freq_hz, blk = 0u, nblk = 0u, rekey_blk;

    if (argc < 3) {
        fprintf(stderr, "usage: %s in out_prefix [key=value ...]\n", argv[0]);
        return 2;
    }

    mode     = strcmp(arg_get(argc, argv, "mode", "usb"), "lsb") == 0
                   ? SDR_MOD_LSB : SDR_MOD_USB;
    cessb_on = atoi(arg_get(argc, argv, "cessb", "1")) != 0;
    level_db = (float)atof(arg_get(argc, argv, "level", "2.0"));
    v        = arg_get(argc, argv, "input", "host");
    input    = strcmp(v, "mic") == 0 ? IN_MIC
             : strcmp(v, "txin") == 0 ? IN_TXIN : IN_HOST;
    comp_on  = atoi(arg_get(argc, argv, "comp", "0")) != 0;
    alc_on   = atoi(arg_get(argc, argv, "alc", "0")) != 0;
    power_w  = (float)atof(arg_get(argc, argv, "power", "1.0"));
    freq_hz  = (uint32_t)atol(arg_get(argc, argv, "freq", "14200000"));
    train_s  = (float)atof(arg_get(argc, argv, "train", "2.0"));
    rekey_blk = (uint32_t)(atof(arg_get(argc, argv, "rekey", "0")) *
                           (double)BOARD_AUDIO_SAMPLE_RATE_HZ /
                           (double)DRV_CODEC_BLOCK_FRAMES);
    /* app_radio.c: tx_in == APP_RADIO_TX_IN_MIC || txin_active */
    mic_input = input != IN_HOST;

    fin = fopen(argv[1], "rb");
    if (fin == NULL) {
        perror(argv[1]);
        return 2;
    }
    f_audio = open_out(argv[2], "audio48");
    f_iq12  = open_out(argv[2], "iq12");
    f_iq48  = open_out(argv[2], "iq48");

    /* Same order as the firmware start-up for the parts used here. */
    Sdr_Resample_Init();
    Sdr_SSB_Init();
    Sdr_Tx_Init();
    Sdr_Audio_Interp_Init24To48(&txin_interp, interp_state);
    if (arg_get(argc, argv, "low", NULL) != NULL &&
        arg_get(argc, argv, "high", NULL) != NULL) {
        Sdr_Tx_SetFilterFreq((uint32_t)atoi(arg_get(argc, argv, "low", "")),
                             (uint32_t)atoi(arg_get(argc, argv, "high", "")));
    }
    Sdr_Compressor_Enable(comp_on);
    Sdr_Cessb_SetParams(cessb_on, level_db);
    cfg.tx_mode = mode;
    if (s_tx_cfg_cb != NULL) {
        s_tx_cfg_cb(&cfg, s_tx_cfg_user);
    }
    notify_rx_tx(APP_RADIO_MODE_TX);

    if (alc_on) {
        f_alc  = open_out(argv[2], "alc48");
        f_gain = open_out(argv[2], "gain48");
        s_tx_mode_stub = mode;
        App_Alc_Init();
        App_Alc_SetPowerLimit(power_w);
        App_Alc_NotifyFrequency(freq_hz);
        /* Unity IQ at g_cal = 1 drives k_mod * level_scale; the plant maps
         * that to the setpoint, i.e. K = BOARD_TX_MAX_POWER_W. */
        drive_scale = sqrtf(power_w / BOARD_TX_MAX_POWER_W) *
                      Sdr_Db2Lin(App_Alc_AdjustLevelDb(0.0f));
        plant_init((double)power_w / ((double)drive_scale * drive_scale));

        /* Let the ALC learn the transfer K first, with a unity carrier that
         * goes straight to the ALC like the firmware's tune and CW carriers
         * do.  Without it the ALC stays in its cold-start state (K seed,
         * 2 dB back-off), where its peak ceiling is 2 dB higher. */
        if (train_s > 0.0f) {
            uint32_t blocks = (uint32_t)(train_s * (float)BOARD_AUDIO_SAMPLE_RATE_HZ /
                                         (float)DRV_CODEC_BLOCK_FRAMES);

            s_tx_mode_stub = SDR_MOD_CW;
            App_Alc_NotifyTxStart();
            for (uint32_t n = 0; n < blocks; ++n) {
                for (uint32_t k = 0; k < DRV_CODEC_BLOCK_FRAMES; ++k) {
                    out_i[k] = 1.0f;
                    out_q[k] = 0.0f;
                }
                App_Alc_ProcessTxBlock(out_i, out_q, DRV_CODEC_BLOCK_FRAMES);
                for (uint32_t k = 0; k < DRV_CODEC_BLOCK_FRAMES; ++k) {
                    plant_sample(out_i[k], out_q[k]);
                }
            }
            App_Alc_NotifyTxStop();
            /* Receive gap: the detector reads nothing. */
            for (uint32_t n = 0; n < BOARD_AUDIO_SAMPLE_RATE_HZ / 2u; ++n) {
                plant_sample(0.0f, 0.0f);
            }
            s_tx_mode_stub = mode;
        }
        App_Alc_NotifyTxStart();
    }

    for (;;) {
        if (input == IN_TXIN) {
            if (fread(in24, sizeof(float), SDR_AUDIO_BLOCK_24K, fin) !=
                SDR_AUDIO_BLOCK_24K) {
                break;
            }
            /* The host sends int16; app_radio.c scales by 1/32768. */
            for (uint32_t k = 0; k < SDR_AUDIO_BLOCK_24K; ++k) {
                float v24 = in24[k] * 32768.0f;
                int16_t s = v24 > 32767.0f ? 32767
                          : v24 < -32768.0f ? -32768 : (int16_t)lrintf(v24);
                in24[k] = (float)s * (1.0f / 32768.0f);
            }
            Sdr_Audio_Interp_Process(&txin_interp, in24, SDR_AUDIO_BLOCK_24K,
                                     in48);
        } else if (fread(in48, sizeof(float), DRV_CODEC_BLOCK_FRAMES, fin) !=
                   DRV_CODEC_BLOCK_FRAMES) {
            break;
        }

        /* Unkey and key again, as App_Radio_SetRadioMode() announces it. */
        if (rekey_blk != 0u && nblk == rekey_blk) {
            notify_rx_tx(APP_RADIO_MODE_RX);
            notify_rx_tx(APP_RADIO_MODE_TX);
            if (alc_on) {
                App_Alc_NotifyTxStop();
                App_Alc_NotifyTxStart();
            }
        }
        nblk++;

        Sdr_Tx_Process(in48, DRV_CODEC_BLOCK_FRAMES, mode, mic_input, out_i,
                       out_q, monitor);

        fwrite(s_audio_bpf, sizeof(float), DRV_CODEC_BLOCK_FRAMES, f_audio);
        write_iq(f_iq12, s_iq_i, s_iq_q, DRV_CODEC_BLOCK_FRAMES / 4u);
        write_iq(f_iq48, out_i, out_q, DRV_CODEC_BLOCK_FRAMES);

        if (alc_on) {
            /* The ALC look-ahead line is one block: its output is the
             * previous block's input times the applied gain. */
            float *ref_i = pre_i[blk & 1u], *ref_q = pre_q[blk & 1u];
            float *old_i = pre_i[(blk + 1u) & 1u], *old_q = pre_q[(blk + 1u) & 1u];

            memcpy(ref_i, out_i, sizeof(out_i));
            memcpy(ref_q, out_q, sizeof(out_q));
            App_Alc_ProcessTxBlock(out_i, out_q, DRV_CODEC_BLOCK_FRAMES);
            for (uint32_t k = 0; k < DRV_CODEC_BLOCK_FRAMES; ++k) {
                float in_mag  = sqrtf(old_i[k] * old_i[k] + old_q[k] * old_q[k]);
                float out_mag;

                plant_sample(out_i[k], out_q[k]);
                out_i[k] /= drive_scale;
                out_q[k] /= drive_scale;
                out_mag = sqrtf(out_i[k] * out_i[k] + out_q[k] * out_q[k]);
                gain[k] = in_mag > 1.0e-6f ? out_mag / in_mag : 1.0f;
            }
            write_iq(f_alc, out_i, out_q, DRV_CODEC_BLOCK_FRAMES);
            fwrite(gain, sizeof(float), DRV_CODEC_BLOCK_FRAMES, f_gain);
            blk++;
        }
    }

    if (alc_on) {
        AppAlcSnapshot snap;

        App_Alc_GetSnapshot(&snap);
        fprintf(stderr,
                "alc: k_est %.3f k_valid %d g_cal %.4f g_level %.4f "
                "fast_clamp %.4f fast_attacks %u\n",
                (double)snap.k_est, (int)snap.k_valid, (double)snap.g_cal,
                (double)snap.g_level,
                (double)snap.fast_clamp_q15 / 32768.0,
                (unsigned)snap.fast_attacks);
        fclose(f_alc);
        fclose(f_gain);
    }
    fclose(fin);
    fclose(f_audio);
    fclose(f_iq12);
    fclose(f_iq48);
    return 0;
}
