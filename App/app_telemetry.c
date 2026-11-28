#include "app_telemetry.h"

#include <string.h>

#include "app_alc.h"
#include "app_atu.h"
#include "app_power.h"
#include "app_protect.h"
#include "app_radio_rfpath.h"
#include "app_radio_state.h"
#include "app_scheduler.h"
#include "app_stream.h"
#include "app_tx_monitor.h"
#include "bsp_board.h"
#include "bsp_crc.h"
#include "bsp_log.h"
#include "bsp_memory.h"
#include "drv_hm_key.h"
#include "sdr_rx.h"
#include "sdr_squelch.h"
#include "sdr_spectrum.h"

#define LOG_TAG "app.telemetry"

/* Report a skipped new-format packet at most this often (in spectrum frames);
 * the condition is persistent, so repeating the warning each frame is noise. */
#define APP_TELEMETRY_V1_WARN_FRAMES 250u

_Static_assert(TELEMETRY_FLOW_FFT_BINS <= SDR_SPECTRUM_FFT_SIZE_MAX,
               "OEM telemetry bins must fit the spectrum buffer");
_Static_assert(TELEMETRY_FLOW_V1_FFT_BINS == SDR_SPECTRUM_FFT_SIZE_MAX,
               "new telemetry bins must match the maximum FFT size");

/* Scalar fields shared by both packet layouts, computed once per frame. */
typedef struct {
    uint32_t flags;
    int8_t   dbm;
    uint8_t  tx_power;
    uint8_t  vswr;
    uint8_t  alc_level;
    uint8_t  vext;
    uint8_t  vbat;
    int8_t   batcap;
    int8_t   bat_temp;
    uint32_t atu_params;
    uint16_t shutdown_count;
    uint32_t hkey;
} TelemetryScalars;

static bool             s_tx;
static uint8_t          s_profile;
static uint32_t         s_v1_skip_frames;
static uint32_t         s_v1_busy_frames;
static telemetry_flow_t s_flow;
static telemetry_flow_v1_t s_flow_v1 BSP_RAM_D1_BSS_32;

/* Scale a physical value to 0.1 units and clamp it to the packet byte. */
static uint8_t clamp_tenths(float value) {
    float scaled;

    if (!(value > 0.0f)) {
        return 0u;
    }
    scaled = value * 10.0f;
    if (scaled >= 255.0f) {
        return 255u;
    }
    return (uint8_t)scaled;
}

static void clamp_sample_byte(const float *db, uint8_t *out, size_t bins) {
    for (size_t i = 0; i < bins; i++) {
        int v = (int)(db[i] + 127.0f);
        if (v < 0) {
            v = 0;
        } else if (v > 255) {
            v = 255;
        }
        out[i] = (uint8_t)v;
    }
}

static void fill_scalars(TelemetryScalars *out) {
    AppProtectSnapshot   snap;
    AppTxMonitorSnapshot tx;
    uint32_t             flags = 0u;
    float                dbm;

    App_Protect_GetSnapshot(&snap);
    App_TxMonitor_GetSnapshot(&tx);

    if (s_tx) {
        flags |= TELEMETRY_FLOW_FLAG_TX;
    }
    if (snap.adapter_present) {
        flags |= TELEMETRY_FLOW_FLAG_VEXT;
    }
    if (snap.charger.ac_ok && (snap.charger.option & 1u) == 0u) {
        flags |= TELEMETRY_FLOW_FLAG_CHARGING;
    }
    if (!snap.data_valid) {
        flags |= TELEMETRY_FLOW_FLAG_BATTERY_NOT_FOUND;
    }
    if ((snap.flags & APP_PROTECT_FLAG_BATT_TEMP_HIGH) != 0u) {
        flags |= TELEMETRY_FLOW_FLAG_BATTERY_HIGH_TEMP;
    }
    if ((snap.flags & APP_PROTECT_FLAG_PA_TEMP_HIGH) != 0u) {
        flags |= TELEMETRY_FLOW_FLAG_PA_HIGH_TEMP;
    }
    if (Bsp_Board_IsPowerButtonPressed()) {
        flags |= TELEMETRY_FLOW_FLAG_POWER_KEY;
    }
    if ((snap.flags & APP_PROTECT_FLAG_DC_IN_LOW) != 0u) {
        flags |= TELEMETRY_FLOW_FLAG_DC_IN_TOO_LOW;
    }
    if (App_Power_IsAutoOffActive()) {
        flags |= TELEMETRY_FLOW_FLAG_AUTO_OFF_ACTIVE;
    }
    if ((snap.flags & APP_PROTECT_FLAG_BATT_TEMP_COLD) != 0u) {
        flags |= TELEMETRY_FLOW_FLAG_BATTERY_LOW_TEMP;
    }
    if (Sdr_Squelch_IsMuted()) {
        if (App_RadioState_GetRxMode() == SDR_MOD_NFM) {
            flags |= TELEMETRY_FLOW_FLAG_SQL_FM_MUTE;
        } else {
            flags |= TELEMETRY_FLOW_FLAG_SQL_MUTE;
        }
    }
    /* ATU status: 1 = idle/finished, 0 = tuning in progress. */
    if (!App_Atu_IsTuning()) {
        flags |= TELEMETRY_FLOW_FLAG_ATU_STATUS;
    }
    out->flags = flags;
    out->atu_params = App_Atu_GetParams();

    /* The RX front-end gain/loss sits between the antenna and the measured
     * level, so refer the reading back to the antenna while receiving. */
    dbm = Sdr_Rx_Get_Level_Db();
    if (!s_tx) {
        dbm -= App_RadioRfPath_GetRxGainDb();
    }
    /* Host expects inverted */
    dbm = -dbm;
    if (dbm < -128.0f) {
        dbm = -128.0f;
    } else if (dbm > 127.0f) {
        dbm = 127.0f;
    }
    out->dbm = (int8_t)dbm;

    out->tx_power = clamp_tenths(tx.fwd_power_peak);
    out->vswr = clamp_tenths(tx.swr);
    out->alc_level = App_Alc_GetLevel();
    out->vext = (uint8_t)(snap.vext_mv / 100u);
    out->vbat = (uint8_t)(snap.gauge.batt_mv / 100u);
    out->batcap = (int8_t)(snap.gauge.soc_d_pct / 10u);
    out->bat_temp = (int8_t)(snap.gauge.temp_mc / 1000);
    out->shutdown_count = App_Power_GetCountdownS();
    out->hkey = Drv_HmKey_GetCode();
}

static void fill_flow(void) {
    TelemetryScalars sc;

    fill_scalars(&sc);
    memset(&s_flow, 0, sizeof(s_flow));
    s_flow.magic = TELEMETRY_FLOW_MAGIC;
    clamp_sample_byte(Sdr_Spectrum_Get_Db(), s_flow.samples,
                      TELEMETRY_FLOW_FFT_BINS);

    s_flow.flag = sc.flags;
    s_flow.dbm = sc.dbm;
    s_flow.tx_power = sc.tx_power;
    s_flow.vswr = sc.vswr;
    s_flow.alc_level = sc.alc_level;
    s_flow.vext = sc.vext;
    s_flow.vbat = sc.vbat;
    s_flow.batcap = sc.batcap;
    s_flow.bat_temp = sc.bat_temp;
    s_flow.atu_params = sc.atu_params;
    s_flow.shutdown_count = sc.shutdown_count;
    s_flow.hkey = sc.hkey;
}

static void fill_flow_v1(void) {
    TelemetryScalars sc;
    float             noise;

    fill_scalars(&sc);
    memset(&s_flow_v1, 0, sizeof(s_flow_v1));
    s_flow_v1.magic = TELEMETRY_FLOW_V1_MAGIC;
    clamp_sample_byte(Sdr_Spectrum_Get_Db(), s_flow_v1.samples,
                      Sdr_Spectrum_Get_Fft_Size());

    s_flow_v1.flag = sc.flags;
    s_flow_v1.dbm = sc.dbm;
    s_flow_v1.tx_power = sc.tx_power;
    s_flow_v1.vswr = sc.vswr;
    s_flow_v1.alc_level = sc.alc_level;
    s_flow_v1.vext = sc.vext;
    s_flow_v1.vbat = sc.vbat;
    s_flow_v1.batcap = sc.batcap;
    s_flow_v1.bat_temp = sc.bat_temp;
    s_flow_v1.atu_params = sc.atu_params;
    s_flow_v1.shutdown_count = sc.shutdown_count;
    s_flow_v1.freq = s_tx ? App_RadioState_GetTxFreq()
                          : App_RadioState_GetRxFreq();
    s_flow_v1.bw_exp = Sdr_Spectrum_Get_Bw_Exp();
    noise = (s_tx || !Sdr_Spectrum_Is_Noise_Valid())
                ? -128.0f
                : Sdr_Spectrum_Get_Demod_Noise_Est_Db();
    if (noise < -128.0f) {
        noise = -128.0f;
    } else if (noise > 127.0f) {
        noise = 127.0f;
    }
    s_flow_v1.noise_dbm = (int8_t)noise;
    s_flow_v1.hkey = sc.hkey;
}

static void flow_on_ready(void) {
    if (s_profile == 1u) {
        uint32_t crc;

        if (App_Stream_GetMode() != APP_STREAM_MODE_CUSTOM) {
            /* The new packet exceeds the single-frame SLIP buffer; it is only
             * sendable as COBS chunks. */
            if (s_v1_skip_frames == 0u) {
                LOG_WARN("telemetry profile 1 needs custom framing, packet skipped");
                s_v1_skip_frames = APP_TELEMETRY_V1_WARN_FRAMES;
            } else {
                s_v1_skip_frames--;
            }
            return;
        }
        s_v1_skip_frames = 0u;
        if (App_Stream_TelemetryPending()) {
            /* The previous sweep still reads s_flow_v1; a new fill would
             * overwrite it mid-packet. */
            if (s_v1_busy_frames == 0u) {
                LOG_WARN("telemetry v1 send busy, packet skipped");
                s_v1_busy_frames = APP_TELEMETRY_V1_WARN_FRAMES;
            } else {
                s_v1_busy_frames--;
            }
            return;
        }
        s_v1_busy_frames = 0u;
        fill_flow_v1();
        if (Bsp_Crc32_Calc(&s_flow_v1, TELEMETRY_FLOW_V1_CRC_LEN, &crc) != 0) {
            LOG_WARN("crc failed");
            return;
        }
        s_flow_v1.crc = crc;
        App_Stream_SendTelemetry((const uint8_t *)&s_flow_v1,
                                 TELEMETRY_FLOW_V1_SIZE);
        return;
    }

    fill_flow();
    if (Bsp_Crc32_Calc(&s_flow, TELEMETRY_FLOW_CRC_LEN, &s_flow.crc) != 0) {
        LOG_WARN("crc failed");
        return;
    }
    App_Stream_SendTelemetry((const uint8_t *)&s_flow, TELEMETRY_FLOW_SIZE);
}

int App_Telemetry_Init(void) {
    if (Bsp_Crc32_SelfTest() != 0) {
        LOG_ERROR("crc self-test failed");
    }
    if (App_Scheduler_AddEvent(flow_on_ready, APP_SCHED_EV_SPECTRUM_READY) != 0) {
        LOG_ERROR("spectrum ready handler not registered");
        return -1;
    }
    LOG_INFO("telemetry flow ready");
    return 0;
}

void App_Telemetry_SetTx(bool tx) {
    s_tx = tx;
}

void App_Telemetry_SetProfile(uint8_t profile) {
    if (profile > 1u || profile == s_profile) {
        return;
    }
    s_profile = profile;
    Sdr_Spectrum_SetFftSize(profile == 1u ? SDR_SPECTRUM_FFT_SIZE_1024
                                          : SDR_SPECTRUM_FFT_SIZE_512);
    /* A stale skip counter would suppress the first warning of a later skip. */
    s_v1_skip_frames = 0u;
    s_v1_busy_frames = 0u;
    LOG_INFO("telemetry profile %u", (unsigned)profile);
}
