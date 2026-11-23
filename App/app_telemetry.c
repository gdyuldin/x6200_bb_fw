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
#include "drv_hm_key.h"
#include "sdr_rx.h"
#include "sdr_squelch.h"
#include "sdr_spectrum.h"

#define LOG_TAG "app.telemetry"

_Static_assert(SDR_SPECTRUM_FFT_SIZE == TELEMETRY_FLOW_FFT_BINS,
               "telemetry bins must match the FFT size");

static bool            s_tx;
static telemetry_flow_t s_flow;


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

static void fill_flow(void) {
    AppProtectSnapshot   snap;
    AppTxMonitorSnapshot tx;
    const float          *db = Sdr_Spectrum_Get_Db();
    uint32_t             flags = 0u;

    App_Protect_GetSnapshot(&snap);
    App_TxMonitor_GetSnapshot(&tx);

    memset(&s_flow, 0, sizeof(s_flow));
    s_flow.magic = TELEMETRY_FLOW_MAGIC;
    for (size_t i = 0; i < TELEMETRY_FLOW_FFT_BINS; i++) {
        int v = (int)(db[i] + 127.0f);
        if (v < 0) {
            v = 0;
        } else if (v > 255) {
            v = 255;
        }
        s_flow.samples[i] = (uint8_t)v;
    }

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
    s_flow.flag = flags;
    s_flow.atu_params = App_Atu_GetParams();

    {
        float dbm = Sdr_Rx_Get_Level_Db();

        /* The RX front-end gain/loss sits between the antenna and the measured
         * level, so refer the reading back to the antenna while receiving. */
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
        s_flow.dbm = (int8_t)dbm;
    }

    s_flow.tx_power = clamp_tenths(tx.fwd_power_peak);
    s_flow.vswr = clamp_tenths(tx.swr);
    s_flow.alc_level = App_Alc_GetLevel();
    s_flow.vext = (uint8_t)(snap.vext_mv / 100u);
    s_flow.vbat = (uint8_t)(snap.gauge.batt_mv / 100u);
    s_flow.batcap = (int8_t)(snap.gauge.soc_d_pct / 10u);
    s_flow.bat_temp = (int8_t)(snap.gauge.temp_mc / 1000);
    s_flow.shutdown_count = App_Power_GetCountdownS();
    s_flow.hkey = Drv_HmKey_GetCode();
}

static void flow_on_ready(void) {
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
