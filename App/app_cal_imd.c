#include "app_cal.h"

#include <stdbool.h>
#include <stdint.h>

#include "app_alc.h"
#include "app_console.h"
#include "app_nvram.h"
#include "app_pa_temp_comp.h"
#include "app_protect.h"
#include "app_ptt.h"
#include "app_radio.h"
#include "app_radio_state.h"
#include "app_scheduler.h"
#include "bsp_log.h"
#include "sdr_common.h"
#include "sdr_two_tone.h"

#define LOG_TAG "app.cal.imd"

/* Several reports per second: the supply droops under load during a run. */
#define APP_CAL_IMD_REPORT_MS 200u

static bool s_active;
static bool s_tx_on;

static void imd_report(void) {
    AppProtectSnapshot   p;
    AppPaTempCompStatus  tc;
    const DrvNvramCalib *calib;
    uint32_t             vsup;
    uint32_t             bias_d;
    uint32_t             bias_f;
    int32_t              t;
    uint32_t             t_abs;

    App_Protect_GetSnapshot(&p);
    App_PaTempComp_GetStatus(&tc);
    calib = App_Nvram_Calib();

    vsup   = (p.gauge.batt_mv > p.vext_mv) ? p.gauge.batt_mv : p.vext_mv;
    bias_d = (uint32_t)((int32_t)calib->bias_drive + (tc.applied_drive_q8 >> 8));
    bias_f = (uint32_t)((int32_t)calib->bias_final + (tc.applied_final_q8 >> 8));

    if (!p.pa_valid) {
        LOG_INFO("amp=%.1f dB peak=%.4f vsup=%u mV (batt=%u vext=%u) f=%u Hz "
                 "temp=-- bias=D%u/F%u",
                 (double)Sdr_TwoTone_GetAmpDb(),
                 (double)Sdr_Db2Lin(Sdr_TwoTone_GetAmpDb()), (unsigned)vsup,
                 (unsigned)p.gauge.batt_mv, (unsigned)p.vext_mv,
                 (unsigned)App_RadioState_GetTxFreq(), (unsigned)bias_d,
                 (unsigned)bias_f);
        return;
    }

    t     = p.pa_temp_mc;
    t_abs = (t < 0) ? (uint32_t)(-t) : (uint32_t)t;
    LOG_INFO("amp=%.1f dB peak=%.4f vsup=%u mV (batt=%u vext=%u) f=%u Hz "
             "temp=%s%u.%01uC bias=D%u/F%u",
             (double)Sdr_TwoTone_GetAmpDb(),
             (double)Sdr_Db2Lin(Sdr_TwoTone_GetAmpDb()), (unsigned)vsup,
             (unsigned)p.gauge.batt_mv, (unsigned)p.vext_mv,
             (unsigned)App_RadioState_GetTxFreq(), (t < 0) ? "-" : "",
             (unsigned)(t_abs / 1000u), (unsigned)((t_abs % 1000u) / 100u),
             (unsigned)bias_d, (unsigned)bias_f);
}

static void imd_task(void) {
    if (!s_active || App_Radio_GetRadioMode() != APP_RADIO_MODE_TX) {
        return;
    }
    imd_report();
}

static void imd_enter(void) {
    s_active = true;
    s_tx_on  = false;
    Sdr_TwoTone_Init();
    App_Alc_SetBypass(true);
    imd_report();
}

static void imd_exit(void) {
    s_active = false;
    s_tx_on  = false;
    App_Ptt_SetTwoTone(false);
    App_Alc_SetBypass(false);
}

static void imd_on_key(char c) {
    switch (c) {
    case 't':
        s_tx_on = !s_tx_on;
        if (s_tx_on) {
            Sdr_TwoTone_Reset();
        }
        App_Ptt_SetTwoTone(s_tx_on);
        break;
    case '+':
        Sdr_TwoTone_SetAmpDb(Sdr_TwoTone_GetAmpDb() + 0.2f);
        imd_report();
        break;
    case '-':
        Sdr_TwoTone_SetAmpDb(Sdr_TwoTone_GetAmpDb() - 0.2f);
        imd_report();
        break;
    case 'p':
        break;
    default:
        LOG_WARN("unknown key '%c'", c);
        break;
    }
}

static void imd_help(void) {
    LOG_INFO("imd: t tx on/off, +/- 1 dB (%.0f..0 dBFS), p print, q exit",
             (double)SDR_TWO_TONE_DB_MIN);
}

static const AppConsoleMode s_mode = {
    .key    = 'x',
    .name   = "imd",
    .enter  = imd_enter,
    .exit   = imd_exit,
    .on_key = imd_on_key,
    .report = imd_report,
    .help   = imd_help,
    .tick   = 0,
};

int App_CalImd_Init(void) {
    int rc = App_Console_RegisterMode(&s_mode);

    if (rc != 0) {
        return rc;
    }
    return App_Scheduler_Add(imd_task, APP_CAL_IMD_REPORT_MS);
}
