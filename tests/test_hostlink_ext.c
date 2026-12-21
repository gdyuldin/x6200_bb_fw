/*
 * Host test of the extended host-link page (App/app_hostlink_ext.c): a host
 * that writes one command word must change that setting only. The other
 * words were never written, so they hold the 0xFFFFFFFF "not sent" sentinel
 * and no handler may run for them.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "app_hostlink_ext.h"
#include "app_scheduler.h"
#include "app_stream.h"
#include "app_telemetry.h"
#include "sdr_agc.h"
#include "sdr_cessb.h"
#include "sdr_cw.h"
#include "sdr_tx.h"

static AppSchedulerEventFn task;
static int calls_filter, calls_cessb, calls_cw, calls_mode, calls_routes, calls_tap, calls_telem, calls_agc;
static bool cessb_on;
static float cessb_db;
static int failures;

int App_Scheduler_AddEvent(AppSchedulerEventFn fn, AppSchedulerEvent ev) { (void)ev; task = fn; return 0; }
void App_Scheduler_Notify(AppSchedulerEvent ev) { (void)ev; }
AppStreamMode App_Stream_GetMode(void) { return APP_STREAM_MODE_DEFAULT; }
void App_Stream_SetMode(AppStreamMode mode) { (void)mode; calls_mode++; }
void App_Stream_SetDemodTap(AppStreamTapPoint tap) { (void)tap; calls_tap++; }
void App_Stream_SetHostAudioRoutes(uint8_t routes) { (void)routes; calls_routes++; }
void App_Telemetry_SetProfile(uint8_t profile) { (void)profile; calls_telem++; }
void Sdr_AGC_SetNoiseDeltaDb(float db) { (void)db; calls_agc++; }
void Sdr_Cessb_SetParams(bool on, float level_db) { cessb_on = on; cessb_db = level_db; calls_cessb++; }
void Sdr_CW_SetPeak(bool on, float q) { (void)on; (void)q; calls_cw++; }
void Sdr_Tx_SetFilterFreq(uint32_t low_hz, uint32_t high_hz) { (void)low_hz; (void)high_hz; calls_filter++; }

#define EXPECT(c, what) do { if (!(c)) { printf("FAIL %s\n", what); failures++; } else printf("ok   %s\n", what); } while (0)

static void write_reg(uint16_t reg, const uint8_t *d, size_t n) {
    EXPECT(App_HostLinkExt_Write(reg, d, n), "write taken by the extended page");
    task();
}

int main(void) {
    static const uint8_t magic[8] = {'R', '2', 'R', 'F', 'E', '_', 'F', 'W'};
    const uint8_t cessb_off[4] = {0x00, 20, 0x00, 0x00};   /* bit0 0: off, level 2.0 dB */
    const uint8_t cessb_on1[4] = {0x01, 15, 0x00, 0x00};   /* on, 1.5 dB */

    App_HostLinkExt_Init();
    write_reg(0x4000, magic, sizeof magic);
    write_reg(0x4104, cessb_off, sizeof cessb_off);         /* word 1 alone, as a host that knows only CESSB */
    EXPECT(calls_cessb == 1 && !cessb_on && cessb_db > 1.99f && cessb_db < 2.01f, "CESSB off, 2.0 dB applied");
    EXPECT(calls_filter == 0, "TX filter untouched");
    EXPECT(calls_cw == 0, "CW peak untouched");
    EXPECT(calls_mode == 0 && calls_routes == 0 && calls_tap == 0, "stream mode, audio routes and tap untouched");
    EXPECT(calls_telem == 0 && calls_agc == 0, "telemetry and AGC untouched");

    write_reg(0x4104, cessb_on1, sizeof cessb_on1);
    EXPECT(calls_cessb == 2 && cessb_on && cessb_db > 1.49f && cessb_db < 1.51f, "CESSB on, 1.5 dB applied");
    EXPECT(calls_filter + calls_cw + calls_mode + calls_routes + calls_tap + calls_telem + calls_agc == 0,
           "still nothing else applied");

    printf(failures ? "test_hostlink_ext: %d failure(s)\n" : "test_hostlink_ext: all pass\n", failures);
    return failures != 0;
}
