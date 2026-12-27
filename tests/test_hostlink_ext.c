/*
 * Host test of the extended host-link page (App/app_hostlink_ext.c): word
 * validation, the "not sent" sentinel, magic gating and the stream/telemetry
 * profile pair rules. Built against the real source; scheduler, stream,
 * telemetry, SDR and log calls are stand-ins.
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
static int calls_filter, calls_cessb, calls_cw, calls_mode, calls_routes;
static int calls_tap, calls_telem, calls_agc;
static uint32_t filter_low, filter_high;
static bool cessb_on, cw_on;
static float cessb_db, cw_q, agc_db;
static uint8_t routes;
static AppStreamTapPoint tap;
static AppStreamMode stream_mode;
static uint8_t telemetry_profile;

static char order[64];
static size_t order_len;
static int failures;

int App_Scheduler_AddEvent(AppSchedulerEventFn fn, AppSchedulerEvent ev)
{
    (void)ev;
    task = fn;
    return 0;
}

void App_Scheduler_Notify(AppSchedulerEvent ev) { (void)ev; }

AppStreamMode App_Stream_GetMode(void) { return stream_mode; }

void App_Stream_SetMode(AppStreamMode mode)
{
    stream_mode = mode;
    calls_mode++;
    if (order_len < sizeof(order) - 1u) {
        order[order_len++] = 'M';
        order[order_len] = '\0';
    }
}

void App_Stream_SetDemodTap(AppStreamTapPoint point)
{
    tap = point;
    calls_tap++;
}

void App_Stream_SetHostAudioRoutes(uint8_t value)
{
    routes = value;
    calls_routes++;
}

void App_Telemetry_SetProfile(uint8_t profile)
{
    telemetry_profile = profile;
    calls_telem++;
    if (order_len < sizeof(order) - 1u) {
        order[order_len++] = 'P';
        order[order_len] = '\0';
    }
}

uint8_t App_Telemetry_GetProfile(void) { return telemetry_profile; }

void Sdr_AGC_SetNoiseDeltaDb(float db)
{
    agc_db = db;
    calls_agc++;
}

void Sdr_Cessb_SetParams(bool on, float level_db)
{
    cessb_on = on;
    cessb_db  = level_db;
    calls_cessb++;
}

void Sdr_CW_SetPeak(bool on, float q)
{
    cw_on = on;
    cw_q  = q;
    calls_cw++;
}

void Sdr_Tx_SetFilterFreq(uint32_t low_hz, uint32_t high_hz)
{
    filter_low  = low_hz;
    filter_high = high_hz;
    calls_filter++;
}

static void check(int cond, const char *what)
{
    if (!cond) {
        printf("FAIL: %s\n", what);
        failures++;
    }
}

static void reset_calls(void)
{
    calls_filter = 0;
    calls_cessb  = 0;
    calls_cw     = 0;
    calls_mode   = 0;
    calls_routes = 0;
    calls_tap    = 0;
    calls_telem  = 0;
    calls_agc    = 0;
    order_len    = 0;
    memset(order, 0, sizeof(order));
}

static int total_calls(void)
{
    return calls_mode + calls_routes + calls_tap + calls_telem + calls_agc +
           calls_filter + calls_cessb + calls_cw;
}

static void write_apply(uint16_t reg, const uint8_t *data, size_t len)
{
    check(App_HostLinkExt_Write(reg, data, len), "write captured by the page");
    task();
}

static void write_word(uint16_t reg, uint32_t word)
{
    write_apply(reg, (const uint8_t *)&word, sizeof(word));
}

static void write_pair(uint32_t stream, uint32_t profile)
{
    uint32_t words[4] = {
        stream, 0xFFFFFFFFu, 0xFFFFFFFFu, profile
    };
    write_apply(0x410Cu, (const uint8_t *)words, sizeof(words));
}

int main(void)
{
    static const uint8_t magic[8] = {'R', '2', 'R', 'F', 'E', '_', 'F', 'W'};
    const uint32_t cessb_off = 20u << 8;
    const uint32_t cessb_on1 = (15u << 8) | 1u;
    const uint32_t filter_word = (300u << 16) | 2700u;
    const uint32_t cw_word = (50u << 8) | 1u;
    uint8_t info[12];
    size_t n;

    check(App_HostLinkExt_Init() == 0 && task != 0, "init");

    n = App_HostLinkExt_Read(0x4008, info, sizeof(info));
    check(n == sizeof(info), "info block read before magic");
    if (n == sizeof(info)) {
        uint32_t words[3];

        memcpy(words, info, sizeof(words));
        check(words[0] == 1u && words[1] == 24000u && words[2] == 64u,
              "info block words");
    }
    n = App_HostLinkExt_Read(0x400C, info, 4u);
    {
        uint32_t word = 0u;

        memcpy(&word, info, sizeof(word));
        check(n == 4u && word == 24000u, "info block partial read");
    }
    check(App_HostLinkExt_Read(0x4014, info, sizeof(info)) == 0u,
          "info read outside block returns 0");
    check(App_HostLinkExt_Read(0x4008, 0, sizeof(info)) == 0u,
          "info read without destination returns 0");

    check(!App_HostLinkExt_Write(0x4200, info, 4u), "write outside page falls through");
    check(!App_HostLinkExt_Write(0x3FFC, info, 4u), "write below page falls through");
    check(!App_HostLinkExt_Write(0x4008, info, 4u), "info block is read-only");

    reset_calls();
    write_word(0x4104, cessb_off);
    check(calls_cessb == 0 && total_calls() == 0, "command before magic ignored");

    write_apply(0x4000, magic, 7u);
    write_word(0x4104, cessb_off);
    check(calls_cessb == 0 && total_calls() == 0, "partial magic does not open page");

    {
        uint8_t bad_magic[8];

        memcpy(bad_magic, magic, sizeof(bad_magic));
        bad_magic[7] = 'X';
        write_apply(0x4000, bad_magic, sizeof(bad_magic));
        write_word(0x4104, cessb_off);
        check(calls_cessb == 0 && total_calls() == 0,
              "magic mismatch does not open page");
    }

    write_apply(0x4000, magic, sizeof(magic));
    check(calls_cessb == 0 && total_calls() == 0,
          "pre-magic command is not replayed after magic");

    reset_calls();
    write_word(0x4104, cessb_off);
    check(calls_cessb == 1 && total_calls() == 1 && !cessb_on &&
              cessb_db > 1.99f && cessb_db < 2.01f,
          "CESSB off, 2.0 dB applied");
    check(calls_filter == 0 && calls_cw == 0 && calls_mode == 0 &&
              calls_routes == 0 && calls_tap == 0 && calls_telem == 0 &&
              calls_agc == 0,
          "only CESSB word applied");

    write_word(0x4104, cessb_on1);
    check(calls_cessb == 2 && total_calls() == 2 && cessb_on &&
              cessb_db > 1.49f && cessb_db < 1.51f,
          "CESSB on, 1.5 dB applied");
    check(calls_filter + calls_cw + calls_mode + calls_routes + calls_tap +
              calls_telem + calls_agc == 0,
          "still nothing else applied");

    reset_calls();
    write_word(0x4100, 0xFFFFFFFFu);
    check(calls_filter == 0 && total_calls() == 0, "sentinel ignored");
    write_word(0x4100, filter_word);
    check(calls_filter == 1 && total_calls() == 1 && filter_low == 300u &&
              filter_high == 2700u,
          "real word after sentinel applied");

    reset_calls();
    {
        uint32_t two[2] = { cessb_off, 0xFFFFFFFFu };

        write_apply(0x4104, (const uint8_t *)two, sizeof(two));
        check(calls_cessb == 1 && total_calls() == 1 && calls_cw == 0,
              "sentinel inside a multi-word write is ignored");
    }

    reset_calls();
    {
        uint8_t word[4] = { 0x01, 0x0F, 0x00, 0x00 };

        write_apply(0x4105, word, sizeof(word));
        check(calls_cessb == 0 && total_calls() == 0,
              "unaligned command address rejected");
        write_apply(0x4104, word, 2u);
        check(calls_cessb == 0 && total_calls() == 0,
              "non-word command length rejected");
        write_apply(0x41FDu, word, sizeof(word));
        check(calls_cessb == 0 && total_calls() == 0,
              "command crossing the block end rejected");
    }

    reset_calls();
    write_word(0x4108, cw_word);
    check(calls_cw == 1 && total_calls() == 1 && cw_on &&
              cw_q > 4.99f && cw_q < 5.01f,
          "CW peak word applied alone");

    reset_calls();
    write_word(0x4110, 0x05u);
    check(calls_routes == 1 && total_calls() == 1 && routes == 0x05u,
          "audio routes word applied alone");

    reset_calls();
    write_word(0x4114, 1u);
    check(calls_tap == 1 && total_calls() == 1 && tap == APP_STREAM_TAP_AUDIO,
          "demod tap word applied alone");

    reset_calls();
    write_word(0x411C, 16u);
    check(calls_agc == 1 && total_calls() == 1 && agc_db > 15.99f &&
              agc_db < 16.01f,
          "AGC word applied alone");

    write_pair(0u, 0u);
    check(stream_mode == APP_STREAM_MODE_DEFAULT && telemetry_profile == 0u,
          "baseline stream/profile state");

    reset_calls();
    write_word(0x4118, 1u);
    check(stream_mode == APP_STREAM_MODE_DEFAULT && telemetry_profile == 0u &&
              calls_mode == 0 && calls_telem == 0,
          "profile 1 with default framing is held");

    reset_calls();
    write_word(0x410C, 1u);
    check(stream_mode == APP_STREAM_MODE_CUSTOM && telemetry_profile == 1u &&
              calls_mode == 1 && calls_telem == 1 && strcmp(order, "MP") == 0,
          "profile 1 with custom framing applies mode then profile");

    reset_calls();
    write_word(0x410C, 0u);
    check(stream_mode == APP_STREAM_MODE_CUSTOM && telemetry_profile == 1u &&
              calls_mode == 0 && calls_telem == 0,
          "turning framing off under profile 1 is held");

    reset_calls();
    write_word(0x4118, 0u);
    check(stream_mode == APP_STREAM_MODE_DEFAULT && telemetry_profile == 0u &&
              calls_mode == 1 && calls_telem == 1 && strcmp(order, "PM") == 0,
          "profile 0 with default framing applies profile then mode");

    reset_calls();
    write_pair(1u, 1u);
    check(stream_mode == APP_STREAM_MODE_CUSTOM && telemetry_profile == 1u &&
              calls_mode == 1 && calls_telem == 1 && strcmp(order, "MP") == 0,
          "valid pair in one transaction applies without extra steps");
    check(calls_routes == 0 && calls_tap == 0,
          "sentinel filler words in the pair are ignored");

    reset_calls();
    write_word(0x4118, 0u);
    check(stream_mode == APP_STREAM_MODE_CUSTOM && telemetry_profile == 0u &&
              calls_mode == 0 && calls_telem == 1 && strcmp(order, "P") == 0,
          "profile 0 keeps custom framing");

    reset_calls();
    write_word(0x4118, 1u);
    check(stream_mode == APP_STREAM_MODE_CUSTOM && telemetry_profile == 1u &&
              calls_mode == 0 && calls_telem == 1 && strcmp(order, "P") == 0,
          "profile 1 applies immediately with custom framing");

    reset_calls();
    write_word(0x410C, 0u);
    check(telemetry_profile == 1u && calls_mode == 0 && calls_telem == 0,
          "framing off under profile 1 is held again");

    reset_calls();
    write_word(0x4118, 0u);
    check(stream_mode == APP_STREAM_MODE_DEFAULT && telemetry_profile == 0u &&
              calls_mode == 1 && calls_telem == 1 && strcmp(order, "PM") == 0,
          "profile 0 then framing off returns to default");

    if (failures == 0) {
        printf("test_hostlink_ext: all pass\n");
        return 0;
    }
    printf("test_hostlink_ext: %d failure(s)\n", failures);
    return 1;
}
