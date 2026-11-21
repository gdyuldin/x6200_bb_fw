#include "app_housekeeping.h"

#include <stdbool.h>
#include <stdint.h>

#include "app_alc.h"
#include "app_protect.h"
#include "app_radio.h"
#include "app_scheduler.h"
#include "board_config.h"
#include "bsp_iwdg.h"
#include "bsp_log.h"
#include "drv_fpga.h"

#define LOG_TAG "app.housekeeping"

#define APP_FPGA_TICK_TOLERANCE_PCT 5u

static bool     s_otr_seen;
static uint32_t s_stream_gen;

/*
 * Validate the FPGA tick arrival rate (~48 kHz) and keep the NCO frame alive.
 * The counters are read-and-cleared here in the main loop; a large deviation
 * points at lost or doubled PE10 ticks (overrun in the handler).
 */
static void fpga_validation_1s(void) {
    uint32_t ticks   = Drv_Fpga_TickCount();
    uint32_t samples = Drv_Fpga_SampleCount();
    uint32_t aic     = App_Radio_GetAicSamples();
    uint32_t m       = Drv_Fpga_GetSamplesPerTick();
    uint32_t tol     = BOARD_AUDIO_SAMPLE_RATE_HZ * APP_FPGA_TICK_TOLERANCE_PCT / 100u;
    uint32_t gen     = Drv_Fpga_GetStreamGeneration();

    if (ticks + tol < BOARD_AUDIO_SAMPLE_RATE_HZ || ticks > BOARD_AUDIO_SAMPLE_RATE_HZ + tol) {
        LOG_WARN("fpga tick rate %u/s, expected %u", (unsigned)ticks,
                 (unsigned)BOARD_AUDIO_SAMPLE_RATE_HZ);
    }

    /* AIC frames and FPGA ticks share the audio clock, so samples/M is the
     * tick-equivalent of the stream. Only meaningful while it streams and the
     * branch and M stayed the same over the whole window: a switch makes the
     * sample-to-tick relation incomparable within one window. */
    if (gen == s_stream_gen && m != 0u && samples >= m) {
        uint32_t expected = samples / m;
        if (aic + tol < expected || aic > expected + tol) {
            LOG_WARN("aic/fpga clock desync: aic %u, fpga %u", (unsigned)aic,
                     (unsigned)expected);
        }
    }
    s_stream_gen = gen;

    /* Warn on the rising edge only, so sustained clipping is not spammed. */
    DrvFpgaStatus st;
    Drv_Fpga_GetStatus(&st);
    bool otr = st.adc_otr || st.dac_otr;
    if (otr && !s_otr_seen) {
        LOG_WARN("fpga over-range: adc %u dac %u", (unsigned)st.adc_otr,
                 (unsigned)st.dac_otr);
    }
    s_otr_seen = otr;
}

static void tx_gain_stats_1s(void) {
    // uint32_t gmin, gmax, gmean, n, smin, smax;

    // App_Alc_TakeGainStats(&gmin, &gmax, &gmean, &n, &smin, &smax);
    // if (n != 0u) {
    //     LOG_INFO("tx gain q15 %u..%u mean %u, gslow %u..%u n %u",
    //              (unsigned)gmin, (unsigned)gmax, (unsigned)gmean,
    //              (unsigned)smin, (unsigned)smax, (unsigned)n);
    // }
}

static void housekeeping_1s(void) {
    Bsp_Iwdg_Kick();
    fpga_validation_1s();
    /* TX staging overflow is accumulated in the I2S DMA ISR; report and reset
     * it here at most once per second. */
    App_Radio_LogTxDrops();
    tx_gain_stats_1s();

    /* Supply for the ALC saturation limit: the higher of battery and external,
     * as the PA sees it. */
    {
        AppProtectSnapshot p;

        App_Protect_GetSnapshot(&p);
        App_Alc_NotifySupply((uint16_t)((p.gauge.batt_mv > p.vext_mv)
                                        ? p.gauge.batt_mv
                                        : p.vext_mv));
    }
}

int App_Housekeeping_Init(void) {
    return App_Scheduler_Add(housekeeping_1s, BOARD_HOUSEKEEPING_PERIOD_MS);
}
