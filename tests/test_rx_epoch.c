/*
 * Host-side self-test for the raw RX epoch settle latch
 * (Drv_Fpga_RawEpochReady in Devices/drv_fpga.h). Exercises the 1..128 sample
 * settle lead, latching once write_pos reaches valid_from, staying ready past
 * 2^31 samples and across uint32 wraparound, and clearing the latch on a new
 * epoch generation.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "drv_fpga.h"

static int s_failures;

static void check(int cond, const char *what) {
    if (!cond) {
        printf("FAIL: %s\n", what);
        s_failures++;
    }
}

typedef struct {
    uint32_t gen_seen;
    bool     ready;
} EpochConsumer;

/* Mirrors the generation check in radio_read_iq (falls through) and
 * Sdr_Spectrum_Process (returns on generation change, checks on the next
 * call). */
static bool rx_step(EpochConsumer *c, const DrvFpgaRawEpoch *epoch) {
    if (epoch->generation != c->gen_seen) {
        c->gen_seen = epoch->generation;
        c->ready    = false;
    }
    return Drv_Fpga_RawEpochReady(epoch, &c->ready);
}

static bool spectrum_step(EpochConsumer *c, const DrvFpgaRawEpoch *epoch) {
    if (epoch->generation != c->gen_seen) {
        c->gen_seen = epoch->generation;
        c->ready    = false;
        return false;
    }
    return Drv_Fpga_RawEpochReady(epoch, &c->ready);
}

static DrvFpgaRawEpoch make_epoch(uint32_t gen, uint32_t write_pos,
                                  uint32_t valid_from) {
    return (DrvFpgaRawEpoch){
        .generation       = gen,
        .write_pos        = write_pos,
        .valid_from       = valid_from,
        .samples_per_tick = 4u,
        .fftdec           = 1u,
    };
}

static void test_settle_and_wrap(uint32_t start_pos) {
    uint32_t valid_from = start_pos + DRV_FPGA_RX_SETTLE_SAMPLES;
    bool     ready      = false;

    /* Lead of 128..1 samples: not ready, latch stays clear. */
    for (uint32_t lead = DRV_FPGA_RX_SETTLE_SAMPLES; lead >= 1u; --lead) {
        DrvFpgaRawEpoch e = make_epoch(1u, valid_from - lead, valid_from);

        check(!Drv_Fpga_RawEpochReady(&e, &ready), "lead 1..128 not ready");
        check(!ready, "latch stays clear while settling");
    }

    /* write_pos == valid_from: ready, and stays ready. */
    {
        static const uint32_t offsets[] = {
            0u,
            1u,
            128u,
            0x7FFFFFFFu,
            /* The signed gap turns negative at 2^31 and stays negative
             * until 2^32 - 1; the last 128 values before wrap also alias the
             * initial 1..128 settle lead. */
            0x80000000u,
            0x80000001u,
            0xC0000000u,
            0xFFFFFFFFu - DRV_FPGA_RX_SETTLE_SAMPLES,
            0xFFFFFFFFu - 1u,
            0xFFFFFFFFu,
        };

        for (size_t i = 0u; i < sizeof(offsets) / sizeof(offsets[0]); ++i) {
            DrvFpgaRawEpoch e =
                make_epoch(1u, valid_from + offsets[i], valid_from);

            check(Drv_Fpga_RawEpochReady(&e, &ready),
                  "ready at and past valid_from");
            check(ready, "latch stays set");
        }

        /* Explicit raw uint32 wrap boundary (0xFFFFFFFF -> 0). */
        DrvFpgaRawEpoch pre_wrap  = make_epoch(1u, UINT32_MAX, valid_from);
        DrvFpgaRawEpoch post_wrap = make_epoch(1u, 0u, valid_from);
        check(Drv_Fpga_RawEpochReady(&pre_wrap, &ready),
              "ready at UINT32_MAX");
        check(Drv_Fpga_RawEpochReady(&post_wrap, &ready),
              "ready across uint32 wrap");
    }
}

static void test_generation_reset(void) {
    EpochConsumer rx   = { .gen_seen = 1u, .ready = false };
    EpochConsumer spec = { .gen_seen = 1u, .ready = false };
    uint32_t      vf1  = DRV_FPGA_RX_SETTLE_SAMPLES;

    /* Settle epoch 1 and advance past 2^31 samples (3h06m25s at 192 kHz). */
    DrvFpgaRawEpoch e1_settled = make_epoch(1u, vf1, vf1);
    check(rx_step(&rx, &e1_settled), "rx epoch 1 settled");
    check(spectrum_step(&spec, &e1_settled), "spectrum epoch 1 settled");

    uint32_t        pos_aged = vf1 + 0x80000000u;
    DrvFpgaRawEpoch e1_aged  = make_epoch(1u, pos_aged, vf1);
    check(rx_step(&rx, &e1_aged), "rx epoch 1 stays ready at +2^31");
    check(spectrum_step(&spec, &e1_aged),
          "spectrum epoch 1 stays ready at +2^31");

    /* New generation starts with write_pos behind valid_from by 128 samples. */
    uint32_t        vf2      = pos_aged + DRV_FPGA_RX_SETTLE_SAMPLES;
    DrvFpgaRawEpoch e2_start = make_epoch(2u, pos_aged, vf2);
    check(!rx_step(&rx, &e2_start), "rx new generation clears latch at 128");
    check(!rx.ready, "rx latch cleared on generation change");
    check(!spectrum_step(&spec, &e2_start),
          "spectrum new generation returns on resync");
    check(!spec.ready, "spectrum latch cleared on generation change");

    /* Still settling down to lead = 1. */
    for (uint32_t lead = DRV_FPGA_RX_SETTLE_SAMPLES; lead >= 1u; --lead) {
        DrvFpgaRawEpoch e2_wait = make_epoch(2u, vf2 - lead, vf2);
        check(!rx_step(&rx, &e2_wait), "rx epoch 2 settling");
        check(!spectrum_step(&spec, &e2_wait), "spectrum epoch 2 settling");
    }

    /* Caught up to valid_from, and stays ready past another 2^31 samples. */
    DrvFpgaRawEpoch e2_ready = make_epoch(2u, vf2, vf2);
    check(rx_step(&rx, &e2_ready), "rx epoch 2 ready at valid_from");
    check(spectrum_step(&spec, &e2_ready),
          "spectrum epoch 2 ready at valid_from");

    DrvFpgaRawEpoch e2_aged = make_epoch(2u, vf2 + 0x80000000u, vf2);
    check(rx_step(&rx, &e2_aged), "rx epoch 2 stays ready at +2^31");
    check(spectrum_step(&spec, &e2_aged),
          "spectrum epoch 2 stays ready at +2^31");
}

int main(void) {
    test_settle_and_wrap(0u);
    test_settle_and_wrap(0x7FFFFFC0u);
    test_settle_and_wrap(0x80000100u);
    test_settle_and_wrap(0xFFFFFFC0u);
    test_generation_reset();

    if (s_failures != 0) {
        printf("%d FAILURES\n", s_failures);
        return 1;
    }
    printf("test_rx_epoch OK\n");
    return 0;
}
