/*
 * Host-side self-test for the PCA9535 shadow/retry layer. Builds the real
 * Devices/drv_pca9535.c against a mock I2C bus so masked writes, retry and the
 * pulse sequence runner are exercised without hardware.
 */

#include <stdio.h>

#include "bsp_i2c_bus.h"
#include "drv_pca9535.h"

static uint32_t s_now;
static uint16_t s_last_value;
static uint8_t  s_last_addr;
static int      s_fail_next;
static int      s_failures;

static void check(int cond, const char *what) {
    if (!cond) {
        printf("FAIL: %s\n", what);
        s_failures++;
    }
}

int Bsp_I2c_WriteTimeout(BspI2cBus bus, uint8_t addr, const uint8_t *data,
                         size_t len, uint32_t timeout_ms) {
    (void)timeout_ms;
    if (bus != BSP_I2C_BUS_1) {
        return -2;
    }
    if (s_fail_next > 0) {
        s_fail_next--;
        return -5;
    }
    if (len == 3u && data[0] == 0x02u) {
        s_last_value = (uint16_t)(data[1] | ((uint16_t)data[2] << 8));
        s_last_addr  = addr;
        return 0;
    }
    if (len == 7u && data[0] == 0x02u) {
        s_last_addr = addr;
        return 0;
    }
    return -3;
}

int Bsp_I2c_WriteReadTimeout(BspI2cBus bus, uint8_t addr, const uint8_t *tx,
                             size_t tx_len, uint8_t *rx, size_t rx_len,
                             uint32_t timeout_ms) {
    (void)bus;
    (void)addr;
    (void)tx;
    (void)tx_len;
    (void)rx;
    (void)rx_len;
    (void)timeout_ms;
    return -4;
}

uint32_t Bsp_Time_GetMs(void) {
    return s_now;
}

void Bsp_Time_DelayMs(uint32_t ms) {
    (void)ms;
}

int main(void) {
    uint16_t values[2] = { 0x0011u, 0x0022u };
    DrvPca9535Sequence seq = { 0 };

    check(Drv_Pca9535_Init() == 0, "init");

    /* Masked writes preserve the bits outside the mask. */
    check(Drv_Pca9535_WriteMasked(DRV_PCA9535_ADDR_PREAMP, 0x00FFu, 0x1234u) == 0,
          "masked write low");
    check(s_last_value == 0x0034u, "masked write keeps only masked bits");
    check(Drv_Pca9535_WriteMasked(DRV_PCA9535_ADDR_PREAMP, 0xFF00u, 0xABCDu) == 0,
          "masked write high");
    check(s_last_value == 0xAB34u, "high mask preserved low bits");

    /* A failed write leaves the request dirty; Retry rewrites the shadow. */
    s_fail_next = 1;
    check(Drv_Pca9535_WriteMasked(DRV_PCA9535_ADDR_PREAMP, 0xFFFFu, 0x5678u) != 0,
          "failed write reported");
    check(s_last_value == 0xAB34u, "failed write did not reach hardware");
    check(Drv_Pca9535_Retry(DRV_PCA9535_ADDR_PREAMP) == 0, "retry succeeds");
    check(s_last_value == 0x5678u, "retry wrote the shadow");

    /* A failed first phase leaves the sequence active; the next tick retries. */
    seq.addr7  = DRV_PCA9535_ADDR_BAND_RELAY;
    seq.mask   = 0x00FFu;
    seq.values = values;
    seq.count  = 2u;
    seq.step_ms = 10u;

    s_fail_next = 1;
    check(Drv_Pca9535_SequenceStart(&seq) != 0, "start phase failed");
    check(Drv_Pca9535_SequenceBusy(&seq), "sequence stays active after start error");
    check(seq.phase == 0u, "phase not advanced on start error");

    s_now += 10u;
    check(Drv_Pca9535_SequenceTick(&seq) == 0, "retry phase 0");
    check(s_last_value == 0x0011u, "phase 0 reached hardware");
    check(Drv_Pca9535_SequenceBusy(&seq), "sequence still active after phase 0");
    check(seq.phase == 1u, "phase advanced after retry");

    /* A failed tick keeps the current phase and active flag. */
    s_fail_next = 1;
    s_now += 10u;
    check(Drv_Pca9535_SequenceTick(&seq) != 0, "phase 1 failed");
    check(Drv_Pca9535_SequenceBusy(&seq), "sequence active after tick error");
    check(seq.phase == 1u, "phase not advanced on tick error");

    check(Drv_Pca9535_SequenceTick(&seq) == 0, "phase 1 retried");
    check(s_last_value == 0x0022u, "phase 1 reached hardware");
    check(!Drv_Pca9535_SequenceBusy(&seq), "busy cleared after last phase");
    check(seq.phase == 2u, "phase advanced to end");

    if (s_failures == 0) {
        printf("pca9535 tests passed\n");
        return 0;
    }
    printf("%d pca9535 test(s) failed\n", s_failures);
    return 1;
}
