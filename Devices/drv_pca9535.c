#include "drv_pca9535.h"

#include <errno.h>
#include <stddef.h>

#include "bsp_i2c_bus.h"
#include "bsp_log.h"
#include "bsp_time.h"

#define LOG_TAG "drv.pca9535"

/* Register pointer bytes; the output register is a 16-bit pair that the device
 * auto-increments after the pointer byte. */
#define PCA9535_REG_INPUT  0x00u
#define PCA9535_REG_OUTPUT 0x02u

/* Init retries the whole 0x02..0x07 configuration burst on a bus error. */
#define PCA9535_INIT_ATTEMPTS      3u
#define PCA9535_INIT_RETRY_DELAY_MS 1u

/* Retry logs are throttled: first failure and then every N attempts. */
#define PCA9535_RETRY_LOG_EVERY 100u

typedef struct {
    uint8_t  addr7;
    uint16_t shadow;
    uint16_t applied;
    bool     dirty;
    uint16_t retry;
} DrvPca9535State;

static DrvPca9535State s_dev[] = {
    { DRV_PCA9535_ADDR_PREAMP,     0u, 0u, false, 0u },
    { DRV_PCA9535_ADDR_BAND_RELAY, 0u, 0u, false, 0u },
    { DRV_PCA9535_ADDR_ATU,        0u, 0u, false, 0u },
};

static DrvPca9535State *pca9535_find(uint8_t addr7) {
    for (size_t i = 0; i < sizeof(s_dev) / sizeof(s_dev[0]); ++i) {
        if (s_dev[i].addr7 == addr7) {
            return &s_dev[i];
        }
    }
    return 0;
}

static int pca9535_flush(DrvPca9535State *d, uint16_t value) {
    const uint8_t buf[3] = { PCA9535_REG_OUTPUT,
                             (uint8_t)(value & 0xFFu),
                             (uint8_t)(value >> 8) };
    return Bsp_I2c_WriteTimeout(BSP_I2C_BUS_1, d->addr7, buf, sizeof(buf),
                                DRV_PCA9535_XFER_TIMEOUT_MS);
}

/* The shadow always takes the desired value, even on failure: a timeout leaves
 * the hardware state unknown, so the next flush must rewrite the same request. */
static int pca9535_apply_masked(DrvPca9535State *d, uint16_t mask,
                                uint16_t value) {
    uint16_t next = (uint16_t)((d->shadow & (uint16_t)~mask) | (value & mask));
    int      rc;

    d->shadow = next;
    rc = pca9535_flush(d, next);
    if (rc == 0) {
        d->applied = next;
        d->dirty   = false;
        d->retry   = 0u;
    } else {
        d->dirty = true;
    }
    return rc;
}

static void pca9535_log_failure(DrvPca9535State *d, uint16_t retry, int rc) {
    (void)d;
    (void)rc;
    if (retry == 0u || (retry % PCA9535_RETRY_LOG_EVERY) == 0u) {
        LOG_WARN("write 0x%02X failed (%d), retrying", (unsigned)d->addr7, rc);
    }
}

int Drv_Pca9535_WriteMasked(uint8_t addr7, uint16_t mask, uint16_t value) {
    DrvPca9535State *d = pca9535_find(addr7);
    int              rc;

    if (d == 0) {
        return -ENODEV;
    }
    rc = pca9535_apply_masked(d, mask, value);
    if (rc != 0) {
        pca9535_log_failure(d, d->retry, rc);
        d->retry++;
    }
    return rc;
}

int Drv_Pca9535_Write(uint8_t addr7, uint16_t value) {
    DrvPca9535State *d = pca9535_find(addr7);
    int              rc;

    if (d == 0) {
        return -ENODEV;
    }
    d->shadow = value;
    rc = pca9535_flush(d, value);
    if (rc == 0) {
        d->applied = value;
        d->dirty   = false;
        d->retry   = 0u;
    } else {
        d->dirty = true;
        pca9535_log_failure(d, d->retry, rc);
        d->retry++;
    }
    return rc;
}

int Drv_Pca9535_Retry(uint8_t addr7) {
    DrvPca9535State *d = pca9535_find(addr7);
    int              rc;

    if (d == 0) {
        return -ENODEV;
    }
    if (!d->dirty) {
        return 0;
    }
    rc = pca9535_flush(d, d->shadow);
    if (rc == 0) {
        d->applied = d->shadow;
        d->dirty   = false;
        d->retry   = 0u;
    } else {
        pca9535_log_failure(d, d->retry, rc);
        d->retry++;
    }
    return rc;
}

int Drv_Pca9535_ReadInputs(uint8_t addr7, uint16_t *value) {
    const uint8_t reg = PCA9535_REG_INPUT;
    uint8_t       buf[2] = { 0, 0 };
    int           rc;

    if (value == 0 || pca9535_find(addr7) == 0) {
        return -ENODEV;
    }
    rc = Bsp_I2c_WriteReadTimeout(BSP_I2C_BUS_1, addr7, &reg, 1, buf, sizeof(buf),
                                  DRV_PCA9535_XFER_TIMEOUT_MS);
    if (rc != 0) {
        return rc;
    }
    *value = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8));
    return 0;
}

int Drv_Pca9535_SequenceStart(DrvPca9535Sequence *seq) {
    DrvPca9535State *d;
    int              rc;

    if (seq == 0 || seq->values == 0 || seq->count == 0u) {
        return -EINVAL;
    }
    d = pca9535_find(seq->addr7);
    if (d == 0) {
        return -ENODEV;
    }
    if (seq->active) {
        return -EBUSY;
    }

    seq->phase    = 0u;
    seq->retry    = 0u;
    seq->deadline = Bsp_Time_GetMs() + seq->step_ms;
    seq->active   = true;

    rc = pca9535_apply_masked(d, seq->mask, seq->values[0]);
    if (rc == 0) {
        seq->phase = 1u;
        if (seq->phase >= seq->count) {
            seq->active = false;
        }
    } else {
        pca9535_log_failure(d, seq->retry, rc);
        seq->retry++;
    }
    return rc;
}

int Drv_Pca9535_SequenceTick(DrvPca9535Sequence *seq) {
    DrvPca9535State *d;
    int              rc;

    if (seq == 0 || !seq->active) {
        return 0;
    }
    if ((int32_t)(Bsp_Time_GetMs() - seq->deadline) < 0) {
        return 0;
    }
    d = pca9535_find(seq->addr7);
    if (d == 0) {
        return -ENODEV;
    }

    rc = pca9535_apply_masked(d, seq->mask, seq->values[seq->phase]);
    if (rc != 0) {
        if (seq->retry == 0u || (seq->retry % PCA9535_RETRY_LOG_EVERY) == 0u) {
            LOG_WARN("sequence 0x%02X phase %u failed (%d), retrying",
                     (unsigned)seq->addr7, (unsigned)seq->phase, rc);
        }
        seq->retry++;
        return rc;
    }

    seq->retry = 0u;
    seq->phase++;
    if (seq->phase >= seq->count) {
        seq->active = false;
    } else {
        seq->deadline = Bsp_Time_GetMs() + seq->step_ms;
    }
    return 0;
}

bool Drv_Pca9535_SequenceBusy(const DrvPca9535Sequence *seq) {
    return seq != 0 && seq->active;
}

int Drv_Pca9535_Init(void) {
    /* Outputs 0, polarity 0, configuration 0 (all 16 pins outputs) for all three
     * expanders. The registers are 0x02..0x07; one auto-increment burst writes
     * the whole block. */
    static const uint8_t addrs[] = { DRV_PCA9535_ADDR_PREAMP,
                                     DRV_PCA9535_ADDR_BAND_RELAY,
                                     DRV_PCA9535_ADDR_ATU };
    static const uint8_t cfg[7] = { PCA9535_REG_OUTPUT, 0u, 0u, 0u, 0u, 0u, 0u };

    for (size_t i = 0; i < sizeof(addrs) / sizeof(addrs[0]); ++i) {
        DrvPca9535State *d = pca9535_find(addrs[i]);
        int              rc = -1;

        for (uint8_t attempt = 0; attempt < PCA9535_INIT_ATTEMPTS; ++attempt) {
            rc = Bsp_I2c_WriteTimeout(BSP_I2C_BUS_1, addrs[i], cfg, sizeof(cfg),
                                      DRV_PCA9535_XFER_TIMEOUT_MS);
            if (rc == 0) {
                break;
            }
            Bsp_Time_DelayMs(PCA9535_INIT_RETRY_DELAY_MS);
        }
        if (rc != 0) {
            LOG_WARN("init 0x%02X failed (%d)", (unsigned)addrs[i], rc);
            return rc;
        }
        d->shadow  = 0u;
        d->applied = 0u;
        d->dirty   = false;
        d->retry   = 0u;
    }
    return 0;
}
