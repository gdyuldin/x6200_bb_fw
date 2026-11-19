#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * PCA9535 16-bit I2C I/O expanders on I2C1 (BSP_I2C_BUS_1).
 *
 * Three parts sit on the bus: the preamp/BPF expander 0x20, the band-relay/LPF
 * expander 0x21 and the ATU L/C expander 0x24. The driver is the single owner
 * of a 16-bit output shadow per address, so every write is a read-modify-write
 * against the shadow and never clobbers bits owned by another writer. The
 * shadow holds the desired state; a write is committed to the applied state
 * only after a successful transfer. A failed transfer leaves the dirty flag set
 * so the same desired state is retried without changing the request.
 *
 * Expander 0x21 is shared by two owners through disjoint masks: the LPF uses
 * bits [15:6] and the ATU switch/tuner_on use bits [2:0]. Expander 0x24 belongs
 * to the ATU L/C banks only.
 *
 * Output register 0x02/0x03 is written as one 3-byte burst [0x02, lo, hi] using
 * the device auto-increment. Returns 0 on success, -ENODEV for an address that
 * is not a known expander, -EINVAL for invalid sequence parameters, or the
 * negative Bsp_I2c error code.
 */

#define DRV_PCA9535_ADDR_PREAMP     0x20u  /* BPF [11:8], preamp [14], atten [13], gain [5:0] */
#define DRV_PCA9535_ADDR_BAND_RELAY 0x21u  /* LPF [15:6], ATU switch/tuner_on [2:0] */
#define DRV_PCA9535_ADDR_ATU        0x24u  /* ATU L/C relays */

#define DRV_PCA9535_XFER_TIMEOUT_MS 10u

/*
 * Non-blocking pulse sequence. The owner fills addr7, mask, values, count and
 * step_ms; the runner owns phase, deadline, retry and active. The runner never
 * copies or interprets the values, so several owners can share an address as
 * long as their masks are disjoint. A failed write retries the current phase
 * without advancing, so an incomplete latching sequence is never reported as
 * applied.
 */
typedef struct {
    uint8_t         addr7;
    uint16_t        mask;
    const uint16_t *values;
    uint8_t         count;
    uint8_t         step_ms;
    uint8_t         phase;
    uint32_t        deadline;
    uint16_t        retry;
    bool            active;
} DrvPca9535Sequence;

int  Drv_Pca9535_Init(void);
int  Drv_Pca9535_WriteMasked(uint8_t addr7, uint16_t mask, uint16_t value);
int  Drv_Pca9535_Write(uint8_t addr7, uint16_t value);
int  Drv_Pca9535_ReadInputs(uint8_t addr7, uint16_t *value);
int  Drv_Pca9535_Retry(uint8_t addr7);

int  Drv_Pca9535_SequenceStart(DrvPca9535Sequence *seq);
int  Drv_Pca9535_SequenceTick(DrvPca9535Sequence *seq);
bool Drv_Pca9535_SequenceBusy(const DrvPca9535Sequence *seq);
