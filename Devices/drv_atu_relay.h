#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * ATU relay banks on the PCA9535 expanders, driven with non-blocking pulse
 * sequences so the main loop is never held.
 *
 * Ownership: the ATU switch and tuner_on live in bits [2:0] of expander 0x21;
 * the L and C banks live on expander 0x24. The LPF owns bits [15:6] of 0x21.
 * Every write goes through Devices/drv_pca9535 as a masked read-modify-write,
 * so the two owners never clobber each other and the shared output shadow stays
 * authoritative. A failed phase is retried on the next tick and is never
 * reported as latched until the whole sequence succeeds.
 */

typedef enum {
    DRV_ATU_GROUP_L = 0,  /* sw1f bank, expander 0x24 */
    DRV_ATU_GROUP_C,      /* sw20 bank, expander 0x24 */
    DRV_ATU_GROUP_SWITCH, /* ATU C pre/post switch, expander 0x21 sel 0/1 */
    DRV_ATU_GROUP_ON,     /* tuner_on, expander 0x21 sel 0/1 */
    DRV_ATU_GROUP_COUNT
} DrvAtuGroup;

/* Reset the per-group caches and the deferred request queue. The expander
 * configuration itself is owned by Drv_Pca9535_Init. */
int Drv_AtuRelay_Init(void);

/* Ask for a group to select sel (L/C: 0..63 code, switch/tuner_on: 0/1). A no-op
 * when sel already equals the cached value (no pulse, no delays). A request
 * that arrives while a sequence is running is deferred until that sequence
 * finishes; the last request for a group wins. A running pulse is never
 * aborted, because an incomplete latching sequence leaves the relay state
 * undefined. */
void Drv_AtuRelay_Request(DrvAtuGroup g, uint8_t sel);

/* True while a pulse sequence is running or a deferred request is waiting. */
bool Drv_AtuRelay_Busy(void);

/* Advance the active sequence by one phase when its dwell has elapsed. Called
 * from the app_atu tick (main loop). */
void Drv_AtuRelay_Tick(void);
