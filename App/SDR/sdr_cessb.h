#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "sdr_common.h"

/* CESSB runs at the TX modulator rate and expects the block that divides the
 * codec block by that same ratio. */
#define SDR_CESSB_RATE_HZ 12000u

/*
 * Controlled-Envelope Single-Sideband (CESSB) for the SSB transmit path.
 *
 * The IQ band is shifted to DC, scaled, delayed, magnitude-clipped, and the
 * clipping error is low-pass filtered and added back to the delayed signal
 * before shifting back.  This raises the average PEP for the same peak
 * envelope.  FIR edges and the shift follow the current TX passband.
 *
 * Only the SSB modulators feed this module; it runs at the 12 kHz modulator
 * rate inside the TX audio/ISR path.  Sdr_Cessb_Process is called from that
 * path, Sdr_Cessb_Init/SetParams/SetBand from task context.
 */

void Sdr_Cessb_Init(uint32_t low_hz, uint32_t high_hz);

/* Enable flag and level in dB (clamped to 0..6 dB).  Task context; applied at
 * the next processed block boundary. */
void Sdr_Cessb_SetParams(bool on, float level_db);

/* Recompute the FIR and band shift from the TX passband.  Task context; the
 * invalid band is ignored.  The new coefficients are applied at a later block
 * boundary. */
void Sdr_Cessb_SetBand(uint32_t low_hz, uint32_t high_hz);

/* Process one IQ block in place.  Audio/ISR context.  When disabled the block
 * is left untouched. */
void Sdr_Cessb_Process(Sdr_IQ_Data *iq, bool lower);