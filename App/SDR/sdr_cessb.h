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
 * envelope.  Two such passes run in series: the second clips the overshoot
 * the first one leaves, so that the output peak stays under the ALC
 * feed-forward ceiling and the ALC does not have to limit it again.  Each
 * pass delays the signal by 64 samples (5.3 ms).
 *
 * The correction filter comes from a generated table indexed by passband
 * width; the shift follows the passband center.  A width below the table
 * range disables the correction, a width above it uses the narrowest row, and
 * the filter/shift state is reset when the TX mode or the passband changes
 * and when a transmission ends.
 *
 * Only the SSB modulators feed this module; it runs at the 12 kHz modulator
 * rate inside the TX audio/ISR path.  Sdr_Cessb_Process is called from that
 * path, Sdr_Cessb_Init/SetParams/SetBand from task context.
 */

void Sdr_Cessb_Init(uint32_t low_hz, uint32_t high_hz);

/* Enable flag and level in dB (clamped to 0..6 dB).  Task context; applied at
 * the next processed block boundary. */
void Sdr_Cessb_SetParams(bool on, float level_db);

/* Select the FIR row and band shift for the TX passband.  Task context; the
 * invalid band is ignored.  The new coefficients and shift are applied at a
 * later block boundary, which also resets the filter and delay state. */
void Sdr_Cessb_SetBand(uint32_t low_hz, uint32_t high_hz);

/* Process one IQ block in place.  Audio/ISR context.  When disabled the block
 * is left untouched. */
void Sdr_Cessb_Process(Sdr_IQ_Data *iq, bool lower);