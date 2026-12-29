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
 * The IQ band is shifted to DC and driven by the level setting into a two-stage
 * controlled-envelope processor.  Stage 1 magnitude-clips at 0 dBFS and adds
 * the filtered clipping error back to the delayed signal through the first
 * filter row.  Stage 2 runs a three-sample peak stretcher and overshoot
 * controller on the stage-1 output, adds its filtered correction through the
 * next filter row, and the result is shifted back.
 *
 * A sustained-peak limiter in front of stage 1 takes the drive below the level
 * setting, and below unity if needed, while a signal stays loud (continuous
 * noise, a steady tone).  Speech peaks pass at the full setting.
 *
 * The correction filter rows come from a generated table indexed by passband
 * width; the shift follows the passband center.  A width below the table range
 * disables the correction, a width above it uses the narrowest row, and the
 * filter, delay and oscillator state is reset when the TX mode or the passband
 * changes, when enabled after being disabled, and at the end of transmission.
 * The total processing delay is 129 samples and is not compensated.
 *
 * Only the SSB modulators feed this module; it runs at the 12 kHz modulator
 * rate inside the TX audio/ISR path.  Sdr_Cessb_Process is called from that
 * path, Sdr_Cessb_Init/SetParams/SetBand from task context.
 */

void Sdr_Cessb_Init(uint32_t low_hz, uint32_t high_hz);

/* Enable flag and level in dB (clamped to 0..6 dB).  The level is the highest
 * drive; the sustained-peak limiter can use less.  Task context; applied at the
 * next processed block boundary. */
void Sdr_Cessb_SetParams(bool on, float level_db);

/* Select the FIR row and band shift for the TX passband.  Task context; the
 * invalid band is ignored.  The new coefficients and shift are applied at a
 * later block boundary, which also resets the filter and delay state. */
void Sdr_Cessb_SetBand(uint32_t low_hz, uint32_t high_hz);

/* Process one IQ block in place.  Audio/ISR context.  When disabled the block
 * is left untouched. */
void Sdr_Cessb_Process(Sdr_IQ_Data *iq, bool lower);