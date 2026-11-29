#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Extended host-protocol page on top of the I2C3 slave transport, carrying the
 * command set the base register map does not support. It sits outside the base
 * ranges so the two do not collide.
 *
 * Register map:
 *   write 0x4000..0x4007  magic "R2RFE_FW", opens the page
 *   write 0x4100..0x41FF  command block, auto-increment, word at idx*4
 *   read  0x4008..0x4013  info block: 3 x 32-bit little-endian
 *
 * The command block is ignored until the magic matches; the magic write must
 * come first. The info block is readable without the magic, so a host can
 * discover support before opening the page. A 0xFFFFFFFF word is the "not sent"
 * sentinel and is ignored.
 *
 * Info block words:
 *   idx 0, 0x4008  layout version, read-only
 *   idx 1, 0x400C  host audio sample rate in Hz
 *   idx 2, 0x4010  host audio samples per frame
 *
 * Command block words:
 *   idx 0, 0x4100  TX filter: bits 31..16 = HPF edge, bits 15..0 = LPF edge
 *                  (same packing as the base-block RX filter)
 *   idx 1, 0x4104  CESSB: bit0 = enable, bits 8..15 = level in 0.1 dB
 *                  (0..60, clamped)
 *   idx 2, 0x4108  CW peak: bit0 = enable, bits 8..15 = Q in 0.1
 *                  (10..100, clamped).  Default: enabled, Q = 4.
 *   idx 3, 0x410C  stream mode: bits 0..7, 0 = default framing, 1 = custom
 *   idx 4, 0x4110  stream audio routes: bit0 DEMOD, bit1 PLAY, bit2 MIC,
 *                  bit3 TXIN (0 = off)
 *   idx 5, 0x4114  demod stream tap: bits 0..7, 0 = raw demodulated,
 *                  1 = processed audio
 *   idx 6, 0x4118  telemetry profile: bits 0..7, 0 = OEM (default),
 *                  1 = new format. Profile 1 also switches the stream to the
 *                  custom framing the new packet needs.
 *   idx 7, 0x411C  AGC: bits 0..7 = noise threshold delta in dB (0..50,
 *                  clamped); other bits reserved for future AGC settings
 */

int App_HostLinkExt_Init(void);

/*
 * Called from the I2C3 ISR write hook. Returns true when reg belongs to the
 * extended page and was captured; false leaves the address to the base map.
 */
bool App_HostLinkExt_Write(uint16_t reg, const uint8_t *data, size_t len);

/*
 * Called from the I2C3 ISR read hook. Fills dst with the info block bytes for
 * reg and returns the count, or returns 0 when reg is outside the block so the
 * base map can answer. Available with the page closed.
 */
size_t App_HostLinkExt_Read(uint16_t reg, uint8_t *dst, size_t cap);
