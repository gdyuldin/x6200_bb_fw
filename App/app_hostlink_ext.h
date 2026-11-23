#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Extended host-protocol page on top of the I2C3 slave transport, carrying the
 * command set the stock firmware does not support. Write-only: nothing is read
 * back from this page. Lives outside the OEM register map so the two do not
 * collide.
 *
 * Register map (write only):
 *   0x4000..0x4007  magic "R2RFE_FW", opens the page
 *   0x4008          layout version (32-bit)
 *   0x4100..0x41FF  command block, auto-increment, word at idx*4
 *
 * Command block words:
 *   idx 0, 0x4100  TX filter: bits 31..16 = HPF edge, bits 15..0 = LPF edge
 *                  (same packing as the base-block RX filter)
 *   idx 1, 0x4104  CESSB: bit0 = enable, bits 8..15 = level in 0.1 dB
 *                  (0..60, clamped)
 *   idx 2, 0x4108  CW peak: bit0 = enable, bits 8..15 = Q in 0.1
 *                  (10..100, clamped).  Default: enabled, Q = 4.
 *
 * The command block is ignored until the magic matches; the magic write must
 * come first. The page is write-only, so the transport read path is untouched.
 * A 0xFFFFFFFF word is the host's "not sent" sentinel and is ignored.
 */

int App_HostLinkExt_Init(void);

/*
 * Called from the I2C3 ISR write hook. Returns true when reg belongs to the
 * extended page and was captured; false leaves the address to the OEM map.
 */
bool App_HostLinkExt_Write(uint16_t reg, const uint8_t *data, size_t len);
