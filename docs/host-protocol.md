# Host protocol

The base board is an I2C slave to the radio's host application (the GUI). This
document describes the wire protocol, the register map, and how to add a new
control.

## Transport

The host link is I2C3, 7-bit address `0x72`. A transaction starts with the
register address, then the payload:

| Direction | Frame |
|---|---|
| write | `[0x72+W][reg 2 B big-endian][data]` |
| read | `[0x72+W][reg 2 B big-endian][Sr][0x72+R][data]` |

The register address is two bytes, big-endian. The payload is a raw
little-endian memory image: multi-byte fields are stored low byte first. A write
longer than one word auto-increments `reg`, so a whole block can be sent in one
transaction.

The write and read hooks run in the I2C interrupt, so they only copy bytes and
latch flags. Blocking work (saving calibration, power-off, entering the
bootloader) is deferred to the main loop through the scheduler.

The I2C link carries only control. The telemetry and the optional host audio
stream travel on a separate USART2 data link; see
[custom-audio-protocol.md](custom-audio-protocol.md).

## Base register map

### Read

| Range | Size | Contents |
|---|---|---|
| `0x0000..0x0080` | 129 B | identity strings (see below) |
| `0x0100..0x02FA` | 507 B | calibration block |
| `0x2000` | 1 B | ready flag, reads `1` |
| other | 1 B | one zero byte |

The identity block (`0x0000..0x0080`) holds zero-terminated strings, each up to
32 bytes: hardware version at `+0x01`, FPGA version at `+0x21`, firmware version
at `+0x41`, firmware date at `+0x61`.

### Write

| Range | Contents |
|---|---|
| `0x0000..0x00D7` | command block, one 32-bit word per command at `index*4` |
| `0xF000..0xF1FA` | calibration block, wraps modulo its size |
| `0xFFFE` | host command, 16-bit code (see below) |

Address `0x0000` is direction-dependent: a write is the command block, a read is
the identity block. The meaning of each command word is defined by the handlers
and index enum at the top of `App/app_hostlink.c`.

### Equalizer command words

The host GUI sends the three five-band equalizers in fixed base-block words:

| Index | Address | Profile |
|---|---|---|
| 35 | `0x008C` | receive audio |
| 36 | `0x0090` | WFM audio |
| 37 | `0x0094` | microphone (transmit) |

Each word packs one signed gain field per band plus an enable bit:

| Bits | Field |
|---|---|
| `0..4` | band 1 gain |
| `5..9` | band 2 gain |
| `10..14` | band 3 gain |
| `15..19` | band 4 gain |
| `20..24` | band 5 gain |
| `25` | enable |
| `26..31` | reserved |

A gain field is a 5-bit two's complement value in whole dB: bit 4 is the sign,
not an offset. The band centres and Q are fixed in firmware; the host only
supplies the gains. An all-ones word (`0xFFFFFFFF`) is the never-written
sentinel of the command block, so it disables that profile instead of being
decoded as enabled with a negative gain.

### CW keyer command word

Index 33 (`0x0084`) carries the CW keyer settings:

| Bits | Field |
|---|---|
| `0..7` | key speed in WPM (clamped to 5..50) |
| `8..9` | key mode: 0 = straight, 1 = dual-paddle left (tip = dit), 2 = dual-paddle right (tip = dah) |
| `10..11` | paddle mode: 0 = iambic A, 1 = iambic B, 2 = ultimatic |
| `12..22` | sidetone tone in Hz |
| `23..28` | sidetone volume (0 = silent, 30 = 0 dB, 1 dB per step) |
| `29` | training mode |

With both paddles squeezed, iambic A/B alternate the dit/dah sequence, while
ultimatic repeats the last-pressed paddle without alternation. Index 34
(`0x0088`) carries the QSK hold-off and the dah/dot duration ratio.

### Host commands (`0xFFFE`)

| Code | Action |
|---|---|
| `0x8002` | reset AGC statistics |
| `0x8003` | dump calibration summary to the log |
| `0x8004` | start an ATU tune |
| `0x8005` | save the calibration block |
| `0x8009` | power off |
| `0x800A` | enter the bootloader (IAP) |

## Extended page

The base map has no spare room for new controls, so the firmware adds a separate
page for commands the base protocol does not carry. The command area is
**write-only**; a small read-only info block sits at the front of the page.
It lives outside the base ranges so the two never collide.

| Range | Contents |
|---|---|
| `0x4000..0x4007` | magic string `R2RFE_FW`, opens the page |
| `0x4008..0x4013` | read-only info block, readable with the page closed |
| `0x4100..0x41FF` | command block, one 32-bit word per command at `index*4` |

The info block is three 32-bit words, always readable and not gated by the
magic:

| Address | Contents |
|---|---|
| `0x4008` | layout version |
| `0x400C` | host audio sample rate (Hz) |
| `0x4010` | host audio samples per frame |

The layout version is the single compatibility gate: it is advertised by the
firmware and read by the host, never written. An unmapped address (the base map
answers a zero byte) reads as `0`, which a host reads as "no extended page".
See [custom-audio-protocol.md](custom-audio-protocol.md) for how a host uses it.

Current extended-page commands:

| Address | Contents |
|---|---|
| `0x4100` | TX filter: bits 31..16 = HPF edge (Hz), bits 15..0 = LPF edge (Hz), same packing as the base-block RX filter |
| `0x4104` | CESSB: bit 0 = enable, bits 8..15 = level in 0.1 dB (0..60, clamped) |
| `0x4108` | CW peak: bit 0 = enable, bits 8..15 = Q in 0.1 (10..100, clamped). Default: enabled, Q = 2 |
| `0x410C` | stream framing: 0 = default, 1 = custom (host audio stream) |
| `0x4110` | host audio routes: bit mask of `DEMOD`/`PLAY`/`MIC`/`TXIN` |
| `0x4114` | demod stream tap: 0 = raw demodulated audio (before the voice blocks), 1 = processed audio (after the voice blocks) |
| `0x4118` | telemetry profile: 0 = OEM packet (default), 1 = new packet; the new packet also selects the custom stream framing |
| `0x411C` | AGC: bits 0..7 = noise threshold delta in dB (0..50, clamped); the remaining bits are reserved for future AGC settings |

The TX filter is valid for `50..5900 Hz` edges with at least `50 Hz` between them.
An invalid word, and the `0xFFFFFFFF` "not sent" sentinel, is ignored and the
previous setting stays. The CW peak Q is clamped to its valid range. These
values are not persisted: the host sends them again after each boot.

The page is closed until the magic string is written: until the eight bytes of
`0x4000..0x4007` match, every command word is ignored.

The magic is compared byte by byte, so it is independent of the payload's
endianness. The layout version word records the page revision; increment it on a
release of a host/firmware pair, so a host can tell the layouts apart.

## Adding a control

A control is one 32-bit word in the extended command block. The base command
block in `App/app_hostlink.c` implements the same pattern (a word-index enum, a
handler table, and a shadow diff in the main-loop task) and is a good reference.

1. **Reserve a word.** Pick the next free index in the extended command block and
   fix its address at `0x4100 + index*4`. The block holds
   `HOSTLINK_EXT_CMD_WORDS` words.
2. **Write a handler.** Add a `static void cmd_xxx(uint32_t value)` in
   `App/app_hostlink_ext.c` and unpack the word into fields with explicit masks
   and shifts, in the same style as the existing handlers.
3. **Register it.** Put the handler in the matching slot of the handler table
   `s_knob_handlers` at that index. Unused slots stay `0` and are skipped.
4. **Apply the setting.** Call the subsystem that owns the value. For a radio
   setting, write through the `App_RadioState_*` setters; for a value that must
   survive a power cycle, route it through the matching `App_Nvram_*` call. A
   control with its own main-loop state (for example the TX filter and CESSB)
   may call the owning subsystem directly when the staged
   `App_RadioState_Begin/Apply` transaction cannot safely be used from a second
   task. The transport layer is not touched.
5. **Drive it from the host.** Send the magic once, then write the word — either
   on its own by addressing it, or together with the rest of the block from
   `0x4100`.
6. **Build.**

The command block is dispatched from the main loop, not the interrupt: the write
hook only records the changed word.

## Conventions

- One 32-bit word per control. Pack fields low-to-high: the lowest bit field
  occupies the lowest bits. Document the masks next to the handler.
- Keep the extended page additive. The layout version is bumped only when a
  host/firmware pair is released, not on every change.
- A control added to the extended page never affects the base host GUI: without
  the magic the page stays closed, and until then the base protocol behaves
  exactly as before.
