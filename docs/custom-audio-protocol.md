# Custom audio stream

This document describes the optional custom data stream the firmware can carry
on the telemetry UART: a host-driven stream that keeps the waterfall telemetry
and adds a host audio path in both directions, for host-side voice codecs (for
example FreeDV). It covers the wire contract, the enable sequence and the
behavior a host must implement.

The default telemetry stream is unchanged and always available; the custom
stream is opt-in per boot.

## Planes

| Plane | Link | Role |
|---|---|---|
| Control | I2C (7-bit address `0x72`) | version discovery, stream mode, audio enable |
| Data | USART2, in the host direction | telemetry and audio |

The control plane carries every command and flag; the data stream carries no
commands, acknowledgements or retries. See [host-protocol.md](host-protocol.md)
for the base I2C register map.

## Version and format discovery

The custom stream lives in the extended I2C page. Unlike the command words,
these registers are readable **before** the page is opened, so a host can
discover support first:

| Address | Size | Contents |
|---|---|---|
| `0x4008` | 4 B | layout version, 32-bit little-endian |
| `0x400C` | 4 B | audio sample rate in Hz |
| `0x4010` | 4 B | samples per audio frame |

The layout version is the single compatibility gate. It is advertised by the
firmware and only read by the host; the host never writes it. The value a host
accepts is fixed when the host and firmware are released as a pair:

- reading `0` means the extended page is absent (OEM or an older build): stay on
  the default stream and change nothing;
- reading the version the host was built for means every feature in this
  document is available;
- reading any other value means the host must not use the page.

There are no per-feature capability bits: the version number alone decides what a
host may use, so a host hardcodes the feature set of the version it was built
against, and a new feature becomes usable only with a matching host/firmware
pair.

## Enabling the custom stream

1. Read the layout version. If unsupported, stop here.
2. Open the extended page by writing the magic string (see
   [host-protocol.md](host-protocol.md)).
3. Write `SET_STREAM` (command word index 3, address `0x410C`): field `0` =
   default stream, `1` = custom stream. The firmware applies it on the main
   loop, not in the I2C interrupt.
4. Wait for the first telemetry packet in the custom framing (see below) before
   sending or accepting audio.
5. Optionally write `SET_AUDIO` (index 4, address `0x4110`): a route mask that
   selects which signals cross the UART (see below). Zero disables host audio.
6. Optionally write `SET_DEMOD_TAP` (index 5, address `0x4114`): field `0` = raw
   demodulated audio, `1` = processed audio (see below). Only meaningful for the
   `DEMOD` route.

`SET_STREAM`, `SET_AUDIO` and `SET_DEMOD_TAP` are safe to repeat. A `0xFFFFFFFF`
word is the "not sent" sentinel and is ignored.

The switch is one-way for the life of the boot: there is no command to return to
the default stream. The mode is not persisted, so after a reboot the firmware is
back on the default stream and a host must discover and switch again.

## Custom framing

The custom stream uses COBS (consistent overhead byte stuffing) with a `0x00`
frame delimiter. There is no length field: COBS delimits frames, and the host
dispatches by frame type and size. The maximum frame payload is bounded by the
layout version.

```
frame := cobs(payload) 0x00
payload := type:u8 fields...
```

A host must reject a frame whose payload size does not match its type, and
resynchronise on the next `0x00` delimiter.

## Frame types

Firmware to host:

| Type | Name | Payload | Size |
|---|---|---|---|
| `0x01` | `DEMOD` | `seq:u8` + `s16le[N]` | `1 + 2N` |
| `0x03` | `MIC` | `seq:u8` + `s16le[N]` | `1 + 2N` |
| `0x10` | `TELEM_CHUNK` | `frame_id:u8` + `off:u16le` + `data[..]` | `4 + len` |
| `0x20` | `STATUS` | reserved | — |

Host to firmware:

| Type | Name | Payload | Size |
|---|---|---|---|
| `0x02` | `PLAY` | `seq:u8` + `s16le[N]` | `1 + 2N` |
| `0x04` | `TXIN` | `seq:u8` + `s16le[N]` | `1 + 2N` |

`N` is the samples-per-frame value read from `0x4010` (64 by default).

`seq` is a free-running 8-bit counter per direction; a host may use it to detect
loss but must tolerate gaps and wrap.

## Telemetry chunking

The telemetry packet (the same 552 B `telemetry_flow_t` the default stream
sends, with its own `magic` and trailing `crc32`) is split into equal
`TELEM_CHUNK` frames:

- `frame_id` increments once per telemetry packet;
- `off` is the byte offset of `data` inside the packet;
- the host reassembles by `frame_id` and `off` and validates the packet's own
  `magic` and `crc32`.

A lost chunk invalidates only that packet; the host drops it and waits for the
next `frame_id`. Telemetry stays at its usual rate.

## Audio streams

Audio is mono `int16`, little-endian, at the sample rate from `0x400C` (24 kHz by
default), in frames of `N` samples. Host audio is selected by a route mask, one
bit per signal, in `SET_AUDIO`:

| Bit | Route | Direction | Signal |
|---|---|---|---|
| `0` | `DEMOD` | firmware to host | demodulated receive audio |
| `1` | `PLAY` | host to firmware | decoded receive audio to the speaker |
| `2` | `MIC` | firmware to host | microphone audio |
| `3` | `TXIN` | host to firmware | transmit modulator input |

The radio mode decides where an enabled route applies, so the firmware
re-routes the active pair on every radio-mode change (PTT), including a PTT from
an external microphone. The host follows the frame types it receives and needs
no per-PTT command.

Common masks:

| Mask | Name | Effect |
|---|---|---|
| `0x0` | off | no host audio |
| `0x9` | stream | `DEMOD` out, `TXIN` in; the host is the audio endpoint (for example an FT8 or voice codec running on the host) |
| `0xF` | insert | `DEMOD`+`PLAY` on receive, `MIC`+`TXIN` on transmit; the radio speaker and microphone stay in the loop |
| `0x6` | voice rec | `MIC` out, `PLAY` in |

Any subset is accepted. A disabled route is neither produced nor accepted; its
frames are dropped.

- `DEMOD` (firmware to host): tapped after demodulation and channel filtering, at
  one of two points selected by `SET_DEMOD_TAP`:
  - `0` (raw, default): before the voice-oriented audio blocks, so the host gets
    the raw demodulated signal. The firmware normalizes its level against the
    band-noise estimate, so the stream keeps headroom for strong signals without
    losing weak ones; the host still does any final scaling for its codec.
  - `1` (processed): after the voice-oriented audio blocks (equalizer, notch,
    noise reduction, AGC), for recording the received audio. The firmware applies
    the same noise-based normalization only while the AGC is off; with the AGC on
    the audio is already level-controlled and is sent unscaled.

  Squelch, the host `PLAY` substitution and the DAC volume are never part of
  either tap.
- `PLAY` (host to firmware): played on the speaker/headphones in place of the
  local receive audio, including the voice-recording monitor.
- `MIC` (firmware to host): the microphone audio shaped by the microphone
  equalizer but before the transmit preamp and compressor, so a host that loops
  it back through the transmit chain does not clip; produced whenever the
  microphone is the active capture source.
- `TXIN` (host to firmware): fed to the modulator in place of the microphone, in
  any transmit mode that carries modulator audio.

The host is responsible for any rate conversion; the firmware only matches its
internal audio rate. Audio frames carry no checksum and are never retransmitted;
the host detects loss from `seq` gaps. A dropped frame or a short read cannot be
recovered by the host, so the firmware only logs it as a warning (rate-limited)
rather than reporting it on the wire.

## Host bring-up sequence

```
read 0x4008 (layout version)
if unsupported: stay on the default stream
write 0x4000 (extended-page magic)
write 0x410C (SET_STREAM = custom)
switch the UART decoder to COBS
wait for one fully reassembled telemetry packet (valid magic + crc32)
write 0x4110 (SET_AUDIO = route mask)
write 0x4114 (SET_DEMOD_TAP = raw or processed)   # optional
handle the enabled routes; enable only the signals the host uses
```

Packet loss while the framing changes is expected: trailing default-framed
bytes are not valid COBS frames and are discarded until the first custom
telemetry packet reassembles.

## Host behavior

- Do not send or accept audio until one byte-exact telemetry packet has been
  reassembled in the custom framing.
- Follow the route mask: consume the enabled firmware-to-host types and supply
  the enabled host-to-firmware ones. The firmware switches the active route with
  the radio mode, so a route stays enabled across receive and transmit.
- Do not send a host-to-firmware frame for a route that is not enabled; the
  firmware drops it.
- Tolerate gaps and `seq` wrap in both audio directions; never request a
  retransmit.
- On timeout with no custom telemetry, fall back to the default stream and treat
  the firmware as unswitched. Because there is no positive acknowledgement,
  re-check the link by reading back the extended-page layout version, and after
  any firmware reboot repeat the enable sequence.
- While the custom stream is active, do not run a second consumer of the same
  UART: the default-framed telemetry and the custom stream are mutually
  exclusive.

## Bandwidth

For guidance only; the link is full-duplex and the exact budget depends on the
link rate and the frame sizes above.

| Direction | Load |
|---|---|
| firmware to host | audio (`DEMOD` or `MIC`) + chunked telemetry |
| host to firmware | audio (`PLAY` or `TXIN`) |

Both directions carry one audio stream in each mode, so the two directions are
loaded at the same time; the audio rate and frame size dominate the load, and
the chunked telemetry bounds the blocking of an audio frame.
