# Transmit path

This document describes how microphone, host or USB audio becomes a
radio-frequency signal: the supported transmit modes, the automatic level
control, the PA chain and the special tune carriers used for tuning and SWR
scanning.

## Signal flow

```mermaid
flowchart LR
    MIC["Microphone<br/>audio codec"] --> MICAF["Mic conditioning<br/>+ five-band equalizer"]
    MICAF --> SELECT["TX audio input select"]
    USB["USB line-in<br/>audio codec"] --> SELECT
    HOST["Host line-in<br/>audio codec"] --> SELECT
    SELECT --> VOICE{"Microphone input?"}
    VOICE -->|yes| COMP["Compressor + voice clipper"]
    VOICE -->|no| AF["TX audio filter<br/>+ resampling"]
    COMP --> AF
    AF --> MOD["Modulator<br/>per mode"]
    MOD --> CESSB["CESSB<br/>SSB only, 12 kHz"]
    CESSB --> IQ["Baseband I/Q<br/>48 kHz"]
    IQ --> ALC["ALC scaling<br/>level + gain limits"]
    ALC --> STAGE["TX staging ring<br/>Q1.31"]
    STAGE --> FPGA["FPGA<br/>up-convert + DAC"]
    FPGA --> PA["PA<br/>+ temperature-compensated bias"]
    PA --> FLT["Band filters"]
    FLT --> ANT["Antenna / ATU"]
    PA --> DET["Forward / reflected<br/>power detectors"]
    DET --> ALC
```

The modulator produces complex baseband I/Q at 48 kHz. The automatic level
control scales it, the result is queued in the FPGA's transmit staging ring, and
the FPGA up-converts and drives the DAC. Forward and reflected power are
measured after the PA and fed back into the level control and the protections.

## Supported transmit modes

| Mode | Description |
|---|---|
| LSB, USB | Lower/upper sideband voice |
| LSB-D, USB-D | Sideband data modes; take the USB line-in, or the host line-in when keyed by the host |
| CW, CWR | Morse transmission from the internal keyer |
| AM, SAM | Amplitude modulation |
| NFM | Narrowband FM voice. Deviation follows the selected RX bandwidth profile (15 / 10 / 7 kHz → 5 / 2.5 / 1 kHz); the 7 kHz profile is flat, without pre-emphasis |

WFM is receive-only. A transmit request for a mode without a modulator is
refused. NFM has no separate transmit bandwidth setting: its deviation follows
the bandwidth profile selected for receive.

## Audio input routing

The transmit audio source depends on the active mode and the PTT source. Exactly
one input is used; the inputs are not mixed.

- Host-keyed transmissions (`MTX`) use the host line-in for voice and digital
  modes. CW ignores the host key flag.
- `CIVPTT` from the external computer over USB uses the USB line-in for voice and
  digital modes. CW/CWR use no audio input.
- Digital (`-D`) sideband modes use the USB line-in for all keying sources except
  the host; tune and scan carriers use no audio.
- Voice and FM modes use the microphone when keyed by the microphone PTT, hand
  PTT, CW key or a calibration request.
- CW and CWR use no audio input; the internal keyer generates the signal.
- ATU tune and SWR scan use no audio input; they generate an unmodulated carrier.

The routing is fixed when the transmission starts and is not re-arranged while
transmitting. The microphone pre-conditioning and equalizer apply only to the
microphone input; the host and USB line-ins bypass them.

When the optional host audio stream is enabled (see
[custom-audio-protocol.md](custom-audio-protocol.md)), a host `TXIN` frame
replaces the modulator audio for any source that carries it, and the microphone
is carried to the host as a `MIC` frame after its equalizer but before the
transmit preamp and compressor.

## Microphone equalizer

The microphone path has a five-band peaking equalizer. It runs after the fixed
microphone conditioning and applies only when the microphone is the selected
input. Host line-in, USB line-in, digital modes and CW/CWR are left untouched.
The profile is off or flat by default; the host supplies the per-band gains and
the enable flag.

## Microphone audio compression

The microphone input passes through a voice compressor and a voice soft clipper
before modulation. The compressor raises the average loudness of voice for a
given peak level. Its threshold can be adjusted, and it can be enabled or
disabled, from the calibration console (see [calibration.md](calibration.md)).
Host and USB line-in audio bypass the compressor and the voice clipper. The
AM/SAM path still applies its own asymmetric modulator clipper.

## Controlled-envelope SSB (CESSB)

The LSB/USB modulators feed a controlled-envelope stage before the IQ is
interpolated to 48 kHz. It shifts the sideband to zero, magnitude-clips it, and
adds a low-pass-filtered clipping correction to the delayed signal, which raises
the average envelope for the same peak. The stage is enabled by default at
+2 dB; the correction filter edges and the band shift follow the current TX
passband and are recomputed when the host changes it. AM, NFM, CW and the tune
and calibration carriers bypass it.

The ALC remains downstream of CESSB and works on the envelope-linear IQ, so the
resulting PEP gain for a given level is confirmed on hardware.

## Automatic level control (ALC)

The ALC keeps the transmit power at the operator's setpoint and protects the PA.
It works in a normalized domain and applies its result at the boundary to the
FPGA as a gain factor. Its layers are all *absolute limits* — they only ever
attenuate, never boost, and they never stack on top of each other:

- **Per-band level** — a calibrated offset per frequency band makes the
  input-to-output transfer the same on every band, so the learned correction
  does not have to change when the operator changes band.
- **Slow trim** — corrects the residual transfer error toward the measured
  average output. It is independent of the setpoint and the input level.
- **Fast peak limiter** — limits a single block whose peak exceeds the setpoint
  by a fixed margin.
- **Fast clamp** — an absolute ceiling on the applied gain, as a hard protection.
- **SWR clamp** — winds the gain down when the reflected power is high (a
  mismatched antenna).
- **External ALC back-off** — a command from an external amplifier over the
  EXT ALC line that can only reduce power. It is tracked even outside transmit.

The learned transfer and the gain state are kept across key-down and across a
band change, so a transmission starts at the configured level instead of
open-loop.

## PA bias and temperature compensation

The PA has two bias channels (a drive stage and a final stage), set from
calibration. On top of that, an open-loop temperature compensation lowers the
bias as the PA heats up, on both channels. This is a thermal correction, not part
of the ALC, and it never raises the bias above the calibrated value.

## Tune carriers

For the automatic antenna tuner and for SWR scanning, the transmit branch can
generate a steady, unmodulated carrier with a smooth ramp instead of the
modulator:

- **ATU tune** — the tuner keys the carrier for each measurement and blanks it
  while its relays switch, so the antenna network is never switched under RF.
- **SWR scan** — the host sweeps the frequency while the firmware holds a low
  unmodulated carrier, letting the host GUI read the SWR across the band.

During tuning, the SWR trip and the SWR gain clamp are disabled so they do not
fight the tuner, while the temperature and PA protections remain active.

## Frequency limits and band filters

Transmission is refused above the maximum transmit frequency (54 MHz). Below it,
the firmware switches the appropriate band filters and applies the band-specific
level offset. The receive and transmit signal paths use different FPGA tuning
branches, and the firmware folds in any split, RIT or XIT offset before setting
the transmit frequency.

## PTT sources

Several independent sources can request transmission: the microphone PTT, a
foot or hand switch, a CAT command from the host, the CW key, a calibration
request, and the tuner/scan carriers. An arbiter combines them on a
"first source wins" basis and holds the transmission until every source is
released. After a protection forces the radio back to receive, a still-held
source cannot immediately re-enter transmit until it is released.
