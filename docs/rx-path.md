# Receive path

This document describes how a received signal travels from the antenna to the
speaker, which demodulations are supported, and what signal-processing
enhancements run on the way.

## Signal flow

```mermaid
flowchart LR
    ANT["Antenna"] --> FPGA["FPGA<br/>down-convert + decimate"]
    FPGA --> RING["Raw I/Q ring<br/>complex, Q1.31"]
    RING --> NB["Noise blanker"]
    NB --> DEC["Channel decimation<br/>and resampling"]
    DEC --> DEMOD["Demodulator<br/>per selected mode"]
    DEMOD --> CHAIN["Common audio chain<br/>24 kHz"]
    CHAIN --> EQ["Five-band equalizer<br/>24 kHz"]
    EQ --> EXTRA["Notch / noise reduction / AGC"]
    EXTRA --> SQ["Squelch"]
    SQ --> DAC["Audio codec<br/>speaker / headphones"]
    DEMOD --> WFMAF["WFM: de-emphasis and DC filter<br/>+ five-band equalizer, 48 kHz"]
    WFMAF --> SQ
    DEMOD --> SM["Signal strength<br/>(S-meter)"]
    RING --> SPEC["Spectrum FFT<br/>512 / 1024 bins"]
    SPEC --> TEL["Host telemetry<br/>waterfall"]
```

The FPGA streams complex I/Q samples to the firmware, one set per 48 kHz audio
tick. The number of samples per tick is selected by a decimation setting
(`fftdec` 0..3), giving a baseband rate of 384, 192, 96 or 48 kHz. The firmware
reads the samples from a ring buffer, decimates and resamples them to the rate
the selected mode needs, demodulates, and finally produces a 48 kHz audio block
for the codec.

## Supported demodulations

| Mode | Description |
|---|---|
| LSB, LSB-D | Lower sideband. The `-D` (digital) variant is used for data and host-audio applications |
| USB, USB-D | Upper sideband. Same `-D` variant as above |
| CW, CWR | Morse reception; CWR is the reverse-sideband variant |
| AM, SAM | Amplitude modulation, and synchronous AM |
| NFM | Narrowband FM (voice); the host RX window width selects one of three bandwidth/deviation profiles: 15 / 10 / 7 kHz → 5 / 2.5 / 1 kHz |
| WFM | Wideband FM (broadcast), receive only |

All sideband modes (`LSB`/`USB`, including the `-D` variants) share the same
demodulator and channel filtering. The `-D` suffix matters mainly on transmit,
where it selects the USB line-in for data modes, or the host line-in when keyed by
the host.

NFM keeps three channel-filter profiles; the host's RX window width selects the
profile (15 / 10 / 7 kHz, i.e. 5 / 2.5 / 1 kHz deviation). The selected profile
also sets the transmit deviation, so there is no separate TX bandwidth setting.
The 7 kHz profile is flat in both directions (pre- and de-emphasis disabled).
Its S-meter and noise estimate use the selected band, while the squelch uses a
dedicated out-of-band noise metric from the discriminator.

WFM uses a higher baseband rate and imposes a constraint on the decimation
setting; the firmware refuses a mode/rate combination that the FPGA source rate
cannot feed, and in normal operation the host supplies a valid pair.

## Audio processing chain

After demodulation, the audio passes through a set of shared blocks. FM modes
bypass the AGC and the spectral enhancement blocks, which are intended for
voice/CW signals:

- **Noise blanker** — suppresses impulse noise (for example ignition or
  switching noise) on the raw I/Q before channel decimation. Off by default;
  width and threshold follow the host settings.
- **Notch filter** — removes a narrow interfering tone; can be set manually or
  track automatically.
- **Equalizer** — five-band peaking tone control. The receive profile runs on
  the common 24 kHz chain for every non-WFM mode, including NFM. WFM has its own
  profile, applied at 48 kHz after the demodulator's de-emphasis and DC filter.
  Off or flat by default; the host sends the per-band gains and the enable flag.
- **CW peak** — a narrow resonator on the demodulated CW audio, centred on the
  key tone. It is enabled by default and controlled from the extended host page.
  The S-meter tap stays before this filter, so its gain does not change the
  reported signal strength.
- **Spectral noise reduction** — reduces steady background noise on the audio.
  Off by default; the threshold comes from the host.
- **AGC** — automatic gain control that holds the audio level steady for the
  voice and CW modes.
- **Squelch** — mutes the audio when no signal is present, with hysteresis and a
  smooth gain ramp so mute/unmute does not click.

When the optional host audio stream is enabled (see
[custom-audio-protocol.md](custom-audio-protocol.md)), the demodulated 24 kHz
audio is carried to the host as a `DEMOD` frame, and a host `PLAY` frame can
drive the speaker in place of the local audio. The `DEMOD` tap point is
selectable: raw, before these voice-oriented blocks, or processed, after them
(for recording the received audio). WFM, which runs at 48 kHz outside the common
chain, is not tapped.

## Signal strength

The signal-strength value reported to the host depends on the mode group:
sideband and CW modes read the in-band power from their demodulator, while
AM/SAM and FM modes use the in-band power from the spectrum. In CW the power is
measured before the CW peak filter, so the peaking gain does not affect the
reported value. The value is held while transmitting.

## Spectrum and waterfall

A separate spectrum path runs continuously alongside the audio chain: the
firmware computes an FFT of the received I/Q and streams it to the host as part
of the telemetry packet, producing the waterfall display. The FFT size is chosen
by the telemetry packet format. For CW reception the spectrum can be zoomed
(decimated) so a narrow span is shown in more detail.

The frame is recomputed once per telemetry period from the newest window of
samples, so the packet cadence stays constant regardless of the selected span.
When the selected span is narrow enough that fewer than one window of new samples
arrives per period, consecutive frames overlap; until the stream has filled a
full window the leading part of the frame is zeroed. The S-meter and the noise
estimate are updated only on full windows, so warm-up frames do not bias the AGC
or the squelch. Any change of rate, zoom or mode starts a fresh window.
