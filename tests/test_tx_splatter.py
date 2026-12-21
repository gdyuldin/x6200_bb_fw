#!/usr/bin/env python3
"""Out-of-band energy of the SSB transmit chain, stage by stage.

Drives tx_chain_harness (the real TX DSP and ALC sources built for the host)
with a speech-like signal and two two-tone signals, and measures after each
stage:

  - the power in the opposite sideband (-3..0 kHz) and above the channel
    (3..6 kHz), in dB relative to the power in the channel (0..3 kHz, USB);
  - the envelope peak and average, in dB relative to the modulator unity
    amplitude, and their ratio (PAPR);
  - how much of the time the ALC was limiting, and how deep.

Levels are the peak of the modulator audio in dBFS, 0 dBFS = unity.  CESSB
adds its level setting (2 dB by default) on top.

What the checks protect: with CESSB on, its output peak must stay under the
ALC feed-forward ceiling (120 % of the setpoint power, +0.79 dB), so that the
ALC does not limit it a second time.  The ALC limiter works at 48 kHz behind
the last TX filter, so whatever it does to a speech envelope lands in the
adjacent channels (the "CESSB off" rows above 0 dBFS show it).

Section 3 repeats the level sweep measured on the bench.  Its v1.2.4 lines
are what this harness gave for the unchanged v1.2.4 sources.

Software plane only.  The PA model is linear and the detector is ideal apart
from its delay and floor: the figures say what the firmware does to the I/Q
it sends to the FPGA, not what the PA adds.

    make -C tests run-tx          (needs python3 with numpy; see the Makefile)
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

FS_IN = 24000          # stimulus rate, as the host sends it
FS = 48000             # modulator input and output rate
N_IN = 48000           # one stimulus period: 2 s
PERIODS = 3            # periods sent; the last one is analysed
CHANNEL_HZ = 3000.0
ALC_CEILING_DB = 10 * np.log10(1.2)   # APP_ALC_FAST_LIMIT_PERCENT = 120

# v1.2.4 (commit 1692308) through this harness, CESSB on, level 2 dB, after
# the ALC: average power in dB re unity at 0 / +2 / +4 dBFS, and the adjacent
# power it had there (opposite sideband / above the channel, dBc).
V124_SPEECH_AVG_DB = {0: -10.18, 2: -8.60, 4: -7.20}
V124_SPEECH_ADJ_DBC = {0: (-53.1, -53.6), 2: (-40.0, -41.7), 4: (-37.0, -39.2)}

# Bench model (X6200, 2026-12-20, TCI audio through the host line-in).  The
# level sweep measured at RF is matched when host 0 dBFS arrives 3.5 dB above
# the full scale of the ADC, which then limits the audio: PAPR and average
# power steps of all five rows within 0.4 dB, adjacent power within 2 dB once
# the bench floor (-45 / -47 dBc) is added.  Rows: (CESSB, host peak dBFS).
BENCH_GAIN_DB = 3.5
BENCH_ROWS = ((1, -6), (1, -2), (1, 0), (0, 0), (0, -2))
# v1.2.4 through this harness: opposite / upper dBc, PAPR, average dB.
V124_BENCH = {(1, -6): (-84.4, -66.2, 11.80, -12.64),
              (1, -2): (-43.0, -44.3, 9.74, -8.95),
              (1, 0): (-40.4, -42.0, 8.28, -7.48),
              (0, 0): (-53.3, -53.5, 9.76, -8.97),
              (0, -2): (-84.4, -65.0, 11.34, -10.69)}


def speech_like(fs, n, low, high):
    """Deterministic speech-like real signal with unit peak, exactly n-periodic.

    Three gated syllables with different formant sets, a phase-coherent glottal
    harmonic series (high crest factor) and an f0 glide 80..160 Hz, band-limited
    to [low, high] Hz.  Same construction as speech_like() in the tests of
    Guru-RF/X6200-Baseband (GPL-3.0-or-later), which generated the bench
    stimulus; the real part is taken here.
    """
    t = np.arange(n) / fs
    duration = n / fs
    f0 = 120.0 + 40.0 * np.sin(2 * np.pi * t / duration)
    phase = 2 * np.pi * np.cumsum(f0) / fs
    syllables = ((0.05, 0.30, 1.00, (700.0, 1200.0, 2600.0)),
                 (0.38, 0.62, 0.70, (300.0, 2300.0, 2900.0)),
                 (0.70, 0.92, 0.85, (350.0, 900.0, 2400.0)))
    edge = 0.03
    real = np.zeros(n)
    for start, stop, amplitude, formants in syllables:
        a, b = start * duration, stop * duration
        gate = np.where((t >= a) & (t <= b), amplitude, 0.0)
        rise = (t >= a) & (t < a + edge)
        fall = (t > b - edge) & (t <= b)
        gate[rise] = amplitude * 0.5 * (1 - np.cos(np.pi * (t[rise] - a) / edge))
        gate[fall] = amplitude * 0.5 * (1 - np.cos(np.pi * (b - t[fall]) / edge))
        voice = np.zeros(n)
        for harmonic in range(1, 41):
            f = harmonic * f0
            envelope = sum(1.0 / (1.0 + ((f - formant) / (30.0 + 0.03 * formant)) ** 2)
                           for formant in formants)
            voice += envelope / harmonic * np.cos(harmonic * phase)
        real += gate * voice
    freqs = np.fft.fftfreq(n, 1 / fs)
    spectrum = np.fft.fft(real)
    z = np.fft.ifft(np.where((freqs >= low) & (freqs <= high), 2 * spectrum, 0))
    x = z.real
    return x / np.max(np.abs(x))


def two_tone(f1, f2):
    t = np.arange(N_IN) / FS_IN
    x = np.cos(2 * np.pi * f1 * t) + np.cos(2 * np.pi * f2 * t)
    return x / np.max(np.abs(x))


def upsample2(x):
    """Exact 24 -> 48 kHz interpolation of one period of a periodic signal."""
    n = len(x)
    spectrum = np.fft.rfft(x)
    return np.fft.irfft(np.concatenate([spectrum, np.zeros(n // 2)]), 2 * n) * 2


class Harness:
    def __init__(self, exe):
        self.exe = exe
        self.dir = tempfile.mkdtemp(prefix='tx_splatter_')

    def run(self, audio48, **keys):
        """Run one case; returns the taps as arrays."""
        path_in = os.path.join(self.dir, 'in.f32')
        prefix = os.path.join(self.dir, 'out')
        audio48.astype(np.float32).tofile(path_in)
        args = [self.exe, path_in, prefix] + [f'{k}={v}' for k, v in keys.items()]
        result = subprocess.run(args, capture_output=True, text=True)
        if result.returncode != 0:
            raise RuntimeError(f'{args}: {result.stderr}')

        def iq(ext):
            d = np.fromfile(f'{prefix}.{ext}', np.float32).astype(np.float64)
            return d[0::2] + 1j * d[1::2]

        taps = dict(iq12=iq('iq12'), iq48=iq('iq48'), log=result.stderr.strip())
        if str(keys.get('alc', 0)) == '1':
            taps['alc48'] = iq('alc48')
            taps['gain'] = np.fromfile(f'{prefix}.gain48', np.float32).astype(np.float64)
        return taps

    def run_periodic(self, period24, level_db, adc_clip=False, **keys):
        """Send PERIODS periods; return the last period of every tap.
        adc_clip limits the audio to the ADC full scale (+-1.0)."""
        audio = upsample2(period24) * 10 ** (level_db / 20)
        if adc_clip:
            audio = np.clip(audio, -1.0, 1.0)
        audio = np.tile(audio, PERIODS)
        taps = self.run(audio, **keys)
        n48 = 2 * N_IN
        out = dict(log=taps['log'])
        out['iq12'] = taps['iq12'][-n48 // 4:]
        for key in ('iq48', 'alc48', 'gain'):
            if key in taps:
                out[key] = taps[key][-n48:]
        return out


def measure(z, fs):
    """Adjacent power (dBc), PAPR, average and peak (dB re unity)."""
    freqs = np.fft.fftfreq(len(z), 1 / fs)
    power = np.abs(np.fft.fft(z) / len(z)) ** 2
    channel = power[(freqs >= 0) & (freqs < CHANNEL_HZ)].sum()

    def dbc(mask):
        return 10 * np.log10(power[mask].sum() / channel + 1e-30)

    peak = np.max(np.abs(z))
    mean = np.mean(np.abs(z) ** 2)
    return dict(opp=dbc((freqs >= -CHANNEL_HZ) & (freqs < 0)),
                up=dbc((freqs >= CHANNEL_HZ) & (freqs < 2 * CHANNEL_HZ)),
                papr=10 * np.log10(peak ** 2 / mean),
                avg=10 * np.log10(mean), peak=20 * np.log10(peak))


def row(label, m, gain=None):
    text = (f'{label:40s} {m["opp"]:7.1f} {m["up"]:7.1f} {m["papr"]:6.2f} '
            f'{m["avg"]:7.2f} {m["peak"]:6.2f}')
    if gain is not None:
        text += f'  {100 * np.mean(gain < 0.99):5.1f}% {20 * np.log10(gain.min()):6.2f}'
    return text


HEADER = (f'{"":40s} {"opp":>7s} {"upper":>7s} {"PAPR":>6s} {"avg":>7s} {"peak":>6s}'
          f'  {"ALC limiting":>13s}\n'
          f'{"":40s} {"dBc":>7s} {"dBc":>7s} {"dB":>6s} {"dB":>7s} {"dB":>6s}'
          f'  {"time":>6s} {"min dB":>6s}')


def main():
    exe = sys.argv[1] if len(sys.argv) > 1 else './tx_chain_harness'
    harness = Harness(exe)
    failures = []

    def check(ok, text):
        if not ok:
            failures.append(text)

    stimuli = (('speech', speech_like(FS_IN, N_IN, 300, 3000)),
               ('two-tone 700/1900', two_tone(700, 1900)),
               ('two-tone 1500/1800', two_tone(1500, 1800)))

    # 1. Where the out-of-band energy appears: one overdriven speech case.
    print('1. Speech at +4 dBFS, stage by stage')
    print(HEADER)
    speech = stimuli[0][1]
    off = harness.run_periodic(speech, 4, cessb=0, alc=1)
    on = harness.run_periodic(speech, 4, cessb=1, alc=1)
    print(row('SSB modulator, 12 kHz', measure(off['iq12'], 12000)))
    print(row('+ CESSB, 12 kHz', measure(on['iq12'], 12000)))
    print(row('+ interpolator, 48 kHz', measure(on['iq48'], FS)))
    print(row('+ ALC, 48 kHz', measure(on['alc48'], FS), on['gain']))
    print(row('ALC, CESSB off, same peak drive',
              measure(harness.run_periodic(speech, 6, cessb=0, alc=1)['alc48'], FS)))
    m = measure(on['iq48'], FS)
    check(m['opp'] < -70 and m['up'] < -60,
          f'CESSB + interpolator out-of-band: {m["opp"]:.1f} / {m["up"]:.1f} dBc')

    # 2. Level sweep after the ALC.
    print('\n2. After the ALC (setpoint 1 W, transfer learned), level sweep')
    print(HEADER)
    for name, stimulus in stimuli:
        for level in (-6, -2, 0, 2, 4, 6):
            for cessb in (1, 0):
                taps = harness.run_periodic(stimulus, level, cessb=cessb, alc=1)
                pre = measure(taps['iq48'], FS)
                post = measure(taps['alc48'], FS)
                label = f'{name}, {level:+d} dBFS, CESSB {"on" if cessb else "off"}'
                print(row(label, post, taps['gain']))
                if not cessb:
                    continue
                # Speech up to +4 dBFS and the two-tones at any level here must
                # pass the ALC untouched.
                if name != 'speech' or level <= 4:
                    check(pre['peak'] < ALC_CEILING_DB,
                          f'{label}: CESSB output peak {pre["peak"]:.2f} dB is over '
                          f'the ALC ceiling {ALC_CEILING_DB:.2f} dB')
                    check(taps['gain'].min() > 0.995,
                          f'{label}: ALC limited by '
                          f'{20 * np.log10(taps["gain"].min()):.2f} dB')
                    check(post['opp'] < -65 and post['up'] < -60,
                          f'{label}: adjacent power {post["opp"]:.1f} / '
                          f'{post["up"]:.1f} dBc')
                if name == 'speech' and level in V124_SPEECH_AVG_DB:
                    check(post['avg'] > V124_SPEECH_AVG_DB[level] - 0.2,
                          f'{label}: average power {post["avg"]:.2f} dB, v1.2.4 had '
                          f'{V124_SPEECH_AVG_DB[level]:.2f} dB')
    print('   v1.2.4, speech, CESSB on, adjacent power after the ALC: '
          + ', '.join(f'{lv:+d} dBFS {a:.1f} / {b:.1f} dBc'
                      for lv, (a, b) in V124_SPEECH_ADJ_DBC.items()))

    # 3. The bench level sweep.
    print(f'\n3. Bench model: host line-in, 0 dBFS = ADC full scale '
          f'+{BENCH_GAIN_DB} dB, ADC limiting')
    print(HEADER)
    for name, stimulus in stimuli:
        for cessb, level in BENCH_ROWS:
            taps = harness.run_periodic(stimulus, level + BENCH_GAIN_DB,
                                        adc_clip=True, cessb=cessb, alc=1)
            post = measure(taps['alc48'], FS)
            label = f'{name}, {level:+d} dBFS, CESSB {"on" if cessb else "off"}'
            print(row(label, post, taps['gain']))
            if name == 'speech':
                old = V124_BENCH[(cessb, level)]
                print(f'{"    v1.2.4":40s} {old[0]:7.1f} {old[1]:7.1f} '
                      f'{old[2]:6.2f} {old[3]:7.2f}')
            if not cessb:
                continue
            check(taps['gain'].min() > 0.995,
                  f'bench {label}: ALC limited by '
                  f'{20 * np.log10(taps["gain"].min()):.2f} dB')
            if name == 'speech':
                # The upper figure holds the products of the ADC limiting that
                # the TX low-pass lets through just above 3 kHz.
                check(post['opp'] < -65 and post['up'] < -55,
                      f'bench {label}: adjacent power {post["opp"]:.1f} / '
                      f'{post["up"]:.1f} dBc')
                check(post['avg'] > V124_BENCH[(cessb, level)][3] - 0.2,
                      f'bench {label}: average power {post["avg"]:.2f} dB')
                check(post['papr'] < V124_BENCH[(cessb, level)][2] + 0.05,
                      f'bench {label}: PAPR {post["papr"]:.2f} dB')

    # 4. A transmission must not start with the end of the previous one.
    tone = upsample2(two_tone(700, 1900))[:FS]          # 1 s, full level
    audio = np.concatenate([tone, np.zeros(FS // 2)])
    taps = harness.run(audio, cessb=1, rekey=1.0)
    stale = np.max(np.abs(taps['iq12'][FS // 4:]))
    print(f'\n4. Key-down after a full-level transmission: leftover peak at the '
          f'CESSB output {stale:.6f}')
    check(stale == 0.0, f'CESSB state survives the end of a transmission: {stale:.4f}')

    if failures:
        print('\nFAIL')
        for text in failures:
            print('  ' + text)
        return 1
    print('\nPASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
