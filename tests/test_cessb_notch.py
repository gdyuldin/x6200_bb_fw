#!/usr/bin/env python3
"""Notched noise through CESSB: what a sustained signal leaves in its own gaps.

Runs after test_tx_splatter.py in `make -C tests run-tx`, through the same
harness and helpers; the section numbers follow on from its four.  What the
checks protect is the sustained-peak limiter in front of CESSB stage 1
(sdr_cessb.c).  CESSB's correction filters pass the clipping products that fall
inside the passband, so without the limiter continuous noise at line-in level
fills an empty part of the band.

Section 5 is the notched-noise method from Guru-RF/X6200-Baseband#1
(2026-12-22): noise over 300..2700 Hz with nothing in 1200..1800 Hz, at one input
level, with CESSB off (the reference), with CESSB on, and with CESSB at 2 dB but
its correction left out (tx_chain_harness_nocorr, built with a switch the
firmware build never sets).  It reports the adjacent power and what is left in
the notch.

Section 6 sends the same noise, and speech, through the line-in model of
test_tx_splatter.py section 3 at the 0.1 W USB settings.  There 0 dBFS is the
source level in front of the ADC, which then limits the audio.

Baseband I/Q on the host, with a linear PA.  The comparison at 4 W proposed there
is a bench measurement and is not this test.
"""
import sys

import numpy as np

from test_tx_splatter import (BENCH_GAIN_DB, FS, FS_IN, HEADER, N_IN, Harness,
                              measure, row, speech_like, two_tone, upsample2)

NOTCH_BAND_HZ = (300.0, 2700.0)
NOTCH_HZ = (1200.0, 1800.0)
# At 0 dBFS the reference (CESSB off) peaks at the setpoint without the ALC
# limiting, as the method's reference drives the PA to a set power.
NOTCH_LEVEL_DBFS = 0
# CESSB levels: the default, and the top of the range.
CESSB_LEVELS_DB = (0.0, 2.0, 6.0)
# What may be left in the notch.  A regression floor, not the 55 dB stopband of
# the correction filters: that starts outside the TX passband, and the notch is
# inside it, so what is left there is clipping distortion.
NOTCH_FLOOR_DB = -30.0
# How far CESSB's correction must bring the adjacent power down.
CORRECTION_MARGIN_DB = 20.0
# What CESSB must still do for speech, by level: least crest reduction and least
# gain in average power, in dB, against CESSB off.
SPEECH_GAIN_DB = {2.0: (2.0, 1.0), 6.0: (3.5, 3.0)}

NOTCH_HEADER = (HEADER.split('\n')[0] + f' {"notch":>7s}\n'
                + HEADER.split('\n')[1] + f' {"dB":>7s}')


def notched_noise(fs, n, band, notch, seed=1):
    """Deterministic noise with unit peak, exactly n-periodic.

    Every FFT bin in the band and outside the notch has the same amplitude and
    a random phase (fixed seed); every other bin is zero.  The notch is empty
    at the input, so whatever the chain leaves in it, the chain made.
    """
    freqs = np.fft.rfftfreq(n, 1 / fs)
    loaded = (((freqs >= band[0]) & (freqs < notch[0])) |
              ((freqs > notch[1]) & (freqs <= band[1])))
    phase = np.random.default_rng(seed).random(freqs.size)
    x = np.fft.irfft(np.where(loaded, np.exp(2j * np.pi * phase), 0), n)
    return x / np.max(np.abs(x))


def notch_db(z, fs, taper=False):
    """Power per Hz in the notch relative to the loaded part of the band (USB).

    taper: for a slice that is not a whole number of noise periods, where a raw
    FFT would leak the band into the notch.  10 % at each end, as the radio
    measurement does.
    """
    n = len(z)
    if taper:
        m = max(1, n // 10)
        w = np.ones(n)
        w[:m] = 0.5 - 0.5 * np.cos(np.pi * np.arange(m) / m)
        w[-m:] = w[:m][::-1]
        z = z * w
    freqs = np.fft.fftfreq(n, 1 / fs)
    power = np.abs(np.fft.fft(z)) ** 2
    (low, high), (n_low, n_high) = NOTCH_BAND_HZ, NOTCH_HZ
    notch = (freqs >= n_low) & (freqs <= n_high)
    loaded = (((freqs >= low) & (freqs < n_low)) |
              ((freqs > n_high) & (freqs <= high)))
    return 10 * np.log10(power[notch].mean() / power[loaded].mean() + 1e-30)


def main():
    if len(sys.argv) != 3:
        print(f'usage: {sys.argv[0]} <tx_chain_harness> <tx_chain_harness_nocorr>')
        return 2
    harness = Harness(sys.argv[1])
    harness_nocorr = Harness(sys.argv[2])
    failures = []

    def check(ok, text):
        if not ok:
            failures.append(text)

    noise = notched_noise(FS_IN, N_IN, NOTCH_BAND_HZ, NOTCH_HZ)
    speech = speech_like(FS_IN, N_IN, 300, 3000)

    # 5. The notch at one input level, and what the correction is worth.
    print(f'5. Notched noise {NOTCH_BAND_HZ[0]:.0f}..{NOTCH_BAND_HZ[1]:.0f} Hz, '
          f'notch {NOTCH_HZ[0]:.0f}..{NOTCH_HZ[1]:.0f} Hz, {NOTCH_LEVEL_DBFS:+d} dBFS, '
          f'after the ALC\n   notch: power per Hz left in the notch, re the band')
    print(NOTCH_HEADER)
    cases = [('CESSB off (reference)', harness, dict(cessb=0))]
    cases += [(f'CESSB on, {lv:g} dB', harness, dict(cessb=1, level=lv))
              for lv in CESSB_LEVELS_DB]
    cases += [('CESSB 2 dB, correction off', harness_nocorr, dict(cessb=1, level=2.0))]
    adjacent = {}
    for label, runner, keys in cases:
        taps = runner.run_periodic(noise, NOTCH_LEVEL_DBFS, alc=1, **keys)
        post = measure(taps['alc48'], FS)
        depth = notch_db(taps['alc48'], FS)
        adjacent[label] = post
        print(row(label, post, taps['gain']) + f' {depth:7.1f}')
        if runner is harness_nocorr or not keys['cessb']:
            continue
        label = f'notched noise, {label}'
        check(taps['gain'].min() > 0.995,
              f'{label}: ALC limited by {20 * np.log10(taps["gain"].min()):.2f} dB')
        check(post['opp'] < -65 and post['up'] < -60,
              f'{label}: adjacent power {post["opp"]:.1f} / {post["up"]:.1f} dBc')
        check(depth <= NOTCH_FLOOR_DB,
              f'{label}: {depth:.1f} dB left in the notch, floor {NOTCH_FLOOR_DB:.1f} dB')
    on, bare = adjacent['CESSB on, 2 dB'], adjacent['CESSB 2 dB, correction off']
    check(on['opp'] <= bare['opp'] - CORRECTION_MARGIN_DB and
          on['up'] <= bare['up'] - CORRECTION_MARGIN_DB,
          f'notched noise, CESSB on, 2 dB: adjacent power {on["opp"]:.1f} / '
          f'{on["up"]:.1f} dBc, less than {CORRECTION_MARGIN_DB:.0f} dB under the run '
          f'without the correction ({bare["opp"]:.1f} / {bare["up"]:.1f} dBc)')

    # 6. The line input can hit the ADC rails before the modulator.
    print(f'\n6. Host line-in, 0 dBFS +{BENCH_GAIN_DB} dB, ADC limiting, '
          '14.1 MHz USB, 100..2900 Hz, 0.1 W\n'
          '   Last 2 s of 6 s.  Opposite, upper, PAPR and average after the ALC; '
          'the notch at each I/Q tap')
    print(f'{"":28s} {"opp":>7s} {"upper":>7s} {"PAPR":>6s} {"avg":>7s}'
          f' {"iq12":>7s} {"iq48":>7s} {"alc48":>7s}')
    line_in = dict(low=100, high=2900, freq=14100000, power=0.1, alc=1)
    for name, stimulus in (('noise', noise), ('speech', speech)):
        reference = None
        for lv in (None, *CESSB_LEVELS_DB):          # None: CESSB off
            taps = harness.run_periodic(stimulus, BENCH_GAIN_DB, adc_clip=True,
                                        cessb=int(lv is not None), level=lv or 0.0,
                                        **line_in)
            post = measure(taps['alc48'], FS)
            label = f'{name}, CESSB ' + ('off' if lv is None else f'{lv:+g} dB')
            line = (f'{label:28s} {post["opp"]:7.1f} {post["up"]:7.1f}'
                    f' {post["papr"]:6.2f} {post["avg"]:7.2f}')
            if name == 'noise':
                for tap, rate in (('iq12', 12000), ('iq48', FS), ('alc48', FS)):
                    depth = notch_db(taps[tap], rate)
                    line += f' {depth:7.1f}'
                    check(depth <= NOTCH_FLOOR_DB,
                          f'line-in {label}: notch {depth:.1f} dB at {tap}, '
                          f'floor {NOTCH_FLOOR_DB:.1f} dB')
            print(line)
            if lv is None:
                reference = post
                continue
            # At 0.1 W the model stays at its cold calibration gain.  Check for
            # gain modulation instead of comparing that gain to unity.
            check(np.ptp(taps['gain']) < 0.001, f'line-in {label}: ALC gain varied')
            check(post['opp'] < -65 and post['up'] < (-60 if name == 'noise' else -55),
                  f'line-in {label}: adjacent power {post["opp"]:.1f} / '
                  f'{post["up"]:.1f} dBc')
            if name == 'noise':
                # Backing off continuous drive costs power.  Keep some crest
                # reduction, and do not pass a blanket attenuation as a fix.
                check(post['papr'] < reference['papr'] - 0.5 and
                      post['avg'] > reference['avg'] - 2,
                      f'line-in {label}: lost crest benefit or excessive backoff')
            elif lv in SPEECH_GAIN_DB:
                crest, gain = SPEECH_GAIN_DB[lv]
                check(reference['papr'] - post['papr'] > crest,
                      f'line-in {label}: lost speech crest reduction')
                check(post['avg'] - reference['avg'] > gain,
                      f'line-in {label}: lost speech power gain')

    # The radio's first window is 0.8..1.3 s after key-down, and the radio is
    # quiet for about 0.3 s of that.  A half-second tapered slice bottoms out
    # near -24 dB, so compare it with CESSB off on the same slice.
    loud = np.clip(upsample2(noise) * 10 ** (BENCH_GAIN_DB / 20), -1, 1)
    window = slice(int(0.8 * FS), int(1.3 * FS))
    for text, audio in (('from key-down', loud),
                        ('after 0.3 s silence', np.concatenate(
                            (np.zeros(int(0.3 * FS), dtype=loud.dtype), loud)))):
        on, off = (notch_db(harness.run(audio, level=6, cessb=c, **line_in)
                            ['alc48'][window], FS, taper=True) for c in (1, 0))
        print(f'   noise +6 dB {text}, 0.8..1.3 s: {on:.1f} dB, CESSB off {off:.1f} dB')
        check(on <= off + 3.0, f'line-in: noise {text} fills the notch in the first window')

    # A quiet signal right after re-keying must get its full drive, even when the
    # previous transmission ended with the limiter backed off.
    quiet = 0.2 * upsample2(two_tone(700, 1900))[:FS]
    fresh = harness.run(quiet, level=6, **line_in)['iq12']
    keyed = harness.run(np.concatenate((loud, loud, quiet)), level=6,
                        rekey=2 * len(loud) / FS, **line_in)
    settled = notch_db(np.split(keyed['alc48'][:2 * len(loud)], 2)[1], FS)
    print(f'   noise +6 dB, second 2 s period: {settled:.1f} dB')
    check(settled <= NOTCH_FLOOR_DB, 'line-in: the drive did not settle by the second period')
    check(np.max(np.abs(keyed['iq12'][-len(fresh):] - fresh)) < 1e-5,
          'line-in: the drive reduction carried over to the next transmission')

    if failures:
        print('\nFAIL')
        for text in failures:
            print('  ' + text)
        return 1
    print('\nPASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
