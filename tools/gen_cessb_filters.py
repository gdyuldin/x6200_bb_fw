#!/usr/bin/env python3
"""Generate the CESSB correction FIR bank.

The CESSB correction always works on the I/Q baseband shifted to DC, so the
low-pass prototype depends only on the width of the TX passband, not on its
position. The runtime shifts by the passband center and indexes this table by
width.

Each row is designed with Remez so that its stopband shelf starts at the true
passband edge of that width:

  * f_s = W/2           - stopband edge, on the real passband edge;
  * f_p = W/2 - TRANS   - passband edge, TRANS below it.

The stopband edge never exceeds the requested width, and the runtime selects
the table row with W_tab <= W_req so the shelf stays inside the real edge.

Coefficients are stored as `static const float32_t` in flash; the runtime
repoints arm_fir_instance_f32::pCoeffs instead of designing filters.
"""

from pathlib import Path

import numpy as np
import scipy.signal as sig

OUTPUT_PATH = Path(__file__).resolve().parent.parent / "App/SDR/sdr_cessb_filters.h"

FS_HZ = 12000.0
WIDTH_MIN_HZ = 2500
WIDTH_MAX_HZ = 4500
WIDTH_STEP_HZ = 100
TRANSITION_HZ = 250.0
STOPBAND_DB = 55.0
PASS_RIPPLE_DB = 0.1
REMEZ_MAXITER = 100
N_MAX = 401
COEFFS_PER_LINE = 6

WIDTHS_HZ = list(range(WIDTH_MIN_HZ, WIDTH_MAX_HZ + 1, WIDTH_STEP_HZ))


def format_float(x: float) -> str:
    s = f"{float(x):.9g}"
    if "." not in s and "e" not in s and "E" not in s:
        s += ".0"
    return s + "f"


def format_row(values: np.ndarray, indent: str = "        ") -> str:
    chunks = []
    for start in range(0, values.size, COEFFS_PER_LINE):
        chunk = values[start:start + COEFFS_PER_LINE]
        chunks.append(indent + ", ".join(format_float(v) for v in chunk) + ",")
    return "\n".join(chunks)


def estimate_order() -> int:
    delta_p = (10.0 ** (PASS_RIPPLE_DB / 20.0) - 1.0) / (
        10.0 ** (PASS_RIPPLE_DB / 20.0) + 1.0
    )
    delta_s = 10.0 ** (-STOPBAND_DB / 20.0)
    n = int(np.ceil(
        (-10.0 * np.log10(delta_p * delta_s) - 13.0)
        / (14.6 * TRANSITION_HZ / FS_HZ)
    ))
    if n % 2 == 0:
        n += 1
    return n


def band_edges(width_hz: float) -> tuple[float, float]:
    f_s = width_hz / 2.0
    f_p = f_s - TRANSITION_HZ
    if not (0.0 < f_p < f_s <= 0.5 * FS_HZ):
        raise ValueError(
            f"invalid band edges for width {width_hz:g} Hz "
            f"(f_p={f_p:g} Hz, f_s={f_s:g} Hz, fs/2={0.5 * FS_HZ:g} Hz)"
        )
    return f_p, f_s


def measure(b: np.ndarray, f_p: float, f_s: float) -> dict:
    w, h = sig.freqz(b, 1.0, worN=262144, fs=FS_HZ)
    mag = np.abs(h)
    peak = float(np.max(mag))

    pass_mask = w <= f_p
    stop_mask = w >= f_s
    pass_max = float(np.max(mag[pass_mask]))
    pass_min = float(np.min(mag[pass_mask]))
    pass_ripple_db = 20.0 * np.log10(pass_max / pass_min)
    stop_max = float(np.max(mag[stop_mask]))
    stop_db = -20.0 * np.log10(stop_max / peak)

    # One-sided -6 dB edge; the passband starts at DC.
    threshold = peak / np.sqrt(2.0)
    above = np.nonzero(mag >= threshold)[0]
    if above.size == 0 or above[-1] == mag.size - 1:
        f6_hz = float(w[-1])
    else:
        i = int(above[-1])
        f6_hz = float(
            w[i] + (threshold - mag[i]) * (w[i + 1] - w[i]) / (mag[i + 1] - mag[i])
        )

    return {
        "pass_ripple_db": pass_ripple_db,
        "stop_db": stop_db,
        "f6_hz": f6_hz,
    }


def design_row(width_hz: int, num_taps: int, delta_p: float, delta_s: float) -> dict:
    f_p, f_s = band_edges(float(width_hz))
    try:
        b = sig.remez(
            num_taps,
            [0.0, f_p, f_s, 0.5 * FS_HZ],
            [1.0, 0.0],
            weight=[1.0, delta_p / delta_s],
            fs=FS_HZ,
            maxiter=REMEZ_MAXITER,
        )
    except Exception as exc:
        raise ValueError(f"remez failed for width {width_hz} Hz: {exc}") from exc

    # Unity gain at DC: the correction is added to the delayed signal.
    b = b / np.sum(b)
    metrics = measure(b, f_p, f_s)
    return {
        "width_hz": width_hz,
        "f_p_hz": f_p,
        "f_s_hz": f_s,
        "coeffs": b.astype(np.float32),
        "metrics": metrics,
    }


def design_bank() -> tuple[int, list[dict]]:
    delta_p = (10.0 ** (PASS_RIPPLE_DB / 20.0) - 1.0) / (
        10.0 ** (PASS_RIPPLE_DB / 20.0) + 1.0
    )
    delta_s = 10.0 ** (-STOPBAND_DB / 20.0)

    n = estimate_order()
    while n <= N_MAX:
        rows = [design_row(w, n, delta_p, delta_s) for w in WIDTHS_HZ]
        worst_ripple = max(r["metrics"]["pass_ripple_db"] for r in rows)
        worst_stop = min(r["metrics"]["stop_db"] for r in rows)
        if worst_ripple <= PASS_RIPPLE_DB and worst_stop >= STOPBAND_DB:
            return n, rows
        n += 2

    worst = min(rows, key=lambda r: r["metrics"]["stop_db"])
    raise ValueError(
        f"no order up to {N_MAX} meets the spec; worst row W={worst['width_hz']} "
        f"ripple={worst['metrics']['pass_ripple_db']:.3f} dB "
        f"stop={worst['metrics']['stop_db']:.2f} dB"
    )


def build_header(num_taps: int, rows: list[dict]) -> str:
    delay = (num_taps - 1) // 2
    lines = [
        "#pragma once",
        "",
        "#include <arm_math.h>",
        "",
        "/*",
        " * CESSB correction FIR bank, one low-pass row per TX passband width.",
        " * Generated by tools/gen_cessb_filters.py. Do not edit by hand.",
        " *",
        f" * fs={FS_HZ:g} Hz, widths {WIDTH_MIN_HZ}..{WIDTH_MAX_HZ} "
        f"step {WIDTH_STEP_HZ} Hz,",
        f" * transition {TRANSITION_HZ:g} Hz, stopband {STOPBAND_DB:g} dB,",
        f" * passband ripple {PASS_RIPPLE_DB:g} dB, N={num_taps}, "
        f"delay {delay} samples.",
        " *",
        " * Row W: passband 0..W/2-transition, stopband W/2..fs/2 (DC baseband).",
        " * The runtime picks the row with W_tab <= W_req, so the stopband shelf",
        " * stays inside the real passband edge.",
        " */",
        "",
        f"#define SDR_CESSB_FILTER_NUM_TAPS {num_taps}u",
        f"#define SDR_CESSB_FILTER_ROWS {len(rows)}u",
        f"#define SDR_CESSB_FILTER_MIN_WIDTH_HZ {WIDTH_MIN_HZ}u",
        f"#define SDR_CESSB_FILTER_MAX_WIDTH_HZ {WIDTH_MAX_HZ}u",
        f"#define SDR_CESSB_FILTER_WIDTH_STEP_HZ {WIDTH_STEP_HZ}u",
        "",
        "/*",
        " * row  W_hz  f_p_hz  f_s_hz  ripple_db  stop_db",
    ]
    for i, r in enumerate(rows):
        m = r["metrics"]
        lines.append(
            f" * {i:3d}  {r['width_hz']:4d}  {r['f_p_hz']:6.0f}  "
            f"{r['f_s_hz']:6.0f}  {m['pass_ripple_db']:9.4f}  {m['stop_db']:7.2f}"
        )
    lines.extend([
        " */",
        "",
        f"static const float32_t sdr_cessb_coeffs[SDR_CESSB_FILTER_ROWS]"
        f"[SDR_CESSB_FILTER_NUM_TAPS] = {{",
    ])
    for r in rows:
        lines.append("    {")
        lines.append(format_row(r["coeffs"]))
        lines.append("    },")
    lines.extend(["};", ""])
    return "\n".join(lines)


def report(num_taps: int, rows: list[dict]) -> None:
    delay = (num_taps - 1) // 2
    print(f"CESSB correction bank: fs={FS_HZ:g} Hz, N={num_taps} "
          f"({delay} sample delay)")
    print(f"  widths      : {WIDTH_MIN_HZ}..{WIDTH_MAX_HZ} step "
          f"{WIDTH_STEP_HZ} Hz ({len(rows)} rows)")
    print(f"  transition  : {TRANSITION_HZ:g} Hz")
    print(f"  spec        : ripple <= {PASS_RIPPLE_DB:g} dB, "
          f"stopband >= {STOPBAND_DB:g} dB")
    print("  row  W_hz  f_p_hz  f_s_hz  ripple_db  stop_db  -6dB_hz")
    for i, r in enumerate(rows):
        m = r["metrics"]
        print(f"  {i:3d}  {r['width_hz']:4d}  {r['f_p_hz']:6.0f}  "
              f"{r['f_s_hz']:6.0f}  {m['pass_ripple_db']:9.4f}  "
              f"{m['stop_db']:7.2f}  {m['f6_hz']:7.1f}")


def main() -> int:
    if TRANSITION_HZ >= WIDTH_MIN_HZ / 2.0:
        print("ERROR: transition must be less than half the minimum width")
        return 1
    if STOPBAND_DB <= 0.0:
        print("ERROR: stopband must be positive")
        return 1
    if (WIDTH_MAX_HZ - WIDTH_MIN_HZ) % WIDTH_STEP_HZ != 0:
        print("ERROR: width grid must be integral")
        return 1

    try:
        num_taps, rows = design_bank()
    except ValueError as exc:
        print(f"ERROR: {exc}")
        return 1

    header = build_header(num_taps, rows)
    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT_PATH.write_text(header, encoding="utf-8")
    report(num_taps, rows)
    print(f"Wrote {OUTPUT_PATH}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())