#!/usr/bin/env python3
"""Analyze XADC VAUX1/VAUX9 12-bit quadrature captures: safety bias check & IRR(f) vs UG480 theory (#5)."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class XadcIrrMetrics:
    tone_freq_hz: float
    irr_db: float
    theory_seq_irr_db: float
    dc_v_i: float
    dc_v_q: float
    min_v: float
    max_v: float
    safety_window_ok: bool


def analytical_mux_skew_irr_db(freq_hz: float, skew_sec: float = 1.0e-6) -> float:
    """Part 1 Eq. (Section 2): IRR(f) = -20 * log10(|tan(pi * f * dt_MUX)|)."""
    arg = math.pi * abs(freq_hz) * abs(skew_sec)
    if arg <= 0.0:
        return 120.0
    return -20.0 * math.log10(abs(math.tan(arg)))


def blackman_harris_4term(n: int) -> np.ndarray:
    idx = np.arange(n, dtype=np.float64)
    w0 = 2.0 * math.pi * idx / float(n)
    return (
        0.35875
        - 0.48829 * np.cos(w0)
        + 0.14128 * np.cos(2.0 * w0)
        - 0.01168 * np.cos(3.0 * w0)
    )


def load_xadc_csv(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray | None]:
    data = np.loadtxt(path, delimiter=",", skiprows=1, dtype=np.float64)
    if data.ndim != 2 or data.shape[1] < 3:
        raise ValueError(f"Expected 3- or 4-column CSV in {path}")
    if data.shape[1] >= 4:
        return data[:, 2], data[:, 3], data[:, 1]
    return data[:, 1], data[:, 2], None


def circularity_irr_db(z_centered: np.ndarray, win: np.ndarray) -> float:
    """Jitter-immune complex circularity IRR from windowed S1 = sum(w|z|^2) and S2 = |sum(w z^2)|."""
    w2 = win * win
    s1 = float(np.sum(w2 * (np.abs(z_centered) ** 2)))
    s2 = float(np.abs(np.sum(w2 * (z_centered ** 2))))
    if s1 <= 0.0:
        return 0.0
    if s2 <= 1e-15 * s1:
        return 120.0
    disc = math.sqrt(max(0.0, s1 * s1 - s2 * s2))
    denom = max(1e-30, s1 - disc)
    return 10.0 * math.log10((s1 + disc) / denom)


def evaluate_xadc_iq(
    raw_i12: np.ndarray,
    raw_q12: np.ndarray,
    pair_rate_hz: float = 500000.0,
    expected_freq_hz: float | None = None,
    skew_ref_sec: float = 1.0e-6,
    t_ns: np.ndarray | None = None,
) -> XadcIrrMetrics:
    if raw_i12.shape != raw_q12.shape or raw_i12.ndim != 1 or raw_i12.size < 256:
        raise ValueError("raw_i12 and raw_q12 must be matching 1D arrays with >= 256 samples")

    vi = raw_i12.astype(np.float64) / 4095.0
    vq = raw_q12.astype(np.float64) / 4095.0

    dc_v_i = float(np.mean(vi))
    dc_v_q = float(np.mean(vq))
    min_v = float(min(np.min(vi), np.min(vq)))
    max_v = float(max(np.max(vi), np.max(vq)))
    safety_ok = (
        abs(dc_v_i - 0.50) <= 0.03
        and abs(dc_v_q - 0.50) <= 0.03
        and min_v >= 0.05
        and max_v <= 0.95
    )

    n = vi.size
    win = blackman_harris_4term(n)
    z0 = (vi - dc_v_i) + 1j * (vq - dc_v_q)

    uniform_sampling = True
    eff_fs = pair_rate_hz
    if t_ns is not None and t_ns.size == n:
        dt = np.diff(t_ns)
        med_dt = float(np.median(dt))
        if med_dt > 0.0:
            eff_fs = 1.0e9 / med_dt
            jitter_rel = float(np.std(dt) / med_dt)
            uniform_sampling = jitter_rel < 0.02

    if uniform_sampling:
        spec = np.fft.fft(z0 * win)
        pwr = np.abs(spec) ** 2 + 1e-30

        half = n // 2
        if expected_freq_hz is None:
            pos_peak_bin = int(np.argmax(pwr[4 : half - 4])) + 4
        else:
            center_bin = int(round(expected_freq_hz * n / eff_fs))
            lo = max(2, center_bin - 4)
            hi = min(half - 2, center_bin + 5)
            pos_peak_bin = int(np.argmax(pwr[lo:hi])) + lo

        sig_bins = [(pos_peak_bin + d) % n for d in range(-3, 4)]
        img_bins = [(n - pos_peak_bin + d) % n for d in range(-3, 4)]
        p_sig = float(np.sum(pwr[sig_bins]))
        p_img = float(np.sum(pwr[img_bins]))
        irr_db = 10.0 * math.log10(p_sig / p_img)
        tone_hz = pos_peak_bin * eff_fs / float(n)
    else:
        irr_db = circularity_irr_db(z0, win)
        if expected_freq_hz is not None:
            tone_hz = expected_freq_hz
        else:
            # Estimate tone frequency from unwrapped complex phase slope vs actual t_ns
            unwrapped = np.unwrap(np.angle(z0))
            t_sec = (t_ns - t_ns[0]) * 1.0e-9
            slope, _ = np.polyfit(t_sec, unwrapped, 1)
            tone_hz = abs(float(slope)) / (2.0 * math.pi)

    theory_db = analytical_mux_skew_irr_db(tone_hz, skew_ref_sec)

    return XadcIrrMetrics(
        tone_freq_hz=tone_hz,
        irr_db=irr_db,
        theory_seq_irr_db=theory_db,
        dc_v_i=dc_v_i,
        dc_v_q=dc_v_q,
        min_v=min_v,
        max_v=max_v,
        safety_window_ok=safety_ok,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_files", nargs="+", type=Path, help="Captured XADC CSV files")
    parser.add_argument("--fs-pair", type=float, default=675675.68, help="Fallback pair sample rate (Hz)")
    parser.add_argument(
        "--skew-us",
        type=float,
        default=2.70,
        help="Single-SAR MUX skew in us (2.70 us for PS7 XADCIF f_INTOSC=9.63 MHz; 1.00 us for PL 26 MHz ADCCLK)",
    )
    args = parser.parse_args()

    skew_sec = args.skew_us * 1.0e-6
    print(
        f"| File | Tone (Hz) | Measured IRR (dB) | {args.skew_us:.2f} us Skew Theory (dB) "
        "| DC I/Q (V) | Range (V) | Safe |"
    )
    print("|---|---:|---:|---:|---|---|---|")
    for p in args.csv_files:
        ri, rq, t_ns = load_xadc_csv(p)
        m = evaluate_xadc_iq(ri, rq, pair_rate_hz=args.fs_pair, skew_ref_sec=skew_sec, t_ns=t_ns)
        print(
            f"| {p.name} | {m.tone_freq_hz:.1f} | {m.irr_db:.2f} | {m.theory_seq_irr_db:.2f} | "
            f"{m.dc_v_i:.3f}/{m.dc_v_q:.3f} | {m.min_v:.3f}..{m.max_v:.3f} | "
            f"{'PASS' if m.safety_window_ok else 'FAIL'} |"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
