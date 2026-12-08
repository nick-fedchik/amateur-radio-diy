#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
1-Port Vector Network Analyzer Short-Open-Load (SOL) Error-Term Calibration (#2)
PYNQ_SDR Part 2: Complex Lock-In Demodulator + 3-Term Error Box De-Embedding.

Signal-flow error model between reference lock-in vector (I_ref + j*Q_ref) and
reflected bridge vector (I_test + j*Q_test):

    Gamma_m(f) = (I_test + j*Q_test) / (I_ref + j*Q_ref)
               = e00 + (e10_e01 * Gamma_true) / (1 - e11 * Gamma_true)

Let delta_e = e00 * e11 - e10_e01. Then every standard (Gamma_true_k, Gamma_m_k)
satisfies the linear system:

    e00 + Gamma_true_k * Gamma_m_k * e11 - Gamma_true_k * delta_e = Gamma_m_k

For the canonical SOL triplet (Gamma_S = -1, Gamma_O = +1, Gamma_L = 0) — or
arbitrary non-ideal characterization models (open fringe capacitance C0, short
offset inductance L0, load parasitic R_load) — the 3x3 Vandermonde-like linear
system solves uniquely and Closed-Form De-embedding recovers:

    Gamma_corr = (Gamma_m - e00) / (Gamma_m * e11 - delta_e)
    Z_dut      = Z0 * (1 + Gamma_corr) / (1 - Gamma_corr)
"""

from __future__ import annotations

import argparse
import csv
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np


@dataclass(frozen=True)
class SolErrorTerms:
    """Calibrated 1-port 3-term complex error network per frequency grid."""

    freqs_hz: np.ndarray
    e00: np.ndarray      # Directivity error
    e11: np.ndarray      # Source port match error
    delta_e: np.ndarray  # e00 * e11 - e10_e01
    z0_ohm: float = 50.0

    @property
    def e10_e01(self) -> np.ndarray:
        """Reflection tracking term (e10 * e01)."""
        return self.e00 * self.e11 - self.delta_e


def lockin_registers_to_gamma_raw(
    i_ref: np.ndarray | int | float,
    q_ref: np.ndarray | int | float,
    i_test: np.ndarray | int | float,
    q_test: np.ndarray | int | float,
) -> np.ndarray:
    """Convert 48-bit signed FPGA lock-in accumulators into raw complex ratio."""
    v_ref = np.asarray(i_ref, dtype=np.float64) + 1j * np.asarray(q_ref, dtype=np.float64)
    v_tst = np.asarray(i_test, dtype=np.float64) + 1j * np.asarray(q_test, dtype=np.float64)
    if np.any(np.abs(v_ref) < 1.0e-15):
        raise ValueError("Reference channel vector magnitude is zero; check LO/ADC signal.")
    return v_tst / v_ref


def impedance_to_gamma(z_dut: np.ndarray | complex | float, z0_ohm: float = 50.0) -> np.ndarray:
    """Convert complex load impedance Z_dut to true reflection coefficient Gamma."""
    z = np.asarray(z_dut, dtype=np.complex128)
    denom = z + z0_ohm
    if np.any(np.abs(denom) < 1.0e-18):
        raise ValueError("Singular impedance Z = -Z0 encountered.")
    return (z - z0_ohm) / denom


def gamma_to_impedance(gamma: np.ndarray | complex, z0_ohm: float = 50.0) -> np.ndarray:
    """Convert calibrated reflection coefficient Gamma_corr to complex impedance Z_dut."""
    g = np.asarray(gamma, dtype=np.complex128)
    denom = 1.0 - g
    # Guard exact open-circuit singularity (Gamma = +1.0) cleanly
    safe_denom = np.where(np.abs(denom) < 1.0e-12, 1.0e-12 + 0.0j, denom)
    return z0_ohm * (1.0 + g) / safe_denom


def forward_error_box(
    gamma_true: np.ndarray | complex,
    e00: np.ndarray | complex,
    e11: np.ndarray | complex,
    e10_e01: np.ndarray | complex,
) -> np.ndarray:
    """Apply physical 1-port directional-bridge error network to true Gamma."""
    gt = np.asarray(gamma_true, dtype=np.complex128)
    return e00 + (e10_e01 * gt) / (1.0 - e11 * gt)


def solve_sol_calibration(
    freqs_hz: Sequence[float] | np.ndarray,
    gamma_meas_short: Sequence[complex] | np.ndarray,
    gamma_meas_open: Sequence[complex] | np.ndarray,
    gamma_meas_load: Sequence[complex] | np.ndarray,
    gamma_std_short: Sequence[complex] | np.ndarray | complex = -1.0 + 0.0j,
    gamma_std_open: Sequence[complex] | np.ndarray | complex = +1.0 + 0.0j,
    gamma_std_load: Sequence[complex] | np.ndarray | complex = 0.0 + 0.0j,
    z0_ohm: float = 50.0,
) -> SolErrorTerms:
    """
    Solve the exact 3x3 complex linear system at each frequency point for
    (e00, e11, delta_e) supporting both ideal (-1, +1, 0) and parasitic-modeled
    calibration standards.
    """
    f = np.asarray(freqs_hz, dtype=np.float64)
    gm_s = np.broadcast_to(np.asarray(gamma_meas_short, dtype=np.complex128), f.shape)
    gm_o = np.broadcast_to(np.asarray(gamma_meas_open, dtype=np.complex128), f.shape)
    gm_l = np.broadcast_to(np.asarray(gamma_meas_load, dtype=np.complex128), f.shape)

    gs = np.broadcast_to(np.asarray(gamma_std_short, dtype=np.complex128), f.shape)
    go = np.broadcast_to(np.asarray(gamma_std_open, dtype=np.complex128), f.shape)
    gl = np.broadcast_to(np.asarray(gamma_std_load, dtype=np.complex128), f.shape)

    n = f.size
    e00 = np.empty(n, dtype=np.complex128)
    e11 = np.empty(n, dtype=np.complex128)
    delta_e = np.empty(n, dtype=np.complex128)

    for k in range(n):
        a_mat = np.array(
            [
                [1.0 + 0.0j, gs[k] * gm_s[k], -gs[k]],
                [1.0 + 0.0j, go[k] * gm_o[k], -go[k]],
                [1.0 + 0.0j, gl[k] * gm_l[k], -gl[k]],
            ],
            dtype=np.complex128,
        )
        b_vec = np.array([gm_s[k], gm_o[k], gm_l[k]], dtype=np.complex128)
        cond = np.linalg.cond(a_mat)
        if not np.isfinite(cond) or cond > 1.0e10:
            raise ValueError(f"Degenerate SOL standards at f={f[k]:.1f} Hz (cond={cond:.2e})")
        sol = np.linalg.solve(a_mat, b_vec)
        e00[k], e11[k], delta_e[k] = sol[0], sol[1], sol[2]

    return SolErrorTerms(freqs_hz=f, e00=e00, e11=e11, delta_e=delta_e, z0_ohm=z0_ohm)


def apply_sol_calibration(
    gamma_meas: Sequence[complex] | np.ndarray,
    cal: SolErrorTerms,
) -> np.ndarray:
    """De-embed bridge directivity, port match, and tracking errors from raw Gamma_m."""
    gm = np.asarray(gamma_meas, dtype=np.complex128)
    denom = gm * cal.e11 - cal.delta_e
    if np.any(np.abs(denom) < 1.0e-15):
        raise ValueError("Singular de-embedding denominator encountered.")
    return (gm - cal.e00) / denom


def return_loss_db(gamma: np.ndarray | complex) -> np.ndarray:
    """Return loss RL = -20*log10(|Gamma|) in dB."""
    mag = np.maximum(np.abs(np.asarray(gamma, dtype=np.complex128)), 1.0e-15)
    return -20.0 * np.log10(mag)


def vswr_from_gamma(gamma: np.ndarray | complex) -> np.ndarray:
    """Voltage Standing Wave Ratio VSWR = (1 + |Gamma|) / (1 - |Gamma|)."""
    mag = np.clip(np.abs(np.asarray(gamma, dtype=np.complex128)), 0.0, 0.999999)
    return (1.0 + mag) / (1.0 - mag)


def export_touchstone_s1p(
    path: str | Path,
    freqs_hz: Iterable[float],
    gamma_corr: Iterable[complex],
    z0_ohm: float = 50.0,
) -> None:
    """Write standard Touchstone v1.1 .s1p file (HZ S RI R 50.0)."""
    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8") as fh:
        fh.write("! PYNQ_SDR Part 2 Lock-In VNA SOL-Calibrated S11\n")
        fh.write(f"# HZ S RI R {z0_ohm:.1f}\n")
        for f_hz, g in zip(freqs_hz, gamma_corr):
            fh.write(f"{float(f_hz):.3f} {g.real:+.9e} {g.imag:+.9e}\n")


def save_calibration_json(path: str | Path, cal: SolErrorTerms) -> None:
    """Persist SOL calibration coefficients to JSON."""
    payload = {
        "z0_ohm": cal.z0_ohm,
        "points": [
            {
                "freq_hz": float(cal.freqs_hz[i]),
                "e00": [float(cal.e00[i].real), float(cal.e00[i].imag)],
                "e11": [float(cal.e11[i].real), float(cal.e11[i].imag)],
                "delta_e": [float(cal.delta_e[i].real), float(cal.delta_e[i].imag)],
            }
            for i in range(cal.freqs_hz.size)
        ],
    }
    Path(path).write_text(json.dumps(payload, indent=2), encoding="utf-8")


def _load_raw_csv(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Load CSV rows of (freq_hz, i_ref, q_ref, i_test, q_test) or (freq_hz, re, im)."""
    freqs: list[float] = []
    gammas: list[complex] = []
    with path.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            freqs.append(float(row["freq_hz"]))
            if "i_ref" in row:
                g = lockin_registers_to_gamma_raw(
                    float(row["i_ref"]),
                    float(row["q_ref"]),
                    float(row["i_test"]),
                    float(row["q_test"]),
                )
                gammas.append(complex(g))
            else:
                gammas.append(complex(float(row["gamma_re"]), float(row["gamma_im"])))
    return np.asarray(freqs, dtype=np.float64), np.asarray(gammas, dtype=np.complex128)


def main() -> int:
    parser = argparse.ArgumentParser(description="PYNQ-Z1 Lock-In VNA 1-Port SOL Calibrator")
    parser.add_argument("--short", type=Path, required=True, help="Short standard CSV")
    parser.add_argument("--open", dest="open_csv", type=Path, required=True, help="Open standard CSV")
    parser.add_argument("--load", type=Path, required=True, help="50-Ohm Load standard CSV")
    parser.add_argument("--dut", type=Path, required=True, help="Uncompensated DUT CSV")
    parser.add_argument("--out-s1p", type=Path, required=True, help="Output calibrated .s1p path")
    parser.add_argument("--out-cal", type=Path, default=None, help="Optional JSON error-terms dump")
    args = parser.parse_args()

    f_s, gm_s = _load_raw_csv(args.short)
    f_o, gm_o = _load_raw_csv(args.open_csv)
    f_l, gm_l = _load_raw_csv(args.load)
    f_d, gm_d = _load_raw_csv(args.dut)
    if not (np.allclose(f_s, f_o) and np.allclose(f_s, f_l) and np.allclose(f_s, f_d)):
        raise SystemExit("Frequency grids of Short, Open, Load, and DUT CSVs do not match.")

    cal = solve_sol_calibration(f_s, gm_s, gm_o, gm_l)
    g_corr = apply_sol_calibration(gm_d, cal)
    export_touchstone_s1p(args.out_s1p, f_d, g_corr, z0_ohm=cal.z0_ohm)
    if args.out_cal is not None:
        save_calibration_json(args.out_cal, cal)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
