"""Pytest verification suite for #5 (PYNQ_SDR/labs/p1_xadc/)."""

from __future__ import annotations

import math
from pathlib import Path
import subprocess
import wave

import numpy as np

from xadc_irr_analyze import analytical_mux_skew_irr_db, evaluate_xadc_iq, load_xadc_csv
from xadc_quadrature_wav_gen import DEFAULT_FREQS_HZ, synthesize_quadrature_pcm16, write_stereo_wav

LAB_DIR = Path(__file__).resolve().parent


def test_quadrature_wav_orthogonality_and_headroom(tmp_path: Path) -> None:
    fs = 96000
    for f_hz in DEFAULT_FREQS_HZ:
        pcm = synthesize_quadrature_pcm16(f_hz, sample_rate_hz=fs, duration_s=0.25, amp_dbfs=-1.0)
        wav_path = tmp_path / f"iq_{int(f_hz)}.wav"
        write_stereo_wav(wav_path, pcm, fs)

        with wave.open(str(wav_path), "rb") as wf:
            assert wf.getnchannels() == 2
            assert wf.getsampwidth() == 2
            assert wf.getframerate() == fs
            loaded = np.frombuffer(wf.readframes(wf.getnframes()), dtype=np.int16).reshape(-1, 2)

        peak = int(np.max(np.abs(loaded)))
        assert 28500 <= peak <= 29500  # -1.0 dBFS * 32767 = 29204 (strictly clip-free)

        # Complex FFT verifies > 85 dB image suppression in generated digital audio stimulus
        z = loaded[:, 0].astype(np.float64) + 1j * loaded[:, 1].astype(np.float64)
        spec = np.abs(np.fft.fft(z)) ** 2
        k0 = int(round(f_hz * loaded.shape[0] / fs))
        irr_stim_db = 10.0 * math.log10(spec[k0] / (spec[-k0] + 1e-30))
        assert irr_stim_db > 85.0

    # Verify conjugate polarity (R = -sin) places energy strictly at -f_hz with fade-in/out enabled
    neg = synthesize_quadrature_pcm16(10000.0, sample_rate_hz=fs, duration_s=0.25, amp_dbfs=-1.0, conjugate=True, fade_ms=10.0)
    assert neg[0, 0] == 0 and neg[0, 1] == 0
    mid = neg[2400:-2400]  # 19,200 samples = exact 2,000 cycles of 10 kHz at 96 kSPS
    z_neg = mid[:, 0].astype(np.float64) + 1j * mid[:, 1].astype(np.float64)
    spec_neg = np.abs(np.fft.fft(z_neg)) ** 2
    k_neg = int(round(10000.0 * mid.shape[0] / fs))
    assert 10.0 * math.log10(spec_neg[-k_neg] / (spec_neg[k_neg] + 1e-30)) > 85.0


def test_c11_capture_and_irr_curve_across_2_to_20_khz(tmp_path: Path) -> None:
    bin_path = tmp_path / "xadc_iq_capture"
    subprocess.run(
        [
            "gcc",
            "-std=c11",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-pedantic",
            "-pthread",
            "-fsanitize=address,undefined",
            str(LAB_DIR / "xadc_iq_capture.c"),
            "-lm",
            "-o",
            str(bin_path),
        ],
        check=True,
    )

    prev_seq_irr = 999.0
    for f_hz in DEFAULT_FREQS_HZ:
        seq_csv = tmp_path / f"seq_{int(f_hz)}.csv"
        sim_csv = tmp_path / f"sim_{int(f_hz)}.csv"
        subprocess.run(
            [str(bin_path), "--self-test", str(seq_csv), str(sim_csv), str(f_hz)],
            check=True,
        )

        seq_i, seq_q, seq_t = load_xadc_csv(seq_csv)
        sim_i, sim_q, sim_t = load_xadc_csv(sim_csv)

        m_seq = evaluate_xadc_iq(seq_i, seq_q, pair_rate_hz=500000.0, expected_freq_hz=f_hz, t_ns=seq_t)
        m_sim = evaluate_xadc_iq(sim_i, sim_q, pair_rate_hz=500000.0, expected_freq_hz=f_hz, t_ns=sim_t)

        assert m_seq.safety_window_ok
        assert m_sim.safety_window_ok

        # Sequencer mode (1.0 us skew) must match UG480/Part 1 analytical formula within +-0.35 dB
        expected_db = analytical_mux_skew_irr_db(f_hz, 1.0e-6)
        assert abs(m_seq.irr_db - expected_db) < 0.35
        assert m_seq.irr_db < prev_seq_irr  # Monotonic degradation with frequency
        prev_seq_irr = m_seq.irr_db

        # Simultaneous Selection (<50 ps skew) eliminates MUX skew (> 65 dB IRR on 12-bit SAR)
        assert m_sim.irr_db > 65.0

    # Also verify jittered non-uniform MMIO polling (~125 kSPS with 15% OS polling jitter):
    # intra-pair hardware MUX skew (1.0 us) must still be recovered within +-0.4 dB!
    rng = np.random.default_rng(20260417)
    n_pts = 8192
    dt_ns = rng.normal(loc=8000.0, scale=1200.0, size=n_pts).clip(3000.0, 25000.0)
    t_ns_jit = np.cumsum(dt_ns)
    t_sec = t_ns_jit * 1.0e-9
    f_test = 10000.0
    raw_i_jit = np.rint((0.497 + 0.400 * np.cos(2.0 * math.pi * f_test * t_sec)) * 4095.0)
    raw_q_jit = np.rint((0.497 + 0.400 * np.sin(2.0 * math.pi * f_test * (t_sec + 1.0e-6))) * 4095.0)
    m_jit = evaluate_xadc_iq(raw_i_jit, raw_q_jit, t_ns=t_ns_jit)
    assert abs(m_jit.tone_freq_hz - f_test) < 25.0
    assert abs(m_jit.irr_db - analytical_mux_skew_irr_db(f_test, 1.0e-6)) < 0.40
