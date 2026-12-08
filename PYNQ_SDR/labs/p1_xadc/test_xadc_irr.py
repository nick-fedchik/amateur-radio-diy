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


def test_zynq_xadcif_240ksps_rate_and_1_04us_skew() -> None:
    """Verify exact Zynq-7020 PS7 XADCIF (TCK=50 MHz, ADCCLK=25 MHz, 240,384.62 SPS) across 2..20 kHz."""
    fs_pair = 50_000_000.0 / 208.0  # 240,384.615... SPS (4 * 52 DCLK per 4-channel sequence)
    skew_seq = 26.0 / 25_000_000.0  # 1.040 us (26 ADCCLK at 25.000 MHz)
    n_pts = 16384
    idx = np.arange(n_pts, dtype=np.float64)
    t_sec = idx / fs_pair
    t_ns = np.rint(t_sec * 1.0e9)

    for f_hz in DEFAULT_FREQS_HZ:
        raw_i = np.rint((0.497 + 0.400 * np.cos(2.0 * math.pi * f_hz * t_sec)) * 4095.0)
        raw_q_seq = np.rint((0.497 + 0.400 * np.sin(2.0 * math.pi * f_hz * (t_sec + skew_seq))) * 4095.0)
        raw_q_sim = np.rint((0.497 + 0.400 * np.sin(2.0 * math.pi * f_hz * t_sec)) * 4095.0)

        m_seq = evaluate_xadc_iq(raw_i, raw_q_seq, pair_rate_hz=fs_pair, expected_freq_hz=f_hz, skew_ref_sec=skew_seq, t_ns=t_ns)
        m_sim = evaluate_xadc_iq(raw_i, raw_q_sim, pair_rate_hz=fs_pair, expected_freq_hz=f_hz, skew_ref_sec=skew_seq, t_ns=t_ns)

        assert abs(m_seq.irr_db - analytical_mux_skew_irr_db(f_hz, skew_seq)) < 0.35
        assert m_sim.irr_db > 65.0


def test_ps7_xadcif_675ksps_eos_synchronized_irr() -> None:
    """Verify 675.68 kSPS PS7 XADCIF serial stream + EOS coherency matches UG480 across 2..20 kHz."""
    fs_read = 50_000_000.0 / 74.0     # IGAP=2 => 37 TCK/word => 675,675.68 SPS
    dt_read = 1.0 / fs_read           # 1,480 ns
    dt_word = 0.5 * dt_read           # 740 ns serial spacing between READ VAUX1 and READ VAUX9
    t_conv = 26.0 / 9_630_000.0       # 2.700 us XADC internal oscillator conversion time
    t_seq = 2.0 * t_conv              # 5.400 us 2-slot sequence period
    n_pts = 16384
    t_i = np.arange(n_pts, dtype=np.float64) * dt_read
    t_q = t_i + dt_word
    t0_phase = 1.23e-6

    for f_hz in DEFAULT_FREQS_HZ:
        m_i = np.floor((t_i + t0_phase) / t_seq).astype(np.int64)
        # Simultaneous: both ADCs sample & latch together at m * t_seq
        m_q_sim = np.floor((t_q + t0_phase) / t_seq).astype(np.int64)
        i_sim = np.rint((0.497 + 0.400 * np.cos(2.0 * math.pi * f_hz * (m_i * t_seq))) * 4095.0)
        q_sim = np.rint((0.497 + 0.400 * np.sin(2.0 * math.pi * f_hz * (m_q_sim * t_seq))) * 4095.0)
        for k in range(1, n_pts - 1):
            if i_sim[k] == i_sim[k - 1] and i_sim[k + 1] != i_sim[k] and q_sim[k] != q_sim[k - 1] and q_sim[k] == q_sim[k + 1]:
                i_sim[k] = i_sim[k + 1]
        res_sim = evaluate_xadc_iq(i_sim, q_sim, pair_rate_hz=fs_read, expected_freq_hz=f_hz, skew_ref_sec=t_conv)
        assert res_sim.irr_db > 50.0

        # Sequential: Slot 0 (I) latches at t_conv, Slot 1 (Q) samples at +t_conv and latches at 2*t_conv (EOS)
        m_q_seq = np.floor((t_q + t0_phase - t_conv) / t_seq).astype(np.int64)
        i_seq_in = np.rint((0.497 + 0.400 * np.cos(2.0 * math.pi * f_hz * (m_i * t_seq))) * 4095.0)
        q_seq_in = np.rint((0.497 + 0.400 * np.sin(2.0 * math.pi * f_hz * (m_q_seq * t_seq + t_conv))) * 4095.0)
        i_seq = i_seq_in.copy()
        q_seq = q_seq_in.copy()
        latched_i, latched_q, prev_q = i_seq_in[0], q_seq_in[0], q_seq_in[0]
        for k in range(1, n_pts):
            settled = k >= 2 and i_seq_in[k] == i_seq_in[k - 1] == i_seq_in[k - 2] and i_seq_in[k] != latched_i
            if q_seq_in[k] != prev_q or settled:
                latched_i, latched_q = i_seq_in[k], q_seq_in[k]
            prev_q = q_seq_in[k]
            i_seq[k], q_seq[k] = latched_i, latched_q
        res_seq = evaluate_xadc_iq(i_seq, q_seq, pair_rate_hz=fs_read, expected_freq_hz=f_hz, skew_ref_sec=t_conv)
        assert abs(res_seq.irr_db - analytical_mux_skew_irr_db(f_hz, t_conv)) < 0.25


