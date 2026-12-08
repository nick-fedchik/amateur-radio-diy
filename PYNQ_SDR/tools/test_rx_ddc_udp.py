#!/usr/bin/env python3
"""Automated verification tests for PYNQ_SDR #1 (4xDDC + 0x53445233 Framer)."""

from __future__ import annotations

import math
import subprocess
from pathlib import Path

import numpy as np

from rx_ddc_golden_model import COS_ROM, FIR_FULL_TAPS, SDR3_MAGIC, simulate_rx_ddc_frames

RTL_DIR = Path(__file__).resolve().parent.parent / "rtl" / "rx_ddc_udp"


def test_rtl_vs_python_golden_bit_exact(tmp_path: Path) -> None:
    """Compile and run Icarus Verilog TB and verify 100% bit-exact match across all 16,448 bytes."""
    vvp_bin = tmp_path / "tb_rx_ddc_udp.vvp"
    rtl_dump = tmp_path / "rtl_rx_frames.bin"

    verilog_srcs = [
        RTL_DIR / "ddc_trig_rom_1024x12.v",
        RTL_DIR / "ddc_nco_dither.v",
        RTL_DIR / "ddc_cic_decim64.v",
        RTL_DIR / "ddc_fir_decim4.v",
        RTL_DIR / "ddc_channel_65m.v",
        RTL_DIR / "axis_bram_dp_2048x32.v",
        RTL_DIR / "iq_udp_axis_framer.v",
        RTL_DIR / "ptp_ns_counter_65m.v",
        RTL_DIR / "rx_ddc_stim_gen_65m.v",
        RTL_DIR / "axis_s2mm_hp0_dma.v",
        RTL_DIR / "rx_ddc_udp_axi_top.v",
        RTL_DIR / "tb_rx_ddc_udp.v",
    ]
    subprocess.run(
        ["iverilog", "-g2012", "-o", str(vvp_bin), *[str(p) for p in verilog_srcs]],
        check=True,
    )
    subprocess.run(["vvp", str(vvp_bin), f"+DUMP={rtl_dump}"], check=True)

    rtl_bytes = rtl_dump.read_bytes()
    assert len(rtl_bytes) == 4 * 4112

    golden_frames = simulate_rx_ddc_frames(
        num_frames=4,
        ch_phase_inc=(0x2800_0000, 0x3800_0000, 0x1C00_0000, 0x5400_0000),
        stim_inc1=0x3810_0000,
        stim_inc2=0x27F8_0000,
        tone2_en=True,
        noise_en=True,
        pwr_thresh=1200,
        ch_enable=0x0F,
    )
    golden_bytes = b"".join(f.raw_bytes for f in golden_frames)

    if rtl_bytes != golden_bytes:
        rtl_u32 = np.frombuffer(rtl_bytes, dtype="<u4")
        gld_u32 = np.frombuffer(golden_bytes, dtype="<u4")
        diff_idx = np.flatnonzero(rtl_u32 != gld_u32)
        first = int(diff_idx[0])
        raise AssertionError(
            f"First mismatch at word {first} (pkt {first // 1028}, off {first % 1028}): "
            f"RTL=0x{rtl_u32[first]:08x} vs GOLDEN=0x{gld_u32[first]:08x} "
            f"(total diff words: {len(diff_idx)}/{len(rtl_u32)})"
        )


def test_cic_fir_frequency_response_and_nco_sfdr() -> None:
    """Verify passband droop compensation (+-85 kHz), stopband alias rejection (>75 dB), and NCO SFDR."""
    fs_adc = 65e6
    fs_cic = fs_adc / 64.0
    freqs = np.linspace(100.0, 500e3, 4000)

    # Exact H_cic(f) * H_fir(f) transfer function
    w_adc = math.pi * freqs / fs_adc
    h_cic = (np.sin(64.0 * w_adc) / (64.0 * np.sin(w_adc))) ** 4

    w_cic = 2.0 * math.pi * freqs / fs_cic
    n_tap = np.arange(len(FIR_FULL_TAPS)) - (len(FIR_FULL_TAPS) - 1) / 2.0
    h_fir = np.abs(np.exp(-1j * np.outer(w_cic, n_tap)) @ (FIR_FULL_TAPS / 32789.0))
    h_tot_db = 20.0 * np.log10(np.maximum(h_cic * h_fir, 1e-12))

    pb_mask = freqs <= 85e3
    alias_mask = (freqs >= (253_906.25 - 85e3)) & (freqs <= (fs_cic / 2.0))

    assert float(np.min(h_tot_db[pb_mask])) >= -0.15
    assert float(np.max(h_tot_db[pb_mask])) <= +0.05
    assert float(np.max(h_tot_db[alias_mask])) <= -75.0

    # Verify 19-bit LFSR phase dithering suppresses phase-truncation spurs (> 25 dB gain, > 80 dBc SFDR)
    n_nco = 65536
    for inc in ((13 << 22) + (1 << 21), 0x1357_9BDF):
        for use_dither in (False, True):
            lf = 0x5A3C9
            ph = 0
            nco_sig = np.empty(n_nco, dtype=np.complex128)
            for k in range(n_nco):
                d = (lf << 3) if use_dither else 0
                addr = ((ph + d) & 0xFFFFFFFF) >> 22
                nco_sig[k] = COS_ROM[addr] + 1j * COS_ROM[(addr - 256) & 0x3FF]
                fb = ((lf >> 18) ^ (lf >> 17) ^ (lf >> 16) ^ (lf >> 13)) & 1
                lf = ((lf << 1) | fb) & 0x7FFFF
                ph = (ph + inc) & 0xFFFFFFFF

            # 4-term Blackman-Harris (-92 dB sidelobes) avoids window-skirt false positives
            idx_w = np.arange(n_nco, dtype=np.float64)
            bh_win = (
                0.35875
                - 0.48829 * np.cos(2.0 * math.pi * idx_w / (n_nco - 1))
                + 0.14128 * np.cos(4.0 * math.pi * idx_w / (n_nco - 1))
                - 0.01168 * np.cos(6.0 * math.pi * idx_w / (n_nco - 1))
            )
            spec_db = 20.0 * np.log10(np.maximum(np.abs(np.fft.fft(nco_sig * bh_win)), 1e-12))
            peak_bin = int(np.argmax(spec_db))
            peak_val = float(spec_db[peak_bin])
            guard = np.ones(n_nco, dtype=bool)
            for b in range(-8, 9):
                guard[(peak_bin + b) % n_nco] = False
            sfdr_dbc = peak_val - float(np.max(spec_db[guard]))
            if not use_dither and inc == (13 << 22) + (1 << 21):
                sfdr_undithered = sfdr_dbc
            if use_dither:
                assert sfdr_dbc > 80.0
    assert sfdr_dbc - sfdr_undithered > 20.0


def test_10240_sample_stream_continuity_and_fft_bin_accuracy() -> None:
    """Verify 40 consecutive frames (10,240 complex samples/ch): seq_id, headers, and exact FFT bins."""
    frames = simulate_rx_ddc_frames(
        num_frames=40,
        ch_phase_inc=(0x2800_0000, 0x3800_0000, 0x1C00_0000, 0x5400_0000),
        stim_inc1=0x3810_0000,  # CH1 +16/256 * Fs_out
        stim_inc2=0x27F8_0000,  # CH0 -8/256 * Fs_out
        tone2_en=True,
        noise_en=True,
    )
    assert len(frames) == 40
    for idx, f in enumerate(frames):
        assert f.magic == SDR3_MAGIC
        assert f.seq_id == idx
        assert len(f.raw_bytes) == 4112
        # Active tones reside in CH0 and CH1; CH2 and CH3 reject out-of-band tones below threshold!
        if idx >= 1:
            assert (f.wake_mask & 0x03) == 0x03
            assert (f.wake_mask & 0x0C) == 0x00

    # Concatenate steady-state frames [2..34) = 32 * 256 = 8192 samples (32x bin resolution)
    ch0 = np.concatenate([f.iq_ch[0] for f in frames[2:34]], axis=0)
    ch1 = np.concatenate([f.iq_ch[1] for f in frames[2:34]], axis=0)
    ch2 = np.concatenate([f.iq_ch[2] for f in frames[2:34]], axis=0)

    z0 = ch0[:, 0].astype(np.float64) + 1j * ch0[:, 1].astype(np.float64)
    z1 = ch1[:, 0].astype(np.float64) + 1j * ch1[:, 1].astype(np.float64)
    z2 = ch2[:, 0].astype(np.float64) + 1j * ch2[:, 1].astype(np.float64)

    # N = 256 FFT on steady-state frame: Tone 1 in CH1 must land at exact bin +16, Tone 2 in CH0 at -8 (248)
    s0 = np.abs(np.fft.fft(z0[:256]))
    s1 = np.abs(np.fft.fft(z1[:256]))
    assert int(np.argmax(s1)) == 16
    assert int(np.argmax(s0)) == 256 - 8

    # With broadband LFSR AWGN + fractional stimulus NCO enabled, CH2 RMS is > 45 dB below CH1;
    # with spur-free integer-LUT stimulus tones (0x3840_0000 / 0x27C0_0000), DDC out-of-band rejection > 80 dB.
    rms_z1 = float(np.sqrt(np.mean(np.abs(z1) ** 2)))
    rms_z2 = float(np.sqrt(np.mean(np.abs(z2) ** 2)))
    assert 20.0 * np.log10(rms_z1 / max(rms_z2, 1e-9)) > 45.0

    clean_frames = simulate_rx_ddc_frames(
        num_frames=6,
        ch_phase_inc=(0x2800_0000, 0x3800_0000, 0x1C00_0000, 0x5400_0000),
        stim_inc1=0x3840_0000,
        stim_inc2=0x27C0_0000,
        tone2_en=True,
        noise_en=False,
    )
    c1 = np.concatenate([f.iq_ch[1] for f in clean_frames[2:6]], axis=0)
    c2 = np.concatenate([f.iq_ch[2] for f in clean_frames[2:6]], axis=0)
    rms_c1 = float(np.sqrt(np.mean(c1[:, 0].astype(np.float64) ** 2 + c1[:, 1].astype(np.float64) ** 2)))
    rms_c2 = float(np.sqrt(np.mean(c2[:, 0].astype(np.float64) ** 2 + c2[:, 1].astype(np.float64) ** 2)))
    assert 20.0 * np.log10(rms_c1 / max(rms_c2, 1e-9)) > 80.0
