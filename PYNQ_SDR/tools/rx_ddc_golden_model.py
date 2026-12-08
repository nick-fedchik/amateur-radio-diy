#!/usr/bin/env python3
"""Cycle-accurate & bit-exact fixed-point golden model for PYNQ_SDR #1 (rx_ddc_udp).

Matches the exact RTL register pipeline of:
  - rx_ddc_stim_gen_65m.v (2x NCO + 12-bit LFSR 0xACE -> offset binary)
  - rx_ddc_udp_axi_top.v  (mux_adc_ob register stage)
  - ddc_nco_dither.v      (32-bit NCO + 19-bit LFSR dither + DSP48E1 AREG/MREG/PREG)
  - ddc_cic_decim64.v     (4-stage 42-bit Hogenauer CIC, R=64, M=1)
  - ddc_fir_decim4.v      (47-tap symmetric inverse-sinc^4 FIR, ÷4, Q1.15 saturation)
  - ptp_ns_counter_65m.v  (exact 15 + 5/13 ns modulo-13 hardware timebase)
  - iq_udp_axis_framer.v  (0x53445233 16B header + 256x4 interleaved {Q16, I16} payload)
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass

import numpy as np

SDR3_MAGIC = 0x53445233
CH_SEEDS = (0x5A3C9, 0x3C95A, 0x1F2E3, 0x71B4D)
FIR_HALF_COEFS = np.array(
    [
        2, 10, 25, 43, 50, 24, -44, -137, -204, -172, 0, 277,
        525, 558, 235, -415, -1133, -1485, -1036, 414, 2674, 5161, 7099, 7831,
    ],
    dtype=np.int64,
)
FIR_FULL_TAPS = np.concatenate([FIR_HALF_COEFS, FIR_HALF_COEFS[-2::-1]])


def build_cos_rom_1024x12() -> np.ndarray:
    k = np.arange(1024, dtype=np.float64)
    return np.floor(2047.0 * np.cos(2.0 * math.pi * k / 1024.0) + 0.5).astype(np.int64)


COS_ROM = build_cos_rom_1024x12()


def _s42(x: np.ndarray | int) -> np.ndarray | int:
    mask = (1 << 42) - 1
    sign = 1 << 41
    u = x & mask
    return np.where(u >= sign, u - (1 << 42), u) if isinstance(u, np.ndarray) else (u - (1 << 42) if u >= sign else u)


@dataclass
class SDR3Frame:
    magic: int
    seq_id: int
    ch_enable: int
    wake_mask: int
    ptp_timestamp_ns: int
    iq_ch: np.ndarray  # shape (4, 256, 2) int16: [ch, sample, (I, Q)]
    raw_bytes: bytes


def simulate_rx_ddc_frames(
    num_frames: int,
    ch_phase_inc: tuple[int, int, int, int],
    stim_inc1: int,
    stim_inc2: int,
    tone2_en: bool = True,
    noise_en: bool = True,
    pwr_thresh: int = 1200,
    ch_enable: int = 0x0F,
    lfsr12_seed: int = 0xACE,
) -> list[SDR3Frame]:
    """Simulate exact cycle-accurate output of rx_ddc_udp_axi_top from sync_rst release."""
    # Each output sample requires 256 clocks; add 128 margin clocks for pipeline flush.
    total_decim_samples = num_frames * 256
    n_clks = total_decim_samples * 256 + 128

    # 1. Vectorized rx_ddc_stim_gen_65m + mux_adc_ob cycle-accurate trace
    # Precompute 12-bit maximal-length LFSR (period = 4095) once and tile to n_clks
    lfsr12_period = np.empty(4095, dtype=np.int64)
    lf12 = lfsr12_seed & 0xFFF
    for idx12 in range(4095):
        lfsr12_period[idx12] = lf12 - 4096 if (lf12 & 0x800) else lf12
        fb12 = ((lf12 >> 11) ^ (lf12 >> 10) ^ (lf12 >> 9) ^ (lf12 >> 3)) & 1
        lf12 = ((lf12 << 1) | fb12) & 0xFFF

    t_idx = np.arange(n_clks, dtype=np.uint64)
    ph1_arr = (t_idx * (stim_inc1 & 0xFFFFFFFF)) & 0xFFFFFFFF
    ph2_arr = (t_idx * (stim_inc2 & 0xFFFFFFFF)) & 0xFFFFFFFF

    # Before edge t: tone1_r = COS_ROM[0] for t == 0 else COS_ROM[ph1_arr[t-1] >> 22]
    tone1_r_arr = np.empty(n_clks, dtype=np.int64)
    tone2_r_arr = np.empty(n_clks, dtype=np.int64)
    tone1_r_arr[0] = int(COS_ROM[0])
    tone2_r_arr[0] = int(COS_ROM[0])
    tone1_r_arr[1:] = COS_ROM[(ph1_arr[:-1] >> 22).astype(np.int64)]
    tone2_r_arr[1:] = COS_ROM[(ph2_arr[:-1] >> 22).astype(np.int64)]

    # noise_r is 0 at t == 0, and signed(lfsr12[t-1]) for t >= 1; t2_en_r/ns_en_r are False at t == 0
    noise_r_arr = np.zeros(n_clks, dtype=np.int64)
    noise_r_arr[1:] = lfsr12_period[(np.arange(n_clks - 1)) % 4095]

    t1_sc_arr = tone1_r_arr >> 1
    t2_sc_arr = np.zeros(n_clks, dtype=np.int64)
    if tone2_en:
        t2_sc_arr[1:] = tone2_r_arr[1:] >> 2
    ns_sc_arr = np.zeros(n_clks, dtype=np.int64)
    if noise_en:
        ns_sc_arr[1:] = noise_r_arr[1:] >> 5

    stim_sat = np.clip(t1_sc_arr + t2_sc_arr + ns_sc_arr, -2048, 2047)
    stim_ob_after = (stim_sat & 0xFFF) ^ 0x800

    # stim_adc_ob is 2048 before t=0, stim_ob_after[t-1] before edge t>=1;
    # mux_adc_ob is 2048 before t=0,1, and stim_ob_after[t-2] before edge t>=2!
    mux_trace = np.full(n_clks, 2048, dtype=np.int64)
    mux_trace[2:] = stim_ob_after[:-2]

    # Convert mux_trace offset-binary to signed 12-bit: adc_s1 after edge t = signed(mux_trace[t])
    adc_signed = ((mux_trace ^ 0x800) & 0xFFF).astype(np.int64)
    adc_signed = np.where(adc_signed >= 2048, adc_signed - 4096, adc_signed)

    # Precompute single 19-bit maximal-length LFSR period (2^19 - 1 = 524,287) using LFSR jump table
    lfsr19_period = np.empty(524287, dtype=np.uint64)
    lf19 = CH_SEEDS[0] & 0x7FFFF
    seed_pos: dict[int, int] = {}
    for idx19 in range(524287):
        lfsr19_period[idx19] = lf19
        if lf19 in CH_SEEDS:
            seed_pos[lf19] = idx19
        fb19 = ((lf19 >> 18) ^ (lf19 >> 17) ^ (lf19 >> 16) ^ (lf19 >> 13)) & 1
        lf19 = ((lf19 << 1) | fb19) & 0x7FFFF

    # 2. Vectorized 4-channel DDC pipeline
    ch_out_words = np.zeros((4, total_decim_samples), dtype=np.uint32)
    ch_out_i16 = np.zeros((4, total_decim_samples), dtype=np.int16)
    ch_out_q16 = np.zeros((4, total_decim_samples), dtype=np.int16)
    mask42 = np.uint64((1 << 42) - 1)

    def _cic4_decim64_vec(x_s64: np.ndarray) -> np.ndarray:
        xu = (x_s64.astype(np.int64) & int(mask42)).astype(np.uint64)
        i0 = np.cumsum(xu, dtype=np.uint64) & mask42
        i1 = np.empty_like(i0); i1[0] = 0; i1[1:] = np.cumsum(i0[:-1], dtype=np.uint64) & mask42
        i2 = np.empty_like(i0); i2[0] = 0; i2[1:] = np.cumsum(i1[:-1], dtype=np.uint64) & mask42
        i3 = np.empty_like(i0); i3[0] = 0; i3[1:] = np.cumsum(i2[:-1], dtype=np.uint64) & mask42
        v = i3[63::64][:-1]
        for _ in range(4):
            prev = np.empty_like(v); prev[0] = 0; prev[1:] = v[:-1]
            v = (v - prev) & mask42
        vs = _s42(v.astype(np.int64))
        return (vs >> 24) + ((vs >> 23) & 1)

    for ch in range(4):
        inc = ch_phase_inc[ch] & 0xFFFFFFFF
        seed = CH_SEEDS[ch] & 0x7FFFF

        phase_arr = (t_idx * inc) & 0xFFFFFFFF
        start_idx = seed_pos[seed]
        lfsr_arr = lfsr19_period[(start_idx + np.arange(n_clks)) % 524287]

        dith = (phase_arr + (lfsr_arr << 3)) & 0xFFFFFFFF
        lut_addr = (dith >> 22).astype(np.int64)
        lo_cos_after_t = COS_ROM[lut_addr]
        lo_sin_after_t = COS_ROM[(lut_addr - 256) & 0x3FF]

        mix_i_in = np.zeros(n_clks, dtype=np.int64)
        mix_q_in = np.zeros(n_clks, dtype=np.int64)

        adc_aligned = adc_signed[: n_clks - 5]
        cos_aligned = lo_cos_after_t[1 : n_clks - 4]
        nsin_aligned = -lo_sin_after_t[1 : n_clks - 4]

        prod_i = adc_aligned * cos_aligned
        prod_q = adc_aligned * nsin_aligned
        mix_i_in[5:] = (prod_i >> 5) + ((prod_i >> 4) & 1)
        mix_q_in[5:] = (prod_q >> 5) + ((prod_q >> 4) & 1)

        cic_out_i = _cic4_decim64_vec(mix_i_in)
        cic_out_q = _cic4_decim64_vec(mix_q_in)

        # Vectorized 47-tap FIR decimator ÷4
        pad_i = np.concatenate([np.zeros(46, dtype=np.int64), cic_out_i])
        pad_q = np.concatenate([np.zeros(46, dtype=np.int64), cic_out_q])
        full_i = np.convolve(pad_i, FIR_FULL_TAPS, mode="valid")
        full_q = np.convolve(pad_q, FIR_FULL_TAPS, mode="valid")

        acc_i = full_i[3 : 3 + 4 * total_decim_samples : 4]
        acc_q = full_q[3 : 3 + 4 * total_decim_samples : 4]
        rnd_i = (acc_i >> 16) + ((acc_i >> 15) & 1)
        rnd_q = (acc_q >> 16) + ((acc_q >> 15) & 1)
        si_arr = np.clip(rnd_i, -32768, 32767).astype(np.int16)
        sq_arr = np.clip(rnd_q, -32768, 32767).astype(np.int16)

        ch_out_i16[ch] = si_arr
        ch_out_q16[ch] = sq_arr
        ch_out_words[ch] = ((sq_arr.astype(np.uint32) & 0xFFFF) << 16) | (
            si_arr.astype(np.uint32) & 0xFFFF
        )

    # 5. Exact PTP timestamp at iq_stb for sample s_idx:
    # Let's trace exact clock index when iq_stb=1 is seen by iq_udp_axis_framer!
    #   - cic_cnt == 63 at edge t0 = 63 + 64*m -> cic_stb=1 during cycle 64 + 64*m
    #   - comb_pipe_v[0..3] takes 4 edges (64..67), out_valid=1 set at edge 68 + 64*m (seen at edge 69 + 64*m)
    #   - At edge 69 + 64*m (m = 3 + 4*s_idx = 12 + 16*s_idx -> edge 69 + 192 + 256*s_idx = 261 + 256*s_idx? Wait: 3*64 = 192, 69+192 = 261!):
    #     mac_run <= 1, mac_idx <= 0!
    #   - mac_idx = 0..23 runs at edges 262..285 (at edge 285: st0_valid <= 1, st0_last <= 1)
    #   - At edge 286: st1_valid <= 1, st1_last <= 1
    #   - At edge 287: st2_done <= 1
    #   - At edge 288: iq_stb <= 1, iq_word <= {sat_q16, sat_i16}
    #   - At edge 289 + 256*s_idx: iq_udp_axis_framer sees iq_stb == 1 and latches ptp_time_ns!
    #   After K = 289 + 256*s_idx rising edges from core_rst_n=1, ptp_ns_counter_65m has advanced K times:
    #     q, r = divmod(K, 13); ptp_ns = q * 200 + sum_first_r_steps!
    _PTP_REM_TABLE = (0, 15, 30, 46, 61, 77, 92, 107, 123, 138, 154, 169, 184)

    def ptp_after_edges(edges: int) -> int:
        q, r = divmod(edges, 13)
        return q * 200 + _PTP_REM_TABLE[r]

    frames: list[SDR3Frame] = []
    for p in range(num_frames):
        s0 = p * 256
        ptp_ns = ptp_after_edges(289 + 256 * s0)

        wake_mask = 0
        iq_pkt = np.zeros((4, 256, 2), dtype=np.int16)
        payload_words = np.empty(1024, dtype=np.uint32)

        for s in range(256):
            for ch in range(4):
                si = int(ch_out_i16[ch, s0 + s])
                sq = int(ch_out_q16[ch, s0 + s])
                iq_pkt[ch, s, 0] = si
                iq_pkt[ch, s, 1] = sq
                payload_words[s * 4 + ch] = ch_out_words[ch, s0 + s]
                if ((ch_enable >> ch) & 1) and ((abs(si) + abs(sq)) > pwr_thresh):
                    wake_mask |= 1 << ch

        hdr = struct.pack(
            "<IHBBQ",
            SDR3_MAGIC,
            p & 0xFFFF,
            ch_enable & 0xFF,
            wake_mask & 0xFF,
            ptp_ns,
        )
        raw = hdr + payload_words.astype("<u4").tobytes()
        assert len(raw) == 4112
        frames.append(
            SDR3Frame(
                magic=SDR3_MAGIC,
                seq_id=p & 0xFFFF,
                ch_enable=ch_enable & 0xFF,
                wake_mask=wake_mask & 0xFF,
                ptp_timestamp_ns=ptp_ns,
                iq_ch=iq_pkt,
                raw_bytes=raw,
            )
        )
    return frames
