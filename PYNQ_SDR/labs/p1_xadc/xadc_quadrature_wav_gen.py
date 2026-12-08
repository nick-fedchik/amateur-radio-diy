#!/usr/bin/env python3
"""Generate 16-bit PCM quadrature stereo WAV test tones (L=cos, R=sin) for #5 (XADC Lab)."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import wave

import numpy as np

DEFAULT_FREQS_HZ = (2000.0, 5000.0, 10000.0, 20000.0)


def synthesize_quadrature_pcm16(
    freq_hz: float,
    sample_rate_hz: int = 96000,
    duration_s: float = 2.0,
    amp_dbfs: float = -1.0,
    conjugate: bool = False,
    fade_ms: float = 0.0,
) -> np.ndarray:
    """Return interleaved int16 array of shape (N, 2) with L=cos(2*pi*f*t), R=+-sin(2*pi*f*t)."""
    if freq_hz <= 0.0 or freq_hz >= 0.5 * sample_rate_hz:
        raise ValueError(f"Frequency {freq_hz} Hz violates Nyquist for Fs={sample_rate_hz} Hz")
    if amp_dbfs > 0.0:
        raise ValueError("amp_dbfs must be <= 0.0 dBFS to avoid clipping")

    num_samples = int(round(duration_s * sample_rate_hz))
    scale = (10.0 ** (amp_dbfs / 20.0)) * 32767.0
    t = np.arange(num_samples, dtype=np.float64) / float(sample_rate_hz)
    phase = 2.0 * math.pi * freq_hz * t

    env = np.ones(num_samples, dtype=np.float64)
    n_fade = min(int(round(fade_ms * 1.0e-3 * sample_rate_hz)), num_samples // 4)
    if n_fade > 1:
        ramp = 0.5 * (1.0 - np.cos(math.pi * np.arange(n_fade, dtype=np.float64) / float(n_fade - 1)))
        env[:n_fade] = ramp
        env[-n_fade:] = ramp[::-1]

    q_sign = -1.0 if conjugate else 1.0
    i_ch = np.rint(scale * env * np.cos(phase)).clip(-32767, 32767).astype(np.int16)
    q_ch = np.rint(scale * env * q_sign * np.sin(phase)).clip(-32767, 32767).astype(np.int16)
    return np.column_stack((i_ch, q_ch))


def synthesize_isolation_pcm16(
    channel: str,
    freq_hz: float = 1000.0,
    sample_rate_hz: int = 96000,
    duration_s: float = 5.0,
    amp_dbfs: float = -1.0,
) -> np.ndarray:
    """Return single-channel-active stereo int16 array (L-only or R-only) for TRS cable check (#9)."""
    num_samples = int(round(duration_s * sample_rate_hz))
    scale = (10.0 ** (amp_dbfs / 20.0)) * 32767.0
    t = np.arange(num_samples, dtype=np.float64) / float(sample_rate_hz)
    tone = np.rint(scale * np.sin(2.0 * math.pi * freq_hz * t)).clip(-32767, 32767).astype(np.int16)
    zeros = np.zeros_like(tone)
    if channel == "left":
        return np.column_stack((tone, zeros))
    if channel == "right":
        return np.column_stack((zeros, tone))
    raise ValueError("channel must be 'left' or 'right'")


def write_stereo_wav(path: Path, stereo_pcm16: np.ndarray, sample_rate_hz: int) -> None:
    if stereo_pcm16.ndim != 2 or stereo_pcm16.shape[1] != 2 or stereo_pcm16.dtype != np.int16:
        raise ValueError("Expected int16 array of shape (N, 2)")
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(2)
        wf.setsampwidth(2)
        wf.setframerate(sample_rate_hz)
        wf.writeframes(np.ascontiguousarray(stereo_pcm16).tobytes())


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, default=Path("wav_stimuli"))
    parser.add_argument(
        "--fs",
        type=int,
        nargs="+",
        default=[96000],
        help="One or more audio sample rates in Hz (e.g. --fs 48000 96000)",
    )
    parser.add_argument("--duration", type=float, default=5.0, help="Seconds per tone (default: 5.0)")
    parser.add_argument("--amp-dbfs", type=float, default=-1.0, help="Peak level in dBFS (default: -1.0)")
    parser.add_argument("--fade-ms", type=float, default=10.0, help="Click-free raised-cosine fade in ms")
    parser.add_argument(
        "--freqs",
        type=float,
        nargs="+",
        default=list(DEFAULT_FREQS_HZ),
        help="Test frequencies in Hz",
    )
    args = parser.parse_args()

    for fs in args.fs:
        for f_hz in args.freqs:
            pcm = synthesize_quadrature_pcm16(
                f_hz, fs, args.duration, args.amp_dbfs, conjugate=False, fade_ms=args.fade_ms
            )
            out_path = args.out_dir / f"iq_quad_{int(round(f_hz))}Hz_{fs}sps.wav"
            write_stereo_wav(out_path, pcm, fs)
            print(f"[WAV-GEN] Wrote {out_path} ({pcm.shape[0]} stereo frames, {args.amp_dbfs:.1f} dBFS)")

        neg = synthesize_quadrature_pcm16(
            10000.0, fs, args.duration, args.amp_dbfs, conjugate=True, fade_ms=args.fade_ms
        )
        neg_path = args.out_dir / f"iq_neg_10000Hz_{fs}sps.wav"
        write_stereo_wav(neg_path, neg, fs)
        print(f"[WAV-GEN] Wrote {neg_path} (conjugate -10 kHz polarity check)")

        for ch in ("left", "right"):
            iso = synthesize_isolation_pcm16(ch, 1000.0, fs, args.duration, args.amp_dbfs)
            iso_path = args.out_dir / f"trs_check_{ch}_only_1000Hz_{fs}sps.wav"
            write_stereo_wav(iso_path, iso, fs)
            print(f"[WAV-GEN] Wrote {iso_path} (TRS 3.5mm isolation tone)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
