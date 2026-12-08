#!/usr/bin/env python3
"""Train and evaluate the compact 6-class 1D-ResNet AMC model for PYNQ_SDR Part 3.

Classes (matching DOU Part 3 Section 4.2):
  0: CW        - Unmodulated continuous-wave carrier
  1: AM        - Double-sideband amplitude modulation (m in [0.50, 0.88])
  2: NFM       - Narrowband FM (constant envelope, peak dev 3.5..11.5 kHz)
  3: QPSK      - Root-raised-cosine QPSK (alpha=0.35, sps=8, ~31.7 kBaud)
  4: FHSS      - Fast frequency-hopping spread spectrum (3..4 sub-hops / frame)
  5: LFM       - Linear frequency-modulated radar chirp (sweep 30..90 kHz / frame)

Input tensor shape: [B, 2, 256] (coarse-peak-centered, RMS-normalized I/Q frame
at Fs = 253.90625 kSPS, T_frame = 1.008 ms).
Exports folded Conv+BN FP32 weights to `amc_resnet1d_6cls_weights.npz` for
zero-dependency native TensorRT 10.3 FP16 engine construction on Jetson AGX Orin.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from scipy import signal
import torch
import torch.nn as nn
import torch.nn.functional as F

FS_HZ = 65.0e6 / 256.0  # 253,906.25 SPS exact PYNQ-Z1 DDC channel rate
N_SAMPLES = 256
CLASS_NAMES = ("CW", "AM", "NFM", "QPSK", "FHSS", "LFM")


def _rrc_taps(num_taps: int, sps: int, alpha: float) -> np.ndarray:
    t = (np.arange(num_taps, dtype=np.float64) - (num_taps - 1) / 2.0) / float(sps)
    h = np.zeros_like(t)
    for idx, ti in enumerate(t):
        if abs(ti) < 1e-12:
            h[idx] = 1.0 - alpha + (4.0 * alpha / np.pi)
        elif abs(abs(ti) - 1.0 / (4.0 * alpha)) < 1e-9:
            h[idx] = (alpha / np.sqrt(2.0)) * (
                (1.0 + 2.0 / np.pi) * np.sin(np.pi / (4.0 * alpha))
                + (1.0 - 2.0 / np.pi) * np.cos(np.pi / (4.0 * alpha))
            )
        else:
            num = np.sin(np.pi * ti * (1.0 - alpha)) + 4.0 * alpha * ti * np.cos(
                np.pi * ti * (1.0 + alpha)
            )
            den = np.pi * ti * (1.0 - (4.0 * alpha * ti) ** 2)
            h[idx] = num / den
    h /= np.sqrt(np.sum(h**2))
    return h


RRC_H = _rrc_taps(num_taps=49, sps=8, alpha=0.35)


def synthesize_iq_frame(cls_id: int, snr_db: float, rng: np.random.Generator) -> np.ndarray:
    """Synthesize a realistic 256-sample DDC baseband burst and apply coarse CFAR centering."""
    n = np.arange(N_SAMPLES, dtype=np.float64)
    t = n / FS_HZ
    phi0 = rng.uniform(0.0, 2.0 * np.pi)
    f_carrier = rng.uniform(-75.0e3, 75.0e3)

    if cls_id == 0:  # CW
        bb = np.ones(N_SAMPLES, dtype=np.complex128) * np.exp(1j * phi0)
    elif cls_id == 1:  # AM (multi-tone or single-tone voice-band DSB-LC)
        m_depth = rng.uniform(0.50, 0.88)
        f_m1 = rng.uniform(1.8e3, 7.5e3)
        f_m2 = rng.uniform(2.5e3, 9.0e3)
        w2 = rng.uniform(0.0, 0.45)
        mod = np.cos(2.0 * np.pi * f_m1 * t + rng.uniform(0, 2 * np.pi)) + w2 * np.cos(
            2.0 * np.pi * f_m2 * t + rng.uniform(0, 2 * np.pi)
        )
        mod /= np.max(np.abs(mod)) + 1e-12
        bb = (1.0 + m_depth * mod) * np.exp(1j * phi0)
    elif cls_id == 2:  # NFM (constant envelope, smooth continuous audio phase modulation)
        f_dev = rng.uniform(3.5e3, 11.5e3)
        f_m = rng.uniform(1.8e3, 5.8e3)
        inst_freq = f_dev * np.cos(2.0 * np.pi * f_m * t + rng.uniform(0, 2 * np.pi))
        phase = phi0 + 2.0 * np.pi * np.cumsum(inst_freq) / FS_HZ
        bb = np.exp(1j * phase)
    elif cls_id == 3:  # QPSK (RRC pulse-shaped, sps=8 -> 32 symbols/frame)
        sps = 8
        n_sym = (N_SAMPLES // sps) + 12
        bits = rng.integers(0, 4, size=n_sym)
        const = np.exp(1j * (np.pi / 4.0 + (np.pi / 2.0) * bits))
        up = np.zeros(n_sym * sps, dtype=np.complex128)
        up[::sps] = const
        shaped = signal.lfilter(RRC_H, [1.0], up)
        start = 6 * sps + rng.integers(0, sps)
        bb = shaped[start : start + N_SAMPLES] * np.exp(1j * phi0)
    elif cls_id == 4:  # FHSS (3..4 discrete frequency hops within the 256-sample frame)
        n_hops = int(rng.integers(3, 5))
        freqs = rng.choice(np.linspace(-78e3, 78e3, 16), size=n_hops, replace=False)
        # Ensure genuine wide jumps (>= 25 kHz) between consecutive hops
        for h_i in range(1, n_hops):
            if abs(freqs[h_i] - freqs[h_i - 1]) < 25.0e3:
                freqs[h_i] = -freqs[h_i - 1] + rng.uniform(-8e3, 8e3)
        inst_f = np.empty(N_SAMPLES, dtype=np.float64)
        edges = np.linspace(0, N_SAMPLES, n_hops + 1, dtype=int)
        for h_i in range(n_hops):
            inst_f[edges[h_i] : edges[h_i + 1]] = freqs[h_i]
        phase = phi0 + 2.0 * np.pi * np.cumsum(inst_f) / FS_HZ
        bb = np.exp(1j * phase)
        f_carrier = 0.0  # Hops already span the DDC passband
    elif cls_id == 5:  # LFM radar chirp (linear sweep across 30..90 kHz)
        bw = rng.uniform(30.0e3, 90.0e3) * rng.choice((-1.0, 1.0))
        f0 = rng.uniform(-30.0e3, 30.0e3)
        k_rate = bw / (N_SAMPLES / FS_HZ)
        phase = phi0 + 2.0 * np.pi * (f0 * t + 0.5 * k_rate * (t**2))
        bb = np.exp(1j * phase)
        f_carrier = 0.0
    else:
        raise ValueError(f"Unknown class {cls_id}")

    # Apply random carrier offset inside DDC passband
    sig = bb * np.exp(1j * 2.0 * np.pi * f_carrier * t)
    sig_pwr = float(np.mean(np.abs(sig) ** 2))
    noise_pwr = sig_pwr * (10.0 ** (-snr_db / 10.0))
    noise = np.sqrt(noise_pwr / 2.0) * (
        rng.standard_normal(N_SAMPLES) + 1j * rng.standard_normal(N_SAMPLES)
    )
    rx = sig + noise

    # Single-frame coarse-CFAR peak estimator (periodic 256->512 Blackman-Harris FFT peak bin;
    # on live streaming frames the GPU uses the contiguous [prev | cur] 512-sample window)
    win = signal.windows.blackmanharris(512, sym=False)
    padded = np.zeros(512, dtype=np.complex128)
    padded[:N_SAMPLES] = rx * win[:N_SAMPLES]
    padded[N_SAMPLES:] = rx * win[N_SAMPLES:]
    spec = np.fft.fftshift(np.fft.fft(padded))
    peak_bin = int(np.argmax(np.abs(spec) ** 2))
    f_coarse_norm = (peak_bin - 256) / 512.0

    centered = rx * np.exp(-1j * 2.0 * np.pi * f_coarse_norm * n)
    rms = np.sqrt(np.mean(np.abs(centered) ** 2) + 1e-12)
    centered /= rms

    out = np.empty((2, N_SAMPLES), dtype=np.float32)
    out[0] = centered.real.astype(np.float32)
    out[1] = centered.imag.astype(np.float32)
    return out


def generate_dataset(
    samples_per_class: int, snr_range: tuple[float, float], seed: int
) -> tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    total = samples_per_class * len(CLASS_NAMES)
    x = np.empty((total, 2, N_SAMPLES), dtype=np.float32)
    y = np.empty(total, dtype=np.int64)
    idx = 0
    for cls_id in range(len(CLASS_NAMES)):
        for _ in range(samples_per_class):
            snr = float(rng.uniform(snr_range[0], snr_range[1]))
            x[idx] = synthesize_iq_frame(cls_id, snr, rng)
            y[idx] = cls_id
            idx += 1
    perm = rng.permutation(total)
    return x[perm], y[perm]


class ResBlock1D(nn.Module):
    def __init__(self, c_in: int, c_out: int, kernel_size: int, stride: int) -> None:
        super().__init__()
        pad = kernel_size // 2
        self.conv1 = nn.Conv1d(c_in, c_out, kernel_size, stride=stride, padding=pad, bias=False)
        self.bn1 = nn.BatchNorm1d(c_out)
        self.conv2 = nn.Conv1d(c_out, c_out, kernel_size, stride=1, padding=pad, bias=False)
        self.bn2 = nn.BatchNorm1d(c_out)
        if stride != 1 or c_in != c_out:
            self.proj = nn.Sequential(
                nn.Conv1d(c_in, c_out, kernel_size=1, stride=stride, bias=False),
                nn.BatchNorm1d(c_out),
            )
        else:
            self.proj = None

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        identity = self.proj(x) if self.proj is not None else x
        out = F.relu(self.bn1(self.conv1(x)))
        out = self.bn2(self.conv2(out))
        return F.relu(out + identity)


class AMCResNet1D(nn.Module):
    """Compact 1D-ResNet mapping [B, 2, 256] -> [B, 6] for TensorRT FP16 execution."""

    def __init__(self, num_classes: int = 6) -> None:
        super().__init__()
        self.stem_conv = nn.Conv1d(2, 32, kernel_size=7, stride=1, padding=3, bias=False)
        self.stem_bn = nn.BatchNorm1d(32)
        self.b1 = ResBlock1D(32, 48, kernel_size=5, stride=2)   # 256 -> 128
        self.b2 = ResBlock1D(48, 64, kernel_size=5, stride=2)   # 128 -> 64
        self.b3 = ResBlock1D(64, 128, kernel_size=3, stride=2)  # 64  -> 32
        # Concatenate GlobalAvgPool(128) + GlobalMaxPool(128) -> 256 features
        self.fc1 = nn.Linear(256, 64)
        self.fc2 = nn.Linear(64, num_classes)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        h = F.relu(self.stem_bn(self.stem_conv(x)))
        h = self.b1(h)
        h = self.b2(h)
        h = self.b3(h)
        gap = h.mean(dim=-1)
        gmp = h.amax(dim=-1)
        feat = torch.cat([gap, gmp], dim=1)
        feat = F.relu(self.fc1(feat))
        return self.fc2(feat)


def fold_conv_bn(conv: nn.Conv1d, bn: nn.BatchNorm1d) -> tuple[np.ndarray, np.ndarray]:
    w = conv.weight.detach().cpu().numpy().astype(np.float64)
    gamma = bn.weight.detach().cpu().numpy().astype(np.float64)
    beta = bn.bias.detach().cpu().numpy().astype(np.float64)
    mean = bn.running_mean.detach().cpu().numpy().astype(np.float64)
    var = bn.running_var.detach().cpu().numpy().astype(np.float64)
    scale = gamma / np.sqrt(var + bn.eps)
    w_fold = (w * scale[:, None, None]).astype(np.float32)
    b_fold = (beta - mean * scale).astype(np.float32)
    return w_fold, b_fold


def export_folded_weights(model: AMCResNet1D, out_path: Path) -> None:
    model.eval()
    arrays: dict[str, np.ndarray] = {}
    arrays["stem_w"], arrays["stem_b"] = fold_conv_bn(model.stem_conv, model.stem_bn)
    for name, blk in (("b1", model.b1), ("b2", model.b2), ("b3", model.b3)):
        arrays[f"{name}_c1_w"], arrays[f"{name}_c1_b"] = fold_conv_bn(blk.conv1, blk.bn1)
        arrays[f"{name}_c2_w"], arrays[f"{name}_c2_b"] = fold_conv_bn(blk.conv2, blk.bn2)
        assert blk.proj is not None
        arrays[f"{name}_p_w"], arrays[f"{name}_p_b"] = fold_conv_bn(blk.proj[0], blk.proj[1])
    arrays["fc1_w"] = model.fc1.weight.detach().cpu().numpy().astype(np.float32)
    arrays["fc1_b"] = model.fc1.bias.detach().cpu().numpy().astype(np.float32)
    arrays["fc2_w"] = model.fc2.weight.detach().cpu().numpy().astype(np.float32)
    arrays["fc2_b"] = model.fc2.bias.detach().cpu().numpy().astype(np.float32)
    np.savez_compressed(out_path, **arrays)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--out",
        type=Path,
        default=Path(__file__).resolve().parent / "amc_resnet1d_6cls_weights.npz",
    )
    ap.add_argument("--epochs", type=int, default=28)
    args = ap.parse_args()
    if args.epochs < 1:
        raise SystemExit("ERROR: --epochs must be >= 1")

    torch.set_num_threads(2)
    torch.manual_seed(20260417)
    np.random.seed(20260417)

    print("[AMC-TRAIN] Synthesizing 6-class I/Q training set (SNR 8..20 dB)...")
    x_train, y_train = generate_dataset(samples_per_class=1600, snr_range=(8.0, 20.0), seed=101)
    x_test, y_test = generate_dataset(samples_per_class=100, snr_range=(12.0, 12.0), seed=202)

    model = AMCResNet1D(num_classes=len(CLASS_NAMES))
    opt = torch.optim.AdamW(model.parameters(), lr=2.5e-3, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=args.epochs)

    ds = torch.utils.data.TensorDataset(torch.from_numpy(x_train), torch.from_numpy(y_train))
    loader = torch.utils.data.DataLoader(ds, batch_size=128, shuffle=True)

    for ep in range(1, args.epochs + 1):
        model.train()
        loss_sum = 0.0
        for xb, yb in loader:
            opt.zero_grad()
            logits = model(xb)
            loss = F.cross_entropy(logits, yb)
            loss.backward()
            opt.step()
            loss_sum += float(loss.item()) * len(yb)
        sched.step()
        if ep in (1, 10, 20, args.epochs):
            model.eval()
            with torch.no_grad():
                pred = model(torch.from_numpy(x_test)).argmax(dim=1).numpy()
            acc = 100.0 * float(np.mean(pred == y_test))
            print(
                f"  Epoch {ep:2d}/{args.epochs}: loss={loss_sum / len(x_train):.4f} "
                f"| SNR=12 dB test acc={acc:.2f}% ({int(np.sum(pred == y_test))}/{len(y_test)})"
            )

    model.eval()
    with torch.no_grad():
        preds = model(torch.from_numpy(x_test)).argmax(dim=1).numpy()

    conf = np.zeros((6, 6), dtype=int)
    for yt, yp in zip(y_test, preds):
        conf[yt, yp] += 1
    overall = 100.0 * float(np.trace(conf)) / float(np.sum(conf))
    print("\n=== 6-Class 1D-ResNet Confusion Matrix @ SNR = 12.0 dB (600 bursts) ===")
    header = "True \\ Pred | " + " ".join(f"{c:>5s}" for c in CLASS_NAMES)
    print(header)
    print("-" * len(header))
    for i, cname in enumerate(CLASS_NAMES):
        row_str = " ".join(f"{conf[i, j]:5d}" for j in range(6))
        print(f"{cname:>11s} | {row_str}")
    print(f"Overall Accuracy @ 12 dB SNR: {overall:.2f}%")

    export_folded_weights(model, args.out)
    # Save the 600-sample SNR=12 dB validation set in both NPZ and C11 raw binary ("AMC6") formats
    eval_path = args.out.with_name("amc_eval_12db_600.npz")
    eval_bin_path = args.out.with_name("amc_eval_12db_600.bin")
    np.savez_compressed(eval_path, x=x_test.astype(np.float16), y=y_test.astype(np.int32))
    with eval_bin_path.open("wb") as bf:
        bf.write(np.array([0x414D4336, len(y_test)], dtype="<u4").tobytes())
        bf.write(np.ascontiguousarray(y_test, dtype="<i4").tobytes())
        bf.write(np.ascontiguousarray(x_test.astype(np.float16)).view("<u2").tobytes())
    print(f"[AMC-TRAIN] Saved folded weights -> {args.out} ({args.out.stat().st_size} bytes)")
    print(f"[AMC-TRAIN] Saved FP16 eval set  -> {eval_bin_path} ({eval_bin_path.stat().st_size} bytes)")
    return 0 if overall >= 96.0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
