#!/usr/bin/env python3
"""Build a native TensorRT 10.3 FP16 6-class 1D-ResNet engine on Jetson AGX Orin (`sm_87`).

Reads folded Conv+BN weights from `amc_resnet1d_6cls_weights.npz`, constructs the
exact TensorRT `INetworkDefinition` (`iq_in`: FP16 `[1, 2, 256]` -> `logits`: FP32 `[1, 6]`),
and compiles and serializes `amc_resnet1d_sm87_fp16.engine` with `BuilderFlag.FP16`
(evaluated in C++/CUDA via `./orin_pipeline_bench --trt-engine ... --trt-eval-bin amc_eval_12db_600.bin`).
"""

from __future__ import annotations

import argparse
from pathlib import Path
import numpy as np
import tensorrt as trt


def _add_conv1d(
    net: trt.INetworkDefinition,
    inp: trt.ITensor,
    w_3d: np.ndarray,
    b_1d: np.ndarray,
    stride: int,
    pad: int,
) -> trt.ITensor:
    c_out, c_in, k = w_3d.shape
    w_4d = np.ascontiguousarray(w_3d.reshape(c_out, c_in, 1, k), dtype=np.float32)
    b_vec = np.ascontiguousarray(b_1d.reshape(c_out), dtype=np.float32)
    layer = net.add_convolution_nd(
        inp,
        c_out,
        trt.DimsHW(1, k),
        trt.Weights(w_4d),
        trt.Weights(b_vec),
    )
    layer.stride_nd = trt.DimsHW(1, stride)
    layer.padding_nd = trt.DimsHW(0, pad)
    return layer.get_output(0)


def _add_resblock1d(
    net: trt.INetworkDefinition,
    inp: trt.ITensor,
    weights: dict[str, np.ndarray],
    prefix: str,
    stride: int,
) -> trt.ITensor:
    w1 = weights[f"{prefix}_c1_w"]
    b1 = weights[f"{prefix}_c1_b"]
    w2 = weights[f"{prefix}_c2_w"]
    b2 = weights[f"{prefix}_c2_b"]
    wp = weights[f"{prefix}_p_w"]
    bp = weights[f"{prefix}_p_b"]
    pad = w1.shape[2] // 2

    c1 = _add_conv1d(net, inp, w1, b1, stride=stride, pad=pad)
    r1 = net.add_activation(c1, trt.ActivationType.RELU).get_output(0)
    c2 = _add_conv1d(net, r1, w2, b2, stride=1, pad=pad)
    skip = _add_conv1d(net, inp, wp, bp, stride=stride, pad=0)
    elem = net.add_elementwise(c2, skip, trt.ElementWiseOperation.SUM).get_output(0)
    return net.add_activation(elem, trt.ActivationType.RELU).get_output(0)


def build_engine(npz_path: Path, engine_path: Path, workspace_mb: int = 256) -> list[np.ndarray]:
    data = np.load(npz_path)
    # Keep numpy backing buffers alive until serialization completes!
    keep_alive: list[np.ndarray] = []
    wdict: dict[str, np.ndarray] = {}
    for k in data.files:
        arr = np.ascontiguousarray(data[k], dtype=np.float32)
        keep_alive.append(arr)
        wdict[k] = arr

    logger = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(logger)
    net = builder.create_network(1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))

    inp = net.add_input("iq_in", trt.float16, (1, 2, 256))
    shuf_in = net.add_shuffle(inp)
    shuf_in.reshape_dims = (1, 2, 1, 256)

    stem = _add_conv1d(net, shuf_in.get_output(0), wdict["stem_w"], wdict["stem_b"], stride=1, pad=3)
    h = net.add_activation(stem, trt.ActivationType.RELU).get_output(0)

    h = _add_resblock1d(net, h, wdict, "b1", stride=2)
    h = _add_resblock1d(net, h, wdict, "b2", stride=2)
    h = _add_resblock1d(net, h, wdict, "b3", stride=2)

    reduce_axes = (1 << 2) | (1 << 3)
    gap = net.add_reduce(h, trt.ReduceOperation.AVG, reduce_axes, True).get_output(0)
    gmp = net.add_reduce(h, trt.ReduceOperation.MAX, reduce_axes, True).get_output(0)
    cat = net.add_concatenation([gap, gmp])
    cat.axis = 1

    fc1_w = np.ascontiguousarray(wdict["fc1_w"].reshape(64, 256, 1, 1), dtype=np.float32)
    fc1_b = np.ascontiguousarray(wdict["fc1_b"].reshape(64), dtype=np.float32)
    keep_alive.extend([fc1_w, fc1_b])
    fc1 = net.add_convolution_nd(
        cat.get_output(0), 64, trt.DimsHW(1, 1), trt.Weights(fc1_w), trt.Weights(fc1_b)
    ).get_output(0)
    fc1_act = net.add_activation(fc1, trt.ActivationType.RELU).get_output(0)

    fc2_w = np.ascontiguousarray(wdict["fc2_w"].reshape(6, 64, 1, 1), dtype=np.float32)
    fc2_b = np.ascontiguousarray(wdict["fc2_b"].reshape(6), dtype=np.float32)
    keep_alive.extend([fc2_w, fc2_b])
    fc2 = net.add_convolution_nd(
        fc1_act, 6, trt.DimsHW(1, 1), trt.Weights(fc2_w), trt.Weights(fc2_b)
    ).get_output(0)

    shuf_out = net.add_shuffle(fc2)
    shuf_out.reshape_dims = (1, 6)
    logits = shuf_out.get_output(0)
    logits.name = "logits"
    net.mark_output(logits)
    logits.dtype = trt.float32

    cfg = builder.create_builder_config()
    cfg.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, workspace_mb << 20)
    cfg.set_flag(trt.BuilderFlag.FP16)

    serialized = builder.build_serialized_network(net, cfg)
    if serialized is None:
        raise RuntimeError("TensorRT failed to serialize FP16 1D-ResNet engine")

    blob = bytes(serialized)
    engine_path.write_bytes(blob)
    print(f"[TRT-BUILD] Built TensorRT {trt.__version__} FP16 engine -> {engine_path} ({len(blob)} bytes)")
    return keep_alive


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--weights",
        type=Path,
        default=Path(__file__).resolve().parent / "amc_resnet1d_6cls_weights.npz",
    )
    ap.add_argument(
        "--out",
        type=Path,
        default=Path(__file__).resolve().parent / "amc_resnet1d_sm87_fp16.engine",
    )
    args = ap.parse_args()
    build_engine(args.weights, args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
