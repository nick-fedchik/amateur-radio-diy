#!/usr/bin/env python3
"""RP2040 LogicTracer VCD Signal-Integrity & TXS0108E One-Shot Oscillation Checker (#3)."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import re

TIMESCALE_NS = {
    "s": 1e9,
    "ms": 1e6,
    "us": 1e3,
    "ns": 1.0,
    "ps": 1e-3,
    "fs": 1e-6,
}


@dataclass(frozen=True)
class SignalReport:
    name: str
    rising_edges: int
    falling_edges: int
    min_pulse_ns: float
    bounce_clusters: int
    runt_glitches: int
    unknown_states: int
    monotonic_clean: bool


def parse_vcd_transitions(vcd_text: str) -> tuple[float, dict[str, list[tuple[float, str]]]]:
    """Parse scalar 1-bit VCD signal transitions into hierarchical (time_ns, '0'|'1'|'x'|'z') lists."""
    ts_match = re.search(r"\$timescale\s+(\d+)\s*(fs|ps|ns|us|ms|s)\s+\$end", vcd_text)
    unit_ns = float(ts_match.group(1)) * TIMESCALE_NS[ts_match.group(2)] if ts_match else 1.0

    scope_stack: list[str] = []
    sym_to_names: dict[str, list[str]] = {}
    traces: dict[str, list[tuple[float, str]]] = {}

    cur_t_ns = 0.0
    in_defs = True

    for raw_line in vcd_text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        if in_defs:
            if line.startswith("$scope"):
                parts = line.split()
                if len(parts) >= 3:
                    scope_stack.append(parts[2])
            elif line.startswith("$upscope"):
                if scope_stack:
                    scope_stack.pop()
            elif line.startswith("$var"):
                m = re.match(r"\$var\s+\w+\s+1\s+(\S+)\s+(\S+)(?:\s+\[\d+\])?\s+\$end", line)
                if m:
                    sym, ref = m.group(1), m.group(2)
                    full_name = ".".join([*scope_stack, ref]) if len(scope_stack) > 1 else ref
                    if full_name in traces:
                        full_name = f"{full_name}@{sym}"
                    traces[full_name] = []
                    sym_to_names.setdefault(sym, []).append(full_name)
            elif line.startswith("$enddefinitions"):
                in_defs = False
            continue
        if line.startswith("$"):
            continue
        if line.startswith("#"):
            cur_t_ns = float(int(line[1:])) * unit_ns
            continue
        if line[0] in "01xXzZ":
            val = line[0].lower()
            sym = line[1:].strip()
            for name in sym_to_names.get(sym, ()):
                hist = traces[name]
                if not hist or hist[-1][1] != val:
                    hist.append((cur_t_ns, val))

    return unit_ns, traces


def analyze_signal_monotonicity(
    name: str,
    events: list[tuple[float, str]],
    min_valid_pulse_ns: float = 60.0,
    settle_guard_ns: float = 400.0,
) -> SignalReport:
    rising = 0
    falling = 0
    unknown = 0
    runt_glitches = 0
    bounce_clusters = 0
    min_pulse = float("inf")

    seen_valid_logic = False
    valid_events: list[tuple[float, str]] = []
    for t_ns, val in events:
        if val not in ("0", "1"):
            # Leading $dumpvars x/z before first driven logic level is normal initialization
            if seen_valid_logic:
                unknown += 1
            continue
        seen_valid_logic = True
        if not valid_events or valid_events[-1][1] != val:
            valid_events.append((t_ns, val))

    edge_times: list[float] = []
    for idx in range(1, len(valid_events)):
        t_ns, val = valid_events[idx]
        prev_t, prev_val = valid_events[idx - 1]
        if prev_val == "0" and val == "1":
            rising += 1
            edge_times.append(t_ns)
        elif prev_val == "1" and val == "0":
            falling += 1
            edge_times.append(t_ns)
        if idx >= 2:
            width_ns = t_ns - prev_t
            if width_ns < min_pulse:
                min_pulse = width_ns
            if width_ns < min_valid_pulse_ns:
                runt_glitches += 1

    # Detect TXS0108E one-shot oscillation: >= 3 transitions inside settle_guard_ns
    # with at least one sub-pulse interval (< min_valid_pulse_ns).
    i = 0
    while i + 2 < len(edge_times):
        dt01 = edge_times[i + 1] - edge_times[i]
        dt12 = edge_times[i + 2] - edge_times[i + 1]
        if (edge_times[i + 2] - edge_times[i]) < settle_guard_ns and (
            dt01 < min_valid_pulse_ns or dt12 < min_valid_pulse_ns
        ):
            bounce_clusters += 1
            end_win = edge_times[i] + settle_guard_ns
            while i < len(edge_times) and edge_times[i] <= end_win:
                i += 1
        else:
            i += 1

    if min_pulse == float("inf"):
        min_pulse = 0.0

    clean = (
        (rising + falling) > 0
        and unknown == 0
        and runt_glitches == 0
        and bounce_clusters == 0
    )
    return SignalReport(
        name=name,
        rising_edges=rising,
        falling_edges=falling,
        min_pulse_ns=min_pulse,
        bounce_clusters=bounce_clusters,
        runt_glitches=runt_glitches,
        unknown_states=unknown,
        monotonic_clean=clean,
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("vcd_file", type=Path, help="RP2040 LogicTracer VCD capture")
    parser.add_argument("--min-pulse-ns", type=float, default=60.0)
    parser.add_argument("--settle-guard-ns", type=float, default=400.0)
    args = parser.parse_args()

    _, traces = parse_vcd_transitions(args.vcd_file.read_text(encoding="utf-8"))
    all_ok = True
    print("| Signal | Rising | Falling | Min Pulse (ns) | Glitches | Bounce Clusters | Verdict |")
    print("|---|---:|---:|---:|---:|---:|---|")
    for sig, evs in sorted(traces.items()):
        rep = analyze_signal_monotonicity(sig, evs, args.min_pulse_ns, args.settle_guard_ns)
        all_ok = all_ok and rep.monotonic_clean
        print(
            f"| {rep.name} | {rep.rising_edges} | {rep.falling_edges} | {rep.min_pulse_ns:.1f} | "
            f"{rep.runt_glitches} | {rep.bounce_clusters} | {'PASS' if rep.monotonic_clean else 'FAIL'} |"
        )
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
