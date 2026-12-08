"""Pytest verification suite for #3 (PYNQ_SDR/labs/p3_sync/)."""

from __future__ import annotations

from pathlib import Path
import subprocess

from vcd_signal_integrity import analyze_signal_monotonicity, parse_vcd_transitions

LAB_DIR = Path(__file__).resolve().parent


def test_clean_damped_200mhz_vcd_passes() -> None:
    """200 MHz (5 ns) LogicTracer VCD with 220 Ohm series-damped monotonic strobes."""
    vcd = """$timescale 5 ns $end
$scope module logictracer $end
$var wire 1 ! pps_1v8 $end
$var wire 1 " wake_irq_1v8 $end
$upscope $end
$enddefinitions $end
$dumpvars
x!
z"
$end
#0
0!
0"
#200
1!
#200200
0!
#400000
1"
#400025
0"
#400060
1"
#400085
0"
"""
    unit_ns, traces = parse_vcd_transitions(vcd)
    assert unit_ns == 5.0

    pps_rep = analyze_signal_monotonicity("pps_1v8", traces["pps_1v8"])
    wake_rep = analyze_signal_monotonicity("wake_irq_1v8", traces["wake_irq_1v8"])

    assert pps_rep.monotonic_clean
    assert pps_rep.unknown_states == 0
    assert pps_rep.rising_edges == 1 and pps_rep.falling_edges == 1
    assert wake_rep.monotonic_clean
    assert wake_rep.unknown_states == 0
    assert wake_rep.min_pulse_ns == 125.0  # Two valid 125 ns pulses 175 ns apart must NOT false-trigger bounce


def test_undamped_txs0108e_oneshot_oscillation_detected() -> None:
    """Undamped capacitive cable load triggers TXS0108E one-shot 15 ns ringing chatter."""
    vcd = """$timescale 5 ns $end
$scope module logictracer $end
$var wire 1 ! wake_irq_1v8 $end
$upscope $end
$enddefinitions $end
#0
0!
#100
1!
#103
0!
#106
1!
#109
0!
#112
1!
#140
0!
"""
    _, traces = parse_vcd_transitions(vcd)
    rep = analyze_signal_monotonicity("wake_irq_1v8", traces["wake_irq_1v8"])
    assert not rep.monotonic_clean
    assert rep.runt_glitches >= 3
    assert rep.bounce_clusters >= 1


def test_c11_orin_wake_irq_latency_logger_10k_events(tmp_path: Path) -> None:
    bin_path = tmp_path / "orin_wake_irq_latency"
    subprocess.run(
        [
            "gcc",
            "-std=c11",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-pedantic",
            "-fsanitize=address,undefined",
            "-pthread",
            str(LAB_DIR / "orin_wake_irq_latency.c"),
            "-o",
            str(bin_path),
        ],
        check=True,
    )
    proc = subprocess.run(
        [str(bin_path), "--self-test", "10000"],
        check=True,
        capture_output=True,
        text=True,
    )
    assert "Captured events : 10000 (kernel line_seqno drops: 0, clock skews: 0)" in proc.stdout
    assert "Median (p50)" in proc.stdout
    assert "p99.9" in proc.stdout
