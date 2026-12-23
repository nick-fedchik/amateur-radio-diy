#!/usr/bin/env python3
"""Compare every PYNQ_SDR schematic netlist with the reviewed connections in expected_nets.json.

ERC, DRC and schematic parity accept a wire that accidentally touches a foreign passive pin,
because the board then faithfully repeats the same mistake. This check catches such shorts.

Usage: netcheck11.py checks all boards; netcheck11.py --print <board> prints the current nets.
"""

from __future__ import annotations

import json
import os
import pathlib
import re
import subprocess
import sys
import tempfile
from typing import List

THIS_DIR = pathlib.Path(__file__).resolve().parent
EXPECTED = THIS_DIR / "expected_nets.json"
KICAD_CLI = os.environ.get("KICAD11_CLI", str(pathlib.Path.home() / ".local/bin/kicad11-cli"))


def read_nets(sch_path: pathlib.Path) -> List[str]:
    """Return sorted nets such as "R1.2 R2.1", skipping single-pin nets."""
    with tempfile.TemporaryDirectory() as tmp:
        out = pathlib.Path(tmp) / "board.net"
        subprocess.run(
            [KICAD_CLI, "sch", "export", "netlist", "-o", str(out), str(sch_path)],
            check=True,
            capture_output=True,
        )
        text = out.read_text(encoding="utf-8")
    nets = []
    for chunk in re.split(r"\(net\s", text[text.index("(nets") :])[1:]:
        pins = sorted(f"{ref}.{pin}" for ref, pin in re.findall(r'\(ref "([^"]*)"\)\s*\(pin "([^"]*)"', chunk))
        if len(pins) > 1:
            nets.append(" ".join(pins))
    return sorted(nets)


def check(sch_path: pathlib.Path) -> None:
    expected = set(json.loads(EXPECTED.read_text(encoding="utf-8"))[sch_path.stem])
    actual = set(read_nets(sch_path))
    if actual != expected:
        extra = "\n  ".join(sorted(actual - expected))
        missing = "\n  ".join(sorted(expected - actual))
        raise RuntimeError(f"{sch_path.name}: unexpected nets:\n  {extra}\nmissing nets:\n  {missing}")


def main() -> None:
    if sys.argv[1:2] == ["--print"]:
        print("\n".join(read_nets(THIS_DIR / sys.argv[2] / f"{sys.argv[2]}.kicad_sch")))
        return
    for board in json.loads(EXPECTED.read_text(encoding="utf-8")):
        check(THIS_DIR / board / f"{board}.kicad_sch")
        print(f"  netlist OK: {board}")


if __name__ == "__main__":
    main()
