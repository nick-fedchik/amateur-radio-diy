#!/usr/bin/env python3
"""Centralized KiCad 11 symbol, 2.54 mm FR4 perfboard footprint, and 3D VRML library for `PYNQ_SDR` (Parts 1–3).

Targets standard double-sided fiberglass (`склотекстоліт FR4`, 1.6 мм) 2.54 mm perfboards (`SKV230`, `SKV232`, `SKV173`)
and SMD-to-DIP/SIP adapters (`NPN476`, `SKV442`, `SKV484`) from `https://arduino.ua/cat164-maketnie-plati-pod-paiky`,
paired with an off-the-shelf Digilent PYNQ-Z1 board (`https://digilent.com/reference/programmable-logic/pynq-z1/reference-manual`).

Run before building projects:
    /home/mfedchyk/opt/kicad-11/venv/bin/python PYNQ_SDR/schematics/pynqsdr_lib11.py
"""

from __future__ import annotations

import math
import pathlib
import sys
from typing import Dict, List, Optional, Sequence, Tuple

SCHEM_ROOT = pathlib.Path(__file__).resolve().parent
REPO_ROOT = SCHEM_ROOT.parents[1]
sys.path.insert(0, str(REPO_ROOT / "Radio_Circuits" / "schematics"))

from kipy_engine11 import (
    VrmlBuilder,
    det_uuid,
    fp_circle_dual_fab,
    fp_line_dual_fab,
    fp_rect_dual_fab,
    make_box_symbol11,
    tht_pad11,
    write_mod_file11,
    write_sym_lib11,
)

LIBS_DIR = SCHEM_ROOT / "libs"
SYM_PATH = LIBS_DIR / "PYNQSDR.kicad_sym"
PRETTY_DIR = LIBS_DIR / "PYNQSDR.pretty"
SHAPES_DIR = LIBS_DIR / "PYNQSDR.3dshapes"
SHAPES_REL = "${KIPRJMOD}/../libs/PYNQSDR.3dshapes"
NS = "pynqsdr11"

PITCH = 2.54
BENCH_Z = -8.0

# Exact geometries of double-sided fiberglass FR4 2.54 mm perfboards (`arduino.ua` catalog)
PERF_SPECS: Dict[str, Dict] = {
    "SKV230": {
        "fp_name": "Perfboard_SKV230",
        "title": "FR4 Perfboard SKV230 50x70mm (24x18 holes, 2.54mm)",
        "edge": (30.0, 40.0, 100.0, 90.0),   # 70.0 x 50.0 mm
        "origin": (35.79, 43.41),            # hole (col=1, row=1)
        "ncols": 24,
        "nrows": 18,
    },
    "SKV232": {
        "fp_name": "Perfboard_SKV232",
        "title": "FR4 Perfboard SKV232 70x90mm (31x26 holes, 2.54mm)",
        "edge": (30.0, 35.0, 120.0, 105.0),  # 90.0 x 70.0 mm
        "origin": (36.90, 38.25),            # hole (col=1, row=1)
        "ncols": 31,
        "nrows": 26,
    },
    "SKV173": {
        "fp_name": "Perfboard_SKV173",
        "title": "FR4 Perfboard SKV173 80x120mm (42x30 holes, 2.54mm)",
        "edge": (25.0, 30.0, 145.0, 110.0),  # 120.0 x 80.0 mm
        "origin": (32.93, 33.17),            # hole (col=1, row=1)
        "ncols": 42,
        "nrows": 30,
    },
}

# Hardware 3D materials
CLR_GOLD = (0.88, 0.72, 0.22)
CLR_BRASS = (0.80, 0.64, 0.20)
CLR_TIN = (0.78, 0.80, 0.83)
CLR_STEEL = (0.74, 0.77, 0.81)
CLR_HEATSINK = (0.15, 0.16, 0.19)
CLR_IC_BLACK = (0.12, 0.13, 0.15)
CLR_FERRITE = (0.20, 0.21, 0.24)
CLR_COPPER = (0.80, 0.44, 0.18)
CLR_PCB_GREEN = (0.06, 0.42, 0.22)
CLR_PCB_TEAL = (0.05, 0.36, 0.35)
CLR_PCB_BLUE = (0.10, 0.32, 0.60)
CLR_PCB_PURPLE = (0.28, 0.14, 0.50)
CLR_PYNQ_PINK = (0.84, 0.08, 0.38)
CLR_ORIN_DARK = (0.17, 0.19, 0.22)
CLR_TERM_GREEN = (0.09, 0.54, 0.26)
CLR_WIMA_RED = (0.82, 0.14, 0.12)
CLR_TOROID_YEL = (0.90, 0.72, 0.10)


def perf_xy(board_code: str, col: int, row: int) -> Tuple[float, float]:
    """Convert 1-based perfboard `(col, row)` into exact PCB `(x_mm, y_mm)` on the 2.54 mm grid."""
    spec = PERF_SPECS[board_code]
    ncols, nrows = spec["ncols"], spec["nrows"]
    if not (1 <= col <= ncols):
        raise ValueError(f"{board_code}: col {col} out of range 1..{ncols}")
    if not (1 <= row <= nrows):
        raise ValueError(f"{board_code}: row {row} out of range 1..{nrows}")
    ox, oy = spec["origin"]
    return (round(ox + (col - 1) * PITCH, 4), round(oy + (row - 1) * PITCH, 4))


def row_letter(r: int) -> str:
    """Perfboard row label (`1 -> A`, ..., `26 -> Z`, `27 -> AA`, `30 -> AD`)."""
    if 1 <= r <= 26:
        return chr(ord("A") + r - 1)
    return "A" + chr(ord("A") + r - 27)


_VRML_GLYPHS: Dict[str, Sequence[Tuple[float, float, float, float]]] = {
    "0": ((0, 0, 1, 0), (1, 0, 1, 1), (1, 1, 0, 1), (0, 1, 0, 0)),
    "1": ((0.25, 0.78, 0.55, 1.0), (0.55, 1.0, 0.55, 0.0), (0.2, 0.0, 0.9, 0.0)),
    "2": ((0, 0.8, 0.2, 1), (0.2, 1, 0.85, 1), (0.85, 1, 1, 0.75), (1, 0.75, 0, 0), (0, 0, 1, 0)),
    "3": ((0, 1, 1, 1), (1, 1, 0.45, 0.52), (0.45, 0.52, 1, 0.52), (1, 0.52, 1, 0), (1, 0, 0, 0)),
    "4": ((0.8, 0, 0.8, 1), (0.8, 1, 0, 0.35), (0, 0.35, 1, 0.35)),
    "5": ((1, 1, 0, 1), (0, 1, 0, 0.52), (0, 0.52, 1, 0.52), (1, 0.52, 1, 0), (1, 0, 0, 0)),
    "6": ((0.9, 1, 0, 1), (0, 1, 0, 0), (0, 0, 1, 0), (1, 0, 1, 0.5), (1, 0.5, 0, 0.5)),
    "7": ((0, 1, 1, 1), (1, 1, 0.35, 0)),
    "8": ((0, 0, 1, 0), (1, 0, 1, 1), (1, 1, 0, 1), (0, 1, 0, 0), (0, 0.5, 1, 0.5)),
    "9": ((0.1, 0, 1, 0), (1, 0, 1, 1), (1, 1, 0, 1), (0, 1, 0, 0.5), (0, 0.5, 1, 0.5)),
    "-": ((0.15, 0.5, 0.85, 0.5),),
    "A": ((0, 0, 0.5, 1), (0.5, 1, 1, 0), (0.2, 0.38, 0.8, 0.38)),
    "B": ((0, 0, 0, 1), (0, 1, 0.85, 1), (0.85, 1, 0.85, 0.52), (0, 0.52, 0.95, 0.52), (0.95, 0.52, 0.95, 0), (0.95, 0, 0, 0)),
    "C": ((0.95, 0.9, 0.1, 1), (0.1, 1, 0, 0.5), (0, 0.5, 0.1, 0), (0.1, 0, 0.95, 0.1)),
    "D": ((0, 0, 0, 1), (0, 1, 0.75, 1), (0.75, 1, 1, 0.5), (1, 0.5, 0.75, 0), (0.75, 0, 0, 0)),
    "E": ((1, 1, 0, 1), (0, 1, 0, 0), (0, 0.52, 0.8, 0.52), (0, 0, 1, 0)),
    "F": ((1, 1, 0, 1), (0, 1, 0, 0), (0, 0.52, 0.8, 0.52)),
    "G": ((0.95, 0.9, 0, 1), (0, 1, 0, 0), (0, 0, 1, 0), (1, 0, 1, 0.48), (1, 0.48, 0.5, 0.48)),
    "H": ((0, 0, 0, 1), (1, 0, 1, 1), (0, 0.5, 1, 0.5)),
    "I": ((0.2, 1, 0.8, 1), (0.5, 0, 0.5, 1), (0.2, 0, 0.8, 0)),
    "J": ((0.2, 1, 0.9, 1), (0.75, 1, 0.75, 0.1), (0.75, 0.1, 0.2, 0), (0.2, 0, 0, 0.25)),
    "K": ((0, 0, 0, 1), (0.95, 1, 0.1, 0.5), (0.1, 0.5, 0.95, 0)),
    "L": ((0, 1, 0, 0), (0, 0, 0.95, 0)),
    "M": ((0, 0, 0, 1), (0, 1, 0.5, 0.45), (0.5, 0.45, 1, 1), (1, 1, 1, 0)),
    "N": ((0, 0, 0, 1), (0, 1, 1, 0), (1, 0, 1, 1)),
    "O": ((0, 0, 1, 0), (1, 0, 1, 1), (1, 1, 0, 1), (0, 1, 0, 0)),
    "P": ((0, 0, 0, 1), (0, 1, 0.95, 1), (0.95, 1, 0.95, 0.5), (0.95, 0.5, 0, 0.5)),
    "Q": ((0, 0, 1, 0), (1, 0, 1, 1), (1, 1, 0, 1), (0, 1, 0, 0), (0.55, 0.35, 1.05, -0.1)),
    "R": ((0, 0, 0, 1), (0, 1, 0.95, 1), (0.95, 1, 0.95, 0.5), (0.95, 0.5, 0, 0.5), (0.45, 0.5, 1, 0)),
    "S": ((0.95, 1, 0, 1), (0, 1, 0, 0.52), (0, 0.52, 0.95, 0.52), (0.95, 0.52, 0.95, 0), (0.95, 0, 0, 0)),
    "T": ((0, 1, 1, 1), (0.5, 0, 0.5, 1)),
    "U": ((0, 1, 0, 0), (0, 0, 1, 0), (1, 0, 1, 1)),
    "V": ((0, 1, 0.5, 0), (0.5, 0, 1, 1)),
    "W": ((0, 1, 0.25, 0), (0.25, 0, 0.5, 0.55), (0.5, 0.55, 0.75, 0), (0.75, 0, 1, 1)),
    "X": ((0, 0, 1, 1), (0, 1, 1, 0)),
    "Y": ((0, 1, 0.5, 0.5), (1, 1, 0.5, 0.5), (0.5, 0.5, 0.5, 0)),
    "Z": ((0, 1, 1, 1), (1, 1, 0, 0), (0, 0, 1, 0)),
}


def _vrml_draw_label(
    vb: VrmlBuilder,
    text: str,
    cx_vrml: float,
    cy_vrml: float,
    z_top: float,
    char_h: float = 1.05,
    clr: Tuple[float, float, float] = (0.94, 0.95, 0.96),
) -> None:
    char_w = char_h * 0.62
    adv = char_w * 1.32
    stroke_r = max(0.06, char_h * 0.085)
    total_w = len(text) * adv - (adv - char_w)
    x0 = cx_vrml - 0.5 * total_w
    y0 = cy_vrml - 0.5 * char_h
    for idx, ch in enumerate(text.upper()):
        segs = _VRML_GLYPHS.get(ch, ())
        ox = x0 + idx * adv
        for sx1, sy1, sx2, sy2 in segs:
            p1 = (ox + sx1 * char_w, y0 + sy1 * char_h, z_top)
            p2 = (ox + sx2 * char_w, y0 + sy2 * char_h, z_top)
            vb.add_segment(p1, p2, stroke_r, clr, shininess=0.2, cap_spheres=False, n_sides=6)


def _add_pls_pin_3d(vb: VrmlBuilder, vx: float, vy: float) -> None:
    """Standard 2.54 mm PLS pin header post: 2.5 mm black insulator base + tall 0.68 mm square gold post."""
    vb.add_cylinder_z(vx, vy, -1.8, 1.0, 0.30, (0.94, 0.78, 0.20), shininess=0.76)
    vb.add_box(vx, vy, 1.25, 2.5, 2.5, 2.5, CLR_IC_BLACK, shininess=0.25)
    vb.add_box(vx, vy, 5.55, 0.68, 0.68, 6.2, (0.95, 0.79, 0.20), specular=(0.78, 0.68, 0.28), shininess=0.82)
    vb.add_box(vx, vy, 8.78, 0.46, 0.46, 0.28, (0.95, 0.79, 0.20), specular=(0.78, 0.68, 0.28), shininess=0.82)


def _add_standoff_3d(vb: VrmlBuilder, vx: float, vy: float, z_bot: float = BENCH_Z, z_pcb_bot: float = -1.6, z_pcb_top: float = 0.0) -> None:
    """M2.5 brass hex standoff under board + stainless screw head on top."""
    vb.add_cylinder_z(vx, vy, z_bot, z_pcb_bot, 2.35, CLR_BRASS, shininess=0.62, n_sides=6)
    vb.add_cylinder_z(vx, vy, z_pcb_top, z_pcb_top + 1.35, 2.15, CLR_STEEL, shininess=0.72, n_sides=12)


# ---------------------------------------------------------------------------
# 1. Symbols (`PYNQSDR.kicad_sym` — all pins strictly on 2.54 mm multiples)
# ---------------------------------------------------------------------------


def _pls_header_symbol(name: str, count: int, side: str, default_fp: str) -> str:
    if count % 2 == 1:
        half = count // 2
        offs = [(half - i) * PITCH for i in range(count)]
    else:
        half = count // 2
        offs = ([(half - i) * PITCH for i in range(half)] + [-(i + 1) * PITCH for i in range(half)])
    pins = [(str(i + 1), f"P{i + 1}", "passive", side, offs[i]) for i in range(count)]
    return make_box_symbol11(name, "J", 7.62, max(10.16, (count + 1) * PITCH), pins, default_fp)


def build_symbols() -> None:
    syms: List[str] = []

    # Perimeter RF & Power connectors
    syms.append(make_box_symbol11("SMA_50R", "J", 10.16, 10.16, [("1", "SIG", "passive", "R", 2.54), ("2", "GND", "passive", "R", -2.54)], "PYNQSDR:SMA_Perim_L"))
    syms.append(make_box_symbol11("Term_KF301_2P", "J", 10.16, 10.16, [("1", "VIN", "passive", "R", 2.54), ("2", "GND", "passive", "R", -2.54)], "PYNQSDR:KF301_2Pin_V"))

    # 2.54 mm PLS pin headers (connecting perfboard to off-board PYNQ-Z1 / Orin / RP2040)
    syms.append(_pls_header_symbol("Header_PLS_4_L", 4, "L", "PYNQSDR:PLS_1x04_V"))
    syms.append(_pls_header_symbol("Header_PLS_5_L", 5, "L", "PYNQSDR:PLS_1x05_H"))
    syms.append(_pls_header_symbol("Header_PLS_6_R", 6, "R", "PYNQSDR:PLS_1x06_V"))
    syms.append(_pls_header_symbol("Header_PLS_6_L", 6, "L", "PYNQSDR:PLS_1x06_V"))
    syms.append(_pls_header_symbol("Header_PLS_7_L", 7, "L", "PYNQSDR:PLS_1x07_V"))
    syms.append(_pls_header_symbol("Header_PLS_8_L", 8, "L", "PYNQSDR:PLS_1x08_V"))
    syms.append(_pls_header_symbol("Header_PLS_8_R", 8, "R", "PYNQSDR:PLS_1x08_V"))
    syms.append(_pls_header_symbol("Header_PLS_9_L", 9, "L", "PYNQSDR:PLS_1x09_V"))

    # RF transformers & shielded IF filter
    syms.append(
        make_box_symbol11(
            "Balun_FT37_43",
            "T",
            15.24,
            10.16,
            [
                ("1", "PRI+", "passive", "L", 2.54),
                ("2", "PRI-", "passive", "L", -2.54),
                ("4", "SEC+", "passive", "R", 2.54),
                ("3", "SEC-", "passive", "R", -2.54),
            ],
            "PYNQSDR:Balun_FT37_43_4Pin",
        )
    )
    syms.append(
        make_box_symbol11(
            "BPF_78MHz_Can",
            "FL",
            15.24,
            10.16,
            [
                ("1", "IN", "passive", "L", 2.54),
                ("2", "GND1", "passive", "L", -2.54),
                ("3", "OUT", "passive", "R", 2.54),
                ("4", "GND2", "passive", "R", -2.54),
            ],
            "PYNQSDR:BPF_78MHz_Can_4Pin",
        )
    )

    # SMD-to-DIP/SIP Adapters (`arduino.ua`: NPN476, SKV484, SKV442)
    syms.append(
        make_box_symbol11(
            "LT3042_NPN476",
            "U",
            15.24,
            15.24,
            [
                ("1", "IN", "power_in", "L", 5.08),
                ("2", "EN", "input", "L", 0.0),
                ("3", "SET", "passive", "L", -5.08),
                ("4", "OUT", "power_out", "R", 5.08),
                ("5", "GND", "power_in", "R", -5.08),
            ],
            "PYNQSDR:Adapter_NPN476_LT3042",
        )
    )
    syms.append(
        make_box_symbol11(
            "SPF5189Z_SKV484",
            "U",
            15.24,
            15.24,
            [
                ("1", "RFIN", "input", "L", 2.54),
                ("2", "GND", "power_in", "B", 0.0),
                ("3", "RFOUT", "passive", "R", 2.54),
            ],
            "PYNQSDR:Adapter_SKV484_SPF5189Z",
        )
    )
    syms.append(
        make_box_symbol11(
            "RF_BPF_SIP3",
            "FL",
            10.16,
            10.16,
            [
                ("1", "IN", "passive", "L", 2.54),
                ("2", "GND", "passive", "B", 0.0),
                ("3", "OUT", "passive", "R", 2.54),
            ],
            "PYNQSDR:Module_RF_BPF_SIP3",
        )
    )
    syms.append(
        make_box_symbol11(
            "RF_Gain_SIP4",
            "U",
            12.70,
            10.16,
            [
                ("1", "IN", "input", "L", 2.54),
                ("2", "GND", "power_in", "L", -2.54),
                ("3", "OUT", "passive", "R", 2.54),
                ("4", "+9V", "power_in", "R", -2.54),
            ],
            "PYNQSDR:Module_RF_Gain_SIP4",
        )
    )
    syms.append(
        make_box_symbol11(
            "ADE25MH_NPN476",
            "U",
            15.24,
            15.24,
            [
                ("1", "RF", "passive", "L", 2.54),
                ("2", "LO", "passive", "L", -2.54),
                ("3", "IF", "passive", "R", 2.54),
                ("4", "GND", "power_in", "R", -2.54),
            ],
            "PYNQSDR:Adapter_NPN476_ADE25MH",
        )
    )
    syms.append(
        make_box_symbol11(
            "TXS0108E_SKV442",
            "U",
            25.40,
            25.40,
            [
                ("1", "VCCB_3V3", "power_in", "L", 10.16),
                ("2", "B1_WAKE", "bidirectional", "L", 5.08),
                ("3", "B2_1PPS", "bidirectional", "L", 2.54),
                ("4", "B3_UDP", "bidirectional", "L", -2.54),
                ("5", "B4_CFAR", "bidirectional", "L", -5.08),
                ("6", "GND", "power_in", "L", -10.16),
                ("7", "VCCA_1V8", "power_in", "R", 10.16),
                ("8", "A1_WAKE", "bidirectional", "R", 5.08),
                ("9", "A2_1PPS", "bidirectional", "R", 2.54),
                ("10", "A3_UDP", "bidirectional", "R", -2.54),
                ("11", "A4_CFAR", "bidirectional", "R", -5.08),
                ("12", "OE", "input", "R", -10.16),
            ],
            "PYNQSDR:Adapter_SKV442_TXS0108E",
        )
    )

    # COTS Breakout Modules on 2.54 mm headers
    syms.append(
        make_box_symbol11(
            "AD9226_Module",
            "U",
            25.40,
            25.40,
            [
                ("1", "+5V_ANA", "power_in", "L", 10.16),
                ("2", "+3V3_IO", "power_in", "L", 5.08),
                ("3", "RFIN", "input", "L", 0.0),
                ("4", "CLK_65M", "input", "L", -5.08),
                ("5", "AGND", "power_in", "L", -10.16),
                ("6", "D7_0", "output", "R", 7.62),
                ("7", "D11_8", "output", "R", 2.54),
                ("8", "OTR", "output", "R", -2.54),
                ("9", "DGND", "power_in", "R", -10.16),
            ],
            "PYNQSDR:Module_AD9226_9Pin",
        )
    )
    syms.append(
        make_box_symbol11(
            "AD9708_Module",
            "U",
            20.32,
            20.32,
            [
                ("1", "+5V_ANA", "power_in", "R", 7.62),
                ("2", "DB7_0", "input", "R", 2.54),
                ("3", "CLK_65M", "input", "R", -2.54),
                ("4", "AGND", "power_in", "R", -7.62),
                ("5", "IOUT_50R", "output", "L", 2.54),
            ],
            "PYNQSDR:Module_AD9708_5Pin",
        )
    )
    syms.append(
        make_box_symbol11(
            "Si5351A_Breakout",
            "U",
            20.32,
            20.32,
            [
                ("1", "VDD_3V3", "power_in", "L", 7.62),
                ("2", "SCL", "input", "L", 2.54),
                ("3", "SDA", "bidirectional", "L", -2.54),
                ("4", "GND", "power_in", "L", -7.62),
                ("5", "CLK0_65M", "output", "R", 2.54),
            ],
            "PYNQSDR:Module_Si5351A_5Pin",
        )
    )
    syms.append(
        make_box_symbol11(
            "ADF4351_Module",
            "U",
            20.32,
            25.40,
            [
                ("1", "VDD_3V3", "power_in", "L", 10.16),
                ("2", "SPI_CLK", "input", "L", 5.08),
                ("3", "SPI_DAT", "input", "L", 0.0),
                ("4", "SPI_LE", "input", "L", -5.08),
                ("5", "GND", "power_in", "L", -10.16),
                ("6", "RFOUT_A", "output", "R", 5.08),
                ("7", "MUX_LD", "output", "R", -5.08),
            ],
            "PYNQSDR:Module_ADF4351_7Pin",
        )
    )

    # Off-board standalone boards (`exclude_board=True` on schematics)
    syms.append(
        make_box_symbol11(
            "Digilent_PYNQ_Z1_XADC",
            "U",
            25.40,
            15.24,
            [
                ("1", "J4_3V3", "passive", "L", 5.08),
                ("2", "A0_VAUX1P", "input", "L", 2.54),
                ("3", "A1_VAUX9P", "input", "L", -2.54),
                ("4", "J3_AGND", "power_in", "L", -5.08),
            ],
            "",
        )
    )
    syms.append(
        make_box_symbol11(
            "Digilent_PYNQ_Z1_AD9226",
            "U",
            25.40,
            25.40,
            [
                ("1", "J4_3V3", "passive", "L", 10.16),
                ("2", "JB_D7_0", "input", "L", 7.62),
                ("3", "JA_D11_8", "input", "L", 5.08),
                ("4", "JA7_OTR", "input", "L", 2.54),
                ("5", "JA6_ODDR", "output", "L", 0.0),
                ("6", "JA4_MRCC", "input", "L", -2.54),
                ("7", "CK_SCL", "output", "L", -5.08),
                ("8", "CK_SDA", "bidirectional", "L", -7.62),
                ("9", "GND", "power_in", "L", -10.16),
            ],
            "",
        )
    )
    syms.append(
        make_box_symbol11(
            "Digilent_PYNQ_Z1_VNA",
            "U",
            25.40,
            33.02,
            [
                ("1", "J4_3V3", "passive", "L", 12.70),
                ("2", "JB_D7_0", "input", "L", 10.16),
                ("3", "JA_D11_8", "input", "L", 7.62),
                ("4", "JA7_OTR", "input", "L", 5.08),
                ("5", "JA6_ADC_CLK", "output", "L", 2.54),
                ("6", "JA4_MRCC", "input", "L", 0.0),
                ("7", "CK_IO7_0", "output", "L", -2.54),
                ("8", "IO8_DAC_CLK", "output", "L", -5.08),
                ("9", "CK_SCL", "output", "L", -7.62),
                ("10", "CK_SDA", "bidirectional", "L", -10.16),
                ("11", "GND", "power_in", "L", -12.70),
            ],
            "",
        )
    )
    syms.append(
        make_box_symbol11(
            "Digilent_PYNQ_Z1_UHF",
            "U",
            25.40,
            38.10,
            [
                ("1", "J4_3V3", "passive", "L", 15.24),
                ("2", "JB_D7_0", "input", "L", 12.70),
                ("3", "JA_D11_8", "input", "L", 10.16),
                ("4", "JA7_OTR", "input", "L", 7.62),
                ("5", "JA6_ADC_CLK", "output", "L", 5.08),
                ("6", "JA4_MRCC", "input", "L", 2.54),
                ("7", "CK_SPI_CLK", "output", "L", 0.0),
                ("8", "CK_SPI_DAT", "output", "L", -2.54),
                ("9", "CK_SPI_LE", "output", "L", -5.08),
                ("10", "CK_MUX_LD", "input", "L", -7.62),
                ("11", "CK_SCL", "output", "L", -10.16),
                ("12", "CK_SDA", "bidirectional", "L", -12.70),
                ("13", "GND", "power_in", "L", -15.24),
            ],
            "",
        )
    )
    syms.append(
        make_box_symbol11(
            "Digilent_PYNQ_Z1_SYNC",
            "U",
            25.40,
            30.48,
            [
                ("1", "RJ45_1G_PTP", "bidirectional", "R", 12.70),
                ("2", "J4_3V3", "passive", "R", 7.62),
                ("3", "IO9_WAKE", "output", "R", 5.08),
                ("4", "IO10_1PPS", "output", "R", 2.54),
                ("5", "IO11_UDP", "output", "R", 0.0),
                ("6", "IO12_CFAR", "input", "R", -2.54),
                ("7", "IO8_ENV", "output", "R", -7.62),
                ("8", "IO13_TLAST", "output", "R", -10.16),
                ("9", "GND", "power_in", "R", -12.70),
            ],
            "",
        )
    )
    syms.append(
        make_box_symbol11(
            "Jetson_AGX_Orin_64GB",
            "U",
            25.40,
            30.48,
            [
                # Pin numbers follow the J501 2x5 header J31 (LAN is the eno1 RJ45)
                ("LAN", "eno1_PTP", "bidirectional", "L", 12.70),
                ("8", "+1V8", "passive", "L", 7.62),
                ("7", "GPIO36_WAKE", "input", "L", 5.08),
                ("9", "GPIO12_1PPS", "input", "L", 2.54),
                ("3", "SDA8_UDP", "input", "L", -2.54),
                ("5", "GPIO27_CFAR", "output", "L", -5.08),
                ("10", "GND", "power_in", "L", -12.70),
            ],
            "",
        )
    )
    syms.append(
        make_box_symbol11(
            "RP2040_LogicTracer",
            "U",
            20.32,
            15.24,
            [
                ("1", "GP2_ENV", "input", "L", 5.08),
                ("2", "GP3_TLAST", "input", "L", 2.54),
                ("3", "GP4_UDP", "input", "L", 0.0),
                ("4", "GP5_CFAR", "input", "L", -2.54),
                ("5", "GND", "power_in", "L", -5.08),
            ],
            "",
        )
    )

    write_sym_lib11(SYM_PATH, syms)


# ---------------------------------------------------------------------------
# 2. FR4 2.54 mm Perfboard Shells (`Perfboard_SKV230`, `SKV232`, `SKV173`)
# ---------------------------------------------------------------------------


def _build_perfboard_shells() -> None:
    for code, spec in PERF_SPECS.items():
        fp_name = spec["fp_name"]
        ex1, ey1, ex2, ey2 = spec["edge"]
        ox, oy = spec["origin"]
        ncols, nrows = spec["ncols"], spec["nrows"]

        x_left = round(ex1 - ox, 4)
        x_right = round(ex2 - ox, 4)
        y_top = round(ey1 - oy, 4)
        y_bot = round(ey2 - oy, 4)

        vb = VrmlBuilder()
        gfx: List[str] = []

        # 4 corner M2.5 mounting holes + 3D brass standoffs to lab bench plane `z = BENCH_Z`
        corners_pcb = [
            (x_left + 2.6, y_top + 2.6),
            (x_right - 2.6, y_top + 2.6),
            (x_left + 2.6, y_bot - 2.6),
            (x_right - 2.6, y_bot - 2.6),
        ]
        for idx, (mx, my) in enumerate(corners_pcb):
            _add_standoff_3d(vb, mx, -my)
            gfx.extend(fp_circle_dual_fab(mx, my, 1.5, NS, f"{fp_name}-mh-{idx}", 0.14))

        # Full 2.54 mm plated-through hole matrix on `Eco1.User` (`#B8C4D0` in SVG) + 3D HASL annular rings
        for r in range(1, nrows + 1):
            py = round((r - 1) * PITCH, 4)
            for c in range(1, ncols + 1):
                px = round((c - 1) * PITCH, 4)
                gfx.append(
                    f'\t(fp_circle (center {px:g} {py:g}) (end {px + 0.48:g} {py:g}) '
                    f'(stroke (width 0.08) (type solid)) (fill yes) (layer "Eco1.User") '
                    f'(uuid "{det_uuid(NS, f"{fp_name}-h-{c}-{r}")}"))'
                )
                vb.add_cylinder_z(px, -py, 0.005, 0.032, 0.70, CLR_TIN, shininess=0.55, n_sides=10)
                vb.add_cylinder_z(px, -py, 0.032, 0.045, 0.36, (0.14, 0.16, 0.18), shininess=0.05, n_sides=8)

        # 3D silkscreen border & row/column markers on top of FR4 green mask (`z = 0.045`)
        silk_z = 0.045
        silk_clr = (0.92, 0.94, 0.92)
        for c in range(1, ncols + 1):
            if c == 1 or c % 5 == 0 or c == ncols:
                px = round((c - 1) * PITCH, 4)
                _vrml_draw_label(vb, str(c), px, -(y_top + 1.55), silk_z, char_h=0.92, clr=silk_clr)
                _vrml_draw_label(vb, str(c), px, -(y_bot - 1.55), silk_z, char_h=0.92, clr=silk_clr)
        for r in range(1, nrows + 1):
            if r == 1 or r % 4 == 1 or r == nrows:
                py = round((r - 1) * PITCH, 4)
                _vrml_draw_label(vb, row_letter(r), x_left + 1.85, -py, silk_z, char_h=0.88, clr=silk_clr)
                _vrml_draw_label(vb, row_letter(r), x_right - 1.85, -py, silk_z, char_h=0.88, clr=silk_clr)

        wrl_name = f"{fp_name}_Shell.wrl"
        vb.save(SHAPES_DIR / wrl_name)

        # Outer coordinate rulers on `F.Fab` and mirrored `B.Fab` CLEAR of left-edge SMA barrels (`-12.2 mm`)
        ruler_x_left = min(x_left - 9.2, -17.0)
        ruler_x_right = x_right + 7.2
        ruler_y_top = y_top - 6.4
        ruler_y_bot = y_bot + 6.4

        for c in range(1, ncols + 1):
            px = round((c - 1) * PITCH, 4)
            is_major = (c == 1) or (c % 5 == 0) or (c == ncols)
            tlen = 1.45 if is_major else 0.72
            gfx.extend(fp_line_dual_fab(px, ruler_y_top + 1.4, px, ruler_y_top + 1.4 + tlen, NS, f"{fp_name}-ctT-{c}", 0.13))
            gfx.extend(fp_line_dual_fab(px, ruler_y_bot - 1.4 - tlen, px, ruler_y_bot - 1.4, NS, f"{fp_name}-ctB-{c}", 0.13))
            if is_major:
                for ry in (ruler_y_top, ruler_y_bot):
                    gfx.append(
                        f'\t(fp_text user "{c}" (at {px:g} {ry:g} 0) (layer "F.Fab") '
                        f'(uuid "{det_uuid(NS, f"{fp_name}-cf-{c}-{ry}")}") '
                        f'(effects (font (size 1.05 1.05) (thickness 0.16))))'
                    )
                    gfx.append(
                        f'\t(fp_text user "{c}" (at {px:g} {ry:g} 0) (layer "B.Fab") '
                        f'(uuid "{det_uuid(NS, f"{fp_name}-cb-{c}-{ry}")}") '
                        f'(effects (font (size 1.05 1.05) (thickness 0.16)) (justify mirror)))'
                    )

        for r in range(1, nrows + 1):
            py = round((r - 1) * PITCH, 4)
            is_major = (r == 1) or (r % 2 == 1) or (r == nrows)
            tlen = 1.45 if (r == 1 or r % 5 == 0 or r == nrows) else 0.75
            gfx.extend(fp_line_dual_fab(ruler_x_left + 1.6, py, ruler_x_left + 1.6 + tlen, py, NS, f"{fp_name}-rtL-{r}", 0.13))
            gfx.extend(fp_line_dual_fab(ruler_x_right - 1.6 - tlen, py, ruler_x_right - 1.6, py, NS, f"{fp_name}-rtR-{r}", 0.13))
            if is_major:
                rlbl = row_letter(r)
                for rx in (ruler_x_left, ruler_x_right):
                    gfx.append(
                        f'\t(fp_text user "{rlbl}" (at {rx:g} {py:g} 0) (layer "F.Fab") '
                        f'(uuid "{det_uuid(NS, f"{fp_name}-rf-{r}-{rx}")}") '
                        f'(effects (font (size 1.0 1.0) (thickness 0.15))))'
                    )
                    gfx.append(
                        f'\t(fp_text user "{rlbl}" (at {rx:g} {py:g} 0) (layer "B.Fab") '
                        f'(uuid "{det_uuid(NS, f"{fp_name}-rb-{r}-{rx}")}") '
                        f'(effects (font (size 1.0 1.0) (thickness 0.15)) (justify mirror)))'
                    )

        write_mod_file11(
            PRETTY_DIR,
            fp_name,
            spec["title"],
            pads_sexp=[],
            models_3d=[wrl_name],
            shapes_rel_prefix=SHAPES_REL,
            ns=NS,
            attr="board_only",
            extra_graphics=gfx,
        )


# ---------------------------------------------------------------------------
# 3. 2.54 mm THT Discrete Passives, Toroids, Filters, Adapters & Modules
# ---------------------------------------------------------------------------


def _build_tht_passives() -> None:
    # 1. Precision MFR-25 0.1%/1% Metal-Film Resistors
    for span in (2, 3, 4):
        for vertical in (False, True):
            dx = 0.0 if vertical else round(span * PITCH, 4)
            dy = round(span * PITCH, 4) if vertical else 0.0
            fp_name = f"R_Axial_Span{span}{'V' if vertical else 'H'}"
            vb = VrmlBuilder()
            p2 = (dx, -dy)
            slen = math.hypot(p2[0], p2[1])
            ux, uy = p2[0] / slen, p2[1] / slen
            mx, my = 0.5 * p2[0], 0.5 * p2[1]
            blen = min(3.9, slen * 0.66)
            b1 = (mx - 0.5 * blen * ux, my - 0.5 * blen * uy, 2.5)
            b2 = (mx + 0.5 * blen * ux, my + 0.5 * blen * uy, 2.5)
            vb.add_polyline([(0, 0, -1.8), (0, 0, 2.5), b1], 0.25, CLR_TIN)
            vb.add_polyline([(p2[0], p2[1], -1.8), (p2[0], p2[1], 2.5), b2], 0.25, CLR_TIN)
            vb.add_segment(b1, b2, 0.92, (0.18, 0.54, 0.80), shininess=0.38)
            for frac, bclr in ((0.22, (0.50, 0.24, 0.08)), (0.45, (0.12, 0.12, 0.14)), (0.68, (0.82, 0.12, 0.12))):
                q1 = (b1[0] + (frac - 0.04) * blen * ux, b1[1] + (frac - 0.04) * blen * uy, 2.5)
                q2 = (b1[0] + (frac + 0.04) * blen * ux, b1[1] + (frac + 0.04) * blen * uy, 2.5)
                vb.add_segment(q1, q2, 0.96, bclr, cap_spheres=False)
            vb.save(SHAPES_DIR / f"{fp_name}.wrl")
            gfx = (
                fp_rect_dual_fab(-0.95, 0.18 * dy, 0.95, 0.82 * dy, NS, fp_name)
                if vertical
                else fp_rect_dual_fab(0.18 * dx, -0.95, 0.82 * dx, 0.95, NS, fp_name)
            )
            pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", dx, dy, NS)]
            write_mod_file11(PRETTY_DIR, fp_name, f"Axial metal-film resistor span {span}", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 2. C0G/NP0 & X7R Radial Ceramic Capacitors
    for span in (1, 2):
        for vertical in (False, True):
            dx = 0.0 if vertical else round(span * PITCH, 4)
            dy = round(span * PITCH, 4) if vertical else 0.0
            fp_name = f"C_Disc_Span{span}{'V' if vertical else 'H'}"
            vb = VrmlBuilder()
            vb.add_cylinder_z(0.0, 0.0, -1.8, 2.2, 0.24, CLR_TIN)
            vb.add_cylinder_z(dx, -dy, -1.8, 2.2, 0.24, CLR_TIN)
            cx, cy = 0.5 * dx, -0.5 * dy
            w_x, w_y = (1.7, 3.8) if vertical else (3.8, 1.7)
            vb.add_box(cx, cy, 3.8, w_x, w_y, 3.4, (0.86, 0.60, 0.20), shininess=0.35)
            vb.save(SHAPES_DIR / f"{fp_name}.wrl")
            gfx = fp_rect_dual_fab(0.5 * dx - 0.5 * w_x, 0.5 * dy - 0.5 * w_y, 0.5 * dx + 0.5 * w_x, 0.5 * dy + 0.5 * w_y, NS, fp_name)
            pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", dx, dy, NS)]
            write_mod_file11(PRETTY_DIR, fp_name, f"Radial C0G/X7R ceramic capacitor span {span}", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 3. WIMA MKS2 1.0 uF Film Box Capacitors (`Span2` = 5.08 mm)
    for vertical in (False, True):
        dx = 0.0 if vertical else round(2 * PITCH, 4)
        dy = round(2 * PITCH, 4) if vertical else 0.0
        fp_name = f"C_Film_Span2{'V' if vertical else 'H'}"
        vb = VrmlBuilder()
        vb.add_cylinder_z(0.0, 0.0, -1.8, 1.8, 0.26, CLR_TIN)
        vb.add_cylinder_z(dx, -dy, -1.8, 1.8, 0.26, CLR_TIN)
        cx, cy = 0.5 * dx, -0.5 * dy
        w_x, w_y = (3.5, 7.2) if vertical else (7.2, 3.5)
        vb.add_box(cx, cy, 4.2, w_x, w_y, 6.8, CLR_WIMA_RED, shininess=0.42)
        vb.save(SHAPES_DIR / f"{fp_name}.wrl")
        gfx = fp_rect_dual_fab(0.5 * dx - 0.5 * w_x, 0.5 * dy - 0.5 * w_y, 0.5 * dx + 0.5 * w_x, 0.5 * dy + 0.5 * w_y, NS, fp_name)
        pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", dx, dy, NS)]
        write_mod_file11(PRETTY_DIR, fp_name, "WIMA MKS2 5.08mm box film capacitor", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 4. Radial Electrolytic / Polymer 10 uF Capacitors (`Pin 1 = +` square pad, `Pin 2 = -` circle)
    for span in (1, 2):
        for vertical in (False, True):
            dx = 0.0 if vertical else round(span * PITCH, 4)
            dy = round(span * PITCH, 4) if vertical else 0.0
            fp_name = f"CP_Radial_Span{span}{'V' if vertical else 'H'}"
            vb = VrmlBuilder()
            vb.add_cylinder_z(0.0, 0.0, -1.8, 1.8, 0.26, CLR_TIN)
            vb.add_cylinder_z(dx, -dy, -1.8, 1.8, 0.26, CLR_TIN)
            cx, cy = 0.5 * dx, -0.5 * dy
            vb.add_cylinder_z(cx, cy, 1.4, 9.6, 2.8, (0.14, 0.17, 0.24), shininess=0.45)
            vb.add_cylinder_z(cx, cy, 9.6, 9.8, 2.5, CLR_STEEL, shininess=0.75)
            vb.save(SHAPES_DIR / f"{fp_name}.wrl")
            gfx = fp_circle_dual_fab(0.5 * dx, 0.5 * dy, 2.8, NS, fp_name)
            pads = [tht_pad11("1", 0.0, 0.0, NS, shape="rect"), tht_pad11("2", dx, dy, NS, shape="circle")]
            write_mod_file11(PRETTY_DIR, fp_name, f"Radial polarized capacitor span {span}", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 5. 1N5711 DO-35 Schottky RF Diodes (`Pin 1 = K` square pad, `Pin 2 = A` circle)
    for span in (2, 3):
        for vertical in (False, True):
            dx = 0.0 if vertical else round(span * PITCH, 4)
            dy = round(span * PITCH, 4) if vertical else 0.0
            fp_name = f"D_DO35_Span{span}{'V' if vertical else 'H'}"
            vb = VrmlBuilder()
            p2 = (dx, -dy)
            slen = math.hypot(p2[0], p2[1])
            ux, uy = p2[0] / slen, p2[1] / slen
            mx, my = 0.5 * p2[0], 0.5 * p2[1]
            blen = min(3.5, slen * 0.64)
            b1 = (mx - 0.5 * blen * ux, my - 0.5 * blen * uy, 2.5)
            b2 = (mx + 0.5 * blen * ux, my + 0.5 * blen * uy, 2.5)
            vb.add_polyline([(0, 0, -1.8), (0, 0, 2.5), b1], 0.24, CLR_TIN)
            vb.add_polyline([(p2[0], p2[1], -1.8), (p2[0], p2[1], 2.5), b2], 0.24, CLR_TIN)
            vb.add_segment(b1, b2, 0.85, (0.86, 0.44, 0.14), shininess=0.72, transparency=0.14)
            cband = (b1[0] + 0.24 * blen * ux, b1[1] + 0.24 * blen * uy, 2.5)
            vb.add_segment(b1, cband, 0.90, CLR_IC_BLACK, cap_spheres=False)
            vb.save(SHAPES_DIR / f"{fp_name}.wrl")
            gfx = (
                fp_rect_dual_fab(-0.85, 0.20 * dy, 0.85, 0.80 * dy, NS, fp_name)
                if vertical
                else fp_rect_dual_fab(0.20 * dx, -0.85, 0.80 * dx, 0.85, NS, fp_name)
            )
            pads = [tht_pad11("1", 0.0, 0.0, NS, shape="rect"), tht_pad11("2", dx, dy, NS, shape="circle")]
            write_mod_file11(PRETTY_DIR, fp_name, f"1N5711 DO-35 Schottky diode span {span}", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 6. Axial Ferrite Bead / Molded RF Choke (`L_Axial_Span2H/V`, `Span3H/V`)
    for span in (2, 3):
        for vertical in (False, True):
            dx = 0.0 if vertical else round(span * PITCH, 4)
            dy = round(span * PITCH, 4) if vertical else 0.0
            fp_name = f"L_Axial_Span{span}{'V' if vertical else 'H'}"
            vb = VrmlBuilder()
            p2 = (dx, -dy)
            slen = math.hypot(p2[0], p2[1])
            ux, uy = p2[0] / slen, p2[1] / slen
            mx, my = 0.5 * p2[0], 0.5 * p2[1]
            blen = min(4.2, slen * 0.68)
            b1 = (mx - 0.5 * blen * ux, my - 0.5 * blen * uy, 2.7)
            b2 = (mx + 0.5 * blen * ux, my + 0.5 * blen * uy, 2.7)
            vb.add_polyline([(0, 0, -1.8), (0, 0, 2.7), b1], 0.26, CLR_TIN)
            vb.add_polyline([(p2[0], p2[1], -1.8), (p2[0], p2[1], 2.7), b2], 0.26, CLR_TIN)
            vb.add_segment(b1, b2, 1.15, (0.14, 0.58, 0.36), shininess=0.35)
            vb.save(SHAPES_DIR / f"{fp_name}.wrl")
            gfx = (
                fp_rect_dual_fab(-1.15, 0.18 * dy, 1.15, 0.82 * dy, NS, fp_name)
                if vertical
                else fp_rect_dual_fab(0.18 * dx, -1.15, 0.82 * dx, 1.15, NS, fp_name)
            )
            pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", dx, dy, NS)]
            write_mod_file11(PRETTY_DIR, fp_name, f"Axial RF choke / ferrite bead span {span}", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def _build_rf_magnetics_and_filters() -> None:
    # 1. Micrometals T37-6 Yellow Carbonyl-Iron RF Toroid (`Span3H` and `Span3V`)
    for vertical in (False, True):
        dx = 0.0 if vertical else round(3 * PITCH, 4)
        dy = round(3 * PITCH, 4) if vertical else 0.0
        fp_name = f"L_Toroid_T37_6_{'V' if vertical else 'H'}"
        vb = VrmlBuilder()
        vb.add_cylinder_z(0.0, 0.0, -1.8, 2.2, 0.28, CLR_COPPER)
        vb.add_cylinder_z(dx, -dy, -1.8, 2.2, 0.28, CLR_COPPER)
        cx, cy = 0.5 * dx, -0.5 * dy
        vb.add_torus_z(cx, cy, 3.8, 3.4, 1.35, CLR_TOROID_YEL, shininess=0.36, n_seg=24, n_tube=12)
        for k in range(13):
            ang = (-0.75 + 1.5 * k / 12.0) * math.pi
            ca, sa = math.cos(ang), math.sin(ang)
            pts = [
                (cx + (3.4 + 1.50 * math.cos(2 * math.pi * s / 10)) * ca, cy + (3.4 + 1.50 * math.cos(2 * math.pi * s / 10)) * sa, 3.8 + 1.50 * math.sin(2 * math.pi * s / 10))
                for s in range(11)
            ]
            vb.add_polyline(pts, 0.22, CLR_COPPER, shininess=0.68)
        vb.save(SHAPES_DIR / f"{fp_name}.wrl")
        gfx = fp_circle_dual_fab(0.5 * dx, 0.5 * dy, 4.75, NS, fp_name)
        pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", dx, dy, NS)]
        write_mod_file11(PRETTY_DIR, fp_name, "Amidon T37-6 yellow carbonyl-iron toroid", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 2. Fair-Rite / Amidon FT37-43 1:1 Bifilar Balun (`3x2` hole span: `1=(0,0), 2=(0,5.08), 4=(7.62,0), 3=(7.62,5.08)`)
    fp_bal = "Balun_FT37_43_4Pin"
    bal_pads = [("1", 0.0, 0.0), ("2", 0.0, 2 * PITCH), ("4", 3 * PITCH, 0.0), ("3", 3 * PITCH, 2 * PITCH)]
    vb = VrmlBuilder()
    for _, px, py in bal_pads:
        vb.add_cylinder_z(px, -py, -1.8, 2.4, 0.28, CLR_COPPER)
    cx, cy = 1.5 * PITCH, -PITCH
    vb.add_torus_z(cx, cy, 4.0, 3.5, 1.40, CLR_FERRITE, shininess=0.35, n_seg=24, n_tube=12)
    for k in range(10):
        ang = 2.0 * math.pi * k / 10.0
        ca, sa = math.cos(ang), math.sin(ang)
        pts = [
            (cx + (3.5 + 1.55 * math.cos(2 * math.pi * s / 10)) * ca, cy + (3.5 + 1.55 * math.cos(2 * math.pi * s / 10)) * sa, 4.0 + 1.55 * math.sin(2 * math.pi * s / 10))
            for s in range(11)
        ]
        vb.add_polyline(pts, 0.21, (0.82, 0.16, 0.14) if k % 2 == 0 else (0.14, 0.64, 0.28), shininess=0.62)
    vb.save(SHAPES_DIR / f"{fp_bal}.wrl")
    gfx = fp_circle_dual_fab(1.5 * PITCH, PITCH, 4.9, NS, fp_bal)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in bal_pads]
    write_mod_file11(PRETTY_DIR, fp_bal, "FT37-43 1:1 bifilar RF transformer", pads, [f"{fp_bal}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 3. Shielded 78.0 MHz IF Bandpass Filter Can (`1=(0,2.54), 2=(5.08,0), 3=(10.16,2.54), 4=(5.08,5.08)`)
    fp_bpf = "BPF_78MHz_Can_4Pin"
    bpf_pads = [("1", 0.0, PITCH), ("2", 2 * PITCH, 0.0), ("3", 4 * PITCH, PITCH), ("4", 2 * PITCH, 2 * PITCH)]
    vb = VrmlBuilder()
    for _, px, py in bpf_pads:
        vb.add_cylinder_z(px, -py, -1.8, 2.0, 0.30, CLR_TIN)
    vb.add_box(2 * PITCH, -PITCH, 5.2, 12.2, 7.2, 9.6, CLR_STEEL, shininess=0.72)
    for sx in (PITCH, 2 * PITCH, 3 * PITCH):
        vb.add_cylinder_z(sx, -PITCH, 10.0, 10.5, 0.9, CLR_BRASS, shininess=0.68)
    vb.save(SHAPES_DIR / f"{fp_bpf}.wrl")
    gfx = fp_rect_dual_fab(-1.0, -1.0, 4 * PITCH + 1.0, 2 * PITCH + 1.0, NS, fp_bpf)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in bpf_pads]
    write_mod_file11(PRETTY_DIR, fp_bpf, "Shielded 78.0 MHz 3rd-order IF bandpass filter can", pads, [f"{fp_bpf}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 4. Soldered Copper-Clad FR4 RF Shield Partition Wall (`Shield_Wall_FR4_V`, 32 mm span)
    fp_wall = "Shield_Wall_FR4_V"
    vb = VrmlBuilder()
    vb.add_box(0.0, 0.0, 6.8, 1.2, 32.0, 13.6, CLR_COPPER, shininess=0.65)
    vb.save(SHAPES_DIR / f"{fp_wall}.wrl")
    wall_gfx = fp_rect_dual_fab(-0.55, -16.0, 0.55, 16.0, NS, fp_wall, 0.16)
    for k, wy_tick in enumerate(range(-14, 15, 4)):
        wall_gfx.extend(fp_line_dual_fab(-0.55, wy_tick - 0.8, 0.55, wy_tick + 0.8, NS, f"{fp_wall}-ht-{k}", 0.12))
    write_mod_file11(
        PRETTY_DIR,
        fp_wall,
        "Soldered copper-clad FR4 RF/IF shield partition wall",
        [],
        [f"{fp_wall}.wrl"],
        SHAPES_REL,
        NS,
        attr="board_only",
        extra_graphics=wall_gfx,
    )


def _build_adapters_and_modules() -> None:
    # 1. `Adapter_NPN476_LT3042`: MSOP-10 LT3042 on `arduino.ua` NPN476 DIP-8 (7.62 mm wide) adapter
    fp_lt = "Adapter_NPN476_LT3042"
    lt_pads = [("1", 0.0, 0.0), ("2", 0.0, PITCH), ("3", 0.0, 2 * PITCH), ("4", 3 * PITCH, 0.0), ("5", 3 * PITCH, 3 * PITCH)]
    all_dip8 = [(0.0, i * PITCH) for i in range(4)] + [(3 * PITCH, i * PITCH) for i in range(4)]
    vb = VrmlBuilder()
    for px, py in all_dip8:
        _add_pls_pin_3d(vb, px, -py)
    vb.add_box(1.5 * PITCH, -1.5 * PITCH, 5.2, 10.2, 10.6, 1.4, CLR_PCB_GREEN, shininess=0.38)
    vb.add_box(1.5 * PITCH, -1.5 * PITCH, 6.4, 3.2, 4.9, 1.0, CLR_IC_BLACK, shininess=0.32)
    vb.save(SHAPES_DIR / f"{fp_lt}.wrl")
    gfx = fp_rect_dual_fab(-1.3, -1.5, 3 * PITCH + 1.3, 3 * PITCH + 1.5, NS, fp_lt)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in lt_pads]
    write_mod_file11(PRETTY_DIR, fp_lt, "LT3042 ultralow-noise LDO on NPN476 DIP-8 adapter", pads, [f"{fp_lt}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 2. `Adapter_SKV484_SPF5189Z`: Qorvo SPF5189Z SOT-89 LNA on `arduino.ua` SKV484 SIP-3 adapter (`0, 2.54, 5.08` H)
    fp_lna = "Adapter_SKV484_SPF5189Z"
    lna_pads = [("1", 0.0, 0.0), ("2", PITCH, 0.0), ("3", 2 * PITCH, 0.0)]
    vb = VrmlBuilder()
    for _, px, py in lna_pads:
        _add_pls_pin_3d(vb, px, -py)
    vb.add_box(PITCH, 0.0, 5.2, 8.2, 7.6, 1.4, CLR_PCB_GREEN, shininess=0.38)
    vb.add_box(PITCH, 0.0, 6.5, 4.5, 2.6, 1.4, CLR_IC_BLACK, shininess=0.32)
    vb.save(SHAPES_DIR / f"{fp_lna}.wrl")
    gfx = fp_rect_dual_fab(-1.5, -3.8, 2 * PITCH + 1.5, 3.8, NS, fp_lna)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in lna_pads]
    write_mod_file11(PRETTY_DIR, fp_lna, "SPF5189Z SOT-89 LNA on SKV484 SIP-3 adapter", pads, [f"{fp_lna}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 2a. Swappable band-pass filter and biased gain-block modules on SIP pins
    for fp_name, names, body_clr, desc in (
        ("Module_RF_BPF_SIP3", ("1", "2", "3"), CLR_STEEL, "Plug-in ceramic band-pass filter module, SIP-3"),
        ("Module_RF_Gain_SIP4", ("1", "2", "3", "4"), CLR_IC_BLACK, "MMIC gain-block module with bias network, SIP-4"),
    ):
        span = (len(names) - 1) * PITCH
        vb = VrmlBuilder()
        for i in range(len(names)):
            _add_pls_pin_3d(vb, i * PITCH, 0.0)
        vb.add_box(span / 2, 0.0, 5.2, span + 2.4, 7.0, 1.4, CLR_PCB_GREEN, shininess=0.38)
        vb.add_box(span / 2, 0.0, 6.5, 3.0, 2.0, 1.3, body_clr, shininess=0.40)
        vb.save(SHAPES_DIR / f"{fp_name}.wrl")
        gfx = fp_rect_dual_fab(-1.2, -3.5, span + 1.2, 3.5, NS, fp_name)
        pads = [tht_pad11(n, i * PITCH, 0.0, NS, shape="rect" if n == "1" else "roundrect") for i, n in enumerate(names)]
        write_mod_file11(PRETTY_DIR, fp_name, desc, pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 3. `Adapter_NPN476_ADE25MH`: Mini-Circuits ADE-25MH DBM on NPN476 DIP-6 carrier (`7.62 x 5.08 mm`)
    fp_mix = "Adapter_NPN476_ADE25MH"
    mix_pads = [("1", 0.0, 0.0), ("2", 0.0, 2 * PITCH), ("3", 3 * PITCH, 0.0), ("4", 3 * PITCH, 2 * PITCH)]
    vb = VrmlBuilder()
    for px, py in [(0.0, 0.0), (0.0, PITCH), (0.0, 2 * PITCH), (3 * PITCH, 0.0), (3 * PITCH, PITCH), (3 * PITCH, 2 * PITCH)]:
        _add_pls_pin_3d(vb, px, -py)
    vb.add_box(1.5 * PITCH, -PITCH, 5.2, 10.2, 8.2, 1.4, CLR_PCB_GREEN, shininess=0.38)
    vb.add_box(1.5 * PITCH, -PITCH, 7.4, 7.8, 6.6, 3.0, CLR_IC_BLACK, shininess=0.30)
    vb.save(SHAPES_DIR / f"{fp_mix}.wrl")
    gfx = fp_rect_dual_fab(-1.3, -1.5, 3 * PITCH + 1.3, 2 * PITCH + 1.5, NS, fp_mix)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in mix_pads]
    write_mod_file11(PRETTY_DIR, fp_mix, "ADE-25MH mixer on NPN476 DIP-6 carrier", pads, [f"{fp_mix}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 4. `Adapter_SKV442_TXS0108E`: TI TXS0108EPWR TSSOP-20 on `arduino.ua` SKV442 DIP-20 adapter (`5 * 2.54 = 12.70 mm` row span)
    fp_txs = "Adapter_SKV442_TXS0108E"
    txs_pads = [
        ("1", 0.0, 0.0),           # VCCB_3V3
        ("2", 0.0, 2 * PITCH),     # B1_WAKE
        ("3", 0.0, 3 * PITCH),     # B2_1PPS
        ("4", 0.0, 5 * PITCH),     # B3_UDP
        ("5", 0.0, 6 * PITCH),     # B4_CFAR
        ("6", 0.0, 9 * PITCH),     # GND
        ("7", 5 * PITCH, 0.0),     # VCCA_1V8
        ("8", 5 * PITCH, 2 * PITCH),   # A1_WAKE
        ("9", 5 * PITCH, 3 * PITCH),   # A2_1PPS
        ("10", 5 * PITCH, 5 * PITCH),  # A3_UDP
        ("11", 5 * PITCH, 6 * PITCH),  # A4_CFAR
        ("12", 5 * PITCH, 9 * PITCH),  # OE
    ]
    vb = VrmlBuilder()
    for i in range(10):
        _add_pls_pin_3d(vb, 0.0, -i * PITCH)
        _add_pls_pin_3d(vb, 5 * PITCH, -i * PITCH)
    vb.add_box(2.5 * PITCH, -4.5 * PITCH, 5.2, 16.0, 26.0, 1.5, CLR_PCB_GREEN, shininess=0.38)
    vb.add_box(2.5 * PITCH, -4.5 * PITCH, 6.5, 4.4, 6.6, 1.1, CLR_IC_BLACK, shininess=0.30)
    vb.save(SHAPES_DIR / f"{fp_txs}.wrl")
    gfx = fp_rect_dual_fab(-1.6, -1.6, 5 * PITCH + 1.6, 9 * PITCH + 1.6, NS, fp_txs)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in txs_pads]
    write_mod_file11(PRETTY_DIR, fp_txs, "TXS0108E TSSOP-20 on SKV442 DIP-20 adapter", pads, [f"{fp_txs}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 5. `Module_AD9226_9Pin`: COTS AD9226 12-bit 65 MSPS ADC module (`5 * 2.54 = 12.70 mm` header span, 8 rows tall)
    fp_adc = "Module_AD9226_9Pin"
    adc_pads = [
        ("1", 0.0, 0.0),           # +5V_ANA
        ("2", 0.0, PITCH),         # +3V3_IO
        ("3", 0.0, 3 * PITCH),     # RFIN
        ("4", 0.0, 5 * PITCH),     # CLK_65M
        ("5", 0.0, 7 * PITCH),     # AGND
        ("6", 5 * PITCH, PITCH),       # D7_0
        ("7", 5 * PITCH, 3 * PITCH),   # D11_8
        ("8", 5 * PITCH, 5 * PITCH),   # OTR
        ("9", 5 * PITCH, 7 * PITCH),   # DGND
    ]
    vb = VrmlBuilder()
    for i in range(8):
        _add_pls_pin_3d(vb, 0.0, -i * PITCH)
        _add_pls_pin_3d(vb, 5 * PITCH, -i * PITCH)
    cx_a, cy_a = 2.5 * PITCH, -3.5 * PITCH
    vb.add_box(cx_a, cy_a, 7.6, 17.5, 22.5, 1.5, CLR_PCB_TEAL, shininess=0.40)
    vb.add_box(cx_a, cy_a, 9.0, 7.2, 7.2, 1.2, CLR_IC_BLACK, shininess=0.32)
    _vrml_draw_label(vb, "AD9226", cx_a, cy_a + 6.5, 8.42, char_h=1.25, clr=(0.94, 0.96, 0.96))
    vb.save(SHAPES_DIR / f"{fp_adc}.wrl")
    gfx = fp_rect_dual_fab(-2.2, -2.0, 5 * PITCH + 2.2, 7 * PITCH + 2.0, NS, fp_adc, 0.16)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in adc_pads]
    write_mod_file11(PRETTY_DIR, fp_adc, "COTS AD9226 12-bit 65 MSPS ADC module", pads, [f"{fp_adc}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 6. `Module_AD9708_5Pin`: COTS AD9708 8-bit 125 MSPS TX DAC module (`4 * 2.54 = 10.16 mm` span: `IOUT` on left, digital on right)
    fp_dac = "Module_AD9708_5Pin"
    dac_pads = [
        ("5", 0.0, 2 * PITCH),         # IOUT_50R (left toward LPF & bridge)
        ("1", 4 * PITCH, 0.0),         # +5V_ANA
        ("2", 4 * PITCH, 2 * PITCH),   # DB7_0
        ("3", 4 * PITCH, 4 * PITCH),   # CLK_65M
        ("4", 4 * PITCH, 5 * PITCH),   # AGND
    ]
    vb = VrmlBuilder()
    for i in range(6):
        _add_pls_pin_3d(vb, 0.0, -i * PITCH)
        _add_pls_pin_3d(vb, 4 * PITCH, -i * PITCH)
    cx_d, cy_d = 2.0 * PITCH, -2.5 * PITCH
    vb.add_box(cx_d, cy_d, 7.6, 15.0, 17.5, 1.5, CLR_PCB_BLUE, shininess=0.40)
    vb.add_box(cx_d, cy_d, 9.0, 6.2, 6.2, 1.2, CLR_IC_BLACK, shininess=0.32)
    _vrml_draw_label(vb, "AD9708", cx_d, cy_d + 5.0, 8.42, char_h=1.15, clr=(0.94, 0.96, 0.96))
    vb.save(SHAPES_DIR / f"{fp_dac}.wrl")
    gfx = fp_rect_dual_fab(-2.2, -2.0, 4 * PITCH + 2.2, 5 * PITCH + 2.0, NS, fp_dac, 0.16)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in dac_pads]
    write_mod_file11(PRETTY_DIR, fp_dac, "COTS AD9708 8-bit 125 MSPS TX DAC module", pads, [f"{fp_dac}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 7. `Module_Si5351A_5Pin`: RCS Components `211001` Si5351A breakout (`3 * 2.54 = 7.62 mm` span)
    fp_si = "Module_Si5351A_5Pin"
    si_pads = [
        ("1", 0.0, 0.0),
        ("2", 0.0, PITCH),
        ("3", 0.0, 2 * PITCH),
        ("4", 0.0, 3 * PITCH),
        ("5", 3 * PITCH, PITCH),
    ]
    vb = VrmlBuilder()
    for _, px, py in si_pads:
        _add_pls_pin_3d(vb, px, -py)
    cx_s, cy_s = 1.5 * PITCH, -1.5 * PITCH
    vb.add_box(cx_s, cy_s, 7.4, 11.4, 11.6, 1.4, CLR_PCB_PURPLE, shininess=0.40)
    vb.add_box(cx_s, cy_s + 1.2, 8.6, 3.2, 2.5, 0.9, CLR_STEEL, shininess=0.72)
    vb.add_box(cx_s, cy_s - 1.8, 8.5, 3.0, 3.0, 0.8, CLR_IC_BLACK, shininess=0.30)
    vb.save(SHAPES_DIR / f"{fp_si}.wrl")
    gfx = fp_rect_dual_fab(-1.9, -1.9, 3 * PITCH + 1.9, 3 * PITCH + 1.9, NS, fp_si)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in si_pads]
    write_mod_file11(PRETTY_DIR, fp_si, "RCS 211001 Si5351A clock synthesizer breakout", pads, [f"{fp_si}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 8. `Module_ADF4351_7Pin`: COTS ADF4351 35 MHz - 4.4 GHz PLL module (`4 * 2.54 = 10.16 mm` span)
    fp_pll = "Module_ADF4351_7Pin"
    pll_pads = [
        ("1", 0.0, 0.0),           # VDD_3V3
        ("2", 0.0, PITCH),         # SPI_CLK
        ("3", 0.0, 2 * PITCH),     # SPI_DAT
        ("4", 0.0, 3 * PITCH),     # SPI_LE
        ("5", 0.0, 4 * PITCH),     # GND
        ("6", 4 * PITCH, PITCH),       # RFOUT_A
        ("7", 4 * PITCH, 3 * PITCH),   # MUX_LD
    ]
    vb = VrmlBuilder()
    for i in range(5):
        _add_pls_pin_3d(vb, 0.0, -i * PITCH)
        _add_pls_pin_3d(vb, 4 * PITCH, -i * PITCH)
    cx_p, cy_p = 2.0 * PITCH, -2.0 * PITCH
    vb.add_box(cx_p, cy_p, 7.6, 15.0, 15.0, 1.5, CLR_PCB_GREEN, shininess=0.40)
    vb.add_box(cx_p - 1.2, cy_p, 8.9, 5.0, 5.0, 0.9, CLR_IC_BLACK, shininess=0.32)
    vb.add_box(cx_p + 3.2, cy_p + 2.5, 9.0, 3.2, 2.5, 1.1, CLR_GOLD, shininess=0.72)
    _vrml_draw_label(vb, "ADF4351", cx_p, cy_p - 4.8, 8.42, char_h=1.05, clr=(0.94, 0.96, 0.94))
    vb.save(SHAPES_DIR / f"{fp_pll}.wrl")
    gfx = fp_rect_dual_fab(-2.2, -2.0, 4 * PITCH + 2.2, 4 * PITCH + 2.0, NS, fp_pll, 0.16)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in pll_pads]
    write_mod_file11(PRETTY_DIR, fp_pll, "COTS ADF4351 35MHz-4.4GHz PLL synthesizer module", pads, [f"{fp_pll}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def _build_perimeter_connectors() -> None:
    # 1. `SMA_Perim_L`: Left-perimeter edge-launch/THT 50-Ohm SMA jack (`1=(0,0)`, `2=(0,-2.54)` & `(0,+2.54)` on `col=1`, barrel facing `-X`)
    fp_sma = "SMA_Perim_L"
    vb = VrmlBuilder()
    for py in (-PITCH, 0.0, PITCH):
        vb.add_cylinder_z(0.0, -py, -1.8, 2.5, 0.34, CLR_GOLD, shininess=0.75)
    vb.add_box(-3.2, 0.0, 3.2, 6.4, 6.4, 6.4, CLR_GOLD, shininess=0.74)
    vb.add_segment((-6.4, 0.0, 3.2), (-12.2, 0.0, 3.2), 3.1, CLR_GOLD, shininess=0.78)
    vb.add_segment((-12.2, 0.0, 3.2), (-12.5, 0.0, 3.2), 2.1, (0.95, 0.95, 0.97), shininess=0.35)
    vb.add_segment((-12.0, 0.0, 3.2), (-12.7, 0.0, 3.2), 0.65, CLR_GOLD, shininess=0.80)
    vb.save(SHAPES_DIR / f"{fp_sma}.wrl")
    gfx = (
        fp_rect_dual_fab(-6.4, -3.2, 1.0, 3.2, NS, f"{fp_sma}-flange")
        + fp_rect_dual_fab(-12.2, -2.5, -6.4, 2.5, NS, f"{fp_sma}-barrel")
    )
    pads = [
        tht_pad11("2", 0.0, -PITCH, NS, shape="roundrect"),
        tht_pad11("1", 0.0, 0.0, NS, shape="rect"),
        tht_pad11("2", 0.0, PITCH, NS, shape="roundrect"),
    ]
    write_mod_file11(PRETTY_DIR, fp_sma, "Left-perimeter 50R gold SMA connector facing outward (-X)", pads, [f"{fp_sma}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 2. `KF301_2Pin_V`: Left-perimeter 5.08 mm (`2 * 2.54`) 2-pole screw terminal facing `-X`
    fp_kf = "KF301_2Pin_V"
    vb = VrmlBuilder()
    vb.add_cylinder_z(0.0, 0.0, -1.8, 2.2, 0.36, CLR_TIN)
    vb.add_cylinder_z(0.0, -2 * PITCH, -1.8, 2.2, 0.36, CLR_TIN)
    vb.add_box(-0.6, -PITCH, 5.2, 7.6, 10.2, 10.0, CLR_TERM_GREEN, shininess=0.35)
    for vy in (0.0, -2 * PITCH):
        vb.add_cylinder_z(-0.6, vy, 10.2, 10.6, 1.7, CLR_STEEL, shininess=0.72)
        vb.add_box(-3.8, vy, 4.2, 1.4, 3.0, 3.2, (0.14, 0.16, 0.18))
    vb.save(SHAPES_DIR / f"{fp_kf}.wrl")
    gfx = fp_rect_dual_fab(-4.4, -2.54, 3.2, 2 * PITCH + 2.54, NS, fp_kf)
    pads = [tht_pad11("1", 0.0, 0.0, NS, shape="rect"), tht_pad11("2", 0.0, 2 * PITCH, NS)]
    write_mod_file11(PRETTY_DIR, fp_kf, "KF301-2P 5.08mm screw terminal block facing left (-X)", pads, [f"{fp_kf}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 3. Square gold `PLS` 2.54 mm headers (`PLS_1x04_V`, `PLS_1x05_H`, `PLS_1x06_V`, `PLS_1x07_V`, `PLS_1x08_V`, `PLS_1x09_V`)
    for count, vertical in ((4, True), (5, False), (6, True), (7, True), (8, True), (9, True)):
        fp_name = f"PLS_1x0{count}_{'V' if vertical else 'H'}"
        vb = VrmlBuilder()
        coords = [(0.0, i * PITCH) if vertical else (i * PITCH, 0.0) for i in range(count)]
        for px, py in coords:
            _add_pls_pin_3d(vb, px, -py)
        vb.save(SHAPES_DIR / f"{fp_name}.wrl")
        xmax = coords[-1][0] + 1.27
        ymax = coords[-1][1] + 1.27
        gfx = fp_rect_dual_fab(-1.27, -1.27, xmax, ymax, NS, fp_name)
        pads = [tht_pad11(str(i + 1), px, py, NS, shape="rect" if i == 0 else "roundrect") for i, (px, py) in enumerate(coords)]
        write_mod_file11(PRETTY_DIR, fp_name, f"{count}-pin 2.54mm PLS gold header", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


# ---------------------------------------------------------------------------
# 4. 3D Lab-Bench Fixture Generator (Standalone Digilent PYNQ-Z1, Orin, RP2040 & Cables)
# ---------------------------------------------------------------------------


def _add_digilent_pynq_z1_3d(
    vb: VrmlBuilder,
    cx: float,
    cy: float,
    pmod_left: bool = True,
) -> Dict[str, Tuple[float, float, float]]:
    """Add an authentic 87 x 126 mm magenta-pink Digilent PYNQ-Z1 board on brass bench standoffs.

    Returns key 3D connector anchor points `(vx, vy, vz)` for Dupont & Cat6a cables.
    """
    w_x, h_y = 87.0, 126.0
    # 4 corner brass standoffs + pink PCB (`z = -1.6 .. 0.0`)
    for sx in (-w_x / 2 + 4.0, w_x / 2 - 4.0):
        for sy in (-h_y / 2 + 4.0, h_y / 2 - 4.0):
            _add_standoff_3d(vb, cx + sx, cy + sy)
    vb.add_box(cx, cy, -0.8, w_x, h_y, 1.6, CLR_PYNQ_PINK, shininess=0.42)

    # White silkscreen border + crisp `DIGILENT PYNQ-Z1` title in the completely open lower area above BTN0..BTN3
    lbl_x = cx + (2.0 if pmod_left else -2.0)
    _vrml_draw_label(vb, "DIGILENT", lbl_x, cy - 34.0, 0.06, char_h=2.4, clr=(0.97, 0.97, 0.98))
    _vrml_draw_label(vb, "PYNQ-Z1", lbl_x, cy - 40.2, 0.06, char_h=3.2, clr=(0.99, 0.99, 1.00))

    # Central Zynq-7020 (`XC7Z020`) BGA + black anodized finned heatsink (`19 x 19 x 9.5 mm`)
    vb.add_box(cx + 2.0, cy + 4.0, 4.8, 19.5, 19.5, 9.2, CLR_HEATSINK, shininess=0.38)
    for fy in range(-7, 8, 3):
        vb.add_box(cx + 2.0, cy + 4.0 + fy, 9.8, 19.3, 1.2, 2.2, (0.22, 0.24, 0.28), shininess=0.45)

    # DDR3L 512 MB IC + Spansion QSPI flash
    vb.add_box(cx + 21.0, cy + 4.0, 0.7, 9.5, 14.0, 1.2, CLR_IC_BLACK, shininess=0.32)
    vb.add_box(cx + 2.0, cy - 13.0, 0.6, 6.0, 8.0, 1.0, CLR_IC_BLACK, shininess=0.32)

    # Gigabit Ethernet RJ45 shielded jack at top edge (`cy + h_y/2 - 8`)
    rj45_x = cx - 18.0 if pmod_left else cx + 18.0
    rj45_y = cy + h_y / 2 - 8.5
    vb.add_box(rj45_x, rj45_y, 6.8, 16.0, 21.0, 13.5, CLR_STEEL, shininess=0.72)

    # Dual HDMI In / Out shielded receptacles + USB Host + Micro-USB UART
    hdmi_x = cx + 18.0 if pmod_left else cx - 18.0
    vb.add_box(hdmi_x - 9.0, cy + h_y / 2 - 5.5, 3.4, 15.0, 11.0, 6.5, CLR_STEEL, shininess=0.70)
    vb.add_box(hdmi_x + 9.0, cy + h_y / 2 - 5.5, 3.4, 15.0, 11.0, 6.5, CLR_STEEL, shininess=0.70)
    vb.add_box(cx + (w_x / 2 - 7.5 if pmod_left else -w_x / 2 + 7.5), cy + 20.0, 7.0, 14.5, 14.0, 13.8, CLR_STEEL, shininess=0.70)
    vb.add_box(cx + (w_x / 2 - 4.0 if pmod_left else -w_x / 2 + 4.0), cy - 22.0, 1.8, 7.5, 8.0, 3.2, CLR_STEEL, shininess=0.70)

    # Dual Pmod sockets `JA` and `JB` on the side facing the FR4 perfboard + gold contact tips
    edge_sign = -1.0 if pmod_left else 1.0
    pmod_x = cx + edge_sign * (w_x / 2 - 5.5)
    vb.add_box(pmod_x, cy + 18.0, 4.2, 8.5, 16.2, 8.4, CLR_IC_BLACK, shininess=0.28)  # Pmod JA
    vb.add_box(pmod_x, cy - 6.0, 4.2, 8.5, 16.2, 8.4, CLR_IC_BLACK, shininess=0.28)   # Pmod JB
    for py_off in (-2.5 * PITCH, -1.5 * PITCH, -0.5 * PITCH, 0.5 * PITCH, 1.5 * PITCH, 2.5 * PITCH):
        vb.add_box(pmod_x, cy + 18.0 + py_off, 8.55, 0.72, 0.72, 0.6, (0.95, 0.79, 0.20), shininess=0.80)
        vb.add_box(pmod_x, cy - 6.0 + py_off, 8.55, 0.72, 0.72, 0.6, (0.95, 0.79, 0.20), shininess=0.80)
    _vrml_draw_label(vb, "JA", pmod_x, cy + 28.2, 0.06, char_h=1.8, clr=(0.98, 0.98, 0.98))
    _vrml_draw_label(vb, "JB", pmod_x, cy - 16.2, 0.06, char_h=1.8, clr=(0.98, 0.98, 0.98))

    # Arduino / ChipKIT Shield Headers (`J3` Analog XADC, `J4` Power, `CK_IO` Digital) + gold contact rims
    ck_left_x = cx - 23.0
    ck_right_x = cx + 25.0
    vb.add_box(ck_left_x, cy - 22.0, 4.3, 2.6, 16.0, 8.5, CLR_IC_BLACK, shininess=0.25)   # J3 Analog A0..A5
    vb.add_box(ck_left_x, cy + 4.0, 4.3, 2.6, 20.5, 8.5, CLR_IC_BLACK, shininess=0.25)    # J4 Power
    vb.add_box(ck_right_x, cy - 16.0, 4.3, 2.6, 21.0, 8.5, CLR_IC_BLACK, shininess=0.25)  # IO0..IO7
    vb.add_box(ck_right_x, cy + 12.0, 4.3, 2.6, 25.4, 8.5, CLR_IC_BLACK, shininess=0.25)  # IO8..IO13 + SCL/SDA
    for k in range(-2, 4):
        vb.add_box(ck_left_x, cy - 22.0 + k * PITCH, 8.65, 0.75, 0.75, 0.55, (0.95, 0.79, 0.20), shininess=0.80)
        vb.add_box(ck_left_x, cy + 4.0 + k * PITCH, 8.65, 0.75, 0.75, 0.55, (0.95, 0.79, 0.20), shininess=0.80)
        vb.add_box(ck_right_x, cy - 16.0 + k * PITCH, 8.65, 0.75, 0.75, 0.55, (0.95, 0.79, 0.20), shininess=0.80)
        vb.add_box(ck_right_x, cy + 12.0 + k * PITCH, 8.65, 0.75, 0.75, 0.55, (0.95, 0.79, 0.20), shininess=0.80)
    _vrml_draw_label(vb, "J3", ck_left_x, cy - 32.2, 0.06, char_h=1.7, clr=(0.98, 0.98, 0.98))

    # 4 pushbuttons `BTN0..BTN3`, 2 slide switches, 4 green status LEDs at bottom edge
    for bi in range(4):
        bx = cx - 22.0 + bi * 11.5
        vb.add_box(bx, cy - h_y / 2 + 7.5, 2.0, 6.0, 6.0, 3.6, (0.20, 0.21, 0.24))
        vb.add_cylinder_z(bx, cy - h_y / 2 + 7.5, 3.6, 5.2, 1.7, (0.12, 0.12, 0.14))
        vb.add_box(bx, cy - h_y / 2 + 13.8, 0.9, 2.0, 1.4, 1.2, (0.15, 0.92, 0.32), shininess=0.6)

    return {
        "pmod_ja": (pmod_x, cy + 18.0, 8.5),
        "pmod_jb": (pmod_x, cy - 6.0, 8.5),
        "j3_xadc": (ck_left_x, cy - 22.0, 8.6),
        "j4_pwr": (ck_left_x, cy + 4.0, 8.6),
        "ck_low": (ck_right_x, cy - 16.0, 8.6),
        "ck_high": (ck_right_x, cy + 12.0, 8.6),
        "rj45": (rj45_x, rj45_y + 10.5, 7.5),
    }


def _add_jetson_orin_3d(vb: VrmlBuilder, cx: float, cy: float) -> Dict[str, Tuple[float, float, float]]:
    """Add the Seeed reServer Industrial J501 carrier (176x163 mm) with the AGX Orin module.

    Positions follow the Seeed front-view drawing; the board is rotated 180 deg on the
    bench so that the RJ45 jacks and header J31 face the PYNQ-Z1 and the perfboard.
    """
    w_x, h_y = 176.0, 163.0

    def at(x: float, y: float) -> Tuple[float, float]:
        # (x, y) are front-view millimetres from the board centre, Y up
        return cx - x, cy - y

    def part(x: float, y: float, z: float, sx: float, sy: float, sz: float, clr, shin: float = 0.35) -> None:
        px, py = at(x, y)
        vb.add_box(px, py, z, sx, sy, sz, clr, shininess=shin)

    for sx in (-w_x / 2 + 6.0, w_x / 2 - 6.0):
        for sy in (-h_y / 2 + 14.0, h_y / 2 - 14.0):
            _add_standoff_3d(vb, cx + sx, cy + sy)
    # Chamfered corners: two overlapping slabs
    vb.add_box(cx, cy, -0.8, w_x, h_y - 20.0, 1.8, CLR_ORIN_DARK, shininess=0.35)
    vb.add_box(cx, cy, -0.8, w_x - 20.0, h_y, 1.8, CLR_ORIN_DARK, shininess=0.35)

    # AGX Orin module (100x87 mm) with finned heatsink and fan
    part(1.7, 9.0, 8.0, 100.0, 87.0, 12.0, (0.20, 0.22, 0.26), 0.45)
    for k in range(-8, 9):
        part(1.7 + k * 5.6, 9.0, 18.0, 1.8, 84.0, 8.0, (0.28, 0.30, 0.35), 0.52)
    fx, fy = at(1.7, 9.0)
    vb.add_cylinder_z(fx, fy, 22.0, 23.0, 30.0, (0.10, 0.11, 0.13), shininess=0.25)
    vb.add_cylinder_z(fx, fy, 23.0, 23.8, 11.0, CLR_STEEL, shininess=0.70)
    lx, ly = at(1.7, -28.0)
    _vrml_draw_label(vb, "JETSON AGX ORIN", lx, ly, 22.2, char_h=3.0, clr=(0.92, 0.94, 0.96))

    # DI/DO/CAN terminal block J25, HDMI, USB-A, reset/recovery buttons
    part(-41.0, 78.0, 6.0, 39.0, 11.0, 12.0, CLR_TERM_GREEN)
    for k in range(10):
        px, py = at(-58.0 + k * 3.81, 78.0)
        vb.add_cylinder_z(px, py, 12.0, 12.4, 1.2, CLR_STEEL, shininess=0.72)
    part(-14.0, 73.0, 3.4, 6.0, 20.0, 6.5, CLR_STEEL, 0.70)
    part(1.0, 73.0, 7.8, 14.0, 17.0, 15.6, CLR_STEEL, 0.70)
    part(16.5, 71.0, 3.8, 6.5, 22.0, 7.4, CLR_STEEL, 0.70)
    for bx in (53.0, 62.0):
        part(bx, 74.0, 3.0, 6.0, 8.0, 6.0, CLR_STEEL, 0.70)
    # M.2 Key-M, RTC coin cell, RS232/485 box header, mode switch, right-angle header
    part(-76.0, 50.0, 2.0, 22.0, 6.5, 3.5, CLR_IC_BLACK, 0.28)
    px, py = at(75.0, 41.0)
    vb.add_cylinder_z(px, py, 0.0, 4.0, 8.0, CLR_STEEL, shininess=0.75)
    part(64.0, 23.0, 4.0, 6.0, 19.0, 8.0, CLR_IC_BLACK, 0.28)
    part(81.0, 21.0, 4.0, 10.0, 11.0, 8.0, CLR_STEEL, 0.55)
    part(80.0, 0.0, 2.5, 14.0, 23.0, 4.5, CLR_IC_BLACK, 0.28)
    # Bottom edge: audio jacks, two RJ45, 12-36 V power terminal, capacitors
    for ax in (-52.0, -43.0):
        part(ax, -76.0, 5.0, 7.5, 15.0, 10.0, CLR_IC_BLACK, 0.30)
    part(10.0, -73.0, 6.8, 16.0, 21.0, 13.5, CLR_STEEL, 0.72)
    part(30.0, -67.0, 8.0, 17.0, 32.0, 16.0, CLR_STEEL, 0.72)
    part(56.5, -78.0, 5.5, 20.0, 12.0, 11.0, CLR_TERM_GREEN)
    for cap_x in (50.0, 61.5):
        px, py = at(cap_x, -65.0)
        vb.add_cylinder_z(px, py, 0.0, 9.0, 5.0, CLR_STEEL, shininess=0.70)
    _vrml_draw_label(vb, "RESERVER J501", cx + 58.0, cy - 30.0, 0.16, char_h=2.6, clr=(0.97, 0.97, 0.98))

    # J31: 2x5 2.54 mm header (columns along X, odd pins in one row)
    j31_x, j31_y = at(-12.5, -51.0)
    vb.add_box(j31_x, j31_y, 1.25, 12.7, 5.1, 2.5, CLR_IC_BLACK, shininess=0.28)
    anchors: Dict[str, Tuple[float, float, float]] = {}
    for pin in range(1, 11):
        px = j31_x + ((pin - 1) // 2 - 2) * PITCH
        py = j31_y + (1.27 if pin % 2 else -1.27)
        _add_pls_pin_3d(vb, px, py)
        anchors[f"j31_{pin}"] = (px, py, 8.5)
    _vrml_draw_label(vb, "J31", j31_x + 14.0, j31_y, 0.16, char_h=4.0, clr=(0.98, 0.98, 0.98))

    rj45_x, rj45_y = at(10.0, -73.0)
    anchors["rj45"] = (rj45_x, rj45_y + 10.5, 7.5)
    return anchors


def _add_rp2040_tracer_3d(vb: VrmlBuilder, cx: float, cy: float) -> Tuple[float, float, float]:
    """Add Waveshare RP2040-Zero LogicTracer board in front of SKV230 with visible gold PLS header."""
    w_x, h_y = 36.0, 24.0
    for sx in (-w_x / 2 + 2.8, w_x / 2 - 2.8):
        for sy in (-h_y / 2 + 2.8, h_y / 2 - 2.8):
            _add_standoff_3d(vb, cx + sx, cy + sy)
    vb.add_box(cx, cy, -0.8, w_x, h_y, 1.6, CLR_PCB_BLUE, shininess=0.40)
    for pi in range(-2, 3):
        _add_pls_pin_3d(vb, cx + pi * PITCH, cy + h_y / 2 - 2.8)
    vb.add_box(cx, cy + 1.2, 0.8, 7.0, 7.0, 1.0, CLR_IC_BLACK, shininess=0.32)
    vb.add_box(cx, cy - h_y / 2 + 2.2, 1.8, 9.0, 7.0, 3.2, CLR_STEEL, shininess=0.72)  # USB-C
    _vrml_draw_label(vb, "RP2040", cx, cy + 6.4, 0.06, char_h=1.55, clr=(0.98, 0.98, 1.00))
    _vrml_draw_label(vb, "LOGICTRACER", cx, cy - 4.2, 0.06, char_h=1.35, clr=(0.96, 0.97, 0.99))
    return (cx, cy + h_y / 2 - 2.8, 7.6)


def _add_dupont_wire_3d(
    vb: VrmlBuilder,
    p1: Tuple[float, float, float],
    p2: Tuple[float, float, float],
    rgb: Tuple[float, float, float],
    arch_h: float = 16.0,
) -> None:
    """Add compact Dupont female sleeves (exposing lower square gold PLS post!) + smooth arched AWG26 wire."""
    vb.add_box(p1[0], p1[1], 8.2, 1.82, 1.82, 4.2, CLR_IC_BLACK, shininess=0.26)
    vb.add_box(p2[0], p2[1], 8.6, 1.82, 1.82, 4.2, CLR_IC_BLACK, shininess=0.26)
    z0, z1 = 10.3, 10.7
    z_peak = max(z0, z1) + arch_h
    pts: List[Tuple[float, float, float]] = []
    n_seg = 14
    for s in range(n_seg + 1):
        t = s / n_seg
        # Smooth cubic ease for XY + parabolic arch for Z
        u = t * t * (3.0 - 2.0 * t)
        x = p1[0] + (p2[0] - p1[0]) * u
        y = p1[1] + (p2[1] - p1[1]) * u
        z = (1.0 - t) * z0 + t * z1 + 4.0 * t * (1.0 - t) * (z_peak - 0.5 * (z0 + z1))
        pts.append((x, y, z))
    vb.add_polyline(pts, 0.62, rgb, shininess=0.42)


def _add_bench_cutting_mat_3d(
    vb: VrmlBuilder,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
) -> None:
    """Add a 10 mm / 50 mm calibrated ESD laboratory cutting mat at `z = BENCH_Z` under all boards."""
    x0 = math.floor(x_min / 10.0) * 10.0
    x1 = math.ceil(x_max / 10.0) * 10.0
    y0 = math.floor(y_min / 10.0) * 10.0
    y1 = math.ceil(y_max / 10.0) * 10.0
    pad = 8.0
    mw = (x1 - x0) + 2.0 * pad
    mh = (y1 - y0) + 2.0 * pad
    mcx = 0.5 * (x0 + x1)
    mcy = 0.5 * (y0 + y1)

    # Matte warm-slate ESD bench mat slab
    vb.add_box(mcx, mcy, BENCH_Z - 0.35, mw, mh, 0.65, (0.85, 0.88, 0.86), shininess=0.08)
    z_line = BENCH_Z + 0.015
    minor_clr = (0.64, 0.70, 0.68)
    major_clr = (0.38, 0.46, 0.46)
    txt_clr = (0.20, 0.25, 0.30)

    n_gx = int(round((x1 - x0) / 10.0))
    for i in range(n_gx + 1):
        gx = x0 + i * 10.0
        mm_x = i * 10
        is_maj = mm_x % 50 == 0
        vb.add_segment(
            (gx, y0, z_line),
            (gx, y1, z_line),
            0.22 if is_maj else 0.10,
            major_clr if is_maj else minor_clr,
            shininess=0.1,
            cap_spheres=False,
            n_sides=6,
        )
        if is_maj:
            _vrml_draw_label(vb, str(mm_x), gx, y0 - 3.8, z_line + 0.02, char_h=2.4, clr=txt_clr)

    n_gy = int(round((y1 - y0) / 10.0))
    for j in range(n_gy + 1):
        gy = y0 + j * 10.0
        mm_y = j * 10
        is_maj = mm_y % 50 == 0
        vb.add_segment(
            (x0, gy, z_line),
            (x1, gy, z_line),
            0.22 if is_maj else 0.10,
            major_clr if is_maj else minor_clr,
            shininess=0.1,
            cap_spheres=False,
            n_sides=6,
        )
        if is_maj and mm_y > 0:
            _vrml_draw_label(vb, str(mm_y), x0 - 4.4, gy, z_line + 0.02, char_h=2.3, clr=txt_clr)

    _vrml_draw_label(vb, "MM", x1 + 4.2, y0 - 3.8, z_line + 0.02, char_h=2.1, clr=txt_clr)


def make_bench_3d_fp(
    proj_slug: str,
    board_code: str,
    cable_bundles: Sequence[Tuple[Tuple[float, float], str, int, Tuple[float, float, float], float]],
    include_orin_and_rp2040: bool = False,
) -> str:
    """Create a 3D-only VRML bench fixture (`PYNQSDR:Bench_3D_<proj_slug>`) placed at perfboard `origin`.

    `cable_bundles`: list of `(perf_pad_pcb_xy, target_anchor_key, slot_idx, wire_rgb, arch_h)`.
    """
    spec = PERF_SPECS[board_code]
    ex1, ey1, ex2, ey2 = spec["edge"]
    ox, oy = spec["origin"]
    x_left_rel = ex1 - ox
    x_right_rel = ex2 - ox
    cy_rel_vrml = -0.5 * ((ey1 - oy) + (ey2 - oy))

    vb = VrmlBuilder()
    anchors: Dict[str, Tuple[float, float, float]] = {}

    if not include_orin_and_rp2040:
        # Place standalone pink Digilent PYNQ-Z1 24 mm to the RIGHT of the FR4 perfboard
        pynq_cx = x_right_rel + 24.0 + 43.5
        pynq_cy = cy_rel_vrml
        _add_bench_cutting_mat_3d(
            vb,
            x_left_rel - 16.0,
            pynq_cx + 48.0,
            min(-(ey2 - oy), pynq_cy - 63.0) - 6.0,
            max(-(ey1 - oy), pynq_cy + 63.0) + 6.0,
        )
        anchors.update(_add_digilent_pynq_z1_3d(vb, pynq_cx, pynq_cy, pmod_left=True))
    else:
        # Part 3 Heterogeneous Bench: PYNQ-Z1 on LEFT, SKV230 in CENTER, Jetson AGX Orin on RIGHT, RP2040 in FRONT
        pynq_cx = x_left_rel - 22.0 - 43.5
        orin_cx = x_right_rel + 22.0 + 88.0
        rp_cx = 0.5 * (x_left_rel + x_right_rel)
        rp_cy = -(ey2 - oy) - 22.0
        _add_bench_cutting_mat_3d(
            vb,
            pynq_cx - 48.0,
            orin_cx + 92.0,
            min(rp_cy - 14.0, cy_rel_vrml + 4.0 - 81.5) - 6.0,
            cy_rel_vrml + 4.0 + 102.0,
        )
        pynq_Anch = _add_digilent_pynq_z1_3d(vb, pynq_cx, cy_rel_vrml + 4.0, pmod_left=False)
        for k, v in pynq_Anch.items():
            anchors[f"pynq_{k}"] = v
        orin_Anch = _add_jetson_orin_3d(vb, orin_cx, cy_rel_vrml + 4.0)
        for k, v in orin_Anch.items():
            anchors[f"orin_{k}"] = v
        anchors["rp2040_hdr"] = _add_rp2040_tracer_3d(vb, rp_cx, rp_cy)

        # Direct cobalt-blue shielded Cat6a 1000BASE-T + IEEE 1588 PTPv2 cable between PYNQ-Z1 RJ45 & Orin RJ45
        p_eth1 = anchors["pynq_rj45"]
        p_eth2 = anchors["orin_rj45"]
        vb.add_box(p_eth1[0], p_eth1[1] + 5.0, p_eth1[2], 11.5, 12.0, 9.5, (0.14, 0.36, 0.78), shininess=0.4)
        vb.add_box(p_eth2[0], p_eth2[1] + 5.0, p_eth2[2], 11.5, 12.0, 9.5, (0.14, 0.36, 0.78), shininess=0.4)
        eth_pts = []
        for s in range(21):
            t = s / 20.0
            x = p_eth1[0] + (p_eth2[0] - p_eth1[0]) * t
            y = p_eth1[1] + 10.0 + (p_eth2[1] - p_eth1[1]) * t + 18.0 * math.sin(math.pi * t)
            z = p_eth1[2] + 12.0 * math.sin(math.pi * t)
            eth_pts.append((x, y, z))
        vb.add_polyline(eth_pts, 2.25, (0.14, 0.42, 0.86), shininess=0.48)

    for (px_abs, py_abs), target_key, slot_idx, rgb, arch_h in cable_bundles:
        vx1 = px_abs - ox
        vy1 = -(py_abs - oy)
        tx, ty, tz = anchors[target_key]
        if target_key == "rp2040_hdr":
            p2 = (tx + (slot_idx - 2.0) * PITCH, ty, tz)
        else:
            p2 = (tx, ty - (slot_idx - 2.0) * PITCH, tz)
        _add_dupont_wire_3d(vb, (vx1, vy1, 7.6), p2, rgb, arch_h=arch_h)

    fp_name = f"Bench_3D_{proj_slug}"
    wrl_name = f"{fp_name}.wrl"
    vb.save(SHAPES_DIR / wrl_name)
    write_mod_file11(
        PRETTY_DIR,
        fp_name,
        f"3D lab bench scene for {proj_slug}",
        pads_sexp=[],
        models_3d=[wrl_name],
        shapes_rel_prefix=SHAPES_REL,
        ns=NS,
        attr="board_only",
        extra_graphics=[],
    )
    return f"PYNQSDR:{fp_name}"


def build_all() -> None:
    PRETTY_DIR.mkdir(parents=True, exist_ok=True)
    SHAPES_DIR.mkdir(parents=True, exist_ok=True)
    for old_f in list(PRETTY_DIR.glob("*.kicad_mod")) + list(SHAPES_DIR.glob("*.wrl")):
        old_f.unlink()

    build_symbols()
    _build_perfboard_shells()
    _build_tht_passives()
    _build_rf_magnetics_and_filters()
    _build_adapters_and_modules()
    _build_perimeter_connectors()
    print(
        f"[OK] Built PYNQSDR KiCad 11 FR4 perfboard library: {SYM_PATH}, "
        f"{len(list(PRETTY_DIR.glob('*.kicad_mod')))} footprints, "
        f"{len(list(SHAPES_DIR.glob('*.wrl')))} 3D models."
    )


if __name__ == "__main__":
    build_all()
