#!/usr/bin/env python3
"""Centralized KiCad 11 symbol, dual-sided footprint, and 3D VRML library for `Radio_Circuits` (Parts 1–5).

Run once before building projects:
    /home/mfedchyk/opt/kicad-11/venv/bin/python Radio_Circuits/schematics/radiocourse_lib11.py
"""

from __future__ import annotations

import math
import pathlib
from typing import Dict, List, Sequence, Tuple

from kipy_engine11 import (
    VRML_MM_SCALE,
    VrmlBuilder,
    det_uuid,
    fp_circle_dual_fab,
    fp_line_dual_fab,
    fp_rect_dual_fab,
    make_box_symbol11,
    qstr,
    tht_pad11,
    write_mod_file11,
    write_sym_lib11,
)

SCHEM_ROOT = pathlib.Path(__file__).resolve().parent
LIBS_DIR = SCHEM_ROOT / "libs"
SYM_PATH = LIBS_DIR / "RadioCourse.kicad_sym"
PRETTY_DIR = LIBS_DIR / "RadioCourse.pretty"
SHAPES_DIR = LIBS_DIR / "RadioCourse.3dshapes"
SHAPES_REL = "${KIPRJMOD}/../libs/RadioCourse.3dshapes"
NS = "radiocourse11"

PITCH = 2.54
COL_UNITS: Dict[str, int] = {
    "+L": -3,
    "-L": -2,
    "a": 0,
    "b": 1,
    "c": 2,
    "d": 3,
    "e": 4,
    "f": 7,
    "g": 8,
    "h": 9,
    "i": 10,
    "j": 11,
    "+R": 13,
    "-R": 14,
}

TABLE_Z = -7.65
BB_TOP_Z = 0.85

# Hardware diffuse colors
CLR_TIN = (0.76, 0.78, 0.81)
CLR_GOLD = (0.86, 0.70, 0.22)
CLR_BRASS = (0.80, 0.64, 0.20)
CLR_COPPER = (0.78, 0.42, 0.18)
CLR_ENAMEL_RED = (0.80, 0.16, 0.14)
CLR_IC_BLACK = (0.13, 0.14, 0.16)
CLR_PCB_GREEN = (0.06, 0.42, 0.22)
CLR_PCB_PURPLE = (0.28, 0.14, 0.50)
CLR_PCB_BLUE = (0.10, 0.32, 0.62)
CLR_SHIELD = (0.78, 0.80, 0.83)


def bb_hole_xy(origin_xy: Tuple[float, float], col: str, row: int, max_rows: int = 30) -> Tuple[float, float]:
    """Convert breadboard coordinate (`a`..`j`, `+L`,`-L`,`+R`,`-R`, `1..max_rows`) to PCB `(x_mm, y_mm)`."""
    if not (1 <= row <= max_rows):
        raise ValueError(f"Row {row} out of range 1..{max_rows}")
    if col in ("+L", "-L", "+R", "-R"):
        if max_rows == 30 and (row % 6 == 0):
            raise ValueError(f"BB-801 power rail {col} skips row {row} (multiples of 6)")
        if max_rows == 63 and (row in (1, 63) or (row - 1) % 6 == 0 and row not in range(2, 62)):
            pass
    ox, oy = origin_xy
    return (round(ox + COL_UNITS[col] * PITCH, 4), round(oy + (row - 1) * PITCH, 4))


def bb_edge_rect_mm(origin_xy: Tuple[float, float], max_rows: int = 30) -> Tuple[float, float, float, float]:
    """Return exact `(x1_mm, y1_mm, x2_mm, y2_mm)` `Edge.Cuts` rectangle for `Global_BB801`/`BB102` placed at `origin_xy`."""
    ox, oy = origin_xy
    return (
        round(ox - 4.75 * PITCH, 4),
        round(oy - 1.65 * PITCH, 4),
        round(ox + 15.75 * PITCH, 4),
        round(oy + (max_rows + 0.65) * PITCH, 4),
    )


def bb_crop_box_mm(origin_xy: Tuple[float, float], max_rows: int = 30) -> Tuple[float, float, float, float]:
    """Return `(x1, y1, x2, y2)` crop box including outer coordinate rulers for per-node SVG/PNG export."""
    x1, y1, x2, y2 = bb_edge_rect_mm(origin_xy, max_rows)
    return (round(x1 - 9.0, 2), round(y1 - 8.5, 2), round(x2 + 9.0, 2), round(y2 + 8.5, 2))


def bb_strip_x_corridor(origin_x: float, side: str) -> float:
    """Return off-hole inter-column routing X coordinate if needed, or exact strip pad X."""
    return origin_x + (2.0 if side == "L" else 9.0) * PITCH


# ---------------------------------------------------------------------------
# 1. Build `RadioCourse.kicad_sym` (KiCad 11.0, all pins on exact 2.54 mm grid)
# ---------------------------------------------------------------------------


def build_symbols() -> None:
    syms: List[str] = []

    # 1. PAM8403 Stereo Class-D Audio Amplifier Module
    syms.append(
        make_box_symbol11(
            "PAM8403",
            "U",
            15.24,
            15.24,
            [
                ("1", "VDD", "power_in", "L", 5.08),
                ("2", "LIN", "input", "L", 0.0),
                ("3", "GND", "power_in", "L", -5.08),
                ("4", "ROUT+", "output", "R", 2.54),
                ("5", "ROUT-", "output", "R", -2.54),
            ],
            "RadioCourse:Module_PAM8403",
        )
    )

    # 2. 3.5 mm TRS Stereo Audio Jack (KLS1-TSJ3.5-006A)
    syms.append(
        make_box_symbol11(
            "Jack_35mm_TRS",
            "XS",
            10.16,
            10.16,
            [
                ("1", "TIP_L", "passive", "L", 2.54),
                ("2", "RING_R", "passive", "L", 0.0),
                ("3", "SLEEVE", "passive", "L", -2.54),
            ],
            "RadioCourse:Jack_35mm_TRS_Perim",
        )
    )

    # 3. Pico 2 WH — Part 2 Lab 1 Near-Field Beacon
    syms.append(
        make_box_symbol11(
            "Pico2_WH_Beacon",
            "U",
            20.32,
            15.24,
            [
                ("39", "VSYS", "power_in", "L", 5.08),
                ("36", "3V3", "power_out", "L", 0.0),
                ("38", "GND", "power_in", "L", -5.08),
                ("19", "GP14_RF", "output", "R", 5.08),
                ("4", "GP2_LED", "output", "R", -2.54),
            ],
            "RadioCourse:Pico2_WH_DIP40",
        )
    )

    # 4. Pico 2 WH — Part 2 Lab 2 Audio ADC + AGC + PWM
    syms.append(
        make_box_symbol11(
            "Pico2_WH_DSP",
            "U",
            25.40,
            25.40,
            [
                ("39", "VSYS", "power_in", "L", 10.16),
                ("36", "3V3", "power_out", "L", 5.08),
                ("31", "GP26_ADC0", "input", "L", -2.54),
                ("33", "AGND", "power_in", "L", -7.62),
                ("38", "GND", "power_in", "L", -10.16),
                ("20", "GP15_PWM", "output", "R", 7.62),
                ("4", "GP2_LED1", "output", "R", 0.0),
                ("5", "GP3_LED2", "output", "R", -5.08),
                ("9", "GP6_LED3", "output", "R", -10.16),
            ],
            "RadioCourse:Pico2_WH_DIP40",
        )
    )

    # 5. Si5351A I2C Clock Synthesizer Breakout
    syms.append(
        make_box_symbol11(
            "Si5351A_Module",
            "U",
            15.24,
            20.32,
            [
                ("1", "VIN", "power_in", "L", 7.62),
                ("2", "SCL", "input", "L", 2.54),
                ("3", "SDA", "bidirectional", "L", -2.54),
                ("4", "GND", "power_in", "L", -7.62),
                ("5", "CLK0", "output", "R", 5.08),
                ("6", "CLK1", "output", "R", -2.54),
            ],
            "RadioCourse:Si5351A_Breakout_6Pin",
        )
    )

    # 6. Rotary Encoder Module (2.54 mm 5-pin)
    syms.append(
        make_box_symbol11(
            "Encoder_Module",
            "S",
            15.24,
            15.24,
            [
                ("1", "VCC", "power_in", "L", 5.08),
                ("2", "GND", "power_in", "L", -5.08),
                ("3", "CLK", "output", "R", 5.08),
                ("4", "DT", "output", "R", 0.0),
                ("5", "SW", "output", "R", -5.08),
            ],
            "RadioCourse:Encoder_KY040_5Pin",
        )
    )

    # 7. CD4066BE Quad Analog Switch DIP-14
    syms.append(
        make_box_symbol11(
            "CD4066BE_Quad",
            "U",
            20.32,
            30.48,
            [
                ("14", "VDD", "power_in", "L", 12.70),
                ("1", "INA", "passive", "L", 7.62),
                ("13", "CTLA", "input", "L", 5.08),
                ("4", "INB", "passive", "L", 0.0),
                ("5", "CTLB", "input", "L", -2.54),
                ("8", "INC", "passive", "L", -7.62),
                ("6", "CTLC", "input", "L", -10.16),
                ("11", "IND", "passive", "L", -12.70),
                ("7", "VSS", "power_in", "L", -15.24),
                ("2", "OUTA", "passive", "R", 7.62),
                ("3", "OUTB", "passive", "R", 0.0),
                ("9", "OUTC", "passive", "R", -7.62),
                ("10", "OUTD", "passive", "R", -10.16),
                ("12", "CTLD", "input", "R", -12.70),
            ],
            "RadioCourse:DIP14_CD4066BE",
        )
    )

    # 8. MCP602-I/P Dual CMOS Op-Amp DIP-8
    syms.append(
        make_box_symbol11(
            "MCP602_DIP8",
            "U",
            20.32,
            20.32,
            [
                ("8", "VDD", "power_in", "L", 7.62),
                ("3", "IN1+", "input", "L", 5.08),
                ("2", "IN1-", "input", "L", 2.54),
                ("5", "IN2+", "input", "L", -2.54),
                ("6", "IN2-", "input", "L", -5.08),
                ("4", "VSS", "power_in", "L", -7.62),
                ("1", "OUT1", "output", "R", 5.08),
                ("7", "OUT2", "output", "R", -5.08),
            ],
            "RadioCourse:DIP8_MCP602",
        )
    )

    # 9. Pico 2 WH — Part 3 Lab 1 Single-Channel Heterodyne
    syms.append(
        make_box_symbol11(
            "Pico2_WH_Het1",
            "U",
            25.40,
            30.48,
            [
                ("39", "VSYS", "power_in", "L", 12.70),
                ("36", "3V3", "power_out", "L", 7.62),
                ("31", "GP26_ADC0", "input", "L", 2.54),
                ("14", "GP10_E1A", "input", "L", -2.54),
                ("15", "GP11_E1B", "input", "L", -5.08),
                ("16", "GP12_E2A", "input", "L", -7.62),
                ("17", "GP13_E2B", "input", "L", -10.16),
                ("6", "GP4_SDA", "bidirectional", "R", 10.16),
                ("7", "GP5_SCL", "output", "R", 7.62),
                ("20", "GP15_PWM", "output", "R", 0.0),
                ("33", "AGND", "power_in", "R", -7.62),
                ("38", "GND", "power_in", "R", -12.70),
            ],
            "RadioCourse:Pico2_WH_DIP40",
        )
    )

    # 10. Pico 2 WH — Part 3 Lab 2 Dual-Channel I/Q Tayloe SDR
    syms.append(
        make_box_symbol11(
            "Pico2_WH_IQSDR",
            "U",
            25.40,
            30.48,
            [
                ("39", "VSYS", "power_in", "L", 12.70),
                ("36", "3V3", "power_out", "L", 7.62),
                ("31", "GP26_ADCI", "input", "L", 2.54),
                ("32", "GP27_ADCQ", "input", "L", 0.0),
                ("14", "GP10_E1A", "input", "L", -5.08),
                ("15", "GP11_E1B", "input", "L", -7.62),
                ("16", "GP12_E2A", "input", "L", -10.16),
                ("17", "GP13_E2B", "input", "L", -12.70),
                ("6", "GP4_SDA", "bidirectional", "R", 10.16),
                ("7", "GP5_SCL", "output", "R", 7.62),
                ("20", "GP15_PWM", "output", "R", 0.0),
                ("33", "AGND", "power_in", "R", -7.62),
                ("38", "GND", "power_in", "R", -12.70),
            ],
            "RadioCourse:Pico2_WH_DIP40",
        )
    )

    # 11. Ebyte E22-900M22S (SX1262 SPI) on 2.54 mm Adapter (Parts 4 & 5)
    syms.append(
        make_box_symbol11(
            "E22_900M22S_Adapter",
            "U",
            25.40,
            30.48,
            [
                ("1", "VCC", "power_in", "L", 12.70),
                ("2", "NSS", "input", "L", 7.62),
                ("3", "SCK", "input", "L", 5.08),
                ("4", "MOSI", "input", "L", 2.54),
                ("5", "MISO", "output", "L", 0.0),
                ("6", "BUSY", "output", "L", -2.54),
                ("7", "DIO1", "output", "L", -5.08),
                ("8", "NRST", "input", "L", -7.62),
                ("9", "RXEN", "input", "L", -10.16),
                ("10", "TXEN", "input", "L", -12.70),
                ("12", "ANT_SMA", "passive", "R", 7.62),
                ("11", "GND", "power_in", "R", -12.70),
            ],
            "RadioCourse:E22_900M22S_Adapter12",
        )
    )

    # 12. Pico 2 WH — Parts 4 & 5 LoRa Packet & Crypto Node (used identically on Node A & Node B!)
    syms.append(
        make_box_symbol11(
            "Pico2_WH_LoRa",
            "U",
            25.40,
            35.56,
            [
                ("39", "VSYS", "power_in", "L", 15.24),
                ("36", "3V3", "power_out", "L", 10.16),
                ("20", "GP15_PWM", "output", "L", 2.54),
                ("4", "GP2_PASS", "output", "L", -2.54),
                ("5", "GP3_FAIL", "output", "L", -7.62),
                ("9", "GP6_ZERO", "input", "L", -12.70),
                ("38", "GND", "power_in", "L", -15.24),
                ("22", "GP17_NSS", "output", "R", 12.70),
                ("24", "GP18_SCK", "output", "R", 10.16),
                ("25", "GP19_MOSI", "output", "R", 7.62),
                ("21", "GP16_MISO", "input", "R", 5.08),
                ("26", "GP20_BUSY", "input", "R", 0.0),
                ("27", "GP21_DIO1", "input", "R", -2.54),
                ("29", "GP22_NRST", "output", "R", -5.08),
                ("19", "GP14_RXEN", "output", "R", -10.16),
                ("17", "GP13_TXEN", "output", "R", -12.70),
            ],
            "RadioCourse:Pico2_WH_DIP40",
        )
    )

    # 13. Tapped Ferrite Loopstick / HF Tank Coil (1=TOP, 2=TAP, 3=GND)
    syms.append(
        make_box_symbol11(
            "Ferrite_Loopstick_Tapped",
            "L",
            10.16,
            15.24,
            [
                ("1", "TOP", "passive", "T", 0.0),
                ("2", "TAP", "passive", "R", 0.0),
                ("3", "GND", "passive", "B", 0.0),
            ],
            "RadioCourse:L_Ferrite_Loopstick_3Pin_V",
        )
    )

    write_sym_lib11(SYM_PATH, syms)


# ---------------------------------------------------------------------------
# 2. Breadboard Shells (`Global_BB801` 30-row & `Global_BB102` 63-row)
# ---------------------------------------------------------------------------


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
    "+": ((0.1, 0.5, 0.9, 0.5), (0.5, 0.15, 0.5, 0.85)),
    "-": ((0.15, 0.5, 0.85, 0.5),),
    "a": ((0.1, 0.65, 0.9, 0.65), (0.9, 0.65, 0.9, 0), (0.9, 0.35, 0.1, 0.35), (0.1, 0.35, 0.1, 0), (0.1, 0, 0.9, 0)),
    "b": ((0.1, 1, 0.1, 0), (0.1, 0.58, 0.9, 0.58), (0.9, 0.58, 0.9, 0), (0.9, 0, 0.1, 0)),
    "c": ((0.9, 0.6, 0.1, 0.6), (0.1, 0.6, 0.1, 0), (0.1, 0, 0.9, 0)),
    "d": ((0.9, 1, 0.9, 0), (0.9, 0.58, 0.1, 0.58), (0.1, 0.58, 0.1, 0), (0.1, 0, 0.9, 0)),
    "e": ((0.1, 0.32, 0.9, 0.32), (0.9, 0.32, 0.9, 0.62), (0.9, 0.62, 0.1, 0.62), (0.1, 0.62, 0.1, 0), (0.1, 0, 0.9, 0)),
    "f": ((0.85, 1, 0.35, 1), (0.35, 1, 0.35, 0), (0.1, 0.58, 0.75, 0.58)),
    "g": ((0.9, 0.6, 0.1, 0.6), (0.1, 0.6, 0.1, 0.1), (0.1, 0.1, 0.9, 0.1), (0.9, 0.6, 0.9, -0.25), (0.9, -0.25, 0.15, -0.25)),
    "h": ((0.1, 1, 0.1, 0), (0.1, 0.58, 0.9, 0.58), (0.9, 0.58, 0.9, 0)),
    "i": ((0.5, 0, 0.5, 0.62), (0.5, 0.82, 0.5, 0.96)),
    "j": ((0.65, 0.62, 0.65, -0.22), (0.65, -0.22, 0.2, -0.22), (0.65, 0.82, 0.65, 0.96)),
}


def _vrml_draw_label(
    vb: VrmlBuilder,
    text: str,
    cx_vrml: float,
    cy_vrml: float,
    z_top: float,
    char_h: float = 1.05,
    clr: Tuple[float, float, float] = (0.16, 0.21, 0.30),
) -> None:
    """Render crisp 3D molded coordinate ink text on the VRML breadboard surface."""
    char_w = char_h * 0.62
    adv = char_w * 1.32
    stroke_r = max(0.065, char_h * 0.085)
    total_w = len(text) * adv - (adv - char_w)
    x0 = cx_vrml - 0.5 * total_w
    y0 = cy_vrml - 0.5 * char_h
    for idx, ch in enumerate(text):
        segs = _VRML_GLYPHS.get(ch, ())
        ox = x0 + idx * adv
        for sx1, sy1, sx2, sy2 in segs:
            p1 = (ox + sx1 * char_w, y0 + sy1 * char_h, z_top)
            p2 = (ox + sx2 * char_w, y0 + sy2 * char_h, z_top)
            vb.add_segment(p1, p2, stroke_r, clr, shininess=0.15, cap_spheres=False, n_sides=6)


def _build_breadboard_fp_and_3d(fp_name: str, max_rows: int, descr: str) -> None:
    """Build solderless breadboard shell with:
    - Full socket matrix on `Eco1.User` (rendered as `#B8C4D0` in SVG)
    - Outer coordinate rulers on `F.Fab` and mirrored `B.Fab` CLEAR of all connector overhangs
    - Molded `F.SilkS` rails & row ticks inside `Edge.Cuts`
    - Detailed white ABS 3D VRML model (`Global_BB801_Shell.wrl` / `Global_BB102_Shell.wrl`)
    """
    x_left_pcb = -4.75 * PITCH    # -12.065 mm
    x_right_pcb = 15.75 * PITCH   # +40.005 mm -> width = 52.07 mm
    y_top_pcb = -1.65 * PITCH     # -4.191 mm
    y_bot_pcb = (max_rows + 0.65) * PITCH

    vb = VrmlBuilder()
    abs_white = (0.955, 0.955, 0.945)
    abs_cream = (0.905, 0.905, 0.890)
    ravine_x_center = 5.5 * PITCH
    ravine_w = 1.85 * PITCH
    cy_vrml = -0.5 * (y_top_pcb + y_bot_pcb)
    body_h = y_bot_pcb - y_top_pcb
    full_w = x_right_pcb - x_left_pcb
    cx_vrml = 0.5 * (x_left_pcb + x_right_pcb)

    # Solid lower ABS base covering FR4 PCB plane
    vb.add_box(cx_vrml, cy_vrml, 0.5 * (TABLE_Z + 0.12), full_w, body_h, 0.12 - TABLE_Z, abs_white, shininess=0.22)
    left_deck_x1 = ravine_x_center - 0.5 * ravine_w
    vb.add_box(
        0.5 * (x_left_pcb + left_deck_x1),
        cy_vrml,
        0.5 * (0.12 + BB_TOP_Z),
        left_deck_x1 - x_left_pcb,
        body_h,
        BB_TOP_Z - 0.12,
        abs_white,
        shininess=0.22,
    )
    right_deck_x0 = ravine_x_center + 0.5 * ravine_w
    vb.add_box(
        0.5 * (right_deck_x0 + x_right_pcb),
        cy_vrml,
        0.5 * (0.12 + BB_TOP_Z),
        x_right_pcb - right_deck_x0,
        body_h,
        BB_TOP_Z - 0.12,
        abs_white,
        shininess=0.22,
    )
    vb.add_box(ravine_x_center, cy_vrml, 0.14, ravine_w, body_h - 1.2, 0.06, abs_cream, shininess=0.15)

    for seam_u in (-1.05, 12.05):
        vb.add_box(seam_u * PITCH, cy_vrml, BB_TOP_Z - 0.06, 0.30, body_h - 0.8, 0.14, (0.82, 0.82, 0.80), shininess=0.1)

    rail_y_top = -0.3 * PITCH
    rail_y_bot = (max_rows - 1.7) * PITCH
    rail_len = rail_y_bot - rail_y_top
    rail_cy_vrml = -0.5 * (rail_y_top + rail_y_bot)
    red_paint = (0.84, 0.18, 0.18)
    blue_paint = (0.14, 0.38, 0.78)
    vb.add_box((-3.62) * PITCH, rail_cy_vrml, BB_TOP_Z + 0.012, 0.42, rail_len, 0.025, red_paint, shininess=0.2)
    vb.add_box((-1.38) * PITCH, rail_cy_vrml, BB_TOP_Z + 0.012, 0.42, rail_len, 0.025, blue_paint, shininess=0.2)
    vb.add_box((12.38) * PITCH, rail_cy_vrml, BB_TOP_Z + 0.012, 0.42, rail_len, 0.025, red_paint, shininess=0.2)
    vb.add_box((14.62) * PITCH, rail_cy_vrml, BB_TOP_Z + 0.012, 0.42, rail_len, 0.025, blue_paint, shininess=0.2)

    socket_dark = (0.16, 0.17, 0.19)
    bevel_gray = (0.76, 0.77, 0.75)

    gfx: List[str] = []

    def has_rail_hole(r: int) -> bool:
        if max_rows == 30:
            return (r % 6) != 0
        # BB-102: 10 groups of 5 holes separated by 1-row gaps around rows 2..61
        if r in (1, 63):
            return False
        pos_in_60 = r - 2  # 0..60
        if pos_in_60 == 30:
            return False
        blk = pos_in_60 if pos_in_60 < 30 else (pos_in_60 - 1)
        return (blk % 6) != 5

    for r in range(1, max_rows + 1):
        py = round((r - 1) * PITCH, 4)
        for col in ("a", "b", "c", "d", "e", "f", "g", "h", "i", "j"):
            px = round(COL_UNITS[col] * PITCH, 4)
            vx, vy = px, -py
            vb.add_box(vx, vy, BB_TOP_Z - 0.01, 1.24, 1.24, 0.05, bevel_gray, shininess=0.15)
            vb.add_box(vx, vy, BB_TOP_Z + 0.008, 0.90, 0.90, 0.03, socket_dark, shininess=0.05)
            gfx.append(
                f'\t(fp_circle (center {px:g} {py:g}) (end {px + 0.46:g} {py:g}) '
                f'(stroke (width 0.08) (type solid)) (fill yes) (layer "Eco1.User") '
                f'(uuid "{det_uuid(NS, f"{fp_name}-h-{col}-{r}")}"))'
            )
        if has_rail_hole(r):
            for col in ("+L", "-L", "+R", "-R"):
                px = round(COL_UNITS[col] * PITCH, 4)
                vx, vy = px, -py
                vb.add_box(vx, vy, BB_TOP_Z - 0.01, 1.24, 1.24, 0.05, bevel_gray, shininess=0.15)
                vb.add_box(vx, vy, BB_TOP_Z + 0.008, 0.90, 0.90, 0.03, socket_dark, shininess=0.05)
                gfx.append(
                    f'\t(fp_circle (center {px:g} {py:g}) (end {px + 0.46:g} {py:g}) '
                    f'(stroke (width 0.08) (type solid)) (fill yes) (layer "Eco1.User") '
                    f'(uuid "{det_uuid(NS, f"{fp_name}-hr-{col}-{r}")}"))'
                )

    # 3D molded ink coordinate labels & row ticks right on top of the VRML ABS surface (`BB_TOP_Z + 0.022`)
    # so every 3D raytraced render (`*-3d.png`) clearly displays the full breadboard coordinate grid!
    ink_clr = (0.15, 0.20, 0.29)
    ink_z = BB_TOP_Z + 0.022
    col_labels = [("+L", "+"), ("-L", "-")] + [(c, c) for c in "abcdefghij"] + [("+R", "+"), ("-R", "-")]
    for col_key, lbl in col_labels:
        px = round(COL_UNITS[col_key] * PITCH, 4)
        for py_hdr in (-1.08 * PITCH, (max_rows - 0.02) * PITCH):
            _vrml_draw_label(vb, lbl, px, -py_hdr, ink_z, char_h=1.08, clr=ink_clr)

    for r in range(1, max_rows + 1):
        py = round((r - 1) * PITCH, 4)
        is_major = (r == 1) or (r % 5 == 0) or (r == max_rows)
        tick_w = 0.70 if is_major else 0.38
        vb.add_box(x_left_pcb + 0.55 + 0.5 * tick_w, -py, ink_z, tick_w, 0.14, 0.02, ink_clr, shininess=0.1)
        vb.add_box(x_right_pcb - 0.55 - 0.5 * tick_w, -py, ink_z, tick_w, 0.14, 0.02, ink_clr, shininess=0.1)
        if is_major:
            _vrml_draw_label(vb, str(r), 5.5 * PITCH, -py, ink_z, char_h=0.95, clr=ink_clr)

    wrl_name = f"{fp_name}_Shell.wrl"
    vb.save(SHAPES_DIR / wrl_name)

    # Central ravine & power-rail separator lines on F.Fab & B.Fab
    gfx.extend(fp_rect_dual_fab(x_left_pcb, y_top_pcb, x_right_pcb, y_bot_pcb, NS, f"{fp_name}-body", 0.18))
    gfx.extend(fp_line_dual_fab(4.6 * PITCH, y_top_pcb, 4.6 * PITCH, y_bot_pcb, NS, f"{fp_name}-ravL", 0.12))
    gfx.extend(fp_line_dual_fab(6.4 * PITCH, y_top_pcb, 6.4 * PITCH, y_bot_pcb, NS, f"{fp_name}-ravR", 0.12))
    gfx.extend(fp_line_dual_fab(-1.05 * PITCH, y_top_pcb, -1.05 * PITCH, y_bot_pcb, NS, f"{fp_name}-seamL", 0.12))
    gfx.extend(fp_line_dual_fab(12.05 * PITCH, y_top_pcb, 12.05 * PITCH, y_bot_pcb, NS, f"{fp_name}-seamR", 0.12))

    # OUTER coordinate ruler bars on F.Fab & mirrored B.Fab (placed 6.6..7.0 mm outside Edge.Cuts so
    # overhanging USB / SMA / TRS perimeter connectors NEVER touch or overlap the rulers!)
    ruler_y_top = y_top_pcb - 6.6
    ruler_y_bot = y_bot_pcb + 6.6
    ruler_x_left = x_left_pcb - 7.0
    ruler_x_right = x_right_pcb + 7.0

    col_labels = [("+L", "+"), ("-L", "-")] + [(c, c) for c in "abcdefghij"] + [("+R", "+"), ("-R", "-")]
    for col_key, lbl in col_labels:
        px = round(COL_UNITS[col_key] * PITCH, 4)
        for ry, tick_dir in ((ruler_y_top, 1.0), (ruler_y_bot, -1.0)):
            gfx.extend(fp_line_dual_fab(px, ry + tick_dir * 1.1, px, ry + tick_dir * 2.1, NS, f"{fp_name}-ctk-{col_key}-{ry}", 0.13))
            gfx.append(
                f'\t(fp_text user "{lbl}" (at {px:g} {ry:g} 0) (layer "F.Fab") '
                f'(uuid "{det_uuid(NS, f"{fp_name}-cf-{col_key}-{ry}")}") '
                f'(effects (font (size 1.15 1.15) (thickness 0.17))))'
            )
            gfx.append(
                f'\t(fp_text user "{lbl}" (at {px:g} {ry:g} 0) (layer "B.Fab") '
                f'(uuid "{det_uuid(NS, f"{fp_name}-cb-{col_key}-{ry}")}") '
                f'(effects (font (size 1.15 1.15) (thickness 0.17)) (justify mirror)))'
            )

    for r in range(1, max_rows + 1):
        py = round((r - 1) * PITCH, 4)
        is_major = (r == 1) or (r % 5 == 0) or (r == max_rows)
        tlen = 1.5 if is_major else 0.75
        gfx.extend(fp_line_dual_fab(ruler_x_left + 1.6, py, ruler_x_left + 1.6 + tlen, py, NS, f"{fp_name}-rtL-{r}", 0.13))
        gfx.extend(fp_line_dual_fab(ruler_x_right - 1.6 - tlen, py, ruler_x_right - 1.6, py, NS, f"{fp_name}-rtR-{r}", 0.13))
        if is_major:
            for rx in (ruler_x_left, ruler_x_right):
                gfx.append(
                    f'\t(fp_text user "{r}" (at {rx:g} {py:g} 0) (layer "F.Fab") '
                    f'(uuid "{det_uuid(NS, f"{fp_name}-rf-{r}-{rx}")}") '
                    f'(effects (font (size 1.1 1.1) (thickness 0.16))))'
                )
                gfx.append(
                    f'\t(fp_text user "{r}" (at {rx:g} {py:g} 0) (layer "B.Fab") '
                    f'(uuid "{det_uuid(NS, f"{fp_name}-rb-{r}-{rx}")}") '
                    f'(effects (font (size 1.1 1.1) (thickness 0.16)) (justify mirror)))'
                )

    write_mod_file11(
        PRETTY_DIR,
        fp_name,
        descr,
        pads_sexp=[],
        models_3d=[wrl_name],
        shapes_rel_prefix=SHAPES_REL,
        ns=NS,
        attr="board_only",
        extra_graphics=gfx,
    )


def bb_edge_bounds(origin_xy: Tuple[float, float], max_rows: int = 30) -> Tuple[float, float, float, float]:
    ox, oy = origin_xy
    return (
        round(ox - 4.75 * PITCH, 4),
        round(oy - 1.65 * PITCH, 4),
        round(ox + 15.75 * PITCH, 4),
        round(oy + (max_rows + 0.65) * PITCH, 4),
    )


def bb_Visual_crop_bounds(origin_xy: Tuple[float, float], max_rows: int = 30) -> Tuple[float, float, float, float]:
    """Full visual crop box including outer coordinate rulers for per-node PNGs in Parts 4–5."""
    x1, y1, x2, y2 = bb_edge_bounds(origin_xy, max_rows)
    return (x1 - 8.8, y1 - 8.4, x2 + 8.8, y2 + 8.4)


# ---------------------------------------------------------------------------
# 3. Discrete Components, Coils, Modules, and Perimeter Connectors
# ---------------------------------------------------------------------------


def _build_resistor_span(span_holes: int, vertical: bool = False) -> None:
    dx = 0.0 if vertical else round(span_holes * PITCH, 4)
    dy = round(span_holes * PITCH, 4) if vertical else 0.0
    orient_tag = "V" if vertical else "H"
    fp_name = f"R_Axial_Span{span_holes}{orient_tag}"

    vb = VrmlBuilder()
    p1 = (0.0, 0.0)
    p2 = (dx, -dy)
    span_mm = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    z_body = 2.6 if span_mm >= 5.0 else 3.5
    ux, uy = (p2[0] - p1[0]) / span_mm, (p2[1] - p1[1]) / span_mm
    mx, my = 0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1])
    body_len = min(4.0, span_mm * 0.68) if span_mm >= 5.0 else 2.3
    body_r = 0.92
    b1 = (mx - 0.5 * body_len * ux, my - 0.5 * body_len * uy, z_body)
    b2 = (mx + 0.5 * body_len * ux, my + 0.5 * body_len * uy, z_body)
    vb.add_polyline([(p1[0], p1[1], -1.2), (p1[0], p1[1], z_body), b1], 0.26, CLR_TIN)
    vb.add_polyline([(p2[0], p2[1], -1.2), (p2[0], p2[1], z_body), b2], 0.26, CLR_TIN)
    vb.add_segment(b1, b2, body_r, (0.20, 0.56, 0.80), shininess=0.38)
    bands = [(0.50, 0.24, 0.08), (0.12, 0.12, 0.14), (0.82, 0.12, 0.12), (0.50, 0.24, 0.08)]
    for idx, bclr in enumerate(bands):
        t = -0.34 + 0.68 * (idx / 3.0)
        c0 = (mx + (t - 0.045) * body_len * ux, my + (t - 0.045) * body_len * uy, z_body)
        c1 = (mx + (t + 0.045) * body_len * ux, my + (t + 0.045) * body_len * uy, z_body)
        vb.add_segment(c0, c1, body_r + 0.035, bclr, shininess=0.3, cap_spheres=False)
    vb.save(SHAPES_DIR / f"{fp_name}.wrl")

    if vertical:
        gfx = fp_rect_dual_fab(-0.95, 0.22 * dy, 0.95, 0.78 * dy, NS, fp_name)
    else:
        gfx = fp_rect_dual_fab(0.22 * dx, -0.95, 0.78 * dx, 0.95, NS, fp_name)
    pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", dx, dy, NS)]
    write_mod_file11(PRETTY_DIR, fp_name, f"0.25W 1% axial resistor span {span_holes}", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def _build_ceramic_cap_span(span_holes: int, vertical: bool = False) -> None:
    dx = 0.0 if vertical else round(span_holes * PITCH, 4)
    dy = round(span_holes * PITCH, 4) if vertical else 0.0
    orient_tag = "V" if vertical else "H"
    fp_name = f"C_Disc_Span{span_holes}{orient_tag}"

    vb = VrmlBuilder()
    p1 = (0.0, 0.0)
    p2 = (dx, -dy)
    mx, my = 0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1])
    z_leg = 2.6
    vb.add_polyline([(p1[0], p1[1], -1.2), (p1[0], p1[1], z_leg), (mx, my, z_leg + 0.9)], 0.24, CLR_TIN)
    vb.add_polyline([(p2[0], p2[1], -1.2), (p2[0], p2[1], z_leg), (mx, my, z_leg + 0.9)], 0.24, CLR_TIN)
    ang = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
    tan_clr = (0.82, 0.62, 0.34)
    vb.add_box(mx, my, z_leg + 2.3, 3.6, 2.0, 3.2, tan_clr, shininess=0.35, rot=(0, 0, 1, ang))
    vb.add_sphere(mx, my, z_leg + 3.1, 1.0, tan_clr, shininess=0.35)
    vb.save(SHAPES_DIR / f"{fp_name}.wrl")

    cx_pcb, cy_pcb = 0.5 * dx, 0.5 * dy
    if vertical:
        gfx = fp_rect_dual_fab(cx_pcb - 0.9, cy_pcb - 1.5, cx_pcb + 0.9, cy_pcb + 1.5, NS, fp_name)
    else:
        gfx = fp_rect_dual_fab(cx_pcb - 1.5, cy_pcb - 0.9, cx_pcb + 1.5, cy_pcb + 0.9, NS, fp_name)
    pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", dx, dy, NS)]
    write_mod_file11(PRETTY_DIR, fp_name, f"Ceramic MLCC/disc capacitor span {span_holes}", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def _build_elec_cap_span(span_holes: int, vertical: bool = False) -> None:
    dx = 0.0 if vertical else round(span_holes * PITCH, 4)
    dy = round(span_holes * PITCH, 4) if vertical else 0.0
    orient_tag = "V" if vertical else "H"
    fp_name = f"CP_Radial_Span{span_holes}{orient_tag}"

    vb = VrmlBuilder()
    vb.add_cylinder_z(0.0, 0.0, -1.2, 2.0, 0.28, CLR_TIN)
    vb.add_cylinder_z(dx, -dy, -1.2, 2.0, 0.28, CLR_TIN)
    cx, cy = 0.5 * dx, -0.5 * dy
    vb.add_cylinder_z(cx, cy, 1.8, 11.2, 2.9, (0.12, 0.15, 0.22), shininess=0.45)
    vb.add_cylinder_z(cx, cy, 11.2, 11.35, 2.6, (0.82, 0.84, 0.86), shininess=0.75)
    vb.save(SHAPES_DIR / f"{fp_name}.wrl")

    gfx = fp_circle_dual_fab(0.5 * dx, 0.5 * dy, 2.8, NS, fp_name)
    pads = [tht_pad11("1", 0.0, 0.0, NS, shape="rect"), tht_pad11("2", dx, dy, NS, shape="circle")]
    write_mod_file11(PRETTY_DIR, fp_name, f"Radial electrolytic capacitor span {span_holes}", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def _build_schottky_diode_span(span_holes: int, vertical: bool = False) -> None:
    """1N5711 DO-35 Schottky RF diode: KiCad `Device:D_Schottky` has Pin 1 = Cathode (K), Pin 2 = Anode (A)."""
    dx = 0.0 if vertical else round(span_holes * PITCH, 4)
    dy = round(span_holes * PITCH, 4) if vertical else 0.0
    orient_tag = "V" if vertical else "H"
    fp_name = f"D_DO35_Span{span_holes}{orient_tag}"

    vb = VrmlBuilder()
    p1 = (0.0, 0.0)
    p2 = (dx, -dy)
    span_mm = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    z_body = 2.8
    ux, uy = (p2[0] - p1[0]) / span_mm, (p2[1] - p1[1]) / span_mm
    mx, my = 0.5 * (p1[0] + p2[0]), 0.5 * (p1[1] + p2[1])
    blen = min(3.6, span_mm * 0.65)
    b1 = (mx - 0.5 * blen * ux, my - 0.5 * blen * uy, z_body)
    b2 = (mx + 0.5 * blen * ux, my + 0.5 * blen * uy, z_body)
    vb.add_polyline([(0, 0, -1.2), (0, 0, z_body), b1], 0.25, CLR_TIN)
    vb.add_polyline([(p2[0], p2[1], -1.2), (p2[0], p2[1], z_body), b2], 0.25, CLR_TIN)
    # Amber glass DO-35 body + black cathode band near Pin 1 (0,0)
    vb.add_segment(b1, b2, 0.88, (0.86, 0.44, 0.14), shininess=0.72, transparency=0.15)
    c_band = (b1[0] + 0.22 * blen * ux, b1[1] + 0.22 * blen * uy, z_body)
    vb.add_segment(b1, c_band, 0.92, (0.10, 0.10, 0.12), shininess=0.4, cap_spheres=False)
    vb.save(SHAPES_DIR / f"{fp_name}.wrl")

    if vertical:
        gfx = fp_rect_dual_fab(-0.85, 0.22 * dy, 0.85, 0.78 * dy, NS, fp_name)
    else:
        gfx = fp_rect_dual_fab(0.22 * dx, -0.85, 0.78 * dx, 0.85, NS, fp_name)
    pads = [tht_pad11("1", 0.0, 0.0, NS, shape="rect"), tht_pad11("2", dx, dy, NS, shape="circle")]
    write_mod_file11(PRETTY_DIR, fp_name, f"1N5711 DO-35 Schottky diode span {span_holes}", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def _build_led_fps() -> None:
    """KiCad `Device:LED` has Pin 1 = Cathode (-), Pin 2 = Anode (+)."""
    colors = {
        "Red": (0.88, 0.12, 0.14),
        "Grn": (0.10, 0.78, 0.28),
        "Ylw": (0.94, 0.74, 0.08),
    }
    for cname, rgb in colors.items():
        for vertical in (True, False):
            dx = 0.0 if vertical else PITCH
            dy = PITCH if vertical else 0.0
            fp_name = f"LED_5mm_{cname}_{'V' if vertical else 'H'}"
            vb = VrmlBuilder()
            vb.add_cylinder_z(0.0, 0.0, -1.2, 2.5, 0.27, CLR_TIN)
            vb.add_cylinder_z(dx, -dy, -1.2, 2.5, 0.27, CLR_TIN)
            cx, cy = 0.5 * dx, -0.5 * dy
            vb.add_cylinder_z(cx, cy, 2.2, 3.1, 2.65, rgb, shininess=0.7, transparency=0.18)
            vb.add_cylinder_z(cx, cy, 3.1, 7.4, 2.45, rgb, shininess=0.7, transparency=0.18)
            vb.add_sphere(cx, cy, 7.4, 2.45, rgb, shininess=0.75, transparency=0.18)
            vb.save(SHAPES_DIR / f"{fp_name}.wrl")
            gfx = fp_circle_dual_fab(0.5 * dx, 0.5 * dy, 2.4, NS, fp_name)
            # Pin 2 (Anode) at (0,0), Pin 1 (Cathode) at (dx, dy)
            pads = [tht_pad11("2", 0.0, 0.0, NS, shape="circle"), tht_pad11("1", dx, dy, NS, shape="rect")]
            write_mod_file11(PRETTY_DIR, fp_name, f"5mm {cname} LED", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def _build_to92_fps() -> None:
    """TO-92 3-row vertical (`1` at `(0,0)`, `2` at `(0, 2.54)`, `3` at `(0, 5.08)`)."""
    for fp_name, descr in (
        ("TO92_3Row_V", "TO-92 transistor spanning 3 vertical breadboard rows"),
        ("TO92_3Col_H", "TO-92 transistor spanning 3 horizontal breadboard columns"),
    ):
        vertical = fp_name.endswith("_V")
        p_coords = [(0.0, 0.0), (0.0, PITCH), (0.0, 2 * PITCH)] if vertical else [(0.0, 0.0), (PITCH, 0.0), (2 * PITCH, 0.0)]
        vb = VrmlBuilder()
        for px, py in p_coords:
            vb.add_cylinder_z(px, -py, -1.2, 3.2, 0.26, CLR_TIN)
        cx, cy = (0.0, -PITCH) if vertical else (PITCH, 0.0)
        vb.add_cylinder_z(cx, cy, 3.0, 7.6, 2.35, CLR_IC_BLACK, shininess=0.32)
        vb.save(SHAPES_DIR / f"{fp_name}.wrl")
        gfx = fp_circle_dual_fab(p_coords[1][0], p_coords[1][1], 2.35, NS, fp_name)
        pads = [tht_pad11(str(i + 1), px, py, NS) for i, (px, py) in enumerate(p_coords)]
        write_mod_file11(PRETTY_DIR, fp_name, descr, pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def _build_inductors_and_varcap() -> None:
    # 1. DR0912 / RF choke (span 1 or 2)
    for span, vertical in ((1, True), (2, False), (3, False)):
        dx = 0.0 if vertical else round(span * PITCH, 4)
        dy = round(span * PITCH, 4) if vertical else 0.0
        fp_name = f"L_Choke_Span{span}{'V' if vertical else 'H'}"
        vb = VrmlBuilder()
        vb.add_cylinder_z(0.0, 0.0, -1.2, 3.4, 0.28, CLR_TIN)
        vb.add_cylinder_z(dx, -dy, -1.2, 3.4, 0.28, CLR_TIN)
        cx, cy = 0.5 * dx, -0.5 * dy
        vb.add_cylinder_z(cx, cy, 3.2, 12.2, 3.4, (0.14, 0.15, 0.18), shininess=0.35)
        vb.add_cylinder_z(cx, cy, 5.2, 10.0, 3.15, CLR_COPPER, shininess=0.55)
        vb.save(SHAPES_DIR / f"{fp_name}.wrl")
        gfx = fp_circle_dual_fab(0.5 * dx, 0.5 * dy, 3.3, NS, fp_name)
        pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", dx, dy, NS)]
        write_mod_file11(PRETTY_DIR, fp_name, f"RF radial ferrite choke span {span}", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 2. Amidon T50-2 Red Carbonyl Iron Toroid RF Tank Coil (span 3 horizontal or vertical)
    for vertical in (False, True):
        dx = 0.0 if vertical else round(3 * PITCH, 4)
        dy = round(3 * PITCH, 4) if vertical else 0.0
        fp_name = f"L_Toroid_T50_2_{'V' if vertical else 'H'}"
        vb = VrmlBuilder()
        vb.add_cylinder_z(0.0, 0.0, -1.2, 2.6, 0.30, CLR_COPPER)
        vb.add_cylinder_z(dx, -dy, -1.2, 2.6, 0.30, CLR_COPPER)
        cx, cy = 0.5 * dx, -0.5 * dy
        vb.add_torus_z(cx, cy, 4.6, 4.7, 1.65, (0.76, 0.16, 0.14), shininess=0.35, n_seg=28, n_tube=14)
        for k in range(14):
            ang = (-0.75 + 1.5 * k / 13.0) * math.pi
            ca, sa = math.cos(ang), math.sin(ang)
            pts = [(cx + (4.7 + 1.82 * math.cos(2 * math.pi * s / 10)) * ca, cy + (4.7 + 1.82 * math.cos(2 * math.pi * s / 10)) * sa, 4.6 + 1.82 * math.sin(2 * math.pi * s / 10)) for s in range(11)]
            vb.add_polyline(pts, 0.24, CLR_COPPER, shininess=0.65)
        vb.save(SHAPES_DIR / f"{fp_name}.wrl")
        gfx = fp_circle_dual_fab(0.5 * dx, 0.5 * dy, 6.2, NS, fp_name)
        pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", dx, dy, NS)]
        write_mod_file11(PRETTY_DIR, fp_name, "Amidon T50-2 carbonyl iron toroid inductor", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 3. Air-core helical copper coil (Part 2 Near-Field Beacon / RX loop, span 4 vertical or horizontal)
    for vertical in (True, False):
        dx = 0.0 if vertical else round(4 * PITCH, 4)
        dy = round(4 * PITCH, 4) if vertical else 0.0
        fp_name = f"L_AirCoil_Span4{'V' if vertical else 'H'}"
        vb = VrmlBuilder()
        vb.add_cylinder_z(0.0, 0.0, -1.2, 4.5, 0.34, CLR_COPPER)
        vb.add_cylinder_z(dx, -dy, -1.2, 4.5, 0.34, CLR_COPPER)
        pts = []
        n_turns = 8
        for s in range(n_turns * 16 + 1):
            t = s / (n_turns * 16)
            th = 2.0 * math.pi * n_turns * t
            ax = dx * t
            ay = -dy * t
            if vertical:
                pts.append((ax + 3.6 * math.cos(th), ay, 6.2 + 3.6 * math.sin(th)))
            else:
                pts.append((ax, ay + 3.6 * math.cos(th), 6.2 + 3.6 * math.sin(th)))
        vb.add_polyline(pts, 0.32, CLR_COPPER, shininess=0.7)
        vb.save(SHAPES_DIR / f"{fp_name}.wrl")
        gfx = fp_rect_dual_fab(min(0, dx) - 3.6, min(0, dy) - 1.2, max(0, dx) + 3.6, max(0, dy) + 1.2, NS, fp_name)
        pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", dx, dy, NS)]
        write_mod_file11(PRETTY_DIR, fp_name, "Self-supporting copper air-core RF coil", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 4. CBM-223P Polyvaricon Tuning Capacitor (2-pin span 2: stator + rotor)
    for vertical in (True, False):
        dx = 0.0 if vertical else round(2 * PITCH, 4)
        dy = round(2 * PITCH, 4) if vertical else 0.0
        fp_name = f"C_Var_CBM223P_{'V' if vertical else 'H'}"
        vb = VrmlBuilder()
        vb.add_cylinder_z(0.0, 0.0, -1.2, 2.5, 0.32, CLR_TIN)
        vb.add_cylinder_z(dx, -dy, -1.2, 2.5, 0.32, CLR_TIN)
        cx, cy = 0.5 * dx, -0.5 * dy
        vb.add_box(cx, cy, 7.2, 11.0, 11.0, 9.6, (0.88, 0.91, 0.95), shininess=0.6, transparency=0.22)
        vb.add_cylinder_z(cx, cy, 3.4, 11.0, 4.2, CLR_BRASS, shininess=0.6)
        vb.add_cylinder_z(cx, cy, 12.0, 17.5, 2.8, CLR_BRASS, shininess=0.7)
        vb.save(SHAPES_DIR / f"{fp_name}.wrl")
        gfx = fp_rect_dual_fab(0.5 * dx - 5.5, 0.5 * dy - 5.5, 0.5 * dx + 5.5, 0.5 * dy + 5.5, NS, fp_name)
        pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", dx, dy, NS)]
        write_mod_file11(PRETTY_DIR, fp_name, "CBM-223P variable tuning capacitor", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 5. Tapped Ferrite Loopstick Antenna Coil (3 pins at rows 0, +2, +4: TOP, TAP, GND)
    fp_loop = "L_Ferrite_Loopstick_3Pin_V"
    vb = VrmlBuilder()
    for pr in (0, 2, 4):
        vb.add_cylinder_z(0.0, -pr * PITCH, -1.2, 5.2, 0.32, CLR_COPPER, shininess=0.7)
    # Dark MnZn ferrite rod + kraft bobbin + litz copper winding
    vb.add_segment((0.0, 4.0, 7.5), (0.0, -4 * PITCH - 4.0, 7.5), 3.6, (0.18, 0.19, 0.22), shininess=0.32)
    vb.add_segment((0.0, 0.5, 7.5), (0.0, -4 * PITCH - 0.5, 7.5), 4.1, (0.78, 0.64, 0.42), shininess=0.25)
    for k in range(18):
        wy = -0.3 - (4 * PITCH - 0.6) * k / 17.0
        vb.add_segment((0.0, wy - 0.18, 7.5), (0.0, wy + 0.18, 7.5), 4.35, CLR_COPPER, shininess=0.68)
    vb.save(SHAPES_DIR / f"{fp_loop}.wrl")
    gfx = fp_rect_dual_fab(-4.3, -4.0, 4.3, 4 * PITCH + 4.0, NS, fp_loop)
    pads = [
        tht_pad11("1", 0.0, 0.0, NS, shape="rect"),
        tht_pad11("2", 0.0, 2 * PITCH, NS),
        tht_pad11("3", 0.0, 4 * PITCH, NS),
    ]
    write_mod_file11(PRETTY_DIR, fp_loop, "Tapped ferrite loopstick AM/MW coil", pads, [f"{fp_loop}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def _build_switches_and_pot() -> None:
    # 1. SS12D00G3 SPDT 3-pin slide switch (vertical 3 rows: Pin 1, 2, 3)
    fp_sw = "SW_SPDT_3Row_V"
    vb = VrmlBuilder()
    for i in range(3):
        vb.add_cylinder_z(0.0, -i * PITCH, -1.2, 2.2, 0.30, CLR_TIN)
    vb.add_box(0.0, -PITCH, 4.2, 4.4, 8.8, 4.4, (0.76, 0.78, 0.82), shininess=0.5)
    vb.add_box(0.0, -0.6 * PITCH, 7.8, 2.0, 2.2, 3.4, (0.14, 0.15, 0.17), shininess=0.3)
    vb.save(SHAPES_DIR / f"{fp_sw}.wrl")
    gfx = fp_rect_dual_fab(-2.2, -1.8, 2.2, 2 * PITCH + 1.8, NS, fp_sw)
    pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", 0.0, PITCH, NS), tht_pad11("3", 0.0, 2 * PITCH, NS)]
    write_mod_file11(PRETTY_DIR, fp_sw, "SPDT 2.54mm 3-pin slide/latching switch", pads, [f"{fp_sw}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 2. 6x6mm Tactile Pushbutton (2-pin across 2 rows or straddling ravine)
    fp_pb = "SW_Push_Span2V"
    vb = VrmlBuilder()
    vb.add_cylinder_z(0.0, 0.0, -1.2, 2.0, 0.28, CLR_TIN)
    vb.add_cylinder_z(0.0, -2 * PITCH, -1.2, 2.0, 0.28, CLR_TIN)
    vb.add_box(0.0, -PITCH, 3.6, 6.2, 6.2, 3.8, (0.18, 0.19, 0.22), shininess=0.3)
    vb.add_cylinder_z(0.0, -PITCH, 5.5, 7.4, 1.8, (0.86, 0.18, 0.16), shininess=0.45)
    vb.save(SHAPES_DIR / f"{fp_pb}.wrl")
    gfx = fp_rect_dual_fab(-3.1, PITCH - 3.1, 3.1, PITCH + 3.1, NS, fp_pb)
    pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", 0.0, 2 * PITCH, NS)]
    write_mod_file11(PRETTY_DIR, fp_pb, "6x6mm tactile pushbutton", pads, [f"{fp_pb}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 3. RV09 10k Potentiometer (3-pin vertical: Pin 1, 2, 3 at 2.54 mm pitch)
    fp_pot = "Pot_RV09_3Row_V"
    vb = VrmlBuilder()
    for i in range(3):
        vb.add_cylinder_z(0.0, -i * PITCH, -1.2, 2.5, 0.30, CLR_TIN)
    vb.add_box(0.0, -PITCH, 5.8, 9.6, 9.8, 6.8, (0.14, 0.42, 0.76), shininess=0.35)
    vb.add_cylinder_z(0.0, -PITCH, 9.2, 13.5, 3.4, (0.78, 0.80, 0.83), shininess=0.6)
    vb.add_cylinder_z(0.0, -PITCH, 13.5, 20.5, 2.8, (0.82, 0.84, 0.87), shininess=0.65)
    vb.save(SHAPES_DIR / f"{fp_pot}.wrl")
    gfx = fp_rect_dual_fab(-4.8, PITCH - 4.9, 4.8, PITCH + 4.9, NS, fp_pot)
    pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", 0.0, PITCH, NS), tht_pad11("3", 0.0, 2 * PITCH, NS)]
    write_mod_file11(PRETTY_DIR, fp_pot, "RV09 10k vertical potentiometer", pads, [f"{fp_pot}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def _build_ic_and_module_fps() -> None:
    # 1. PAM8403 Breakout Module (Pins 1..3 on left header at x=0, y=0,2.54,5.08; Pins 4..5 on right at x=4*2.54=10.16 or single-row 5-pin)
    # Straddling central ravine (`e` to `f` = 3 * 2.54 = 7.62 mm!):
    # Left pins 1(VDD), 2(LIN), 3(GND) at (0, 0), (0, 2.54), (0, 5.08) -> `e(r), e(r+1), e(r+2)`
    # Right pins 4(ROUT+), 5(ROUT-) at (7.62, 0), (7.62, 5.08) -> `f(r), f(r+2)`!
    fp_pam = "Module_PAM8403"
    vb = VrmlBuilder()
    pam_pads_xy = [("1", 0.0, 0.0), ("2", 0.0, PITCH), ("3", 0.0, 2 * PITCH), ("4", 3 * PITCH, 0.0), ("5", 3 * PITCH, 2 * PITCH)]
    for _, px, py in pam_pads_xy:
        vb.add_cylinder_z(px, -py, -1.2, 4.6, 0.30, CLR_GOLD)
        vb.add_box(px, -py, 2.2, 2.4, 2.4, 2.4, CLR_IC_BLACK)
    vb.add_box(1.5 * PITCH, -PITCH, 4.2, 11.8, 9.6, 1.5, CLR_PCB_GREEN, shininess=0.35)
    vb.add_box(1.5 * PITCH, -PITCH, 5.6, 5.0, 3.9, 1.4, CLR_IC_BLACK, shininess=0.3)
    vb.save(SHAPES_DIR / f"{fp_pam}.wrl")
    gfx = fp_rect_dual_fab(-2.1, -2.2, 3 * PITCH + 2.1, 2 * PITCH + 2.2, NS, fp_pam)
    pads = [tht_pad11(n, px, py, NS) for n, px, py in pam_pads_xy]
    write_mod_file11(PRETTY_DIR, fp_pam, "PAM8403 Class-D audio amplifier breakout straddling ravine", pads, [f"{fp_pam}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 2. DIP-8 (MCP602) straddling ravine (`e` to `f` = 3 * 2.54 = 7.62 mm!)
    fp_dip8 = "DIP8_MCP602"
    vb = VrmlBuilder()
    dip8_pads = [
        ("1", 0.0, 0.0), ("2", 0.0, PITCH), ("3", 0.0, 2 * PITCH), ("4", 0.0, 3 * PITCH),
        ("8", 3 * PITCH, 0.0), ("7", 3 * PITCH, PITCH), ("6", 3 * PITCH, 2 * PITCH), ("5", 3 * PITCH, 3 * PITCH),
    ]
    for _, px, py in dip8_pads:
        vb.add_cylinder_z(px, -py, -1.2, 3.2, 0.28, CLR_TIN)
    vb.add_box(1.5 * PITCH, -1.5 * PITCH, 4.2, 6.6, 9.6, 3.2, CLR_IC_BLACK, shininess=0.3)
    vb.save(SHAPES_DIR / f"{fp_dip8}.wrl")
    gfx = fp_rect_dual_fab(0.5, -1.0, 3 * PITCH - 0.5, 3 * PITCH + 1.0, NS, fp_dip8)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in dip8_pads]
    write_mod_file11(PRETTY_DIR, fp_dip8, "DIP-8 op-amp straddling 7.62mm ravine", pads, [f"{fp_dip8}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 3. DIP-14 (CD4066BE) straddling ravine (`e` to `f` = 7.62 mm!)
    fp_dip14 = "DIP14_CD4066BE"
    vb = VrmlBuilder()
    dip14_pads = (
        [(str(i + 1), 0.0, i * PITCH) for i in range(7)]
        + [(str(14 - i), 3 * PITCH, i * PITCH) for i in range(7)]
    )
    for _, px, py in dip14_pads:
        vb.add_cylinder_z(px, -py, -1.2, 3.2, 0.28, CLR_TIN)
    vb.add_box(1.5 * PITCH, -3.0 * PITCH, 4.2, 6.6, 19.0, 3.2, CLR_IC_BLACK, shininess=0.3)
    vb.save(SHAPES_DIR / f"{fp_dip14}.wrl")
    gfx = fp_rect_dual_fab(0.5, -1.0, 3 * PITCH - 0.5, 6 * PITCH + 1.0, NS, fp_dip14)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in dip14_pads]
    write_mod_file11(PRETTY_DIR, fp_dip14, "DIP-14 CMOS analog switch straddling 7.62mm ravine", pads, [f"{fp_dip14}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 4. Raspberry Pi Pico 2 WH (RP2350 + CYW43439 Wi-Fi/BLE) — 40-pin 17.78 mm (`7 * 2.54` -> `c` to `h`)!
    # Pin 1 at `(0, 0)` = `c(r0)`, Pin 20 at `(0, 19*2.54)`, Pin 21 at `(7*2.54, 19*2.54)`, Pin 40 at `(7*2.54, 0)`!
    fp_pico = "Pico2_WH_DIP40"
    vb = VrmlBuilder()
    pico_pads = (
        [(str(i + 1), 0.0, i * PITCH) for i in range(20)]
        + [(str(40 - i), 7 * PITCH, i * PITCH) for i in range(20)]
    )
    for _, px, py in pico_pads:
        vb.add_cylinder_z(px, -py, -1.2, 5.2, 0.30, CLR_GOLD)
        vb.add_box(px, -py, 2.2, 2.4, 2.4, 2.4, CLR_IC_BLACK)
    cx_p, cy_p = 3.5 * PITCH, -9.5 * PITCH
    # Green 21 x 51 mm Pico 2 WH PCB
    vb.add_box(cx_p, cy_p, 4.6, 21.0, 51.0, 1.2, CLR_PCB_GREEN, shininess=0.38)
    # Micro-USB receptor at top edge (row 1 side, facing outward!)
    vb.add_box(cx_p, 1.4, 5.9, 7.6, 5.6, 2.6, CLR_SHIELD, shininess=0.7)
    # RP2350 QFN-60 IC in center
    vb.add_box(cx_p, cy_p + 4.0, 5.5, 7.0, 7.0, 0.9, CLR_IC_BLACK, shininess=0.3)
    # CYW43439 RF shield can near bottom + PCB antenna area
    vb.add_box(cx_p, cy_p - 13.0, 6.0, 10.4, 8.6, 2.0, CLR_SHIELD, shininess=0.65)
    # BOOTSEL white button
    vb.add_box(cx_p - 3.2, cy_p + 13.5, 5.6, 3.4, 4.2, 1.4, (0.94, 0.94, 0.96), shininess=0.4)
    vb.save(SHAPES_DIR / f"{fp_pico}.wrl")
    gfx = fp_rect_dual_fab(-1.6, -1.6, 7 * PITCH + 1.6, 19 * PITCH + 1.6, NS, fp_pico, 0.16)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in pico_pads]
    write_mod_file11(PRETTY_DIR, fp_pico, "Raspberry Pi Pico 2 WH RP2350 40-pin module (c..h)", pads, [f"{fp_pico}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 5. Si5351A Clock Generator Breakout (straddling ravine `e`..`f`: Pins 1..4 on left `e`, Pins 5..6 on right `f`)
    fp_si = "Si5351A_Breakout_6Pin"
    vb = VrmlBuilder()
    si_pads = [("1", 0.0, 0.0), ("2", 0.0, PITCH), ("3", 0.0, 2 * PITCH), ("4", 0.0, 3 * PITCH), ("5", 3 * PITCH, PITCH), ("6", 3 * PITCH, 2 * PITCH)]
    for _, px, py in si_pads:
        vb.add_cylinder_z(px, -py, -1.2, 4.6, 0.30, CLR_GOLD)
        vb.add_box(px, -py, 2.2, 2.4, 2.4, 2.4, CLR_IC_BLACK)
    vb.add_box(1.5 * PITCH, -1.5 * PITCH, 4.4, 11.4, 11.6, 1.4, CLR_PCB_PURPLE, shininess=0.38)
    vb.add_box(1.5 * PITCH, -1.0 * PITCH, 5.5, 3.2, 2.5, 0.9, CLR_SHIELD, shininess=0.7)  # 25 MHz XTAL
    vb.add_box(1.5 * PITCH, -2.2 * PITCH, 5.4, 3.0, 3.0, 0.8, CLR_IC_BLACK, shininess=0.3)
    vb.save(SHAPES_DIR / f"{fp_si}.wrl")
    gfx = fp_rect_dual_fab(-1.9, -1.9, 3 * PITCH + 1.9, 3 * PITCH + 1.9, NS, fp_si)
    pads = [tht_pad11(n, px, py, NS) for n, px, py in si_pads]
    write_mod_file11(PRETTY_DIR, fp_si, "Si5351A I2C clock synthesizer breakout", pads, [f"{fp_si}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 6. Rotary Encoder Module 5-pin vertical (`1..5` along a single column `0, 2.54, 5.08, 7.62, 10.16`)
    fp_enc = "Encoder_KY040_5Pin"
    vb = VrmlBuilder()
    for i in range(5):
        vb.add_cylinder_z(0.0, -i * PITCH, -1.2, 4.6, 0.30, CLR_GOLD)
    vb.add_box(0.0, -2.0 * PITCH, 4.4, 12.0, 14.2, 1.4, CLR_IC_BLACK, shininess=0.3)
    vb.add_box(0.0, -2.0 * PITCH, 7.2, 9.6, 9.6, 4.4, CLR_SHIELD, shininess=0.55)
    vb.add_cylinder_z(0.0, -2.0 * PITCH, 9.4, 18.5, 3.0, CLR_SHIELD, shininess=0.7)
    vb.save(SHAPES_DIR / f"{fp_enc}.wrl")
    gfx = fp_rect_dual_fab(-5.2, -1.8, 5.2, 4 * PITCH + 1.8, NS, fp_enc)
    pads = [tht_pad11(str(i + 1), 0.0, i * PITCH, NS) for i in range(5)]
    write_mod_file11(PRETTY_DIR, fp_enc, "5-pin rotary encoder module", pads, [f"{fp_enc}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 7. Ebyte E22-900M22S SX1262 LoRa 22 dBm Module on 2.54 mm Adapter (straddling `d`..`g` = `5 * 2.54 = 12.70 mm` or `e`..`f` = `7.62 mm`)
    # Let's straddle `d`..`g` (`5 * 2.54 = 12.70 mm`) with 10 pins on left (`1..10`) and 2 pins on right (`12` ANT, `11` GND) + bottom-edge SMA!
    fp_e22 = "E22_900M22S_Adapter12"
    vb = VrmlBuilder()
    e22_pads = (
        [(str(i + 1), 0.0, i * PITCH) for i in range(10)]
        + [("12", 5 * PITCH, 8 * PITCH), ("11", 5 * PITCH, 9 * PITCH)]
    )
    for _, px, py in e22_pads:
        vb.add_cylinder_z(px, -py, -1.2, 4.8, 0.30, CLR_GOLD)
        vb.add_box(px, -py, 2.2, 2.4, 2.4, 2.4, CLR_IC_BLACK)
    cx_e, cy_e = 2.5 * PITCH, -4.5 * PITCH
    vb.add_box(cx_e, cy_e, 4.5, 16.5, 26.0, 1.4, CLR_PCB_BLUE, shininess=0.35)
    vb.add_box(cx_e, cy_e + 1.5, 6.6, 14.0, 20.0, 2.8, CLR_SHIELD, shininess=0.68)
    # Edge SMA barrel pointing downward (`-Y_vrml` = `+Y_pcb`, facing outward at bottom of breadboard!)
    vb.add_segment((cx_e, cy_e - 13.0, 5.8), (cx_e, cy_e - 20.5, 5.8), 3.1, CLR_GOLD, shininess=0.75)
    vb.save(SHAPES_DIR / f"{fp_e22}.wrl")
    gfx = fp_rect_dual_fab(-1.8, -1.8, 5 * PITCH + 1.8, 9 * PITCH + 1.8, NS, fp_e22, 0.16)
    pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in e22_pads]
    write_mod_file11(PRETTY_DIR, fp_e22, "Ebyte E22-900M22S SX1262 LoRa module on 2.54mm adapter", pads, [f"{fp_e22}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def _add_pls_pin_3d(vb: VrmlBuilder, px: float, py: float) -> None:
    """Standard 2.54 mm PLS pin header post: 2.5 mm black insulator base + 0.64 mm square gold post with chamfered tip."""
    vb.add_box(px, py, 2.2, 2.5, 2.5, 2.5, CLR_IC_BLACK, shininess=0.25)
    vb.add_box(px, py, 3.2, 0.64, 0.64, 8.8, CLR_GOLD, specular=(0.72, 0.62, 0.25), shininess=0.78)
    vb.add_box(px, py, 7.72, 0.44, 0.44, 0.26, CLR_GOLD, specular=(0.72, 0.62, 0.25), shininess=0.78)


def _build_perimeter_connectors() -> None:
    # 1. 2-pin 2.54 mm Perimeter Power/Speaker/Antenna Entry Header (Vertical & Horizontal)
    for vertical in (True, False):
        dx = 0.0 if vertical else PITCH
        dy = PITCH if vertical else 0.0
        fp_name = f"PinHeader_1x02_{'V' if vertical else 'H'}"
        vb = VrmlBuilder()
        for px, py in ((0.0, 0.0), (dx, -dy)):
            _add_pls_pin_3d(vb, px, py)
        vb.save(SHAPES_DIR / f"{fp_name}.wrl")
        gfx = fp_rect_dual_fab(-1.27, -1.27, dx + 1.27, dy + 1.27, NS, fp_name)
        pads = [tht_pad11("1", 0.0, 0.0, NS, shape="rect"), tht_pad11("2", dx, dy, NS)]
        write_mod_file11(PRETTY_DIR, fp_name, "2-pin 2.54mm perimeter header", pads, [f"{fp_name}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 2. 1-pin 2.54 mm Perimeter TestPoint / Antenna Post (PLS-1)
    fp_tp = "PinHeader_1x01_Post"
    vb = VrmlBuilder()
    _add_pls_pin_3d(vb, 0.0, 0.0)
    vb.save(SHAPES_DIR / f"{fp_tp}.wrl")
    gfx = fp_circle_dual_fab(0.0, 0.0, 1.2, NS, fp_tp)
    write_mod_file11(PRETTY_DIR, fp_tp, "1-pin 2.54mm test/antenna post", [tht_pad11("1", 0.0, 0.0, NS)], [f"{fp_tp}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)

    # 3. 3.5 mm TRS Stereo Audio Jack on right perimeter (3 vertical rows `0, 2.54, 5.08`, barrel facing `+X` outward!)
    fp_trs = "Jack_35mm_TRS_Perim"
    vb = VrmlBuilder()
    for i in range(3):
        vb.add_cylinder_z(0.0, -i * PITCH, -1.2, 2.2, 0.30, CLR_TIN)
    vb.add_box(1.5, -PITCH, 4.0, 9.5, 8.2, 6.0, CLR_IC_BLACK, shininess=0.3)
    vb.add_segment((6.2, -PITCH, 4.0), (9.2, -PITCH, 4.0), 2.6, CLR_SHIELD, shininess=0.7)
    vb.save(SHAPES_DIR / f"{fp_trs}.wrl")
    gfx = fp_rect_dual_fab(-1.6, -1.6, 6.5, 2 * PITCH + 1.6, NS, fp_trs)
    pads = [tht_pad11("1", 0.0, 0.0, NS), tht_pad11("2", 0.0, PITCH, NS), tht_pad11("3", 0.0, 2 * PITCH, NS)]
    write_mod_file11(PRETTY_DIR, fp_trs, "3.5mm TRS audio jack facing right perimeter", pads, [f"{fp_trs}.wrl"], SHAPES_REL, NS, extra_graphics=gfx)


def make_jumper_fp11(
    proj_ns: str,
    ref: str,
    p1_xy: Tuple[float, float],
    p2_xy: Tuple[float, float],
    color_rgb: Tuple[float, float, float],
    z_arch: float = 2.0,
) -> str:
    """Create a collision-free per-project insulated AF-200 PTFE jumper footprint + 3D `.wrl`."""
    fp_name = f"Jumper_{proj_ns}_{ref}"
    dx = round(p2_xy[0] - p1_xy[0], 4)
    dy = round(p2_xy[1] - p1_xy[1], 4)
    vb = VrmlBuilder()
    vb.add_cylinder_z(0.0, 0.0, -1.2, 1.4, 0.28, CLR_TIN)
    vb.add_cylinder_z(dx, -dy, -1.2, 1.4, 0.28, CLR_TIN)
    if abs(dx) > 1e-3 and abs(dy) > 1e-3:
        pts = [
            (0.0, 0.0, 1.0),
            (0.0, 0.0, z_arch),
            (dx, 0.0, z_arch),
            (dx, -dy, z_arch),
            (dx, -dy, 1.0),
        ]
        gfx = (
            fp_line_dual_fab(0.0, 0.0, dx, 0.0, proj_ns, f"{fp_name}-h", 0.22)
            + fp_line_dual_fab(dx, 0.0, dx, dy, proj_ns, f"{fp_name}-v", 0.22)
        )
    else:
        pts = [
            (0.0, 0.0, 1.0),
            (0.0, 0.0, z_arch),
            (dx, -dy, z_arch),
            (dx, -dy, 1.0),
        ]
        gfx = fp_line_dual_fab(0.0, 0.0, dx, dy, proj_ns, fp_name, 0.22)
    vb.add_polyline(pts, 0.56, color_rgb, shininess=0.38)
    vb.save(SHAPES_DIR / f"{fp_name}.wrl")
    pads = [tht_pad11("1", 0.0, 0.0, proj_ns), tht_pad11("2", dx, dy, proj_ns)]
    write_mod_file11(PRETTY_DIR, fp_name, f"AF-200 PTFE jumper {ref}", pads, [f"{fp_name}.wrl"], SHAPES_REL, proj_ns, extra_graphics=gfx)
    return f"RadioCourse:{fp_name}"


def build_all() -> None:
    PRETTY_DIR.mkdir(parents=True, exist_ok=True)
    SHAPES_DIR.mkdir(parents=True, exist_ok=True)
    for old_f in list(PRETTY_DIR.glob("*.kicad_mod")) + list(SHAPES_DIR.glob("*.wrl")):
        if not old_f.stem.startswith("Jumper_"):
            old_f.unlink()
    build_symbols()
    _build_breadboard_fp_and_3d("Global_BB801", 30, "Global BB-801 400-point solderless breadboard")
    _build_breadboard_fp_and_3d("Global_BB102", 63, "Global BB-102 830-point solderless breadboard")

    for span in (1, 2, 3, 4, 5, 6):
        _build_resistor_span(span, vertical=False)
        _build_resistor_span(span, vertical=True)
    for span in (1, 2, 3, 4):
        _build_ceramic_cap_span(span, vertical=False)
        _build_ceramic_cap_span(span, vertical=True)
    for span in (1, 2):
        _build_elec_cap_span(span, vertical=False)
        _build_elec_cap_span(span, vertical=True)
    for span in (2, 3, 4):
        _build_schottky_diode_span(span, vertical=False)
        _build_schottky_diode_span(span, vertical=True)

    _build_led_fps()
    _build_to92_fps()
    _build_inductors_and_varcap()
    _build_switches_and_pot()
    _build_ic_and_module_fps()
    _build_perimeter_connectors()
    print(f"[OK] Built RadioCourse KiCad 11 library: {SYM_PATH}, {len(list(PRETTY_DIR.glob('*.kicad_mod')))} footprints, {len(list(SHAPES_DIR.glob('*.wrl')))} 3D models.")


if __name__ == "__main__":
    build_all()
