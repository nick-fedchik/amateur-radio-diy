#!/usr/bin/env python3
"""Centralized KiCad 11 symbol, dual-sided footprint, and 3D VRML library for `PYNQ_SDR` (Parts 1–3).

Run once before building projects:
    /home/mfedchyk/opt/kicad-11/venv/bin/python PYNQ_SDR/schematics/pynqsdr_lib11.py
"""

from __future__ import annotations

import math
import pathlib
import sys
from typing import List, Sequence, Tuple

SCHEM_ROOT = pathlib.Path(__file__).resolve().parent
REPO_ROOT = SCHEM_ROOT.parents[1]
sys.path.insert(0, str(REPO_ROOT / "Radio_Circuits" / "schematics"))

from kipy_engine11 import (
    VrmlBuilder,
    fp_circle_dual_fab,
    fp_line_dual_fab,
    fp_rect_dual_fab,
    make_box_symbol11,
    smd_pad11,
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

CLR_GOLD = (0.90, 0.74, 0.22)
CLR_TIN = (0.80, 0.82, 0.85)
CLR_STEEL = (0.74, 0.77, 0.81)
CLR_ALUMINUM = (0.78, 0.80, 0.84)
CLR_HEATSINK = (0.16, 0.17, 0.20)
CLR_IC_BLACK = (0.12, 0.13, 0.15)
CLR_FERRITE = (0.20, 0.21, 0.24)
CLR_COPPER = (0.80, 0.44, 0.18)
CLR_ENAMEL_RED = (0.82, 0.15, 0.13)
CLR_ENAMEL_GRN = (0.12, 0.64, 0.28)
CLR_PYNQ_RED = (0.72, 0.08, 0.22)
CLR_ADC_TEAL = (0.06, 0.36, 0.34)
CLR_DAC_BLUE = (0.10, 0.30, 0.58)
CLR_PLL_GREEN = (0.08, 0.42, 0.22)
CLR_SI_PURPLE = (0.28, 0.14, 0.50)
CLR_ORIN_DARK = (0.18, 0.20, 0.23)


def build_symbols() -> None:
    syms: List[str] = []

    syms.append(make_box_symbol11("SMA_50R", "J", 10.16, 10.16, [("1", "SIG", "passive", "R", 2.54), ("2", "GND", "passive", "R", -2.54)], "PYNQSDR:SMA_Edge_Launch"))
    syms.append(make_box_symbol11("SMA_50R_L", "J", 10.16, 10.16, [("1", "SIG", "passive", "L", 2.54), ("2", "GND", "passive", "L", -2.54)], "PYNQSDR:SMA_Edge_Launch"))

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
            "PYNQSDR:Balun_FT37_43_SMD",
        )
    )

    syms.append(
        make_box_symbol11(
            "LT3042_LDO",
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
            "PYNQSDR:MSOP10_LT3042",
        )
    )

    syms.append(
        make_box_symbol11(
            "PYNQ_Z1_XADC",
            "U",
            30.48,
            25.40,
            [
                ("1", "3V3_OUT", "power_out", "L", 7.62),
                ("2", "VAUX1_P", "input", "L", 2.54),
                ("3", "VAUX9_P", "input", "L", -2.54),
                ("4", "AGND", "power_in", "L", -7.62),
                ("5", "AXI_DMA", "output", "R", 5.08),
                ("6", "RJ45_ETH", "bidirectional", "R", -5.08),
            ],
            "PYNQSDR:PYNQ_Z1_Module_6Pin",
        )
    )

    syms.append(
        make_box_symbol11(
            "AD9226_65MSPS",
            "U",
            25.40,
            30.48,
            [
                ("1", "+5V_ANA", "power_in", "L", 12.70),
                ("2", "+3V3_IO", "power_in", "L", 7.62),
                ("3", "RFIN_50R", "input", "L", 2.54),
                ("4", "CLK_IN", "input", "L", -5.08),
                ("5", "AGND", "power_in", "L", -12.70),
                ("6", "D7_0", "output", "R", 10.16),
                ("7", "D11_8", "output", "R", 5.08),
                ("8", "OTR", "output", "R", -2.54),
                ("9", "DGND", "power_in", "R", -12.70),
            ],
            "PYNQSDR:AD9226_Module_9Pin",
        )
    )

    syms.append(
        make_box_symbol11(
            "PYNQ_Z1_PMOD_HS",
            "U",
            30.48,
            35.56,
            [
                ("1", "5V0_SYS", "power_out", "L", 15.24),
                ("2", "3V3_IO", "power_out", "L", 10.16),
                ("3", "JB_D7_0", "input", "L", 5.08),
                ("4", "JA_D11_8", "input", "L", 0.0),
                ("5", "JA7_OTR", "input", "L", -5.08),
                ("6", "JA6_ODDR", "output", "L", -10.16),
                ("7", "JA4_MRCC", "input", "L", -15.24),
                ("8", "CK_SCL", "output", "R", 7.62),
                ("9", "CK_SDA", "bidirectional", "R", 2.54),
                ("10", "GND", "power_in", "R", -15.24),
            ],
            "PYNQSDR:PYNQ_Z1_Module_10Pin",
        )
    )

    syms.append(
        make_box_symbol11(
            "Si5351A_CLK",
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
            "PYNQSDR:Si5351A_Module_5Pin",
        )
    )

    syms.append(
        make_box_symbol11(
            "PYNQ_Z1_VNA",
            "U",
            30.48,
            30.48,
            [
                ("1", "5V0_OUT", "power_out", "L", 12.70),
                ("2", "3V3_OUT", "power_out", "L", 7.62),
                ("5", "PMOD_D11_0", "input", "L", 0.0),
                ("6", "JA6_ADC_CLK", "output", "L", -5.08),
                ("7", "GND", "power_in", "L", -12.70),
                ("3", "CK_IO7_0", "output", "R", 7.62),
                ("4", "CK8_DAC_CLK", "output", "R", 2.54),
            ],
            "PYNQSDR:PYNQ_Z1_Module_7Pin",
        )
    )

    syms.append(
        make_box_symbol11(
            "AD9708_DAC",
            "U",
            20.32,
            20.32,
            [
                ("1", "VDD_5V", "power_in", "L", 7.62),
                ("2", "DB7_0", "input", "L", 2.54),
                ("3", "CLOCK", "input", "L", -2.54),
                ("4", "AGND", "power_in", "L", -7.62),
                ("5", "IOUT_50R", "output", "R", 2.54),
            ],
            "PYNQSDR:AD9708_Module_5Pin",
        )
    )

    syms.append(
        make_box_symbol11(
            "SPF5189Z_LNA",
            "U",
            15.24,
            15.24,
            [
                ("1", "RFIN", "input", "L", 2.54),
                ("2", "GND", "power_in", "B", 0.0),
                ("3", "RFOUT", "passive", "R", 2.54),
            ],
            "PYNQSDR:SOT89_SPF5189Z",
        )
    )

    syms.append(
        make_box_symbol11(
            "ADE_25MH_Mixer",
            "U",
            20.32,
            15.24,
            [
                ("1", "RF", "input", "L", 5.08),
                ("2", "LO", "input", "L", -5.08),
                ("3", "GND", "power_in", "B", 0.0),
                ("4", "IF", "output", "R", 2.54),
            ],
            "PYNQSDR:ADE_25MH_SMD4",
        )
    )

    syms.append(
        make_box_symbol11(
            "BPF_78MHz_SAW",
            "FL",
            15.24,
            15.24,
            [
                ("1", "IN", "input", "L", 2.54),
                ("2", "GND", "power_in", "B", 0.0),
                ("3", "OUT", "output", "R", 2.54),
            ],
            "PYNQSDR:BPF_78MHz_Shielded",
        )
    )

    syms.append(
        make_box_symbol11(
            "ADF4351_PLL",
            "U",
            25.40,
            25.40,
            [
                ("1", "VDD_3V3", "power_in", "L", 10.16),
                ("2", "CLK", "input", "L", 5.08),
                ("3", "DATA", "input", "L", 0.0),
                ("4", "LE", "input", "L", -5.08),
                ("5", "GND", "power_in", "L", -10.16),
                ("6", "RFOUT_A", "output", "R", 5.08),
                ("7", "MUX_LD", "output", "R", -5.08),
            ],
            "PYNQSDR:ADF4351_PLL_Module",
        )
    )

    syms.append(
        make_box_symbol11(
            "PYNQ_Z1_UHF_CTRL",
            "U",
            30.48,
            30.48,
            [
                ("1", "PMOD_D11_0", "input", "L", 10.16),
                ("2", "JA6_ADC_CLK", "output", "L", 5.08),
                ("3", "CK_SCK", "output", "L", -2.54),
                ("4", "CK_MOSI", "output", "L", -5.08),
                ("5", "CK_SS", "output", "L", -7.62),
                ("6", "CK_MISO", "input", "L", -10.16),
                ("7", "3V3_OUT", "power_out", "R", 10.16),
                ("8", "5V0_OUT", "power_out", "R", 5.08),
                ("9", "GND", "power_in", "R", -10.16),
            ],
            "PYNQSDR:PYNQ_Z1_Module_9Pin",
        )
    )

    syms.append(
        make_box_symbol11(
            "PYNQ_Z1_HETERO",
            "U",
            30.48,
            30.48,
            [
                ("1", "PMOD_D11_0", "input", "L", 10.16),
                ("7", "3V3_IO", "power_out", "L", 2.54),
                ("8", "GND", "power_in", "L", -10.16),
                ("2", "RF_ENV_DET", "output", "R", 10.16),
                ("3", "AXIS_TLAST", "output", "R", 5.08),
                ("4", "WAKE_3V3", "output", "R", 0.0),
                ("5", "PPS_3V3", "output", "R", -5.08),
                ("6", "RGMII_ETH", "bidirectional", "R", -10.16),
            ],
            "PYNQSDR:PYNQ_Z1_Module_8Pin",
        )
    )

    syms.append(
        make_box_symbol11(
            "TXS0108E_Shifter",
            "U",
            25.40,
            25.40,
            [
                ("2", "VCCB_3V3", "power_in", "L", 10.16),
                ("3", "B1_WAKE", "input", "L", 2.54),
                ("4", "B2_PPS", "input", "L", -2.54),
                ("5", "OE", "input", "L", -7.62),
                ("6", "GND", "power_in", "B", 0.0),
                ("1", "VCCA_1V8", "power_in", "R", 10.16),
                ("7", "A1_WAKE_1V8", "output", "R", 2.54),
                ("8", "A2_PPS_1V8", "output", "R", -2.54),
            ],
            "PYNQSDR:TSSOP20_TXS0108E",
        )
    )

    syms.append(
        make_box_symbol11(
            "Jetson_AGX_Orin_64GB",
            "U",
            30.48,
            30.48,
            [
                ("1", "1V8_REF", "power_out", "L", 10.16),
                ("2", "PIN29_WAKE", "input", "L", 5.08),
                ("3", "PIN31_PPS", "input", "L", 0.0),
                ("4", "MGBE_RJ45", "bidirectional", "L", -5.08),
                ("5", "GND", "power_in", "L", -10.16),
                ("6", "PIN33_STRB", "output", "R", 5.08),
                ("7", "PIN35_CFAR", "output", "R", -2.54),
            ],
            "PYNQSDR:Jetson_AGX_Orin_Module_7Pin",
        )
    )

    syms.append(
        make_box_symbol11(
            "LogicTracer_100MHz",
            "J",
            25.40,
            20.32,
            [
                ("1", "CH0_ENV", "input", "L", 7.62),
                ("2", "CH1_TLAST", "input", "L", 2.54),
                ("3", "CH2_UDP", "input", "L", -2.54),
                ("4", "CH3_CFAR", "input", "L", -7.62),
                ("5", "GND", "power_in", "B", 0.0),
            ],
            "PYNQSDR:Logic_Header_1x05_Perim",
        )
    )

    syms.append(
        make_box_symbol11(
            "RJ45_Shielded_Cat6A",
            "J",
            15.24,
            15.24,
            [
                ("1", "ETH_A", "bidirectional", "L", 2.54),
                ("2", "ETH_B", "bidirectional", "R", 2.54),
                ("3", "SHLD", "power_in", "B", 0.0),
            ],
            "PYNQSDR:RJ45_Cat6A_Coupler_Perim",
        )
    )

    write_sym_lib11(SYM_PATH, syms)


# ---------------------------------------------------------------------------
# 2. SMD RF Passives, Toroids, Baluns, Filters, and Perimeter Connectors
# ---------------------------------------------------------------------------


def build_smd_passives_and_rf() -> None:
    # 1. R_0805_RF (pads at x = -1.0, +1.0)
    vb = VrmlBuilder()
    vb.add_box(-0.95, 0, 0.28, 0.45, 1.25, 0.55, CLR_TIN, shininess=0.7)
    vb.add_box(0.95, 0, 0.28, 0.45, 1.25, 0.55, CLR_TIN, shininess=0.7)
    vb.add_box(0, 0, 0.30, 1.45, 1.25, 0.55, (0.14, 0.15, 0.18), shininess=0.35)
    vb.save(SHAPES_DIR / "R_0805_RF.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "R_0805_RF",
        "0805 thin-film RF resistor",
        [smd_pad11("1", -1.05, 0.0, NS, 1.0, 1.3), smd_pad11("2", 1.05, 0.0, NS, 1.0, 1.3)],
        ["R_0805_RF.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_rect_dual_fab(-1.6, -0.8, 1.6, 0.8, NS, "R0805"),
    )

    # 2. C_0805_RF (NP0/C0G MLCC)
    vb = VrmlBuilder()
    vb.add_box(-0.95, 0, 0.38, 0.45, 1.25, 0.75, CLR_TIN, shininess=0.7)
    vb.add_box(0.95, 0, 0.38, 0.45, 1.25, 0.75, CLR_TIN, shininess=0.7)
    vb.add_box(0, 0, 0.40, 1.45, 1.25, 0.75, (0.76, 0.58, 0.36), shininess=0.38)
    vb.save(SHAPES_DIR / "C_0805_RF.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "C_0805_RF",
        "0805 C0G/X7R RF ceramic capacitor",
        [smd_pad11("1", -1.05, 0.0, NS, 1.0, 1.3), smd_pad11("2", 1.05, 0.0, NS, 1.0, 1.3)],
        ["C_0805_RF.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_rect_dual_fab(-1.6, -0.8, 1.6, 0.8, NS, "C0805"),
    )

    # 3. C_1210_Bulk (10uF / 4.7uF low-ESR bulk MLCC/tantalum)
    vb = VrmlBuilder()
    vb.add_box(-1.5, 0, 0.75, 0.55, 2.4, 1.5, CLR_TIN, shininess=0.7)
    vb.add_box(1.5, 0, 0.75, 0.55, 2.4, 1.5, CLR_TIN, shininess=0.7)
    vb.add_box(0, 0, 0.78, 2.5, 2.4, 1.5, (0.84, 0.66, 0.24), shininess=0.38)
    vb.save(SHAPES_DIR / "C_1210_Bulk.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "C_1210_Bulk",
        "1210 low-ESR bulk decoupling capacitor",
        [smd_pad11("1", -1.6, 0.0, NS, 1.1, 2.5), smd_pad11("2", 1.6, 0.0, NS, 1.1, 2.5)],
        ["C_1210_Bulk.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_rect_dual_fab(-2.3, -1.4, 2.3, 1.4, NS, "C1210"),
    )

    # 4. L_1008_RF (wirewound ceramic RF inductor / bias choke)
    vb = VrmlBuilder()
    vb.add_box(-1.2, 0, 0.65, 0.55, 2.0, 1.3, CLR_TIN, shininess=0.7)
    vb.add_box(1.2, 0, 0.65, 0.55, 2.0, 1.3, CLR_TIN, shininess=0.7)
    vb.add_box(0, 0, 0.68, 1.8, 1.8, 1.25, (0.92, 0.93, 0.95), shininess=0.3)
    for k in range(5):
        vb.add_box(-0.6 + 0.3 * k, 0, 0.70, 0.16, 1.92, 1.32, CLR_COPPER, shininess=0.65)
    vb.save(SHAPES_DIR / "L_1008_RF.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "L_1008_RF",
        "1008 wirewound ceramic RF inductor",
        [smd_pad11("1", -1.3, 0.0, NS, 1.0, 2.1), smd_pad11("2", 1.3, 0.0, NS, 1.0, 2.1)],
        ["L_1008_RF.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_rect_dual_fab(-1.95, -1.15, 1.95, 1.15, NS, "L1008"),
    )

    # 5. L_Toroid_T37_6_SMD (Yellow carbonyl-iron Cauer LPF inductor!)
    vb = VrmlBuilder()
    vb.add_cylinder_z(0, 0, 0.05, 0.35, 4.4, (0.94, 0.95, 0.96), shininess=0.3)
    vb.add_torus_z(0, 0, 1.75, 3.3, 1.20, (0.88, 0.74, 0.14), shininess=0.35, n_seg=26, n_tube=14)
    for k in range(11):
        ang = (-0.72 + 1.44 * k / 10.0) * math.pi
        ca, sa = math.cos(ang), math.sin(ang)
        pts = [((3.3 + 1.35 * math.cos(2 * math.pi * s / 10)) * ca, (3.3 + 1.35 * math.cos(2 * math.pi * s / 10)) * sa, 1.75 + 1.35 * math.sin(2 * math.pi * s / 10)) for s in range(11)]
        vb.add_polyline(pts, 0.22, CLR_ENAMEL_RED, shininess=0.65)
    vb.add_box(-4.6, 0, 0.2, 1.4, 1.4, 0.35, CLR_TIN, shininess=0.7)
    vb.add_box(4.6, 0, 0.2, 1.4, 1.4, 0.35, CLR_TIN, shininess=0.7)
    vb.save(SHAPES_DIR / "L_Toroid_T37_6_SMD.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "L_Toroid_T37_6_SMD",
        "Amidon T37-6 HF low-pass filter toroid inductor",
        [smd_pad11("1", -4.6, 0.0, NS, 1.6, 1.6), smd_pad11("2", 4.6, 0.0, NS, 1.6, 1.6)],
        ["L_Toroid_T37_6_SMD.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_circle_dual_fab(0.0, 0.0, 4.8, NS, "LT37"),
    )

    # 6. D_SOD323_RF (1N5711 / BAT54 Schottky protection/detector diode: Pin 1=K, Pin 2=A)
    vb = VrmlBuilder()
    vb.add_box(-1.05, 0, 0.25, 0.45, 0.6, 0.45, CLR_TIN, shininess=0.7)
    vb.add_box(1.05, 0, 0.25, 0.45, 0.6, 0.45, CLR_TIN, shininess=0.7)
    vb.add_box(0, 0, 0.48, 1.75, 1.25, 0.90, CLR_IC_BLACK, shininess=0.35)
    vb.add_box(-0.55, 0, 0.94, 0.30, 1.20, 0.05, (0.88, 0.88, 0.90))
    vb.save(SHAPES_DIR / "D_SOD323_RF.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "D_SOD323_RF",
        "SOD-323 RF Schottky diode",
        [smd_pad11("1", -1.1, 0.0, NS, 0.9, 0.9), smd_pad11("2", 1.1, 0.0, NS, 0.9, 0.9)],
        ["D_SOD323_RF.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_rect_dual_fab(-1.6, -0.75, 1.6, 0.75, NS, "SOD323"),
    )

    # 7. Balun_FT37_43_SMD (1:1 Broadband RF Isolation Balun)
    vb = VrmlBuilder()
    vb.add_cylinder_z(0, 0, 0.05, 0.40, 5.0, (0.94, 0.95, 0.96), shininess=0.3)
    vb.add_torus_z(0, 0, 1.85, 3.55, 1.28, CLR_FERRITE, shininess=0.35, n_seg=28, n_tube=14)
    for k in range(8):
        base_ang = (-0.68 + k * 0.195) * math.pi
        for off, clr in ((-0.045, CLR_ENAMEL_RED), (0.045, CLR_ENAMEL_GRN)):
            ang = base_ang + off
            ca, sa = math.cos(ang), math.sin(ang)
            pts = [((3.55 + 1.46 * math.cos(2 * math.pi * s / 10)) * ca, (3.55 + 1.46 * math.cos(2 * math.pi * s / 10)) * sa, 1.85 + 1.46 * math.sin(2 * math.pi * s / 10)) for s in range(11)]
            vb.add_polyline(pts, 0.23, clr, shininess=0.65)
    for sx in (-5.4, 5.4):
        for sy in (-2.54, 2.54):
            vb.add_box(sx, sy, 0.18, 1.6, 1.1, 0.30, CLR_TIN, shininess=0.7)
    vb.save(SHAPES_DIR / "Balun_FT37_43_SMD.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "Balun_FT37_43_SMD",
        "1:1 Broadband RF Balun on Amidon FT37-43 Toroid",
        [
            smd_pad11("1", -5.4, -2.54, NS, 1.8, 1.2),
            smd_pad11("2", -5.4, 2.54, NS, 1.8, 1.2),
            smd_pad11("4", 5.4, -2.54, NS, 1.8, 1.2),
            smd_pad11("3", 5.4, 2.54, NS, 1.8, 1.2),
        ],
        ["Balun_FT37_43_SMD.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_circle_dual_fab(0.0, 0.0, 5.2, NS, "FT37"),
    )

    # 8. SOT89_SPF5189Z (pHEMT LNA: Pin 1=RFIN left, Pin 2=GND bottom/tab, Pin 3=RFOUT right)
    vb = VrmlBuilder()
    vb.add_box(0, 0, 0.85, 4.5, 2.6, 1.5, CLR_IC_BLACK, shininess=0.35)
    vb.add_box(-2.4, 0, 0.2, 1.0, 0.8, 0.35, CLR_TIN, shininess=0.7)
    vb.add_box(2.4, 0, 0.2, 1.0, 0.8, 0.35, CLR_TIN, shininess=0.7)
    vb.add_box(0, -1.8, 0.2, 1.8, 1.2, 0.35, CLR_TIN, shininess=0.7)
    vb.save(SHAPES_DIR / "SOT89_SPF5189Z.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "SOT89_SPF5189Z",
        "Qorvo SPF5189Z SOT-89 Ultra-Low-Noise MMIC LNA",
        [
            smd_pad11("1", -2.5, 0.0, NS, 1.3, 1.0),
            smd_pad11("2", 0.0, 2.0, NS, 2.0, 1.3),
            smd_pad11("3", 2.5, 0.0, NS, 1.3, 1.0),
        ],
        ["SOT89_SPF5189Z.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_rect_dual_fab(-3.2, -1.5, 3.2, 2.7, NS, "SOT89"),
    )

    # 9. ADE_25MH_SMD4 (Doubly-Balanced RF Mixer: 1=RF, 2=LO, 3=GND, 4=IF)
    vb = VrmlBuilder()
    vb.add_box(0, 0, 1.8, 7.8, 6.8, 3.2, CLR_ALUMINUM, shininess=0.65)
    for px, py in ((-4.2, 2.0), (-4.2, -2.0), (0.0, -3.8), (4.2, 0.0)):
        vb.add_box(px, py, 0.2, 1.4, 1.1, 0.35, CLR_GOLD, shininess=0.75)
    vb.save(SHAPES_DIR / "ADE_25MH_SMD4.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "ADE_25MH_SMD4",
        "Mini-Circuits ADE-25MH Doubly-Balanced RF Mixer",
        [
            smd_pad11("1", -4.2, -2.0, NS, 1.6, 1.2),
            smd_pad11("2", -4.2, 2.0, NS, 1.6, 1.2),
            smd_pad11("3", 0.0, 3.8, NS, 1.8, 1.2),
            smd_pad11("4", 4.2, 0.0, NS, 1.6, 1.2),
        ],
        ["ADE_25MH_SMD4.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_rect_dual_fab(-5.1, -3.6, 5.1, 4.5, NS, "ADE25"),
    )

    # 10. BPF_78MHz_Shielded (78 MHz IF Bandpass Filter: 1=IN, 2=GND, 3=OUT)
    vb = VrmlBuilder()
    vb.add_box(0, 0, 2.2, 9.6, 5.6, 4.0, CLR_ALUMINUM, shininess=0.68)
    vb.save(SHAPES_DIR / "BPF_78MHz_Shielded.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "BPF_78MHz_Shielded",
        "78 MHz Shielded IF Bandpass Filter",
        [
            smd_pad11("1", -5.2, 0.0, NS, 1.6, 1.4),
            smd_pad11("2", 0.0, 3.2, NS, 2.2, 1.2),
            smd_pad11("3", 5.2, 0.0, NS, 1.6, 1.4),
        ],
        ["BPF_78MHz_Shielded.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_rect_dual_fab(-6.1, -3.0, 6.1, 3.9, NS, "BPF78"),
    )

    # 11. MSOP10_LT3042 (5-pin logical footprint for ultra-low-noise LDO)
    vb = VrmlBuilder()
    vb.add_box(0, 0, 0.65, 4.2, 4.2, 1.1, CLR_IC_BLACK, shininess=0.35)
    vb.save(SHAPES_DIR / "MSOP10_LT3042.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "MSOP10_LT3042",
        "Analog Devices LT3042 Ultra-Low-Noise RF LDO",
        [
            smd_pad11("1", -2.6, -2.0, NS, 1.4, 0.9),
            smd_pad11("2", -2.6, 0.0, NS, 1.4, 0.9),
            smd_pad11("3", -2.6, 2.0, NS, 1.4, 0.9),
            smd_pad11("4", 2.6, -1.5, NS, 1.4, 1.1),
            smd_pad11("5", 2.6, 1.5, NS, 1.4, 1.1),
        ],
        ["MSOP10_LT3042.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_rect_dual_fab(-3.4, -2.6, 3.4, 2.6, NS, "LT3042"),
    )

    # 12. TSSOP20_TXS0108E (8-pin logical footprint for 3.3V<->1.8V level shifter)
    vb = VrmlBuilder()
    vb.add_box(0, 0, 0.75, 5.2, 7.6, 1.2, CLR_IC_BLACK, shininess=0.35)
    vb.save(SHAPES_DIR / "TSSOP20_TXS0108E.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "TSSOP20_TXS0108E",
        "TI TXS0108E 3.3V-to-1.8V High-Speed Level Shifter",
        [
            smd_pad11("2", -3.4, -3.0, NS, 1.5, 0.9),
            smd_pad11("3", -3.4, -1.0, NS, 1.5, 0.9),
            smd_pad11("4", -3.4, 1.0, NS, 1.5, 0.9),
            smd_pad11("5", -3.4, 3.0, NS, 1.5, 0.9),
            smd_pad11("6", 0.0, 4.4, NS, 1.8, 1.1),
            smd_pad11("1", 3.4, -2.5, NS, 1.5, 0.9),
            smd_pad11("7", 3.4, 0.0, NS, 1.5, 0.9),
            smd_pad11("8", 3.4, 2.5, NS, 1.5, 0.9),
        ],
        ["TSSOP20_TXS0108E.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_rect_dual_fab(-4.3, -4.0, 4.3, 5.1, NS, "TXS0108"),
    )


def build_perimeter_rf_connectors() -> None:
    # 1. SMA_Edge_Launch: at angle=0°, threaded barrel extends LEFT (`-X`), signal pad 1 at (+2.2, 0), ground pad 2 at (+2.2, +3.2) & (-3.2)!
    vb = VrmlBuilder()
    # Gold flange at board edge x = 0.0 + threaded SMA barrel extending -8.5 mm outward (`-X`)
    vb.add_box(0.4, 0.0, 2.4, 1.6, 8.2, 5.2, CLR_GOLD, shininess=0.75)
    vb.add_segment((0.0, 0.0, 2.5), (-8.6, 0.0, 2.5), 3.1, CLR_GOLD, shininess=0.78)
    vb.add_segment((-8.6, 0.0, 2.5), (-8.9, 0.0, 2.5), 2.1, (0.95, 0.95, 0.97), shininess=0.3)
    vb.add_segment((-8.9, 0.0, 2.5), (-9.1, 0.0, 2.5), 0.65, CLR_GOLD, shininess=0.8)
    # Coplanar legs onto PCB
    vb.add_box(2.2, 0.0, 0.45, 2.6, 0.9, 0.7, CLR_GOLD, shininess=0.75)
    vb.add_box(2.2, 3.2, 0.45, 2.8, 1.3, 0.7, CLR_GOLD, shininess=0.75)
    vb.add_box(2.2, -3.2, 0.45, 2.8, 1.3, 0.7, CLR_GOLD, shininess=0.75)
    vb.save(SHAPES_DIR / "SMA_Edge_Launch.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "SMA_Edge_Launch",
        "50-Ohm Gold Edge-Launch SMA Coaxial Connector (barrel along -X at 0 deg)",
        [
            smd_pad11("1", 2.2, 0.0, NS, 2.8, 1.1),
            smd_pad11("2", 2.2, -3.2, NS, 2.8, 1.6),
            smd_pad11("2", 2.2, 3.2, NS, 2.8, 1.6),
        ],
        ["SMA_Edge_Launch.wrl"],
        SHAPES_REL,
        NS,
        attr="smd",
        extra_graphics=fp_rect_dual_fab(-8.6, -4.1, 3.6, 4.1, NS, "SMA"),
    )

    # 2. RJ45_Cat6A_Coupler_Perim (Shielded Cat6A RJ45 jack facing outward `-Y` at 0° or `+X` when rotated)
    vb = VrmlBuilder()
    vb.add_box(0.0, 0.0, 6.8, 16.0, 18.0, 13.2, CLR_STEEL, shininess=0.68)
    vb.add_box(-5.2, 9.1, 11.4, 2.2, 0.4, 1.4, (0.12, 0.82, 0.26), shininess=0.6)
    vb.add_box(5.2, 9.1, 11.4, 2.2, 0.4, 1.4, (0.94, 0.68, 0.10), shininess=0.6)
    vb.save(SHAPES_DIR / "RJ45_Cat6A_Coupler_Perim.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "RJ45_Cat6A_Coupler_Perim",
        "Shielded 1000BASE-T IEEE 1588 PTP RJ45 Perimeter Jack",
        [
            tht_pad11("1", -3.81, 2.54, NS),
            tht_pad11("2", 3.81, 2.54, NS),
            tht_pad11("3", 0.0, 6.35, NS, drill=1.2, size=2.1),
        ],
        ["RJ45_Cat6A_Coupler_Perim.wrl"],
        SHAPES_REL,
        NS,
        extra_graphics=fp_rect_dual_fab(-8.0, -9.0, 8.0, 9.0, NS, "RJ45"),
    )

    # 3. Logic_Header_1x05_Perim (Right-angle 5-pin 2.54 mm header for 100 MHz LogicTracer!)
    vb = VrmlBuilder()
    for i in range(5):
        py = (i - 2) * 2.54
        vb.add_box(0.0, -py, 1.8, 2.5, 2.5, 2.5, CLR_IC_BLACK, shininess=0.3)
        vb.add_cylinder_z(0.0, -py, -1.2, 3.2, 0.32, CLR_GOLD, shininess=0.75)
        vb.add_segment((0.0, -py, 2.2), (6.5, -py, 2.2), 0.32, CLR_GOLD, shininess=0.75)
    vb.save(SHAPES_DIR / "Logic_Header_1x05_Perim.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "Logic_Header_1x05_Perim",
        "5-pin 2.54mm right-angle perimeter header for LogicTracer 100MHz",
        [tht_pad11(str(i + 1), 0.0, (i - 2) * 2.54, NS, shape="rect" if i == 0 else "roundrect") for i in range(5)],
        ["Logic_Header_1x05_Perim.wrl"],
        SHAPES_REL,
        NS,
        extra_graphics=fp_rect_dual_fab(-1.5, -6.5, 6.5, 6.5, NS, "LH5"),
    )

    # 4. Power_Header_1x02_Perim (2-pin 2.54 mm perimeter DC supply header)
    vb = VrmlBuilder()
    for i, py in enumerate((-1.27, 1.27)):
        vb.add_box(0.0, -py, 3.2, 5.0, 2.54, 6.2, (0.10, 0.52, 0.28), shininess=0.35)
        vb.add_cylinder_z(0.0, -py, -1.2, 2.5, 0.40, CLR_TIN)
    vb.save(SHAPES_DIR / "Power_Header_1x02_Perim.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "Power_Header_1x02_Perim",
        "2-pin perimeter power terminal",
        [tht_pad11("1", 0.0, -1.27, NS, shape="rect"), tht_pad11("2", 0.0, 1.27, NS)],
        ["Power_Header_1x02_Perim.wrl"],
        SHAPES_REL,
        NS,
        extra_graphics=fp_rect_dual_fab(-2.5, -2.7, 2.5, 2.7, NS, "PH2"),
    )


def build_rf_and_fpga_modules() -> None:
    # 1. Si5351A_Module_5Pin
    vb = VrmlBuilder()
    vb.add_box(0, 0, 2.4, 14.0, 16.0, 1.4, CLR_SI_PURPLE, shininess=0.38)
    vb.add_box(0, 2.5, 3.6, 3.4, 2.6, 1.0, CLR_STEEL, shininess=0.7)
    vb.add_box(0, -2.5, 3.5, 3.2, 3.2, 0.9, CLR_IC_BLACK, shininess=0.3)
    vb.save(SHAPES_DIR / "Si5351A_Module_5Pin.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "Si5351A_Module_5Pin",
        "Si5351A Low-Jitter Clock Generator Module",
        [
            tht_pad11("1", -5.5, -5.08, NS, shape="rect"),
            tht_pad11("2", -5.5, -2.54, NS),
            tht_pad11("3", -5.5, 2.54, NS),
            tht_pad11("4", -5.5, 5.08, NS),
            tht_pad11("5", 5.5, 0.0, NS),
        ],
        ["Si5351A_Module_5Pin.wrl"],
        SHAPES_REL,
        NS,
        extra_graphics=fp_rect_dual_fab(-7.0, -8.0, 7.0, 8.0, NS, "SI5351"),
    )

    # 2. AD9226_Module_9Pin (12-bit 65 MSPS Parallel Pipeline ADC Daughterboard)
    vb = VrmlBuilder()
    vb.add_box(0, 0, 2.6, 26.0, 30.0, 1.5, CLR_ADC_TEAL, shininess=0.38)
    vb.add_box(0, 0, 3.9, 9.0, 9.0, 1.2, CLR_IC_BLACK, shininess=0.32)  # AD9226 LQFP-48
    vb.add_torus_z(-7.2, 2.5, 4.4, 2.6, 0.9, CLR_FERRITE, shininess=0.35, n_seg=22, n_tube=10)
    vb.save(SHAPES_DIR / "AD9226_Module_9Pin.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "AD9226_Module_9Pin",
        "Analog Devices AD9226 12-bit 65 MSPS Parallel ADC Module",
        [
            tht_pad11("1", -11.0, -10.16, NS, shape="rect"),
            tht_pad11("2", -11.0, -5.08, NS),
            tht_pad11("3", -11.0, 0.0, NS),
            tht_pad11("4", -11.0, 5.08, NS),
            tht_pad11("5", -11.0, 10.16, NS),
            tht_pad11("6", 11.0, -7.62, NS),
            tht_pad11("7", 11.0, -2.54, NS),
            tht_pad11("8", 11.0, 2.54, NS),
            tht_pad11("9", 11.0, 10.16, NS),
        ],
        ["AD9226_Module_9Pin.wrl"],
        SHAPES_REL,
        NS,
        extra_graphics=fp_rect_dual_fab(-13.0, -15.0, 13.0, 15.0, NS, "AD9226"),
    )

    # 3. AD9708_Module_5Pin (8-bit 125 MSPS Current-Output DAC Module)
    vb = VrmlBuilder()
    vb.add_box(0, 0, 2.6, 22.0, 22.0, 1.5, CLR_DAC_BLUE, shininess=0.38)
    vb.add_box(0, 0, 3.9, 8.5, 6.2, 1.3, CLR_IC_BLACK, shininess=0.32)
    vb.save(SHAPES_DIR / "AD9708_Module_5Pin.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "AD9708_Module_5Pin",
        "Analog Devices AD9708 8-bit High-Speed TX DAC Module",
        [
            tht_pad11("1", -9.0, -7.62, NS, shape="rect"),
            tht_pad11("2", -9.0, -2.54, NS),
            tht_pad11("3", -9.0, 2.54, NS),
            tht_pad11("4", -9.0, 7.62, NS),
            tht_pad11("5", 9.0, 0.0, NS),
        ],
        ["AD9708_Module_5Pin.wrl"],
        SHAPES_REL,
        NS,
        extra_graphics=fp_rect_dual_fab(-11.0, -11.0, 11.0, 11.0, NS, "AD9708"),
    )

    # 4. ADF4351_PLL_Module (35 MHz - 4.4 GHz Fractional-N Synthesizer Module)
    vb = VrmlBuilder()
    vb.add_box(0, 0, 2.6, 22.0, 24.0, 1.5, CLR_PLL_GREEN, shininess=0.38)
    vb.add_box(0, 1.0, 3.9, 5.5, 5.5, 1.0, CLR_IC_BLACK, shininess=0.32)
    vb.add_box(-4.5, -5.0, 3.9, 3.4, 2.6, 1.1, CLR_GOLD, shininess=0.72)  # 25 MHz low-phase-noise TCXO
    vb.save(SHAPES_DIR / "ADF4351_PLL_Module.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "ADF4351_PLL_Module",
        "Analog Devices ADF4351 35 MHz - 4.4 GHz Wideband Synthesizer",
        [
            tht_pad11("1", -9.0, -7.62, NS, shape="rect"),
            tht_pad11("2", -9.0, -3.81, NS),
            tht_pad11("3", -9.0, 0.0, NS),
            tht_pad11("4", -9.0, 3.81, NS),
            tht_pad11("5", -9.0, 7.62, NS),
            tht_pad11("6", 9.0, -3.81, NS),
            tht_pad11("7", 9.0, 3.81, NS),
        ],
        ["ADF4351_PLL_Module.wrl"],
        SHAPES_REL,
        NS,
        extra_graphics=fp_rect_dual_fab(-11.0, -12.0, 11.0, 12.0, NS, "ADF4351"),
    )

    # 5. Shared 3D VRML model for Digilent PYNQ-Z1 (Zynq-7020 + finned heatsink + Pmods + RJ45 + Audio + Switch)
    vb = VrmlBuilder()
    vb.add_box(0, 0, 3.2, 42.0, 46.0, 1.6, CLR_PYNQ_RED, shininess=0.40)
    # Zynq XC7Z020 BGA + finned black anodized heatsink
    vb.add_box(1.0, 1.0, 5.2, 16.0, 16.0, 2.4, CLR_HEATSINK, shininess=0.35)
    for fin in range(-6, 7, 2):
        vb.add_box(1.0 + fin, 1.0, 7.6, 0.9, 15.6, 3.2, CLR_HEATSINK, shininess=0.4)
    # Dual Pmod JA / JB headers on left edge
    vb.add_box(-18.5, 8.0, 6.2, 4.2, 14.0, 4.8, CLR_IC_BLACK)
    vb.add_box(-18.5, -8.0, 6.2, 4.2, 14.0, 4.8, CLR_IC_BLACK)
    # Gigabit Ethernet RJ45 jack on right edge (facing outward `+X`!)
    vb.add_box(16.5, -10.0, 8.8, 13.5, 14.5, 9.6, CLR_STEEL, shininess=0.68)
    # Pink power slide switch
    vb.add_box(14.0, 16.0, 5.4, 5.2, 3.6, 3.0, (0.88, 0.28, 0.54), shininess=0.45)
    # DDR3L 512MB IC
    vb.add_box(-4.0, -13.0, 4.5, 9.0, 12.0, 1.0, CLR_IC_BLACK)
    vb.save(SHAPES_DIR / "PYNQ_Z1_Core.wrl")

    pynq_variants = {
        "PYNQ_Z1_Module_6Pin": [
            ("1", -19.0, -11.43), ("2", -19.0, -3.81), ("3", -19.0, 3.81), ("4", -19.0, 11.43),
            ("5", 19.0, -5.08), ("6", 19.0, 7.62),
        ],
        "PYNQ_Z1_Module_7Pin": [
            ("1", -19.0, -15.24), ("2", -19.0, -7.62), ("5", -19.0, 0.0), ("6", -19.0, 7.62), ("7", -19.0, 15.24),
            ("3", 19.0, -5.08), ("4", 19.0, 5.08),
        ],
        "PYNQ_Z1_Module_8Pin": [
            ("1", -19.0, -10.16), ("7", -19.0, 0.0), ("8", -19.0, 10.16),
            ("2", 19.0, -12.70), ("3", 19.0, -6.35), ("4", 19.0, 0.0), ("5", 19.0, 6.35), ("6", 19.0, 12.70),
        ],
        "PYNQ_Z1_Module_9Pin": [
            ("1", -19.0, -12.70), ("2", -19.0, -7.62), ("3", -19.0, -2.54), ("4", -19.0, 2.54), ("5", -19.0, 7.62), ("6", -19.0, 12.70),
            ("7", 19.0, -10.16), ("8", 19.0, 0.0), ("9", 19.0, 10.16),
        ],
        "PYNQ_Z1_Module_10Pin": [
            ("1", -19.0, -15.24), ("2", -19.0, -10.16), ("3", -19.0, -5.08), ("4", -19.0, 0.0),
            ("5", -19.0, 5.08), ("6", -19.0, 10.16), ("7", -19.0, 15.24),
            ("8", 19.0, -7.62), ("9", 19.0, 0.0), ("10", 19.0, 12.70),
        ],
    }
    for fp_name, plist in pynq_variants.items():
        pads = [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in plist]
        write_mod_file11(
            PRETTY_DIR,
            fp_name,
            "Digilent PYNQ-Z1 Zynq-7020 FPGA SoC Carrier",
            pads,
            ["PYNQ_Z1_Core.wrl"],
            SHAPES_REL,
            NS,
            extra_graphics=fp_rect_dual_fab(-21.0, -23.0, 21.0, 23.0, NS, fp_name, 0.18),
        )

    # 6. Jetson_AGX_Orin_Module_7Pin (NVIDIA Jetson AGX Orin 64GB Developer Kit Carrier)
    vb = VrmlBuilder()
    vb.add_box(0, 0, 4.0, 44.0, 48.0, 2.2, CLR_ORIN_DARK, shininess=0.35)
    # Signature gunmetal finned aluminum AGX Orin thermal hood + silver top accent bar
    vb.add_box(2.0, 0.0, 11.0, 34.0, 38.0, 11.5, (0.22, 0.24, 0.28), shininess=0.48)
    for fin_y in range(-15, 16, 3):
        vb.add_box(2.0, fin_y, 17.2, 33.5, 1.2, 1.4, (0.30, 0.32, 0.36), shininess=0.55)
    vb.add_box(2.0, 16.5, 17.5, 34.0, 3.2, 1.5, CLR_ALUMINUM, shininess=0.72)
    # 40-pin GPIO header on left + MGBE RJ45 on lower-left
    vb.add_box(-18.5, 6.0, 6.8, 4.5, 22.0, 5.0, CLR_IC_BLACK)
    vb.add_box(-15.5, -14.0, 9.2, 13.0, 14.0, 9.5, CLR_STEEL, shininess=0.68)
    vb.save(SHAPES_DIR / "Jetson_AGX_Orin_64GB.wrl")
    orin_pads = [
        ("1", -19.5, -12.70), ("2", -19.5, -6.35), ("3", -19.5, 0.0), ("4", -19.5, 7.62), ("5", -19.5, 15.24),
        ("6", 19.5, -5.08), ("7", 19.5, 5.08),
    ]
    write_mod_file11(
        PRETTY_DIR,
        "Jetson_AGX_Orin_Module_7Pin",
        "NVIDIA Jetson AGX Orin 64GB Edge AI Module",
        [tht_pad11(n, px, py, NS, shape="rect" if n == "1" else "roundrect") for n, px, py in orin_pads],
        ["Jetson_AGX_Orin_64GB.wrl"],
        SHAPES_REL,
        NS,
        extra_graphics=fp_rect_dual_fab(-22.0, -24.0, 22.0, 24.0, NS, "ORIN", 0.18),
    )

    # 7. RF_Shield_Fence_V36 (`board_only` brushed aluminum isolation wall between RF & Digital sections)
    vb = VrmlBuilder()
    vb.add_box(0.0, 0.0, 4.5, 1.2, 36.0, 8.8, CLR_ALUMINUM, shininess=0.72)
    vb.save(SHAPES_DIR / "RF_Shield_Fence_V36.wrl")
    write_mod_file11(
        PRETTY_DIR,
        "RF_Shield_Fence_V36",
        "RF/Digital Shield Partition Fence 36mm",
        [],
        ["RF_Shield_Fence_V36.wrl"],
        SHAPES_REL,
        NS,
        attr="board_only",
        extra_graphics=fp_rect_dual_fab(-0.6, -18.0, 0.6, 18.0, NS, "FENCE36", 0.15),
    )


def build_all() -> None:
    PRETTY_DIR.mkdir(parents=True, exist_ok=True)
    SHAPES_DIR.mkdir(parents=True, exist_ok=True)
    for old_f in list(PRETTY_DIR.glob("*.kicad_mod")) + list(SHAPES_DIR.glob("*.wrl")):
        if not old_f.stem.startswith("Jumper_"):
            old_f.unlink()
    build_symbols()
    build_smd_passives_and_rf()
    build_perimeter_rf_connectors()
    build_rf_and_fpga_modules()
    print(f"[OK] Built PYNQSDR KiCad 11 library: {SYM_PATH}, {len(list(PRETTY_DIR.glob('*.kicad_mod')))} footprints, {len(list(SHAPES_DIR.glob('*.wrl')))} 3D models.")


if __name__ == "__main__":
    build_all()
