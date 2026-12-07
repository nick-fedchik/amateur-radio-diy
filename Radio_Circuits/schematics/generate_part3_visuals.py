#!/usr/bin/env python3
"""Generate all 6 300-DPI figures for Part 3 (Heterodyne, I/Q, Tayloe, MCP602 SDR):
  - Fig 1: part3-ssb-superhet-mirror.png (AM vs SSB power, mixer downconversion, image channel, MCP602 AChKh)
  - Fig 2: part3-iq-phasor-tayloe.png (Euler I/Q phasor rotation +5/-5 kHz & 2-switch vs 4-phase Tayloe timing)
  - Fig 3: part3-lab1-het-schematic.png (KiCad 10 ERC-verified single-channel heterodyne with Si5351A, CD4066BE, 2 encoders)
  - Fig 4: part3-lab1-het-breadboard.png (Global BB-102 + official Pico 2 W + DIP-14 CD4066BE + Si5351A + 2 encoders)
  - Fig 5: part3-lab2-iq-sdr-schematic.png (KiCad 10 ERC-verified dual-channel I/Q SDR with MCP602 at +1.05 V bias)
  - Fig 6: part3-lab2-iq-sdr-breadboard.png (Global BB-102 + DIP-14 CD4066BE + DIP-8 MCP602 + Si5351A + 2 encoders)
"""

import sys
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

from kicad_builder import KiCadSchematic, IMG_DIR, build_radiocourse_lib
from breadboard_kit import (
    COL_X, xy, draw_breadboard_base, draw_pico2w_board, draw_dip_ic, draw_wire,
    draw_axial_part, draw_ceramic_cap, draw_electrolytic_cap,
    draw_schottky, draw_testpoint, callout,
)

plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


# ==============================================================================
# FIGURE 1: AM vs SSB, Mixer Downconversion, Image Channel & MCP602 Response
# ==============================================================================
def gen_fig1_ssb_superhet():
    fig, axes = plt.subplots(2, 2, figsize=(13.6, 8.5), dpi=300)
    (ax_ssb, ax_mix), (ax_img, ax_bode) = axes

    # Panel A: AM vs SSB spectrum & power budget
    ax_ssb.axvspan(6996.6, 6999.7, color="#CBD5E1", alpha=0.55, label="Нижня бічна смуга LSB (вимкнена у USB)")
    ax_ssb.axvspan(7000.3, 7003.4, color="#BFDBFE", alpha=0.85)
    f_usb = np.linspace(7000.3, 7003.4, 200)
    shape_usb = 0.88 * np.sin(np.pi * (f_usb - 7000.3) / 3.1) ** 0.7
    ax_ssb.fill_between(f_usb, 0, shape_usb, color="#2563EB", alpha=0.65, label="Односмугова USB: 100 % потужності в голос!")
    f_lsb = np.linspace(6996.6, 6999.7, 200)
    shape_lsb = 0.34 * np.sin(np.pi * (7000.3 - (14000.0 - f_lsb) + 0.6) / 3.1)
    ax_ssb.plot([7000.0, 7000.0], [0, 1.0], color="#DC2626", lw=3.2, label="Несуча хвиля AM (≥ 67 % потужності — мовчить)")
    ax_ssb.plot(f_lsb, 0.32 * np.sin(np.pi * (f_lsb - 6996.6) / 3.1) ** 0.7, color="#DC2626", lw=1.6, ls="--", label="Бічні смуги звичайної AM (по ≤ 16,5 %)")
    ax_ssb.plot(f_usb, 0.32 * np.sin(np.pi * (f_usb - 7000.3) / 3.1) ** 0.7, color="#DC2626", lw=1.6, ls="--")
    ax_ssb.set_title("А. Енергетичний спектр звичайної AM проти односмугової SSB", fontsize=10.3, fontweight="bold", color="#0F172A")
    ax_ssb.set_xlabel("Частота в діапазоні 40 метрів, кГц", fontsize=9)
    ax_ssb.set_ylabel("Відносна потужність, в. о.", fontsize=9)
    ax_ssb.set_xlim(6995.5, 7004.5)
    ax_ssb.set_ylim(0, 1.18)
    ax_ssb.grid(True, alpha=0.3)
    ax_ssb.legend(loc="upper left", fontsize=7.6, framealpha=0.93)

    # Panel B: Heterodyne multiplication -> sum & difference
    freqs = [0.005, 7.050, 7.055, 14.105]
    ax_mix.vlines(7.055, 0, 0.85, color="#2563EB", lw=3.2, label="Вхідна станція f_RF = 7,055 МГц")
    ax_mix.vlines(7.050, 0, 1.00, color="#16A34A", lw=3.2, ls="--", label="Гетеродин Si5351A f_LO = 7,050 МГц")
    ax_mix.vlines(0.25, 0, 0.78, color="#7C3AED", lw=4.0, label="Різниця |f_RF − f_LO| = 5 кГц (у смузі АЦП!)")
    ax_mix.vlines(14.105, 0, 0.42, color="#94A3B8", lw=2.8, label="Сума f_RF + f_LO = 14,105 МГц (придушена ФНЧ)")
    ax_mix.axvspan(0, 1.2, color="#EDE9FE", alpha=0.65)
    ax_mix.annotate("Низька ПЧ 5 кГц\nпроходить ФНЧ", xy=(0.25, 0.78), xytext=(1.6, 0.82),
                    fontsize=8.2, fontweight="bold", color="#5B21B6",
                    bbox=dict(boxstyle="round,pad=0.25", fc="#F5F3FF", ec="#7C3AED"),
                    arrowprops=dict(arrowstyle="->", color="#7C3AED", lw=1.2))
    ax_mix.annotate("Зрізається конденсатором\n10 нФ до нуля", xy=(14.105, 0.42), xytext=(9.2, 0.58),
                    fontsize=8.0, color="#475569",
                    bbox=dict(boxstyle="round,pad=0.25", fc="#F8FAFC", ec="#94A3B8"),
                    arrowprops=dict(arrowstyle="->", color="#64748B", lw=1.1))
    ax_mix.set_title("Б. Перенесення частоти вниз змішувачем (гетеродин 7,050 МГц)", fontsize=10.3, fontweight="bold", color="#0F172A")
    ax_mix.set_xlabel("Частота спектра, МГц (різницю 5 кГц показано ліворуч)", fontsize=9)
    ax_mix.set_ylabel("Амплітуда складової, в. о.", fontsize=9)
    ax_mix.set_xlim(-0.4, 15.2)
    ax_mix.set_ylim(0, 1.18)
    ax_mix.grid(True, alpha=0.3)
    ax_mix.legend(loc="upper right", fontsize=7.6, framealpha=0.93)

    # Panel C: Image channel folding in a 1-channel mixer
    df = np.linspace(-10, 10, 500)
    sig_want = np.exp(-((df - 5.0) / 1.1) ** 2)
    sig_img = 0.72 * np.exp(-((df + 5.0) / 1.1) ** 2)
    ax_img.fill_between(df, 0, sig_want, color="#2563EB", alpha=0.65, label="Корисна верхня станція (+5 кГц → 7,055 МГц)")
    ax_img.fill_between(df, 0, sig_img, color="#DC2626", alpha=0.55, label="Дзеркальна завада (−5 кГц → 7,045 МГц)")
    df_pos = np.linspace(0, 10, 250)
    folded = 0.72 * np.exp(-((df_pos - 5.0) / 1.1) ** 2)
    ax_img.plot(df_pos, folded, color="#991B1B", lw=2.2, ls=":", label="Після 1-канального змішувача: накладання на +5 кГц!")
    ax_img.axvline(0.0, color="#16A34A", lw=2.0, ls="--", label="Опора гетеродина f_LO (0 кГц)")
    ax_img.annotate("Згортання cos(−Δωt) = cos(+Δωt)", xy=(4.6, 0.68), xytext=(-8.8, 0.88),
                    fontsize=8.2, fontweight="bold", color="#991B1B",
                    bbox=dict(boxstyle="round,pad=0.25", fc="#FEF2F2", ec="#DC2626"),
                    arrowprops=dict(arrowstyle="->", color="#DC2626", lw=1.3, connectionstyle="arc3,rad=-0.22"))
    ax_img.set_title("В. Пастка дзеркального каналу в одноканальному змішувачі", fontsize=10.3, fontweight="bold", color="#0F172A")
    ax_img.set_xlabel("Зсув частоти відносно гетеродина Δf = f_RF − f_LO, кГц", fontsize=9)
    ax_img.set_ylabel("Рівень у тракті ПЧ, в. о.", fontsize=9)
    ax_img.set_xlim(-10, 10)
    ax_img.set_ylim(0, 1.18)
    ax_img.grid(True, alpha=0.3)
    ax_img.legend(loc="lower left", fontsize=7.5, framealpha=0.93)

    # Panel D: MCP602-I/P Non-inverting Baseband Stage Frequency Response
    f = np.logspace(0.5, 5.3, 600)  # 3 Hz .. 200 kHz
    s = 1j * 2 * np.pi * f
    Rs, Ch = 600.0, 10e-9
    Cc, Rb = 1e-6, 32e3  # 100k || 47k = 31.97k input bias network!
    Rf, Cf = 47e3, 1e-9
    Rg, Cg = 1e3, 10e-6
    H_sw = 1.0 / (1.0 + s * Rs * Ch)
    H_ac = (s * Rb * Cc) / (1.0 + s * Rb * Cc)
    Zf = Rf / (1.0 + s * Rf * Cf)
    Zg = Rg + 1.0 / (s * Cg)
    H_op_ideal = 1.0 + Zf / Zg
    # Include MCP602 open-loop GBW = 2.8 MHz
    A_ol = 2.8e6 / (f * 1j + 1e-3)
    H_op = 1.0 / (1.0 / H_op_ideal + 1.0 / A_ol)
    H_tot = H_sw * H_ac * H_op

    ax_bode.semilogx(f, 20 * np.log10(np.abs(H_op)), color="#EA580C", lw=1.8, ls="--", label="Окремо каскад ОП MCP602 (×48 = +33,6 дБ)")
    ax_bode.semilogx(f, 20 * np.log10(np.abs(H_tot)), color="#2563EB", lw=2.3, label="Повний тракт: ключ + зміщення + MCP602")
    ax_bode.axvspan(300, 3400, color="#DCFCE7", alpha=0.75, label="Мовна смуга SSB (300–3400 Гц)")
    ax_bode.axvline(3386, color="#16A34A", lw=1.3, ls=":", label="Полюс зворотного зв’язку f_p ≈ 3,39 кГц")
    ax_bode.axvline(62500, color="#DC2626", lw=1.3, ls="-.", label="Межа Найквіста на канал (62,5 кГц)")
    ax_bode.set_title("Г. Розрахункова АЧХ квадратурного підсилювача на MCP602-I/P", fontsize=10.3, fontweight="bold", color="#0F172A")
    ax_bode.set_xlabel("Різницева звукова частота |Δf|, Гц (логарифмічна шкала)", fontsize=9)
    ax_bode.set_ylabel("Коефіцієнт передачі, дБ", fontsize=9)
    ax_bode.set_ylim(-22, 40)
    ax_bode.grid(True, which="both", alpha=0.3)
    ax_bode.legend(loc="lower left", fontsize=7.5, framealpha=0.93)

    fig.tight_layout(pad=1.1)
    out = IMG_DIR / "part3-ssb-superhet-mirror.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# FIGURE 2: I/Q Phasor Rotation (+5 kHz vs -5 kHz) & Tayloe Timing
# ==============================================================================
def gen_fig2_iq_phasor_tayloe():
    fig, (ax_ph, ax_tm) = plt.subplots(1, 2, figsize=(13.4, 5.4), dpi=300, gridspec_kw={"width_ratios": [1.0, 1.35]})

    # Panel A: Complex plane I + jQ
    theta = np.linspace(0, 2 * np.pi, 300)
    ax_ph.plot(np.cos(theta), np.sin(theta), color="#CBD5E1", lw=1.6, ls="--")
    ax_ph.axhline(0, color="#64748B", lw=1.0)
    ax_ph.axvline(0, color="#64748B", lw=1.0)

    # Positive frequency (+5 kHz, CCW)
    ang_pos = np.deg2rad(52)
    ax_ph.annotate("", xy=(np.cos(ang_pos), np.sin(ang_pos)), xytext=(0, 0),
                   arrowprops=dict(arrowstyle="->,head_width=0.35", color="#2563EB", lw=2.8))
    arc_p = np.linspace(0.15, ang_pos + 0.55, 80)
    ax_ph.plot(0.72 * np.cos(arc_p), 0.72 * np.sin(arc_p), color="#2563EB", lw=2.0)
    ax_ph.annotate("", xy=(0.72 * np.cos(arc_p[-1]), 0.72 * np.sin(arc_p[-1])),
                   xytext=(0.72 * np.cos(arc_p[-4]), 0.72 * np.sin(arc_p[-4])),
                   arrowprops=dict(arrowstyle="->", color="#2563EB", lw=2.0))
    ax_ph.text(0.18, 0.86, "Верхня смуга USB\nΔf = +5 кГц (проти год. стрілки)",
               fontsize=8.6, fontweight="bold", color="#1D4ED8",
               bbox=dict(boxstyle="round,pad=0.22", fc="#EFF6FF", ec="#2563EB"))

    # Negative frequency (-5 kHz, CW)
    ang_neg = np.deg2rad(-48)
    ax_ph.annotate("", xy=(np.cos(ang_neg), np.sin(ang_neg)), xytext=(0, 0),
                   arrowprops=dict(arrowstyle="->,head_width=0.35", color="#DC2626", lw=2.8))
    arc_n = np.linspace(-0.15, ang_neg - 0.55, 80)
    ax_ph.plot(0.72 * np.cos(arc_n), 0.72 * np.sin(arc_n), color="#DC2626", lw=2.0)
    ax_ph.annotate("", xy=(0.72 * np.cos(arc_n[-1]), 0.72 * np.sin(arc_n[-1])),
                   xytext=(0.72 * np.cos(arc_n[-4]), 0.72 * np.sin(arc_n[-4])),
                   arrowprops=dict(arrowstyle="->", color="#DC2626", lw=2.0))
    ax_ph.text(0.12, -0.96, "Дзеркальна нижня смуга LSB\nΔf = −5 кГц (за год. стрілкою)",
               fontsize=8.6, fontweight="bold", color="#991B1B",
               bbox=dict(boxstyle="round,pad=0.22", fc="#FEF2F2", ec="#DC2626"))

    # Projections on I and Q
    ax_ph.plot([np.cos(ang_pos), np.cos(ang_pos)], [0, np.sin(ang_pos)], color="#2563EB", lw=1.2, ls=":")
    ax_ph.plot([0, np.cos(ang_pos)], [np.sin(ang_pos), np.sin(ang_pos)], color="#2563EB", lw=1.2, ls=":")
    ax_ph.set_aspect("equal")
    ax_ph.set_xlim(-1.32, 1.32)
    ax_ph.set_ylim(-1.28, 1.28)
    ax_ph.set_title("А. Фазор Ейлера z(t) = I(t) + jQ(t) розрізняє знак Δf", fontsize=10.3, fontweight="bold", color="#0F172A")
    ax_ph.set_xlabel("Синфазна проєкція I = A·cos(2πΔft)  [ADC0]", fontsize=9)
    ax_ph.set_ylabel("Квадратурна проєкція Q = A·sin(2πΔft)  [ADC1]", fontsize=9)
    ax_ph.grid(True, alpha=0.28)

    # Panel B: 2-switch 50% duty vs 4-phase 25% Tayloe commutator
    t_norm = np.linspace(0, 1.0, 1000, endpoint=False)
    rows = [
        ("2 ключі: CLK0 (0°, 50 %)", (t_norm < 0.50), "#2563EB", 5.2),
        ("2 ключі: CLK1 (90°, 50 %)", ((t_norm >= 0.25) & (t_norm < 0.75)), "#0284C7", 4.1),
        ("Тейло φ₁ (0°..90°, 25 %)", (t_norm < 0.25), "#16A34A", 2.6),
        ("Тейло φ₂ (90°..180°, 25 %)", ((t_norm >= 0.25) & (t_norm < 0.50)), "#15803D", 1.7),
        ("Тейло φ₃ (180°..270°, 25 %)", ((t_norm >= 0.50) & (t_norm < 0.75)), "#CA8A04", 0.8),
        ("Тейло φ₄ (270°..360°, 25 %)", (t_norm >= 0.75), "#EA580C", -0.1),
    ]
    ax_tm.axvspan(0.25, 0.50, ymin=0.63, ymax=0.96, color="#FEE2E2", alpha=0.85)
    ax_tm.text(0.375, 5.92, "Перекриття 90°:\nобидва ключі відкриті", ha="center", va="center",
               fontsize=7.9, fontweight="bold", color="#991B1B",
               bbox=dict(boxstyle="round,pad=0.18", fc="#FEF2F2", ec="#DC2626", lw=0.9))
    ax_tm.axhline(3.45, color="#94A3B8", lw=1.2, ls="--")
    for label, mask, clr, y0 in rows:
        ax_tm.plot(t_norm, y0 + 0.62 * mask.astype(float), color=clr, lw=2.0)
        ax_tm.fill_between(t_norm, y0, y0 + 0.62 * mask.astype(float), color=clr, alpha=0.25)
        ax_tm.text(-0.02, y0 + 0.30, label, ha="right", va="center", fontsize=8.2, fontweight="bold", color="#1E293B")
    ax_tm.set_xlim(-0.56, 1.03)
    ax_tm.set_ylim(-0.45, 6.45)
    ax_tm.set_yticks([])
    ax_tm.set_xticks([0.0, 0.25, 0.50, 0.75, 1.0])
    ax_tm.set_xticklabels(["0\n(0°)", "T/4\n(90°)", "T/2\n(180°)", "3T/4\n(270°)", "T\n(360°)"])
    ax_tm.set_title("Б. Наш навчальний 2-ключовий змішувач проти 4-фазного детектора Тейло", fontsize=10.3, fontweight="bold", color="#0F172A")
    ax_tm.set_xlabel("Частка періоду гетеродина T = 1 / f_LO", fontsize=9)
    ax_tm.grid(True, axis="x", alpha=0.35)

    fig.tight_layout(pad=1.1)
    out = IMG_DIR / "part3-iq-phasor-tayloe.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# FIGURE 3: KiCad 10 Schematic — Part 3 Lab 1 (Single-Channel Heterodyne)
# ==============================================================================
def gen_fig3_lab1_schematic():
    sch = KiCadSchematic("part3-lab1-het-schematic", paper="A3")

    # --- Block 1: RF Input + CD4066BE Single-Channel Sampling Mixer + +1.65V Bias ---
    # Antenna WA1 -> C1 (100 pF NP0) -> node RF_IN (with L1 = 100 uH static-bleed RFC to GND) -> IN_A [1] of U2 (CD4066BE)
    # U2 CD4066BE centered at (96.52, 96.52) -> Left pins at x = 96.52 - 16.51 = 80.01, Right pins at x = 96.52 + 16.51 = 113.03
    u2_x, u2_y = 96.52, 96.52
    sch.add_symbol("RadioCourse:CD4066BE_Quad", "U2", "CD4066BE", u2_x, u2_y,
                   ref_offset=(0, -19.05, 0), val_offset=(0, 19.05, 0), justify="center")

    # VDD [14] at (80.01, 83.82) -> +3V3 + C4 100 nF decoupling placed cleanly ABOVE IN_A
    sch.add_wire(72.39, 83.82, 80.01, 83.82)
    sch.add_wire(72.39, 68.58, 72.39, 83.82)
    sch.add_wire(72.39, 66.04, 72.39, 68.58)
    sch.add_power("+3V3", 72.39, 66.04)
    sch.add_wire(62.23, 68.58, 72.39, 68.58)
    sch.add_junction(72.39, 68.58)
    sch.add_wire(62.23, 68.58, 62.23, 71.12)
    sch.add_symbol("Device:C", "C4", "100 нФ", 62.23, 74.93, angle=0,
                   ref_offset=(-3.81, -1.27, 0), val_offset=(-3.81, 1.27, 0), justify="right")
    sch.add_wire(62.23, 78.74, 62.23, 81.28)
    sch.add_power("GND", 62.23, 81.28)

    # IN_A [1] at (80.01, 88.90): WA1 -> C1 (100 pF) -> node (53.34, 88.90) with L1 (100 uH RFC) -> node (80.01, 88.90)
    # Device:Antenna at (30.48, 81.28) has Pin 1 at (30.48, 86.36)!
    sch.add_symbol("Device:Antenna", "WA1", "Антена КХ (3–5 м)", 30.48, 81.28,
                   ref_offset=(-2.54, -2.54, 0), val_offset=(-2.54, 0.0, 0), justify="right")
    sch.add_wire(30.48, 86.36, 30.48, 88.90)
    sch.add_wire(30.48, 88.90, 35.56, 88.90)
    sch.add_symbol("Device:C", "C1", "100 пФ NP0", 39.37, 88.90, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(43.18, 88.90, 53.34, 88.90)
    sch.add_wire(53.34, 88.90, 80.01, 88.90)
    sch.add_junction(53.34, 88.90)
    sch.add_wire(53.34, 88.90, 53.34, 93.98)
    sch.add_symbol("Device:L_Ferrite", "L1", "100 мкГн (ВЧ-дросель)", 53.34, 97.79, angle=0,
                   ref_offset=(-3.81, -1.27, 0), val_offset=(-3.81, 1.27, 0), justify="right")
    sch.add_wire(53.34, 101.60, 53.34, 104.14)
    sch.add_power("GND", 53.34, 104.14)

    # CTL_A [13] at (80.01, 91.44): driven by label CLK0_LO at exact wire tip!
    sch.add_wire(69.85, 91.44, 80.01, 91.44)
    sch.add_label("CLK0_LO", 69.85, 91.44, angle=180)

    # Unused switches B, C, D & VSS [7] on left side: tie IN_B [4], CTL_B [5], IN_C [8], CTL_C [6], IN_D [11], VSS [7] cleanly to GND bus at x = 74.93
    y_left_gnd = [96.52, 99.06, 104.14, 106.68, 109.22, 111.76]
    for yp in y_left_gnd:
        sch.add_wire(74.93, yp, 80.01, yp)
    for y_a, y_b in zip(y_left_gnd[:-1], y_left_gnd[1:]):
        sch.add_wire(74.93, y_a, 74.93, y_b)
        sch.add_junction(74.93, y_b)
    sch.add_wire(74.93, 111.76, 74.93, 116.84)
    sch.add_power("GND", 74.93, 116.84)
    sch.add_pwr_flag(74.93, 116.84)

    # Unused right pins of U2: OUT_B [3] (96.52), OUT_C [9] (104.14), OUT_D [10] (106.68) -> no_connect; CTL_D [12] (109.22) -> GND
    sch.add_no_connect(113.03, 96.52)
    sch.add_no_connect(113.03, 104.14)
    sch.add_no_connect(113.03, 106.68)
    sch.add_wire(113.03, 109.22, 118.11, 109.22)
    sch.add_wire(118.11, 109.22, 118.11, 114.30)
    sch.add_power("GND", 118.11, 114.30)

    # OUT_A [2] at (113.03, 88.90):
    # Hold cap C2 = 10 nF to GND at x=123.19 -> AC coupling C3 = 1 uF -> +1.65V bias R1/R2 (100k/100k) -> anti-alias R3=4.7k, C5=10nF -> ADC0_IN
    sch.add_wire(113.03, 88.90, 123.19, 88.90)
    sch.add_wire(123.19, 88.90, 129.54, 88.90)
    sch.add_junction(123.19, 88.90)
    sch.add_wire(123.19, 88.90, 123.19, 93.98)
    sch.add_symbol("Device:C", "C2", "10 нФ", 123.19, 97.79, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(123.19, 101.60, 123.19, 104.14)
    sch.add_power("GND", 123.19, 104.14)

    sch.add_symbol("Device:C", "C3", "1 мкФ", 133.35, 88.90, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(137.16, 88.90, 147.32, 88.90)
    sch.add_wire(147.32, 88.90, 154.94, 88.90)
    sch.add_junction(147.32, 88.90)
    # R1 = 100k to +3V3, R2 = 100k to GND at x = 147.32
    sch.add_wire(147.32, 83.82, 147.32, 88.90)
    sch.add_symbol("Device:R", "R1", "100 кОм", 147.32, 80.01, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(147.32, 73.66, 147.32, 76.20)
    sch.add_power("+3V3", 147.32, 73.66)

    sch.add_wire(147.32, 88.90, 147.32, 93.98)
    sch.add_symbol("Device:R", "R2", "100 кОм", 147.32, 97.79, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(147.32, 101.60, 147.32, 104.14)
    sch.add_power("GND", 147.32, 104.14)

    # R3 = 4.7 kOhm + C5 = 10 nF anti-aliasing LPF -> U1 GP26/ADC0 [31] at (200.66, 88.90)
    sch.add_symbol("Device:R", "R3", "4,7 кОм", 158.75, 88.90, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(162.56, 88.90, 170.18, 88.90)
    sch.add_wire(170.18, 88.90, 200.66, 88.90)
    sch.add_junction(170.18, 88.90)
    sch.add_label("TP1_IF", 172.72, 88.90)
    sch.add_wire(170.18, 88.90, 170.18, 93.98)
    sch.add_symbol("Device:C", "C5", "10 нФ", 170.18, 97.79, angle=0,
                   ref_offset=(-3.81, -1.27, 0), val_offset=(-3.81, 1.27, 0), justify="right")
    sch.add_wire(170.18, 101.60, 170.18, 104.14)
    sch.add_power("GND", 170.18, 104.14)

    # --- Block 2: U1 Pico 2 WH (w=40.64, centered at 223.52, 88.90) ---
    # Left pins at x = 223.52 - 22.86 = 200.66; Right pins at x = 223.52 + 22.86 = 246.38
    u1_x, u1_y = 223.52, 88.90
    sch.add_symbol("RadioCourse:Pico2_WH_Het1", "U1", "Pico 2 WH (RP2350)", u1_x, u1_y,
                   ref_offset=(0, -17.78, 0), val_offset=(0, 17.78, 0), justify="center")

    # VSYS [39] at (200.66, 76.20): fed via BAT41 from VCC (well left of +3V3 on 3V3 [36]!)
    sch.add_wire(187.96, 76.20, 190.50, 76.20)
    sch.add_wire(190.50, 76.20, 200.66, 76.20)
    sch.add_junction(190.50, 76.20)
    sch.add_pwr_flag(190.50, 76.20)
    sch.add_symbol("Device:D_Schottky", "VD1", "BAT41", 184.15, 76.20, angle=180,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(175.26, 76.20, 180.34, 76.20)
    sch.add_wire(175.26, 71.12, 175.26, 76.20)
    sch.add_junction(175.26, 76.20)
    sch.add_power("VCC", 175.26, 71.12)
    sch.add_pwr_flag(175.26, 76.20)

    # 3V3 [36] at (200.66, 81.28) -> +3V3 at 195.58 (cleanly clear of VD1!)
    sch.add_wire(195.58, 81.28, 200.66, 81.28)
    sch.add_wire(195.58, 78.74, 195.58, 81.28)
    sch.add_power("+3V3", 195.58, 78.74)

    # Encoder inputs on U1 left: 93.98, 96.52, 99.06, 101.60
    for yp, lbl in [
        (93.98, "ENC1_A"),
        (96.52, "ENC1_B"),
        (99.06, "ENC2_A"),
        (101.60, "ENC2_B"),
    ]:
        sch.add_wire(193.04, yp, 200.66, yp)
        sch.add_label(lbl, 193.04, yp, angle=180)

    # U1 Right side:
    # GP4/SDA [6] at (246.38, 78.74), GP5/SCL [7] at (246.38, 81.28)
    sch.add_wire(246.38, 78.74, 261.62, 78.74)
    sch.add_label("I2C_SDA", 261.62, 78.74)
    sch.add_wire(246.38, 81.28, 261.62, 81.28)
    sch.add_label("I2C_SCL", 261.62, 81.28)

    # AGND [33] (246.38, 96.52) & GND [38] (246.38, 101.60)
    sch.add_wire(246.38, 96.52, 251.46, 96.52)
    sch.add_wire(246.38, 101.60, 251.46, 101.60)
    sch.add_wire(251.46, 96.52, 251.46, 101.60)
    sch.add_junction(251.46, 101.60)
    sch.add_wire(251.46, 101.60, 251.46, 106.68)
    sch.add_power("GND", 251.46, 106.68)

    # GP15/PWM [20] at (246.38, 88.90) -> R4=1k -> C6=10nF -> C7=1uF -> U4 PAM8403 -> BA1 Speaker
    sch.add_wire(246.38, 88.90, 261.62, 88.90)
    sch.add_symbol("Device:R", "R4", "1 кОм", 265.43, 88.90, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(269.24, 88.90, 276.86, 88.90)
    sch.add_wire(276.86, 88.90, 284.48, 88.90)
    sch.add_junction(276.86, 88.90)
    sch.add_wire(276.86, 88.90, 276.86, 93.98)
    sch.add_symbol("Device:C", "C6", "10 нФ", 276.86, 97.79, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(276.86, 101.60, 276.86, 104.14)
    sch.add_power("GND", 276.86, 104.14)

    sch.add_symbol("Device:C", "C7", "1 мкФ", 288.29, 88.90, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(292.10, 88.90, 304.80, 88.90)

    # U4 PAM8403 centered at (317.50, 88.90) -> Left at 304.80, Right at 330.20
    sch.add_symbol("RadioCourse:PAM8403", "U4", "PAM8403", 317.50, 88.90,
                   ref_offset=(0, -11.43, 0), val_offset=(0, 11.43, 0), justify="center")
    # VDD at (304.80, 83.82) -> VCC
    sch.add_wire(297.18, 83.82, 304.80, 83.82)
    sch.add_wire(297.18, 78.74, 297.18, 83.82)
    sch.add_power("VCC", 297.18, 78.74)
    # GND at (304.80, 93.98)
    sch.add_wire(299.72, 93.98, 304.80, 93.98)
    sch.add_wire(299.72, 93.98, 299.72, 99.06)
    sch.add_power("GND", 299.72, 99.06)
    # Speaker BA1 at (342.90, 86.36): Pin 1 at (337.82, 86.36), Pin 2 at (337.82, 88.90)
    sch.add_wire(330.20, 86.36, 337.82, 86.36)
    sch.add_wire(330.20, 91.44, 335.28, 91.44)
    sch.add_wire(335.28, 88.90, 335.28, 91.44)
    sch.add_wire(335.28, 88.90, 337.82, 88.90)
    sch.add_symbol("Device:Speaker", "BA1", "8 Ом, 0,5 Вт", 342.90, 86.36,
                   ref_offset=(3.81, -2.54, 0), val_offset=(3.81, 2.54, 0), justify="left")

    # --- Block 3 (Bottom Row): U3 Si5351A + Two 3.3V Encoders S1 & S2 + Power Decoupling C8 ---
    # U3 Si5351A centered at (96.52, 144.78) -> Left at 82.55, Right at 110.49
    sch.add_symbol("RadioCourse:Si5351A_Module", "U3", "Si5351A (25 МГц)", 96.52, 144.78,
                   ref_offset=(0, -12.70, 0), val_offset=(0, 12.70, 0), justify="center")
    # VIN (82.55, 139.70) -> +3V3
    sch.add_wire(74.93, 139.70, 82.55, 139.70)
    sch.add_wire(74.93, 137.16, 74.93, 139.70)
    sch.add_power("+3V3", 74.93, 137.16)
    # SCL (82.55, 144.78), SDA (82.55, 147.32)
    sch.add_wire(72.39, 144.78, 82.55, 144.78)
    sch.add_label("I2C_SCL", 72.39, 144.78, angle=180)
    sch.add_wire(72.39, 147.32, 82.55, 147.32)
    sch.add_label("I2C_SDA", 72.39, 147.32, angle=180)
    # GND (82.55, 152.40)
    sch.add_wire(77.47, 152.40, 82.55, 152.40)
    sch.add_wire(77.47, 152.40, 77.47, 157.48)
    sch.add_power("GND", 77.47, 157.48)
    # CLK0 (110.49, 139.70) -> CLK0_LO at exact wire tip 123.19; CLK1 (110.49, 147.32) -> NC in Lab 1
    sch.add_wire(110.49, 139.70, 123.19, 139.70)
    sch.add_label("CLK0_LO", 123.19, 139.70)
    sch.add_no_connect(110.49, 147.32)

    # S1 Encoder Frequency centered at (167.64, 144.78) -> Left at 154.94, Right at 180.34
    sch.add_symbol("RadioCourse:Encoder_Module", "S1", "Енкодер Частота", 167.64, 144.78,
                   ref_offset=(0, -11.43, 0), val_offset=(0, 11.43, 0), justify="center")
    sch.add_wire(149.86, 139.70, 154.94, 139.70)
    sch.add_wire(149.86, 137.16, 149.86, 139.70)
    sch.add_power("+3V3", 149.86, 137.16)
    sch.add_wire(149.86, 149.86, 154.94, 149.86)
    sch.add_wire(149.86, 149.86, 149.86, 154.94)
    sch.add_power("GND", 149.86, 154.94)
    sch.add_wire(180.34, 139.70, 190.50, 139.70)
    sch.add_label("ENC1_A", 190.50, 139.70)
    sch.add_wire(180.34, 144.78, 190.50, 144.78)
    sch.add_label("ENC1_B", 190.50, 144.78)
    sch.add_no_connect(180.34, 149.86)

    # S2 Encoder Volume centered at (233.68, 144.78) -> Left at 220.98, Right at 246.38
    sch.add_symbol("RadioCourse:Encoder_Module", "S2", "Енкодер Гучність", 233.68, 144.78,
                   ref_offset=(0, -11.43, 0), val_offset=(0, 11.43, 0), justify="center")
    sch.add_wire(215.90, 139.70, 220.98, 139.70)
    sch.add_wire(215.90, 137.16, 215.90, 139.70)
    sch.add_power("+3V3", 215.90, 137.16)
    sch.add_wire(215.90, 149.86, 220.98, 149.86)
    sch.add_wire(215.90, 149.86, 215.90, 154.94)
    sch.add_power("GND", 215.90, 154.94)
    sch.add_wire(246.38, 139.70, 256.54, 139.70)
    sch.add_label("ENC2_A", 256.54, 139.70)
    sch.add_wire(246.38, 144.78, 256.54, 144.78)
    sch.add_label("ENC2_B", 256.54, 144.78)
    sch.add_no_connect(246.38, 149.86)

    # Bulk decoupling C8 = 100 uF on VCC at (287.02, 144.78)
    sch.add_power("VCC", 287.02, 137.16)
    sch.add_wire(287.02, 137.16, 287.02, 140.97)
    sch.add_symbol("Device:C_Polarized", "C8", "100 мкФ", 287.02, 144.78, angle=0,
                   ref_offset=(3.81, -1.27, 0), val_offset=(3.81, 1.27, 0), justify="left")
    sch.add_wire(287.02, 148.59, 287.02, 152.40)
    sch.add_power("GND", 287.02, 152.40)

    sch.export_and_verify("part3-lab1", "part3-lab1-het-schematic")


# ==============================================================================
# FIGURE 5: KiCad 10 Schematic — Part 3 Lab 2 (Dual-Channel I/Q SDR + MCP602)
# ==============================================================================
def gen_fig5_lab2_schematic():
    sch = KiCadSchematic("part3-lab2-iq-sdr-schematic", paper="A3")

    # --- Block 1: RF Input + CD4066BE Dual I/Q Switch (Switches A & B) ---
    # U2 CD4066BE centered at (83.82, 96.52) -> Left at 67.31, Right at 100.33
    u2_x, u2_y = 83.82, 96.52
    sch.add_symbol("RadioCourse:CD4066BE_Quad", "U2", "CD4066BE", u2_x, u2_y,
                   ref_offset=(0, -19.05, 0), val_offset=(0, 19.05, 0), justify="center")

    # VDD [14] at (67.31, 83.82) -> +3V3
    sch.add_wire(59.69, 83.82, 67.31, 83.82)
    sch.add_wire(59.69, 81.28, 59.69, 83.82)
    sch.add_power("+3V3", 59.69, 81.28)

    # WA1 -> C1 (100 pF NP0) -> node (33.02, 88.90) with L1 (100 uH) -> node (40.64, 88.90) splits to IN_A [1] & IN_B [4]
    sch.add_symbol("Device:Antenna", "WA1", "Антена / Маячок", 15.24, 81.28,
                   ref_offset=(2.54, -3.81, 0), val_offset=(2.54, -0.64, 0), justify="left")
    sch.add_wire(15.24, 86.36, 15.24, 88.90)
    sch.add_wire(15.24, 88.90, 20.32, 88.90)
    sch.add_symbol("Device:C", "C1", "100 пФ NP0", 24.13, 88.90, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(27.94, 88.90, 33.02, 88.90)
    sch.add_wire(33.02, 88.90, 40.64, 88.90)
    sch.add_wire(40.64, 88.90, 67.31, 88.90)
    sch.add_junction(33.02, 88.90)
    sch.add_junction(40.64, 88.90)
    # Branch to IN_B [4] at (67.31, 96.52)
    sch.add_wire(40.64, 88.90, 40.64, 96.52)
    sch.add_wire(40.64, 96.52, 67.31, 96.52)
    # L1 RFC at x=33.02
    sch.add_wire(33.02, 88.90, 33.02, 93.98)
    sch.add_symbol("Device:L_Ferrite", "L1", "100 мкГн", 33.02, 97.79, angle=0,
                   ref_offset=(-3.81, -1.27, 0), val_offset=(-3.81, 1.27, 0), justify="right")
    sch.add_wire(33.02, 101.60, 33.02, 104.14)
    sch.add_power("GND", 33.02, 104.14)

    # CTL_A [13] (67.31, 91.44) <- CLK0_0, CTL_B [5] (67.31, 99.06) <- CLK1_90 (tips at 58.42, cleanly right of x=40.64!)
    sch.add_wire(58.42, 91.44, 67.31, 91.44)
    sch.add_label("CLK0_0", 58.42, 91.44, angle=180)
    sch.add_wire(58.42, 99.06, 67.31, 99.06)
    sch.add_label("CLK1_90", 58.42, 99.06, angle=180)

    # Unused C, D & VSS [7] on left side: 104.14, 106.68, 109.22, 111.76 -> GND at x=62.23
    y_gnd_l = [104.14, 106.68, 109.22, 111.76]
    for yp in y_gnd_l:
        sch.add_wire(62.23, yp, 67.31, yp)
    for ya, yb in zip(y_gnd_l[:-1], y_gnd_l[1:]):
        sch.add_wire(62.23, ya, 62.23, yb)
        sch.add_junction(62.23, yb)
    sch.add_wire(62.23, 111.76, 62.23, 116.84)
    sch.add_power("GND", 62.23, 116.84)
    sch.add_pwr_flag(62.23, 116.84)

    # Unused right pins of U2: OUT_C [9] (104.14), OUT_D [10] (106.68) -> NC; CTL_D [12] (109.22) -> GND
    sch.add_no_connect(100.33, 104.14)
    sch.add_no_connect(100.33, 106.68)
    sch.add_wire(100.33, 109.22, 105.41, 109.22)
    sch.add_wire(105.41, 109.22, 105.41, 114.30)
    sch.add_power("GND", 105.41, 114.30)

    # --- Block 2: Dual Hold Caps + AC Coupling + +1.05 V Bias + MCP602-I/P Dual Op-Amp ---
    # U5 MCP602_DIP8 centered at (177.80, 93.98) -> Left at 162.56, Right at 193.04
    sch.add_symbol("RadioCourse:MCP602_DIP8", "U5", "MCP602-I/P", 177.80, 93.98,
                   ref_offset=(0, -15.24, 0), val_offset=(0, 15.24, 0), justify="center")

    # VDD [8] -> +3V3, VSS [4] -> GND
    sch.add_wire(157.48, 83.82, 162.56, 83.82)
    sch.add_wire(157.48, 78.74, 157.48, 83.82)
    sch.add_power("+3V3", 157.48, 78.74)
    sch.add_wire(157.48, 104.14, 162.56, 104.14)
    sch.add_wire(157.48, 104.14, 157.48, 109.22)
    sch.add_power("GND", 157.48, 109.22)

    # Channel I path (y = 88.90): OUT_A (100.33, 88.90) -> C2=10nF at x=111.76 -> C4=1uF (both labels ABOVE!) -> R3=100k at x=139.70 -> IN1+ (162.56, 88.90)
    sch.add_wire(100.33, 88.90, 111.76, 88.90)
    sch.add_wire(111.76, 88.90, 121.92, 88.90)
    sch.add_junction(111.76, 88.90)
    sch.add_wire(111.76, 78.74, 111.76, 88.90)
    sch.add_symbol("Device:C", "C2", "10 нФ", 111.76, 74.93, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(111.76, 68.58, 111.76, 71.12)
    sch.add_power("GND", 111.76, 68.58, angle=180)

    sch.add_symbol("Device:C", "C4", "1 мкФ", 125.73, 88.90, angle=90,
                   ref_offset=(0, -7.62, 0), val_offset=(0, -4.45, 0), justify="center")
    sch.add_wire(129.54, 88.90, 139.70, 88.90)
    sch.add_wire(139.70, 88.90, 162.56, 88.90)
    sch.add_junction(139.70, 88.90)
    sch.add_wire(139.70, 81.28, 139.70, 88.90)
    sch.add_symbol("Device:R", "R3", "100 кОм", 139.70, 77.47, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(139.70, 71.12, 139.70, 73.66)
    sch.add_label("VBIAS_1V05", 139.70, 71.12)

    # Channel Q path (y = 96.52): OUT_B (100.33, 96.52) -> C3=10nF at x=116.84 -> C5=1uF (both labels BELOW!) -> R4=100k at x=142.24 -> IN2+ (162.56, 96.52)
    sch.add_wire(100.33, 96.52, 116.84, 96.52)
    sch.add_wire(116.84, 96.52, 121.92, 96.52)
    sch.add_junction(116.84, 96.52)
    sch.add_wire(116.84, 96.52, 116.84, 106.68)
    sch.add_symbol("Device:C", "C3", "10 нФ", 116.84, 110.49, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(116.84, 114.30, 116.84, 116.84)
    sch.add_power("GND", 116.84, 116.84)

    sch.add_symbol("Device:C", "C5", "1 мкФ", 125.73, 96.52, angle=90,
                   ref_offset=(0, 4.45, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(129.54, 96.52, 142.24, 96.52)
    sch.add_wire(142.24, 96.52, 162.56, 96.52)
    sch.add_junction(142.24, 96.52)
    sch.add_wire(142.24, 96.52, 142.24, 106.68)
    sch.add_symbol("Device:R", "R4", "100 кОм", 142.24, 110.49, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(142.24, 114.30, 142.24, 116.84)
    sch.add_label("VBIAS_1V05", 142.24, 116.84)

    # Op-Amp Feedback x48:
    sch.add_wire(152.40, 91.44, 162.56, 91.44)
    sch.add_wire(152.40, 66.04, 152.40, 91.44)
    sch.add_junction(152.40, 66.04)
    sch.add_wire(152.40, 55.88, 152.40, 66.04)
    sch.add_wire(152.40, 66.04, 170.18, 66.04)
    sch.add_symbol("Device:R", "R5", "47 кОм", 173.99, 66.04, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(177.80, 66.04, 198.12, 66.04)

    sch.add_wire(152.40, 55.88, 170.18, 55.88)
    sch.add_symbol("Device:C", "C6", "1 нФ NP0", 173.99, 55.88, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(177.80, 55.88, 198.12, 55.88)
    sch.add_wire(198.12, 55.88, 198.12, 66.04)
    sch.add_junction(198.12, 66.04)
    sch.add_wire(198.12, 66.04, 198.12, 88.90)
    sch.add_junction(152.40, 55.88)
    sch.add_wire(139.70, 55.88, 152.40, 55.88)
    sch.add_symbol("Device:R", "R7", "1 кОм", 135.89, 55.88, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(127.00, 55.88, 132.08, 55.88)
    sch.add_symbol("Device:C_Polarized", "C8", "10 мкФ", 123.19, 55.88, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(116.84, 55.88, 119.38, 55.88)
    sch.add_power("GND", 116.84, 55.88, angle=270)

    # Channel Q feedback right below U5 (y = 121.92 and y = 132.08):
    sch.add_wire(154.94, 99.06, 162.56, 99.06)
    sch.add_wire(154.94, 99.06, 154.94, 121.92)
    sch.add_junction(154.94, 121.92)
    sch.add_wire(154.94, 121.92, 154.94, 132.08)
    sch.add_wire(154.94, 121.92, 170.18, 121.92)
    sch.add_symbol("Device:R", "R6", "47 кОм", 173.99, 121.92, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(177.80, 121.92, 200.66, 121.92)

    sch.add_wire(154.94, 132.08, 170.18, 132.08)
    sch.add_symbol("Device:C", "C7", "1 нФ NP0", 173.99, 132.08, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(177.80, 132.08, 200.66, 132.08)
    sch.add_wire(200.66, 121.92, 200.66, 132.08)
    sch.add_junction(200.66, 121.92)
    sch.add_wire(200.66, 99.06, 200.66, 121.92)
    sch.add_junction(154.94, 132.08)
    sch.add_wire(139.70, 132.08, 154.94, 132.08)
    sch.add_symbol("Device:R", "R8", "1 кОм", 135.89, 132.08, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(127.00, 132.08, 132.08, 132.08)
    sch.add_symbol("Device:C_Polarized", "C9", "10 мкФ", 123.19, 132.08, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(116.84, 132.08, 119.38, 132.08)
    sch.add_power("GND", 116.84, 132.08, angle=270)

    # Connect OUT1 (193.04, 88.90) -> U1 GP26/ADC0_I (226.06, 88.90) & OUT2 (193.04, 99.06) -> U1 GP27/ADC1_Q (226.06, 93.98)
    # U1 Pico2_WH_IQSDR (w=40.64) centered at (248.92, 91.44): Left at 226.06, Right at 271.78
    sch.add_wire(193.04, 88.90, 198.12, 88.90)
    sch.add_wire(198.12, 88.90, 226.06, 88.90)
    sch.add_junction(198.12, 88.90)
    sch.add_label("CH_I", 203.20, 88.90)

    sch.add_wire(193.04, 99.06, 200.66, 99.06)
    sch.add_wire(200.66, 99.06, 213.36, 99.06)
    sch.add_junction(200.66, 99.06)
    sch.add_wire(213.36, 93.98, 213.36, 99.06)
    sch.add_wire(213.36, 93.98, 226.06, 93.98)
    sch.add_label("CH_Q", 214.63, 93.98)

    # --- Block 3: U1 Pico 2 WH I/Q SDR ---
    sch.add_symbol("RadioCourse:Pico2_WH_IQSDR", "U1", "Pico 2 WH (RP2350)", 248.92, 91.44,
                   ref_offset=(0, -19.05, 0), val_offset=(0, 19.05, 0), justify="center")
    # VSYS [39] at (226.06, 78.74)
    sch.add_wire(213.36, 78.74, 215.90, 78.74)
    sch.add_wire(215.90, 78.74, 226.06, 78.74)
    sch.add_junction(215.90, 78.74)
    sch.add_pwr_flag(215.90, 78.74)
    sch.add_symbol("Device:D_Schottky", "VD1", "BAT41", 209.55, 78.74, angle=180,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(200.66, 78.74, 205.74, 78.74)
    sch.add_wire(200.66, 73.66, 200.66, 78.74)
    sch.add_junction(200.66, 78.74)
    sch.add_power("VCC", 200.66, 73.66)
    sch.add_pwr_flag(200.66, 78.74)
    # 3V3 [36] at (226.06, 83.82) -> +3V3 at 220.98 (cleanly clear of VD1!)
    sch.add_wire(220.98, 83.82, 226.06, 83.82)
    sch.add_wire(220.98, 81.28, 220.98, 83.82)
    sch.add_power("+3V3", 220.98, 81.28)
    # Encoders on U1 left: 99.06, 101.60, 104.14, 106.68
    for yp, lbl in [(99.06, "ENC1_A"), (101.60, "ENC1_B"), (104.14, "ENC2_A"), (106.68, "ENC2_B")]:
        sch.add_wire(218.44, yp, 226.06, yp)
        sch.add_label(lbl, 218.44, yp, angle=180)
    # U1 right: SDA (271.78, 81.28), SCL (271.78, 83.82), PWM (271.78, 91.44), AGND (271.78, 99.06), GND (271.78, 104.14)
    sch.add_wire(271.78, 81.28, 284.48, 81.28)
    sch.add_label("I2C_SDA", 284.48, 81.28)
    sch.add_wire(271.78, 83.82, 284.48, 83.82)
    sch.add_label("I2C_SCL", 284.48, 83.82)
    sch.add_wire(271.78, 99.06, 276.86, 99.06)
    sch.add_wire(271.78, 104.14, 276.86, 104.14)
    sch.add_wire(276.86, 99.06, 276.86, 104.14)
    sch.add_junction(276.86, 104.14)
    sch.add_wire(276.86, 104.14, 276.86, 109.22)
    sch.add_power("GND", 276.86, 109.22)

    # PWM audio out -> R9=1k, C10=10nF, C11=1uF -> U4 PAM8403 -> BA1 Speaker
    sch.add_wire(271.78, 91.44, 284.48, 91.44)
    sch.add_symbol("Device:R", "R9", "1 кОм", 288.29, 91.44, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(292.10, 91.44, 299.72, 91.44)
    sch.add_wire(299.72, 91.44, 307.34, 91.44)
    sch.add_junction(299.72, 91.44)
    sch.add_wire(299.72, 91.44, 299.72, 96.52)
    sch.add_symbol("Device:C", "C10", "10 нФ", 299.72, 100.33, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(299.72, 104.14, 299.72, 106.68)
    sch.add_power("GND", 299.72, 106.68)

    sch.add_symbol("Device:C", "C11", "1 мкФ", 311.15, 91.44, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(314.96, 91.44, 325.12, 91.44)

    sch.add_symbol("RadioCourse:PAM8403", "U4", "PAM8403", 337.82, 91.44,
                   ref_offset=(0, -11.43, 0), val_offset=(0, 11.43, 0), justify="center")
    sch.add_wire(320.04, 86.36, 325.12, 86.36)
    sch.add_wire(320.04, 81.28, 320.04, 86.36)
    sch.add_power("VCC", 320.04, 81.28)
    sch.add_wire(320.04, 96.52, 325.12, 96.52)
    sch.add_wire(320.04, 96.52, 320.04, 101.60)
    sch.add_power("GND", 320.04, 101.60)
    sch.add_wire(350.52, 88.90, 358.14, 88.90)
    sch.add_wire(350.52, 93.98, 355.60, 93.98)
    sch.add_wire(355.60, 91.44, 355.60, 93.98)
    sch.add_wire(355.60, 91.44, 358.14, 91.44)
    sch.add_symbol("Device:Speaker", "BA1", "8 Ом, 0,5 Вт", 363.22, 88.90,
                   ref_offset=(3.81, -2.54, 0), val_offset=(3.81, 2.54, 0), justify="left")

    # --- Bottom Row: +1.05 V Bias Divider (R1=100k, R2=47k, C12=100nF), U3 Si5351A (CLK0 + CLK1 90°), Encoders S1 & S2 ---
    # +1.05 V precision bias network at x = 48.26, y = 160.02:
    sch.add_power("+3V3", 48.26, 144.78)
    sch.add_wire(48.26, 144.78, 48.26, 147.32)
    sch.add_symbol("Device:R", "R1", "100 кОм", 48.26, 151.13, angle=0,
                   ref_offset=(-3.81, -1.27, 0), val_offset=(-3.81, 1.27, 0), justify="right")
    sch.add_wire(48.26, 154.94, 48.26, 157.48)
    sch.add_wire(48.26, 157.48, 48.26, 160.02)
    sch.add_junction(48.26, 157.48)
    sch.add_wire(48.26, 157.48, 60.96, 157.48)
    sch.add_wire(60.96, 157.48, 68.58, 157.48)
    sch.add_junction(60.96, 157.48)
    sch.add_label("VBIAS_1V05", 68.58, 157.48)
    sch.add_symbol("Device:R", "R2", "47 кОм", 48.26, 163.83, angle=0,
                   ref_offset=(-3.81, -1.27, 0), val_offset=(-3.81, 1.27, 0), justify="right")
    sch.add_wire(48.26, 167.64, 48.26, 170.18)
    sch.add_power("GND", 48.26, 170.18)

    sch.add_wire(60.96, 157.48, 60.96, 160.02)
    sch.add_symbol("Device:C", "C12", "100 нФ", 60.96, 163.83, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(60.96, 167.64, 60.96, 170.18)
    sch.add_power("GND", 60.96, 170.18)

    # U3 Si5351A centered at (114.30, 160.02) -> Left at 100.33, Right at 128.27
    sch.add_symbol("RadioCourse:Si5351A_Module", "U3", "Si5351A (I/Q 90°)", 114.30, 160.02,
                   ref_offset=(0, -12.70, 0), val_offset=(0, 12.70, 0), justify="center")
    sch.add_wire(92.71, 154.94, 100.33, 154.94)
    sch.add_wire(92.71, 152.40, 92.71, 154.94)
    sch.add_power("+3V3", 92.71, 152.40)
    sch.add_wire(90.17, 160.02, 100.33, 160.02)
    sch.add_label("I2C_SCL", 90.17, 160.02, angle=180)
    sch.add_wire(90.17, 162.56, 100.33, 162.56)
    sch.add_label("I2C_SDA", 90.17, 162.56, angle=180)
    sch.add_wire(95.25, 167.64, 100.33, 167.64)
    sch.add_wire(95.25, 167.64, 95.25, 172.72)
    sch.add_power("GND", 95.25, 172.72)
    # CLK0 (0°) and CLK1 (90°) BOTH active!
    sch.add_wire(128.27, 154.94, 142.24, 154.94)
    sch.add_label("CLK0_0", 142.24, 154.94)
    sch.add_wire(128.27, 162.56, 142.24, 162.56)
    sch.add_label("CLK1_90", 142.24, 162.56)

    # S1 Encoder Frequency centered at (185.42, 160.02) -> Left 172.72, Right 198.12
    sch.add_symbol("RadioCourse:Encoder_Module", "S1", "Енкодер Частота", 185.42, 160.02,
                   ref_offset=(0, -11.43, 0), val_offset=(0, 11.43, 0), justify="center")
    sch.add_wire(167.64, 154.94, 172.72, 154.94)
    sch.add_wire(167.64, 152.40, 167.64, 154.94)
    sch.add_power("+3V3", 167.64, 152.40)
    sch.add_wire(167.64, 165.10, 172.72, 165.10)
    sch.add_wire(167.64, 165.10, 167.64, 170.18)
    sch.add_power("GND", 167.64, 170.18)
    sch.add_wire(198.12, 154.94, 208.28, 154.94)
    sch.add_label("ENC1_A", 208.28, 154.94)
    sch.add_wire(198.12, 160.02, 208.28, 160.02)
    sch.add_label("ENC1_B", 208.28, 160.02)
    sch.add_no_connect(198.12, 165.10)

    # S2 Encoder Volume/Sideband centered at (251.46, 160.02) -> Left 238.76, Right 264.16
    sch.add_symbol("RadioCourse:Encoder_Module", "S2", "Енкодер Гучн./SSB", 251.46, 160.02,
                   ref_offset=(0, -11.43, 0), val_offset=(0, 11.43, 0), justify="center")
    sch.add_wire(233.68, 154.94, 238.76, 154.94)
    sch.add_wire(233.68, 152.40, 233.68, 154.94)
    sch.add_power("+3V3", 233.68, 152.40)
    sch.add_wire(233.68, 165.10, 238.76, 165.10)
    sch.add_wire(233.68, 165.10, 233.68, 170.18)
    sch.add_power("GND", 233.68, 170.18)
    sch.add_wire(264.16, 154.94, 274.32, 154.94)
    sch.add_label("ENC2_A", 274.32, 154.94)
    sch.add_wire(264.16, 160.02, 274.32, 160.02)
    sch.add_label("ENC2_B", 274.32, 160.02)
    sch.add_no_connect(264.16, 165.10)

    sch.export_and_verify("part3-lab2", "part3-lab2-iq-sdr-schematic")


# ==============================================================================
# Breadboard Helper: Si5351A Breakout, Rotary Encoders & PAM8403
# ==============================================================================
def draw_si5351_module(ax, top_row: int, col: str = "a"):
    """Draw purple Si5351A breakout left of the power rail with leads into `col` (rows top_row .. top_row+6)."""
    x_pin = COL_X[col]
    y_top = -float(top_row) + 0.45
    y_bot = -float(top_row + 6) - 0.45
    mod = patches.FancyBboxPatch(
        (-9.6, y_bot), 6.8, y_top - y_bot,
        boxstyle="round,pad=0.08,rounding_size=0.25",
        facecolor="#581C87", edgecolor="#3B0764", lw=1.4, zorder=6.0,
    )
    ax.add_patch(mod)
    ax.text(-6.9, 0.5 * (y_top + y_bot), "Si5351A\n25 МГц\nI²C Гетеродин",
            color="#F3E8FF", fontsize=7.4, fontweight="bold", ha="center", va="center", zorder=6.3)
    labels = ["VIN", "GND", "SCL", "SDA", "CLK0", "CLK1", "CLK2"]
    for k, lbl in enumerate(labels):
        r = top_row + k
        ax.plot([-2.8, x_pin], [-r, -r], color="#EAB308", lw=1.9, zorder=6.1)
        ax.scatter([x_pin], [-r], s=22, facecolor="#FDE047", edgecolor="#0F172A", lw=0.9, zorder=6.4)
        ax.text(-3.0, -r, lbl, color="#FDE047", fontsize=6.4, fontweight="bold", ha="right", va="center", zorder=6.4)


def draw_encoder_module(ax, x_center: float, y_center: float, title: str):
    """Draw round 2.54mm rotary encoder module powered strictly from +3.3V."""
    disc = patches.Circle((x_center, y_center), 1.95, facecolor="#0F766E", edgecolor="#134E4A", lw=1.4, zorder=6.0)
    ax.add_patch(disc)
    knob = patches.Circle((x_center, y_center + 0.25), 1.05, facecolor="#E2E8F0", edgecolor="#0F172A", lw=1.3, zorder=6.3)
    ax.add_patch(knob)
    ax.plot([x_center, x_center + 0.65], [y_center + 0.25, y_center + 0.85], color="#0F172A", lw=2.2, zorder=6.4)
    ax.text(x_center, y_center - 1.28, title, color="#FFFFFF", fontsize=6.9, fontweight="bold", ha="center", va="center", zorder=6.4)


def draw_pam_speaker(ax, row_top: int = 51):
    # PAM8403 green module on right side rows row_top..row_top+4
    pam = patches.FancyBboxPatch(
        (15.2, -float(row_top + 4) - 0.3), 4.3, 4.8,
        boxstyle="round,pad=0.08,rounding_size=0.22",
        facecolor="#15803D", edgecolor="#14532D", lw=1.4, zorder=6.0,
    )
    ax.add_patch(pam)
    ax.text(17.35, -float(row_top + 2), "U4 PAM8403\nУНЧ D-класу", color="#FFFFFF",
            fontsize=7.3, fontweight="bold", ha="center", va="center", zorder=6.3)
    spk = patches.Circle((17.5, -float(row_top + 7.2)), 1.65, facecolor="#334155", edgecolor="#0F172A", lw=1.5, zorder=6.0)
    ax.add_patch(spk)
    ax.add_patch(patches.Circle((17.5, -float(row_top + 7.2)), 0.65, facecolor="#0F172A", zorder=6.2))
    ax.text(17.5, -float(row_top + 9.4), "BA1 8 Ом", color="#0F172A", fontsize=7.8, fontweight="bold", ha="center", zorder=6.3)
    draw_wire(ax, (17.0, -float(row_top + 4.3)), (16.8, -float(row_top + 5.7)), "#DC2626", bend_x=-0.3)
    draw_wire(ax, (17.8, -float(row_top + 4.3)), (18.2, -float(row_top + 5.7)), "#1E293B", bend_x=0.3)


# ==============================================================================
# FIGURE 4: Breadboard — Part 3 Lab 1 (BB-102 Single-Channel Heterodyne)
# ==============================================================================
def gen_fig4_lab1_breadboard():
    fig, ax = plt.subplots(figsize=(14.4, 15.6), dpi=300)
    active = [
        (2, "R"), (3, "L"), (5, "R"), (6, "L"), (7, "L"), (8, "R"),
        (10, "R"), (14, "L"), (15, "L"), (16, "L"), (17, "L"), (18, "R"), (20, "L"),
        (22, "L"), (23, "L"), (24, "L"), (25, "L"), (26, "L"),
        (34, "L"), (34, "R"), (35, "L"), (35, "R"), (40, "L"), (40, "R"),
        (43, "R"), (46, "R"), (48, "R"), (51, "R"),
    ]
    draw_breadboard_base(ax, 58, active, show_split_rail_jumpers=True)
    draw_pico2w_board(ax, top_row=1)

    # Power & Ground: -L/-R common GND; +L = Battery VCC (3.6..4.5V); +R = clean +3.30V from 3V3 [36] (5h)
    draw_wire(ax, xy("-L", 2), xy("-R", 2), "#1E293B", bend=0.55)
    draw_wire(ax, xy("a", 3), xy("-L", 3), "#1E293B")
    draw_wire(ax, xy("i", 8), xy("-R", 8), "#1E293B")
    draw_wire(ax, xy("i", 18), xy("-R", 20), "#1E293B")
    draw_wire(ax, xy("i", 5), xy("+R", 5), "#DC2626")  # +3.30 V clean rail!
    draw_schottky(ax, xy("+L", 2), xy("a", 2))
    draw_wire(ax, xy("b", 2), xy("j", 2), "#DC2626", bend=0.7)  # BAT41 -> VSYS [39]

    # Si5351A module on left rows 22a..28a
    draw_si5351_module(ax, top_row=22, col="a")
    draw_wire(ax, xy("b", 22), xy("+R", 22), "#DC2626", bend=0.5)   # VIN -> +3.3V
    draw_wire(ax, xy("b", 23), xy("-L", 23), "#1E293B")             # GND
    draw_wire(ax, xy("b", 24), xy("b", 7), "#2563EB", bend_x=-0.5)  # SCL -> GP5 [7]
    draw_wire(ax, xy("b", 25), xy("b", 6), "#16A34A", bend_x=-0.7)  # SDA -> GP4 [6]

    # Two 3.3V Encoder Modules on top-right
    draw_encoder_module(ax, 17.5, -9.0, "S1 Частота\n(+3,3 В)")
    draw_encoder_module(ax, 17.5, -16.0, "S2 Гучність\n(+3,3 В)")
    draw_wire(ax, (15.6, -8.3), xy("+R", 9), "#DC2626")
    draw_wire(ax, (15.6, -9.7), xy("-R", 10), "#1E293B")
    draw_wire(ax, (15.6, -8.8), xy("a", 14), "#16A34A", bend=0.9)   # GP10 [14]
    draw_wire(ax, (15.6, -9.2), xy("a", 15), "#2563EB", bend=0.9)   # GP11 [15]
    draw_wire(ax, (15.6, -15.3), xy("+R", 15), "#DC2626")
    draw_wire(ax, (15.6, -16.7), xy("-R", 16), "#1E293B")
    draw_wire(ax, (15.6, -15.8), xy("a", 16), "#16A34A", bend=0.9)  # GP12 [16]
    draw_wire(ax, (15.6, -16.2), xy("a", 17), "#2563EB", bend=0.9)  # GP13 [17]

    # U2 CD4066BE DIP-14 straddling ravine at rows 34..40 (Pin 1=34e, Pin 7=40e, Pin 8=40f, Pin 14=34f)
    draw_dip_ic(ax, "U2", "CD4066BE", top_row=34, total_pins=14)
    draw_wire(ax, xy("j", 34), xy("+R", 34), "#DC2626")             # Pin 14 VDD -> +3.3V
    draw_ceramic_cap(ax, xy("i", 34), xy("-R", 35), facecolor="#F59E0B")  # C4 100 nF
    draw_wire(ax, xy("a", 40), xy("-L", 40), "#1E293B")             # Pin 7 VSS -> GND
    # Tie unused CMOS controls Pin 5 (38e), Pin 6 (39e), Pin 12 (36f) to GND
    draw_wire(ax, xy("a", 38), xy("-L", 38), "#1E293B")
    draw_wire(ax, xy("a", 39), xy("-L", 39), "#1E293B")
    draw_wire(ax, xy("j", 36), xy("-R", 36), "#1E293B")
    # Pin 13 CTL_A is at row 35f! Connect CLK0 (26c) -> 35g!
    draw_wire(ax, xy("c", 26), xy("g", 35), "#2563EB", bend_x=0.5)

    # Antenna WA1 -> C1 (100 pF, 34b..34d) -> Pin 1 IN_A (34e), with L1 (100 uH RFC, 34c..36c -> -L)
    draw_wire(ax, (-6.2, -33.0), xy("a", 33), "#16A34A")
    ax.text(-6.5, -33.0, "Антена WA1\n(3–5 м КХ)", fontsize=8.0, fontweight="bold", color="#15803D", ha="right", va="center")
    draw_ceramic_cap(ax, xy("b", 33), xy("b", 34), facecolor="#F97316")  # C1 100 pF NP0
    draw_axial_part(ax, xy("c", 34), xy("c", 36), body_color="#86EFAC", bands=["#92400E", "#0F172A", "#92400E"])  # L1 100 uH
    draw_wire(ax, xy("a", 36), xy("-L", 36), "#1E293B")

    # Pin 2 OUT_A is at 35e! Hold cap C2=10nF (35d..-L35), C3=1uF (35c..43c) -> +1.65V bias R1/R2 at row 43R -> R3=4.7k -> 46R (C5=10nF) -> GP26 (10i)
    draw_ceramic_cap(ax, xy("b", 35), xy("-L", 35), facecolor="#A855F7")  # C2 10 nF
    draw_ceramic_cap(ax, xy("d", 35), xy("f", 43), facecolor="#38BDF8")  # C3 1 uF across to 43f
    draw_axial_part(ax, xy("g", 43), xy("+R", 42), body_color="#BFDBFE") # R1 100k -> +3.3V
    draw_axial_part(ax, xy("h", 43), xy("-R", 44), body_color="#BFDBFE") # R2 100k -> GND
    draw_axial_part(ax, xy("i", 43), xy("i", 46), body_color="#FDE68A")  # R3 4.7k
    draw_ceramic_cap(ax, xy("h", 46), xy("-R", 46), facecolor="#A855F7") # C5 10 nF
    draw_wire(ax, xy("g", 46), xy("j", 10), "#EAB308", bend_x=0.8)       # -> GP26 / ADC0 [31]
    draw_testpoint(ax, xy("j", 46))

    # PWM Audio out GP15 (20b) -> 48f -> R4=1k (48g..50g) -> C6=10nF -> C7=1uF -> PAM8403
    draw_wire(ax, xy("b", 20), xy("f", 48), "#3B82F6", bend_x=-0.6)
    draw_axial_part(ax, xy("g", 48), xy("g", 50), body_color="#FDE68A")
    draw_ceramic_cap(ax, xy("h", 50), xy("-R", 50), facecolor="#A855F7")
    draw_ceramic_cap(ax, xy("i", 50), xy("i", 52), facecolor="#38BDF8")
    draw_pam_speaker(ax, row_top=51)
    draw_wire(ax, xy("j", 52), (15.2, -53.0), "#FFFFFF")
    draw_wire(ax, xy("+L", 53), (15.2, -51.5), "#DC2626", bend=-0.6)
    draw_wire(ax, xy("-R", 54), (15.2, -54.5), "#1E293B")
    draw_electrolytic_cap(ax, xy("+L", 48), xy("-L", 48))

    callout(ax, (-4.5, -25.0), (-8.4, -15.5), "Синтезатор Si5351A по I²C:\nперелаштовує гетеродин CLK0\nз точністю до герца", fc="#FAF5FF", ec="#9333EA")
    callout(ax, (5.5, -36.5), (-8.4, -44.0), "Ключовий змішувач CD4066BE:\nневикористані входи керування\nприв’язані до GND", fc="#EFF6FF", ec="#2563EB")
    callout(ax, xy("j", 46), (15.4, -43.5), "TP1 (+1,65 В + ПЧ 5 кГц):\nперевірте робочу точку\nмультиметром UT136B+", fc="#FEFCE8", ec="#CA8A04")

    ax.set_xlim(-12.5, 22.0)
    ax.set_ylim(-61.5, 1.8)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.3)
    out = IMG_DIR / "part3-lab1-het-breadboard.png"
    fig.savefig(out, dpi=300, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# FIGURE 6: Breadboard — Part 3 Lab 2 (BB-102 Dual-Channel I/Q SDR + MCP602)
# ==============================================================================
def gen_fig6_lab2_breadboard():
    fig, ax = plt.subplots(figsize=(14.6, 16.0), dpi=300)
    active = [
        (2, "R"), (3, "L"), (5, "R"), (6, "L"), (7, "L"), (8, "R"),
        (9, "R"), (10, "R"), (14, "L"), (15, "L"), (16, "L"), (17, "L"), (18, "R"), (20, "L"),
        (22, "L"), (23, "L"), (24, "L"), (25, "L"), (26, "L"), (27, "L"),
        (34, "L"), (34, "R"), (35, "L"), (35, "R"), (36, "R"), (37, "L"), (38, "L"), (40, "L"),
        (43, "L"), (43, "R"), (44, "L"), (44, "R"), (45, "L"), (45, "R"), (46, "L"), (46, "R"),
        (49, "R"), (53, "R"),
    ]
    draw_breadboard_base(ax, 60, active, show_split_rail_jumpers=True)
    draw_pico2w_board(ax, top_row=1)

    # Power & Ground rails
    draw_wire(ax, xy("-L", 2), xy("-R", 2), "#1E293B", bend=0.55)
    draw_wire(ax, xy("a", 3), xy("-L", 3), "#1E293B")
    draw_wire(ax, xy("i", 8), xy("-R", 8), "#1E293B")
    draw_wire(ax, xy("i", 18), xy("-R", 20), "#1E293B")
    draw_wire(ax, xy("i", 5), xy("+R", 5), "#DC2626")
    draw_schottky(ax, xy("+L", 2), xy("a", 2))
    draw_wire(ax, xy("b", 2), xy("j", 2), "#DC2626", bend=0.7)

    # Si5351A module with BOTH CLK0 (0°) and CLK1 (90°) active!
    draw_si5351_module(ax, top_row=22, col="a")
    draw_wire(ax, xy("b", 22), xy("+R", 22), "#DC2626", bend=0.5)
    draw_wire(ax, xy("b", 23), xy("-L", 23), "#1E293B")
    draw_wire(ax, xy("b", 24), xy("b", 7), "#2563EB", bend_x=-0.5)
    draw_wire(ax, xy("b", 25), xy("b", 6), "#16A34A", bend_x=-0.7)

    # Encoders S1 & S2 (+3.3V)
    draw_encoder_module(ax, 17.5, -8.5, "S1 Частота\n(+3,3 В)")
    draw_encoder_module(ax, 17.5, -15.5, "S2 USB / LSB\n(+3,3 В)")
    draw_wire(ax, (15.6, -7.8), xy("+R", 8), "#DC2626")
    draw_wire(ax, (15.6, -9.2), xy("-R", 9), "#1E293B")
    draw_wire(ax, (15.6, -8.3), xy("a", 14), "#16A34A", bend=0.9)
    draw_wire(ax, (15.6, -8.7), xy("a", 15), "#2563EB", bend=0.9)
    draw_wire(ax, (15.6, -14.8), xy("+R", 14), "#DC2626")
    draw_wire(ax, (15.6, -16.2), xy("-R", 15), "#1E293B")
    draw_wire(ax, (15.6, -15.3), xy("a", 16), "#16A34A", bend=0.9)
    draw_wire(ax, (15.6, -15.7), xy("a", 17), "#2563EB", bend=0.9)

    # U2 CD4066BE DIP-14 at rows 34..40 (Switches A & B active for I & Q!)
    draw_dip_ic(ax, "U2", "CD4066BE", top_row=34, total_pins=14)
    draw_wire(ax, xy("j", 34), xy("+R", 34), "#DC2626")
    draw_wire(ax, xy("a", 40), xy("-L", 40), "#1E293B")
    draw_wire(ax, xy("c", 26), xy("g", 35), "#2563EB", bend_x=0.5)   # CLK0 (0°) -> Pin 13 CTL_A (35f)
    draw_wire(ax, xy("c", 27), xy("d", 38), "#0284C7", bend_x=-0.4)  # CLK1 (90°) -> Pin 5 CTL_B (38e)
    draw_wire(ax, xy("d", 34), xy("d", 37), "#16A34A")               # Shared RF input Pin 1 (34e) <-> Pin 4 (37e)
    draw_wire(ax, (-6.2, -33.0), xy("a", 33), "#16A34A")
    ax.text(-6.5, -33.0, "Антена / Маячок\n(7,055 / 7,045 МГц)", fontsize=8.0, fontweight="bold", color="#15803D", ha="right", va="center")
    draw_ceramic_cap(ax, xy("b", 33), xy("b", 34), facecolor="#F97316")
    draw_axial_part(ax, xy("c", 34), xy("c", 36), body_color="#86EFAC")

    # U5 MCP602-I/P DIP-8 at rows 43..46!
    # Pin 1 OUT1=43e, Pin 2 IN1-=44e, Pin 3 IN1+=45e, Pin 4 VSS=46e
    # Pin 8 VDD=43f, Pin 7 OUT2=44f, Pin 6 IN2-=45f, Pin 5 IN2+=46f
    draw_dip_ic(ax, "U5", "MCP602", top_row=43, total_pins=8)
    draw_wire(ax, xy("j", 43), xy("+R", 43), "#DC2626")  # Pin 8 VDD -> +3.3V
    draw_wire(ax, xy("a", 46), xy("-L", 46), "#1E293B")  # Pin 4 VSS -> GND

    # +1.05 V Bias Node at row 49R: R1=100k (+R48..49i), R2=47k (49h..-R50), C12=100nF (49g..-R49)
    draw_axial_part(ax, xy("i", 49), xy("+R", 48), body_color="#BFDBFE")
    draw_axial_part(ax, xy("h", 49), xy("-R", 50), body_color="#FDE68A")
    draw_ceramic_cap(ax, xy("g", 49), xy("-R", 49), facecolor="#F59E0B")
    draw_testpoint(ax, xy("j", 49))

    # Coupling I (35c -> 45c) & Q (36g -> 46g) + bias 100k from row 49f + x48 feedback
    draw_ceramic_cap(ax, xy("b", 35), xy("-L", 35), facecolor="#A855F7")
    draw_ceramic_cap(ax, xy("h", 36), xy("-R", 36), facecolor="#A855F7")
    draw_ceramic_cap(ax, xy("c", 35), xy("c", 45), facecolor="#38BDF8")  # I coupling -> IN1+ (45e)
    draw_ceramic_cap(ax, xy("g", 36), xy("g", 46), facecolor="#38BDF8")  # Q coupling -> IN2+ (46f)
    draw_axial_part(ax, xy("b", 43), xy("b", 44), body_color="#FDE68A")  # Rf1 47k (OUT1 43e <-> IN1- 44e)
    draw_axial_part(ax, xy("h", 44), xy("h", 45), body_color="#FDE68A")  # Rf2 47k (OUT2 44f <-> IN2- 45f)

    # Channel I OUT1 (43d) -> GP26 / ADC0 (10j, yellow) & Channel Q OUT2 (44i) -> GP27 / ADC1 (9j, blue)!
    draw_wire(ax, xy("d", 43), xy("j", 10), "#EAB308", bend_x=-1.1)
    draw_wire(ax, xy("i", 44), xy("j", 9), "#0284C7", bend_x=0.9)

    # PWM Audio out GP15 (20b) -> PAM8403
    draw_wire(ax, xy("b", 20), xy("f", 53), "#FFFFFF", bend_x=-0.8)
    draw_axial_part(ax, xy("g", 53), xy("i", 53), body_color="#FDE68A")
    draw_pam_speaker(ax, row_top=52)
    draw_wire(ax, xy("j", 53), (15.2, -54.0), "#FFFFFF")
    draw_electrolytic_cap(ax, xy("+L", 52), xy("-L", 52))

    callout(ax, (5.5, -44.5), (-8.4, -45.5), "Здвоєний ОП MCP602-I/P (×48):\nканал I → GP26 (ADC0, жовтий)\nканал Q → GP27 (ADC1, синій)", fc="#EFF6FF", ec="#2563EB")
    callout(ax, xy("j", 49), (15.4, -47.0), "Робоча точка +1,05 В\n(100 кОм до +3,3 В та 47 кОм до GND):\nу межах входу MCP602 ≤ VDD−1,2 В!", fc="#FEFCE8", ec="#CA8A04")

    ax.set_xlim(-12.5, 22.0)
    ax.set_ylim(-63.0, 1.8)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.3)
    out = IMG_DIR / "part3-lab2-iq-sdr-breadboard.png"
    fig.savefig(out, dpi=300, facecolor="#FFFFFF")
    plt.close(fig)
    print(f"[OK] Saved {out}")


if __name__ == "__main__":
    build_radiocourse_lib()
    gen_fig1_ssb_superhet()
    gen_fig2_iq_phasor_tayloe()
    gen_fig3_lab1_schematic()
    gen_fig4_lab1_breadboard()
    gen_fig5_lab2_schematic()
    gen_fig6_lab2_breadboard()
    print("=== ALL 6 PART 3 VISUALS GENERATED & ERC-VERIFIED ===")
