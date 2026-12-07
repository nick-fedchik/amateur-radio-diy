#!/usr/bin/env python3
"""Generate all 6 300-DPI figures for Part 2:
  - Fig 1: part2-modulation-nearfield.png (CW, AM, FM & near-field 1/r^3 decay)
  - Fig 2: part2-adc-aliasing-nyquist.png (+1.65V ADC bias & 18 kHz -> 2 kHz aliasing)
  - Fig 3: part2-lab1-beacon-schematic.png (KiCad 10 ERC-verified)
  - Fig 4: part2-lab1-beacon-breadboard.png (Global BB-801 + official Pico 2 W SVG)
  - Fig 5: part2-lab2-adc-agc-schematic.png (KiCad 10 ERC-verified)
  - Fig 6: part2-lab2-adc-agc-breadboard.png (Global BB-102 + official Pico 2 W SVG)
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
    COL_X, xy, draw_breadboard_base, draw_pico2w_board, draw_wire,
    draw_axial_part, draw_ceramic_cap, draw_electrolytic_cap,
    draw_schottky, draw_led, draw_testpoint, callout,
)

plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


# ==============================================================================
# FIGURE 1: CW / AM / FM Modulation + Magnetic Near-Field 1/r^3 Law
# ==============================================================================
def gen_fig1_modulation_nearfield():
    fig, axes = plt.subplots(2, 2, figsize=(13.2, 8.2), dpi=300)
    (ax_cw, ax_am), (ax_fm, ax_nf) = axes

    t = np.linspace(0, 1.0, 2400)
    fc = 26.0  # visual carrier cycles in window

    # 1. CW / MCW Morse key (dot - space - dash)
    gate = ((t >= 0.08) & (t <= 0.24)) | ((t >= 0.40) & (t <= 0.86))
    y_cw = gate.astype(float) * np.cos(2 * np.pi * fc * t)
    ax_cw.plot(t * 1000, y_cw, color="#2563EB", lw=1.35, label="Високочастотна несуча хвиля")
    ax_cw.plot(t * 1000, gate.astype(float), color="#DC2626", lw=1.8, ls="--", label="Ключування Морзе (крапка, тире)")
    ax_cw.set_title("А. Телеграфна маніпуляція неперервної хвилі (CW)", fontsize=10.5, fontweight="bold", color="#0F172A")
    ax_cw.set_xlabel("Умовний час, мс", fontsize=9)
    ax_cw.set_ylabel("Напруга, в. о.", fontsize=9)
    ax_cw.set_ylim(-1.35, 1.45)
    ax_cw.grid(True, alpha=0.3)
    ax_cw.legend(loc="upper right", fontsize=8.0, framealpha=0.92)

    # 2. AM (m = 0.55)
    m = 0.55
    env = 1.0 + m * np.cos(2 * np.pi * 2.0 * t)
    y_am = env * np.cos(2 * np.pi * fc * t)
    ax_am.plot(t * 1000, y_am, color="#2563EB", lw=1.3, label="Модульована несуча хвиля")
    ax_am.plot(t * 1000, env, color="#16A34A", lw=2.0, ls="--", label="Верхня огинаюча крива (+звук)")
    ax_am.plot(t * 1000, -env, color="#94A3B8", lw=1.2, ls=":", label="Нижня межа розмаху")
    ax_am.set_title("Б. Амплітудна модуляція (AM, глибина m = 55 %)", fontsize=10.5, fontweight="bold", color="#0F172A")
    ax_am.set_xlabel("Умовний час, мс", fontsize=9)
    ax_am.set_ylabel("Напруга, в. о.", fontsize=9)
    ax_am.set_ylim(-1.85, 1.95)
    ax_am.grid(True, alpha=0.3)
    ax_am.legend(loc="upper right", fontsize=8.0, framealpha=0.92)

    # 3. FM (constant amplitude, varying instantaneous frequency)
    mod_sig = np.cos(2 * np.pi * 2.0 * t)
    phase_fm = 2 * np.pi * fc * t + 5.5 * np.sin(2 * np.pi * 2.0 * t)
    y_fm = np.cos(phase_fm)
    ax_fm.plot(t * 1000, y_fm, color="#7C3AED", lw=1.35, label="Частотно-модульована хвиля (стала амплітуда)")
    ax_fm.plot(t * 1000, 0.55 * mod_sig, color="#EA580C", lw=1.8, ls="--", label="Керувальний звуковий тон")
    ax_fm.set_title("В. Частотна модуляція Армстронга (FM)", fontsize=10.5, fontweight="bold", color="#0F172A")
    ax_fm.set_xlabel("Умовний час, мс", fontsize=9)
    ax_fm.set_ylabel("Напруга, в. о.", fontsize=9)
    ax_fm.set_ylim(-1.35, 1.45)
    ax_fm.grid(True, alpha=0.3)
    ax_fm.legend(loc="upper right", fontsize=8.0, framealpha=0.92)

    # 4. Near-field 1/r^3 vs far-field 1/r for 723 kHz (lambda/(2*pi) = 66 m)
    r_m = np.logspace(-1.3, 1.5, 400)  # 0.05 m .. 31.6 m
    r0 = 0.20  # reference 20 cm on desk
    db_near = 20.0 * np.log10((r0 / r_m) ** 3)  # -60 dB per decade
    db_far = 20.0 * np.log10((r0 / r_m) ** 1)   # -20 dB per decade
    ax_nf.semilogx(r_m, db_near, color="#DC2626", lw=2.3, label="Магнітне ближнє поле котушки (~ 1/r³, −60 дБ/декаду)")
    ax_nf.semilogx(r_m, db_far, color="#475569", lw=1.6, ls="--", label="Дальнє поле антени (~ 1/r, −20 дБ/декаду)")
    ax_nf.axvspan(0.15, 0.25, color="#DCFCE7", alpha=0.75, label="Робоча зона стенда (15–25 см)")
    ax_nf.axhline(-60, color="#94A3B8", lw=1.0, ls=":")
    ax_nf.annotate("За межами столу (2 м):\nослаблення у 1000 разів (−60 дБ)",
                   xy=(2.0, -60.0), xytext=(0.42, -98.0),
                   fontsize=8.3, fontweight="bold", color="#991B1B",
                   bbox=dict(boxstyle="round,pad=0.28", fc="#FEF2F2", ec="#DC2626", lw=1.0),
                   arrowprops=dict(arrowstyle="->", color="#DC2626", lw=1.2))
    ax_nf.set_title("Г. Чому котушка без антени не заважає поза столом (723 кГц)", fontsize=10.5, fontweight="bold", color="#0F172A")
    ax_nf.set_xlabel("Відстань від котушки маячка r, м (логарифмічна шкала)", fontsize=9)
    ax_nf.set_ylabel("Відносний рівень поля (0 дБ на 20 см)", fontsize=9)
    ax_nf.set_ylim(-145, 35)
    ax_nf.grid(True, which="both", alpha=0.3)
    ax_nf.legend(loc="upper right", fontsize=7.8, framealpha=0.92)

    fig.tight_layout(pad=1.1)
    out = IMG_DIR / "part2-modulation-nearfield.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# FIGURE 2: +1.65V ADC Bias & 18 kHz -> 2 kHz Aliasing (fs = 20 kHz)
# ==============================================================================
def gen_fig2_adc_aliasing():
    fig, (ax_bias, ax_alias) = plt.subplots(1, 2, figsize=(13.2, 4.9), dpi=300)

    # Panel A: Unbiased vs +1.65 V biased audio into 12-bit SAR ADC (0..3.3 V -> 0..4095)
    t_ms = np.linspace(0, 4.0, 800)
    v_ac = 0.85 * np.sin(2 * np.pi * 0.5 * t_ms)  # 500 Hz tone, 0.85 V peak
    v_biased = 1.65 + v_ac

    ax_bias.axhspan(-1.1, 0.0, color="#FEE2E2", alpha=0.65, label="Заборонена від’ємна зона (< 0 В: зрізання АЦП)")
    ax_bias.axhline(3.30, color="#DC2626", lw=1.2, ls=":", label="Верхня межа VREF = +3,30 В (код 4095)")
    ax_bias.axhline(1.65, color="#16A34A", lw=1.5, ls="--", label="Штучна середня точка +1,65 В (код 2048)")
    ax_bias.axhline(0.0, color="#0F172A", lw=1.1)
    ax_bias.plot(t_ms, v_ac, color="#94A3B8", lw=1.6, ls="-.", label="Сигнал без зміщення (втрата нижніх півхвиль)")
    ax_bias.plot(t_ms, v_biased, color="#2563EB", lw=2.3, label="Сигнал зі зміщенням +1,65 В (повністю в вікні АЦП)")
    ax_bias.set_title("А. Перенесення змінного звуку у вікно АЦП 0…3,3 В", fontsize=10.5, fontweight="bold", color="#0F172A")
    ax_bias.set_xlabel("Час, мс (звуковий тон 500 Гц)", fontsize=9)
    ax_bias.set_ylabel("Напруга на вході GP26 / ADC0, В", fontsize=9)
    ax_bias.set_ylim(-1.05, 3.65)
    ax_bias.grid(True, alpha=0.3)

    ax_r = ax_bias.twinx()
    ax_r.set_ylim(-1.05 / 3.30 * 4095, 3.65 / 3.30 * 4095)
    ax_r.set_yticks([0, 1024, 2048, 3072, 4095])
    ax_r.set_ylabel("Цифровий код 12-бітного АЦП", fontsize=9, color="#334155")
    ax_bias.legend(loc="lower right", fontsize=7.6, framealpha=0.94)

    # Panel B: Aliasing 18 kHz sampled at fs = 20 kHz -> phantom 2 kHz!
    t_us = np.linspace(0, 1000.0, 4000)  # 1 ms = 1000 us
    f_in = 18e3
    fs = 20e3
    f_alias = abs(f_in - fs)  # 2 kHz
    y_true = np.sin(2 * np.pi * f_in * (t_us * 1e-6))
    # Note: sin(2*pi*18k*n/20k) = sin(2*pi*(1 - 2k/20k)*n) = -sin(2*pi*2k*t_n) (inverted phase 2 kHz!)
    y_ghost = -np.sin(2 * np.pi * f_alias * (t_us * 1e-6))

    n_samp = np.arange(0, 21)
    t_samp_us = n_samp * (1e6 / fs)  # every 50 us
    y_samp = np.sin(2 * np.pi * f_in * (t_samp_us * 1e-6))

    ax_alias.plot(t_us, y_true, color="#CBD5E1", lw=1.25, label="Справжній вхідний ультразвук 18 кГц")
    ax_alias.plot(t_us, y_ghost, color="#DC2626", lw=2.3, ls="--", label="Хибна частота-двійник |18 − 20| = 2 кГц у пам’яті МК")
    ax_alias.scatter(t_samp_us, y_samp, s=42, facecolor="#2563EB", edgecolor="#0F172A", lw=1.0, zorder=5,
                     label="Точки вибірки АЦП кожні 50 мкс (fs = 20 кГц)")
    ax_alias.set_title("Б. Аліасинг: як 18 кГц перетворюється на фантомний свист 2 кГц", fontsize=10.5, fontweight="bold", color="#0F172A")
    ax_alias.set_xlabel("Час, мкс (частота Найквіста fs / 2 = 10 кГц)", fontsize=9)
    ax_alias.set_ylabel("Нормована амплітуда відліків", fontsize=9)
    ax_alias.set_ylim(-1.35, 1.55)
    ax_alias.grid(True, alpha=0.3)
    ax_alias.legend(loc="upper right", fontsize=7.8, framealpha=0.94)

    fig.tight_layout(pad=1.1)
    out = IMG_DIR / "part2-adc-aliasing-nyquist.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# FIGURE 3: KiCad 10 Schematic — Part 2 Lab 1 (Near-Field Inductive Beacon)
# ==============================================================================
def gen_fig3_lab1_schematic():
    sch = KiCadSchematic("part2-lab1-beacon-schematic")

    # Left: Battery GB1 (3.6-4.5V) -> SA1 -> Power LED (R3 + HL1) -> Schottky VD1 (BAT41) -> VSYS [39]
    # GB1 at (40.64, 96.52): pin 1 (+) at (40.64, 91.44), pin 2 (-) at (40.64, 101.60)
    sch.add_symbol("Device:Battery", "GB1", "3,6–4,5 В", 40.64, 96.52, angle=0,
                   ref_offset=(-3.81, -1.27, 0), val_offset=(-3.81, 1.27, 0), justify="right")
    sch.add_wire(40.64, 91.44, 40.64, 81.28)
    sch.add_wire(40.64, 81.28, 48.26, 81.28)
    sch.add_wire(40.64, 101.60, 40.64, 111.76)
    sch.add_power("GND", 40.64, 111.76)
    sch.add_pwr_flag(40.64, 111.76)

    # SA1 (SW_SPST) at (53.34, 81.28): pin 1 at 48.26, pin 2 at 58.42
    sch.add_symbol("Switch:SW_SPST", "SA1", "KLS7-P8.5", 53.34, 81.28, angle=0,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(58.42, 81.28, 66.04, 81.28)
    sch.add_junction(66.04, 81.28)

    # Power indicator branch at x = 66.04: R3 (1 kOhm) + HL1 (Green) -> GND
    sch.add_wire(66.04, 81.28, 66.04, 87.63)
    sch.add_symbol("Device:R", "R3", "1 кОм", 66.04, 91.44, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_wire(66.04, 95.25, 66.04, 100.33)
    # Device:LED at angle=90: pin 2 (A) at (x, y-3.81), pin 1 (K) at (x, y+3.81) -> points DOWNWARD toward GND!
    sch.add_symbol("Device:LED", "HL1", "Зелений", 66.04, 104.14, angle=90,
                   ref_offset=(3.175, -1.27, 0), val_offset=(3.175, 1.27, 0), justify="left")
    sch.add_wire(66.04, 107.95, 66.04, 111.76)
    sch.add_power("GND", 66.04, 111.76)

    # Series reverse-flow protection Schottky VD1 (BAT41) into VSYS: angle=180 -> pin 2 (A) at x-3.81, pin 1 (K) at x+3.81
    sch.add_wire(66.04, 81.28, 76.20, 81.28)
    sch.add_symbol("Device:D_Schottky", "VD1", "BAT41", 80.01, 81.28, angle=180,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(83.82, 81.28, 88.90, 81.28)
    sch.add_wire(88.90, 81.28, 93.98, 81.28)
    sch.add_junction(88.90, 81.28)
    sch.add_pwr_flag(88.90, 81.28)

    # U1: RadioCourse:Pico2_WH_Beacon at (110.49, 86.36)
    # Left pins (x = 110.49 - 13.97 - 2.54 = 93.98):
    #   VSYS [39] at y = 86.36 - 5.08 = 81.28! (Note: in KiCad schematic Y-down, symbol +Y is UP -> sch_y = cy - sym_y!)
    #   3V3_OUT [36] at y = 86.36 - 0 = 86.36
    #   GND [38] at y = 86.36 - (-5.08) = 91.44
    # Right pins (x = 110.49 + 13.97 + 2.54 = 127.00):
    #   GP14_RF [19] at y = 86.36 - 5.08 = 81.28
    #   GP2_LED [4] at y = 86.36 - (-2.54) = 88.90
    sch.add_symbol("RadioCourse:Pico2_WH_Beacon", "U1", "Pico 2 WH (RP2350)", 110.49, 86.36, angle=0,
                   ref_offset=(0, -12.70, 0), val_offset=(0, 12.70, 0), justify="center")
    sch.add_no_connect(93.98, 86.36)  # 3V3_OUT unused in Lab 1
    sch.add_wire(93.98, 91.44, 88.90, 91.44)
    sch.add_wire(88.90, 91.44, 88.90, 111.76)
    sch.add_power("GND", 88.90, 111.76)

    # Right bottom branch: GP2_LED [4] (127.00, 88.90) -> R2 (1 kOhm) -> HL2 (Yellow) -> GND
    sch.add_wire(127.00, 88.90, 137.16, 88.90)
    sch.add_wire(137.16, 88.90, 137.16, 92.71)
    sch.add_symbol("Device:R", "R2", "1 кОм", 137.16, 96.52, angle=0,
                   ref_offset=(2.286, -1.27, 0), val_offset=(2.286, 1.27, 0), justify="left")
    sch.add_wire(137.16, 100.33, 137.16, 102.87)
    sch.add_symbol("Device:LED", "HL2", "Жовтий (TX)", 137.16, 106.68, angle=90,
                   ref_offset=(3.175, -1.27, 0), val_offset=(3.175, 1.27, 0), justify="left")
    sch.add_wire(137.16, 110.49, 137.16, 114.30)
    sch.add_power("GND", 137.16, 114.30)

    # Right top RF Beacon branch: GP14_RF [19] (127.00, 81.28) -> R1 (330 Ohm) -> TP1 (TX_LC) -> L1 (220 uH) || C1 (220 pF NP0) -> GND
    sch.add_wire(127.00, 81.28, 143.51, 81.28)
    # Horizontal R at angle=90: pin 1 at x-3.81, pin 2 at x+3.81? Let's check Device:R at angle=90:
    # In Device:R, pin 1 is at (0, 3.81), pin 2 at (0, -3.81) in symbol coords.
    # At angle=90, sym (0, +3.81) -> sch (cx - 3.81, cy) or (cx + 3.81, cy) — either way pins are at cx ± 3.81!
    sch.add_symbol("Device:R", "R1", "330 Ом", 147.32, 81.28, angle=90,
                   ref_offset=(0, -3.302, 0), val_offset=(0, 3.302, 0), justify="center")
    sch.add_wire(151.13, 81.28, 162.56, 81.28)
    sch.add_junction(162.56, 81.28)
    sch.add_symbol("Connector:TestPoint", "TP1", "TP1 (TX_LC)", 162.56, 81.28, angle=0,
                   ref_offset=(0, -6.35, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)

    sch.add_wire(162.56, 81.28, 172.72, 81.28)
    sch.add_junction(172.72, 81.28)
    sch.add_wire(172.72, 81.28, 190.50, 81.28)

    # L1 (220 uH magnetic loop emitter, NO wire antenna!) at x = 172.72, y = 93.98 (pins at 90.17 and 97.79)
    sch.add_wire(172.72, 81.28, 172.72, 90.17)
    sch.add_symbol("Device:L_Ferrite", "L1", "220 мкГн (випромінювач)", 172.72, 93.98, angle=0,
                   ref_offset=(-2.286, -1.27, 0), val_offset=(-2.286, 1.27, 0), justify="right")
    sch.add_wire(172.72, 97.79, 172.72, 106.68)

    # C1 (220 pF NP0) at x = 190.50, y = 93.98 (pins at 90.17 and 97.79)
    sch.add_wire(190.50, 81.28, 190.50, 90.17)
    sch.add_symbol("Device:C", "C1", "220 пФ NP0", 190.50, 93.98, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(190.50, 97.79, 190.50, 106.68)

    sch.add_wire(172.72, 106.68, 181.61, 106.68)
    sch.add_junction(181.61, 106.68)
    sch.add_wire(181.61, 106.68, 190.50, 106.68)
    sch.add_wire(181.61, 106.68, 181.61, 111.76)
    sch.add_power("GND", 181.61, 111.76)

    sch.export_and_verify("part2-lab1", "part2-lab1-beacon-schematic")


# ==============================================================================
# FIGURE 4: Breadboard — Part 2 Lab 1 (Global BB-801 + Official Pico 2 W SVG)
# ==============================================================================
def gen_fig4_lab1_breadboard():
    fig, ax = plt.subplots(figsize=(12.0, 11.8), dpi=300)
    strips = [
        (2, "R"), (13, "L"), (18, "R"), (4, "L"), (19, "L"),
        (21, "L"), (22, "L"), (22, "R"),
        (23, "L"), (24, "L"), (25, "L"), (27, "L"), (28, "L"),
        (24, "R"), (26, "R"), (29, "R"),
    ]
    draw_breadboard_base(ax, 30, strips)

    # Top & bottom rail bridges
    draw_wire(ax, xy("+L", 1), xy("+R", 1), "#DC2626", bend=0.28, zorder=3.5)
    draw_wire(ax, xy("-L", 29), xy("-R", 29), "#1E293B", bend=-0.25, zorder=3.5)

    # Official Raspberry Pi Pico 2 W board in c1..c20 and h1..h20!
    draw_pico2w_board(ax, top_row=1, zorder=4.2)

    # Pico GND connections: c13 -> -L(13), h18 -> -R(19)
    draw_wire(ax, xy("a", 13), xy("-L", 13), "#1E293B", zorder=5.3)
    draw_wire(ax, xy("j", 18), xy("-R", 19), "#1E293B", zorder=5.3)

    # Battery pack GB1 on lower left + SA1 switch (23..25) + HL1 power LED + VD1 (BAT41) into VSYS (h2)
    bat = patches.FancyBboxPatch(
        (-10.4, -26.8), 2.5, 3.6,
        boxstyle="round,pad=0.08,rounding_size=0.22",
        facecolor="#1E293B", edgecolor="#0F172A", lw=1.5, zorder=5,
    )
    ax.add_patch(bat)
    for dy in [-24.0, -25.0, -26.0]:
        ax.add_patch(patches.FancyBboxPatch((-10.1, dy - 0.32), 1.9, 0.64, boxstyle="round,pad=0.02,rounding_size=0.1", facecolor="#38BDF8", edgecolor="#0284C7", lw=0.8, zorder=5.5))
    ax.text(-9.15, -27.35, "GB1: 3,6–4,5 В\n(або USB зверху)", ha="center", va="top", fontsize=8.1, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.26", fc="#F8FAFC", ec="#94A3B8", lw=1.0))

    draw_wire(ax, (-7.9, -24.2), xy("a", 23), "#DC2626", bend=0.12)
    draw_wire(ax, (-7.9, -25.8), xy("-L", 25), "#1E293B", bend=-0.15)
    draw_wire(ax, xy("a", 24), xy("+L", 23), "#DC2626")

    sa_box = patches.FancyBboxPatch(
        (COL_X["c"] - 0.45, -25.45), 2.90, 2.90,
        boxstyle="round,pad=0.03,rounding_size=0.22",
        facecolor="#E2E8F0", edgecolor="#475569", lw=1.4, zorder=6.5,
    )
    ax.add_patch(sa_box)
    sa_btn = patches.FancyBboxPatch(
        (COL_X["d"] - 0.72, -24.72), 1.44, 1.44,
        boxstyle="round,pad=0.02,rounding_size=0.20",
        facecolor="#2563EB", edgecolor="#1E3A8A", lw=1.2, zorder=6.8,
    )
    ax.add_patch(sa_btn)
    ax.text(COL_X["d"], -24.0, "SA1", ha="center", va="center", color="#FFFFFF", fontsize=9.0, fontweight="bold", zorder=7.0)

    # Power LED: R3 (1 kOhm) 24b -> 27b, HL1 green 27d(+) -> 28d(-), 28a -> -L(28)
    draw_axial_part(ax, xy("b", 24), xy("b", 27), "#FDE68A", bands=["#92400E", "#0F172A", "#DC2626", "#CA8A04"])
    draw_led(ax, xy("d", 27), xy("d", 28), "#22C55E", "#15803D")
    draw_wire(ax, xy("a", 28), xy("-L", 28), "#1E293B")

    # Reverse-protection Schottky VD1 (BAT41): anode +R(2) -> cathode 2j (feeds VSYS at h2!)
    draw_schottky(ax, xy("+R", 2), xy("j", 2), zorder=6.5)

    # TX Activity LED HL2 (yellow) from GP2 (c4): 4b -> 21b, R2 (1 kOhm) 21d -> 22d, HL2 22e(+) -> 22f(-), 22j -> -R(22)
    draw_wire(ax, xy("b", 4), xy("b", 21), "#EAB308", bend_x=-0.55, zorder=5.4)
    draw_axial_part(ax, xy("d", 21), xy("d", 22), "#FDE68A", bands=["#92400E", "#0F172A", "#DC2626", "#CA8A04"])
    draw_led(ax, xy("e", 22), xy("f", 22), "#FACC15", "#A16207")
    draw_wire(ax, xy("j", 22), xy("-R", 22), "#1E293B")

    # Near-field 723 kHz Magnetic Beacon on GP14 (c19):
    # Blue RF jumper 19b -> 24f, R1 (330 Ohm) 24g -> 26g, TP1 at 26j, L1 (220 uH) 26h -> 29h, C1 (220 pF NP0) 26i -> 29i, 29j -> -R(29)
    draw_wire(ax, xy("b", 19), xy("f", 24), "#2563EB", bend=-0.35, zorder=5.5)
    draw_axial_part(ax, xy("g", 24), xy("g", 26), "#FDE68A", bands=["#F97316", "#F97316", "#92400E", "#CA8A04"])
    draw_testpoint(ax, xy("j", 26))
    draw_axial_part(ax, xy("h", 26), xy("h", 29), "#A7F3D0", bands=["#DC2626", "#DC2626", "#92400E", "#94A3B8"])
    draw_ceramic_cap(ax, xy("i", 26), xy("i", 29), facecolor="#F97316")
    draw_wire(ax, xy("j", 29), xy("-R", 28), "#1E293B")

    # Outer-margin callouts (zero crossed arrows!)
    callout(ax, (COL_X["c"] - 0.4, -3.0), (-4.2, -3.0), "U1: Pico 2 WH (c1–c20, h1–h20)")
    callout(ax, xy("b", 4), (-4.2, -5.8), "GP2 [4] → індикатор TX (4b → 21b)", fc="#FEF9C3", ec="#EAB308")
    callout(ax, xy("a", 13), (-4.2, -13.0), "GND [13] → шина −L (13a)")
    callout(ax, xy("b", 19), (-4.2, -18.5), "GP14 [19] → ВЧ-вихід 723 кГц", fc="#DBEAFE", ec="#2563EB")
    callout(ax, (COL_X["d"], -21.5), (-4.2, -21.2), "R2 (1 кОм) + HL2 (жовтий TX)")
    callout(ax, (COL_X["b"], -25.5), (-4.2, -29.8), "R3 (1 кОм) + HL1 (живлення)", rad=0.06)

    callout(ax, (0.5 * (COL_X["+R"] + COL_X["j"]), -2.0), (15.2, -2.2), "VD1 (BAT41: захист VSYS [39])", fc="#E0F2FE", ec="#0284C7")
    callout(ax, xy("j", 18), (15.2, -18.2), "GND [23] → шина −R (18j)")
    callout(ax, (COL_X["g"], -25.0), (15.2, -23.2), "R1 (330 Ом, струм ~8 мА)")
    callout(ax, xy("j", 26), (15.2, -25.2), "TP1 TX_LC (26j)", fc="#FEF9C3", ec="#EAB308")
    callout(ax, (COL_X["h"], -27.5), (15.2, -27.3), "L1 (220 мкГн, магнітне поле)", fc="#DCFCE7", ec="#16A34A")
    callout(ax, (COL_X["i"], -28.0), (15.2, -29.4), "C1 (220 пФ NP0, контур без антени)")

    ax.set_xlim(-11.4, 21.8)
    ax.set_ylim(-31.8, 1.6)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.2)
    out = IMG_DIR / "part2-lab1-beacon-breadboard.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# FIGURE 5: KiCad 10 Schematic — Part 2 Lab 2 (Detector -> Bias + AA LPF -> ADC0 -> AGC -> PWM -> PAM8403)
# ==============================================================================
def gen_fig5_lab2_schematic():
    sch = KiCadSchematic("part2-lab2-adc-agc-schematic", paper="A3")

    # 1. Left RF Front-end: WA1 -> C1 (47p) -> L1 (220uH) || C2 (220p) -> VD1 (BAT41) -> TP1(DET) + R1(47k) || C3(1n)
    sch.add_symbol("Device:Antenna", "WA1", "Прийом / індукція", 30.48, 76.20, angle=0,
                   ref_offset=(2.032, -5.08, 0), val_offset=(2.032, -2.54, 0), justify="left")
    sch.add_wire(30.48, 81.28, 41.91, 81.28)
    sch.add_symbol("Device:C", "C1", "47 пФ NP0", 45.72, 81.28, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 4.318, 0), justify="center")
    sch.add_wire(49.53, 81.28, 58.42, 81.28)
    sch.add_junction(58.42, 81.28)
    sch.add_wire(58.42, 81.28, 73.66, 81.28)
    sch.add_junction(73.66, 81.28)

    sch.add_wire(58.42, 81.28, 58.42, 90.17)
    sch.add_symbol("Device:L_Ferrite", "L1", "220 мкГн", 58.42, 93.98, angle=0,
                   ref_offset=(2.032, -1.27, 0), val_offset=(2.032, 1.27, 0), justify="left")
    sch.add_wire(58.42, 97.79, 58.42, 106.68)

    sch.add_wire(73.66, 81.28, 73.66, 90.17)
    sch.add_symbol("Device:C", "C2", "220 пФ NP0", 73.66, 93.98, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(73.66, 97.79, 73.66, 106.68)
    sch.add_wire(58.42, 106.68, 73.66, 106.68)
    sch.add_junction(58.42, 106.68)
    sch.add_wire(58.42, 106.68, 58.42, 111.76)
    sch.add_power("GND", 58.42, 111.76)
    sch.add_pwr_flag(58.42, 111.76)

    # VD1 BAT41
    sch.add_wire(73.66, 81.28, 86.36, 81.28)
    sch.add_symbol("Device:D_Schottky", "VD1", "BAT41", 90.17, 81.28, angle=180,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(93.98, 81.28, 101.60, 81.28)
    sch.add_junction(101.60, 81.28)
    sch.add_symbol("Connector:TestPoint", "TP1", "TP1 (DET)", 101.60, 81.28, angle=0,
                   ref_offset=(0, -6.35, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)

    sch.add_wire(101.60, 81.28, 109.22, 81.28)
    sch.add_junction(109.22, 81.28)
    sch.add_wire(109.22, 81.28, 121.92, 81.28)
    sch.add_junction(121.92, 81.28)

    sch.add_wire(109.22, 81.28, 109.22, 90.17)
    sch.add_symbol("Device:R", "R1", "47 кОм", 109.22, 93.98, angle=0,
                   ref_offset=(2.032, -1.27, 0), val_offset=(2.032, 1.27, 0), justify="left")
    sch.add_wire(109.22, 97.79, 109.22, 106.68)

    sch.add_wire(121.92, 81.28, 121.92, 90.17)
    sch.add_symbol("Device:C", "C3", "1 нФ NP0", 121.92, 93.98, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(121.92, 97.79, 121.92, 106.68)
    sch.add_wire(109.22, 106.68, 121.92, 106.68)
    sch.add_junction(109.22, 106.68)
    sch.add_wire(109.22, 106.68, 109.22, 111.76)
    sch.add_power("GND", 109.22, 111.76)

    # Optional 3.5 mm Jack XS1 (for smartphone 18 kHz aliasing test!) below DET
    # Jack_35mm_TRS at (104.14, 127.00): right pins at x = 104.14 + 7.62 + 2.54 = 114.30:
    # TIP (1) at y = 124.46, RING (2) at y = 127.00, SLEEVE (3) at y = 129.54
    sch.add_symbol("RadioCourse:Jack_35mm_TRS", "XS1", "KLS1-TSJ3.5 (Аліасинг)", 104.14, 127.00, angle=0,
                   ref_offset=(0, -8.89, 0), val_offset=(0, 8.89, 0), justify="center")
    sch.add_no_connect(114.30, 127.00)  # RING unused
    sch.add_wire(114.30, 129.54, 121.92, 129.54)
    sch.add_wire(121.92, 129.54, 121.92, 134.62)
    sch.add_power("GND", 121.92, 134.62)
    # Switch/jumper SA2 (SW_SPDT? Simple label/wire or SW_SPST? Let's show clean label AUX_TEST or SW_SPST!)
    sch.add_symbol("Switch:SW_SPST", "SA2", "Тест 18 кГц", 124.46, 124.46, angle=0,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(114.30, 124.46, 119.38, 124.46)
    sch.add_wire(129.54, 124.46, 134.62, 124.46)
    sch.add_wire(134.62, 124.46, 134.62, 81.28)

    # Coupling cap C4 (1 uF) + Anti-Aliasing R4 (4.7 kOhm) + Bias R2/R3 (100k/100k from +3V3) + C5 (10 nF) -> GP26/ADC0
    sch.add_wire(121.92, 81.28, 134.62, 81.28)
    sch.add_junction(134.62, 81.28)
    sch.add_wire(134.62, 81.28, 140.97, 81.28)
    sch.add_symbol("Device:C", "C4", "1 мкФ", 144.78, 81.28, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 4.318, 0), justify="center")
    sch.add_wire(148.59, 81.28, 154.94, 81.28)
    sch.add_symbol("Device:R", "R4", "4,7 кОм", 158.75, 81.28, angle=90,
                   ref_offset=(0, -3.302, 0), val_offset=(0, 3.302, 0), justify="center")
    sch.add_wire(162.56, 81.28, 172.72, 81.28)
    sch.add_junction(172.72, 81.28)

    # R2 (100 kOhm) to +3V3 and R3 (100 kOhm) to GND at x = 172.72, plus C5 (10 nF) at x = 185.42
    sch.add_power("+3V3", 172.72, 60.96)
    sch.add_wire(172.72, 60.96, 172.72, 66.04)
    sch.add_symbol("Device:R", "R2", "100 кОм", 172.72, 69.85, angle=0,
                   ref_offset=(2.032, -1.27, 0), val_offset=(2.032, 1.27, 0), justify="left")
    sch.add_wire(172.72, 73.66, 172.72, 81.28)

    sch.add_wire(172.72, 81.28, 172.72, 90.17)
    sch.add_symbol("Device:R", "R3", "100 кОм", 172.72, 93.98, angle=0,
                   ref_offset=(2.032, -1.27, 0), val_offset=(2.032, 1.27, 0), justify="left")
    sch.add_wire(172.72, 97.79, 172.72, 106.68)

    sch.add_wire(172.72, 81.28, 185.42, 81.28)
    sch.add_junction(185.42, 81.28)
    sch.add_wire(185.42, 81.28, 185.42, 90.17)
    sch.add_symbol("Device:C", "C5", "10 нФ", 185.42, 93.98, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(185.42, 97.79, 185.42, 106.68)
    sch.add_wire(172.72, 106.68, 185.42, 106.68)
    sch.add_junction(172.72, 106.68)
    sch.add_wire(172.72, 106.68, 172.72, 111.76)
    sch.add_power("GND", 172.72, 111.76)

    sch.add_wire(185.42, 81.28, 195.58, 81.28)
    sch.add_junction(195.58, 81.28)
    sch.add_symbol("Connector:TestPoint", "TP2", "TP2 (+1,65 В)", 195.58, 81.28, angle=0,
                   ref_offset=(0, -6.35, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)
    sch.add_wire(195.58, 81.28, 203.20, 81.28)

    # U1: Pico2_WH_DSP centered at (220.98, 78.74)
    # Left pins at x = 220.98 - 15.24 - 2.54 = 203.20:
    #   VSYS [39]: y = 78.74 - 10.16 = 68.58
    #   3V3 [36]:  y = 78.74 - 5.08  = 73.66
    #   GP26/ADC0: y = 78.74 - (-2.54) = 81.28  <-- EXACT!
    #   AGND [33]: y = 78.74 - (-7.62) = 86.36
    #   GND [38]:  y = 78.74 - (-10.16) = 88.90
    # Right pins at x = 220.98 + 15.24 + 2.54 = 238.76:
    #   GP15/PWM [20]: y = 78.74 - 7.62 = 71.12
    #   GP2/LED1 [4]:  y = 78.74 - 0    = 78.74
    #   GP3/LED2 [5]:  y = 78.74 - (-5.08) = 83.82
    #   GP6/LED3 [9]:  y = 78.74 - (-10.16) = 88.90
    sch.add_symbol("RadioCourse:Pico2_WH_DSP", "U1", "Pico 2 WH (АЦП + АРУ + ШІМ)", 220.98, 78.74, angle=0,
                   ref_offset=(0, -16.51, 0), val_offset=(0, 16.51, 0), justify="center")

    # U1 Power & 3V3 decoupling C6 (100 nF)
    sch.add_power("VCC", 198.12, 63.50)
    sch.add_pwr_flag(198.12, 63.50)
    sch.add_wire(198.12, 63.50, 198.12, 68.58)
    sch.add_wire(198.12, 68.58, 203.20, 68.58)

    sch.add_wire(203.20, 73.66, 195.58, 73.66)
    sch.add_junction(195.58, 73.66)
    sch.add_power("+3V3", 195.58, 68.58)
    sch.add_wire(195.58, 68.58, 195.58, 73.66)
    # C6 (100 nF) on +3V3 at x = 190.50? Put cleanly at (160.02, 69.85) with +3V3 & GND!
    sch.add_power("+3V3", 152.40, 58.42)
    sch.add_wire(152.40, 58.42, 152.40, 62.23)
    sch.add_symbol("Device:C", "C6", "100 нФ", 152.40, 66.04, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(152.40, 69.85, 152.40, 73.66)
    sch.add_power("GND", 152.40, 73.66)

    # AGND & GND on U1
    sch.add_wire(203.20, 86.36, 198.12, 86.36)
    sch.add_wire(203.20, 88.90, 198.12, 88.90)
    sch.add_wire(198.12, 86.36, 198.12, 88.90)
    sch.add_junction(198.12, 88.90)
    sch.add_wire(198.12, 88.90, 198.12, 111.76)
    sch.add_power("GND", 198.12, 111.76)

    # Right Top: GP15/PWM (238.76, 71.12) -> R5 (1 kOhm) -> TP3 (PWM_AF) + C7 (10 nF) -> C8 (1 uF) -> U2 (PAM8403) -> BA1 (8 Ohm)
    sch.add_wire(238.76, 71.12, 247.65, 71.12)
    sch.add_symbol("Device:R", "R5", "1 кОм", 251.46, 71.12, angle=90,
                   ref_offset=(0, -3.302, 0), val_offset=(0, 3.302, 0), justify="center")
    sch.add_wire(255.27, 71.12, 264.16, 71.12)
    sch.add_junction(264.16, 71.12)
    sch.add_symbol("Connector:TestPoint", "TP3", "TP3 (ШІМ ФНЧ)", 264.16, 71.12, angle=0,
                   ref_offset=(0, -6.35, 0), val_offset=(0, -5.08, 0), justify="center", hide_ref=True)
    sch.add_wire(264.16, 71.12, 264.16, 77.47)
    sch.add_symbol("Device:C", "C7", "10 нФ", 264.16, 81.28, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(264.16, 85.09, 264.16, 88.90)
    sch.add_power("GND", 264.16, 88.90)

    sch.add_wire(264.16, 71.12, 275.59, 71.12)
    sch.add_symbol("Device:C", "C8", "1 мкФ", 279.40, 71.12, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 4.318, 0), justify="center")
    sch.add_wire(283.21, 71.12, 294.64, 71.12)

    # U2 PAM8403 at (307.34, 71.12): left pins at 294.64 (VDD at 66.04, LIN at 71.12, GND at 76.20), right pins at 320.04 (L+ at 68.58, L- at 73.66)
    sch.add_symbol("RadioCourse:PAM8403", "U2", "PAM8403", 307.34, 71.12, angle=0,
                   ref_offset=(0, -11.43, 0), val_offset=(0, 11.43, 0), justify="center")
    sch.add_wire(294.64, 66.04, 290.83, 66.04)
    sch.add_wire(290.83, 66.04, 290.83, 60.96)
    sch.add_power("VCC", 290.83, 60.96)
    sch.add_wire(294.64, 76.20, 290.83, 76.20)
    sch.add_wire(290.83, 76.20, 290.83, 88.90)
    sch.add_power("GND", 290.83, 88.90)

    # Speaker BA1 at (335.28, 68.58): Pin 1 is at (cx - 5.08, cy) = (330.20, 68.58), Pin 2 is at (cx - 5.08, cy + 2.54) = (330.20, 71.12)
    sch.add_wire(320.04, 68.58, 330.20, 68.58)
    sch.add_wire(320.04, 73.66, 325.12, 73.66)
    sch.add_wire(325.12, 73.66, 325.12, 71.12)
    sch.add_wire(325.12, 71.12, 330.20, 71.12)
    sch.add_symbol("Device:Speaker", "BA1", "8 Ом", 335.28, 68.58, angle=0,
                   ref_offset=(3.81, -2.54, 0), val_offset=(3.81, 0.0, 0), justify="left")

    # Right Bottom: 3-LED Peak Bar (GP2/LED1 at y=78.74, GP3/LED2 at y=83.82, GP6/LED3 at y=88.90)
    for idx, (py, r_ref, r_x, h_ref, h_val) in enumerate([
        (78.74, "R6", 248.92, "HL1", "Зелений (≥8)"),
        (83.82, "R7", 271.78, "HL2", "Жовтий (≥32)"),
        (88.90, "R8", 294.64, "HL3", "Червоний (≥64)"),
    ]):
        sch.add_wire(238.76, py, r_x, py)
        sch.add_wire(r_x, py, r_x, 97.79)
        sch.add_symbol("Device:R", r_ref, "1 кОм", r_x, 101.60, angle=0,
                       ref_offset=(2.032, -1.27, 0), val_offset=(2.032, 1.27, 0), justify="left")
        sch.add_wire(r_x, 105.41, r_x, 109.22)
        sch.add_symbol("Device:LED", h_ref, h_val, r_x, 113.03, angle=90,
                       ref_offset=(3.175, -1.27, 0), val_offset=(3.175, 1.27, 0), justify="left")
        sch.add_wire(r_x, 116.84, r_x, 121.92)
        sch.add_power("GND", r_x, 121.92)

    # Power Supply Rail Decoupling block at bottom-left (VCC = +3.6..5V battery/USB, C9 100 uF + C10 100 nF)
    sch.add_power("VCC", 160.02, 119.38)
    sch.add_wire(160.02, 119.38, 160.02, 123.19)
    sch.add_wire(160.02, 123.19, 175.26, 123.19)
    sch.add_junction(160.02, 123.19)
    sch.add_wire(160.02, 123.19, 160.02, 125.73)
    sch.add_symbol("Device:C_Polarized", "C9", "100 мкФ", 160.02, 129.54, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(160.02, 133.35, 160.02, 137.16)

    sch.add_wire(175.26, 123.19, 175.26, 125.73)
    sch.add_symbol("Device:C", "C10", "100 нФ", 175.26, 129.54, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(175.26, 133.35, 175.26, 137.16)
    sch.add_wire(160.02, 137.16, 175.26, 137.16)
    sch.add_junction(160.02, 137.16)
    sch.add_wire(160.02, 137.16, 160.02, 139.70)
    sch.add_power("GND", 160.02, 139.70)

    sch.export_and_verify("part2-lab2", "part2-lab2-adc-agc-schematic")


# ==============================================================================
# FIGURE 6: Breadboard — Part 2 Lab 2 (Global BB-102, rows 1..52 + Official Pico 2 W SVG)
# ==============================================================================
def gen_fig6_lab2_breadboard():
    fig, ax = plt.subplots(figsize=(12.6, 16.5), dpi=300)
    strips = [
        # Pico active strips
        (2, "L"), (3, "L"), (4, "L"), (5, "L"), (9, "L"), (20, "L"),
        (2, "R"), (5, "R"), (8, "R"), (10, "R"), (18, "R"),
        # 3-LED bar on left (rows 22..29)
        (22, "L"), (23, "L"), (25, "L"), (26, "L"), (28, "L"), (29, "L"),
        # Bias & Anti-Aliasing on right (rows 27..32)
        (27, "R"), (29, "R"), (32, "R"),
        # RF Tank & Detector (rows 33..36) + 3.5mm Jack XS1 (rows 39..41)
        (33, "L"), (35, "L"), (36, "L"), (35, "R"), (36, "R"),
        (39, "L"), (41, "L"),
        # PWM LPF + PAM8403 (rows 42..49 right)
        (42, "R"), (44, "R"), (45, "R"), (47, "R"), (48, "R"), (49, "R"),
    ]
    draw_breadboard_base(ax, 52, strips, show_split_rail_jumpers=True)

    # Top ground bridge (-L2 -> -R2) — NOTE: +L is VBAT/VCC (+3.6..5V), +R is clean +3.3V from Pico! DO NOT bridge +L to +R!
    draw_wire(ax, xy("-L", 2), xy("-R", 2), "#1E293B", bend=-0.25, zorder=3.5)

    # Official Pico 2 W in c1..c20, h1..h20
    draw_pico2w_board(ax, top_row=1, zorder=4.2)

    # Pico power & ground jumpers
    draw_wire(ax, xy("a", 3), xy("-L", 3), "#1E293B")          # GND [3] -> -L(3)
    draw_wire(ax, xy("i", 8), xy("-R", 8), "#1E293B")          # AGND [33] -> -R(8)
    draw_wire(ax, xy("i", 18), xy("-R", 20), "#1E293B")        # GND [23] -> -R(20)
    draw_wire(ax, xy("i", 5), xy("+R", 5), "#DC2626")          # 3V3(OUT) [36] -> +R(5) (+3.3V analog rail!)
    draw_ceramic_cap(ax, xy("+R", 26), xy("-R", 26), facecolor="#F59E0B")  # C6 (100 nF) on +3.3V rail!

    # Battery / VCC feed on +L rail + Schottky VD2 -> VSYS (h2)
    bat = patches.FancyBboxPatch(
        (-10.5, -6.2), 2.5, 3.6,
        boxstyle="round,pad=0.08,rounding_size=0.22",
        facecolor="#1E293B", edgecolor="#0F172A", lw=1.5, zorder=5,
    )
    ax.add_patch(bat)
    for dy in [-3.4, -4.4, -5.4]:
        ax.add_patch(patches.FancyBboxPatch((-10.2, dy - 0.32), 1.9, 0.64, boxstyle="round,pad=0.02,rounding_size=0.1", facecolor="#38BDF8", edgecolor="#0284C7", lw=0.8, zorder=5.5))
    ax.text(-9.25, -6.75, "GB1: 3,6–4,5 В\n(шина +L живлення)", ha="center", va="top", fontsize=8.0, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.25", fc="#F8FAFC", ec="#94A3B8", lw=1.0))
    draw_wire(ax, (-8.0, -3.8), xy("+L", 4), "#DC2626", bend=0.12)
    draw_wire(ax, (-8.0, -5.2), xy("-L", 5), "#1E293B", bend=-0.12)
    # Schottky VD2 from +L(2) to 2a -> jumper 2b to 2j (VSYS [39])? Wait: 2a is GP1 (`c2`!) — NEVER touch row 2 left!
    # Instead run red wire from +L(2) over top edge to 2f, or put Schottky from +L(21) -> 21a and wire 21b -> 2j? Even cleaner: curved red wire +L(2) -> 2f? No, Schottky diode right at 2j: wire +L(2) -> 22? Let's put Schottky at row 21 right (`21f`->`21`? No, row 2 right `2f..2j` has `h2` = VSYS!). Run red wire from `+L(2)` over row 0.6 to `2f`, OR put `VD2` in `2f`.. wait where does anode go? Into row 21 right: red wire `+L(20) -> 21f`, `VD2` `21g -> 2j`? Too long! Just run `GB1 +` through `SA1` at rows `45..47` left, and feed `VSYS (h2)` via wire `+L(2) -> 2j` when on clean 3.6-4.5V battery (with USB unplugged, or via series BAT41 on row 44 left)! Even simpler: put `VD2 (BAT41)` from `+L(44)` to `44a` and red wire `44b -> 2j` (`VSYS [39]`)! Wait — let's check: `+L` rail has `C9 (100 uF)` at `+L(46)->-L(46)` and `C10 (100 nF)` at `+L(48)->-L(49)`, and feeds `PAM8403` directly, while `VD2 (BAT41)` at `+L(21)` (`+L(21)` exists: `20..24` cluster!) → `21a` (anode `+L(21)`, cathode `21a`) and red wire `21b → 2j` (`VSYS [39]`)!
    draw_schottky(ax, xy("+L", 21), xy("a", 21))
    draw_wire(ax, xy("b", 21), xy("j", 2), "#DC2626", bend_x=1.4, zorder=4.8)
    draw_electrolytic_cap(ax, xy("+L", 46), xy("-L", 46))
    draw_ceramic_cap(ax, xy("+L", 48), xy("-L", 49), facecolor="#F59E0B")

    # 3-LED Pre-AGC Peak Bar on left (rows 22..29)
    # HL1 Green (GP2 [4]): 4b -> 22d, R6 (1k) 22c -> 23c, HL1 23a(+) -> -L(23)(-)
    draw_wire(ax, xy("b", 4), xy("d", 22), "#22C55E", bend_x=-0.55)
    draw_axial_part(ax, xy("c", 22), xy("c", 23), "#FDE68A", bands=["#92400E", "#0F172A", "#DC2626", "#CA8A04"])
    draw_led(ax, xy("a", 23), xy("-L", 23), "#22C55E", "#15803D")

    # HL2 Yellow (GP3 [5]): 5b -> 25d, R7 (1k) 25c -> 26c, HL2 26a(+) -> -L(26)(-)
    draw_wire(ax, xy("b", 5), xy("d", 25), "#EAB308", bend_x=-0.75)
    draw_axial_part(ax, xy("c", 25), xy("c", 26), "#FDE68A", bands=["#92400E", "#0F172A", "#DC2626", "#CA8A04"])
    draw_led(ax, xy("a", 26), xy("-L", 26), "#FACC15", "#A16207")

    # HL3 Red (GP6 [9]): 9b -> 28d, R8 (1k) 28c -> 29c, HL3 29a(+) -> -L(29)(-)
    draw_wire(ax, xy("b", 9), xy("d", 28), "#DC2626", bend_x=-0.95)
    draw_axial_part(ax, xy("c", 28), xy("c", 29), "#FDE68A", bands=["#92400E", "#0F172A", "#DC2626", "#CA8A04"])
    draw_led(ax, xy("a", 29), xy("-L", 29), "#EF4444", "#991B1B")

    # RF Tank & Schottky Detector (rows 33..36)
    draw_wire(ax, (-9.25, -33.0), xy("b", 33), "#16A34A")
    ax.text(-9.25, -32.6, "WA1: Антена / прийом\nвід маячка (15–25 см)", ha="center", va="bottom", fontsize=8.0, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.25", fc="#DCFCE7", ec="#16A34A", lw=1.1))
    draw_ceramic_cap(ax, xy("a", 33), xy("a", 35), facecolor="#F97316")  # C1 47p
    draw_axial_part(ax, xy("b", 35), xy("b", 36), "#A7F3D0", bands=["#DC2626", "#DC2626", "#92400E", "#94A3B8"])  # L1 220uH
    draw_ceramic_cap(ax, xy("c", 35), xy("c", 36), facecolor="#F97316")  # C2 220p
    draw_wire(ax, xy("a", 36), xy("-L", 36), "#1E293B")

    draw_schottky(ax, xy("e", 35), xy("f", 35))  # VD1 BAT41
    draw_axial_part(ax, xy("g", 35), xy("g", 36), "#FDE68A", bands=["#EAB308", "#9333EA", "#F97316", "#CA8A04"])  # R1 47k
    draw_ceramic_cap(ax, xy("h", 35), xy("h", 36), facecolor="#F97316")  # C3 1nF
    draw_wire(ax, xy("j", 36), xy("-R", 36), "#1E293B")
    draw_testpoint(ax, xy("j", 35))  # TP1 DET

    # Optional 3.5 mm Jack XS1 at rows 39..41 left (for 18 kHz smartphone aliasing test!)
    xs_box = patches.FancyBboxPatch(
        (COL_X["b"] - 0.5, -41.45), 2.1, 2.9,
        boxstyle="round,pad=0.03,rounding_size=0.16",
        facecolor="#334155", edgecolor="#0F172A", lw=1.3, zorder=6.4,
    )
    ax.add_patch(xs_box)
    ax.text(COL_X["c"], -40.0, "XS1\n3,5 мм", color="#FFFFFF", fontsize=7.2, fontweight="bold", ha="center", va="center", zorder=6.8)
    draw_wire(ax, xy("a", 41), xy("-L", 41), "#1E293B")

    # Coupling C4 (1 uF) + Anti-Aliasing R4 (4.7 kOhm) + Bias R2/R3 (100k/100k) + C5 (10 nF) -> ADC0 (10i, TP2 at 10j)
    draw_ceramic_cap(ax, xy("i", 35), xy("i", 32), facecolor="#38BDF8")  # C4 1 uF
    draw_axial_part(ax, xy("g", 32), xy("g", 29), "#FDE68A", bands=["#EAB308", "#9333EA", "#DC2626", "#CA8A04"])  # R4 4.7k
    draw_axial_part(ax, xy("h", 29), xy("+R", 28), "#FDE68A", bands=["#92400E", "#0F172A", "#EAB308", "#CA8A04"])  # R2 100k -> +3.3V
    draw_axial_part(ax, xy("i", 29), xy("-R", 30), "#FDE68A", bands=["#92400E", "#0F172A", "#EAB308", "#CA8A04"])  # R3 100k -> GND
    draw_ceramic_cap(ax, xy("f", 29), xy("f", 27), facecolor="#A855F7")  # C5 10 nF anti-aliasing
    draw_wire(ax, xy("j", 27), xy("-R", 27), "#1E293B")
    draw_wire(ax, xy("j", 29), xy("i", 10), "#EAB308", bend_x=0.65, zorder=5.6)  # Biased audio -> GP26/ADC0!
    draw_testpoint(ax, xy("j", 10))  # TP2 (+1.65 V / ADC0)

    # PWM Audio Output from GP15 (c20): blue/white wire 20b -> 42f, R5 (1k) 42g -> 44g, C7 (10nF) 44h -> 45h (-R45), TP3 at 44j, C8 (1uF) 44i -> 47i
    draw_wire(ax, xy("b", 20), xy("f", 42), "#0284C7", bend_x=0.55, zorder=5.4)
    draw_axial_part(ax, xy("g", 42), xy("g", 44), "#FDE68A", bands=["#92400E", "#0F172A", "#DC2626", "#CA8A04"])  # R5 1k
    draw_ceramic_cap(ax, xy("h", 44), xy("h", 45), facecolor="#A855F7")  # C7 10 nF
    draw_wire(ax, xy("j", 45), xy("-R", 44), "#1E293B")
    draw_testpoint(ax, xy("j", 44))  # TP3 PWM_AF
    draw_ceramic_cap(ax, xy("i", 44), xy("i", 47), facecolor="#38BDF8")  # C8 1 uF

    # U2 PAM8403 in 47g(L), 48g(AGND), 49g(R) + Speaker BA1 (8 Ohm)
    pam = patches.FancyBboxPatch(
        (COL_X["g"] - 0.42, -50.05), 1.95, 3.65,
        boxstyle="round,pad=0.02,rounding_size=0.14",
        facecolor="#15803D", edgecolor="#052E16", lw=1.3, zorder=6.3,
    )
    ax.add_patch(pam)
    for r_pin, lbl in [(47, "L"), (48, "⊥"), (49, "R")]:
        ax.scatter([COL_X["g"]], [-r_pin], s=24, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.0, zorder=6.8)
        ax.text(COL_X["g"] + 0.35, -r_pin, lbl, color="#FFFFFF", fontsize=7.4, fontweight="bold", va="center", zorder=6.9)
    ax.text(COL_X["g"] + 0.55, -49.68, "U2", color="#FEF08A", fontsize=8.0, fontweight="bold", ha="center", va="center", zorder=6.9)
    draw_wire(ax, xy("f", 48), xy("-R", 48), "#1E293B", bend=0.12)
    draw_wire(ax, xy("f", 49), xy("-R", 49), "#1E293B", bend=-0.08)
    # Power U2 from +L(50) via bottom bridge -> keep +R strictly +3.3V!
    draw_wire(ax, xy("+L", 51), (COL_X["g"] + 1.25, -46.6), "#DC2626", bend=-0.32, zorder=5.1)
    draw_wire(ax, (COL_X["g"] + 1.25, -49.85), xy("-R", 51), "#1E293B")

    spk_x, spk_y = 18.0, -48.2
    ax.add_patch(patches.Circle((spk_x, spk_y), 1.38, facecolor="#334155", edgecolor="#0F172A", lw=1.6, zorder=6.0))
    ax.add_patch(patches.Circle((spk_x, spk_y), 1.05, facecolor="#1E293B", edgecolor="#94A3B8", lw=0.9, zorder=6.2))
    ax.add_patch(patches.Circle((spk_x, spk_y), 0.38, facecolor="#475569", edgecolor="#CBD5E1", lw=0.9, zorder=6.4))
    draw_wire(ax, (COL_X["g"] + 1.45, -47.8), (spk_x - 1.32, spk_y + 0.35), "#DC2626", bend=0.12)
    draw_wire(ax, (COL_X["g"] + 1.45, -48.6), (spk_x - 1.32, spk_y - 0.35), "#1E293B", bend=-0.12)
    ax.text(spk_x, spk_y - 1.75, "BA1: Динамік 8 Ом\n(кручена пара ≥15 см)", ha="center", va="top", fontsize=8.0, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.25", fc="#F8FAFC", ec="#94A3B8", lw=1.0))

    # Clean outer-margin callouts (left x = -4.3, right x = 15.3)
    callout(ax, (COL_X["c"] - 0.3, -11.0), (-4.3, -11.0), "U1: Pico 2 WH (c1–c20, h1–h20)")
    callout(ax, xy("b", 20), (-4.3, -18.5), "GP15 [20] → вихід ШІМ-звуку", fc="#E0F2FE", ec="#0284C7")
    callout(ax, (-0.8, -21.0), (-4.3, -21.0), "VD2 (BAT41 → VSYS [39])")
    callout(ax, (-0.8, -23.0), (-4.3, -23.4), "HL1 зелений + R6 (пік ≥ 8)")
    callout(ax, (-0.8, -26.0), (-4.3, -26.0), "HL2 жовтий + R7 (пік ≥ 32)")
    callout(ax, (-0.8, -29.0), (-4.3, -28.8), "HL3 червоний + R8 (пік ≥ 64)")
    callout(ax, xy("-L", 32), (-4.3, -31.0), "Перемички розриву шин BB-102!", fc="#FEF2F2", ec="#DC2626")
    callout(ax, (COL_X["b"], -35.5), (-4.3, -36.0), "C1 (47 пФ) + L1 (220 мкГн) + C2 (220 пФ)")
    callout(ax, (COL_X["b"], -40.0), (-4.3, -40.5), "XS1 (3,5 мм вхід тесту 18 кГц)", fc="#FEF9C3", ec="#EAB308")
    callout(ax, xy("+L", 46), (-4.3, -46.2), "C9 (100 мкФ) + C10 (100 нФ)")

    callout(ax, xy("+R", 5), (15.3, -5.0), "Шина +R = чисті +3,3 В [36]", fc="#DCFCE7", ec="#16A34A")
    callout(ax, xy("j", 10), (15.3, -10.0), "TP2: GP26/ADC0 (+1,65 В)", fc="#FEF9C3", ec="#EAB308")
    callout(ax, xy("+R", 26), (15.3, -24.5), "C6 (100 нФ на шині +3,3 В)")
    callout(ax, (COL_X["f"], -28.0), (15.3, -27.2), "C5 (10 нФ антиаліасинговий ФНЧ)")
    callout(ax, (COL_X["h"] + 1.0, -29.0), (15.3, -29.6), "R2, R3 (по 100 кОм, дільник +1,65 В)")
    callout(ax, (COL_X["g"], -30.5), (15.3, -32.0), "R4 (4,7 кОм) + C4 (1 мкФ)")
    callout(ax, xy("j", 35), (15.3, -35.0), "TP1 (DET) + VD1 (BAT41) + R1, C3", fc="#FEF9C3", ec="#EAB308")
    callout(ax, (COL_X["g"], -43.0), (15.3, -41.5), "R5 (1 кОм) + C7 (10 нФ, ФНЧ ШІМ)")
    callout(ax, xy("j", 44), (15.3, -44.0), "TP3 (ШІМ після ФНЧ) + C8 (1 мкФ)", fc="#FEF9C3", ec="#EAB308")
    callout(ax, (COL_X["g"] + 1.0, -47.2), (15.3, -46.4), "U2 (PAM8403, мостовий вихід)")

    ax.set_xlim(-11.6, 22.4)
    ax.set_ylim(-53.8, 1.6)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.2)
    out = IMG_DIR / "part2-lab2-adc-agc-breadboard.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


if __name__ == "__main__":
    build_radiocourse_lib()
    gen_fig1_modulation_nearfield()
    gen_fig2_adc_aliasing()
    gen_fig3_lab1_schematic()
    gen_fig4_lab1_breadboard()
    gen_fig5_lab2_schematic()
    gen_fig6_lab2_breadboard()
    print("=== ALL 6 PART 2 VISUALS GENERATED & ERC-VERIFIED ===")
