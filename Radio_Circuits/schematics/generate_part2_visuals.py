#!/usr/bin/env python3
"""Generate 300-DPI mathematical and DSP figures for Part 2:
  - Fig 1: part2-modulation-nearfield.png (CW, AM, FM & near-field 1/r^3 decay)
  - Fig 2: part2-adc-aliasing-nyquist.png (+1.65V ADC bias & 18 kHz -> 2 kHz aliasing)
"""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches

SCRIPT_DIR = Path(__file__).resolve().parent
IMG_DIR = SCRIPT_DIR.parent / "img"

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




if __name__ == "__main__":
    IMG_DIR.mkdir(parents=True, exist_ok=True)
    gen_fig1_modulation_nearfield()
    gen_fig2_adc_aliasing()
    print("=== ALL PART 2 DSP & MODULATION FIGURES GENERATED ===")
