#!/usr/bin/env python3
"""Generate 300-DPI mathematical and DSP figures for Part 3:
  - Fig 1: part3-ssb-superhet-mirror.png (AM vs SSB power, mixer downconversion, image channel, MCP602 response)
  - Fig 2: part3-iq-phasor-tayloe.png (Euler I/Q phasor rotation +5/-5 kHz & 2-switch vs 4-phase Tayloe timing)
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




if __name__ == "__main__":
    IMG_DIR.mkdir(parents=True, exist_ok=True)
    gen_fig1_ssb_superhet()
    gen_fig2_iq_phasor_tayloe()
    print("=== ALL PART 3 DSP & I/Q FIGURES GENERATED ===")
