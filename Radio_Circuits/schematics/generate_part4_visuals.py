#!/usr/bin/env python3
"""Generate all 5 300-DPI figures for Part 4 (LoRa CSS, FidoNet MAN, Codec2 & Two-Node SX1262 Link):
  - Fig 1: part4-lora-chirp-airtime.png (4 panels: Chirp spectrogram, FFT dechirp peak, Semtech airtime SF7..SF12, PTT vs Voice Mail)
  - Fig 2: part4-fidonet-codec2-framing.png (2 panels: FidoNet Store-and-Forward MAN hierarchy & Codec2 750B -> [255,255,255,161] framing)
  - Fig 3: part4-nodes-lora-schematic.png (KiCad 10 ERC-verified two-node schematic: Node A Sender + Node B Receiver with PAM8403)
  - Fig 4: part4-node-a-bb801-breadboard.png (Global BB-801 Node A Sender + E22-900M22S 2.54mm adapter + SMA 868 MHz whip)
  - Fig 5: part4-node-b-bb102-breadboard.png (Global BB-102 Node B Receiver + E22-900M22S in rows 25..36 + PAM8403 + LogicTracer taps)
"""

from math import ceil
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


def semtech_airtime_s(size_bytes: int, sf: int, bw_hz: float = 125_000.0, de: int | None = None, cr: int = 1) -> float:
    """Official Semtech SX1262 LoRa packet airtime formula (explicit header, CRC16 ON, 8-symbol preamble)."""
    if de is None:
        de = 1 if (bw_hz <= 125_000 and sf >= 11) else 0
    blocks = max(0, ceil((8 * size_bytes - 4 * sf + 28 + 16) / (4 * (sf - 2 * de))))
    symbols = 8 + blocks * (cr + 4)
    return (8.0 + 4.25 + symbols) * (2 ** sf) / bw_hz


# ==============================================================================
# FIGURE 1: LoRa CSS Chirp Physics, Dechirp FFT, Airtime & PTT vs Voice Mail
# ==============================================================================
def gen_fig1_lora_chirp_airtime():
    fig, axes = plt.subplots(2, 2, figsize=(13.6, 8.6), dpi=300)
    (ax_ch, ax_fft), (ax_sf, ax_ptt) = axes

    # Panel A: Up-chirp frequency sweep across BW = 125 kHz (SF7 vs SF9 vs shifted symbol)
    rng = np.random.default_rng(42)
    noise_bg = rng.normal(0.0, 1.0, (90, 180))
    ax_ch.imshow(noise_bg, extent=[0, 35, 0, 125], origin="lower", aspect="auto", cmap="Greys", alpha=0.22)
    # Short chirp SF7 (T = 1.024 ms, scaled x4 visually on left with exact ms callout) & long chirp SF12 (32.77 ms)
    t_sf10 = np.linspace(1.0, 9.2, 200)
    f_sf10 = 125.0 * (t_sf10 - 1.0) / 8.2
    ax_ch.plot(t_sf10, f_sf10, color="#2563EB", lw=3.0, label="Базовий чирп (SF10: T_симв = 8,19 мс)")
    # Shifted cyclic chirp (symbol value k = 1024/4 -> cyclic wrap at BW!)
    t_all = np.linspace(10.5, 33.5, 400)
    f_shift = np.mod(42.0 + 125.0 * (t_all - 10.5) / 23.0, 125.0)
    # Plot two segments cleanly without vertical wrap line artifact
    wrap_idx = np.where(np.diff(f_shift) < -50)[0][0]
    ax_ch.plot(t_all[:wrap_idx + 1], f_shift[:wrap_idx + 1], color="#DC2626", lw=3.0,
               label="Зсунутий чирп даних (SF12: T_симв = 32,77 мс)")
    ax_ch.plot(t_all[wrap_idx + 1:], f_shift[wrap_idx + 1:], color="#DC2626", lw=3.0)
    ax_ch.plot([t_all[wrap_idx], t_all[wrap_idx + 1]], [f_shift[wrap_idx], f_shift[wrap_idx + 1]],
               color="#DC2626", lw=1.4, ls=":")
    ax_ch.annotate("Циклічний перенос\nна нижній край смуги", xy=(t_all[wrap_idx], 62), xytext=(15.5, 22),
                   fontsize=8.0, color="#991B1B",
                   bbox=dict(boxstyle="round,pad=0.22", fc="#FEF2F2", ec="#DC2626"),
                   arrowprops=dict(arrowstyle="->", color="#DC2626", lw=1.2))
    ax_ch.set_xlabel("Час у каналі, мс", fontsize=9)
    ax_ch.set_ylabel("Зсув частоти в смузі Δf, кГц", fontsize=9)
    ax_ch.text(0.02, 0.93, "А. Лінійний чирп упоперек смуги 125 кГц", transform=ax_ch.transAxes,
               fontsize=9.6, fontweight="bold", color="#0F172A",
               bbox=dict(boxstyle="round,pad=0.22", fc="#F8FAFC", ec="#CBD5E1"))
    ax_ch.set_xlim(0, 35)
    ax_ch.set_ylim(0, 132)
    ax_ch.grid(True, alpha=0.3)
    ax_ch.legend(loc="lower right", fontsize=7.6, framealpha=0.94)

    # Panel B: Dechirp + FFT processing gain pulling signal from SNR = -15 dB
    bins = np.arange(0, 128)
    noise_floor = np.abs(rng.normal(0.18, 0.06, size=128))
    spectrum = noise_floor.copy()
    spectrum[74] = 1.00
    spectrum[73] = 0.28
    spectrum[75] = 0.26
    ax_fft.plot(bins, 20 * np.log10(np.maximum(noise_floor, 0.03)), color="#94A3B8", lw=1.2, label="Тепловий шум у смузі 125 кГц")
    ax_fft.plot(bins, 20 * np.log10(np.maximum(spectrum, 0.03)), color="#16A34A", lw=2.2, label="Після множення на опорний чирп і ШПФ")
    ax_fft.axhline(-9.5, color="#DC2626", lw=1.4, ls="--", label="Середній рівень сирого сигналу до згортки (−15 дБ SNR)")
    ax_fft.annotate("Стиснений пік символу k = 74\nвиринає на +15…20 дБ над шумом!", xy=(74, 0.0), xytext=(8.0, -3.2),
                    fontsize=8.1, fontweight="bold", color="#14532D",
                    bbox=dict(boxstyle="round,pad=0.25", fc="#F0FDF4", ec="#16A34A"),
                    arrowprops=dict(arrowstyle="->", color="#16A34A", lw=1.3))
    ax_fft.set_xlabel("Індекс частотного кошика ШПФ k (0…127 для SF7)", fontsize=9)
    ax_fft.set_ylabel("Відносний рівень спектра, дБ", fontsize=9)
    ax_fft.text(0.02, 0.93, "Б. Виграш обробки при демодуляції чирпу", transform=ax_fft.transAxes,
                fontsize=9.6, fontweight="bold", color="#0F172A",
                bbox=dict(boxstyle="round,pad=0.22", fc="#F8FAFC", ec="#CBD5E1"))
    ax_fft.set_xlim(0, 127)
    ax_fft.set_ylim(-32, 6)
    ax_fft.grid(True, alpha=0.3)
    ax_fft.legend(loc="lower left", fontsize=7.5, framealpha=0.94)

    # Panel C: Semtech SX1262 Airtime for 4-packet Voice Mail [255,255,255,161] across SF7..SF12 (BW=125 kHz)
    sfs = [7, 8, 9, 10, 11, 12]
    pkt_sizes = [255, 255, 255, 161]
    totals = [sum(semtech_airtime_s(n, sf, 125_000.0) for n in pkt_sizes) for sf in sfs]
    bars = ax_sf.bar([f"SF{sf}" for sf in sfs], totals, color=["#2563EB", "#2563EB", "#0284C7", "#0D9488", "#D97706", "#DC2626"], width=0.58)
    ax_sf.axhline(36.0, color="#991B1B", lw=1.8, ls="--", label="Ліміт 1 % Duty Cycle = 36 с за цілу годину!")
    for bar, val in zip(bars, totals):
        ax_sf.text(bar.get_x() + bar.get_width() / 2, val + 0.8, f"{val:.2f} с", ha="center", va="bottom",
                   fontsize=8.2, fontweight="bold", color="#0F172A")
    ax_sf.set_xlabel("Коефіцієнт розширення спектра (BW = 125 кГц, CR 4/5)", fontsize=9)
    ax_sf.set_ylabel("Сумарний час 4 пакетів у каналі, с", fontsize=9)
    ax_sf.text(0.02, 0.84, "В. Ціна чутливості: 5 с голосу (750 Б)", transform=ax_sf.transAxes,
               fontsize=9.6, fontweight="bold", color="#0F172A",
               bbox=dict(boxstyle="round,pad=0.22", fc="#F8FAFC", ec="#CBD5E1"))
    ax_sf.set_ylim(0, 41.5)
    ax_sf.grid(True, axis="y", alpha=0.3)
    ax_sf.legend(loc="upper left", fontsize=7.6, framealpha=0.94)

    # Panel D: Why live single-frame PTT (40 ms cadence) overflows LoRa vs 4-frame GFSK & Voice Mail
    modes = ["1 кадр (50 Б)\nLoRa SF7/125", "1 кадр (50 Б)\nLoRa SF7/250", "4 кадри (68 Б)\nLoRa SF7/250", "4 кадри (68 Б)\nGFSK 50 кбіт/с"]
    # Times normalized to audio duration generated (40 ms for 1 frame, 160 ms for 4 frames) -> channel occupancy %
    t_lo125 = semtech_airtime_s(50, 7, 125_000, de=0) * 1000.0   # 97.54 ms for 40 ms voice!
    t_lo250 = semtech_airtime_s(50, 7, 250_000, de=0) * 1000.0   # 48.77 ms for 40 ms voice!
    t_4lo250 = semtech_airtime_s(68, 7, 250_000, de=0) * 1000.0  # 61.57 ms for 160 ms voice
    t_4gfsk = ((8 + 4 + 68 + 2) * 8 / 50_000.0) * 1000.0         # ~13.12 ms for 160 ms voice
    occ_pct = [t_lo125 / 40.0 * 100, t_lo250 / 40.0 * 100, t_4lo250 / 160.0 * 100, t_4gfsk / 160.0 * 100]
    colors_d = ["#DC2626", "#EA580C", "#2563EB", "#16A34A"]
    b2 = ax_ptt.barh(modes, occ_pct, color=colors_d, height=0.52)
    ax_ptt.axvline(100.0, color="#991B1B", lw=2.0, ls="--", label="Межа реального часу 100 % (захлинання черги)")
    labels_ms = [f"{t_lo125:.1f} мс / 40 мс", f"{t_lo250:.1f} мс / 40 мс", f"{t_4lo250:.1f} мс / 160 мс", f"{t_4gfsk:.1f} мс / 160 мс"]
    for bar, pct, lms in zip(b2, occ_pct, labels_ms):
        ax_ptt.text(pct + 3.0, bar.get_y() + bar.get_height() / 2, f"{pct:.0f}% ({lms})",
                    va="center", ha="left", fontsize=7.9, fontweight="bold", color="#0F172A")
    ax_ptt.set_xlabel("Відношення ефірного часу пакета до тривалості мови, %", fontsize=9)
    ax_ptt.text(0.36, 0.90, "Г. Жива рація PTT: затримка пакета проти темпу мови", transform=ax_ptt.transAxes,
                fontsize=9.3, fontweight="bold", color="#0F172A",
                bbox=dict(boxstyle="round,pad=0.22", fc="#F8FAFC", ec="#CBD5E1"))
    ax_ptt.set_xlim(0, 315)
    ax_ptt.grid(True, axis="x", alpha=0.3)
    ax_ptt.legend(loc="lower right", fontsize=7.5, framealpha=0.94)

    fig.tight_layout(pad=1.1)
    out = IMG_DIR / "part4-lora-chirp-airtime.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# FIGURE 2: FidoNet MAN Store-and-Forward Topology & Codec2 Byte Framing
# ==============================================================================
def gen_fig2_fidonet_codec2_framing():
    fig, (ax_top, ax_bot) = plt.subplots(2, 1, figsize=(13.4, 8.2), dpi=300, gridspec_kw={"height_ratios": [1.08, 1.0]})

    # --- Panel A: FidoNet Store-and-Forward MAN Hierarchy vs Flooding ---
    ax_top.set_xlim(0, 100)
    ax_top.set_ylim(0, 44)
    ax_top.axis("off")

    def box(ax, x, y, w, h, title, sub, fc, ec, tc="#0F172A"):
        p = patches.FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.3,rounding_size=1.2",
                                   facecolor=fc, edgecolor=ec, lw=1.6, zorder=3)
        ax.add_patch(p)
        ax.text(x + w / 2, y + h * 0.64, title, ha="center", va="center", fontsize=8.8, fontweight="bold", color=tc, zorder=4)
        ax.text(x + w / 2, y + h * 0.28, sub, ha="center", va="center", fontsize=7.5, color="#334155", zorder=4)

    ax_top.text(1.0, 41.2, "А. Дисциплінована ієрархія міської мережі MAN за моделлю FidoNet (Store-and-Forward)",
                fontsize=10.2, fontweight="bold", color="#0F172A")

    # District A
    d_a = patches.FancyBboxPatch((1.5, 4.0), 34.0, 33.5, boxstyle="round,pad=0.3,rounding_size=1.5",
                                 facecolor="#F8FAFC", edgecolor="#94A3B8", ls="--", lw=1.2, zorder=1)
    ax_top.add_patch(d_a)
    ax_top.text(18.5, 35.3, "Район А (локальний радіосегмент)", ha="center", fontsize=8.4, fontweight="bold", color="#475569")
    box(ax_top, 3.2, 23.0, 13.5, 9.2, "Point A1", "Кінцевий вузол\n(не ретранслює!)", "#EFF6FF", "#2563EB")
    box(ax_top, 3.2, 7.5, 13.5, 9.2, "Point A2", "Кінцевий вузол\n(спить / вмикається)", "#EFF6FF", "#2563EB")
    box(ax_top, 20.5, 15.0, 13.8, 11.2, "Node A / BBS", "Районна скринька\nчерга листів у RAM/Flash", "#DCFCE7", "#16A34A")

    # City Hub + Gate
    box(ax_top, 41.0, 15.0, 17.5, 11.2, "City Hub", "Опорний вузол міста\nміжрайонна маршрутизація", "#FEF3C7", "#D97706")
    box(ax_top, 41.0, 1.8, 17.5, 8.2, "Gate (опційно)", "Міжміський шлюз\nпри блекауті ізолюється", "#F1F5F9", "#64748B")

    # District B
    d_b = patches.FancyBboxPatch((64.0, 4.0), 34.5, 33.5, boxstyle="round,pad=0.3,rounding_size=1.5",
                                 facecolor="#F8FAFC", edgecolor="#94A3B8", ls="--", lw=1.2, zorder=1)
    ax_top.add_patch(d_b)
    ax_top.text(81.2, 35.3, "Район Б (отримувач тимчасово офлайн)", ha="center", fontsize=8.4, fontweight="bold", color="#475569")
    box(ax_top, 65.5, 15.0, 13.8, 11.2, "Node Б / BBS", "Зберігає 4 фрагменти\nдо появи Point Б1", "#DCFCE7", "#16A34A")
    box(ax_top, 83.2, 23.0, 13.8, 9.2, "Point Б1", "Забирає пошту\nза розкладом / запитом", "#EFF6FF", "#2563EB")
    box(ax_top, 83.2, 7.5, 13.8, 9.2, "Point Б2", "Кінцевий вузол\nмовчить під час чужих сесій", "#EFF6FF", "#2563EB")

    # Arrows
    arrow_kw = dict(arrowstyle="<->,head_width=0.35", lw=1.8, color="#1D4ED8")
    ax_top.annotate("", xy=(20.3, 22.5), xytext=(16.9, 27.2), arrowprops=arrow_kw)
    ax_top.annotate("", xy=(20.3, 18.5), xytext=(16.9, 12.2), arrowprops=arrow_kw)
    ax_top.annotate("", xy=(40.8, 20.6), xytext=(34.5, 20.6), arrowprops=dict(arrowstyle="<->,head_width=0.4", lw=2.2, color="#15803D"))
    ax_top.annotate("", xy=(65.3, 20.6), xytext=(58.7, 20.6), arrowprops=dict(arrowstyle="<->,head_width=0.4", lw=2.2, color="#15803D"))
    ax_top.annotate("", xy=(83.0, 27.2), xytext=(79.5, 22.5), arrowprops=arrow_kw)
    ax_top.annotate("", xy=(83.0, 12.2), xytext=(79.5, 18.5), arrowprops=arrow_kw)
    ax_top.annotate("", xy=(49.75, 10.2), xytext=(49.75, 14.8), arrowprops=dict(arrowstyle="<->", lw=1.5, ls=":", color="#64748B"))

    # --- Panel B: 5-second Voice Phrase Compression & Packet Fragmentation ---
    ax_bot.set_xlim(0, 100)
    ax_bot.set_ylim(0, 40)
    ax_bot.axis("off")
    ax_bot.text(1.0, 37.2, "Б. Перетворення 5 секунд мовлення на 4 захищені радіопакети (у 106,7 раза компактніше за сирий PCM)",
                fontsize=10.2, fontweight="bold", color="#0F172A")

    # Stage 1: Raw PCM
    box(ax_bot, 1.2, 21.5, 20.0, 12.0, "Сирий звук PCM (5 с)", "8000 Гц × 16 біт = 128 кбіт/с\n80 000 байтів (~314 пакетів!)", "#FEE2E2", "#DC2626")
    ax_bot.text(25.4, 28.2, "Вокодер\nCodec2 1200", ha="center", va="bottom", fontsize=7.6, fontweight="bold", color="#1D4ED8")
    ax_bot.annotate("", xy=(29.4, 26.8), xytext=(21.5, 26.8), arrowprops=dict(arrowstyle="->,head_width=0.4", lw=2.2, color="#2563EB"))

    # Stage 2: Codec2 750 B
    box(ax_bot, 29.7, 21.5, 22.0, 12.0, "Потік Codec2 (1200 біт/с)", "125 кадрів × 40 мс × 48 біт\nРівно 750 байтів (150 Б/с)", "#DBEAFE", "#2563EB")
    ax_bot.text(57.2, 28.2, "Нарізка по\n211 Б даних", ha="center", va="bottom", fontsize=7.6, fontweight="bold", color="#15803D")
    ax_bot.annotate("", xy=(62.5, 26.8), xytext=(52.0, 26.8), arrowprops=dict(arrowstyle="->,head_width=0.4", lw=2.2, color="#16A34A"))

    # Stage 3: 4 PHY packets [255, 255, 255, 161]
    pkt_specs = [
        ("Пакет 1 (255 Б)", 44, 211, 27.5),
        ("Пакет 2 (255 Б)", 44, 211, 20.0),
        ("Пакет 3 (255 Б)", 44, 211, 12.5),
        ("Пакет 4 (161 Б — хвіст)", 44, 117, 5.0),
    ]
    for label_p, hdr_b, pay_b, yp in pkt_specs:
        w_hdr = 6.2
        w_pay = 24.0 * (pay_b / 211.0)
        ax_bot.add_patch(patches.Rectangle((63.0, yp), w_hdr, 5.4, facecolor="#FDE68A", edgecolor="#D97706", lw=1.3))
        ax_bot.add_patch(patches.Rectangle((63.0 + w_hdr, yp), w_pay, 5.4, facecolor="#BBF7D0" if pay_b == 211 else "#BAE6FD",
                                           edgecolor="#16A34A" if pay_b == 211 else "#0284C7", lw=1.3))
        ax_bot.text(63.0 + w_hdr / 2, yp + 2.7, "44 Б", ha="center", va="center", fontsize=7.4, fontweight="bold", color="#92400E")
        ax_bot.text(63.0 + w_hdr + w_pay / 2, yp + 2.7, f"{pay_b} Б голосу", ha="center", va="center", fontsize=7.6, fontweight="bold", color="#0F172A")
        ax_bot.text(63.0 + w_hdr + w_pay + 0.7, yp + 2.7, f"→ {hdr_b + pay_b} Б у SX1262", ha="left", va="center", fontsize=7.5, color="#334155")

    # Legend note on bottom-left (wider box + clean 2-line wrap so zero text spills outside!)
    ax_bot.add_patch(patches.FancyBboxPatch((1.2, 2.8), 58.5, 15.2, boxstyle="round,pad=0.3,rounding_size=1.0",
                                            facecolor="#FFFBEB", edgecolor="#F59E0B", lw=1.2))
    ax_bot.text(2.6, 15.2, "Будова кожного PHY-кадру (максимум буфера SX1262 = 255 Б):", fontsize=8.2, fontweight="bold", color="#92400E")
    ax_bot.text(2.6, 10.6, "• 44 Б конверта = 16 Б заголовка маршрутизації + 12 Б лічильника nonce\n  + 16 Б тегу автентичності Poly1305 (детально розкриємо у Частині 5)",
                fontsize=7.6, color="#334155", va="center")
    ax_bot.text(2.6, 5.2, "• 211 + 211 + 211 + 117 = 750 Б голосу; черга: [255, 255, 255, 161] Б",
                fontsize=7.7, fontweight="bold", color="#0F172A")

    fig.tight_layout(pad=0.9)
    out = IMG_DIR / "part4-fidonet-codec2-framing.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# Helper: Add one LoRa Node (Pico 2 WH + E22-900M22S + LEDs + Button + optional PAM8403)
# ==============================================================================
def add_lora_node_block(
    sch: KiCadSchematic,
    *,
    tag: str,
    cy: float,
    u_pico_ref: str,
    u_pico_val: str,
    u_lora_ref: str,
    vd_ref: str,
    hl_pass_ref: str,
    hl_fail_ref: str,
    r_pass_ref: str,
    r_fail_ref: str,
    sb_ref: str,
    c_bulk_ref: str,
    c_dec_ref: str,
    wa_ref: str,
    vcc_net: str,
    v33_net: str,
    gnd_net: str,
    include_audio: bool,
    add_pwr_flags: bool,
    pass_label: str = "Зелений (255 Б)",
    fail_label: str = "Жовтий (161 Б)",
    sb_label: str = "ПУСК (GP6)",
):
    """Place a complete, grid-exact Pico2_WH_LoRa + E22_900M22S_Adapter node centered vertically around `cy`."""
    # Horizontal layout on A3 (width 420 mm):
    # Left LEDs/Button: x = 45.72 .. 91.44
    # Pico2_WH_LoRa (w=40.64): center x = 119.38 -> Left pins at 96.52, Right pins at 142.24
    # E22_900M22S_Adapter (w=35.56): center x = 198.12, ey = cy - 2.54 -> Left pins at 177.80, Right pins at 218.44
    # Antenna + decoupling on right: x = 228.60 .. 264.16
    # Optional Audio PWM -> PAM8403 -> BA1 placed cleanly on right of Node B (x = 284.48 .. 386.08)!
    px = 119.38
    p_left = px - 22.86   # 96.52
    p_right = px + 22.86  # 142.24

    ex = 198.12
    ey = round(cy - 2.54, 2)
    e_left = ex - 20.32   # 177.80
    e_right = ex + 20.32  # 218.44

    sch.add_symbol("RadioCourse:Pico2_WH_LoRa", u_pico_ref, u_pico_val, px, cy,
                   ref_offset=(0, -20.32, 0), val_offset=(0, 20.32, 0), justify="center")
    sch.add_symbol("RadioCourse:E22_900M22S_Adapter", u_lora_ref, "E22-900M22S (SX1262)", ex, ey,
                   ref_offset=(0, -19.05, 0), val_offset=(0, 19.05, 0), justify="center")

    # 1. VSYS [39] at (96.52, cy - 15.24) <- VD1 BAT41 <- VCC (shifted left so +3V3 at 91.44 has generous breathing room!)
    y_vsys = round(cy - 15.24, 2)
    sch.add_wire(76.20, y_vsys, 81.28, y_vsys)
    sch.add_wire(81.28, y_vsys, p_left, y_vsys)
    if add_pwr_flags:
        sch.add_junction(81.28, y_vsys)
        sch.add_pwr_flag(81.28, y_vsys)
    sch.add_symbol("Device:D_Schottky", vd_ref, "BAT41", 72.39, y_vsys, angle=180,
                   ref_offset=(0, -4.45, 0), val_offset=(0, 4.45, 0), justify="center")
    sch.add_wire(63.50, y_vsys, 68.58, y_vsys)
    sch.add_wire(63.50, round(y_vsys - 5.08, 2), 63.50, y_vsys)
    sch.add_power(vcc_net, 63.50, round(y_vsys - 5.08, 2))
    if add_pwr_flags:
        sch.add_junction(63.50, y_vsys)
        sch.add_pwr_flag(63.50, y_vsys)

    # 2. 3V3 [36] at (96.52, cy - 10.16) -> v33_net
    y_3v3 = round(cy - 10.16, 2)
    sch.add_wire(91.44, y_3v3, p_left, y_3v3)
    sch.add_wire(91.44, round(y_3v3 - 2.54, 2), 91.44, y_3v3)
    sch.add_power(v33_net, 91.44, round(y_3v3 - 2.54, 2))

    # 3. GP15/PWM [20] at (96.52, cy - 2.54)
    y_pwm = round(cy - 2.54, 2)
    if include_audio:
        sch.add_wire(78.74, y_pwm, p_left, y_pwm)
        sch.add_label(f"PWM_AUDIO_{tag}", 78.74, y_pwm, angle=180)
    else:
        sch.add_no_connect(p_left, y_pwm)

    # 4. Fan out GP2/PASS [4], GP3/FAIL [5], GP6/ZEROIZE [9], and GND [38] to generous 12.70 mm vertical spacing!
    y_pass_pin = round(cy + 2.54, 2)
    y_fail_pin = round(cy + 7.62, 2)
    y_btn_pin = round(cy + 12.70, 2)
    y_gnd_pin = round(cy + 15.24, 2)

    y_row1 = y_pass_pin                  # cy + 2.54
    y_row2 = round(cy + 15.24, 2)        # 12.70 mm below HL1!
    y_row3 = round(cy + 27.94, 2)        # 12.70 mm below HL2!

    # Row 1 (HL_pass + R_pass straight at cy + 2.54)
    sch.add_wire(78.74, y_row1, p_left, y_row1)
    sch.add_symbol("Device:R", r_pass_ref, "330 Ом", 74.93, y_row1, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(58.42, y_row1, 71.12, y_row1)
    sch.add_symbol("Device:LED", hl_pass_ref, pass_label, 54.61, y_row1, angle=0,
                   ref_offset=(0, -4.45, 0), val_offset=(0, 4.45, 0), justify="center")
    sch.add_wire(38.10, y_row1, 50.80, y_row1)

    # Row 2 (GP3/FAIL jogs at x = 88.90 down to y_row2)
    sch.add_wire(88.90, y_fail_pin, p_left, y_fail_pin)
    sch.add_wire(88.90, y_fail_pin, 88.90, y_row2)
    sch.add_wire(78.74, y_row2, 88.90, y_row2)
    sch.add_symbol("Device:R", r_fail_ref, "330 Ом", 74.93, y_row2, angle=90,
                   ref_offset=(0, -3.81, 0), val_offset=(0, 3.81, 0), justify="center")
    sch.add_wire(58.42, y_row2, 71.12, y_row2)
    sch.add_symbol("Device:LED", hl_fail_ref, fail_label, 54.61, y_row2, angle=0,
                   ref_offset=(0, -4.45, 0), val_offset=(0, 4.45, 0), justify="center")
    sch.add_wire(38.10, y_row2, 50.80, y_row2)

    # Row 3 (GP6/ZEROIZE jogs at x = 83.82 down to y_row3 -> SW_Push centered at 63.50, pins 58.42 & 68.58)
    sch.add_wire(83.82, y_btn_pin, p_left, y_btn_pin)
    sch.add_wire(83.82, y_btn_pin, 83.82, y_row3)
    sch.add_wire(68.58, y_row3, 83.82, y_row3)
    sch.add_symbol("Switch:SW_Push", sb_ref, sb_label, 63.50, y_row3, angle=0,
                   ref_offset=(0, -4.45, 0), val_offset=(0, 4.45, 0), justify="center")
    sch.add_wire(38.10, y_row3, 58.42, y_row3)

    # 6. GND [38] at (96.52, cy + 15.24) drops straight down at x = 91.44 to GND symbol, while left GND bus is at x = 38.10
    sch.add_wire(91.44, y_gnd_pin, p_left, y_gnd_pin)
    sch.add_wire(91.44, y_gnd_pin, 91.44, round(y_gnd_pin + 7.62, 2))
    sch.add_power(gnd_net, 91.44, round(y_gnd_pin + 7.62, 2))

    sch.add_wire(38.10, y_row1, 38.10, y_row2)
    sch.add_junction(38.10, y_row2)
    sch.add_wire(38.10, y_row2, 38.10, y_row3)
    sch.add_junction(38.10, y_row3)
    sch.add_wire(38.10, y_row3, 38.10, round(y_row3 + 5.08, 2))
    sch.add_power(gnd_net, 38.10, round(y_row3 + 5.08, 2))
    if add_pwr_flags:
        sch.add_pwr_flag(38.10, round(y_row3 + 5.08, 2))

    # 7. Straight 8-wire SPI + Control bus between Pico2_WH_LoRa right (142.24) and E22 left (177.80)!
    bus_offsets_and_names = [
        (-10.16, f"SPI_NSS_{tag}"),
        (-7.62, f"SPI_SCK_{tag}"),
        (-5.08, f"SPI_MOSI_{tag}"),
        (-2.54, f"SPI_MISO_{tag}"),
        (2.54, f"LORA_BUSY_{tag}"),
        (5.08, f"LORA_DIO1_{tag}"),
        (7.62, None),
        (10.16, None),
    ]
    for dy, net_lbl in bus_offsets_and_names:
        yw = round(cy + dy, 2)
        sch.add_wire(p_right, yw, e_left, yw)
        if net_lbl and include_audio:
            # Add LogicTracer net labels on Node B bus!
            sch.add_label(net_lbl, 154.94, yw)

    # 8. TXEN: Pico right (142.24, cy + 12.70) routes cleanly below E22 box to E22 right (218.44, ey + 7.62 = cy + 5.08)
    y_txen_p = round(cy + 12.70, 2)
    y_under = round(ey + 22.86, 2)
    y_txen_e = round(ey + 7.62, 2)
    sch.add_wire(p_right, y_txen_p, 152.40, y_txen_p)
    sch.add_wire(152.40, y_txen_p, 152.40, y_under)
    sch.add_wire(152.40, y_under, 231.14, y_under)
    sch.add_wire(231.14, y_txen_e, 231.14, y_under)
    sch.add_wire(e_right, y_txen_e, 231.14, y_txen_e)

    # 9. E22 VCC [1] at (177.80, ey - 12.70 = cy - 15.24) fed from +3V3
    y_evcc = round(ey - 12.70, 2)
    sch.add_wire(167.64, y_evcc, e_left, y_evcc)
    sch.add_wire(167.64, round(y_evcc - 5.08, 2), 167.64, y_evcc)
    sch.add_power(v33_net, 167.64, round(y_evcc - 5.08, 2))
    if add_pwr_flags:
        # Mark +3V3 driven by Pico2_WH_LoRa 3V3 [36] power_out (no extra PWR_FLAG needed on +3V3!)
        pass

    # 10. E22 GND [11] at (218.44, ey + 12.70) -> GND
    y_egnd = round(ey + 12.70, 2)
    sch.add_wire(e_right, y_egnd, 223.52, y_egnd)
    sch.add_wire(223.52, y_egnd, 223.52, round(y_egnd + 5.08, 2))
    sch.add_power(gnd_net, 223.52, round(y_egnd + 5.08, 2))

    # 11. E22 ANT_SMA [12] at (218.44, ey - 10.16) -> Device:Antenna WA (Pin 1 is at cy_ant + 5.08!)
    y_ant = round(ey - 10.16, 2)
    sch.add_wire(e_right, y_ant, 238.76, y_ant)
    sch.add_wire(238.76, round(y_ant - 2.54, 2), 238.76, y_ant)
    sch.add_symbol("Device:Antenna", wa_ref, "SMA 868 МГц (2,15 dBi)", 238.76, round(y_ant - 7.62, 2),
                   ref_offset=(3.81, -2.54, 0), val_offset=(3.81, 0.0, 0), justify="left")

    # 12. Local +3V3 RF PA bulk decoupling bank (100 uF + 100 nF) at x = 259.08 and x = 274.32
    y_rail_top = round(cy - 7.62, 2)
    y_cap_c = round(y_rail_top + 6.35, 2)    # pins at y_rail_top + 2.54 and y_rail_top + 10.16!
    y_rail_bot = round(y_rail_top + 12.70, 2)
    sch.add_power(v33_net, 259.08, y_rail_top)
    sch.add_wire(259.08, y_rail_top, 259.08, round(y_rail_top + 2.54, 2))
    sch.add_wire(259.08, y_rail_top, 274.32, y_rail_top)
    sch.add_junction(259.08, y_rail_top)
    sch.add_wire(274.32, y_rail_top, 274.32, round(y_rail_top + 2.54, 2))
    sch.add_symbol("Device:C_Polarized", c_bulk_ref, "100 мкФ", 259.08, y_cap_c, angle=0,
                   ref_offset=(-3.81, -1.27, 0), val_offset=(-3.81, 1.27, 0), justify="right")
    sch.add_symbol("Device:C", c_dec_ref, "100 нФ", 274.32, y_cap_c, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(259.08, round(y_rail_top + 10.16, 2), 259.08, y_rail_bot)
    sch.add_wire(274.32, round(y_rail_top + 10.16, 2), 274.32, y_rail_bot)
    sch.add_wire(259.08, y_rail_bot, 274.32, y_rail_bot)
    sch.add_junction(259.08, y_rail_bot)
    sch.add_wire(259.08, y_rail_bot, 259.08, round(y_rail_bot + 2.54, 2))
    sch.add_power(gnd_net, 259.08, round(y_rail_bot + 2.54, 2))

    # 13. Optional PWM Audio Output -> PAM8403 -> BA1 8 Ohm Speaker on right side (x = 304.80 .. 391.16)
    if include_audio:
        ya = cy
        sch.add_wire(299.72, ya, 307.34, ya)
        sch.add_label(f"PWM_AUDIO_{tag}", 299.72, ya, angle=180)
        sch.add_symbol("Device:R", "R5", "1 кОм", 311.15, ya, angle=90,
                       ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
        sch.add_wire(314.96, ya, 322.58, ya)
        sch.add_wire(322.58, ya, 330.20, ya)
        sch.add_junction(322.58, ya)
        sch.add_wire(322.58, ya, 322.58, round(ya + 5.08, 2))
        sch.add_symbol("Device:C", "C5", "10 нФ", 322.58, round(ya + 8.89, 2), angle=0,
                       ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
        sch.add_wire(322.58, round(ya + 12.70, 2), 322.58, round(ya + 17.78, 2))
        sch.add_power(gnd_net, 322.58, round(ya + 17.78, 2))

        sch.add_symbol("Device:C", "C6", "1 мкФ", 334.01, ya, angle=90,
                       ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
        sch.add_wire(337.82, ya, 347.98, ya)

        # U5 PAM8403 (w=20.32 -> half+2.54 = 12.70) centered at (360.68, ya): Left at 347.98, Right at 373.38
        sch.add_symbol("RadioCourse:PAM8403", "U5", "PAM8403", 360.68, ya,
                       ref_offset=(0, -11.43, 0), val_offset=(0, 11.43, 0), justify="center")
        sch.add_wire(342.90, round(ya - 5.08, 2), 347.98, round(ya - 5.08, 2))
        sch.add_wire(342.90, round(ya - 10.16, 2), 342.90, round(ya - 5.08, 2))
        sch.add_power(vcc_net, 342.90, round(ya - 10.16, 2))
        sch.add_wire(342.90, round(ya + 5.08, 2), 347.98, round(ya + 5.08, 2))
        sch.add_wire(342.90, round(ya + 5.08, 2), 342.90, round(ya + 10.16, 2))
        sch.add_power(gnd_net, 342.90, round(ya + 10.16, 2))

        # Speaker BA1 at (386.08, ya - 2.54): pins at (381.00, ya - 2.54) and (381.00, ya)
        sch.add_wire(373.38, round(ya - 2.54, 2), 381.00, round(ya - 2.54, 2))
        sch.add_wire(373.38, round(ya + 2.54, 2), 378.46, round(ya + 2.54, 2))
        sch.add_wire(378.46, ya, 378.46, round(ya + 2.54, 2))
        sch.add_wire(378.46, ya, 381.00, ya)
        sch.add_symbol("Device:Speaker", "BA1", "8 Ом, 0,5 Вт", 386.08, round(ya - 2.54, 2),
                       ref_offset=(3.81, -2.54, 0), val_offset=(3.81, 2.54, 0), justify="left")


def gen_fig3_nodes_schematic():
    sch = KiCadSchematic("part4-nodes-lora-schematic", paper="A3")
    # Node A (Sender on BB-801) at top half: cy = 66.04 (26 * 2.54)
    add_lora_node_block(
        sch,
        tag="A",
        cy=66.04,
        u_pico_ref="U1",
        u_pico_val="Pico 2 WH — Вузол А (Відправник)",
        u_lora_ref="U2",
        vd_ref="VD1",
        hl_pass_ref="HL1",
        hl_fail_ref="HL2",
        r_pass_ref="R1",
        r_fail_ref="R2",
        sb_ref="SB1",
        c_bulk_ref="C1",
        c_dec_ref="C2",
        wa_ref="WA1",
        vcc_net="VCC",
        v33_net="+3V3",
        gnd_net="GND1",
        include_audio=False,
        add_pwr_flags=True,
        pass_label="Зелений (255 Б)",
        fail_label="Жовтий (161 Б)",
        sb_label="НАДІСЛАТИ (GP6)",
    )
    # Node B (Receiver + PAM8403 Speaker on BB-102) at bottom half: cy = 152.40 (60 * 2.54)
    add_lora_node_block(
        sch,
        tag="B",
        cy=152.40,
        u_pico_ref="U3",
        u_pico_val="Pico 2 WH — Вузол Б (Отримувач)",
        u_lora_ref="U4",
        vd_ref="VD2",
        hl_pass_ref="HL3",
        hl_fail_ref="HL4",
        r_pass_ref="R3",
        r_fail_ref="R4",
        sb_ref="SB2",
        c_bulk_ref="C3",
        c_dec_ref="C4",
        wa_ref="WA2",
        vcc_net="VDD",
        v33_net="+3.3V",
        gnd_net="GND2",
        include_audio=True,
        add_pwr_flags=True,
        pass_label="Зелений (CRC OK)",
        fail_label="Червоний (Хвіст/CRC)",
        sb_label="ПОВТОР (GP6)",
    )
    sch.export_and_verify("part4-nodes", "part4-nodes-lora-schematic")


# ==============================================================================
# Breadboard Helpers for Ebyte E22-900M22S (SX1262) + SMA 868 MHz + Tactile Button
# ==============================================================================
def draw_tactile_button(ax, p1, p2, label: str = "SB1", zorder: float = 6.4):
    x1, y1 = p1
    x2, y2 = p2
    ax.plot([x1, x2], [y1, y2], color="#64748B", lw=2.0, zorder=zorder)
    ax.scatter([x1, x2], [y1, y2], s=24, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.1, zorder=zorder + 0.1)
    xc, yc = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
    housing = patches.FancyBboxPatch((xc - 0.62, yc - 0.62), 1.24, 1.24,
                                     boxstyle="round,pad=0.02,rounding_size=0.18",
                                     facecolor="#E2E8F0", edgecolor="#0F172A", lw=1.3, zorder=zorder + 0.2)
    ax.add_patch(housing)
    plunger = patches.Circle((xc, yc), 0.40, facecolor="#DC2626", edgecolor="#0F172A", lw=1.1, zorder=zorder + 0.3)
    ax.add_patch(plunger)
    ax.text(xc, yc, label, fontsize=5.8, fontweight="bold", color="#FFFFFF", ha="center", va="center", zorder=zorder + 0.4)


def draw_e22_ravine_adapter(ax, ref: str, top_row: int = 25, zorder: float = 6.2):
    """Draw Ebyte E22-900M22S on 2.54mm SO28 breakout adapter straddling columns e..f (rows top_row .. top_row+8) + IPEX->SMA whip."""
    n_rows = 9
    y_top = -float(top_row) + 0.52
    y_bot = -float(top_row + n_rows - 1) - 0.52
    # Green adapter PCB straddling e..f
    pcb = patches.FancyBboxPatch((4.18, y_bot), 2.64, y_top - y_bot,
                                 boxstyle="round,pad=0.03,rounding_size=0.18",
                                 facecolor="#14532D", edgecolor="#052E16", lw=1.3, zorder=zorder)
    ax.add_patch(pcb)
    # Metallic shield can of Ebyte E22-900M22S
    can = patches.FancyBboxPatch((4.42, y_bot + 0.45), 2.16, (y_top - y_bot) - 0.90,
                                 boxstyle="round,pad=0.02,rounding_size=0.12",
                                 facecolor="#CBD5E1", edgecolor="#334155", lw=1.2, zorder=zorder + 0.2)
    ax.add_patch(can)
    yc = 0.5 * (y_top + y_bot)
    ax.text(5.50, yc, f"{ref} E22-900M22S\nSX1262 (868 МГц)", color="#0F172A",
            fontsize=6.9, fontweight="bold", ha="center", va="center", rotation=90, zorder=zorder + 0.3)
    for k in range(n_rows):
        r = top_row + k
        ax.plot([COL_X["e"], 4.22], [-r, -r], color="#EAB308", lw=2.2, zorder=zorder - 0.1)
        ax.plot([6.78, COL_X["f"]], [-r, -r], color="#EAB308", lw=2.2, zorder=zorder - 0.1)
        ax.scatter([COL_X["e"], COL_X["f"]], [-r, -r], s=22, facecolor="#FDE047", edgecolor="#0F172A", lw=0.9, zorder=zorder + 0.1)

    # IPEX1 U.FL gold snap connector + coax pigtail to SMA 868 MHz dipole whip on the right
    ipex_xy = (5.50, y_bot + 0.65)
    ax.add_patch(patches.Circle(ipex_xy, 0.26, facecolor="#FACC15", edgecolor="#854D0E", lw=1.1, zorder=zorder + 0.4))
    sma_x, sma_y = 16.4, yc + 0.5
    # Coaxial pigtail
    ax.plot([ipex_xy[0], 11.2, sma_x], [ipex_xy[1], y_bot - 0.4, sma_y], color="#B45309", lw=2.8, zorder=zorder + 0.35)
    # SMA brass nut + black 868 MHz whip antenna
    ax.add_patch(patches.Rectangle((sma_x - 0.35, sma_y - 0.35), 0.70, 0.70, facecolor="#EAB308", edgecolor="#713F12", lw=1.1, zorder=zorder + 0.5))
    whip = patches.FancyBboxPatch((sma_x - 0.24, sma_y + 0.35), 0.48, 6.2,
                                  boxstyle="round,pad=0.02,rounding_size=0.22",
                                  facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=zorder + 0.5)
    ax.add_patch(whip)
    ax.text(sma_x + 0.65, sma_y + 3.4, "Штатна антена\nSMA 868 МГц\n(2,15 dBi — завжди\nприкрутити ДО\nподачі живлення!)",
            fontsize=7.6, fontweight="bold", color="#991B1B",
            bbox=dict(boxstyle="round,pad=0.24", fc="#FEF2F2", ec="#DC2626", lw=1.1), ha="left", va="center", zorder=11)


def draw_e22_side_adapter(ax, ref: str, top_row: int = 21):
    """For compact 30-row BB-801 (where Pico occupies 1..20), place E22-900M22S 2.54mm adapter alongside right rail!"""
    y_top = -float(top_row) + 0.5
    y_bot = -float(top_row + 8) - 0.5
    pcb = patches.FancyBboxPatch((15.4, y_bot), 4.8, y_top - y_bot,
                                 boxstyle="round,pad=0.06,rounding_size=0.22",
                                 facecolor="#14532D", edgecolor="#052E16", lw=1.4, zorder=6.0)
    ax.add_patch(pcb)
    can = patches.FancyBboxPatch((15.85, y_bot + 0.55), 3.9, (y_top - y_bot) - 1.1,
                                 boxstyle="round,pad=0.03,rounding_size=0.14",
                                 facecolor="#CBD5E1", edgecolor="#334155", lw=1.2, zorder=6.2)
    ax.add_patch(can)
    yc = 0.5 * (y_top + y_bot)
    ax.text(17.8, yc, f"{ref}\nE22-900M22S\n(SX1262)\nна адаптері\n2,54 мм", color="#0F172A",
            fontsize=7.1, fontweight="bold", ha="center", va="center", zorder=6.4)
    # IPEX1 -> SMA 868 MHz whip above the adapter
    ax.add_patch(patches.Circle((19.5, y_top - 0.7), 0.28, facecolor="#FACC15", edgecolor="#854D0E", lw=1.1, zorder=6.5))
    ax.plot([19.5, 21.4], [y_top - 0.7, y_top + 0.8], color="#B45309", lw=2.8, zorder=6.4)
    ax.add_patch(patches.Rectangle((21.05, y_top + 0.8), 0.70, 0.70, facecolor="#EAB308", edgecolor="#713F12", lw=1.1, zorder=6.5))
    ax.add_patch(patches.FancyBboxPatch((21.16, y_top + 1.5), 0.48, 6.2,
                                        boxstyle="round,pad=0.02,rounding_size=0.22",
                                        facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=6.5))
    ax.text(21.4, y_top + 8.3, "WA1 SMA 868 МГц\n(прикрутити ДО живлення!)",
            fontsize=7.5, fontweight="bold", color="#991B1B", ha="center", va="bottom",
            bbox=dict(boxstyle="round,pad=0.22", fc="#FEF2F2", ec="#DC2626"), zorder=11)


# ==============================================================================
# FIGURE 4: Breadboard — Node A (Sender on Compact 30-row Global BB-801)
# ==============================================================================
def gen_fig4_node_a_bb801():
    fig, ax = plt.subplots(figsize=(14.2, 10.6), dpi=300)
    active = [
        (2, "R"), (3, "L"), (4, "L"), (5, "L"), (5, "R"), (8, "R"), (9, "L"),
        (12, "R"), (14, "R"), (15, "R"), (16, "R"), (17, "L"), (17, "R"),
        (18, "R"), (19, "L"), (19, "R"), (20, "R"),
        (23, "L"), (25, "L"), (27, "L"), (29, "L"),
    ]
    draw_breadboard_base(ax, 30, active, show_split_rail_jumpers=False)
    draw_pico2w_board(ax, top_row=1)

    # Power rails: -L / -R = GND; +R = clean +3.3V from 3V3(OUT) [36] (row 5h) with C1=100uF + C2=100nF!
    draw_wire(ax, xy("-L", 2), xy("-R", 2), "#1E293B", bend=0.55)
    draw_wire(ax, xy("a", 3), xy("-L", 3), "#1E293B")
    draw_wire(ax, xy("i", 18), xy("-R", 17), "#1E293B")
    draw_wire(ax, xy("i", 5), xy("+R", 5), "#DC2626")  # +3.30 V rail for SX1262 (NEVER 5V!)
    draw_schottky(ax, xy("+L", 2), xy("a", 2))
    draw_wire(ax, xy("b", 2), xy("j", 2), "#DC2626", bend=0.65)
    draw_electrolytic_cap(ax, xy("+R", 27), xy("-R", 27))
    draw_ceramic_cap(ax, xy("+R", 29), xy("-R", 29), facecolor="#F59E0B")

    # Left lower rows 23..29: HL1 Green (GP2, row 4), HL2 Yellow (GP3, row 5), SB1 Push-button (GP6, row 9)
    draw_wire(ax, xy("b", 4), xy("b", 23), "#16A34A", bend_x=-0.55)
    draw_axial_part(ax, xy("d", 23), xy("d", 25), body_color="#FDE68A")  # R1 330 Ohm
    draw_led(ax, xy("b", 25), xy("-L", 25), "#22C55E")                   # HL1 Green

    draw_wire(ax, xy("a", 5), xy("a", 27), "#EAB308", bend_x=-0.75)
    draw_axial_part(ax, xy("d", 27), xy("d", 29), body_color="#FDE68A")  # R2 330 Ohm
    draw_led(ax, xy("b", 29), xy("-L", 29), "#FACC15")                   # HL2 Yellow

    draw_tactile_button(ax, xy("c", 9), xy("-L", 9), label="SB1")

    # Right side: E22-900M22S on 2.54mm adapter (docked alongside rows 21..29)
    draw_e22_side_adapter(ax, "U2", top_row=21)
    # Power + SPI0 + Control wires from Pico 2 WH right side (rows 12..20) & left RXEN/TXEN (17, 19)
    draw_wire(ax, xy("+R", 21), (15.4, -21.0), "#DC2626")                 # VCC = +3.3V!
    draw_wire(ax, xy("-R", 22), (15.4, -21.8), "#1E293B")                 # GND
    draw_wire(ax, xy("j", 19), (15.4, -22.6), "#FFFFFF", bend=-0.35)      # GP17 NSS [22]
    draw_wire(ax, xy("j", 17), (15.4, -23.4), "#2563EB", bend=-0.35)      # GP18 SCK [24]
    draw_wire(ax, xy("j", 16), (15.4, -24.2), "#16A34A", bend=-0.35)      # GP19 MOSI [25]
    draw_wire(ax, xy("j", 20), (15.4, -25.0), "#EAB308", bend=-0.35)      # GP16 MISO [21]
    draw_wire(ax, xy("i", 15), (15.4, -25.8), "#A855F7", bend=-0.3)       # GP20 BUSY [26]
    draw_wire(ax, xy("i", 14), (15.4, -26.6), "#EC4899", bend=-0.3)       # GP21 DIO1 [27]
    draw_wire(ax, xy("i", 12), (15.4, -27.4), "#94A3B8", bend=-0.3)       # GP22 NRST [29]
    draw_wire(ax, xy("b", 19), (15.4, -28.2), "#06B6D4", bend=-1.2)       # GP14 RXEN [19]
    draw_wire(ax, xy("b", 17), (15.4, -29.0), "#F97316", bend=-1.4)       # GP13 TXEN [17]

    callout(ax, xy("c", 9), (-8.6, -9.0),
            "Кнопка SB1 (GP6 → GND):\nвідправляє 4 фрагменти\nголосу [255, 255, 255, 161] Б",
            fc="#EFF6FF", ec="#2563EB")
    callout(ax, xy("b", 25), (-8.6, -24.0),
            "HL1 (зелений, GP2): повний\nпакет 255 Б у повітрі;\nHL2 (жовтий, GP3): хвіст 161 Б",
            fc="#F0FDF4", ec="#16A34A")
    callout(ax, xy("+R", 27), (15.2, -5.5),
            "Шина +R = строго +3,30 В\nвід 3V3(OUT) [36] + буфер\n100 мкФ + 100 нФ для SX1262\n(5 В VBUS подавати ЗАБОРОНЕНО!)",
            fc="#FFFBEB", ec="#D97706")

    ax.set_xlim(-13.8, 25.4)
    ax.set_ylim(-32.4, 2.2)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.3)
    out = IMG_DIR / "part4-node-a-bb801-breadboard.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# FIGURE 5: Breadboard — Node B (Receiver on 63-row Global BB-102 + PAM8403 + LogicTracer)
# ==============================================================================
def gen_fig5_node_b_bb102():
    fig, ax = plt.subplots(figsize=(14.6, 15.6), dpi=300)
    active = [
        (2, "R"), (3, "L"), (4, "L"), (5, "L"), (5, "R"), (9, "L"),
        (12, "R"), (14, "R"), (15, "R"), (16, "R"), (17, "L"), (17, "R"),
        (18, "R"), (19, "L"), (19, "R"), (20, "L"), (20, "R"),
        (25, "L"), (25, "R"), (26, "L"), (27, "L"), (28, "L"), (29, "L"),
        (30, "L"), (31, "L"), (32, "L"), (33, "L"), (33, "R"),
        (42, "L"), (44, "L"), (46, "L"), (48, "L"),
        (48, "R"), (50, "R"), (52, "R"),
    ]
    draw_breadboard_base(ax, 58, active, show_split_rail_jumpers=True)
    draw_pico2w_board(ax, top_row=1)

    # Power & split-rail jumpers: -L/-R = GND; +L = 5V/Battery VCC for PAM8403; +R = clean +3.30V for E22-900M22S!
    draw_wire(ax, xy("-L", 2), xy("-R", 2), "#1E293B", bend=0.55)
    draw_wire(ax, xy("a", 3), xy("-L", 3), "#1E293B")
    draw_wire(ax, xy("i", 18), xy("-R", 18), "#1E293B")
    draw_wire(ax, xy("i", 5), xy("+R", 5), "#DC2626")  # +R = +3.30 V strictly!
    draw_schottky(ax, xy("+L", 2), xy("a", 2))
    draw_wire(ax, xy("b", 2), xy("j", 2), "#DC2626", bend=0.65)

    # U4 E22-900M22S on 2.54mm SO28 adapter straddling central ravine in rows 25..33!
    draw_e22_ravine_adapter(ax, "U4", top_row=25)
    # Left pins 25e..33e: 25=VCC(+3.3V), 26=NSS, 27=SCK, 28=MOSI, 29=MISO, 30=BUSY, 31=DIO1, 32=NRST, 33=RXEN
    # Right pins: 25f=GND, 33f=TXEN
    draw_wire(ax, xy("j", 25), xy("-R", 25), "#1E293B")                  # E22 GND
    draw_wire(ax, xy("d", 25), xy("+R", 24), "#DC2626", bend=0.55)       # E22 VCC -> +3.3V rail (+R)
    draw_electrolytic_cap(ax, xy("+R", 35), xy("-R", 35))                # C3 100 uF on +3.3V rail
    draw_ceramic_cap(ax, xy("+R", 37), xy("-R", 37), facecolor="#F59E0B")# C4 100 nF on +3.3V rail

    # SPI0 + Control jumpers from Pico 2 WH to E22 rows 26..33
    draw_wire(ax, xy("j", 19), xy("d", 26), "#FFFFFF", bend_x=-0.5)      # GP17 NSS -> 26d
    draw_wire(ax, xy("j", 17), xy("c", 27), "#2563EB", bend_x=-0.5)      # GP18 SCK -> 27c
    draw_wire(ax, xy("j", 16), xy("b", 28), "#16A34A", bend_x=-0.5)      # GP19 MOSI -> 28b
    draw_wire(ax, xy("j", 20), xy("c", 29), "#EAB308", bend_x=-0.5)      # GP16 MISO -> 29c
    draw_wire(ax, xy("i", 15), xy("d", 30), "#A855F7", bend_x=-0.4)      # GP20 BUSY -> 30d
    draw_wire(ax, xy("i", 14), xy("c", 31), "#EC4899", bend_x=-0.4)      # GP21 DIO1 -> 31c
    draw_wire(ax, xy("i", 12), xy("d", 32), "#94A3B8", bend_x=-0.4)      # GP22 NRST -> 32d
    draw_wire(ax, xy("b", 19), xy("b", 33), "#06B6D4", bend_x=-0.6)      # GP14 RXEN -> 33b
    draw_wire(ax, xy("a", 17), xy("g", 33), "#F97316", bend=-0.7)        # GP13 TXEN -> 33g

    # LogicTracer probe test points on rows 26a (NSS), 27a (SCK), 30a (BUSY), 31a (DIO1)
    for r_tp in [26, 27, 30, 31]:
        draw_testpoint(ax, xy("a", r_tp))

    # Status LEDs HL3 (Green GP2) & HL4 (Red GP3) + Button SB2 (GP6)
    draw_tactile_button(ax, xy("c", 9), xy("-L", 9), label="SB2")
    draw_wire(ax, xy("b", 4), xy("b", 42), "#16A34A", bend_x=-0.7)
    draw_axial_part(ax, xy("d", 42), xy("d", 44), body_color="#FDE68A")
    draw_led(ax, xy("b", 44), xy("-L", 44), "#22C55E")
    draw_wire(ax, xy("a", 5), xy("a", 46), "#DC2626", bend_x=-0.9)
    draw_axial_part(ax, xy("d", 46), xy("d", 48), body_color="#FDE68A")
    draw_led(ax, xy("b", 48), xy("-L", 48), "#EF4444")

    # Audio PWM output GP15 (row 20b) -> row 48f -> R5=1k (48g..50g) -> C5=10nF -> C6=1uF -> PAM8403 + 8 Ohm speaker
    draw_wire(ax, xy("c", 20), xy("f", 48), "#3B82F6", bend_x=0.4)
    draw_axial_part(ax, xy("g", 48), xy("g", 50), body_color="#FDE68A")  # R5 1 kOhm
    draw_ceramic_cap(ax, xy("h", 50), xy("-R", 50), facecolor="#A855F7") # C5 10 nF
    draw_ceramic_cap(ax, xy("i", 50), xy("i", 52), facecolor="#38BDF8")  # C6 1 uF
    # PAM8403 + BA1 Speaker on bottom-right
    pam = patches.FancyBboxPatch((15.2, -55.3), 4.3, 4.8, boxstyle="round,pad=0.08,rounding_size=0.22",
                                 facecolor="#15803D", edgecolor="#14532D", lw=1.4, zorder=6.0)
    ax.add_patch(pam)
    ax.text(17.35, -52.9, "U5 PAM8403\nУНЧ D-класу", color="#FFFFFF", fontsize=7.3, fontweight="bold", ha="center", va="center", zorder=6.3)
    spk = patches.Circle((17.5, -57.8), 1.55, facecolor="#334155", edgecolor="#0F172A", lw=1.5, zorder=6.0)
    ax.add_patch(spk)
    ax.add_patch(patches.Circle((17.5, -57.8), 0.60, facecolor="#0F172A", zorder=6.2))
    ax.text(20.1, -57.8, "BA1 8 Ом\n(відтворення\nзібраної фрази)", color="#0F172A", fontsize=7.6, fontweight="bold", ha="left", va="center", zorder=6.3)
    draw_wire(ax, xy("j", 52), (15.2, -53.0), "#FFFFFF")
    draw_wire(ax, xy("+L", 52), (15.2, -51.5), "#DC2626", bend=-0.5)
    draw_wire(ax, xy("-R", 54), (15.2, -54.5), "#1E293B")
    draw_wire(ax, (17.0, -55.3), (16.8, -56.4), "#DC2626", bend_x=-0.2)
    draw_wire(ax, (17.8, -55.3), (18.2, -56.4), "#1E293B", bend_x=0.2)

    callout(ax, xy("a", 27), (-8.8, -28.5),
            "Контрольні гнізда 26a..31a\nдля щупів третьої плати\nPico LogicTracer:\nNSS, SCK, BUSY, DIO1",
            fc="#EFF6FF", ec="#2563EB")
    callout(ax, xy("b", 44), (-8.8, -45.5),
            "HL3 (зелений, GP2): пакет CRC OK;\nHL4 (червоний, GP3): збій CRC /\nу Частині 5 — відмова Poly1305",
            fc="#F0FDF4", ec="#16A34A")
    callout(ax, xy("+R", 35), (15.2, -37.5),
            "Перемички розірваних шин\nрядків 30↔34 BB-102 +\nбуфер 100 мкФ + 100 нФ\nна шині +3,30 В модуля U4",
            fc="#FFFBEB", ec="#D97706")

    ax.set_xlim(-14.2, 24.8)
    ax.set_ylim(-60.2, 2.2)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.3)
    out = IMG_DIR / "part4-node-b-bb102-breadboard.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


if __name__ == "__main__":
    build_radiocourse_lib()
    gen_fig1_lora_chirp_airtime()
    gen_fig2_fidonet_codec2_framing()
    gen_fig3_nodes_schematic()
    gen_fig4_node_a_bb801()
    gen_fig5_node_b_bb102()
    print("=== ALL 5 PART 4 VISUALS GENERATED SUCCESSFULLY ===")
