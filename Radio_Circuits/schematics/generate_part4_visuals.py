#!/usr/bin/env python3
"""Generate 300-DPI mathematical and protocol figures for Part 4:
  - Fig 1: part4-lora-chirp-airtime.png (Chirp spectrogram, FFT dechirp peak, Semtech airtime SF7..SF12, PTT vs Voice Mail)
  - Fig 2: part4-fidonet-codec2-framing.png (FidoNet Store-and-Forward MAN hierarchy & Codec2 750B framing)
"""
from math import ceil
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




if __name__ == "__main__":
    IMG_DIR.mkdir(parents=True, exist_ok=True)
    gen_fig1_lora_chirp_airtime()
    gen_fig2_fidonet_codec2_framing()
    print("=== ALL PART 4 LORA & CODEC2 FIGURES GENERATED ===")
