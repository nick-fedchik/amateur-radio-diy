#!/usr/bin/env python3
"""Generate 300-DPI mathematical, cryptographic, and protocol figures for Part 5:
  - Fig 1: part5-zerotrust-pki-architecture.png (Ed25519 offline CA, X25519 ECDH, HKDF-SHA256)
  - Fig 2: part5-aead-frame-antireplay.png (ChaCha20-Poly1305 AEAD envelope, anti-replay window, ZEROIZE)
"""
from __future__ import annotations

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches

HERE = Path(__file__).resolve().parent
IMG_DIR = HERE.parent / "img"

plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def rbox(ax, x, y, w, h, title, body="", fc="#EFF6FF", ec="#2563EB", title_c="#0F172A", fs_t=8.6, fs_b=7.5):
    ax.add_patch(patches.FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.35,rounding_size=1.2",
                                        facecolor=fc, edgecolor=ec, lw=1.45))
    if body:
        ax.text(x + w / 2, y + h * 0.72, title, ha="center", va="center",
                fontsize=fs_t, fontweight="bold", color=title_c)
        ax.text(x + w / 2, y + h * 0.30, body, ha="center", va="center",
                fontsize=fs_b, color="#334155")
    else:
        ax.text(x + w / 2, y + h / 2, title, ha="center", va="center",
                fontsize=fs_t, fontweight="bold", color=title_c)


# ==============================================================================
# FIGURE 1: Zero-Trust PKI vs Shared PSK + "Blind Repeater" Store-and-Forward
# ==============================================================================
def gen_fig1_zerotrust_pki():
    fig, (ax_top, ax_bot) = plt.subplots(2, 1, figsize=(13.6, 8.8), dpi=300,
                                         gridspec_kw={"height_ratios": [1.0, 1.12]})
    fig.patch.set_facecolor("#FFFFFF")

    # ---- Panel A: Shared Group PSK Failure vs Offline Ed25519 + X25519 ----
    ax_top.set_xlim(0, 100)
    ax_top.set_ylim(0, 38)
    ax_top.axis("off")
    ax_top.set_title("А. Чому спільний канальний пароль (PSK) руйнує безпеку і як працює офлайновий допуск Ed25519 + X25519",
                     fontsize=10.6, fontweight="bold", pad=8)

    # Left card: PSK vulnerability
    ax_top.add_patch(patches.FancyBboxPatch((1.2, 2.5), 46.2, 32.5, boxstyle="round,pad=0.35,rounding_size=1.4",
                                            facecolor="#FEF2F2", edgecolor="#DC2626", lw=1.5))
    ax_top.text(24.3, 32.2, "Спільний ключ каналу PSK (типовий AQ==)", ha="center", va="center",
                fontsize=9.2, fontweight="bold", color="#991B1B")
    rbox(ax_top, 3.2, 18.8, 18.5, 10.2, "Усі вузли + репітери", "мають один і той самий\nсиметричний ключ K_group", "#FEE2E2", "#DC2626", "#7F1D1D", 8.1, 7.2)
    rbox(ax_top, 26.8, 18.8, 18.8, 10.2, "Втрачено 1 вузол", "зчитування K_group із флеш\nрозкриває ВСІ листи мережі!", "#FECACA", "#B91C1C", "#7F1D1D", 8.1, 7.2)
    ax_top.annotate("", xy=(26.4, 23.9), xytext=(22.0, 23.9), arrowprops=dict(arrowstyle="->,head_width=0.35", lw=2.0, color="#DC2626"))
    ax_top.text(24.3, 10.2, "• Репітер бачить відкритий вміст чужих приватних листів\n• Неможливо перевірити конкретного автора (будь-хто підробить відправника)\n• Неможливо відкликати один загублений вузол без перепрошивки всієї мережі",
                ha="center", va="center", fontsize=7.55, color="#450A0A")

    # Right card: Offline Zero-Trust PKI
    ax_top.add_patch(patches.FancyBboxPatch((50.6, 2.5), 48.2, 32.5, boxstyle="round,pad=0.35,rounding_size=1.4",
                                            facecolor="#F0FDF4", edgecolor="#16A34A", lw=1.5))
    ax_top.text(74.7, 32.2, "Нульова довіра: сертифікат Ed25519 + сеансовий ключ X25519", ha="center", va="center",
                fontsize=9.2, fontweight="bold", color="#14532D")
    rbox(ax_top, 52.4, 18.8, 20.5, 10.2, "Координатор (Hub CA)", "Офлайн підписує паспорт\nEd25519 (64 Б) + список CRL", "#DCFCE7", "#16A34A", "#14532D", 8.0, 7.1)
    rbox(ax_top, 76.2, 18.8, 20.8, 10.2, "Пара абонентів А ↔ Б", "Узгоджують власний K_AB\nчерез X25519 + HKDF-SHA256", "#DBEAFE", "#2563EB", "#1E3A8A", 8.0, 7.1)
    ax_top.annotate("", xy=(75.8, 23.9), xytext=(73.2, 23.9), arrowprops=dict(arrowstyle="->,head_width=0.35", lw=2.0, color="#16A34A"))
    ax_top.text(74.7, 10.2, "• Кожна пара вузлів має унікальний сеансовий ключ за напрямком (K_A→B ≠ K_B→A)\n• Компрометація репітера чи сусіднього вузла НЕ розкриває чуже листування\n• Загублений вузол блокується підписаним оновленням списку відкликань CRL",
                ha="center", va="center", fontsize=7.55, color="#052E16")

    # ---- Panel B: "Blind Postman" (Store-and-Forward BBS without Payload Key) ----
    ax_bot.set_xlim(0, 100)
    ax_bot.set_ylim(0, 42)
    ax_bot.axis("off")
    ax_bot.set_title("Б. Принцип «сліпого поштаря»: районний вузол BBS маршрутизує конверти, не маючи ключа вмісту",
                     fontsize=10.6, fontweight="bold", pad=8)

    # Sender Point A
    rbox(ax_bot, 1.5, 13.5, 25.0, 21.5, "Абонент А (Point 2:463/68.1)",
         "Має секрет sk_A та K_A→B\n1. Стискає голос у Codec2\n2. Запечатує ChaCha20-Poly1305\n3. Додає відкритий AAD (16 Б)\n   + монотонний Nonce (12 Б)",
         "#EFF6FF", "#2563EB", "#1E3A8A", 8.4, 7.35)

    # Blind Repeater Node / BBS
    rbox(ax_bot, 36.0, 13.5, 28.0, 21.5, "Районний репітер BBS («сліпий поштар»)",
         "НЕ МАЄ ключа K_A→B!\n1. Читає лише відкритий AAD (16 Б)\n2. Перевіряє квоту / груповий допуск\n3. Кладе запечатаний конверт у чергу\n   скриньки адресата Б до сеансу зв'язку",
         "#FFFBEB", "#D97706", "#92400E", 8.3, 7.3)

    # Receiver Point B
    rbox(ax_bot, 73.5, 13.5, 25.0, 21.5, "Адресат Б (Point 2:463/68.2)",
         "Має K_A→B та вікно Anti-Replay\n1. Перевіряє свіжість Nonce у вікні\n2. Звіряє тег Poly1305 (AAD + шифр)\n3. Розшифровує тільки при PASS\n4. Озвучує голос через PAM8403",
         "#F0FDF4", "#16A34A", "#14532D", 8.4, 7.35)

    ax_bot.annotate("", xy=(35.6, 24.5), xytext=(26.9, 24.5), arrowprops=dict(arrowstyle="->,head_width=0.4", lw=2.3, color="#2563EB"))
    ax_bot.text(31.25, 28.0, "LoRa 868 МГц\n255 Б AEAD", ha="center", va="center", fontsize=7.4, fontweight="bold", color="#1D4ED8")

    ax_bot.annotate("", xy=(73.1, 24.5), xytext=(64.4, 24.5), arrowprops=dict(arrowstyle="->,head_width=0.4", lw=2.3, color="#16A34A"))
    ax_bot.text(68.75, 28.0, "Видача з черги\nза запитом Б", ha="center", va="center", fontsize=7.4, fontweight="bold", color="#15803D")

    # Forward Secrecy note bar at bottom
    ax_bot.add_patch(patches.FancyBboxPatch((1.5, 2.0), 97.0, 8.6, boxstyle="round,pad=0.3,rounding_size=1.0",
                                            facecolor="#F8FAFC", edgecolor="#64748B", lw=1.2))
    ax_bot.text(50.0, 6.3,
                "Межа прямої секретності (Forward Secrecy): у живому діалозі А↔Б одноразові ефемерні ключі X25519 стираються після сеансу — минулий трафік захищений.\n"
                "Для асинхронної скриньки Store-and-Forward (коли Б спить у радіомовчанні) відправник шифрує на попередньо опублікований підписаний pre-key адресата Б з регулярною ротацією.",
                ha="center", va="center", fontsize=7.55, color="#1E293B")

    fig.tight_layout(pad=0.8)
    out = IMG_DIR / "part5-zerotrust-pki-blind-repeater.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# FIGURE 2: 255-B AEAD Frame Anatomy + 64-bit Anti-Replay Window + RP2350 Crypto Core
# ==============================================================================
def gen_fig2_aead_antireplay_rp2350():
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(13.6, 10.6), dpi=300,
                                        gridspec_kw={"height_ratios": [1.05, 1.0, 0.95]})
    fig.patch.set_facecolor("#FFFFFF")

    # ---- Panel A: Exact 255-Byte PHY Frame Layout (RFC 8439 ChaCha20-Poly1305) ----
    ax1.set_xlim(0, 265)
    ax1.set_ylim(0, 34)
    ax1.axis("off")
    ax1.set_title("А. Анатомія захищеного радіокадру 255 Б (профіль IETF ChaCha20-Poly1305, RFC 8439): 44 Б конверта + 211 Б шифротексту",
                  fontsize=10.3, fontweight="bold", pad=6)

    # Proportional byte segments scaled nicely so small fields are clearly readable
    segs = [
        ("AAD: маршрут\n8 Б [0..7]", 28, "#FEF3C7", "#D97706", "#78350F"),
        ("AAD: допуск черги\n8 Б [8..15]", 28, "#FDE68A", "#B45309", "#78350F"),
        ("Явний Nonce\n12 Б [16..27]", 34, "#E0E7FF", "#4F46E5", "#1E1B4B"),
        ("Шифротекст ChaCha20 (стиснений голос Codec2 або текст)\n1..211 Б [28..238] (82,75 % повного кадру)", 132, "#DCFCE7", "#16A34A", "#052E16"),
        ("Тег Poly1305\n16 Б [239..254]", 35, "#FCE7F3", "#DB2777", "#831843"),
    ]
    x_cur = 4.0
    for label, w_vis, fc, ec, tc in segs:
        ax1.add_patch(patches.Rectangle((x_cur, 14.5), w_vis, 13.0, facecolor=fc, edgecolor=ec, lw=1.5))
        ax1.text(x_cur + w_vis / 2, 21.0, label, ha="center", va="center", fontsize=7.6, fontweight="bold", color=tc)
        x_cur += w_vis

    # Brackets showing what is encrypted vs what is authenticated by Poly1305
    ax1.annotate("", xy=(4.0, 11.2), xytext=(60.0, 11.2), arrowprops=dict(arrowstyle="<->", lw=1.5, color="#B45309"))
    ax1.text(32.0, 7.6, "16 Б відкритого AAD (бачить репітер,\nзахищено від підробки тегом Poly1305)", ha="center", va="center", fontsize=7.4, color="#92400E")

    ax1.annotate("", xy=(94.0, 11.2), xytext=(226.0, 11.2), arrowprops=dict(arrowstyle="<->", lw=1.5, color="#15803D"))
    ax1.text(160.0, 7.6, "Зашифровано потоковим шифром ChaCha20\n(ключ 256 біт + Nonce 96 біт, нуль байтів доповнення)", ha="center", va="center", fontsize=7.4, color="#14532D")

    ax1.annotate("", xy=(4.0, 2.6), xytext=(261.0, 2.6), arrowprops=dict(arrowstyle="<->", lw=1.6, color="#BE185D"))
    ax1.text(132.5, 0.5, "Усі 255 Б охоплені одноразовим криптографічним кодом автентичності Poly1305 MAC (зміна хоча б 1 біта в AAD, Nonce, шифрі чи тезі → негайний REJECT)",
             ha="center", va="bottom", fontsize=7.45, fontweight="bold", color="#9D174D")

    # ---- Panel B: 64-Bit Sliding Anti-Replay Bitmap (RFC 6479 / WireGuard pattern) ----
    ax2.set_xlim(0, 100)
    ax2.set_ylim(0, 34)
    ax2.axis("off")
    ax2.set_title("Б. Захист від повторного відтворення в ефірі (Replay Attack): 64-бітне ковзне бітове вікно у пам'яті адресата",
                  fontsize=10.3, fontweight="bold", pad=6)

    # Left: Expired zone
    rbox(ax2, 1.5, 13.5, 22.0, 13.5, "Застарілі номери\nseq ≤ max_seq − 64",
         "Відхиляються миттєво\nза O(1) без шифрування", "#FEE2E2", "#DC2626", "#991B1B", 8.0, 7.2)

    # Center: 64-bit bitmap cells illustration
    ax2.add_patch(patches.FancyBboxPatch((25.5, 13.5), 48.0, 13.5, boxstyle="round,pad=0.3,rounding_size=1.0",
                                         facecolor="#EFF6FF", edgecolor="#2563EB", lw=1.5))
    ax2.text(49.5, 24.4, "Ковзне бітове вікно uint64_t bitmap: [max_seq − 63 ... max_seq]", ha="center", va="center",
             fontsize=8.1, fontweight="bold", color="#1E3A8A")
    bits_demo = [
        ("...41", 1), ("42", 1), ("43", 0), ("44", 1), ("45", 0), ("46", 1), ("47", 1), ("48 (max)", 1)
    ]
    bx = 27.2
    for lbl, val in bits_demo:
        w_c = 5.5 if "max" not in lbl else 7.2
        fc_c = "#BBF7D0" if val == 1 else "#FFFFFF"
        ec_c = "#16A34A" if val == 1 else "#64748B"
        ax2.add_patch(patches.Rectangle((bx, 15.2), w_c - 0.35, 6.4, facecolor=fc_c, edgecolor=ec_c, lw=1.2))
        ax2.text(bx + (w_c - 0.35) / 2, 19.3, f"біт={val}", ha="center", va="center", fontsize=7.0, fontweight="bold", color="#0F172A")
        ax2.text(bx + (w_c - 0.35) / 2, 16.5, f"#{lbl}", ha="center", va="center", fontsize=6.5, color="#334155")
        bx += w_c

    # Right: Future packet zone
    rbox(ax2, 75.5, 13.5, 23.0, 13.5, "Новіші пакети\nseq > max_seq",
         "Перевіряємо Poly1305;\nпри PASS зсуваємо вікно!", "#DCFCE7", "#16A34A", "#14532D", 8.0, 7.2)

    ax2.text(50.0, 6.2,
             "Золоте правило порядку перевірок: вікно bitmap оновлюється ТІЛЬКИ ПІСЛЯ успішної перевірки тегу Poly1305!\n"
             "Інакше зловмисник надіслав би фальшивий пакет із seq = 999999, зсунув би вікно вперед і заблокував усі справжні пакети абонента (DoS-атака).",
             ha="center", va="center", fontsize=7.6, color="#1E293B",
             bbox=dict(boxstyle="round,pad=0.32", fc="#FFFBEB", ec="#D97706", lw=1.15))

    # ---- Panel C: RP2350 Hardware Security Chain & Emergency ZEROIZE + EMCON ----
    ax3.set_xlim(0, 100)
    ax3.set_ylim(0, 30)
    ax3.axis("off")
    ax3.set_title("В. Апаратний ланцюжок ентропії мікроконтролера RP2350 та аварійне затирання ключів ZEROIZE + EMCON",
                  fontsize=10.3, fontweight="bold", pad=6)

    stages = [
        (1.5, 21.5, "Апаратний TRNG\n(0x400F0000)", "Тепловий джитер\nкільцевих осциляторів", "#EDE9FE", "#7C3AED", "#4C1D95"),
        (27.0, 21.5, "Прискорювач SHA-256\n(апаратне ядро RP2350)", "Криптографічне\nвідбілювання ентропії", "#DBEAFE", "#2563EB", "#1E3A8A"),
        (52.5, 22.5, "Ключі сеансу в SRAM\n(volatile uint8_t[32])", "НЕ записуються\nу зовнішню QSPI Flash!", "#DCFCE7", "#16A34A", "#14532D"),
        (79.0, 19.5, "Кнопка ZEROIZE (GP6)\n+ EMCON радіомовчання", "Затирання нулями + бар'єр\n+ SX1262 SetSleep(0x00)", "#FEE2E2", "#DC2626", "#991B1B"),
    ]
    for sx, sw, st, sb, fc, ec, tc in stages:
        rbox(ax3, sx, 6.0, sw, 18.5, st, sb, fc, ec, tc, 7.9, 7.1)
    for x_from, x_to in [(23.2, 26.6), (48.7, 52.1), (75.2, 78.6)]:
        ax3.annotate("", xy=(x_to, 15.2), xytext=(x_from, 15.2),
                     arrowprops=dict(arrowstyle="->,head_width=0.38", lw=2.1, color="#334155"))

    fig.tight_layout(pad=0.8)
    out = IMG_DIR / "part5-aead-frame-antireplay.png"
    IMG_DIR.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


if __name__ == "__main__":
    gen_fig1_zerotrust_pki()
    gen_fig2_aead_antireplay_rp2350()
    print("[ALL PART 5 PROTOCOL & CRYPTO FIGURES GENERATED SUCCESSFULLY]")
