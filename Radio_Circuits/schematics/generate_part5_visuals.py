#!/usr/bin/env python3
"""Generate all 300-DPI technical figures, KiCad 10 schematics, and breadboard visuals for Part 5."""
from __future__ import annotations

import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from kicad_builder import KiCadSchematic, IMG_DIR, build_radiocourse_lib  # noqa: E402
from breadboard_kit import (  # noqa: E402
    COL_X,
    xy,
    draw_breadboard_base,
    draw_pico2w_board,
    draw_wire,
    draw_axial_part,
    draw_ceramic_cap,
    draw_electrolytic_cap,
    draw_led,
    draw_schottky,
    draw_testpoint,
    callout,
)
from generate_part4_visuals import (  # noqa: E402
    add_lora_node_block,
    draw_tactile_button,
    draw_e22_ravine_adapter,
    draw_e22_side_adapter,
)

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
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# FIGURE 3: KiCad 10 Schematic — Two-Node Zero-Trust Cryptographic Gateway
# ==============================================================================
def gen_fig3_crypto_nodes_schematic():
    sch = KiCadSchematic("part5-crypto-nodes-schematic", paper="A3")
    # Node A: Authenticated Sender + 3-Vector Security Injector (Valid / Tampered / Replay)
    add_lora_node_block(
        sch,
        tag="A",
        cy=66.04,
        u_pico_ref="U1",
        u_pico_val="Pico 2 WH — Вузол А (Шифрувальник + Тест атак)",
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
        pass_label="Зелений (AEAD TX)",
        fail_label="Жовтий (Тест атаки)",
        sb_label="СЕРІЯ 3 КАДРІВ (GP6)",
    )
    # Node B: Zero-Trust Verifier + Anti-Replay + Hardware ZEROIZE/EMCON + PAM8403
    add_lora_node_block(
        sch,
        tag="B",
        cy=152.40,
        u_pico_ref="U3",
        u_pico_val="Pico 2 WH — Вузол Б (Шлюз нульової довіри)",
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
        pass_label="Зелений (PASS)",
        fail_label="Червоний (REJECT/ZERO)",
        sb_label="ZEROIZE + EMCON (GP6)",
    )
    sch.export_and_verify("part5-crypto-nodes", "part5-crypto-nodes-schematic")


# ==============================================================================
# FIGURE 4: Breadboard — Node A (Crypto Sender & 3-Vector Security Tester on BB-801)
# ==============================================================================
def gen_fig4_node_a_crypto_bb801():
    fig, ax = plt.subplots(figsize=(14.2, 10.6), dpi=300)
    active = [
        (2, "R"), (3, "L"), (4, "L"), (5, "L"), (5, "R"), (8, "R"), (9, "L"),
        (12, "R"), (14, "R"), (15, "R"), (16, "R"), (17, "L"), (17, "R"),
        (18, "R"), (19, "L"), (19, "R"), (20, "R"),
        (23, "L"), (25, "L"), (27, "L"), (29, "L"),
    ]
    draw_breadboard_base(ax, 30, active, show_split_rail_jumpers=False)
    draw_pico2w_board(ax, top_row=1)

    draw_wire(ax, xy("-L", 2), xy("-R", 2), "#1E293B", bend=0.55)
    draw_wire(ax, xy("a", 3), xy("-L", 3), "#1E293B")
    draw_wire(ax, xy("i", 18), xy("-R", 17), "#1E293B")
    draw_wire(ax, xy("i", 5), xy("+R", 5), "#DC2626")
    draw_schottky(ax, xy("+L", 2), xy("a", 2))
    draw_wire(ax, xy("b", 2), xy("j", 2), "#DC2626", bend=0.65)
    draw_electrolytic_cap(ax, xy("+R", 27), xy("-R", 27))
    draw_ceramic_cap(ax, xy("+R", 29), xy("-R", 29), facecolor="#F59E0B")

    draw_wire(ax, xy("b", 4), xy("b", 23), "#16A34A", bend_x=-0.55)
    draw_axial_part(ax, xy("d", 23), xy("d", 25), body_color="#FDE68A")
    draw_led(ax, xy("b", 25), xy("-L", 25), "#22C55E")

    draw_wire(ax, xy("a", 5), xy("a", 27), "#EAB308", bend_x=-0.75)
    draw_axial_part(ax, xy("d", 27), xy("d", 29), body_color="#FDE68A")
    draw_led(ax, xy("b", 29), xy("-L", 29), "#FACC15")

    draw_tactile_button(ax, xy("c", 9), xy("-L", 9), label="SB1")

    draw_e22_side_adapter(ax, "U2", top_row=21)
    draw_wire(ax, xy("+R", 21), (15.4, -21.0), "#DC2626")
    draw_wire(ax, xy("-R", 22), (15.4, -21.8), "#1E293B")
    draw_wire(ax, xy("j", 19), (15.4, -22.6), "#FFFFFF", bend=-0.35)
    draw_wire(ax, xy("j", 17), (15.4, -23.4), "#2563EB", bend=-0.35)
    draw_wire(ax, xy("j", 16), (15.4, -24.2), "#16A34A", bend=-0.35)
    draw_wire(ax, xy("j", 20), (15.4, -25.0), "#EAB308", bend=-0.35)
    draw_wire(ax, xy("i", 15), (15.4, -25.8), "#A855F7", bend=-0.3)
    draw_wire(ax, xy("i", 14), (15.4, -26.6), "#EC4899", bend=-0.3)
    draw_wire(ax, xy("i", 12), (15.4, -27.4), "#94A3B8", bend=-0.3)
    draw_wire(ax, xy("b", 19), (15.4, -28.2), "#06B6D4", bend=-1.2)
    draw_wire(ax, xy("b", 17), (15.4, -29.0), "#F97316", bend=-1.4)

    callout(ax, xy("c", 9), (-8.6, -8.5),
            "Кнопка SB1 (GP6 → GND):\nпослідовно випромінює в ефір\n3 кадри перевірки безпеки:\n[1] чинний ChaCha20-Poly1305,\n[2] кадр із 1 пошкодженим бітом,\n[3] повтор (Replay) кадру №1!",
            fc="#EFF6FF", ec="#2563EB")
    callout(ax, xy("b", 25), (-8.6, -24.5),
            "HL1 (зелений, GP2): запечатано\nчинний конверт (TRNG + AEAD);\nHL2 (жовтий, GP3): інжекція\nконтрольної атаки в радіоефір",
            fc="#F0FDF4", ec="#16A34A")
    callout(ax, xy("+R", 27), (15.2, -5.5),
            "100% сумісність із Вузлом А\nчетвертої статті: жодного\nдроту перетикати не треба!\n(Шина +R = строго +3,30 В)",
            fc="#FFFBEB", ec="#D97706")

    ax.set_xlim(-14.2, 25.4)
    ax.set_ylim(-32.4, 2.2)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.3)
    out = IMG_DIR / "part5-node-a-crypto-bb801.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


# ==============================================================================
# FIGURE 5: Breadboard — Node B (Zero-Trust Verifier + ZEROIZE/EMCON on BB-102)
# ==============================================================================
def gen_fig5_node_b_crypto_bb102():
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

    draw_wire(ax, xy("-L", 2), xy("-R", 2), "#1E293B", bend=0.55)
    draw_wire(ax, xy("a", 3), xy("-L", 3), "#1E293B")
    draw_wire(ax, xy("i", 18), xy("-R", 18), "#1E293B")
    draw_wire(ax, xy("i", 5), xy("+R", 5), "#DC2626")
    draw_schottky(ax, xy("+L", 2), xy("a", 2))
    draw_wire(ax, xy("b", 2), xy("j", 2), "#DC2626", bend=0.65)

    draw_e22_ravine_adapter(ax, "U4", top_row=25)
    draw_wire(ax, xy("j", 25), xy("-R", 25), "#1E293B")
    draw_wire(ax, xy("d", 25), xy("+R", 24), "#DC2626", bend=0.55)
    draw_electrolytic_cap(ax, xy("+R", 35), xy("-R", 35))
    draw_ceramic_cap(ax, xy("+R", 37), xy("-R", 37), facecolor="#F59E0B")

    draw_wire(ax, xy("j", 19), xy("d", 26), "#FFFFFF", bend_x=-0.5)
    draw_wire(ax, xy("j", 17), xy("c", 27), "#2563EB", bend_x=-0.5)
    draw_wire(ax, xy("j", 16), xy("b", 28), "#16A34A", bend_x=-0.5)
    draw_wire(ax, xy("j", 20), xy("c", 29), "#EAB308", bend_x=-0.5)
    draw_wire(ax, xy("i", 15), xy("d", 30), "#A855F7", bend_x=-0.4)
    draw_wire(ax, xy("i", 14), xy("c", 31), "#EC4899", bend_x=-0.4)
    draw_wire(ax, xy("i", 12), xy("d", 32), "#94A3B8", bend_x=-0.4)
    draw_wire(ax, xy("b", 19), xy("b", 33), "#06B6D4", bend_x=-0.65)
    draw_wire(ax, xy("a", 17), xy("g", 33), "#F97316", bend=-0.9)

    for r_tp in [26, 27, 30, 31]:
        draw_testpoint(ax, xy("a", r_tp))

    draw_tactile_button(ax, xy("c", 9), xy("-L", 9), label="ZERO")
    draw_wire(ax, xy("b", 4), xy("b", 42), "#16A34A", bend_x=-0.7)
    draw_axial_part(ax, xy("d", 42), xy("d", 44), body_color="#FDE68A")
    draw_led(ax, xy("b", 44), xy("-L", 44), "#22C55E")

    draw_wire(ax, xy("a", 5), xy("a", 46), "#DC2626", bend_x=-0.9)
    draw_axial_part(ax, xy("d", 46), xy("d", 48), body_color="#FDE68A")
    draw_led(ax, xy("b", 48), xy("-L", 48), "#EF4444")

    draw_wire(ax, xy("c", 20), xy("f", 48), "#3B82F6", bend_x=0.4)
    draw_axial_part(ax, xy("g", 48), xy("g", 50), body_color="#FDE68A")
    draw_ceramic_cap(ax, xy("h", 50), xy("-R", 50), facecolor="#A855F7")
    draw_ceramic_cap(ax, xy("i", 50), xy("i", 52), facecolor="#38BDF8")

    pam = patches.FancyBboxPatch((15.2, -55.3), 4.3, 4.8, boxstyle="round,pad=0.08,rounding_size=0.22",
                                 facecolor="#15803D", edgecolor="#14532D", lw=1.4, zorder=6.0)
    ax.add_patch(pam)
    ax.text(17.35, -52.9, "U5 PAM8403\nУНЧ D-класу", color="#FFFFFF", fontsize=7.3, fontweight="bold", ha="center", va="center", zorder=6.3)
    spk = patches.Circle((17.5, -57.8), 1.55, facecolor="#334155", edgecolor="#0F172A", lw=1.5, zorder=6.0)
    ax.add_patch(spk)
    ax.add_patch(patches.Circle((17.5, -57.8), 0.60, facecolor="#0F172A", zorder=6.2))
    ax.text(20.1, -57.8, "BA1 8 Ом\n(звук тільки\nпісля PASS!)", color="#0F172A", fontsize=7.6, fontweight="bold", ha="left", va="center", zorder=6.3)
    draw_wire(ax, xy("j", 52), (15.2, -53.0), "#FFFFFF")
    draw_wire(ax, xy("+L", 52), (15.2, -51.5), "#DC2626", bend=-0.5)
    draw_wire(ax, xy("-R", 54), (15.2, -54.5), "#1E293B")
    draw_wire(ax, (17.0, -55.3), (16.8, -56.4), "#DC2626", bend_x=-0.2)
    draw_wire(ax, (17.8, -55.3), (18.2, -56.4), "#1E293B", bend_x=0.2)

    callout(ax, xy("c", 9), (-8.8, -8.5),
            "Аварійна кнопка SB2 ZEROIZE\n(GP6 → переривання IRQ):\nзатирає ключі сеансу в SRAM\nнулями за < 5 мкс і переводить\nSX1262 у радіомовчання EMCON!",
            fc="#FEF2F2", ec="#DC2626")
    callout(ax, xy("b", 44), (-8.8, -44.5),
            "HL3 (зелений, GP2): PASS —\nтег Poly1305 і лічильник свіжі!\nHL4 (червоний, GP3): REJECT —\nпідміна біта, повтор Replay\nабо активовано ZEROIZE!",
            fc="#F0FDF4", ec="#16A34A")
    callout(ax, (17.35, -50.5), (15.5, -42.0),
            "Голосовий тракт PAM8403\nрозблоковується ТІЛЬКИ\nпісля подвійного вердикту:\nPoly1305 OK + Anti-Replay OK",
            fc="#EFF6FF", ec="#2563EB")
    callout(ax, xy("a", 31), (-8.8, -28.0),
            "Щупи LogicTracer (26a..31a):\nCH1 → DIO1 (прийом пакета)\nCH2 → GP2/GP3 (час перевірки\nChaCha20-Poly1305 ~118 мкс!)",
            fc="#FDF4FF", ec="#A855F7")

    ax.set_xlim(-14.6, 25.0)
    ax.set_ylim(-60.2, 2.2)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.3)
    out = IMG_DIR / "part5-node-b-crypto-bb102.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    print(f"[OK] Saved {out}")


if __name__ == "__main__":
    build_radiocourse_lib()
    gen_fig1_zerotrust_pki()
    gen_fig2_aead_antireplay_rp2350()
    gen_fig3_crypto_nodes_schematic()
    gen_fig4_node_a_crypto_bb801()
    gen_fig5_node_b_crypto_bb102()
    print("[ALL PART 5 VISUALS GENERATED SUCCESSFULLY]")
