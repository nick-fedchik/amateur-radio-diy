#!/usr/bin/env python3
"""Generate clean 300 DPI Global BB-801 (400-point) breadboard diagrams for Part 1 Labs 1 & 2."""

from pathlib import Path as FsPath
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import matplotlib.patheffects as patheffects
from matplotlib.path import Path
import numpy as np

IMG_DIR = FsPath(__file__).resolve().parent.parent / "img"

plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

# Column X coordinates (1 unit = 2.54 mm pitch)
COL_X = {
    "+L": -2.4,
    "-L": -1.4,
    "a": 0.4,
    "b": 1.4,
    "c": 2.4,
    "d": 3.4,
    "e": 4.4,
    "f": 6.4,
    "g": 7.4,
    "h": 8.4,
    "i": 9.4,
    "j": 10.4,
    "+R": 12.2,
    "-R": 13.2,
}

# Authentic Global BB-801 25-hole power rails: 5 clusters of 5 holes (rows 1-5, 7-11, 13-17, 19-23, 25-29)
RAIL_ROWS = [r for r in range(1, 30) if r % 6 != 0]  # 25 holes per rail * 4 rails = 100 holes


def xy(col: str, row: float) -> tuple[float, float]:
    return COL_X[col], -float(row)


def draw_bb801_base(ax, active_strips: list[tuple[int, str]]):
    # Outer plastic shell
    board = patches.FancyBboxPatch(
        (-3.35, -31.35),
        17.5,
        31.9,
        boxstyle="round,pad=0.25,rounding_size=0.45",
        facecolor="#F8FAFC",
        edgecolor="#94A3B8",
        linewidth=2.0,
        zorder=1,
    )
    ax.add_patch(board)

    # Central DIP ravine
    ravine = patches.Rectangle(
        (5.02, -30.8),
        0.76,
        30.6,
        facecolor="#E2E8F0",
        edgecolor="#CBD5E1",
        linewidth=0.8,
        zorder=1.5,
    )
    ax.add_patch(ravine)

    # Power rail color stripes
    for col, color in [("+L", "#DC2626"), ("-L", "#2563EB"), ("+R", "#DC2626"), ("-R", "#2563EB")]:
        x_line = COL_X[col] - 0.36 if col in ("+L", "+R") else COL_X[col] + 0.36
        ax.plot([x_line, x_line], [-0.7, -29.3], color=color, lw=1.6, alpha=0.85, zorder=2)
        sym = "+" if "+" in col else "−"
        ax.text(COL_X[col], 0.05, sym, ha="center", va="center", fontsize=11, fontweight="bold", color=color)
        ax.text(COL_X[col], -30.7, sym, ha="center", va="center", fontsize=11, fontweight="bold", color=color)

    # Column letters top & bottom
    for col in ["a", "b", "c", "d", "e", "f", "g", "h", "i", "j"]:
        ax.text(COL_X[col], 0.05, col, ha="center", va="center", fontsize=9.5, fontweight="bold", color="#334155")
        ax.text(COL_X[col], -30.7, col, ha="center", va="center", fontsize=9.5, fontweight="bold", color="#334155")

    # Highlight active 5-hole strips
    for row, half in active_strips:
        x0 = COL_X["a"] - 0.35 if half == "L" else COL_X["f"] - 0.35
        strip = patches.FancyBboxPatch(
            (x0, -row - 0.30),
            4.70,
            0.60,
            boxstyle="round,pad=0.02,rounding_size=0.18",
            facecolor="#DCFCE7",
            edgecolor="#86EFAC",
            linewidth=0.9,
            zorder=1.8,
        )
        ax.add_patch(strip)

    # Row numbers 1..30 (drawn above wires with crisp light halo so jumpers never obscure row labels)
    halo = [patheffects.withStroke(linewidth=2.6, foreground="#F8FAFC")]
    for r in range(1, 31):
        fw = "bold" if (r == 1 or r % 5 == 0) else "normal"
        col_txt = "#0F172A" if fw == "bold" else "#475569"
        ax.text(-0.35, -r, str(r), ha="right", va="center", fontsize=8.0, fontweight=fw, color=col_txt, zorder=10.5, path_effects=halo)
        ax.text(11.15, -r, str(r), ha="left", va="center", fontsize=8.0, fontweight=fw, color=col_txt, zorder=10.5, path_effects=halo)

    # Main 300 tie holes
    hx, hy = [], []
    for r in range(1, 31):
        for col in ["a", "b", "c", "d", "e", "f", "g", "h", "i", "j"]:
            hx.append(COL_X[col])
            hy.append(-r)
    ax.scatter(hx, hy, s=26, color="#334155", zorder=2.5)

    # Authentic 4 * 25 = 100 power rail holes (5x5 clusters)
    rx, ry = [], []
    for r in RAIL_ROWS:
        for col in ["+L", "-L", "+R", "-R"]:
            rx.append(COL_X[col])
            ry.append(-r)
    ax.scatter(rx, ry, s=26, color="#334155", zorder=2.5)


def draw_wire(ax, p1: tuple[float, float], p2: tuple[float, float], color: str, bend: float = 0.0, bend_x: float = 0.0, zorder: float = 5.0):
    x1, y1 = p1
    x2, y2 = p2
    if abs(bend) > 1e-4 or abs(bend_x) > 1e-4:
        xm = 0.5 * (x1 + x2) + bend_x
        ym = 0.5 * (y1 + y2) + bend
        verts = [(x1, y1), (xm, ym), (x2, y2)]
        codes = [Path.MOVETO, Path.CURVE3, Path.CURVE3]
        patch_bg = patches.PathPatch(Path(verts, codes), facecolor="none", edgecolor="#0F172A", lw=3.8, capstyle="round", zorder=zorder)
        patch_fg = patches.PathPatch(Path(verts, codes), facecolor="none", edgecolor=color, lw=2.4, capstyle="round", zorder=zorder + 0.1)
        ax.add_patch(patch_bg)
        ax.add_patch(patch_fg)
    else:
        ax.plot([x1, x2], [y1, y2], color="#0F172A", lw=3.8, solid_capstyle="round", zorder=zorder)
        ax.plot([x1, x2], [y1, y2], color=color, lw=2.4, solid_capstyle="round", zorder=zorder + 0.1)
    ax.scatter([x1, x2], [y1, y2], s=26, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.2, zorder=zorder + 0.2)


def draw_axial_part(ax, p1, p2, body_color: str, bands: list[str] | None = None, offset_x: float = 0.0):
    x1, y1 = p1
    x2, y2 = p2
    xc, yc = 0.5 * (x1 + x2) + offset_x, 0.5 * (y1 + y2)
    if abs(offset_x) > 1e-4:
        # Route bent leads cleanly into central ravine so intermediate column holes remain uncovered
        ax.plot([x1, xc, xc, x2], [y1, y1 - 0.35, y2 + 0.35, y2], color="#64748B", lw=1.8, solid_joinstyle="round", zorder=6.0)
    else:
        ax.plot([x1, x2], [y1, y2], color="#64748B", lw=1.8, zorder=6.0)
    ax.scatter([x1, x2], [y1, y2], s=26, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.2, zorder=6.1)
    vertical = abs(x1 - x2) < abs(y1 - y2)
    if vertical:
        w, h = 0.44, 0.92
        body = patches.FancyBboxPatch(
            (xc - w / 2, yc - h / 2), w, h,
            boxstyle="round,pad=0.02,rounding_size=0.14",
            facecolor=body_color, edgecolor="#1E293B", lw=1.2, zorder=6.5,
        )
        ax.add_patch(body)
        if bands:
            ys = np.linspace(yc + 0.26, yc - 0.26, len(bands))
            for yb, bc in zip(ys, bands):
                ax.plot([xc - w / 2 + 0.03, xc + w / 2 - 0.03], [yb, yb], color=bc, lw=2.1, zorder=6.7)
    else:
        w, h = 1.05, 0.42
        body = patches.FancyBboxPatch(
            (xc - w / 2, yc - h / 2), w, h,
            boxstyle="round,pad=0.02,rounding_size=0.10",
            facecolor=body_color, edgecolor="#1E293B", lw=1.2, zorder=6.5,
        )
        ax.add_patch(body)


def draw_ceramic_cap(ax, p1, p2, facecolor="#F97316"):
    x1, y1 = p1
    x2, y2 = p2
    ax.plot([x1, x2], [y1, y2], color="#64748B", lw=1.8, zorder=6.0)
    ax.scatter([x1, x2], [y1, y2], s=26, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.2, zorder=6.1)
    xc, yc = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
    body = patches.FancyBboxPatch(
        (xc - 0.20, yc - 0.34), 0.40, 0.68,
        boxstyle="round,pad=0.02,rounding_size=0.16",
        facecolor=facecolor, edgecolor="#1E293B", lw=1.1, zorder=6.5,
    )
    ax.add_patch(body)


def draw_schottky(ax, p_anode, p_cathode):
    x1, y1 = p_anode
    x2, y2 = p_cathode
    ax.plot([x1, x2], [y1, y2], color="#64748B", lw=1.8, zorder=6.0)
    ax.scatter([x1, x2], [y1, y2], s=26, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.2, zorder=6.1)
    xc, yc = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
    body = patches.FancyBboxPatch(
        (xc - 0.55, yc - 0.22), 1.10, 0.44,
        boxstyle="round,pad=0.01,rounding_size=0.08",
        facecolor="#38BDF8", edgecolor="#0F172A", lw=1.2, zorder=6.5,
    )
    ax.add_patch(body)
    # Cathode black band toward p_cathode (right)
    ax.add_patch(patches.Rectangle((xc + 0.28, yc - 0.22), 0.16, 0.44, facecolor="#0F172A", zorder=6.7))


def draw_testpoint(ax, p):
    x, y = p
    ax.scatter([x], [y], s=95, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.5, zorder=7.0)
    ax.scatter([x], [y], s=22, facecolor="#DC2626", zorder=7.2)


def callout(ax, target_xy, box_xy, text: str, fc="#F8FAFC", ec="#94A3B8", rad=0.0):
    conn = f"arc3,rad={rad}"
    ax.annotate(
        text,
        xy=target_xy,
        xytext=box_xy,
        fontsize=8.3,
        color="#0F172A",
        ha="left" if box_xy[0] > 5.4 else "right",
        va="center",
        bbox=dict(boxstyle="round,pad=0.30", fc=fc, ec=ec, lw=1.1),
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.1, connectionstyle=conn, shrinkA=2, shrinkB=4),
        zorder=12,
    )


def draw_common_parts(ax, is_lab2: bool):
    # Top bus bridges across row 1 (+L1->+R1) and row 2 (-L2->-R2) -- clear of SA1 in rows 3..5!
    draw_wire(ax, xy("+L", 1), xy("+R", 1), "#DC2626", bend=0.28, zorder=4.5)
    draw_wire(ax, xy("-L", 2), xy("-R", 2), "#1E293B", bend=-0.22, zorder=4.5)

    # External battery holder GB1 on far left
    bat = patches.FancyBboxPatch(
        (-10.2, -5.6), 2.5, 3.6,
        boxstyle="round,pad=0.08,rounding_size=0.22",
        facecolor="#1E293B", edgecolor="#0F172A", lw=1.5, zorder=5,
    )
    ax.add_patch(bat)
    for dy in [-2.8, -3.8, -4.8]:
        ax.add_patch(patches.FancyBboxPatch((-9.9, dy - 0.32), 1.9, 0.64, boxstyle="round,pad=0.02,rounding_size=0.1", facecolor="#38BDF8", edgecolor="#0284C7", lw=0.8, zorder=5.5))
    ax.text(-8.95, -6.15, "GB1: 3×AA / AAA\n(3,6–4,5 В)", ha="center", va="top", fontsize=8.3, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.26", fc="#F8FAFC", ec="#94A3B8", lw=1.0))

    # SA1 (KLS7-P8.5X8.5-1) in 3c/3e, 4c/4e, 5c/5e
    draw_wire(ax, (-7.7, -3.0), xy("a", 3), "#DC2626", bend=0.15)
    draw_wire(ax, (-7.7, -4.5), xy("-L", 3), "#1E293B", bend=-0.20)
    draw_wire(ax, xy("a", 4), xy("+L", 4), "#DC2626")

    sa_box = patches.FancyBboxPatch(
        (COL_X["c"] - 0.45, -5.45), 2.90, 2.90,
        boxstyle="round,pad=0.03,rounding_size=0.22",
        facecolor="#E2E8F0", edgecolor="#475569", lw=1.4, zorder=6.5,
    )
    ax.add_patch(sa_box)
    sa_btn = patches.FancyBboxPatch(
        (COL_X["d"] - 0.72, -4.72), 1.44, 1.44,
        boxstyle="round,pad=0.02,rounding_size=0.20",
        facecolor="#2563EB", edgecolor="#1E3A8A", lw=1.2, zorder=6.8,
    )
    ax.add_patch(sa_btn)
    ax.text(COL_X["d"], -4.0, "SA1", ha="center", va="center", color="#FFFFFF", fontsize=9.2, fontweight="bold", zorder=7.0)

    # Power LED indicator: R2 (1 kOhm) 4b -> 6b, HL1 6d(+) -> 7d(-), GND jumper 7a -> -L(7)
    draw_axial_part(ax, xy("b", 4), xy("b", 6), "#FDE68A", bands=["#92400E", "#0F172A", "#DC2626", "#CA8A04"])
    ax.plot([COL_X["d"], COL_X["d"]], [-6.0, -7.0], color="#64748B", lw=1.8, zorder=6.0)
    ax.scatter([COL_X["d"], COL_X["d"]], [-6.0, -7.0], s=26, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.2, zorder=6.1)
    led = patches.Circle((COL_X["d"], -6.5), 0.42, facecolor="#22C55E", edgecolor="#15803D", lw=1.3, zorder=6.8)
    ax.add_patch(led)
    ax.text(COL_X["d"] + 0.48, -5.95, "+", fontsize=8.5, fontweight="bold", color="#15803D", zorder=7.0)
    draw_wire(ax, xy("a", 7), xy("-L", 7), "#1E293B")

    # Right bus decoupling: C5 (100 uF) +R(5) -> -R(5), C6 (100 nF) +R(8) -> -R(9)
    ax.plot([COL_X["+R"], COL_X["-R"]], [-5.0, -5.0], color="#64748B", lw=1.8, zorder=6.0)
    ax.scatter([COL_X["+R"], COL_X["-R"]], [-5.0, -5.0], s=26, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.2, zorder=6.1)
    c5 = patches.Circle((0.5 * (COL_X["+R"] + COL_X["-R"]), -5.0), 0.48, facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=6.7)
    ax.add_patch(c5)
    c5_neg = patches.Wedge((0.5 * (COL_X["+R"] + COL_X["-R"]), -5.0), 0.48, -55, 55, facecolor="#CBD5E1", zorder=6.8)
    ax.add_patch(c5_neg)
    ax.text(0.5 * (COL_X["+R"] + COL_X["-R"]) - 0.16, -5.0, "+", color="#FFFFFF", ha="center", va="center", fontsize=8.5, fontweight="bold", zorder=6.9)
    draw_ceramic_cap(ax, xy("+R", 8), xy("-R", 9), facecolor="#F59E0B")

    # Antenna WA1 (green AF-200 wire per Series Memo §6.1) -> 8b, C1 (47 pF NP0) 8a -> 10a
    draw_wire(ax, (-8.95, -9.0), xy("b", 8), "#16A34A", bend=0.10)
    ax.text(-8.95, -8.65, "WA1: Антена\n(зелений дріт 3–5 м)", ha="center", va="bottom", fontsize=8.3, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.26", fc="#DCFCE7", ec="#16A34A", lw=1.1))
    draw_ceramic_cap(ax, xy("a", 8), xy("a", 10), facecolor="#F97316")

    # LC Tank: L1 (220 uH) 10b -> 11b, C2 (220 pF / 47 pF NP0) 10c -> 11c, GND jumper 11a -> -L(11)
    draw_axial_part(ax, xy("b", 10), xy("b", 11), "#A7F3D0", bands=["#DC2626", "#DC2626", "#92400E", "#94A3B8"])
    draw_ceramic_cap(ax, xy("c", 10), xy("c", 11), facecolor="#F97316")
    draw_wire(ax, xy("a", 11), xy("-L", 11), "#1E293B")

    # Detector: VD1 (BAT41) 10e -> 10f, R1 (47 kOhm) 10g -> 11g, C3 (1 nF NP0) 10h -> 11h, GND 11j -> -R(11)
    draw_schottky(ax, xy("e", 10), xy("f", 10))
    draw_axial_part(ax, xy("g", 10), xy("g", 11), "#FDE68A", bands=["#EAB308", "#9333EA", "#F97316", "#CA8A04"])
    draw_ceramic_cap(ax, xy("h", 10), xy("h", 11), facecolor="#F97316")
    draw_wire(ax, xy("j", 11), xy("-R", 11), "#1E293B")
    draw_testpoint(ax, xy("j", 10))  # TP1 DET (10j)

    # Coupling cap C4 (1 uF) 10i -> 13i, TP2 AF (13j)
    draw_ceramic_cap(ax, xy("i", 10), xy("i", 13), facecolor="#38BDF8")
    draw_testpoint(ax, xy("j", 13))  # TP2 AF (13j)

    # PAM8403 module U1: pins L(25i), AGND(26i), R(27i)
    pam = patches.FancyBboxPatch(
        (COL_X["i"] - 0.42, -28.05), 1.95, 3.65,
        boxstyle="round,pad=0.02,rounding_size=0.14",
        facecolor="#15803D", edgecolor="#052E16", lw=1.3, zorder=6.3,
    )
    ax.add_patch(pam)
    for r_pin, lbl in [(25, "L"), (26, "⊥"), (27, "R")]:
        ax.scatter([COL_X["i"]], [-r_pin], s=26, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.1, zorder=6.8)
        ax.text(COL_X["i"] + 0.32, -r_pin, lbl, color="#FFFFFF", fontsize=7.6, fontweight="bold", va="center", zorder=6.9)
    ax.text(COL_X["i"] + 0.52, -27.68, "U1", color="#FEF08A", fontsize=8.2, fontweight="bold", ha="center", va="center", zorder=6.9)
    # Tie unused R (27g) and AGND (26g) to -R
    draw_wire(ax, xy("g", 26), xy("-R", 25), "#1E293B", bend=0.10)
    draw_wire(ax, xy("g", 27), xy("-R", 27), "#1E293B", bend=-0.05)
    # Power leads on U1 module pads: +5V -> +R(23), PGND -> -R(29)
    draw_wire(ax, (COL_X["j"] + 0.25, -24.55), xy("+R", 23), "#DC2626", bend=0.08)
    draw_wire(ax, (COL_X["j"] + 0.25, -27.90), xy("-R", 29), "#1E293B", bend=-0.08)

    # Speaker BA1 on far right (with twisted-pair wires)
    spk_x, spk_y = 17.2, -26.2
    ax.add_patch(patches.Circle((spk_x, spk_y), 1.38, facecolor="#334155", edgecolor="#0F172A", lw=1.6, zorder=6.0))
    ax.add_patch(patches.Circle((spk_x, spk_y), 1.05, facecolor="#1E293B", edgecolor="#94A3B8", lw=0.9, zorder=6.2))
    ax.add_patch(patches.Circle((spk_x, spk_y), 0.38, facecolor="#475569", edgecolor="#CBD5E1", lw=0.9, zorder=6.4))
    draw_wire(ax, (COL_X["j"] + 0.45, -25.8), (spk_x - 1.32, spk_y + 0.35), "#DC2626", bend=0.12)
    draw_wire(ax, (COL_X["j"] + 0.45, -26.6), (spk_x - 1.32, spk_y - 0.35), "#1E293B", bend=-0.12)
    ax.text(spk_x, spk_y - 1.75, "BA1: Динамік 8 Ом\n(кручена пара ≥15 см)", ha="center", va="top", fontsize=8.2, fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.26", fc="#F8FAFC", ec="#94A3B8", lw=1.0))

    # Common outer-margin callouts (strictly outside -3.35 .. +14.15, zero crossed arrows!)
    # Left outer margin (x = -3.95)
    callout(ax, xy("b", 5), (-3.95, -5.6), "R2 (1 кОм)", rad=0.04)
    callout(ax, (4.95, -9.82), (-3.95, -7.4), "VD1 (BAT41, кільце→10f)", rad=-0.06)
    callout(ax, xy("a", 9.1), (-3.95, -9.8), "C1 (47 пФ NP0)")
    callout(ax, xy("b", 10.5), (-3.95, -11.3), "L1 (220 мкГн)")
    c2_lbl = "C2 (47 пФ NP0)" if is_lab2 else "C2 (220 пФ NP0)"
    callout(ax, xy("c", 10.7), (-3.95, -12.8), c2_lbl, rad=0.06)

    # Right outer margin (x = 14.8): R1 and C3 arc cleanly above row 10 so zero arrows cross!
    callout(ax, (COL_X["e"], -3.8), (14.8, -2.5), "SA1 (живлення)", rad=-0.08)
    callout(ax, (COL_X["+R"] + 0.5, -5.0), (14.8, -4.5), "C5 (100 мкФ)")
    callout(ax, (COL_X["d"] + 0.35, -6.5), (14.8, -6.4), "HL1 (індикатор)", rad=0.04)
    callout(ax, (COL_X["+R"] + 0.5, -8.5), (14.8, -8.0), "C6 (100 нФ)")
    callout(ax, (COL_X["g"], -10.05), (14.8, -9.5), "R1 (47 кОм)", rad=0.11)
    callout(ax, (COL_X["h"], -10.08), (14.8, -11.0), "C3 (1 нФ NP0)", rad=0.13)
    callout(ax, xy("j", 10), (14.8, -12.5), "TP1 DET (10j)", fc="#FEF9C3", ec="#EAB308")
    callout(ax, xy("i", 11.8), (14.8, -14.0), "C4 (1 мкФ)")
    callout(ax, xy("j", 13), (14.8, -15.5), "TP2 AF (13j)", fc="#FEF9C3", ec="#EAB308")
    callout(ax, (COL_X["j"] + 0.5, -25.2), (14.8, -22.2), "U1 (PAM8403)")


def generate_lab1():
    fig, ax = plt.subplots(figsize=(12.2, 11.8), dpi=300)
    strips = [
        (3, "L"), (4, "L"), (6, "L"), (7, "L"),
        (8, "L"), (10, "L"), (11, "L"),
        (10, "R"), (11, "R"), (13, "R"),
        (25, "R"), (26, "R"), (27, "R"),
    ]
    draw_bb801_base(ax, strips)
    draw_common_parts(ax, is_lab2=False)

    # Lab 1 direct AF jumper: 13f -> 25f (yellow analog wire curved over central ravine so f14..f24 remain open)
    draw_wire(ax, xy("f", 13), xy("f", 25), "#EAB308", bend_x=-0.95)
    callout(ax, (5.92, -19.0), (14.8, -19.0), "Жовтий провід AF (13f → 25f)", fc="#FEF9C3", ec="#EAB308")

    ax.set_xlim(-11.0, 19.9)
    ax.set_ylim(-31.7, 0.9)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.2)
    fig.savefig(IMG_DIR / "part1-lab1-static-breadboard.png", dpi=300)
    plt.close(fig)


def generate_lab2():
    fig, ax = plt.subplots(figsize=(12.2, 11.8), dpi=300)
    strips = [
        (3, "L"), (4, "L"), (6, "L"), (7, "L"),
        (8, "L"), (10, "L"), (11, "L"), (12, "L"), (13, "L"),
        (17, "L"), (19, "L"), (21, "L"),
        (10, "R"), (11, "R"), (13, "R"),
        (16, "R"), (18, "R"), (20, "R"),
        (25, "R"), (26, "R"), (27, "R"),
    ]
    draw_bb801_base(ax, strips)
    draw_common_parts(ax, is_lab2=True)

    # C7 (10 nF) 10d -> 12d (completely open column d!)
    draw_ceramic_cap(ax, xy("d", 10), xy("d", 12), facecolor="#A855F7")

    # TP3 CTRL in 12b
    draw_testpoint(ax, xy("b", 12))

    # VD2 (MV209 TO-92): Cathode (pin 2) = 12c, Anode (pin 1) = 13c, flat face pointing right (+x), GND jumper 13a -> -L(13)
    ax.plot([COL_X["c"], COL_X["c"]], [-12.0, -13.0], color="#64748B", lw=1.8, zorder=6.0)
    ax.scatter([COL_X["c"], COL_X["c"]], [-12.0, -13.0], s=26, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.2, zorder=6.1)
    to92 = patches.Wedge((COL_X["c"] + 0.14, -12.5), 0.56, 90, 270, facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=6.8)
    ax.add_patch(to92)
    ax.plot([COL_X["c"] + 0.14, COL_X["c"] + 0.14], [-11.94, -13.06], color="#38BDF8", lw=2.0, zorder=6.9)
    ax.text(COL_X["c"] - 0.14, -12.5, "VD2", color="#FFFFFF", fontsize=6.8, fontweight="bold", ha="center", va="center", zorder=7.0)
    draw_wire(ax, xy("a", 13), xy("-L", 13), "#1E293B")

    # R3 (100 kOhm) 12e -> 19e (offset slightly right over central ravine so 13e..18e remain uncovered)
    draw_axial_part(ax, xy("e", 12), xy("e", 19), "#FDE68A", bands=["#92400E", "#0F172A", "#EAB308", "#CA8A04"], offset_x=0.72)

    # RV1 (WH148 B10K) in 17c, 19c, 21c; power jumpers in open 17a -> +L(17) and 21a -> -L(21)!
    draw_wire(ax, xy("a", 17), xy("+L", 17), "#DC2626")
    draw_wire(ax, xy("a", 21), xy("-L", 21), "#1E293B")
    for r_pot in (17, 19, 21):
        ax.scatter([COL_X["c"]], [-r_pot], s=28, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.2, zorder=6.2)
    rv1_base = patches.FancyBboxPatch(
        (COL_X["c"] - 0.48, -21.35), 0.96, 4.70,
        boxstyle="round,pad=0.02,rounding_size=0.18",
        facecolor="#CBD5E1", edgecolor="#475569", lw=1.3, zorder=6.5,
    )
    ax.add_patch(rv1_base)
    ax.add_patch(patches.Circle((COL_X["c"], -19.0), 0.72, facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=6.8))
    ax.add_patch(patches.Circle((COL_X["c"], -19.0), 0.54, facecolor="#F8FAFC", edgecolor="#94A3B8", lw=0.9, zorder=6.9))
    ax.plot([COL_X["c"], COL_X["c"] + 0.38], [-19.0, -18.62], color="#DC2626", lw=2.2, zorder=7.0)
    ax.text(COL_X["c"], -19.28, "RV1", fontsize=7.2, fontweight="bold", ha="center", va="center", color="#0F172A", zorder=7.1)

    # RV2 (WH148 B10K) in 16h, 18h, 20h; open yellow AF jumpers curved over ravine: 13f -> 16f, 18f -> 25f; GND 20j -> -R(20)!
    draw_wire(ax, xy("f", 13), xy("f", 16), "#EAB308", bend_x=-0.55)
    draw_wire(ax, xy("f", 18), xy("f", 25), "#EAB308", bend_x=-0.75)
    draw_wire(ax, xy("j", 20), xy("-R", 20), "#1E293B")
    for r_pot in (16, 18, 20):
        ax.scatter([COL_X["h"]], [-r_pot], s=28, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.2, zorder=6.2)
    rv2_base = patches.FancyBboxPatch(
        (COL_X["h"] - 0.48, -20.35), 0.96, 4.70,
        boxstyle="round,pad=0.02,rounding_size=0.18",
        facecolor="#CBD5E1", edgecolor="#475569", lw=1.3, zorder=6.5,
    )
    ax.add_patch(rv2_base)
    ax.add_patch(patches.Circle((COL_X["h"], -18.0), 0.72, facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=6.8))
    ax.add_patch(patches.Circle((COL_X["h"], -18.0), 0.54, facecolor="#F8FAFC", edgecolor="#94A3B8", lw=0.9, zorder=6.9))
    ax.plot([COL_X["h"], COL_X["h"] + 0.38], [-18.0, -17.62], color="#DC2626", lw=2.2, zorder=7.0)
    ax.text(COL_X["h"], -18.28, "RV2", fontsize=7.2, fontweight="bold", ha="center", va="center", color="#0F172A", zorder=7.1)

    # Lab 2 outer-margin callouts (strictly outside -3.35 .. +14.15!)
    callout(ax, xy("d", 11.1), (-4.0, -14.3), "C7 (10 нФ)", rad=0.06)
    callout(ax, xy("b", 12), (-4.0, -15.8), "TP3 CTRL (12b)", fc="#FEF9C3", ec="#EAB308")
    callout(ax, (COL_X["c"] - 0.25, -12.6), (-4.0, -17.3), "VD2 (MV209: 12c=K, 13c=A)")
    callout(ax, (COL_X["e"] + 0.72, -15.5), (-4.0, -18.9), "R3 (100 кОм)", rad=0.08)
    callout(ax, (COL_X["c"] - 0.5, -19.0), (-4.0, -21.0), "RV1 (10 кОм, частота)")

    callout(ax, (COL_X["h"] + 0.5, -18.0), (14.8, -19.0), "RV2 (10 кОм, гучність)")

    ax.set_xlim(-11.0, 19.9)
    ax.set_ylim(-31.7, 0.9)
    ax.set_aspect("equal")
    ax.axis("off")
    fig.tight_layout(pad=0.2)
    fig.savefig(IMG_DIR / "part1-lab2-tuned-breadboard.png", dpi=300)
    plt.close(fig)


if __name__ == "__main__":
    generate_lab1()
    generate_lab2()
    print("Generated Lab 1 and Lab 2 Global BB-801 breadboard PNGs at 300 DPI!")
