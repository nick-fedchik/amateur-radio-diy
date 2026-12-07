#!/usr/bin/env python3
"""Reusable 300 DPI Breadboard Kit (Global BB-801 30-row & Global BB-102 63-row) with official Pico 2 W SVG."""

from pathlib import Path
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import matplotlib.patheffects as patheffects
import matplotlib.image as mpimg
from matplotlib.path import Path as MplPath
import numpy as np

plt.rcParams["font.sans-serif"] = ["DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

ASSETS_DIR = Path(__file__).resolve().parent / "assets"

# True 1:1 physical breadboard X coordinates (1 unit = 2.54 mm pitch!):
# - Columns a..e = 0.0 .. 4.0
# - Central DIP ravine = 7.62 mm (3 pitches) -> f..j = 7.0 .. 11.0
# - Therefore f - e = 3.0 (exact 0.3" DIP-8 / DIP-14 width!)
# - And h - c = 9.0 - 2.0 = 7.0 (exact 17.78 mm Raspberry Pi Pico header spacing!)
COL_X = {
    "+L": -2.6,
    "-L": -1.6,
    "a": 0.0,
    "b": 1.0,
    "c": 2.0,
    "d": 3.0,
    "e": 4.0,
    "f": 7.0,
    "g": 8.0,
    "h": 9.0,
    "i": 10.0,
    "j": 11.0,
    "+R": 12.6,
    "-R": 13.6,
}


def xy(col: str, row: float) -> tuple[float, float]:
    return COL_X[col], -float(row)


def rail_rows_bb801() -> list[int]:
    return [r for r in range(1, 30) if r % 6 != 0]


def rail_rows_bb102(max_row: int = 63) -> list[int]:
    # BB-102 has two 5x5 clusters in upper half (rows 2..30) and 5x5 clusters in lower half (rows 34..62), split around 31-33
    rows = []
    for base in [2, 8, 14, 20, 26, 34, 40, 46, 52, 58]:
        for k in range(5):
            r = base + k
            if r <= max_row:
                rows.append(r)
    return rows


def draw_breadboard_base(
    ax,
    num_rows: int,
    active_strips: list[tuple[int, str]],
    show_split_rail_jumpers: bool = False,
):
    is_bb102 = num_rows > 30
    y_bot = -float(num_rows) - 1.35
    board = patches.FancyBboxPatch(
        (-3.65, y_bot),
        18.3,
        float(num_rows) + 1.95,
        boxstyle="round,pad=0.25,rounding_size=0.45",
        facecolor="#F8FAFC",
        edgecolor="#94A3B8",
        linewidth=2.0,
        zorder=1,
    )
    ax.add_patch(board)

    # Central DIP ravine (width = 1.60 centered at x = 5.50)
    ravine = patches.Rectangle(
        (4.70, -float(num_rows) - 0.8),
        1.60,
        float(num_rows) + 0.6,
        facecolor="#E2E8F0",
        edgecolor="#CBD5E1",
        linewidth=0.8,
        zorder=1.5,
    )
    ax.add_patch(ravine)

    # Power rail stripes (split at row 31.5 on BB-102 to visually remind about split rails!)
    for col, color in [("+L", "#DC2626"), ("-L", "#2563EB"), ("+R", "#DC2626"), ("-R", "#2563EB")]:
        x_line = COL_X[col] - 0.38 if "+" in col else COL_X[col] + 0.38
        if is_bb102 and num_rows >= 36:
            ax.plot([x_line, x_line], [-1.5, -30.5], color=color, lw=1.6, alpha=0.85, zorder=2)
            ax.plot([x_line, x_line], [-33.5, -float(num_rows) + 0.7], color=color, lw=1.6, alpha=0.85, zorder=2)
        else:
            ax.plot([x_line, x_line], [-0.7, -float(num_rows) + 0.7], color=color, lw=1.6, alpha=0.85, zorder=2)
        sym = "+" if "+" in col else "−"
        ax.text(COL_X[col], 0.15, sym, ha="center", va="center", fontsize=11, fontweight="bold", color=color)
        ax.text(COL_X[col], -float(num_rows) - 0.75, sym, ha="center", va="center", fontsize=11, fontweight="bold", color=color)

    # Column letters top & bottom
    for col in ["a", "b", "c", "d", "e", "f", "g", "h", "i", "j"]:
        ax.text(COL_X[col], 0.15, col, ha="center", va="center", fontsize=9.5, fontweight="bold", color="#334155")
        ax.text(COL_X[col], -float(num_rows) - 0.75, col, ha="center", va="center", fontsize=9.5, fontweight="bold", color="#334155")

    # Highlight active 5-hole strips
    for row, half in set(active_strips):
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

    halo = [patheffects.withStroke(linewidth=2.6, foreground="#F8FAFC")]
    for r in range(1, num_rows + 1):
        fw = "bold" if (r == 1 or r % 5 == 0) else "normal"
        col_txt = "#0F172A" if fw == "bold" else "#475569"
        ax.text(-0.55, -r, str(r), ha="right", va="center", fontsize=7.8, fontweight=fw, color=col_txt, zorder=10.5, path_effects=halo)
        ax.text(11.55, -r, str(r), ha="left", va="center", fontsize=7.8, fontweight=fw, color=col_txt, zorder=10.5, path_effects=halo)

    # Tie holes
    hx, hy = [], []
    for r in range(1, num_rows + 1):
        for col in ["a", "b", "c", "d", "e", "f", "g", "h", "i", "j"]:
            hx.append(COL_X[col])
            hy.append(-r)
    ax.scatter(hx, hy, s=24, color="#334155", zorder=2.5)

    r_list = rail_rows_bb102(num_rows) if is_bb102 else rail_rows_bb801()
    rx, ry = [], []
    for r in r_list:
        for col in ["+L", "-L", "+R", "-R"]:
            rx.append(COL_X[col])
            ry.append(-r)
    ax.scatter(rx, ry, s=24, color="#334155", zorder=2.5)

    if is_bb102 and show_split_rail_jumpers and num_rows >= 35:
        for col, clr in [("+L", "#DC2626"), ("-L", "#1E293B"), ("+R", "#DC2626"), ("-R", "#1E293B")]:
            draw_wire(ax, xy(col, 30), xy(col, 34), clr, zorder=4.2)


def draw_pico2w_board(ax, top_row: int = 1, zorder: float = 4.0):
    """Overlay official Raspberry Pi Pico 2 W cropped SVG artwork aligned to c(top_row)..c(top_row+19) and h(top_row)..h(top_row+19)."""
    img = mpimg.imread(str(ASSETS_DIR / "pico2w-board-only.png"))
    xc = COL_X["c"]
    y1 = -float(top_row)
    # Exact sub-millimeter calibration from SVG drill-hole centers:
    x_left = xc - 0.6348
    x_right = xc + 7.6382
    y_top = y1 + 1.3256
    y_bot = y1 - 19.5400
    ax.imshow(img, extent=[x_left, x_right, y_bot, y_top], zorder=zorder, interpolation="lanczos")
    # Crisp pin header circles on c and h rows so reader clearly sees every pin socket
    px, py = [], []
    for k in range(20):
        px.extend([COL_X["c"], COL_X["h"]])
        py.extend([y1 - k, y1 - k])
    ax.scatter(px, py, s=20, facecolor="#FDE047", edgecolor="#0F172A", lw=0.8, zorder=zorder + 0.1)


def draw_dip_ic(ax, ref: str, name: str, top_row: int, total_pins: int, zorder: float = 6.2):
    """Draw DIP-8 or DIP-14 IC straddling columns e and f starting at top_row."""
    half = total_pins // 2
    y_top = -float(top_row) + 0.42
    y_bot = -float(top_row + half - 1) - 0.42
    h = y_top - y_bot
    # Metallic legs on e and f
    for k in range(half):
        r = top_row + k
        ax.plot([COL_X["e"], 4.45], [-r, -r], color="#94A3B8", lw=2.4, zorder=zorder - 0.1)
        ax.plot([6.55, COL_X["f"]], [-r, -r], color="#94A3B8", lw=2.4, zorder=zorder - 0.1)
        ax.scatter([COL_X["e"], COL_X["f"]], [-r, -r], s=22, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.0, zorder=zorder)
    body = patches.FancyBboxPatch(
        (4.42, y_bot),
        2.16,
        h,
        boxstyle="round,pad=0.02,rounding_size=0.14",
        facecolor="#1E293B",
        edgecolor="#0F172A",
        lw=1.3,
        zorder=zorder + 0.1,
    )
    ax.add_patch(body)
    # Pin-1 notch & white dot at top-left
    notch = patches.Wedge((5.50, y_top), 0.30, 180, 360, facecolor="#475569", edgecolor="#0F172A", lw=0.8, zorder=zorder + 0.2)
    ax.add_patch(notch)
    ax.add_patch(patches.Circle((4.72, -float(top_row) + 0.05), 0.12, facecolor="#F8FAFC", zorder=zorder + 0.3))
    yc = 0.5 * (y_top + y_bot)
    ax.text(5.50, yc, f"{ref}\n{name}", color="#F8FAFC", fontsize=7.2, fontweight="bold", ha="center", va="center", rotation=90, zorder=zorder + 0.3)


def draw_wire(ax, p1: tuple[float, float], p2: tuple[float, float], color: str, bend: float = 0.0, bend_x: float = 0.0, zorder: float = 5.2):
    x1, y1 = p1
    x2, y2 = p2
    if abs(bend) > 1e-4 or abs(bend_x) > 1e-4:
        xm = 0.5 * (x1 + x2) + bend_x
        ym = 0.5 * (y1 + y2) + bend
        verts = [(x1, y1), (xm, ym), (x2, y2)]
        codes = [MplPath.MOVETO, MplPath.CURVE3, MplPath.CURVE3]
        ax.add_patch(patches.PathPatch(MplPath(verts, codes), facecolor="none", edgecolor="#0F172A", lw=3.6, capstyle="round", zorder=zorder))
        ax.add_patch(patches.PathPatch(MplPath(verts, codes), facecolor="none", edgecolor=color, lw=2.3, capstyle="round", zorder=zorder + 0.05))
    else:
        ax.plot([x1, x2], [y1, y2], color="#0F172A", lw=3.6, solid_capstyle="round", zorder=zorder)
        ax.plot([x1, x2], [y1, y2], color=color, lw=2.3, solid_capstyle="round", zorder=zorder + 0.05)
    ax.scatter([x1, x2], [y1, y2], s=24, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.1, zorder=zorder + 0.1)


def draw_axial_part(ax, p1, p2, body_color: str, bands: list[str] | None = None, offset_x: float = 0.0, zorder: float = 6.0):
    x1, y1 = p1
    x2, y2 = p2
    xc, yc = 0.5 * (x1 + x2) + offset_x, 0.5 * (y1 + y2)
    if abs(offset_x) > 1e-4:
        ax.plot([x1, xc, xc, x2], [y1, y1 - 0.35, y2 + 0.35, y2], color="#64748B", lw=1.8, solid_joinstyle="round", zorder=zorder)
    else:
        ax.plot([x1, x2], [y1, y2], color="#64748B", lw=1.8, zorder=zorder)
    ax.scatter([x1, x2], [y1, y2], s=24, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.1, zorder=zorder + 0.1)
    vertical = abs(x1 - x2) < abs(y1 - y2)
    if vertical:
        w, h = 0.44, 0.92
        body = patches.FancyBboxPatch(
            (xc - w / 2, yc - h / 2), w, h,
            boxstyle="round,pad=0.02,rounding_size=0.14",
            facecolor=body_color, edgecolor="#1E293B", lw=1.2, zorder=zorder + 0.3,
        )
        ax.add_patch(body)
        if bands:
            ys = np.linspace(yc + 0.26, yc - 0.26, len(bands))
            for yb, bc in zip(ys, bands):
                ax.plot([xc - w / 2 + 0.03, xc + w / 2 - 0.03], [yb, yb], color=bc, lw=2.0, zorder=zorder + 0.4)
    else:
        w, h = 1.05, 0.42
        body = patches.FancyBboxPatch(
            (xc - w / 2, yc - h / 2), w, h,
            boxstyle="round,pad=0.02,rounding_size=0.10",
            facecolor=body_color, edgecolor="#1E293B", lw=1.2, zorder=zorder + 0.3,
        )
        ax.add_patch(body)
        if bands:
            xs = np.linspace(xc - 0.28, xc + 0.28, len(bands))
            for xb, bc in zip(xs, bands):
                ax.plot([xb, xb], [yc - h / 2 + 0.03, yc + h / 2 - 0.03], color=bc, lw=2.0, zorder=zorder + 0.4)


def draw_ceramic_cap(ax, p1, p2, facecolor="#F97316", zorder: float = 6.0):
    x1, y1 = p1
    x2, y2 = p2
    ax.plot([x1, x2], [y1, y2], color="#64748B", lw=1.8, zorder=zorder)
    ax.scatter([x1, x2], [y1, y2], s=24, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.1, zorder=zorder + 0.1)
    xc, yc = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
    body = patches.FancyBboxPatch(
        (xc - 0.20, yc - 0.34), 0.40, 0.68,
        boxstyle="round,pad=0.02,rounding_size=0.16",
        facecolor=facecolor, edgecolor="#1E293B", lw=1.1, zorder=zorder + 0.3,
    )
    ax.add_patch(body)


def draw_electrolytic_cap(ax, p_pos, p_neg, zorder: float = 6.2):
    x1, y1 = p_pos
    x2, y2 = p_neg
    ax.plot([x1, x2], [y1, y2], color="#64748B", lw=1.8, zorder=zorder)
    ax.scatter([x1, x2], [y1, y2], s=24, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.1, zorder=zorder + 0.1)
    xc, yc = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
    c = patches.Circle((xc, yc), 0.48, facecolor="#1E293B", edgecolor="#0F172A", lw=1.2, zorder=zorder + 0.3)
    ax.add_patch(c)
    ang = np.degrees(np.arctan2(y2 - y1, x2 - x1))
    w = patches.Wedge((xc, yc), 0.48, ang - 55, ang + 55, facecolor="#CBD5E1", zorder=zorder + 0.4)
    ax.add_patch(w)
    ax.text(xc - 0.16 * np.cos(np.radians(ang)), yc - 0.16 * np.sin(np.radians(ang)), "+",
            color="#FFFFFF", ha="center", va="center", fontsize=8.2, fontweight="bold", zorder=zorder + 0.5)


def draw_schottky(ax, p_anode, p_cathode, zorder: float = 6.2):
    x1, y1 = p_anode
    x2, y2 = p_cathode
    ax.plot([x1, x2], [y1, y2], color="#64748B", lw=1.8, zorder=zorder)
    ax.scatter([x1, x2], [y1, y2], s=24, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.1, zorder=zorder + 0.1)
    xc, yc = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
    body = patches.FancyBboxPatch(
        (xc - 0.55, yc - 0.22), 1.10, 0.44,
        boxstyle="round,pad=0.01,rounding_size=0.08",
        facecolor="#38BDF8", edgecolor="#0F172A", lw=1.2, zorder=zorder + 0.3,
    )
    ax.add_patch(body)
    band_x = xc + 0.28 if x2 >= x1 else xc - 0.44
    ax.add_patch(patches.Rectangle((band_x, yc - 0.22), 0.16, 0.44, facecolor="#0F172A", zorder=zorder + 0.4))


def draw_led(ax, p_anode, p_cathode, color_hex: str, edge_hex: str = "#0F172A", zorder: float = 6.5):
    x1, y1 = p_anode
    x2, y2 = p_cathode
    ax.plot([x1, x2], [y1, y2], color="#64748B", lw=1.8, zorder=zorder)
    ax.scatter([x1, x2], [y1, y2], s=24, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.1, zorder=zorder + 0.1)
    xc, yc = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
    ax.add_patch(patches.Circle((xc, yc), 0.42, facecolor=color_hex, edgecolor=edge_hex, lw=1.3, zorder=zorder + 0.3))
    ax.text(x1 - 0.28 if x1 <= x2 else x1 + 0.28, y1 + 0.28, "+", fontsize=8.0, fontweight="bold", color=edge_hex, ha="center", va="center", zorder=zorder + 0.4)


def draw_testpoint(ax, p):
    x, y = p
    ax.scatter([x], [y], s=92, facecolor="#FFFFFF", edgecolor="#0F172A", lw=1.5, zorder=7.0)
    ax.scatter([x], [y], s=22, facecolor="#DC2626", zorder=7.2)


def callout(ax, target_xy, box_xy, text: str, fc="#F8FAFC", ec="#94A3B8", rad=0.0, fontsize=8.2):
    conn = f"arc3,rad={rad}"
    ax.annotate(
        text,
        xy=target_xy,
        xytext=box_xy,
        fontsize=fontsize,
        color="#0F172A",
        ha="left" if box_xy[0] > 5.5 else "right",
        va="center",
        bbox=dict(boxstyle="round,pad=0.28", fc=fc, ec=ec, lw=1.1),
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.1, connectionstyle=conn, shrinkA=2, shrinkB=4),
        zorder=12,
    )
