#!/usr/bin/env python3
"""Hand-wiring views of the FR4 perfboards, derived from the routed `.kicad_pcb` files.

Every routed net is turned into physical parts: flat solder buses between neighbouring
holes and insulated point-to-point wires. The same list drives the 2D top/bottom
drawings (zones and stitching vias removed) and the 3D renders, where the wires are
stacked in soldering order and checked for mesh penetration.
"""

from __future__ import annotations

import heapq
import math
import pathlib
import re
import shutil
import sys
import tempfile
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Set, Tuple

SCHEM_ROOT = pathlib.Path(__file__).resolve().parent
PROJ_ROOT = SCHEM_ROOT.parent
sys.path.insert(0, str(SCHEM_ROOT))
sys.path.insert(0, str(PROJ_ROOT.parent / "Radio_Circuits" / "schematics"))

import kipy_engine11 as ke  # noqa: E402
import pynqsdr_lib11 as plib  # noqa: E402

IMG_DIR = PROJ_ROOT / "img"
PITCH = plib.PITCH
Vec = Tuple[float, float, float]

R_WIRE = 0.23
WIRE_CLEARANCE = 2 * R_WIRE + 0.08
LEAD_STUB = 1.4
Z_BOTTOM = -1.60
TIERS = {
    "B": [-1.98 - 0.58 * k for k in range(24)],
    "F": [0.55 + 0.60 * k for k in range(24)],
}
BOWS = (1.65, -1.65, 2.30, -2.30, 3.0, -3.0, 4.2, -4.2, 5.6, -5.6, 7.5, -7.5)  # larger ones are a last resort
BUS_MAX_PITCHES = 3

SLUGS = {
    "p1-xadc": ("SKV230", "p1-xadc"),
    "p1-ad9226": ("SKV232", "p1-ad9226"),
    "p2-vna-tx": ("SKV173", "p2-vna"),
    "p2-uhf-4ghz": ("SKV173", "p2-uhf"),
    "p3-hetero-sync": ("SKV230", "p3-orin"),
}

ROLE_COLOURS = {
    "power": (0.85, 0.07, 0.07),
    "gnd": (0.361, 0.200, 0.090),
    "clock": (0.98, 0.80, 0.02),
    "control": (0.55, 0.18, 0.78),
    "data": (0.05, 0.58, 0.22),
    "analog": (0.08, 0.36, 0.88),
}
ROLE_NAMES = {
    "power": "червоний",
    "gnd": "темно-коричневий",
    "clock": "жовтий",
    "control": "фіолетовий",
    "data": "зелений",
    "analog": "синій",
}
ROLE_PURPOSE = {
    "power": "живлення",
    "gnd": "земля GND",
    "clock": "тактування та імпульси синхронізації",
    "control": "керування (I²C, SPI)",
    "data": "цифрові дані та сигнали подій",
    "analog": "аналогові й радіочастотні кола",
}
SILVER = (0.80, 0.82, 0.86)

# Lowest point of a component body above the top surface, by footprint name prefix
BODY_Z = (
    ("R_Axial", 1.55, 3.45),
    ("D_DO35", 1.55, 3.45),
    ("L_Axial", 1.50, 3.90),
    ("C_Disc", 2.10, 5.50),
    ("C_Film", 0.80, 7.60),
    ("CP_Radial", 1.40, 9.80),
    ("L_Toroid", 2.30, 5.30),
    ("Balun", 2.55, 5.50),
    ("BPF_", 0.40, 10.5),
    ("Shield_Wall", 0.0, 13.6),
    ("KF301", 0.20, 10.6),
    ("SMA_", 0.0, 6.4),
    ("Adapter_", 4.50, 8.0),
    ("Module_", 4.50, 9.6),
)


# ---------------------------------------------------------------------------
# PCB parsing
# ---------------------------------------------------------------------------

_TOKEN = re.compile(r'\(|\)|"(?:\\.|[^"\\])*"|[^\s()"]+')


def _parse_sexp(text: str) -> list:
    stack: List[list] = [[]]
    for tok in _TOKEN.findall(text):
        if tok == "(":
            stack.append([])
        elif tok == ")":
            node = stack.pop()
            stack[-1].append(node)
        else:
            stack[-1].append(tok[1:-1] if tok.startswith('"') else tok)
    return stack[0][0]


def _top_level_spans(text: str) -> List[Tuple[str, int, int]]:
    """`(tag, start, end)` for every direct child of the root expression."""
    spans, depth, start, in_str, i = [], 0, 0, False, 0
    while i < len(text):
        ch = text[i]
        if in_str:
            if ch == "\\":
                i += 1
            elif ch == '"':
                in_str = False
        elif ch == '"':
            in_str = True
        elif ch == "(":
            depth += 1
            if depth == 2:
                start = i
        elif ch == ")":
            if depth == 2:
                tag = re.match(r"\(\s*([^\s()]+)", text[start:]).group(1)
                spans.append((tag, start, i + 1))
            depth -= 1
        i += 1
    return spans


def _child(node: list, tag: str) -> Optional[list]:
    return next((c for c in node if isinstance(c, list) and c and c[0] == tag), None)


def _children(node: list, tag: str) -> List[list]:
    return [c for c in node if isinstance(c, list) and c and c[0] == tag]


Point = Tuple[float, float]


def _key(x: float, y: float) -> Point:
    return (round(x, 3), round(y, 3))


@dataclass
class Board:
    pads: Dict[Point, str] = field(default_factory=dict)
    pad_names: Dict[Point, str] = field(default_factory=dict)
    footprints: List[Tuple[str, str, float, float, float]] = field(default_factory=list)
    values: Dict[str, str] = field(default_factory=dict)
    segments: List[Tuple[Point, Point, str, str]] = field(default_factory=list)
    vias: Dict[Point, str] = field(default_factory=dict)


def load_board(pcb_path: pathlib.Path) -> Board:
    root = _parse_sexp(pcb_path.read_text(encoding="utf-8"))
    brd = Board()
    for fp in _children(root, "footprint"):
        lib = fp[1].split(":")[-1]
        tf = _child(fp, "transform")
        tx, ty = (float(v) for v in _child(tf, "translate")[1:3])
        ang = float(_child(tf, "rotate")[1])
        props = {p[1]: p[2] for p in _children(fp, "property") if len(p) > 2}
        ref = props.get("Reference", "")
        brd.footprints.append((lib, ref, tx, ty, ang))
        brd.values[ref] = props.get("Value", "")
        ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
        for pad in _children(fp, "pad"):
            at = _child(pad, "at")
            lx, ly = float(at[1]), float(at[2])
            pos = _key(tx + lx * ca + ly * sa, ty - lx * sa + ly * ca)
            net = _child(pad, "net")
            brd.pads[pos] = net[-1] if net else ""
            brd.pad_names[pos] = f"{ref}.{pad[1]}"
    for seg in _children(root, "segment"):
        a = _child(seg, "start")
        b = _child(seg, "end")
        brd.segments.append(
            (
                _key(float(a[1]), float(a[2])),
                _key(float(b[1]), float(b[2])),
                _child(seg, "layer")[1][0],
                _child(seg, "net")[-1],
            )
        )
    for via in _children(root, "via"):
        at = _child(via, "at")
        brd.vias[_key(float(at[1]), float(at[2]))] = _child(via, "net")[-1]
    return brd


# ---------------------------------------------------------------------------
# Routed copper -> physical wires and solder buses
# ---------------------------------------------------------------------------


@dataclass
class Link:
    net: str
    side: str  # "F" or "B"
    a: Point
    b: Point
    bus: bool = False
    z: float = 0.0
    bow: float = 0.0
    pts: List[Vec] = field(default_factory=list)

    @property
    def length(self) -> float:
        return math.hypot(self.b[0] - self.a[0], self.b[1] - self.a[1])


def _on_segment(p: Point, a: Point, b: Point) -> bool:
    if p in (a, b):
        return False
    cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
    if abs(cross) > 1e-3:
        return False
    return min(a[0], b[0]) - 1e-3 <= p[0] <= max(a[0], b[0]) + 1e-3 and min(a[1], b[1]) - 1e-3 <= p[1] <= max(a[1], b[1]) + 1e-3


class _Union:
    def __init__(self) -> None:
        self.parent: Dict = {}

    def find(self, x):
        self.parent.setdefault(x, x)
        while self.parent[x] != x:
            self.parent[x] = self.parent[self.parent[x]]
            x = self.parent[x]
        return x

    def join(self, a, b) -> None:
        self.parent[self.find(a)] = self.find(b)


def extract_links(brd: Board) -> List[Link]:
    links: List[Link] = []
    nets = sorted({n for n in brd.pads.values() if n})
    for net in nets:
        pads = [p for p, n in brd.pads.items() if n == net]
        if len(pads) < 2:
            continue
        sides: Dict[str, Dict[Point, Dict[Point, float]]] = {}
        for side in ("F", "B"):
            segs = [(a, b) for a, b, lyr, n in brd.segments if n == net and lyr == side]
            nodes = {p for s in segs for p in s}
            # Pads and vias crossed mid-segment are solder points too
            holes = pads + [v for v, n in brd.vias.items() if n == net]
            nodes |= {h for h in holes for a, b in segs if _on_segment(h, a, b)}
            graph: Dict[Point, Dict[Point, float]] = {p: {} for p in nodes}
            for a, b in segs:
                chain = sorted([a, b] + [p for p in nodes if _on_segment(p, a, b)], key=lambda p: math.dist(a, p))
                for u, v in zip(chain, chain[1:]):
                    graph[u][v] = graph[v][u] = math.dist(u, v)
            sides[side] = graph
        # Solder points: pads, plus vias where the route really changes side
        terminals = set(pads) | {v for v, n in brd.vias.items() if n == net and v in sides["F"] and v in sides["B"]}
        joined = _Union()
        for side, graph in sides.items():
            here = sorted(t for t in terminals if t in graph)
            candidates = []
            for src in here:
                dist = {src: 0.0}
                heap = [(0.0, src)]
                while heap:
                    d, u = heapq.heappop(heap)
                    if d > dist[u]:
                        continue
                    for v, w in graph[u].items():
                        if d + w < dist.get(v, math.inf):
                            dist[v] = d + w
                            heapq.heappush(heap, (d + w, v))
                candidates += [(math.dist(src, t), dist[t], src, t) for t in here if t > src and t in dist]
            tree = _Union()
            for _, _, a, b in sorted(candidates):
                if tree.find(a) != tree.find(b):
                    tree.join(a, b)
                    joined.join(a, b)
                    links.append(Link(net, side, a, b))
        groups = {joined.find(p) for p in pads}
        assert len(groups) == 1, f"net {net}: pads split into {len(groups)} groups after wire extraction"
    _mark_buses(brd, links)
    return links


def _mark_buses(brd: Board, links: List[Link]) -> None:
    """Short straight B-side links over free holes become flat solder buses."""
    taken = set(brd.pads) | set(brd.vias)
    for link in sorted((l for l in links if l.side == "B"), key=lambda l: l.length):
        dx, dy = link.b[0] - link.a[0], link.b[1] - link.a[1]
        if abs(dx) > 1e-3 and abs(dy) > 1e-3:
            continue
        steps = round(link.length / PITCH)
        if not 1 <= steps <= BUS_MAX_PITCHES:
            continue
        mids = [_key(link.a[0] + dx * k / steps, link.a[1] + dy * k / steps) for k in range(1, steps)]
        if any(m in taken for m in mids):
            continue
        link.bus = True
        taken.update(mids)


def net_role(net: str) -> str:
    n = net.upper()
    if n == "GND":
        return "gnd"
    if re.search(r"-VIN\)|\(U\d-(EN|OUT)\)|[35]V[0-9]*|1V8|2V80|\+5V|\+9V", n):
        return "power"
    if re.search(r"CLK0|CLK_65M|ADC_CLK|DAC_CLK|MRCC|ODDR|1PPS", n) and "SPI" not in n:
        return "clock"
    if re.search(r"SCL|SDA|SPI|MUX_LD", n):
        return "control"
    if re.search(r"J[AB]_|JA7|IO\d|GP\d|J31|_WAKE|_CFAR|_UDP|_TLAST|_ENV|-OE|CK_IO", n):
        return "data"
    return "analog"


# ---------------------------------------------------------------------------
# 3D geometry
# ---------------------------------------------------------------------------


def seg_dist_3d(a1: Vec, a2: Vec, b1: Vec, b2: Vec) -> float:
    """Exact minimum Euclidean distance between segments `a1-a2` and `b1-b2`."""
    d1 = [a2[i] - a1[i] for i in range(3)]
    d2 = [b2[i] - b1[i] for i in range(3)]
    r = [a1[i] - b1[i] for i in range(3)]
    a = sum(v * v for v in d1)
    e = sum(v * v for v in d2)
    f = sum(d2[i] * r[i] for i in range(3))
    clamp = lambda v: min(1.0, max(0.0, v))  # noqa: E731
    if a <= 1e-12 and e <= 1e-12:
        s = t = 0.0
    elif a <= 1e-12:
        s, t = 0.0, clamp(f / e)
    else:
        c = sum(d1[i] * r[i] for i in range(3))
        if e <= 1e-12:
            s, t = clamp(-c / a), 0.0
        else:
            b = sum(d1[i] * d2[i] for i in range(3))
            den = a * e - b * b
            s = clamp((b * f - c * e) / den) if den > 1e-12 else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                s, t = clamp(-c / a), 0.0
            elif t > 1.0:
                s, t = clamp((b - c) / a), 1.0
    return math.sqrt(sum((r[i] + d1[i] * s - d2[i] * t) ** 2 for i in range(3)))


def _strip_len(length: float) -> float:
    return min(0.75, 0.2 * length)


def wire_polyline(a: Point, b: Point, side: str, z_peak: float, bow: float) -> List[Vec]:
    """Stripped core, Hermite rise, slightly sagging middle and the mirrored descent (PCB x, VRML y)."""
    ax, ay, bx, by = a[0], -a[1], b[0], -b[1]
    length = math.hypot(bx - ax, by - ay)
    ux, uy = (bx - ax) / length, (by - ay) / length
    z0 = 0.10 if side == "F" else Z_BOTTOM - 0.10
    s0 = _strip_len(length) / length
    ramp = min(0.28, 0.95 / length)
    head = [0.0, s0] + [s0 + ramp * k / 4 for k in range(1, 5)]
    mid_n = 19 - 2 * (len(head) - 1)
    lo, hi = head[-1], 1.0 - head[-1]
    us = head + [lo + (hi - lo) * k / mid_n for k in range(1, mid_n)] + [1.0 - u for u in reversed(head)]
    sag_dir = -1.0 if side == "F" else 1.0
    pts = []
    for u in us:
        edge = min(u, 1.0 - u)
        s = min(1.0, max(0.0, (edge - s0) / ramp))
        h = s * s * (3.0 - 2.0 * s)
        off = bow * math.sin(math.pi * u)
        z = z0 + (z_peak - z0) * h + sag_dir * 0.06 * math.sin(math.pi * u) * h
        pts.append((ax + (bx - ax) * u - uy * off, ay + (by - ay) * u + ux * off, z))
    return pts


def _bbox(pts: Sequence[Vec], pad: float) -> Tuple[Vec, Vec]:
    return (
        tuple(min(p[i] for p in pts) - pad for i in range(3)),
        tuple(max(p[i] for p in pts) + pad for i in range(3)),
    )


def _boxes_apart(a, b) -> bool:
    return any(a[1][i] < b[0][i] or b[1][i] < a[0][i] for i in range(3))


def _shared_ends(l1: Link, l2: Link) -> List[Point]:
    return [(p[0], -p[1]) for p in {l1.a, l1.b} & {l2.a, l2.b}]


def wires_clash(l1: Link, pts1: Sequence[Vec], l2: Link, limit: float = WIRE_CLEARANCE) -> bool:
    shared = _shared_ends(l1, l2)
    pts2 = l2.pts
    for a1, a2 in zip(pts1, pts1[1:]):
        box = _bbox((a1, a2), limit)
        for b1, b2 in zip(pts2, pts2[1:]):
            if _boxes_apart(box, _bbox((b1, b2), 0.0)):
                continue
            if shared and any(
                all(math.hypot((p[0] + q[0]) / 2 - sx, (p[1] + q[1]) / 2 - sy) <= 3.0 for p, q in ((a1, a2), (b1, b2)))
                for sx, sy in shared
            ):
                continue
            if seg_dist_3d(a1, a2, b1, b2) < limit:
                return True
    return False


def _passes_under(l1: Link, pts1: Sequence[Vec], l2: Link) -> bool:
    """True if l1 crosses the already soldered l2 (in plan view) closer to the board."""
    shared = _shared_ends(l1, l2)
    for (ax, ay, az), (bx, by, bz) in zip(pts1, pts1[1:]):
        for (cx, cy, cz), (dx, dy, dz) in zip(l2.pts, l2.pts[1:]):
            den = (bx - ax) * (dy - cy) - (by - ay) * (dx - cx)
            if abs(den) < 1e-9:
                continue
            t = ((cx - ax) * (dy - cy) - (cy - ay) * (dx - cx)) / den
            u = ((cx - ax) * (by - ay) - (cy - ay) * (bx - ax)) / den
            if not (0.0 <= t <= 1.0 and 0.0 <= u <= 1.0):
                continue
            if any(math.hypot(ax + t * (bx - ax) - sx, ay + t * (by - ay) - sy) <= 3.0 for sx, sy in shared):
                continue
            # Bottom-side wires have negative z, so compare distances from the board.
            face = 0.0 if az >= Z_BOTTOM / 2 else Z_BOTTOM
            if abs(az + t * (bz - az) - face) < abs(cz + u * (dz - cz) - face):
                return True
    return False


@dataclass
class Obstacle:
    p1: Vec
    p2: Vec
    radius: float
    owner: Tuple[Point, ...]

    def hit_by(self, link: Link, pts: Sequence[Vec]) -> bool:
        if link.a in self.owner or link.b in self.owner:
            return False
        limit = R_WIRE + self.radius + 0.04
        box = _bbox((self.p1, self.p2), limit)
        return any(
            not _boxes_apart(box, _bbox((a, b), 0.0)) and seg_dist_3d(a, b, self.p1, self.p2) < limit
            for a, b in zip(pts, pts[1:])
        )


def _body_boxes(brd: Board) -> List[Tuple[float, float, float, float, float, float]]:
    from perfboard_router11 import _load_mod_fab_geometry

    boxes = []
    for lib, _, tx, ty, ang in brd.footprints:
        band = next(((lo, hi) for pre, lo, hi in BODY_Z if lib.startswith(pre)), None)
        if band is None:
            continue
        _, (x0, y0, x1, y1) = _load_mod_fab_geometry(lib)
        ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
        xs = [tx + x * ca + y * sa for x in (x0, x1) for y in (y0, y1)]
        ys = [-(ty - x * sa + y * ca) for x in (x0, x1) for y in (y0, y1)]
        boxes.append((min(xs), min(ys), max(xs), max(ys), band[0], band[1]))
    return boxes


def route_3d(brd: Board, links: List[Link]) -> None:
    """Assign a tier and a lateral bow to every wire, shortest first, without mesh penetration."""
    bodies = _body_boxes(brd)
    for side in ("B", "F"):
        obstacles: List[Obstacle] = []
        for p in brd.pads:
            if side == "B":
                top, bottom = Z_BOTTOM, Z_BOTTOM - LEAD_STUB
                obstacles.append(Obstacle((p[0], -p[1], top), (p[0], -p[1], bottom), 0.28, (p,)))
            else:
                obstacles.append(Obstacle((p[0], -p[1], 0.0), (p[0], -p[1], 1.55), 0.28, (p,)))
        for bus in (l for l in links if l.bus and l.side == side):
            z = Z_BOTTOM - 0.20
            (x1, y1), (x2, y2) = (bus.a[0], -bus.a[1]), (bus.b[0], -bus.b[1])
            span = math.hypot(x2 - x1, y2 - y1)
            nx, ny = (y1 - y2) / span, (x2 - x1) / span
            # Three parallel capsules cover the 0.85 mm wide flat bus.
            for k in (-0.3, 0.0, 0.3):
                obstacles.append(Obstacle((x1 + k * nx, y1 + k * ny, z), (x2 + k * nx, y2 + k * ny, z), 0.12, (bus.a, bus.b)))
        wires = sorted((l for l in links if not l.bus and l.side == side), key=lambda l: (l.length, l.net, l.a))
        # Shortest first; a wire left without room is soldered earlier and the pass is repeated.
        promoted: Set[int] = set()
        while True:
            done, stuck = [], None
            for wire in wires:
                best = None
                for z in TIERS[side]:
                    for bow in (0.0,) + BOWS:
                        pts = wire_polyline(wire.a, wire.b, side, z, bow)
                        if any(o.hit_by(wire, pts) for o in obstacles):
                            continue
                        if side == "F" and _through_body(pts, bodies):
                            continue
                        box = _bbox(pts, WIRE_CLEARANCE)
                        if any(not _boxes_apart(box, _bbox(o.pts, 0.0)) and wires_clash(wire, pts, o) for o in done):
                            continue
                        if any(_passes_under(wire, pts, o) for o in done):
                            continue
                        best = (z, bow, pts)
                        break
                    if best:
                        break
                if best is None:
                    stuck = wire
                    break
                wire.z, wire.bow, wire.pts = best
                done.append(wire)
            if stuck is None:
                break
            if id(stuck) in promoted:
                raise RuntimeError(f"no collision-free 3D path for {stuck.net} {side} {stuck.a}->{stuck.b}")
            promoted.add(id(stuck))
            print(f"    {side}: {stuck.net} ({stuck.length:.1f} mm) soldered out of length order")
            wires.remove(stuck)
            wires.insert(0, stuck)
        for i, l1 in enumerate(done):
            for l2 in done[i + 1 :]:
                assert not wires_clash(l1, l1.pts, l2), f"mesh penetration: {l1.net} / {l2.net}"
            assert not any(o.hit_by(l1, l1.pts) for o in obstacles), f"wire {l1.net} pierces a solder joint"


def _through_body(pts: Sequence[Vec], bodies) -> bool:
    for x, y, z in pts:
        for x0, y0, x1, y1, lo, hi in bodies:
            if x0 - 0.1 < x < x1 + 0.1 and y0 - 0.1 < y < y1 + 0.1 and lo - R_WIRE < z < hi + R_WIRE:
                return True
    return False


# ---------------------------------------------------------------------------
# VRML scene
# ---------------------------------------------------------------------------


def _cone(vb, x: float, y: float, z_face: float, direction: float) -> None:
    for k, radius in enumerate((0.86, 0.68, 0.50, 0.36)):
        vb.add_cylinder_z(x, y, z_face + direction * 0.13 * k, z_face + direction * 0.13 * (k + 1), radius, SILVER, shininess=0.8, n_sides=12)


def _label(vb, text: str, x: float, y: float, z: float, mirrored: bool) -> None:
    if not mirrored:
        plib._vrml_draw_label(vb, text, x, y, z, char_h=1.0, clr=(0.10, 0.14, 0.22))
        return
    sub = type(vb)()
    plib._vrml_draw_label(sub, text, 0.0, 0.0, 0.0, char_h=1.0, clr=(0.10, 0.14, 0.22))
    body = " ".join(sub.nodes)
    vb.nodes.append(f"Transform {{ translation {x:.3f} {y:.3f} {z:.3f} rotation 0 1 0 3.14159265 children [\n{body}\n] }}")


def build_scene(brd: Board, links: Sequence[Link], board_code: str, side: str, wrl_path: pathlib.Path) -> None:
    spec = plib.PERF_SPECS[board_code]
    ex1, ey1, ex2, ey2 = spec["edge"]
    ox, oy = spec["origin"]
    vb = ke.VrmlBuilder()
    face = 0.0 if side == "F" else Z_BOTTOM
    out = 1.0 if side == "F" else -1.0

    lift = 0.0 if side == "F" else 0.06  # keeps the rings above the bottom solder mask
    for r in range(spec["nrows"]):
        for c in range(spec["ncols"]):
            x, y = ox + c * PITCH, -(oy + r * PITCH)
            ring = face + out * lift
            vb.add_cylinder_z(x, y, ring, ring + out * 0.03, 0.70, plib.CLR_TIN, shininess=0.55, n_sides=10)
            vb.add_cylinder_z(x, y, ring + out * 0.03, ring + out * 0.045, 0.36, (0.10, 0.12, 0.14), shininess=0.05, n_sides=8)

    used = {p for l in links if l.side == side for p in (l.a, l.b)}
    for p in set(brd.pads) | used:
        x, y = p[0], -p[1]
        if side == "B" and p in brd.pads:
            vb.add_cylinder_z(x, y, Z_BOTTOM, Z_BOTTOM - LEAD_STUB, 0.28, plib.CLR_TIN, shininess=0.7, n_sides=10)
            _cone(vb, x, y, Z_BOTTOM, -1.0)
        elif p in used:
            _cone(vb, x, y, face, out)

    for link in (l for l in links if l.side == side):
        if link.bus:
            z = face + out * 0.22
            a, b = (link.a[0], -link.a[1], z), (link.b[0], -link.b[1], z)
            dx, dy = b[0] - a[0], b[1] - a[1]
            sx, sy = (abs(dx), 0.85) if abs(dx) > abs(dy) else (0.85, abs(dy))
            vb.add_box((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, z, sx, sy, 0.16, SILVER, shininess=0.8)
            continue
        colour = ROLE_COLOURS[net_role(link.net)]
        for i, (p, q) in enumerate(zip(link.pts, link.pts[1:])):
            tinned = i == 0 or i == len(link.pts) - 2
            vb.add_segment(p, q, 0.13 if tinned else R_WIRE, SILVER if tinned else colour, shininess=0.55, cap_spheres=False, n_sides=10)
            if not tinned and i > 1:
                vb.add_sphere(*p, R_WIRE, colour, shininess=0.55, n_lon=10, n_lat=6)

    # Coordinate rulers beyond every protruding body
    bodies = _body_boxes(brd)
    left = min([ex1] + [b[0] for b in bodies]) - 2.6
    right = max([ex2] + [b[2] for b in bodies]) + 2.6
    top = max([-ey1] + [b[3] for b in bodies]) + 2.6
    bottom = min([-ey2] + [b[1] for b in bodies]) - 2.6
    z = face + out * 0.05
    mirrored = side == "B"
    for c in range(spec["ncols"]):
        x = ox + c * PITCH
        for y in (top, bottom):
            _label(vb, f"{c + 1:02d}", x, y, z, mirrored)
    for r in range(spec["nrows"]):
        y = -(oy + r * PITCH)
        for x in (left, right):
            _label(vb, plib.row_letter(r + 1), x, y, z, mirrored)
    # The shell model is anchored at the footprint origin (hole 1,1), the scene is built in board coordinates
    body = " ".join(vb.nodes)
    vb.nodes = [f"Transform {{ translation {-ox:.3f} {oy:.3f} 0 children [\n{body}\n] }}"]
    vb.save(wrl_path)


# ---------------------------------------------------------------------------
# Exports
# ---------------------------------------------------------------------------


def _strip_copper(text: str, keep_vias: Sequence[Point]) -> str:
    keep = set(keep_vias)
    drop = []
    for tag, start, end in _top_level_spans(text):
        if tag == "zone":
            drop.append((start, end))
        elif tag == "via":
            m = re.search(r"\(at\s+([-\d.]+)\s+([-\d.]+)", text[start:end])
            if _key(float(m.group(1)), float(m.group(2))) not in keep:
                drop.append((start, end))
    for start, end in reversed(drop):
        text = text[:start] + text[end:]
    return text


def _render_copy(text: str, wrl_path: pathlib.Path, libs_dir: pathlib.Path, fp_name: str) -> str:
    """Bare board plus component models, with the perfboard shell swapped for the wiring scene."""
    drop, swapped = [], text
    for tag, start, end in _top_level_spans(text):
        if tag in ("segment", "via", "zone", "arc"):
            drop.append((start, end))
    for start, end in reversed(drop):
        swapped = swapped[:start] + swapped[end:]
    old = f"${{KIPRJMOD}}/../libs/PYNQSDR.3dshapes/{fp_name}_Shell.wrl"
    assert old in swapped, f"perfboard shell model {old} not found"
    swapped = swapped.replace(old, str(wrl_path))
    return swapped.replace("${KIPRJMOD}/../libs", str(libs_dir))


def export_2d(stem: str, pcb_text: str, project_dir: pathlib.Path, slug: str, work: pathlib.Path) -> None:
    pcb = work / f"{stem}.kicad_pcb"
    pcb.write_text(pcb_text, encoding="utf-8")
    for suffix, layers, extra in (
        ("wiring", "Eco1.User,F.Cu,F.Mask,F.SilkS,F.Fab,Edge.Cuts", []),
        ("wiring-bottom", "Eco1.User,B.Cu,B.Mask,B.SilkS,B.Fab,Edge.Cuts", ["--mirror"]),
    ):
        svg = work / f"{suffix}.svg"
        ke.run_cmd(
            [str(ke.KICAD_CLI), "pcb", "export", "svg", "--mode-single", *extra, "--page-size-mode", "1",
             "--exclude-drawing-sheet", "-l", layers, "-o", str(svg), str(pcb)]
        )
        ke.normalize_svg(svg, target_width_px=1000, is_board=True, pad_mm=3.5)
        ke.svg_to_png(svg, IMG_DIR / f"pynq-sdr-{slug}-{suffix}.png", width_px=2200)


_COMPOSE = (
    "import sys; from PIL import Image; "
    "im = Image.open(sys.argv[1]).convert('RGBA'); "
    "bb = im.getchannel('A').getbbox(); "
    "edge = bb[0] <= 2 or bb[1] <= 2 or bb[2] >= im.width - 2 or bb[3] >= im.height - 2; "
    "cv = Image.new('RGBA', im.size, (250, 249, 245, 255)); "
    "cv.alpha_composite(im); "
    "out = cv.convert('RGB'); "
    "out = out.crop((max(0, bb[0] - 40), max(0, bb[1] - 40), min(im.width, bb[2] + 40), min(im.height, bb[3] + 40))); "
    "out.save(sys.argv[2], optimize=True); "
    "print('CLIPPED' if edge else 'FIT', (bb[2] - bb[0]) / im.width, (bb[3] - bb[1]) / im.height)"
)


def _shot(pcb: pathlib.Path, side: str, out_png: pathlib.Path, work: pathlib.Path, zoom: float, quality: str, scale: int) -> Tuple[str, float]:
    """One render on a warm paper background; returns FIT/CLIPPED and the share of the frame used."""
    raw = work / "raw.png"
    ke.run_cmd(
        [str(ke.KICAD_CLI), "pcb", "render", "--quality", quality, "--background", "transparent",
         "--side", "top" if side == "F" else "bottom", "--perspective",
         "--rotate", "-24,0,0", "-w", str(2400 // scale), "-h", str(2000 // scale), "--zoom", f"{zoom:.3f}",
         "-o", str(raw), str(pcb)]
    )
    state, fw, fh = ke.run_cmd([str(ke.SYS_PYTHON), "-c", _COMPOSE, str(raw), str(out_png)]).stdout.split()
    return state, max(float(fw), float(fh))


def render_3d(pcb: pathlib.Path, side: str, out_png: pathlib.Path, work: pathlib.Path) -> None:
    zoom, fits, clips = 0.9, 0.0, 0.0
    for _ in range(10):
        # Framing is found on quick drafts of the same aspect ratio
        state, fill = _shot(pcb, side, work / "draft.png", work, zoom, "basic", 4)
        if state == "FIT":
            fits = zoom
            if fill > 0.86:
                break
        else:
            clips = zoom
        if fits and clips:
            zoom = (fits + clips) / 2
        else:
            zoom *= 0.8 if state == "CLIPPED" else min(1.25, 0.93 / fill)
    zoom = fits or zoom
    # The floor shadow of the final render can reach slightly further than in the draft
    for _ in range(3):
        if _shot(pcb, side, out_png, work, zoom, "high", 1)[0] == "FIT":
            return
        zoom *= 0.94
    raise RuntimeError(f"cannot frame {out_png.name}")


def process(stem: str, render: bool = True) -> List[Link]:
    board_code, slug = SLUGS[stem]
    pcb_path = SCHEM_ROOT / stem / f"{stem}.kicad_pcb"
    brd = load_board(pcb_path)
    links = extract_links(brd)
    route_3d(brd, links)
    text = pcb_path.read_text(encoding="utf-8")
    signal_vias = [p for l in links for p in (l.a, l.b) if p in brd.vias]
    with tempfile.TemporaryDirectory(dir=SCHEM_ROOT) as td:
        work = pathlib.Path(td)
        export_2d(stem, _strip_copper(text, signal_vias), pcb_path.parent, slug, work)
        if render:
            for side, view in (("F", "top"), ("B", "bottom")):
                wrl = work / f"wiring-{view}.wrl"
                build_scene(brd, links, board_code, side, wrl)
                pcb = work / f"{view}.kicad_pcb"
                pcb.write_text(_render_copy(text, wrl, plib.LIBS_DIR, plib.PERF_SPECS[board_code]["fp_name"]), encoding="utf-8")
                shutil.copy(pcb_path.with_suffix(".kicad_pro"), pcb.with_suffix(".kicad_pro"))
                render_3d(pcb, side, IMG_DIR / f"pynq-sdr-{slug}-3d-wiring-{view}.png", work)
    for side in ("F", "B"):
        wires = [l for l in links if l.side == side and not l.bus]
        buses = [l for l in links if l.side == side and l.bus]
        deepest = max((abs(w.z) for w in wires), default=0.0)
        print(f"    {stem} {side}: {len(wires)} wires, {len(buses)} solder buses, outer tier |z|={deepest:.2f}, bowed {sum(1 for w in wires if w.bow)}")
    return links


def main() -> None:
    only = [a for a in sys.argv[1:] if not a.startswith("--")]
    for stem in only or SLUGS:
        process(stem, render="--skip-3d" not in sys.argv)


if __name__ == "__main__":
    main()
