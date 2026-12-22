#!/usr/bin/env python3
"""2.54 mm FR4 Perfboard Placement, Validation & On-Grid 2-Layer Router for `PYNQ_SDR` (KiCad 11).

Guarantees by construction:
  1. 100% of component THT pads land on integer `(col, row)` holes of `SKV230` / `SKV232` / `SKV173`
     with zero shared-hole collisions.
  2. 100% of signal vias and `GND` stitching vias land strictly on unoccupied integer `(col, row)`
     matrix holes (`0 off-grid vias`), never underneath IC adapters, COTS modules, or toroids.
  3. Inter-row / inter-column corridors (`1.27 mm` half-grid) preserve >= 0.295 mm pad-to-track
     clearance while keeping unoccupied matrix holes open.
"""

from __future__ import annotations

from collections import defaultdict
import heapq
import math
import re
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

from kipy.proto.board.board_types_pb2 import BoardLayer as BL
from kipy_engine11 import KipyBoard, v2
import pynqsdr_lib11 as plib

PITCH = plib.PITCH
HALF_PITCH = round(PITCH * 0.5, 4)
# Footprint prefixes whose body touches the board, leaving no room for a top-side wire
FLAT_PARTS = ("KF301", "SMA_", "C_Film", "BPF_", "Shield_Wall")

_MOD_FAB_CACHE: Dict[str, Tuple[List[Tuple[float, float, float, float]], Tuple[float, float, float, float]]] = {}


def _load_mod_fab_geometry(
    fp_entry_name: str,
) -> Tuple[List[Tuple[float, float, float, float]], Tuple[float, float, float, float]]:
    """Parse local-space `F.Fab` segments and bounding box from `PYNQSDR.pretty/<fp>.kicad_mod`."""
    if fp_entry_name in _MOD_FAB_CACHE:
        return _MOD_FAB_CACHE[fp_entry_name]
    mod_path = plib.PRETTY_DIR / f"{fp_entry_name}.kicad_mod"
    segs: List[Tuple[float, float, float, float]] = []
    xs: List[float] = []
    ys: List[float] = []
    if mod_path.exists():
        txt = mod_path.read_text(encoding="utf-8")
        for s1, s2, e1, e2 in re.findall(
            r'\(fp_rect\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\).*?\(layer\s+"F\.Fab"\)',
            txt,
        ):
            x1, y1, x2, y2 = float(s1), float(s2), float(e1), float(e2)
            lx1, lx2 = min(x1, x2), max(x1, x2)
            ly1, ly2 = min(y1, y2), max(y1, y2)
            segs.extend(
                [
                    (lx1, ly1, lx2, ly1),
                    (lx2, ly1, lx2, ly2),
                    (lx2, ly2, lx1, ly2),
                    (lx1, ly2, lx1, ly1),
                ]
            )
            xs.extend([lx1, lx2])
            ys.extend([ly1, ly2])
        for c1, c2, e1, e2 in re.findall(
            r'\(fp_circle\s+\(center\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\).*?\(layer\s+"F\.Fab"\)',
            txt,
        ):
            cx, cy, ex, ey = float(c1), float(c2), float(e1), float(e2)
            rad = math.hypot(ex - cx, ey - cy)
            pts = [
                (cx + rad * math.cos(k * math.pi / 6.0), cy + rad * math.sin(k * math.pi / 6.0))
                for k in range(12)
            ]
            for k in range(12):
                p0, p1 = pts[k], pts[(k + 1) % 12]
                segs.append((p0[0], p0[1], p1[0], p1[1]))
            xs.extend([cx - rad, cx + rad])
            ys.extend([cy - rad, cy + rad])
        for s1, s2, e1, e2 in re.findall(
            r'\(fp_line\s+\(start\s+([-\d.]+)\s+([-\d.]+)\)\s+\(end\s+([-\d.]+)\s+([-\d.]+)\).*?\(layer\s+"F\.Fab"\)',
            txt,
        ):
            x1, y1, x2, y2 = float(s1), float(s2), float(e1), float(e2)
            segs.append((x1, y1, x2, y2))
            xs.extend([x1, x2])
            ys.extend([y1, y2])
    bbox = (min(xs), min(ys), max(xs), max(ys)) if xs else (-0.8, -0.8, 0.8, 0.8)
    _MOD_FAB_CACHE[fp_entry_name] = (segs, bbox)
    return (segs, bbox)


def _rect_overlaps(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float]) -> bool:
    return not (a[2] <= b[0] or a[0] >= b[2] or a[3] <= b[1] or a[1] >= b[3])


def _seg_intersects_rect(
    x1: float, y1: float, x2: float, y2: float, r: Tuple[float, float, float, float]
) -> bool:
    rx1, ry1, rx2, ry2 = r
    if max(x1, x2) < rx1 or min(x1, x2) > rx2 or max(y1, y2) < ry1 or min(y1, y2) > ry2:
        return False
    # Liang-Barsky parametric segment-box clip
    dx, dy = x2 - x1, y2 - y1
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x1 - rx1), (dx, rx2 - x1), (-dy, y1 - ry1), (dy, ry2 - y1)):
        if abs(p) < 1e-9:
            if q < 0.0:
                return False
        else:
            t = q / p
            if p < 0.0:
                if t > t1:
                    return False
                if t > t0:
                    t0 = t
            else:
                if t < t0:
                    return False
                if t < t1:
                    t1 = t
    return t0 <= t1


class PerfboardPcbHelper:
    """Grid-exact 2.54 mm FR4 perfboard layout & 2-layer corridor router over `KipyBoard`."""

    def __init__(self, brd: KipyBoard, board_code: str) -> None:
        if board_code not in plib.PERF_SPECS:
            raise KeyError(f"Unknown perfboard code {board_code!r}")
        self.brd = brd
        self.board_code = board_code
        self.spec = plib.PERF_SPECS[board_code]
        self.ex1, self.ey1, self.ex2, self.ey2 = self.spec["edge"]
        self.ox, self.oy = self.spec["origin"]
        self.ncols: int = int(self.spec["ncols"])
        self.nrows: int = int(self.spec["nrows"])
        self.gx_max = 2 * (self.ncols - 1)
        self.gy_max = 2 * (self.nrows - 1)

        self.body_keepout_holes: Set[Tuple[int, int]] = set()
        self.pad_hole_owner: Dict[Tuple[int, int], Tuple[str, str, str]] = {}
        self.pad_gxy_net: Dict[Tuple[int, int], str] = {}
        self.net_pads: Dict[str, List[Tuple[int, int]]] = defaultdict(list)
        self.occ: Dict[Tuple[int, int, int], str] = {}
        self.placed_meta: Dict[str, Tuple[float, float, float, float, float]] = {}
        self.extra_mechanical_meta: List[Tuple[str, str, float, float, float]] = []
        self.via_holes: Set[Tuple[int, int]] = set()
        self.bottom_only_pads: Set[Tuple[int, int]] = set()
        self.emitted_tracks: List[Tuple[float, float, float, float, int]] = []
        self.sig_via_count = 0
        self.gnd_via_count = 0

    def hole_xy(self, col: int, row: int) -> Tuple[float, float]:
        if not (1 <= col <= self.ncols and 1 <= row <= self.nrows):
            raise ValueError(
                f"Hole ({col}, {row}) outside {self.board_code} ({self.ncols}x{self.nrows})"
            )
        return (round(self.ox + (col - 1) * PITCH, 4), round(self.oy + (row - 1) * PITCH, 4))

    def gxy_to_mm(self, gx: int, gy: int) -> Tuple[float, float]:
        return (round(self.ox + gx * HALF_PITCH, 4), round(self.oy + gy * HALF_PITCH, 4))

    def reserve_holes(self, c1: int, r1: int, c2: int, r2: int) -> None:
        for c in range(min(c1, c2), max(c1, c2) + 1):
            for r in range(min(r1, r2), max(r1, r2) + 1):
                if 1 <= c <= self.ncols and 1 <= r <= self.nrows:
                    self.body_keepout_holes.add((c, r))

    def place_grid(
        self,
        ref: str,
        col: int,
        row: int,
        angle_deg: float = 0.0,
        ref_dx: float = 0.0,
        ref_dy: float = -2.3,
        ref_size_mm: float = 1.10,
        body_span: Optional[Tuple[int, int, int, int]] = None,
    ) -> Tuple[float, float]:
        hx, hy = self.hole_xy(col, row)
        self.brd.place_fp(
            ref,
            hx,
            hy,
            angle_deg=angle_deg,
            ref_dx=ref_dx,
            ref_dy=ref_dy,
            ref_size_mm=ref_size_mm,
            hide_ref=True,
        )
        self.placed_meta[ref] = (hx, hy, angle_deg, ref_dx, ref_dy)
        if body_span is not None:
            dc1, dr1, dc2, dr2 = body_span
            self.reserve_holes(col + dc1, row + dr1, col + dc2, row + dr2)
        return (hx, hy)

    def commit_and_index(
        self,
        extra_mechanicals: Sequence[Tuple[str, str, float, float, float]] = (),
    ) -> None:
        """Commit component placements, add FR4 shell + Edge.Cuts, and verify 100% pad grid alignment."""
        self.brd.commit_placements()
        self.brd.edge_rect(self.ex1, self.ey1, self.ex2, self.ey2)
        self.brd.place_mechanical(f"PYNQSDR:{self.spec['fp_name']}", "H1", self.ox, self.oy)
        for lib_fp, mref, mx, my, mang in extra_mechanicals:
            self.brd.place_mechanical(lib_fp, mref, mx, my, angle_deg=mang)
            self.extra_mechanical_meta.append((lib_fp, mref, mx, my, mang))

        # Block 4 corner holes near M2.5 brass standoffs
        for cc in (1, self.ncols):
            for rr in (1, self.nrows):
                gx, gy = 2 * (cc - 1), 2 * (rr - 1)
                self.occ[(gx, gy, 0)] = "__MOUNT__"
                self.occ[(gx, gy, 1)] = "__MOUNT__"
                self.body_keepout_holes.add((cc, rr))

        for ref, fp in sorted(self.brd.fps.items()):
            for p in fp.definition.pads:
                px = p.position.x / 1e6
                py = p.position.y / 1e6
                fc = (px - self.ox) / PITCH + 1.0
                fr = (py - self.oy) / PITCH + 1.0
                c = int(round(fc))
                r = int(round(fr))
                if abs(fc - c) > 0.02 or abs(fr - r) > 0.02:
                    raise ValueError(
                        f"[{self.board_code}] Off-grid pad {ref}.{p.number} at ({px:.3f}, {py:.3f}) -> col={fc:.3f}, row={fr:.3f}"
                    )
                if not (1 <= c <= self.ncols and 1 <= r <= self.nrows):
                    raise ValueError(
                        f"[{self.board_code}] Pad {ref}.{p.number} at hole ({c}, {r}) outside {self.ncols}x{self.nrows}"
                    )
                net_name = p.net.name
                if not net_name:
                    raise ValueError(f"[{self.board_code}] Unconnected pad {ref}.{p.number} has empty net!")
                if (c, r) in self.pad_hole_owner:
                    prev_ref, prev_pin, prev_net = self.pad_hole_owner[(c, r)]
                    raise ValueError(
                        f"[{self.board_code}] Hole collision at ({c}, {r}): "
                        f"{ref}.{p.number} ({net_name}) overlaps {prev_ref}.{prev_pin} ({prev_net})"
                    )
                self.pad_hole_owner[(c, r)] = (ref, p.number, net_name)
                gx, gy = 2 * (c - 1), 2 * (r - 1)
                self.pad_gxy_net[(gx, gy)] = net_name
                if (gx, gy) not in self.net_pads[net_name]:
                    self.net_pads[net_name].append((gx, gy))
                # Plated-through pad owns both F.Cu (0) and B.Cu (1)
                self.occ[(gx, gy, 0)] = net_name
                self.occ[(gx, gy, 1)] = net_name

        self._block_top_under_flat_parts(extra_mechanicals)

    def _block_top_under_flat_parts(self, extra_mechanicals: Sequence[Tuple[str, str, float, float, float]]) -> None:
        """No top-side wire can run under a part sitting flat on the board; its pads are wired from below."""
        parts = [
            (fp.definition.id.name, fp.position.x / 1e6, fp.position.y / 1e6, self.placed_meta.get(ref, (0, 0, 0.0))[2])
            for ref, fp in self.brd.fps.items()
        ]
        parts += [(lib_fp.split(":")[-1], mx, my, mang) for lib_fp, _, mx, my, mang in extra_mechanicals]
        for name, px, py, ang in parts:
            if not name.startswith(FLAT_PARTS):
                continue
            _, (x0, y0, x1, y1) = _load_mod_fab_geometry(name)
            ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
            xs = [px + x * ca + y * sa for x in (x0, x1) for y in (y0, y1)]
            ys = [py - x * sa + y * ca for x in (x0, x1) for y in (y0, y1)]
            for gx in range(self.gx_max + 1):
                for gy in range(self.gy_max + 1):
                    x, y = self.gxy_to_mm(gx, gy)
                    if min(xs) - 0.1 <= x <= max(xs) + 0.1 and min(ys) - 0.1 <= y <= max(ys) + 0.1:
                        self.occ[(gx, gy, 0)] = "__FLAT__"
                        if (gx, gy) in self.pad_gxy_net:
                            self.bottom_only_pads.add((gx, gy))

    def _segment_width(self, gx1: int, gy1: int, gx2: int, gy2: int, net_name: str, base_w: float) -> float:
        """Choose `base_w` (`0.42 mm`) when perpendicular neighbors have no foreign THT pad, else `0.30 mm`."""
        if base_w <= 0.30:
            return 0.30
        if gy1 == gy2:
            lo, hi = min(gx1, gx2), max(gx1, gx2)
            for gx in range(lo, hi + 1):
                for dgy in (-1, 1):
                    pnet = self.pad_gxy_net.get((gx, gy1 + dgy))
                    if pnet is not None and pnet != net_name:
                        return 0.30
        else:
            lo, hi = min(gy1, gy2), max(gy1, gy2)
            for gy in range(lo, hi + 1):
                for dgx in (-1, 1):
                    pnet = self.pad_gxy_net.get((gx1 + dgx, gy))
                    if pnet is not None and pnet != net_name:
                        return 0.30
        return base_w

    def _would_choke_foreign_pad(self, nx: int, ny: int, lyr: int, net_name: str) -> Tuple[bool, bool]:
        """Return `(chokes_pad, touches_foreign_doorway)` for candidate step `(nx, ny, lyr)`."""
        touches = False
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            fx, fy = nx + dx, ny + dy
            fnet = self.pad_gxy_net.get((fx, fy))
            if fnet is None or fnet == net_name:
                continue
            touches = True
            # Count how many escape doorways `(fx+ex, fy+ey, el)` remain usable for `fnet`
            # if `(nx, ny, lyr)` becomes occupied by `net_name`.
            free_exits = 0
            for ex, ey in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                qx, qy = fx + ex, fy + ey
                if not (0 <= qx <= self.gx_max and 0 <= qy <= self.gy_max):
                    continue
                for el in (0, 1):
                    if qx == nx and qy == ny and el == lyr:
                        continue
                    q_owner = self.occ.get((qx, qy, el))
                    if q_owner is None or q_owner == fnet:
                        free_exits += 1
            if free_exits == 0:
                return (True, True)
        return (False, touches)

    def _route_single_net(self, net_name: str, mode: str = "sig") -> None:
        pads = self.net_pads.get(net_name, [])
        if len(pads) <= 1:
            return

        pad_set = set(pads)
        base_w = 0.42 if mode in ("rf", "pwr", "gnd") else (0.34 if mode == "clk" else 0.30)

        # Seed tree with first pad (both F.Cu and B.Cu are connected through the THT barrel)
        p0 = pads[0]
        tree_nodes: Set[Tuple[int, int, int]] = {(p0[0], p0[1], 0), (p0[0], p0[1], 1)}
        if p0 in self.bottom_only_pads:
            tree_nodes.discard((p0[0], p0[1], 0))
        remaining: Set[Tuple[int, int]] = set(pads[1:])

        while remaining:
            # Multi-source Dijkstra from `tree_nodes` to nearest unreached pad in `remaining`
            dist: Dict[Tuple[int, int, int, int], int] = {}
            parent: Dict[Tuple[int, int, int, int], Optional[Tuple[int, int, int, int]]] = {}
            pq: List[Tuple[int, int, int, int, int]] = []

            for gx, gy, lyr in tree_nodes:
                st = (gx, gy, lyr, 0)
                dist[st] = 0
                parent[st] = None
                heapq.heappush(pq, (0, gx, gy, lyr, 0))

            goal_state: Optional[Tuple[int, int, int, int]] = None
            goal_pad: Optional[Tuple[int, int]] = None

            while pq:
                d, gx, gy, lyr, pdir = heapq.heappop(pq)
                st = (gx, gy, lyr, pdir)
                if d != dist.get(st):
                    continue
                if (gx, gy) in remaining:
                    goal_state = st
                    goal_pad = (gx, gy)
                    break

                # 1) Planar steps (1=E, 2=W, 3=S, 4=N)
                for ndir, dgx, dgy in ((1, 1, 0), (2, -1, 0), (3, 0, 1), (4, 0, -1)):
                    nx, ny = gx + dgx, gy + dgy
                    if not (0 <= nx <= self.gx_max and 0 <= ny <= self.gy_max):
                        continue
                    owner = self.occ.get((nx, ny, lyr))
                    if owner is not None and owner != net_name:
                        continue

                    chokes, touches_door = False, False
                    if (nx, ny) not in pad_set:
                        chokes, touches_door = self._would_choke_foreign_pad(nx, ny, lyr, net_name)
                        if chokes:
                            continue

                    if mode == "rf":
                        step_cost = 9 if lyr == 0 else 18
                    elif mode == "gnd":
                        step_cost = 9 if lyr == 1 else 16
                    else:
                        horiz = dgy == 0
                        pref_lyr = 0 if horiz else 1
                        step_cost = 10 if lyr == pref_lyr else 18

                    # Prefer inter-row / inter-column corridors over open integer holes
                    if nx % 2 == 0 and ny % 2 == 0 and (nx, ny) not in pad_set:
                        step_cost += 7
                    if touches_door:
                        step_cost += 28
                    if pdir != 0 and pdir != ndir:
                        step_cost += 3

                    nd = d + step_cost
                    nst = (nx, ny, lyr, ndir)
                    if nd < dist.get(nst, 10**9):
                        dist[nst] = nd
                        parent[nst] = st
                        heapq.heappush(pq, (nd, nx, ny, lyr, ndir))

                # 2) Layer transition (`F.Cu <-> B.Cu`) ONLY at THT pads of `net_name` OR open integer holes!
                other_lyr = 1 - lyr
                if (gx, gy) in pad_set:
                    if other_lyr == 0 and (gx, gy) in self.bottom_only_pads:
                        continue
                    nd = d
                    nst = (gx, gy, other_lyr, 0)
                    if nd < dist.get(nst, 10**9):
                        dist[nst] = nd
                        parent[nst] = st
                        heapq.heappush(pq, (nd, gx, gy, other_lyr, 0))
                elif gx % 2 == 0 and gy % 2 == 0:
                    c_hole, r_hole = gx // 2 + 1, gy // 2 + 1
                    if (c_hole, r_hole) not in self.body_keepout_holes:
                        o0 = self.occ.get((gx, gy, 0))
                        o1 = self.occ.get((gx, gy, 1))
                        if (o0 is None or o0 == net_name) and (o1 is None or o1 == net_name):
                            ch0, _ = self._would_choke_foreign_pad(gx, gy, 0, net_name)
                            ch1, _ = self._would_choke_foreign_pad(gx, gy, 1, net_name)
                            if not ch0 and not ch1:
                                nd = d + 22
                                nst = (gx, gy, other_lyr, 0)
                                if nd < dist.get(nst, 10**9):
                                    dist[nst] = nd
                                    parent[nst] = st
                                    heapq.heappush(pq, (nd, gx, gy, other_lyr, 0))

            if goal_state is None or goal_pad is None:
                raise RuntimeError(
                    f"[{self.board_code}] Router could not connect net {net_name!r} "
                    f"(remaining pads: {[(gx // 2 + 1, gy // 2 + 1) for gx, gy in sorted(remaining)]})"
                )

            # Reconstruct path
            chain: List[Tuple[int, int, int]] = []
            cur: Optional[Tuple[int, int, int, int]] = goal_state
            while cur is not None:
                chain.append((cur[0], cur[1], cur[2]))
                cur = parent[cur]
            chain.reverse()

            # Commit occupancy, vias, and merged collinear track segments
            i = 0
            while i < len(chain):
                gx, gy, lyr = chain[i]
                self.occ[(gx, gy, lyr)] = net_name
                tree_nodes.add((gx, gy, lyr))
                if (gx, gy) in pad_set and not (lyr == 1 and (gx, gy) in self.bottom_only_pads):
                    tree_nodes.add((gx, gy, 1 - lyr))
                i += 1

            # Emit vias at non-pad layer changes and merge collinear runs on same layer
            seg_start = chain[0]
            for idx in range(1, len(chain)):
                prev = chain[idx - 1]
                curr = chain[idx]
                if curr[2] != prev[2]:
                    # Flush current planar run if non-trivial
                    if (seg_start[0], seg_start[1]) != (prev[0], prev[1]):
                        self._emit_track(seg_start, prev, net_name, base_w)
                    # Place on-grid via if `(prev[0], prev[1])` is not already a THT pad
                    if (prev[0], prev[1]) not in pad_set:
                        vx, vy = self.gxy_to_mm(prev[0], prev[1])
                        self.brd.via(vx, vy, net_name, dia_mm=1.20, drill_mm=0.60)
                        self.occ[(prev[0], prev[1], 0)] = net_name
                        self.occ[(prev[0], prev[1], 1)] = net_name
                        tree_nodes.add((prev[0], prev[1], 0))
                        tree_nodes.add((prev[0], prev[1], 1))
                        self.via_holes.add((prev[0] // 2 + 1, prev[1] // 2 + 1))
                        self.sig_via_count += 1
                    seg_start = curr
                else:
                    # Check if `curr` bends relative to `seg_start -> prev`
                    dx0, dy0 = prev[0] - seg_start[0], prev[1] - seg_start[1]
                    dx1, dy1 = curr[0] - prev[0], curr[1] - prev[1]
                    if (dx0 != 0 and dy1 != 0) or (dy0 != 0 and dx1 != 0):
                        self._emit_track(seg_start, prev, net_name, base_w)
                        seg_start = prev
            if (seg_start[0], seg_start[1]) != (chain[-1][0], chain[-1][1]) and seg_start[2] == chain[-1][2]:
                self._emit_track(seg_start, chain[-1], net_name, base_w)

            remaining.discard(goal_pad)
            if goal_pad not in self.bottom_only_pads:
                tree_nodes.add((goal_pad[0], goal_pad[1], 0))
            tree_nodes.add((goal_pad[0], goal_pad[1], 1))

    def _emit_track(
        self,
        a: Tuple[int, int, int],
        b: Tuple[int, int, int],
        net_name: str,
        base_w: float,
    ) -> None:
        w = self._segment_width(a[0], a[1], b[0], b[1], net_name, base_w)
        lyr = BL.BL_F_Cu if a[2] == 0 else BL.BL_B_Cu
        x1, y1 = self.gxy_to_mm(a[0], a[1])
        x2, y2 = self.gxy_to_mm(b[0], b[1])
        self.brd.track(v2(x1, y1), v2(x2, y2), net_name, layer=lyr, width_mm=w)
        self.emitted_tracks.append((x1, y1, x2, y2, a[2], w))

    def route_all_nets(
        self,
        priority_rf_nets: Iterable[str] = (),
        priority_clk_nets: Iterable[str] = (),
        power_nets: Iterable[str] = (),
    ) -> None:
        def _resolve_list(names: Iterable[str]) -> List[str]:
            out: List[str] = []
            for raw in names:
                for cand in (raw, f"/{raw.lstrip('/')}", raw.lstrip("/")):
                    if cand in self.net_pads and cand != "GND" and cand not in out:
                        out.append(cand)
            return out

        rf_list = _resolve_list(priority_rf_nets)
        clk_list = [n for n in _resolve_list(priority_clk_nets) if n not in rf_list]
        pwr_list = _resolve_list(power_nets)
        pwr_set = set(pwr_list)
        done: Set[str] = set()

        for n in rf_list:
            self._route_single_net(n, mode="rf")
            done.add(n)

        for n in clk_list:
            self._route_single_net(n, mode="clk")
            done.add(n)

        # Remaining non-power, non-GND nets ordered from most compact span to widest span
        other_sigs = [
            n for n in self.net_pads if n not in done and n not in pwr_set and n != "GND"
        ]

        def _span_key(net: str) -> Tuple[int, str]:
            pts = self.net_pads[net]
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            return ((max(xs) - min(xs)) + (max(ys) - min(ys)), net)

        for n in sorted(other_sigs, key=_span_key):
            self._route_single_net(n, mode="sig")
            done.add(n)

        for n in pwr_list:
            if n not in done:
                self._route_single_net(n, mode="pwr")
                done.add(n)

        # Catch any undeclared power net before GND
        for n in sorted(self.net_pads):
            if n not in done and n != "GND":
                self._route_single_net(n, mode="pwr")
                done.add(n)

        if "GND" in self.net_pads:
            self._route_single_net("GND", mode="gnd")

    def finish_with_gnd_pour_and_stitching(self, stitch_mod: int = 3) -> Tuple[int, int]:
        """Add dual-sided `F.Cu` + `B.Cu` RF `GND` planes stitched by strictly on-grid `GND` vias."""
        self.brd.gnd_zone(
            self.ex1 + 0.65,
            self.ey1 + 0.65,
            self.ex2 - 0.65,
            self.ey2 - 0.65,
            net_name="GND",
            layers=(BL.BL_F_Cu, BL.BL_B_Cu),
            clearance_mm=0.35,
            min_thick_mm=0.22,
        )

        for r in range(2, self.nrows):
            for c in range(2, self.ncols):
                if (c + r) % stitch_mod != 0:
                    continue
                if (c, r) in self.body_keepout_holes:
                    continue
                gx, gy = 2 * (c - 1), 2 * (r - 1)
                if (gx, gy, 0) in self.occ or (gx, gy, 1) in self.occ:
                    continue
                hx, hy = self.hole_xy(c, r)
                self.brd.via(hx, hy, "GND", dia_mm=1.15, drill_mm=0.55)
                self.occ[(gx, gy, 0)] = "GND"
                self.occ[(gx, gy, 1)] = "GND"
                self.via_holes.add((c, r))
                self.gnd_via_count += 1

        self._place_clean_ref_labels()
        self.brd.finish()
        return (self.sig_via_count, self.gnd_via_count)

    def _place_clean_ref_labels(self) -> None:
        """Deterministically place collision-free `F.Fab` + mirrored `B.Fab` Reference labels with strict edge clearances."""
        def _xform(lx: float, ly: float, ox: float, oy: float, ang_deg: float) -> Tuple[float, float]:
            rad = math.radians(ang_deg)
            ca, sa = math.cos(rad), math.sin(rad)
            return (ox + lx * ca + ly * sa, oy - lx * sa + ly * ca)

        def _pt_seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
            dx, dy = x2 - x1, y2 - y1
            l2 = dx * dx + dy * dy
            if l2 < 1e-12:
                return math.hypot(px - x1, py - y1)
            t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
            return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))

        def _seg_seg_dist(ax1: float, ay1: float, ax2: float, ay2: float, bx1: float, by1: float, bx2: float, by2: float) -> float:
            def _ccw(px: float, py: float, qx: float, qy: float, rx: float, ry: float) -> float:
                return (qx - px) * (ry - py) - (qy - py) * (rx - px)
            c1 = _ccw(ax1, ay1, ax2, ay2, bx1, by1)
            c2 = _ccw(ax1, ay1, ax2, ay2, bx2, by2)
            c3 = _ccw(bx1, by1, bx2, by2, ax1, ay1)
            c4 = _ccw(bx1, by1, bx2, by2, ax2, ay2)
            if ((c1 > 0 and c2 < 0) or (c1 < 0 and c2 > 0)) and ((c3 > 0 and c4 < 0) or (c3 < 0 and c4 > 0)):
                return 0.0
            return min(
                _pt_seg_dist(ax1, ay1, bx1, by1, bx2, by2),
                _pt_seg_dist(ax2, ay2, bx1, by1, bx2, by2),
                _pt_seg_dist(bx1, by1, ax1, ay1, ax2, ay2),
                _pt_seg_dist(bx2, by2, ax1, ay1, ax2, ay2),
            )

        def _seg_rect_dist(sx1: float, sy1: float, sx2: float, sy2: float, r: Tuple[float, float, float, float]) -> float:
            rx1, ry1, rx2, ry2 = r
            if _seg_intersects_rect(sx1, sy1, sx2, sy2, r):
                return 0.0
            return min(
                _seg_seg_dist(sx1, sy1, sx2, sy2, rx1, ry1, rx2, ry1),
                _seg_seg_dist(sx1, sy1, sx2, sy2, rx2, ry1, rx2, ry2),
                _seg_seg_dist(sx1, sy1, sx2, sy2, rx2, ry2, rx1, ry2),
                _seg_seg_dist(sx1, sy1, sx2, sy2, rx1, ry2, rx1, ry1),
            )

        all_fab_segs: List[Tuple[float, float, float, float]] = []
        comp_boxes: Dict[str, Tuple[float, float, float, float]] = {}
        target_hints: Dict[str, Tuple[float, float]] = {}

        for ref, (hx, hy, ang, hdx, hdy) in sorted(self.placed_meta.items()):
            fp = self.brd.fps[ref]
            entry_name = fp.definition.proto.id.entry_name
            lsegs, _ = _load_mod_fab_geometry(entry_name)
            pts_x: List[float] = []
            pts_y: List[float] = []
            for sx1, sy1, sx2, sy2 in lsegs:
                wx1, wy1 = _xform(sx1, sy1, hx, hy, ang)
                wx2, wy2 = _xform(sx2, sy2, hx, hy, ang)
                all_fab_segs.append((wx1, wy1, wx2, wy2))
                pts_x.extend([wx1, wx2])
                pts_y.extend([wy1, wy2])
            for p in fp.definition.pads:
                pts_x.append(p.position.x / 1e6)
                pts_y.append(p.position.y / 1e6)
            bx1 = max(self.ex1 + 0.6, min(pts_x))
            by1 = max(self.ey1 + 0.6, min(pts_y))
            bx2 = min(self.ex2 - 0.6, max(pts_x))
            by2 = min(self.ey2 - 0.6, max(pts_y))
            comp_boxes[ref] = (bx1, by1, bx2, by2)
            target_hints[ref] = (hx + hdx, hy + hdy)

        for lib_fp, mref, mx, my, mang in self.extra_mechanical_meta:
            entry_name = lib_fp.split(":")[-1]
            lsegs, _ = _load_mod_fab_geometry(entry_name)
            pts_x = []
            pts_y = []
            for sx1, sy1, sx2, sy2 in lsegs:
                wx1, wy1 = _xform(sx1, sy1, mx, my, mang)
                wx2, wy2 = _xform(sx2, sy2, mx, my, mang)
                all_fab_segs.append((wx1, wy1, wx2, wy2))
                pts_x.extend([wx1, wx2])
                pts_y.extend([wy1, wy2])
            if pts_x:
                comp_boxes[mref] = (
                    max(self.ex1 + 0.6, min(pts_x)),
                    max(self.ey1 + 0.6, min(pts_y)),
                    min(self.ex2 - 0.6, max(pts_x)),
                    min(self.ey2 - 0.6, max(pts_y)),
                )
                target_hints[mref] = (mx - 5.08, my - 1.27)

        # Spatial hash of circular obstacles (`2.54 mm` buckets) for O(1) lookup instead of O(N_holes)
        circ_buckets: Dict[Tuple[int, int], List[Tuple[float, float, float, float]]] = defaultdict(list)
        for ocx, ocy, orad, oclear in [
            (self.ex1 + 2.6, self.ey1 + 2.6, 2.25, 0.45),
            (self.ex2 - 2.6, self.ey1 + 2.6, 2.25, 0.45),
            (self.ex1 + 2.6, self.ey2 - 2.6, 2.25, 0.45),
            (self.ex2 - 2.6, self.ey2 - 2.6, 2.25, 0.45),
        ]:
            circ_buckets[(int(ocx // PITCH), int(ocy // PITCH))].append((ocx, ocy, orad, oclear))
        for r in range(1, self.nrows + 1):
            for c in range(1, self.ncols + 1):
                hx, hy = self.hole_xy(c, r)
                if (c, r) in self.pad_hole_owner:
                    obs_item = (hx, hy, 0.82, 0.42)
                elif (c, r) in self.via_holes:
                    obs_item = (hx, hy, 0.58, 0.34)
                else:
                    obs_item = (hx, hy, 0.45, 0.25)
                circ_buckets[(int(hx // PITCH), int(hy // PITCH))].append(obs_item)

        placed_label_rects: List[Tuple[float, float, float, float]] = []

        # Place smaller, tightly packed components first so large ICs/headers adapt effortlessly
        def _comp_area_key(ref_name: str) -> Tuple[float, str]:
            b = comp_boxes[ref_name]
            return ((b[2] - b[0]) * (b[3] - b[1]), ref_name)

        size_mm = 0.80
        th = 0.96
        step_xy = PITCH / 6.0  # Exact 1/6-pitch anchored to hole(1,1) -> hits exact 1.27 mm inter-row/col midpoints
        hx0, hy0 = self.hole_xy(1, 1)
        kx_min = math.ceil((self.ex1 + 0.85 - hx0) / step_xy)
        kx_max = math.floor((self.ex2 - 0.85 - hx0) / step_xy)
        all_cand_xs = [round(hx0 + k * step_xy, 4) for k in range(kx_min, kx_max + 1)]
        ky_min = math.ceil((self.ey1 + 0.85 - hy0) / step_xy)
        ky_max = math.floor((self.ey2 - 0.85 - hy0) / step_xy)
        all_cand_ys = [round(hy0 + k * step_xy, 4) for k in range(ky_min, ky_max + 1)]

        for ref in sorted(comp_boxes.keys(), key=_comp_area_key):
            bx1, by1, bx2, by2 = comp_boxes[ref]
            bcx, bcy = 0.5 * (bx1 + bx2), 0.5 * (by1 + by2)
            bw, bh = bx2 - bx1, by2 - by1
            is_large_mod = (bw >= 7.0 and bh >= 7.0)
            hint_x, hint_y = target_hints[ref]
            tw = len(ref) * 0.82 + 0.26
            hw, hh = 0.5 * tw, 0.5 * th

            best_score = 1e12
            best_xy: Optional[Tuple[float, float]] = None

            # Tier 1: strict edge clearances (`>=0.48mm` F.Fab, `>=0.38mm` copper tracks); Tier 2: relaxed fallback
            for fab_req, trk_req, search_radius in ((0.48, 0.38, 14.0), (0.44, 0.34, 22.0), (0.32, 0.24, 30.0)):
                xmin = max(self.ex1 + 0.85 + hw, bx1 - search_radius)
                xmax = min(self.ex2 - 0.85 - hw, bx2 + search_radius)
                if xmin > xmax:
                    continue
                cand_xs = [x for x in all_cand_xs if xmin <= x <= xmax]

                for ty in all_cand_ys:
                    if ty < by1 - search_radius or ty > by2 + search_radius:
                        continue
                    by_lo = int((ty - hh - 2.75) // PITCH)
                    by_hi = int((ty + hh + 2.75) // PITCH)
                    for tx in cand_xs:
                        lrect = (tx - hw, ty - hh, tx + hw, ty + hh)

                        # 1. Check already-placed labels
                        if any(_rect_overlaps(lrect, plr) for plr in placed_label_rects):
                            continue

                        # 2. Check circular obstacles via O(1) spatial hash
                        hit_circ = False
                        bx_lo = int((tx - hw - 2.75) // PITCH)
                        bx_hi = int((tx + hw + 2.75) // PITCH)
                        for bkx in range(bx_lo, bx_hi + 1):
                            for bky in range(by_lo, by_hi + 1):
                                for ocx, ocy, orad, oclear in circ_buckets.get((bkx, bky), ()):
                                    req = orad + oclear
                                    dx_c = max(lrect[0] - ocx, 0.0, ocx - lrect[2])
                                    dy_c = max(lrect[1] - ocy, 0.0, ocy - lrect[3])
                                    if dx_c * dx_c + dy_c * dy_c < req * req:
                                        hit_circ = True
                                        break
                                if hit_circ:
                                    break
                            if hit_circ:
                                break
                        if hit_circ:
                            continue

                        # 3. Never sit inside ANOTHER component's bounding box
                        if any(oref != ref and _rect_overlaps(lrect, ob) for oref, ob in comp_boxes.items()):
                            continue

                        # 4. Small parts must sit outside their own body; large modules may sit cleanly outside or centered inside
                        dx_box = max(bx1 - tx, 0.0, tx - bx2)
                        dy_box = max(by1 - ty, 0.0, ty - by2)
                        d_box = math.hypot(dx_box, dy_box)
                        if d_box < 1e-6 and not is_large_mod:
                            continue

                        # 5. Hard clearance from every `F.Fab` segment
                        fab_win = (lrect[0] - fab_req, lrect[1] - fab_req, lrect[2] + fab_req, lrect[3] + fab_req)
                        min_fab_d = 9.9
                        bad_fab = False
                        for sx1, sy1, sx2, sy2 in all_fab_segs:
                            if max(sx1, sx2) < fab_win[0] or min(sx1, sx2) > fab_win[2] or max(sy1, sy2) < fab_win[1] or min(sy1, sy2) > fab_win[3]:
                                continue
                            df = _seg_rect_dist(sx1, sy1, sx2, sy2, lrect)
                            if df < fab_req:
                                bad_fab = True
                                break
                            if df < min_fab_d:
                                min_fab_d = df
                        if bad_fab:
                            continue

                        # 6. Hard clearance from every `F.Cu` and `B.Cu` copper track edge (`half_width + trk_req`)
                        min_trk_d = 9.9
                        bad_trk = False
                        for tx1, ty1, tx2, ty2, _tlyr, tw_mm in self.emitted_tracks:
                            req_t = 0.5 * tw_mm + trk_req
                            if max(tx1, tx2) < lrect[0] - req_t or min(tx1, tx2) > lrect[2] + req_t or max(ty1, ty2) < lrect[1] - req_t or min(ty1, ty2) > lrect[3] + req_t:
                                continue
                            dt = _seg_rect_dist(tx1, ty1, tx2, ty2, lrect) - 0.5 * tw_mm
                            if dt < trk_req:
                                bad_trk = True
                                break
                            if dt < min_trk_d:
                                min_trk_d = dt
                        if bad_trk:
                            continue

                        score = 2.1 * d_box + 0.14 * math.hypot(tx - hint_x, ty - hint_y) + 0.05 * math.hypot(tx - bcx, ty - bcy)
                        if d_box < 1e-6 and is_large_mod:
                            # Mildly prefer just outside if very close, otherwise centered inside open module body
                            score += 4.5 + 0.15 * math.hypot(tx - bcx, ty - bcy)
                        # Bonus for generous extra clearance from lines and tracks
                        score -= 0.45 * min(min_fab_d, 1.1) + 0.35 * min(min_trk_d, 1.0)

                        if score < best_score:
                            best_score = score
                            best_xy = (tx, ty)

                if best_xy is not None:
                    break

            if best_xy is None:
                raise RuntimeError(f"[{self.board_code}] Could not place collision-free Reference label for {ref!r}")

            btx, bty = best_xy
            placed_label_rects.append((btx - hw - 0.65, bty - hh - 0.52, btx + hw + 0.65, bty + hh + 0.52))
            self.brd.text(ref, btx, bty, layer=BL.BL_F_Fab, size_mm=size_mm, thickness_mm=0.135)
            self.brd.text(ref, btx, bty, layer=BL.BL_B_Fab, size_mm=size_mm, thickness_mm=0.135, mirrored=True)
