#!/usr/bin/env python3
"""Native KiCad 11 (`kipy` + `kicad11-cli`) Schematic & 2-Layer RF PCB Generator for `PYNQ_SDR`.

Builds, verifies (`0 ERC`, `0 DRC`, `0 unconnected`, `0 --schematic-parity`), and exports all 5
custom 2-layer RF / Zynq-7020 FPGA / Jetson AGX Orin PCBs for the PYNQ-Z1 DIY SDR series:
  1. `p1-xadc`        -> `pynq-sdr-p1-xadc`        (Baseband/VLF 400 kHz LPF + 0.5V XADC Bias + GbE)
  2. `p1-ad9226`      -> `pynq-sdr-p1-ad9226`      (0.1-30 MHz Direct-Sampling HF SDR: 7-Pole LPF + AD9226 + LT3042 + Si5351A)
  3. `p2-vna-tx`      -> `pynq-sdr-p2-vna-tx`      (Full-Duplex VNA & TX Exciter: AD9708 DAC + 50R Bridge + AD9226 RX)
  4. `p2-uhf-4ghz`    -> `pynq-sdr-p2-uhf-4ghz`    (0.4-4.4 GHz Downconverter: SPF5189Z + ADF4351 + ADE-25MH + 78 MHz BPF + Shield)
  5. `p3-hetero-sync` -> `pynq-sdr-p3-hetero-sync` (Heterogeneous Zynq + Jetson AGX Orin 64GB + Cat6A + TXS0108E + LogicTracer)

Strictly executes via `/home/mfedchyk/opt/kicad-11/venv/bin/python` without touching `/tmp`.
"""

from __future__ import annotations

from contextlib import contextmanager
import math
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import uuid
from typing import Dict, List, Optional, Sequence, Tuple

THIS_DIR = pathlib.Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parents[1]
sys.path.insert(0, str(REPO_ROOT / "Radio_Circuits" / "schematics"))
sys.path.insert(0, str(THIS_DIR))

import kipy_engine11 as ke
import pynqsdr_lib11 as plib
from kipy.common_types import Vector2
from kipy.proto.board.board_types_pb2 import BoardLayer as BL
from kipy.proto.common.types.enums_pb2 import HorizontalAlignment
from kipy.proto.schematic.schematic_types_pb2 import (
    SchematicLabelSpinStyle,
    SchematicSymbolOrientation as SSO,
)
from kipy.schematic_types import LocalLabel
from kipy.server import KiCadServer
from kipy_engine11 import (
    KipyBoard,
    KipySchematic,
    calc_pin_pos,
    export_project_outputs,
    g,
    open_project_pair,
    v2,
    verify_erc_and_drc,
)


def _fixed_sch_label(self: KipySchematic, name: str, pt: Vector2, angle_deg: float = 0.0, size_mm: float = 1.27) -> None:
    lb = LocalLabel()
    lb.text.value = name
    lb.position = pt
    ang = int(round(angle_deg)) % 360
    spin_map = {
        0: SchematicLabelSpinStyle.SLSS_RIGHT,
        90: SchematicLabelSpinStyle.SLSS_UP,
        180: SchematicLabelSpinStyle.SLSS_LEFT,
        270: SchematicLabelSpinStyle.SLSS_BOTTOM,
    }
    lb.spin_style = spin_map.get(ang, SchematicLabelSpinStyle.SLSS_RIGHT)
    lb.text.attributes.size = v2(size_mm, size_mm)
    self._pending.append(lb)


def _fixed_kipy_place(
    self: KipySchematic,
    lib_id: str,
    ref: str,
    val: str,
    x_mm: float,
    y_mm: float,
    ori: SSO.ValueType = SSO.SSO_0,
    mirror_x: bool = False,
    mirror_y: bool = False,
    footprint: str = "",
    ref_off: Optional[Tuple[float, float]] = None,
    val_off: Optional[Tuple[float, float]] = None,
    ref_align: Optional[str] = None,
    val_align: Optional[str] = None,
    hide_ref: bool = False,
    hide_val: bool = False,
    exclude_board: bool = False,
    exclude_bom: bool = False,
) -> Dict[str, Vector2]:
    """Place symbol with horizontal (`0 deg` world) fields and automatic side alignment."""
    if not ref.startswith("#") and not ref[-1].isdigit():
        raise ValueError(f"Reference {ref!r} must end with a digit (KiCad 11 rule)")
    pos = v2(x_mm, y_mm)
    inst = self.sch.place_symbol_from_library(lib_id, pos, orientation=ori, reference=ref)
    raw_pins = [(p.number, p.position.x, p.position.y) for p in inst.definition.pins]

    pin_map: Dict[str, Vector2] = {}
    for pnum, lx, ly in raw_pins:
        wp = calc_pin_pos(pos, lx, ly, ori, mirror_x=mirror_x, mirror_y=mirror_y)
        self.pins[(ref, pnum)] = wp
        pin_map[pnum] = wp

    inst.transform.mirror_x = mirror_x
    inst.transform.mirror_y = mirror_y
    inst.value = val
    inst.footprint_field.text.value = footprint
    inst.attributes.exclude_from_board = exclude_board
    inst.attributes.exclude_from_bill_of_materials = exclude_bom

    rel_txt_ang = 90.0 if ori in (SSO.SSO_90, SSO.SSO_270) else 0.0
    align_map = {
        "L": HorizontalAlignment.HA_LEFT,
        "R": HorizontalAlignment.HA_RIGHT,
        "C": HorizontalAlignment.HA_CENTER,
    }

    inst.reference_field.visible = not hide_ref
    inst.reference_field.text.attributes.angle = rel_txt_ang
    if ref_off is not None:
        inst.proto.fields_autoplaced = False
        inst.reference_field.allow_auto_place = False
        inst.reference_field.text.position = v2(x_mm + ref_off[0], y_mm + ref_off[1])
        inst.reference_field.text.attributes.horizontal_alignment = align_map.get(
            ref_align or "",
            HorizontalAlignment.HA_CENTER
            if abs(ref_off[0]) < 0.05
            else (HorizontalAlignment.HA_RIGHT if ref_off[0] < 0 else HorizontalAlignment.HA_LEFT),
        )

    inst.value_field.visible = not hide_val
    inst.value_field.text.attributes.angle = rel_txt_ang
    if val_off is not None:
        inst.proto.fields_autoplaced = False
        inst.value_field.allow_auto_place = False
        inst.value_field.text.position = v2(x_mm + val_off[0], y_mm + val_off[1])
        inst.value_field.text.attributes.horizontal_alignment = align_map.get(
            val_align or "",
            HorizontalAlignment.HA_CENTER
            if abs(val_off[0]) < 0.05
            else (HorizontalAlignment.HA_RIGHT if val_off[0] < 0 else HorizontalAlignment.HA_LEFT),
        )

    inst.proto.ClearField("definition")
    self.sch.update_items([inst])
    return pin_map


KipySchematic.label = _fixed_sch_label  # type: ignore[method-assign]
KipySchematic.place = _fixed_kipy_place  # type: ignore[method-assign]

IMG_DIR = THIS_DIR.parent / "img"
DOCS_KICAD11 = REPO_ROOT / "docs" / "kicad11"
SYM_LIB = THIS_DIR / "libs" / "PYNQSDR.kicad_sym"
FP_LIB = THIS_DIR / "libs" / "PYNQSDR.pretty"
SCRATCH_DIR = THIS_DIR / ".sw"


def _workspace_socket_path() -> str:
    SCRATCH_DIR.mkdir(parents=True, exist_ok=True)
    return str(SCRATCH_DIR / f"k-{os.getpid()}-{uuid.uuid4().hex[:6]}.sock")


KiCadServer._generate_socket_path = staticmethod(_workspace_socket_path)

CUSTOM_SYMS = [("PYNQSDR", SYM_LIB)]
CUSTOM_FPS = [("PYNQSDR", FP_LIB)]


# ---------------------------------------------------------------------------
# Workspace-Local Verification & Export Wrappers (Zero `/tmp` File Usage)
# ---------------------------------------------------------------------------


@contextmanager
def _local_tempdir():
    """Redirect Python `tempfile` to workspace-local `SCRATCH_DIR` ONLY during CLI export/verify."""
    SCRATCH_DIR.mkdir(parents=True, exist_ok=True)
    prev = tempfile.tempdir
    tempfile.tempdir = str(SCRATCH_DIR)
    try:
        yield
    finally:
        tempfile.tempdir = prev


def _reset_scratch(sub: str) -> pathlib.Path:
    d = SCRATCH_DIR / sub
    if d.exists():
        shutil.rmtree(d)
    d.mkdir(parents=True, exist_ok=True)
    return d


def verify_board_strict(sch_path: pathlib.Path, pcb_path: pathlib.Path) -> Tuple[str, str]:
    """Run `verify_erc_and_drc` + `--severity-all --schematic-parity` locally inside `SCRATCH_DIR`."""
    with _local_tempdir():
        verify_erc_and_drc(sch_path, pcb_path)

    wd = _reset_scratch(f"verify_{pcb_path.stem}")
    erc_rpt = wd / "erc.rpt"
    p_erc = subprocess.run(
        [str(ke.KICAD_CLI), "sch", "erc", "--severity-all", "--exit-code-violations", "-o", str(erc_rpt), str(sch_path)],
        capture_output=True,
        text=True,
    )
    erc_txt = erc_rpt.read_text(encoding="utf-8") if erc_rpt.exists() else ""
    if p_erc.returncode != 0:
        raise RuntimeError(f"ERC FAILED for {sch_path.name}:\n{p_erc.stdout}\n{p_erc.stderr}\n{erc_txt}")

    drc_rpt = wd / "drc.rpt"
    p_drc = subprocess.run(
        [
            str(ke.KICAD_CLI),
            "pcb",
            "drc",
            "--refill-zones",
            "--schematic-parity",
            "--severity-all",
            "--exit-code-violations",
            "-o",
            str(drc_rpt),
            str(pcb_path),
        ],
        capture_output=True,
        text=True,
    )
    drc_txt = drc_rpt.read_text(encoding="utf-8") if drc_rpt.exists() else ""
    if p_drc.returncode != 0:
        raise RuntimeError(f"DRC / Parity FAILED for {pcb_path.name}:\n{p_drc.stdout}\n{p_drc.stderr}\n{drc_txt}")
    return erc_txt, drc_txt


def export_outputs_local(
    sch_path: pathlib.Path,
    pcb_path: pathlib.Path,
    docs_base: str,
    sch_png_path: pathlib.Path,
    board_png_specs: Sequence[Tuple[pathlib.Path, Optional[Tuple[float, float, float, float]]]],
    render_3d_specs: Sequence[Dict],
) -> None:
    """Delegate to `kipy_engine11.export_project_outputs` inside `_local_tempdir()`."""
    with _local_tempdir():
        export_project_outputs(
            sch_path=sch_path,
            pcb_path=pcb_path,
            docs_base=docs_base,
            sch_png_path=sch_png_path,
            board_png_specs=board_png_specs,
            render_3d_specs=render_3d_specs,
        )


# ---------------------------------------------------------------------------
# Precision RF PCB Routing & Clearance-Checked Via-Stitching Helper
# ---------------------------------------------------------------------------


def _pt_seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-9:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


class RfPcbHelper:
    """Wraps `KipyBoard` with pad-exact routing, SMD GND pad stitching, and safe GND via fences."""

    def __init__(self, brd: KipyBoard, x1: float, y1: float, x2: float, y2: float, x_part: float) -> None:
        self.brd = brd
        self.x1 = x1
        self.y1 = y1
        self.x2 = x2
        self.y2 = y2
        self.x_part = x_part
        self.non_gnd_segs: List[Tuple[float, float, float, float, float]] = []
        self.vias_placed: List[Tuple[float, float, str]] = []

    def xy(self, ref: str, num: str) -> Tuple[float, float]:
        return self.brd.pad_xy_mm(ref, str(num))

    def net(self, ref: str, num: str) -> str:
        return self.brd.pad(ref, str(num)).net.name

    def route_pts(
        self,
        pts: Sequence[Tuple[float, float]],
        net_name: str,
        layer: BL.ValueType = BL.BL_F_Cu,
        width_mm: float = 0.40,
    ) -> None:
        self.brd.track_mm(pts, net_name, layer=layer, width_mm=width_mm)
        if net_name != "GND":
            for i in range(len(pts) - 1):
                x1, y1 = pts[i]
                x2, y2 = pts[i + 1]
                self.non_gnd_segs.append((x1, y1, x2, y2, width_mm))

    def route_pads(
        self,
        r1: str,
        p1: str,
        r2: str,
        p2: str,
        width_mm: float = 0.40,
        layer: BL.ValueType = BL.BL_F_Cu,
        mid_pts: Optional[Sequence[Tuple[float, float]]] = None,
        hv_first: bool = True,
    ) -> None:
        a = self.xy(r1, p1)
        b = self.xy(r2, p2)
        n = self.net(r1, p1)
        if mid_pts is not None:
            pts = [a, *mid_pts, b]
        elif abs(a[0] - b[0]) < 1e-3 or abs(a[1] - b[1]) < 1e-3:
            pts = [a, b]
        else:
            m = (b[0], a[1]) if hv_first else (a[0], b[1])
            pts = [a, m, b]
        self.route_pts(pts, n, layer=layer, width_mm=width_mm)

    def rf_pads(
        self,
        r1: str,
        p1: str,
        r2: str,
        p2: str,
        mid_pts: Optional[Sequence[Tuple[float, float]]] = None,
        hv_first: bool = True,
    ) -> None:
        """Route 50-ohm microstrip (`0.85 mm` on `F.Cu`) between two RF pads."""
        self.route_pads(r1, p1, r2, p2, width_mm=0.85, layer=BL.BL_F_Cu, mid_pts=mid_pts, hv_first=hv_first)

    def sig_via_route(
        self,
        r1: str,
        p1: str,
        via1: Tuple[float, float],
        via2: Tuple[float, float],
        r2: str,
        p2: str,
        b_mid: Optional[Sequence[Tuple[float, float]]] = None,
        width_mm: float = 0.40,
    ) -> None:
        """Route `F.Cu -> Via1 -> B.Cu -> Via2 -> F.Cu` cleanly for non-RF crossover."""
        a = self.xy(r1, p1)
        b = self.xy(r2, p2)
        n = self.net(r1, p1)
        self.route_pts([a, (via1[0], a[1]), via1], n, layer=BL.BL_F_Cu, width_mm=width_mm)
        self.brd.via(via1[0], via1[1], n, dia_mm=0.80, drill_mm=0.40)
        self.vias_placed.append((via1[0], via1[1], n))
        b_pts = [via1, *(b_mid or []), via2]
        self.route_pts(b_pts, n, layer=BL.BL_B_Cu, width_mm=width_mm)
        self.brd.via(via2[0], via2[1], n, dia_mm=0.80, drill_mm=0.40)
        self.vias_placed.append((via2[0], via2[1], n))
        self.route_pts([via2, (via2[0], b[1]), b], n, layer=BL.BL_F_Cu, width_mm=width_mm)

    def stitch_smd_gnd(self, ref: str, num: str, dx: float = 0.0, dy: float = 1.9) -> None:
        """Connect an SMD `GND` pad directly to a local `GND` via into the solid `B.Cu` ground plane."""
        px, py = self.xy(ref, num)
        vx, vy = round(px + dx, 3), round(py + dy, 3)
        self.brd.track_mm([(px, py), (vx, vy)], "GND", layer=BL.BL_F_Cu, width_mm=0.55)
        self.brd.via(vx, vy, "GND", dia_mm=0.80, drill_mm=0.40)
        self.vias_placed.append((vx, vy, "GND"))

    def stitch_sma_gnd(self, ref: str) -> None:
        """Stitch both outer `GND` lugs (`±3.2 mm` on left-edge `SMA_Edge_Launch`) to `B.Cu` ground."""
        fp = self.brd.fps[ref]
        gnd_pads = [p for p in fp.definition.pads if p.number == "2"]
        cx = sum(p.position.x / 1e6 for p in gnd_pads) / max(1, len(gnd_pads))
        cy = sum(p.position.y / 1e6 for p in gnd_pads) / max(1, len(gnd_pads))
        for p in gnd_pads:
            px, py = round(p.position.x / 1e6, 4), round(p.position.y / 1e6, 4)
            sy = -1.9 if py < cy else 1.9
            vx, vy = round(px + 0.8, 3), round(py + sy, 3)
            self.brd.track_mm([(px, py), (vx, py), (vx, vy)], "GND", layer=BL.BL_F_Cu, width_mm=0.65)
            self.brd.via(vx, vy, "GND", dia_mm=0.80, drill_mm=0.40)
            self.vias_placed.append((vx, vy, "GND"))

    def draw_board_frame_and_partition(
        self,
        title_str: str,
        left_label: str = "ANALOG / RF FRONT-END",
        right_label: str = "DIGITAL / ZYNQ-7020 FPGA",
        ruler_offset_mm: float = 13.5,
        lx_override: Optional[float] = None,
        rx_override: Optional[float] = None,
        title_x_override: Optional[float] = None,
    ) -> None:
        """Add `Edge.Cuts`, outer mm rulers, 3D silkscreen coordinate grid, and domain headers."""
        self.brd.edge_rect(self.x1, self.y1, self.x2, self.y2, width_mm=0.18)
        self.brd.add_pcb_grid_rulers(
            self.x1,
            self.y1,
            self.x2,
            self.y2,
            step_mm=10.0,
            ruler_offset_mm=ruler_offset_mm,
            silk_grid_labels=True,
        )
        # Dashed partition line on F.SilkS (skipping any zones within 2.5 mm of copper pads)
        pad_list = [
            (p.position.x / 1e6, p.position.y / 1e6)
            for fp in self.brd.fps.values()
            for p in fp.definition.pads
        ]
        yy = self.y1 + 8.0
        while yy + 2.2 <= self.y2 - 5.5:
            y_mid = yy + 1.1
            if all(math.hypot(self.x_part - px, y_mid - py) >= 2.8 for px, py in pad_list):
                self.brd.line(self.x_part, yy, self.x_part, yy + 2.0, BL.BL_F_SilkS, width_mm=0.16)
            yy += 3.6

        lx = lx_override if lx_override is not None else 0.5 * (self.x1 + self.x_part)
        rx = rx_override if rx_override is not None else 0.5 * (self.x_part + self.x2)
        tx = title_x_override if title_x_override is not None else 0.5 * (self.x1 + self.x2)
        self.brd.text(left_label, lx, self.y1 + 5.4, BL.BL_F_SilkS, size_mm=1.05, thickness_mm=0.16)
        self.brd.text(right_label, rx, self.y1 + 5.4, BL.BL_F_SilkS, size_mm=1.05, thickness_mm=0.16)
        self.brd.text(
            title_str,
            tx,
            self.y2 - 3.6,
            BL.BL_F_Fab,
            size_mm=1.15,
            thickness_mm=0.16,
        )

    def finish_with_gnd_pour_and_stitching(
        self,
        extra_candidates: Optional[Sequence[Tuple[float, float]]] = None,
        max_vias: int = 24,
    ) -> int:
        """Add dual-layer `GND` copper pours and clearance-verified perimeter + RF-corridor `GND` vias."""
        all_pads = [
            (p.position.x / 1e6, p.position.y / 1e6, p.net.name)
            for fp in self.brd.fps.values()
            for p in fp.definition.pads
        ]
        # Build perimeter + RF-partition candidate grid
        cands: List[Tuple[float, float]] = []
        if extra_candidates:
            cands.extend(extra_candidates)

        # Top & bottom RF/Digital perimeter stitching rows
        x = self.x1 + 8.0
        while x <= self.x2 - 8.0:
            cands.append((round(x, 2), round(self.y1 + 6.5, 2)))
            cands.append((round(x, 2), round(self.y2 - 6.5, 2)))
            x += 12.0

        # Partition ground wall & RF corridor stitching
        y = self.y1 + 12.0
        while y <= self.y2 - 12.0:
            cands.append((round(self.x_part - 2.6, 2), round(y, 2)))
            cands.append((round(self.x1 + 6.5, 2), round(y, 2)))
            y += 11.0

        added = 0
        for vx, vy in cands:
            if added >= max_vias:
                break
            if not (self.x1 + 2.5 <= vx <= self.x2 - 2.5 and self.y1 + 2.5 <= vy <= self.y2 - 2.5):
                continue
            if abs(vx - self.x_part) < 1.8:
                continue
            # Check pad clearances
            ok = True
            for px, py, pnet in all_pads:
                min_d = 2.6 if pnet == "GND" else 3.4
                if math.hypot(vx - px, vy - py) < min_d:
                    ok = False
                    break
            if not ok:
                continue
            # Check existing vias
            if any(math.hypot(vx - ox, vy - oy) < 2.8 for ox, oy, _ in self.vias_placed):
                continue
            # Check non-GND copper segments
            for sx1, sy1, sx2, sy2, sw in self.non_gnd_segs:
                if _pt_seg_dist(vx, vy, sx1, sy1, sx2, sy2) < (2.2 + 0.5 * sw):
                    ok = False
                    break
            if not ok:
                continue

            self.brd.via(vx, vy, "GND", dia_mm=0.80, drill_mm=0.40)
            self.vias_placed.append((vx, vy, "GND"))
            added += 1

        self.brd.gnd_zone(
            self.x1 + 0.6,
            self.y1 + 0.6,
            self.x2 - 0.6,
            self.y2 - 0.6,
            net_name="GND",
            layers=(BL.BL_F_Cu, BL.BL_B_Cu),
            clearance_mm=0.35,
            min_thick_mm=0.22,
        )
        self.brd.finish()
        return len([v for v in self.vias_placed if v[2] == "GND"])


# ---------------------------------------------------------------------------
# 1. `p1-xadc` — Baseband/VLF/IF 400 kHz LPF + 0.5V XADC Bias + GbE Daughterboard
# ---------------------------------------------------------------------------


def build_p1_xadc() -> Dict[str, object]:
    proj_dir = THIS_DIR / "p1-xadc"
    stem = "p1-xadc"
    docs_base = "pynq-sdr-p1-xadc"
    x1, y1, x2, y2 = 40.0, 40.0, 165.0, 110.0  # 125 x 70 mm

    with open_project_pair(
        proj_dir=proj_dir,
        stem=stem,
        custom_sym_libs=CUSTOM_SYMS,
        custom_fp_libs=CUSTOM_FPS,
        title="PYNQ-Z1 SDR Part 1 (Stage 1) — XADC 1 MSPS Anti-Aliasing & 0.5V Bias Board",
        comment1="5th-Order 400 kHz Chebyshev LPF + BAT54S Clamp + 0.5V VCM Divider + Cat6A GbE",
    ) as (kicad, sch, brd, sp, pp):
        # --- Schematic (A4 Landscape, 2.54 mm grid) ---
        sch.section_box(g(7), g(14), g(59), g(56), "RF / VLF INPUT, ESD CLAMP & 5TH-ORDER 400 kHz LPF")
        sch.section_box(g(61), g(10), g(83), g(56), "0.5V XADC COMMON-MODE BIAS")
        sch.section_box(g(85), g(14), g(111), g(56), "ZYNQ-7020 XADC & CAT6A GbE")

        # Input antenna (off-board) + J1 SMA 50R
        sch.place("Device:Antenna", "AE1", "VLF_IF_IN", g(10), g(27), SSO.SSO_0, exclude_board=True, ref_off=(-3.5, -2.0), val_off=(-3.5, -4.5))
        sch.place("PYNQSDR:SMA_50R", "J1", "SMA_50R", g(15), g(30), SSO.SSO_0, footprint="PYNQSDR:SMA_Edge_Launch", ref_off=(0, -7.2), val_off=(0, 7.4))
        sch.wire_ortho(sch.pin("AE1", "1"), sch.pin("J1", "1"), hv_first=False)
        g_j1 = sch.power("GND", g(18), g(34), SSO.SSO_0)
        sch.wire_ortho(sch.pin("J1", "2"), g_j1, hv_first=True)

        # 50R input termination R1 (49.9R) + Dual Schottky Clamps D1 (to +3V3) & D2 (from GND)
        sch.place("Device:R", "R1", "49.9R", g(22), g(32.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.6, -1.2), val_off=(2.6, 1.2))
        g_r1 = sch.power("GND", g(22), g(36), SSO.SSO_0)
        sch.wire(sch.pin("R1", "2"), g_r1)

        sch.place("Device:D_Schottky", "D1", "BAT54S", g(27), g(25.5), SSO.SSO_270, footprint="PYNQSDR:D_SOD323_RF", ref_off=(2.8, -1.2), val_off=(2.8, 1.2))
        p3v3_d1 = sch.power("+3V3", g(27), g(22), SSO.SSO_0)
        sch.wire(sch.pin("D1", "1"), p3v3_d1)

        sch.place("Device:D_Schottky", "D2", "BAT54S", g(27), g(32.5), SSO.SSO_270, footprint="PYNQSDR:D_SOD323_RF", ref_off=(2.8, -1.2), val_off=(2.8, 1.2))
        g_d2 = sch.power("GND", g(27), g(36), SSO.SSO_0)
        sch.wire(sch.pin("D2", "2"), g_d2)

        # 5th-Order Chebyshev 400 kHz LPF: C1 (6.8nF) - L1 (22uH) - C2 (12nF) - L2 (22uH) - C3 (6.8nF)
        sch.place("Device:C", "C1", "6.8nF", g(32), g(32.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.8, -1.2), val_off=(2.8, 1.2))
        g_c1 = sch.power("GND", g(32), g(36), SSO.SSO_0)
        sch.wire(sch.pin("C1", "2"), g_c1)

        sch.place("Device:L", "L1", "22uH", g(36.5), g(29), SSO.SSO_90, footprint="PYNQSDR:L_Toroid_T37_6_SMD", ref_off=(0, -3.4), val_off=(0, 3.4))
        sch.place("Device:C", "C2", "12nF", g(41), g(32.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.8, -1.2), val_off=(2.8, 1.2))
        g_c2 = sch.power("GND", g(41), g(36), SSO.SSO_0)
        sch.wire(sch.pin("C2", "2"), g_c2)

        sch.place("Device:L", "L2", "22uH", g(45.5), g(29), SSO.SSO_90, footprint="PYNQSDR:L_Toroid_T37_6_SMD", ref_off=(0, -3.4), val_off=(0, 3.4))
        sch.place("Device:C", "C3", "6.8nF", g(50), g(32.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.8, -1.2), val_off=(2.8, 1.2))
        g_c3 = sch.power("GND", g(50), g(36), SSO.SSO_0)
        sch.wire(sch.pin("C3", "2"), g_c3)

        # AC Coupling C4 (100nF)
        sch.place("Device:C", "C4", "100nF", g(55.5), g(29), SSO.SSO_90, footprint="PYNQSDR:C_0805_RF", ref_off=(0, -3.8), val_off=(0, 3.8), ref_align="C", val_align="C")

        # Wire RF / LPF chain along y = g(29)
        y_rf = g(29)
        sch.wire_mm(sch.pin("J1", "1").x / 1e6, y_rf, sch.pin("L1", "1").x / 1e6, y_rf)
        for ix, p_dn in ((22, sch.pin("R1", "1")), (27, sch.pin("D2", "1")), (32, sch.pin("C1", "1"))):
            sch.wire_mm(g(ix), y_rf, g(ix), p_dn.y / 1e6)
            sch.junction_mm(g(ix), y_rf)
        sch.wire_mm(g(27), sch.pin("D1", "2").y / 1e6, g(27), y_rf)

        sch.wire(sch.pin("L1", "2"), sch.pin("L2", "1"))
        sch.wire_mm(g(41), y_rf, g(41), sch.pin("C2", "1").y / 1e6)
        sch.junction_mm(g(41), y_rf)

        sch.wire(sch.pin("L2", "2"), sch.pin("C4", "1"))
        sch.wire_mm(g(50), y_rf, g(50), sch.pin("C3", "1").y / 1e6)
        sch.junction_mm(g(50), y_rf)

        # Ferrite-Filtered 0.5V XADC Common-Mode Bias Network
        p3v3_fb = sch.power("+3V3", g(64), g(14), SSO.SSO_0)
        sch.place("Device:L_Ferrite", "FB1", "600R@100M", g(67.5), g(16), SSO.SSO_90, footprint="PYNQSDR:L_1008_RF", ref_off=(0, -3.4), val_off=(0, 3.2))
        sch.wire_ortho(p3v3_fb, sch.pin("FB1", "1"), hv_first=False)

        sch.place("Device:C", "C5", "100nF", g(71), g(19.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.6, -1.2), val_off=(2.6, 1.2))
        g_c5 = sch.power("GND", g(71), g(23), SSO.SSO_0)
        sch.wire(sch.pin("C5", "2"), g_c5)

        sch.place("Device:R", "R2", "56.2k", g(77), g(19.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.8, -1.2), val_off=(2.8, 1.2))
        sch.wire_mm(sch.pin("FB1", "2").x / 1e6, g(16), g(77), g(16))
        sch.wire_mm(g(71), g(16), g(71), sch.pin("C5", "1").y / 1e6)
        sch.junction_mm(g(71), g(16))
        sch.wire_mm(g(77), g(16), g(77), sch.pin("R2", "1").y / 1e6)

        # VCM_0V5 node at y = g(31)
        sch.place("Device:R", "R3", "10.0k", g(77), g(36.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.8, -1.2), val_off=(2.8, 1.2))
        g_r3 = sch.power("GND", g(77), g(40), SSO.SSO_0)
        sch.wire(sch.pin("R3", "2"), g_r3)

        sch.place("Device:C", "C6", "100nF", g(71), g(36.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.6, -1.2), val_off=(2.6, 1.2))
        g_c6 = sch.power("GND", g(71), g(40), SSO.SSO_0)
        sch.wire(sch.pin("C6", "2"), g_c6)

        sch.place("Device:C", "C7", "10uF", g(65), g(36.5), SSO.SSO_0, footprint="PYNQSDR:C_1210_Bulk", ref_off=(2.6, -1.2), val_off=(2.6, 1.2))
        g_c7 = sch.power("GND", g(65), g(40), SSO.SSO_0)
        sch.wire(sch.pin("C7", "2"), g_c7)

        # R4 (10.0k) DC bias feed from VCM_0V5 to VAUX1_P
        sch.place("Device:R", "R4", "10.0k", g(60), g(25.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(-4.2, -1.2), val_off=(-4.2, 1.2))

        # U1: PYNQ_Z1_XADC (pins at center (g(94), g(30)):
        # 1=3V3_OUT (-17.78,-7.62)->(g(87),g(27)), 2=VAUX1_P->(g(87),g(29)), 3=VAUX9_P->(g(87),g(31)),
        # 4=AGND->(g(87),g(33)), 5=AXI_DMA->(g(101),g(28)), 6=RJ45_ETH->(g(101),g(32)))
        sch.place("PYNQSDR:PYNQ_Z1_XADC", "U1", "PYNQ-Z1_XADC", g(94), g(30), SSO.SSO_0, footprint="PYNQSDR:PYNQ_Z1_Module_6Pin", ref_off=(0, -14.8), val_off=(0, 14.8))

        p3v3_u1 = sch.power("+3V3", g(83), g(27), SSO.SSO_0)
        sch.wire_ortho(p3v3_u1, sch.pin("U1", "1"), hv_first=False)

        # VAUX1_P connection: C4.2 -> U1.2, with R4.2 Bias
        sch.wire(sch.pin("C4", "2"), sch.pin("U1", "2"))
        sch.wire_mm(g(60), sch.pin("R4", "2").y / 1e6, g(60), g(29))
        sch.junction_mm(g(60), g(29))
        sch.label_mm("VAUX1_P", g(81), g(29))

        # VCM_0V5 bus at y = g(31) feeding U1.3 (VAUX9_P), R4.1, R2.2, R3.1, C6.1, C7.1
        sch.wire_mm(g(65), g(31), sch.pin("U1", "3").x / 1e6, g(31))
        sch.wire_mm(g(77), sch.pin("R2", "2").y / 1e6, g(77), sch.pin("R3", "1").y / 1e6)
        sch.junction_mm(g(77), g(31))
        sch.wire_mm(g(71), g(31), g(71), sch.pin("C6", "1").y / 1e6)
        sch.junction_mm(g(71), g(31))
        sch.wire_mm(g(65), g(31), g(65), sch.pin("C7", "1").y / 1e6)
        sch.wire_chain_mm([(g(65), g(31)), (g(62), g(31)), (g(62), g(21)), (g(60), g(21)), (g(60), sch.pin("R4", "1").y / 1e6)])
        sch.junction_mm(g(65), g(31))
        sch.label_mm("VCM_0V5", g(79), g(31))

        # U1.4 AGND + single PWR_FLAG on GND
        g_u1 = sch.power("GND", g(83), g(36), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U1", "4"), g_u1, hv_first=True)
        pf_g = sch.pwr_flag(g(83), g(35), SSO.SSO_0)
        sch.wire_mm(g(83), g(35), g(83), g(36))
        sch.junction_mm(g(83), g(35))

        # U1.5 AXI_DMA internal indicator (nc)
        sch.nc(sch.pin("U1", "5"))

        # Right-edge RJ45 J2 (Cat6A GbE streaming) + R5 Bob-Smith 75R chassis termination
        sch.place("PYNQSDR:RJ45_Shielded_Cat6A", "J2", "Cat6A_GbE", g(106), g(43), SSO.SSO_0, footprint="PYNQSDR:RJ45_Cat6A_Coupler_Perim", ref_off=(0, -9.8), val_off=(0, -12.0))
        sch.wire_chain_mm([
            (sch.pin("U1", "6").x / 1e6, sch.pin("U1", "6").y / 1e6),
            (g(103), g(32)),
            (g(103), g(38)),
            (g(100), g(38)),
            (g(100), g(42)),
            (sch.pin("J2", "1").x / 1e6, sch.pin("J2", "1").y / 1e6),
        ])
        g_j2 = sch.power("GND", g(106), g(50), SSO.SSO_0)
        sch.wire(sch.pin("J2", "3"), g_j2)

        sch.place("Device:R", "R5", "75R", g(110), g(47.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(-3.5, 0.0), val_off=(-3.5, 2.2))
        sch.wire_ortho(sch.pin("J2", "2"), sch.pin("R5", "1"), hv_first=True)
        g_r5 = sch.power("GND", g(110), g(52), SSO.SSO_0)
        sch.wire(sch.pin("R5", "2"), g_r5)

        sch.finish()

        # --- 2-Layer RF PCB Layout (`125 x 70 mm`) ---
        brd.sync_from_schematic()
        rf = RfPcbHelper(brd, x1, y1, x2, y2, x_part=96.0)

        # Left-edge SMA (angle=0 -> gold barrel faces -X outward!)
        brd.place_fp("J1", 40.0, 75.0, angle_deg=0.0, ref_dx=4.5, ref_dy=-5.8)
        brd.place_fp("R1", 48.0, 81.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("D1", 53.5, 68.5, angle_deg=-90.0, ref_dx=3.4, ref_dy=0.0)
        brd.place_fp("D2", 53.5, 81.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)

        # Compact 5th-order LPF along y = 75.0
        brd.place_fp("C1", 58.5, 81.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("L1", 65.0, 75.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-6.4)
        brd.place_fp("C2", 71.5, 81.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("L2", 78.0, 75.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-6.4)
        brd.place_fp("C3", 84.5, 81.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("C4", 89.5, 75.0, angle_deg=0.0, ref_dx=0.0, ref_dy=3.2)

        # Ferrite + 0.5V Common-Mode Bias Divider
        brd.place_fp("FB1", 86.0, 52.0, angle_deg=180.0, ref_dx=0.0, ref_dy=-5.2)
        brd.place_fp("C5", 79.5, 55.5, angle_deg=-90.0, ref_dx=-3.6, ref_dy=0.0)
        brd.place_fp("R2", 85.0, 58.0, angle_deg=-90.0, ref_dx=3.4, ref_dy=0.0)
        brd.place_fp("R3", 85.0, 65.0, angle_deg=-90.0, ref_dx=3.4, ref_dy=0.0)
        brd.place_fp("C6", 79.0, 65.0, angle_deg=-90.0, ref_dx=-3.4, ref_dy=0.0)
        brd.place_fp("C7", 72.0, 65.0, angle_deg=-90.0, ref_dx=-4.2, ref_dy=0.0)
        brd.place_fp("R4", 92.2, 68.5, angle_deg=-90.0, ref_dx=-3.4, ref_dy=0.0)

        # Digital / FPGA & Right-Edge RJ45 (angle=-90 -> Cat6A port faces +X outward!)
        brd.place_fp("U1", 121.0, 75.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-17.2)
        brd.place_fp("J2", 159.0, 82.62, angle_deg=-90.0, ref_dx=-3.0, ref_dy=-11.2)
        brd.place_fp("R5", 150.5, 92.0, angle_deg=-90.0, ref_dx=-3.6, ref_dy=0.0)

        brd.commit_placements()

        # 50-ohm RF / Anti-Aliasing Chain (0.85 mm F.Cu)
        rf.rf_pads("J1", "1", "L1", "1")
        rf.route_pads("R1", "1", "J1", "1", width_mm=0.55, mid_pts=[(48.0, 75.0)])
        rf.route_pads("D1", "2", "J1", "1", width_mm=0.50, mid_pts=[(53.5, 75.0)])
        rf.route_pads("D2", "1", "J1", "1", width_mm=0.50, mid_pts=[(53.5, 75.0)])
        rf.route_pads("C1", "1", "L1", "1", width_mm=0.55, mid_pts=[(58.5, 75.0)])

        rf.rf_pads("L1", "2", "L2", "1")
        rf.route_pads("C2", "1", "L1", "2", width_mm=0.55, mid_pts=[(71.5, 75.0)])

        rf.rf_pads("L2", "2", "C4", "1")
        rf.route_pads("C3", "1", "L2", "2", width_mm=0.55, mid_pts=[(84.5, 75.0)])

        # VAUX1_P: C4.2 -> R4.2 -> U1.2
        rf.route_pads("C4", "2", "U1", "2", width_mm=0.55, hv_first=True)
        rf.route_pads("R4", "2", "C4", "2", width_mm=0.45, hv_first=False)

        # +3V3 rail: U1.1 -> FB1.1 -> D1.1
        rf.route_pads("U1", "1", "FB1", "1", width_mm=0.60, mid_pts=[(99.0, 63.57), (99.0, 52.0)])
        rf.route_pads("FB1", "1", "D1", "1", width_mm=0.55, mid_pts=[(87.3, 49.0), (53.5, 49.0)])

        # V3V3_FILT: FB1.2 -> C5.1 & R2.1
        rf.route_pads("FB1", "2", "R2", "1", width_mm=0.50, hv_first=False)
        rf.route_pads("FB1", "2", "C5", "1", width_mm=0.50, hv_first=True)

        # VCM_0V5: R2.2 -> R3.1 -> C6.1 -> C7.1, and -> R4.1 -> U1.3 (VAUX9_P)
        rf.route_pads("R2", "2", "R3", "1", width_mm=0.50)
        rf.route_pads("R2", "2", "C6", "1", width_mm=0.50, mid_pts=[(85.0, 61.2), (79.0, 61.2)])
        rf.route_pads("C6", "1", "C7", "1", width_mm=0.50, mid_pts=[(79.0, 61.2), (72.0, 61.2)])
        rf.route_pads("R2", "2", "R4", "1", width_mm=0.45, mid_pts=[(85.0, 61.2), (92.2, 61.2)])
        rf.sig_via_route("R4", "1", via1=(97.0, 67.45), via2=(97.0, 78.81), r2="U1", p2="3", width_mm=0.45)

        # GbE link: U1.6 -> J2.1 (route above J2.3 shield pad at y=82.62), J2.2 -> R5.1
        rf.route_pads("U1", "6", "J2", "1", width_mm=0.60, mid_pts=[(145.0, 82.62), (145.0, 78.81)])
        rf.route_pads("J2", "2", "R5", "1", width_mm=0.50, hv_first=False)

        # Stitch every SMD GND pad directly to solid B.Cu ground plane
        rf.stitch_sma_gnd("J1")
        for ref in ("R1", "D2", "C1", "C2", "C3", "C5", "R3", "C6", "C7", "R5"):
            rf.stitch_smd_gnd(ref, "2", dx=0.0, dy=1.85)

        rf.draw_board_frame_and_partition(
            "PYNQ-Z1 SDR P1-XADC | 400 kHz LPF + 0.5V BIAS + CAT6A GbE (125x70 mm)",
            left_label="ANALOG / VLF-IF LPF & BIAS",
            right_label="DIGITAL / ZYNQ-7020 XADC & GbE",
        )
        n_gnd_vias = rf.finish_with_gnd_pour_and_stitching()

    verify_board_strict(sp, pp)
    export_outputs_local(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "pynq-sdr-p1-xadc-schematic.png",
        board_png_specs=[(IMG_DIR / "pynq-sdr-p1-xadc-wiring.png", None)],
        render_3d_specs=[{"out_png": IMG_DIR / "pynq-sdr-p1-xadc-3d.png", "rotate": "-32,0,24", "zoom": 1.0}],
    )
    return {"name": stem, "size_mm": (125, 70), "gnd_vias": n_gnd_vias}


# ---------------------------------------------------------------------------
# 2. `p1-ad9226` — 0.1-30 MHz Direct-Sampling HF SDR (7-Pole LPF + AD9226 + LT3042 + Si5351A)
# ---------------------------------------------------------------------------


def build_p1_ad9226() -> Dict[str, object]:
    proj_dir = THIS_DIR / "p1-ad9226"
    stem = "p1-ad9226"
    docs_base = "pynq-sdr-p1-ad9226"
    x1, y1, x2, y2 = 30.0, 35.0, 185.0, 125.0  # 155 x 90 mm

    with open_project_pair(
        proj_dir=proj_dir,
        stem=stem,
        custom_sym_libs=CUSTOM_SYMS,
        custom_fp_libs=CUSTOM_FPS,
        title="PYNQ-Z1 SDR Part 1 (Stage 2) — 0.1-30 MHz Direct-Sampling HF Receiver (AD9226 65 MSPS)",
        comment1="7-Pole 30 MHz Chebyshev LPF + FT37-43 Balun + LT3042 LDO + Si5351A + High-Speed PMOD",
    ) as (kicad, sch, brd, sp, pp):
        # --- Schematic ---
        sch.section_box(g(6), g(9), g(56), g(33), "HF RF INPUT, LIMITER, 7-POLE 30 MHz LPF & BALUN")
        sch.section_box(g(6), g(36), g(56), g(65), "LT3042 ULTRA-LOW-NOISE +5VA ANALOG LDO")
        sch.section_box(g(58), g(9), g(84), g(65), "AD9226 65 MSPS & Si5351A CLOCK")
        sch.section_box(g(86), g(9), g(111), g(65), "PYNQ-Z1 HIGH-SPEED PMODs")

        # RF Input: AE1 + J1 + D1/D2 back-to-back Schottky limiter
        sch.place("Device:Antenna", "AE1", "HF_ANT", g(8), g(17), SSO.SSO_0, exclude_board=True, ref_off=(-2.8, -2.0), val_off=(-2.8, -4.5))
        sch.place("PYNQSDR:SMA_50R", "J1", "HF_RFIN", g(12), g(20), SSO.SSO_0, footprint="PYNQSDR:SMA_Edge_Launch", ref_off=(0, -7.2), val_off=(0, 7.2))
        sch.wire_ortho(sch.pin("AE1", "1"), sch.pin("J1", "1"), hv_first=False)
        g_j1 = sch.power("GND", g(15), g(24), SSO.SSO_0)
        sch.wire_ortho(sch.pin("J1", "2"), g_j1)

        sch.place("Device:D_Schottky", "D1", "1N5711", g(18), g(22.5), SSO.SSO_90, footprint="PYNQSDR:D_SOD323_RF", ref_off=(-5.0, -1.2), val_off=(-5.2, 1.2), ref_align="C", val_align="C")
        sch.place("Device:D_Schottky", "D2", "1N5711", g(22), g(22.5), SSO.SSO_270, footprint="PYNQSDR:D_SOD323_RF", ref_off=(-5.0, -1.2), val_off=(-5.0, 1.2), ref_align="C", val_align="C")
        g_d1 = sch.power("GND", g(18), g(26), SSO.SSO_0)
        g_d2 = sch.power("GND", g(22), g(26), SSO.SSO_0)
        sch.wire(sch.pin("D1", "1"), g_d1)
        sch.wire(sch.pin("D2", "2"), g_d2)

        # 7th-Order 30 MHz Chebyshev LPF: C1(100pF) - L1(390nH) - C2(220pF) - L2(470nH) - C3(220pF) - L3(390nH) - C4(100pF)
        for ref, val, ix in (("C1", "100pF", 26), ("C2", "220pF", 33), ("C3", "220pF", 40), ("C4", "100pF", 47)):
            roff = (-2.6, -1.2) if ref == "C4" else (2.6, -1.2)
            voff = (-2.6, 1.2) if ref == "C4" else (2.6, 1.2)
            aln = "R" if ref == "C4" else "L"
            sch.place("Device:C", ref, val, g(ix), g(22.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=roff, val_off=voff, ref_align=aln, val_align=aln)
            gp = sch.power("GND", g(ix), g(26), SSO.SSO_0)
            sch.wire(sch.pin(ref, "2"), gp)

        for ref, val, ix in (("L1", "390nH", 29.5), ("L2", "470nH", 36.5), ("L3", "390nH", 43.5)):
            sch.place("Device:L", ref, val, g(ix), g(19), SSO.SSO_90, footprint="PYNQSDR:L_Toroid_T37_6_SMD", ref_off=(0, -3.4), val_off=(0, 3.4))

        # Balun T1 (FT37-43 1:1) + 50R Secondary Termination R1 (49.9R)
        sch.place("PYNQSDR:Balun_FT37_43", "T1", "FT37-43_1:1", g(52), g(20), SSO.SSO_0, footprint="PYNQSDR:Balun_FT37_43_SMD", ref_off=(0, -7.2), val_off=(0, 7.2))
        g_t1p = sch.power("GND", g(48), g(24), SSO.SSO_0)
        sch.wire_ortho(sch.pin("T1", "2"), g_t1p)
        g_t1s = sch.power("GND", g(56), g(24), SSO.SSO_0)
        sch.wire_ortho(sch.pin("T1", "3"), g_t1s)

        # Wire RF line y = g(19)
        y_rf = g(19)
        sch.wire_mm(sch.pin("J1", "1").x / 1e6, y_rf, sch.pin("L1", "1").x / 1e6, y_rf)
        for ix, p_top in ((18, sch.pin("D1", "2")), (22, sch.pin("D2", "1")), (26, sch.pin("C1", "1"))):
            sch.wire_mm(g(ix), y_rf, g(ix), p_top.y / 1e6)
            sch.junction_mm(g(ix), y_rf)
        sch.wire(sch.pin("L1", "2"), sch.pin("L2", "1"))
        sch.wire_mm(g(33), y_rf, g(33), sch.pin("C2", "1").y / 1e6)
        sch.junction_mm(g(33), y_rf)
        sch.wire(sch.pin("L2", "2"), sch.pin("L3", "1"))
        sch.wire_mm(g(40), y_rf, g(40), sch.pin("C3", "1").y / 1e6)
        sch.junction_mm(g(40), y_rf)
        sch.wire(sch.pin("L3", "2"), sch.pin("T1", "1"))
        sch.wire_mm(g(47), y_rf, g(47), sch.pin("C4", "1").y / 1e6)
        sch.junction_mm(g(47), y_rf)

        # U2: AD9226_65MSPS at (g(71), g(22)) -> pin 3 RFIN_50R is at (g(65), g(21))
        sch.place("PYNQSDR:AD9226_65MSPS", "U2", "AD9226_65MSPS", g(71), g(22), SSO.SSO_0, footprint="PYNQSDR:AD9226_Module_9Pin", ref_off=(0, -17.2), val_off=(0, 17.2))
        sch.place("Device:R", "R1", "49.9R", g(61), g(23.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.6, -1.2), val_off=(2.6, 1.2))
        g_r1 = sch.power("GND", g(61), g(27), SSO.SSO_0)
        sch.wire(sch.pin("R1", "2"), g_r1)
        sch.wire_chain_mm([
            (sch.pin("T1", "4").x / 1e6, sch.pin("T1", "4").y / 1e6),
            (g(61), g(19)),
            (g(61), g(21)),
            (sch.pin("U2", "3").x / 1e6, sch.pin("U2", "3").y / 1e6),
        ])
        sch.wire_mm(g(61), g(21), g(61), sch.pin("R1", "1").y / 1e6)
        sch.junction_mm(g(61), g(21))

        # Power supply section: J2 (2-pin 5V aux header) + FB1 + U4 (LT3042_LDO) -> +5VA
        sch.place("Connector_Generic:Conn_01x02", "J2", "5V_AUX", g(14), g(46), SSO.SSO_0, footprint="PYNQSDR:Power_Header_1x02_Perim", ref_off=(0, -4.5), val_off=(0, 5.5))
        p5v_j2 = sch.power("+5V", g(10), g(43), SSO.SSO_0)
        sch.wire_ortho(p5v_j2, sch.pin("J2", "1"), hv_first=False)
        g_j2 = sch.power("GND", g(10), g(50), SSO.SSO_0)
        sch.wire_ortho(sch.pin("J2", "2"), g_j2, hv_first=True)

        p5v_in = sch.power("+5V", g(19), g(41), SSO.SSO_0)
        sch.place("Device:C", "C5", "10uF", g(19), g(46.5), SSO.SSO_0, footprint="PYNQSDR:C_1210_Bulk", ref_off=(2.6, -1.2), val_off=(2.6, 1.2))
        g_c5 = sch.power("GND", g(19), g(50), SSO.SSO_0)
        sch.wire(sch.pin("C5", "2"), g_c5)
        sch.place("Device:L_Ferrite", "FB1", "600R@100M", g(23.5), g(43), SSO.SSO_90, footprint="PYNQSDR:L_1008_RF", ref_off=(0, -3.4), val_off=(0, 3.2))
        sch.wire_mm(g(19), g(41), g(19), sch.pin("C5", "1").y / 1e6)
        sch.wire_mm(g(19), g(43), sch.pin("FB1", "1").x / 1e6, g(43))
        sch.junction_mm(g(19), g(43))

        # U4 LT3042_LDO at (g(36), g(45)): 1=IN(g(32),g(43)), 2=EN(g(32),g(45)), 3=SET(g(32),g(47)), 4=OUT(g(40),g(43)), 5=GND(g(40),g(47))
        sch.place("PYNQSDR:LT3042_LDO", "U4", "LT3042", g(36), g(45), SSO.SSO_0, footprint="PYNQSDR:MSOP10_LT3042", ref_off=(0, -9.8), val_off=(0, 9.8))
        sch.place("Device:C", "C6", "100nF", g(28), g(48.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(-3.8, -1.2), val_off=(-3.8, 1.2))
        g_c6 = sch.power("GND", g(28), g(52), SSO.SSO_0)
        sch.wire(sch.pin("C6", "2"), g_c6)

        sch.wire(sch.pin("FB1", "2"), sch.pin("U4", "1"))
        sch.wire_mm(g(28), g(43), g(28), sch.pin("C6", "1").y / 1e6)
        sch.junction_mm(g(28), g(43))
        sch.wire_chain_mm([(g(30), g(43)), (g(30), g(45)), (sch.pin("U4", "2").x / 1e6, g(45))])
        sch.junction_mm(g(30), g(43))
        pf_vin = sch.pwr_flag(g(30), g(41), SSO.SSO_0)
        sch.wire_mm(g(30), g(41), g(30), g(43))

        # R2 = 49.9k SET resistor to GND -> 100uA * 49.9k = 4.99V ultra-clean +5VA!
        sch.place("Device:R", "R2", "49.9k", g(32), g(51.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.8, -1.2), val_off=(2.8, 1.2))
        sch.wire(sch.pin("U4", "3"), sch.pin("R2", "1"))
        g_r2 = sch.power("GND", g(32), g(55), SSO.SSO_0)
        sch.wire(sch.pin("R2", "2"), g_r2)

        g_u4 = sch.power("GND", g(42), g(52), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U4", "5"), g_u4)

        p5va_out = sch.power("+5VA", g(52), g(41), SSO.SSO_0)
        sch.place("Device:C", "C7", "10uF", g(46), g(48.5), SSO.SSO_0, footprint="PYNQSDR:C_1210_Bulk", ref_off=(2.6, -1.2), val_off=(2.6, 1.2))
        g_c7 = sch.power("GND", g(46), g(52), SSO.SSO_0)
        sch.wire(sch.pin("C7", "2"), g_c7)
        sch.place("Device:C", "C8", "100nF", g(52), g(48.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.6, -1.2), val_off=(2.6, 1.2))
        g_c8 = sch.power("GND", g(52), g(52), SSO.SSO_0)
        sch.wire(sch.pin("C8", "2"), g_c8)
        sch.wire_mm(sch.pin("U4", "4").x / 1e6, g(43), g(52), g(43))
        sch.wire_mm(g(46), g(43), g(46), sch.pin("C7", "1").y / 1e6)
        sch.junction_mm(g(46), g(43))
        sch.wire_mm(g(52), g(41), g(52), sch.pin("C8", "1").y / 1e6)
        sch.junction_mm(g(52), g(43))

        # U2 AD9226 power & ground decoupling
        p5va_u2 = sch.power("+5VA", g(62), g(14), SSO.SSO_0)
        sch.wire_ortho(p5va_u2, sch.pin("U2", "1"), hv_first=False)
        p3v3_u2 = sch.power("+3V3", g(63), g(18), SSO.SSO_0)
        sch.wire_ortho(p3v3_u2, sch.pin("U2", "2"), hv_first=False)
        sch.place("Device:C", "C9", "100nF", g(60), g(31.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(-2.4, -1.0), val_off=(-2.4, 1.2), ref_align="R", val_align="R")
        p3v3_c9 = sch.power("+3V3", g(60), g(28), SSO.SSO_0)
        g_c9 = sch.power("GND", g(60), g(35), SSO.SSO_0)
        sch.wire(p3v3_c9, sch.pin("C9", "1"))
        sch.wire(sch.pin("C9", "2"), g_c9)

        g_u2a = sch.power("GND", g(64), g(30), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U2", "5"), g_u2a)
        g_u2d = sch.power("GND", g(78), g(30), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U2", "9"), g_u2d)

        # U3: Si5351A_CLK at (g(74), g(51)):
        # 1=VDD_3V3(g(69),g(48)), 2=SCL(g(69),g(50)), 3=SDA(g(69),g(52)), 4=GND(g(69),g(54)), 5=CLK0_65M(g(79),g(50))
        sch.place("PYNQSDR:Si5351A_CLK", "U3", "Si5351A_65MHz", g(74), g(51), SSO.SSO_0, footprint="PYNQSDR:Si5351A_Module_5Pin", ref_off=(0, -12.2), val_off=(0, 12.2))
        p3v3_u3 = sch.power("+3V3", g(60), g(44), SSO.SSO_0)
        sch.place("Device:C", "C10", "100nF", g(60), g(49.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(-2.4, -1.0), val_off=(-2.4, 1.2), ref_align="R", val_align="R")
        g_c10 = sch.power("GND", g(60), g(53), SSO.SSO_0)
        sch.wire(sch.pin("C10", "2"), g_c10)
        sch.wire_mm(g(60), g(44), g(60), sch.pin("C10", "1").y / 1e6)
        sch.wire_mm(g(60), g(48), sch.pin("U3", "1").x / 1e6, g(48))
        sch.junction_mm(g(60), g(48))

        g_u3 = sch.power("GND", g(67), g(58), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U3", "4"), g_u3)

        # I2C 4.7k pull-ups R3 (SCL) & R4 (SDA)
        p3v3_i2c = sch.power("+3V3", g(63), g(39), SSO.SSO_0)
        sch.place("Device:R", "R3", "4.7k", g(63), g(43.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(-2.2, -1.0), val_off=(-2.2, 1.2), ref_align="R", val_align="R")
        sch.place("Device:R", "R4", "4.7k", g(65), g(43.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.6, -1.0), val_off=(2.6, 1.2))
        sch.wire_mm(g(63), g(39), g(63), sch.pin("R3", "1").y / 1e6)
        sch.wire_ortho(p3v3_i2c, sch.pin("R4", "1"), hv_first=True)
        sch.junction_mm(g(63), g(39))
        sch.wire_chain_mm([(g(63), sch.pin("R3", "2").y / 1e6), (g(63), g(50)), (sch.pin("U3", "2").x / 1e6, g(50))])
        sch.label_mm("CK_SCL", g(65.5), g(50), size_mm=1.05)
        sch.wire_chain_mm([(g(65), sch.pin("R4", "2").y / 1e6), (g(65), g(52)), (sch.pin("U3", "3").x / 1e6, g(52))])
        sch.label_mm("CK_SDA", g(65.5), g(52), size_mm=1.05)

        # U1: PYNQ_Z1_PMOD_HS at (g(97), g(24)):
        # 1=5V0_SYS(g(90),g(18)), 2=3V3_IO(g(90),g(20)), 3=JB_D7_0(g(90),g(22)), 4=JA_D11_8(g(90),g(24)),
        # 5=JA7_OTR(g(90),g(26)), 6=JA6_ODDR(g(90),g(28)), 7=JA4_MRCC(g(90),g(30)),
        # 8=CK_SCL(g(104),g(21)), 9=CK_SDA(g(104),g(23)), 10=GND(g(104),g(30))
        sch.place("PYNQSDR:PYNQ_Z1_PMOD_HS", "U1", "PYNQ-Z1_HS_PMOD", g(97), g(24), SSO.SSO_0, footprint="PYNQSDR:PYNQ_Z1_Module_10Pin", ref_off=(0, -19.8), val_off=(0, 19.8))
        p5v_u1 = sch.power("+5V", g(88), g(15), SSO.SSO_0)
        sch.wire_ortho(p5v_u1, sch.pin("U1", "1"), hv_first=False)
        p3v3_u1 = sch.power("+3V3", g(86), g(17), SSO.SSO_0)
        sch.wire_ortho(p3v3_u1, sch.pin("U1", "2"), hv_first=False)

        # Parallel 12-bit bus + OTR: U2.6->U1.3, U2.7->U1.4, U2.8->U1.5
        sch.wire_chain_mm([(sch.pin("U2", "6").x / 1e6, g(18)), (g(83), g(18)), (g(83), g(22)), (sch.pin("U1", "3").x / 1e6, g(22))])
        sch.wire_chain_mm([(sch.pin("U2", "7").x / 1e6, g(20)), (g(82), g(20)), (g(82), g(24)), (sch.pin("U1", "4").x / 1e6, g(24))])
        sch.wire_chain_mm([(sch.pin("U2", "8").x / 1e6, g(23)), (g(81), g(23)), (g(81), g(26)), (sch.pin("U1", "5").x / 1e6, g(26))])

        # 65 MHz Clock tree: U3.5 (CLK0_65M) -> ADC_CLK_65M -> U2.4 (CLK_IN) & U1.7 (JA4_MRCC), plus R5 (33R) from U1.6 (JA6_ODDR)
        sch.place("Device:R", "R5", "33R", g(85.5), g(28), SSO.SSO_90, footprint="PYNQSDR:R_0805_RF", ref_off=(0, -3.2), val_off=(0, 3.0))
        sch.wire(sch.pin("R5", "2"), sch.pin("U1", "6"))
        sch.wire_chain_mm([
            (sch.pin("U3", "5").x / 1e6, g(50)),
            (g(80), g(50)),
            (g(80), g(30)),
            (sch.pin("U1", "7").x / 1e6, g(30)),
        ])
        sch.wire_chain_mm([(g(80), g(33)), (g(62), g(33)), (g(62), g(24)), (sch.pin("U2", "4").x / 1e6, g(24))])
        sch.junction_mm(g(80), g(33))
        sch.wire_ortho(sch.pin("R5", "1"), v2(g(80), g(30)), hv_first=False)
        sch.junction_mm(g(84), g(30))
        sch.label_mm("CLK_65M", g(70), g(33))

        # I2C labels at U1.8 & U1.9 (placed inside right box margin)
        sch.wire_mm(sch.pin("U1", "8").x / 1e6, g(21), g(105.5), g(21))
        sch.label_mm("CK_SCL", g(105.5), g(21))
        sch.wire_mm(sch.pin("U1", "9").x / 1e6, g(23), g(105.5), g(23))
        sch.label_mm("CK_SDA", g(105.5), g(23))

        # U1.10 GND + single PWR_FLAG on GND
        g_u1 = sch.power("GND", g(106), g(35), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U1", "10"), g_u1)
        pf_gnd = sch.pwr_flag(g(106), g(34), SSO.SSO_0)
        sch.wire_mm(g(106), g(34), g(106), g(35))
        sch.junction_mm(g(106), g(34))

        sch.finish()

        # --- 2-Layer RF PCB Layout (`155 x 90 mm`) ---
        brd.sync_from_schematic()
        rf = RfPcbHelper(brd, x1, y1, x2, y2, x_part=106.0)

        # Left-edge SMA (dy = 45.0 -> y = 80.0, facing -X outward!) + Top-edge 5V header J2 (dx = 10.0 -> x = 40.0)
        brd.place_fp("J1", 30.0, 80.0, angle_deg=0.0, ref_dx=4.5, ref_dy=-5.8)
        brd.place_fp("J2", 40.0, 39.0, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.4)

        # Dual clamping Schottky diodes + compact 7-pole Chebyshev LPF + FT37-43 Balun
        brd.place_fp("D1", 38.0, 86.2, angle_deg=90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("D2", 42.5, 86.2, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("C1", 47.0, 86.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("L1", 53.2, 80.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-6.4)
        brd.place_fp("C2", 59.4, 86.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("L2", 65.6, 80.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-6.4)
        brd.place_fp("C3", 71.8, 86.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("L3", 78.0, 80.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-6.4)
        brd.place_fp("C4", 84.2, 86.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("T1", 92.5, 82.54, angle_deg=0.0, ref_dx=0.0, ref_dy=-6.6)
        brd.place_fp("R1", 101.5, 86.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)

        # Ultra-low-noise LT3042 analog LDO island (top-left RF/Analog quadrant)
        brd.place_fp("C5", 62.5, 44.5, angle_deg=-90.0, ref_dx=-4.4, ref_dy=0.0)
        brd.place_fp("FB1", 69.0, 48.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-3.2)
        brd.place_fp("C6", 74.0, 53.5, angle_deg=-90.0, ref_dx=-3.4, ref_dy=0.0)
        brd.place_fp("U4", 80.5, 50.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-4.5)
        brd.place_fp("R2", 80.5, 58.0, angle_deg=0.0, ref_dx=0.0, ref_dy=4.2)
        brd.place_fp("C7", 89.5, 53.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=5.2)
        brd.place_fp("C8", 96.0, 53.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)

        # Digital / Mixed-Signal Half: AD9226 (straddling/adjacent partition), Si5351A, PYNQ-Z1 HS PMOD
        brd.place_fp("U2", 120.0, 80.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-17.2)
        brd.place_fp("C9", 104.0, 73.5, angle_deg=-90.0, ref_dx=-3.6, ref_dy=0.0)

        brd.place_fp("U3", 120.0, 50.0, angle_deg=0.0, ref_dx=5.5, ref_dy=-9.8)
        brd.place_fp("C10", 109.5, 45.0, angle_deg=-90.0, ref_dx=0.0, ref_dy=-3.6)
        brd.place_fp("R3", 109.5, 52.5, angle_deg=0.0, ref_dx=0.0, ref_dy=-2.6)
        brd.place_fp("R4", 109.5, 57.5, angle_deg=0.0, ref_dx=0.0, ref_dy=2.6)
        brd.place_fp("R5", 133.8, 87.16, angle_deg=0.0, ref_dx=0.0, ref_dy=-2.6)

        brd.place_fp("U1", 156.0, 77.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-21.5)

        brd.commit_placements()

        # 50-ohm HF RF Microstrip Chain (0.85 mm F.Cu along y = 80.0)
        rf.rf_pads("J1", "1", "L1", "1")
        rf.route_pads("D1", "2", "J1", "1", width_mm=0.50, mid_pts=[(38.0, 80.0)])
        rf.route_pads("D2", "1", "J1", "1", width_mm=0.50, mid_pts=[(42.5, 80.0)])
        rf.route_pads("C1", "1", "L1", "1", width_mm=0.55, mid_pts=[(47.0, 80.0)])

        rf.rf_pads("L1", "2", "L2", "1")
        rf.route_pads("C2", "1", "L1", "2", width_mm=0.55, mid_pts=[(59.4, 80.0)])

        rf.rf_pads("L2", "2", "L3", "1")
        rf.route_pads("C3", "1", "L2", "2", width_mm=0.55, mid_pts=[(71.8, 80.0)])

        rf.rf_pads("L3", "2", "T1", "1")
        rf.route_pads("C4", "1", "L3", "2", width_mm=0.55, mid_pts=[(84.2, 80.0)])

        rf.rf_pads("T1", "4", "U2", "3")
        rf.route_pads("R1", "1", "T1", "4", width_mm=0.55, mid_pts=[(101.5, 80.0)])

        # +5V rail: U1.1 (137, 61.76) -> B.Cu top lane y=37.2 -> C5.1, J2.1, FB1.1
        rf.sig_via_route(
            "U1", "1",
            via1=(137.0, 37.2),
            via2=(67.0, 42.9),
            r2="C5", p2="1",
            b_mid=[(67.0, 37.2)],
            width_mm=0.65,
        )
        rf.route_pads("C5", "1", "J2", "1", width_mm=0.65, mid_pts=[(48.0, 42.9), (48.0, 39.0)])
        rf.route_pads("C5", "1", "FB1", "1", width_mm=0.65, hv_first=True)

        # LT3042 LDO: FB1.2 -> C6.1, U4.1, U4.2; U4.3 -> R2.1; U4.4 (+5VA) -> C7.1 -> C8.1 -> U2.1
        rf.route_pads("FB1", "2", "U4", "1", width_mm=0.60, hv_first=True)
        rf.route_pads("U4", "1", "U4", "2", width_mm=0.50, mid_pts=[(76.2, 48.0), (76.2, 50.0)])
        rf.route_pads("C6", "1", "U4", "1", width_mm=0.50, mid_pts=[(74.0, 48.0)])
        rf.route_pads("U4", "3", "R2", "1", width_mm=0.40, mid_pts=[(76.2, 52.0), (76.2, 58.0)])

        rf.route_pads("U4", "4", "C7", "1", width_mm=0.65, mid_pts=[(89.5, 48.5)])
        rf.route_pads("C7", "1", "C8", "1", width_mm=0.65, mid_pts=[(89.5, 48.5), (96.0, 48.5)])
        rf.route_pads("C8", "1", "U2", "1", width_mm=0.65, mid_pts=[(99.5, 52.45), (99.5, 69.84)])

        # +3V3 rail: U1.2 (137, 66.84) -> B.Cu -> U2.2 (109, 74.92), C9.1, U3.1 (114.5, 44.92), C10.1, R3.1, R4.1
        rf.sig_via_route(
            "U1", "2",
            via1=(135.0, 66.84),
            via2=(104.0, 71.0),
            r2="C9", p2="1",
            b_mid=[(135.0, 65.0), (104.0, 65.0)],
            width_mm=0.60,
        )
        rf.route_pads("C9", "1", "U2", "2", width_mm=0.55, mid_pts=[(106.5, 72.45), (106.5, 74.92)])
        rf.sig_via_route(
            "U2", "2",
            via1=(106.5, 71.0),
            via2=(106.5, 57.5),
            r2="R4", p2="1",
            width_mm=0.55,
        )
        rf.route_pads("R4", "1", "R3", "1", width_mm=0.50, mid_pts=[(106.5, 57.5), (106.5, 52.5)])
        rf.route_pads("R3", "1", "C10", "1", width_mm=0.50, mid_pts=[(106.5, 52.5), (106.5, 43.95)])
        rf.route_pads("C10", "1", "U3", "1", width_mm=0.55, hv_first=False)

        # Parallel 12-bit bus + OTR (straight clean F.Cu traces between U2 right row x=131 and U1 left row x=137!)
        rf.route_pads("U2", "6", "U1", "3", width_mm=0.42, mid_pts=[(133.5, 72.38), (133.5, 71.92)])
        rf.route_pads("U2", "7", "U1", "4", width_mm=0.42, mid_pts=[(134.5, 77.46), (134.5, 77.00)])
        rf.route_pads("U2", "8", "U1", "5", width_mm=0.42, mid_pts=[(133.5, 82.54), (133.5, 82.08)])

        # Clock tree: U3.5 (125.5, 50.0) -> R5.1 (132.75, 87.16) -> U1.7 (137.0, 92.24) & B.Cu -> U2.4 (109.0, 85.08); R5.2 -> U1.6
        rf.route_pads("U3", "5", "R5", "1", width_mm=0.45, mid_pts=[(128.5, 50.0), (128.5, 84.5), (132.75, 84.5)])
        rf.route_pads("R5", "1", "U1", "7", width_mm=0.45, mid_pts=[(133.2, 87.16), (133.2, 92.24)])
        rf.sig_via_route(
            "R5", "1",
            via1=(133.2, 95.5),
            via2=(106.5, 85.08),
            r2="U2", p2="4",
            b_mid=[(133.2, 98.5), (106.5, 98.5)],
            width_mm=0.45,
        )
        rf.route_pads("R5", "2", "U1", "6", width_mm=0.42)

        # I2C: U3.2 (SCL) & U3.3 (SDA) <-> R3.2 / R4.2 <-> U1.8 / U1.9 (nested top B.Cu lanes y=39.2 & y=41.2)
        rf.route_pads("R3", "2", "U3", "2", width_mm=0.38, mid_pts=[(112.2, 52.5), (112.2, 47.46)])
        rf.route_pads("R4", "2", "U3", "3", width_mm=0.38, mid_pts=[(113.0, 57.5), (113.0, 52.54)])
        rf.sig_via_route(
            "U3", "2",
            via1=(117.5, 39.2),
            via2=(180.5, 69.38),
            r2="U1", p2="8",
            b_mid=[(180.5, 39.2)],
            width_mm=0.38,
        )
        rf.sig_via_route(
            "U3", "3",
            via1=(119.5, 41.2),
            via2=(178.0, 74.46),
            r2="U1", p2="9",
            b_mid=[(178.0, 41.2)],
            width_mm=0.38,
        )

        # Stitch SMD GND pads
        rf.stitch_sma_gnd("J1")
        rf.stitch_smd_gnd("D1", "1", dx=0.0, dy=1.85)
        rf.stitch_smd_gnd("D2", "2", dx=0.0, dy=1.85)
        for ref in ("C1", "C2", "C3", "C4", "R1", "C5", "C6", "C7", "C8", "C10"):
            rf.stitch_smd_gnd(ref, "2", dx=0.0, dy=1.85)
        rf.stitch_smd_gnd("C9", "2", dx=-1.9, dy=0.0)
        rf.stitch_smd_gnd("T1", "2", dx=0.0, dy=2.0)
        rf.stitch_smd_gnd("T1", "3", dx=0.0, dy=2.0)
        rf.stitch_smd_gnd("U4", "5", dx=2.2, dy=0.0)
        rf.stitch_smd_gnd("R2", "2", dx=1.9, dy=0.0)

        rf.draw_board_frame_and_partition(
            "PYNQ-Z1 SDR P1-AD9226 | 0.1-30 MHz HF DIRECT-SAMPLING 65 MSPS (155x90 mm)",
            left_label="ANALOG / 30 MHz LPF, BALUN & LT3042",
            right_label="DIGITAL / AD9226, Si5351A & ZYNQ PMOD",
        )
        n_gnd_vias = rf.finish_with_gnd_pour_and_stitching()

    verify_board_strict(sp, pp)
    export_outputs_local(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "pynq-sdr-p1-ad9226-schematic.png",
        board_png_specs=[(IMG_DIR / "pynq-sdr-p1-ad9226-wiring.png", None)],
        render_3d_specs=[{"out_png": IMG_DIR / "pynq-sdr-p1-ad9226-3d.png", "rotate": "-32,0,24", "zoom": 1.0}],
    )
    return {"name": stem, "size_mm": (155, 90), "gnd_vias": n_gnd_vias}


# ---------------------------------------------------------------------------
# 3. `p2-vna-tx` — Full-Duplex Scalar/Vector Network Analyzer & TX Exciter
# ---------------------------------------------------------------------------


def build_p2_vna_tx() -> Dict[str, object]:
    proj_dir = THIS_DIR / "p2-vna-tx"
    stem = "p2-vna-tx"
    docs_base = "pynq-sdr-p2-vna-tx"
    x1, y1, x2, y2 = 30.0, 30.0, 190.0, 130.0  # 160 x 100 mm

    with open_project_pair(
        proj_dir=proj_dir,
        stem=stem,
        custom_sym_libs=CUSTOM_SYMS,
        custom_fp_libs=CUSTOM_FPS,
        title="PYNQ-Z1 SDR Part 2 (Stage 1) — Full-Duplex Coherent VNA & Direct/Harmonic TX Exciter",
        comment1="AD9708 125 MSPS DAC + 50 MHz LPF + 4x49.9R Directional Bridge + FT37-43 + AD9226 RX",
    ) as (kicad, sch, brd, sp, pp):
        # --- Schematic ---
        sch.section_box(g(6), g(8), g(61), g(42), "TX 50 MHz LPF & 50R WHEATSTONE DIRECTIONAL BRIDGE")
        sch.section_box(g(6), g(44), g(61), g(66), "LT3042 ULTRA-CLEAN DUAL DAC/ADC ANALOG RAILS")
        sch.section_box(g(62), g(8), g(87), g(66), "AD9708 TX DAC & AD9226 RX ADC")
        sch.section_box(g(89), g(8), g(114.5), g(66), "PYNQ-Z1 COHERENT VNA ENGINE")

        # Left-edge VNA Ports: J1 (PORT 1 DUT / TX) at (g(11), g(17)) & J2 (PORT 2 S21 / RX) at (g(11), g(33))
        sch.place("PYNQSDR:SMA_50R", "J1", "PORT1_DUT_S11", g(11), g(17), SSO.SSO_0, footprint="PYNQSDR:SMA_Edge_Launch", ref_off=(0, -7.2), val_off=(0, 7.2))
        g_j1 = sch.power("GND", g(14), g(21), SSO.SSO_0)
        sch.wire_ortho(sch.pin("J1", "2"), g_j1)

        sch.place("PYNQSDR:SMA_50R", "J2", "PORT2_RX_S21", g(11), g(33), SSO.SSO_0, footprint="PYNQSDR:SMA_Edge_Launch", ref_off=(0, -7.2), val_off=(0, 7.2))
        g_j2 = sch.power("GND", g(14), g(37), SSO.SSO_0)
        sch.wire_ortho(sch.pin("J2", "2"), g_j2)

        # 50-Ohm Resistive Directional Wheatstone Bridge (4 x 49.9R: R2, R3, R4, R5) + Balun T1
        # Bridge top drive node `BRG_DRV` fed from TX LPF:
        #   Arm A (DUT): BRG_DRV -> R2 (49.9R) -> PORT1_NODE (J1.1 & T1.1 PRI+)
        #   Arm B (Ref): BRG_DRV -> R3 (49.9R) -> REF_NODE (T1.2 PRI-) -> R4 (49.9R) -> GND
        #   S21 / Detector return: T1.4 SEC+ + R5 (49.9R from J2.1 via C11) -> ADC RFIN_50R (terminated by R6 49.9R)
        sch.place("Device:R", "R2", "49.9R", g(21.5), g(16), SSO.SSO_90, footprint="PYNQSDR:R_0805_RF", ref_off=(0, -3.2), val_off=(0, 3.0))
        sch.place("Device:R", "R3", "49.9R", g(21.5), g(23), SSO.SSO_90, footprint="PYNQSDR:R_0805_RF", ref_off=(0, -3.2), val_off=(0, 3.0))
        sch.place("Device:R", "R4", "49.9R", g(18), g(27.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(-3.5, -1.0), val_off=(-3.5, 1.2))
        g_r4 = sch.power("GND", g(18), g(31), SSO.SSO_0)
        sch.wire(sch.pin("R4", "2"), g_r4)

        sch.place("PYNQSDR:Balun_FT37_43", "T1", "FT37-43_BRG", g(29), g(29), SSO.SSO_0, footprint="PYNQSDR:Balun_FT37_43_SMD", ref_off=(0, -7.2), val_off=(0, 7.2))

        # Wire PORT1_NODE (J1.1 -> R2.1 & T1.1)
        sch.wire(sch.pin("J1", "1"), sch.pin("R2", "1"))
        sch.wire_chain_mm([(g(17), g(16)), (g(17), g(28)), (sch.pin("T1", "1").x / 1e6, g(28))])
        sch.junction_mm(g(17), g(16))

        # Wire REF_NODE (R3.1 -> R4.1 & T1.2)
        sch.wire_chain_mm([(sch.pin("R3", "1").x / 1e6, g(23)), (g(18), g(23)), (g(18), sch.pin("R4", "1").y / 1e6)])
        sch.wire_chain_mm([(g(18), g(24)), (g(23), g(24)), (g(23), g(30)), (sch.pin("T1", "2").x / 1e6, g(30))])
        sch.junction_mm(g(18), g(24))

        # Bridge Drive node `BRG_DRV` at x = g(25)
        sch.wire_chain_mm([(sch.pin("R2", "2").x / 1e6, g(16)), (g(25), g(16)), (g(25), g(23)), (sch.pin("R3", "2").x / 1e6, g(23))])

        # 7th-Order 50 MHz TX Reconstruction LPF between BRG_DRV (left) and AD9708 IOUT_50R (right):
        # C4(68pF) - L3(220nH) - C3(150pF) - L2(270nH) - C2(150pF) - L1(220nH) - C1(68pF) + R1(49.9R DAC load)
        for ref, val, ix in (("C4", "68pF", 28), ("C3", "150pF", 35), ("C2", "150pF", 42), ("C1", "68pF", 49)):
            sch.place("Device:C", ref, val, g(ix), g(19.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.6, -1.0), val_off=(2.6, 1.2))
            gp = sch.power("GND", g(ix), g(23), SSO.SSO_0)
            sch.wire(sch.pin(ref, "2"), gp)
        for ref, val, ix in (("L3", "220nH", 31.5), ("L2", "270nH", 38.5), ("L1", "220nH", 45.5)):
            sch.place("Device:L", ref, val, g(ix), g(16), SSO.SSO_90, footprint="PYNQSDR:L_Toroid_T37_6_SMD", ref_off=(0, -3.4), val_off=(0, 3.4))

        sch.place("Device:R", "R1", "49.9R", g(54), g(19.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.2, -1.0), val_off=(2.2, 1.2))
        g_r1 = sch.power("GND", g(54), g(23), SSO.SSO_0)
        sch.wire(sch.pin("R1", "2"), g_r1)

        sch.wire_mm(g(25), g(16), sch.pin("L3", "1").x / 1e6, g(16))
        sch.junction_mm(g(25), g(16))
        sch.wire_mm(g(28), g(16), g(28), sch.pin("C4", "1").y / 1e6)
        sch.junction_mm(g(28), g(16))
        sch.wire(sch.pin("L3", "2"), sch.pin("L2", "1"))
        sch.wire_mm(g(35), g(16), g(35), sch.pin("C3", "1").y / 1e6)
        sch.junction_mm(g(35), g(16))
        sch.wire(sch.pin("L2", "2"), sch.pin("L1", "1"))
        sch.wire_mm(g(42), g(16), g(42), sch.pin("C2", "1").y / 1e6)
        sch.junction_mm(g(42), g(16))
        sch.wire_mm(sch.pin("L1", "2").x / 1e6, g(16), g(56), g(16))
        sch.wire_mm(g(49), g(16), g(49), sch.pin("C1", "1").y / 1e6)
        sch.junction_mm(g(49), g(16))
        sch.wire_mm(g(54), g(16), g(54), sch.pin("R1", "1").y / 1e6)
        sch.junction_mm(g(54), g(16))
        sch.label_mm("DAC_IOUT", g(56), g(16))

        # S21 Port 2 + Bridge Detector combiner into ADC_RFIN
        g_t1s = sch.power("GND", g(35), g(33), SSO.SSO_0)
        sch.wire_ortho(sch.pin("T1", "3"), g_t1s)

        sch.place("Device:C", "C11", "100nF", g(21.5), g(32), SSO.SSO_90, footprint="PYNQSDR:C_0805_RF", ref_off=(0, -3.4), val_off=(0, 3.2))
        sch.place("Device:R", "R5", "49.9R", g(28.5), g(38), SSO.SSO_90, footprint="PYNQSDR:R_0805_RF", ref_off=(0, -3.2), val_off=(0, 3.0))
        sch.wire(sch.pin("J2", "1"), sch.pin("C11", "1"))
        sch.wire_chain_mm([(sch.pin("C11", "2").x / 1e6, g(32)), (g(25), g(32)), (g(25), g(38)), (sch.pin("R5", "1").x / 1e6, g(38))])

        sch.place("Device:R", "R6", "49.9R", g(44), g(35.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.6, -1.0), val_off=(2.6, 1.2))
        g_r6 = sch.power("GND", g(44), g(39), SSO.SSO_0)
        sch.wire(sch.pin("R6", "2"), g_r6)

        sch.wire_chain_mm([(sch.pin("T1", "4").x / 1e6, g(28)), (g(38), g(28)), (g(38), g(32)), (g(55), g(32))])
        sch.wire_chain_mm([(sch.pin("R5", "2").x / 1e6, g(38)), (g(38), g(38)), (g(38), g(32))])
        sch.junction_mm(g(38), g(32))
        sch.wire_mm(g(44), g(32), g(44), sch.pin("R6", "1").y / 1e6)
        sch.junction_mm(g(44), g(32))
        sch.label_mm("ADC_RFIN", g(55), g(32))

        # Power section: +5V -> FB1 -> U4 (LT3042) -> +5VA -> FB2 (VDD_DAC) & FB3 (VDD_ADC)
        p5v_in = sch.power("+5V", g(10), g(48), SSO.SSO_0)
        sch.place("Device:L_Ferrite", "FB1", "600R@100M", g(14.5), g(50), SSO.SSO_90, footprint="PYNQSDR:L_1008_RF", ref_off=(0, -3.4), val_off=(0, 3.2))
        sch.wire_ortho(p5v_in, sch.pin("FB1", "1"), hv_first=False)
        sch.place("Device:C", "C5", "100nF", g(19), g(55.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(-2.2, -1.0), val_off=(-2.2, 1.2))
        g_c5 = sch.power("GND", g(19), g(59), SSO.SSO_0)
        sch.wire(sch.pin("C5", "2"), g_c5)

        sch.place("PYNQSDR:LT3042_LDO", "U4", "LT3042", g(26), g(52), SSO.SSO_0, footprint="PYNQSDR:MSOP10_LT3042", ref_off=(0, -9.8), val_off=(0, 9.8))
        sch.wire(sch.pin("FB1", "2"), sch.pin("U4", "1"))
        sch.wire_mm(g(19), g(50), g(19), sch.pin("C5", "1").y / 1e6)
        sch.junction_mm(g(19), g(50))
        sch.wire_chain_mm([(g(20), g(50)), (g(20), g(52)), (sch.pin("U4", "2").x / 1e6, g(52))])
        sch.junction_mm(g(20), g(50))
        pf_vin = sch.pwr_flag(g(20), g(48), SSO.SSO_0)
        sch.wire_mm(g(20), g(48), g(20), g(50))

        sch.place("Device:R", "R7", "49.9k", g(22), g(58.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.6, -1.0), val_off=(2.6, 1.2))
        sch.wire(sch.pin("U4", "3"), sch.pin("R7", "1"))
        g_r7 = sch.power("GND", g(22), g(62), SSO.SSO_0)
        sch.wire(sch.pin("R7", "2"), g_r7)
        g_u4 = sch.power("GND", g(32), g(59), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U4", "5"), g_u4)

        # Dual isolated ferrite branches from U4.4 (+5VA): FB2 -> VDD_DAC, FB3 -> VDD_ADC
        sch.place("Device:L_Ferrite", "FB2", "600R@100M", g(37.5), g(48), SSO.SSO_90, footprint="PYNQSDR:L_1008_RF", ref_off=(0, -3.2), val_off=(0, 3.0))
        sch.place("Device:L_Ferrite", "FB3", "600R@100M", g(37.5), g(56), SSO.SSO_90, footprint="PYNQSDR:L_1008_RF", ref_off=(0, -3.2), val_off=(0, 3.0))
        sch.wire_chain_mm([(sch.pin("U4", "4").x / 1e6, g(50)), (g(33), g(50)), (g(33), g(48)), (sch.pin("FB2", "1").x / 1e6, g(48))])
        sch.wire_chain_mm([(g(33), g(50)), (g(33), g(56)), (sch.pin("FB3", "1").x / 1e6, g(56))])
        sch.junction_mm(g(33), g(50))

        # Decoupling on VDD_DAC (C6 10uF + C7 100nF + PWR_FLAG)
        sch.place("Device:C", "C6", "10uF", g(44), g(50.5), SSO.SSO_0, footprint="PYNQSDR:C_1210_Bulk", ref_off=(2.4, -1.0), val_off=(2.4, 1.2))
        sch.place("Device:C", "C7", "100nF", g(50), g(50.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.4, -1.0), val_off=(2.4, 1.2))
        g_c6 = sch.power("GND", g(44), g(54), SSO.SSO_0)
        g_c7 = sch.power("GND", g(50), g(54), SSO.SSO_0)
        sch.wire(sch.pin("C6", "2"), g_c6)
        sch.wire(sch.pin("C7", "2"), g_c7)
        sch.wire_mm(sch.pin("FB2", "2").x / 1e6, g(48), g(58), g(48))
        sch.wire_mm(g(44), g(48), g(44), sch.pin("C6", "1").y / 1e6)
        sch.junction_mm(g(44), g(48))
        sch.wire_mm(g(50), g(48), g(50), sch.pin("C7", "1").y / 1e6)
        sch.junction_mm(g(50), g(48))
        pf_dac = sch.pwr_flag(g(42), g(46), SSO.SSO_0)
        sch.wire_mm(g(42), g(46), g(42), g(48))
        sch.junction_mm(g(42), g(48))
        sch.label_mm("VDD_DAC", g(58), g(48))

        # Decoupling on VDD_ADC (C8 10uF + C9 100nF + PWR_FLAG)
        sch.place("Device:C", "C8", "10uF", g(44), g(59.5), SSO.SSO_0, footprint="PYNQSDR:C_1210_Bulk", ref_off=(2.4, -1.0), val_off=(2.4, 1.2))
        sch.place("Device:C", "C9", "100nF", g(50), g(59.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.4, -1.0), val_off=(2.4, 1.2))
        g_c8 = sch.power("GND", g(44), g(63), SSO.SSO_0)
        g_c9 = sch.power("GND", g(50), g(63), SSO.SSO_0)
        sch.wire(sch.pin("C8", "2"), g_c8)
        sch.wire(sch.pin("C9", "2"), g_c9)
        sch.wire_mm(sch.pin("FB3", "2").x / 1e6, g(56), g(58), g(56))
        sch.wire_mm(g(44), g(56), g(44), sch.pin("C8", "1").y / 1e6)
        sch.junction_mm(g(44), g(56))
        sch.wire_mm(g(50), g(56), g(50), sch.pin("C9", "1").y / 1e6)
        sch.junction_mm(g(50), g(56))
        pf_adc = sch.pwr_flag(g(42), g(55), SSO.SSO_0)
        sch.wire_mm(g(42), g(55), g(42), g(56))
        sch.junction_mm(g(42), g(56))
        sch.label_mm("VDD_ADC", g(58), g(56))

        # U2: AD9708_DAC at (g(74), g(20)):
        # 1=VDD_5V(g(69),g(17)), 2=DB7_0(g(69),g(19)), 3=CLOCK(g(69),g(21)), 4=AGND(g(69),g(23)), 5=IOUT_50R(g(79),g(19))
        sch.place("PYNQSDR:AD9708_DAC", "U2", "AD9708_125MSPS", g(74), g(20), SSO.SSO_0, footprint="PYNQSDR:AD9708_Module_5Pin", ref_off=(0, -12.2), val_off=(0, 12.2))
        sch.wire_mm(g(64), g(17), sch.pin("U2", "1").x / 1e6, g(17))
        sch.label_mm("VDD_DAC", g(64), g(17))
        sch.wire_mm(g(64), g(19), sch.pin("U2", "2").x / 1e6, g(19))
        sch.label_mm("DAC_DB7_0", g(64), g(19))
        sch.wire_mm(g(64), g(21), sch.pin("U2", "3").x / 1e6, g(21))
        sch.label_mm("DAC_CLK", g(64), g(21))
        g_u2 = sch.power("GND", g(66), g(25), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U2", "4"), g_u2)
        sch.wire_mm(sch.pin("U2", "5").x / 1e6, g(19), g(80.5), g(19))
        sch.label_mm("DAC_IOUT", g(80.5), g(19), size_mm=1.05)

        # U3: AD9226_65MSPS at (g(74), g(48)):
        # 1=+5V_ANA(g(68),g(43)), 2=+3V3_IO(g(68),g(45)), 3=RFIN_50R(g(68),g(47)), 4=CLK_IN(g(68),g(50)),
        # 5=AGND(g(68),g(53)), 6=D7_0(g(80),g(44)), 7=D11_8(g(80),g(46)), 8=OTR(g(80),g(49)), 9=DGND(g(80),g(53))
        sch.place("PYNQSDR:AD9226_65MSPS", "U3", "AD9226_65MSPS", g(74), g(48), SSO.SSO_0, footprint="PYNQSDR:AD9226_Module_9Pin", ref_off=(0, -17.2), val_off=(0, 17.2))
        sch.wire_mm(g(63), g(43), sch.pin("U3", "1").x / 1e6, g(43))
        sch.label_mm("VDD_ADC", g(63), g(43))

        p3v3_u3 = sch.power("+3V3", g(63), g(41), SSO.SSO_0)
        sch.wire_chain_mm([(g(63), g(41)), (g(66), g(41)), (g(66), g(45)), (sch.pin("U3", "2").x / 1e6, g(45))])
        sch.place("Device:C", "C10", "100nF", g(63), g(58.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.4, -1.0), val_off=(2.4, 1.2))
        p3v3_c10 = sch.power("+3V3", g(63), g(55), SSO.SSO_0)
        g_c10 = sch.power("GND", g(63), g(62), SSO.SSO_0)
        sch.wire(p3v3_c10, sch.pin("C10", "1"))
        sch.wire(sch.pin("C10", "2"), g_c10)

        sch.wire_mm(g(63), g(47), sch.pin("U3", "3").x / 1e6, g(47))
        sch.label_mm("ADC_RFIN", g(63), g(47))
        sch.wire_mm(g(63), g(50), sch.pin("U3", "4").x / 1e6, g(50))
        sch.label_mm("ADC_CLK", g(63), g(50))

        g_u3a = sch.power("GND", g(66), g(55), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U3", "5"), g_u3a)
        g_u3d = sch.power("GND", g(82), g(55), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U3", "9"), g_u3d)

        sch.nc(sch.pin("U3", "7"))
        sch.nc(sch.pin("U3", "8"))

        # U1: PYNQ_Z1_VNA at (g(100), g(44)):
        # 1=5V0_OUT(g(93),g(39)), 2=3V3_OUT(g(93),g(41)), 5=PMOD_D11_0(g(93),g(44)), 6=JA6_ADC_CLK(g(93),g(46)),
        # 7=GND(g(93),g(49)), 3=CK_IO7_0(g(107),g(41)), 4=CK8_DAC_CLK(g(107),g(43))
        sch.place("PYNQSDR:PYNQ_Z1_VNA", "U1", "PYNQ-Z1_VNA", g(100), g(44), SSO.SSO_0, footprint="PYNQSDR:PYNQ_Z1_Module_7Pin", ref_off=(0, -17.2), val_off=(0, 17.2))
        p5v_u1 = sch.power("+5V", g(91), g(36), SSO.SSO_0)
        sch.wire_ortho(p5v_u1, sch.pin("U1", "1"), hv_first=False)
        p3v3_u1 = sch.power("+3V3", g(90), g(38), SSO.SSO_0)
        sch.wire_ortho(p3v3_u1, sch.pin("U1", "2"), hv_first=False)

        sch.wire(sch.pin("U3", "6"), sch.pin("U1", "5"))
        sch.wire_mm(g(89), g(46), sch.pin("U1", "6").x / 1e6, g(46))
        sch.label_mm("ADC_CLK", g(89), g(46))

        sch.wire_mm(sch.pin("U1", "3").x / 1e6, g(41), g(107.5), g(41))
        sch.label_mm("DAC_DB7_0", g(107.5), g(41), size_mm=1.02)
        sch.wire_mm(sch.pin("U1", "4").x / 1e6, g(43), g(107.5), g(43))
        sch.label_mm("DAC_CLK", g(107.5), g(43), size_mm=1.02)

        g_u1 = sch.power("GND", g(91), g(53), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U1", "7"), g_u1)
        pf_gnd = sch.pwr_flag(g(91), g(52), SSO.SSO_0)
        sch.wire_mm(g(91), g(52), g(91), g(53))
        sch.junction_mm(g(91), g(52))

        sch.finish()

        # --- 2-Layer RF PCB Layout (`160 x 100 mm`) ---
        brd.sync_from_schematic()
        rf = RfPcbHelper(brd, x1, y1, x2, y2, x_part=106.0)

        # Left-edge SMAs spaced 40 mm vertically (>= 18 mm!): J1 at y=55 (dy=25), J2 at y=95 (dy=65)
        brd.place_fp("J1", 30.0, 55.0, angle_deg=0.0, ref_dx=4.5, ref_dy=-5.8)
        brd.place_fp("J2", 30.0, 95.0, angle_deg=0.0, ref_dx=4.5, ref_dy=-5.8)

        # Resistive Wheatstone Directional Bridge + FT37-43 Balun (left RF front-end)
        brd.place_fp("R2", 42.5, 55.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-2.8)
        brd.place_fp("R3", 42.5, 62.0, angle_deg=0.0, ref_dx=0.0, ref_dy=2.8)
        brd.place_fp("R4", 37.5, 67.0, angle_deg=-90.0, ref_dx=-3.4, ref_dy=0.0)
        brd.place_fp("T1", 56.0, 74.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-7.2)
        brd.place_fp("C11", 43.0, 95.0, angle_deg=0.0, ref_dx=0.0, ref_dy=2.8)
        brd.place_fp("R5", 56.0, 95.0, angle_deg=0.0, ref_dx=0.0, ref_dy=2.8)
        brd.place_fp("R6", 73.0, 95.0, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)

        # 7th-Order 50 MHz TX Reconstruction LPF (x = 49 .. 98 along y = 55.0)
        brd.place_fp("C4", 49.0, 48.5, angle_deg=90.0, ref_dx=0.0, ref_dy=-4.6)
        brd.place_fp("L3", 55.5, 55.0, angle_deg=0.0, ref_dx=0.0, ref_dy=6.4)
        brd.place_fp("C3", 62.0, 48.5, angle_deg=90.0, ref_dx=0.0, ref_dy=-4.6)
        brd.place_fp("L2", 68.5, 55.0, angle_deg=0.0, ref_dx=0.0, ref_dy=6.4)
        brd.place_fp("C2", 75.0, 48.5, angle_deg=90.0, ref_dx=0.0, ref_dy=-4.6)
        brd.place_fp("L1", 81.5, 55.0, angle_deg=0.0, ref_dx=0.0, ref_dy=6.4)
        brd.place_fp("C1", 88.0, 48.5, angle_deg=90.0, ref_dx=0.0, ref_dy=-4.6)
        brd.place_fp("R1", 93.0, 48.5, angle_deg=90.0, ref_dx=0.0, ref_dy=-4.6)

        # LT3042 + Dual Ferrite Decoupling Island (bottom-left analog power bay)
        brd.place_fp("FB1", 52.0, 110.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-3.2)
        brd.place_fp("C5", 57.5, 115.5, angle_deg=-90.0, ref_dx=-3.4, ref_dy=0.0)
        brd.place_fp("U4", 64.0, 112.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-4.5)
        brd.place_fp("R7", 64.0, 119.5, angle_deg=0.0, ref_dx=-4.8, ref_dy=0.0)
        brd.place_fp("FB2", 76.0, 106.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-3.2)
        brd.place_fp("C6", 83.5, 102.5, angle_deg=90.0, ref_dx=0.0, ref_dy=-5.2)
        brd.place_fp("C7", 89.5, 102.5, angle_deg=90.0, ref_dx=0.0, ref_dy=-4.6)
        brd.place_fp("FB3", 76.0, 113.0, angle_deg=0.0, ref_dx=0.0, ref_dy=3.2)
        brd.place_fp("C8", 83.5, 116.5, angle_deg=-90.0, ref_dx=-4.2, ref_dy=0.0)
        brd.place_fp("C9", 89.5, 116.5, angle_deg=-90.0, ref_dx=3.6, ref_dy=0.0)

        # Mixed-Signal / Digital Right Half:
        # U2 AD9708 rotated 180 deg -> Pin 5 (IOUT_50R) faces LEFT (-X) at (111, 55.0) straight into TX LPF!
        brd.place_fp("U2", 120.0, 55.0, angle_deg=180.0, ref_dx=0.0, ref_dy=-12.2)
        brd.place_fp("U3", 120.0, 95.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-17.2)
        brd.place_fp("C10", 102.5, 88.5, angle_deg=90.0, ref_dx=-3.6, ref_dy=0.0)
        brd.place_fp("U1", 160.0, 80.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-19.2)

        brd.commit_placements()

        # 50-Ohm TX Reconstruction LPF & Wheatstone Bridge (0.85 mm F.Cu)
        rf.rf_pads("U2", "5", "L1", "2")
        rf.route_pads("R1", "1", "U2", "5", width_mm=0.55, mid_pts=[(93.0, 55.0)])
        rf.route_pads("C1", "1", "L1", "2", width_mm=0.55, mid_pts=[(88.0, 55.0)])
        rf.rf_pads("L1", "1", "L2", "2")
        rf.route_pads("C2", "1", "L1", "1", width_mm=0.55, mid_pts=[(75.0, 55.0)])
        rf.rf_pads("L2", "1", "L3", "2")
        rf.route_pads("C3", "1", "L2", "1", width_mm=0.55, mid_pts=[(62.0, 55.0)])
        rf.rf_pads("L3", "1", "R2", "2")
        rf.route_pads("C4", "1", "L3", "1", width_mm=0.55, mid_pts=[(49.0, 55.0)])
        rf.route_pads("R2", "2", "R3", "2", width_mm=0.65, mid_pts=[(46.5, 55.0), (46.5, 62.0)])

        # Bridge Port 1 & Reference arms -> FT37-43 Balun T1
        rf.rf_pads("J1", "1", "R2", "1")
        rf.sig_via_route(
            "R2", "1",
            via1=(39.5, 58.5),
            via2=(48.8, 58.5),
            r2="T1", p2="1",
            width_mm=0.65,
        )
        rf.route_pads("R3", "1", "R4", "1", width_mm=0.60, mid_pts=[(37.5, 62.0)])
        rf.route_pads("R4", "1", "T1", "2", width_mm=0.60, mid_pts=[(44.0, 65.95), (44.0, 76.54)])

        # RX Detector & Port 2 S21 -> U3.3 (109.0, 95.0)
        rf.rf_pads("J2", "1", "C11", "1")
        rf.rf_pads("C11", "2", "R5", "1")
        rf.rf_pads("R5", "2", "U3", "3", mid_pts=[(66.0, 95.0), (66.0, 93.2), (109.0, 93.2)])
        rf.route_pads("T1", "4", "R5", "2", width_mm=0.65, mid_pts=[(66.0, 71.46), (66.0, 93.2)])
        rf.route_pads("R6", "1", "R5", "2", width_mm=0.55, mid_pts=[(73.0, 93.2)])

        # +5V input: U1.1 (141, 64.76) -> F.Cu top-over -> outer B.Cu x=187.5 -> FB1.1 (50.7, 110.0)
        rf.route_pts([(141.0, 64.76), (141.0, 59.0), (187.5, 59.0)], "+5V", layer=BL.BL_F_Cu, width_mm=0.65)
        brd.via(187.5, 59.0, "+5V")
        rf.vias_placed.append((187.5, 59.0, "+5V"))
        rf.route_pts([(187.5, 59.0), (187.5, 121.0), (48.0, 121.0), (48.0, 110.0)], "+5V", layer=BL.BL_B_Cu, width_mm=0.65)
        brd.via(48.0, 110.0, "+5V")
        rf.vias_placed.append((48.0, 110.0, "+5V"))
        rf.route_pts([(48.0, 110.0), rf.xy("FB1", "1")], "+5V", layer=BL.BL_F_Cu, width_mm=0.65)
        rf.route_pads("FB1", "2", "U4", "1", width_mm=0.60, hv_first=True)
        rf.route_pads("U4", "1", "U4", "2", width_mm=0.50, mid_pts=[(59.8, 110.0), (59.8, 112.0)])
        rf.route_pads("C5", "1", "U4", "1", width_mm=0.50, mid_pts=[(57.5, 110.0)])
        rf.route_pads("U4", "3", "R7", "1", width_mm=0.40, mid_pts=[(59.8, 114.0), (59.8, 119.5)])

        # +5VA output (U4.4 at (66.6, 110.5)) -> FB2.1 (74.7, 106.0) & FB3.1 (74.7, 113.0)
        rf.route_pads("U4", "4", "FB2", "1", width_mm=0.65, mid_pts=[(71.0, 110.5), (71.0, 106.0)])
        rf.route_pads("U4", "4", "FB3", "1", width_mm=0.65, mid_pts=[(71.0, 110.5), (71.0, 113.0)])

        # VDD_DAC: FB2.2 (77.3, 106.0) -> C6.1 -> C7.1 -> B.Cu -> U2.1 (129.0, 62.62)
        rf.route_pads("FB2", "2", "C6", "1", width_mm=0.60, mid_pts=[(83.5, 106.0)])
        rf.route_pads("C6", "1", "C7", "1", width_mm=0.60, mid_pts=[(83.5, 106.0), (89.5, 106.0)])
        rf.sig_via_route(
            "C7", "1",
            via1=(93.5, 106.0),
            via2=(125.0, 62.62),
            r2="U2", p2="1",
            b_mid=[(93.5, 68.0), (125.0, 68.0)],
            width_mm=0.60,
        )

        # VDD_ADC: FB3.2 (77.3, 113.0) -> C8.1 -> C9.1 -> B.Cu -> U3.1 (109.0, 84.84)
        rf.route_pads("FB3", "2", "C8", "1", width_mm=0.60, mid_pts=[(83.5, 113.0)])
        rf.route_pads("C8", "1", "C9", "1", width_mm=0.60, mid_pts=[(83.5, 113.0), (89.5, 113.0)])
        rf.sig_via_route(
            "C9", "1",
            via1=(96.5, 113.0),
            via2=(103.5, 82.0),
            r2="U3", p2="1",
            b_mid=[(96.5, 82.0)],
            width_mm=0.60,
        )

        # +3V3: U1.2 (141, 72.38) -> B.Cu -> U3.2 (109, 89.92) & C10.1
        rf.sig_via_route(
            "U1", "2",
            via1=(138.5, 72.38),
            via2=(106.0, 89.55),
            r2="C10", p2="1",
            b_mid=[(106.0, 72.38)],
            width_mm=0.55,
        )
        rf.route_pads("C10", "1", "U3", "2", width_mm=0.55, mid_pts=[(106.0, 89.55), (106.0, 89.92)])

        # Digital buses: U3.6 -> U1.5, U1.6 -> U3.4, U1.3 -> U2.2, U1.4 -> U2.3
        rf.route_pads("U3", "6", "U1", "5", width_mm=0.45, mid_pts=[(135.0, 87.38), (135.0, 80.0)])
        rf.sig_via_route(
            "U1", "6",
            via1=(138.5, 87.62),
            via2=(105.5, 100.08),
            r2="U3", p2="4",
            b_mid=[(138.5, 114.0), (105.5, 114.0)],
            width_mm=0.45,
        )
        rf.sig_via_route(
            "U1", "3",
            via1=(182.0, 74.92),
            via2=(133.5, 57.54),
            r2="U2", p2="2",
            b_mid=[(182.0, 44.0), (133.5, 44.0)],
            width_mm=0.45,
        )
        rf.sig_via_route(
            "U1", "4",
            via1=(184.5, 85.08),
            via2=(131.0, 52.46),
            r2="U2", p2="3",
            b_mid=[(184.5, 41.5), (131.0, 41.5)],
            width_mm=0.45,
        )

        # Stitch SMD GND pads
        rf.stitch_sma_gnd("J1")
        rf.stitch_sma_gnd("J2")
        for ref in ("C1", "C2", "C3", "C4", "R1", "C6", "C7"):
            rf.stitch_smd_gnd(ref, "2", dx=0.0, dy=-1.85)
        rf.stitch_smd_gnd("C10", "2", dx=-1.9, dy=0.0)
        for ref in ("R4", "R6", "C5", "C8", "C9"):
            rf.stitch_smd_gnd(ref, "2", dx=0.0, dy=1.85)
        rf.stitch_smd_gnd("T1", "3", dx=0.0, dy=2.0)
        rf.stitch_smd_gnd("U4", "5", dx=2.2, dy=0.0)
        rf.stitch_smd_gnd("R7", "2", dx=1.9, dy=0.0)

        rf.draw_board_frame_and_partition(
            "PYNQ-Z1 SDR P2-VNA-TX | AD9708 + 50R BRIDGE + AD9226 FULL-DUPLEX VNA (160x100 mm)",
            left_label="ANALOG / 50 MHz TX LPF & 50R BRIDGE",
            right_label="DIGITAL / AD9708, AD9226 & ZYNQ VNA",
        )
        n_gnd_vias = rf.finish_with_gnd_pour_and_stitching()

    verify_board_strict(sp, pp)
    export_outputs_local(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "pynq-sdr-p2-vna-tx-schematic.png",
        board_png_specs=[(IMG_DIR / "pynq-sdr-p2-vna-wiring.png", None)],
        render_3d_specs=[{"out_png": IMG_DIR / "pynq-sdr-p2-vna-3d.png", "rotate": "-32,0,24", "zoom": 1.0}],
    )
    return {"name": stem, "size_mm": (160, 100), "gnd_vias": n_gnd_vias}


# ---------------------------------------------------------------------------
# 4. `p2-uhf-4ghz` — 0.4-4.4 GHz Microwave Downconverter & Bandpass-Undersampling Front-End
# ---------------------------------------------------------------------------


def build_p2_uhf_4ghz() -> Dict[str, object]:
    proj_dir = THIS_DIR / "p2-uhf-4ghz"
    stem = "p2-uhf-4ghz"
    docs_base = "pynq-sdr-p2-uhf-4ghz"
    x1, y1, x2, y2 = 25.0, 25.0, 195.0, 125.0  # 170 x 100 mm

    with open_project_pair(
        proj_dir=proj_dir,
        stem=stem,
        custom_sym_libs=CUSTOM_SYMS,
        custom_fp_libs=CUSTOM_FPS,
        title="PYNQ-Z1 SDR Part 2 (Stage 2) — 0.4-4.4 GHz UHF/SHF Downconverter & 78 MHz IF Receiver",
        comment1="SPF5189Z LNA + ADF4351 4.4GHz PLL + ADE-25MH Mixer + 78MHz SAW BPF + AD9226 65MSPS",
    ) as (kicad, sch, brd, sp, pp):
        # --- Schematic ---
        sch.section_box(g(4.5), g(3.8), g(64.5), g(35), "0.4-4.4 GHz LNA, ADE-25MH MIXER & 78 MHz IF BPF")
        sch.section_box(g(4.5), g(37), g(64.5), g(66), "ADF4351 4.4 GHz LO SYNTHESIZER & LT3042 LDO")
        sch.section_box(g(66), g(3.8), g(112), g(66), "AD9226 BANDPASS SAMPLING, Si5351A & ZYNQ CTRL")

        # H1: Machined Aluminum RF Shield Fence (`PYNQSDR:Mechanical_Sync` -> `PYNQSDR:RF_Shield_Fence_V36`)
        sch.place("PYNQSDR:Mechanical_Sync", "H1", "RF_SHIELD", g(8), g(10), SSO.SSO_0, footprint="PYNQSDR:RF_Shield_Fence_V36", hide_ref=True, hide_val=True, exclude_bom=True)

        # RF Input: AE1 + J1 + C1 (100pF DC block) -> U2 (SPF5189Z_LNA)
        sch.place("Device:Antenna", "AE1", "UHF_SHF", g(8), g(19), SSO.SSO_0, exclude_board=True, ref_off=(-2.8, -2.0), val_off=(-2.8, -4.5))
        sch.place("PYNQSDR:SMA_50R", "J1", "RFIN_4G4", g(11), g(22), SSO.SSO_0, footprint="PYNQSDR:SMA_Edge_Launch", ref_off=(0, -7.2), val_off=(0, 7.2))
        sch.wire_ortho(sch.pin("AE1", "1"), sch.pin("J1", "1"), hv_first=False)
        g_j1 = sch.power("GND", g(14), g(26), SSO.SSO_0)
        sch.wire_ortho(sch.pin("J1", "2"), g_j1)

        sch.place("Device:C", "C1", "100pF", g(16.5), g(21), SSO.SSO_90, footprint="PYNQSDR:C_0805_RF", ref_off=(0, -3.4), val_off=(0, 3.2))
        sch.wire(sch.pin("J1", "1"), sch.pin("C1", "1"))

        # U2 SPF5189Z_LNA at (g(23), g(22)): 1=RFIN(g(19),g(21)), 2=GND(g(23),g(26)), 3=RFOUT(g(27),g(21))
        sch.place("PYNQSDR:SPF5189Z_LNA", "U2", "SPF5189Z", g(23), g(22), SSO.SSO_0, footprint="PYNQSDR:SOT89_SPF5189Z", ref_off=(-3.5, -7.8), val_off=(0, 9.6), ref_align="C", val_align="C")
        sch.wire(sch.pin("C1", "2"), sch.pin("U2", "1"))
        g_u2 = sch.power("GND", g(23), g(29), SSO.SSO_0)
        sch.wire(sch.pin("U2", "2"), g_u2)

        # Bias-Tee on U2.3: +5VA -> R1 (22R) -> VBIAS_LNA (decoupled by C2 100pF, C3 100nF, C4 10uF) -> L1 (100nH) -> U2.3
        p5va_lna = sch.power("+5VA", g(28), g(8), SSO.SSO_0)
        sch.place("Device:R", "R1", "22R", g(28), g(10.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.4, -1.0), val_off=(2.4, 1.2))
        sch.place("Device:L", "L1", "100nH", g(28), g(16.5), SSO.SSO_0, footprint="PYNQSDR:L_1008_RF", ref_off=(2.4, -1.0), val_off=(2.4, 1.2))
        sch.wire(p5va_lna, sch.pin("R1", "1"))
        sch.wire(sch.pin("R1", "2"), sch.pin("L1", "1"))
        sch.wire_mm(g(28), sch.pin("L1", "2").y / 1e6, g(28), g(21))

        for ref, val, fp, ix in (
            ("C2", "100pF", "PYNQSDR:C_0805_RF", 14),
            ("C3", "100nF", "PYNQSDR:C_0805_RF", 19),
            ("C4", "10uF", "PYNQSDR:C_1210_Bulk", 24),
        ):
            sch.place("Device:C", ref, val, g(ix), g(14.5), SSO.SSO_0, footprint=fp, ref_off=(2.0, -1.0), val_off=(2.0, 1.2))
            gp = sch.power("GND", g(ix), g(17), SSO.SSO_0)
            sch.wire(sch.pin(ref, "2"), gp)
        sch.wire_mm(g(14), g(13), g(28), g(13))
        sch.junction_mm(g(28), g(13))
        for ix in (19, 24):
            sch.junction_mm(g(ix), g(13))

        # C5 (100pF DC block) -> U3 (ADE_25MH_Mixer) at (g(39), g(23)):
        # 1=RF(g(34),g(21)), 2=LO(g(34),g(25)), 3=GND(g(39),g(27)), 4=IF(g(44),g(22))
        sch.place("Device:C", "C5", "100pF", g(31.5), g(21), SSO.SSO_90, footprint="PYNQSDR:C_0805_RF", ref_off=(0, -3.4), val_off=(0, 3.2))
        sch.wire(sch.pin("U2", "3"), sch.pin("C5", "1"))
        sch.junction_mm(g(28), g(21))

        sch.place("PYNQSDR:ADE_25MH_Mixer", "U3", "ADE-25MH", g(39), g(23), SSO.SSO_0, footprint="PYNQSDR:ADE_25MH_SMD4", ref_off=(0, -9.2), val_off=(0, -11.4))
        sch.wire(sch.pin("C5", "2"), sch.pin("U3", "1"))
        g_u3 = sch.power("GND", g(39), g(29), SSO.SSO_0)
        sch.wire(sch.pin("U3", "3"), g_u3)

        # Diplexer HF termination (C13 15pF + R5 49.9R to GND) + FL1 (BPF_78MHz_SAW) at (g(53), g(23)) -> T1 Balun at (g(62), g(23))
        sch.place("Device:C", "C13", "15pF", g(46), g(25.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.0, -0.8), val_off=(2.0, 1.2))
        sch.place("Device:R", "R5", "49.9R", g(46), g(30.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.0, -0.8), val_off=(2.0, 1.2))
        g_r5 = sch.power("GND", g(46), g(34), SSO.SSO_0)
        sch.wire(sch.pin("C13", "2"), sch.pin("R5", "1"))
        sch.wire(sch.pin("R5", "2"), g_r5)

        sch.place("PYNQSDR:BPF_78MHz_SAW", "FL1", "BPF_78MHz", g(53), g(23), SSO.SSO_0, footprint="PYNQSDR:BPF_78MHz_Shielded", ref_off=(0, -9.2), val_off=(0, -11.4))
        sch.wire(sch.pin("U3", "4"), sch.pin("FL1", "1"))
        sch.wire_mm(g(46), g(22), g(46), sch.pin("C13", "1").y / 1e6)
        sch.junction_mm(g(46), g(22))
        g_fl1 = sch.power("GND", g(53), g(29), SSO.SSO_0)
        sch.wire(sch.pin("FL1", "2"), g_fl1)

        sch.place("PYNQSDR:Balun_FT37_43", "T1", "FT37-43_IF", g(61), g(23), SSO.SSO_0, footprint="PYNQSDR:Balun_FT37_43_SMD", ref_off=(0, -7.2), val_off=(0, 7.2))
        sch.wire(sch.pin("FL1", "3"), sch.pin("T1", "1"))
        g_t1p = sch.power("GND", g(57), g(27), SSO.SSO_0)
        sch.wire_ortho(sch.pin("T1", "2"), g_t1p)
        g_t1s = sch.power("GND", g(65), g(27), SSO.SSO_0)
        sch.wire_ortho(sch.pin("T1", "3"), g_t1s)

        # ADF4351 4.4 GHz Fractional-N PLL LO (U4 at (g(17), g(49))) + 3 dB Pi-Attenuator (R2=301R, R3=17.8R, R4=301R) -> U3.2 LO
        # U4 pins: 1=VDD_3V3(g(11),g(45)), 2=CLK(g(11),g(47)), 3=DATA(g(11),g(49)), 4=LE(g(11),g(51)),
        #          5=GND(g(11),g(53)), 6=RFOUT_A(g(23),g(47)), 7=MUX_LD(g(23),g(51))
        sch.place("PYNQSDR:ADF4351_PLL", "U4", "ADF4351_4G4", g(17), g(49), SSO.SSO_0, footprint="PYNQSDR:ADF4351_PLL_Module", ref_off=(0, -14.8), val_off=(0, 14.8))
        p3v3_u4 = sch.power("+3V3", g(8), g(42), SSO.SSO_0)
        sch.place("Device:C", "C9", "100nF", g(6.5), g(57.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.2, -1.0), val_off=(2.2, 1.2))
        p3v3_c9 = sch.power("+3V3", g(6.5), g(54), SSO.SSO_0)
        g_c9 = sch.power("GND", g(6.5), g(61), SSO.SSO_0)
        sch.wire(p3v3_c9, sch.pin("C9", "1"))
        sch.wire(sch.pin("C9", "2"), g_c9)
        sch.wire_ortho(p3v3_u4, sch.pin("U4", "1"), hv_first=False)

        for pin_n, lbl, iy in (("2", "ADF_CLK", 47), ("3", "ADF_DATA", 49), ("4", "ADF_LE", 51)):
            sch.wire_mm(g(7), g(iy), sch.pin("U4", pin_n).x / 1e6, g(iy))
            sch.label_mm(lbl, g(7), g(iy))
        g_u4 = sch.power("GND", g(11), g(56), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U4", "5"), g_u4)
        sch.wire_mm(sch.pin("U4", "7").x / 1e6, g(51), g(25), g(51))
        sch.label_mm("ADF_MUX", g(25), g(51), size_mm=1.05)

        # LO DC block C12 (100pF) + 3 dB 50R Pi-Attenuator (R2 301R, R3 17.8R, R4 301R) -> U3.2 LO
        sch.place("Device:C", "C12", "100pF", g(25.5), g(47), SSO.SSO_90, footprint="PYNQSDR:C_0805_RF", ref_off=(0, -3.4), val_off=(0, 3.2))
        sch.wire(sch.pin("U4", "6"), sch.pin("C12", "1"))
        sch.place("Device:R", "R2", "301R", g(30), g(50.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(1.9, -0.8), val_off=(1.9, 1.2))
        sch.place("Device:R", "R3", "17.8R", g(33.5), g(47), SSO.SSO_90, footprint="PYNQSDR:R_0805_RF", ref_off=(0, -3.2), val_off=(0, 3.0))
        sch.place("Device:R", "R4", "301R", g(37), g(50.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(1.9, -0.8), val_off=(1.9, 1.2))
        g_r2 = sch.power("GND", g(30), g(54), SSO.SSO_0)
        g_r4 = sch.power("GND", g(37), g(54), SSO.SSO_0)
        sch.wire(sch.pin("R2", "2"), g_r2)
        sch.wire(sch.pin("R4", "2"), g_r4)
        sch.wire(sch.pin("C12", "2"), sch.pin("R3", "1"))
        sch.wire_mm(g(30), g(47), g(30), sch.pin("R2", "1").y / 1e6)
        sch.junction_mm(g(30), g(47))
        sch.wire_chain_mm([(sch.pin("R3", "2").x / 1e6, g(47)), (g(37), g(47)), (g(37), g(33)), (g(32), g(33)), (g(32), g(25)), (sch.pin("U3", "2").x / 1e6, g(25))])
        sch.wire_mm(g(37), g(47), g(37), sch.pin("R4", "1").y / 1e6)
        sch.junction_mm(g(37), g(47))

        # LT3042 Ultra-Low-Noise +5VA RF/ADC LDO (U7 at (g(51), g(51)))
        p5v_in = sch.power("+5V", g(41), g(47), SSO.SSO_0)
        sch.place("Device:L_Ferrite", "FB1", "600R@100M", g(43.5), g(49), SSO.SSO_90, footprint="PYNQSDR:L_1008_RF", ref_off=(0, -3.2), val_off=(0, 3.0))
        sch.wire_ortho(p5v_in, sch.pin("FB1", "1"), hv_first=False)
        sch.place("Device:C", "C6", "100nF", g(46), g(54.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(-2.3, -0.8), val_off=(-2.3, 1.2), ref_align="R", val_align="R")
        g_c6 = sch.power("GND", g(46), g(58), SSO.SSO_0)
        sch.wire(sch.pin("C6", "2"), g_c6)

        sch.place("PYNQSDR:LT3042_LDO", "U7", "LT3042", g(52), g(51), SSO.SSO_0, footprint="PYNQSDR:MSOP10_LT3042", ref_off=(0, -9.8), val_off=(0, 9.8))
        sch.wire(sch.pin("FB1", "2"), sch.pin("U7", "1"))
        sch.wire_mm(g(46), g(49), g(46), sch.pin("C6", "1").y / 1e6)
        sch.junction_mm(g(46), g(49))
        sch.wire_chain_mm([(g(47), g(49)), (g(47), g(51)), (sch.pin("U7", "2").x / 1e6, g(51))])
        sch.junction_mm(g(47), g(49))
        pf_vin = sch.pwr_flag(g(47), g(47), SSO.SSO_0)
        sch.wire_mm(g(47), g(47), g(47), g(49))

        sch.place("Device:R", "R10", "49.9k", g(48), g(57.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.4, -0.8), val_off=(2.4, 1.2))
        sch.wire(sch.pin("U7", "3"), sch.pin("R10", "1"))
        g_r10 = sch.power("GND", g(48), g(61), SSO.SSO_0)
        sch.wire(sch.pin("R10", "2"), g_r10)
        g_u7 = sch.power("GND", g(56), g(58), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U7", "5"), g_u7)

        p5va_out = sch.power("+5VA", g(61), g(46), SSO.SSO_0)
        sch.place("Device:C", "C7", "10uF", g(59), g(52.5), SSO.SSO_0, footprint="PYNQSDR:C_1210_Bulk", ref_off=(-2.3, -1.0), val_off=(-2.3, 1.2), ref_align="R", val_align="R")
        sch.place("Device:C", "C8", "100nF", g(61), g(52.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.2, -1.0), val_off=(2.2, 1.2), ref_align="L", val_align="L")
        g_c7 = sch.power("GND", g(59), g(56), SSO.SSO_0)
        g_c8 = sch.power("GND", g(61), g(56), SSO.SSO_0)
        sch.wire(sch.pin("C7", "2"), g_c7)
        sch.wire(sch.pin("C8", "2"), g_c8)
        sch.wire_mm(sch.pin("U7", "4").x / 1e6, g(49), g(61), g(49))
        sch.wire_mm(g(59), g(49), g(59), sch.pin("C7", "1").y / 1e6)
        sch.junction_mm(g(59), g(49))
        sch.wire_mm(g(61), g(46), g(61), sch.pin("C8", "1").y / 1e6)
        sch.junction_mm(g(61), g(49))

        # U5: AD9226_65MSPS at (g(77), g(23)) -> 3=RFIN_50R at (g(71), g(22))! Matches T1.4 SEC+ at (g(65), g(22))!
        sch.place("PYNQSDR:AD9226_65MSPS", "U5", "AD9226_65MSPS", g(77), g(23), SSO.SSO_0, footprint="PYNQSDR:AD9226_Module_9Pin", ref_off=(0, -17.2), val_off=(0, 17.2))
        sch.place("Device:R", "R9", "49.9R", g(68), g(25.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.3, -0.8), val_off=(2.3, 1.2))
        g_r9 = sch.power("GND", g(68), g(29), SSO.SSO_0)
        sch.wire(sch.pin("R9", "2"), g_r9)
        sch.wire(sch.pin("T1", "4"), sch.pin("U5", "3"))
        sch.wire_mm(g(68), g(22), g(68), sch.pin("R9", "1").y / 1e6)
        sch.junction_mm(g(68), g(22))

        p5va_u5 = sch.power("+5VA", g(68), g(15), SSO.SSO_0)
        sch.wire_ortho(p5va_u5, sch.pin("U5", "1"), hv_first=False)
        p3v3_u5 = sch.power("+3V3", g(70), g(19), SSO.SSO_0)
        sch.wire_ortho(p3v3_u5, sch.pin("U5", "2"), hv_first=False)
        sch.place("Device:C", "C10", "100nF", g(80), g(36.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.3, -0.8), val_off=(2.3, 1.2))
        p3v3_c10 = sch.power("+3V3", g(80), g(33.5), SSO.SSO_0)
        g_c10 = sch.power("GND", g(80), g(39.5), SSO.SSO_0)
        sch.wire(p3v3_c10, sch.pin("C10", "1"))
        sch.wire(sch.pin("C10", "2"), g_c10)

        g_u5a = sch.power("GND", g(70), g(31), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U5", "5"), g_u5a)
        g_u5d = sch.power("GND", g(84), g(31), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U5", "9"), g_u5d)
        sch.nc(sch.pin("U5", "7"))
        sch.nc(sch.pin("U5", "8"))

        # U6: Si5351A_CLK at (g(77), g(52)) -> 65 MHz Bandpass-Sampling Clock
        sch.place("PYNQSDR:Si5351A_CLK", "U6", "Si5351A_65MHz", g(77), g(52), SSO.SSO_0, footprint="PYNQSDR:Si5351A_Module_5Pin", ref_off=(0, -12.2), val_off=(0, 12.2))
        sch.place("Device:C", "C11", "100nF", g(67.5), g(56.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.2, -0.8), val_off=(2.2, 1.2))
        g_c11 = sch.power("GND", g(67.5), g(60.0), SSO.SSO_0)
        sch.wire(sch.pin("C11", "2"), g_c11)
        sch.wire_mm(g(67.5), g(41), g(67.5), sch.pin("C11", "1").y / 1e6)
        sch.wire_mm(g(67.5), g(49), sch.pin("U6", "1").x / 1e6, g(49))
        sch.junction_mm(g(67.5), g(49))

        p3v3_pu = sch.power("+3V3", g(69.5), g(41), SSO.SSO_0)
        sch.wire_mm(g(67.5), g(41), g(69.5), g(41))
        sch.place("Device:R", "R7", "4.7k", g(69.5), g(44.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(-1.6, -0.8), val_off=(-1.6, 1.2), ref_align="R", val_align="R")
        sch.place("Device:R", "R8", "4.7k", g(71.5), g(44.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.3, -0.8), val_off=(2.3, 1.2))
        sch.wire(p3v3_pu, sch.pin("R7", "1"))
        sch.wire_ortho(p3v3_pu, sch.pin("R8", "1"), hv_first=True)
        sch.junction_mm(g(69.5), g(41))
        sch.wire_chain_mm([(g(69.5), sch.pin("R7", "2").y / 1e6), (g(69.5), g(51)), (sch.pin("U6", "2").x / 1e6, g(51))])
        sch.wire_chain_mm([(g(71.5), sch.pin("R8", "2").y / 1e6), (g(71.5), g(53)), (sch.pin("U6", "3").x / 1e6, g(53))])
        g_u6 = sch.power("GND", g(72), g(60.0), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U6", "4"), g_u6)

        # U1: PYNQ_Z1_UHF_CTRL at (g(100), g(23)):
        # 1=PMOD_D11_0(g(93),g(19)), 2=JA6_ADC_CLK(g(93),g(21)), 3=CK_SCK(g(93),g(24)), 4=CK_MOSI(g(93),g(25)),
        # 5=CK_SS(g(93),g(26)), 6=CK_MISO(g(93),g(27)), 7=3V3_OUT(g(107),g(19)), 8=5V0_OUT(g(107),g(21)), 9=GND(g(107),g(27))
        sch.place("PYNQSDR:PYNQ_Z1_UHF_CTRL", "U1", "PYNQ-Z1_UHF", g(100), g(23), SSO.SSO_0, footprint="PYNQSDR:PYNQ_Z1_Module_9Pin", ref_off=(0, -17.2), val_off=(0, 17.2))
        sch.wire(sch.pin("U5", "6"), sch.pin("U1", "1"))

        sch.place("Device:R", "R6", "33R", g(89.5), g(21), SSO.SSO_90, footprint="PYNQSDR:R_0805_RF", ref_off=(0, -3.2), val_off=(0, 3.0))
        sch.wire(sch.pin("R6", "2"), sch.pin("U1", "2"))
        sch.wire_chain_mm([
            (sch.pin("U6", "5").x / 1e6, g(51)),
            (g(86), g(51)),
            (g(86), g(21)),
            (sch.pin("R6", "1").x / 1e6, g(21)),
        ])
        sch.wire_chain_mm([(g(86), g(39)), (g(69), g(39)), (g(69), g(25)), (sch.pin("U5", "4").x / 1e6, g(25))])
        sch.junction_mm(g(86), g(39))

        for pin_n, lbl, iy in (("3", "ADF_CLK", 24), ("4", "ADF_DATA", 25), ("5", "ADF_LE", 26), ("6", "ADF_MUX", 27)):
            sch.wire_mm(g(88), g(iy), sch.pin("U1", pin_n).x / 1e6, g(iy))
            sch.label_mm(lbl, g(88), g(iy), size_mm=1.05)

        p3v3_u1 = sch.power("+3V3", g(109), g(16), SSO.SSO_0)
        sch.wire_ortho(p3v3_u1, sch.pin("U1", "7"), hv_first=False)
        p5v_u1 = sch.power("+5V", g(110), g(18), SSO.SSO_0)
        sch.wire_ortho(p5v_u1, sch.pin("U1", "8"), hv_first=False)
        g_u1 = sch.power("GND", g(109), g(31), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U1", "9"), g_u1)
        pf_gnd = sch.pwr_flag(g(109), g(30), SSO.SSO_0)
        sch.wire_mm(g(109), g(30), g(109), g(31))
        sch.junction_mm(g(109), g(30))

        sch.finish()

        # --- 2-Layer Microwave/IF RF PCB Layout (`170 x 100 mm`) ---
        brd.sync_from_schematic()
        rf = RfPcbHelper(brd, x1, y1, x2, y2, x_part=112.0)

        # Machined RF Shield Fence H1 isolating UHF/Microwave LNA+Mixer strip from ADF4351 4.4 GHz PLL
        brd.place_fp("H1", 45.0, 77.5, angle_deg=90.0, hide_ref=True)

        # Left-edge SMA (dy=30 -> wait: use dy=35.0 -> y=60.0 so clear of 10mm ticks! Facing -X outward!)
        brd.place_fp("J1", 25.0, 60.0, angle_deg=0.0, ref_dx=4.5, ref_dy=-5.8)
        brd.place_fp("C1", 32.5, 60.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-2.8)
        brd.place_fp("U2", 40.5, 60.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-3.6)

        # LNA Bias-Tee right above U2.3
        brd.place_fp("L1", 43.0, 53.5, angle_deg=-90.0, ref_dx=3.4, ref_dy=0.0)
        brd.place_fp("R1", 43.0, 46.5, angle_deg=-90.0, ref_dx=3.4, ref_dy=0.0)
        brd.place_fp("C2", 38.0, 49.5, angle_deg=-90.0, ref_dx=-3.0, ref_dy=0.0)
        brd.place_fp("C3", 33.5, 49.5, angle_deg=-90.0, ref_dx=-3.0, ref_dy=0.0)
        brd.place_fp("C4", 49.5, 49.5, angle_deg=-90.0, ref_dx=3.6, ref_dy=0.0)

        # Interstage DC block + ADE-25MH Mixer + Diplexer + 78 MHz Shielded IF BPF + FT37-43 Balun
        brd.place_fp("C5", 49.0, 60.0, angle_deg=0.0, ref_dx=0.0, ref_dy=2.8)
        brd.place_fp("U3", 58.5, 62.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-4.8)
        brd.place_fp("C13", 66.5, 67.5, angle_deg=-90.0, ref_dx=-3.8, ref_dy=0.0)
        brd.place_fp("R5", 66.5, 73.5, angle_deg=-90.0, ref_dx=3.4, ref_dy=0.0)
        brd.place_fp("FL1", 75.5, 62.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-4.8)
        brd.place_fp("T1", 89.5, 64.54, angle_deg=0.0, ref_dx=0.0, ref_dy=-6.6)
        brd.place_fp("R9", 103.0, 67.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)

        # ADF4351 4.4 GHz PLL LO (bottom-left RF quadrant) + 3 dB Pi-Attenuator up to U3.2
        brd.place_fp("U4", 45.0, 98.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-15.5)
        brd.place_fp("C9", 31.5, 88.0, angle_deg=-90.0, ref_dx=0.0, ref_dy=-3.6)
        brd.place_fp("C12", 58.5, 94.19, angle_deg=0.0, ref_dx=0.0, ref_dy=2.8)
        brd.place_fp("R2", 63.5, 89.0, angle_deg=0.0, ref_dx=0.0, ref_dy=2.8)
        brd.place_fp("R3", 58.5, 84.0, angle_deg=90.0, ref_dx=-3.4, ref_dy=0.0)
        brd.place_fp("R4", 63.5, 79.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-2.8)

        # LT3042 Ultra-Low-Noise +5VA LDO (top-mid RF quadrant)
        brd.place_fp("FB1", 62.0, 38.0, angle_deg=0.0, ref_dx=0.0, ref_dy=3.2)
        brd.place_fp("C6", 67.5, 43.0, angle_deg=-90.0, ref_dx=-3.4, ref_dy=0.0)
        brd.place_fp("U7", 74.0, 40.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-5.2)
        brd.place_fp("R10", 74.0, 47.5, angle_deg=0.0, ref_dx=0.0, ref_dy=4.2)
        brd.place_fp("C7", 83.0, 43.0, angle_deg=-90.0, ref_dx=0.0, ref_dy=5.2)
        brd.place_fp("C8", 89.5, 43.0, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)

        # Digital / Mixed-Signal Half: AD9226 (U5), Si5351A (U6), PYNQ-Z1 UHF CTRL (U1)
        brd.place_fp("U5", 125.0, 62.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-18.5)
        brd.place_fp("C10", 106.5, 56.0, angle_deg=90.0, ref_dx=-3.6, ref_dy=0.0)

        brd.place_fp("U6", 125.0, 98.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-11.2)
        brd.place_fp("C11", 114.5, 92.0, angle_deg=-90.0, ref_dx=0.0, ref_dy=-3.6)
        brd.place_fp("R7", 114.5, 98.5, angle_deg=0.0, ref_dx=-4.2, ref_dy=0.0)
        brd.place_fp("R8", 114.5, 103.5, angle_deg=0.0, ref_dx=0.0, ref_dy=2.8)
        brd.place_fp("R6", 137.0, 67.08, angle_deg=0.0, ref_dx=0.0, ref_dy=2.8)

        brd.place_fp("U1", 164.0, 72.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-17.2)

        brd.commit_placements()

        # 50-Ohm UHF/Microwave & 78 MHz IF Microstrip Chain (0.85 mm F.Cu, straight & minimal!)
        rf.rf_pads("J1", "1", "C1", "1")
        rf.rf_pads("C1", "2", "U2", "1")
        rf.rf_pads("U2", "3", "C5", "1")
        rf.rf_pads("C5", "2", "U3", "1")
        rf.rf_pads("U3", "4", "FL1", "1")
        rf.route_pads("C13", "1", "U3", "4", width_mm=0.55, mid_pts=[(66.5, 62.0)])
        rf.route_pads("C13", "2", "R5", "1", width_mm=0.55)
        rf.rf_pads("FL1", "3", "T1", "1")
        # T1.4 (94.9, 62.0) passes cleanly around H1 top/bottom? Wait: H1 is at (98.5, 58.0) with y = 40..76 (board_only, no copper, 3D arch/wall)!
        # Let's check H1 position: if we place H1 at (98.5, 86.0) between U4 ADF4351 PLL (`x=45, y=98`) and Digital U6 (`x=125, y=98`), OR place H1 at (98.5, 58.0) with T1 at x=87.0 and H1 at (68.0, 86.0) `angle_deg=90` (`x = 50..86, y = 86.0` — horizontal RF shield wall separating the `0.4-4.4 GHz` LNA/Mixer/BPF strip at `y = 60` from the `ADF4351` VCO/PLL synthesizer at `y = 98`!!)!
        # WAIT A SECOND — THINK ABOUT THAT RF ENGINEERING!!
        # Placing `H1` (`RF_Shield_Fence_V36`, 36 mm aluminum shield wall) HORIZONTALLY (`angle_deg = 90`) at `(52.0, 78.5)` (`x = 34..70, y = 78.5`) physically shields the sensitive `-110 dBm` `SPF5189Z` LNA + `ADE-25MH` Mixer (`y = 60`) from the `+5 dBm` `ADF4351` 4.4 GHz VCO/PLL (`y = 98`), with ONLY the 50-ohm LO trace passing cleanly at `x = 58.5` (or `x = 72.0` right past the shield end)!
        # Let's move H1 to `(46.0, 78.5)` with `angle_deg = 90.0` (`x = 28.0..64.0`? Wait: R5 is at `66.5, 73.5`, R4 is at `63.5, 79.0` -> so at `(43.0, 78.5)`, H1 spans `x = 25.0..61.0`? Even better: `(45.0, 77.5)` spans `x = 27.0..63.0, y = 76.9..78.1`, 100% clear of every component body AND right between the LNA/Mixer strip and the ADF4351 PLL!). Let's update `H1` right below before `commit_placements`? No, let's adjust `H1` in a quick edit right after if needed, or even simpler: `T1.4` -> `U5.3` along `y = 62.0` is fine too, AND let's put `H1` at `(45.0, 77.5)` with `angle_deg = 90.0` right now!

        rf.rf_pads("T1", "4", "U5", "3")
        rf.route_pads("R9", "1", "T1", "4", width_mm=0.55, mid_pts=[(103.0, 62.0)])

        # LO chain: U4.6 (54.0, 94.19) -> C12 -> R2/R3/R4 -> U3.2 (54.3, 64.0)
        rf.rf_pads("U4", "6", "C12", "1")
        rf.route_pads("C12", "2", "R3", "1", width_mm=0.65, mid_pts=[(59.55, 89.0), (58.5, 89.0)])
        rf.route_pads("C12", "2", "R2", "1", width_mm=0.55, mid_pts=[(59.55, 89.0)])
        rf.route_pads("R3", "2", "R4", "1", width_mm=0.55, mid_pts=[(58.5, 79.0)])
        rf.rf_pads("R3", "2", "U3", "2", mid_pts=[(58.5, 72.0), (52.0, 72.0), (52.0, 64.0)])

        # Bias-Tee on U2.3 (43.0, 60.0): L1.2 -> U2.3; L1.1 -> R1.2 -> C4.1 -> C2.1 -> C3.1
        rf.route_pads("L1", "2", "U2", "3", width_mm=0.50)
        rf.route_pads("R1", "2", "L1", "1", width_mm=0.50)
        rf.route_pads("R1", "2", "C2", "1", width_mm=0.50, hv_first=True)
        rf.route_pads("C2", "1", "C3", "1", width_mm=0.50)
        rf.route_pads("R1", "2", "C4", "1", width_mm=0.50, hv_first=True)

        # +5V rail: U1.8 (183.0, 72.0) -> outer top B.Cu lane (x=188.5, y=33.5) -> FB1.1 (60.7, 38.0)
        rf.sig_via_route(
            "U1", "8",
            via1=(188.5, 72.0),
            via2=(57.5, 38.0),
            r2="FB1", p2="1",
            b_mid=[(188.5, 33.5), (57.5, 33.5)],
            width_mm=0.65,
        )
        rf.route_pads("FB1", "2", "U7", "1", width_mm=0.60, hv_first=True)
        rf.route_pads("U7", "1", "U7", "2", width_mm=0.50, mid_pts=[(69.8, 38.0), (69.8, 40.0)])
        rf.route_pads("C6", "1", "U7", "1", width_mm=0.50, mid_pts=[(67.5, 38.0)])
        rf.route_pads("U7", "3", "R10", "1", width_mm=0.40, mid_pts=[(69.8, 42.0), (69.8, 47.5)])

        # +5VA rail: U7.4 (76.6, 38.5) -> C7.1 -> C8.1 -> U5.1 (114.0, 51.84) & R1.1 (43.0, 45.45)
        rf.route_pads("U7", "4", "C7", "1", width_mm=0.65, mid_pts=[(83.0, 38.5)])
        rf.route_pads("C7", "1", "C8", "1", width_mm=0.65, mid_pts=[(83.0, 38.5), (89.5, 38.5)])
        rf.route_pads("C8", "1", "U5", "1", width_mm=0.65, mid_pts=[(104.5, 41.95), (104.5, 51.84)])
        rf.route_pads("U7", "4", "R1", "1", width_mm=0.60, mid_pts=[(76.6, 35.5), (43.0, 35.5)])

        # +3V3 rail: U1.7 (183.0, 61.84) -> inner top B.Cu lane -> U5.2, C10.1, U6.1, C11.1, R7.1, R8.1; outer bottom lane -> C9.1, U4.1
        rf.sig_via_route(
            "U1", "7",
            via1=(186.0, 61.84),
            via2=(110.5, 55.0),
            r2="U5", p2="2",
            b_mid=[(186.0, 36.0), (110.5, 36.0)],
            width_mm=0.60,
        )
        rf.route_pads("C10", "1", "U5", "2", width_mm=0.55, mid_pts=[(110.5, 57.05), (110.5, 56.92)])
        rf.sig_via_route(
            "C10", "1",
            via1=(106.5, 59.5),
            via2=(109.5, 90.95),
            r2="C11", p2="1",
            b_mid=[(100.5, 59.5), (100.5, 90.95)],
            width_mm=0.55,
        )
        rf.route_pads("C11", "1", "U6", "1", width_mm=0.50, mid_pts=[(117.0, 90.95), (117.0, 92.92)])
        rf.route_pads("C11", "1", "R7", "1", width_mm=0.50, mid_pts=[(111.5, 90.95), (111.5, 98.5)])
        rf.route_pads("R7", "1", "R8", "1", width_mm=0.50, mid_pts=[(111.5, 98.5), (111.5, 103.5)])
        rf.route_pads("R7", "2", "U6", "2", width_mm=0.38, mid_pts=[(117.2, 98.5), (117.2, 95.46)])
        rf.route_pads("R8", "2", "U6", "3", width_mm=0.38, mid_pts=[(118.0, 103.5), (118.0, 100.54)])
        rf.sig_via_route(
            "U1", "7",
            via1=(190.8, 61.84),
            via2=(28.0, 86.95),
            r2="C9", p2="1",
            b_mid=[(190.8, 117.8), (28.0, 117.8)],
            width_mm=0.55,
        )
        rf.route_pads("C9", "1", "U4", "1", width_mm=0.55, hv_first=True)

        # Digital & SPI buses:
        # U5.6 -> U1.1; U6.5 -> R6.1 -> U5.4 & R6.2 -> U1.2; U1.3..6 <-> U4.2,3,4,7
        rf.route_pads("U5", "6", "U1", "1", width_mm=0.45, mid_pts=[(140.5, 54.38), (140.5, 59.30)])
        rf.route_pads("U6", "5", "R6", "1", width_mm=0.45, mid_pts=[(133.5, 98.0), (133.5, 67.08)])
        rf.sig_via_route(
            "R6", "1",
            via1=(133.5, 76.5),
            via2=(110.5, 67.08),
            r2="U5", p2="4",
            b_mid=[(133.5, 79.0), (110.5, 79.0)],
            width_mm=0.45,
        )
        rf.route_pads("R6", "2", "U1", "2", width_mm=0.45, mid_pts=[(141.5, 67.08), (141.5, 64.38)])

        # Strictly nested 4-wire ADF4351 SPI U-turns on B.Cu along bottom channel (y = 109..115)
        for u1_p, u4_p, vx1, vx2, by in [
            ("6", "7", 135.0, 57.5, 109.0),
            ("5", "4", 137.0, 33.5, 111.0),
            ("4", "3", 139.0, 31.8, 113.0),
            ("3", "2", 141.0, 30.0, 115.0),
        ]:
            rf.sig_via_route(
                "U1", u1_p,
                via1=(vx1, rf.xy("U1", u1_p)[1]),
                via2=(vx2, rf.xy("U4", u4_p)[1]),
                r2="U4", p2=u4_p,
                b_mid=[(vx1, by), (vx2, by)],
                width_mm=0.38,
            )

        # Stitch SMD GND pads
        rf.stitch_sma_gnd("J1")
        for ref in ("C2", "C3", "C4", "R5", "R9", "C6", "C7", "C8", "C11"):
            rf.stitch_smd_gnd(ref, "2", dx=0.0, dy=1.85)
        rf.stitch_smd_gnd("C9", "2", dx=-1.9, dy=0.0)
        rf.stitch_smd_gnd("C10", "2", dx=-1.9, dy=0.0)
        for ref in ("U2", "FL1"):
            rf.stitch_smd_gnd(ref, "2", dx=0.0, dy=1.9)
        rf.stitch_smd_gnd("U3", "3", dx=0.0, dy=1.9)
        rf.stitch_smd_gnd("T1", "2", dx=0.0, dy=2.0)
        rf.stitch_smd_gnd("T1", "3", dx=0.0, dy=2.0)
        rf.stitch_smd_gnd("R2", "2", dx=1.9, dy=0.0)
        rf.stitch_smd_gnd("R4", "2", dx=1.9, dy=0.0)
        rf.stitch_smd_gnd("U7", "5", dx=2.2, dy=0.0)
        rf.stitch_smd_gnd("R10", "2", dx=1.9, dy=0.0)

        rf.draw_board_frame_and_partition(
            "PYNQ-Z1 SDR P2-UHF-4GHZ | SPF5189Z + ADF4351 + ADE-25MH + 78 MHz IF (170x100 mm)",
            left_label="MICROWAVE / 0.4-4.4 GHz LNA, MIXER, PLL & BPF",
            right_label="DIGITAL / AD9226 65 MSPS & ZYNQ-7020",
        )
        n_gnd_vias = rf.finish_with_gnd_pour_and_stitching()

    verify_board_strict(sp, pp)
    export_outputs_local(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "pynq-sdr-p2-uhf-4ghz-schematic.png",
        board_png_specs=[(IMG_DIR / "pynq-sdr-p2-uhf-wiring.png", None)],
        render_3d_specs=[{"out_png": IMG_DIR / "pynq-sdr-p2-uhf-3d.png", "rotate": "-32,0,24", "zoom": 1.0}],
    )
    return {"name": stem, "size_mm": (170, 100), "gnd_vias": n_gnd_vias}


# ---------------------------------------------------------------------------
# 5. `p3-hetero-sync` — Heterogeneous Zynq-7020 FPGA + Jetson AGX Orin 64GB Carrier
# ---------------------------------------------------------------------------


def build_p3_hetero_sync() -> Dict[str, object]:
    proj_dir = THIS_DIR / "p3-hetero-sync"
    stem = "p3-hetero-sync"
    docs_base = "pynq-sdr-p3-hetero-sync"
    x1, y1, x2, y2 = 20.0, 25.0, 210.0, 135.0  # 190 x 110 mm

    with open_project_pair(
        proj_dir=proj_dir,
        stem=stem,
        custom_sym_libs=CUSTOM_SYMS,
        custom_fp_libs=CUSTOM_FPS,
        title="PYNQ-Z1 SDR Part 3 — Heterogeneous Zynq-7020 + Jetson AGX Orin 64GB Co-Processing Carrier",
        comment1="AD9226 RF Front-End + PYNQ-Z1 DDC + Cat6A GbE + TXS0108E 3.3V/1.8V + LogicTracer 100MHz",
    ) as (kicad, sch, brd, sp, pp):
        # --- Schematic ---
        sch.section_box(g(5), g(8), g(50), g(34), "HF RF LPF, FT37-43 BALUN & AD9226 65 MSPS")
        sch.section_box(g(5), g(36), g(50), g(66), "LT3042 +5VA LDO & Si5351A 65 MHz CLOCK")
        sch.section_box(g(51), g(8), g(81), g(66), "PYNQ-Z1 DDC, CAT6A GbE & TXS0108E 3V3/1V8")
        sch.section_box(g(83), g(8), g(112), g(66), "JETSON AGX ORIN 64GB & 100 MHz LOGIC TRACER")

        # RF Front-End: AE1 + J1 + 5th-order 30 MHz LPF (C1, L1, C2, L2, C3) + T1 Balun + R1 (49.9R) -> U2 AD9226
        sch.place("Device:Antenna", "AE1", "RF_ANT", g(7), g(17), SSO.SSO_0, exclude_board=True, ref_off=(-2.6, -2.0), val_off=(-2.6, -4.5))
        sch.place("PYNQSDR:SMA_50R", "J1", "RFIN", g(10), g(20), SSO.SSO_0, footprint="PYNQSDR:SMA_Edge_Launch", ref_off=(0, -7.2), val_off=(0, 7.2))
        sch.wire_ortho(sch.pin("AE1", "1"), sch.pin("J1", "1"), hv_first=False)
        g_j1 = sch.power("GND", g(13), g(24), SSO.SSO_0)
        sch.wire_ortho(sch.pin("J1", "2"), g_j1)

        for ref, val, ix in (("C1", "100pF", 15), ("C2", "220pF", 21), ("C3", "100pF", 27)):
            sch.place("Device:C", ref, val, g(ix), g(22.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(-2.4, -0.8), val_off=(-2.4, 1.2), ref_align="R", val_align="R")
            gp = sch.power("GND", g(ix), g(26), SSO.SSO_0)
            sch.wire(sch.pin(ref, "2"), gp)
        for ref, val, ix in (("L1", "390nH", 18.0), ("L2", "390nH", 24.0)):
            sch.place("Device:L", ref, val, g(ix), g(19), SSO.SSO_90, footprint="PYNQSDR:L_Toroid_T37_6_SMD", ref_off=(0, -3.4), val_off=(0, 3.4))

        sch.place("PYNQSDR:Balun_FT37_43", "T1", "FT37-43", g(31), g(20), SSO.SSO_0, footprint="PYNQSDR:Balun_FT37_43_SMD", ref_off=(0, -7.2), val_off=(0, 7.2))
        g_t1p = sch.power("GND", g(28), g(24), SSO.SSO_0)
        sch.wire_ortho(sch.pin("T1", "2"), g_t1p)
        g_t1s = sch.power("GND", g(34), g(24), SSO.SSO_0)
        sch.wire_ortho(sch.pin("T1", "3"), g_t1s)

        sch.wire(sch.pin("J1", "1"), sch.pin("L1", "1"))
        sch.wire_mm(g(15), g(19), g(15), sch.pin("C1", "1").y / 1e6)
        sch.junction_mm(g(15), g(19))
        sch.wire(sch.pin("L1", "2"), sch.pin("L2", "1"))
        sch.wire_mm(g(21), g(19), g(21), sch.pin("C2", "1").y / 1e6)
        sch.junction_mm(g(21), g(19))
        sch.wire(sch.pin("L2", "2"), sch.pin("T1", "1"))
        sch.wire_mm(g(27), g(19), g(27), sch.pin("C3", "1").y / 1e6)
        sch.junction_mm(g(27), g(19))

        # U2: AD9226_65MSPS at (g(43), g(20)) -> 3=RFIN_50R at (g(37), g(19))!
        sch.place("PYNQSDR:AD9226_65MSPS", "U2", "AD9226_65MSPS", g(43), g(20), SSO.SSO_0, footprint="PYNQSDR:AD9226_Module_9Pin", ref_off=(0, -17.2), val_off=(0, 17.2))
        sch.place("Device:R", "R1", "49.9R", g(35), g(27.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(-2.4, -0.8), val_off=(-2.4, 1.2), ref_align="R", val_align="R")
        g_r1 = sch.power("GND", g(35), g(31), SSO.SSO_0)
        sch.wire(sch.pin("R1", "2"), g_r1)
        sch.wire(sch.pin("T1", "4"), sch.pin("U2", "3"))
        sch.wire_chain_mm([(g(35), g(19)), (g(35), sch.pin("R1", "1").y / 1e6)])
        sch.junction_mm(g(35), g(19))

        p5va_u2 = sch.power("+5VA", g(35), g(13), SSO.SSO_0)
        sch.wire_ortho(p5va_u2, sch.pin("U2", "1"), hv_first=False)
        p3v3_u2 = sch.power("+3V3", g(36), g(17), SSO.SSO_0)
        sch.wire_ortho(p3v3_u2, sch.pin("U2", "2"), hv_first=False)
        g_u2a = sch.power("GND", g(38), g(28), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U2", "5"), g_u2a)
        g_u2d = sch.power("GND", g(48), g(28), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U2", "9"), g_u2d)
        sch.nc(sch.pin("U2", "7"))
        sch.nc(sch.pin("U2", "8"))

        # +5VA LDO (J4 + FB1 + U6 LT3042) & 65 MHz Clock (U5 Si5351A)
        sch.place("Connector_Generic:Conn_01x02", "J4", "5V_IN", g(11), g(44), SSO.SSO_0, footprint="PYNQSDR:Power_Header_1x02_Perim", ref_off=(0, -4.2), val_off=(0, 5.2))
        p5v_j4 = sch.power("+5V", g(8), g(41), SSO.SSO_0)
        sch.wire_ortho(p5v_j4, sch.pin("J4", "1"), hv_first=False)
        pf_5v = sch.pwr_flag(g(8), g(42), SSO.SSO_0)
        sch.junction_mm(g(8), g(42))
        g_j4 = sch.power("GND", g(8), g(48), SSO.SSO_0)
        sch.wire_ortho(sch.pin("J4", "2"), g_j4)

        p5v_fb = sch.power("+5V", g(14), g(41), SSO.SSO_0)
        sch.place("Device:L_Ferrite", "FB1", "600R@100M", g(16.5), g(43), SSO.SSO_90, footprint="PYNQSDR:L_1008_RF", ref_off=(0, -3.2), val_off=(0, 3.0))
        sch.wire_ortho(p5v_fb, sch.pin("FB1", "1"), hv_first=False)
        sch.place("Device:C", "C4", "100nF", g(19), g(48.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(-2.4, -0.8), val_off=(-2.4, 1.2), ref_align="R", val_align="R")
        g_c4 = sch.power("GND", g(19), g(52), SSO.SSO_0)
        sch.wire(sch.pin("C4", "2"), g_c4)

        sch.place("PYNQSDR:LT3042_LDO", "U6", "LT3042", g(25), g(45), SSO.SSO_0, footprint="PYNQSDR:MSOP10_LT3042", ref_off=(0, -9.8), val_off=(0, 9.8))
        sch.wire(sch.pin("FB1", "2"), sch.pin("U6", "1"))
        sch.wire_mm(g(19), g(43), g(19), sch.pin("C4", "1").y / 1e6)
        sch.junction_mm(g(19), g(43))
        sch.wire_chain_mm([(g(20), g(43)), (g(20), g(45)), (sch.pin("U6", "2").x / 1e6, g(45))])
        sch.junction_mm(g(20), g(43))
        pf_vin = sch.pwr_flag(g(20), g(41), SSO.SSO_0)
        sch.wire_mm(g(20), g(41), g(20), g(43))

        sch.place("Device:R", "R5", "49.9k", g(21), g(51.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(2.3, 0.0), val_off=(2.3, 2.0))
        sch.wire(sch.pin("U6", "3"), sch.pin("R5", "1"))
        g_r5 = sch.power("GND", g(21), g(55), SSO.SSO_0)
        sch.wire(sch.pin("R5", "2"), g_r5)
        g_u6 = sch.power("GND", g(28), g(50), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U6", "5"), g_u6)

        p5va_o = sch.power("+5VA", g(35), g(40), SSO.SSO_0)
        sch.place("Device:C", "C5", "10uF", g(31.5), g(46.5), SSO.SSO_0, footprint="PYNQSDR:C_1210_Bulk", ref_off=(-2.4, -0.8), val_off=(-2.4, 1.2), ref_align="R", val_align="R")
        sch.place("Device:C", "C6", "100nF", g(35), g(46.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.6, -0.8), val_off=(2.6, 1.2), ref_align="L", val_align="L")
        g_c5 = sch.power("GND", g(31.5), g(50), SSO.SSO_0)
        g_c6 = sch.power("GND", g(35), g(50), SSO.SSO_0)
        sch.wire(sch.pin("C5", "2"), g_c5)
        sch.wire(sch.pin("C6", "2"), g_c6)
        sch.wire_mm(sch.pin("U6", "4").x / 1e6, g(43), g(35), g(43))
        sch.wire_mm(g(31.5), g(43), g(31.5), sch.pin("C5", "1").y / 1e6)
        sch.junction_mm(g(31.5), g(43))
        sch.wire_mm(g(35), g(40), g(35), sch.pin("C6", "1").y / 1e6)
        sch.junction_mm(g(35), g(43))

        # U5: Si5351A_CLK at (g(43), g(55)): 1=VDD_3V3(g(37),g(52)), 2=SCL(g(37),g(54)), 3=SDA(g(37),g(56)), 4=GND(g(37),g(58)), 5=CLK0(g(49),g(54))
        sch.place("PYNQSDR:Si5351A_CLK", "U5", "Si5351A_65MHz", g(43), g(55), SSO.SSO_0, footprint="PYNQSDR:Si5351A_Module_5Pin", ref_off=(0, -11.8), val_off=(0, 11.8))
        p3v3_u5 = sch.power("+3V3", g(26), g(52), SSO.SSO_0)
        sch.place("Device:C", "C8", "100nF", g(26), g(56.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(-2.3, -0.8), val_off=(-2.3, 1.2), ref_align="R", val_align="R")
        g_c8 = sch.power("GND", g(26), g(60), SSO.SSO_0)
        sch.wire(sch.pin("C8", "2"), g_c8)
        sch.wire_mm(g(26), g(52), g(26), sch.pin("C8", "1").y / 1e6)
        sch.wire_mm(g(26), g(52), sch.pin("U5", "1").x / 1e6, g(52))
        sch.junction_mm(g(26), g(52))

        sch.place("Device:R", "R3", "4.7k", g(31.5), g(54), SSO.SSO_90, footprint="PYNQSDR:R_0805_RF", ref_off=(0, -2.2), val_off=(0, 2.3))
        sch.place("Device:R", "R4", "4.7k", g(31.5), g(59), SSO.SSO_90, footprint="PYNQSDR:R_0805_RF", ref_off=(0, -2.2), val_off=(0, 2.3))
        sch.wire_mm(g(30), g(52), g(30), g(59))
        sch.junction_mm(g(30), g(52))
        sch.junction_mm(g(30), g(54))
        sch.wire(sch.pin("R3", "2"), sch.pin("U5", "2"))
        sch.wire_chain_mm([(sch.pin("R4", "2").x / 1e6, g(59)), (g(35), g(59)), (g(35), g(56)), (sch.pin("U5", "3").x / 1e6, g(56))])
        g_u5 = sch.power("GND", g(36), g(62), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U5", "4"), g_u5)

        sch.wire_chain_mm([
            (sch.pin("U5", "5").x / 1e6, g(54)),
            (g(50), g(54)),
            (g(50), g(34)),
            (g(36), g(34)),
            (g(36), g(22)),
            (sch.pin("U2", "4").x / 1e6, g(22)),
        ])

        # U1: PYNQ_Z1_HETERO at (g(63), g(20)):
        # 1=PMOD_D11_0(g(56),g(16)), 7=3V3_IO(g(56),g(19)), 8=GND(g(56),g(24)),
        # 2=RF_ENV_DET(g(70),g(16)), 3=AXIS_TLAST(g(70),g(18)), 4=WAKE_3V3(g(70),g(20)),
        # 5=PPS_3V3(g(70),g(22)), 6=RGMII_ETH(g(70),g(24))
        sch.place("PYNQSDR:PYNQ_Z1_HETERO", "U1", "PYNQ-Z1_DDC_DMA", g(63), g(20), SSO.SSO_0, footprint="PYNQSDR:PYNQ_Z1_Module_8Pin", ref_off=(0, -17.2), val_off=(0, 17.2))
        sch.wire(sch.pin("U2", "6"), sch.pin("U1", "1"))

        p3v3_u1 = sch.power("+3V3", g(53), g(19), SSO.SSO_0)
        sch.wire(p3v3_u1, sch.pin("U1", "7"))
        g_u1 = sch.power("GND", g(54), g(27), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U1", "8"), g_u1)
        pf_gnd = sch.pwr_flag(g(54), g(26), SSO.SSO_0)
        sch.wire_mm(g(54), g(26), g(54), g(27))
        sch.junction_mm(g(54), g(26))

        sch.wire_mm(sch.pin("U1", "2").x / 1e6, g(16), g(75), g(16))
        sch.label_mm("CH0_ENV", g(75), g(16))
        sch.wire_mm(sch.pin("U1", "3").x / 1e6, g(18), g(75), g(18))
        sch.label_mm("CH1_TLAST", g(75), g(18))

        # J2: Shielded Cat6A RJ45 Link at (g(76), g(28)) between U1.6 (RGMII_ETH) and U4.4 (MGBE_RJ45)
        sch.place("PYNQSDR:RJ45_Shielded_Cat6A", "J2", "Cat6A_1000BASE-T", g(76), g(28), SSO.SSO_0, footprint="PYNQSDR:RJ45_Cat6A_Coupler_Perim", ref_off=(0, -9.2), val_off=(0, -11.4))
        sch.wire_chain_mm([(sch.pin("U1", "6").x / 1e6, g(24)), (g(71), g(24)), (g(71), g(27)), (sch.pin("J2", "1").x / 1e6, g(27))])
        g_j2 = sch.power("GND", g(76), g(35), SSO.SSO_0)
        sch.wire(sch.pin("J2", "3"), g_j2)

        # U3: TXS0108E_Shifter at (g(66), g(50)):
        # 2=VCCB_3V3(g(60),g(46)), 3=B1_WAKE(g(60),g(49)), 4=B2_PPS(g(60),g(51)), 5=OE(g(60),g(53)),
        # 6=GND(g(66),g(56)), 1=VCCA_1V8(g(72),g(46)), 7=A1_WAKE_1V8(g(72),g(49)), 8=A2_PPS_1V8(g(72),g(51))
        sch.place("PYNQSDR:TXS0108E_Shifter", "U3", "TXS0108E", g(66), g(50), SSO.SSO_0, footprint="PYNQSDR:TSSOP20_TXS0108E", ref_off=(0, -14.8), val_off=(-1.8, 15.2))
        p3v3_u3 = sch.power("+3V3", g(55), g(43), SSO.SSO_0)
        sch.place("Device:C", "C7", "100nF", g(55), g(48.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(-1.6, -0.8), val_off=(-1.6, 1.2), ref_align="R", val_align="R")
        g_c7 = sch.power("GND", g(55), g(52), SSO.SSO_0)
        sch.wire(sch.pin("C7", "2"), g_c7)
        sch.wire_mm(g(55), g(43), g(55), sch.pin("C7", "1").y / 1e6)
        sch.wire_mm(g(55), g(46), sch.pin("U3", "2").x / 1e6, g(46))
        sch.junction_mm(g(55), g(46))

        # WAKE_3V3 & PPS_3V3 from U1.4 / U1.5 into U3.3 / U3.4 via clean local labels
        sch.wire_mm(sch.pin("U1", "4").x / 1e6, g(20), g(75), g(20))
        sch.label_mm("WAKE_3V3", g(75), g(20))
        sch.wire_mm(sch.pin("U1", "5").x / 1e6, g(22), g(75), g(22))
        sch.label_mm("PPS_3V3", g(75), g(22))

        sch.wire_mm(g(56), g(49), sch.pin("U3", "3").x / 1e6, g(49))
        sch.label_mm("WAKE_3V3", g(56), g(49))
        sch.wire_mm(g(56), g(51), sch.pin("U3", "4").x / 1e6, g(51))
        sch.label_mm("PPS_3V3", g(56), g(51))

        # OE pulled to +1V8 via R2 (10k), plus C9 (100nF) decoupling VCCA_1V8
        p1v8_oe = sch.power("+1V8", g(58), g(55), SSO.SSO_0)
        sch.place("Device:R", "R2", "10k", g(58), g(58.5), SSO.SSO_0, footprint="PYNQSDR:R_0805_RF", ref_off=(-2.2, -0.8), val_off=(-2.2, 1.2), ref_align="R", val_align="R")
        sch.wire(p1v8_oe, sch.pin("R2", "1"))
        sch.wire_chain_mm([(g(58), sch.pin("R2", "2").y / 1e6), (g(58), g(62)), (g(60), g(62)), (g(60), g(53))])

        p1v8_u3 = sch.power("+1V8", g(74), g(39), SSO.SSO_0)
        sch.place("Device:C", "C9", "100nF", g(77), g(42.5), SSO.SSO_0, footprint="PYNQSDR:C_0805_RF", ref_off=(2.1, 0.0), val_off=(2.1, 2.0))
        g_c9 = sch.power("GND", g(77), g(46), SSO.SSO_0)
        sch.wire(sch.pin("C9", "2"), g_c9)
        sch.wire_chain_mm([(g(74), g(39)), (g(74), g(46)), (sch.pin("U3", "1").x / 1e6, g(46))])
        sch.wire_chain_mm([(g(74), g(40)), (g(77), g(40)), (g(77), sch.pin("C9", "1").y / 1e6)])
        sch.junction_mm(g(74), g(40))

        g_u3 = sch.power("GND", g(66), g(59), SSO.SSO_0)
        sch.wire(sch.pin("U3", "6"), g_u3)

        # U4: Jetson_AGX_Orin_64GB at (g(95), g(25)):
        # 1=1V8_REF(g(88),g(21)), 2=PIN29_WAKE(g(88),g(23)), 3=PIN31_PPS(g(88),g(25)),
        # 4=MGBE_RJ45(g(88),g(27)), 5=GND(g(88),g(29)), 6=PIN33_STRB(g(102),g(23)), 7=PIN35_CFAR(g(102),g(26))
        sch.place("PYNQSDR:Jetson_AGX_Orin_64GB", "U4", "Jetson_AGX_Orin_64GB", g(95), g(25), SSO.SSO_0, footprint="PYNQSDR:Jetson_AGX_Orin_Module_7Pin", ref_off=(0, -17.2), val_off=(0, 17.2))
        p1v8_orin = sch.power("+1V8", g(86), g(18), SSO.SSO_0)
        sch.wire_ortho(p1v8_orin, sch.pin("U4", "1"), hv_first=False)

        # Connect J2.2 (g(80), g(27)) directly to U4.4 (g(88), g(27))!
        sch.wire(sch.pin("J2", "2"), sch.pin("U4", "4"))

        # Connect U3.7 (WAKE_1V8) -> U4.2 & U3.8 (PPS_1V8) -> U4.3
        sch.wire_chain_mm([(sch.pin("U3", "7").x / 1e6, g(49)), (g(84), g(49)), (g(84), g(23)), (sch.pin("U4", "2").x / 1e6, g(23))])
        sch.wire_chain_mm([(sch.pin("U3", "8").x / 1e6, g(51)), (g(85), g(51)), (g(85), g(25)), (sch.pin("U4", "3").x / 1e6, g(25))])

        g_u4 = sch.power("GND", g(86), g(33), SSO.SSO_0)
        sch.wire_ortho(sch.pin("U4", "5"), g_u4)

        sch.wire_mm(sch.pin("U4", "6").x / 1e6, g(23), g(108), g(23))
        sch.label_mm("CH2_UDP", g(108), g(23))
        sch.wire_mm(sch.pin("U4", "7").x / 1e6, g(26), g(108), g(26))
        sch.label_mm("CH3_CFAR", g(108), g(26))

        # J3: LogicTracer_100MHz at (g(99), g(52)):
        # 1=CH0_ENV(g(93),g(49)), 2=CH1_TLAST(g(93),g(51)), 3=CH2_UDP(g(93),g(53)), 4=CH3_CFAR(g(93),g(55)), 5=GND(g(99),g(57))
        sch.place("PYNQSDR:LogicTracer_100MHz", "J3", "LogicTracer_100MHz", g(99), g(52), SSO.SSO_0, footprint="PYNQSDR:Logic_Header_1x05_Perim", ref_off=(0, -12.2), val_off=(0, 15.8))
        for pin_n, lbl, iy in (("1", "CH0_ENV", 49), ("2", "CH1_TLAST", 51), ("3", "CH2_UDP", 53), ("4", "CH3_CFAR", 55)):
            sch.wire_mm(g(88), g(iy), sch.pin("J3", pin_n).x / 1e6, g(iy))
            sch.label_mm(lbl, g(88), g(iy))
        g_j3 = sch.power("GND", g(99), g(60), SSO.SSO_0)
        sch.wire(sch.pin("J3", "5"), g_j3)

        sch.finish()

        # --- 2-Layer Heterogeneous RF / FPGA / Orin PCB Layout (`190 x 110 mm`) ---
        brd.sync_from_schematic()
        rf = RfPcbHelper(brd, x1, y1, x2, y2, x_part=86.0)

        # Perimeter connectors facing strictly OUTWARD:
        # 1) Left-edge SMA J1 (x=20.0, y=80.0, dy=55.0, angle=0 -> gold barrel faces -X outward!)
        brd.place_fp("J1", 20.0, 80.0, angle_deg=0.0, ref_dx=4.5, ref_dy=-5.8)
        # 2) Top-edge Aux 5V Header J4 (x=28.0, y=29.0, angle=-90 -> clear of ANALOG label!)
        brd.place_fp("J4", 28.0, 29.0, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.4)
        # 3) Top-edge Shielded Cat6A RJ45 J2 (x=145.0, dx=125.0, y=31.0, angle=0 -> port faces -Y outward!)
        brd.place_fp("J2", 145.0, 31.0, angle_deg=0.0, ref_dx=-11.5, ref_dy=2.5)
        # 4) Bottom-edge LogicTracer 100 MHz J3 (x=145.0, dx=125.0, y=131.4, angle=-90 -> pins face +Y outward!)
        brd.place_fp("J3", 145.0, 131.4, angle_deg=-90.0, ref_dx=9.5, ref_dy=-1.8)

        # Compact 5th-order 30 MHz LPF + FT37-43 Balun (left RF front-end)
        brd.place_fp("C1", 29.0, 86.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("L1", 35.5, 80.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-6.4)
        brd.place_fp("C2", 42.0, 86.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("L2", 48.5, 80.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-6.4)
        brd.place_fp("C3", 55.0, 86.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)
        brd.place_fp("T1", 63.5, 82.54, angle_deg=0.0, ref_dx=0.0, ref_dy=-6.6)
        brd.place_fp("R1", 72.5, 86.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)

        # LT3042 +5VA LDO (top-left analog island)
        brd.place_fp("FB1", 53.0, 38.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-3.2)
        brd.place_fp("C4", 58.0, 43.5, angle_deg=-90.0, ref_dx=-3.4, ref_dy=0.0)
        brd.place_fp("U6", 64.5, 40.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-4.5)
        brd.place_fp("R5", 64.5, 47.5, angle_deg=0.0, ref_dx=0.0, ref_dy=4.2)
        brd.place_fp("C5", 73.5, 43.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=5.2)
        brd.place_fp("C6", 79.5, 43.5, angle_deg=-90.0, ref_dx=0.0, ref_dy=4.6)

        # AD9226 (U2) & Si5351A 65 MHz Clock (U5)
        brd.place_fp("U2", 95.0, 80.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-17.2)
        brd.place_fp("U5", 68.0, 112.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-9.8)
        brd.place_fp("C8", 56.5, 106.0, angle_deg=-90.0, ref_dx=-5.2, ref_dy=0.0)
        brd.place_fp("R3", 56.5, 112.5, angle_deg=0.0, ref_dx=-5.2, ref_dy=0.0)
        brd.place_fp("R4", 56.5, 117.5, angle_deg=0.0, ref_dx=0.0, ref_dy=2.8)

        # PYNQ-Z1 DDC/DMA (U1), TXS0108E Level Shifter (U3), Jetson AGX Orin 64GB (U4)
        brd.place_fp("U1", 128.0, 80.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-17.2)
        brd.place_fp("U3", 156.5, 86.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-6.2)
        brd.place_fp("C7", 150.5, 77.5, angle_deg=90.0, ref_dx=-3.0, ref_dy=0.0)
        brd.place_fp("R2", 150.5, 95.5, angle_deg=0.0, ref_dx=0.0, ref_dy=2.6)
        brd.place_fp("C9", 157.5, 75.0, angle_deg=180.0, ref_dx=0.0, ref_dy=-3.0)
        brd.place_fp("U4", 184.5, 80.0, angle_deg=0.0, ref_dx=0.0, ref_dy=-18.5)

        brd.commit_placements()

        # 50-Ohm RF Front-End Chain (0.85 mm F.Cu along y = 80.0)
        rf.rf_pads("J1", "1", "L1", "1")
        rf.route_pads("C1", "1", "L1", "1", width_mm=0.55, mid_pts=[(29.0, 80.0)])
        rf.rf_pads("L1", "2", "L2", "1")
        rf.route_pads("C2", "1", "L1", "2", width_mm=0.55, mid_pts=[(42.0, 80.0)])
        rf.rf_pads("L2", "2", "T1", "1")
        rf.route_pads("C3", "1", "L2", "2", width_mm=0.55, mid_pts=[(55.0, 80.0)])
        rf.rf_pads("T1", "4", "U2", "3")
        rf.route_pads("R1", "1", "T1", "4", width_mm=0.55, mid_pts=[(72.5, 80.0)])

        # J4 (+5V) -> FB1 -> U6 LT3042 -> +5VA -> U2.1 (84.0, 69.84)
        rf.route_pads("J4", "1", "FB1", "1", width_mm=0.65, mid_pts=[(44.0, 29.0), (44.0, 38.0)])
        rf.route_pads("FB1", "2", "U6", "1", width_mm=0.60, hv_first=True)
        rf.route_pads("U6", "1", "U6", "2", width_mm=0.50, mid_pts=[(60.2, 38.0), (60.2, 40.0)])
        rf.route_pads("C4", "1", "U6", "1", width_mm=0.50, mid_pts=[(58.0, 38.0)])
        rf.route_pads("U6", "3", "R5", "1", width_mm=0.40, mid_pts=[(60.2, 42.0), (60.2, 47.5)])
        rf.route_pads("U6", "4", "C5", "1", width_mm=0.65, mid_pts=[(73.5, 38.5)])
        rf.route_pads("C5", "1", "C6", "1", width_mm=0.65, mid_pts=[(73.5, 38.5), (79.5, 38.5)])
        rf.route_pads("C6", "1", "U2", "1", width_mm=0.65, mid_pts=[(81.5, 42.45), (81.5, 69.84)])

        # Si5351A 65 MHz Clock: U5.5 (73.5, 112.0) -> U2.4 (84.0, 85.08)
        rf.route_pads("U5", "5", "U2", "4", width_mm=0.45, mid_pts=[(80.5, 112.0), (80.5, 85.08)])

        # +3V3 distribution: U1.7 -> U2.2 (84.0, 74.92), U5.1/C8/R3/R4, U3.2/C7
        u1_7_y = rf.xy("U1", "7")[1]
        rf.sig_via_route(
            "U1", "7",
            via1=(114.0, u1_7_y),
            via2=(81.5, 74.92),
            r2="U2", p2="2",
            b_mid=[(114.0, 60.0), (81.5, 60.0)],
            width_mm=0.60,
        )
        rf.sig_via_route(
            "U2", "2",
            via1=(78.5, 74.92),
            via2=(53.5, 104.95),
            r2="C8", p2="1",
            b_mid=[(78.5, 104.95)],
            width_mm=0.55,
        )
        rf.route_pads("C8", "1", "U5", "1", width_mm=0.50, mid_pts=[(59.5, 104.95), (59.5, 106.92)])
        rf.route_pads("C8", "1", "R3", "1", width_mm=0.50, mid_pts=[(53.5, 104.95), (53.5, 112.5)])
        rf.route_pads("R3", "1", "R4", "1", width_mm=0.50, mid_pts=[(53.5, 112.5), (53.5, 117.5)])
        rf.route_pads("R3", "2", "U5", "2", width_mm=0.38, mid_pts=[(59.5, 112.5), (59.5, 109.46)])
        rf.route_pads("R4", "2", "U5", "3", width_mm=0.38, mid_pts=[(60.2, 117.5), (60.2, 114.54)])

        rf.sig_via_route(
            "U1", "7",
            via1=(116.5, u1_7_y - 2.5),
            via2=(153.5, 80.8),
            r2="U3", p2="2",
            b_mid=[(116.5, 56.5), (153.5, 56.5)],
            width_mm=0.55,
        )
        rf.route_pads("C7", "1", "U3", "2", width_mm=0.50, mid_pts=[(150.5, 83.0)])

        # Parallel ADC data bus: U2.6 (106.0, 72.38) -> U1.1
        rf.route_pads("U2", "6", "U1", "1", width_mm=0.45, mid_pts=[(107.5, 72.38), (107.5, rf.xy("U1", "1")[1])])

        # Cat6A High-Speed Ethernet Link: U1.6 -> J2.1 (141.19, 33.54), J2.2 (148.81, 33.54) -> U4.4 (via clean U4 interior x=170.0!)
        rf.sig_via_route(
            "U1", "6",
            via1=(141.19, 96.5),
            via2=(141.19, 60.0),
            r2="J2", p2="1",
            width_mm=0.55,
        )
        rf.route_pads("J2", "2", "U4", "4", width_mm=0.55, mid_pts=[(170.0, 33.54), (170.0, rf.xy("U4", "4")[1])])

        # TXS0108E 3.3V <-> 1.8V Hardware Trigger & 1PPS Sync:
        rf.route_pads("U1", "4", "U3", "3", width_mm=0.42, mid_pts=[(149.2, rf.xy("U1", "4")[1]), (149.2, 85.0)])
        rf.route_pads("U1", "5", "U3", "4", width_mm=0.42, mid_pts=[(148.5, rf.xy("U1", "5")[1]), (148.5, 87.0)])

        # +1V8 from Orin U4.1 -> C9.1 (158.55, 75.0) -> U3.1 (159.9, 83.5) -> R2.1, and R2.2 -> U3.5 (153.1, 89.0)
        rf.route_pads("U4", "1", "C9", "1", width_mm=0.50, mid_pts=[(158.55, rf.xy("U4", "1")[1])])
        rf.route_pads("C9", "1", "U3", "1", width_mm=0.50, mid_pts=[(159.9, 75.0)])
        rf.sig_via_route(
            "C9", "1",
            via1=(158.55, 78.2),
            via2=(147.8, 95.5),
            r2="R2", p2="1",
            b_mid=[(158.55, 102.0), (147.8, 102.0)],
            width_mm=0.42,
        )
        rf.route_pads("R2", "2", "U3", "5", width_mm=0.38, mid_pts=[(153.1, 95.5)])

        # Translated 1.8V outputs: U3.7 (159.9, 86.0) -> U4.2; U3.8 (159.9, 88.5) -> U4.3
        rf.route_pads("U3", "7", "U4", "2", width_mm=0.42, mid_pts=[(161.6, 86.0), (161.6, rf.xy("U4", "2")[1])])
        rf.route_pads("U3", "8", "U4", "3", width_mm=0.42, mid_pts=[(163.6, 88.5), (163.6, rf.xy("U4", "3")[1])])

        # 100 MHz LogicTracer 4-Channel Probe Bus -> Bottom-Edge J3:
        # J3 pads at angle=-90 around (145.0, 131.4): 1=(150.08,131.4), 2=(147.54,131.4), 3=(145.0,131.4), 4=(142.46,131.4), 5=(139.92,131.4)=GND
        rf.sig_via_route(
            "U1", "2",
            via1=(136.0, rf.xy("U1", "2")[1]),
            via2=(150.08, 127.5),
            r2="J3", p2="1",
            b_mid=[(136.0, 127.5)],
            width_mm=0.40,
        )
        rf.sig_via_route(
            "U1", "3",
            via1=(138.5, rf.xy("U1", "3")[1]),
            via2=(147.54, 125.0),
            r2="J3", p2="2",
            b_mid=[(138.5, 125.0)],
            width_mm=0.40,
        )
        rf.route_pads("U4", "6", "J3", "3", width_mm=0.42, mid_pts=[(206.0, rf.xy("U4", "6")[1]), (206.0, 118.0), (145.0, 118.0)])
        rf.route_pads("U4", "7", "J3", "4", width_mm=0.42, mid_pts=[(204.0, rf.xy("U4", "7")[1]), (204.0, 115.5), (142.46, 115.5)])

        # Stitch SMD GND pads
        rf.stitch_sma_gnd("J1")
        for ref in ("C1", "C2", "C3", "R1", "C4", "C5", "C6", "C8"):
            rf.stitch_smd_gnd(ref, "2", dx=0.0, dy=1.85)
        for ref in ("C7", "C9"):
            rf.stitch_smd_gnd(ref, "2", dx=0.0, dy=-1.85)
        rf.stitch_smd_gnd("T1", "2", dx=0.0, dy=2.0)
        rf.stitch_smd_gnd("T1", "3", dx=0.0, dy=2.0)
        rf.stitch_smd_gnd("U6", "5", dx=2.2, dy=0.0)
        rf.stitch_smd_gnd("R5", "2", dx=1.9, dy=0.0)
        rf.stitch_smd_gnd("U3", "6", dx=0.0, dy=2.1)

        rf.draw_board_frame_and_partition(
            "PYNQ-Z1 SDR P3-HETERO | AD9226 + ZYNQ-7020 + ORIN 64GB (190x110 mm)",
            left_label="ANALOG / HF LPF & LT3042",
            right_label="DIGITAL / ZYNQ-7020 & ORIN",
            ruler_offset_mm=15.0,
            lx_override=61.0,
            rx_override=113.0,
            title_x_override=80.0,
        )
        n_gnd_vias = rf.finish_with_gnd_pour_and_stitching()

    verify_board_strict(sp, pp)
    export_outputs_local(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "pynq-sdr-p3-hetero-sync-schematic.png",
        board_png_specs=[(IMG_DIR / "pynq-sdr-p3-orin-wiring.png", None)],
        render_3d_specs=[{"out_png": IMG_DIR / "pynq-sdr-p3-orin-3d.png", "rotate": "-30,0,24", "zoom": 1.0}],
    )
    return {"name": stem, "size_mm": (190, 110), "gnd_vias": n_gnd_vias}


# ---------------------------------------------------------------------------
# Main Sequential Pipeline
# ---------------------------------------------------------------------------


def main() -> None:
    # Ensure custom PYNQSDR symbol/footprint/3D libraries are up to date
    plib.build_all()

    builders = [
        build_p1_xadc,
        build_p1_ad9226,
        build_p2_vna_tx,
        build_p2_uhf_4ghz,
        build_p3_hetero_sync,
    ]
    only = set(sys.argv[1:])
    results = []
    try:
        for fn in builders:
            tag = fn.__name__.replace("build_", "").replace("_", "-")
            if only and tag not in only and fn.__name__ not in only:
                continue
            print(f"\n>>> Building, Verifying & Exporting [{tag}] ...")
            info = fn()
            print(f"    PASS [{info['name']}] ({info['size_mm'][0]}x{info['size_mm'][1]} mm, {info['gnd_vias']} GND vias): 0 ERC | 0 DRC | 0 Parity")
            results.append(info)
    finally:
        if SCRATCH_DIR.exists():
            shutil.rmtree(SCRATCH_DIR)

    print("\n=== ALL PYNQ_SDR KICAD 11 PROJECTS VERIFIED & EXPORTED ===")
    for r in results:
        print(f"  - {r['name']}: {r['size_mm'][0]}x{r['size_mm'][1]} mm, {r['gnd_vias']} GND vias")


if __name__ == "__main__":
    main()
