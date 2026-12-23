#!/usr/bin/env python3
"""Native KiCad 11 (`kipy` + `kicad11-cli`) Schematic, 2.54 mm FR4 Perfboard & 3D Bench Generator for `PYNQ_SDR`.

Builds, verifies (`0 ERC`, `0 DRC`, `0 unconnected`, `0 --schematic-parity`, `0 off-grid vias`),
and exports all 5 auxiliary 2.54 mm fiberglass (`склотекстоліт FR4`) perfboard assemblies from
`https://arduino.ua/cat164-maketnie-plati-pod-paiky` paired with an ordinary standalone
**Digilent PYNQ-Z1** (`https://digilent.com/reference/programmable-logic/pynq-z1/reference-manual`):

  1. `p1-xadc`        -> `SKV230` (`50x70 mm`, `24x18`) Dual I/Q XADC Anti-Aliasing & Bias Front-End (+1.65 V at A0/A1)
  2. `p1-ad9226`      -> `SKV232` (`70x90 mm`, `31x26`) 0.1-30 MHz HF Direct-Sampling SDR (`AD9226` + `LT3042` + `Si5351A`)
  3. `p2-vna-tx`      -> `SKV173` (`80x120 mm`, `42x30`) Full-Duplex HF TX Exciter & 50R Return-Loss Bridge VNA
  4. `p2-uhf-4ghz`    -> `SKV173` (`80x120 mm`, `42x30`) 0.4-2.5 GHz Downconverter (`SPF5189Z` + `ADE-25MH` + `ADF4351` + 78 MHz IF)
  5. `p3-hetero-sync` -> `SKV230` (`50x70 mm`, `24x18`) 3.3V<->1.8V Sync Bridge (`TXS0108E` on `SKV442`) between PYNQ-Z1, Jetson AGX Orin & RP2040

Strictly executes via `/home/mfedchyk/opt/kicad-11/venv/bin/python` without touching `/tmp`.
"""

from __future__ import annotations

from contextlib import contextmanager
import os
import pathlib
import re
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
import netcheck11
import wiring3d11
from perfboard_router11 import PerfboardPcbHelper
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
    KipySchematic,
    calc_pin_pos,
    export_project_outputs,
    open_project_pair,
    v2,
    verify_erc_and_drc,
)


def g(mm_val: float) -> float:
    """Snap a millimeter coordinate onto KiCad's exact 1.27 mm (50 mil) schematic grid."""
    return round(round(mm_val / 1.27) * 1.27, 4)


def v2n(x_nm: float, y_nm: float) -> Vector2:
    """Build a `Vector2` directly from nanometer coordinates (such as `pin.x`, `pin.y`)."""
    return Vector2.from_xy(int(round(x_nm)), int(round(y_nm)))


def _fixed_sch_label(self: KipySchematic, name: str, pt: Vector2, angle_deg: float = 0.0, size_mm: float = 1.15) -> None:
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

    rotated_90 = ori in (SSO.SSO_90, SSO.SSO_270)
    rel_txt_ang = 90.0 if rotated_90 else 0.0
    # At SSO_90 (90+90=180) and SSO_180 (180+0=180), world left/right justification is inverted;
    # at SSO_0 (0+0=0) and SSO_270 (270+90=360), world left/right justification is normal!
    invert_ha = ori in (SSO.SSO_90, SSO.SSO_180)
    ha_extend_left = HorizontalAlignment.HA_LEFT if invert_ha else HorizontalAlignment.HA_RIGHT
    ha_extend_right = HorizontalAlignment.HA_RIGHT if invert_ha else HorizontalAlignment.HA_LEFT
    align_map = {
        "L": ha_extend_right,
        "R": ha_extend_left,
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
            else (ha_extend_left if ref_off[0] < 0 else ha_extend_right),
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
            else (ha_extend_left if val_off[0] < 0 else ha_extend_right),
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

# Dupont cable color palette for 3D lab bench scenes
W_RED = (0.86, 0.16, 0.16)
W_BLK = (0.15, 0.16, 0.18)
W_YEL = (0.92, 0.74, 0.12)
W_BLU = (0.16, 0.46, 0.86)
W_GRN = (0.16, 0.68, 0.34)
W_ORG = (0.92, 0.46, 0.12)
W_PUR = (0.58, 0.28, 0.82)
W_CYN = (0.14, 0.72, 0.78)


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


def verify_board_strict(
    sch_path: pathlib.Path,
    pcb_path: pathlib.Path,
    fr4_origin: Tuple[float, float],
) -> None:
    """Run strict ERC + DRC + `--schematic-parity` + `0 off-grid vias` verification."""
    with _local_tempdir():
        verify_erc_and_drc(
            sch_path,
            pcb_path,
            fr4_grid_origin_mm=fr4_origin,
            fr4_pitch_mm=plib.PITCH,
        )

    netcheck11.check(sch_path)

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


def _tune_board_zone_svg(svg_path: pathlib.Path, fill_opacity: float, add_outline: bool) -> None:
    """Tune `B.Cu` ground-plane polygon visibility separately for `-top.svg` vs `-bottom-mirrored.svg`."""
    import xml.etree.ElementTree as ET

    ET.register_namespace("", "http://www.w3.org/2000/svg")
    ET.register_namespace("xlink", "http://www.w3.org/1999/xlink")
    tree = ET.parse(svg_path)
    root = tree.getroot()
    ns_svg = "{http://www.w3.org/2000/svg}"
    changed = False
    for pel in root.iter(f"{ns_svg}path"):
        st = pel.attrib.get("style", "")
        d_str = pel.attrib.get("d", "")
        if len(d_str) > 2500 and "fill-rule:evenodd" in st.replace(" ", "").lower():
            new_st = re.sub(r"fill-opacity\s*:\s*[0-9.]+", f"fill-opacity:{fill_opacity:.4f}", st, flags=re.IGNORECASE)
            if add_outline:
                new_st = re.sub(
                    r"stroke\s*:\s*none",
                    "stroke:#3D6E9E; stroke-width:0.1300; stroke-opacity:0.5500",
                    new_st,
                    flags=re.IGNORECASE,
                )
            pel.set("style", new_st)
            changed = True
    if changed:
        xml_str = ET.tostring(root, encoding="unicode")
        svg_path.write_text('<?xml version="1.0" encoding="UTF-8"?>\n' + xml_str + "\n", encoding="utf-8")


def export_outputs_local(
    sch_path: pathlib.Path,
    pcb_path: pathlib.Path,
    docs_base: str,
    sch_png_path: pathlib.Path,
    board_png_specs: Sequence[Tuple[pathlib.Path, Optional[Tuple[float, float, float, float]]]],
) -> None:
    """Delegate schematic/board SVG/PDF/PNG export to `kipy_engine11` inside `_local_tempdir()`."""
    with _local_tempdir():
        export_project_outputs(
            sch_path=sch_path,
            pcb_path=pcb_path,
            docs_base=docs_base,
            sch_png_path=sch_png_path,
            board_png_specs=board_png_specs,
            render_3d_specs=[],
        )
        top_svg = DOCS_KICAD11 / f"{docs_base}-top.svg"
        bot_svg = DOCS_KICAD11 / f"{docs_base}-bottom-mirrored.svg"
        if top_svg.exists():
            _tune_board_zone_svg(top_svg, fill_opacity=0.045, add_outline=False)
            for out_png, crop_mm in board_png_specs:
                if crop_mm is None:
                    ke.svg_to_png(top_svg, out_png, width_px=2200)
        if bot_svg.exists():
            _tune_board_zone_svg(bot_svg, fill_opacity=0.26, add_outline=True)


def render_bench_3d_png(
    pcb_path: pathlib.Path,
    out_png: pathlib.Path,
    rotate: str = "-34,0,22",
    zoom: float = 0.42,
    pivot_cm: str = "",
) -> None:
    """Raytrace FR4 perfboard + Digilent PYNQ-Z1 + millimeter cutting mat onto `#FAF9F5` paper."""
    if "--skip-3d" in sys.argv and out_png.exists():
        return
    with _local_tempdir():
        ke.render_pcb_3d_png(
            pcb_path=pcb_path,
            out_png=out_png,
            width=2600,
            height=1800,
            rotate=rotate,
            zoom=zoom,
            pivot=pivot_cm or None,
            floor=False,
            pad_px=40,
        )


# ---------------------------------------------------------------------------
# Ergonomic A4 Schematic Stub & Power Wiring Helpers
# ---------------------------------------------------------------------------


def stub_label(
    sch: KipySchematic,
    pt: Vector2,
    net: str,
    side: str,
    stub_mm: float = 5.08,
    size_mm: float = 1.05,
    with_pwr_flag: bool = False,
) -> None:
    """Draw an outward wire stub from pin `pt` and attach a cleanly oriented net label at its tip."""
    px, py = round(pt.x / 1e6, 4), round(pt.y / 1e6, 4)
    if side == "L":
        tx, ty, ang = round(px - stub_mm, 4), py, 180.0
    elif side == "R":
        tx, ty, ang = round(px + stub_mm, 4), py, 0.0
    elif side == "U":
        tx, ty, ang = px, round(py - stub_mm, 4), 90.0
    elif side == "D":
        tx, ty, ang = px, round(py + stub_mm, 4), 270.0
    else:
        raise ValueError(f"Unknown stub side {side!r}")
    sch.wire_mm(px, py, tx, ty)
    sch.label_mm(net, tx, ty, angle_deg=ang, size_mm=size_mm)
    if with_pwr_flag:
        fx = g(px - 2.54 if side == "L" else px + 2.54)
        p_flg = sch.pwr_flag(fx, g(py - 3.81))
        sch.wire_mm(p_flg.x / 1e6, p_flg.y / 1e6, fx, py)
        sch.junction_mm(fx, py)


def stub_gnd(
    sch: KipySchematic,
    pt: Vector2,
    side: str = "D",
    drop_mm: float = 2.54,
    with_pwr_flag: bool = False,
) -> None:
    """Connect pin `pt` cleanly to a `power:GND` symbol (optionally with inline `PWR_FLAG`)."""
    px, py = round(pt.x / 1e6, 4), round(pt.y / 1e6, 4)
    if side == "D":
        gx, gy = px, round(py + drop_mm, 4)
        sch.wire_mm(px, py, gx, gy)
        sch.power("GND", gx, gy)
    elif side == "L":
        gx, gy = round(px - 2.54, 4), round(py + drop_mm, 4)
        sch.wire_mm(px, py, gx, py)
        sch.wire_mm(gx, py, gx, gy)
        sch.power("GND", gx, gy)
    elif side == "R":
        gx, gy = round(px + 2.54, 4), round(py + drop_mm, 4)
        sch.wire_mm(px, py, gx, py)
        sch.wire_mm(gx, py, gx, gy)
        sch.power("GND", gx, gy)
    else:
        raise ValueError(f"Unsupported GND stub side {side!r}")
    if with_pwr_flag:
        fx = round(gx - 3.81, 4)
        p_flg = sch.pwr_flag(fx, gy)
        sch.wire_mm(p_flg.x / 1e6, p_flg.y / 1e6, gx, gy)
        sch.junction_mm(gx, gy)


# ===========================================================================
# 1. `p1-xadc` — Dual I/Q XADC Front-End on `SKV230` (`50x70 mm`, `24x18`)
# ===========================================================================


def build_p1_xadc() -> Dict:
    stem = "p1-xadc"
    docs_base = "pynq-sdr-p1-xadc"
    board_code = "SKV230"
    spec = plib.PERF_SPECS[board_code]
    ox, oy = spec["origin"]

    def hole(c: int, r: int) -> Tuple[float, float]:
        return (round(ox + (c - 1) * plib.PITCH, 4), round(oy + (r - 1) * plib.PITCH, 4))

    bench_fp = plib.make_bench_3d_fp(
        "p1_xadc",
        board_code,
        [
            (hole(24, 8), "j4_pwr", 1, W_RED, 15.0),
            (hole(24, 9), "j3_xadc", 1, W_YEL, 17.0),
            (hole(24, 10), "j3_xadc", 2, W_CYN, 18.5),
            (hole(24, 11), "j3_xadc", 3, W_BLK, 14.0),
        ],
    )

    proj_dir = THIS_DIR / "p1-xadc"
    with open_project_pair(proj_dir, stem, CUSTOM_SYMS, CUSTOM_FPS, min_clearance_mm=0.20, min_track_width_mm=0.20) as (
        _kicad,
        sch,
        brd,
        sp,
        pp,
    ):
        sch.section_box(16, 18, 198, 174, "Макетна плата FR4 SKV230 (50x70 мм, 24x18): двоканальний I/Q вхід XADC та зміщення +1,65 В")
        sch.section_box(204, 42, 282, 134, "Штатна плата Digilent PYNQ-Z1")

        # --- Channel I (`y = 48.26`) ---
        j1 = sch.place("PYNQSDR:SMA_50R", "J1", "I_IN_50R", g(28), g(50.8), footprint="PYNQSDR:SMA_Perim_L", ref_off=(0, -11.2), val_off=(0, -7.8))
        stub_gnd(sch, j1["2"], "R", 2.54)

        d1 = sch.place("Device:D_Schottky", "D1", "1N5711", g(48.26), g(58.42), ori=SSO.SSO_270, footprint="PYNQSDR:D_DO35_Span3V", ref_off=(3.8, -1.8), val_off=(3.8, 1.8))
        d2 = sch.place("Device:D_Schottky", "D2", "1N5711", g(60.96), g(38.10), ori=SSO.SSO_270, footprint="PYNQSDR:D_DO35_Span3V", ref_off=(4.6, -1.8), val_off=(4.6, 1.8))
        l1 = sch.place("Device:L", "L1", "22uH", g(81.28), g(48.26), ori=SSO.SSO_90, footprint="PYNQSDR:L_Axial_Span3H", ref_off=(0, -4.2), val_off=(0, 4.2))
        c1 = sch.place("Device:C", "C1", "1.0uF_MKS2", g(101.60), g(48.26), ori=SSO.SSO_90, footprint="PYNQSDR:C_Film_Span2H", ref_off=(0, -4.8), val_off=(0, 4.8))
        r3 = sch.place("Device:R", "R3", "1.5k_1%", g(114.30), g(60.96), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span3V", ref_off=(4.8, -1.8), val_off=(4.8, 1.8))
        r5 = sch.place("Device:R", "R5", "820R", g(129.54), g(48.26), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span3H", ref_off=(0, -4.2), val_off=(0, 4.2))
        c6 = sch.place("Device:C", "C6", "1.0nF_C0G", g(144.78), g(58.42), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.8, -1.8), val_off=(4.8, 1.8))

        sch.wire_ortho(j1["1"], l1["1"])
        sch.wire_ortho(d1["1"], v2n(d1["1"].x, l1["1"].y))
        sch.junction(v2n(d1["1"].x, l1["1"].y))
        stub_gnd(sch, d1["2"], "D", 2.54)
        sch.wire_ortho(d2["2"], v2n(d2["2"].x, l1["1"].y))
        sch.junction(v2n(d2["2"].x, l1["1"].y))
        stub_label(sch, d2["1"], "+3V3", "U", 2.54)

        sch.wire(l1["2"], c1["1"])
        sch.wire(c1["2"], r5["1"])
        sch.wire_ortho(r3["1"], v2n(r3["1"].x, c1["2"].y))
        sch.junction(v2n(r3["1"].x, c1["2"].y))

        sch.wire_mm(r5["2"].x / 1e6, r5["2"].y / 1e6, 152.40, r5["2"].y / 1e6)
        sch.label_mm("VAUX1_I", 152.40, r5["2"].y / 1e6, angle_deg=0.0, size_mm=1.05)
        sch.wire_ortho(c6["1"], v2n(c6["1"].x, r5["2"].y))
        sch.junction(v2n(c6["1"].x, r5["2"].y))
        stub_gnd(sch, c6["2"], "D", 2.54)

        # --- Channel Q (`y = 104.14`) ---
        j2 = sch.place("PYNQSDR:SMA_50R", "J2", "Q_IN_50R", g(28), g(106.68), footprint="PYNQSDR:SMA_Perim_L", ref_off=(0, -11.2), val_off=(0, -7.8))
        stub_gnd(sch, j2["2"], "R", 2.54)

        d3 = sch.place("Device:D_Schottky", "D3", "1N5711", g(48.26), g(114.30), ori=SSO.SSO_270, footprint="PYNQSDR:D_DO35_Span3V", ref_off=(3.8, -1.8), val_off=(3.8, 1.8))
        d4 = sch.place("Device:D_Schottky", "D4", "1N5711", g(60.96), g(93.98), ori=SSO.SSO_270, footprint="PYNQSDR:D_DO35_Span3V", ref_off=(4.6, -1.8), val_off=(4.6, 1.8))
        l2 = sch.place("Device:L", "L2", "22uH", g(81.28), g(104.14), ori=SSO.SSO_90, footprint="PYNQSDR:L_Axial_Span3H", ref_off=(0, -4.2), val_off=(0, 4.2))
        c2 = sch.place("Device:C", "C2", "1.0uF_MKS2", g(101.60), g(104.14), ori=SSO.SSO_90, footprint="PYNQSDR:C_Film_Span2H", ref_off=(0, -4.8), val_off=(0, 4.8))
        r4 = sch.place("Device:R", "R4", "1.5k_1%", g(114.30), g(91.44), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span3V", ref_off=(4.8, -1.8), val_off=(4.8, 1.8))
        r6 = sch.place("Device:R", "R6", "820R", g(129.54), g(104.14), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span3H", ref_off=(0, -4.2), val_off=(0, 4.2))
        c7 = sch.place("Device:C", "C7", "1.0nF_C0G", g(144.78), g(114.30), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.8, -1.8), val_off=(4.8, 1.8))

        sch.wire_ortho(j2["1"], l2["1"])
        sch.wire_ortho(d3["1"], v2n(d3["1"].x, l2["1"].y))
        sch.junction(v2n(d3["1"].x, l2["1"].y))
        stub_gnd(sch, d3["2"], "D", 2.54)
        sch.wire_ortho(d4["2"], v2n(d4["2"].x, l2["1"].y))
        sch.junction(v2n(d4["2"].x, l2["1"].y))
        stub_label(sch, d4["1"], "+3V3", "U", 2.54)

        sch.wire(l2["2"], c2["1"])
        sch.wire(c2["2"], r6["1"])
        sch.wire_ortho(r4["2"], v2n(r4["2"].x, c2["2"].y))
        sch.junction(v2n(r4["2"].x, c2["2"].y))
        sch.wire(r3["2"], r4["1"])
        sch.wire_mm(r3["2"].x / 1e6, 76.20, 118.11, 76.20)
        sch.junction_mm(r3["2"].x / 1e6, 76.20)
        sch.label_mm("VBIAS_2V80", 118.11, 76.20, angle_deg=0.0, size_mm=1.05)

        sch.wire_mm(r6["2"].x / 1e6, r6["2"].y / 1e6, 152.40, r6["2"].y / 1e6)
        sch.label_mm("VAUX9_Q", 152.40, r6["2"].y / 1e6, angle_deg=0.0, size_mm=1.05)
        sch.wire_ortho(c7["1"], v2n(c7["1"].x, r6["2"].y))
        sch.junction(v2n(c7["1"].x, r6["2"].y))
        stub_gnd(sch, c7["2"], "D", 2.54)

        # --- Bias divider (`y = 136..165`): +2.80 V at the midpoint gives +1.65 V at A0/A1, because the
        # PYNQ-Z1 input dividers (2.32k + 1.00k to GND) load each channel with 3.32k ---
        fb1 = sch.place("Device:FerriteBead", "FB1", "600R@100M", g(45.72), g(135.89), ori=SSO.SSO_90, footprint="PYNQSDR:L_Axial_Span2H", ref_off=(0, -4.2), val_off=(0, 4.2))
        c3 = sch.place("Device:C", "C3", "100nF", g(60.96), g(154.94), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.8, -1.8), val_off=(4.8, 1.8))
        r1 = sch.place("Device:R", "R1", "390R_1%", g(81.28), g(139.70), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span3V", ref_off=(5.2, -1.8), val_off=(5.2, 1.8))
        r2 = sch.place("Device:R", "R2", "10k_1%", g(81.28), g(157.48), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span3V", ref_off=(5.2, -1.8), val_off=(5.2, 1.8))
        c4 = sch.place("Device:C_Polarized", "C4", "10uF", g(106.68), g(157.48), ori=SSO.SSO_0, footprint="PYNQSDR:CP_Radial_Span2V", ref_off=(5.2, -1.8), val_off=(5.2, 1.8))
        c5 = sch.place("Device:C", "C5", "100nF", g(127.00), g(157.48), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.8, -1.8), val_off=(4.8, 1.8))

        stub_label(sch, fb1["1"], "+3V3", "L", 5.08)
        sch.wire_ortho(fb1["2"], r1["1"], hv_first=True)
        sch.wire_ortho(c3["1"], v2n(c3["1"].x, fb1["2"].y))
        sch.junction(v2n(c3["1"].x, fb1["2"].y))
        stub_gnd(sch, c3["2"], "D", 2.54)

        sch.wire(r1["2"], r2["1"])
        mid_y = round(0.5 * (r1["2"].y + r2["1"].y) / 1e6, 4)
        sch.wire_mm(r1["2"].x / 1e6, mid_y, 137.16, mid_y)
        sch.junction_mm(r1["2"].x / 1e6, mid_y)
        sch.label_mm("VBIAS_2V80", 137.16, mid_y, angle_deg=0.0, size_mm=1.05)
        for cp in (c4, c5):
            sch.wire_mm(cp["1"].x / 1e6, cp["1"].y / 1e6, cp["1"].x / 1e6, mid_y)
            sch.junction_mm(cp["1"].x / 1e6, mid_y)
            stub_gnd(sch, cp["2"], "D", 2.54)
        stub_gnd(sch, r2["2"], "D", 2.54)

        # --- Right-Edge PLS Header `J3` <-> Standalone `Digilent PYNQ-Z1` (`U1`) ---
        j3 = sch.place("PYNQSDR:Header_PLS_4_L", "J3", "PLS_1x04", g(185.42), g(86.36), footprint="PYNQSDR:PLS_1x04_V", ref_off=(0, -13.6), val_off=(0, -10.2))
        u1 = sch.place("PYNQSDR:Digilent_PYNQ_Z1_XADC", "U1", "Digilent_PYNQ-Z1", g(246.38), g(86.36), exclude_board=True, ref_off=(0, -11.5), val_off=(0, 11.5))

        for pnum, net_name in (("1", "+3V3"), ("2", "VAUX1_I"), ("3", "VAUX9_Q")):
            stub_label(sch, j3[pnum], net_name, "L", 5.08)
            stub_label(sch, u1[pnum], net_name, "L", 5.08)
        stub_gnd(sch, j3["4"], "L", 5.08, with_pwr_flag=True)
        stub_gnd(sch, u1["4"], "L", 2.54)

        sch.finish()

        # --- FR4 Perfboard Layout (`SKV230`: `24 x 18` holes) ---
        brd.sync_from_schematic()
        pf = PerfboardPcbHelper(brd, board_code)

        pf.place_grid("J1", 1, 5, ref_dx=2.8, ref_dy=-4.8)
        pf.place_grid("J2", 1, 14, ref_dx=2.8, ref_dy=-4.8)
        pf.place_grid("J3", 24, 8, ref_dx=-2.6, ref_dy=-2.6)

        pf.place_grid("D1", 4, 3, ref_dx=-2.0, ref_dy=8.8)
        pf.place_grid("D2", 6, 3, ref_dx=2.2, ref_dy=-2.2)
        pf.place_grid("L1", 8, 5, ref_dx=3.8, ref_dy=-2.4)
        pf.place_grid("C1", 13, 5, ref_dx=2.5, ref_dy=-3.2, body_span=(0, -1, 2, 1))
        pf.place_grid("R3", 16, 4, ref_dx=0.0, ref_dy=-2.2)
        pf.place_grid("R5", 17, 5, ref_dx=3.8, ref_dy=-2.2)
        pf.place_grid("C6", 21, 5, ref_dx=2.2, ref_dy=2.5)

        pf.place_grid("D3", 4, 13, ref_dx=-2.0, ref_dy=8.8)
        pf.place_grid("D4", 6, 13, ref_dx=2.2, ref_dy=-2.2)
        pf.place_grid("L2", 8, 14, ref_dx=3.8, ref_dy=-2.4)
        pf.place_grid("C2", 13, 14, ref_dx=2.5, ref_dy=3.4, body_span=(0, -1, 2, 1))
        pf.place_grid("R4", 16, 11, ref_dx=2.2, ref_dy=3.8)
        pf.place_grid("R6", 17, 14, ref_dx=3.8, ref_dy=-2.2)
        pf.place_grid("C7", 21, 14, ref_dx=2.2, ref_dy=2.5)

        pf.place_grid("FB1", 18, 9, ref_dx=2.5, ref_dy=-2.3)
        pf.place_grid("C3", 20, 10, ref_dx=2.3, ref_dy=2.5)
        pf.place_grid("R1", 14, 7, ref_dx=-2.3, ref_dy=3.8)
        pf.place_grid("R2", 14, 12, ref_dx=-2.3, ref_dy=3.8)
        pf.place_grid("C4", 11, 9, ref_dx=0.0, ref_dy=-3.4, body_span=(-1, -1, 1, 3))
        pf.place_grid("C5", 8, 9, ref_dx=-2.3, ref_dy=2.5)

        pf.commit_and_index()
        pf.route_all_nets(
            priority_rf_nets=["VAUX1_I", "VAUX9_Q"],
            power_nets=["+3V3", "VBIAS_2V80"],
        )
        n_sig_vias, n_gnd_vias = pf.finish_with_gnd_pour_and_stitching()

        pure_pcb = pp.read_bytes()
        brd.place_mechanical(bench_fp, "H99", ox, oy)
        brd.board.save()
        render_bench_3d_png(pp, IMG_DIR / "pynq-sdr-p1-xadc-3d.png", rotate="-34,0,22", zoom=0.25, pivot_cm="4.3,0,0")

    pp.write_bytes(pure_pcb)
    verify_board_strict(sp, pp, fr4_origin=(ox, oy))
    export_outputs_local(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "pynq-sdr-p1-xadc-schematic.png",
        board_png_specs=[],  # wiring views are produced by wiring3d11
    )
    return {"name": stem, "board": board_code, "size_mm": (70, 50), "sig_vias": n_sig_vias, "gnd_vias": n_gnd_vias}


# ===========================================================================
# 2. `p1-ad9226` — 0.1-30 MHz Direct-Sampling HF SDR on `SKV232` (`70x90 mm`)
# ===========================================================================


def build_p1_ad9226() -> Dict:
    stem = "p1-ad9226"
    docs_base = "pynq-sdr-p1-ad9226"
    board_code = "SKV232"
    spec = plib.PERF_SPECS[board_code]
    ox, oy = spec["origin"]

    def hole(c: int, r: int) -> Tuple[float, float]:
        return (round(ox + (c - 1) * plib.PITCH, 4), round(oy + (r - 1) * plib.PITCH, 4))

    bench_fp = plib.make_bench_3d_fp(
        "p1_ad9226",
        board_code,
        [
            (hole(31, 9), "j4_pwr", 1, W_RED, 16.0),
            (hole(31, 10), "pmod_jb", 1, W_BLU, 18.0),
            (hole(31, 11), "pmod_ja", 1, W_CYN, 19.5),
            (hole(31, 12), "pmod_ja", 2, W_ORG, 17.5),
            (hole(31, 13), "pmod_ja", 3, W_YEL, 16.5),
            (hole(31, 14), "pmod_ja", 4, W_GRN, 15.5),
            (hole(31, 15), "ck_high", 1, W_PUR, 18.0),
            (hole(31, 16), "ck_high", 2, W_PUR, 16.5),
            (hole(31, 17), "pmod_jb", 3, W_BLK, 14.0),
        ],
    )

    proj_dir = THIS_DIR / "p1-ad9226"
    with open_project_pair(proj_dir, stem, CUSTOM_SYMS, CUSTOM_FPS, min_clearance_mm=0.20, min_track_width_mm=0.20) as (
        _kicad,
        sch,
        brd,
        sp,
        pp,
    ):
        sch.section_box(10, 18, 228, 178, "Макетна плата FR4 SKV232 (70x90 мм, 31x26): ФНЧ 30 МГц, балун FT37-43, AD9226, LT3042 (NPN476) та Si5351A")
        sch.section_box(231, 34, 289, 142, "Штатна плата Digilent PYNQ-Z1")

        # --- RF Input + 7th-Order 30 MHz Chebyshev LPF + FT37-43 Balun + AD9226 (`y = 53.34`) ---
        j1 = sch.place("PYNQSDR:SMA_50R", "J1", "RF_ANT_50R", g(17.78), g(55.88), footprint="PYNQSDR:SMA_Perim_L", ref_off=(0, -11.2), val_off=(0, -7.8))
        stub_gnd(sch, j1["2"], "R", 2.54)

        d1 = sch.place("Device:D_Schottky", "D1", "1N5711", g(33.02), g(63.50), ori=SSO.SSO_270, footprint="PYNQSDR:D_DO35_Span2V", ref_off=(2.8, -1.8), val_off=(2.8, 1.8))
        d2 = sch.place("Device:D_Schottky", "D2", "1N5711", g(45.72), g(63.50), ori=SSO.SSO_90, footprint="PYNQSDR:D_DO35_Span2V", ref_off=(2.8, -1.8), val_off=(2.8, 1.8))

        c1 = sch.place("Device:C", "C1", "100pF_C0G", g(58.42), g(66.04), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(3.2, -1.8), val_off=(3.2, 1.8))
        l1 = sch.place("Device:L", "L1", "360nH_T37-6", g(71.12), g(53.34), ori=SSO.SSO_90, footprint="PYNQSDR:L_Toroid_T37_6_H", ref_off=(0, -4.2), val_off=(0, 4.2))
        c2 = sch.place("Device:C", "C2", "180pF_C0G", g(83.82), g(66.04), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(3.2, -1.8), val_off=(3.2, 1.8))
        l2 = sch.place("Device:L", "L2", "430nH_T37-6", g(96.52), g(53.34), ori=SSO.SSO_90, footprint="PYNQSDR:L_Toroid_T37_6_H", ref_off=(0, -4.2), val_off=(0, 4.2))
        c3 = sch.place("Device:C", "C3", "180pF_C0G", g(109.22), g(66.04), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(3.2, -1.8), val_off=(3.2, 1.8))
        l3 = sch.place("Device:L", "L3", "360nH_T37-6", g(121.92), g(53.34), ori=SSO.SSO_90, footprint="PYNQSDR:L_Toroid_T37_6_H", ref_off=(0, -4.2), val_off=(0, 4.2))
        c4 = sch.place("Device:C", "C4", "100pF_C0G", g(134.62), g(66.04), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(3.2, -1.8), val_off=(3.2, 1.8))

        t1 = sch.place("PYNQSDR:Balun_FT37_43", "T1", "FT37-43_1:1", g(160.02), g(55.88), footprint="PYNQSDR:Balun_FT37_43_4Pin", ref_off=(0, -8.2), val_off=(0, 8.2))
        u2 = sch.place("PYNQSDR:AD9226_Module", "U2", "AD9226_65MSPS", g(198.12), g(58.42), footprint="PYNQSDR:Module_AD9226_9Pin", ref_off=(0, -15.5), val_off=(0, 15.5))

        sch.wire_ortho(j1["1"], l1["1"])
        # Anti-parallel 1N5711 input limiter (`D1`: K=RF_IN, A=GND; `D2`: A=RF_IN, K=GND)
        sch.wire_ortho(d1["1"], v2n(d1["1"].x, l1["1"].y))
        sch.junction(v2n(d1["1"].x, l1["1"].y))
        stub_gnd(sch, d1["2"], "D", 2.54)
        sch.wire_ortho(d2["2"], v2n(d2["2"].x, l1["1"].y))
        sch.junction(v2n(d2["2"].x, l1["1"].y))
        stub_gnd(sch, d2["1"], "D", 2.54)

        sch.wire_ortho(c1["1"], v2n(c1["1"].x, l1["1"].y))
        sch.junction(v2n(c1["1"].x, l1["1"].y))
        stub_gnd(sch, c1["2"], "D", 2.54)

        sch.wire(l1["2"], l2["1"])
        sch.wire_ortho(c2["1"], v2n(c2["1"].x, l1["2"].y))
        sch.junction(v2n(c2["1"].x, l1["2"].y))
        stub_gnd(sch, c2["2"], "D", 2.54)

        sch.wire(l2["2"], l3["1"])
        sch.wire_ortho(c3["1"], v2n(c3["1"].x, l2["2"].y))
        sch.junction(v2n(c3["1"].x, l2["2"].y))
        stub_gnd(sch, c3["2"], "D", 2.54)

        sch.wire_ortho(l3["2"], t1["1"])
        sch.wire_ortho(c4["1"], v2n(c4["1"].x, l3["2"].y))
        sch.junction(v2n(c4["1"].x, l3["2"].y))
        stub_gnd(sch, c4["2"], "D", 2.54)

        stub_gnd(sch, t1["2"], "D", 2.54)
        stub_gnd(sch, t1["3"], "D", 2.54)
        # Enter `RFIN` from the left: a vertical at the module pin column would touch the +3V3 pin above it
        sch.wire_mm(t1["4"].x / 1e6, t1["4"].y / 1e6, 171.45, t1["4"].y / 1e6)
        sch.wire_mm(171.45, t1["4"].y / 1e6, 171.45, u2["3"].y / 1e6)
        sch.wire_mm(171.45, u2["3"].y / 1e6, u2["3"].x / 1e6, u2["3"].y / 1e6)

        stub_label(sch, u2["1"], "+5V_ANA", "L", 3.81)
        stub_label(sch, u2["2"], "+3V3", "L", 3.81)
        stub_label(sch, u2["4"], "ADC_CLK", "L", 3.81)
        stub_gnd(sch, u2["5"], "D", 2.54)
        stub_label(sch, u2["6"], "JB_D7_0", "R", 3.81)
        stub_label(sch, u2["7"], "JA_D11_8", "R", 3.81)
        stub_label(sch, u2["8"], "JA7_OTR", "R", 3.81)
        stub_gnd(sch, u2["9"], "R", 2.54)

        # --- Ultra-Low-Noise +5.0 V Analog LDO (`LT3042` on `NPN476`, `y = 127.0`) ---
        j2 = sch.place("PYNQSDR:Term_KF301_2P", "J2", "+6V_EXT", g(22.86), g(124.46), footprint="PYNQSDR:KF301_2Pin_V", ref_off=(0, -11.2), val_off=(0, -7.8))
        stub_gnd(sch, j2["2"], "D", 2.54)
        fb1 = sch.place("Device:FerriteBead", "FB1", "600R@100M", g(44.45), g(121.92), ori=SSO.SSO_90, footprint="PYNQSDR:L_Axial_Span2H", ref_off=(0, -4.2), val_off=(0, 4.2))
        c5 = sch.place("Device:C_Polarized", "C5", "10uF", g(57.15), g(134.62), ori=SSO.SSO_0, footprint="PYNQSDR:CP_Radial_Span2V", ref_off=(-4.8, -1.8), val_off=(-4.8, 1.8))
        u4 = sch.place("PYNQSDR:LT3042_NPN476", "U4", "LT3042_NPN476", g(81.28), g(127.00), footprint="PYNQSDR:Adapter_NPN476_LT3042", ref_off=(0, -10.5), val_off=(0, 10.5))
        r1 = sch.place("Device:R", "R1", "49.9k_0.1%", g(68.58), g(152.40), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span2V", ref_off=(-4.4, -1.8), val_off=(-4.4, 1.8))
        c6 = sch.place("Device:C", "C6", "470nF_X7R", g(83.82), g(152.40), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.4, -1.8), val_off=(4.4, 1.8))
        c7 = sch.place("Device:C_Polarized", "C7", "10uF", g(100.33), g(132.08), ori=SSO.SSO_0, footprint="PYNQSDR:CP_Radial_Span2V", ref_off=(4.5, -1.8), val_off=(4.5, 1.8))
        c8 = sch.place("Device:C", "C8", "100nF", g(113.03), g(132.08), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.5, -1.8), val_off=(4.5, 1.8))
        c9 = sch.place("Device:C", "C9", "100nF", g(119.38), g(157.48), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.8, -1.8), val_off=(4.8, 1.8))

        sch.wire_ortho(j2["1"], fb1["1"])
        sch.wire_ortho(fb1["2"], u4["1"])
        sch.wire_ortho(u4["2"], v2n(u4["1"].x - 2540000, u4["1"].y))
        sch.junction(v2n(u4["1"].x - 2540000, u4["1"].y))
        sch.wire_ortho(c5["1"], v2n(c5["1"].x, fb1["2"].y))
        sch.junction(v2n(c5["1"].x, fb1["2"].y))
        stub_gnd(sch, c5["2"], "D", 2.54)
        # PWR_FLAG on filtered input feeding `LT3042.IN` (`power_in`)
        p_f5 = sch.pwr_flag(fb1["2"].x / 1e6, fb1["2"].y / 1e6 - 5.08)
        sch.wire(p_f5, fb1["2"])
        sch.junction(fb1["2"])

        y_set = r1["1"].y - 5080000
        sch.wire(u4["3"], v2n(u4["3"].x, y_set))
        sch.wire(v2n(r1["1"].x, y_set), v2n(c6["1"].x, y_set))
        sch.junction(v2n(u4["3"].x, y_set))
        sch.wire(r1["1"], v2n(r1["1"].x, y_set))
        sch.wire(c6["1"], v2n(c6["1"].x, y_set))
        stub_gnd(sch, r1["2"], "D", 2.54)
        stub_gnd(sch, c6["2"], "D", 2.54)

        sch.wire_mm(u4["4"].x / 1e6, u4["4"].y / 1e6, 115.57, u4["4"].y / 1e6)
        sch.label_mm("+5V_ANA", 115.57, u4["4"].y / 1e6, angle_deg=0.0, size_mm=1.05)
        for cp in (c7, c8):
            sch.wire_ortho(cp["1"], v2n(cp["1"].x, u4["4"].y))
            sch.junction(v2n(cp["1"].x, u4["4"].y))
            stub_gnd(sch, cp["2"], "D", 2.54)
        stub_gnd(sch, u4["5"], "R", 2.54)

        stub_label(sch, c9["1"], "+3V3", "L", 5.08)
        stub_gnd(sch, c9["2"], "D", 2.54)

        # --- Si5351A Clock Synthesizer + ODDR Clock Return (`y = 127..157`) ---
        u3 = sch.place("PYNQSDR:Si5351A_Breakout", "U3", "Si5351A_211001", g(158.75), g(127.00), footprint="PYNQSDR:Module_Si5351A_5Pin", ref_off=(0, -13.0), val_off=(0, 13.0))
        c10 = sch.place("Device:C", "C10", "100nF", g(142.24), g(157.48), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.8, -1.8), val_off=(4.8, 1.8))
        r2 = sch.place("Device:R", "R2", "33R", g(181.61), g(124.46), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -4.2), val_off=(0, 4.2))
        r3 = sch.place("Device:R", "R3", "33R", g(181.61), g(149.86), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -4.2), val_off=(0, 4.2))

        stub_label(sch, u3["1"], "+3V3", "L", 5.08)
        stub_label(sch, u3["2"], "CK_SCL", "L", 5.08)
        stub_label(sch, u3["3"], "CK_SDA", "L", 5.08)
        stub_gnd(sch, u3["4"], "L", 2.54)
        sch.wire_ortho(u3["5"], r2["1"])
        stub_label(sch, r2["2"], "JA4_MRCC", "R", 5.08)

        stub_label(sch, c10["1"], "+3V3", "L", 5.08)
        stub_gnd(sch, c10["2"], "D", 2.54)

        stub_label(sch, r3["1"], "ADC_CLK", "L", 5.08)
        stub_label(sch, r3["2"], "JA6_ODDR", "R", 5.08)

        # --- Right-Edge PLS Header `J3` <-> Standalone `Digilent PYNQ-Z1` (`U1`) ---
        j3 = sch.place("PYNQSDR:Header_PLS_9_L", "J3", "PLS_1x09", g(218.44), g(111.76), footprint="PYNQSDR:PLS_1x09_V", ref_off=(0, -15.5), val_off=(0, 15.5))
        u1 = sch.place("PYNQSDR:Digilent_PYNQ_Z1_AD9226", "U1", "Digilent_PYNQ-Z1", g(264.16), g(91.44), exclude_board=True, ref_off=(0, -15.5), val_off=(0, 15.5))

        hdr_nets = [
            ("1", "+3V3"),
            ("2", "JB_D7_0"),
            ("3", "JA_D11_8"),
            ("4", "JA7_OTR"),
            ("5", "JA6_ODDR"),
            ("6", "JA4_MRCC"),
            ("7", "CK_SCL"),
            ("8", "CK_SDA"),
        ]
        for pnum, nname in hdr_nets:
            stub_label(sch, j3[pnum], nname, "L", 6.35 if pnum == "1" else 5.08, with_pwr_flag=(pnum == "1"))
            stub_label(sch, u1[pnum], nname, "L", 5.08)
        stub_gnd(sch, j3["9"], "L", 5.08, with_pwr_flag=True)
        stub_gnd(sch, u1["9"], "L", 2.54)

        sch.finish()

        # --- FR4 Perfboard Layout (`SKV232`: `31 x 26` holes) ---
        brd.sync_from_schematic()
        pf = PerfboardPcbHelper(brd, board_code)

        pf.place_grid("J1", 1, 7, ref_dx=2.8, ref_dy=-4.8)
        pf.place_grid("J2", 1, 21, ref_dx=2.8, ref_dy=-4.2)
        pf.place_grid("J3", 31, 9, ref_dx=-2.6, ref_dy=-2.6)

        pf.place_grid("D1", 4, 8, ref_dx=0.0, ref_dy=7.2)
        pf.place_grid("D2", 4, 4, ref_dx=0.0, ref_dy=-2.2)
        pf.place_grid("C1", 6, 8, ref_dx=0.0, ref_dy=7.2)
        pf.place_grid("L1", 7, 7, ref_dx=3.8, ref_dy=-6.2, body_span=(0, -2, 3, 2))
        pf.place_grid("C2", 11, 8, ref_dx=0.0, ref_dy=7.2)
        pf.place_grid("L2", 12, 7, ref_dx=3.8, ref_dy=-6.2, body_span=(0, -2, 3, 2))
        pf.place_grid("C3", 16, 8, ref_dx=0.0, ref_dy=7.2)
        pf.place_grid("L3", 17, 7, ref_dx=3.8, ref_dy=-6.2, body_span=(0, -2, 3, 2))
        pf.place_grid("C4", 20, 8, ref_dx=0.0, ref_dy=7.2)

        pf.place_grid("T1", 16, 13, ref_dx=3.8, ref_dy=-3.8, body_span=(0, -1, 3, 3))
        pf.place_grid("U2", 23, 5, ref_dx=6.3, ref_dy=-3.2, body_span=(-1, -1, 6, 8))
        pf.place_grid("C8", 21, 3, ref_dx=-2.2, ref_dy=2.5)
        pf.place_grid("C9", 21, 15, ref_dx=-2.2, ref_dy=2.5)

        pf.place_grid("FB1", 3, 21, ref_dx=2.5, ref_dy=-2.8)
        pf.place_grid("C5", 5, 22, ref_dx=-3.4, ref_dy=2.5, body_span=(-1, 0, 1, 2))
        pf.place_grid("U4", 8, 18, ref_dx=3.8, ref_dy=-3.0, body_span=(-1, -1, 4, 4))
        pf.place_grid("R1", 7, 23, ref_dx=-2.4, ref_dy=2.5)
        pf.place_grid("C6", 10, 23, ref_dx=2.4, ref_dy=2.5)
        pf.place_grid("C7", 13, 19, ref_dx=3.6, ref_dy=2.5, body_span=(-1, 0, 1, 2))

        pf.place_grid("U3", 18, 19, ref_dx=3.8, ref_dy=-3.0, body_span=(-1, -1, 4, 4))
        pf.place_grid("C10", 16, 19, ref_dx=-2.2, ref_dy=2.5)
        pf.place_grid("R2", 23, 20, ref_dx=2.5, ref_dy=-2.3)
        pf.place_grid("R3", 25, 15, ref_dx=2.5, ref_dy=-2.3)

        pf.commit_and_index()
        pf.route_all_nets(
            priority_rf_nets=[],
            priority_clk_nets=["ADC_CLK", "JA6_ODDR", "JA4_MRCC"],
            power_nets=["+5V_ANA", "+3V3"],
        )
        n_sig_vias, n_gnd_vias = pf.finish_with_gnd_pour_and_stitching()

        pure_pcb = pp.read_bytes()
        brd.place_mechanical(bench_fp, "H99", ox, oy)
        brd.board.save()
        render_bench_3d_png(pp, IMG_DIR / "pynq-sdr-p1-ad9226-3d.png", rotate="-34,0,22", zoom=0.29, pivot_cm="4.4,0,0")

    pp.write_bytes(pure_pcb)
    verify_board_strict(sp, pp, fr4_origin=(ox, oy))
    export_outputs_local(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "pynq-sdr-p1-ad9226-schematic.png",
        board_png_specs=[],
    )
    return {"name": stem, "board": board_code, "size_mm": (90, 70), "sig_vias": n_sig_vias, "gnd_vias": n_gnd_vias}


# ===========================================================================
# 3. `p2-vna-tx` — HF TX Exciter & 50R Bridge VNA on `SKV173` (`80x120 mm`)
# ===========================================================================


def build_p2_vna_tx() -> Dict:
    stem = "p2-vna-tx"
    docs_base = "pynq-sdr-p2-vna-tx"
    board_code = "SKV173"
    spec = plib.PERF_SPECS[board_code]
    ox, oy = spec["origin"]

    def hole(c: int, r: int) -> Tuple[float, float]:
        return (round(ox + (c - 1) * plib.PITCH, 4), round(oy + (r - 1) * plib.PITCH, 4))

    bench_fp = plib.make_bench_3d_fp(
        "p2_vna_tx",
        board_code,
        [
            (hole(42, 6), "j4_pwr", 1, W_RED, 16.0),
            (hole(42, 7), "pmod_jb", 1, W_BLU, 18.0),
            (hole(42, 8), "pmod_ja", 1, W_CYN, 19.5),
            (hole(42, 9), "pmod_ja", 2, W_ORG, 17.0),
            (hole(42, 10), "pmod_ja", 3, W_YEL, 16.0),
            (hole(42, 11), "pmod_jb", 3, W_BLK, 13.5),
            (hole(42, 18), "pmod_ja", 4, W_GRN, 17.0),
            (hole(42, 19), "ck_low", 1, W_BLU, 19.0),
            (hole(42, 20), "ck_high", 1, W_YEL, 18.0),
            (hole(42, 21), "ck_high", 2, W_PUR, 16.5),
            (hole(42, 22), "ck_high", 3, W_PUR, 15.5),
            (hole(42, 23), "ck_low", 3, W_BLK, 13.5),
        ],
    )

    proj_dir = THIS_DIR / "p2-vna-tx"
    with open_project_pair(proj_dir, stem, CUSTOM_SYMS, CUSTOM_FPS, min_clearance_mm=0.20, min_track_width_mm=0.20) as (
        _kicad,
        sch,
        brd,
        sp,
        pp,
    ):
        sch.section_box(10, 16, 223, 182, "Макетна плата FR4 SKV173 (80x120 мм, 42x30): ЦАП AD9708, ФНЧ 30 МГц, міст КСХ 49,9 Ом та АЦП AD9226")
        sch.section_box(227, 30, 288, 154, "Штатна плата Digilent PYNQ-Z1")

        # --- TX Chain (top row `y = 38.10`, flowing right-to-left from `AD9708` to `Bridge` & `PORT2`) ---
        j2 = sch.place("PYNQSDR:SMA_50R", "J2", "PORT2_TX_TAP", g(20.32), g(40.64), footprint="PYNQSDR:SMA_Perim_L", ref_off=(0, -11.2), val_off=(0, -7.8))
        stub_gnd(sch, j2["2"], "R", 2.54)
        r1 = sch.place("Device:R", "R1", "49.9R_0.1%", g(38.10), g(38.10), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -4.0), val_off=(0, 4.0))

        c4 = sch.place("Device:C", "C4", "100pF_C0G", g(53.34), g(50.80), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(3.6, -1.8), val_off=(3.6, 1.8))
        l3 = sch.place("Device:L", "L3", "360nH_T37-6", g(67.31), g(38.10), ori=SSO.SSO_90, footprint="PYNQSDR:L_Toroid_T37_6_H", ref_off=(0, -4.0), val_off=(0, 4.0))
        c3 = sch.place("Device:C", "C3", "180pF_C0G", g(81.28), g(50.80), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(3.6, -1.8), val_off=(3.6, 1.8))
        l2 = sch.place("Device:L", "L2", "430nH_T37-6", g(95.25), g(38.10), ori=SSO.SSO_90, footprint="PYNQSDR:L_Toroid_T37_6_H", ref_off=(0, -4.0), val_off=(0, 4.0))
        c2 = sch.place("Device:C", "C2", "180pF_C0G", g(109.22), g(50.80), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(3.6, -1.8), val_off=(3.6, 1.8))
        l1 = sch.place("Device:L", "L1", "360nH_T37-6", g(123.19), g(38.10), ori=SSO.SSO_90, footprint="PYNQSDR:L_Toroid_T37_6_H", ref_off=(0, -4.0), val_off=(0, 4.0))
        c1 = sch.place("Device:C", "C1", "100pF_C0G", g(137.16), g(50.80), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(3.6, -1.8), val_off=(3.6, 1.8))

        u2 = sch.place("PYNQSDR:AD9708_Module", "U2", "AD9708_125MSPS", g(165.10), g(40.64), footprint="PYNQSDR:Module_AD9708_5Pin", ref_off=(0, -13.0), val_off=(0, 13.0))
        r7 = sch.place("Device:R", "R7", "33R", g(196.85), g(43.18), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -4.0), val_off=(0, 4.0))

        sch.wire_ortho(j2["1"], r1["1"])
        sch.wire(r1["2"], l3["1"])
        sch.wire_ortho(c4["1"], v2n(c4["1"].x, l3["1"].y))
        sch.junction(v2n(c4["1"].x, l3["1"].y))
        stub_gnd(sch, c4["2"], "D", 2.54)

        sch.wire(l3["2"], l2["1"])
        sch.wire_ortho(c3["1"], v2n(c3["1"].x, l3["2"].y))
        sch.junction(v2n(c3["1"].x, l3["2"].y))
        stub_gnd(sch, c3["2"], "D", 2.54)

        sch.wire(l2["2"], l1["1"])
        sch.wire_ortho(c2["1"], v2n(c2["1"].x, l2["2"].y))
        sch.junction(v2n(c2["1"].x, l2["2"].y))
        stub_gnd(sch, c2["2"], "D", 2.54)

        sch.wire_ortho(l1["2"], u2["5"])
        sch.wire_ortho(c1["1"], v2n(c1["1"].x, l1["2"].y))
        sch.junction(v2n(c1["1"].x, l1["2"].y))
        stub_gnd(sch, c1["2"], "D", 2.54)

        stub_label(sch, u2["1"], "+5V_DAC", "R", 5.08)
        stub_label(sch, u2["2"], "CK_IO7_0", "R", 5.08)
        sch.wire_ortho(u2["3"], r7["1"])
        stub_label(sch, r7["2"], "IO8_DAC_CLK", "R", 5.08)
        stub_gnd(sch, u2["4"], "R", 2.54)

        # --- 49.9R 0.1% Wheatstone Return-Loss Bridge + Balun + AD9226 (`y = 86..106`) ---
        j1 = sch.place("PYNQSDR:SMA_50R", "J1", "PORT1_DUT_S11", g(20.32), g(91.44), footprint="PYNQSDR:SMA_Perim_L", ref_off=(0, -11.2), val_off=(0, -7.8))
        stub_gnd(sch, j1["2"], "R", 2.54)
        d1 = sch.place("Device:D_Schottky", "D1", "1N5711", g(35.56), g(101.60), ori=SSO.SSO_270, footprint="PYNQSDR:D_DO35_Span2V", ref_off=(2.8, -1.8), val_off=(2.8, 1.8))
        d2 = sch.place("Device:D_Schottky", "D2", "1N5711", g(50.80), g(101.60), ori=SSO.SSO_90, footprint="PYNQSDR:D_DO35_Span2V", ref_off=(3.2, -1.8), val_off=(3.2, 1.8))

        r2 = sch.place("Device:R", "R2", "49.9R_0.1%", g(63.50), g(76.20), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span3V", ref_off=(-4.8, -1.8), val_off=(-4.8, 1.8))
        r3 = sch.place("Device:R", "R3", "49.9R_0.1%", g(83.82), g(76.20), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span3V", ref_off=(4.8, -1.8), val_off=(4.8, 1.8))
        r4 = sch.place("Device:R", "R4", "49.9R_0.1%", g(83.82), g(104.14), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span2V", ref_off=(4.8, -1.8), val_off=(4.8, 1.8))
        t1 = sch.place("PYNQSDR:Balun_FT37_43", "T1", "FT37-43_1:1", g(109.22), g(91.44), footprint="PYNQSDR:Balun_FT37_43_4Pin", ref_off=(0, -8.2), val_off=(0, 8.2))
        u3 = sch.place("PYNQSDR:AD9226_Module", "U3", "AD9226_65MSPS", g(170.18), g(93.98), footprint="PYNQSDR:Module_AD9226_9Pin", ref_off=(0, -15.5), val_off=(0, 15.5))
        r6 = sch.place("Device:R", "R6", "33R", g(147.32), g(99.06), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -3.6), val_off=(0, 3.6))

        # Connect TX_FILT (`r1["2"]` node at `x=48.26, y=38.10`) down into bridge top (`r2["1"]` & `r3["1"]`)
        sch.wire_mm(48.26, 38.10, 48.26, r2["1"].y / 1e6)
        sch.junction_mm(48.26, 38.10)
        sch.wire_mm(48.26, r2["1"].y / 1e6, r3["1"].x / 1e6, r3["1"].y / 1e6)
        sch.junction(r2["1"])

        # DUT arm (`J1` + `D1/D2` + `R2.2` + `T1.1`)
        sch.wire_ortho(j1["1"], t1["1"])
        sch.wire_ortho(d1["1"], v2n(d1["1"].x, t1["1"].y))
        sch.junction(v2n(d1["1"].x, t1["1"].y))
        stub_gnd(sch, d1["2"], "D", 2.54)
        sch.wire_ortho(d2["2"], v2n(d2["2"].x, t1["1"].y))
        sch.junction(v2n(d2["2"].x, t1["1"].y))
        stub_gnd(sch, d2["1"], "D", 2.54)
        sch.wire_ortho(r2["2"], v2n(r2["2"].x, t1["1"].y))
        sch.junction(v2n(r2["2"].x, t1["1"].y))

        # Reference arm (`R3.2` + `R4.1` + `T1.2`)
        sch.wire(r3["2"], r4["1"])
        sch.wire_ortho(t1["2"], v2n(r3["2"].x, t1["2"].y))
        sch.junction(v2n(r3["2"].x, t1["2"].y))
        stub_gnd(sch, r4["2"], "D", 2.54)

        stub_gnd(sch, t1["3"], "R", 2.54)
        # Enter `RFIN` from the left: a vertical at the module pin column would touch the +3V3 pin above it
        sch.wire_mm(t1["4"].x / 1e6, t1["4"].y / 1e6, 127.00, t1["4"].y / 1e6)
        sch.wire_mm(127.00, t1["4"].y / 1e6, 127.00, u3["3"].y / 1e6)
        sch.wire_mm(127.00, u3["3"].y / 1e6, u3["3"].x / 1e6, u3["3"].y / 1e6)

        stub_label(sch, u3["1"], "+5V_ADC", "L", 5.08)
        stub_label(sch, u3["2"], "+3V3", "L", 5.08)
        sch.wire(u3["4"], r6["2"])
        stub_label(sch, r6["1"], "JA6_ADC_CLK", "L", 3.81)
        stub_gnd(sch, u3["5"], "D", 2.54)
        stub_label(sch, u3["6"], "JB_D7_0", "R", 5.08)
        stub_label(sch, u3["7"], "JA_D11_8", "R", 5.08)
        stub_label(sch, u3["8"], "JA7_OTR", "R", 5.08)
        stub_gnd(sch, u3["9"], "R", 2.54)

        # --- Dual Ferrite-Isolated LT3042 LDO Power + Si5351A (`y = 142..167`) ---
        j3 = sch.place("PYNQSDR:Term_KF301_2P", "J3", "+6V_EXT", g(20.32), g(139.70), footprint="PYNQSDR:KF301_2Pin_V", ref_off=(0, -11.2), val_off=(0, -7.8))
        stub_gnd(sch, j3["2"], "D", 2.54)
        fb1 = sch.place("Device:FerriteBead", "FB1", "600R@100M", g(40.64), g(137.16), ori=SSO.SSO_90, footprint="PYNQSDR:L_Axial_Span2H", ref_off=(0, -4.0), val_off=(0, 4.2))
        c5 = sch.place("Device:C_Polarized", "C5", "10uF", g(50.80), g(147.32), ori=SSO.SSO_0, footprint="PYNQSDR:CP_Radial_Span2V", ref_off=(-4.8, -1.8), val_off=(-4.8, 1.8))
        u4 = sch.place("PYNQSDR:LT3042_NPN476", "U4", "LT3042_NPN476", g(71.12), g(142.24), footprint="PYNQSDR:Adapter_NPN476_LT3042", ref_off=(0, -10.5), val_off=(0, 10.5))
        r5 = sch.place("Device:R", "R5", "49.9k_0.1%", g(58.42), g(165.10), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span2V", ref_off=(-4.4, -1.8), val_off=(-4.4, 1.8))
        c6 = sch.place("Device:C", "C6", "470nF_X7R", g(73.66), g(165.10), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.4, -1.8), val_off=(4.4, 1.8))

        fb2 = sch.place("Device:FerriteBead", "FB2", "600R@100M", g(102.87), g(134.62), ori=SSO.SSO_90, footprint="PYNQSDR:L_Axial_Span2H", ref_off=(0, -4.0), val_off=(1.5, 4.2))
        c7 = sch.place("Device:C_Polarized", "C7", "10uF", g(116.84), g(144.78), ori=SSO.SSO_0, footprint="PYNQSDR:CP_Radial_Span2V", ref_off=(4.6, -1.8), val_off=(4.6, 1.8))
        fb3 = sch.place("Device:FerriteBead", "FB3", "600R@100M", g(102.87), g(157.48), ori=SSO.SSO_90, footprint="PYNQSDR:L_Axial_Span2H", ref_off=(0, -4.0), val_off=(1.5, 4.2))
        c8 = sch.place("Device:C_Polarized", "C8", "10uF", g(116.84), g(165.10), ori=SSO.SSO_0, footprint="PYNQSDR:CP_Radial_Span2V", ref_off=(4.6, -1.8), val_off=(4.6, 1.8))

        sch.wire_ortho(j3["1"], fb1["1"])
        sch.wire_ortho(fb1["2"], u4["1"])
        sch.wire_ortho(u4["2"], v2n(u4["1"].x - 2540000, u4["1"].y))
        sch.junction(v2n(u4["1"].x - 2540000, u4["1"].y))
        sch.wire_ortho(c5["1"], v2n(c5["1"].x, fb1["2"].y))
        sch.junction(v2n(c5["1"].x, fb1["2"].y))
        stub_gnd(sch, c5["2"], "D", 2.54)
        p_f5 = sch.pwr_flag(fb1["2"].x / 1e6, fb1["2"].y / 1e6 - 5.08)
        sch.wire(p_f5, fb1["2"])
        sch.junction(fb1["2"])

        y_set = r5["1"].y - 5080000
        sch.wire(u4["3"], v2n(u4["3"].x, y_set))
        sch.wire(v2n(r5["1"].x, y_set), v2n(c6["1"].x, y_set))
        sch.junction(v2n(u4["3"].x, y_set))
        sch.wire(r5["1"], v2n(r5["1"].x, y_set))
        sch.wire(c6["1"], v2n(c6["1"].x, y_set))
        stub_gnd(sch, r5["2"], "D", 2.54)
        stub_gnd(sch, c6["2"], "D", 2.54)
        stub_gnd(sch, u4["5"], "R", 2.54)

        sch.wire_mm(u4["4"].x / 1e6, u4["4"].y / 1e6, 88.90, u4["4"].y / 1e6)
        sch.wire_ortho(v2(88.90, u4["4"].y / 1e6), fb2["1"], hv_first=False)
        sch.wire_ortho(v2(88.90, u4["4"].y / 1e6), fb3["1"], hv_first=False)
        sch.junction_mm(88.90, u4["4"].y / 1e6)

        sch.wire_mm(fb2["2"].x / 1e6, fb2["2"].y / 1e6, 123.19, fb2["2"].y / 1e6)
        sch.label_mm("+5V_DAC", 123.19, fb2["2"].y / 1e6, angle_deg=0.0, size_mm=1.05)
        sch.wire_ortho(c7["1"], v2n(c7["1"].x, fb2["2"].y))
        sch.junction(v2n(c7["1"].x, fb2["2"].y))
        stub_gnd(sch, c7["2"], "D", 2.54)
        p_fdac = sch.pwr_flag(fb2["2"].x / 1e6, fb2["2"].y / 1e6 - 5.08)
        sch.wire(p_fdac, fb2["2"])
        sch.junction(fb2["2"])

        sch.wire_mm(fb3["2"].x / 1e6, fb3["2"].y / 1e6, 123.19, fb3["2"].y / 1e6)
        sch.label_mm("+5V_ADC", 123.19, fb3["2"].y / 1e6, angle_deg=0.0, size_mm=1.05)
        sch.wire_ortho(c8["1"], v2n(c8["1"].x, fb3["2"].y))
        sch.junction(v2n(c8["1"].x, fb3["2"].y))
        stub_gnd(sch, c8["2"], "D", 2.54)
        p_fadc = sch.pwr_flag(fb3["2"].x / 1e6, fb3["2"].y / 1e6 - 5.08)
        sch.wire(p_fadc, fb3["2"])
        sch.junction(fb3["2"])

        u5 = sch.place("PYNQSDR:Si5351A_Breakout", "U5", "Si5351A_211001", g(161.29), g(147.32), footprint="PYNQSDR:Module_Si5351A_5Pin", ref_off=(0, -13.0), val_off=(0, 13.0))
        c9 = sch.place("Device:C", "C9", "100nF", g(137.16), g(165.10), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(3.6, -1.8), val_off=(3.6, 1.8))
        r8 = sch.place("Device:R", "R8", "33R", g(184.15), g(144.78), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -4.0), val_off=(0, 4.0))

        stub_label(sch, u5["1"], "+3V3", "L", 5.08)
        stub_label(sch, u5["2"], "CK_SCL", "L", 5.08)
        stub_label(sch, u5["3"], "CK_SDA", "L", 5.08)
        stub_gnd(sch, u5["4"], "L", 2.54)
        sch.wire_ortho(u5["5"], r8["1"])
        stub_label(sch, r8["2"], "JA4_MRCC", "R", 5.08)

        stub_label(sch, c9["1"], "+3V3", "L", 5.08)
        stub_gnd(sch, c9["2"], "D", 2.54)

        # --- Dual Right-Edge PLS Headers `J4, J5` <-> Standalone `Digilent PYNQ-Z1` (`U1`) ---
        j4 = sch.place("PYNQSDR:Header_PLS_6_L", "J4", "PLS_1x06_RX", g(212.09), g(73.66), footprint="PYNQSDR:PLS_1x06_V", ref_off=(0, -12.6), val_off=(0, 12.6))
        j5 = sch.place("PYNQSDR:Header_PLS_6_L", "J5", "PLS_1x06_TX", g(212.09), g(121.92), footprint="PYNQSDR:PLS_1x06_V", ref_off=(0, -12.6), val_off=(0, 12.6))
        u1 = sch.place("PYNQSDR:Digilent_PYNQ_Z1_VNA", "U1", "Digilent_PYNQ-Z1", g(265.43), g(91.44), exclude_board=True, ref_off=(0, -19.0), val_off=(0, 19.0))

        for pnum, nname in (("1", "+3V3"), ("2", "JB_D7_0"), ("3", "JA_D11_8"), ("4", "JA7_OTR"), ("5", "JA6_ADC_CLK")):
            stub_label(sch, j4[pnum], nname, "L", 6.35 if pnum == "1" else 5.08, with_pwr_flag=(pnum == "1"))
            stub_label(sch, u1[pnum], nname, "L", 5.08)
        stub_gnd(sch, j4["6"], "L", 5.08, with_pwr_flag=True)

        for jp, up, nname in (("1", "6", "JA4_MRCC"), ("2", "7", "CK_IO7_0"), ("3", "8", "IO8_DAC_CLK"), ("4", "9", "CK_SCL"), ("5", "10", "CK_SDA")):
            stub_label(sch, j5[jp], nname, "L", 5.08)
            stub_label(sch, u1[up], nname, "L", 5.08)
        stub_gnd(sch, j5["6"], "L", 2.54)
        stub_gnd(sch, u1["11"], "L", 2.54)

        sch.finish()

        # --- FR4 Perfboard Layout (`SKV173`: `42 x 30` holes) ---
        brd.sync_from_schematic()
        pf = PerfboardPcbHelper(brd, board_code)

        pf.place_grid("J2", 1, 5, ref_dx=2.8, ref_dy=-4.8)
        pf.place_grid("J1", 1, 13, ref_dx=2.8, ref_dy=-4.8)
        pf.place_grid("J3", 1, 25, ref_dx=2.8, ref_dy=-4.2)
        pf.place_grid("J4", 42, 6, ref_dx=-2.6, ref_dy=-2.6)
        pf.place_grid("J5", 42, 18, ref_dx=-2.6, ref_dy=-2.6)

        pf.place_grid("R1", 5, 5, ref_dx=2.5, ref_dy=-2.2)
        pf.place_grid("C4", 10, 6, ref_dx=0.0, ref_dy=7.2)
        pf.place_grid("L3", 11, 6, ref_dx=3.8, ref_dy=-6.0, body_span=(0, -2, 3, 2))
        pf.place_grid("C3", 15, 6, ref_dx=0.0, ref_dy=7.2)
        pf.place_grid("L2", 16, 6, ref_dx=3.8, ref_dy=-6.0, body_span=(0, -2, 3, 2))
        pf.place_grid("C2", 20, 6, ref_dx=0.0, ref_dy=7.2)
        pf.place_grid("L1", 21, 6, ref_dx=3.8, ref_dy=-6.0, body_span=(0, -2, 3, 2))
        pf.place_grid("C1", 25, 6, ref_dx=0.0, ref_dy=7.2)
        pf.place_grid("U2", 28, 4, ref_dx=5.0, ref_dy=-3.0, body_span=(-1, -1, 5, 6))
        pf.place_grid("R7", 35, 8, ref_dx=2.5, ref_dy=-2.2)

        pf.place_grid("D1", 4, 14, ref_dx=0.0, ref_dy=7.2)
        pf.place_grid("D2", 5, 10, ref_dx=2.2, ref_dy=-2.2)
        pf.place_grid("R2", 8, 9, ref_dx=-2.3, ref_dy=3.8)
        pf.place_grid("R3", 11, 10, ref_dx=2.3, ref_dy=3.8)
        pf.place_grid("R4", 11, 15, ref_dx=2.3, ref_dy=2.5)
        pf.place_grid("T1", 16, 13, ref_dx=3.8, ref_dy=-3.8, body_span=(0, -1, 3, 3))
        pf.place_grid("U3", 27, 13, ref_dx=6.3, ref_dy=-3.2, body_span=(-1, -1, 6, 8))
        pf.place_grid("R6", 35, 12, ref_dx=2.5, ref_dy=-2.2)

        pf.place_grid("FB1", 3, 25, ref_dx=2.5, ref_dy=-2.2)
        pf.place_grid("C5", 5, 26, ref_dx=-3.4, ref_dy=2.5, body_span=(-1, 0, 1, 2))
        pf.place_grid("U4", 8, 23, ref_dx=3.8, ref_dy=-2.8, body_span=(-1, -1, 4, 4))
        pf.place_grid("R5", 7, 27, ref_dx=-2.3, ref_dy=2.5)
        pf.place_grid("C6", 10, 27, ref_dx=2.3, ref_dy=2.5)
        pf.place_grid("FB2", 13, 22, ref_dx=2.5, ref_dy=-2.3)
        pf.place_grid("C7", 17, 22, ref_dx=3.6, ref_dy=2.5, body_span=(-1, 0, 1, 2))
        pf.place_grid("FB3", 13, 26, ref_dx=2.5, ref_dy=-2.3)
        pf.place_grid("C8", 19, 26, ref_dx=3.6, ref_dy=2.5, body_span=(-1, 0, 1, 2))

        pf.place_grid("U5", 24, 23, ref_dx=3.8, ref_dy=-3.0, body_span=(-1, -1, 4, 4))
        pf.place_grid("C9", 22, 23, ref_dx=-2.3, ref_dy=2.5)
        pf.place_grid("R8", 29, 24, ref_dx=2.5, ref_dy=-2.3)

        pf.commit_and_index()
        pf.route_all_nets(
            priority_clk_nets=["IO8_DAC_CLK", "JA6_ADC_CLK", "JA4_MRCC"],
            power_nets=["+5V_DAC", "+5V_ADC", "+3V3"],
        )
        n_sig_vias, n_gnd_vias = pf.finish_with_gnd_pour_and_stitching()

        pure_pcb = pp.read_bytes()
        brd.place_mechanical(bench_fp, "H99", ox, oy)
        brd.board.save()
        render_bench_3d_png(pp, IMG_DIR / "pynq-sdr-p2-vna-3d.png", rotate="-34,0,22", zoom=0.34, pivot_cm="4.4,0,0")

    pp.write_bytes(pure_pcb)
    verify_board_strict(sp, pp, fr4_origin=(ox, oy))
    export_outputs_local(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "pynq-sdr-p2-vna-tx-schematic.png",
        board_png_specs=[],
    )
    return {"name": stem, "board": board_code, "size_mm": (120, 80), "sig_vias": n_sig_vias, "gnd_vias": n_gnd_vias}


# ===========================================================================
# 4. `p2-uhf-4ghz` — 0.4-2.5 GHz Downconverter on `SKV173` (`80x120 mm`)
# ===========================================================================


def build_p2_uhf_4ghz() -> Dict:
    stem = "p2-uhf-4ghz"
    docs_base = "pynq-sdr-p2-uhf-4ghz"
    board_code = "SKV173"
    spec = plib.PERF_SPECS[board_code]
    ox, oy = spec["origin"]

    def hole(c: int, r: int) -> Tuple[float, float]:
        return (round(ox + (c - 1) * plib.PITCH, 4), round(oy + (r - 1) * plib.PITCH, 4))

    bench_fp = plib.make_bench_3d_fp(
        "p2_uhf_4ghz",
        board_code,
        [
            (hole(42, 14), "j4_pwr", 1, W_RED, 16.0),
            (hole(42, 15), "pmod_jb", 1, W_BLU, 18.0),
            (hole(42, 16), "pmod_ja", 1, W_CYN, 19.5),
            (hole(42, 17), "pmod_ja", 2, W_ORG, 17.0),
            (hole(42, 18), "pmod_ja", 3, W_YEL, 16.0),
            (hole(42, 19), "pmod_ja", 4, W_GRN, 15.0),
            (hole(42, 20), "pmod_jb", 3, W_BLK, 13.5),
            (hole(42, 22), "ck_low", 1, W_YEL, 18.5),
            (hole(42, 23), "ck_low", 2, W_BLU, 17.5),
            (hole(42, 24), "ck_low", 3, W_ORG, 16.5),
            (hole(42, 25), "ck_low", 4, W_GRN, 15.5),
            (hole(42, 26), "ck_high", 2, W_PUR, 16.5),
            (hole(42, 27), "ck_high", 3, W_PUR, 15.5),
            (hole(42, 28), "ck_high", 4, W_BLK, 13.5),
        ],
    )

    proj_dir = THIS_DIR / "p2-uhf-4ghz"
    with open_project_pair(proj_dir, stem, CUSTOM_SYMS, CUSTOM_FPS, min_clearance_mm=0.20, min_track_width_mm=0.20) as (
        _kicad,
        sch,
        brd,
        sp,
        pp,
    ):
        sch.section_box(10, 12, 223, 203, "Макетна плата FR4 SKV173 (80x120 мм, 42x30): МШП SPF5189Z, змішувач ADE-25MH, ADF4351, підсилювачі ПЧ і гетеродина, AD9226")
        sch.section_box(227, 28, 288, 158, "Штатна плата Digilent PYNQ-Z1")

        # --- UHF LNA (`SPF5189Z` on `SKV484`) -> Mixer (`ADE-25MH` on `NPN476`) -> 78 MHz BPF -> Balun -> AD9226 ---
        j1 = sch.place("PYNQSDR:SMA_50R", "J1", "RFIN_0.4-2.5G", g(20.32), g(50.80), footprint="PYNQSDR:SMA_Perim_L", ref_off=(0, -11.2), val_off=(0, -7.8))
        stub_gnd(sch, j1["2"], "R", 2.54)
        c1 = sch.place("Device:C", "C1", "47pF_C0G", g(35.56), g(48.26), ori=SSO.SSO_90, footprint="PYNQSDR:C_Disc_Span2H", ref_off=(0, -4.0), val_off=(0, 4.0))
        u2 = sch.place("PYNQSDR:SPF5189Z_SKV484", "U2", "SPF5189Z_SKV484", g(71.12), g(50.8), footprint="PYNQSDR:Adapter_SKV484_SPF5189Z", ref_off=(0, -10.5), val_off=(2.8, 9.8), val_align="L")

        fl2 = sch.place("PYNQSDR:RF_BPF_SIP3", "FL2", "BPF_RF_BAND", g(50.80), g(50.80), footprint="PYNQSDR:Module_RF_BPF_SIP3", ref_off=(0, -11.4), val_off=(0, -8.0))
        fl3 = sch.place("PYNQSDR:RF_BPF_SIP3", "FL3", "BPF_RF_BAND", g(111.76), g(50.80), footprint="PYNQSDR:Module_RF_BPF_SIP3", ref_off=(0, -11.4), val_off=(0, -8.0))
        u8 = sch.place("PYNQSDR:RF_Gain_SIP4", "U8", "ERA-5SM+", g(102.87), g(86.36), footprint="PYNQSDR:Module_RF_Gain_SIP4", ref_off=(0, -11.0), val_off=(0, -7.6))
        u9 = sch.place("PYNQSDR:RF_Gain_SIP4", "U9", "ERA-6SM+", g(154.94), g(86.36), footprint="PYNQSDR:Module_RF_Gain_SIP4", ref_off=(0, -11.0), val_off=(0, -7.6))
        u10 = sch.place("PYNQSDR:RF_Gain_SIP4", "U10", "ERA-6SM+", g(157.48), g(104.14), footprint="PYNQSDR:Module_RF_Gain_SIP4", ref_off=(0, 7.6), val_off=(0, 11.0))

        # Bias-tee for SPF5189Z (`L1 100nH` + `R1 12R` + `C2 100nF` to `+5V_ANA`)
        l1 = sch.place("Device:L", "L1", "100nH", g(86.36), g(29.21), ori=SSO.SSO_0, footprint="PYNQSDR:L_Axial_Span2V", ref_off=(-4.5, -1.8), val_off=(-4.5, 1.8))
        r1 = sch.place("Device:R", "R1", "12R", g(71.12), g(22.86), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -3.6), val_off=(0, 3.6))
        c2 = sch.place("Device:C", "C2", "100nF", g(96.52), g(29.21), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.4, -1.8), val_off=(4.4, 1.8))
        c3 = sch.place("Device:C", "C3", "47pF_C0G", g(93.98), g(48.26), ori=SSO.SSO_90, footprint="PYNQSDR:C_Disc_Span2H", ref_off=(0, -4.0), val_off=(0, 4.0))

        u3 = sch.place("PYNQSDR:ADE25MH_NPN476", "U3", "ADE-25MH_NPN476", g(132.08), g(50.8), footprint="PYNQSDR:Adapter_NPN476_ADE25MH", ref_off=(0, -13.2), val_off=(0, -9.8))
        fl1 = sch.place("PYNQSDR:BPF_78MHz_Can", "FL1", "BPF_78MHz_3P", g(129.54), g(86.36), footprint="PYNQSDR:BPF_78MHz_Can_4Pin", ref_off=(0, -11.4), val_off=(0, -8.0))
        t1 = sch.place("PYNQSDR:Balun_FT37_43", "T1", "FT37-43_1:1", g(180.34), g(86.36), footprint="PYNQSDR:Balun_FT37_43_4Pin", ref_off=(0, -11.4), val_off=(0, -8.0))
        u5 = sch.place("PYNQSDR:AD9226_Module", "U5", "AD9226_65MSPS", g(179.07), g(53.34), footprint="PYNQSDR:Module_AD9226_9Pin", ref_off=(0, -15.5), val_off=(0, 15.5))
        r9 = sch.place("Device:R", "R9", "33R", g(154.94), g(68.58), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -3.4), val_off=(0, 3.4))

        def rail_9v(pin: Vector2) -> None:
            """Drop the amplifier supply pin to a `+9V_AMP` label below the signal row."""
            px, py = pin.x / 1e6, pin.y / 1e6
            sch.wire_mm(px, py, px, py + 1.27)
            sch.label_mm("+9V_AMP", px, py + 1.27, angle_deg=270.0, size_mm=1.05)

        sch.wire_ortho(j1["1"], c1["1"])
        sch.wire_ortho(c1["2"], fl2["1"])
        stub_gnd(sch, fl2["2"], "D", 2.54)
        sch.wire_ortho(fl2["3"], u2["1"])
        stub_gnd(sch, u2["2"], "D", 2.54)
        sch.wire_ortho(u2["3"], c3["1"])
        sch.wire_ortho(l1["2"], v2n(l1["2"].x, u2["3"].y))
        sch.junction(v2n(l1["2"].x, u2["3"].y))
        sch.wire_ortho(r1["2"], l1["1"], hv_first=True)
        stub_label(sch, r1["1"], "+5V_ANA", "L", 5.08)
        sch.wire_ortho(c2["1"], l1["1"], hv_first=False)
        sch.junction(l1["1"])
        stub_gnd(sch, c2["2"], "D", 2.54)

        sch.wire_ortho(c3["2"], fl3["1"])
        stub_gnd(sch, fl3["2"], "D", 2.54)
        sch.wire_ortho(fl3["3"], u3["1"])
        stub_gnd(sch, u3["4"], "D", 2.54)
        stub_label(sch, u3["3"], "IF_MIX", "R", 2.54)
        stub_label(sch, u8["1"], "IF_MIX", "L", 5.08)
        stub_gnd(sch, u8["2"], "D", 2.54)
        sch.wire_ortho(u8["3"], fl1["1"])
        rail_9v(u8["4"])
        stub_gnd(sch, fl1["2"], "D", 2.54)
        stub_gnd(sch, fl1["4"], "D", 2.54)
        sch.wire_ortho(fl1["3"], u9["1"])
        stub_gnd(sch, u9["2"], "D", 2.54)
        sch.wire_ortho(u9["3"], t1["1"])
        rail_9v(u9["4"])
        stub_gnd(sch, t1["2"], "D", 2.54)
        stub_gnd(sch, t1["3"], "D", 2.54)
        stub_label(sch, t1["4"], "ADC_IN", "R", 2.54)
        stub_label(sch, u5["3"], "ADC_IN", "L", 5.08)

        stub_label(sch, u5["1"], "+5V_ANA", "L", 5.08)
        stub_label(sch, u5["2"], "+3V3", "L", 5.08)
        sch.wire_mm(r9["2"].x / 1e6, r9["2"].y / 1e6, 161.29, r9["2"].y / 1e6)
        sch.wire_mm(161.29, r9["2"].y / 1e6, 161.29, u5["4"].y / 1e6)
        sch.wire_mm(161.29, u5["4"].y / 1e6, u5["4"].x / 1e6, u5["4"].y / 1e6)
        stub_label(sch, r9["1"], "JA6_ADC_CLK", "L", 3.81)
        stub_gnd(sch, u5["5"], "D", 2.54)
        stub_label(sch, u5["6"], "JB_D7_0", "R", 5.08)
        stub_label(sch, u5["7"], "JA_D11_8", "R", 5.08)
        stub_label(sch, u5["8"], "JA7_OTR", "R", 5.08)
        stub_gnd(sch, u5["9"], "R", 2.54)

        # --- ADF4351 PLL Synthesizer + 200R SPI Damping + 3 dB LO Pi-Pad (`y = 93..115`) ---
        r5 = sch.place("Device:R", "R5", "200R", g(35.56), g(99.06), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -3.0), val_off=(0, 3.0))
        r6 = sch.place("Device:R", "R6", "200R", g(35.56), g(109.22), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -3.0), val_off=(0, 3.0))
        r7 = sch.place("Device:R", "R7", "200R", g(35.56), g(119.38), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -3.0), val_off=(0, 3.0))
        u4 = sch.place("PYNQSDR:ADF4351_Module", "U4", "ADF4351_PLL", g(68.58), g(106.68), footprint="PYNQSDR:Module_ADF4351_7Pin", ref_off=(0, -15.5), val_off=(0, 15.5))
        c8 = sch.place("Device:C", "C8", "100nF", g(40.64), g(82.55), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(-4.5, -1.8), val_off=(-4.5, 1.8))

        c4 = sch.place("Device:C", "C4", "47pF_C0G", g(93.98), g(101.6), ori=SSO.SSO_90, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(0, -3.8), val_off=(0, 3.8))
        r2 = sch.place("Device:R", "R2", "300R", g(106.68), g(113.03), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-4.4, -1.8), val_off=(-4.4, 1.8))
        r3 = sch.place("Device:R", "R3", "18R", g(119.38), g(101.6), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span3H", ref_off=(0, -3.8), val_off=(0, 3.8))
        r4 = sch.place("Device:R", "R4", "300R", g(132.08), g(113.03), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(4.4, -1.8), val_off=(4.4, 1.8))

        stub_label(sch, u4["1"], "+3V3", "L", 5.08)
        stub_label(sch, c8["1"], "+3V3", "L", 5.08)
        stub_gnd(sch, c8["2"], "D", 2.54)
        stub_label(sch, r5["1"], "CK_SPI_CLK", "L", 5.08)
        stub_label(sch, r6["1"], "CK_SPI_DAT", "L", 5.08)
        stub_label(sch, r7["1"], "CK_SPI_LE", "L", 5.08)
        sch.wire(r5["2"], v2(48.26, r5["2"].y / 1e6))
        sch.wire(v2(48.26, r5["2"].y / 1e6), v2(48.26, u4["2"].y / 1e6))
        sch.wire(v2(48.26, u4["2"].y / 1e6), u4["2"])
        sch.wire(r6["2"], v2(48.26, r6["2"].y / 1e6))
        sch.wire(v2(48.26, r6["2"].y / 1e6), v2(48.26, u4["3"].y / 1e6))
        sch.wire(v2(48.26, u4["3"].y / 1e6), u4["3"])
        sch.wire(r7["2"], v2(50.80, r7["2"].y / 1e6))
        sch.wire(v2(50.80, r7["2"].y / 1e6), v2(50.80, u4["4"].y / 1e6))
        sch.wire(v2(50.80, u4["4"].y / 1e6), u4["4"])
        stub_gnd(sch, u4["5"], "D", 2.54)
        stub_label(sch, u4["7"], "CK_MUX_LD", "R", 2.54)

        sch.wire_ortho(u4["6"], c4["1"])
        sch.wire(c4["2"], r3["1"])
        sch.wire_ortho(r2["1"], v2n(r2["1"].x, c4["2"].y))
        sch.junction(v2n(r2["1"].x, c4["2"].y))
        stub_gnd(sch, r2["2"], "D", 2.54)

        sch.wire_mm(r3["2"].x / 1e6, r3["2"].y / 1e6, 132.08, r3["2"].y / 1e6)
        sch.wire_ortho(r4["1"], v2n(r4["1"].x, r3["2"].y))
        sch.junction(v2n(r4["1"].x, r3["2"].y))
        stub_gnd(sch, r4["2"], "D", 2.54)
        # The LO driver restores the +13 dBm needed by ADE-25MH after the 3 dB pad
        sch.wire_mm(132.08, r3["2"].y / 1e6, u10["1"].x / 1e6, u10["1"].y / 1e6)
        stub_gnd(sch, u10["2"], "D", 2.54)
        stub_label(sch, u10["3"], "LO_DRV", "R", 5.08)
        rail_9v(u10["4"])
        lx, ly = u3["2"].x / 1e6, u3["2"].y / 1e6
        sch.wire_mm(lx, ly, lx, 66.04)
        sch.label_mm("LO_DRV", lx, 66.04, angle_deg=0.0, size_mm=1.05)

        # --- Separate +9 V input for the three gain blocks ---
        j5 = sch.place("PYNQSDR:Term_KF301_2P", "J5", "+9V_EXT", g(20.32), g(190.50), footprint="PYNQSDR:KF301_2Pin_V", ref_off=(0, -11.2), val_off=(0, -7.8))
        stub_gnd(sch, j5["2"], "D", 2.54)
        fb2 = sch.place("Device:FerriteBead", "FB2", "600R@100M", g(40.64), g(187.96), ori=SSO.SSO_90, footprint="PYNQSDR:L_Axial_Span2H", ref_off=(0, -4.0), val_off=(0, 4.2))
        sch.wire_ortho(j5["1"], fb2["1"])
        rail_y = fb2["2"].y / 1e6
        p_f9 = sch.pwr_flag(fb2["2"].x / 1e6, rail_y - 5.08)
        sch.wire(p_f9, fb2["2"])
        c10 = sch.place("Device:C_Polarized", "C10", "10uF", g(55.88), g(193.04), ori=SSO.SSO_0, footprint="PYNQSDR:CP_Radial_Span2V", ref_off=(4.6, -1.8), val_off=(4.6, 1.8))
        caps9 = [c10]
        for ref, cx in (("C11", 76.20), ("C12", 96.52), ("C13", 116.84)):
            fp_c = "PYNQSDR:C_Disc_Span2H" if ref == "C12" else "PYNQSDR:C_Disc_Span2V"
            caps9.append(sch.place("Device:C", ref, "100nF", g(cx), g(193.04), ori=SSO.SSO_0, footprint=fp_c, ref_off=(4.6, -1.8), val_off=(4.6, 1.8)))
        x_prev = fb2["2"].x / 1e6
        for cap in caps9:
            cx = cap["1"].x / 1e6
            sch.wire_mm(x_prev, rail_y, cx, rail_y)
            sch.wire_mm(cx, rail_y, cx, cap["1"].y / 1e6)
            sch.junction_mm(cx, rail_y)
            stub_gnd(sch, cap["2"], "D", 2.54)
            x_prev = cx
        sch.junction(fb2["2"])
        sch.wire_mm(x_prev, rail_y, 127.0, rail_y)
        sch.label_mm("+9V_AMP", 127.0, rail_y, angle_deg=0.0, size_mm=1.05)

        # --- LT3042 Low-Noise +5V Analog LDO + Si5351A (`y = 144..167`) ---
        j2 = sch.place("PYNQSDR:Term_KF301_2P", "J2", "+6V_EXT", g(20.32), g(142.24), footprint="PYNQSDR:KF301_2Pin_V", ref_off=(0, -11.2), val_off=(0, -7.8))
        stub_gnd(sch, j2["2"], "D", 2.54)
        fb1 = sch.place("Device:FerriteBead", "FB1", "600R@100M", g(40.64), g(139.70), ori=SSO.SSO_90, footprint="PYNQSDR:L_Axial_Span2H", ref_off=(0, -4.0), val_off=(0, 4.2))
        c5 = sch.place("Device:C_Polarized", "C5", "10uF", g(50.80), g(149.86), ori=SSO.SSO_0, footprint="PYNQSDR:CP_Radial_Span2V", ref_off=(-4.8, -1.8), val_off=(-4.8, 1.8))
        u7 = sch.place("PYNQSDR:LT3042_NPN476", "U7", "LT3042_NPN476", g(73.66), g(144.78), footprint="PYNQSDR:Adapter_NPN476_LT3042", ref_off=(0, -10.5), val_off=(0, 10.5))
        r8 = sch.place("Device:R", "R8", "49.9k_0.1%", g(60.96), g(167.64), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span2V", ref_off=(-4.8, -1.8), val_off=(-4.8, 1.8))
        c6 = sch.place("Device:C", "C6", "470nF_X7R", g(76.20), g(167.64), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.6, -1.8), val_off=(4.6, 1.8))
        c7 = sch.place("Device:C_Polarized", "C7", "10uF", g(93.98), g(149.86), ori=SSO.SSO_0, footprint="PYNQSDR:CP_Radial_Span2V", ref_off=(4.6, -1.8), val_off=(4.6, 1.8))

        sch.wire_ortho(j2["1"], fb1["1"])
        sch.wire_ortho(fb1["2"], u7["1"])
        sch.wire_ortho(u7["2"], v2n(u7["1"].x - 2540000, u7["1"].y))
        sch.junction(v2n(u7["1"].x - 2540000, u7["1"].y))
        sch.wire_ortho(c5["1"], v2n(c5["1"].x, fb1["2"].y))
        sch.junction(v2n(c5["1"].x, fb1["2"].y))
        stub_gnd(sch, c5["2"], "D", 2.54)
        p_f5 = sch.pwr_flag(fb1["2"].x / 1e6, fb1["2"].y / 1e6 - 5.08)
        sch.wire(p_f5, fb1["2"])
        sch.junction(fb1["2"])

        y_set = r8["1"].y - 5080000
        sch.wire(u7["3"], v2n(u7["3"].x, y_set))
        sch.wire(v2n(r8["1"].x, y_set), v2n(c6["1"].x, y_set))
        sch.junction(v2n(u7["3"].x, y_set))
        sch.wire(r8["1"], v2n(r8["1"].x, y_set))
        sch.wire(c6["1"], v2n(c6["1"].x, y_set))
        stub_gnd(sch, r8["2"], "D", 2.54)
        stub_gnd(sch, c6["2"], "D", 2.54)
        stub_gnd(sch, u7["5"], "R", 2.54)

        sch.wire_mm(u7["4"].x / 1e6, u7["4"].y / 1e6, 106.68, u7["4"].y / 1e6)
        sch.label_mm("+5V_ANA", 106.68, u7["4"].y / 1e6, angle_deg=0.0, size_mm=1.05)
        sch.wire_ortho(c7["1"], v2n(c7["1"].x, u7["4"].y))
        sch.junction(v2n(c7["1"].x, u7["4"].y))
        stub_gnd(sch, c7["2"], "D", 2.54)

        u6 = sch.place("PYNQSDR:Si5351A_Breakout", "U6", "Si5351A_211001", g(152.40), g(147.32), footprint="PYNQSDR:Module_Si5351A_5Pin", ref_off=(0, -13.0), val_off=(0, 13.0))
        c9 = sch.place("Device:C", "C9", "100nF", g(124.46), g(157.48), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(-4.5, -1.8), val_off=(-4.5, 1.8))
        r10 = sch.place("Device:R", "R10", "33R", g(175.26), g(144.78), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(0, -4.0), val_off=(0, 4.0))

        stub_label(sch, u6["1"], "+3V3", "L", 5.08)
        stub_label(sch, u6["2"], "CK_SCL", "L", 5.08)
        stub_label(sch, u6["3"], "CK_SDA", "L", 5.08)
        stub_gnd(sch, u6["4"], "L", 2.54)
        sch.wire_ortho(u6["5"], r10["1"])
        stub_label(sch, r10["2"], "JA4_MRCC", "D", 5.08)
        stub_label(sch, c9["1"], "+3V3", "L", 5.08)
        stub_gnd(sch, c9["2"], "D", 2.54)

        # --- Dual Right-Edge PLS Headers `J3, J4` <-> Standalone `Digilent PYNQ-Z1` (`U1`) ---
        j3 = sch.place("PYNQSDR:Header_PLS_7_L", "J3", "PLS_1x07_ADC", g(210.82), g(106.68), footprint="PYNQSDR:PLS_1x07_V", ref_off=(0, -14.8), val_off=(0, 14.8))
        j4 = sch.place("PYNQSDR:Header_PLS_7_L", "J4", "PLS_1x07_PLL", g(210.82), g(144.78), footprint="PYNQSDR:PLS_1x07_V", ref_off=(0, -14.8), val_off=(0, 14.8))
        u1 = sch.place("PYNQSDR:Digilent_PYNQ_Z1_UHF", "U1", "Digilent_PYNQ-Z1", g(261.62), g(93.98), exclude_board=True, ref_off=(0, -21.5), val_off=(0, 21.5))

        for pnum, nname in (("1", "+3V3"), ("2", "JB_D7_0"), ("3", "JA_D11_8"), ("4", "JA7_OTR"), ("5", "JA6_ADC_CLK"), ("6", "JA4_MRCC")):
            stub_label(sch, j3[pnum], nname, "L", 5.08, with_pwr_flag=(pnum == "1"))
            stub_label(sch, u1[pnum], nname, "L", 5.08)
        stub_gnd(sch, j3["7"], "L", 5.08, with_pwr_flag=True)

        for jp, up, nname in (
            ("1", "7", "CK_SPI_CLK"),
            ("2", "8", "CK_SPI_DAT"),
            ("3", "9", "CK_SPI_LE"),
            ("4", "10", "CK_MUX_LD"),
            ("5", "11", "CK_SCL"),
        ):
            stub_label(sch, j4[jp], nname, "L", 5.08)
            stub_label(sch, u1[up], nname, "L", 5.08)
        stub_label(sch, j4["6"], "CK_SDA", "L", 5.08)
        stub_label(sch, u1["12"], "CK_SDA", "L", 5.08)
        stub_gnd(sch, j4["7"], "L", 2.54)
        stub_gnd(sch, u1["13"], "L", 2.54)
        sch.finish()

        # --- FR4 Perfboard Layout (`SKV173`: `42 x 30` holes + Copper-Clad Shield Wall) ---
        brd.sync_from_schematic()
        pf = PerfboardPcbHelper(brd, board_code)

        pf.place_grid("J1", 1, 6, ref_dx=2.8, ref_dy=-4.8)
        pf.place_grid("J2", 1, 25, ref_dx=2.8, ref_dy=-4.2)
        pf.place_grid("J3", 42, 14, ref_dx=-2.4, ref_dy=-2.6)
        pf.place_grid("J4", 42, 22, ref_dx=-2.4, ref_dy=-2.2)

        pf.place_grid("C1", 3, 6, ref_dx=2.5, ref_dy=-2.2)
        pf.place_grid("U2", 12, 6, ref_dx=2.5, ref_dy=5.3, body_span=(-1, -2, 3, 2))
        pf.place_grid("L1", 15, 2, ref_dx=-2.3, ref_dy=2.5)
        pf.place_grid("R1", 17, 2, ref_dx=2.5, ref_dy=-2.2)
        pf.place_grid("C2", 18, 4, ref_dx=2.3, ref_dy=2.5)
        pf.place_grid("C3", 16, 8, ref_dx=2.5, ref_dy=2.2)
        pf.place_grid("U3", 25, 7, ref_dx=3.8, ref_dy=-2.9, body_span=(-1, -1, 4, 3))

        # Horizontal copper-clad FR4 shield wall (`cols 2..14` at `row 12`) isolating LNA/Mixer from ADF4351
        wx, wy = pf.hole_xy(8, 12)
        pf.reserve_holes(2, 12, 14, 12)

        pf.place_grid("R5", 3, 14, ref_dx=2.5, ref_dy=-2.05)
        pf.place_grid("R6", 3, 16, ref_dx=2.5, ref_dy=-2.05)
        pf.place_grid("R7", 3, 18, ref_dx=2.5, ref_dy=-2.05)
        pf.place_grid("C8", 7, 14, ref_dx=0.0, ref_dy=-2.1)
        pf.place_grid("U4", 9, 15, ref_dx=5.1, ref_dy=-3.3, body_span=(-1, -1, 5, 5))

        pf.place_grid("C4", 15, 16, ref_dx=-2.1, ref_dy=2.5)
        pf.place_grid("R2", 17, 18, ref_dx=2.5, ref_dy=2.2)
        pf.place_grid("R3", 17, 16, ref_dx=3.8, ref_dy=-2.2)
        pf.place_grid("R4", 21, 18, ref_dx=2.5, ref_dy=2.2)

        pf.place_grid("FL1", 36, 5, ref_dx=5.1, ref_dy=-2.4, body_span=(0, 0, 4, 2))
        pf.place_grid("T1", 36, 14, angle_deg=180.0, ref_dx=-3.8, ref_dy=1.4, body_span=(-3, -3, 0, 1))
        pf.place_grid("U5", 33, 16, ref_dx=6.3, ref_dy=-3.2, body_span=(-1, 0, 6, 8))
        pf.place_grid("R9", 34, 26, ref_dx=2.5, ref_dy=2.2)

        pf.place_grid("FB1", 3, 25, ref_dx=2.5, ref_dy=-2.2)
        pf.place_grid("C5", 5, 26, ref_dx=-3.4, ref_dy=2.5, body_span=(-1, 0, 1, 2))
        pf.place_grid("U7", 8, 23, ref_dx=3.8, ref_dy=-2.9, body_span=(-1, -1, 4, 4))
        pf.place_grid("R8", 7, 27, ref_dx=-2.3, ref_dy=2.5)
        pf.place_grid("C6", 10, 27, ref_dx=2.3, ref_dy=2.5)
        pf.place_grid("C7", 13, 24, ref_dx=3.5, ref_dy=2.5, body_span=(-1, 0, 1, 2))

        pf.place_grid("U6", 22, 23, ref_dx=3.8, ref_dy=-3.0, body_span=(-1, -1, 4, 4))
        pf.place_grid("C9", 20, 23, ref_dx=-2.2, ref_dy=2.5)
        pf.place_grid("R10", 27, 24, ref_dx=2.5, ref_dy=-2.2)

        # Preselector, image filter, gain blocks and their +9 V supply
        pf.place_grid("FL2", 7, 6, ref_dx=2.5, ref_dy=5.0, body_span=(0, -1, 2, 1))
        pf.place_grid("FL3", 20, 6, ref_dx=2.5, ref_dy=5.0, body_span=(0, -1, 2, 1))
        pf.place_grid("U8", 31, 6, ref_dx=3.8, ref_dy=5.0, body_span=(0, -1, 3, 1))
        pf.place_grid("U9", 40, 10, angle_deg=180.0, ref_dx=-3.8, ref_dy=5.0, body_span=(-3, -1, 0, 1))
        pf.place_grid("U10", 23, 14, ref_dx=3.8, ref_dy=5.0, body_span=(0, -1, 3, 1))
        pf.place_grid("J5", 1, 20, ref_dx=2.8, ref_dy=-3.6)
        pf.place_grid("FB2", 3, 20, ref_dx=2.5, ref_dy=-2.2)
        pf.place_grid("C10", 6, 21, ref_dx=-3.4, ref_dy=2.5, body_span=(-1, 0, 1, 2))
        pf.place_grid("C11", 35, 2, ref_dx=2.3, ref_dy=2.5)
        pf.place_grid("C12", 33, 10, ref_dx=2.5, ref_dy=-2.2)
        pf.place_grid("C13", 28, 13, ref_dx=2.3, ref_dy=2.5)

        pf.commit_and_index(extra_mechanicals=[("PYNQSDR:Shield_Wall_FR4_V", "H2", wx, wy, 90.0)])
        pf.route_all_nets(
            priority_clk_nets=["JA6_ADC_CLK", "JA4_MRCC", "CK_SPI_CLK"],
            power_nets=["+5V_ANA", "+3V3", "+9V_AMP"],
        )
        n_sig_vias, n_gnd_vias = pf.finish_with_gnd_pour_and_stitching()

        pure_pcb = pp.read_bytes()
        brd.place_mechanical(bench_fp, "H99", ox, oy)
        brd.board.save()
        render_bench_3d_png(pp, IMG_DIR / "pynq-sdr-p2-uhf-3d.png", rotate="-34,0,22", zoom=0.34, pivot_cm="4.4,0,0")

    pp.write_bytes(pure_pcb)
    verify_board_strict(sp, pp, fr4_origin=(ox, oy))
    export_outputs_local(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "pynq-sdr-p2-uhf-4ghz-schematic.png",
        board_png_specs=[],
    )
    return {"name": stem, "board": board_code, "size_mm": (120, 80), "sig_vias": n_sig_vias, "gnd_vias": n_gnd_vias}


# ===========================================================================
# 5. `p3-hetero-sync` — 3.3V<->1.8V Sync Bridge on `SKV230` (`50x70 mm`)
# ===========================================================================


def build_p3_hetero_sync() -> Dict:
    stem = "p3-hetero-sync"
    docs_base = "pynq-sdr-p3-hetero-sync"
    board_code = "SKV230"
    spec = plib.PERF_SPECS[board_code]
    ox, oy = spec["origin"]

    def hole(c: int, r: int) -> Tuple[float, float]:
        return (round(ox + (c - 1) * plib.PITCH, 4), round(oy + (r - 1) * plib.PITCH, 4))

    bench_fp = plib.make_bench_3d_fp(
        "p3_hetero_sync",
        board_code,
        [
            # Left `J1` -> standalone pink Digilent PYNQ-Z1
            (hole(1, 5), "pynq_j4_pwr", 1, W_RED, 14.5),
            (hole(1, 6), "pynq_ck_high", 1, W_YEL, 16.5),
            (hole(1, 7), "pynq_ck_high", 2, W_GRN, 17.5),
            (hole(1, 8), "pynq_ck_high", 3, W_CYN, 18.5),
            (hole(1, 9), "pynq_ck_high", 4, W_ORG, 16.0),
            (hole(1, 10), "pynq_ck_low", 2, W_PUR, 15.0),
            (hole(1, 11), "pynq_ck_low", 3, W_BLU, 14.0),
            (hole(1, 12), "pynq_j4_pwr", 3, W_BLK, 13.0),
            # Right `J2` -> reServer J501 header J31 (1.8V on pin 8, GND on pin 10)
            (hole(24, 5), "orin_j31_8", 2, W_RED, 24.0),
            (hole(24, 6), "orin_j31_7", 2, W_YEL, 26.0),
            (hole(24, 7), "orin_j31_9", 2, W_GRN, 28.0),
            (hole(24, 8), "orin_j31_3", 2, W_CYN, 30.0),
            (hole(24, 9), "orin_j31_5", 2, W_PUR, 25.0),
            (hole(24, 10), "orin_j31_10", 2, W_BLK, 22.0),
            # Bottom `J3` -> standalone Waveshare RP2040-Zero LogicTracer
            (hole(10, 18), "rp2040_hdr", 0, W_PUR, 11.0),
            (hole(11, 18), "rp2040_hdr", 1, W_BLU, 11.8),
            (hole(12, 18), "rp2040_hdr", 2, W_CYN, 12.2),
            (hole(13, 18), "rp2040_hdr", 3, W_ORG, 11.8),
            (hole(14, 18), "rp2040_hdr", 4, W_BLK, 10.5),
        ],
        include_orin_and_rp2040=True,
    )

    proj_dir = THIS_DIR / "p3-hetero-sync"
    with open_project_pair(proj_dir, stem, CUSTOM_SYMS, CUSTOM_FPS, min_clearance_mm=0.20, min_track_width_mm=0.20) as (
        _kicad,
        sch,
        brd,
        sp,
        pp,
    ):
        sch.section_box(12, 8, 286, 23, "Прямий екранований кабель Cat6a 1000BASE-T (апаратна синхронізація IEEE 1588 PTPv2)")
        sch.section_box(12, 30, 68, 146, "Штатна Digilent PYNQ-Z1")
        sch.section_box(74, 27, 215, 178, "Макетна плата FR4 SKV230 (50x70 мм, 24x18): міст 3,3 В <-> 1,8 В (TXS0108E на SKV442)")
        sch.section_box(222, 30, 286, 124, "reServer J501: AGX Orin, роз'єм J31")
        sch.section_box(222, 130, 286, 178, "RP2040 LogicTracer")

        # Direct IEEE 1588 PTPv2 Gigabit Ethernet link routed cleanly via inter-box corridors (`x=71.12` and `x=218.44`)
        u1 = sch.place("PYNQSDR:Digilent_PYNQ_Z1_SYNC", "U1", "Digilent_PYNQ-Z1", g(35.56), g(88.90), exclude_board=True, ref_off=(0, -18.5), val_off=(0, 18.5))
        u3 = sch.place("PYNQSDR:Jetson_AGX_Orin_64GB", "U3", "reServer_J501_J31", g(259.08), g(78.74), exclude_board=True, ref_off=(0, -18.5), val_off=(0, 18.5))
        u4 = sch.place("PYNQSDR:RP2040_LogicTracer", "U4", "RP2040_LogicTracer", g(259.08), g(154.94), exclude_board=True, ref_off=(0, -10.5), val_off=(0, 10.5))

        sch.wire_mm(u1["1"].x / 1e6, u1["1"].y / 1e6, 71.12, u1["1"].y / 1e6)
        sch.wire_mm(71.12, u1["1"].y / 1e6, 71.12, 17.78)
        sch.wire_mm(71.12, 17.78, 218.44, 17.78)
        sch.wire_mm(218.44, 17.78, 218.44, u3["LAN"].y / 1e6)
        sch.wire_mm(218.44, u3["LAN"].y / 1e6, u3["LAN"].x / 1e6, u3["LAN"].y / 1e6)
        sch.label_mm("CAT6A_1000BASE_T_PTP", 132.08, 17.78, angle_deg=0.0, size_mm=1.05)

        # Left `J1` (`PLS_1x08`), Center `U2` (`TXS0108E` on `SKV442`), Right `J2` (`PLS_1x06`), Bottom `J3` (`PLS_1x05`)
        j1 = sch.place("PYNQSDR:Header_PLS_8_R", "J1", "PLS_1x08_ZYNQ", g(81.28), g(81.28), footprint="PYNQSDR:PLS_1x08_V", ref_off=(0, -18.8), val_off=(0, -15.2))
        u2 = sch.place("PYNQSDR:TXS0108E_SKV442", "U2", "TXS0108E_SKV442", g(144.78), g(78.74), footprint="PYNQSDR:Adapter_SKV442_TXS0108E", ref_off=(0, -15.5), val_off=(0, 15.5))
        j2 = sch.place("PYNQSDR:Header_PLS_6_L", "J2", "PLS_1x06_ORIN", g(205.74), g(78.74), footprint="PYNQSDR:PLS_1x06_V", ref_off=(0, -16.2), val_off=(0, -12.6))
        j3 = sch.place("PYNQSDR:Header_PLS_5_L", "J3", "PLS_1x05_DBG", g(205.74), g(152.40), footprint="PYNQSDR:PLS_1x05_H", ref_off=(0, -13.8), val_off=(0, -10.2))

        # Off-board links `U1 <-> J1`, `J2 <-> U3`, `J3 <-> U4`
        zynq_map = [
            ("2", "1", "+3V3_IN"),
            ("3", "2", "IO9_WAKE"),
            ("4", "3", "IO10_1PPS"),
            ("5", "4", "IO11_UDP"),
            ("6", "5", "IO12_CFAR"),
            ("7", "6", "IO8_ENV"),
            ("8", "7", "IO13_TLAST"),
        ]
        for up, jp, nname in zynq_map:
            stub_label(sch, u1[up], nname, "R", 3.81)
        stub_gnd(sch, u1["9"], "R", 2.54)

        orin_map = [
            ("1", "8", "+1V8_IN"),
            ("2", "7", "J31_7_WAKE"),
            ("3", "9", "J31_9_1PPS"),
            ("4", "3", "J31_3_UDP"),
            ("5", "5", "J31_5_CFAR"),
        ]
        for jp, up, nname in orin_map:
            stub_label(sch, u3[up], nname, "L", 3.81)
        stub_gnd(sch, u3["10"], "L", 2.54)

        for pnum, nname in (("1", "GP2_ENV"), ("2", "GP3_TLAST"), ("3", "GP4_UDP"), ("4", "GP5_CFAR")):
            stub_label(sch, u4[pnum], nname, "L", 3.81)
        stub_gnd(sch, u4["5"], "L", 2.54)

        # --- Inside SKV230 Perfboard: Ferrite Filters, 220R Damping, Safe Cold-Boot OE, 100R Probe ---
        fb1 = sch.place("Device:FerriteBead", "FB1", "600R@100M", g(106.68), g(43.18), ori=SSO.SSO_90, footprint="PYNQSDR:L_Axial_Span2H", ref_off=(0, -3.8), val_off=(0, 3.8))
        c1 = sch.place("Device:C", "C1", "100nF", g(121.92), g(50.80), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2H", ref_off=(4.2, -1.8), val_off=(4.2, 1.8))

        r1 = sch.place("Device:R", "R1", "220R", g(116.84), g(73.66), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))
        r2 = sch.place("Device:R", "R2", "220R", g(116.84), g(81.28), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))
        r3 = sch.place("Device:R", "R3", "220R", g(116.84), g(88.90), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))
        r4 = sch.place("Device:R", "R4", "220R", g(116.84), g(96.52), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))

        fb2 = sch.place("Device:FerriteBead", "FB2", "600R@100M", g(182.88), g(43.18), ori=SSO.SSO_90, footprint="PYNQSDR:L_Axial_Span2H", ref_off=(0, -3.8), val_off=(0, 3.8))
        c2 = sch.place("Device:C", "C2", "100nF", g(167.64), g(50.80), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2H", ref_off=(-4.2, -1.8), val_off=(-4.2, 1.8))

        r5 = sch.place("Device:R", "R5", "220R", g(170.18), g(73.66), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))
        r6 = sch.place("Device:R", "R6", "220R", g(170.18), g(81.28), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))
        r7 = sch.place("Device:R", "R7", "220R", g(170.18), g(88.90), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))
        r8 = sch.place("Device:R", "R8", "220R", g(170.18), g(96.52), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))

        # Cold-boot safe OE network (`R9 10k` to `+1V8_FILT`, `R10 100k` + `C3 100nF` to `GND`)
        r9 = sch.place("Device:R", "R9", "10k", g(165.10), g(110.49), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span2V", ref_off=(3.8, -1.8), val_off=(3.8, 1.8))
        r10 = sch.place("Device:R", "R10", "100k", g(165.10), g(123.19), ori=SSO.SSO_0, footprint="PYNQSDR:R_Axial_Span2V", ref_off=(-4.2, -1.8), val_off=(-4.2, 1.8))
        c3 = sch.place("Device:C", "C3", "100nF", g(180.34), g(123.19), ori=SSO.SSO_0, footprint="PYNQSDR:C_Disc_Span2V", ref_off=(4.2, -1.8), val_off=(4.2, 1.8))

        # LogicTracer 100R isolation resistors (`R11..R14`)
        r11 = sch.place("Device:R", "R11", "100R", g(129.54), g(142.24), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))
        r12 = sch.place("Device:R", "R12", "100R", g(129.54), g(149.86), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))
        r13 = sch.place("Device:R", "R13", "100R", g(129.54), g(157.48), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))
        r14 = sch.place("Device:R", "R14", "100R", g(129.54), g(165.10), ori=SSO.SSO_90, footprint="PYNQSDR:R_Axial_Span2H", ref_off=(-0.8, -2.5), val_off=(0.8, -2.5))

        # Wire `J1` (`x_pin = 88.90`) directly to `R1..R4` via strictly monotonic nested L-bus (zero crossings)
        sch.wire_mm(j1["1"].x / 1e6, j1["1"].y / 1e6, 91.44, j1["1"].y / 1e6)
        sch.wire_mm(91.44, j1["1"].y / 1e6, 91.44, 62.23)
        sch.wire_mm(91.44, 62.23, 96.52, 62.23)
        sch.label_mm("+3V3_IN", 96.52, 62.23, angle_deg=0.0, size_mm=1.0)

        for jp, r_elem, jvx, sig_net in (
            ("2", r1, None, "IO9_WAKE"),
            ("3", r2, 100.33, "IO10_1PPS"),
            ("4", r3, 97.79, "IO11_UDP"),
            ("5", r4, 95.25, "IO12_CFAR"),
        ):
            if jvx is None:
                sch.wire(j1[jp], r_elem["1"])
            else:
                sch.wire_mm(j1[jp].x / 1e6, j1[jp].y / 1e6, jvx, j1[jp].y / 1e6)
                sch.wire_mm(jvx, j1[jp].y / 1e6, jvx, r_elem["1"].y / 1e6)
                sch.wire_mm(jvx, r_elem["1"].y / 1e6, r_elem["1"].x / 1e6, r_elem["1"].y / 1e6)
            sch.label_mm(sig_net, 101.60, r_elem["1"].y / 1e6, angle_deg=0.0, size_mm=0.90)

        sch.wire_mm(j1["6"].x / 1e6, j1["6"].y / 1e6, 92.71, j1["6"].y / 1e6)
        sch.wire_mm(92.71, j1["6"].y / 1e6, 92.71, 104.14)
        sch.wire_mm(92.71, 104.14, 101.60, 104.14)
        sch.label_mm("IO8_ENV", 101.60, 104.14, angle_deg=0.0, size_mm=0.95)

        sch.wire_mm(j1["7"].x / 1e6, j1["7"].y / 1e6, 90.17, j1["7"].y / 1e6)
        sch.wire_mm(90.17, j1["7"].y / 1e6, 90.17, 111.76)
        sch.wire_mm(90.17, 111.76, 101.60, 111.76)
        sch.label_mm("IO13_TLAST", 101.60, 111.76, angle_deg=0.0, size_mm=0.95)
        stub_gnd(sch, j1["8"], "D", 5.08, with_pwr_flag=True)

        stub_label(sch, fb1["1"], "+3V3_IN", "L", 3.81)
        sch.wire_ortho(fb1["2"], u2["1"], hv_first=True)
        sch.wire_ortho(c1["1"], v2n(c1["1"].x, fb1["2"].y))
        sch.junction(v2n(c1["1"].x, fb1["2"].y))
        stub_gnd(sch, c1["2"], "D", 2.54)
        p_f3 = sch.pwr_flag(fb1["2"].x / 1e6, fb1["2"].y / 1e6 - 5.08)
        sch.wire(p_f3, fb1["2"])
        sch.junction(fb1["2"])

        for (r_elem, u2_pin), vx in zip(
            ((r1, "2"), (r2, "3"), (r3, "4"), (r4, "5")),
            (121.92, 121.92, 123.19, 124.46),
        ):
            vx_nm = int(round(g(vx) * 1e6))
            sch.wire(r_elem["2"], v2n(vx_nm, r_elem["2"].y))
            sch.wire(v2n(vx_nm, r_elem["2"].y), v2n(vx_nm, u2[u2_pin].y))
            sch.wire(v2n(vx_nm, u2[u2_pin].y), u2[u2_pin])
        stub_gnd(sch, u2["6"], "L", 2.54)

        # Wire `J2` (`x_pin = 198.12`) & `1.8V` Orin side via strictly monotonic nested L-bus (zero crossings)
        sch.wire_mm(j2["1"].x / 1e6, j2["1"].y / 1e6, 195.58, j2["1"].y / 1e6)
        sch.wire_mm(195.58, j2["1"].y / 1e6, 195.58, 62.23)
        sch.wire_mm(195.58, 62.23, 190.50, 62.23)
        sch.label_mm("+1V8_IN", 190.50, 62.23, angle_deg=180.0, size_mm=1.0)
        stub_gnd(sch, j2["6"], "D", 5.08)

        stub_label(sch, fb2["2"], "+1V8_IN", "R", 3.81)
        sch.wire_ortho(fb2["1"], u2["7"], hv_first=True)
        sch.wire_ortho(c2["1"], v2n(c2["1"].x, fb2["1"].y))
        sch.junction(v2n(c2["1"].x, fb2["1"].y))
        stub_gnd(sch, c2["2"], "D", 2.54)
        p_f18 = sch.pwr_flag(fb2["1"].x / 1e6, fb2["1"].y / 1e6 - 5.08)
        sch.wire(p_f18, fb2["1"])
        sch.junction(fb2["1"])
        sch.label_mm("+1V8_FILT", c2["1"].x / 1e6, fb2["1"].y / 1e6, angle_deg=0.0, size_mm=1.0)

        for (r_elem, u2_pin, jp, jvx, sig_net), vx in zip(
            (
                (r5, "8", "2", None, "J31_7_WAKE"),
                (r6, "9", "3", 189.23, "J31_9_1PPS"),
                (r7, "10", "4", 191.77, "J31_3_UDP"),
                (r8, "11", "5", 194.31, "J31_5_CFAR"),
            ),
            (165.10, 163.83, 162.56, 161.29),
        ):
            vx_nm = int(round(g(vx) * 1e6))
            sch.wire(u2[u2_pin], v2n(vx_nm, u2[u2_pin].y))
            sch.wire(v2n(vx_nm, u2[u2_pin].y), v2n(vx_nm, r_elem["1"].y))
            sch.wire(v2n(vx_nm, r_elem["1"].y), r_elem["1"])
            if jvx is None:
                sch.wire(r_elem["2"], j2[jp])
            else:
                sch.wire_mm(r_elem["2"].x / 1e6, r_elem["2"].y / 1e6, jvx, r_elem["2"].y / 1e6)
                sch.wire_mm(jvx, r_elem["2"].y / 1e6, jvx, j2[jp].y / 1e6)
                sch.wire_mm(jvx, j2[jp].y / 1e6, j2[jp].x / 1e6, j2[jp].y / 1e6)
            sch.label_mm(sig_net, 176.53, r_elem["2"].y / 1e6, angle_deg=0.0, size_mm=0.90)

        # Wire cold-boot `OE` (`u2["12"]`)
        stub_label(sch, r9["1"], "+1V8_FILT", "U", 2.54)
        sch.wire(r9["2"], r10["1"])
        oe_y = round(0.5 * (r9["2"].y + r10["1"].y) / 1e6, 4)
        sch.wire_ortho(u2["12"], v2n(r9["2"].x, int(round(oe_y * 1e6))), hv_first=False)
        sch.junction_mm(r9["2"].x / 1e6, oe_y)
        sch.wire_mm(r9["2"].x / 1e6, oe_y, c3["1"].x / 1e6, oe_y)
        sch.wire_mm(c3["1"].x / 1e6, oe_y, c3["1"].x / 1e6, c3["1"].y / 1e6)
        stub_gnd(sch, r10["2"], "D", 2.54)
        stub_gnd(sch, c3["2"], "D", 2.54)

        # Wire LogicTracer `100R` probe resistors -> `J3`
        for r_elem, in_net, jp, out_net, jvx in (
            (r11, "IO8_ENV", "1", "GP2_ENV", 195.58),
            (r12, "IO13_TLAST", "2", "GP3_TLAST", None),
            (r13, "IO11_UDP", "3", "GP4_UDP", 190.50),
            (r14, "IO12_CFAR", "4", "GP5_CFAR", 193.04),
        ):
            stub_label(sch, r_elem["1"], in_net, "L", 3.81)
            if jvx is None:
                sch.wire(r_elem["2"], j3[jp])
            else:
                sch.wire_mm(r_elem["2"].x / 1e6, r_elem["2"].y / 1e6, jvx, r_elem["2"].y / 1e6)
                sch.wire_mm(jvx, r_elem["2"].y / 1e6, jvx, j3[jp].y / 1e6)
                sch.wire_mm(jvx, j3[jp].y / 1e6, j3[jp].x / 1e6, j3[jp].y / 1e6)
            sch.label_mm(out_net, 140.97, r_elem["2"].y / 1e6, angle_deg=0.0, size_mm=0.95)
        stub_gnd(sch, j3["5"], "D", 2.54)
        sch.finish()

        # --- FR4 Perfboard Layout (`SKV230`: `24 x 18` holes) ---
        brd.sync_from_schematic()
        pf = PerfboardPcbHelper(brd, board_code)

        pf.place_grid("J1", 1, 5, ref_dx=2.4, ref_dy=-2.6)
        pf.place_grid("J2", 24, 5, ref_dx=-2.4, ref_dy=-2.6)
        pf.place_grid("J3", 10, 18, ref_dx=5.1, ref_dy=-2.6)

        pf.place_grid("U2", 10, 4, ref_dx=6.35, ref_dy=-2.6, body_span=(-1, -1, 6, 10))

        pf.place_grid("FB1", 3, 2, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("C1", 6, 2, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("R1", 5, 5, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("R2", 5, 7, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("R3", 5, 9, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("R4", 5, 11, ref_dx=2.5, ref_dy=-1.95)

        pf.place_grid("FB2", 20, 2, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("C2", 17, 2, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("R5", 18, 5, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("R6", 18, 7, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("R7", 18, 9, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("R8", 18, 11, ref_dx=2.5, ref_dy=-1.95)

        pf.place_grid("R9", 17, 14, ref_dx=-2.1, ref_dy=2.5)
        pf.place_grid("R10", 19, 14, ref_dx=0.0, ref_dy=-2.0)
        pf.place_grid("C3", 21, 14, ref_dx=2.1, ref_dy=2.5)

        pf.place_grid("R11", 3, 14, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("R12", 3, 16, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("R13", 7, 14, ref_dx=2.5, ref_dy=-1.95)
        pf.place_grid("R14", 7, 16, ref_dx=2.5, ref_dy=-1.95)

        pf.commit_and_index()
        pf.route_all_nets(
            priority_clk_nets=["IO10_1PPS", "J31_9_1PPS", "IO9_WAKE", "J31_7_WAKE"],
            power_nets=["+3V3_IN", "+1V8_IN", "+1V8_FILT"],
        )
        n_sig_vias, n_gnd_vias = pf.finish_with_gnd_pour_and_stitching()

        pure_pcb = pp.read_bytes()
        brd.place_mechanical(bench_fp, "H99", ox, oy)
        brd.board.save()
        render_bench_3d_png(pp, IMG_DIR / "pynq-sdr-p3-orin-3d.png", rotate="-32,0,20", zoom=0.22, pivot_cm="0.55,-0.2,0")

    pp.write_bytes(pure_pcb)
    verify_board_strict(sp, pp, fr4_origin=(ox, oy))
    export_outputs_local(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "pynq-sdr-p3-hetero-sync-schematic.png",
        board_png_specs=[],
    )
    return {"name": stem, "board": board_code, "size_mm": (70, 50), "sig_vias": n_sig_vias, "gnd_vias": n_gnd_vias}


# ---------------------------------------------------------------------------
# Main Sequential Pipeline
# ---------------------------------------------------------------------------


def main() -> None:
    plib.build_all()

    builders = [
        build_p1_xadc,
        build_p1_ad9226,
        build_p2_vna_tx,
        build_p2_uhf_4ghz,
        build_p3_hetero_sync,
    ]
    only = {a for a in sys.argv[1:] if not a.startswith("--")}
    results = []
    try:
        for fn in builders:
            tag = fn.__name__.replace("build_", "").replace("_", "-")
            if only and tag not in only and fn.__name__ not in only:
                continue
            print(f"\n>>> Building, Verifying & Exporting [{tag}] ...")
            info = fn()
            wiring3d11.process(info["name"], render="--skip-3d" not in sys.argv)
            print(
                f"    PASS [{info['name']}] on {info['board']} ({info['size_mm'][0]}x{info['size_mm'][1]} mm, "
                f"{info['sig_vias']} sig vias, {info['gnd_vias']} GND vias): 0 ERC | 0 DRC | 0 Parity | 0 Off-Grid"
            )
            results.append(info)
    finally:
        if SCRATCH_DIR.exists():
            shutil.rmtree(SCRATCH_DIR)

    print("\n=== ALL PYNQ_SDR KICAD 11 FR4 PERFBOARD PROJECTS VERIFIED & EXPORTED ===")
    for r in results:
        print(
            f"  - {r['name']} [{r['board']} {r['size_mm'][0]}x{r['size_mm'][1]} mm]: "
            f"{r['sig_vias']} signal vias, {r['gnd_vias']} GND stitching vias"
        )


if __name__ == "__main__":
    main()
