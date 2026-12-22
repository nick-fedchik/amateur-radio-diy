#!/usr/bin/env python3
"""Native KiCad 11 (`kipy` IPC) generator for Radio_Circuits Parts 1 & 2 (4 breadboard labs).

Projects built, strictly verified (`0 ERC`, `0 DRC`, `0 unconnected`, `0 --schematic-parity`,
`0 off-grid vias`), and exported (`docs/kicad11/*` + `Radio_Circuits/img/*`):
  1. `part1-lab1` (`docs_base="part1-lab1-static"`, `proj_ns="p1l1"`, Global BB-801)
  2. `part1-lab2` (`docs_base="part1-lab2-tuned"`,  `proj_ns="p1l2"`, Global BB-801)
  3. `part2-lab1` (`docs_base="part2-lab1-beacon"`, `proj_ns="p2l1"`, Global BB-801)
  4. `part2-lab2` (`docs_base="part2-lab2-adc-agc"`, `proj_ns="p2l2"`, Global BB-102)

Run exclusively with:
  /home/mfedchyk/opt/kicad-11/venv/bin/python Radio_Circuits/schematics/build_p1_p2_kipy11.py
"""

from __future__ import annotations

import os
import pathlib
import shutil
import sys
import tempfile
import uuid
from collections import defaultdict
from typing import Dict, List, Optional, Sequence, Tuple

SCHEM_ROOT = pathlib.Path(__file__).resolve().parent
REPO_ROOT = SCHEM_ROOT.parent.parent
if str(SCHEM_ROOT) not in sys.path:
    sys.path.insert(0, str(SCHEM_ROOT))

# Keep all temporary files and kipy AF_UNIX sockets inside workspace (never /tmp),
# using a short path under REPO_ROOT so AF_UNIX sun_path (<108 bytes) never overflows.
WORK_TMP = REPO_ROOT / ".kipy_p1p2"
WORK_TMP.mkdir(parents=True, exist_ok=True)
tempfile.tempdir = str(WORK_TMP)

from kipy.proto.board.board_types_pb2 import BoardLayer as BL
from kipy.proto.schematic.schematic_types_pb2 import SchematicLabelSpinStyle, SchematicSymbolOrientation as SSO
from kipy.schematic_types import LocalLabel
from kipy.server import KiCadServer


def _workspace_socket_path() -> str:
    WORK_TMP.mkdir(parents=True, exist_ok=True)
    return str(WORK_TMP / f"k-{os.getpid()}-{uuid.uuid4().hex[:6]}.sock")


KiCadServer._generate_socket_path = staticmethod(_workspace_socket_path)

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
    hide_ref: bool = False,
    hide_val: bool = False,
    exclude_board: bool = False,
    exclude_bom: bool = False,
):
    """Keep `Reference` & `Value` horizontal (`0 deg` world) even when symbol is `SSO_90`/`SSO_270`."""
    if not ref.startswith("#") and not ref[-1].isdigit():
        raise ValueError(f"Reference {ref!r} must end with a digit (KiCad 11 rule)")
    pos = v2(x_mm, y_mm)
    inst = self.sch.place_symbol_from_library(lib_id, pos, orientation=ori, reference=ref)
    raw_pins = [(p.number, p.position.x, p.position.y) for p in inst.definition.pins]

    pin_map = {}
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

    inst.reference_field.visible = not hide_ref
    inst.reference_field.text.attributes.angle = rel_txt_ang
    if ref_off is not None:
        inst.reference_field.text.position = v2(x_mm + ref_off[0], y_mm + ref_off[1])

    inst.value_field.visible = not hide_val
    inst.value_field.text.attributes.angle = rel_txt_ang
    if val_off is not None:
        inst.value_field.text.position = v2(x_mm + val_off[0], y_mm + val_off[1])

    inst.proto.ClearField("definition")
    self.sch.update_items([inst])
    return pin_map


KipySchematic.place = _fixed_kipy_place  # type: ignore[method-assign]


def _fixed_label(self: KipySchematic, name: str, pt, angle_deg: float = 0.0, size_mm: float = 1.20) -> None:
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


KipySchematic.label = _fixed_label  # type: ignore[method-assign]
from radiocourse_lib11 import (
    COL_UNITS,
    PITCH,
    PRETTY_DIR,
    SYM_PATH,
    bb_edge_rect_mm,
    bb_hole_xy,
    build_all as build_radiocourse_libs,
    make_jumper_fp11,
)

RADIO_DIR = SCHEM_ROOT.parent
IMG_DIR = RADIO_DIR / "img"
BB: Tuple[float, float] = (30.0, 20.0)

EXTRA_SYM_LIBS = [("RadioCourse", SYM_PATH)]
EXTRA_FP_LIBS = [("RadioCourse", PRETTY_DIR)]

# Authentic AF-200 PTFE jumper insulation colors (sRGB)
CLR_RED = (0.86, 0.15, 0.15)
CLR_BLACK = (0.16, 0.17, 0.20)
CLR_BLUE = (0.16, 0.44, 0.84)
CLR_YELLOW = (0.92, 0.72, 0.10)
CLR_GREEN = (0.14, 0.64, 0.28)
CLR_ORANGE = (0.90, 0.46, 0.12)
CLR_PURPLE = (0.56, 0.26, 0.78)

UNIT_TO_COL = {u: c for c, u in COL_UNITS.items()}


def has_bb_rail_hole(max_rows: int, row: int) -> bool:
    if max_rows == 30:
        return (1 <= row <= 30) and (row % 6 != 0)
    if max_rows == 63:
        if row in (1, 32, 63) or not (1 <= row <= 63):
            return False
        pos_in_60 = row - 2
        local = pos_in_60 if pos_in_60 < 30 else (pos_in_60 - 31)
        return (local % 6) != 5
    raise ValueError(f"Unsupported breadboard max_rows={max_rows}")


def xy_to_bb_hole(origin_xy: Tuple[float, float], x_mm: float, y_mm: float, max_rows: int) -> Tuple[str, int]:
    u_f = (x_mm - origin_xy[0]) / PITCH
    r_f = (y_mm - origin_xy[1]) / PITCH + 1.0
    u = int(round(u_f))
    r = int(round(r_f))
    if abs(u_f - u) > 0.02 or abs(r_f - r) > 0.02 or u not in UNIT_TO_COL or not (1 <= r <= max_rows):
        raise AssertionError(f"Pad at ({x_mm:.3f}, {y_mm:.3f}) is off breadboard grid (u={u_f:.3f}, r={r_f:.3f})")
    col = UNIT_TO_COL[u]
    if col in ("+L", "-L", "+R", "-R") and not has_bb_rail_hole(max_rows, r):
        raise AssertionError(f"Pad at {col}{r} lands on a skipped power-rail gap on {max_rows}-row breadboard!")
    return col, r


def route_breadboard_strips(brd: KipyBoard, origin_xy: Tuple[float, float], max_rows: int) -> List[Tuple[str, str]]:
    """Validate 0 hole collisions & 0 strip shorts, and route B.Cu spring strips automatically."""
    hole_owner: Dict[Tuple[str, int], str] = {}
    strip_pads: Dict[Tuple[str, str, int], List[Tuple[float, float, str, str, str]]] = defaultdict(list)

    for (ref, pnum), pad in sorted(brd.pads.items()):
        if ref == "H1":
            continue
        px, py = round(pad.position.x / 1e6, 4), round(pad.position.y / 1e6, 4)
        col, row = xy_to_bb_hole(origin_xy, px, py, max_rows)
        tag = f"{ref}.{pnum}"
        if (col, row) in hole_owner:
            raise AssertionError(f"Breadboard hole collision at {col}{row}: {hole_owner[(col, row)]} vs {tag}")
        hole_owner[(col, row)] = tag

        net_name = pad.net.name if pad.net else ""
        if col in ("a", "b", "c", "d", "e"):
            skey = ("strip_L", "L", row)
        elif col in ("f", "g", "h", "i", "j"):
            skey = ("strip_R", "R", row)
        elif max_rows == 63:
            half = "T" if row <= 31 else "B"
            skey = ("rail", f"{col}_{half}", 0)
        else:
            skey = ("rail", col, 0)
        strip_pads[skey].append((px, py, ref, pnum, net_name))

    placements_summary: List[Tuple[str, str]] = []
    by_ref: Dict[str, List[Tuple[str, str, int]]] = defaultdict(list)
    for (col, row), tag in hole_owner.items():
        rname, pnum = tag.split(".", 1)
        by_ref[rname].append((pnum, col, row))
    for rname in sorted(by_ref):
        pins_str = ", ".join(f"{pn}:{c}{r}" for pn, c, r in sorted(by_ref[rname], key=lambda t: (len(t[0]), t[0])))
        placements_summary.append((rname, pins_str))

    for skey, items in sorted(strip_pads.items()):
        non_empty_nets = {it[4] for it in items if it[4]}
        empty_items = [f"{it[2]}.{it[3]}" for it in items if not it[4]]
        if len(non_empty_nets) > 1:
            detail = ", ".join(f"{it[2]}.{it[3]}({it[4]})" for it in items)
            raise AssertionError(f"SHORT CIRCUIT in breadboard strip {skey}: {detail}")
        if non_empty_nets and empty_items:
            detail = ", ".join(f"{it[2]}.{it[3]}({it[4] or 'NC'})" for it in items)
            raise AssertionError(f"Active net touches unconnected/unused pin in strip {skey}: {detail}")
        if len(items) < 2 or not non_empty_nets:
            continue
        kind = skey[0]
        ordered = sorted(items, key=lambda it: (it[0], it[1]) if kind.startswith("strip") else (it[1], it[0]))
        for i in range(len(ordered) - 1):
            _, _, r1, p1, _ = ordered[i]
            _, _, r2, p2, _ = ordered[i + 1]
            brd.connect_pads_ortho(r1, p1, r2, p2, layer=BL.BL_B_Cu, width_mm=0.50)

    return placements_summary


def make_jumpers(
    proj_ns: str,
    specs: Sequence[Tuple[str, Tuple[str, int], Tuple[str, int], Tuple[float, float, float], float]],
    max_rows: int = 30,
) -> Dict[str, Tuple[str, Tuple[float, float], Tuple[float, float]]]:
    """Generate per-project 3D PTFE jumper footprints before opening KiCad project."""
    out: Dict[str, Tuple[str, Tuple[float, float], Tuple[float, float]]] = {}
    for ref, (c1, r1), (c2, r2), rgb, z_arch in specs:
        p1 = bb_hole_xy(BB, c1, r1, max_rows)
        p2 = bb_hole_xy(BB, c2, r2, max_rows)
        fp_id = make_jumper_fp11(proj_ns, ref, p1, p2, color_rgb=rgb, z_arch=z_arch)
        out[ref] = (fp_id, p1, p2)
    return out


def place_nt(sch: KipySchematic, ref: str, fp_id: str, x_mm: float, y_mm: float, ori: SSO.ValueType = SSO.SSO_0) -> Dict:
    """Place a schematic-transparent inline jumper net-tie (`Device:NetTie_2`)."""
    return sch.place("Device:NetTie_2", ref, "AF-200", x_mm, y_mm, ori=ori, footprint=fp_id, hide_ref=True, hide_val=True)


def place_tp_up(sch: KipySchematic, ref: str, val: str, x_mm: float, y_mm: float) -> None:
    """Place a test point stub extending 2.54 mm upward from wire node `(x_mm, y_mm)`."""
    tp = sch.place(
        "Connector:TestPoint",
        ref,
        val,
        x_mm,
        y_mm - g(1),
        ori=SSO.SSO_0,
        footprint="RadioCourse:PinHeader_1x01_Post",
        ref_off=(2.2, -3.6),
        val_off=(2.2, -1.8),
    )
    sch.wire(v2(x_mm, y_mm), tp["1"])


# ===========================================================================
# 1. PART 1 LAB 1 — Fixed-Frequency ~723 kHz AM Receiver + Hertz Detector
# ===========================================================================


def build_part1_lab1() -> List[Tuple[str, str]]:
    proj_ns = "p1l1"
    proj_dir = SCHEM_ROOT / "part1-lab1"
    stem = "part1-lab1"
    docs_base = "part1-lab1-static"

    jw_specs = [
        ("JW1", ("b", 2), ("-L", 2), CLR_BLACK, 2.0),   # J2(-) -> -L
        ("JW2", ("e", 4), ("+L", 4), CLR_RED, 2.4),     # SA1 COM -> +L
        ("JW3", ("a", 7), ("-L", 7), CLR_BLACK, 2.0),   # HL1(K) -> -L
        ("JW4", ("+L", 1), ("+R", 1), CLR_RED, 2.6),    # +L -> +R top rail bridge
        ("JW5", ("-L", 29), ("-R", 29), CLR_BLACK, 2.6),# -L -> -R bottom rail bridge
        ("JW6", ("a", 11), ("-L", 11), CLR_BLACK, 2.0), # Tank GND -> -L
        ("JW7", ("j", 11), ("-R", 11), CLR_BLACK, 2.0), # Detector RC GND -> -R
        ("JW8", ("f", 13), ("b", 26), CLR_YELLOW, 3.4), # AF out -> PAM8403 LIN
        ("JW9", ("+L", 25), ("a", 25), CLR_RED, 2.2),   # +L -> PAM8403 VDD
        ("JW10", ("a", 27), ("-L", 27), CLR_BLACK, 2.0),# PAM8403 GND -> -L
        ("JW11", ("h", 27), ("h", 26), CLR_GREEN, 2.2), # PAM8403 ROUT- -> J3(2)
    ]
    jws = make_jumpers(proj_ns, jw_specs)

    with open_project_pair(proj_dir, stem, EXTRA_SYM_LIBS, EXTRA_FP_LIBS) as (_, sch, brd, sp, pp):
        sch.place("RadioCourse:Mechanical_Sync", "H1", "BB-801", g(6), g(6), footprint="RadioCourse:Global_BB801", hide_ref=True, hide_val=True)

        # Section boxes (A4 landscape safe area x=g(8)..g(112), y=g(8)..g(66))
        sch.section_box(g(8), g(10), g(50), g(43), "1. Антена та коливальний LC-контур (~723 кГц)")
        sch.section_box(g(52), g(10), g(82.5), g(43), "2. Детектор і ФНЧ обвідної")
        sch.section_box(g(83.5), g(10), g(113), g(43), "3. Підсилювач ЗЧ (BTL)")
        sch.section_box(g(8), g(46), g(79), g(66), "4. Живлення 3,6–4,5 В, індикація та розв'язка шин")

        # --- Stage 1: Antenna + C1 + L1 || C2 ---
        wa1 = sch.place("Device:Antenna", "WA1", "Дріт 3–5 м", g(10), g(17), exclude_board=True, ref_off=(6.2, -3.6), val_off=(9.2, -1.0))
        j1 = sch.place("Connector_Generic:Conn_01x01", "J1", "ANT", g(19), g(23), footprint="RadioCourse:PinHeader_1x01_Post", ref_off=(0.0, -3.0), val_off=(0.0, 3.0))
        c1 = sch.place("Device:C", "C1", "47 пФ NP0", g(25.5), g(23), ori=SSO.SSO_90, footprint="RadioCourse:C_Disc_Span2V", ref_off=(0.0, -3.2), val_off=(0.0, 3.4))
        sch.wire(wa1["1"], v2(g(10), g(23)))
        sch.wire(v2(g(10), g(23)), j1["1"])
        sch.junction_mm(g(10), g(23))
        sch.wire(v2(g(10), g(23)), c1["1"])

        l1 = sch.place("Device:L_Ferrite", "L1", "220 мкГн", g(34), g(28.5), ori=SSO.SSO_0, footprint="RadioCourse:L_Choke_Span1V", ref_off=(-5.2, -1.2), val_off=(-6.6, 1.4))
        c2 = sch.place("Device:C", "C2", "220 пФ NP0", g(42), g(28.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1V", ref_off=(5.2, -1.2), val_off=(7.2, 1.4))

        sch.wire(c1["2"], v2(g(42), g(23)))
        sch.wire(v2(g(34), g(23)), l1["1"])
        sch.junction_mm(g(34), g(23))
        sch.wire(v2(g(42), g(23)), c2["1"])
        sch.junction_mm(g(42), g(23))

        # Tank bottom -> JW6 -> GND
        sch.wire(l1["2"], v2(g(34), g(34)))
        sch.wire(c2["2"], v2(g(42), g(34)))
        sch.wire_mm(g(34), g(34), g(42), g(34))
        sch.junction_mm(g(38), g(34))
        jw6 = place_nt(sch, "JW6", jws["JW6"][0], g(38), g(36), ori=SSO.SSO_270)
        sch.wire(v2(g(38), g(34)), jw6["1"])
        gnd_t1 = sch.power("GND", g(38), g(39))
        sch.wire(jw6["2"], gnd_t1)

        # --- Stage 2: BAT41 Detector + R1 || C3 + C4 ---
        vd1 = sch.place("Device:D_Schottky", "VD1", "BAT41", g(55.5), g(23), ori=SSO.SSO_180, footprint="RadioCourse:D_DO35_Span3H", ref_off=(0.0, -3.4), val_off=(0.0, 3.6))
        sch.wire(v2(g(42), g(23)), vd1["2"])

        place_tp_up(sch, "TP1", "DET", g(60), g(23))
        r1 = sch.place("Device:R", "R1", "47 кОм", g(64), g(28.5), ori=SSO.SSO_0, footprint="RadioCourse:R_Axial_Span1V", ref_off=(-5.0, -1.2), val_off=(-5.8, 1.4))
        c3 = sch.place("Device:C", "C3", "1 нФ NP0", g(70), g(28.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1V", ref_off=(5.0, -1.2), val_off=(6.6, 1.4))
        c4 = sch.place("Device:C", "C4", "1 мкФ", g(76.5), g(23), ori=SSO.SSO_90, footprint="RadioCourse:C_Disc_Span3V", ref_off=(0.0, -3.2), val_off=(0.0, 3.4))

        sch.wire(vd1["1"], c4["1"])
        sch.junction_mm(g(60), g(23))
        sch.wire(v2(g(64), g(23)), r1["1"])
        sch.junction_mm(g(64), g(23))
        sch.wire(v2(g(70), g(23)), c3["1"])
        sch.junction_mm(g(70), g(23))

        sch.wire(r1["2"], v2(g(64), g(34)))
        sch.wire(c3["2"], v2(g(70), g(34)))
        sch.wire_mm(g(64), g(34), g(70), g(34))
        sch.junction_mm(g(67), g(34))
        jw7 = place_nt(sch, "JW7", jws["JW7"][0], g(67), g(36), ori=SSO.SSO_270)
        sch.wire(v2(g(67), g(34)), jw7["1"])
        jw5 = place_nt(sch, "JW5", jws["JW5"][0], g(67), g(39), ori=SSO.SSO_90)
        sch.wire(jw7["2"], jw5["2"])
        gnd_det = sch.power("GND", g(67), g(41))
        sch.wire(jw5["1"], gnd_det)

        # --- Stage 3: AF Test Point + JW8 + PAM8403 + Speaker ---
        place_tp_up(sch, "TP2", "AF", g(80), g(23))
        jw8 = place_nt(sch, "JW8", jws["JW8"][0], g(85), g(23), ori=SSO.SSO_0)
        sch.wire(c4["2"], jw8["1"])
        sch.junction_mm(g(80), g(23))

        u1 = sch.place("RadioCourse:PAM8403", "U1", "PAM8403", g(94), g(23), footprint="RadioCourse:Module_PAM8403", ref_off=(0.0, -9.2), val_off=(0.0, 9.2))
        sch.wire(jw8["2"], u1["2"])

        # PAM8403 exact pins at (g(94), g(23)): 1=VDD(g(90),g(21)), 2=LIN(g(90),g(23)), 3=GND(g(90),g(25)), 4=ROUT+(g(98),g(22)), 5=ROUT-(g(98),g(24))
        jw9 = place_nt(sch, "JW9", jws["JW9"][0], g(87), g(21), ori=SSO.SSO_0)
        sch.wire(jw9["2"], u1["1"])
        pf_u1v = sch.pwr_flag(g(90), g(18))
        sch.wire(pf_u1v, u1["1"])
        sch.junction_mm(g(90), g(21))
        vcc_u1 = sch.power("VCC", g(85), g(18))
        sch.wire_ortho(vcc_u1, jw9["1"], hv_first=False)

        jw10 = place_nt(sch, "JW10", jws["JW10"][0], g(90), g(28), ori=SSO.SSO_270)
        sch.wire(u1["3"], jw10["1"])
        pf_u1g = sch.pwr_flag(g(87), g(25))
        sch.wire(pf_u1g, u1["3"])
        sch.junction_mm(g(90), g(25))
        gnd_u1 = sch.power("GND", g(90), g(31))
        sch.wire(jw10["2"], gnd_u1)

        j3 = sch.place("Connector_Generic:Conn_01x02", "J3", "SPK", g(106), g(22), footprint="RadioCourse:PinHeader_1x02_V", ref_off=(0.0, -3.2), val_off=(0.0, 5.2))
        ba1 = sch.place("Device:Speaker", "BA1", "8 Ом", g(110), g(22), exclude_board=True, ref_off=(1.8, -3.2), val_off=(1.8, 5.2))
        sch.wire(u1["4"], j3["1"])
        sch.wire(j3["1"], ba1["1"])
        sch.junction(j3["1"])
        jw11 = place_nt(sch, "JW11", jws["JW11"][0], g(102), g(24), ori=SSO.SSO_0)
        sch.wire(u1["5"], jw11["1"])
        sch.wire_ortho(jw11["2"], j3["2"], hv_first=False)
        sch.wire(j3["2"], ba1["2"])
        sch.junction(j3["2"])

        # --- Stage 4: Battery GB1 + J2 + SA1 + LED HL1 + Decoupling C5, C6 ---
        gb1 = sch.place("Device:Battery", "GB1", "3,6–4,5 В", g(15), g(54), ori=SSO.SSO_180, exclude_board=True, ref_off=(-4.4, -1.2), val_off=(-5.2, 1.4))
        j2 = sch.place("Connector_Generic:Conn_01x02", "J2", "BAT", g(22), g(55), footprint="RadioCourse:PinHeader_1x02_V", ref_off=(0.0, -3.0), val_off=(0.0, 5.2))
        sch.wire(gb1["1"], j2["2"])
        sch.wire_ortho(gb1["2"], v2(g(18), g(55)), hv_first=True)
        sch.wire(v2(g(18), g(55)), j2["1"])

        jw1 = place_nt(sch, "JW1", jws["JW1"][0], g(18), g(60), ori=SSO.SSO_270)
        sch.wire(v2(g(18), g(55)), jw1["1"])
        sch.junction_mm(g(18), g(55))
        gnd_bat = sch.power("GND", g(18), g(64))
        sch.wire(jw1["2"], gnd_bat)
        pf_gnd = sch.pwr_flag(g(21), g(62))
        sch.wire_ortho(pf_gnd, v2(g(18), g(62)))
        sch.junction_mm(g(18), g(62))

        sa1 = sch.place("Switch:SW_SPDT", "SA1", "KLS7-P8.5", g(28), g(57), mirror_y=True, footprint="RadioCourse:SW_SPDT_3Row_V", ref_off=(0.0, -4.5), val_off=(0.0, 4.8))
        sch.wire(j2["2"], sa1["1"])
        sch.junction(j2["2"])
        sch.nc(sa1["3"])

        # SA1.2 -> R2/HL1 AND JW2 -> VCC (+L) -> JW4 -> +R (C5, C6)
        r2 = sch.place("Device:R", "R2", "1 кОм", g(38), g(54.5), ori=SSO.SSO_0, footprint="RadioCourse:R_Axial_Span2V", ref_off=(4.4, -1.1), val_off=(4.8, 1.3))
        hl1 = sch.place("Device:LED", "HL1", "Зелений", g(38), g(59.5), ori=SSO.SSO_90, footprint="RadioCourse:LED_5mm_Grn_V", ref_off=(5.0, -1.1), val_off=(5.8, 1.3))
        jw3 = place_nt(sch, "JW3", jws["JW3"][0], g(38), g(63), ori=SSO.SSO_270)
        gnd_led = sch.power("GND", g(38), g(65))
        sch.wire_ortho(sa1["2"], v2(g(38), g(52)), hv_first=False)
        sch.wire(v2(g(38), g(52)), r2["1"])
        sch.wire(r2["2"], hl1["2"])
        sch.wire(hl1["1"], jw3["1"])
        sch.wire(jw3["2"], gnd_led)

        jw2 = place_nt(sch, "JW2", jws["JW2"][0], g(45), g(52), ori=SSO.SSO_0)
        sch.wire(v2(g(38), g(52)), jw2["1"])
        sch.junction_mm(g(38), g(52))
        vcc_main = sch.power("VCC", g(50), g(49))
        pf_vcc = sch.pwr_flag(g(53), g(49))
        sch.wire_ortho(jw2["2"], v2(g(50), g(52)))
        sch.wire(vcc_main, v2(g(50), g(52)))
        sch.junction_mm(g(50), g(52))
        sch.wire_ortho(pf_vcc, v2(g(50), g(52)), hv_first=False)

        jw4 = place_nt(sch, "JW4", jws["JW4"][0], g(57), g(52), ori=SSO.SSO_0)
        sch.wire(v2(g(50), g(52)), jw4["1"])

        c5 = sch.place("Device:C_Polarized", "C5", "100 мкФ", g(62), g(56.5), ori=SSO.SSO_0, footprint="RadioCourse:CP_Radial_Span1H", ref_off=(3.2, -1.2), val_off=(3.2, 1.4))
        c6 = sch.place("Device:C", "C6", "100 нФ", g(71), g(56.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1H", ref_off=(5.0, -1.2), val_off=(5.8, 1.4))
        sch.wire(jw4["2"], v2(g(71), g(52)))
        sch.wire(v2(g(62), g(52)), c5["1"])
        sch.junction_mm(g(62), g(52))
        sch.wire(v2(g(71), g(52)), c6["1"])

        # C5.2 and C6.2 sit on -R rail (same net as JW7.2 / JW5.2: label "GND_R")
        sch.wire(c5["2"], v2(g(62), g(61)))
        sch.wire(c6["2"], v2(g(71), g(61)))
        sch.wire_mm(g(62), g(61), g(71), g(61))
        sch.junction_mm(g(67), g(61))
        sch.label("GND_R", v2(g(67), g(61)), angle_deg=0)
        sch.label("GND_R", jw7["2"], angle_deg=0)
        sch.junction(jw7["2"])

        sch.finish()

        # --- Breadboard Placement (`Global_BB801`) ---
        brd.sync_from_schematic()
        brd.place_fp("H1", BB[0], BB[1], hide_ref=True)
        brd.edge_rect(*bb_edge_rect_mm(BB, 30))

        brd.place_fp("J2", *bb_hole_xy(BB, "a", 2), ref_dx=-2.6, ref_dy=1.3)
        brd.place_fp("SA1", *bb_hole_xy(BB, "c", 3), ref_dx=7.62, ref_dy=2.5)
        brd.place_fp("R2", *bb_hole_xy(BB, "b", 4), ref_dx=-5.1, ref_dy=2.5)
        brd.place_fp("HL1", *bb_hole_xy(BB, "d", 6), ref_dx=5.1, ref_dy=1.3)
        brd.place_fp("C5", *bb_hole_xy(BB, "+R", 5), ref_dx=-3.4, ref_dy=0.0)
        brd.place_fp("C6", *bb_hole_xy(BB, "+R", 8), ref_dx=-3.4, ref_dy=0.0)

        brd.place_fp("J1", *bb_hole_xy(BB, "a", 8), ref_dx=-3.2, ref_dy=0.0)
        brd.place_fp("C1", *bb_hole_xy(BB, "b", 8), ref_dx=-5.1, ref_dy=3.8)
        brd.place_fp("L1", *bb_hole_xy(BB, "c", 10), ref_dx=-2.5, ref_dy=5.2)
        brd.place_fp("C2", *bb_hole_xy(BB, "d", 10), ref_dx=2.5, ref_dy=5.2)

        brd.place_fp("VD1", *bb_hole_xy(BB, "f", 10), angle_deg=180.0, ref_dx=-2.54, ref_dy=-3.2)
        brd.place_fp("R1", *bb_hole_xy(BB, "g", 10), ref_dx=-2.5, ref_dy=5.2)
        brd.place_fp("C3", *bb_hole_xy(BB, "h", 10), ref_dx=0.0, ref_dy=-3.0)
        brd.place_fp("C4", *bb_hole_xy(BB, "i", 10), ref_dx=0.0, ref_dy=9.8)
        brd.place_fp("TP1", *bb_hole_xy(BB, "j", 10), ref_dx=3.4, ref_dy=0.0)
        brd.place_fp("TP2", *bb_hole_xy(BB, "j", 13), ref_dx=3.4, ref_dy=0.0)

        brd.place_fp("U1", *bb_hole_xy(BB, "e", 25), ref_dx=2.54, ref_dy=-3.2)
        brd.place_fp("J3", *bb_hole_xy(BB, "j", 25), ref_dx=3.2, ref_dy=1.3)

        for ref, (_, p1, _) in jws.items():
            brd.place_fp(ref, p1[0], p1[1], hide_ref=True)

        brd.commit_placements()
        summary = route_breadboard_strips(brd, BB, 30)
        brd.finish()

    verify_erc_and_drc(sp, pp, fr4_grid_origin_mm=BB, fr4_pitch_mm=2.54)
    export_project_outputs(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / f"{docs_base}-schematic.png",
        board_png_specs=[(IMG_DIR / f"{docs_base}-breadboard.png", None)],
        render_3d_specs=[{"out_png": IMG_DIR / f"{docs_base}-breadboard-3d.png", "rotate": "-32,0,24", "zoom": 1.0}],
    )
    return summary


# ===========================================================================
# 2. PART 1 LAB 2 — Varactor-Tuned AM Receiver (MV209 + RV1 + RV2 + PAM8403)
# ===========================================================================


def build_part1_lab2() -> List[Tuple[str, str]]:
    proj_ns = "p1l2"
    proj_dir = SCHEM_ROOT / "part1-lab2"
    stem = "part1-lab2"
    docs_base = "part1-lab2-tuned"

    jw_specs = [
        ("JW1", ("b", 2), ("-L", 2), CLR_BLACK, 2.0),     # J2(-) -> -L
        ("JW2", ("e", 4), ("+L", 4), CLR_RED, 2.4),       # SA1 COM -> +L
        ("JW3", ("a", 7), ("-L", 7), CLR_BLACK, 2.0),     # HL1(K) -> -L
        ("JW4", ("+L", 1), ("+R", 1), CLR_RED, 2.6),      # +L -> +R top rail bridge
        ("JW5", ("-L", 29), ("-R", 29), CLR_BLACK, 2.6),  # -L -> -R bottom rail bridge
        ("JW6", ("a", 11), ("-L", 11), CLR_BLACK, 2.0),   # Tank GND -> -L
        ("JW7", ("a", 14), ("-L", 14), CLR_BLACK, 2.0),   # VD2(A) GND -> -L
        ("JW8", ("+L", 17), ("a", 17), CLR_RED, 2.2),     # +L -> RV1(1)
        ("JW9", ("a", 19), ("-L", 19), CLR_BLACK, 2.0),   # RV1(3) -> -L
        ("JW10", ("j", 11), ("-R", 11), CLR_BLACK, 2.0),  # Detector RC GND -> -R
        ("JW11", ("g", 13), ("f", 17), CLR_BLUE, 2.8),    # C4 AF -> RV2(1)
        ("JW12", ("j", 19), ("-R", 19), CLR_BLACK, 2.0),  # RV2(3) -> -R
        ("JW13", ("f", 18), ("b", 26), CLR_YELLOW, 3.4),  # RV2 wiper -> PAM8403 LIN
        ("JW14", ("+L", 25), ("a", 25), CLR_RED, 2.2),    # +L -> PAM8403 VDD
        ("JW15", ("a", 27), ("-L", 27), CLR_BLACK, 2.0),  # PAM8403 GND -> -L
        ("JW16", ("h", 27), ("h", 26), CLR_GREEN, 2.2),   # PAM8403 ROUT- -> J3(2)
    ]
    jws = make_jumpers(proj_ns, jw_specs)

    with open_project_pair(proj_dir, stem, EXTRA_SYM_LIBS, EXTRA_FP_LIBS) as (_, sch, brd, sp, pp):
        sch.place("RadioCourse:Mechanical_Sync", "H1", "BB-801", g(6), g(6), footprint="RadioCourse:Global_BB801", hide_ref=True, hide_val=True)

        sch.section_box(g(7), g(9), g(55), g(44), "1. Контур та електронне налаштування (MV209 + RV1)")
        sch.section_box(g(57), g(9), g(82.5), g(44), "2. Детектор Шотткі та ФНЧ")
        sch.section_box(g(83.5), g(9), g(113), g(44), "3. Гучність (RV2) і ПЗЧ (PAM8403)")
        sch.section_box(g(7), g(47), g(77), g(66), "4. Живлення 3,6–4,5 В, індикація та розв'язка шин")

        # --- Stage 1: Antenna + LC Tank + Varicap Tuning (C7, VD2, R3, RV1, TP3) ---
        wa1 = sch.place("Device:Antenna", "WA1", "Дріт 3–5 м", g(9), g(15), exclude_board=True, ref_off=(6.2, -3.6), val_off=(9.2, -1.0))
        j1 = sch.place("Connector_Generic:Conn_01x01", "J1", "ANT", g(15.5), g(21), footprint="RadioCourse:PinHeader_1x01_Post", ref_off=(0.0, -3.0), val_off=(-0.8, 3.0))
        c1 = sch.place("Device:C", "C1", "47 пФ NP0", g(21.5), g(21), ori=SSO.SSO_90, footprint="RadioCourse:C_Disc_Span2V", ref_off=(0.0, -3.2), val_off=(0.6, 3.6))
        sch.wire(wa1["1"], v2(g(9), g(21)))
        sch.wire(v2(g(9), g(21)), j1["1"])
        sch.junction_mm(g(9), g(21))
        sch.wire(v2(g(9), g(21)), c1["1"])

        l1 = sch.place("Device:L_Ferrite", "L1", "220 мкГн", g(27), g(26.5), ori=SSO.SSO_0, footprint="RadioCourse:L_Choke_Span1V", ref_off=(-5.2, -1.2), val_off=(-6.6, 1.4))
        c2 = sch.place("Device:C", "C2", "47 пФ NP0", g(33), g(26.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1V", ref_off=(5.0, -1.2), val_off=(6.8, 1.4))
        c7 = sch.place("Device:C", "C7", "10 нФ", g(40.5), g(21), ori=SSO.SSO_90, footprint="RadioCourse:C_Disc_Span2V", ref_off=(0.0, -3.2), val_off=(0.0, 3.4))

        # Tank top runs at y=g(17) over C7 to VD1, while C7 branches at y=g(21) to VD2!
        sch.wire(c1["2"], c7["1"])
        sch.wire(v2(g(27), g(21)), l1["1"])
        sch.junction_mm(g(27), g(21))
        sch.wire(v2(g(33), g(21)), c2["1"])
        sch.junction_mm(g(33), g(21))
        sch.junction_mm(g(37), g(21))
        sch.wire_mm(g(37), g(21), g(37), g(17))

        sch.wire(l1["2"], v2(g(27), g(32)))
        sch.wire(c2["2"], v2(g(33), g(32)))
        sch.wire_mm(g(27), g(32), g(33), g(32))
        sch.junction_mm(g(30), g(32))
        jw6 = place_nt(sch, "JW6", jws["JW6"][0], g(30), g(35), ori=SSO.SSO_270)
        sch.wire(v2(g(30), g(32)), jw6["1"])
        gnd_t = sch.power("GND", g(30), g(38))
        sch.wire(jw6["2"], gnd_t)

        # Varicap VD2 (MV209, reverse biased: pin 1 K on top, pin 2 A on bottom) + TP3 + R3 + RV1
        place_tp_up(sch, "TP3", "CTRL", g(44), g(21))
        vd2 = sch.place("Device:D_Capacitance", "VD2", "MV209", g(44), g(26.5), ori=SSO.SSO_270, footprint="RadioCourse:D_DO35_Span2V", ref_off=(-4.8, -1.2), val_off=(-5.2, 1.4))
        sch.wire(c7["2"], v2(g(44), g(21)))
        sch.junction_mm(g(44), g(21))
        sch.wire(v2(g(44), g(21)), vd2["1"])
        jw7 = place_nt(sch, "JW7", jws["JW7"][0], g(44), g(35), ori=SSO.SSO_270)
        sch.wire(vd2["2"], jw7["1"])
        gnd_vd2 = sch.power("GND", g(44), g(38))
        sch.wire(jw7["2"], gnd_vd2)

        r3 = sch.place("Device:R", "R3", "100 кОм", g(49.5), g(21), ori=SSO.SSO_90, footprint="RadioCourse:R_Axial_Span6V", ref_off=(0.0, -3.2), val_off=(0.0, 3.4))
        sch.wire(v2(g(44), g(21)), r3["1"])

        rv1 = sch.place("Device:R_Potentiometer", "RV1", "10 кОм", g(51), g(33), ori=SSO.SSO_0, mirror_y=True, footprint="RadioCourse:Pot_RV09_3Row_V", ref_off=(4.6, -1.2), val_off=(5.2, 1.4))
        sch.wire_ortho(r3["2"], rv1["2"], hv_first=True)

        jw8 = place_nt(sch, "JW8", jws["JW8"][0], g(51), g(28), ori=SSO.SSO_270)
        vcc_rv1 = sch.power("VCC", g(51), g(26))
        sch.wire(vcc_rv1, jw8["1"])
        sch.wire(jw8["2"], rv1["1"])

        jw9 = place_nt(sch, "JW9", jws["JW9"][0], g(51), g(38), ori=SSO.SSO_270)
        sch.wire(rv1["3"], jw9["1"])
        gnd_rv1 = sch.power("GND", g(51), g(41))
        sch.wire(jw9["2"], gnd_rv1)

        # --- Stage 2: Schottky Detector VD1 + R1 || C3 + C4 ---
        vd1 = sch.place("Device:D_Schottky", "VD1", "BAT41", g(60.5), g(17), ori=SSO.SSO_180, footprint="RadioCourse:D_DO35_Span3H", ref_off=(0.0, -3.4), val_off=(0.0, 3.6))
        sch.wire_mm(g(37), g(17), g(59), g(17))
        sch.wire(v2(g(59), g(17)), vd1["2"])

        place_tp_up(sch, "TP1", "DET", g(64), g(17))
        r1 = sch.place("Device:R", "R1", "47 кОм", g(67), g(23.5), ori=SSO.SSO_0, footprint="RadioCourse:R_Axial_Span1V", ref_off=(-5.0, -1.2), val_off=(-5.8, 1.4))
        c3 = sch.place("Device:C", "C3", "1 нФ NP0", g(73), g(23.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1V", ref_off=(5.0, -1.2), val_off=(6.6, 1.4))
        c4 = sch.place("Device:C", "C4", "1 мкФ", g(77.5), g(17), ori=SSO.SSO_90, footprint="RadioCourse:C_Disc_Span3V", ref_off=(0.0, -3.2), val_off=(0.0, 3.4))

        sch.wire(vd1["1"], c4["1"])
        sch.junction_mm(g(64), g(17))
        sch.wire(v2(g(67), g(17)), r1["1"])
        sch.junction_mm(g(67), g(17))
        sch.wire(v2(g(73), g(17)), c3["1"])
        sch.junction_mm(g(73), g(17))

        sch.wire(r1["2"], v2(g(67), g(29)))
        sch.wire(c3["2"], v2(g(73), g(29)))
        sch.wire_mm(g(67), g(29), g(73), g(29))
        sch.junction_mm(g(70), g(29))
        jw10 = place_nt(sch, "JW10", jws["JW10"][0], g(70), g(32), ori=SSO.SSO_270)
        sch.wire(v2(g(70), g(29)), jw10["1"])
        jw5 = place_nt(sch, "JW5", jws["JW5"][0], g(70), g(36), ori=SSO.SSO_90)
        sch.wire(jw10["2"], jw5["2"])
        gnd_det = sch.power("GND", g(70), g(39))
        sch.wire(jw5["1"], gnd_det)

        # --- Stage 3: TP2 + JW11 + Volume Pot RV2 + JW13 + PAM8403 + Speaker ---
        place_tp_up(sch, "TP2", "AF", g(80.5), g(17))
        jw11 = place_nt(sch, "JW11", jws["JW11"][0], g(84), g(17), ori=SSO.SSO_0)
        sch.wire(c4["2"], jw11["1"])
        sch.junction_mm(g(80.5), g(17))

        rv2 = sch.place("Device:R_Potentiometer", "RV2", "10 кОм", g(86), g(23), ori=SSO.SSO_0, footprint="RadioCourse:Pot_RV09_3Row_V", ref_off=(-5.0, -1.2), val_off=(-5.8, 1.4))
        sch.wire_ortho(jw11["2"], rv2["1"], hv_first=True)
        jw12 = place_nt(sch, "JW12", jws["JW12"][0], g(86), g(28), ori=SSO.SSO_270)
        sch.wire(rv2["3"], jw12["1"])
        sch.label("GND_R", jw12["2"], angle_deg=0)

        jw13 = place_nt(sch, "JW13", jws["JW13"][0], g(90), g(23), ori=SSO.SSO_0)
        sch.wire(rv2["2"], jw13["1"])

        u1 = sch.place("RadioCourse:PAM8403", "U1", "PAM8403", g(98), g(23), footprint="RadioCourse:Module_PAM8403", ref_off=(0.0, -9.2), val_off=(0.0, 9.2))
        sch.wire(jw13["2"], u1["2"])

        jw14 = place_nt(sch, "JW14", jws["JW14"][0], g(91), g(21), ori=SSO.SSO_0)
        sch.wire(jw14["2"], u1["1"])
        pf_u1v = sch.pwr_flag(g(94), g(18))
        sch.wire(pf_u1v, u1["1"])
        sch.junction_mm(g(94), g(21))
        vcc_u1 = sch.power("VCC", g(89), g(18))
        sch.wire_ortho(vcc_u1, jw14["1"], hv_first=False)

        jw15 = place_nt(sch, "JW15", jws["JW15"][0], g(94), g(28), ori=SSO.SSO_270)
        sch.wire(u1["3"], jw15["1"])
        pf_u1g = sch.pwr_flag(g(91), g(25))
        sch.wire(pf_u1g, u1["3"])
        sch.junction_mm(g(94), g(25))
        gnd_u1 = sch.power("GND", g(94), g(31))
        sch.wire(jw15["2"], gnd_u1)

        j3 = sch.place("Connector_Generic:Conn_01x02", "J3", "SPK", g(108), g(22), footprint="RadioCourse:PinHeader_1x02_V", ref_off=(0.0, -3.2), val_off=(0.0, 5.2))
        ba1 = sch.place("Device:Speaker", "BA1", "8 Ом", g(111), g(22), exclude_board=True, ref_off=(1.8, -3.2), val_off=(1.8, 5.2))
        sch.wire(u1["4"], j3["1"])
        sch.wire(j3["1"], ba1["1"])
        sch.junction(j3["1"])
        jw16 = place_nt(sch, "JW16", jws["JW16"][0], g(105), g(24), ori=SSO.SSO_0)
        sch.wire(u1["5"], jw16["1"])
        sch.wire_ortho(jw16["2"], j3["2"], hv_first=False)
        sch.wire(j3["2"], ba1["2"])
        sch.junction(j3["2"])

        # --- Stage 4: Battery + Switch + LED + Decoupling ---
        gb1 = sch.place("Device:Battery", "GB1", "3,6–4,5 В", g(14), g(54), ori=SSO.SSO_180, exclude_board=True, ref_off=(-4.4, -1.2), val_off=(-5.2, 1.4))
        j2 = sch.place("Connector_Generic:Conn_01x02", "J2", "BAT", g(21), g(55), footprint="RadioCourse:PinHeader_1x02_V", ref_off=(0.0, -3.0), val_off=(0.0, 5.2))
        sch.wire(gb1["1"], j2["2"])
        sch.wire_ortho(gb1["2"], v2(g(17), g(55)), hv_first=True)
        sch.wire(v2(g(17), g(55)), j2["1"])

        jw1 = place_nt(sch, "JW1", jws["JW1"][0], g(17), g(60), ori=SSO.SSO_270)
        sch.wire(v2(g(17), g(55)), jw1["1"])
        sch.junction_mm(g(17), g(55))
        gnd_bat = sch.power("GND", g(17), g(64))
        sch.wire(jw1["2"], gnd_bat)
        pf_gnd = sch.pwr_flag(g(20), g(62))
        sch.wire_ortho(pf_gnd, v2(g(17), g(62)))
        sch.junction_mm(g(17), g(62))

        sa1 = sch.place("Switch:SW_SPDT", "SA1", "KLS7-P8.5", g(27), g(57), mirror_y=True, footprint="RadioCourse:SW_SPDT_3Row_V", ref_off=(0.0, -4.5), val_off=(0.0, 4.8))
        sch.wire(j2["2"], sa1["1"])
        sch.junction(j2["2"])
        sch.nc(sa1["3"])

        r2 = sch.place("Device:R", "R2", "1 кОм", g(37), g(54.5), ori=SSO.SSO_0, footprint="RadioCourse:R_Axial_Span2V", ref_off=(4.4, -1.1), val_off=(4.8, 1.3))
        hl1 = sch.place("Device:LED", "HL1", "Зелений", g(37), g(59.5), ori=SSO.SSO_90, footprint="RadioCourse:LED_5mm_Grn_V", ref_off=(5.0, -1.1), val_off=(5.8, 1.3))
        jw3 = place_nt(sch, "JW3", jws["JW3"][0], g(37), g(63), ori=SSO.SSO_270)
        gnd_led = sch.power("GND", g(37), g(65))
        sch.wire_ortho(sa1["2"], v2(g(37), g(52)), hv_first=False)
        sch.wire(v2(g(37), g(52)), r2["1"])
        sch.wire(r2["2"], hl1["2"])
        sch.wire(hl1["1"], jw3["1"])
        sch.wire(jw3["2"], gnd_led)

        jw2 = place_nt(sch, "JW2", jws["JW2"][0], g(44), g(52), ori=SSO.SSO_0)
        sch.wire(v2(g(37), g(52)), jw2["1"])
        sch.junction_mm(g(37), g(52))
        vcc_main = sch.power("VCC", g(49), g(49))
        pf_vcc = sch.pwr_flag(g(52), g(49))
        sch.wire_ortho(jw2["2"], v2(g(49), g(52)))
        sch.wire(vcc_main, v2(g(49), g(52)))
        sch.junction_mm(g(49), g(52))
        sch.wire_ortho(pf_vcc, v2(g(49), g(52)), hv_first=False)

        jw4 = place_nt(sch, "JW4", jws["JW4"][0], g(56), g(52), ori=SSO.SSO_0)
        sch.wire(v2(g(49), g(52)), jw4["1"])

        c5 = sch.place("Device:C_Polarized", "C5", "100 мкФ", g(61), g(56.5), ori=SSO.SSO_0, footprint="RadioCourse:CP_Radial_Span1H", ref_off=(3.2, -1.2), val_off=(3.2, 1.4))
        c6 = sch.place("Device:C", "C6", "100 нФ", g(70), g(56.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1H", ref_off=(5.0, -1.2), val_off=(5.8, 1.4))
        sch.wire(jw4["2"], v2(g(70), g(52)))
        sch.wire(v2(g(61), g(52)), c5["1"])
        sch.junction_mm(g(61), g(52))
        sch.wire(v2(g(70), g(52)), c6["1"])

        sch.wire(c5["2"], v2(g(61), g(61)))
        sch.wire(c6["2"], v2(g(70), g(61)))
        sch.wire_mm(g(61), g(61), g(70), g(61))
        sch.junction_mm(g(66), g(61))
        sch.label("GND_R", v2(g(66), g(61)), angle_deg=0)
        sch.label("GND_R", jw10["2"], angle_deg=0)
        sch.junction(jw10["2"])

        sch.finish()

        # --- Breadboard Placement (`Global_BB801`) ---
        brd.sync_from_schematic()
        brd.place_fp("H1", BB[0], BB[1], hide_ref=True)
        brd.edge_rect(*bb_edge_rect_mm(BB, 30))

        brd.place_fp("J2", *bb_hole_xy(BB, "a", 2), ref_dx=-2.6, ref_dy=1.3)
        brd.place_fp("SA1", *bb_hole_xy(BB, "c", 3), ref_dx=7.62, ref_dy=2.5)
        brd.place_fp("R2", *bb_hole_xy(BB, "b", 4), ref_dx=-5.1, ref_dy=2.5)
        brd.place_fp("HL1", *bb_hole_xy(BB, "d", 6), ref_dx=5.1, ref_dy=1.3)
        brd.place_fp("C5", *bb_hole_xy(BB, "+R", 5), ref_dx=-3.4, ref_dy=0.0)
        brd.place_fp("C6", *bb_hole_xy(BB, "+R", 8), ref_dx=-3.4, ref_dy=0.0)

        brd.place_fp("J1", *bb_hole_xy(BB, "b", 8), ref_dx=5.08, ref_dy=0.0)
        brd.place_fp("C1", *bb_hole_xy(BB, "a", 8), ref_dx=-3.2, ref_dy=0.0)
        brd.place_fp("L1", *bb_hole_xy(BB, "b", 10), ref_dx=-5.1, ref_dy=-1.2)
        brd.place_fp("C2", *bb_hole_xy(BB, "c", 10), ref_dx=0.0, ref_dy=-2.6)
        brd.place_fp("C7", *bb_hole_xy(BB, "d", 10), ref_dx=2.6, ref_dy=-2.6)

        brd.place_fp("TP3", *bb_hole_xy(BB, "a", 12), ref_dx=-3.2, ref_dy=2.2)
        brd.place_fp("VD2", *bb_hole_xy(BB, "c", 12), ref_dx=-2.6, ref_dy=2.5)
        brd.place_fp("R3", *bb_hole_xy(BB, "e", 12), ref_dx=2.54, ref_dy=1.5)
        brd.place_fp("RV1", *bb_hole_xy(BB, "c", 17), ref_dx=0.0, ref_dy=8.8)

        brd.place_fp("VD1", *bb_hole_xy(BB, "f", 10), angle_deg=180.0, ref_dx=-2.54, ref_dy=-3.2)
        brd.place_fp("R1", *bb_hole_xy(BB, "g", 10), ref_dx=-2.5, ref_dy=5.2)
        brd.place_fp("C3", *bb_hole_xy(BB, "h", 10), ref_dx=0.0, ref_dy=-3.0)
        brd.place_fp("C4", *bb_hole_xy(BB, "i", 10), ref_dx=0.0, ref_dy=9.8)
        brd.place_fp("TP1", *bb_hole_xy(BB, "j", 10), ref_dx=3.4, ref_dy=0.0)
        brd.place_fp("TP2", *bb_hole_xy(BB, "j", 13), ref_dx=3.4, ref_dy=0.0)

        brd.place_fp("RV2", *bb_hole_xy(BB, "h", 17), ref_dx=2.5, ref_dy=8.8)
        brd.place_fp("U1", *bb_hole_xy(BB, "e", 25), ref_dx=2.54, ref_dy=-3.2)
        brd.place_fp("J3", *bb_hole_xy(BB, "j", 25), ref_dx=3.2, ref_dy=1.3)

        for ref, (_, p1, _) in jws.items():
            brd.place_fp(ref, p1[0], p1[1], hide_ref=True)

        brd.commit_placements()
        summary = route_breadboard_strips(brd, BB, 30)
        brd.finish()

    verify_erc_and_drc(sp, pp, fr4_grid_origin_mm=BB, fr4_pitch_mm=2.54)
    export_project_outputs(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / f"{docs_base}-schematic.png",
        board_png_specs=[(IMG_DIR / f"{docs_base}-breadboard.png", None)],
        render_3d_specs=[{"out_png": IMG_DIR / f"{docs_base}-breadboard-3d.png", "rotate": "-32,0,24", "zoom": 1.0}],
    )
    return summary


# ===========================================================================
# 3. PART 2 LAB 1 — Pico 2 WH RP2350 723.4 kHz Near-Field Inductive Beacon
# ===========================================================================


def build_part2_lab1() -> List[Tuple[str, str]]:
    proj_ns = "p2l1"
    proj_dir = SCHEM_ROOT / "part2-lab1"
    stem = "part2-lab1"
    docs_base = "part2-lab1-beacon"

    jw_specs = [
        ("JW1", ("i", 22), ("-R", 22), CLR_BLACK, 2.0),  # J1(-) -> -R
        ("JW2", ("j", 27), ("-R", 27), CLR_BLACK, 2.0),  # HL1(K) -> -R
        ("JW3", ("f", 24), ("+R", 23), CLR_RED, 2.4),    # SA1 COM -> +R
        ("JW4", ("j", 3), ("-R", 3), CLR_BLACK, 2.0),    # U1(38 GND) -> -R
        ("JW5", ("-L", 29), ("-R", 29), CLR_BLACK, 2.6), # -L <-> -R bottom GND bridge
        ("JW6", ("a", 4), ("a", 21), CLR_YELLOW, 3.6),   # U1(4 GP2_LED) -> R2
        ("JW7", ("a", 23), ("-L", 23), CLR_BLACK, 2.0),  # HL2(K) -> -L
        ("JW8", ("a", 19), ("b", 26), CLR_BLUE, 3.0),    # U1(19 GP14_RF) -> R1
        ("JW9", ("a", 28), ("-L", 28), CLR_BLACK, 2.0),  # Tank L1/C1 GND -> -L
    ]
    jws = make_jumpers(proj_ns, jw_specs)

    with open_project_pair(proj_dir, stem, EXTRA_SYM_LIBS, EXTRA_FP_LIBS) as (_, sch, brd, sp, pp):
        sch.place("RadioCourse:Mechanical_Sync", "H1", "BB-801", g(6), g(6), footprint="RadioCourse:Global_BB801", hide_ref=True, hide_val=True)

        sch.section_box(g(8), g(12), g(50), g(56), "1. Автономне живлення та захист VSYS (BAT41)")
        sch.section_box(g(52), g(12), g(79), g(56), "2. МК Raspberry Pi Pico 2 WH (RP2350)")
        sch.section_box(g(81), g(12), g(112), g(56), "3. Випромінювальний LC-контур 723,4 кГц та індикація TX")

        # --- Stage 1: Battery + J1 + SA1 + HL1 + C2 + VD1 -> VSYS ---
        gb1 = sch.place("Device:Battery", "GB1", "3,6–4,5 В", g(15), g(26), ori=SSO.SSO_180, exclude_board=True, ref_off=(-4.4, -1.2), val_off=(-5.2, 1.4))
        j1 = sch.place("Connector_Generic:Conn_01x02", "J1", "BAT", g(22), g(27), footprint="RadioCourse:PinHeader_1x02_V", ref_off=(0.0, -3.0), val_off=(0.0, 5.2))
        sch.wire(gb1["1"], j1["2"])
        sch.wire_ortho(gb1["2"], v2(g(18), g(27)), hv_first=True)
        sch.wire(v2(g(18), g(27)), j1["1"])

        jw1 = place_nt(sch, "JW1", jws["JW1"][0], g(18), g(35), ori=SSO.SSO_270)
        sch.wire(v2(g(18), g(27)), jw1["1"])
        sch.junction_mm(g(18), g(27))
        gnd_b = sch.power("GND", g(18), g(39))
        sch.wire(jw1["2"], gnd_b)
        pf_gnd = sch.pwr_flag(g(21), g(37))
        sch.wire_ortho(pf_gnd, v2(g(18), g(37)))
        sch.junction_mm(g(18), g(37))

        sa1 = sch.place("Switch:SW_SPDT", "SA1", "KLS7-P8.5", g(27), g(29), mirror_y=True, footprint="RadioCourse:SW_SPDT_3Row_V", ref_off=(0.0, -4.5), val_off=(0.0, 4.8))
        sch.wire(j1["2"], sa1["1"])
        sch.junction(j1["2"])
        sch.nc(sa1["3"])

        # Power LED R3 + HL1 on switched node before JW3
        r3 = sch.place("Device:R", "R3", "1 кОм", g(35), g(33.5), ori=SSO.SSO_0, footprint="RadioCourse:R_Axial_Span2V", ref_off=(-4.6, -1.1), val_off=(-5.2, 1.3))
        hl1 = sch.place("Device:LED", "HL1", "Зелений", g(35), g(39.5), ori=SSO.SSO_90, footprint="RadioCourse:LED_5mm_Grn_V", ref_off=(-5.2, -1.1), val_off=(-6.0, 1.3))
        jw2 = place_nt(sch, "JW2", jws["JW2"][0], g(35), g(44), ori=SSO.SSO_270)
        gnd_hl1 = sch.power("GND", g(35), g(47))
        sch.wire_ortho(sa1["2"], v2(g(35), g(24)), hv_first=False)
        sch.wire(v2(g(35), g(24)), r3["1"])
        sch.junction_mm(g(35), g(24))
        sch.wire(r3["2"], hl1["2"])
        sch.wire(hl1["1"], jw2["1"])
        sch.wire(jw2["2"], gnd_hl1)

        jw3 = place_nt(sch, "JW3", jws["JW3"][0], g(38), g(24), ori=SSO.SSO_0)
        sch.wire(v2(g(35), g(24)), jw3["1"])
        vcc_sw = sch.power("VCC", g(41), g(21))
        pf_vcc = sch.pwr_flag(g(44), g(21))
        sch.wire(jw3["2"], v2(g(41), g(24)))
        sch.wire(vcc_sw, v2(g(41), g(24)))
        sch.junction_mm(g(41), g(24))
        sch.wire_ortho(pf_vcc, v2(g(41), g(24)), hv_first=False)

        c2 = sch.place("Device:C", "C2", "100 нФ", g(43), g(33.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1H", ref_off=(5.0, -1.1), val_off=(5.8, 1.3))
        sch.wire_ortho(v2(g(41), g(24)), c2["1"], hv_first=True)
        gnd_c2 = sch.power("GND", g(43), g(39))
        sch.wire(c2["2"], gnd_c2)

        vd1 = sch.place("Device:D_Schottky", "VD1", "BAT41", g(47.5), g(24), ori=SSO.SSO_180, footprint="RadioCourse:D_DO35_Span2H", ref_off=(0.0, -3.4), val_off=(0.0, 3.6))
        sch.wire(v2(g(43), g(24)), vd1["2"])
        sch.junction_mm(g(43), g(24))

        # --- Stage 2: Pico 2 WH (U1) ---
        u1 = sch.place("RadioCourse:Pico2_WH_Beacon", "U1", "Pico 2 WH", g(66), g(26), footprint="RadioCourse:Pico2_WH_DIP40", ref_off=(0.0, -11.8), val_off=(0.0, 11.8))
        # Route VSYS up at y=g(21) across x=g(53)..g(59) so TP2 (+3,3 В) has full vertical clearance
        sch.wire(vd1["1"], v2(g(53), g(24)))
        sch.wire_mm(g(53), g(24), g(53), g(21))
        sch.wire_mm(g(53), g(21), g(59), g(21))
        sch.wire_ortho(v2(g(59), g(21)), u1["39"], hv_first=False)
        pf_vsys = sch.pwr_flag(g(53), g(19))
        sch.wire(pf_vsys, v2(g(53), g(21)))
        sch.junction_mm(g(53), g(21))

        # Pin 36 (3V3) -> +3V3 rail + TP2 (+3,3 В)
        p3v3 = sch.power("+3V3", g(54), g(26))
        sch.wire(p3v3, u1["36"])
        place_tp_up(sch, "TP2", "+3,3 В", g(56), g(26))
        sch.junction_mm(g(56), g(26))

        # Pin 38 (GND) -> JW4 -> main GND (-R)
        jw4 = place_nt(sch, "JW4", jws["JW4"][0], g(57), g(28), ori=SSO.SSO_180)
        sch.wire(u1["38"], jw4["1"])
        pf_u1g = sch.pwr_flag(g(59), g(30))
        sch.wire_ortho(pf_u1g, v2(g(59), g(28)), hv_first=False)
        sch.junction_mm(g(59), g(28))
        gnd_u1 = sch.power("GND", g(54), g(31))
        sch.wire_ortho(jw4["2"], gnd_u1, hv_first=True)

        # --- Stage 3: RF Tank on GP14 (19) & TX Keying LED on GP2 (4) ---
        jw8 = place_nt(sch, "JW8", jws["JW8"][0], g(75), g(24), ori=SSO.SSO_0)
        sch.wire(u1["19"], jw8["1"])
        r1 = sch.place("Device:R", "R1", "330 Ом", g(83.5), g(24), ori=SSO.SSO_90, footprint="RadioCourse:R_Axial_Span1V", ref_off=(0.0, -3.2), val_off=(0.0, 3.4))
        sch.wire(jw8["2"], r1["1"])

        place_tp_up(sch, "TP1", "TX_LC", g(88), g(24))
        l1 = sch.place("Device:L_Ferrite", "L1", "220 мкГн", g(95), g(29.5), ori=SSO.SSO_0, footprint="RadioCourse:L_Choke_Span1V", ref_off=(-5.2, -1.2), val_off=(-6.6, 1.4))
        c1 = sch.place("Device:C", "C1", "220 пФ NP0", g(103), g(29.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1V", ref_off=(5.2, -1.2), val_off=(7.2, 1.4))
        sch.wire(r1["2"], v2(g(103), g(24)))
        sch.junction_mm(g(88), g(24))
        sch.wire(v2(g(95), g(24)), l1["1"])
        sch.junction_mm(g(95), g(24))
        sch.wire(v2(g(103), g(24)), c1["1"])

        sch.wire(l1["2"], v2(g(95), g(35)))
        sch.wire(c1["2"], v2(g(103), g(35)))
        sch.wire_mm(g(95), g(35), g(103), g(35))
        sch.junction_mm(g(99), g(35))
        jw9 = place_nt(sch, "JW9", jws["JW9"][0], g(99), g(38), ori=SSO.SSO_270)
        sch.wire(v2(g(99), g(35)), jw9["1"])
        jw5 = place_nt(sch, "JW5", jws["JW5"][0], g(99), g(42), ori=SSO.SSO_270)
        sch.wire(jw9["2"], jw5["1"])
        sch.junction(jw5["1"])
        sch.label("GND_L", jw5["1"], angle_deg=0)
        gnd_lc = sch.power("GND", g(99), g(45))
        sch.wire(jw5["2"], gnd_lc)

        # GP2_LED (pin 4) -> JW6 -> R2 -> HL2 -> JW7 -> GND_L (jw9.2 / jw5.1)
        jw6 = place_nt(sch, "JW6", jws["JW6"][0], g(75), g(27), ori=SSO.SSO_0)
        sch.wire(u1["4"], jw6["1"])
        r2 = sch.place("Device:R", "R2", "1 кОм", g(88), g(36.5), ori=SSO.SSO_0, footprint="RadioCourse:R_Axial_Span1V", ref_off=(-4.6, -1.1), val_off=(-5.2, 1.3))
        hl2 = sch.place("Device:LED", "HL2", "Жовтий (TX)", g(88), g(42.5), ori=SSO.SSO_90, footprint="RadioCourse:LED_5mm_Ylw_V", ref_off=(-6.4, -1.1), val_off=(-7.6, 1.3))
        jw7 = place_nt(sch, "JW7", jws["JW7"][0], g(88), g(47), ori=SSO.SSO_270)
        sch.wire_ortho(jw6["2"], r2["1"], hv_first=True)
        sch.wire(r2["2"], hl2["2"])
        sch.wire(hl2["1"], jw7["1"])
        sch.label("GND_L", jw7["2"], angle_deg=0)

        sch.finish()

        brd.sync_from_schematic()
        brd.place_fp("H1", BB[0], BB[1], hide_ref=True)
        brd.edge_rect(*bb_edge_rect_mm(BB, 30))

        brd.place_fp("U1", *bb_hole_xy(BB, "c", 1), ref_dx=8.89, ref_dy=17.8)
        brd.place_fp("VD1", *bb_hole_xy(BB, "j", 2), angle_deg=0.0, ref_dx=2.54, ref_dy=-2.4)
        brd.place_fp("TP2", *bb_hole_xy(BB, "j", 5), ref_dx=2.6, ref_dy=0.0)
        brd.place_fp("C2", *bb_hole_xy(BB, "+R", 15), ref_dx=-2.6, ref_dy=0.0)

        brd.place_fp("J1", *bb_hole_xy(BB, "j", 22), ref_dx=2.6, ref_dy=-2.4)
        brd.place_fp("SA1", *bb_hole_xy(BB, "g", 23), ref_dx=-5.08, ref_dy=2.5)
        brd.place_fp("R3", *bb_hole_xy(BB, "i", 24), ref_dx=5.1, ref_dy=3.8)
        brd.place_fp("HL1", *bb_hole_xy(BB, "g", 26), ref_dx=-5.08, ref_dy=1.3)

        brd.place_fp("R2", *bb_hole_xy(BB, "b", 21), ref_dx=-5.1, ref_dy=1.3)
        brd.place_fp("HL2", *bb_hole_xy(BB, "d", 22), ref_dx=3.8, ref_dy=1.3)

        brd.place_fp("R1", *bb_hole_xy(BB, "c", 26), ref_dx=-5.1, ref_dy=0.0)
        brd.place_fp("TP1", *bb_hole_xy(BB, "a", 27), ref_dx=-2.6, ref_dy=0.0)
        brd.place_fp("L1", *bb_hole_xy(BB, "d", 27), ref_dx=0.0, ref_dy=6.8)
        brd.place_fp("C1", *bb_hole_xy(BB, "e", 27), ref_dx=2.54, ref_dy=3.0)

        for ref, (_, p1, _) in jws.items():
            brd.place_fp(ref, p1[0], p1[1], hide_ref=True)

        brd.commit_placements()
        summary = route_breadboard_strips(brd, BB, 30)
        brd.finish()

    verify_erc_and_drc(sp, pp, fr4_grid_origin_mm=BB, fr4_pitch_mm=2.54)
    export_project_outputs(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / f"{docs_base}-schematic.png",
        board_png_specs=[(IMG_DIR / f"{docs_base}-breadboard.png", None)],
        render_3d_specs=[{"out_png": IMG_DIR / f"{docs_base}-breadboard-3d.png", "rotate": "-32,0,24", "zoom": 1.0}],
    )
    return summary


# ===========================================================================
# 4. PART 2 LAB 2 — Mixed-Signal AM Receiver + Anti-Aliasing + ADC/AGC/PWM
# ===========================================================================


def build_part2_lab2() -> List[Tuple[str, str]]:
    proj_ns = "p2l2"
    proj_dir = SCHEM_ROOT / "part2-lab2"
    stem = "part2-lab2"
    docs_base = "part2-lab2-adc-agc"

    jw_specs = [
        # Power & Ground rails on 63-row Global BB-102
        ("JW1", ("b", 57), ("-L", 57), CLR_BLACK, 2.0),    # J2(-) -> -L_bot
        ("JW2", ("e", 59), ("+L", 59), CLR_RED, 2.4),      # SA1 COM -> +L_bot (VCC)
        ("JW3", ("+L", 61), ("+R", 61), CLR_RED, 2.6),     # +L_bot -> +R_bot (VCC)
        ("JW4", ("+R", 33), ("+R", 30), CLR_RED, 2.2),     # +R_bot -> +R_top (VCC to VD2)
        ("JW5", ("-L", 60), ("-R", 60), CLR_BLACK, 2.6),   # -L_bot <-> -R_bot (GND)
        ("JW6", ("-L", 33), ("-L", 30), CLR_BLACK, 2.2),   # -L_bot <-> -L_top (GND)
        ("JW7", ("-R", 33), ("-R", 30), CLR_BLACK, 2.2),   # -R_bot <-> -R_top (GND)
        ("JW8", ("j", 3), ("-R", 3), CLR_BLACK, 2.0),      # U1(38 GND) -> -R_top
        ("JW9", ("j", 8), ("-R", 8), CLR_BLACK, 2.0),      # U1(33 AGND) -> -R_top
        ("JW10", ("i", 5), ("+L", 5), CLR_RED, 5.8),       # U1(36 3V3) -> +L_top (+3V3)
        # RF Tank, Detector, Aliasing Jack, Anti-Aliasing & +1.65V Bias
        ("JW11", ("a", 37), ("-L", 37), CLR_BLACK, 2.0),   # Tank L1/C2 GND -> -L_bot
        ("JW12", ("j", 37), ("-R", 37), CLR_BLACK, 2.0),   # Detector R1/C3 GND -> -R_bot
        ("JW13", ("g", 26), ("-R", 29), CLR_BLACK, 2.4),   # XS1 Sleeve -> -R_top
        ("JW14", ("f", 22), ("f", 39), CLR_ORANGE, 3.2),   # SA2(1) -> AF node (C4/R4)
        ("JW15", ("+L", 24), ("g", 40), CLR_RED, 4.0),     # +3V3 (+L_top) -> R2(1) bias
        ("JW16", ("j", 42), ("-R", 42), CLR_BLACK, 2.0),   # R3/C5 GND -> -R_bot
        ("JW17", ("j", 41), ("i", 10), CLR_BLUE, 4.6),     # Anti-aliased +1.65V -> U1(31 GP26_ADC0)
        # 3-LED Peak Bargraph
        ("JW18", ("a", 4), ("b", 21), CLR_GREEN, 3.0),     # GP2 -> R6
        ("JW19", ("a", 23), ("-L", 23), CLR_BLACK, 2.0),   # HL1(K) -> -L_top
        ("JW20", ("a", 5), ("b", 24), CLR_YELLOW, 3.3),    # GP3 -> R7
        ("JW21", ("a", 26), ("-L", 26), CLR_BLACK, 2.0),   # HL2(K) -> -L_top
        ("JW22", ("a", 9), ("b", 27), CLR_ORANGE, 3.6),    # GP6 -> R8
        ("JW23", ("a", 29), ("-L", 29), CLR_BLACK, 2.0),   # HL3(K) -> -L_top
        # PWM Audio Reconstruction + PAM8403 Speaker Stage
        ("JW24", ("a", 20), ("b", 46), CLR_PURPLE, 4.0),   # GP15_PWM -> R5
        ("JW25", ("a", 49), ("-L", 49), CLR_BLACK, 2.0),   # C7 GND -> -L_bot
        ("JW26", ("+L", 51), ("a", 51), CLR_RED, 2.2),     # +L_bot (VCC) -> U2 VDD
        ("JW27", ("a", 53), ("-L", 53), CLR_BLACK, 2.0),   # U2 GND -> -L_bot
        ("JW28", ("h", 53), ("h", 52), CLR_GREEN, 2.2),    # U2 ROUT- -> J3(2)
    ]
    jws = make_jumpers(proj_ns, jw_specs, max_rows=63)

    with open_project_pair(proj_dir, stem, EXTRA_SYM_LIBS, EXTRA_FP_LIBS) as (_, sch, brd, sp, pp):
        sch.place("RadioCourse:Mechanical_Sync", "H1", "BB-102", g(5), g(5), footprint="RadioCourse:Global_BB102", hide_ref=True, hide_val=True)

        sch.section_box(g(6), g(8), g(47), g(44), "1. ВЧ-тракт, детектор і вхід тесту аліасингу")
        sch.section_box(g(49), g(8), g(62.5), g(44), "2. ФНЧ та зміщення +1,65 В")
        sch.section_box(g(64), g(8), g(116), g(44), "3. МК Pico 2 WH (АЦП/АРУ/ШІМ) і ПЗЧ PAM8403")
        sch.section_box(g(6), g(46), g(65), g(66), "4. Живлення 3,6–4,5 В, розв'язка та захист VSYS")
        sch.section_box(g(67), g(46), g(100), g(66), "5. Світлодіодна шкала рівня (до АРУ)")

        # --- Stage 1: Antenna + Tank + Detector + Aliasing Test Jack XS1/SA2 ---
        wa1 = sch.place("Device:Antenna", "WA1", "Дріт 3–5 м", g(7.5), g(12.5), exclude_board=True, ref_off=(6.2, -3.6), val_off=(9.2, -1.0))
        j1 = sch.place("Connector_Generic:Conn_01x01", "J1", "ANT", g(13), g(18), footprint="RadioCourse:PinHeader_1x01_Post", ref_off=(0.0, -2.8), val_off=(-1.2, 2.8))
        c1 = sch.place("Device:C", "C1", "47 пФ NP0", g(18.5), g(18), ori=SSO.SSO_90, footprint="RadioCourse:C_Disc_Span2V", ref_off=(0.0, -3.2), val_off=(0.6, 3.8))
        sch.wire(wa1["1"], v2(g(7.5), g(18)))
        sch.wire(v2(g(7.5), g(18)), j1["1"])
        sch.junction_mm(g(7.5), g(18))
        sch.wire(v2(g(7.5), g(18)), c1["1"])

        l1 = sch.place("Device:L_Ferrite", "L1", "220 мкГн", g(21), g(23.5), ori=SSO.SSO_0, footprint="RadioCourse:L_Choke_Span1V", ref_off=(-5.0, -1.2), val_off=(-6.4, 1.4))
        c2 = sch.place("Device:C", "C2", "220 пФ NP0", g(25), g(23.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1V", ref_off=(5.0, -1.2), val_off=(7.0, 1.4))
        vd1 = sch.place("Device:D_Schottky", "VD1", "BAT41", g(31.5), g(18), ori=SSO.SSO_180, footprint="RadioCourse:D_DO35_Span3H", ref_off=(0.0, -3.4), val_off=(0.0, 3.6))

        sch.wire(c1["2"], vd1["2"])
        sch.wire(v2(g(21), g(18)), l1["1"])
        sch.junction_mm(g(21), g(18))
        sch.wire(v2(g(25), g(18)), c2["1"])
        sch.junction_mm(g(25), g(18))

        sch.wire(l1["2"], v2(g(21), g(28)))
        sch.wire(c2["2"], v2(g(25), g(28)))
        sch.wire_mm(g(21), g(28), g(25), g(28))
        sch.junction_mm(g(23), g(28))
        jw11 = place_nt(sch, "JW11", jws["JW11"][0], g(23), g(30), ori=SSO.SSO_270)
        sch.wire(v2(g(23), g(28)), jw11["1"])
        sch.label("GND_LB", jw11["2"], angle_deg=0)

        place_tp_up(sch, "TP1", "DET", g(34), g(18))
        r1 = sch.place("Device:R", "R1", "47 кОм", g(37), g(23.5), ori=SSO.SSO_0, footprint="RadioCourse:R_Axial_Span1V", ref_off=(-4.8, -1.2), val_off=(-5.6, 1.4))
        c3 = sch.place("Device:C", "C3", "1 нФ NP0", g(40), g(23.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1V", ref_off=(4.8, -1.2), val_off=(6.2, 1.4))
        c4 = sch.place("Device:C", "C4", "1 мкФ", g(45.5), g(18), ori=SSO.SSO_90, footprint="RadioCourse:C_Disc_Span3V", ref_off=(0.0, -3.2), val_off=(0.0, 3.4))

        sch.wire(vd1["1"], c4["1"])
        sch.junction_mm(g(34), g(18))
        sch.wire(v2(g(37), g(18)), r1["1"])
        sch.junction_mm(g(37), g(18))
        sch.wire(v2(g(40), g(18)), c3["1"])
        sch.junction_mm(g(40), g(18))

        sch.wire(r1["2"], v2(g(37), g(28)))
        sch.wire(c3["2"], v2(g(40), g(28)))
        sch.wire_mm(g(37), g(28), g(40), g(28))
        sch.junction_mm(g(39), g(28))
        jw12 = place_nt(sch, "JW12", jws["JW12"][0], g(39), g(30), ori=SSO.SSO_270)
        sch.wire(v2(g(39), g(28)), jw12["1"])
        sch.label("GND_RB", jw12["2"], angle_deg=0)

        # 3.5mm TRS Aliasing Test Input XS1 + Push Switch SA2
        xs1 = sch.place("RadioCourse:Jack_35mm_TRS", "XS1", "3,5 мм (Ген.)", g(12), g(36), mirror_y=True, footprint="RadioCourse:Jack_35mm_TRS_Perim", ref_off=(0.0, -5.8), val_off=(0.0, 7.2))
        sch.nc(xs1["2"])
        jw13 = place_nt(sch, "JW13", jws["JW13"][0], g(18), g(39), ori=SSO.SSO_270)
        sch.wire_ortho(xs1["3"], jw13["1"], hv_first=True)
        gnd_xs = sch.power("GND", g(18), g(42))
        sch.wire(jw13["2"], gnd_xs)

        sa2 = sch.place("Switch:SW_Push", "SA2", "Тест 18 кГц", g(24), g(35), ori=SSO.SSO_180, footprint="RadioCourse:SW_Push_Span2V", ref_off=(0.0, -3.5), val_off=(0.0, 3.5))
        sch.wire(xs1["1"], sa2["2"])
        jw14 = place_nt(sch, "JW14", jws["JW14"][0], g(32), g(35), ori=SSO.SSO_0)
        sch.wire(sa2["1"], jw14["1"])
        sch.wire_ortho(jw14["2"], v2(g(48), g(18)), hv_first=True)

        # --- Stage 2: Anti-Aliasing LPF (R4, C5) + +1.65V Bias Divider (R2, R3, C6, TP2) ---
        r4 = sch.place("Device:R", "R4", "4,7 кОм", g(51.5), g(18), ori=SSO.SSO_90, footprint="RadioCourse:R_Axial_Span2V", ref_off=(0.0, -3.2), val_off=(0.0, 3.4))
        sch.wire(c4["2"], r4["1"])
        sch.junction_mm(g(48), g(18))

        r2 = sch.place("Device:R", "R2", "100 кОм", g(56), g(13.5), ori=SSO.SSO_0, footprint="RadioCourse:R_Axial_Span1V", ref_off=(-5.2, -1.1), val_off=(-6.4, 1.3))
        jw15 = place_nt(sch, "JW15", jws["JW15"][0], g(53), g(11), ori=SSO.SSO_0)
        sch.wire_ortho(jw15["2"], r2["1"], hv_first=True)
        sch.label("V3V3_L", jw15["1"], angle_deg=180)

        r3 = sch.place("Device:R", "R3", "100 кОм", g(56), g(23.5), ori=SSO.SSO_0, footprint="RadioCourse:R_Axial_Span1V", ref_off=(-5.2, -1.1), val_off=(-6.4, 1.3))
        c5 = sch.place("Device:C", "C5", "10 нФ", g(60), g(23.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1V", ref_off=(4.6, -1.1), val_off=(5.2, 1.3))

        sch.wire(r4["2"], v2(g(61), g(18)))
        sch.wire(r2["2"], v2(g(56), g(18)))
        sch.junction_mm(g(56), g(18))
        sch.wire(v2(g(56), g(18)), r3["1"])
        sch.wire(v2(g(60), g(18)), c5["1"])
        sch.junction_mm(g(60), g(18))

        sch.wire(r3["2"], v2(g(56), g(28)))
        sch.wire(c5["2"], v2(g(60), g(28)))
        sch.wire_mm(g(56), g(28), g(60), g(28))
        sch.junction_mm(g(58), g(28))
        jw16 = place_nt(sch, "JW16", jws["JW16"][0], g(58), g(30), ori=SSO.SSO_270)
        sch.wire(v2(g(58), g(28)), jw16["1"])
        sch.label("GND_RB", jw16["2"], angle_deg=0)

        jw17 = place_nt(sch, "JW17", jws["JW17"][0], g(62), g(18), ori=SSO.SSO_0)

        # --- Stage 3: Pico 2 WH (U1) + PWM Reconstruction (R5, C7, C8, TP3) + PAM8403 (U2) ---
        u1 = sch.place("RadioCourse:Pico2_WH_DSP", "U1", "Pico 2 WH", g(75), g(22), footprint="RadioCourse:Pico2_WH_DIP40", ref_off=(0.0, -14.8), val_off=(0.0, 14.8))
        # U1 pins at (g(75), g(22)): left g(69): 39=g(18), 36=g(20), 31=g(23), 33=g(25), 38=g(26); right g(81): 20=g(19), 4=g(22), 5=g(24), 9=g(26)
        sch.wire(jw17["2"], v2(g(65), g(18)))
        place_tp_up(sch, "TP2", "+1,65 В", g(65), g(18))
        sch.junction_mm(g(65), g(18))
        sch.wire_ortho(v2(g(65), g(18)), u1["31"], hv_first=False)

        # U1.39 VSYS fed via label VSYS_IN (from VD2.1 + PWR_FLAG)
        sch.wire_mm(g(67), g(18), g(69), g(18))
        sch.label("VSYS_IN", v2(g(67), g(18)), angle_deg=180)

        # U1.36 (+3V3) -> +3V3 symbol
        p3v3 = sch.power("+3V3", g(67), g(20))
        sch.wire(p3v3, u1["36"])

        # U1.33 (AGND) & U1.38 (GND) -> JW9 & JW8 -> main GND (-R_top)
        jw9 = place_nt(sch, "JW9", jws["JW9"][0], g(65), g(25), ori=SSO.SSO_180)
        sch.wire(jw9["1"], u1["33"])
        pf_agnd = sch.pwr_flag(g(67), g(24))
        sch.wire(pf_agnd, v2(g(67), g(25)))
        sch.junction_mm(g(67), g(25))

        jw8 = place_nt(sch, "JW8", jws["JW8"][0], g(65), g(28), ori=SSO.SSO_180)
        sch.wire_ortho(u1["38"], jw8["1"], hv_first=False)
        pf_ugnd = sch.pwr_flag(g(67), g(30))
        sch.wire(pf_ugnd, v2(g(67), g(28)))
        sch.junction_mm(g(67), g(28))

        gnd_ur = sch.power("GND", g(63), g(31))
        sch.wire_ortho(jw9["2"], v2(g(63), g(28)), hv_first=True)
        sch.wire(jw8["2"], v2(g(63), g(28)))
        sch.junction_mm(g(63), g(28))
        sch.wire(v2(g(63), g(28)), gnd_ur)

        # U1.20 (GP15_PWM) -> JW24 -> R5 -> TP3 + C7 -> C8 -> U2 (PAM8403)
        jw24 = place_nt(sch, "JW24", jws["JW24"][0], g(83), g(19), ori=SSO.SSO_0)
        sch.wire(u1["20"], jw24["1"])
        r5 = sch.place("Device:R", "R5", "1 кОм", g(85.5), g(19), ori=SSO.SSO_90, footprint="RadioCourse:R_Axial_Span2V", ref_off=(0.0, -3.2), val_off=(0.0, 3.4))
        sch.wire(jw24["2"], r5["1"])

        place_tp_up(sch, "TP3", "ШІМ ФНЧ", g(88), g(19))
        c7 = sch.place("Device:C", "C7", "10 нФ", g(88), g(26.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1V", ref_off=(4.6, -1.1), val_off=(5.2, 1.3))
        c8 = sch.place("Device:C", "C8", "1 мкФ", g(93.5), g(19), ori=SSO.SSO_90, footprint="RadioCourse:C_Disc_Span4V", ref_off=(0.0, -3.2), val_off=(0.0, 3.4))

        sch.wire(r5["2"], c8["1"])
        sch.junction_mm(g(88), g(19))
        sch.wire(v2(g(88), g(19)), c7["1"])
        jw25 = place_nt(sch, "JW25", jws["JW25"][0], g(88), g(31), ori=SSO.SSO_270)
        sch.wire(c7["2"], jw25["1"])
        sch.label("GND_LB", jw25["2"], angle_deg=0)

        u2 = sch.place("RadioCourse:PAM8403", "U2", "PAM8403", g(101), g(19), footprint="RadioCourse:Module_PAM8403", ref_off=(0.0, -9.2), val_off=(0.0, 9.2))
        sch.wire(c8["2"], u2["2"])

        # PAM8403 U2 at (g(101), g(19)): left pins at g(97), right pins at g(105)
        jw26 = place_nt(sch, "JW26", jws["JW26"][0], g(94), g(17), ori=SSO.SSO_0)
        sch.wire(jw26["2"], u2["1"])
        vcc_u2 = sch.power("VCC", g(92), g(14))
        sch.wire_ortho(vcc_u2, jw26["1"], hv_first=False)
        pf_u2v = sch.pwr_flag(g(97), g(14))
        sch.wire(pf_u2v, u2["1"])
        sch.junction_mm(g(97), g(17))

        jw27 = place_nt(sch, "JW27", jws["JW27"][0], g(97), g(25), ori=SSO.SSO_270)
        sch.wire(u2["3"], jw27["1"])
        pf_u2g = sch.pwr_flag(g(99), g(23))
        sch.wire_ortho(pf_u2g, v2(g(97), g(23)))
        sch.junction_mm(g(97), g(23))
        sch.label("GND_LB", jw27["2"], angle_deg=0)

        j3 = sch.place("Connector_Generic:Conn_01x02", "J3", "SPK", g(110), g(18), footprint="RadioCourse:PinHeader_1x02_V", ref_off=(0.0, -3.2), val_off=(0.0, 5.2))
        ba1 = sch.place("Device:Speaker", "BA1", "8 Ом", g(113.5), g(18), exclude_board=True, ref_off=(1.6, -3.2), val_off=(1.6, 5.2))
        sch.wire(u2["4"], j3["1"])
        sch.wire(j3["1"], ba1["1"])
        sch.junction(j3["1"])
        jw28 = place_nt(sch, "JW28", jws["JW28"][0], g(108), g(20), ori=SSO.SSO_0)
        sch.wire(u2["5"], jw28["1"])
        sch.wire_ortho(jw28["2"], j3["2"], hv_first=False)
        sch.wire(j3["2"], ba1["2"])
        sch.junction(j3["2"])

        # Label links from U1 GP2, GP3, GP6 to Stage 5 LED Bargraph
        for pin_num, lbl_name, y_g in (("4", "LED1_GP2", 22), ("5", "LED2_GP3", 24), ("9", "LED3_GP6", 26)):
            sch.wire(u1[pin_num], v2(g(82), g(y_g)))
            sch.label(lbl_name, v2(g(82), g(y_g)), angle_deg=0)

        # --- Stage 4: Battery + Switch + Rail Bridges + Decoupling + VD2 (BAT41) ---
        gb1 = sch.place("Device:Battery", "GB1", "3,6–4,5 В", g(13), g(53), ori=SSO.SSO_180, exclude_board=True, ref_off=(-4.2, -1.2), val_off=(-5.0, 1.4))
        j2 = sch.place("Connector_Generic:Conn_01x02", "J2", "BAT", g(19), g(54), footprint="RadioCourse:PinHeader_1x02_V", ref_off=(0.0, -3.0), val_off=(0.0, 5.0))
        sch.wire(gb1["1"], j2["2"])
        sch.wire_ortho(gb1["2"], v2(g(15), g(54)), hv_first=True)
        sch.wire(v2(g(15), g(54)), j2["1"])

        jw1 = place_nt(sch, "JW1", jws["JW1"][0], g(15), g(59), ori=SSO.SSO_270)
        sch.wire(v2(g(15), g(54)), jw1["1"])
        sch.junction_mm(g(15), g(54))
        sch.label("GND_LB", jw1["2"], angle_deg=0)
        sch.junction(jw1["2"])

        # Ground rail bridges on BB-102: GND_LB (-L_bot) <--JW6--> GND_LT (-L_top) and GND_LB <--JW5--> GND_RB (-R_bot) <--JW7--> GND (-R_top)
        jw6 = place_nt(sch, "JW6", jws["JW6"][0], g(19), g(61), ori=SSO.SSO_0)
        sch.wire_ortho(jw1["2"], jw6["1"], hv_first=False)
        sch.label("GND_LT", jw6["2"], angle_deg=0)

        jw5 = place_nt(sch, "JW5", jws["JW5"][0], g(19), g(64), ori=SSO.SSO_0)
        sch.wire_ortho(jw1["2"], jw5["1"], hv_first=False)
        sch.junction_mm(g(15), g(61))
        sch.label("GND_RB", jw5["2"], angle_deg=0)
        sch.junction(jw5["2"])

        jw7 = place_nt(sch, "JW7", jws["JW7"][0], g(26), g(64), ori=SSO.SSO_0)
        sch.wire(jw5["2"], jw7["1"])
        gnd_main = sch.power("GND", g(30), g(65))
        pf_gmain = sch.pwr_flag(g(32), g(64))
        sch.wire_ortho(jw7["2"], gnd_main, hv_first=True)
        sch.wire(v2(g(30), g(64)), pf_gmain)
        sch.junction_mm(g(30), g(64))

        sa1 = sch.place("Switch:SW_SPDT", "SA1", "KLS7-P8.5", g(24), g(56), mirror_y=True, footprint="RadioCourse:SW_SPDT_3Row_V", ref_off=(0.0, -4.5), val_off=(0.0, 4.8))
        sch.wire(j2["2"], sa1["1"])
        sch.junction(j2["2"])
        sch.nc(sa1["3"])

        jw2 = place_nt(sch, "JW2", jws["JW2"][0], g(29), g(51), ori=SSO.SSO_0)
        sch.wire_ortho(sa1["2"], jw2["1"], hv_first=False)
        vcc_m = sch.power("VCC", g(32), g(49))
        pf_vccm = sch.pwr_flag(g(34), g(49))
        sch.wire(jw2["2"], v2(g(32), g(51)))
        sch.wire(vcc_m, v2(g(32), g(51)))
        sch.junction_mm(g(32), g(51))
        sch.wire_ortho(pf_vccm, v2(g(32), g(51)), hv_first=False)

        jw3 = place_nt(sch, "JW3", jws["JW3"][0], g(35), g(51), ori=SSO.SSO_0)
        sch.wire(v2(g(32), g(51)), jw3["1"])

        c9 = sch.place("Device:C_Polarized", "C9", "100 мкФ", g(38), g(55.5), ori=SSO.SSO_0, footprint="RadioCourse:CP_Radial_Span1H", ref_off=(3.2, -1.1), val_off=(3.2, 1.3))
        c10 = sch.place("Device:C", "C10", "100 нФ", g(45), g(55.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1H", ref_off=(4.8, -1.1), val_off=(5.6, 1.3))
        sch.wire(jw3["2"], v2(g(45), g(51)))
        sch.wire(v2(g(38), g(51)), c9["1"])
        sch.junction_mm(g(38), g(51))
        sch.wire(v2(g(45), g(51)), c10["1"])
        sch.junction_mm(g(45), g(51))

        sch.wire(c9["2"], v2(g(38), g(60)))
        sch.wire(c10["2"], v2(g(45), g(60)))
        sch.wire_mm(g(38), g(60), g(45), g(60))
        sch.junction_mm(g(42), g(60))
        sch.label("GND_RB", v2(g(42), g(60)), angle_deg=0)

        jw4 = place_nt(sch, "JW4", jws["JW4"][0], g(49), g(51), ori=SSO.SSO_0)
        sch.wire(v2(g(45), g(51)), jw4["1"])
        vd2 = sch.place("Device:D_Schottky", "VD2", "BAT41", g(53.5), g(51), ori=SSO.SSO_180, footprint="RadioCourse:D_DO35_Span2H", ref_off=(0.0, -3.4), val_off=(0.0, 3.6))
        sch.wire(jw4["2"], vd2["2"])
        pf_vsys = sch.pwr_flag(g(57), g(49))
        sch.wire(vd2["1"], v2(g(57), g(51)))
        sch.wire_ortho(pf_vsys, v2(g(57), g(51)), hv_first=False)
        sch.junction_mm(g(57), g(51))
        sch.label("VSYS_IN", v2(g(57), g(51)), angle_deg=0)

        # +3V3 top-left analog decoupling C6 (+L_top <-> -L_top)
        p3v3_d = sch.power("+3V3", g(60), g(49))
        jw10 = place_nt(sch, "JW10", jws["JW10"][0], g(60), g(52), ori=SSO.SSO_270)
        sch.wire(p3v3_d, jw10["1"])
        c6 = sch.place("Device:C", "C6", "100 нФ", g(60), g(57.5), ori=SSO.SSO_0, footprint="RadioCourse:C_Disc_Span1H", ref_off=(4.8, -1.1), val_off=(5.6, 1.3))
        sch.wire(jw10["2"], c6["1"])
        sch.junction_mm(g(60), g(54))
        sch.label("V3V3_L", v2(g(60), g(54)), angle_deg=0)
        sch.wire(c6["2"], v2(g(60), g(61)))
        sch.label("GND_LT", v2(g(60), g(61)), angle_deg=0)

        # --- Stage 5: 3-LED Pre-AGC Peak Bargraph (HL1, HL2, HL3) ---
        led_rows = [
            ("LED1_GP2", "JW18", "R6", "HL1", "Зелений", "RadioCourse:LED_5mm_Grn_V", "JW19", 51),
            ("LED2_GP3", "JW20", "R7", "HL2", "Жовтий",  "RadioCourse:LED_5mm_Ylw_V", "JW21", 56),
            ("LED3_GP6", "JW22", "R8", "HL3", "Червоний", "RadioCourse:LED_5mm_Red_V", "JW23", 61),
        ]
        for lbl_in, jw_in, r_ref, hl_ref, hl_val, hl_fp, jw_g, yg in led_rows:
            sch.label(lbl_in, v2(g(73), g(yg)), angle_deg=180)
            jwi = place_nt(sch, jw_in, jws[jw_in][0], g(76), g(yg), ori=SSO.SSO_0)
            sch.wire(v2(g(73), g(yg)), jwi["1"])
            rk = sch.place("Device:R", r_ref, "1 кОм", g(81.5), g(yg), ori=SSO.SSO_90, footprint="RadioCourse:R_Axial_Span1V", ref_off=(0.0, -3.0), val_off=(0.0, 3.2))
            sch.wire(jwi["2"], rk["1"])
            hlk = sch.place("Device:LED", hl_ref, hl_val, g(88.5), g(yg), ori=SSO.SSO_180, footprint=hl_fp, ref_off=(0.0, -3.2), val_off=(0.0, 3.4))
            sch.wire(rk["2"], hlk["2"])
            jwg = place_nt(sch, jw_g, jws[jw_g][0], g(93), g(yg), ori=SSO.SSO_0)
            sch.wire(hlk["1"], jwg["1"])
            sch.label("GND_LT", jwg["2"], angle_deg=0)

        sch.finish()

        # --- Breadboard Placement (`Global_BB102`, 63 rows) ---
        brd.sync_from_schematic()
        brd.place_fp("H1", BB[0], BB[1], hide_ref=True)
        brd.edge_rect(*bb_edge_rect_mm(BB, 63))
        h63 = lambda col, row: bb_hole_xy(BB, col, row, 63)

        # Stage 3A: Pico 2 WH at c1..h20 + VD2 + C6 + TP2
        brd.place_fp("U1", *h63("c", 1), ref_dx=8.89, ref_dy=17.8)
        brd.place_fp("VD2", *h63("j", 2), angle_deg=0.0, ref_dx=2.54, ref_dy=-2.4)
        brd.place_fp("TP2", *h63("j", 10), ref_dx=2.6, ref_dy=0.0)
        brd.place_fp("C6", *h63("+L", 10), ref_dx=-2.8, ref_dy=0.0)

        # Stage 5: 3-LED Bargraph in rows 21..29 left
        brd.place_fp("R6", *h63("c", 21), ref_dx=-7.6, ref_dy=1.3)
        brd.place_fp("HL1", *h63("e", 22), ref_dx=3.6, ref_dy=1.3)
        brd.place_fp("R7", *h63("c", 24), ref_dx=-7.6, ref_dy=1.3)
        brd.place_fp("HL2", *h63("e", 25), ref_dx=3.6, ref_dy=3.2)
        brd.place_fp("R8", *h63("c", 27), ref_dx=-7.6, ref_dy=1.3)
        brd.place_fp("HL3", *h63("e", 28), ref_dx=3.6, ref_dy=1.3)

        # Aliasing Test Input (rows 22..26 right, barrel facing +X outward)
        brd.place_fp("SA2", *h63("g", 22), ref_dx=-5.08, ref_dy=2.5)
        brd.place_fp("XS1", *h63("j", 24), ref_dx=0.0, ref_dy=-3.8)

        # Stage 1 & 2: RF Tank, Detector & Anti-Aliasing + Bias (rows 34..42)
        brd.place_fp("J1", *h63("a", 34), ref_dx=-2.6, ref_dy=0.0)
        brd.place_fp("C1", *h63("b", 34), ref_dx=5.1, ref_dy=0.0)
        brd.place_fp("L1", *h63("c", 36), ref_dx=-7.6, ref_dy=-1.2)
        brd.place_fp("C2", *h63("d", 36), ref_dx=0.0, ref_dy=5.2)
        brd.place_fp("VD1", *h63("f", 36), angle_deg=180.0, ref_dx=-2.54, ref_dy=-4.2)
        brd.place_fp("R1", *h63("g", 36), ref_dx=2.5, ref_dy=-2.8)
        brd.place_fp("C3", *h63("h", 36), ref_dx=2.5, ref_dy=-2.8)
        brd.place_fp("C4", *h63("i", 36), ref_dx=5.2, ref_dy=5.1)
        brd.place_fp("TP1", *h63("j", 36), ref_dx=2.6, ref_dy=0.0)

        brd.place_fp("R4", *h63("g", 39), ref_dx=-5.08, ref_dy=10.2)
        brd.place_fp("R2", *h63("f", 40), ref_dx=-2.54, ref_dy=-2.8)
        brd.place_fp("C5", *h63("h", 41), ref_dx=0.0, ref_dy=5.2)
        brd.place_fp("R3", *h63("i", 41), ref_dx=5.1, ref_dy=-2.2)

        # Stage 3B: PWM Reconstruction + PAM8403 + Speaker (rows 46..53)
        brd.place_fp("R5", *h63("c", 46), ref_dx=5.1, ref_dy=0.0)
        brd.place_fp("TP3", *h63("a", 48), ref_dx=-2.6, ref_dy=0.0)
        brd.place_fp("C7", *h63("d", 48), ref_dx=2.5, ref_dy=1.3)
        brd.place_fp("C8", *h63("b", 48), ref_dx=-5.1, ref_dy=5.1)
        brd.place_fp("U2", *h63("e", 51), ref_dx=2.54, ref_dy=-4.6)
        brd.place_fp("J3", *h63("j", 51), ref_dx=2.6, ref_dy=1.3)

        # Stage 4: Battery Entry, Switch & Decoupling (rows 51..61)
        brd.place_fp("C10", *h63("+R", 51), ref_dx=-2.6, ref_dy=5.0)
        brd.place_fp("C9", *h63("+R", 55), ref_dx=-2.6, ref_dy=0.0)
        brd.place_fp("J2", *h63("a", 57), ref_dx=-2.6, ref_dy=1.3)
        brd.place_fp("SA1", *h63("c", 58), ref_dx=7.62, ref_dy=2.5)

        for ref, (_, p1, _) in jws.items():
            brd.place_fp(ref, p1[0], p1[1], hide_ref=True)

        brd.commit_placements()
        summary = route_breadboard_strips(brd, BB, 63)
        brd.finish()

    verify_erc_and_drc(sp, pp, fr4_grid_origin_mm=BB, fr4_pitch_mm=2.54)
    export_project_outputs(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / f"{docs_base}-schematic.png",
        board_png_specs=[(IMG_DIR / f"{docs_base}-breadboard.png", None)],
        render_3d_specs=[{"out_png": IMG_DIR / f"{docs_base}-breadboard-3d.png", "rotate": "-32,0,24", "zoom": 1.0}],
    )
    return summary


def main() -> None:
    if not SYM_PATH.exists() or not (PRETTY_DIR / "Global_BB801.kicad_mod").exists():
        build_radiocourse_libs()

    builders = [
        ("part1-lab1", build_part1_lab1),
        ("part1-lab2", build_part1_lab2),
        ("part2-lab1", build_part2_lab1),
        ("part2-lab2", build_part2_lab2),
    ]
    try:
        for name, fn in builders:
            print(f"=== Building, verifying & exporting {name} ===", flush=True)
            placements = fn()
            print(f"  [PASS] {name}: 0 ERC, 0 DRC, 0 unconnected, 0 parity, 0 off-grid vias ({len(placements)} on-board parts)")
    finally:
        shutil.rmtree(WORK_TMP, ignore_errors=True)


if __name__ == "__main__":
    main()
