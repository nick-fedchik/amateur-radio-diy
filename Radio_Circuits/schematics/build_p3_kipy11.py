#!/usr/bin/env python3
"""KiCad 11 (`kipy` + headless `kicad11-cli`) builder for Radio_Circuits Part 3:
  1) `part3-lab1` (`part3-lab1-het`): Single-Channel Heterodyne Receiver on Global BB-102
  2) `part3-lab2` (`part3-lab2-iq-sdr`): Tayloe Quadrature I/Q SDR Receiver on Global BB-102

Run strictly with `/home/mfedchyk/opt/kicad-11/venv/bin/python`.
"""

from __future__ import annotations

import os
import pathlib
import shutil
import tempfile
import uuid
from collections import defaultdict
from typing import Dict, List, Optional, Sequence, Tuple

from kipy.geometry import Vector2
from kipy.proto.common.types.enums_pb2 import HorizontalAlignment
from kipy.proto.schematic.schematic_types_pb2 import SchematicLabelSpinStyle
from kipy.schematic_types import LocalLabel
from kipy.server import KiCadServer

from kipy_engine11 import (
    BL,
    REPO_ROOT,
    KipyBoard,
    KipySchematic,
    SSO,
    calc_pin_pos,
    export_project_outputs,
    g,
    open_project_pair,
    v2,
    verify_erc_and_drc,
)
from radiocourse_lib11 import (
    COL_UNITS,
    PITCH,
    PRETTY_DIR,
    SYM_PATH,
    bb_edge_bounds,
    make_jumper_fp11,
)

SCHEM_ROOT = pathlib.Path(__file__).resolve().parent
RADIO_DIR = SCHEM_ROOT.parent
IMG_DIR = RADIO_DIR / "img"

# Keep all kipy AF_UNIX sockets and temporary files strictly inside workspace (never /tmp)
SCRATCH_DIR = REPO_ROOT / ".kipy_p3"


def _workspace_socket_path() -> str:
    SCRATCH_DIR.mkdir(parents=True, exist_ok=True)
    return str(SCRATCH_DIR / f"k-{os.getpid()}-{uuid.uuid4().hex[:6]}.sock")


KiCadServer._generate_socket_path = staticmethod(_workspace_socket_path)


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

    inst.reference_field.visible = not hide_ref
    inst.reference_field.text.attributes.angle = rel_txt_ang
    if ref_off is not None:
        inst.reference_field.text.position = v2(x_mm + ref_off[0], y_mm + ref_off[1])
        inst.reference_field.text.attributes.horizontal_alignment = (
            HorizontalAlignment.HA_CENTER
            if abs(ref_off[0]) < 0.05
            else (HorizontalAlignment.HA_RIGHT if ref_off[0] < 0 else HorizontalAlignment.HA_LEFT)
        )

    inst.value_field.visible = not hide_val
    inst.value_field.text.attributes.angle = rel_txt_ang
    if val_off is not None:
        inst.value_field.text.position = v2(x_mm + val_off[0], y_mm + val_off[1])
        inst.value_field.text.attributes.horizontal_alignment = (
            HorizontalAlignment.HA_CENTER
            if abs(val_off[0]) < 0.05
            else (HorizontalAlignment.HA_RIGHT if val_off[0] < 0 else HorizontalAlignment.HA_LEFT)
        )

    inst.proto.ClearField("definition")
    self.sch.update_items([inst])
    return pin_map


KipySchematic.place = _fixed_kipy_place  # type: ignore[method-assign]

BB: Tuple[float, float] = (30.0, 20.0)
MAX_ROWS = 63


def vx(pt: Vector2) -> float:
    """Convert `Vector2.x` nanometers to millimeters."""
    return round(pt.x / 1_000_000.0, 4)


def vy(pt: Vector2) -> float:
    """Convert `Vector2.y` nanometers to millimeters."""
    return round(pt.y / 1_000_000.0, 4)


def place_label(
    sch: KipySchematic,
    name: str,
    x_mm: float,
    y_mm: float,
    angle_deg: float = 0.0,
    size_mm: float = 1.15,
) -> None:
    """Place a KiCad 11 `LocalLabel` directly (`SLSS_BOTTOM` for 270 deg)."""
    lb = LocalLabel()
    lb.text.value = name
    lb.position = v2(x_mm, y_mm)
    ang = int(round(angle_deg)) % 360
    spin_map = {
        0: SchematicLabelSpinStyle.SLSS_RIGHT,
        90: SchematicLabelSpinStyle.SLSS_UP,
        180: SchematicLabelSpinStyle.SLSS_LEFT,
        270: SchematicLabelSpinStyle.SLSS_BOTTOM,
    }
    lb.spin_style = spin_map.get(ang, SchematicLabelSpinStyle.SLSS_RIGHT)
    lb.text.attributes.size = v2(size_mm, size_mm)
    sch._pending.append(lb)

# AF-200 PTFE insulated wire colors (RGB 0..1)
CLR_BLUE = (0.14, 0.44, 0.86)
CLR_GREEN = (0.12, 0.66, 0.28)
CLR_YELLOW = (0.93, 0.74, 0.08)
CLR_CYAN = (0.10, 0.72, 0.78)
CLR_WHITE = (0.91, 0.92, 0.94)
CLR_PURPLE = (0.62, 0.26, 0.80)
CLR_ORANGE = (0.92, 0.46, 0.10)


def bb102_has_rail_hole(row: int) -> bool:
    """Exact Global BB-102 63-row power-rail hole mask matching `radiocourse_lib11.py`."""
    if row in (1, 63):
        return False
    pos_in_60 = row - 2
    if pos_in_60 == 30:
        return False
    blk = pos_in_60 if pos_in_60 < 30 else (pos_in_60 - 1)
    return (blk % 6) != 5


def hx(u: float) -> float:
    """Convert breadboard column unit `u` (`a=0 .. j=11`, `+L=-3`, `-R=14`) to PCB X mm."""
    return round(BB[0] + u * PITCH, 4)


def hy(r: float) -> float:
    """Convert 1-based breadboard row `r` (`1..63`, fractional allowed for corridors) to PCB Y mm."""
    return round(BB[1] + (r - 1.0) * PITCH, 4)


def hole(col: str, row: int) -> Tuple[float, float]:
    """Return validated `(x_mm, y_mm)` of a real socket hole on `Global_BB102`."""
    if not (1 <= row <= MAX_ROWS):
        raise ValueError(f"Row {row} out of Global_BB102 range 1..{MAX_ROWS}")
    if col not in COL_UNITS:
        raise ValueError(f"Unknown breadboard column {col!r}")
    if col in ("+L", "-L", "+R", "-R") and not bb102_has_rail_hole(row):
        raise ValueError(f"Global_BB102 rail {col} has NO socket hole at row {row}")
    return (hx(COL_UNITS[col]), hy(row))


def audit_and_route_bb102_strips(brd: KipyBoard) -> None:
    """Verify 0 shared holes, 0 strip net conflicts, 0 rail hole misses, and route `BL_B_Cu` strips."""
    inv_col = {u: c for c, u in COL_UNITS.items()}
    occupied: Dict[Tuple[str, int], Tuple[str, str, str]] = {}
    strip_pads: Dict[Tuple[str, int], List[Tuple[float, float, str, str]]] = defaultdict(list)
    rail_pads: Dict[str, List[Tuple[float, float, str, str]]] = defaultdict(list)

    for (ref, pnum), pad in sorted(brd.pads.items()):
        x_mm, y_mm = brd.pad_xy_mm(ref, pnum)
        u_f = (x_mm - BB[0]) / PITCH
        r_f = (y_mm - BB[1]) / PITCH + 1.0
        u_i = int(round(u_f))
        r_i = int(round(r_f))
        if abs(u_f - u_i) > 1e-2 or abs(r_f - r_i) > 1e-2 or u_i not in inv_col:
            raise RuntimeError(f"Pad {ref}.{pnum} at ({x_mm}, {y_mm}) is off BB-102 grid!")
        col = inv_col[u_i]
        if not (1 <= r_i <= MAX_ROWS):
            raise RuntimeError(f"Pad {ref}.{pnum} at {col}{r_i} outside rows 1..{MAX_ROWS}!")
        if col in ("+L", "-L", "+R", "-R") and not bb102_has_rail_hole(r_i):
            raise RuntimeError(f"Pad {ref}.{pnum} at {col}{r_i} lands on missing BB-102 rail hole!")

        net_name = pad.net.name
        if (col, r_i) in occupied:
            oref, opnum, onet = occupied[(col, r_i)]
            raise RuntimeError(
                f"Duplicate hole {col}{r_i}: {ref}.{pnum} ({net_name}) collides with {oref}.{opnum} ({onet})!"
            )
        occupied[(col, r_i)] = (ref, pnum, net_name)

        if col in ("a", "b", "c", "d", "e"):
            strip_pads[("L", r_i)].append((x_mm, y_mm, net_name, f"{ref}.{pnum}"))
        elif col in ("f", "g", "h", "i", "j"):
            strip_pads[("R", r_i)].append((x_mm, y_mm, net_name, f"{ref}.{pnum}"))
        else:
            rail_pads[col].append((x_mm, y_mm, net_name, f"{ref}.{pnum}"))

    # 1) Route horizontal 5-hole spring strips (`BL_B_Cu`) where >=2 pads share a strip
    for (side, r_i), plist in sorted(strip_pads.items()):
        active_nets = {n for _, _, n, _ in plist if n != ""}
        empty_pads = [tag for _, _, n, tag in plist if n == ""]
        if len(active_nets) > 1:
            raise RuntimeError(f"Strip {side}{r_i} shorts multiple nets: {plist}")
        if active_nets and empty_pads:
            raise RuntimeError(
                f"Strip {side}{r_i} has active net {active_nets} touching unused pad(s) {empty_pads}: {plist}"
            )
        if len(plist) >= 2 and len(active_nets) == 1:
            net_name = next(iter(active_nets))
            plist_sorted = sorted(plist, key=lambda item: item[0])
            pts = [(px, py) for px, py, _, _ in plist_sorted]
            brd.track_mm(pts, net_name, layer=BL.BL_B_Cu, width_mm=0.50)

    # 2) Route vertical power rails (`BL_B_Cu`)
    for rcol, plist in sorted(rail_pads.items()):
        nets = {n for _, _, n, _ in plist}
        if len(nets) != 1 or "" in nets:
            raise RuntimeError(f"Power rail {rcol} has inconsistent nets: {plist}")
        net_name = next(iter(nets))
        plist_sorted = sorted(plist, key=lambda item: item[1])
        if len(plist_sorted) >= 2:
            pts = [(px, py) for px, py, _, _ in plist_sorted]
            brd.track_mm(pts, net_name, layer=BL.BL_B_Cu, width_mm=0.55)


def fcu_wire(brd: KipyBoard, net_name: str, pts_ur: Sequence[Tuple[float, float]], width_mm: float = 0.42) -> None:
    """Route a top-side insulated board-level hookup wire along `(u, r)` grid/corridor coordinates."""
    brd.track_mm([(hx(u), hy(r)) for u, r in pts_ur], net_name, layer=BL.BL_F_Cu, width_mm=width_mm)


def place_inline_jumper(
    sch: KipySchematic,
    ref: str,
    fp_id: str,
    x_center: float,
    y_line: float,
    net_right: str,
    ref_dy: float = -2.2,
    stub_grids: int = 2,
) -> Vector2:
    """Place a horizontal `AF-200` jumper (`Device:R` at `SSO_90`, `hide_val=True`) ending with a right label stub.
    Returns left pin `Vector2` (`pin 1`).
    """
    pm = sch.place(
        "Device:R",
        ref,
        "AF-200",
        x_center,
        y_line,
        ori=SSO.SSO_90,
        footprint=fp_id,
        ref_off=(0.0, ref_dy),
        hide_val=True,
    )
    p_end = v2(vx(pm["2"]) + g(stub_grids), y_line)
    sch.wire(pm["2"], p_end)
    place_label(sch, net_right, vx(pm["2"]) + g(stub_grids), y_line, angle_deg=0.0, size_mm=1.15)
    return pm["1"]


# ===========================================================================
# PROJECT 1: `part3-lab1` — Single-Channel Heterodyne Receiver (`BB-102`)
# ===========================================================================


def build_part3_lab1() -> Tuple[pathlib.Path, pathlib.Path]:
    proj_ns = "p3l1"
    proj_dir = SCHEM_ROOT / "part3-lab1"
    stem = "part3-lab1"
    docs_base = "part3-lab1-het"

    # 1. Pre-build all 10 color-coded 3D AF-200 jumpers BEFORE opening `kipy` session
    jw_defs = [
        ("JW1", hole("b", 28), hole("b", 7), CLR_BLUE, 4.2),     # I2C SCL -> GP5_SCL
        ("JW2", hole("b", 29), hole("b", 6), CLR_GREEN, 4.8),    # I2C SDA -> GP4_SDA
        ("JW3", hole("h", 28), hole("h", 38), CLR_YELLOW, 4.2),  # Si5351A CLK0 -> CD4066 CTLA
        ("JW4", hole("b", 38), hole("b", 48), CLR_WHITE, 4.0),   # Mixer OUTA -> MCP602 IN1+
        ("JW5", hole("d", 51), hole("i", 10), CLR_CYAN, 7.2),    # Anti-alias IF -> GP26_ADC0
        ("JW6", hole("d", 55), hole("a", 14), CLR_YELLOW, 5.4),  # S1 CLK -> GP10_E1A
        ("JW7", hole("e", 56), hole("b", 15), CLR_GREEN, 6.0),   # S1 DT -> GP11_E1B
        ("JW8", hole("d", 61), hole("a", 16), CLR_BLUE, 6.6),    # S2 CLK -> GP12_E2A
        ("JW9", hole("e", 62), hole("b", 17), CLR_PURPLE, 7.2),  # S2 DT -> GP13_E2B
        ("JW10", hole("a", 20), hole("f", 54), CLR_ORANGE, 7.8), # GP15_PWM -> Audio RC filter
    ]
    jw_fps: Dict[str, str] = {}
    for jref, p1_xy, p2_xy, rgb, z_arch in jw_defs:
        jw_fps[jref] = make_jumper_fp11(proj_ns, jref, p1_xy, p2_xy, color_rgb=rgb, z_arch=z_arch)

    with open_project_pair(
        proj_dir=proj_dir,
        stem=stem,
        custom_sym_libs=[("RadioCourse", SYM_PATH)],
        custom_fp_libs=[("RadioCourse", PRETTY_DIR)],
        title="Part 3 Lab 1: 40m Heterodyne Receiver (Si5351A + CD4066BE + MCP602 + Pico 2 WH)",
        comment1="Global BB-102 (63 rows) — Single-channel RF-to-IF receiver",
    ) as (_kicad, sch, brd, sch_path, pcb_path):
        # Breadboard mechanical sync (`0 --schematic-parity`)
        sch.place(
            "RadioCourse:Mechanical_Sync",
            "H1",
            "BB-102",
            g(5),
            g(5),
            footprint="RadioCourse:Global_BB102",
            hide_ref=True,
            hide_val=True,
        )

        sch.text(
            "Part 3 Lab 1: 40m (7 MHz) Heterodyne Receiver — Si5351A + CD4066BE + MCP602 + Pico 2 WH",
            g(6),
            g(4),
            size_mm=1.9,
            bold=True,
        )

        # Dashed didactic sections (kept clear of bottom-right A4 title block)
        sch.section_box(g(4), g(7), g(46), g(43), "1. 40m RF Tank & CMOS Switch Mixer (L1, U2)")
        sch.section_box(g(4), g(45), g(46), g(78), "2. Si5351A LO & Analog Rail Filter (U3, J2, L2)")
        sch.section_box(g(47), g(7), g(80), g(65), "3. Active IF Amplifier, VREF Buffer & AA Filter (U4)")
        sch.section_box(g(81), g(7), g(114), g(68), "4. RP2350 DSP, Dual Encoders & PWM Audio (U1, S1, S2, J3)")

        # -------------------------------------------------------------------
        # Section 1: Antenna + 7 MHz T50-2 LC Tank + CD4066BE Mixer (`U2`)
        # -------------------------------------------------------------------
        p_ae1 = sch.place(
            "Device:Antenna",
            "AE1",
            "40m_Wire",
            g(7),
            g(15),
            ref_off=(5.8, -4.2),
            val_off=(6.6, -1.8),
            exclude_board=True,
            exclude_bom=True,
        )
        p_j1 = sch.place(
            "Connector_Generic:Conn_01x01",
            "J1",
            "ANT_IN",
            g(11),
            g(17),
            footprint="RadioCourse:PinHeader_1x01_Post",
            ref_off=(0.0, -3.2),
            val_off=(0.0, 3.2),
        )
        sch.wire_ortho(p_ae1["1"], p_j1["1"], hv_first=False)

        p_c1 = sch.place(
            "Device:C",
            "C1",
            "100p NP0",
            g(14) + 1.27,
            g(17),
            ori=SSO.SSO_90,
            footprint="RadioCourse:C_Disc_Span2V",
            ref_off=(0.0, -3.2),
            val_off=(0.0, 3.2),
        )
        sch.wire_ortho(p_j1["1"], p_c1["1"])

        # Parallel 7 MHz tank: C2 (220p NP0) || L1 (2.2u T50-2) to GND
        tank_x1, tank_x2 = g(18), g(22)
        sch.wire_mm(vx(p_c1["2"]), g(17), tank_x2, g(17))
        sch.junction_mm(tank_x1, g(17))
        sch.junction_mm(tank_x2, g(17))

        p_c2 = sch.place(
            "Device:C",
            "C2",
            "220p NP0",
            tank_x1,
            g(21) + 1.27,
            footprint="RadioCourse:C_Disc_Span2H",
            ref_off=(-2.5, -1.2),
            val_off=(-2.5, 1.4),
        )
        p_l1 = sch.place(
            "Device:L",
            "L1",
            "2.2u T50-2",
            tank_x2,
            g(21) + 1.27,
            footprint="RadioCourse:L_Toroid_T50_2_V",
            ref_off=(2.2, -1.2),
            val_off=(2.2, 1.4),
        )
        sch.wire(v2(tank_x1, g(17)), p_c2["1"])
        sch.wire(v2(tank_x2, g(17)), p_l1["1"])
        sch.wire_mm(tank_x1, g(25), tank_x2, g(25))
        sch.wire(p_c2["2"], v2(tank_x1, g(25)))
        sch.wire(p_l1["2"], v2(tank_x2, g(25)))
        sch.junction_mm(tank_x1, g(25))
        p_gnd_tank = sch.power("GND", tank_x1, g(26))
        sch.wire(v2(tank_x1, g(25)), p_gnd_tank)

        # AC coupling C3 (1n NP0) + VREF bias R3 (47k) into U2.INA
        p_c3 = sch.place(
            "Device:C",
            "C3",
            "1n NP0",
            g(25) + 1.27,
            g(17),
            ori=SSO.SSO_90,
            footprint="RadioCourse:C_Disc_Span4V",
            ref_off=(0.0, -3.2),
            val_off=(0.0, 3.2),
        )
        sch.wire_mm(tank_x2, g(17), vx(p_c3["1"]), g(17))

        p_r3 = sch.place(
            "Device:R",
            "R3",
            "47k",
            g(28),
            g(12) + 1.27,
            footprint="RadioCourse:R_Axial_Span2V",
            ref_off=(2.4, -1.0),
            val_off=(2.4, 1.2),
        )
        sch.wire_mm(g(28), g(10), vx(p_r3["1"]), vy(p_r3["1"]))
        place_label(sch, "VREF", g(28), g(10), angle_deg=90.0, size_mm=1.15)
        sch.wire_mm(vx(p_c3["2"]), g(17), g(28), g(17))
        sch.wire(p_r3["2"], v2(g(28), g(17)))
        sch.junction_mm(g(28), g(17))

        # U2: CD4066BE Quad CMOS Switch (Switch A active; B, C, D cleanly grounded)
        p_u2 = sch.place(
            "RadioCourse:CD4066BE_Quad",
            "U2",
            "CD4066BE",
            g(34),
            g(27),
            footprint="RadioCourse:DIP14_CD4066BE",
            ref_off=(0.0, -17.2),
            val_off=(0.0, 18.2),
        )
        # Active Switch A: INA [1], CTLA [13]
        sch.wire_ortho(v2(g(28), g(17)), p_u2["1"], hv_first=False)
        sch.wire_mm(g(26), vy(p_u2["13"]), vx(p_u2["13"]), vy(p_u2["13"]))
        place_label(sch, "LO_CLK0", g(26), vy(p_u2["13"]), angle_deg=180.0, size_mm=1.15)

        # Tie unused switch inputs & controls (INB[4], CTLB[5], INC[8], CTLC[6], IND[11], CTLD[12]) + VSS[7] to GND
        gnd_bus_x = g(28)
        for pnum in ("4", "5", "8", "6", "11", "12"):
            py = vy(p_u2[pnum])
            sch.wire_mm(gnd_bus_x, py, vx(p_u2[pnum]), py)
            if pnum != "4":
                sch.junction_mm(gnd_bus_x, py)
        sch.wire_mm(gnd_bus_x, vy(p_u2["4"]), gnd_bus_x, g(40))
        p_gnd_u2l = sch.power("GND", gnd_bus_x, g(41))
        sch.wire(v2(gnd_bus_x, g(40)), p_gnd_u2l)

        # Unused switch outputs OUTB[3], OUTC[9], OUTD[10] -> NC
        for pnum in ("3", "9", "10"):
            sch.nc(p_u2[pnum])

        # U2 VDD [14] -> +3.3VA, VSS [7] -> GND
        p_vdda_u2 = sch.power("+3.3VA", g(39), g(18))
        sch.wire_ortho(p_u2["14"], p_vdda_u2, hv_first=True)
        p_gnd_u2r = sch.power("GND", g(39), g(39))
        sch.wire_ortho(p_u2["7"], p_gnd_u2r, hv_first=True)

        # Mixer IF hold capacitor C8 (10n) + JW4 jumper to IF_IN
        if_x = g(40)
        sch.wire_mm(vx(p_u2["2"]), vy(p_u2["2"]), if_x, vy(p_u2["2"]))
        sch.junction_mm(if_x, vy(p_u2["2"]))
        p_c8 = sch.place(
            "Device:C",
            "C8",
            "10n",
            if_x,
            g(27) + 1.27,
            footprint="RadioCourse:C_Disc_Span2V",
            ref_off=(2.4, -1.0),
            val_off=(2.4, 1.2),
        )
        sch.wire(v2(if_x, vy(p_u2["2"])), p_c8["1"])
        p_gnd_c8 = sch.power("GND", if_x, g(31))
        sch.wire(p_c8["2"], p_gnd_c8)

        jw4_in = place_inline_jumper(sch, "JW4", jw_fps["JW4"], g(41) + 1.27, vy(p_u2["2"]), "IF_IN", ref_dy=-2.5, stub_grids=1)
        sch.wire(v2(if_x, vy(p_u2["2"])), jw4_in)

        # -------------------------------------------------------------------
        # Section 2: Si5351A LO (`U3`) + Power Entry (`J2, D1`) + Choke (`L2`)
        # -------------------------------------------------------------------
        p_u3 = sch.place(
            "RadioCourse:Si5351A_Module",
            "U3",
            "Si5351A",
            g(21),
            g(55),
            footprint="RadioCourse:Si5351A_Breakout_6Pin",
            ref_off=(0.0, -11.8),
            val_off=(0.0, 12.2),
        )
        p_vdda_u3 = sch.power("+3.3VA", g(16), g(50))
        sch.wire_ortho(p_u3["1"], p_vdda_u3, hv_first=True)
        p_gnd_u3 = sch.power("GND", g(28), g(60))
        sch.wire_ortho(p_u3["4"], p_gnd_u3, hv_first=True)
        sch.nc(p_u3["6"])  # CLK1 unused in single-channel Lab 1

        # CLK0 -> JW3 -> LO_CLK0
        jw3_in = place_inline_jumper(sch, "JW3", jw_fps["JW3"], g(30) + 1.27, vy(p_u3["5"]), "LO_CLK0")
        sch.wire(p_u3["5"], jw3_in)

        # I2C pull-ups R1 (SCL), R2 (SDA) to +3V3 + JW1, JW2 to Pico I2C0
        p_r1 = sch.place(
            "Device:R",
            "R1",
            "4.7k",
            g(14),
            g(51) + 1.27,
            footprint="RadioCourse:R_Axial_Span3H",
            ref_off=(-3.4, -1.0),
            val_off=(-3.4, 1.2),
        )
        p_r2 = sch.place(
            "Device:R",
            "R2",
            "4.7k",
            g(11),
            g(51) + 1.27,
            footprint="RadioCourse:R_Axial_Span3H",
            ref_off=(-3.4, -1.0),
            val_off=(-3.4, 1.2),
        )
        p_3v3_i2c = sch.power("+3V3", g(11), g(49))
        sch.wire_mm(g(11), g(50), g(14), g(50))
        sch.wire(p_3v3_i2c, v2(g(11), g(50)))
        sch.junction_mm(g(11), g(50))
        sch.wire(v2(g(14), g(50)), p_r1["1"])
        sch.wire(v2(g(11), g(50)), p_r2["1"])

        scl_y = vy(p_u3["2"])
        sda_y = vy(p_u3["3"])
        sch.wire_mm(g(14), vy(p_r1["2"]), g(14), scl_y)
        sch.wire_mm(g(14), scl_y, vx(p_u3["2"]), scl_y)
        sch.junction_mm(g(14), scl_y)
        sch.wire_mm(g(11), vy(p_r2["2"]), g(11), sda_y)
        sch.wire_mm(g(11), sda_y, vx(p_u3["3"]), sda_y)
        sch.junction_mm(g(11), sda_y)

        # Inline JW1 (SCL -> GP5_SCL) and JW2 (SDA -> GP4_SDA) pointing left
        p_jw1 = sch.place(
            "Device:R",
            "JW1",
            "AF-200",
            g(8) + 1.27,
            scl_y,
            ori=SSO.SSO_270,
            footprint=jw_fps["JW1"],
            ref_off=(0.0, -2.2),
            hide_val=True,
        )
        sch.wire(v2(g(14), scl_y), p_jw1["1"])
        sch.wire_mm(g(6), scl_y, vx(p_jw1["2"]), scl_y)
        place_label(sch, "GP5_SCL", g(6), scl_y, angle_deg=180.0, size_mm=1.1)

        p_jw2 = sch.place(
            "Device:R",
            "JW2",
            "AF-200",
            g(8) + 1.27,
            sda_y,
            ori=SSO.SSO_270,
            footprint=jw_fps["JW2"],
            ref_off=(0.0, 2.5),
            hide_val=True,
        )
        sch.wire(v2(g(11), sda_y), p_jw2["1"])
        sch.wire_mm(g(6), sda_y, vx(p_jw2["2"]), sda_y)
        place_label(sch, "GP4_SDA", g(6), sda_y, angle_deg=180.0, size_mm=1.1)

        # Power Entry J2 (+5V_IN) -> D1 (BAT41) -> VSYS + C17 (10u) + PWR_FLAGs
        p_j2 = sch.place(
            "Connector_Generic:Conn_01x02",
            "J2",
            "5V_IN",
            g(9),
            g(66),
            mirror_y=True,
            footprint="RadioCourse:PinHeader_1x02_V",
            ref_off=(-1.5, -3.5),
            val_off=(-1.5, 5.5),
        )
        p_d1 = sch.place(
            "Device:D_Schottky",
            "D1",
            "BAT41",
            g(14) + 1.27,
            g(66),
            ori=SSO.SSO_180,
            footprint="RadioCourse:D_DO35_Span2V",
            ref_off=(0.0, -2.8),
            val_off=(0.0, 2.8),
        )
        sch.wire(p_j2["1"], p_d1["2"])
        p_gnd_j2 = sch.power("GND", g(12), g(69))
        sch.wire_ortho(p_j2["2"], p_gnd_j2, hv_first=True)
        p_flg_gnd = sch.pwr_flag(g(11), g(68))
        sch.wire_ortho(p_flg_gnd, v2(g(12), g(67)), hv_first=True)
        sch.junction_mm(g(12), g(67))

        vsys_x = g(18)
        sch.wire_mm(vx(p_d1["1"]), g(66), g(20), g(66))
        place_label(sch, "VSYS", g(20), g(66), angle_deg=0.0, size_mm=1.15)
        sch.junction_mm(vsys_x, g(66))
        p_flg_vsys = sch.pwr_flag(vsys_x, g(64))
        sch.wire(p_flg_vsys, v2(vsys_x, g(66)))

        p_c17 = sch.place(
            "Device:C_Polarized",
            "C17",
            "10u",
            vsys_x,
            g(69) + 1.27,
            footprint="RadioCourse:CP_Radial_Span1V",
            ref_off=(-2.4, -1.0),
            val_off=(-2.4, 1.2),
        )
        sch.wire(v2(vsys_x, g(66)), p_c17["1"])
        p_gnd_c17 = sch.power("GND", vsys_x, g(73))
        sch.wire(p_c17["2"], p_gnd_c17)

        # RF Choke L2 (+3V3 -> +3.3VA) + local analog IC decoupling C4/C5 (U3), C6/C7 (U2), C9/C10 (U4), C18 (+3V3)
        p_3v3_f = sch.power("+3V3", g(24), g(65))
        p_c18 = sch.place(
            "Device:C",
            "C18",
            "100n",
            g(24),
            g(69) + 1.27,
            footprint="RadioCourse:C_Disc_Span1H",
            ref_off=(-2.4, -1.0),
            val_off=(-2.4, 1.2),
        )
        sch.wire(p_3v3_f, v2(g(24), g(66)))
        sch.junction_mm(g(24), g(66))
        sch.wire(v2(g(24), g(66)), p_c18["1"])
        p_gnd_c18 = sch.power("GND", g(24), g(73))
        sch.wire(p_c18["2"], p_gnd_c18)

        p_l2 = sch.place(
            "Device:L",
            "L2",
            "100u",
            g(27) + 1.27,
            g(66),
            ori=SSO.SSO_90,
            footprint="RadioCourse:L_Choke_Span2H",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        sch.wire(v2(g(24), g(66)), p_l2["1"])

        vdda_bus_y = g(66)
        gnd_cap_y = g(73)
        sch.wire_mm(vx(p_l2["2"]), vdda_bus_y, g(42), vdda_bus_y)
        p_vdda_bus = sch.power("+3.3VA", g(30), g(64))
        sch.wire(p_vdda_bus, v2(g(30), vdda_bus_y))
        sch.junction_mm(g(30), vdda_bus_y)
        p_flg_vdda = sch.pwr_flag(g(42), g(64))
        sch.wire(p_flg_vdda, v2(g(42), vdda_bus_y))
        sch.junction_mm(g(42), vdda_bus_y)

        decoup_specs = [
            ("C4", "100n", "Device:C", "RadioCourse:C_Disc_Span1H", g(30)),
            ("C5", "10u", "Device:C_Polarized", "RadioCourse:CP_Radial_Span1H", g(32)),
            ("C6", "100n", "Device:C", "RadioCourse:C_Disc_Span1H", g(34)),
            ("C7", "10u", "Device:C_Polarized", "RadioCourse:CP_Radial_Span1H", g(36)),
            ("C9", "100n", "Device:C", "RadioCourse:C_Disc_Span1H", g(38)),
            ("C10", "10u", "Device:C_Polarized", "RadioCourse:CP_Radial_Span1H", g(40)),
        ]
        for cref, cval, clib, cfp, cx in decoup_specs:
            pc = sch.place(clib, cref, cval, cx, g(69) + 1.27, footprint=cfp, ref_off=(1.1, -4.4), val_off=(1.1, 4.4))
            sch.wire(v2(cx, vdda_bus_y), pc["1"])
            sch.junction_mm(cx, vdda_bus_y)
            sch.wire(pc["2"], v2(cx, gnd_cap_y))
            if cx != g(40):
                sch.junction_mm(cx, gnd_cap_y)
        sch.wire_mm(g(30), gnd_cap_y, g(40), gnd_cap_y)
        p_gnd_dec = sch.power("GND", g(35), g(74))
        sch.junction_mm(g(35), gnd_cap_y)
        sch.wire(v2(g(35), gnd_cap_y), p_gnd_dec)

        # -------------------------------------------------------------------
        # Section 3: MCP602 Active IF Amp (Op1) + VREF Buffer (Op2) + AA RC
        # -------------------------------------------------------------------
        p_u4 = sch.place(
            "RadioCourse:MCP602_DIP8",
            "U4",
            "MCP602",
            g(61),
            g(36),
            footprint="RadioCourse:DIP8_MCP602",
            ref_off=(0.0, -11.8),
            val_off=(0.0, 12.2),
        )
        p_vdda_u4 = sch.power("+3.3VA", g(69), g(28))
        sch.wire_ortho(p_u4["8"], p_vdda_u4, hv_first=True)
        p_gnd_u4 = sch.power("GND", g(69), g(44))
        sch.wire_ortho(p_u4["4"], p_gnd_u4, hv_first=True)

        # Op1 IN1+ [3] <- IF_IN
        sch.wire_mm(g(51), vy(p_u4["3"]), vx(p_u4["3"]), vy(p_u4["3"]))
        place_label(sch, "IF_IN", g(51), vy(p_u4["3"]), angle_deg=180.0, size_mm=1.15)

        # Op1 Feedback: R7 (22k) || C13 (470p NP0) from IN1- [2] to OUT1 [1], plus R6 (1k) + C12 (1u) to VREF
        fb_x = g(53)
        out1_x = g(68)
        sch.wire_mm(fb_x, vy(p_u4["2"]), vx(p_u4["2"]), vy(p_u4["2"]))
        sch.junction_mm(fb_x, vy(p_u4["2"]))
        sch.wire_mm(fb_x, g(22), fb_x, vy(p_u4["2"]))
        sch.junction_mm(fb_x, g(22))

        p_c13 = sch.place(
            "Device:C",
            "C13",
            "470p NP0",
            g(60) + 1.27,
            g(17),
            ori=SSO.SSO_90,
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(0.0, -3.0),
            val_off=(0.0, 2.8),
        )
        p_r7 = sch.place(
            "Device:R",
            "R7",
            "22k",
            g(60) + 1.27,
            g(22),
            ori=SSO.SSO_90,
            footprint="RadioCourse:R_Axial_Span1V",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        sch.wire_ortho(v2(fb_x, g(22)), p_c13["1"], hv_first=False)
        sch.wire(v2(fb_x, g(22)), p_r7["1"])
        sch.wire_ortho(p_c13["2"], v2(out1_x, g(22)), hv_first=True)
        sch.wire(p_r7["2"], v2(out1_x, g(22)))
        sch.junction_mm(out1_x, g(22))
        sch.wire_mm(vx(p_u4["1"]), vy(p_u4["1"]), out1_x, vy(p_u4["1"]))
        sch.wire_mm(out1_x, g(22), out1_x, vy(p_u4["1"]))
        sch.junction_mm(out1_x, vy(p_u4["1"]))

        # AC ground leg of Op1 feedback: R6 (1k) + C12 (1u) to VREF
        p_r6 = sch.place(
            "Device:R",
            "R6",
            "1k",
            g(49),
            g(26) + 1.27,
            footprint="RadioCourse:R_Axial_Span2V",
            ref_off=(2.2, -1.0),
            val_off=(2.2, 1.2),
        )
        p_c12 = sch.place(
            "Device:C",
            "C12",
            "1u",
            g(49),
            g(20) + 1.27,
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(2.2, -1.0),
            val_off=(2.2, 1.2),
        )
        sch.wire_ortho(v2(fb_x, vy(p_u4["2"])), p_r6["2"], hv_first=True)
        sch.wire(p_c12["2"], p_r6["1"])
        sch.wire_mm(g(49), g(17), vx(p_c12["1"]), vy(p_c12["1"]))
        place_label(sch, "VREF", g(49), g(17), angle_deg=90.0, size_mm=1.15)

        # Anti-aliasing RC: R8 (470R) + C14 (4.7n) -> JW5 -> GP26_ADC0
        p_r8 = sch.place(
            "Device:R",
            "R8",
            "470R",
            g(70) + 1.27,
            vy(p_u4["1"]),
            ori=SSO.SSO_90,
            footprint="RadioCourse:R_Axial_Span5V",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        sch.wire(v2(out1_x, vy(p_u4["1"])), p_r8["1"])
        aa_x = g(73)
        sch.wire(p_r8["2"], v2(aa_x, vy(p_u4["1"])))
        sch.junction_mm(aa_x, vy(p_u4["1"]))
        p_c14 = sch.place(
            "Device:C",
            "C14",
            "4.7n",
            aa_x,
            g(39) + 1.27,
            footprint="RadioCourse:C_Disc_Span3H",
            ref_off=(3.4, -1.0),
            val_off=(3.4, 1.2),
        )
        sch.wire(v2(aa_x, vy(p_u4["1"])), p_c14["1"])
        p_gnd_c14 = sch.power("GND", aa_x, g(43))
        sch.wire(p_c14["2"], p_gnd_c14)

        jw5_in = place_inline_jumper(sch, "JW5", jw_fps["JW5"], g(75) + 1.27, vy(p_u4["1"]), "ADC0", ref_dy=-2.5, stub_grids=1)
        sch.wire(v2(aa_x, vy(p_u4["1"])), jw5_in)

        # Op2 Virtual-Ground Buffer (`VREF = +3.3VA / 2`): R4 (10k) + R5 (10k) + C11 (10u) -> IN2+ [5], IN2- [6] <-> OUT2 [7]
        vdiv_x = g(51)
        p_vdda_vref = sch.power("+3.3VA", vdiv_x, g(45))
        p_r4 = sch.place(
            "Device:R",
            "R4",
            "10k",
            vdiv_x,
            g(48) + 1.27,
            footprint="RadioCourse:R_Axial_Span2H",
            ref_off=(-3.4, -1.0),
            val_off=(-3.4, 1.2),
        )
        p_r5 = sch.place(
            "Device:R",
            "R5",
            "10k",
            vdiv_x,
            g(56) + 1.27,
            footprint="RadioCourse:R_Axial_Span2V",
            ref_off=(-3.4, -1.0),
            val_off=(-3.4, 1.2),
        )
        p_c11 = sch.place(
            "Device:C_Polarized",
            "C11",
            "10u",
            g(47),
            g(56) + 1.27,
            footprint="RadioCourse:CP_Radial_Span2V",
            ref_off=(-3.4, -1.0),
            val_off=(-3.4, 1.2),
        )
        sch.wire(p_vdda_vref, p_r4["1"])
        vdiv_y = g(53)
        sch.wire(p_r4["2"], v2(vdiv_x, vdiv_y))
        sch.wire(v2(vdiv_x, vdiv_y), p_r5["1"])
        sch.junction_mm(vdiv_x, vdiv_y)
        sch.wire_ortho(v2(vdiv_x, vdiv_y), p_c11["1"], hv_first=True)
        sch.wire_mm(vdiv_x, vdiv_y, g(55), vdiv_y)
        sch.wire_ortho(v2(g(55), vdiv_y), p_u4["5"], hv_first=False)

        sch.wire_mm(g(47), g(60), vdiv_x, g(60))
        sch.wire(p_c11["2"], v2(g(47), g(60)))
        sch.wire(p_r5["2"], v2(vdiv_x, g(60)))
        sch.junction_mm(vdiv_x, g(60))
        p_gnd_vref = sch.power("GND", vdiv_x, g(61))
        sch.wire(v2(vdiv_x, g(60)), p_gnd_vref)

        # Unity-gain loop: IN2- [6] -> OUT2 [7] -> VREF
        sch.wire_mm(g(53), vy(p_u4["6"]), vx(p_u4["6"]), vy(p_u4["6"]))
        sch.wire_mm(g(53), vy(p_u4["6"]), g(53), g(50))
        sch.wire_mm(g(53), g(50), g(71), g(50))
        sch.wire_mm(vx(p_u4["7"]), vy(p_u4["7"]), g(71), vy(p_u4["7"]))
        sch.wire_mm(g(71), vy(p_u4["7"]), g(71), g(50))
        sch.junction_mm(g(71), g(50))
        sch.wire_mm(g(71), g(50), g(73), g(50))
        place_label(sch, "VREF", g(73), g(50), angle_deg=0.0, size_mm=1.15)

        # -------------------------------------------------------------------
        # Section 4: Pico 2 WH (`U1`) + Dual Encoders (`S1, S2`) + PWM Audio (`J3`)
        # -------------------------------------------------------------------
        p_u1 = sch.place(
            "RadioCourse:Pico2_WH_Het1",
            "U1",
            "Pico_2_WH",
            g(97),
            g(21),
            footprint="RadioCourse:Pico2_WH_DIP40",
            ref_off=(0.0, -17.0),
            val_off=(0.0, 17.5),
        )
        # Left Pico pins: 39=VSYS, 36=3V3, 31=GP26_ADC0, 14..17=Encoders
        sch.wire_mm(g(83), vy(p_u1["39"]), vx(p_u1["39"]), vy(p_u1["39"]))
        place_label(sch, "VSYS", g(83), vy(p_u1["39"]), angle_deg=180.0, size_mm=1.15)

        p_3v3_u1 = sch.power("+3V3", g(86), vy(p_u1["36"]) - g(1))
        sch.wire_ortho(p_u1["36"], p_3v3_u1, hv_first=True)

        for pnum, net_lbl in (
            ("31", "ADC0"),
            ("14", "E1_CLK"),
            ("15", "E1_DT"),
            ("16", "E2_CLK"),
            ("17", "E2_DT"),
        ):
            sch.wire_mm(g(85), vy(p_u1[pnum]), vx(p_u1[pnum]), vy(p_u1[pnum]))
            place_label(sch, net_lbl, g(85), vy(p_u1[pnum]), angle_deg=180.0, size_mm=1.1)

        # Right Pico pins: 6=GP4_SDA, 7=GP5_SCL, 20=GP15_PWM, 33=AGND, 38=GND
        for pnum, net_lbl in (("6", "GP4_SDA"), ("7", "GP5_SCL")):
            sch.wire_mm(vx(p_u1[pnum]), vy(p_u1[pnum]), g(108), vy(p_u1[pnum]))
            place_label(sch, net_lbl, g(108), vy(p_u1[pnum]), angle_deg=0.0, size_mm=1.1)

        jw10_in = place_inline_jumper(sch, "JW10", jw_fps["JW10"], g(108) + 1.27, vy(p_u1["20"]), "PWM_AF", stub_grids=1)
        sch.wire(p_u1["20"], jw10_in)

        gnd_u1_x = g(108)
        sch.wire_mm(vx(p_u1["33"]), vy(p_u1["33"]), gnd_u1_x, vy(p_u1["33"]))
        sch.wire_mm(vx(p_u1["38"]), vy(p_u1["38"]), gnd_u1_x, vy(p_u1["38"]))
        sch.wire_mm(gnd_u1_x, vy(p_u1["33"]), gnd_u1_x, g(29))
        sch.junction_mm(gnd_u1_x, vy(p_u1["38"]))
        p_gnd_u1 = sch.power("GND", gnd_u1_x, g(30))
        sch.wire(v2(gnd_u1_x, g(29)), p_gnd_u1)

        # Dual Rotary Encoders S1 (Tuning) & S2 (Volume) stacked cleanly in Section 4
        for s_ref, s_val, sx, sy, jw_clk, jw_dt, lbl_clk, lbl_dt in (
            ("S1", "ENC_FREQ", g(93), g(39), "JW6", "JW7", "E1_CLK", "E1_DT"),
            ("S2", "ENC_VOL", g(93), g(50), "JW8", "JW9", "E2_CLK", "E2_DT"),
        ):
            ps = sch.place(
                "RadioCourse:Encoder_Module",
                s_ref,
                s_val,
                sx,
                sy,
                footprint="RadioCourse:Encoder_KY040_5Pin",
                ref_off=(0.0, -9.2),
                val_off=(0.0, 9.5),
            )
            p_vcc_s = sch.power("+3V3", sx - g(5), vy(ps["1"]) - g(1))
            sch.wire_ortho(ps["1"], p_vcc_s, hv_first=True)
            p_gnd_s = sch.power("GND", sx - g(5), vy(ps["2"]) + g(1))
            sch.wire_ortho(ps["2"], p_gnd_s, hv_first=True)
            sch.nc(ps["5"])

            j_clk_in = place_inline_jumper(sch, jw_clk, jw_fps[jw_clk], sx + g(6) + 1.27, vy(ps["3"]), lbl_clk, ref_dy=-2.0, stub_grids=1)
            sch.wire(ps["3"], j_clk_in)
            j_dt_in = place_inline_jumper(sch, jw_dt, jw_fps[jw_dt], sx + g(6) + 1.27, vy(ps["4"]), lbl_dt, ref_dy=2.4, stub_grids=1)
            sch.wire(ps["4"], j_dt_in)

        # PWM Audio Reconstruction Filter + 3.5 mm TRS Jack J3 (placed cleanly at x=g(83..111), y=g(59..67))
        af_y = g(60)
        sch.wire_mm(g(84), af_y, g(85), af_y)
        place_label(sch, "PWM_AF", g(84), af_y, angle_deg=180.0, size_mm=1.1)
        p_r9 = sch.place(
            "Device:R",
            "R9",
            "1k",
            g(86) + 1.27,
            af_y,
            ori=SSO.SSO_90,
            footprint="RadioCourse:R_Axial_Span2V",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        sch.wire(v2(g(85), af_y), p_r9["1"])
        filt_x = g(90)
        sch.wire(p_r9["2"], v2(filt_x, af_y))
        sch.junction_mm(filt_x, af_y)

        p_c15 = sch.place(
            "Device:C",
            "C15",
            "10n",
            filt_x,
            g(62) + 1.27,
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(-2.4, -0.8),
            val_off=(-2.4, 1.2),
        )
        sch.wire(v2(filt_x, af_y), p_c15["1"])
        p_gnd_c15 = sch.power("GND", filt_x, g(66))
        sch.wire(p_c15["2"], p_gnd_c15)

        p_c16 = sch.place(
            "Device:C_Polarized",
            "C16",
            "10u",
            g(94) + 1.27,
            af_y,
            ori=SSO.SSO_90,
            footprint="RadioCourse:CP_Radial_Span2V",
            ref_off=(0.0, -3.2),
            val_off=(0.0, 3.8),
        )
        sch.wire(v2(filt_x, af_y), p_c16["1"])

        p_j3 = sch.place(
            "RadioCourse:Jack_35mm_TRS",
            "J3",
            "PHONE_3.5",
            g(105),
            g(62),
            footprint="RadioCourse:Jack_35mm_TRS_Perim",
            ref_off=(0.0, -6.8),
            val_off=(0.0, 7.2),
        )
        trs_x = g(98)
        sch.wire(p_c16["2"], v2(trs_x, af_y))
        sch.wire_ortho(v2(trs_x, af_y), p_j3["1"], hv_first=False)
        sch.wire_ortho(v2(trs_x, af_y), p_j3["2"], hv_first=False)
        sch.junction_mm(trs_x, vy(p_j3["1"]))
        p_gnd_j3 = sch.power("GND", g(99), g(66))
        sch.wire_ortho(p_j3["3"], p_gnd_j3, hv_first=True)

        sch.finish()

        # -------------------------------------------------------------------
        # PCB Placement & Routing on `Global_BB102` (63 rows)
        # -------------------------------------------------------------------
        brd.sync_from_schematic()
        brd.place_fp("H1", BB[0], BB[1], hide_ref=True)
        brd.edge_rect(*bb_edge_bounds(BB, MAX_ROWS))

        # Modules & ICs down the ravine + perimeter connectors
        brd.place_fp("U1", *hole("c", 1), ref_dx=3.5 * PITCH, ref_dy=7.2 * PITCH, ref_size_mm=1.35)
        brd.place_fp("U3", *hole("e", 27), ref_dx=1.5 * PITCH, ref_dy=1.5 * PITCH, ref_size_mm=1.2)
        brd.place_fp("U2", *hole("e", 37), ref_dx=1.5 * PITCH, ref_dy=3.0 * PITCH, ref_size_mm=1.2)
        brd.place_fp("U4", *hole("e", 46), ref_dx=1.5 * PITCH, ref_dy=1.5 * PITCH, ref_size_mm=1.2)
        brd.place_fp("S1", *hole("a", 53), ref_dx=-1.45 * PITCH, ref_dy=2.0 * PITCH, ref_size_mm=1.15)
        brd.place_fp("S2", *hole("a", 59), ref_dx=-1.45 * PITCH, ref_dy=2.0 * PITCH, ref_size_mm=1.15)
        brd.place_fp("J1", *hole("a", 31), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("J2", *hole("j", 25), ref_dx=2.2, ref_dy=1.27)
        brd.place_fp("J3", *hole("j", 58), ref_dx=2.4, ref_dy=PITCH, ref_size_mm=1.15)

        # Supply choke, diode & decoupling
        brd.place_fp("C18", *hole("+L", 6), ref_dx=-2.0, ref_dy=0.0)
        brd.place_fp("L2", *hole("j", 21), ref_dx=PITCH, ref_dy=-2.3)
        brd.place_fp("D1", *hole("g", 23), ref_dx=-1.9, ref_dy=PITCH)
        brd.place_fp("C17", *hole("i", 23), ref_dx=2.1, ref_dy=1.27)
        brd.place_fp("C4", *hole("+R", 28), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("C5", *hole("+R", 29), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("C6", *hole("+R", 39), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("C7", *hole("+R", 40), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("C9", *hole("+R", 46), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("C10", *hole("+R", 47), ref_dx=-2.1, ref_dy=0.0)

        # I2C pull-ups & 40m RF Tank
        brd.place_fp("R1", *hole("+L", 28), ref_dx=1.5 * PITCH, ref_dy=-1.7)
        brd.place_fp("R2", *hole("+L", 29), ref_dx=1.5 * PITCH, ref_dy=1.7)
        brd.place_fp("C1", *hole("b", 31), ref_dx=2.0 * PITCH, ref_dy=0.0)
        brd.place_fp("C2", *hole("a", 33), angle_deg=180.0, ref_dx=-PITCH, ref_dy=-1.8)
        brd.place_fp("L1", *hole("c", 33), ref_dx=-0.4 * PITCH, ref_dy=1.5 * PITCH, ref_size_mm=1.2)
        brd.place_fp("C3", *hole("d", 33), ref_dx=1.25 * PITCH, ref_dy=1.5 * PITCH)
        brd.place_fp("R3", *hole("b", 35), ref_dx=-1.4 * PITCH, ref_dy=PITCH)
        brd.place_fp("C8", *hole("c", 38), ref_dx=-1.1 * PITCH, ref_dy=1.2 * PITCH)

        # Active IF Amp, VREF & AA RC + PWM Audio RC
        brd.place_fp("R4", *hole("+R", 49), angle_deg=180.0, ref_dx=-PITCH, ref_dy=-1.8)
        brd.place_fp("R5", *hole("h", 49), ref_dx=1.9, ref_dy=PITCH)
        brd.place_fp("C11", *hole("g", 49), ref_dx=-2.2, ref_dy=PITCH)
        brd.place_fp("R7", *hole("d", 47), angle_deg=180.0, ref_dx=0.5 * PITCH, ref_dy=0.5 * PITCH)
        brd.place_fp("C13", *hole("c", 47), angle_deg=180.0, ref_dx=-1.1 * PITCH, ref_dy=0.5 * PITCH)
        brd.place_fp("R6", *hole("b", 45), ref_dx=-1.4 * PITCH, ref_dy=0.5 * PITCH)
        brd.place_fp("C12", *hole("c", 44), ref_dx=0.0, ref_dy=-0.8 * PITCH)
        brd.place_fp("R8", *hole("a", 46), ref_dx=-0.9 * PITCH, ref_dy=3.5 * PITCH)
        brd.place_fp("C14", *hole("b", 51), angle_deg=180.0, ref_dx=-1.5 * PITCH, ref_dy=-1.8)
        brd.place_fp("R9", *hole("g", 54), ref_dx=-1.9, ref_dy=PITCH)
        brd.place_fp("C15", *hole("h", 56), ref_dx=-1.3 * PITCH, ref_dy=0.5 * PITCH)
        brd.place_fp("C16", *hole("i", 56), ref_dx=1.35 * PITCH, ref_dy=0.5 * PITCH)

        # Jumpers JW1..JW10 (hidden PCB references to keep breadboard assembly clean)
        for jref, p1_xy, _, _, _ in jw_defs:
            brd.place_fp(jref, p1_xy[0], p1_xy[1], hide_ref=True)

        brd.commit_placements()
        audit_and_route_bb102_strips(brd)

        # Clean orthogonal `BL_F_Cu` corridor hookups for local power/ground/reference ties (`0 vias`)
        n_gnd = brd.pad("U1", "38").net.name
        n_3v3 = brd.pad("U1", "36").net.name
        n_vdda = brd.pad("L2", "2").net.name
        n_vsys = brd.pad("U1", "39").net.name
        n_vref = brd.pad("U4", "7").net.name
        n_af = brd.pad("J3", "1").net.name

        # 1) VSYS: D1.1 (g=8, r=23) -> U1.39 (h=9, r=2) along ravine u=7.5
        fcu_wire(brd, n_vsys, [(9, 2), (7.5, 2), (7.5, 23), (8, 23)])

        # 2) +3V3: U1.36 (h=9, r=5) -> L2.1 (j=11, r=21) -> row-24 channel -> +L6 (C18.1), plus S1.1 & S2.1
        fcu_wire(brd, n_3v3, [(9, 5), (9, 4.5), (11.5, 4.5), (11.5, 21), (11, 21)])
        fcu_wire(brd, n_3v3, [(11, 21), (9.2, 21), (9.2, 24.0), (-3.6, 24.0), (-3.6, 6), (-3, 6)])
        fcu_wire(brd, n_3v3, [(-3, 29), (-3.6, 29), (-3.6, 53), (0, 53)])
        fcu_wire(brd, n_3v3, [(-3.6, 53), (-3.6, 59), (0, 59)])

        # 3) +3.3VA local hops to `+R` rail pads
        fcu_wire(brd, n_vdda, [(4, 27), (12.4, 27), (12.4, 28), (13, 28)])  # U3.1 -> C4.1 (+R28)
        fcu_wire(brd, n_vdda, [(7, 37), (12.4, 37), (12.4, 39), (13, 39)])  # U2.14 -> C6.1 (+R39)
        fcu_wire(brd, n_vdda, [(7, 46), (7, 45.5), (13, 45.5), (13, 46)])   # U4.8 -> C9.1 (+R46)

        # 4) VREF buffered bus along ravine center u=5.5: U4.6(f48) <-> U4.7(f47) <-> C12.1(c44) <-> R3.1(b35)
        fcu_wire(brd, n_vref, [(7, 48), (5.5, 48), (5.5, 47), (7, 47)])
        fcu_wire(brd, n_vref, [(5.5, 47), (5.5, 44), (2, 44)])
        fcu_wire(brd, n_vref, [(5.5, 44), (5.5, 35), (1, 35)])

        # 5) Stereo TRS tip+ring tie: J3.1 (j58) <-> J3.2 (j59)
        fcu_wire(brd, n_af, [(11, 58), (10.5, 58), (10.5, 59), (11, 59)])

        # 6) Left GND ties to `-L` rail (`u=-2`, corridor `u=-1.4`)
        fcu_wire(brd, n_gnd, [(4, 30), (-1.4, 30), (-1.4, 33), (-2, 33)])      # U3.4 -> C2.1 (-L33)
        fcu_wire(brd, n_gnd, [(2, 36), (-1.4, 36), (-1.4, 33)])                # L1.2 -> C2.1 (-L33)
        fcu_wire(brd, n_gnd, [(4, 40), (4, 41), (4, 42), (4, 43)])             # U2 left GND pins 4,5,6,7
        fcu_wire(brd, n_gnd, [(4, 43), (-1.4, 43), (-1.4, 51), (-2, 51)])      # U2.7 -> C14.1 (-L51)
        fcu_wire(brd, n_gnd, [(4, 49), (-1.4, 49), (-1.4, 51)])                # U4.4 -> C14.1 (-L51)

        # 7) Right GND ties to `-R` rail (`u=14`, corridor `u=14.6`), row-32 `-L <-> -R` tie, and S1/S2 GND
        fcu_wire(brd, n_gnd, [(9, 3), (9, 3.5), (8.3, 3.5), (8.3, 7.5), (9, 7.5), (9, 8)])  # U1.38 <-> U1.33
        fcu_wire(brd, n_gnd, [(9, 3), (14.6, 3), (14.6, 24), (10, 24)])        # U1.38 -> C17.2 (i24)
        fcu_wire(brd, n_gnd, [(-1.4, 32), (14.6, 32), (14.6, 28), (14, 28)])   # -L <-> -R28 (C4.2)
        fcu_wire(brd, n_gnd, [(14.6, 24), (14.6, 26), (11, 26)])               # C17.2 (i24) <-> J2.2 (j26)
        fcu_wire(brd, n_gnd, [(14.6, 26), (14.6, 28)])                        # -> -R28
        fcu_wire(brd, n_gnd, [(7, 39), (7, 39.5), (13.5, 39.5), (13.5, 39), (14, 39)])  # U2.12 -> -R39
        fcu_wire(brd, n_gnd, [(7, 40), (7, 40.5), (13.5, 40.5), (13.5, 40), (14, 40)])  # U2.11 -> -R40
        fcu_wire(brd, n_gnd, [(7, 43), (14.6, 43), (14.6, 40), (14, 40)])     # U2.8 -> -R40
        fcu_wire(brd, n_gnd, [(9, 51), (14.6, 51), (14.6, 47), (14, 47)])     # R5.2/C11.2 -> -R47
        fcu_wire(brd, n_gnd, [(9, 57), (14.6, 57), (14.6, 51)])               # C15.2 (h57) -> GND
        fcu_wire(brd, n_gnd, [(11, 60), (11, 61.2), (14.6, 61.2), (14.6, 57)])  # J3.3 (j60) -> GND
        fcu_wire(brd, n_gnd, [(9, 57), (9, 57.5), (5.5, 57.5), (5.5, 54), (0, 54)])  # S1.2 (a54) -> GND
        fcu_wire(brd, n_gnd, [(5.5, 57.5), (5.5, 60), (0, 60)])               # S2.2 (a60) -> GND

        brd.finish()

    verify_erc_and_drc(sch_path, pcb_path, fr4_grid_origin_mm=BB, fr4_pitch_mm=PITCH)
    export_project_outputs(
        sch_path=sch_path,
        pcb_path=pcb_path,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / f"{docs_base}-schematic.png",
        board_png_specs=[(IMG_DIR / f"{docs_base}-breadboard.png", None)],
        render_3d_specs=[
            {
                "out_png": IMG_DIR / f"{docs_base}-breadboard-3d.png",
                "width": 2400,
                "height": 2200,
                "rotate": "-30,0,22",
                "zoom": 0.95,
            }
        ],
    )
    print(f"[OK] Built, verified (0 ERC / 0 DRC / 0 parity), and exported {docs_base}")
    return sch_path, pcb_path


# ===========================================================================
# PROJECT 2: `part3-lab2` — Tayloe Quadrature I/Q SDR Receiver (`BB-102`)
# ===========================================================================


def build_part3_lab2() -> Tuple[pathlib.Path, pathlib.Path]:
    proj_ns = "p3l2"
    proj_dir = SCHEM_ROOT / "part3-lab2"
    stem = "part3-lab2"
    docs_base = "part3-lab2-iq-sdr"

    # 1. Pre-build all 13 color-coded 3D AF-200 jumpers BEFORE opening `kipy` session
    jw_defs = [
        ("JW1", hole("b", 27), hole("b", 7), CLR_BLUE, 4.2),     # I2C SCL -> GP5_SCL
        ("JW2", hole("b", 28), hole("b", 6), CLR_GREEN, 4.8),    # I2C SDA -> GP4_SDA
        ("JW3", hole("h", 27), hole("h", 38), CLR_YELLOW, 4.2),  # CLK0 (0 deg) -> CD4066 CTLA
        ("JW4", hole("i", 28), hole("d", 41), CLR_CYAN, 6.4),    # CLK1 (90 deg) -> CD4066 CTLB
        ("JW5", hole("d", 38), hole("b", 48), CLR_WHITE, 4.0),   # Tayloe I OUTA -> MCP602 IN1+
        ("JW6", hole("c", 39), hole("g", 49), CLR_PURPLE, 6.2),  # Tayloe Q OUTB -> MCP602 IN2+
        ("JW7", hole("d", 52), hole("i", 10), CLR_CYAN, 7.2),    # I Anti-alias -> GP26_ADCI
        ("JW8", hole("f", 52), hole("j", 9), CLR_YELLOW, 7.6),   # Q Anti-alias -> GP27_ADCQ
        ("JW9", hole("d", 55), hole("a", 14), CLR_GREEN, 5.4),   # S1 CLK -> GP10_E1A
        ("JW10", hole("e", 56), hole("b", 15), CLR_BLUE, 6.0),   # S1 DT -> GP11_E1B
        ("JW11", hole("d", 61), hole("a", 16), CLR_PURPLE, 6.6), # S2 CLK -> GP12_E2A
        ("JW12", hole("e", 62), hole("b", 17), CLR_WHITE, 7.2),  # S2 DT -> GP13_E2B
        ("JW13", hole("a", 20), hole("f", 54), CLR_ORANGE, 8.0), # GP15_PWM -> Audio RC filter
    ]
    jw_fps: Dict[str, str] = {}
    for jref, p1_xy, p2_xy, rgb, z_arch in jw_defs:
        jw_fps[jref] = make_jumper_fp11(proj_ns, jref, p1_xy, p2_xy, color_rgb=rgb, z_arch=z_arch)

    with open_project_pair(
        proj_dir=proj_dir,
        stem=stem,
        custom_sym_libs=[("RadioCourse", SYM_PATH)],
        custom_fp_libs=[("RadioCourse", PRETTY_DIR)],
        title="Part 3 Lab 2: 40m Tayloe Quadrature I/Q SDR Receiver (Si5351A 0/90 + CD4066BE + MCP602 + Pico 2 WH)",
        comment1="Global BB-102 (63 rows) — Quadrature sampling detector & Weaver DSP",
    ) as (_kicad, sch, brd, sch_path, pcb_path):
        # Breadboard mechanical sync (`0 --schematic-parity`)
        sch.place(
            "RadioCourse:Mechanical_Sync",
            "H1",
            "BB-102",
            g(5),
            g(5),
            footprint="RadioCourse:Global_BB102",
            hide_ref=True,
            hide_val=True,
        )

        sch.text(
            "Part 3 Lab 2: 40m Tayloe Quadrature I/Q SDR Receiver — Si5351A (0/90) + CD4066BE + MCP602 + Pico 2 WH",
            g(6),
            g(4),
            size_mm=1.8,
            bold=True,
        )

        sch.section_box(g(4), g(7), g(47), g(43), "1. 40m RF Tank & Tayloe Quadrature Detector (L1, U2)")
        sch.section_box(g(4), g(45), g(47), g(78), "2. Si5351A 0/90 Quadrature LO & Analog Rail (U3, J2, L2)")
        sch.section_box(g(48), g(7), g(80), g(74), "3. Dual Low-Noise Baseband I/Q Amp & VREF (U4)")
        sch.section_box(g(81), g(7), g(115), g(68), "4. RP2350 I/Q Weaver SDR, Encoders & Audio (U1, S1, S2, J3)")

        # -------------------------------------------------------------------
        # Section 1: Antenna + 7 MHz T50-2 Tank + Tayloe Detector (`U2`)
        # -------------------------------------------------------------------
        p_ae1 = sch.place(
            "Device:Antenna",
            "AE1",
            "40m_Wire",
            g(7),
            g(15),
            ref_off=(5.8, -4.2),
            val_off=(6.6, -1.8),
            exclude_board=True,
            exclude_bom=True,
        )
        p_j1 = sch.place(
            "Connector_Generic:Conn_01x01",
            "J1",
            "ANT_IN",
            g(11),
            g(17),
            footprint="RadioCourse:PinHeader_1x01_Post",
            ref_off=(0.0, -3.2),
            val_off=(0.0, 3.2),
        )
        sch.wire_ortho(p_ae1["1"], p_j1["1"], hv_first=False)

        p_c1 = sch.place(
            "Device:C",
            "C1",
            "100p NP0",
            g(14) + 1.27,
            g(17),
            ori=SSO.SSO_90,
            footprint="RadioCourse:C_Disc_Span2V",
            ref_off=(0.0, -3.2),
            val_off=(0.0, 3.2),
        )
        sch.wire_ortho(p_j1["1"], p_c1["1"])

        tank_x1, tank_x2 = g(18), g(22)
        sch.wire_mm(vx(p_c1["2"]), g(17), tank_x2, g(17))
        sch.junction_mm(tank_x1, g(17))
        sch.junction_mm(tank_x2, g(17))

        p_c2 = sch.place(
            "Device:C",
            "C2",
            "220p NP0",
            tank_x1,
            g(21) + 1.27,
            footprint="RadioCourse:C_Disc_Span2H",
            ref_off=(-2.5, -1.2),
            val_off=(-2.5, 1.4),
        )
        p_l1 = sch.place(
            "Device:L",
            "L1",
            "2.2u T50-2",
            tank_x2,
            g(21) + 1.27,
            footprint="RadioCourse:L_Toroid_T50_2_V",
            ref_off=(2.2, -1.2),
            val_off=(2.2, 1.4),
        )
        sch.wire(v2(tank_x1, g(17)), p_c2["1"])
        sch.wire(v2(tank_x2, g(17)), p_l1["1"])
        sch.wire_mm(tank_x1, g(25), tank_x2, g(25))
        sch.wire(p_c2["2"], v2(tank_x1, g(25)))
        sch.wire(p_l1["2"], v2(tank_x2, g(25)))
        sch.junction_mm(tank_x1, g(25))
        p_gnd_tank = sch.power("GND", tank_x1, g(26))
        sch.wire(v2(tank_x1, g(25)), p_gnd_tank)

        # AC coupling C3 (10n NP0) + VREF bias R5 (10k) into common Tayloe input (INA + INB)
        p_c3 = sch.place(
            "Device:C",
            "C3",
            "10n NP0",
            g(25) + 1.27,
            g(17),
            ori=SSO.SSO_90,
            footprint="RadioCourse:C_Disc_Span4V",
            ref_off=(0.0, -3.2),
            val_off=(0.0, 3.2),
        )
        sch.wire_mm(tank_x2, g(17), vx(p_c3["1"]), g(17))

        p_r5 = sch.place(
            "Device:R",
            "R5",
            "10k",
            g(28),
            g(12) + 1.27,
            footprint="RadioCourse:R_Axial_Span2V",
            ref_off=(2.4, -1.0),
            val_off=(2.4, 1.2),
        )
        sch.wire_mm(g(28), g(10), vx(p_r5["1"]), vy(p_r5["1"]))
        place_label(sch, "VREF", g(28), g(10), angle_deg=90.0, size_mm=1.15)
        sch.wire_mm(vx(p_c3["2"]), g(17), g(28), g(17))
        sch.wire(p_r5["2"], v2(g(28), g(17)))
        sch.junction_mm(g(28), g(17))

        # U2: CD4066BE Tayloe Quadrature Sampling Detector (Switches A=0 deg I, B=90 deg Q)
        p_u2 = sch.place(
            "RadioCourse:CD4066BE_Quad",
            "U2",
            "CD4066BE",
            g(34),
            g(27),
            footprint="RadioCourse:DIP14_CD4066BE",
            ref_off=(0.0, -17.2),
            val_off=(0.0, 18.2),
        )
        # Common RF_IQ into INA [1] & INB [4]
        sch.wire_mm(g(28), g(17), g(28), vy(p_u2["4"]))
        sch.wire_mm(g(28), vy(p_u2["1"]), vx(p_u2["1"]), vy(p_u2["1"]))
        sch.junction_mm(g(28), vy(p_u2["1"]))
        sch.wire_mm(g(28), vy(p_u2["4"]), vx(p_u2["4"]), vy(p_u2["4"]))

        # Quadrature LO inputs CTLA [13] = LO_I_0, CTLB [5] = LO_Q_90
        sch.wire_mm(g(25), vy(p_u2["13"]), vx(p_u2["13"]), vy(p_u2["13"]))
        place_label(sch, "LO_I_0", g(25), vy(p_u2["13"]), angle_deg=180.0, size_mm=1.1)
        sch.wire_mm(g(25), vy(p_u2["5"]), vx(p_u2["5"]), vy(p_u2["5"]))
        place_label(sch, "LO_Q_90", g(25), vy(p_u2["5"]), angle_deg=180.0, size_mm=1.1)

        # Unused Switches C & D inputs/controls (INC[8], CTLC[6], IND[11], CTLD[12]) -> GND; OUTC[9], OUTD[10] -> NC
        gnd_c_x = g(27)
        for pnum in ("8", "6", "11", "12"):
            py = vy(p_u2[pnum])
            sch.wire_mm(gnd_c_x, py, vx(p_u2[pnum]), py)
            if pnum != "8":
                sch.junction_mm(gnd_c_x, py)
        sch.wire_mm(gnd_c_x, vy(p_u2["8"]), gnd_c_x, g(40))
        p_gnd_u2l = sch.power("GND", gnd_c_x, g(41))
        sch.wire(v2(gnd_c_x, g(40)), p_gnd_u2l)
        sch.nc(p_u2["9"])
        sch.nc(p_u2["10"])

        p_vdda_u2 = sch.power("+3.3VA", g(38), g(17))
        sch.wire_ortho(p_u2["14"], p_vdda_u2, hv_first=True)
        p_gnd_u2r = sch.power("GND", g(39), g(40))
        sch.wire_ortho(p_u2["7"], p_gnd_u2r, hv_first=True)

        # Tayloe sampling capacitors: C8 (10n) on OUTA [2] (I) and C9 (10n) on OUTB [3] (Q) + JW5, JW6
        i_tap_x = g(40)
        q_tap_x = g(40)
        sch.wire_mm(vx(p_u2["2"]), vy(p_u2["2"]), i_tap_x, vy(p_u2["2"]))
        sch.junction_mm(i_tap_x, vy(p_u2["2"]))
        p_c8 = sch.place(
            "Device:C",
            "C8",
            "10n",
            i_tap_x,
            g(19) + 1.27,
            footprint="RadioCourse:C_Disc_Span4V",
            ref_off=(2.4, -1.0),
            val_off=(2.4, 1.2),
        )
        sch.wire(p_c8["2"], v2(i_tap_x, vy(p_u2["2"])))
        p_gnd_c8 = sch.power("GND", g(43), g(19))
        sch.wire_ortho(p_c8["1"], p_gnd_c8, hv_first=True)
        jw5_in = place_inline_jumper(sch, "JW5", jw_fps["JW5"], g(41) + 1.27, vy(p_u2["2"]), "BB_I", ref_dy=-2.2, stub_grids=1)
        sch.wire(v2(i_tap_x, vy(p_u2["2"])), jw5_in)

        sch.wire_mm(vx(p_u2["3"]), vy(p_u2["3"]), q_tap_x, vy(p_u2["3"]))
        sch.junction_mm(q_tap_x, vy(p_u2["3"]))
        p_c9 = sch.place(
            "Device:C",
            "C9",
            "10n",
            q_tap_x,
            g(31) + 1.27,
            footprint="RadioCourse:C_Disc_Span2H",
            ref_off=(2.4, -1.0),
            val_off=(2.4, 1.2),
        )
        sch.wire(v2(q_tap_x, vy(p_u2["3"])), p_c9["1"])
        p_gnd_c9 = sch.power("GND", q_tap_x, g(35))
        sch.wire(p_c9["2"], p_gnd_c9)
        jw6_in = place_inline_jumper(sch, "JW6", jw_fps["JW6"], g(41) + 1.27, vy(p_u2["3"]), "BB_Q", ref_dy=-2.2, stub_grids=1)
        sch.wire(v2(q_tap_x, vy(p_u2["3"])), jw6_in)

        # -------------------------------------------------------------------
        # Section 2: Si5351A 0/90 Quadrature LO (`U3`) + Power & Choke (`J2, D1, L2`)
        # -------------------------------------------------------------------
        p_u3 = sch.place(
            "RadioCourse:Si5351A_Module",
            "U3",
            "Si5351A",
            g(21),
            g(55),
            footprint="RadioCourse:Si5351A_Breakout_6Pin",
            ref_off=(0.0, -11.8),
            val_off=(0.0, 12.2),
        )
        p_vdda_u3 = sch.power("+3.3VA", g(16), g(50))
        sch.wire_ortho(p_u3["1"], p_vdda_u3, hv_first=True)
        p_gnd_u3 = sch.power("GND", g(28), g(60))
        sch.wire_ortho(p_u3["4"], p_gnd_u3, hv_first=True)

        # CLK0 (0 deg) -> JW3 -> LO_I_0; CLK1 (90 deg) -> JW4 -> LO_Q_90
        jw3_in = place_inline_jumper(sch, "JW3", jw_fps["JW3"], g(30) + 1.27, vy(p_u3["5"]), "LO_I_0", ref_dy=-2.2)
        sch.wire(p_u3["5"], jw3_in)
        jw4_in = place_inline_jumper(sch, "JW4", jw_fps["JW4"], g(30) + 1.27, vy(p_u3["6"]), "LO_Q_90", ref_dy=2.5)
        sch.wire(p_u3["6"], jw4_in)

        # I2C pull-ups R1, R2 + JW1, JW2
        p_r1 = sch.place(
            "Device:R",
            "R1",
            "4.7k",
            g(14),
            g(51) + 1.27,
            footprint="RadioCourse:R_Axial_Span3H",
            ref_off=(-3.4, -1.0),
            val_off=(-3.4, 1.2),
        )
        p_r2 = sch.place(
            "Device:R",
            "R2",
            "4.7k",
            g(11),
            g(51) + 1.27,
            footprint="RadioCourse:R_Axial_Span3H",
            ref_off=(-3.4, -1.0),
            val_off=(-3.4, 1.2),
        )
        p_3v3_i2c = sch.power("+3V3", g(11), g(49))
        sch.wire_mm(g(11), g(50), g(14), g(50))
        sch.wire(p_3v3_i2c, v2(g(11), g(50)))
        sch.junction_mm(g(11), g(50))
        sch.wire(v2(g(14), g(50)), p_r1["1"])
        sch.wire(v2(g(11), g(50)), p_r2["1"])

        scl_y = vy(p_u3["2"])
        sda_y = vy(p_u3["3"])
        sch.wire_mm(g(14), vy(p_r1["2"]), g(14), scl_y)
        sch.wire_mm(g(14), scl_y, vx(p_u3["2"]), scl_y)
        sch.junction_mm(g(14), scl_y)
        sch.wire_mm(g(11), vy(p_r2["2"]), g(11), sda_y)
        sch.wire_mm(g(11), sda_y, vx(p_u3["3"]), sda_y)
        sch.junction_mm(g(11), sda_y)

        p_jw1 = sch.place(
            "Device:R",
            "JW1",
            "AF-200",
            g(8) + 1.27,
            scl_y,
            ori=SSO.SSO_270,
            footprint=jw_fps["JW1"],
            ref_off=(0.0, -2.2),
            hide_val=True,
        )
        sch.wire(v2(g(14), scl_y), p_jw1["1"])
        sch.wire_mm(g(6), scl_y, vx(p_jw1["2"]), scl_y)
        place_label(sch, "GP5_SCL", g(6), scl_y, angle_deg=180.0, size_mm=1.1)

        p_jw2 = sch.place(
            "Device:R",
            "JW2",
            "AF-200",
            g(8) + 1.27,
            sda_y,
            ori=SSO.SSO_270,
            footprint=jw_fps["JW2"],
            ref_off=(0.0, 2.5),
            hide_val=True,
        )
        sch.wire(v2(g(11), sda_y), p_jw2["1"])
        sch.wire_mm(g(6), sda_y, vx(p_jw2["2"]), sda_y)
        place_label(sch, "GP4_SDA", g(6), sda_y, angle_deg=180.0, size_mm=1.1)

        # Power Entry J2 + D1 + C22 (VSYS) + C23 (+3V3) + L2 (100u) + C4/C5, C6/C7, C10/C13 (+3.3VA)
        p_j2 = sch.place(
            "Connector_Generic:Conn_01x02",
            "J2",
            "5V_IN",
            g(9),
            g(66),
            mirror_y=True,
            footprint="RadioCourse:PinHeader_1x02_V",
            ref_off=(-1.5, -3.5),
            val_off=(-1.5, 5.5),
        )
        p_d1 = sch.place(
            "Device:D_Schottky",
            "D1",
            "BAT41",
            g(14) + 1.27,
            g(66),
            ori=SSO.SSO_180,
            footprint="RadioCourse:D_DO35_Span2V",
            ref_off=(0.0, -2.8),
            val_off=(0.0, 2.8),
        )
        sch.wire(p_j2["1"], p_d1["2"])
        p_gnd_j2 = sch.power("GND", g(12), g(69))
        sch.wire_ortho(p_j2["2"], p_gnd_j2, hv_first=True)
        p_flg_gnd = sch.pwr_flag(g(11), g(68))
        sch.wire_ortho(p_flg_gnd, v2(g(12), g(67)), hv_first=True)
        sch.junction_mm(g(12), g(67))

        vsys_x = g(18)
        sch.wire_mm(vx(p_d1["1"]), g(66), g(20), g(66))
        place_label(sch, "VSYS", g(20), g(66), angle_deg=0.0, size_mm=1.15)
        sch.junction_mm(vsys_x, g(66))
        p_flg_vsys = sch.pwr_flag(vsys_x, g(64))
        sch.wire(p_flg_vsys, v2(vsys_x, g(66)))

        p_c22 = sch.place(
            "Device:C_Polarized",
            "C22",
            "10u",
            vsys_x,
            g(69) + 1.27,
            footprint="RadioCourse:CP_Radial_Span1V",
            ref_off=(-2.4, -1.0),
            val_off=(-2.4, 1.2),
        )
        sch.wire(v2(vsys_x, g(66)), p_c22["1"])
        p_gnd_c22 = sch.power("GND", vsys_x, g(73))
        sch.wire(p_c22["2"], p_gnd_c22)

        p_3v3_f = sch.power("+3V3", g(24), g(65))
        p_c23 = sch.place(
            "Device:C",
            "C23",
            "100n",
            g(24),
            g(69) + 1.27,
            footprint="RadioCourse:C_Disc_Span1H",
            ref_off=(-2.4, -1.0),
            val_off=(-2.4, 1.2),
        )
        sch.wire(p_3v3_f, v2(g(24), g(66)))
        sch.junction_mm(g(24), g(66))
        sch.wire(v2(g(24), g(66)), p_c23["1"])
        p_gnd_c23 = sch.power("GND", g(24), g(73))
        sch.wire(p_c23["2"], p_gnd_c23)

        p_l2 = sch.place(
            "Device:L",
            "L2",
            "100u",
            g(27) + 1.27,
            g(66),
            ori=SSO.SSO_90,
            footprint="RadioCourse:L_Choke_Span2H",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        sch.wire(v2(g(24), g(66)), p_l2["1"])

        vdda_bus_y = g(66)
        gnd_cap_y = g(73)
        sch.wire_mm(vx(p_l2["2"]), vdda_bus_y, g(42), vdda_bus_y)
        p_vdda_bus = sch.power("+3.3VA", g(30), g(64))
        sch.wire(p_vdda_bus, v2(g(30), vdda_bus_y))
        sch.junction_mm(g(30), vdda_bus_y)
        p_flg_vdda = sch.pwr_flag(g(42), g(64))
        sch.wire(p_flg_vdda, v2(g(42), vdda_bus_y))
        sch.junction_mm(g(42), vdda_bus_y)

        decoup_specs = [
            ("C4", "100n", "Device:C", "RadioCourse:C_Disc_Span1H", g(30)),
            ("C5", "10u", "Device:C_Polarized", "RadioCourse:CP_Radial_Span1H", g(32)),
            ("C6", "100n", "Device:C", "RadioCourse:C_Disc_Span1H", g(34)),
            ("C7", "10u", "Device:C_Polarized", "RadioCourse:CP_Radial_Span1H", g(36)),
            ("C10", "100n", "Device:C", "RadioCourse:C_Disc_Span1H", g(38)),
            ("C13", "10u", "Device:C_Polarized", "RadioCourse:CP_Radial_Span1H", g(40)),
        ]
        for cref, cval, clib, cfp, cx in decoup_specs:
            pc = sch.place(clib, cref, cval, cx, g(69) + 1.27, footprint=cfp, ref_off=(1.1, -4.4), val_off=(1.1, 4.4))
            sch.wire(v2(cx, vdda_bus_y), pc["1"])
            sch.junction_mm(cx, vdda_bus_y)
            sch.wire(pc["2"], v2(cx, gnd_cap_y))
            if cx != g(40):
                sch.junction_mm(cx, gnd_cap_y)
        sch.wire_mm(g(30), gnd_cap_y, g(40), gnd_cap_y)
        p_gnd_dec = sch.power("GND", g(35), g(74))
        sch.junction_mm(g(35), gnd_cap_y)
        sch.wire(v2(g(35), gnd_cap_y), p_gnd_dec)

        # -------------------------------------------------------------------
        # Section 3: Dual Baseband I/Q Amplifier (`U4` MCP602) & Virtual Ground `VREF`
        # -------------------------------------------------------------------
        p_u4 = sch.place(
            "RadioCourse:MCP602_DIP8",
            "U4",
            "MCP602",
            g(61),
            g(36),
            footprint="RadioCourse:DIP8_MCP602",
            ref_off=(0.0, -11.8),
            val_off=(0.0, 12.2),
        )
        p_vdda_u4 = sch.power("+3.3VA", g(69), g(28))
        sch.wire_ortho(p_u4["8"], p_vdda_u4, hv_first=True)
        p_gnd_u4 = sch.power("GND", g(69), g(42))
        sch.wire_ortho(p_u4["4"], p_gnd_u4, hv_first=True)

        # Ch1 (I-Channel): IN1+ [3] <- BB_I
        sch.wire_mm(g(51), vy(p_u4["3"]), vx(p_u4["3"]), vy(p_u4["3"]))
        place_label(sch, "BB_I", g(51), vy(p_u4["3"]), angle_deg=180.0, size_mm=1.15)

        # Ch1 Feedback: R7 (22k) || C15 (1n NP0), R6 (1k) + C14 (1u) to VREF
        fb1_x = g(53)
        out1_x = g(68)
        sch.wire_mm(fb1_x, vy(p_u4["2"]), vx(p_u4["2"]), vy(p_u4["2"]))
        sch.junction_mm(fb1_x, vy(p_u4["2"]))
        sch.wire_mm(fb1_x, g(21), fb1_x, vy(p_u4["2"]))
        sch.junction_mm(fb1_x, g(21))

        p_c15 = sch.place(
            "Device:C",
            "C15",
            "1n NP0",
            g(60) + 1.27,
            g(16),
            ori=SSO.SSO_90,
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(0.0, -3.0),
            val_off=(0.0, 2.8),
        )
        p_r7 = sch.place(
            "Device:R",
            "R7",
            "22k",
            g(60) + 1.27,
            g(21),
            ori=SSO.SSO_90,
            footprint="RadioCourse:R_Axial_Span1V",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        sch.wire_ortho(v2(fb1_x, g(21)), p_c15["1"], hv_first=False)
        sch.wire(v2(fb1_x, g(21)), p_r7["1"])
        sch.wire_ortho(p_c15["2"], v2(out1_x, g(21)), hv_first=True)
        sch.wire(p_r7["2"], v2(out1_x, g(21)))
        sch.junction_mm(out1_x, g(21))
        sch.wire_mm(vx(p_u4["1"]), vy(p_u4["1"]), out1_x, vy(p_u4["1"]))
        sch.wire_mm(out1_x, g(21), out1_x, vy(p_u4["1"]))
        sch.junction_mm(out1_x, vy(p_u4["1"]))

        p_r6 = sch.place(
            "Device:R",
            "R6",
            "1k",
            g(50),
            g(26) + 1.27,
            footprint="RadioCourse:R_Axial_Span3V",
            ref_off=(2.2, -1.0),
            val_off=(2.2, 1.2),
        )
        p_c14 = sch.place(
            "Device:C",
            "C14",
            "1u",
            g(50),
            g(20) + 1.27,
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(2.2, -1.0),
            val_off=(2.2, 1.2),
        )
        sch.wire_ortho(v2(fb1_x, vy(p_u4["2"])), p_r6["2"], hv_first=True)
        sch.wire(p_c14["2"], p_r6["1"])
        sch.wire_mm(g(50), g(17), vx(p_c14["1"]), vy(p_c14["1"]))
        place_label(sch, "VREF", g(50), g(17), angle_deg=90.0, size_mm=1.15)

        # Ch1 Anti-aliasing RC: R8 (470R) + C16 (4.7n) -> JW7 -> ADCI
        p_r8 = sch.place(
            "Device:R",
            "R8",
            "470R",
            g(70) + 1.27,
            vy(p_u4["1"]),
            ori=SSO.SSO_90,
            footprint="RadioCourse:R_Axial_Span6V",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        sch.wire(v2(out1_x, vy(p_u4["1"])), p_r8["1"])
        aai_x = g(73)
        sch.wire(p_r8["2"], v2(aai_x, vy(p_u4["1"])))
        sch.junction_mm(aai_x, vy(p_u4["1"]))
        p_c16 = sch.place(
            "Device:C",
            "C16",
            "4.7n",
            aai_x,
            g(36) + 1.27,
            footprint="RadioCourse:C_Disc_Span3H",
            ref_off=(2.4, -1.0),
            val_off=(2.4, 1.2),
        )
        sch.wire(v2(aai_x, vy(p_u4["1"])), p_c16["1"])
        p_gnd_c16 = sch.power("GND", aai_x, g(40))
        sch.wire(p_c16["2"], p_gnd_c16)
        jw7_in = place_inline_jumper(sch, "JW7", jw_fps["JW7"], g(75) + 1.27, vy(p_u4["1"]), "ADCI", ref_dy=-2.5, stub_grids=1)
        sch.wire(v2(aai_x, vy(p_u4["1"])), jw7_in)

        # Ch2 (Q-Channel): IN2+ [5] <- BB_Q
        sch.wire_mm(g(51), vy(p_u4["5"]), vx(p_u4["5"]), vy(p_u4["5"]))
        place_label(sch, "BB_Q", g(51), vy(p_u4["5"]), angle_deg=180.0, size_mm=1.15)

        # Ch2 Feedback: R10 (22k) || C18 (1n NP0), R9 (1k) + C17 (1u) to VREF
        fb2_x = g(53)
        out2_x = g(68)
        sch.wire_mm(fb2_x, vy(p_u4["6"]), vx(p_u4["6"]), vy(p_u4["6"]))
        sch.junction_mm(fb2_x, vy(p_u4["6"]))
        sch.wire_mm(fb2_x, vy(p_u4["6"]), fb2_x, g(49))
        sch.junction_mm(fb2_x, g(49))

        p_r10 = sch.place(
            "Device:R",
            "R10",
            "22k",
            g(60) + 1.27,
            g(49),
            ori=SSO.SSO_90,
            footprint="RadioCourse:R_Axial_Span1V",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        p_c18_q = sch.place(
            "Device:C",
            "C18",
            "1n NP0",
            g(60) + 1.27,
            g(54),
            ori=SSO.SSO_90,
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(0.0, -3.0),
            val_off=(0.0, 2.8),
        )
        sch.wire(v2(fb2_x, g(49)), p_r10["1"])
        sch.wire_ortho(v2(fb2_x, g(49)), p_c18_q["1"], hv_first=False)
        sch.wire(p_r10["2"], v2(out2_x, g(49)))
        sch.wire_ortho(p_c18_q["2"], v2(out2_x, g(49)), hv_first=True)
        sch.junction_mm(out2_x, g(49))
        sch.wire_mm(vx(p_u4["7"]), vy(p_u4["7"]), out2_x, vy(p_u4["7"]))
        sch.wire_mm(out2_x, vy(p_u4["7"]), out2_x, g(49))
        sch.junction_mm(out2_x, vy(p_u4["7"]))

        p_r9 = sch.place(
            "Device:R",
            "R9",
            "1k",
            g(50),
            g(45) + 1.27,
            footprint="RadioCourse:R_Axial_Span2V",
            ref_off=(2.2, -1.0),
            val_off=(2.2, 1.2),
        )
        p_c17_q = sch.place(
            "Device:C",
            "C17",
            "1u",
            g(50),
            g(51) + 1.27,
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(2.2, -1.0),
            val_off=(2.2, 1.2),
        )
        sch.wire_ortho(v2(fb2_x, vy(p_u4["6"])), p_r9["1"], hv_first=True)
        sch.wire(p_r9["2"], p_c17_q["1"])
        sch.wire_mm(g(50), vy(p_c17_q["2"]), g(50), g(55))
        place_label(sch, "VREF", g(50), g(55), angle_deg=270.0, size_mm=1.15)

        # Ch2 Anti-aliasing RC: R11 (470R) + C19 (4.7n) -> JW8 -> ADCQ
        q_out_y = g(47)
        sch.wire_mm(out2_x, g(49), out2_x, q_out_y)
        p_r11 = sch.place(
            "Device:R",
            "R11",
            "470R",
            g(70) + 1.27,
            q_out_y,
            ori=SSO.SSO_90,
            footprint="RadioCourse:R_Axial_Span5V",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        sch.wire(v2(out2_x, q_out_y), p_r11["1"])
        aaq_x = g(73)
        sch.wire(p_r11["2"], v2(aaq_x, q_out_y))
        sch.junction_mm(aaq_x, q_out_y)
        p_c19 = sch.place(
            "Device:C",
            "C19",
            "4.7n",
            aaq_x,
            g(50) + 1.27,
            footprint="RadioCourse:C_Disc_Span4H",
            ref_off=(2.4, -1.0),
            val_off=(2.4, 1.2),
        )
        sch.wire(v2(aaq_x, q_out_y), p_c19["1"])
        p_gnd_c19 = sch.power("GND", aaq_x, g(54))
        sch.wire(p_c19["2"], p_gnd_c19)
        jw8_in = place_inline_jumper(sch, "JW8", jw_fps["JW8"], g(75) + 1.27, q_out_y, "ADCQ", ref_dy=-2.5, stub_grids=1)
        sch.wire(v2(aaq_x, q_out_y), jw8_in)

        # Virtual Ground `VREF = +3.3VA / 2` Divider: R3 (10k) + R4 (10k) + C11 (10u) + C12 (100n)
        vr_x = g(56)
        p_vdda_vr = sch.power("+3.3VA", vr_x, g(58))
        p_r3 = sch.place(
            "Device:R",
            "R3",
            "10k",
            vr_x,
            g(61) + 1.27,
            footprint="RadioCourse:R_Axial_Span1V",
            ref_off=(-3.2, -1.0),
            val_off=(-3.2, 1.2),
        )
        p_r4 = sch.place(
            "Device:R",
            "R4",
            "10k",
            vr_x,
            g(67) + 1.27,
            footprint="RadioCourse:R_Axial_Span1V",
            ref_off=(-3.2, -1.0),
            val_off=(-3.2, 1.2),
        )
        p_c11 = sch.place(
            "Device:C_Polarized",
            "C11",
            "10u",
            g(62),
            g(67) + 1.27,
            footprint="RadioCourse:CP_Radial_Span1V",
            ref_off=(3.2, -1.0),
            val_off=(3.2, 1.2),
        )
        p_c12 = sch.place(
            "Device:C",
            "C12",
            "100n",
            g(68),
            g(67) + 1.27,
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(3.2, -1.0),
            val_off=(3.2, 1.2),
        )
        sch.wire(p_vdda_vr, p_r3["1"])
        vr_mid_y = g(65)
        sch.wire(p_r3["2"], v2(vr_x, vr_mid_y))
        sch.wire(v2(vr_x, vr_mid_y), p_r4["1"])
        sch.wire_mm(vr_x, vr_mid_y, g(71), vr_mid_y)
        sch.junction_mm(vr_x, vr_mid_y)
        sch.junction_mm(g(62), vr_mid_y)
        sch.junction_mm(g(68), vr_mid_y)
        sch.wire(v2(g(62), vr_mid_y), p_c11["1"])
        sch.wire(v2(g(68), vr_mid_y), p_c12["1"])
        place_label(sch, "VREF", g(71), vr_mid_y, angle_deg=0.0, size_mm=1.15)

        vr_gnd_y = g(71)
        sch.wire_mm(vr_x, vr_gnd_y, g(68), vr_gnd_y)
        sch.wire(p_r4["2"], v2(vr_x, vr_gnd_y))
        sch.wire(p_c11["2"], v2(g(62), vr_gnd_y))
        sch.wire(p_c12["2"], v2(g(68), vr_gnd_y))
        sch.junction_mm(g(62), vr_gnd_y)
        p_gnd_vr = sch.power("GND", g(62), g(72))
        sch.wire(v2(g(62), vr_gnd_y), p_gnd_vr)

        # -------------------------------------------------------------------
        # Section 4: Pico 2 WH (`U1`) + Encoders (`S1, S2`) + PWM Audio (`J3`)
        # -------------------------------------------------------------------
        p_u1 = sch.place(
            "RadioCourse:Pico2_WH_IQSDR",
            "U1",
            "Pico_2_WH",
            g(97),
            g(21),
            footprint="RadioCourse:Pico2_WH_DIP40",
            ref_off=(0.0, -17.0),
            val_off=(0.0, 17.5),
        )
        sch.wire_mm(g(83), vy(p_u1["39"]), vx(p_u1["39"]), vy(p_u1["39"]))
        place_label(sch, "VSYS", g(83), vy(p_u1["39"]), angle_deg=180.0, size_mm=1.15)

        p_3v3_u1 = sch.power("+3V3", g(86), vy(p_u1["36"]) - g(1))
        sch.wire_ortho(p_u1["36"], p_3v3_u1, hv_first=True)

        for pnum, net_lbl in (
            ("31", "ADCI"),
            ("32", "ADCQ"),
            ("14", "E1_CLK"),
            ("15", "E1_DT"),
            ("16", "E2_CLK"),
            ("17", "E2_DT"),
        ):
            sch.wire_mm(g(85), vy(p_u1[pnum]), vx(p_u1[pnum]), vy(p_u1[pnum]))
            place_label(sch, net_lbl, g(85), vy(p_u1[pnum]), angle_deg=180.0, size_mm=1.1)

        for pnum, net_lbl in (("6", "GP4_SDA"), ("7", "GP5_SCL")):
            sch.wire_mm(vx(p_u1[pnum]), vy(p_u1[pnum]), g(108), vy(p_u1[pnum]))
            place_label(sch, net_lbl, g(108), vy(p_u1[pnum]), angle_deg=0.0, size_mm=1.1)

        jw13_in = place_inline_jumper(sch, "JW13", jw_fps["JW13"], g(108) + 1.27, vy(p_u1["20"]), "PWM_AF", stub_grids=1)
        sch.wire(p_u1["20"], jw13_in)

        gnd_u1_x = g(108)
        sch.wire_mm(vx(p_u1["33"]), vy(p_u1["33"]), gnd_u1_x, vy(p_u1["33"]))
        sch.wire_mm(vx(p_u1["38"]), vy(p_u1["38"]), gnd_u1_x, vy(p_u1["38"]))
        sch.wire_mm(gnd_u1_x, vy(p_u1["33"]), gnd_u1_x, g(29))
        sch.junction_mm(gnd_u1_x, vy(p_u1["38"]))
        p_gnd_u1 = sch.power("GND", gnd_u1_x, g(30))
        sch.wire(v2(gnd_u1_x, g(29)), p_gnd_u1)

        # Dual Rotary Encoders S1 (Tuning) & S2 (USB/LSB Mode) stacked cleanly in Section 4
        for s_ref, s_val, sx, sy, jw_clk, jw_dt, lbl_clk, lbl_dt in (
            ("S1", "ENC_FREQ", g(93), g(39), "JW9", "JW10", "E1_CLK", "E1_DT"),
            ("S2", "ENC_MODE", g(93), g(50), "JW11", "JW12", "E2_CLK", "E2_DT"),
        ):
            ps = sch.place(
                "RadioCourse:Encoder_Module",
                s_ref,
                s_val,
                sx,
                sy,
                footprint="RadioCourse:Encoder_KY040_5Pin",
                ref_off=(0.0, -9.2),
                val_off=(0.0, 9.5),
            )
            p_vcc_s = sch.power("+3V3", sx - g(5), vy(ps["1"]) - g(1))
            sch.wire_ortho(ps["1"], p_vcc_s, hv_first=True)
            p_gnd_s = sch.power("GND", sx - g(5), vy(ps["2"]) + g(1))
            sch.wire_ortho(ps["2"], p_gnd_s, hv_first=True)
            sch.nc(ps["5"])

            j_clk_in = place_inline_jumper(sch, jw_clk, jw_fps[jw_clk], sx + g(6) + 1.27, vy(ps["3"]), lbl_clk, ref_dy=-2.0, stub_grids=1)
            sch.wire(ps["3"], j_clk_in)
            j_dt_in = place_inline_jumper(sch, jw_dt, jw_fps[jw_dt], sx + g(6) + 1.27, vy(ps["4"]), lbl_dt, ref_dy=2.4, stub_grids=1)
            sch.wire(ps["4"], j_dt_in)

        # PWM Audio Filter + 3.5 mm TRS Jack J3
        af_y = g(60)
        sch.wire_mm(g(84), af_y, g(85), af_y)
        place_label(sch, "PWM_AF", g(84), af_y, angle_deg=180.0, size_mm=1.1)
        p_r12 = sch.place(
            "Device:R",
            "R12",
            "1k",
            g(86) + 1.27,
            af_y,
            ori=SSO.SSO_90,
            footprint="RadioCourse:R_Axial_Span2V",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        sch.wire(v2(g(85), af_y), p_r12["1"])
        filt_x = g(90)
        sch.wire(p_r12["2"], v2(filt_x, af_y))
        sch.junction_mm(filt_x, af_y)

        p_c20 = sch.place(
            "Device:C",
            "C20",
            "10n",
            filt_x,
            g(62) + 1.27,
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(-2.4, -0.8),
            val_off=(-2.4, 1.2),
        )
        sch.wire(v2(filt_x, af_y), p_c20["1"])
        p_gnd_c20 = sch.power("GND", filt_x, g(66))
        sch.wire(p_c20["2"], p_gnd_c20)

        p_c21 = sch.place(
            "Device:C_Polarized",
            "C21",
            "10u",
            g(94) + 1.27,
            af_y,
            ori=SSO.SSO_90,
            footprint="RadioCourse:CP_Radial_Span2V",
            ref_off=(0.0, -3.2),
            val_off=(0.0, 3.8),
        )
        sch.wire(v2(filt_x, af_y), p_c21["1"])

        p_j3 = sch.place(
            "RadioCourse:Jack_35mm_TRS",
            "J3",
            "PHONE_3.5",
            g(105),
            g(62),
            footprint="RadioCourse:Jack_35mm_TRS_Perim",
            ref_off=(0.0, -6.8),
            val_off=(0.0, 7.2),
        )
        trs_x = g(98)
        sch.wire(p_c21["2"], v2(trs_x, af_y))
        sch.wire_ortho(v2(trs_x, af_y), p_j3["1"], hv_first=False)
        sch.wire_ortho(v2(trs_x, af_y), p_j3["2"], hv_first=False)
        sch.junction_mm(trs_x, vy(p_j3["1"]))
        p_gnd_j3 = sch.power("GND", g(99), g(66))
        sch.wire_ortho(p_j3["3"], p_gnd_j3, hv_first=True)

        sch.finish()

        # -------------------------------------------------------------------
        # PCB Placement & Routing on `Global_BB102` (63 rows)
        # -------------------------------------------------------------------
        brd.sync_from_schematic()
        brd.place_fp("H1", BB[0], BB[1], hide_ref=True)
        brd.edge_rect(*bb_edge_bounds(BB, MAX_ROWS))

        # Modules & ICs down the ravine + perimeter connectors
        brd.place_fp("U1", *hole("c", 1), ref_dx=3.5 * PITCH, ref_dy=7.2 * PITCH, ref_size_mm=1.35)
        brd.place_fp("U3", *hole("e", 26), ref_dx=1.5 * PITCH, ref_dy=1.5 * PITCH, ref_size_mm=1.2)
        brd.place_fp("U2", *hole("e", 37), ref_dx=1.5 * PITCH, ref_dy=3.0 * PITCH, ref_size_mm=1.2)
        brd.place_fp("U4", *hole("e", 46), ref_dx=1.5 * PITCH, ref_dy=1.5 * PITCH, ref_size_mm=1.2)
        brd.place_fp("S1", *hole("a", 53), ref_dx=-1.45 * PITCH, ref_dy=2.0 * PITCH, ref_size_mm=1.15)
        brd.place_fp("S2", *hole("a", 59), ref_dx=-1.45 * PITCH, ref_dy=2.0 * PITCH, ref_size_mm=1.15)
        brd.place_fp("J1", *hole("a", 31), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("J2", *hole("j", 25), ref_dx=2.2, ref_dy=1.27)
        brd.place_fp("J3", *hole("j", 58), ref_dx=2.4, ref_dy=PITCH, ref_size_mm=1.15)

        # Supply choke, diode & decoupling
        brd.place_fp("C23", *hole("+L", 6), ref_dx=-2.0, ref_dy=0.0)
        brd.place_fp("L2", *hole("j", 21), ref_dx=PITCH, ref_dy=-2.3)
        brd.place_fp("D1", *hole("g", 23), ref_dx=-1.9, ref_dy=PITCH)
        brd.place_fp("C22", *hole("i", 23), ref_dx=2.1, ref_dy=1.27)
        brd.place_fp("C4", *hole("+R", 27), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("C5", *hole("+R", 28), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("C6", *hole("+R", 39), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("C7", *hole("+R", 40), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("C10", *hole("+R", 46), ref_dx=-2.1, ref_dy=0.0)
        brd.place_fp("C13", *hole("+R", 47), ref_dx=-2.1, ref_dy=0.0)

        # I2C pull-ups & 40m RF Tank + Tayloe Sampling Caps
        brd.place_fp("R1", *hole("+L", 27), ref_dx=1.5 * PITCH, ref_dy=-1.7)
        brd.place_fp("R2", *hole("+L", 28), ref_dx=1.5 * PITCH, ref_dy=1.7)
        brd.place_fp("C1", *hole("b", 31), ref_dx=2.0 * PITCH, ref_dy=0.0)
        brd.place_fp("C2", *hole("a", 33), angle_deg=180.0, ref_dx=-PITCH, ref_dy=-1.8)
        brd.place_fp("L1", *hole("c", 33), ref_dx=-0.4 * PITCH, ref_dy=1.5 * PITCH, ref_size_mm=1.2)
        brd.place_fp("C3", *hole("d", 33), ref_dx=1.25 * PITCH, ref_dy=1.5 * PITCH)
        brd.place_fp("R5", *hole("b", 35), ref_dx=-1.4 * PITCH, ref_dy=PITCH)
        brd.place_fp("C8", *hole("b", 42), angle_deg=180.0, ref_dx=-1.1 * PITCH, ref_dy=-1.6 * PITCH)
        brd.place_fp("C9", *hole("a", 39), angle_deg=180.0, ref_dx=-PITCH, ref_dy=-1.8)

        # Virtual Ground VREF Divider (`rows 44..45`)
        brd.place_fp("R3", *hole("j", 45), angle_deg=180.0, ref_dx=-0.9 * PITCH, ref_dy=-0.5 * PITCH)
        brd.place_fp("R4", *hole("b", 44), ref_dx=-1.4 * PITCH, ref_dy=0.5 * PITCH)
        brd.place_fp("C11", *hole("c", 44), ref_dx=-0.8 * PITCH, ref_dy=-1.0 * PITCH)
        brd.place_fp("C12", *hole("d", 44), ref_dx=0.8 * PITCH, ref_dy=-1.0 * PITCH)

        # Ch1 I-Amp + AA (`rows 46..52` left)
        brd.place_fp("R7", *hole("d", 47), angle_deg=180.0, ref_dx=0.5 * PITCH, ref_dy=0.5 * PITCH)
        brd.place_fp("C15", *hole("c", 47), angle_deg=180.0, ref_dx=-1.1 * PITCH, ref_dy=0.5 * PITCH)
        brd.place_fp("R6", *hole("b", 50), angle_deg=180.0, ref_dx=-1.3 * PITCH, ref_dy=-1.0 * PITCH)
        brd.place_fp("C14", *hole("c", 51), angle_deg=180.0, ref_dx=1.5 * PITCH, ref_dy=-0.5 * PITCH)
        brd.place_fp("R8", *hole("a", 46), ref_dx=-0.9 * PITCH, ref_dy=4.4 * PITCH)
        brd.place_fp("C16", *hole("b", 52), angle_deg=180.0, ref_dx=-1.5 * PITCH, ref_dy=-1.8)

        # Ch2 Q-Amp + AA (`rows 47..52` right)
        brd.place_fp("R10", *hole("g", 48), angle_deg=180.0, ref_dx=-0.6 * PITCH, ref_dy=-0.5 * PITCH)
        brd.place_fp("C18", *hole("h", 48), angle_deg=180.0, ref_dx=0.6 * PITCH, ref_dy=-0.5 * PITCH)
        brd.place_fp("R9", *hole("i", 48), ref_dx=0.8 * PITCH, ref_dy=PITCH)
        brd.place_fp("C17", *hole("h", 50), ref_dx=-1.5 * PITCH, ref_dy=0.5 * PITCH)
        brd.place_fp("R11", *hole("j", 47), ref_dx=0.9 * PITCH, ref_dy=3.0 * PITCH)
        brd.place_fp("C19", *hole("i", 52), ref_dx=1.6 * PITCH, ref_dy=1.8)

        # PWM Audio RC (`rows 54..58` right)
        brd.place_fp("R12", *hole("g", 54), ref_dx=-1.9, ref_dy=PITCH)
        brd.place_fp("C20", *hole("h", 56), ref_dx=-1.3 * PITCH, ref_dy=0.5 * PITCH)
        brd.place_fp("C21", *hole("i", 56), ref_dx=1.35 * PITCH, ref_dy=0.5 * PITCH)

        # Jumpers JW1..JW13 (hidden PCB references to keep breadboard assembly clean)
        for jref, p1_xy, _, _, _ in jw_defs:
            brd.place_fp(jref, p1_xy[0], p1_xy[1], hide_ref=True)

        brd.commit_placements()
        audit_and_route_bb102_strips(brd)

        # Clean orthogonal `BL_F_Cu` corridor hookups (`0 vias`)
        n_gnd = brd.pad("U1", "38").net.name
        n_3v3 = brd.pad("U1", "36").net.name
        n_vdda = brd.pad("L2", "2").net.name
        n_vsys = brd.pad("U1", "39").net.name
        n_vref = brd.pad("R3", "2").net.name
        n_rfiq = brd.pad("U2", "1").net.name
        n_af = brd.pad("J3", "1").net.name

        # 1) VSYS: D1.1 (g=8, r=23) -> U1.39 (h=9, r=2) along ravine u=7.5
        fcu_wire(brd, n_vsys, [(9, 2), (7.5, 2), (7.5, 23), (8, 23)])

        # 2) +3V3: U1.36 (h=9, r=5) -> L2.1 (j=11, r=21) -> row-24 channel -> +L6 (C23.1), plus S1.1 & S2.1
        fcu_wire(brd, n_3v3, [(9, 5), (9, 4.5), (11.5, 4.5), (11.5, 21), (11, 21)])
        fcu_wire(brd, n_3v3, [(11, 21), (9.2, 21), (9.2, 24.0), (-3.6, 24.0), (-3.6, 6), (-3, 6)])
        fcu_wire(brd, n_3v3, [(-3, 28), (-3.6, 28), (-3.6, 53), (0, 53)])
        fcu_wire(brd, n_3v3, [(-3.6, 53), (-3.6, 59), (0, 59)])

        # 3) +3.3VA local hops to `+R` rail pads
        fcu_wire(brd, n_vdda, [(4, 26), (9.5, 26), (9.5, 26.5), (12.4, 26.5), (12.4, 27), (13, 27)])  # U3.1 -> +R27
        fcu_wire(brd, n_vdda, [(7, 37), (12.4, 37), (12.4, 39), (13, 39)])   # U2.14 -> C6.1 (+R39)
        fcu_wire(brd, n_vdda, [(11, 45), (12.4, 45), (12.4, 46), (13, 46)])  # R3.1 (j45) -> C10.1 (+R46)
        fcu_wire(brd, n_vdda, [(7, 46), (7, 45.5), (12.4, 45.5), (12.4, 46)])  # U4.8 (f46) -> +R46

        # 4) Common Tayloe RF input link: U2.1 (e37) <-> U2.4 (e40) along ravine left u=4.5
        fcu_wire(brd, n_rfiq, [(4, 37), (4.5, 37), (4.5, 40), (4, 40)])

        # 5) VREF bus along ravine center u=5.5: R5.1(b35) <-> d44(C12.1) <-> j44(R3.2) <-> c51(C14.2) <-> h51(C17.2)
        fcu_wire(brd, n_vref, [(1, 35), (5.5, 35), (5.5, 44), (3, 44)])
        fcu_wire(brd, n_vref, [(5.5, 44), (11, 44)])
        fcu_wire(brd, n_vref, [(5.5, 44), (5.5, 51), (2, 51)])
        fcu_wire(brd, n_vref, [(5.5, 51), (9, 51)])

        # 6) Stereo TRS tip+ring tie: J3.1 (j58) <-> J3.2 (j59)
        fcu_wire(brd, n_af, [(11, 58), (10.5, 58), (10.5, 59), (11, 59)])

        # 7) Left GND ties to `-L` rail (`u=-2`, corridor `u=-1.4`)
        fcu_wire(brd, n_gnd, [(4, 29), (-1.4, 29), (-1.4, 33), (-2, 33)])      # U3.4 -> C2.1 (-L33)
        fcu_wire(brd, n_gnd, [(2, 36), (-1.4, 36), (-1.4, 33)])                # L1.2 -> C2.1 (-L33)
        fcu_wire(brd, n_gnd, [(4, 42), (4, 43), (-1.4, 43), (-1.4, 39), (-2, 39)])  # U2.6/7 -> C9.1 (-L39)
        fcu_wire(brd, n_gnd, [(1, 45), (-1.4, 45), (-1.4, 52), (-2, 52)])      # R4.2/C11.2/C12.2 -> C16.1 (-L52)
        fcu_wire(brd, n_gnd, [(4, 49), (-1.4, 49), (-1.4, 52)])                # U4.4 -> -L52

        # 8) Right GND ties to `-R` rail (`u=14`, corridor `u=14.6`), row-32 `-L <-> -R` tie, and S1/S2 GND
        fcu_wire(brd, n_gnd, [(9, 3), (9, 3.5), (8.3, 3.5), (8.3, 7.5), (9, 7.5), (9, 8)])  # U1.38 <-> U1.33
        fcu_wire(brd, n_gnd, [(9, 3), (14.6, 3), (14.6, 24), (10, 24)])        # U1.38 -> C22.2 (i24)
        fcu_wire(brd, n_gnd, [(-1.4, 32), (14.6, 32), (14.6, 27), (14, 27)])   # -L <-> -R27 (C4.2)
        fcu_wire(brd, n_gnd, [(14.6, 24), (14.6, 26), (11, 26)])               # C22.2 (i24) <-> J2.2 (j26)
        fcu_wire(brd, n_gnd, [(14.6, 26), (14.6, 27)])                        # -> -R27
        fcu_wire(brd, n_gnd, [(7, 39), (7, 39.5), (13.5, 39.5), (13.5, 39), (14, 39)])  # U2.12 -> -R39
        fcu_wire(brd, n_gnd, [(7, 40), (7, 40.5), (13.5, 40.5), (13.5, 40), (14, 40)])  # U2.11 -> -R40
        fcu_wire(brd, n_gnd, [(7, 43), (14.6, 43), (14.6, 40), (14, 40)])     # U2.8 -> -R40
        fcu_wire(brd, n_gnd, [(9, 57), (14.6, 57), (14.6, 52), (14, 52)])     # C20.2 (h57) -> C19.2 (-R52)
        fcu_wire(brd, n_gnd, [(11, 60), (11, 61.2), (14.6, 61.2), (14.6, 57)])  # J3.3 (j60) -> GND
        fcu_wire(brd, n_gnd, [(9, 57), (9, 57.5), (5.5, 57.5), (5.5, 54), (0, 54)])  # S1.2 (a54) -> GND
        fcu_wire(brd, n_gnd, [(5.5, 57.5), (5.5, 60), (0, 60)])               # S2.2 (a60) -> GND

        brd.finish()

    verify_erc_and_drc(sch_path, pcb_path, fr4_grid_origin_mm=BB, fr4_pitch_mm=PITCH)
    export_project_outputs(
        sch_path=sch_path,
        pcb_path=pcb_path,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / f"{docs_base}-schematic.png",
        board_png_specs=[(IMG_DIR / f"{docs_base}-breadboard.png", None)],
        render_3d_specs=[
            {
                "out_png": IMG_DIR / f"{docs_base}-breadboard-3d.png",
                "width": 2400,
                "height": 2200,
                "rotate": "-30,0,22",
                "zoom": 0.95,
            }
        ],
    )
    print(f"[OK] Built, verified (0 ERC / 0 DRC / 0 parity), and exported {docs_base}")
    return sch_path, pcb_path


def main() -> None:
    SCRATCH_DIR.mkdir(parents=True, exist_ok=True)
    tempfile.tempdir = str(SCRATCH_DIR)
    os.environ["TMPDIR"] = str(SCRATCH_DIR)
    try:
        build_part3_lab1()
        build_part3_lab2()
    finally:
        shutil.rmtree(SCRATCH_DIR, ignore_errors=True)


if __name__ == "__main__":
    main()
