#!/usr/bin/env python3
"""KiCad 11 (`kipy` + `kicad11-cli`) dual-node generator for Radio_Circuits Parts 4 & 5.

Builds, verifies (`0 ERC`, `0 DRC`, `0 unconnected`, `0 --schematic-parity`, `0 off-grid vias`),
and exports both wireless dual-node breadboard projects:
  1. `part4-nodes`        -> `docs_base="part4-nodes-lora"`,  `proj_ns="p4"`
  2. `part5-crypto-nodes` -> `docs_base="part5-crypto-nodes"`, `proj_ns="p5"`

Strict workspace rule: all scratch/temp directories stay inside `SCHEM_ROOT / ".scratch_p4p5"`
(never `/tmp` or `/var/tmp`).
"""

from __future__ import annotations

import math
import os
import pathlib
import shutil
import subprocess
import tempfile
import uuid
from typing import Dict, List, Optional, Sequence, Tuple

from kipy.geometry import Vector2
from kipy.schematic_types import LocalLabel, SchematicLabelSpinStyle
from kipy.server import KiCadServer

from kipy_engine11 import (
    BL,
    KICAD_SYM_DIR,
    REPO_ROOT,
    SYS_PYTHON,
    KipyBoard,
    KipySchematic,
    SSO,
    calc_pin_pos,
    export_project_outputs,
    open_project_pair,
    v2,
    verify_erc_and_drc,
)
from radiocourse_lib11 import (
    COL_UNITS,
    PITCH,
    PRETTY_DIR,
    SCHEM_ROOT,
    SYM_PATH,
    bb_Visual_crop_bounds as bb_crop_box_mm,
    bb_edge_bounds as bb_edge_rect_mm,
    bb_hole_xy,
    build_all as build_radiocourse_library,
    make_jumper_fp11,
)

IMG_DIR = SCHEM_ROOT.parent / "img"

# PTFE AF-200 breadboard jumper insulation colors (diffuse RGB)
CLR_RED = (0.86, 0.14, 0.14)
CLR_BLUE = (0.14, 0.42, 0.84)
CLR_GREEN = (0.12, 0.64, 0.28)
CLR_YELLOW = (0.93, 0.76, 0.08)
CLR_ORANGE = (0.92, 0.45, 0.10)
CLR_WHITE = (0.90, 0.91, 0.94)

# Redirect Python tempfile & kipy IPC socket strictly inside the repo workspace
# (never /tmp), keeping AF_UNIX socket paths < 85 chars (< 108-byte sun_path limit).
SCRATCH_DIR = REPO_ROOT / ".kipy_p4p5"


def _workspace_socket_path() -> str:
    SCRATCH_DIR.mkdir(parents=True, exist_ok=True)
    return str(SCRATCH_DIR / f"k-{os.getpid()}-{uuid.uuid4().hex[:6]}.sock")


KiCadServer._generate_socket_path = staticmethod(_workspace_socket_path)


def _fixed_kipy_label(self: KipySchematic, name: str, pt: Vector2, angle_deg: float = 0.0, size_mm: float = 1.27) -> None:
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


KipySchematic.label = _fixed_kipy_label  # type: ignore[method-assign]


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
    """Ensure `Reference` & `Value` fields stay horizontal (`0 deg` world) even at `SSO_90`/`SSO_270`."""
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

    # KiCad schematic property angles are relative to symbol orientation: 90 deg compensates SSO_90/SSO_270!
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

# Dual-breadboard 1:1 origins (mm on KiCad PCB canvas):
#   Node A: Global BB-801 (30 rows, 400 tie-points)
#   Node B: Global BB-102 (63 rows, 830 tie-points)
BB_A: Tuple[float, float] = (28.0, 20.0)
BB_B: Tuple[float, float] = (170.0, 20.0)


def bb_crop_with_header_mm(origin: Tuple[float, float], max_rows: int) -> Tuple[float, float, float, float]:
    """Per-node 2D PNG crop bounds including outer rulers AND top node title."""
    x1, y1, x2, y2 = bb_crop_box_mm(origin, max_rows)
    return (x1 - 1.5, y1 - 8.5, x2 + 1.5, y2)

G = 2.54  # Standard KiCad schematic grid (100 mil = 2.54 mm)


def v_mm(pt: Vector2) -> Tuple[float, float]:
    """Convert a `kipy` nanometer `Vector2` back to `(x_mm, y_mm)`."""
    return (round(pt.x / 1_000_000.0, 4), round(pt.y / 1_000_000.0, 4))


def is_valid_rail_row(max_rows: int, row: int) -> bool:
    """Verify that a power-rail socket physically exists on BB-801 (30) or BB-102 (63)."""
    if max_rows == 30:
        return (1 <= row <= 30) and (row % 6 != 0)
    if max_rows == 63:
        if row in (1, 63):
            return False
        pos_in_60 = row - 2
        if pos_in_60 == 30:
            return False
        return (pos_in_60 % 6) != 5
    raise ValueError(f"Unsupported breadboard max_rows={max_rows}")


def hole_checked(origin: Tuple[float, float], max_rows: int, col: str, row: int) -> Tuple[float, float]:
    """Return exact `(x_mm, y_mm)` of a breadboard socket, validating rail gaps on BB-801 & BB-102."""
    if col in ("+L", "-L", "+R", "-R") and not is_valid_rail_row(max_rows, row):
        raise ValueError(f"Invalid rail socket {col}{row} on {max_rows}-row breadboard")
    return bb_hole_xy(origin, col, row, max_rows=max_rows)


def assert_pad_xy(brd: KipyBoard, ref: str, pin: str, exp_xy: Tuple[float, float], tol_mm: float = 0.03) -> None:
    """Verify live synced pad coordinate matches target breadboard hole within `tol_mm`."""
    act = brd.pad_xy_mm(ref, pin)
    err = math.hypot(act[0] - exp_xy[0], act[1] - exp_xy[1])
    if err > tol_mm:
        raise AssertionError(
            f"Pad {ref}.{pin} landed at ({act[0]:.3f}, {act[1]:.3f}), expected ({exp_xy[0]:.3f}, {exp_xy[1]:.3f})"
        )


class JumperSpec:
    """Specification of a 2-pin insulated AF-200 breadboard jumper (`Jumper:Jumper_2_Small_Bridged`)."""

    def __init__(
        self,
        ref: str,
        p1_xy: Tuple[float, float],
        p2_xy: Tuple[float, float],
        color_rgb: Tuple[float, float, float],
        z_arch: float,
        fp_name: str,
    ) -> None:
        self.ref = ref
        self.p1_xy = p1_xy
        self.p2_xy = p2_xy
        self.color_rgb = color_rgb
        self.z_arch = z_arch
        self.fp_name = fp_name


def prepare_node_jumpers(
    proj_ns: str,
    origin: Tuple[float, float],
    max_rows: int,
    lora_row0: int,
    jw_start_idx: int,
    include_zeroize_rc: bool,
    include_audio: bool,
) -> Dict[str, JumperSpec]:
    """Pre-generate 3D VRML + `.kicad_mod` files for all AF-200 jumpers on one breadboard node."""
    h = lambda col, r: hole_checked(origin, max_rows, col, r)
    idx = jw_start_idx
    out: Dict[str, JumperSpec] = {}

    def add(key: str, c1: str, r1: int, c2: str, r2: int, color: Tuple[float, float, float], z_arch: float) -> None:
        nonlocal idx
        ref = f"JW{idx}"
        idx += 1
        p1 = h(c1, r1)
        p2 = h(c2, r2)
        fp_name = make_jumper_fp11(proj_ns, ref, p1, p2, color_rgb=color, z_arch=z_arch)
        out[key] = JumperSpec(ref=ref, p1_xy=p1, p2_xy=p2, color_rgb=color, z_arch=z_arch, fp_name=fp_name)

    # 9 SPI + SX1262 RF control jumpers from Pico 2 WH (rows 1..20) to E22-900M22S adapter (lora_row0..+9)
    rE = lora_row0
    add("NSS",  "f", 19, "c", rE + 1, CLR_WHITE,  4.2)
    add("SCK",  "f", 17, "c", rE + 2, CLR_YELLOW, 4.7)
    add("MOSI", "f", 16, "c", rE + 3, CLR_BLUE,   5.2)
    add("MISO", "f", 20, "c", rE + 4, CLR_GREEN,  5.7)
    add("BUSY", "g", 15, "b", rE + 5, CLR_ORANGE, 6.2)
    add("DIO1", "g", 14, "b", rE + 6, CLR_WHITE,  6.7)
    add("NRST", "g", 12, "b", rE + 7, CLR_YELLOW, 7.2)
    add("RXEN", "a", 19, "a", rE + 8, CLR_GREEN,  4.5)
    add("TXEN", "a", 17, "a", rE + 9, CLR_ORANGE, 5.1)

    # Status LED jumpers (GP2 -> r=21, GP3 -> r=27)
    add("PASS", "b", 4, "f", 21, CLR_GREEN,  4.8)
    add("FAIL", "b", 5, "f", 27, CLR_ORANGE if not include_zeroize_rc else CLR_RED, 5.4)

    if include_zeroize_rc:
        # GP6_ZERO (c9) -> r=24 Zeroize RC debounce + pull-up + Yellow ZEROIZE indicator
        add("ZERO", "b", 9, "f", 24, CLR_YELLOW, 6.0)

    if include_audio:
        # GP15_PWM (c20) -> r=36 Codec2 2-stage RC voice reconstruction filter
        add("PWM", "b", 20, "f", 36, CLR_BLUE, 5.0)

    return out


def place_res_lr(
    sch: KipySchematic,
    ref: str,
    val: str,
    x_mm: float,
    y_mm: float,
    footprint: str,
    ref_off: Tuple[float, float] = (0.0, -2.8),
    val_off: Tuple[float, float] = (0.0, 2.8),
) -> Dict[str, Vector2]:
    """Place horizontal `Device:R` with Pin `1` on Left (`x - 3.81`) and Pin `2` on Right (`x + 3.81`)."""
    # Raw `Device:R` has Pin 1 at (0, +3.81) in `.kicad_sym` -> in kipy sheet coords (0, -3.81);
    # SSO_270 rotates (0, -3.81) -> (+3.81, 0)? Wait: let's check SSO_90: (ly, -lx) = (-3.81, 0) = Left!
    pins = sch.place(
        "Device:R",
        ref,
        val,
        x_mm,
        y_mm,
        ori=SSO.SSO_90,
        footprint=footprint,
        ref_off=ref_off,
        val_off=val_off,
    )
    if pins["1"].x > pins["2"].x:
        raise AssertionError(f"{ref}: expected Pin 1 on left, got {v_mm(pins['1'])} vs {v_mm(pins['2'])}")
    return pins


def place_cap_tb(
    sch: KipySchematic,
    lib_id: str,
    ref: str,
    val: str,
    x_mm: float,
    y_mm: float,
    footprint: str,
    ref_off: Tuple[float, float] = (3.2, -1.2),
    val_off: Tuple[float, float] = (3.2, 1.4),
) -> Dict[str, Vector2]:
    """Place vertical capacitor (`Device:C` or `Device:C_Polarized`) with Pin `1` Top, Pin `2` Bottom."""
    pins = sch.place(
        lib_id,
        ref,
        val,
        x_mm,
        y_mm,
        ori=SSO.SSO_0,
        footprint=footprint,
        ref_off=ref_off,
        val_off=val_off,
    )
    if pins["1"].y > pins["2"].y:
        raise AssertionError(f"{ref}: expected Pin 1 on top, got {v_mm(pins['1'])} vs {v_mm(pins['2'])}")
    return pins


def draw_node_schematic_half(
    sch: KipySchematic,
    *,
    tag: str,
    x0_mm: float,
    box_title: str,
    h_ref: str,
    h_val: str,
    h_fp: str,
    u_pico_ref: str,
    u_pico_val: str,
    u_lora_ref: str,
    ae_ref: str,
    j_pwr_ref: str,
    d_sch_ref: str,
    c_bulk_ref: str,
    c_rf_ref: str,
    r_pass_ref: str,
    d_pass_ref: str,
    d_pass_val: str,
    r_fail_ref: str,
    d_fail_ref: str,
    d_fail_val: str,
    d_fail_fp: str,
    sw_ref: str,
    sw_val: str,
    v5_net: str,
    v33_net: str,
    gnd_net: str,
    jws: Dict[str, JumperSpec],
    zeroize_parts: Optional[Tuple[str, str, str, str]] = None,  # (c_deb_ref, r_pull_ref, r_zero_ref, d_zero_ref)
    audio_parts: Optional[Tuple[str, str, str, str, str, str]] = None,  # (r_af1, c_af1, r_af2, c_af2, c_ac, j_trs)
) -> None:
    """Draw one complete wireless LoRa node inside a dashed A4 half-sheet section box."""
    X = lambda u: round(x0_mm + u * G, 4)
    Y = lambda v: round(v * G, 4)

    # Outer section box (`width = 53 * 2.54 = 134.62 mm`, clear of bottom-right A4 title block!)
    sch.section_box(X(0), Y(5), X(53), Y(65), box_title)

    # Invisible mechanical breadboard carrier symbol (`H1` / `H2`) for 100% `--schematic-parity`
    sch.place(
        "RadioCourse:Mechanical_Sync",
        h_ref,
        h_val,
        X(2),
        Y(7),
        footprint=h_fp,
        hide_ref=True,
        hide_val=True,
        exclude_bom=True,
    )

    # -----------------------------------------------------------------------
    # 1. Top-Left: External +5V header `J_pwr` -> Reverse Schottky `D_sch` -> `VSYS`
    # -----------------------------------------------------------------------
    j_pwr = sch.place(
        "Connector_Generic:Conn_01x02",
        j_pwr_ref,
        "5V_IN",
        X(2),
        Y(12),
        ori=SSO.SSO_0,
        mirror_y=True,
        footprint="RadioCourse:PinHeader_1x02_H",
        ref_off=(-0.5, -3.5),
        val_off=(-0.5, 5.2),
    )
    jp1_x, jp1_y = v_mm(j_pwr["1"])
    jp2_x, jp2_y = v_mm(j_pwr["2"])
    if jp1_y >= jp2_y:
        raise AssertionError(f"{j_pwr_ref}: expected Pin 1 above Pin 2")

    # Place `D_sch` (`Device:D_Schottky`, SSO_180 -> Pin 2 Anode at X(6), Pin 1 Cathode at X(9))
    d_sch = sch.place(
        "Device:D_Schottky",
        d_sch_ref,
        "BAT41",
        round(X(6) + 1.5 * G, 4),
        jp1_y,
        ori=SSO.SSO_180,
        footprint="RadioCourse:D_DO35_Span2H",
        ref_off=(0.0, -3.0),
        val_off=(0.0, 3.0),
    )
    if d_sch["2"].x > d_sch["1"].x:
        raise AssertionError(f"{d_sch_ref}: expected Anode(2) on left")

    # Wire J_pwr.1 -> +5V rail tee at X(5) -> D_sch.2 (Anode)
    sch.wire(j_pwr["1"], d_sch["2"])
    sch.junction_mm(X(5), jp1_y)
    p_v5 = sch.power(v5_net, X(5), round(jp1_y - 2 * G, 4))
    sch.wire_mm(X(5), jp1_y, v_mm(p_v5)[0], v_mm(p_v5)[1])
    pf_v5 = sch.pwr_flag(X(3), round(jp1_y - G, 4))
    sch.wire(pf_v5, v2(X(5), round(jp1_y - G, 4)))
    sch.junction_mm(X(5), round(jp1_y - G, 4))

    # Wire J_pwr.2 -> GND (strictly below jp2_y)
    p_jg = sch.power(gnd_net, X(5), round(jp2_y + 2 * G, 4))
    sch.wire_ortho(j_pwr["2"], p_jg, hv_first=True)

    # -----------------------------------------------------------------------
    # 2. Top-Right: RF PA Decoupling Bank (`C_bulk` 100 uF + `C_rf` 100 nF)
    # -----------------------------------------------------------------------
    c_bulk = place_cap_tb(
        sch,
        "Device:C_Polarized",
        c_bulk_ref,
        "100 мкФ",
        X(37),
        Y(13),
        footprint="RadioCourse:CP_Radial_Span1H",
        ref_off=(3.8, -1.3),
        val_off=(3.8, 1.4),
    )
    c_rf = place_cap_tb(
        sch,
        "Device:C",
        c_rf_ref,
        "100 нФ",
        X(44),
        Y(13),
        footprint="RadioCourse:C_Disc_Span1H",
        ref_off=(3.6, -1.2),
        val_off=(3.6, 1.5),
    )
    y_dec_top = round(v_mm(c_bulk["1"])[1] - G, 4)
    y_dec_bot = round(v_mm(c_bulk["2"])[1] + G, 4)
    sch.wire_mm(X(32), y_dec_top, X(44), y_dec_top)
    sch.wire(c_bulk["1"], v2(X(37), y_dec_top))
    sch.junction_mm(X(37), y_dec_top)
    sch.wire(c_rf["1"], v2(X(44), y_dec_top))
    p_v33_rf = sch.power(v33_net, X(37), round(y_dec_top - G, 4))
    sch.wire(p_v33_rf, v2(X(37), y_dec_top))

    sch.wire_mm(X(37), y_dec_bot, X(44), y_dec_bot)
    sch.wire(c_bulk["2"], v2(X(37), y_dec_bot))
    sch.junction_mm(X(37), y_dec_bot)
    sch.wire(c_rf["2"], v2(X(44), y_dec_bot))
    p_gnd_rf = sch.power(gnd_net, X(37), round(y_dec_bot + G, 4))
    sch.wire(v2(X(37), y_dec_bot), p_gnd_rf)

    # -----------------------------------------------------------------------
    # 3. Middle: `Pico2_WH_LoRa` (`Y(28)`) + 9x `JW` + `E22_900M22S_Adapter` (`Y(26)`)
    # -----------------------------------------------------------------------
    u_pico = sch.place(
        "RadioCourse:Pico2_WH_LoRa",
        u_pico_ref,
        u_pico_val,
        X(15),
        Y(28),
        ori=SSO.SSO_0,
        footprint="RadioCourse:Pico2_WH_DIP40",
        ref_off=(0.0, -19.4),
        val_off=(0.0, 19.4),
    )
    u_lora = sch.place(
        "RadioCourse:E22_900M22S_Adapter",
        u_lora_ref,
        "E22-900M22S",
        X(39),
        Y(26),
        ori=SSO.SSO_0,
        footprint="RadioCourse:E22_900M22S_Adapter12",
        ref_off=(0.0, -16.9),
        val_off=(0.0, 16.9),
    )

    # Connect `D_sch.1` (Cathode at X(9)) straight down to `u_pico.39` (`VSYS` at X(9)) + `PWR_FLAG`
    ds1_x, ds1_y = v_mm(d_sch["1"])
    sch.wire_ortho(d_sch["1"], u_pico["39"], hv_first=False)
    y_vsys_flg = round(ds1_y + 3 * G, 4)
    pf_vsys = sch.pwr_flag(round(ds1_x + 2 * G, 4), y_vsys_flg)
    sch.wire(pf_vsys, v2(ds1_x, y_vsys_flg))
    sch.junction_mm(ds1_x, y_vsys_flg)

    # Connect `u_pico.36` (`3V3`, power_out — drives v33_net!)
    x_p33 = round(v_mm(u_pico["36"])[0] - 2 * G, 4)
    y_p33 = v_mm(u_pico["36"])[1]
    p_v33_mcu = sch.power(v33_net, x_p33, round(y_p33 - G, 4))
    sch.wire_ortho(u_pico["36"], p_v33_mcu, hv_first=True)

    # Connect `u_lora.1` (`VCC`) up to decoupling top rail `(X(32), y_dec_top)`
    sch.wire_ortho(u_lora["1"], v2(X(32), y_dec_top), hv_first=True)

    # Connect `u_pico.20` (`GP15_PWM`), `4` (`GP2_PASS`), `5` (`GP3_FAIL`), `9` (`GP6_ZERO`)
    if audio_parts is None:
        sch.nc(u_pico["20"])
    else:
        p20 = v_mm(u_pico["20"])
        sch.wire_mm(X(4), p20[1], p20[0], p20[1])
        sch.label(f"PWM_{tag}", v2(X(4), p20[1]), angle_deg=180.0, size_mm=1.15)

    for pin_num, sig_base in (("4", "PASS"), ("5", "FAIL"), ("9", "ZERO")):
        px, py = v_mm(u_pico[pin_num])
        sch.wire_mm(X(4), py, px, py)
        sch.label(f"{sig_base}_{tag}", v2(X(4), py), angle_deg=180.0, size_mm=1.15)

    # Connect `u_pico.38` (`GND`) + single `PWR_FLAG` for node ground
    px38, py38 = v_mm(u_pico["38"])
    x_pg = round(px38 - 2 * G, 4)
    p_gnd_mcu = sch.power(gnd_net, x_pg, round(py38 + G, 4))
    sch.wire_chain([u_pico["38"], v2(x_pg, py38), p_gnd_mcu])
    pf_gnd = sch.pwr_flag(round(x_pg - 2 * G, 4), py38)
    sch.wire(pf_gnd, v2(x_pg, py38))
    sch.junction_mm(x_pg, py38)

    # Place 9x `Jumper:Jumper_2_Small_Bridged` directly left of `u_lora` pins `2..10`
    # Since `u_lora` is 2*G higher than `u_pico`:
    #   NSS, SCK, MOSI, MISO align 100% horizontally!
    #   BUSY, DIO1, NRST, RXEN, TXEN step cleanly upward at distinct X columns!
    spi_map = [
        ("NSS",  "22", "2",  None),
        ("SCK",  "24", "3",  None),
        ("MOSI", "25", "4",  None),
        ("MISO", "21", "5",  None),
        ("BUSY", "26", "6",  X(23)),
        ("DIO1", "27", "7",  X(25)),
        ("NRST", "29", "8",  X(27)),
        ("RXEN", "19", "9",  X(29)),
        ("TXEN", "17", "10", X(31)),
    ]
    for key, p_mcu, p_rf, x_turn in spi_map:
        jw_spec = jws[key]
        rf_x, rf_y = v_mm(u_lora[p_rf])
        jw_pins = sch.place(
            "Jumper:Jumper_2_Small_Bridged",
            jw_spec.ref,
            "AF-200",
            round(rf_x - G, 4),
            rf_y,
            ori=SSO.SSO_0,
            footprint=jw_spec.fp_name,
            hide_ref=True,
            hide_val=True,
            exclude_bom=True,
        )
        # Wire `jw_pins["2"]` -> `u_lora[p_rf]` (coincident at `rf_x, rf_y`)
        sch.wire(jw_pins["2"], u_lora[p_rf])
        p_src = u_pico[p_mcu]
        p_dst = jw_pins["1"]
        if x_turn is None:
            sch.wire(p_src, p_dst)
        else:
            sch.wire_chain([p_src, v2(x_turn, v_mm(p_src)[1]), v2(x_turn, v_mm(p_dst)[1]), p_dst])

    # Off-board 868 MHz SMA whip antenna `AE` (`exclude_board=True`) on `u_lora.12` (`ANT_SMA`)
    ant_x, ant_y = v_mm(u_lora["12"])
    ae = sch.place(
        "Device:Antenna",
        ae_ref,
        "868 МГц",
        round(ant_x + 3 * G, 4),
        round(ant_y - 2 * G, 4),
        ori=SSO.SSO_0,
        exclude_board=True,
        ref_off=(4.4, -2.2),
        val_off=(4.4, 0.8),
    )
    sch.wire_ortho(u_lora["12"], ae["1"], hv_first=True)

    # `u_lora.11` (`GND`)
    g11_x, g11_y = v_mm(u_lora["11"])
    p_gnd_lora = sch.power(gnd_net, round(g11_x + 2 * G, 4), round(g11_y + G, 4))
    sch.wire_ortho(u_lora["11"], p_gnd_lora, hv_first=True)

    # -----------------------------------------------------------------------
    # 4. Bottom Sub-Zone (`Y(41)..Y(63)`): Status LEDs, Switch / Zeroize, Audio
    # -----------------------------------------------------------------------
    y_pass = Y(42) if audio_parts is not None else Y(45)
    y_fail = Y(48) if audio_parts is not None else Y(53)

    # 4a) Green `PASS` LED chain: `PASS_tag -> JW_pass -> R_pass (1->2) -> D_pass (2=A -> 1=K) -> GND`
    jw_p = jws["PASS"]
    jp_pins = sch.place(
        "Jumper:Jumper_2_Small_Bridged",
        jw_p.ref,
        "AF-200",
        X(7),
        y_pass,
        ori=SSO.SSO_0,
        footprint=jw_p.fp_name,
        hide_ref=True,
        hide_val=True,
        exclude_bom=True,
    )
    sch.wire_mm(X(3), y_pass, v_mm(jp_pins["1"])[0], y_pass)
    sch.label(f"PASS_{tag}", v2(X(3), y_pass), angle_deg=0.0, size_mm=1.15)

    r_pass = place_res_lr(
        sch,
        r_pass_ref,
        "330 Ом",
        X(12),
        y_pass,
        footprint="RadioCourse:R_Axial_Span1V",
        ref_off=(0.0, -2.5),
        val_off=(0.0, 2.5),
    )
    d_pass = sch.place(
        "Device:LED",
        d_pass_ref,
        d_pass_val,
        X(19),
        y_pass,
        ori=SSO.SSO_180,
        footprint="RadioCourse:LED_5mm_Grn_V",
        ref_off=(0.0, -3.0),
        val_off=(0.0, 3.2),
    )
    sch.wire(jp_pins["2"], r_pass["1"])
    sch.wire(r_pass["2"], d_pass["2"])
    p_gp = sch.power(gnd_net, X(23), round(y_pass + G, 4))
    sch.wire_ortho(d_pass["1"], p_gp, hv_first=True)

    # 4b) `FAIL / QUEUE` LED chain: `FAIL_tag -> JW_fail -> D_fail (2=A -> 1=K) -> R_fail (1->2) -> GND`
    jw_f = jws["FAIL"]
    jf_pins = sch.place(
        "Jumper:Jumper_2_Small_Bridged",
        jw_f.ref,
        "AF-200",
        X(7),
        y_fail,
        ori=SSO.SSO_0,
        footprint=jw_f.fp_name,
        hide_ref=True,
        hide_val=True,
        exclude_bom=True,
    )
    sch.wire_mm(X(3), y_fail, v_mm(jf_pins["1"])[0], y_fail)
    sch.label(f"FAIL_{tag}", v2(X(3), y_fail), angle_deg=0.0, size_mm=1.15)

    d_fail = sch.place(
        "Device:LED",
        d_fail_ref,
        d_fail_val,
        X(13),
        y_fail,
        ori=SSO.SSO_180,
        footprint=d_fail_fp,
        ref_off=(0.0, -3.0),
        val_off=(0.0, 3.2),
    )
    r_fail = place_res_lr(
        sch,
        r_fail_ref,
        "330 Ом",
        X(20),
        y_fail,
        footprint="RadioCourse:R_Axial_Span2V",
        ref_off=(0.0, -2.5),
        val_off=(0.0, 2.5),
    )
    sch.wire(jf_pins["2"], d_fail["2"])
    sch.wire(d_fail["1"], r_fail["1"])
    p_gf = sch.power(gnd_net, X(24), round(y_fail + G, 4))
    sch.wire_ortho(r_fail["2"], p_gf, hv_first=True)

    # 4c) Right side (`X(28)..X(51)`): Pushbutton `SW` (Part 4) OR Hardware Zeroize RC + LED (Part 5)
    if zeroize_parts is None:
        y_sw = Y(45) if audio_parts is not None else Y(49)
        sw = sch.place(
            "Switch:SW_Push",
            sw_ref,
            sw_val,
            X(38),
            y_sw,
            ori=SSO.SSO_0,
            footprint="RadioCourse:SW_Push_Span2V",
            ref_off=(0.0, -3.4),
            val_off=(0.0, 3.0),
        )
        sch.wire_mm(X(31), y_sw, v_mm(sw["1"])[0], y_sw)
        sch.label(f"ZERO_{tag}", v2(X(31), y_sw), angle_deg=0.0, size_mm=1.15)
        p_gsw = sch.power(gnd_net, X(43), round(y_sw + G, 4))
        sch.wire_ortho(sw["2"], p_gsw, hv_first=True)
    else:
        c_deb_ref, r_pull_ref, r_zero_ref, d_zero_ref = zeroize_parts
        y_zbus = Y(47) if audio_parts is not None else Y(50)
        # Input label `ZERO_tag` -> tee to `SW` (on row 9 before JW_zero) and `JW_zero`
        sch.wire_mm(X(27), y_zbus, X(30), y_zbus)
        sch.label(f"ZERO_{tag}", v2(X(27), y_zbus), angle_deg=0.0, size_mm=1.15)
        sch.junction_mm(X(29), y_zbus)

        y_sw = round(y_zbus + 4 * G, 4)
        sw = sch.place(
            "Switch:SW_Push",
            sw_ref,
            sw_val,
            X(33),
            y_sw,
            ori=SSO.SSO_0,
            footprint="RadioCourse:SW_Push_Span2V",
            ref_off=(0.0, -3.2),
            val_off=(0.0, 2.8),
        )
        sch.wire_chain([v2(X(29), y_zbus), v2(X(29), y_sw), sw["1"]])
        p_gsw = sch.power(gnd_net, X(36), round(y_sw + G, 4))
        sch.wire_ortho(sw["2"], p_gsw, hv_first=True)

        jw_z = jws["ZERO"]
        jz_pins = sch.place(
            "Jumper:Jumper_2_Small_Bridged",
            jw_z.ref,
            "AF-200",
            X(31),
            y_zbus,
            ori=SSO.SSO_0,
            footprint=jw_z.fp_name,
            hide_ref=True,
            hide_val=True,
            exclude_bom=True,
        )
        # `ZERO_J` bus from `jz_pins["2"]` (`X(32)`) to `X(48)`
        sch.wire_mm(v_mm(jz_pins["2"])[0], y_zbus, X(48), y_zbus)

        # Debounce cap `C_deb` (`100 nF`, Pin 1 on `ZERO_J`, Pin 2 to `GND`) at `X(41)`
        c_deb = place_cap_tb(
            sch,
            "Device:C",
            c_deb_ref,
            "100 нФ",
            X(41),
            round(y_zbus + 2.5 * G, 4),
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(3.2, -1.2),
            val_off=(3.2, 1.4),
        )
        sch.wire(v2(X(41), y_zbus), c_deb["1"])
        sch.junction_mm(X(41), y_zbus)
        p_gdeb = sch.power(gnd_net, X(41), round(v_mm(c_deb["2"])[1] + G, 4))
        sch.wire(c_deb["2"], p_gdeb)

        # Pull-up `R_pull` (`10 kOhm`, SSO_180 -> Pin 1 bottom on `ZERO_J`, Pin 2 top on `+3V3`) at `X(41)`
        r_pull = sch.place(
            "Device:R",
            r_pull_ref,
            "10 кОм",
            X(41),
            round(y_zbus - 2.5 * G, 4),
            ori=SSO.SSO_180,
            footprint="RadioCourse:R_Axial_Span2V",
            ref_off=(-4.5, -1.0),
            val_off=(-4.5, 1.4),
        )
        if r_pull["1"].y < r_pull["2"].y:
            raise AssertionError(f"{r_pull_ref}: expected Pin 1 at bottom")
        sch.wire(r_pull["1"], v2(X(41), y_zbus))

        # Yellow `ZEROIZE` active-low LED (`D_zero` + `R_zero` from `+3V3` down to `ZERO_J`) at `X(48)`
        # `D_zero` at SSO_90: raw ('1','K',-3.81,0), ('2','A',3.81,0) -> (ly,-lx): 1=(0,+3.81) bottom, 2=(0,-3.81) top!
        d_zero = sch.place(
            "Device:LED",
            d_zero_ref,
            "Жовтий",
            X(48),
            round(y_zbus - 2.0 * G, 4),
            ori=SSO.SSO_90,
            footprint="RadioCourse:LED_5mm_Ylw_V",
            ref_off=(-4.2, -1.2),
            val_off=(-4.8, 1.5),
        )
        if d_zero["1"].y < d_zero["2"].y:
            raise AssertionError(f"{d_zero_ref}: expected Cathode(1) at bottom")
        sch.wire(d_zero["1"], v2(X(48), y_zbus))

        r_zero = sch.place(
            "Device:R",
            r_zero_ref,
            "330 Ом",
            X(48),
            round(y_zbus - 5.5 * G, 4),
            ori=SSO.SSO_180,
            footprint="RadioCourse:R_Axial_Span1V",
            ref_off=(-4.5, -0.8),
            val_off=(-4.5, 1.4),
        )
        sch.wire(r_zero["1"], d_zero["2"])

        y_z33 = round(v_mm(r_zero["2"])[1] - 0.5 * G, 4)
        sch.wire_mm(X(41), y_z33, X(48), y_z33)
        sch.wire(r_pull["2"], v2(X(41), y_z33))
        sch.junction_mm(X(41), y_z33)
        sch.wire(r_zero["2"], v2(X(48), y_z33))
        p_z33 = sch.power(v33_net, X(41), round(y_z33 - G, 4))
        sch.wire(p_z33, v2(X(41), y_z33))

    # 4d) Codec2 1300 bps 2-Stage RC Voice Filter -> 3.5 mm TRS Jack (Node B only)
    if audio_parts is not None:
        r_af1_ref, c_af1_ref, r_af2_ref, c_af2_ref, c_ac_ref, j_trs_ref = audio_parts
        y_af = Y(58)

        jw_a = jws["PWM"]
        ja_pins = sch.place(
            "Jumper:Jumper_2_Small_Bridged",
            jw_a.ref,
            "AF-200",
            X(7),
            y_af,
            ori=SSO.SSO_0,
            footprint=jw_a.fp_name,
            hide_ref=True,
            hide_val=True,
            exclude_bom=True,
        )
        sch.wire_mm(X(3), y_af, v_mm(ja_pins["1"])[0], y_af)
        sch.label(f"PWM_{tag}", v2(X(3), y_af), angle_deg=0.0, size_mm=1.15)

        r_af1 = place_res_lr(
            sch,
            r_af1_ref,
            "1 кОм",
            X(12),
            y_af,
            footprint="RadioCourse:R_Axial_Span2V",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        sch.wire(ja_pins["2"], r_af1["1"])

        c_af1 = place_cap_tb(
            sch,
            "Device:C",
            c_af1_ref,
            "47 нФ",
            X(17),
            round(y_af + 2.5 * G, 4),
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(3.2, -1.0),
            val_off=(3.2, 1.4),
        )
        sch.wire_mm(v_mm(r_af1["2"])[0], y_af, X(19), y_af)
        sch.wire(v2(X(17), y_af), c_af1["1"])
        sch.junction_mm(X(17), y_af)
        p_gaf1 = sch.power(gnd_net, X(17), round(v_mm(c_af1["2"])[1] + 0.5 * G, 4))
        sch.wire(c_af1["2"], p_gaf1)

        r_af2 = place_res_lr(
            sch,
            r_af2_ref,
            "1 кОм",
            X(22),
            y_af,
            footprint="RadioCourse:R_Axial_Span2V",
            ref_off=(0.0, -2.5),
            val_off=(0.0, 2.5),
        )
        sch.wire(v2(X(19), y_af), r_af2["1"])

        c_af2 = place_cap_tb(
            sch,
            "Device:C",
            c_af2_ref,
            "47 нФ",
            X(27),
            round(y_af + 2.5 * G, 4),
            footprint="RadioCourse:C_Disc_Span1V",
            ref_off=(3.2, -1.0),
            val_off=(3.2, 1.4),
        )
        sch.wire_mm(v_mm(r_af2["2"])[0], y_af, X(30), y_af)
        sch.wire(v2(X(27), y_af), c_af2["1"])
        sch.junction_mm(X(27), y_af)
        p_gaf2 = sch.power(gnd_net, X(27), round(v_mm(c_af2["2"])[1] + 0.5 * G, 4))
        sch.wire(c_af2["2"], p_gaf2)

        # Horizontal `C_Polarized` (`SSO_90` -> Pin 1 `+` on Left, Pin 2 `-` on Right)
        c_ac = sch.place(
            "Device:C_Polarized",
            c_ac_ref,
            "10 мкФ",
            X(34),
            y_af,
            ori=SSO.SSO_90,
            footprint="RadioCourse:CP_Radial_Span1V",
            ref_off=(0.0, -3.5),
            val_off=(0.0, 3.6),
        )
        if c_ac["1"].x > c_ac["2"].x:
            raise AssertionError(f"{c_ac_ref}: expected Pin 1 (+) on left")
        sch.wire(v2(X(30), y_af), c_ac["1"])

        # `Jack_35mm_TRS` (`1=TIP_L` at y - G, `2=RING_R` at y, `3=SLEEVE` at y + G)
        j_trs = sch.place(
            "RadioCourse:Jack_35mm_TRS",
            j_trs_ref,
            "TRS 3,5 мм",
            X(44),
            y_af,
            ori=SSO.SSO_0,
            footprint="RadioCourse:Jack_35mm_TRS_Perim",
            ref_off=(0.0, -7.2),
            val_off=(0.0, 7.2),
        )
        # Tie TIP_L + RING_R together to C_ac.2
        x_tip = round(v_mm(j_trs["2"])[0] - G, 4)
        sch.wire(c_ac["2"], j_trs["2"])
        sch.junction_mm(x_tip, y_af)
        sch.wire_ortho(v2(x_tip, y_af), j_trs["1"], hv_first=False)

        p_gtrs = sch.power(gnd_net, round(v_mm(j_trs["3"])[0] - G, 4), round(v_mm(j_trs["3"])[1] + G, 4))
        sch.wire_ortho(j_trs["3"], p_gtrs, hv_first=True)


def place_and_route_breadboard_node(
    brd: KipyBoard,
    *,
    origin: Tuple[float, float],
    max_rows: int,
    lora_row0: int,
    pwr_hdr_row: int,
    bulk_rows: Tuple[int, int],
    last_gnd_rail_row: int,
    h_ref: str,
    u_pico_ref: str,
    u_lora_ref: str,
    j_pwr_ref: str,
    d_sch_ref: str,
    c_bulk_ref: str,
    c_rf_ref: str,
    r_pass_ref: str,
    d_pass_ref: str,
    r_fail_ref: str,
    d_fail_ref: str,
    sw_ref: str,
    v5_net: str,
    v33_net: str,
    gnd_net: str,
    jws: Dict[str, JumperSpec],
    zeroize_parts: Optional[Tuple[str, str, str, str]] = None,
    audio_parts: Optional[Tuple[str, str, str, str, str, str]] = None,
) -> None:
    """Place all footprints on `BB-801` or `BB-102` and route authentic spring strips + rails (0 vias)."""
    h = lambda col, r: hole_checked(origin, max_rows, col, r)
    rE = lora_row0

    # 1) Breadboard shell (`H1` / `H2`) & primary ICs (`Pico2_WH_DIP40` at c1, `E22` at d(rE))
    brd.place_fp(h_ref, *origin, hide_ref=True)
    brd.place_fp(u_pico_ref, *h("c", 1), ref_dx=7.62, ref_dy=6.35, ref_size_mm=1.2)
    brd.place_fp(u_lora_ref, *h("d", rE), ref_dx=5.08, ref_dy=6.35, ref_size_mm=1.2)

    # 2) External +5V header (`PinHeader_1x02_H` at `+R(pwr_hdr_row)` -> `-R`) & Schottky (`D_DO35_Span2H` at `j2` -> `+R2`)
    brd.place_fp(j_pwr_ref, *h("+R", pwr_hdr_row), angle_deg=0.0, ref_dx=1.27, ref_dy=-2.3)
    brd.place_fp(d_sch_ref, *h("j", 2), angle_deg=0.0, ref_dx=2.54, ref_dy=-2.1)

    # 3) Bulk + RF PA decoupling capacitors on `+L` (`+3V3`) .. `-L` (`GND`) right next to `E22`
    brd.place_fp(c_bulk_ref, *h("+L", bulk_rows[0]), angle_deg=0.0, ref_dx=-2.8, ref_dy=0.0)
    brd.place_fp(c_rf_ref, *h("+L", bulk_rows[1]), angle_deg=0.0, ref_dx=-2.8, ref_dy=0.0)

    # 4) Status LEDs + series resistors in right-bank rows 21..30
    brd.place_fp(r_pass_ref, *h("i", 21), angle_deg=0.0, ref_dx=0.0, ref_dy=-2.3)
    brd.place_fp(d_pass_ref, *h("j", 22), angle_deg=0.0, ref_dx=2.8, ref_dy=1.2)
    brd.place_fp(d_fail_ref, *h("j", 27), angle_deg=0.0, ref_dx=2.8, ref_dy=1.2)
    brd.place_fp(r_fail_ref, *h("i", 28), angle_deg=0.0, ref_dx=-2.8, ref_dy=2.8)

    # 5) Pushbutton `SW` (`a9` -> `-L9`) — `place_fp` sets `Angle.from_degrees(0.0)` horizontal in world coords!
    brd.place_fp(sw_ref, *h("a", 9), angle_deg=-90.0, ref_dx=-2.54, ref_dy=-4.2)

    # 6) Optional Part 5 Zeroize RC + Yellow LED (`rows 23..26`)
    if zeroize_parts is not None:
        c_deb_ref, r_pull_ref, r_zero_ref, d_zero_ref = zeroize_parts
        brd.place_fp(c_deb_ref, *h("g", 24), angle_deg=180.0, ref_dx=-2.1, ref_dy=-2.5)
        brd.place_fp(r_pull_ref, *h("h", 24), angle_deg=0.0, ref_dx=-2.5, ref_dy=2.5)
        brd.place_fp(r_zero_ref, *h("i", 25), angle_deg=0.0, ref_dx=0.0, ref_dy=4.2)
        brd.place_fp(d_zero_ref, *h("j", 25), angle_deg=180.0, ref_dx=2.8, ref_dy=-1.2)

    # 7) Optional Node B Codec2 2-stage RC voice filter + 3.5 mm TRS Jack (`rows 36..43`)
    if audio_parts is not None:
        r_af1_ref, c_af1_ref, r_af2_ref, c_af2_ref, c_ac_ref, j_trs_ref = audio_parts
        brd.place_fp(r_af1_ref, *h("g", 36), angle_deg=0.0, ref_dx=-2.5, ref_dy=2.5)
        brd.place_fp(c_af1_ref, *h("h", 38), angle_deg=180.0, ref_dx=0.0, ref_dy=-3.8)
        brd.place_fp(r_af2_ref, *h("i", 38), angle_deg=0.0, ref_dx=2.6, ref_dy=2.5)
        brd.place_fp(c_af2_ref, *h("h", 40), angle_deg=180.0, ref_dx=0.0, ref_dy=2.6)
        brd.place_fp(c_ac_ref, *h("g", 40), angle_deg=0.0, ref_dx=-4.4, ref_dy=1.6)
        brd.place_fp(j_trs_ref, *h("j", 41), angle_deg=0.0, ref_dx=3.2, ref_dy=-2.5)

    # 8) All AF-200 3D jumpers (`JW*`, anchored at `p1_xy` with `angle_deg=0`)
    for jw in jws.values():
        brd.place_fp(jw.ref, *jw.p1_xy, angle_deg=0.0, hide_ref=True)

    # Commit placements & auto-correct +/-90 deg sign on `SW` if needed before verifying every pad!
    brd.commit_placements()
    act_sw = brd.pad_xy_mm(sw_ref, "2")
    if math.hypot(act_sw[0] - h("-L", 9)[0], act_sw[1] - h("-L", 9)[1]) > 0.1:
        brd.place_fp(sw_ref, *h("a", 9), angle_deg=90.0, ref_dx=-2.54, ref_dy=-4.2)
    brd.commit_placements()

    # Strict pad coordinate assertions
    assert_pad_xy(brd, j_pwr_ref, "1", h("+R", pwr_hdr_row))
    assert_pad_xy(brd, j_pwr_ref, "2", h("-R", pwr_hdr_row))
    assert_pad_xy(brd, d_sch_ref, "1", h("j", 2))
    assert_pad_xy(brd, d_sch_ref, "2", h("+R", 2))
    assert_pad_xy(brd, sw_ref, "1", h("a", 9))
    assert_pad_xy(brd, sw_ref, "2", h("-L", 9))
    assert_pad_xy(brd, u_pico_ref, "39", h("h", 2))
    assert_pad_xy(brd, u_pico_ref, "38", h("h", 3))
    assert_pad_xy(brd, u_pico_ref, "36", h("h", 5))
    assert_pad_xy(brd, u_lora_ref, "1", h("d", rE))
    assert_pad_xy(brd, u_lora_ref, "11", h("g", rE + 9))
    assert_pad_xy(brd, u_lora_ref, "12", h("g", rE + 8))

    # -----------------------------------------------------------------------
    # 9) Breadboard Copper Routing (`B.Cu` 5-hole spring strips & rails + `F.Cu` bridges, 0 vias!)
    # -----------------------------------------------------------------------
    def strip_b(ref1: str, p1: str, ref2: str, p2: str) -> None:
        xy1 = brd.pad_xy_mm(ref1, p1)
        xy2 = brd.pad_xy_mm(ref2, p2)
        if abs(xy1[1] - xy2[1]) > 0.02:
            raise AssertionError(f"Breadboard row mismatch: {ref1}.{p1} {xy1} vs {ref2}.{p2} {xy2}")
        net_nm = brd.pads[(ref1, str(p1))].net.name
        brd.track_mm([xy1, xy2], net_nm, width_mm=0.38, layer=BL.BL_B_Cu)

    # Pico 2 WH signal/power 5-hole row strips to jumpers / diodes
    strip_b(u_pico_ref, "39", d_sch_ref, "1")             # Row 2 right: VSYS
    strip_b(u_pico_ref, "4", jws["PASS"].ref, "1")        # Row 4 left: GP2_PASS
    strip_b(u_pico_ref, "5", jws["FAIL"].ref, "1")        # Row 5 left: GP3_FAIL
    strip_b(u_pico_ref, "9", sw_ref, "1")                 # Row 9 left: GP6_ZERO -> SW.1
    if zeroize_parts is not None:
        strip_b(u_pico_ref, "9", jws["ZERO"].ref, "1")    # Row 9 left: GP6_ZERO -> JW_zero.1
    if audio_parts is not None:
        strip_b(u_pico_ref, "20", jws["PWM"].ref, "1")    # Row 20 left: GP15_PWM -> JW_pwm.1

    # 9x SPI + RF control strips on Pico side and E22 side
    for key, p_mcu, p_rf in [
        ("NSS", "22", "2"),
        ("SCK", "24", "3"),
        ("MOSI", "25", "4"),
        ("MISO", "21", "5"),
        ("BUSY", "26", "6"),
        ("DIO1", "27", "7"),
        ("NRST", "29", "8"),
        ("RXEN", "19", "9"),
        ("TXEN", "17", "10"),
    ]:
        strip_b(u_pico_ref, p_mcu, jws[key].ref, "1")
        strip_b(jws[key].ref, "2", u_lora_ref, p_rf)

    # LED chains in rows 21..30
    strip_b(jws["PASS"].ref, "2", r_pass_ref, "1")        # r=21
    strip_b(r_pass_ref, "2", d_pass_ref, "2")             # r=22
    strip_b(jws["FAIL"].ref, "2", d_fail_ref, "2")        # r=27
    strip_b(d_fail_ref, "1", r_fail_ref, "1")             # r=28

    if zeroize_parts is not None:
        c_deb_ref, r_pull_ref, r_zero_ref, d_zero_ref = zeroize_parts
        strip_b(d_pass_ref, "1", c_deb_ref, "2")          # r=23 (GND)
        strip_b(jws["ZERO"].ref, "2", c_deb_ref, "1")     # r=24 (ZERO_J)
        strip_b(c_deb_ref, "1", r_pull_ref, "1")          # r=24 (ZERO_J)
        strip_b(r_pull_ref, "1", d_zero_ref, "1")         # r=24 (ZERO_J)
        strip_b(r_zero_ref, "1", d_zero_ref, "2")         # r=25 (LED_ZERO_A)
        strip_b(r_pull_ref, "2", r_zero_ref, "2")         # r=26 (+3V3)

    if audio_parts is not None:
        r_af1_ref, c_af1_ref, r_af2_ref, c_af2_ref, c_ac_ref, j_trs_ref = audio_parts
        strip_b(jws["PWM"].ref, "2", r_af1_ref, "1")      # r=36 (PWM_IN)
        strip_b(r_af1_ref, "2", c_af1_ref, "1")           # r=38 (LPF1)
        strip_b(c_af1_ref, "1", r_af2_ref, "1")           # r=38 (LPF1)
        strip_b(r_af2_ref, "2", c_af2_ref, "1")           # r=40 (LPF2)
        strip_b(c_af2_ref, "1", c_ac_ref, "1")            # r=40 (LPF2)
        strip_b(c_ac_ref, "2", j_trs_ref, "1")            # r=41 (AUDIO_OUT -> TIP_L)
        brd.connect_pads_ortho(j_trs_ref, "1", j_trs_ref, "2", width_mm=0.38, layer=BL.BL_F_Cu)

    # Local `+5V` tie between `J_pwr.1` (+R1/+R4 THT) and `D_sch.2` (+R2 THT) on `F.Cu`
    # (Leaves `B.Cu` along `+R` completely empty from row 1..63 so right-bank `GND` strips cross cleanly on `B.Cu`!)
    brd.connect_pads_ortho(j_pwr_ref, "1", d_sch_ref, "2", width_mm=0.42, layer=BL.BL_F_Cu)

    # Unified `GND` bus on `B.Cu`: left `-L` rail + right `-R` rail + bottom U-bridge below last row
    x_l_gnd = origin[0] + COL_UNITS["-L"] * PITCH
    x_r_gnd = origin[0] + COL_UNITS["-R"] * PITCH
    y_gnd_top = origin[1] + (min(pwr_hdr_row, 3) - 1) * PITCH
    y_gnd_bot = origin[1] + (max_rows + 0.35) * PITCH

    brd.track_mm([(x_l_gnd, origin[1] + 8 * PITCH), (x_l_gnd, y_gnd_bot)], gnd_net, width_mm=0.45, layer=BL.BL_B_Cu)
    brd.track_mm([(x_r_gnd, y_gnd_top), (x_r_gnd, y_gnd_bot)], gnd_net, width_mm=0.45, layer=BL.BL_B_Cu)
    brd.track_mm([(x_l_gnd, y_gnd_bot), (x_r_gnd, y_gnd_bot)], gnd_net, width_mm=0.45, layer=BL.BL_B_Cu)

    # Left-side `GND` pads -> `-L` rail on `B.Cu`
    for g_ref, g_pin in [(sw_ref, "2"), (c_bulk_ref, "2"), (c_rf_ref, "2")]:
        px, py = brd.pad_xy_mm(g_ref, g_pin)
        brd.track_mm([(px, py), (x_l_gnd, py)], gnd_net, width_mm=0.40, layer=BL.BL_B_Cu)

    # Right-side `GND` pads -> `-R` rail directly on `B.Cu`!
    # Note: on Node A (`max_rows=30`), `r_fail.2` (`i30`) and `u_lora.11` (`g30`) share row 30!
    right_gnd_pads: List[Tuple[str, str]] = [
        (j_pwr_ref, "2"),
        (u_pico_ref, "38"),
        (d_pass_ref, "1"),
        (r_fail_ref, "2"),
        (u_lora_ref, "11"),
    ]
    if audio_parts is not None:
        _, c_af1_ref, _, c_af2_ref, _, j_trs_ref = audio_parts
        right_gnd_pads.extend([(c_af1_ref, "2"), (c_af2_ref, "2"), (j_trs_ref, "3")])

    for g_ref, g_pin in right_gnd_pads:
        px, py = brd.pad_xy_mm(g_ref, g_pin)
        brd.track_mm([(px, py), (x_r_gnd, py)], gnd_net, width_mm=0.40, layer=BL.BL_B_Cu)

    # Unified `+3V3` (`v33_net`) routing on `F.Cu` (+ `+L` `B.Cu` rail between `C_bulk.1` and `C_rf.1`):
    # `bulk_rows` are strictly >= `rE + 1`, so row `rE` has ZERO `-L` pad — straight horizontal feed to `U_lora.1`!
    x_l_v33 = origin[0] + COL_UNITS["+L"] * PITCH
    x_seam_r = origin[0] + 12.0 * PITCH
    y_top_v33 = origin[1] - 1.25 * PITCH
    u36_x, u36_y = brd.pad_xy_mm(u_pico_ref, "36")
    ul1_x, ul1_y = brd.pad_xy_mm(u_lora_ref, "1")
    cb1_x, cb1_y = brd.pad_xy_mm(c_bulk_ref, "1")
    crf1_x, crf1_y = brd.pad_xy_mm(c_rf_ref, "1")

    brd.track_mm(
        [
            (u36_x, u36_y),
            (x_seam_r, u36_y),
            (x_seam_r, y_top_v33),
            (x_l_v33, y_top_v33),
            (x_l_v33, ul1_y),
            (ul1_x, ul1_y),
        ],
        v33_net,
        width_mm=0.42,
        layer=BL.BL_F_Cu,
    )
    brd.track_mm([(x_l_v33, ul1_y), (cb1_x, cb1_y)], v33_net, width_mm=0.42, layer=BL.BL_F_Cu)
    brd.track_mm([(cb1_x, cb1_y), (crf1_x, crf1_y)], v33_net, width_mm=0.42, layer=BL.BL_B_Cu)

    if zeroize_parts is not None:
        _, _, r_zero_ref, _ = zeroize_parts
        rz2_x, rz2_y = brd.pad_xy_mm(r_zero_ref, "2")
        brd.track_mm(
            [(x_seam_r, u36_y), (x_seam_r, rz2_y), (rz2_x, rz2_y)],
            v33_net,
            width_mm=0.40,
            layer=BL.BL_F_Cu,
        )


def board_header_dual_fab(brd: KipyBoard, x_mm: float, y_mm: float, title: str, size_mm: float = 1.50) -> None:
    """Place readable node header above breadboard on both `F.Fab` and mirrored `B.Fab`."""
    brd.text(title, x_mm, y_mm, layer=BL.BL_F_Fab, size_mm=size_mm, thickness_mm=0.20)
    brd.text(title, x_mm, y_mm, layer=BL.BL_B_Fab, size_mm=size_mm, thickness_mm=0.20, mirrored=True)


def compute_node_3d_pivots() -> Tuple[str, str]:
    """Compute exact KiCad 11 `--pivot X,Y,Z` (in cm relative to combined Edge.Cuts center)."""
    ax1, ay1, ax2, ay2 = bb_edge_rect_mm(BB_A, 30)
    bx1, by1, bx2, by2 = bb_edge_rect_mm(BB_B, 63)
    cx_all = 0.5 * (min(ax1, bx1) + max(ax2, bx2))
    cy_all = 0.5 * (min(ay1, by1) + max(ay2, by2))

    cx_a, cy_a = 0.5 * (ax1 + ax2), 0.5 * (ay1 + ay2)
    cx_b, cy_b = 0.5 * (bx1 + bx2), 0.5 * (by1 + by2)

    # In KiCad 3D viewer, +X is right, +Y is UP (-Y_pcb), units are centimeters:
    piv_a = f"{(cx_a - cx_all) / 10.0:.2f},{-(cy_a - cy_all) / 10.0 - 0.35:.2f},0"
    piv_b = f"{(cx_b - cx_all) / 10.0:.2f},{-(cy_b - cy_all) / 10.0 - 0.15:.2f},0"
    return piv_a, piv_b


def verify_3d_png_clean(png_path: pathlib.Path, pad_px: int = 42) -> None:
    """Verify solo 3D breadboard render has 1 connected X-island (no neighbor board) & unclipped borders."""
    chk_code = (
        "import sys; from PIL import Image; "
        "im = Image.open(sys.argv[1]).convert('RGB'); "
        "w, h = im.size; bg = (250, 249, 245); p = int(sys.argv[2]); "
        "col_active = [any(im.getpixel((x, y)) != bg for y in range(h)) for x in range(w)]; "
        "spans = sum(1 for x in range(w) if col_active[x] and (x == 0 or not col_active[x - 1])); "
        "top_min = min(sum(im.getpixel((x, p))) / 3.0 for x in range(w)); "
        "bot_min = min(sum(im.getpixel((x, h - 1 - p))) / 3.0 for x in range(w)); "
        "assert spans == 1, f'{sys.argv[1]}: expected 1 solo board span, found {spans}'; "
        "assert top_min > 210 and bot_min > 210, "
        "f'{sys.argv[1]}: clipped top/bottom border (top_min={top_min:.1f}, bot_min={bot_min:.1f})'"
    )
    res = subprocess.run([str(SYS_PYTHON), "-c", chk_code, str(png_path), str(pad_px)], capture_output=True, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"3D framing check failed:\n{res.stderr}")


def build_part4_nodes() -> None:
    """Build, verify, and export `part4-nodes` (`docs_base='part4-nodes-lora'`)."""
    proj_dir = SCHEM_ROOT / "part4-nodes"
    stem = "part4-nodes"
    docs_base = "part4-nodes-lora"
    proj_ns = "p4"

    # Pre-create all AF-200 3D jumper footprints in `RadioCourse.pretty` before launching KiCad
    jws_a = prepare_node_jumpers(
        proj_ns, BB_A, max_rows=30, lora_row0=21, jw_start_idx=1, include_zeroize_rc=False, include_audio=False
    )
    jws_b = prepare_node_jumpers(
        proj_ns,
        BB_B,
        max_rows=63,
        lora_row0=54,
        jw_start_idx=len(jws_a) + 1,
        include_zeroize_rc=False,
        include_audio=True,
    )

    sym_libs = [("RadioCourse", SYM_PATH), ("Jumper", KICAD_SYM_DIR / "Jumper.kicad_symdir")]
    fp_libs = [("RadioCourse", PRETTY_DIR)]

    with open_project_pair(
        proj_dir,
        stem,
        sym_libs,
        fp_libs,
        title="Частина 4: LoRa 868 МГц Mesh, Fidonet Store-and-Forward та Codec2",
        comment1="Вузол A (Global BB-801) + Вузол B (Global BB-102, Codec2 Voice + PTT)",
    ) as (kicad, sch, brd, sp, pp):
        draw_node_schematic_half(
            sch,
            tag="A",
            x0_mm=10.16,
            box_title="Вузол A: LoRa / Fidonet TX-RX (Global BB-801, 400 точок)",
            h_ref="H1",
            h_val="Global_BB801",
            h_fp="RadioCourse:Global_BB801",
            u_pico_ref="U1",
            u_pico_val="Pico 2 WH (Вузол A)",
            u_lora_ref="U2",
            ae_ref="AE1",
            j_pwr_ref="J1",
            d_sch_ref="D1",
            c_bulk_ref="C1",
            c_rf_ref="C2",
            r_pass_ref="R1",
            d_pass_ref="D2",
            d_pass_val="Зелений (CRC OK)",
            r_fail_ref="R2",
            d_fail_ref="D3",
            d_fail_val="Жовтий (Fidonet)",
            d_fail_fp="RadioCourse:LED_5mm_Ylw_V",
            sw_ref="SW1",
            sw_val="MSG_TX",
            v5_net="+5V",
            v33_net="+3V3",
            gnd_net="GND",
            jws=jws_a,
            zeroize_parts=None,
            audio_parts=None,
        )

        draw_node_schematic_half(
            sch,
            tag="B",
            x0_mm=149.86,
            box_title="Вузол B: LoRa + Codec2 1300 біт/с + PTT (Global BB-102, 830 точок)",
            h_ref="H2",
            h_val="Global_BB102",
            h_fp="RadioCourse:Global_BB102",
            u_pico_ref="U3",
            u_pico_val="Pico 2 WH (Вузол B)",
            u_lora_ref="U4",
            ae_ref="AE2",
            j_pwr_ref="J2",
            d_sch_ref="D4",
            c_bulk_ref="C3",
            c_rf_ref="C4",
            r_pass_ref="R3",
            d_pass_ref="D5",
            d_pass_val="Зелений (Codec2 RX)",
            r_fail_ref="R4",
            d_fail_ref="D6",
            d_fail_val="Жовтий (Mesh S&F)",
            d_fail_fp="RadioCourse:LED_5mm_Ylw_V",
            sw_ref="SW2",
            sw_val="PTT_VOICE",
            v5_net="+5VA",
            v33_net="+3.3V",
            gnd_net="GNDA",
            jws=jws_b,
            zeroize_parts=None,
            audio_parts=("R5", "C5", "R6", "C6", "C7", "J3"),
        )

        sch.text(
            "Частина 4 — 2 незалежні радіовузли 868,1 МГц (SF9/BW125, +22 дБм): "
            "Вузол A (BB-801) та Вузол B (BB-102, 2-ланковий RC-фільтр ШІМ Codec2 -> TRS 3,5 мм).",
            12.70,
            174.0,
            size_mm=1.35,
            bold=True,
        )
        sch.finish()

        # Sync netlist to PCB & place/route both breadboards
        brd.sync_from_schematic()
        brd.edge_rect(*bb_edge_rect_mm(BB_A, 30))
        brd.edge_rect(*bb_edge_rect_mm(BB_B, 63))

        place_and_route_breadboard_node(
            brd,
            origin=BB_A,
            max_rows=30,
            lora_row0=21,
            pwr_hdr_row=1,
            bulk_rows=(22, 23),
            last_gnd_rail_row=29,
            h_ref="H1",
            u_pico_ref="U1",
            u_lora_ref="U2",
            j_pwr_ref="J1",
            d_sch_ref="D1",
            c_bulk_ref="C1",
            c_rf_ref="C2",
            r_pass_ref="R1",
            d_pass_ref="D2",
            r_fail_ref="R2",
            d_fail_ref="D3",
            sw_ref="SW1",
            v5_net="+5V",
            v33_net="+3V3",
            gnd_net="GND",
            jws=jws_a,
            zeroize_parts=None,
            audio_parts=None,
        )

        place_and_route_breadboard_node(
            brd,
            origin=BB_B,
            max_rows=63,
            lora_row0=54,
            pwr_hdr_row=4,
            bulk_rows=(56, 58),
            last_gnd_rail_row=60,
            h_ref="H2",
            u_pico_ref="U3",
            u_lora_ref="U4",
            j_pwr_ref="J2",
            d_sch_ref="D4",
            c_bulk_ref="C3",
            c_rf_ref="C4",
            r_pass_ref="R3",
            d_pass_ref="D5",
            r_fail_ref="R4",
            d_fail_ref="D6",
            sw_ref="SW2",
            v5_net="+5VA",
            v33_net="+3.3V",
            gnd_net="GNDA",
            jws=jws_b,
            zeroize_parts=None,
            audio_parts=("R5", "C5", "R6", "C6", "C7", "J3"),
        )

        board_header_dual_fab(brd, BB_A[0] + 5.5 * PITCH, BB_A[1] - 15.2, "ВУЗОЛ A: BB-801 (LoRa TX/RX)", size_mm=1.45)
        board_header_dual_fab(
            brd, BB_B[0] + 5.5 * PITCH, BB_B[1] - 15.2, "ВУЗОЛ B: BB-102 (LoRa + Codec2 + PTT)", size_mm=1.45
        )
        brd.finish()

    print("[part4-nodes] Running ERC + DRC + Schematic Parity verification...")
    verify_erc_and_drc(sp, pp)
    print("[part4-nodes] PASS: 0 ERC, 0 DRC, 0 unconnected, 0 parity issues!")

    piv_a, piv_b = compute_node_3d_pivots()
    print("[part4-nodes] Exporting SVG, PDF, 2D per-node PNGs, and 3D raytraced renders...")
    p4_3d_a = IMG_DIR / "part4-node-a-bb801-breadboard-3d.png"
    p4_3d_b = IMG_DIR / "part4-node-b-bb102-breadboard-3d.png"
    export_project_outputs(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "part4-nodes-lora-schematic.png",
        board_png_specs=[
            (IMG_DIR / "part4-node-a-bb801-breadboard.png", bb_crop_with_header_mm(BB_A, 30)),
            (IMG_DIR / "part4-node-b-bb102-breadboard.png", bb_crop_with_header_mm(BB_B, 63)),
        ],
        render_3d_specs=[
            {
                "out_png": p4_3d_a,
                "width": 2000,
                "height": 1600,
                "rotate": "-34,0,-20",
                "zoom": 1.50,
                "pivot": piv_a,
                "floor": True,
            },
            {
                "out_png": p4_3d_b,
                "width": 1800,
                "height": 2000,
                "rotate": "-42,0,26",
                "zoom": 0.95,
                "pivot": piv_b,
                "floor": True,
            },
        ],
    )
    verify_3d_png_clean(p4_3d_a)
    verify_3d_png_clean(p4_3d_b)


def build_part5_crypto_nodes() -> None:
    """Build, verify, and export `part5-crypto-nodes` (`docs_base='part5-crypto-nodes'`)."""
    proj_dir = SCHEM_ROOT / "part5-crypto-nodes"
    stem = "part5-crypto-nodes"
    docs_base = "part5-crypto-nodes"
    proj_ns = "p5"

    jws_a = prepare_node_jumpers(
        proj_ns, BB_A, max_rows=30, lora_row0=21, jw_start_idx=1, include_zeroize_rc=True, include_audio=False
    )
    jws_b = prepare_node_jumpers(
        proj_ns,
        BB_B,
        max_rows=63,
        lora_row0=54,
        jw_start_idx=len(jws_a) + 1,
        include_zeroize_rc=True,
        include_audio=True,
    )

    sym_libs = [("RadioCourse", SYM_PATH), ("Jumper", KICAD_SYM_DIR / "Jumper.kicad_symdir")]
    fp_libs = [("RadioCourse", PRETTY_DIR)]

    with open_project_pair(
        proj_dir,
        stem,
        sym_libs,
        fp_libs,
        title="Частина 5: Zero-Trust LoRa — ChaCha20-Poly1305, Ed25519/X25519 та Emergency Zeroize",
        comment1="Крипто-вузол A (Global BB-801) + Крипто-вузол B (Global BB-102, Codec2 + Zeroize)",
    ) as (kicad, sch, brd, sp, pp):
        draw_node_schematic_half(
            sch,
            tag="A",
            x0_mm=10.16,
            box_title="Крипто-вузол A: AEAD + Ed25519 + Zeroize (Global BB-801)",
            h_ref="H1",
            h_val="Global_BB801",
            h_fp="RadioCourse:Global_BB801",
            u_pico_ref="U1",
            u_pico_val="Pico 2 WH (Крипто A)",
            u_lora_ref="U2",
            ae_ref="AE1",
            j_pwr_ref="J1",
            d_sch_ref="D1",
            c_bulk_ref="C1",
            c_rf_ref="C2",
            r_pass_ref="R1",
            d_pass_ref="D2",
            d_pass_val="Зелений (AEAD PASS)",
            r_fail_ref="R2",
            d_fail_ref="D3",
            d_fail_val="Червоний (TAMPER)",
            d_fail_fp="RadioCourse:LED_5mm_Red_V",
            sw_ref="SW1",
            sw_val="ZEROIZE",
            v5_net="+5V",
            v33_net="+3V3",
            gnd_net="GND",
            jws=jws_a,
            zeroize_parts=("C3", "R3", "R4", "D4"),
            audio_parts=None,
        )

        draw_node_schematic_half(
            sch,
            tag="B",
            x0_mm=149.86,
            box_title="Крипто-вузол B: AEAD + Codec2 + Zeroize (Global BB-102)",
            h_ref="H2",
            h_val="Global_BB102",
            h_fp="RadioCourse:Global_BB102",
            u_pico_ref="U3",
            u_pico_val="Pico 2 WH (Крипто B)",
            u_lora_ref="U4",
            ae_ref="AE2",
            j_pwr_ref="J2",
            d_sch_ref="D5",
            c_bulk_ref="C4",
            c_rf_ref="C5",
            r_pass_ref="R5",
            d_pass_ref="D6",
            d_pass_val="Зелений (AEAD PASS)",
            r_fail_ref="R6",
            d_fail_ref="D7",
            d_fail_val="Червоний (TAMPER)",
            d_fail_fp="RadioCourse:LED_5mm_Red_V",
            sw_ref="SW2",
            sw_val="PTT / ZEROIZE",
            v5_net="+5VA",
            v33_net="+3.3V",
            gnd_net="GNDA",
            jws=jws_b,
            zeroize_parts=("C6", "R7", "R8", "D8"),
            audio_parts=("R9", "C7", "R10", "C8", "C9", "J3"),
        )

        sch.text(
            "Частина 5 — Zero-Trust LoRa 868,1 МГц: ChaCha20-Poly1305 AEAD, X25519/Ed25519, "
            "апаратне стирання ключів (ZEROIZE + RC-антибрязкіт) та індикатори PASS/TAMPER/ZERO.",
            12.70,
            174.0,
            size_mm=1.30,
            bold=True,
        )
        sch.finish()

        brd.sync_from_schematic()
        brd.edge_rect(*bb_edge_rect_mm(BB_A, 30))
        brd.edge_rect(*bb_edge_rect_mm(BB_B, 63))

        place_and_route_breadboard_node(
            brd,
            origin=BB_A,
            max_rows=30,
            lora_row0=21,
            pwr_hdr_row=1,
            bulk_rows=(22, 23),
            last_gnd_rail_row=29,
            h_ref="H1",
            u_pico_ref="U1",
            u_lora_ref="U2",
            j_pwr_ref="J1",
            d_sch_ref="D1",
            c_bulk_ref="C1",
            c_rf_ref="C2",
            r_pass_ref="R1",
            d_pass_ref="D2",
            r_fail_ref="R2",
            d_fail_ref="D3",
            sw_ref="SW1",
            v5_net="+5V",
            v33_net="+3V3",
            gnd_net="GND",
            jws=jws_a,
            zeroize_parts=("C3", "R3", "R4", "D4"),
            audio_parts=None,
        )

        place_and_route_breadboard_node(
            brd,
            origin=BB_B,
            max_rows=63,
            lora_row0=54,
            pwr_hdr_row=4,
            bulk_rows=(56, 58),
            last_gnd_rail_row=60,
            h_ref="H2",
            u_pico_ref="U3",
            u_lora_ref="U4",
            j_pwr_ref="J2",
            d_sch_ref="D5",
            c_bulk_ref="C4",
            c_rf_ref="C5",
            r_pass_ref="R5",
            d_pass_ref="D6",
            r_fail_ref="R6",
            d_fail_ref="D7",
            sw_ref="SW2",
            v5_net="+5VA",
            v33_net="+3.3V",
            gnd_net="GNDA",
            jws=jws_b,
            zeroize_parts=("C6", "R7", "R8", "D8"),
            audio_parts=("R9", "C7", "R10", "C8", "C9", "J3"),
        )

        board_header_dual_fab(
            brd, BB_A[0] + 5.5 * PITCH, BB_A[1] - 15.2, "КРИПТО-ВУЗОЛ A: BB-801 (AEAD + ZEROIZE)", size_mm=1.40
        )
        board_header_dual_fab(
            brd,
            BB_B[0] + 5.5 * PITCH,
            BB_B[1] - 15.2,
            "КРИПТО-ВУЗОЛ B: BB-102 (AEAD + Codec2 + ZEROIZE)",
            size_mm=1.40,
        )
        brd.finish()

    print("[part5-crypto-nodes] Running ERC + DRC + Schematic Parity verification...")
    verify_erc_and_drc(sp, pp)
    print("[part5-crypto-nodes] PASS: 0 ERC, 0 DRC, 0 unconnected, 0 parity issues!")

    piv_a, piv_b = compute_node_3d_pivots()
    print("[part5-crypto-nodes] Exporting SVG, PDF, 2D per-node PNGs, and 3D raytraced renders...")
    p5_3d_a = IMG_DIR / "part5-node-a-crypto-bb801-3d.png"
    p5_3d_b = IMG_DIR / "part5-node-b-crypto-bb102-3d.png"
    export_project_outputs(
        sch_path=sp,
        pcb_path=pp,
        docs_base=docs_base,
        sch_png_path=IMG_DIR / "part5-crypto-nodes-schematic.png",
        board_png_specs=[
            (IMG_DIR / "part5-node-a-crypto-bb801.png", bb_crop_with_header_mm(BB_A, 30)),
            (IMG_DIR / "part5-node-b-crypto-bb102.png", bb_crop_with_header_mm(BB_B, 63)),
        ],
        render_3d_specs=[
            {
                "out_png": p5_3d_a,
                "width": 2000,
                "height": 1600,
                "rotate": "-34,0,-20",
                "zoom": 1.50,
                "pivot": piv_a,
                "floor": True,
            },
            {
                "out_png": p5_3d_b,
                "width": 1800,
                "height": 2000,
                "rotate": "-42,0,26",
                "zoom": 0.95,
                "pivot": piv_b,
                "floor": True,
            },
        ],
    )
    verify_3d_png_clean(p5_3d_a)
    verify_3d_png_clean(p5_3d_b)


def main() -> None:
    SCRATCH_DIR.mkdir(parents=True, exist_ok=True)
    tempfile.tempdir = str(SCRATCH_DIR)
    try:
        if not SYM_PATH.exists() or not (PRETTY_DIR / "Global_BB801.kicad_mod").exists():
            build_radiocourse_library()
        build_part4_nodes()
        build_part5_crypto_nodes()
        print("ALL PART 4 & PART 5 DUAL-NODE KICAD 11 PROJECTS BUILT & VERIFIED SUCCESSFULLY!")
    finally:
        shutil.rmtree(SCRATCH_DIR, ignore_errors=True)


if __name__ == "__main__":
    main()

