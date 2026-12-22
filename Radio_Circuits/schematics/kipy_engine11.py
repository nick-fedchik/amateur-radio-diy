#!/usr/bin/env python3
"""Native KiCad 11 (`11.0.0-rc1`) + `kipy` IPC engine for schematics, PCBs, 3D VRML, and exports.

Must be executed with `/home/mfedchyk/opt/kicad-11/venv/bin/python`.
Uses `/usr/bin/python3` via subprocess only for Pillow raster cropping/compositing.
"""

from __future__ import annotations

import json
import math
import pathlib
import re
import subprocess
import tempfile
import uuid
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from kipy import KiCad
from kipy.annotation import AnnotationMatchMode, ForwardAnnotationSettings
from kipy.board import BoardLayer
from kipy.board_types import (
    BoardCircle,
    BoardPolygon,
    BoardRectangle,
    BoardSegment,
    BoardText,
    FootprintInstance,
    Pad,
    Track,
    Via,
    Zone,
)
from kipy.common_types import PageSettings, PolygonWithHoles, Rectangle, TitleBlockInfo
from kipy.geometry import Angle, PolyLine, PolyLineNode, Vector2
from kipy.proto.common.types import DocumentType, KiCadObjectType, base_types_pb2
from kipy.proto.common.types.enums_pb2 import (
    HorizontalAlignment,
    StrokeLineStyle,
    VerticalAlignment,
)
from kipy.proto.schematic.schematic_types_pb2 import (
    SchematicLabelSpinStyle,
    SchematicLineType,
    SchematicSymbolOrientation as SSO,
)
from kipy.schematic_types import (
    Junction,
    LocalLabel,
    NoConnectMarker,
    SchematicGraphicShape,
    SchematicLine,
    SchematicText,
)
from kipy.util import from_mm

BL = BoardLayer
KICAD_CLI = pathlib.Path("/home/mfedchyk/.local/bin/kicad11-cli")
SYS_PYTHON = pathlib.Path("/usr/bin/python3")
KICAD_SHARE = pathlib.Path("/home/mfedchyk/opt/kicad-11/AppDir/share/kicad")
KICAD_SYM_DIR = KICAD_SHARE / "symbols"
KICAD_FP_DIR = KICAD_SHARE / "footprints"
REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
DOCS_KICAD11 = REPO_ROOT / "docs" / "kicad11"

VRML_MM_SCALE = "0.3937008"  # 1 VRML unit == 1.000 mm in KiCad 3D raytracer
PX_PER_MM_96DPI = 96.0 / 25.4


def g(steps: float) -> float:
    """Convert 2.54 mm (100 mil) grid steps to exact millimeters."""
    return round(steps * 2.54, 4)


def v2(x_mm: float, y_mm: float) -> Vector2:
    """Build a `kipy.geometry.Vector2` from millimeter coordinates."""
    return Vector2.from_xy(from_mm(x_mm), from_mm(y_mm))


def det_uuid(ns: str, seed: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_DNS, f"amateur-radio-diy-kipy11-{ns}-{seed}"))


def qstr(s: str) -> str:
    esc = s.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n")
    return f'"{esc}"'


def run_cmd(cmd: Sequence[str], cwd: Optional[pathlib.Path] = None) -> subprocess.CompletedProcess:
    proc = subprocess.run([str(c) for c in cmd], cwd=str(cwd) if cwd else None, capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(
            f"Command failed (rc={proc.returncode}): {' '.join(str(c) for c in cmd)}\n"
            f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
    return proc


# ---------------------------------------------------------------------------
# 1. KiCad 11 Symbol & Footprint Library Generators (`.kicad_sym`, `.pretty`, `.wrl`)
# ---------------------------------------------------------------------------


def make_box_symbol11(
    name: str,
    ref_prefix: str,
    w_mm: float,
    h_mm: float,
    pins: Sequence[Tuple[str, str, str, str, float]],
    footprint_default: str = "",
) -> str:
    """Create a KiCad 11 symbol block whose pins lie strictly on 2.54 mm grid multiples.

    `pins`: list of `(number, label, elec_type, side, offset_mm)` where `side` in `{'L','R','T','B'}`.
     Note: `.kicad_sym` coordinates use `+Y up`!
    """
    # Force half-width and half-height to exact multiples of 2.54 mm so pins never land off-grid
    hw_steps = max(2, math.ceil((w_mm / 2.0) / 2.54 - 1e-6))
    hh_steps = max(2, math.ceil((h_mm / 2.0) / 2.54 - 1e-6))
    hw = round(hw_steps * 2.54, 4)
    hh = round(hh_steps * 2.54, 4)
    pin_len = 2.54

    pin_lines: List[str] = []
    for num, label, etype, side, off in pins:
        off_q = round(round(off / 2.54) * 2.54, 4)
        if side == "L":
            px, py, ang = -(hw + pin_len), off_q, 0
        elif side == "R":
            px, py, ang = +(hw + pin_len), off_q, 180
        elif side == "T":
            px, py, ang = off_q, +(hh + pin_len), 270
        elif side == "B":
            px, py, ang = off_q, -(hh + pin_len), 90
        else:
            raise ValueError(f"Invalid pin side {side!r} on {name}")
        pin_lines.append(
            f"\t\t\t(pin {etype} line (at {px:g} {py:g} {ang}) (length {pin_len:g})\n"
            f"\t\t\t\t(name {qstr(label)} (effects (font (size 1.15 1.15))))\n"
            f"\t\t\t\t(number {qstr(num)} (effects (font (size 1.0 1.0))))\n"
            f"\t\t\t)"
        )

    pins_str = "\n".join(pin_lines)
    return (
        f"\t(symbol {qstr(name)}\n"
        f"\t\t(pin_numbers (hide yes))\n"
        f"\t\t(pin_names (offset 0.889))\n"
        f"\t\t(exclude_from_sim no)\n"
        f"\t\t(in_bom yes)\n"
        f"\t\t(on_board yes)\n"
        f"\t\t(property \"Reference\" {qstr(ref_prefix)} (at 0 {hh + 1.905:g} 0) (effects (font (size 1.27 1.27) bold)))\n"
        f"\t\t(property \"Value\" {qstr(name)} (at 0 {-(hh + 1.905):g} 0) (effects (font (size 1.27 1.27))))\n"
        f"\t\t(property \"Footprint\" {qstr(footprint_default)} (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))\n"
        f"\t\t(property \"Datasheet\" \"\" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))\n"
        f"\t\t(property \"Description\" {qstr(name)} (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))\n"
        f"\t\t(symbol {qstr(name + '_0_1')}\n"
        f"\t\t\t(rectangle (start {-hw:g} {hh:g}) (end {hw:g} {-hh:g})\n"
        f"\t\t\t\t(stroke (width 0.254) (type default))\n"
        f"\t\t\t\t(fill (type background))\n"
        f"\t\t\t)\n"
        f"\t\t)\n"
        f"\t\t(symbol {qstr(name + '_1_1')}\n"
        f"{pins_str}\n"
        f"\t\t)\n"
        f"\t\t(embedded_fonts no)\n"
        f"\t)"
    )


def write_sym_lib11(sym_path: pathlib.Path, symbol_blocks: Sequence[str]) -> None:
    sym_path.parent.mkdir(parents=True, exist_ok=True)
    mech_sync = (
        '\t(symbol "Mechanical_Sync"\n'
        '\t\t(pin_numbers (hide yes))\n'
        '\t\t(pin_names (offset 0))\n'
        '\t\t(exclude_from_sim yes)\n'
        '\t\t(in_bom no)\n'
        '\t\t(on_board yes)\n'
        '\t\t(property "Reference" "H" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(property "Value" "Mechanical_Sync" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(property "Description" "Invisible mechanical PCB carrier sync" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))\n'
        '\t\t(symbol "Mechanical_Sync_0_1")\n'
        '\t\t(symbol "Mechanical_Sync_1_1")\n'
        '\t\t(embedded_fonts no)\n'
        '\t)'
    )
    all_blocks = list(symbol_blocks) + [mech_sync]
    text = (
        "(kicad_symbol_lib\n"
        "\t(version 20261130)\n"
        "\t(generator \"kicad_symbol_editor\")\n"
        "\t(generator_version \"11.0\")\n"
        + "\n".join(all_blocks)
        + "\n)\n"
    )
    sym_path.write_text(text, encoding="utf-8")


def fp_rect_dual_fab(x1: float, y1: float, x2: float, y2: float, ns: str, tag: str, width: float = 0.14) -> List[str]:
    """Return `fp_rect` on BOTH `F.Fab` and `B.Fab` so top & mirrored-bottom SVGs show clean outlines."""
    return [
        f'\t(fp_rect (start {x1:g} {y1:g}) (end {x2:g} {y2:g}) (stroke (width {width:g}) (type solid)) (fill no) (layer "F.Fab") (uuid "{det_uuid(ns, tag + "-ffab")}"))',
        f'\t(fp_rect (start {x1:g} {y1:g}) (end {x2:g} {y2:g}) (stroke (width {width:g}) (type solid)) (fill no) (layer "B.Fab") (uuid "{det_uuid(ns, tag + "-bfab")}"))',
    ]


def fp_circle_dual_fab(cx: float, cy: float, r: float, ns: str, tag: str, width: float = 0.14) -> List[str]:
    return [
        f'\t(fp_circle (center {cx:g} {cy:g}) (end {cx + r:g} {cy:g}) (stroke (width {width:g}) (type solid)) (fill no) (layer "F.Fab") (uuid "{det_uuid(ns, tag + "-ffab")}"))',
        f'\t(fp_circle (center {cx:g} {cy:g}) (end {cx + r:g} {cy:g}) (stroke (width {width:g}) (type solid)) (fill no) (layer "B.Fab") (uuid "{det_uuid(ns, tag + "-bfab")}"))',
    ]


def fp_line_dual_fab(x1: float, y1: float, x2: float, y2: float, ns: str, tag: str, width: float = 0.14) -> List[str]:
    return [
        f'\t(fp_line (start {x1:g} {y1:g}) (end {x2:g} {y2:g}) (stroke (width {width:g}) (type solid)) (layer "F.Fab") (uuid "{det_uuid(ns, tag + "-ffab")}"))',
        f'\t(fp_line (start {x1:g} {y1:g}) (end {x2:g} {y2:g}) (stroke (width {width:g}) (type solid)) (layer "B.Fab") (uuid "{det_uuid(ns, tag + "-bfab")}"))',
    ]


def tht_pad11(
    num: str,
    px: float,
    py: float,
    ns: str,
    drill: float = 0.85,
    size: float = 1.48,
    shape: str = "roundrect",
) -> str:
    rr = " (roundrect_rratio 0.25)" if shape == "roundrect" else ""
    return (
        f'\t(pad {qstr(num)} thru_hole {shape} (at {px:g} {py:g}) (size {size:g} {size:g}) '
        f'(drill {drill:g}) (layers "*.Cu" "*.Mask"){rr} '
        f'(uuid "{det_uuid(ns, f"tht-{num}-{px:.3f}-{py:.3f}")}"))'
    )


def smd_pad11(
    num: str,
    px: float,
    py: float,
    ns: str,
    w: float = 1.5,
    h: float = 1.0,
) -> str:
    return (
        f'\t(pad {qstr(num)} smd roundrect (at {px:g} {py:g}) (size {w:g} {h:g}) '
        f'(layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.25) '
        f'(uuid "{det_uuid(ns, f"smd-{num}-{px:.3f}-{py:.3f}")}"))'
    )


def write_mod_file11(
    pretty_dir: pathlib.Path,
    fp_name: str,
    descr: str,
    pads_sexp: Sequence[str],
    models_3d: Sequence[str],
    shapes_rel_prefix: str,
    ns: str,
    attr: str = "through_hole",
    extra_graphics: Sequence[str] = (),
    ref_at: Tuple[float, float] = (0.0, -2.5),
) -> None:
    """Write a native KiCad 11 `.kicad_mod` file with `Reference` on `F.Fab` and `Value` hidden."""
    pretty_dir.mkdir(parents=True, exist_ok=True)
    attr_clause = (
        "(attr board_only exclude_from_pos_files exclude_from_bom)"
        if attr == "board_only"
        else f"(attr {attr})"
    )
    model_blocks = []
    for mrel in models_3d:
        mpath = mrel if mrel.startswith("${") or mrel.startswith("/") else f"{shapes_rel_prefix}/{mrel}"
        model_blocks.append(
            f'\t(model {qstr(mpath)}\n'
            f"\t\t(offset (xyz 0 0 0))\n"
            f"\t\t(scale (xyz {VRML_MM_SCALE} {VRML_MM_SCALE} {VRML_MM_SCALE}))\n"
            f"\t\t(rotate (xyz 0 0 0))\n"
            f"\t)"
        )
    gfx_s = ("\n" + "\n".join(extra_graphics)) if extra_graphics else ""
    pads_s = ("\n" + "\n".join(pads_sexp)) if pads_sexp else ""
    models_s = ("\n" + "\n".join(model_blocks)) if model_blocks else ""
    txt = (
        f"(footprint {qstr(fp_name)}\n"
        f"\t(version 20260206)\n"
        f"\t(generator \"pcbnew\")\n"
        f"\t(generator_version \"11.0\")\n"
        f"\t(layer \"F.Cu\")\n"
        f"\t(descr {qstr(descr)})\n"
        f"\t(property \"Reference\" \"REF**\" (at {ref_at[0]:g} {ref_at[1]:g} 0) (layer \"F.Fab\") (uuid \"{det_uuid(ns, fp_name + '-ref')}\") (effects (font (size 1.1 1.1) (thickness 0.16))))\n"
        f"\t(property \"Value\" {qstr(fp_name)} (at 0 2.5 0) (layer \"F.Fab\") (hide yes) (uuid \"{det_uuid(ns, fp_name + '-val')}\") (effects (font (size 1.0 1.0) (thickness 0.15))))\n"
        f"\t(property \"Datasheet\" \"\" (at 0 0 0) (unlocked yes) (layer \"F.Fab\") (hide yes) (uuid \"{det_uuid(ns, fp_name + '-ds')}\") (effects (font (size 1.0 1.0) (thickness 0.15))))\n"
        f"\t(property \"Description\" \"\" (at 0 0 0) (unlocked yes) (layer \"F.Fab\") (hide yes) (uuid \"{det_uuid(ns, fp_name + '-desc')}\") (effects (font (size 1.0 1.0) (thickness 0.15))))\n"
        f"\t{attr_clause}"
        f"{gfx_s}"
        f"{pads_s}"
        f"{models_s}\n"
        f")\n"
    )
    (pretty_dir / f"{fp_name}.kicad_mod").write_text(txt, encoding="utf-8")


# ---------------------------------------------------------------------------
# 2. Parametric VRML 2.0 Solid 3D Builder (`1 unit = 1.000 mm`)
# ---------------------------------------------------------------------------


class VrmlBuilder:
    def __init__(self) -> None:
        self.nodes: List[str] = []

    @staticmethod
    def _mat(
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.28, 0.28, 0.28),
        shininess: float = 0.35,
        transparency: float = 0.0,
        ambient: float = 0.25,
    ) -> str:
        dr, dg, db = diffuse
        sr, sg, sb = specular
        tr_s = f" transparency {transparency:.3f}" if transparency > 0 else ""
        return (
            f"appearance Appearance {{ material Material {{ "
            f"diffuseColor {dr:.3f} {dg:.3f} {db:.3f} "
            f"specularColor {sr:.3f} {sg:.3f} {sb:.3f} "
            f"ambientIntensity {ambient:.3f} shininess {shininess:.3f}{tr_s} }} }}"
        )

    def add_box(
        self,
        cx: float,
        cy: float,
        cz: float,
        sx: float,
        sy: float,
        sz: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.25, 0.25, 0.25),
        shininess: float = 0.3,
        transparency: float = 0.0,
        rot: Optional[Tuple[float, float, float, float]] = None,
    ) -> None:
        r_str = f"rotation {rot[0]:.4f} {rot[1]:.4f} {rot[2]:.4f} {rot[3]:.4f} " if rot else ""
        self.nodes.append(
            f"Transform {{ translation {cx:.3f} {cy:.3f} {cz:.3f} {r_str}children [\n"
            f"  Shape {{ {self._mat(diffuse, specular, shininess, transparency)}\n"
            f"    geometry Box {{ size {sx:.3f} {sy:.3f} {sz:.3f} }} }}\n] }}"
        )

    def _add_ifs(
        self,
        verts: Sequence[Tuple[float, float, float]],
        faces: Sequence[Sequence[int]],
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.35, 0.35, 0.35),
        shininess: float = 0.4,
        transparency: float = 0.0,
        crease: float = 0.95,
    ) -> None:
        pts_s = ", ".join(f"{x:.3f} {y:.3f} {z:.3f}" for x, y, z in verts)
        idx_s = ", ".join(" ".join(str(i) for i in f) + " -1" for f in faces)
        self.nodes.append(
            f"Shape {{ {self._mat(diffuse, specular, shininess, transparency)}\n"
            f"  geometry IndexedFaceSet {{ solid FALSE creaseAngle {crease:.2f}\n"
            f"    coord Coordinate {{ point [ {pts_s} ] }}\n"
            f"    coordIndex [ {idx_s} ] }} }}"
        )

    def add_sphere(
        self,
        cx: float,
        cy: float,
        cz: float,
        radius: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.4, 0.4, 0.4),
        shininess: float = 0.5,
        transparency: float = 0.0,
        n_lon: int = 16,
        n_lat: int = 9,
    ) -> None:
        verts: List[Tuple[float, float, float]] = [(cx, cy, cz - radius)]
        for i in range(1, n_lat):
            phi = -0.5 * math.pi + math.pi * i / n_lat
            cp, sp = math.cos(phi), math.sin(phi)
            for j in range(n_lon):
                th = 2.0 * math.pi * j / n_lon
                verts.append((cx + radius * cp * math.cos(th), cy + radius * cp * math.sin(th), cz + radius * sp))
        verts.append((cx, cy, cz + radius))
        top_idx = len(verts) - 1
        faces: List[Sequence[int]] = []
        for j in range(n_lon):
            jn = (j + 1) % n_lon
            faces.append((0, 1 + jn, 1 + j))
        for i in range(n_lat - 2):
            r0 = 1 + i * n_lon
            r1 = 1 + (i + 1) * n_lon
            for j in range(n_lon):
                jn = (j + 1) % n_lon
                faces.append((r0 + j, r0 + jn, r1 + jn, r1 + j))
        last_r = 1 + (n_lat - 2) * n_lon
        for j in range(n_lon):
            jn = (j + 1) % n_lon
            faces.append((last_r + j, last_r + jn, top_idx))
        self._add_ifs(verts, faces, diffuse, specular, shininess, transparency, crease=1.1)

    @staticmethod
    def _orthonormal_basis(ux: float, uy: float, uz: float) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        if abs(uz) < 0.85:
            rx, ry, rz = -uy, ux, 0.0
        else:
            rx, ry, rz = 0.0, -uz, uy
        rn = math.sqrt(rx * rx + ry * ry + rz * rz)
        rx, ry, rz = rx / rn, ry / rn, rz / rn
        bx = uy * rz - uz * ry
        by = uz * rx - ux * rz
        bz = ux * ry - uy * rx
        return (rx, ry, rz), (bx, by, bz)

    def add_segment(
        self,
        p1: Tuple[float, float, float],
        p2: Tuple[float, float, float],
        radius: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.35, 0.35, 0.35),
        shininess: float = 0.4,
        transparency: float = 0.0,
        cap_spheres: bool = False,
        n_sides: int = 16,
    ) -> None:
        dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        if length < 1e-4:
            return
        ux, uy, uz = dx / length, dy / length, dz / length
        (rx, ry, rz), (bx, by, bz) = self._orthonormal_basis(ux, uy, uz)
        verts: List[Tuple[float, float, float]] = []
        for px, py, pz in (p1, p2):
            for j in range(n_sides):
                th = 2.0 * math.pi * j / n_sides
                ct, st = math.cos(th), math.sin(th)
                verts.append((
                    px + radius * (ct * rx + st * bx),
                    py + radius * (ct * ry + st * by),
                    pz + radius * (ct * rz + st * bz),
                ))
        c0 = len(verts)
        verts.append(p1)
        c1 = len(verts)
        verts.append(p2)
        faces: List[Sequence[int]] = []
        for j in range(n_sides):
            jn = (j + 1) % n_sides
            faces.append((j, jn, n_sides + jn, n_sides + j))
            faces.append((c0, jn, j))
            faces.append((c1, n_sides + j, n_sides + jn))
        self._add_ifs(verts, faces, diffuse, specular, shininess, transparency, crease=0.75)
        if cap_spheres:
            self.add_sphere(p1[0], p1[1], p1[2], radius, diffuse, specular, shininess, transparency, n_lon=12, n_lat=7)
            self.add_sphere(p2[0], p2[1], p2[2], radius, diffuse, specular, shininess, transparency, n_lon=12, n_lat=7)

    def add_cylinder_z(
        self,
        cx: float,
        cy: float,
        z0: float,
        z1: float,
        radius: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.35, 0.35, 0.35),
        shininess: float = 0.4,
        transparency: float = 0.0,
        n_sides: int = 22,
    ) -> None:
        self.add_segment((cx, cy, min(z0, z1)), (cx, cy, max(z0, z1)), radius, diffuse, specular, shininess, transparency, cap_spheres=False, n_sides=n_sides)

    def add_polyline(
        self,
        pts: Sequence[Tuple[float, float, float]],
        radius: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.35, 0.35, 0.35),
        shininess: float = 0.4,
    ) -> None:
        for i in range(len(pts) - 1):
            self.add_segment(pts[i], pts[i + 1], radius, diffuse, specular, shininess, cap_spheres=True, n_sides=14)

    def add_torus_z(
        self,
        cx: float,
        cy: float,
        cz: float,
        major_r: float,
        minor_r: float,
        diffuse: Tuple[float, float, float],
        specular: Tuple[float, float, float] = (0.25, 0.25, 0.25),
        shininess: float = 0.3,
        n_seg: int = 26,
        n_tube: int = 14,
    ) -> None:
        verts: List[Tuple[float, float, float]] = []
        for i in range(n_seg):
            a = 2.0 * math.pi * i / n_seg
            ca, sa = math.cos(a), math.sin(a)
            for j in range(n_tube):
                b = 2.0 * math.pi * j / n_tube
                cb, sb = math.cos(b), math.sin(b)
                rr = major_r + minor_r * cb
                verts.append((cx + rr * ca, cy + rr * sa, cz + minor_r * sb))
        faces: List[Sequence[int]] = []
        for i in range(n_seg):
            inext = (i + 1) % n_seg
            for j in range(n_tube):
                jnext = (j + 1) % n_tube
                v00 = i * n_tube + j
                v10 = inext * n_tube + j
                v11 = inext * n_tube + jnext
                v01 = i * n_tube + jnext
                faces.append((v00, v10, v11, v01))
        self._add_ifs(verts, faces, diffuse, specular, shininess, crease=1.0)

    def save(self, path: pathlib.Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("#VRML V2.0 utf8\n" + "\n".join(self.nodes) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------
# 3. Project Table Setup & Headless `kipy` Session Context
# ---------------------------------------------------------------------------


STANDARD_SYM_LIBS = ("Device", "power", "Connector", "Connector_Generic", "Switch", "Transistor_BJT", "Transistor_FET", "Diode")
STANDARD_FP_LIBS = (
    "Resistor_THT",
    "Resistor_SMD",
    "Capacitor_THT",
    "Capacitor_SMD",
    "Inductor_THT",
    "Inductor_SMD",
    "Diode_THT",
    "Diode_SMD",
    "LED_THT",
    "LED_SMD",
    "Package_TO_SOT_THT",
    "Package_TO_SOT_SMD",
    "Package_DIP",
    "Package_SO",
    "Button_Switch_THT",
    "Potentiometer_THT",
    "Connector_PinHeader_2.54mm",
    "Connector_Coaxial",
    "TestPoint",
)


def write_project_tables_and_pro(
    proj_dir: pathlib.Path,
    stem: str,
    custom_sym_libs: Sequence[Tuple[str, pathlib.Path]],
    custom_fp_libs: Sequence[Tuple[str, pathlib.Path]],
    min_clearance_mm: float = 0.15,
    min_track_width_mm: float = 0.15,
) -> Tuple[pathlib.Path, pathlib.Path]:
    """Write `sym-lib-table`, `fp-lib-table`, and `.kicad_pro` before opening documents."""
    proj_dir.mkdir(parents=True, exist_ok=True)
    sch_path = proj_dir / f"{stem}.kicad_sch"
    pcb_path = proj_dir / f"{stem}.kicad_pcb"

    # Remove stale files so `kicad.create_document(...)` always starts clean
    for p in (sch_path, pcb_path):
        p.unlink(missing_ok=True)

    sym_rows = ['(sym_lib_table', '  (version 7)']
    for sname in STANDARD_SYM_LIBS:
        symdir = KICAD_SYM_DIR / f"{sname}.kicad_symdir"
        symfile = KICAD_SYM_DIR / f"{sname}.kicad_sym"
        uri = symdir if symdir.exists() else symfile
        sym_rows.append(f'  (lib (name "{sname}")(type "KiCad")(uri "{uri}")(options "")(descr ""))')
    for cname, cpath in custom_sym_libs:
        sym_rows.append(f'  (lib (name "{cname}")(type "KiCad")(uri "{cpath.resolve()}")(options "")(descr ""))')
    sym_rows.append(")\n")
    (proj_dir / "sym-lib-table").write_text("\n".join(sym_rows), encoding="utf-8")

    fp_rows = ['(fp_lib_table', '  (version 7)']
    for fname in STANDARD_FP_LIBS:
        fdir = KICAD_FP_DIR / f"{fname}.pretty"
        if fdir.exists():
            fp_rows.append(f'  (lib (name "{fname}")(type "KiCad")(uri "{fdir}")(options "")(descr ""))')
    for cname, cdir in custom_fp_libs:
        fp_rows.append(f'  (lib (name "{cname}")(type "KiCad")(uri "{cdir.resolve()}")(options "")(descr ""))')
    fp_rows.append(")\n")
    (proj_dir / "fp-lib-table").write_text("\n".join(fp_rows), encoding="utf-8")

    pro_data = {
        "board": {
            "3dviewports": [],
            "design_settings": {
                "defaults": {"board_outline_line_width": 0.15, "copper_line_width": 0.25},
                "rules": {
                    "min_clearance": min_clearance_mm,
                    "min_copper_edge_clearance": 0.25,
                    "min_hole_clearance": 0.2,
                    "min_hole_to_hole": 0.25,
                    "min_silk_clearance": 0.0,
                    "min_track_width": min_track_width_mm,
                    "min_via_annular_width": 0.12,
                    "min_via_diameter": 0.5,
                },
            },
        },
        "meta": {"filename": f"{stem}.kicad_pro", "version": 3},
        "schematic": {"drawing": {"default_line_thickness": 6.0, "default_text_size": 50.0}},
    }
    (proj_dir / f"{stem}.kicad_pro").write_text(json.dumps(pro_data, indent=2) + "\n", encoding="utf-8")
    return sch_path, pcb_path


@contextmanager
def open_project_pair(
    proj_dir: pathlib.Path,
    stem: str,
    custom_sym_libs: Sequence[Tuple[str, pathlib.Path]],
    custom_fp_libs: Sequence[Tuple[str, pathlib.Path]],
    min_clearance_mm: float = 0.15,
    min_track_width_mm: float = 0.15,
    title: str = "",
    rev: str = "11.0",
    company: str = "amateur-radio-diy — KiCad 11 Native",
    comment1: str = "",
):
    """Open a clean headless KiCad 11 IPC session with A4 schematic + PCB + loaded project libraries."""
    sch_path, pcb_path = write_project_tables_and_pro(
        proj_dir, stem, custom_sym_libs, custom_fp_libs, min_clearance_mm, min_track_width_mm
    )
    for p in (sch_path, pcb_path):
        if p.exists():
            p.unlink()
    with KiCad(headless=True, kicad_cli_path=str(KICAD_CLI), timeout_ms=30000) as kicad:
        kicad.create_document(str(sch_path), DocumentType.DOCTYPE_SCHEMATIC)
        sch = kicad.get_schematic()
        ps = sch.get_page_settings()
        ps.page_size = base_types_pb2.PageSize.PS_A4
        ps.orientation = base_types_pb2.PageOrientation.PO_LANDSCAPE
        sch.set_page_settings(ps)
        if title or comment1:
            tb = TitleBlockInfo()
            tb.title = title
            tb.date = "2026-04"
            tb.revision = rev
            tb.company = company
            if comment1:
                tb.comments = {1: comment1}
            sch.set_title_block(tb)
        sch.save()

        kicad.create_document(str(pcb_path), DocumentType.DOCTYPE_PCB)
        board = kicad.get_board()
        board.save()

        # Load libraries AFTER create_document so local sym-lib-table and fp-lib-table are picked up!
        kicad.load_all_libraries()
        kicad.wait_for_libraries(timeout_s=60.0)
        yield kicad, KipySchematic(sch), KipyBoard(kicad, sch, board), sch_path, pcb_path


# ---------------------------------------------------------------------------
# 4. High-Level `KipySchematic` Helper (Verified `+Y down` Pin Math & A4 Sheet)
# ---------------------------------------------------------------------------


def calc_pin_pos(
    pos: Vector2,
    lx: int,
    ly: int,
    ori: SSO.ValueType,
    mirror_x: bool = False,
    mirror_y: bool = False,
) -> Vector2:
    """Compute exact sheet `Vector2` from KiCad 11 `inst.definition.pins` (`+Y down` space)."""
    if ori in (SSO.SSO_0, SSO.SSO_UNKNOWN):
        rx, ry = lx, ly
    elif ori == SSO.SSO_90:
        rx, ry = ly, -lx
    elif ori == SSO.SSO_180:
        rx, ry = -lx, -ly
    elif ori == SSO.SSO_270:
        rx, ry = -ly, lx
    else:
        raise ValueError(f"Unsupported orientation: {ori}")
    if mirror_y:
        rx = -rx
    if mirror_x:
        ry = -ry
    return Vector2.from_xy(pos.x + rx, pos.y + ry)


class KipySchematic:
    """Ergonomic A4 schematic builder over `kipy` with automatic `ClearField('definition')`."""

    def __init__(self, sch) -> None:
        self.sch = sch
        self.pins: Dict[Tuple[str, str], Vector2] = {}
        self._pending: List = []
        self._pwr_idx = 0
        self._flg_idx = 0

    def pin(self, ref: str, num: str) -> Vector2:
        return self.pins[(ref, str(num))]

    def place(
        self,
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

        align_map = {
            "L": HorizontalAlignment.HA_LEFT,
            "R": HorizontalAlignment.HA_RIGHT,
            "C": HorizontalAlignment.HA_CENTER,
        }

        inst.reference_field.visible = not hide_ref
        inst.reference_field.text.attributes.angle = 0.0
        if ref_off is not None:
            inst.proto.fields_autoplaced = False
            inst.reference_field.allow_auto_place = False
            inst.reference_field.text.position = v2(x_mm + ref_off[0], y_mm + ref_off[1])
        if ref_align in align_map:
            inst.reference_field.text.attributes.horizontal_alignment = align_map[ref_align]

        inst.value_field.visible = not hide_val
        inst.value_field.text.attributes.angle = 0.0
        if val_off is not None:
            inst.proto.fields_autoplaced = False
            inst.value_field.allow_auto_place = False
            inst.value_field.text.position = v2(x_mm + val_off[0], y_mm + val_off[1])
        if val_align in align_map:
            inst.value_field.text.attributes.horizontal_alignment = align_map[val_align]

        # CRITICAL KiCad 11 rule: Clear embedded definition before update_items!
        inst.proto.ClearField("definition")
        self.sch.update_items([inst])
        return pin_map

    def power(self, net_name: str, x_mm: float, y_mm: float, ori: SSO.ValueType = SSO.SSO_0, hide_val: bool = False) -> Vector2:
        self._pwr_idx += 1
        ref = f"#PWR{self._pwr_idx:02d}"
        pos = v2(x_mm, y_mm)
        inst = self.sch.place_symbol_from_library(f"power:{net_name}", pos, orientation=ori, reference=ref)
        raw_pins = [(p.number, p.position.x, p.position.y) for p in inst.definition.pins]
        p1 = calc_pin_pos(pos, raw_pins[0][1], raw_pins[0][2], ori)
        inst.value = net_name
        inst.value_field.visible = not hide_val
        inst.value_field.text.attributes.angle = 0.0
        inst.proto.ClearField("definition")
        self.sch.update_items([inst])
        return p1

    def pwr_flag(self, x_mm: float, y_mm: float, ori: SSO.ValueType = SSO.SSO_0) -> Vector2:
        self._flg_idx += 1
        ref = f"#FLG{self._flg_idx:02d}"
        pos = v2(x_mm, y_mm)
        inst = self.sch.place_symbol_from_library("power:PWR_FLAG", pos, orientation=ori, reference=ref)
        raw_pins = [(p.number, p.position.x, p.position.y) for p in inst.definition.pins]
        p1 = calc_pin_pos(pos, raw_pins[0][1], raw_pins[0][2], ori)
        inst.value_field.visible = False
        inst.proto.ClearField("definition")
        self.sch.update_items([inst])
        return p1

    def wire(self, p1: Vector2, p2: Vector2) -> None:
        if p1.x == p2.x and p1.y == p2.y:
            return
        w = SchematicLine()
        w.type = SchematicLineType.SLT_WIRE
        w.start = p1
        w.end = p2
        self._pending.append(w)

    def wire_mm(self, x1: float, y1: float, x2: float, y2: float) -> None:
        self.wire(v2(x1, y1), v2(x2, y2))

    def wire_ortho(self, p1: Vector2, p2: Vector2, hv_first: bool = True) -> None:
        """Connect `p1` to `p2` orthogonally (1 or 2 segments)."""
        if p1.x == p2.x or p1.y == p2.y:
            self.wire(p1, p2)
            return
        mid = Vector2.from_xy(p2.x, p1.y) if hv_first else Vector2.from_xy(p1.x, p2.y)
        self.wire(p1, mid)
        self.wire(mid, p2)

    def wire_chain(self, pts: Sequence[Vector2]) -> None:
        for i in range(len(pts) - 1):
            self.wire(pts[i], pts[i + 1])

    def wire_chain_mm(self, pts_mm: Sequence[Tuple[float, float]]) -> None:
        self.wire_chain([v2(x, y) for x, y in pts_mm])

    def junction(self, pt: Vector2) -> None:
        j = Junction()
        j.position = pt
        self._pending.append(j)

    def junction_mm(self, x_mm: float, y_mm: float) -> None:
        self.junction(v2(x_mm, y_mm))

    def nc(self, pt: Vector2) -> None:
        m = NoConnectMarker()
        m.position = pt
        self._pending.append(m)

    def label(self, name: str, pt: Vector2, angle_deg: float = 0.0, size_mm: float = 1.27) -> None:
        lb = LocalLabel()
        lb.text.value = name
        lb.position = pt
        ang = int(round(angle_deg)) % 360
        spin_map = {
            0: SchematicLabelSpinStyle.SLSS_RIGHT,
            90: SchematicLabelSpinStyle.SLSS_UP,
            180: SchematicLabelSpinStyle.SLSS_LEFT,
            270: SchematicLabelSpinStyle.SLSS_DOWN,
        }
        lb.spin_style = spin_map.get(ang, SchematicLabelSpinStyle.SLSS_RIGHT)
        lb.text.attributes.size = v2(size_mm, size_mm)
        self._pending.append(lb)

    def label_mm(self, name: str, x_mm: float, y_mm: float, angle_deg: float = 0.0, size_mm: float = 1.27) -> None:
        self.label(name, v2(x_mm, y_mm), angle_deg=angle_deg, size_mm=size_mm)

    def text(
        self,
        content: str,
        x_mm: float,
        y_mm: float,
        size_mm: float = 1.6,
        bold: bool = False,
        align: str = "left",
    ) -> None:
        t = SchematicText()
        t.value = content
        t.position = v2(x_mm, y_mm)
        t.text.attributes.size = v2(size_mm, size_mm)
        t.text.attributes.bold = bold
        ha = {
            "left": HorizontalAlignment.HA_LEFT,
            "center": HorizontalAlignment.HA_CENTER,
            "right": HorizontalAlignment.HA_RIGHT,
        }[align]
        t.text.attributes.horizontal_alignment = ha
        self._pending.append(t)

    def section_box(
        self,
        x1_mm: float,
        y1_mm: float,
        x2_mm: float,
        y2_mm: float,
        title: str = "",
        rgb: Tuple[float, float, float] = (0.24, 0.43, 0.62),
    ) -> None:
        rect = Rectangle.from_coords(v2(x1_mm, y1_mm), v2(x2_mm, y2_mm))
        rect.attributes.stroke.width = from_mm(0.22)
        rect.attributes.stroke.style = StrokeLineStyle.SLS_DASH
        rect.attributes.stroke.color.red = rgb[0]
        rect.attributes.stroke.color.green = rgb[1]
        rect.attributes.stroke.color.blue = rgb[2]
        rect.attributes.stroke.color.alpha = 0.85
        rect.attributes.fill.filled = False
        sgs = SchematicGraphicShape()
        sgs.shape = rect
        self._pending.append(sgs)
        if title:
            self.text(title, x1_mm + 1.5, y1_mm + 2.4, size_mm=1.35, bold=True, align="left")

    def finish(self) -> None:
        if self._pending:
            self.sch.create_items(self._pending)
            self._pending.clear()
        self.sch.save()


# ---------------------------------------------------------------------------
# 5. High-Level `KipyBoard` Helper (`update_board_from_schematic` + Routing)
# ---------------------------------------------------------------------------


class KipyBoard:
    """Ergonomic PCB builder over `kipy` with `AMM_UUID` sync and dual-sided `Reference`s."""

    def __init__(self, kicad: KiCad, sch, board) -> None:
        self.kicad = kicad
        self.sch = sch
        self.board = board
        self.fps: Dict[str, FootprintInstance] = {}
        self.pads: Dict[Tuple[str, str], Pad] = {}
        self.nets: Dict[str, object] = {}
        self._dirty_fps: List[FootprintInstance] = []
        self._pending_items: List = []

    def sync_from_schematic(self) -> None:
        fwd = ForwardAnnotationSettings()
        fwd.match_mode = AnnotationMatchMode.AMM_UUID
        fwd.delete_extra_footprints = True
        fwd.update_footprints = True
        fwd.update_fields = True
        res = self.kicad.update_board_from_schematic(fwd, board=self.board.document, schematic=self.sch.document)
        if res.error_count > 0:
            raise RuntimeError(f"update_board_from_schematic failed ({res.error_count} errors):\n{res.report}")
        self.fps = {fp.reference_field.text.value: fp for fp in self.board.get_footprints()}
        self.nets = {n.name: n for n in self.board.get_nets()}

    def place_mechanical(
        self,
        lib_fp: str,
        ref: str,
        x_mm: float,
        y_mm: float,
        angle_deg: float = 0.0,
    ) -> FootprintInstance:
        fp = self.board.place_footprint_from_library(
            lib_fp, position=v2(x_mm, y_mm), orientation=Angle.from_degrees(angle_deg)
        )
        fp.reference_field.text.value = ref
        fp.reference_field.visible = False
        fp.value_field.visible = False
        self.board.update_items([fp])
        return fp

    def place_fp(
        self,
        ref: str,
        x_mm: float,
        y_mm: float,
        angle_deg: float = 0.0,
        ref_dx: float = 0.0,
        ref_dy: float = -2.2,
        ref_size_mm: float = 1.15,
        hide_ref: bool = False,
    ) -> None:
        if ref not in self.fps:
            raise KeyError(f"Footprint {ref!r} not found on synced board (present: {sorted(self.fps)})")
        fp = self.fps[ref]
        fp.position = v2(x_mm, y_mm)
        fp.orientation = Angle.from_degrees(angle_deg)

        fp.reference_field.visible = not hide_ref
        fp.reference_field.layer = BoardLayer.BL_F_Fab
        fp.reference_field.text.position = v2(x_mm + ref_dx, y_mm + ref_dy)
        fp.reference_field.text.attributes.angle = 0.0
        fp.reference_field.text.attributes.size = v2(ref_size_mm, ref_size_mm)
        fp.reference_field.text.attributes.stroke_width = from_mm(0.16)

        # Assembly drawings show ONLY short Reference designators (never Value/nomenclature)
        fp.value_field.visible = False
        self._dirty_fps.append(fp)

        # Add mirrored Reference on B.Fab so *-bottom-mirrored.svg shows readable References!
        if not hide_ref:
            bt = BoardText()
            bt.layer = BoardLayer.BL_B_Fab
            bt.value = ref
            bt.position = v2(x_mm + ref_dx, y_mm + ref_dy)
            bt.attributes.mirrored = True
            bt.attributes.size = v2(ref_size_mm, ref_size_mm)
            bt.attributes.stroke_width = from_mm(0.16)
            bt.attributes.horizontal_alignment = HorizontalAlignment.HA_CENTER
            bt.attributes.vertical_alignment = VerticalAlignment.VA_CENTER
            self._pending_items.append(bt)

    def commit_placements(self) -> None:
        if self._dirty_fps:
            self.board.update_items(self._dirty_fps)
            self._dirty_fps.clear()
        self.fps = {fp.reference_field.text.value: fp for fp in self.board.get_footprints()}
        self.pads.clear()
        for ref, fp in self.fps.items():
            for p in fp.definition.pads:
                self.pads[(ref, p.number)] = p
        self.nets = {n.name: n for n in self.board.get_nets()}

    def pad(self, ref: str, num: str) -> Pad:
        return self.pads[(ref, str(num))]

    def pad_xy_mm(self, ref: str, num: str) -> Tuple[float, float]:
        p = self.pad(ref, num)
        return (round(p.position.x / 1e6, 4), round(p.position.y / 1e6, 4))

    def edge_rect(self, x1_mm: float, y1_mm: float, x2_mm: float, y2_mm: float, width_mm: float = 0.15) -> None:
        r = BoardRectangle()
        r.layer = BoardLayer.BL_Edge_Cuts
        r.top_left = v2(x1_mm, y1_mm)
        r.bottom_right = v2(x2_mm, y2_mm)
        r.attributes.stroke.width = from_mm(width_mm)
        r.attributes.fill.filled = False
        self._pending_items.append(r)

    def line(
        self,
        x1_mm: float,
        y1_mm: float,
        x2_mm: float,
        y2_mm: float,
        layer: BoardLayer.ValueType,
        width_mm: float = 0.15,
    ) -> None:
        seg = BoardSegment()
        seg.layer = layer
        seg.start = v2(x1_mm, y1_mm)
        seg.end = v2(x2_mm, y2_mm)
        seg.attributes.stroke.width = from_mm(width_mm)
        self._pending_items.append(seg)

    def rect(
        self,
        x1_mm: float,
        y1_mm: float,
        x2_mm: float,
        y2_mm: float,
        layer: BoardLayer.ValueType,
        width_mm: float = 0.15,
        filled: bool = False,
    ) -> None:
        r = BoardRectangle()
        r.layer = layer
        r.top_left = v2(x1_mm, y1_mm)
        r.bottom_right = v2(x2_mm, y2_mm)
        r.attributes.stroke.width = from_mm(width_mm)
        r.attributes.fill.filled = filled
        self._pending_items.append(r)

    def circle(
        self,
        cx_mm: float,
        cy_mm: float,
        r_mm: float,
        layer: BoardLayer.ValueType,
        width_mm: float = 0.12,
        filled: bool = False,
    ) -> None:
        c = BoardCircle()
        c.layer = layer
        c.center = v2(cx_mm, cy_mm)
        c.radius_point = v2(cx_mm + r_mm, cy_mm)
        c.attributes.stroke.width = from_mm(width_mm)
        c.attributes.fill.filled = filled
        self._pending_items.append(c)

    def text(
        self,
        val: str,
        x_mm: float,
        y_mm: float,
        layer: BoardLayer.ValueType = BoardLayer.BL_F_SilkS,
        size_mm: float = 1.2,
        thickness_mm: float = 0.16,
        mirrored: bool = False,
        angle_deg: float = 0.0,
        align: str = "center",
    ) -> None:
        bt = BoardText()
        bt.layer = layer
        bt.value = val
        bt.position = v2(x_mm, y_mm)
        bt.attributes.mirrored = mirrored
        bt.attributes.angle = angle_deg
        bt.attributes.size = v2(size_mm, size_mm)
        bt.attributes.stroke_width = from_mm(thickness_mm)
        bt.attributes.horizontal_alignment = {
            "left": HorizontalAlignment.HA_LEFT,
            "center": HorizontalAlignment.HA_CENTER,
            "right": HorizontalAlignment.HA_RIGHT,
        }[align]
        bt.attributes.vertical_alignment = VerticalAlignment.VA_CENTER
        self._pending_items.append(bt)

    def add_pcb_grid_rulers(
        self,
        x1_mm: float,
        y1_mm: float,
        x2_mm: float,
        y2_mm: float,
        step_mm: float = 10.0,
        ruler_offset_mm: float = 4.2,
        silk_grid_labels: bool = False,
    ) -> None:
        """Add outer mm coordinate rulers on F.Fab/B.Fab + inner 3D silkscreen millimeter ticks/labels."""
        w_mm = round(x2_mm - x1_mm, 2)
        h_mm = round(y2_mm - y1_mm, 2)
        pad_pts = [
            (p.position.x / 1e6, p.position.y / 1e6)
            for fp in self.fps.values()
            for p in fp.definition.pads
        ]
        fp_pts = [(fp.position.x / 1e6, fp.position.y / 1e6) for fp in self.fps.values()]

        def _clear_of_pads(px: float, py: float, min_d: float = 3.6) -> bool:
            return all(math.hypot(px - qx, py - qy) >= min_d for qx, qy in pad_pts)

        # Place outer tick marks right adjacent to the outer ruler numbers so overhanging connectors stay clear
        yt_out0 = y1_mm - max(1.0, ruler_offset_mm - 2.6)
        yt_out1 = y1_mm - max(2.2, ruler_offset_mm - 1.3)
        xl_out0 = x1_mm - max(1.0, ruler_offset_mm - 1.8)
        xl_out1 = x1_mm - max(2.2, ruler_offset_mm - 0.5)
        xr_out0 = x2_mm + max(1.0, ruler_offset_mm - 1.8)
        xr_out1 = x2_mm + max(2.2, ruler_offset_mm - 0.5)

        dx = 0.0
        while dx <= w_mm + 1e-3:
            wx = x1_mm + dx
            lbl = f"{int(round(dx))}"
            self.line(wx, yt_out0, wx, yt_out1, BoardLayer.BL_F_Fab, 0.15)
            self.line(wx, yt_out0, wx, yt_out1, BoardLayer.BL_B_Fab, 0.15)
            self.text(lbl, wx, y1_mm - ruler_offset_mm, BoardLayer.BL_F_Fab, size_mm=1.15, thickness_mm=0.16)
            self.text(lbl, wx, y1_mm - ruler_offset_mm, BoardLayer.BL_B_Fab, size_mm=1.15, thickness_mm=0.16, mirrored=True)
            # Inner 3D silkscreen ticks + 20 mm coordinate labels (safely >=0.95 mm inside Edge.Cuts)
            if 4.0 <= dx <= w_mm - 4.0:
                if _clear_of_pads(wx, y1_mm + 1.4):
                    self.line(wx, y1_mm + 0.95, wx, y1_mm + 1.85, BoardLayer.BL_F_SilkS, 0.14)
                if _clear_of_pads(wx, y2_mm - 1.4):
                    self.line(wx, y2_mm - 0.95, wx, y2_mm - 1.85, BoardLayer.BL_F_SilkS, 0.14)
                if silk_grid_labels and (int(round(dx)) % 20 == 0) and 15.0 <= dx <= w_mm - 15.0:
                    if _clear_of_pads(wx, y1_mm + 2.7, min_d=5.5):
                        self.text(lbl, wx, y1_mm + 2.7, BoardLayer.BL_F_SilkS, size_mm=0.85, thickness_mm=0.14)
            dx += step_mm

        dy = 0.0
        while dy <= h_mm + 1e-3:
            wy = y1_mm + dy
            lbl = f"{int(round(dy))}"
            self.line(xl_out0, wy, xl_out1, wy, BoardLayer.BL_F_Fab, 0.15)
            self.line(xr_out0, wy, xr_out1, wy, BoardLayer.BL_B_Fab, 0.15)
            self.text(lbl, x1_mm - ruler_offset_mm - 1.2, wy, BoardLayer.BL_F_Fab, size_mm=1.15, thickness_mm=0.16)
            self.text(lbl, x2_mm + ruler_offset_mm + 1.2, wy, BoardLayer.BL_B_Fab, size_mm=1.15, thickness_mm=0.16, mirrored=True)
            if 4.0 <= dy <= h_mm - 4.0:
                if _clear_of_pads(x1_mm + 1.7, wy):
                    self.line(x1_mm + 1.2, wy, x1_mm + 2.3, wy, BoardLayer.BL_F_SilkS, 0.15)
                if _clear_of_pads(x2_mm - 1.7, wy):
                    self.line(x2_mm - 1.2, wy, x2_mm - 2.3, wy, BoardLayer.BL_F_SilkS, 0.15)
                if silk_grid_labels and (int(round(dy)) % 20 == 0) and 15.0 <= dy <= h_mm - 15.0:
                    if _clear_of_pads(x1_mm + 3.8, wy, min_d=5.8):
                        self.text(lbl, x1_mm + 3.8, wy, BoardLayer.BL_F_SilkS, size_mm=0.95, thickness_mm=0.15)
            dy += step_mm

        # Subtle 20 mm interior silkscreen fiducial `+` grid crosses for 3D render spatial reference
        if silk_grid_labels:
            gx = 20.0
            while gx <= w_mm - 20.0 + 1e-3:
                gy = 20.0
                while gy <= h_mm - 20.0 + 1e-3:
                    wx, wy = x1_mm + gx, y1_mm + gy
                    if _clear_of_pads(wx, wy, min_d=6.2) and all(math.hypot(wx - fx, wy - fy) >= 11.5 for fx, fy in fp_pts):
                        self.line(wx - 0.75, wy, wx + 0.75, wy, BoardLayer.BL_F_SilkS, 0.13)
                        self.line(wx, wy - 0.75, wx, wy + 0.75, BoardLayer.BL_F_SilkS, 0.13)
                    gy += 20.0
                gx += 20.0

    def track(
        self,
        p1: Vector2,
        p2: Vector2,
        net_name: str,
        layer: BoardLayer.ValueType = BoardLayer.BL_F_Cu,
        width_mm: float = 0.45,
    ) -> None:
        if p1.x == p2.x and p1.y == p2.y:
            return
        t = Track()
        t.layer = layer
        t.start = p1
        t.end = p2
        t.width = from_mm(width_mm)
        if net_name:
            t.net = self.nets[net_name]
        self._pending_items.append(t)

    def track_mm(
        self,
        pts_mm: Sequence[Tuple[float, float]],
        net_name: str,
        layer: BoardLayer.ValueType = BoardLayer.BL_F_Cu,
        width_mm: float = 0.45,
    ) -> None:
        pts = [v2(x, y) for x, y in pts_mm]
        for i in range(len(pts) - 1):
            self.track(pts[i], pts[i + 1], net_name, layer=layer, width_mm=width_mm)

    def connect_pads_ortho(
        self,
        ref1: str,
        pin1: str,
        ref2: str,
        pin2: str,
        layer: BoardLayer.ValueType = BoardLayer.BL_F_Cu,
        width_mm: float = 0.45,
        hv_first: bool = True,
        mid_x_mm: Optional[float] = None,
        mid_y_mm: Optional[float] = None,
    ) -> None:
        pad1 = self.pad(ref1, pin1)
        pad2 = self.pad(ref2, pin2)
        net_name = pad1.net.name
        p1, p2 = pad1.position, pad2.position
        if mid_x_mm is not None:
            mx = from_mm(mid_x_mm)
            pts = [p1, Vector2.from_xy(mx, p1.y), Vector2.from_xy(mx, p2.y), p2]
        elif mid_y_mm is not None:
            my = from_mm(mid_y_mm)
            pts = [p1, Vector2.from_xy(p1.x, my), Vector2.from_xy(p2.x, my), p2]
        elif p1.x == p2.x or p1.y == p2.y:
            pts = [p1, p2]
        else:
            mid = Vector2.from_xy(p2.x, p1.y) if hv_first else Vector2.from_xy(p1.x, p2.y)
            pts = [p1, mid, p2]
        for i in range(len(pts) - 1):
            self.track(pts[i], pts[i + 1], net_name, layer=layer, width_mm=width_mm)

    def via(
        self,
        x_mm: float,
        y_mm: float,
        net_name: str,
        dia_mm: float = 0.85,
        drill_mm: float = 0.42,
    ) -> None:
        v = Via()
        v.position = v2(x_mm, y_mm)
        v.diameter = from_mm(dia_mm)
        v.drill_diameter = from_mm(drill_mm)
        if net_name:
            v.net = self.nets[net_name]
        self._pending_items.append(v)

    def gnd_zone(
        self,
        x1_mm: float,
        y1_mm: float,
        x2_mm: float,
        y2_mm: float,
        net_name: str = "GND",
        layers: Sequence[BoardLayer.ValueType] = (BoardLayer.BL_F_Cu, BoardLayer.BL_B_Cu),
        clearance_mm: float = 0.35,
        min_thick_mm: float = 0.22,
    ) -> None:
        z = Zone()
        z.layers = list(layers)
        z.net = self.nets[net_name]
        z.clearance = from_mm(clearance_mm)
        z.min_thickness = from_mm(min_thick_mm)
        pl = PolyLine()
        pl.closed = True
        for px, py in ((x1_mm, y1_mm), (x2_mm, y1_mm), (x2_mm, y2_mm), (x1_mm, y2_mm)):
            nd = PolyLineNode()
            nd.point = v2(px, py)
            pl.append(nd)
        pwh = PolygonWithHoles()
        pwh.outline = pl
        z.outline = pwh
        self._pending_items.append(z)

    def finish(self) -> None:
        if self._pending_items:
            self.board.create_items(self._pending_items)
            self._pending_items.clear()
        zones = self.board.get_items([KiCadObjectType.KOT_PCB_ZONE])
        if zones:
            self.board.refill_zones()
        self.board.save()


# ---------------------------------------------------------------------------
# 6. Strict Verification (`0 ERC`, `0 DRC`, `0 --schematic-parity`, `0 off-grid vias`)
# ---------------------------------------------------------------------------


def verify_erc_and_drc(
    sch_path: pathlib.Path,
    pcb_path: pathlib.Path,
    fr4_grid_origin_mm: Optional[Tuple[float, float]] = None,
    fr4_pitch_mm: float = 2.54,
) -> None:
    """Assert 0 ERC violations, 0 DRC violations (with --schematic-parity), and 0 off-grid vias."""
    with tempfile.TemporaryDirectory() as td:
        erc_rpt = pathlib.Path(td) / "erc.rpt"
        p_erc = subprocess.run(
            [str(KICAD_CLI), "sch", "erc", "--exit-code-violations", "-o", str(erc_rpt), str(sch_path)],
            capture_output=True,
            text=True,
        )
        erc_txt = erc_rpt.read_text(encoding="utf-8") if erc_rpt.exists() else ""
        if p_erc.returncode != 0:
            raise RuntimeError(f"ERC FAILED for {sch_path.name}:\n{p_erc.stdout}\n{p_erc.stderr}\n{erc_txt}")

        drc_rpt = pathlib.Path(td) / "drc.rpt"
        p_drc = subprocess.run(
            [
                str(KICAD_CLI),
                "pcb",
                "drc",
                "--refill-zones",
                "--schematic-parity",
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

    if fr4_grid_origin_mm is not None:
        ox, oy = fr4_grid_origin_mm
        pcb_txt = pcb_path.read_text(encoding="utf-8")
        for m in re.finditer(r"\(via\s+.*?\(at\s+([-0-9.]+)\s+([-0-9.]+)\)", pcb_txt, flags=re.DOTALL):
            vx, vy = float(m.group(1)), float(m.group(2))
            rx = abs(((vx - ox) / fr4_pitch_mm) - round((vx - ox) / fr4_pitch_mm))
            ry = abs(((vy - oy) / fr4_pitch_mm) - round((vy - oy) / fr4_pitch_mm))
            if rx > 1e-3 or ry > 1e-3:
                raise RuntimeError(f"Off-grid via at ({vx}, {vy}) relative to origin ({ox}, {oy})")


# ---------------------------------------------------------------------------
# 7. `#FAF9F5` Palette SVG/PDF Normalization (`docs/kicad11/`) + 300-DPI PNG + 3D Render (`img/`)
# ---------------------------------------------------------------------------


BOARD_COLOR_MAP = {
    "#FFFFFF": "#FAF9F5",  # drill hole fill -> warm paper background
    "#B4DBD2": "#B8C4D0",  # Eco1.User empty matrix holes -> soft slate gray
    "#C83434": "#B45D47",  # F.Cu -> muted terracotta copper
    "#4D7FC4": "#3D6E9E",  # B.Cu -> steel blue bottom copper
    "#D864FF": "#334155",  # F.Mask -> dark slate exposed pads
    "#02FFEE": "#334155",  # B.Mask -> dark slate exposed pads
    "#AFAFAF": "#334155",  # F.Fab -> crisp dark slate outlines & References
    "#585D84": "#334155",  # B.Fab -> crisp dark slate mirrored outlines & References
    "#F2EDA1": "#1E293B",  # F.SilkS -> deep charcoal coordinate rulers
    "#E8B2A7": "#1E293B",  # B.SilkS -> deep charcoal mirrored rulers
    "#D0D2CD": "#1E293B",  # Edge.Cuts -> deep charcoal board outline
}


def _parse_svg_len_px(val: str) -> float:
    s = val.strip().lower()
    if s.endswith("mm"):
        return float(s[:-2]) * PX_PER_MM_96DPI
    if s.endswith("cm"):
        return float(s[:-2]) * 10.0 * PX_PER_MM_96DPI
    if s.endswith("in"):
        return float(s[:-2]) * 96.0
    if s.endswith("pt"):
        return float(s[:-2]) * (96.0 / 72.0)
    if s.endswith("px"):
        return float(s[:-2])
    return float(s)


def _inkscape_bbox_svg_coords(svg_path: pathlib.Path) -> Tuple[float, float, float, float]:
    """Return `(x, y, w, h)` in the SVG's internal `viewBox` coordinate system (works with `--mirror`!)."""
    tree = ET.parse(svg_path)
    root = tree.getroot()
    vb_str = root.attrib.get("viewBox", "")
    w_attr = root.attrib.get("width", "")
    h_attr = root.attrib.get("height", "")

    proc = run_cmd(["inkscape", "--query-x", "--query-y", "--query-width", "--query-height", str(svg_path)])
    vals = [float(line.strip()) for line in proc.stdout.strip().splitlines() if line.strip()]
    px, py, pw, ph = vals[:4]

    if vb_str and w_attr and h_attr:
        vx0, vy0, vw0, vh0 = [float(t) for t in vb_str.replace(",", " ").split()[:4]]
        w_px = _parse_svg_len_px(w_attr)
        h_px = _parse_svg_len_px(h_attr)
        sx = vw0 / w_px if w_px else (1.0 / PX_PER_MM_96DPI)
        sy = vh0 / h_px if h_px else (1.0 / PX_PER_MM_96DPI)
        return (vx0 + px * sx, vy0 + py * sy, pw * sx, ph * sy)

    return (px / PX_PER_MM_96DPI, py / PX_PER_MM_96DPI, pw / PX_PER_MM_96DPI, ph / PX_PER_MM_96DPI)


def normalize_svg(
    svg_path: pathlib.Path,
    target_width_px: int,
    is_board: bool,
    pad_mm: float = 3.5,
    crop_box_mm: Optional[Tuple[float, float, float, float]] = None,
) -> None:
    """Normalize KiCad 11 SVG to `width=target_width_px`, `#FAF9F5` warm background, and calm palette."""
    if crop_box_mm is not None:
        x0, y0, x1, y1 = crop_box_mm
        vx, vy, vw, vh = x0 - pad_mm, y0 - pad_mm, (x1 - x0) + 2 * pad_mm, (y1 - y0) + 2 * pad_mm
    else:
        qx, qy, qw, qh = _inkscape_bbox_svg_coords(svg_path)
        vx, vy, vw, vh = qx - pad_mm, qy - pad_mm, qw + 2 * pad_mm, qh + 2 * pad_mm

    ET.register_namespace("", "http://www.w3.org/2000/svg")
    ET.register_namespace("xlink", "http://www.w3.org/1999/xlink")
    tree = ET.parse(svg_path)
    root = tree.getroot()
    ns_svg = "{http://www.w3.org/2000/svg}"

    target_h = max(1, int(round(target_width_px * vh / vw)))
    root.set("width", str(target_width_px))
    root.set("height", str(target_h))
    root.set("viewBox", f"{vx:.4f} {vy:.4f} {vw:.4f} {vh:.4f}")

    # Fix SVG layer z-order on boards:
    # 1) Eco1.User (`#B4DBD2` empty matrix holes) -> bottom (under copper & pads)
    # 2) Drill holes (`#FFFFFF`) -> right after F.Mask/B.Mask (`#D864FF`/`#02FFEE`) so annular rings show crisp holes!
    if is_board:
        children = list(root)
        eco_groups = [
            ch for ch in children
            if ch.tag == f"{ns_svg}g" and "#B4DBD2" in (ch.attrib.get("style", "").upper())
        ]
        if eco_groups:
            insert_idx = 0
            for i, ch in enumerate(children):
                if ch.tag in (f"{ns_svg}title", f"{ns_svg}desc"):
                    insert_idx = i + 1
            for eg in eco_groups:
                root.remove(eg)
            for offset, eg in enumerate(eco_groups):
                root.insert(insert_idx + offset, eg)

        children = list(root)
        drill_groups = [
            ch for ch in children
            if ch.tag == f"{ns_svg}g" and "FILL:#FFFFFF" in (ch.attrib.get("style", "").upper().replace(" ", ""))
        ]
        mask_indices = [
            i for i, ch in enumerate(children)
            if ch.tag == f"{ns_svg}g" and any(hx in ch.attrib.get("style", "").upper() for hx in ("#D864FF", "#02FFEE"))
        ]
        if drill_groups and mask_indices:
            for dg in drill_groups:
                root.remove(dg)
            children_after = list(root)
            last_mask_idx = max(
                i for i, ch in enumerate(children_after)
                if ch.tag == f"{ns_svg}g" and any(hx in ch.attrib.get("style", "").upper() for hx in ("#D864FF", "#02FFEE"))
            )
            for offset, dg in enumerate(drill_groups):
                root.insert(last_mask_idx + 1 + offset, dg)

    # Soften solid GND copper zone pours (fill-rule:evenodd with large polygon path) so routed F.Cu/B.Cu
    # traces, pads, and dark-slate References stand out clearly against warm #FAF9F5 paper
    if is_board:
        for pel in root.iter(f"{ns_svg}path"):
            st = pel.attrib.get("style", "")
            d_str = pel.attrib.get("d", "")
            if len(d_str) > 2500 and "fill-rule:evenodd" in st.replace(" ", "").lower():
                pel.set("style", re.sub(r"fill-opacity\s*:\s*1(\.0+)?", "fill-opacity:0.1600", st, flags=re.IGNORECASE))

    # Insert warm paper `#FAF9F5` background rectangle as first visual element
    insert_bg_at = 0
    for i, ch in enumerate(list(root)):
        if ch.tag in (f"{ns_svg}title", f"{ns_svg}desc"):
            insert_bg_at = i + 1
    bg_rect = ET.Element(
        f"{ns_svg}rect",
        {
            "x": f"{vx - 2.0:.4f}",
            "y": f"{vy - 2.0:.4f}",
            "width": f"{vw + 4.0:.4f}",
            "height": f"{vh + 4.0:.4f}",
            "fill": "#FAF9F5",
        },
    )
    root.insert(insert_bg_at, bg_rect)

    xml_str = ET.tostring(root, encoding="unicode")
    if is_board:
        for src_hex, dst_hex in BOARD_COLOR_MAP.items():
            xml_str = re.sub(re.escape(src_hex), dst_hex, xml_str, flags=re.IGNORECASE)

    svg_path.write_text('<?xml version="1.0" encoding="UTF-8"?>\n' + xml_str + "\n", encoding="utf-8")


def svg_to_png(svg_path: pathlib.Path, out_png: pathlib.Path, width_px: int = 2400) -> None:
    out_png.parent.mkdir(parents=True, exist_ok=True)
    run_cmd(
        [
            "inkscape",
            str(svg_path),
            "--export-type=png",
            f"--export-width={width_px}",
            "--export-background=#FAF9F5",
            "--export-background-opacity=1.0",
            f"--export-filename={out_png}",
        ]
    )


def render_pcb_3d_png(
    pcb_path: pathlib.Path,
    out_png: pathlib.Path,
    width: int = 2400,
    height: int = 1800,
    rotate: str = "-32,0,24",
    zoom: float = 1.0,
    pivot: Optional[str] = None,
    floor: bool = True,
    pad_px: int = 36,
) -> None:
    """Raytrace 3D PCB via `kicad11-cli pcb render --quality high` and composite onto `#FAF9F5`."""
    out_png.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as td:
        raw_png = pathlib.Path(td) / "raw3d.png"
        cmd = [
            str(KICAD_CLI),
            "pcb",
            "render",
            "--quality",
            "high",
            "--preset",
            "follow_pcb_editor",
            "--background",
            "transparent",
            "--perspective",
            "--rotate",
            rotate,
            "-w",
            str(width),
            "-h",
            str(height),
            "--zoom",
            f"{zoom:g}",
        ]
        if pivot:
            cmd += ["--pivot", pivot]
        if floor:
            cmd.append("--floor")
        cmd += ["-o", str(raw_png), str(pcb_path)]
        run_cmd(cmd)

        # Use system `/usr/bin/python3` (which has Pillow) to trim transparent margin & composite on #FAF9F5
        crop_code = (
            "import sys; from PIL import Image; "
            "im = Image.open(sys.argv[1]).convert('RGBA'); "
            "bb = im.getchannel('A').getbbox(); "
            "im = im.crop(bb) if bb else im; "
            f"p = {pad_px}; "
            "cv = Image.new('RGBA', (im.width + 2*p, im.height + 2*p), (250, 249, 245, 255)); "
            "cv.alpha_composite(im, (p, p)); "
            "cv.convert('RGB').save(sys.argv[2], dpi=(300, 300))"
        )
        run_cmd([str(SYS_PYTHON), "-c", crop_code, str(raw_png), str(out_png)])


def export_project_outputs(
    sch_path: pathlib.Path,
    pcb_path: pathlib.Path,
    docs_base: str,
    sch_png_path: pathlib.Path,
    board_png_specs: Sequence[Tuple[pathlib.Path, Optional[Tuple[float, float, float, float]]]],
    render_3d_specs: Sequence[Dict],
) -> None:
    """Export 1-to-1 `docs/kicad11/<docs_base>-*` SVG/PDFs AND `img/*` 300-DPI PNG + 3D views."""
    DOCS_KICAD11.mkdir(parents=True, exist_ok=True)

    # 1) Schematic -> docs/kicad11/<docs_base>-schematic.svg (width=1300) + .pdf + img/<sch>.png
    with tempfile.TemporaryDirectory() as td:
        td_p = pathlib.Path(td)
        run_cmd([str(KICAD_CLI), "sch", "export", "svg", "--exclude-drawing-sheet", "--no-background-color", "-o", str(td_p), str(sch_path)])
        exported_sch_svg = sorted(td_p.glob("*.svg"))[0]
        dst_sch_svg = DOCS_KICAD11 / f"{docs_base}-schematic.svg"
        dst_sch_svg.write_text(exported_sch_svg.read_text(encoding="utf-8"), encoding="utf-8")
        normalize_svg(dst_sch_svg, target_width_px=1300, is_board=False, pad_mm=4.0)

    dst_sch_pdf = DOCS_KICAD11 / f"{docs_base}-schematic.pdf"
    run_cmd([str(KICAD_CLI), "sch", "export", "pdf", "-o", str(dst_sch_pdf), str(sch_path)])
    svg_to_png(dst_sch_svg, sch_png_path, width_px=2600)

    # 2) Board Top -> docs/kicad11/<docs_base>-top.svg (width=1000)
    dst_top_svg = DOCS_KICAD11 / f"{docs_base}-top.svg"
    run_cmd(
        [
            str(KICAD_CLI),
            "pcb",
            "export",
            "svg",
            "--mode-single",
            "--page-size-mode",
            "1",
            "--exclude-drawing-sheet",
            "--check-zones",
            "-l",
            "Eco1.User,B.Cu,F.Cu,F.Mask,F.SilkS,F.Fab,Edge.Cuts",
            "-o",
            str(dst_top_svg),
            str(pcb_path),
        ]
    )
    normalize_svg(dst_top_svg, target_width_px=1000, is_board=True, pad_mm=3.5)

    # 3) Board Bottom (Mirrored) -> docs/kicad11/<docs_base>-bottom-mirrored.svg (width=1000)
    dst_bot_svg = DOCS_KICAD11 / f"{docs_base}-bottom-mirrored.svg"
    run_cmd(
        [
            str(KICAD_CLI),
            "pcb",
            "export",
            "svg",
            "--mode-single",
            "--mirror",
            "--page-size-mode",
            "1",
            "--exclude-drawing-sheet",
            "--check-zones",
            "-l",
            "Eco1.User,B.Cu,B.Mask,B.SilkS,B.Fab,Edge.Cuts",
            "-o",
            str(dst_bot_svg),
            str(pcb_path),
        ]
    )
    normalize_svg(dst_bot_svg, target_width_px=1000, is_board=True, pad_mm=3.5)

    # 4) DOU 2D assembly PNG(s) in `img/` (supports full board or per-node crop box for Parts 4 & 5!)
    for out_png, crop_mm in board_png_specs:
        if crop_mm is None:
            svg_to_png(dst_top_svg, out_png, width_px=2200)
        else:
            with tempfile.TemporaryDirectory() as td:
                crop_svg = pathlib.Path(td) / "crop.svg"
                run_cmd(
                    [
                        str(KICAD_CLI),
                        "pcb",
                        "export",
                        "svg",
                        "--mode-single",
                        "--page-size-mode",
                        "1",
                        "--exclude-drawing-sheet",
                        "--check-zones",
                        "-l",
                        "Eco1.User,B.Cu,F.Cu,F.Mask,F.SilkS,F.Fab,Edge.Cuts",
                        "-o",
                        str(crop_svg),
                        str(pcb_path),
                    ]
                )
                normalize_svg(crop_svg, target_width_px=1000, is_board=True, pad_mm=3.5, crop_box_mm=crop_mm)
                svg_to_png(crop_svg, out_png, width_px=2200)

    # 5) Raytraced 3D perspective PNG(s) in `img/`
    for spec in render_3d_specs:
        render_pcb_3d_png(
            pcb_path=pcb_path,
            out_png=spec["out_png"],
            width=spec.get("width", 2400),
            height=spec.get("height", 1800),
            rotate=spec.get("rotate", "-32,0,24"),
            zoom=spec.get("zoom", 1.0),
            pivot=spec.get("pivot"),
            floor=spec.get("floor", True),
        )


def verify_repo_strict() -> None:
    """End-to-end 1-to-1 parity, ERC/DRC/off-grid-via, SVG spec, and Markdown link verifier."""
    rc_projects = [
        ("part1-lab1", "part1-lab1-static", [(30.0, 20.0)]),
        ("part1-lab2", "part1-lab2-tuned", [(30.0, 20.0)]),
        ("part2-lab1", "part2-lab1-beacon", [(30.0, 20.0)]),
        ("part2-lab2", "part2-lab2-adc-agc", [(30.0, 20.0)]),
        ("part3-lab1", "part3-lab1-het", [(30.0, 20.0)]),
        ("part3-lab2", "part3-lab2-iq-sdr", [(30.0, 20.0)]),
        ("part4-nodes", "part4-nodes-lora", [(28.0, 20.0), (170.0, 20.0)]),
        ("part5-crypto-nodes", "part5-crypto-nodes", [(28.0, 20.0), (170.0, 20.0)]),
    ]
    pynq_projects = [
        ("p1-xadc", "pynq-sdr-p1-xadc", [(35.79, 43.41)]),
        ("p1-ad9226", "pynq-sdr-p1-ad9226", [(36.90, 38.25)]),
        ("p2-vna-tx", "pynq-sdr-p2-vna-tx", [(32.93, 33.17)]),
        ("p2-uhf-4ghz", "pynq-sdr-p2-uhf-4ghz", [(32.93, 33.17)]),
        ("p3-hetero-sync", "pynq-sdr-p3-hetero-sync", [(35.79, 43.41)]),
    ]

    def _check_series(series_dir: str, proj_dirs: Sequence[str]) -> None:
        sdir = REPO_ROOT / series_dir / "schematics"
        schs = sorted(p.relative_to(sdir).as_posix() for p in sdir.rglob("*.kicad_sch"))
        pcbs = sorted(p.relative_to(sdir).as_posix() for p in sdir.rglob("*.kicad_pcb"))
        pros = sorted(p.relative_to(sdir).as_posix() for p in sdir.rglob("*.kicad_pro"))
        exp_sch = sorted(f"{n}/{n}.kicad_sch" for n in proj_dirs)
        exp_pcb = sorted(f"{n}/{n}.kicad_pcb" for n in proj_dirs)
        exp_pro = sorted(f"{n}/{n}.kicad_pro" for n in proj_dirs)
        if schs != exp_sch or pcbs != exp_pcb or pros != exp_pro:
            raise RuntimeError(f"1-to-1 source mismatch in {series_dir}: sch={schs}, pcb={pcbs}, pro={pros}")

    _check_series("Radio_Circuits", [n for n, _, _ in rc_projects])
    _check_series("PYNQ_SDR", [n for n, _, _ in pynq_projects])

    all_slugs = [slug for _, slug, _ in rc_projects] + [slug for _, slug, _ in pynq_projects]
    exp_docs = sorted(
        f"{slug}{suf}"
        for slug in all_slugs
        for suf in ("-schematic.svg", "-schematic.pdf", "-top.svg", "-bottom-mirrored.svg")
    )
    act_docs = sorted(p.name for p in DOCS_KICAD11.iterdir() if p.is_file())
    if act_docs != exp_docs or len(act_docs) != 52:
        raise RuntimeError(f"docs/kicad11 1-to-1 mismatch ({len(act_docs)} files): {act_docs} != {exp_docs}")

    for fn in act_docs:
        if fn.endswith(".svg"):
            txt = (DOCS_KICAD11 / fn).read_text(encoding="utf-8")
            exp_w = 'width="1300"' if fn.endswith("-schematic.svg") else 'width="1000"'
            if exp_w not in txt[:450] or "#FAF9F5" not in txt:
                raise RuntimeError(f"SVG normalization check failed on {fn} (expected {exp_w} and #FAF9F5)")

    print("[OK] 1-to-1 parity verified: 13 schematics, 13 PCBs, 13 projects, 52 normalized docs/kicad11 files.")

    for name, _, origins in rc_projects:
        sp = REPO_ROOT / "Radio_Circuits/schematics" / name / f"{name}.kicad_sch"
        pp = REPO_ROOT / "Radio_Circuits/schematics" / name / f"{name}.kicad_pcb"
        verify_erc_and_drc(sp, pp)
        pcb_txt = pp.read_text(encoding="utf-8")
        for m in re.finditer(r"\(via\s+.*?\(at\s+([-0-9.]+)\s+([-0-9.]+)\)", pcb_txt, flags=re.DOTALL):
            vx, vy = float(m.group(1)), float(m.group(2))
            ok = False
            for ox, oy in origins:
                rx = abs(((vx - ox) / 2.54) - round((vx - ox) / 2.54))
                ry = abs(((vy - oy) / 2.54) - round((vy - oy) / 2.54))
                if rx <= 1e-3 and ry <= 1e-3:
                    ok = True
                    break
            if not ok:
                raise RuntimeError(f"Off-grid FR4 via in {name} at ({vx}, {vy})")
        print(f"[PASS] Radio_Circuits/{name}: 0 ERC, 0 DRC, 0 unconnected, 0 parity, 0 off-grid vias")

    for name, _, origins in pynq_projects:
        sp = REPO_ROOT / "PYNQ_SDR/schematics" / name / f"{name}.kicad_sch"
        pp = REPO_ROOT / "PYNQ_SDR/schematics" / name / f"{name}.kicad_pcb"
        verify_erc_and_drc(sp, pp)
        pcb_txt = pp.read_text(encoding="utf-8")
        for m in re.finditer(r"\(via\s+.*?\(at\s+([-0-9.]+)\s+([-0-9.]+)\)", pcb_txt, flags=re.DOTALL):
            vx, vy = float(m.group(1)), float(m.group(2))
            ok = False
            for ox, oy in origins:
                rx = abs(((vx - ox) / 2.54) - round((vx - ox) / 2.54))
                ry = abs(((vy - oy) / 2.54) - round((vy - oy) / 2.54))
                if rx <= 1e-3 and ry <= 1e-3:
                    ok = True
                    break
            if not ok:
                raise RuntimeError(f"Off-grid FR4 via in PYNQ_SDR/{name} at ({vx}, {vy})")
        print(f"[PASS] PYNQ_SDR/{name}: 0 ERC, 0 DRC, 0 unconnected, 0 parity, 0 off-grid vias")

    # Verify local links across all Markdown documents (ignoring fenced code blocks)
    fence_re = re.compile(r"```.*?```", flags=re.DOTALL)
    link_re = re.compile(r"!?\[[^\]]*\]\(([^)#?\s]+)(?:#[^)]*)?\)")
    broken: List[str] = []
    for md in sorted(REPO_ROOT.rglob("*.md")):
        if "/.sw/" in md.as_posix():
            continue
        cleaned = fence_re.sub("", md.read_text(encoding="utf-8"))
        for m in link_re.finditer(cleaned):
            url = m.group(1)
            if url.startswith(("http://", "https://", "mailto:")):
                continue
            if not (md.parent / url).resolve().exists():
                broken.append(f"{md.relative_to(REPO_ROOT)} -> {url}")
    if broken:
        raise RuntimeError("Broken Markdown links:\n  " + "\n  ".join(broken))
    print("[OK] All Markdown local links verified (0 broken links).")


if __name__ == "__main__":
    import sys

    if "--verify-repo" in sys.argv:
        verify_repo_strict()

