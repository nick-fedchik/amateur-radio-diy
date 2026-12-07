#!/usr/bin/env python3
"""Reusable KiCad 10 schematic builder & RadioCourse.kicad_sym generator for Parts 2-5."""

import os
import re
import subprocess
import uuid
from pathlib import Path

SCHEM_DIR = Path(__file__).resolve().parent
BASE_DIR = SCHEM_DIR.parent
IMG_DIR = BASE_DIR / "img"
LIBS_DIR = SCHEM_DIR / "libs"


def det_uuid(seed: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"nick-fedchik-radio-circuits-{seed}"))


def make_box_symbol(name: str, ref_prefix: str, w_mm: float, h_mm: float, pins: list[tuple]) -> str:
    """
    pins: list of (num, label, elec_type, side, offset_mm)
      side in {'L', 'R', 'T', 'B'}
      pin_len = 2.54 mm outside the box
    """
    hw = round(w_mm / 2.0, 3)
    hh = round(h_mm / 2.0, 3)
    pin_lines = []
    for num, label, etype, side, off in pins:
        if side == "L":
            px, py, ang = round(-hw - 2.54, 3), round(off, 3), 0
        elif side == "R":
            px, py, ang = round(hw + 2.54, 3), round(off, 3), 180
        elif side == "T":
            px, py, ang = round(off, 3), round(hh + 2.54, 3), 270
        elif side == "B":
            px, py, ang = round(off, 3), round(-hh - 2.54, 3), 90
        else:
            raise ValueError(side)
        pin_lines.append(
            f'\t\t\t(pin {etype} line (at {px} {py} {ang}) (length 2.54)\n'
            f'\t\t\t\t(name "{label}" (effects (font (size 1.27 1.27))))\n'
            f'\t\t\t\t(number "{num}" (effects (font (size 1.27 1.27))))\n'
            f'\t\t\t)'
        )
    pins_str = "\n".join(pin_lines)
    return f"""\t(symbol "{name}"
\t\t(pin_numbers (hide yes))
\t\t(pin_names (offset 1.016))
\t\t(exclude_from_sim no)
\t\t(in_bom yes)
\t\t(on_board yes)
\t\t(property "Reference" "{ref_prefix}" (at 0 {round(hh + 2.54, 3)} 0) (effects (font (size 1.27 1.27))))
\t\t(property "Value" "{name}" (at 0 {round(-hh - 2.54, 3)} 0) (effects (font (size 1.27 1.27))))
\t\t(property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))
\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))
\t\t(symbol "{name}_0_1"
\t\t\t(rectangle (start {-hw} {hh}) (end {hw} {-hh})
\t\t\t\t(stroke (width 0.254) (type default))
\t\t\t\t(fill (type background))
\t\t\t)
\t\t)
\t\t(symbol "{name}_1_1"
{pins_str}
\t\t)
\t\t(embedded_fonts no)
\t)"""


def build_radiocourse_lib():
    symbols = []
    # 1. Preserve PAM8403 exact geometry & pins from Part 1!
    symbols.append(make_box_symbol(
        "PAM8403", "U", 20.32, 17.78,
        [
            ("1", "VDD", "power_in", "L", 5.08),
            ("2", "LIN", "input", "L", 0.0),
            ("3", "GND", "power_in", "L", -5.08),
            ("4", "L+", "output", "R", 2.54),
            ("5", "L-", "output", "R", -2.54),
        ],
    ))

    # 2. Stereo 3.5 mm PCB Jack KLS1-TSJ3.5-006A (XS)
    symbols.append(make_box_symbol(
        "Jack_35mm_TRS", "XS", 15.24, 12.70,
        [
            ("1", "TIP (L)", "passive", "R", 2.54),
            ("2", "RING (R)", "passive", "R", 0.0),
            ("3", "SLEEVE", "passive", "R", -2.54),
        ],
    ))

    # 3. Pico 2 WH — Lab 2.1 Near-Field Beacon
    symbols.append(make_box_symbol(
        "Pico2_WH_Beacon", "U", 27.94, 20.32,
        [
            ("39", "VSYS [39]", "power_in", "L", 5.08),
            ("36", "3V3_OUT [36]", "power_out", "L", 0.0),
            ("38", "GND [38]", "power_in", "L", -5.08),
            ("19", "GP14_RF [19]", "output", "R", 5.08),
            ("4", "GP2_LED [4]", "output", "R", -2.54),
        ],
    ))

    # 4. Pico 2 WH — Lab 2.2 Audio ADC + AGC + PWM + 3-LED Bar
    symbols.append(make_box_symbol(
        "Pico2_WH_DSP", "U", 30.48, 27.94,
        [
            ("39", "VSYS [39]", "power_in", "L", 10.16),
            ("36", "3V3 [36]", "power_out", "L", 5.08),
            ("31", "GP26/ADC0 [31]", "input", "L", -2.54),
            ("33", "AGND [33]", "power_in", "L", -7.62),
            ("38", "GND [38]", "power_in", "L", -10.16),
            ("20", "GP15/PWM [20]", "output", "R", 7.62),
            ("4", "GP2/LED1 [4]", "output", "R", 0.0),
            ("5", "GP3/LED2 [5]", "output", "R", -5.08),
            ("9", "GP6/LED3 [9]", "output", "R", -10.16),
        ],
    ))

    # 5. Si5351A Synthesizer Breakout (Part 3)
    symbols.append(make_box_symbol(
        "Si5351A_Module", "U", 22.86, 20.32,
        [
            ("1", "VIN", "power_in", "L", 5.08),
            ("2", "SCL", "input", "L", 0.0),
            ("3", "SDA", "bidirectional", "L", -2.54),
            ("4", "GND", "power_in", "L", -7.62),
            ("5", "CLK0", "output", "R", 5.08),
            ("6", "CLK1", "output", "R", -2.54),
        ],
    ))

    # 6. Rotary Encoder Module 2.54 mm (Part 3)
    symbols.append(make_box_symbol(
        "Encoder_Module", "S", 20.32, 17.78,
        [
            ("1", "+VCC", "power_in", "L", 5.08),
            ("2", "GND", "power_in", "L", -5.08),
            ("3", "CLK", "output", "R", 5.08),
            ("4", "DT", "output", "R", 0.0),
            ("5", "SW", "output", "R", -5.08),
        ],
    ))

    # 7. CD4066BE Quad Bilateral Switch DIP-14 (Part 3)
    symbols.append(make_box_symbol(
        "CD4066BE_Quad", "U", 27.94, 33.02,
        [
            ("14", "VDD [14]", "power_in", "L", 12.70),
            ("1", "IN_A [1]", "passive", "L", 7.62),
            ("13", "CTL_A [13]", "input", "L", 5.08),
            ("4", "IN_B [4]", "passive", "L", 0.0),
            ("5", "CTL_B [5]", "input", "L", -2.54),
            ("8", "IN_C [8]", "passive", "L", -7.62),
            ("6", "CTL_C [6]", "input", "L", -10.16),
            ("7", "VSS [7]", "power_in", "L", -15.24),
            ("2", "OUT_A [2]", "passive", "R", 7.62),
            ("3", "OUT_B [3]", "passive", "R", 0.0),
            ("9", "OUT_C [9]", "passive", "R", -7.62),
            ("11", "IN_D [11]", "passive", "L", -12.70),
            ("12", "CTL_D [12]", "input", "R", -12.70),
            ("10", "OUT_D [10]", "passive", "R", -10.16),
        ],
    ))

    # 8. MCP602-I/P Dual Op-Amp DIP-8 (Part 3)
    symbols.append(make_box_symbol(
        "MCP602_DIP8", "U", 25.40, 25.40,
        [
            ("8", "VDD [8]", "power_in", "L", 10.16),
            ("3", "IN1+ [3]", "input", "L", 5.08),
            ("2", "IN1- [2]", "input", "L", 2.54),
            ("5", "IN2+ [5]", "input", "L", -2.54),
            ("6", "IN2- [6]", "input", "L", -5.08),
            ("4", "VSS [4]", "power_in", "L", -10.16),
            ("1", "OUT1 [1]", "output", "R", 5.08),
            ("7", "OUT2 [7]", "output", "R", -5.08),
        ],
    ))

    # 9. Pico 2 WH — Part 3 Lab 1 Single-Channel Heterodyne
    symbols.append(make_box_symbol(
        "Pico2_WH_Het1", "U", 40.64, 30.48,
        [
            ("39", "VSYS [39]", "power_in", "L", 12.70),
            ("36", "3V3 [36]", "power_out", "L", 7.62),
            ("31", "GP26/ADC0 [31]", "input", "L", 0.0),
            ("14", "GP10/ENC1_A [14]", "input", "L", -5.08),
            ("15", "GP11/ENC1_B [15]", "input", "L", -7.62),
            ("16", "GP12/ENC2_A [16]", "input", "L", -10.16),
            ("17", "GP13/ENC2_B [17]", "input", "L", -12.70),
            ("6", "GP4/SDA [6]", "bidirectional", "R", 10.16),
            ("7", "GP5/SCL [7]", "output", "R", 7.62),
            ("20", "GP15/PWM [20]", "output", "R", 0.0),
            ("33", "AGND [33]", "power_in", "R", -7.62),
            ("38", "GND [38]", "power_in", "R", -12.70),
        ],
    ))

    # 10. Pico 2 WH — Part 3 Lab 2 Dual-Channel I/Q SDR
    symbols.append(make_box_symbol(
        "Pico2_WH_IQSDR", "U", 40.64, 33.02,
        [
            ("39", "VSYS [39]", "power_in", "L", 12.70),
            ("36", "3V3 [36]", "power_out", "L", 7.62),
            ("31", "GP26/ADC0_I [31]", "input", "L", 2.54),
            ("32", "GP27/ADC1_Q [32]", "input", "L", -2.54),
            ("14", "GP10/ENC1_A [14]", "input", "L", -7.62),
            ("15", "GP11/ENC1_B [15]", "input", "L", -10.16),
            ("16", "GP12/ENC2_A [16]", "input", "L", -12.70),
            ("17", "GP13/ENC2_B [17]", "input", "L", -15.24),
            ("6", "GP4/SDA [6]", "bidirectional", "R", 10.16),
            ("7", "GP5/SCL [7]", "output", "R", 7.62),
            ("20", "GP15/PWM [20]", "output", "R", 0.0),
            ("33", "AGND [33]", "power_in", "R", -7.62),
            ("38", "GND [38]", "power_in", "R", -12.70),
        ],
    ))

    # 11. Ebyte E22-900M22S (SX1262) on 2.54 mm Adapter (Parts 4 & 5)
    symbols.append(make_box_symbol(
        "E22_900M22S_Adapter", "U", 35.56, 33.02,
        [
            ("1", "VCC", "power_in", "L", 12.70),
            ("2", "NSS (CS)", "input", "L", 7.62),
            ("3", "SCK", "input", "L", 5.08),
            ("4", "MOSI", "input", "L", 2.54),
            ("5", "MISO", "output", "L", 0.0),
            ("6", "BUSY", "output", "L", -5.08),
            ("7", "DIO1 (IRQ)", "output", "L", -7.62),
            ("8", "NRST", "input", "L", -10.16),
            ("9", "RXEN", "input", "L", -12.70),
            ("10", "TXEN", "input", "R", -7.62),
            ("11", "GND", "power_in", "R", -12.70),
            ("12", "ANT_SMA", "passive", "R", 10.16),
        ],
    ))

    # 12. Pico 2 WH — Parts 4 & 5 LoRa Packet & Crypto Node
    symbols.append(make_box_symbol(
        "Pico2_WH_LoRa", "U", 40.64, 35.56,
        [
            ("39", "VSYS [39]", "power_in", "L", 15.24),
            ("36", "3V3 [36]", "power_out", "L", 10.16),
            ("20", "GP15/PWM [20]", "output", "L", 2.54),
            ("4", "GP2/PASS [4]", "output", "L", -2.54),
            ("5", "GP3/FAIL [5]", "output", "L", -7.62),
            ("9", "GP6/ZEROIZE [9]", "input", "L", -12.70),
            ("38", "GND [38]", "power_in", "L", -15.24),
            ("22", "GP17/NSS [22]", "output", "R", 10.16),
            ("24", "GP18/SCK [24]", "output", "R", 7.62),
            ("25", "GP19/MOSI [25]", "output", "R", 5.08),
            ("21", "GP16/MISO [21]", "input", "R", 2.54),
            ("26", "GP20/BUSY [26]", "input", "R", -2.54),
            ("27", "GP21/DIO1 [27]", "input", "R", -5.08),
            ("29", "GP22/NRST [29]", "output", "R", -7.62),
            ("19", "GP14/RXEN [19]", "output", "R", -10.16),
            ("17", "GP13/TXEN [17]", "output", "R", -12.70),
        ],
    ))

    content = (
        '(kicad_symbol_lib\n'
        '\t(version 20251024)\n'
        '\t(generator "kicad_symbol_editor")\n'
        '\t(generator_version "10.0")\n'
        + "\n".join(symbols)
        + "\n)\n"
    )
    LIBS_DIR.mkdir(parents=True, exist_ok=True)
    (LIBS_DIR / "RadioCourse.kicad_sym").write_text(content, encoding="utf-8")


def extract_symbol_block(lib_path: Path, sym_name: str, lib_prefix: str) -> str:
    """Extract a top-level (symbol "NAME" ...) block and rename to "LIB:NAME"."""
    text = lib_path.read_text(encoding="utf-8")
    target = f'(symbol "{sym_name}"'
    pos = 0
    while True:
        idx = text.find(target, pos)
        if idx == -1:
            raise KeyError(f"Symbol {sym_name} not found in {lib_path}")
        # Ensure exact match (followed by whitespace/newline)
        after = text[idx + len(target)]
        if after in (" ", "\t", "\n", "\r"):
            # Ensure top-level (1 tab indent)
            line_start = text.rfind("\n", 0, idx) + 1
            if text[line_start:idx] == "\t":
                break
        pos = idx + 1

    depth = 0
    end = idx
    in_str = False
    esc = False
    for i in range(idx, len(text)):
        ch = text[i]
        if esc:
            esc = False
            continue
        if ch == "\\":
            esc = True
            continue
        if ch == '"':
            in_str = not in_str
            continue
        if not in_str:
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    end = i + 1
                    break
    block = text[idx:end]
    block = block.replace(f'(symbol "{sym_name}"', f'(symbol "{lib_prefix}:{sym_name}"', 1)
    return block


class KiCadSchematic:
    def __init__(self, project_name: str, paper: str = "A4"):
        self.project_name = project_name
        self.paper = paper
        self.root_uuid = det_uuid(f"root-{project_name}")
        self.used_lib_symbols: dict[str, str] = {}
        self.elements: list[str] = []
        self._pwr_idx = 1
        self._flg_idx = 1
        self._counter = 1

    def _next_id(self, tag: str) -> str:
        self._counter += 1
        return det_uuid(f"{self.project_name}-{tag}-{self._counter}")

    def require_lib_symbol(self, lib_id: str):
        if lib_id in self.used_lib_symbols:
            return
        lib_prefix, sym_name = lib_id.split(":", 1)
        if lib_prefix == "RadioCourse":
            path = LIBS_DIR / "RadioCourse.kicad_sym"
        else:
            path = Path(f"/usr/share/kicad/symbols/{lib_prefix}.kicad_sym")
        self.used_lib_symbols[lib_id] = extract_symbol_block(path, sym_name, lib_prefix)

    def add_symbol(
        self,
        lib_id: str,
        ref: str,
        value: str,
        x: float,
        y: float,
        angle: float = 0,
        pin_nums: list[str] | None = None,
        ref_offset: tuple[float, float, float] = (2.54, -1.27, 0),
        val_offset: tuple[float, float, float] = (2.54, 1.27, 0),
        justify: str = "left",
        hide_ref: bool = False,
        mirror: str | None = None,
    ):
        self.require_lib_symbol(lib_id)
        if pin_nums is None:
            # Parse pin numbers from lib symbol
            blk = self.used_lib_symbols[lib_id]
            pin_nums = re.findall(r'\(number\s+"([^"]+)"', blk)
        sym_uuid = self._next_id(f"sym-{ref}")
        rot90 = 90 if int(angle) % 180 == 90 else 0
        rx, ry, rang = round(x + ref_offset[0], 3), round(y + ref_offset[1], 3), (ref_offset[2] + rot90) % 360
        vx, vy, vang = round(x + val_offset[0], 3), round(y + val_offset[1], 3), (val_offset[2] + rot90) % 360
        eff_just = justify
        if int(angle) in (90, 180) and justify in ("left", "right"):
            eff_just = "right" if justify == "left" else "left"
        just_str = f" (justify {eff_just})" if eff_just != "center" else ""
        hide_ref_str = " (hide yes)" if hide_ref else ""
        mirror_str = f" (mirror {mirror})" if mirror else ""
        pins_s = "\n".join(
            f'    (pin "{p}" (uuid "{self._next_id(f"pin-{ref}-{p}")}"))'
            for p in pin_nums
        )
        self.elements.append(
            f'  (symbol (lib_id "{lib_id}") (at {round(x,3)} {round(y,3)} {angle}){mirror_str} (unit 1)\n'
            f'    (exclude_from_sim no) (in_bom yes) (on_board yes)\n'
            f'    (uuid "{sym_uuid}")\n'
            f'    (property "Reference" "{ref}" (at {rx} {ry} {rang}) (do_not_autoplace yes) (effects (font (size 1.27 1.27)){just_str}){hide_ref_str})\n'
            f'    (property "Value" "{value}" (at {vx} {vy} {vang}) (do_not_autoplace yes) (effects (font (size 1.27 1.27)){just_str}))\n'
            f'    (property "Footprint" "" (at {round(x,3)} {round(y,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f'    (property "Datasheet" "" (at {round(x,3)} {round(y,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f'{pins_s}\n'
            f'    (instances (project "{self.project_name}" (path "/{self.root_uuid}" (reference "{ref}") (unit 1))))\n'
            f'  )'
        )

    def add_power(self, net: str, x: float, y: float, angle: float = 0):
        lib_id = f"power:{net}"
        ref = f"#PWR{self._pwr_idx:02d}"
        self._pwr_idx += 1
        vy_off = -3.81 if net == "GND" and angle == 180 else (3.81 if net == "GND" else -3.556)
        self.add_symbol(
            lib_id, ref, net, x, y, angle=angle,
            ref_offset=(0, 0, 0), val_offset=(0, vy_off, 0),
            justify="center", hide_ref=True,
        )

    def add_pwr_flag(self, x: float, y: float):
        ref = f"#FLG{self._flg_idx:02d}"
        self._flg_idx += 1
        self.require_lib_symbol("power:PWR_FLAG")
        sym_uuid = self._next_id(f"flg-{ref}")
        pin_uuid = self._next_id(f"flgpin-{ref}")
        self.elements.append(
            f'  (symbol (lib_id "power:PWR_FLAG") (at {round(x,3)} {round(y,3)} 0) (unit 1)\n'
            f'    (exclude_from_sim no) (in_bom yes) (on_board yes)\n'
            f'    (uuid "{sym_uuid}")\n'
            f'    (property "Reference" "{ref}" (at {round(x,3)} {round(y,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27))) (hide yes))\n'
            f'    (property "Value" "PWR_FLAG" (at {round(x,3)} {round(y-3.81,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27))) (hide yes))\n'
            f'    (property "Footprint" "" (at {round(x,3)} {round(y,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f'    (property "Datasheet" "" (at {round(x,3)} {round(y,3)} 0) (do_not_autoplace yes) (effects (font (size 1.27 1.27)) (hide yes)))\n'
            f'    (pin "1" (uuid "{pin_uuid}"))\n'
            f'    (instances (project "{self.project_name}" (path "/{self.root_uuid}" (reference "{ref}") (unit 1))))\n'
            f'  )'
        )

    def add_wire(self, x1: float, y1: float, x2: float, y2: float):
        w_uuid = self._next_id("wire")
        self.elements.append(
            f'  (wire (pts (xy {round(x1,3)} {round(y1,3)}) (xy {round(x2,3)} {round(y2,3)})) '
            f'(stroke (width 0) (type default)) (uuid "{w_uuid}"))'
        )

    def add_polywire(self, pts: list[tuple[float, float]]):
        for (x1, y1), (x2, y2) in zip(pts[:-1], pts[1:]):
            self.add_wire(x1, y1, x2, y2)

    def add_junction(self, x: float, y: float):
        j_uuid = self._next_id("junc")
        self.elements.append(
            f'  (junction (at {round(x,3)} {round(y,3)}) (diameter 0) (color 0 0 0 0) (uuid "{j_uuid}"))'
        )

    def add_label(self, name: str, x: float, y: float, angle: float = 0):
        l_uuid = self._next_id(f"lbl-{name}")
        just = "left bottom" if angle == 0 else ("right bottom" if angle == 180 else "left bottom")
        self.elements.append(
            f'  (label "{name}" (at {round(x,3)} {round(y,3)} {angle}) (fields_autoplaced yes)\n'
            f'    (effects (font (size 1.27 1.27) bold) (justify {just}))\n'
            f'    (uuid "{l_uuid}")\n'
            f'  )'
        )

    def add_no_connect(self, x: float, y: float):
        nc_uuid = self._next_id("nc")
        self.elements.append(f'  (no_connect (at {round(x,3)} {round(y,3)}) (uuid "{nc_uuid}"))')

    def export_and_verify(self, subdir: str, basename: str):
        proj_dir = SCHEM_DIR / subdir
        proj_dir.mkdir(parents=True, exist_ok=True)
        (proj_dir / "sym-lib-table").write_text(
            '(sym_lib_table\n  (version 7)\n  (lib (name "RadioCourse")(type "KiCad")(uri "${KIPRJMOD}/../libs/RadioCourse.kicad_sym")(options "")(descr "Course breakout modules"))\n)\n',
            encoding="utf-8",
        )
        (proj_dir / f"{basename}.kicad_pro").write_text(
            '{\n  "meta": {\n    "filename": "' + basename + '.kicad_pro",\n    "version": 1\n  }\n}\n',
            encoding="utf-8",
        )
        sch_path = proj_dir / f"{basename}.kicad_sch"
        libs_str = "\n".join(self.used_lib_symbols.values())
        elems_str = "\n".join(self.elements)
        sch_text = (
            f'(kicad_sch\n'
            f'  (version 20231120)\n'
            f'  (generator "eeschema")\n'
            f'  (generator_version "10.0")\n'
            f'  (uuid "{self.root_uuid}")\n'
            f'  (paper "{self.paper}")\n'
            f'  (lib_symbols\n{libs_str}\n  )\n'
            f'{elems_str}\n'
            f'  (sheet_instances\n    (path "/" (page "1"))\n  )\n'
            f')\n'
        )
        sch_path.write_text(sch_text, encoding="utf-8")

        # 1. Run KiCad ERC (--exit-code-violations)
        erc_rpt = Path("/tmp") / f"{basename}-erc.rpt"
        subprocess.run(
            ["kicad-cli", "sch", "erc", "--exit-code-violations", "--output", str(erc_rpt), str(sch_path)],
            check=True,
        )
        erc_rpt.unlink(missing_ok=True)
        # 2. Export PDF without frame and rasterize at 300 DPI to white PNG
        pdf_path = proj_dir / f"{basename}.pdf"
        subprocess.run(
            [
                "kicad-cli", "sch", "export", "pdf",
                "--exclude-drawing-sheet",
                "--no-background-color",
                "--output", str(pdf_path),
                str(sch_path),
            ],
            check=True,
        )
        out_prefix = IMG_DIR / basename
        subprocess.run(
            ["pdftoppm", "-png", "-r", "300", "-singlefile", str(pdf_path), str(out_prefix)],
            check=True,
        )
        pdf_path.unlink(missing_ok=True)
        # Auto-crop excessive white margins keeping clean 45px padding so schematic is large & crisp!
        from PIL import Image, ImageOps
        png_path = IMG_DIR / f"{basename}.png"
        im = Image.open(png_path).convert("RGB")
        inv = ImageOps.invert(im)
        bbox = inv.getbbox()
        if bbox:
            pad = 45
            x0 = max(0, bbox[0] - pad)
            y0 = max(0, bbox[1] - pad)
            x1 = min(im.width, bbox[2] + pad)
            y1 = min(im.height, bbox[3] + pad)
            im.crop((x0, y0, x1, y1)).save(png_path, dpi=(300, 300))
        print(f"[OK] ERC-clean & exported 300 DPI: {png_path}")


if __name__ == "__main__":
    build_radiocourse_lib()
    # Re-verify Part 1 schematics still pass ERC with updated RadioCourse.kicad_sym!
    for sub, base in [
        ("part1-lab1", "part1-lab1-static-schematic"),
        ("part1-lab2", "part1-lab2-tuned-schematic"),
    ]:
        subprocess.run(
            ["kicad-cli", "sch", "erc", "--exit-code-violations", str(SCHEM_DIR / sub / f"{base}.kicad_sch")],
            check=True,
        )
    print("RadioCourse.kicad_sym built and Part 1 schematics verified ERC-clean!")
