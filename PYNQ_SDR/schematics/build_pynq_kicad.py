#!/usr/bin/env python3
"""KiCad 10 ERC-verified schematic generator for the 3-part PYNQ-Z1 + Jetson AGX Orin SDR series."""

import re
import subprocess
import uuid
from pathlib import Path
from PIL import Image, ImageOps

SCHEM_DIR = Path(__file__).resolve().parent
PYNQ_DIR = SCHEM_DIR.parent
LIBS_DIR = SCHEM_DIR / "libs"
IMG_DIR = PYNQ_DIR / "img"


def det_uuid(seed: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"nick-fedchik-pynq-sdr-{seed}"))


def make_box_symbol(name: str, ref_prefix: str, w_mm: float, h_mm: float, pins: list[tuple]) -> str:
    """Create a clean KiCad 10 rectangular symbol block.
    Note: when placed at (sx, sy) with angle=0, a pin at +off_mm lands at y = sy - off_mm!"""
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


def build_pynqsdr_lib():
    symbols = []

    # 1. SMA Coaxial Connector (50 Ohm)
    symbols.append(make_box_symbol(
        "SMA_50R", "J", 15.24, 10.16,
        [
            ("1", "SIG", "passive", "R", 2.54),
            ("2", "SHLD", "passive", "R", -2.54),
        ],
    ))
    symbols.append(make_box_symbol(
        "SMA_50R_L", "J", 15.24, 10.16,
        [
            ("1", "SIG", "passive", "L", 2.54),
            ("2", "SHLD", "passive", "L", -2.54),
        ],
    ))

    # 2. PYNQ-Z1 XADC Simultaneous Analog Header (Part 1 Stage 1)
    symbols.append(make_box_symbol(
        "PYNQ_Z1_XADC", "U", 45.72, 27.94,
        [
            ("1", "3V3_OUT [J3.4]", "power_out", "L", 10.16),
            ("2", "A0 / VAUX1+ [E17]", "input", "L", 2.54),
            ("3", "A1 / VAUX9+ [E18]", "input", "L", -5.08),
            ("4", "AGND / VAUX- [D18/E19]", "power_in", "L", -10.16),
            ("5", "PS_DDR3_AXI_DMA", "output", "R", 5.08),
            ("6", "RJ45_1000BASE_T", "bidirectional", "R", -5.08),
        ],
    ))

    # 3. AD9226 12-bit 65 MSPS Parallel ADC Module
    symbols.append(make_box_symbol(
        "AD9226_65MSPS", "U", 38.10, 38.10,
        [
            ("1", "+5V_ANA", "power_in", "L", 15.24),
            ("2", "+3V3_DRV", "power_in", "L", 10.16),
            ("3", "RFIN_50R", "input", "L", 2.54),
            ("4", "CLK_IN", "input", "L", -5.08),
            ("5", "AGND", "power_in", "L", -15.24),
            ("6", "D[7:0]", "output", "R", 12.70),
            ("7", "D[11:8]", "output", "R", 5.08),
            ("8", "OTR_OVR", "output", "R", -2.54),
            ("9", "DGND", "power_in", "R", -15.24),
        ],
    ))

    # 4. PYNQ-Z1 High-Speed Pmod JA + JB (0 Ohm Bank 34) + I2C
    symbols.append(make_box_symbol(
        "PYNQ_Z1_PMOD_HS", "U", 48.26, 40.64,
        [
            ("1", "5V0_SYS", "power_out", "L", 17.78),
            ("2", "3V3_PMOD", "power_out", "L", 12.70),
            ("3", "JB[7:0] (W14..W13)", "input", "L", 5.08),
            ("4", "JA[3:0] (Y18..Y17)", "input", "L", 0.0),
            ("5", "JA[7] OTR (W19)", "input", "L", -5.08),
            ("6", "JA[6] ODDR_CLK (W18)", "output", "L", -10.16),
            ("7", "JA[4] MRCC_CLK (U18)", "input", "L", -15.24),
            ("8", "CK_SCL (P16)", "output", "R", 10.16),
            ("9", "CK_SDA (P15)", "bidirectional", "R", 5.08),
            ("10", "GND_BANK34", "power_in", "R", -15.24),
        ],
    ))

    # 5. Si5351A Low-Jitter Clock Generator
    symbols.append(make_box_symbol(
        "Si5351A_CLK", "U", 27.94, 22.86,
        [
            ("1", "VDD_3V3", "power_in", "L", 7.62),
            ("2", "SCL", "input", "L", 2.54),
            ("3", "SDA", "bidirectional", "L", -2.54),
            ("4", "GND", "power_in", "L", -7.62),
            ("5", "CLK0_65M", "output", "R", 2.54),
        ],
    ))

    # 6. PYNQ-Z1 Coherent VNA Controller (Pmod JA+JB RX + ChipKit IO TX)
    symbols.append(make_box_symbol(
        "PYNQ_Z1_VNA", "U", 48.26, 38.10,
        [
            ("1", "5V0_OUT", "power_out", "L", 15.24),
            ("2", "3V3_OUT", "power_out", "L", 10.16),
            ("3", "CK_IO[7:0] (T14..U17)", "output", "R", 12.70),
            ("4", "CK_IO[8] DAC_CLK (V17)", "output", "R", 5.08),
            ("5", "PMOD_JB_JA_D[11:0]", "input", "L", 0.0),
            ("6", "JA[6] ADC_CLK (W18)", "output", "L", -7.62),
            ("7", "GND", "power_in", "L", -15.24),
        ],
    ))

    # 7. AD9708 8-bit High-Speed Current-Output DAC Module
    symbols.append(make_box_symbol(
        "AD9708_DAC", "U", 33.02, 27.94,
        [
            ("1", "VDD_5V", "power_in", "L", 10.16),
            ("2", "DB[7:0]", "input", "L", 2.54),
            ("3", "CLOCK", "input", "L", -5.08),
            ("4", "AGND", "power_in", "L", -10.16),
            ("5", "IOUT_50R", "output", "R", 2.54),
        ],
    ))

    # 8. SPF5189Z Ultra-Low-Noise MMIC LNA (50-4000 MHz, NF=0.6 dB)
    symbols.append(make_box_symbol(
        "SPF5189Z_LNA", "U", 25.40, 17.78,
        [
            ("1", "RFIN", "input", "L", 2.54),
            ("2", "GND_PAD", "power_in", "L", -5.08),
            ("3", "RFOUT_BIAS", "passive", "R", 2.54),
        ],
    ))

    # 9. ADE-25MH / IAM-81008 Doubly-Balanced RF Mixer
    symbols.append(make_box_symbol(
        "ADE_25MH_Mixer", "U", 27.94, 22.86,
        [
            ("1", "RF_PORT", "input", "L", 5.08),
            ("2", "LO_PORT (+7dBm)", "input", "L", -5.08),
            ("3", "GND", "power_in", "B", 0.0),
            ("4", "IF_PORT", "output", "R", 2.54),
        ],
    ))

    # 10. ADF4351 Wideband Synthesizer (35 MHz - 4.4 GHz)
    symbols.append(make_box_symbol(
        "ADF4351_PLL", "U", 35.56, 27.94,
        [
            ("1", "VDD_3V3", "power_in", "L", 10.16),
            ("2", "CLK (H15)", "input", "L", 5.08),
            ("3", "DATA (T12)", "input", "L", 0.0),
            ("4", "LE (F16)", "input", "L", -5.08),
            ("5", "GND", "power_in", "L", -10.16),
            ("6", "RFOUT_A+", "output", "R", 5.08),
            ("7", "MUX_LD (W15)", "output", "R", -5.08),
        ],
    ))

    # 11. PYNQ-Z1 SPI + Pmod Controller for Part 2 Stage 2
    symbols.append(make_box_symbol(
        "PYNQ_Z1_UHF_CTRL", "U", 45.72, 33.02,
        [
            ("1", "PMOD_D[11:0]", "input", "L", 10.16),
            ("2", "JA[6] ADC_CLK (W18)", "output", "L", 2.54),
            ("3", "CK_SCK (H15)", "output", "L", -2.54),
            ("4", "CK_MOSI (T12)", "output", "L", -5.08),
            ("5", "CK_SS (F16)", "output", "L", -7.62),
            ("6", "CK_MISO (W15)", "input", "L", -10.16),
            ("7", "3V3_OUT", "power_out", "R", 10.16),
            ("8", "5V0_OUT", "power_out", "R", 5.08),
            ("9", "GND", "power_in", "R", -10.16),
        ],
    ))

    # 12. PYNQ-Z1 Hetero Node (Part 3)
    symbols.append(make_box_symbol(
        "PYNQ_Z1_HETERO", "U", 48.26, 35.56,
        [
            ("1", "PMOD_JB_JA_D[11:0]", "input", "L", 10.16),
            ("2", "RF_ENV_DET (P14)", "output", "R", 12.70),
            ("3", "AXIS_TLAST (R17)", "output", "R", 7.62),
            ("4", "WAKE_3V3 (V18)", "output", "R", 2.54),
            ("5", "PPS_3V3 (T16)", "output", "R", -2.54),
            ("6", "RGMII_1000BASE_T", "bidirectional", "R", -10.16),
            ("7", "3V3_IO", "power_out", "L", 2.54),
            ("8", "GND", "power_in", "L", -12.70),
        ],
    ))

    # 13. TXS0108E Bidirectional Level Shifter (3.3V <-> 1.8V)
    symbols.append(make_box_symbol(
        "TXS0108E_Shifter", "U", 33.02, 27.94,
        [
            ("1", "VCCA_1V8", "power_in", "R", 10.16),
            ("2", "VCCB_3V3", "power_in", "L", 10.16),
            ("3", "B1_WAKE", "input", "L", 2.54),
            ("4", "B2_PPS", "input", "L", -2.54),
            ("5", "OE", "input", "L", -7.62),
            ("6", "GND", "power_in", "B", 0.0),
            ("7", "A1_WAKE_1V8", "output", "R", 2.54),
            ("8", "A2_PPS_1V8", "output", "R", -2.54),
        ],
    ))

    # 14. NVIDIA Jetson AGX Orin 64GB Developer Kit (40-pin + MGBE RJ45)
    symbols.append(make_box_symbol(
        "Jetson_AGX_Orin_64GB", "U", 48.26, 38.10,
        [
            ("1", "1V8_HDR_REF", "power_out", "L", 12.70),
            ("2", "PIN29_WAKE_IRQ (1.8V)", "input", "L", 2.54),
            ("3", "PIN31_PPS_IN (1.8V)", "input", "L", -2.54),
            ("4", "MGBE_RJ45_PTP", "bidirectional", "L", -10.16),
            ("5", "GND_HDR [PIN39]", "power_in", "L", -15.24),
            ("6", "PIN33_INGEST_STRB", "output", "R", 7.62),
            ("7", "PIN35_CFAR_ALARM", "output", "R", 0.0),
        ],
    ))

    # 15. LogicTracer 100 MHz 4-Channel Logic Analyzer Header
    symbols.append(make_box_symbol(
        "LogicTracer_100MHz", "J", 35.56, 25.40,
        [
            ("1", "CH0_RF_ENV", "input", "L", 7.62),
            ("2", "CH1_FPGA_TLAST", "input", "L", 2.54),
            ("3", "CH2_ORIN_UDP", "input", "L", -2.54),
            ("4", "CH3_CFAR_HIT", "input", "L", -7.62),
            ("5", "GND_PROBE", "power_in", "B", 0.0),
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
    (LIBS_DIR / "PYNQSDR.kicad_sym").write_text(content, encoding="utf-8")


def extract_symbol_block(lib_path: Path, sym_name: str, lib_prefix: str) -> str:
    text = lib_path.read_text(encoding="utf-8")
    target = f'(symbol "{sym_name}"'
    pos = 0
    while True:
        idx = text.find(target, pos)
        if idx == -1:
            raise KeyError(f"Symbol {sym_name} not found in {lib_path}")
        after = text[idx + len(target)]
        if after in (" ", "\t", "\n", "\r"):
            line_start = text.rfind("\n", 0, idx) + 1
            if text[line_start:idx] == "\t":
                break
        pos = idx + 1
    depth, end, in_str, esc = 0, idx, False, False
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
    return text[idx:end].replace(f'(symbol "{sym_name}"', f'(symbol "{lib_prefix}:{sym_name}"', 1)


class KiCadSchematic:
    def __init__(self, project_name: str, paper: str = "A3"):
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
        if lib_prefix == "PYNQSDR":
            path = LIBS_DIR / "PYNQSDR.kicad_sym"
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
    ):
        self.require_lib_symbol(lib_id)
        if pin_nums is None:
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
        pins_s = "\n".join(
            f'    (pin "{p}" (uuid "{self._next_id(f"pin-{ref}-{p}")}"))'
            for p in pin_nums
        )
        self.elements.append(
            f'  (symbol (lib_id "{lib_id}") (at {round(x,3)} {round(y,3)} {angle}) (unit 1)\n'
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
        vy_off = -3.81 if (net == "GND" and angle == 180) else (3.81 if net == "GND" else -3.556)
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

    def add_junction(self, x: float, y: float):
        j_uuid = self._next_id("junc")
        self.elements.append(
            f'  (junction (at {round(x,3)} {round(y,3)}) (diameter 0) (color 0 0 0 0) (uuid "{j_uuid}"))'
        )

    def add_label(self, name: str, x: float, y: float, angle: float = 0):
        l_uuid = self._next_id(f"lbl-{name}")
        just = "left bottom" if angle == 0 else "right bottom"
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
        IMG_DIR.mkdir(parents=True, exist_ok=True)
        (proj_dir / "sym-lib-table").write_text(
            '(sym_lib_table\n  (version 7)\n  (lib (name "PYNQSDR")(type "KiCad")(uri "${KIPRJMOD}/../libs/PYNQSDR.kicad_sym")(options "")(descr "PYNQ-Z1 SDR engineering symbols"))\n)\n',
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

        erc_rpt = Path("/tmp") / f"{basename}-erc.rpt"
        res = subprocess.run(
            ["kicad-cli", "sch", "erc", "--exit-code-violations", "--output", str(erc_rpt), str(sch_path)],
            capture_output=True, text=True,
        )
        if res.returncode != 0:
            print(erc_rpt.read_text(encoding="utf-8", errors="ignore"))
            raise RuntimeError(f"ERC failed on {basename}: {res.stdout}\n{res.stderr}")
        erc_rpt.unlink(missing_ok=True)

        pdf_path = proj_dir / f"{basename}.pdf"
        subprocess.run(
            ["kicad-cli", "sch", "export", "pdf", "--exclude-drawing-sheet",
             "--no-background-color", "--output", str(pdf_path), str(sch_path)],
            check=True,
        )
        out_prefix = IMG_DIR / basename
        subprocess.run(
            ["pdftoppm", "-png", "-r", "300", "-singlefile", str(pdf_path), str(out_prefix)],
            check=True,
        )
        pdf_path.unlink(missing_ok=True)

        png_path = IMG_DIR / f"{basename}.png"
        im = Image.open(png_path).convert("RGB")
        inv = ImageOps.invert(im)
        bbox = inv.getbbox()
        if bbox:
            pad = 45
            x0, y0 = max(0, bbox[0] - pad), max(0, bbox[1] - pad)
            x1, y1 = min(im.width, bbox[2] + pad), min(im.height, bbox[3] + pad)
            im.crop((x0, y0, x1, y1)).save(png_path, dpi=(300, 300))
        print(f"[OK] ERC-clean & 300-DPI exported: {png_path}")


def build_p1_xadc_schematic():
    sch = KiCadSchematic("pynq-sdr-p1-xadc-schematic", paper="A3")
    sch.add_symbol("PYNQSDR:PYNQ_Z1_XADC", "U1", "PYNQ-Z1 (XC7Z020 XADC)", 218.44, 101.60,
                   ref_offset=(0, -16.51, 0), val_offset=(0, 16.51, 0), justify="center")
    sch.add_no_connect(243.84, 96.52)
    sch.add_no_connect(243.84, 106.68)

    sch.add_wire(182.88, 91.44, 193.04, 91.44)
    sch.add_wire(182.88, 86.36, 182.88, 91.44)
    sch.add_power("+3V3", 182.88, 86.36)

    sch.add_power("+3V3", 114.30, 58.42)
    sch.add_wire(114.30, 58.42, 114.30, 60.96)
    sch.add_symbol("Device:R", "R1", "10 кОм 0,1%", 114.30, 64.77, angle=0,
                   ref_offset=(-3.81, -1.27, 0), val_offset=(-3.81, 1.27, 0), justify="right")
    sch.add_wire(114.30, 68.58, 114.30, 73.66)
    sch.add_junction(114.30, 73.66)
    sch.add_wire(114.30, 73.66, 129.54, 73.66)
    sch.add_junction(129.54, 73.66)
    sch.add_wire(129.54, 73.66, 137.16, 73.66)
    sch.add_label("VBIAS_1V65", 137.16, 73.66)

    sch.add_wire(114.30, 73.66, 114.30, 76.20)
    sch.add_symbol("Device:R", "R2", "10 кОм 0,1%", 114.30, 80.01, angle=0,
                   ref_offset=(-3.81, -1.27, 0), val_offset=(-3.81, 1.27, 0), justify="right")
    sch.add_wire(114.30, 83.82, 114.30, 86.36)
    sch.add_power("GND", 114.30, 86.36)

    sch.add_wire(129.54, 73.66, 129.54, 76.20)
    sch.add_symbol("Device:C", "C3", "10 мкФ X7R", 129.54, 80.01, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(129.54, 83.82, 129.54, 86.36)
    sch.add_power("GND", 129.54, 86.36)

    sch.add_symbol("PYNQSDR:SMA_50R", "J1", "I_BB_IN (SMA)", 55.88, 101.60,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(66.04, 104.14, 68.58, 104.14)
    sch.add_wire(68.58, 104.14, 68.58, 106.68)
    sch.add_power("GND", 68.58, 106.68)

    sch.add_wire(66.04, 99.06, 78.74, 99.06)
    sch.add_symbol("Device:C", "C1", "1 мкФ плівк.", 82.55, 99.06, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(86.36, 99.06, 99.06, 99.06)
    sch.add_junction(99.06, 99.06)
    sch.add_wire(99.06, 99.06, 134.62, 99.06)
    sch.add_wire(99.06, 99.06, 99.06, 104.14)
    sch.add_symbol("Device:R", "R3", "22 кОм", 99.06, 107.95, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(99.06, 111.76, 99.06, 114.30)
    sch.add_wire(93.98, 114.30, 99.06, 114.30)
    sch.add_label("VBIAS_1V65", 93.98, 114.30, angle=180)

    sch.add_symbol("Device:R", "R5", "820 Ом", 138.43, 99.06, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(142.24, 99.06, 157.48, 99.06)
    sch.add_junction(157.48, 99.06)
    sch.add_wire(157.48, 99.06, 193.04, 99.06)
    sch.add_wire(157.48, 99.06, 157.48, 102.87)
    sch.add_symbol("Device:C", "C5", "1,0 нФ NP0", 157.48, 106.68, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(157.48, 110.49, 157.48, 114.30)
    sch.add_power("GND", 157.48, 114.30)

    sch.add_symbol("PYNQSDR:SMA_50R", "J2", "Q_BB_IN (SMA)", 55.88, 134.62,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(66.04, 137.16, 68.58, 137.16)
    sch.add_wire(68.58, 137.16, 68.58, 139.70)
    sch.add_power("GND", 68.58, 139.70)

    sch.add_wire(66.04, 132.08, 78.74, 132.08)
    sch.add_symbol("Device:C", "C2", "1 мкФ плівк.", 82.55, 132.08, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(86.36, 132.08, 99.06, 132.08)
    sch.add_junction(99.06, 132.08)
    sch.add_wire(99.06, 132.08, 134.62, 132.08)
    sch.add_wire(99.06, 132.08, 99.06, 137.16)
    sch.add_symbol("Device:R", "R4", "22 кОм", 99.06, 140.97, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(99.06, 144.78, 99.06, 147.32)
    sch.add_wire(93.98, 147.32, 99.06, 147.32)
    sch.add_label("VBIAS_1V65", 93.98, 147.32, angle=180)

    sch.add_symbol("Device:R", "R6", "820 Ом", 138.43, 132.08, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(142.24, 132.08, 157.48, 132.08)
    sch.add_junction(157.48, 132.08)
    sch.add_wire(157.48, 132.08, 177.80, 132.08)
    sch.add_wire(177.80, 106.68, 177.80, 132.08)
    sch.add_wire(177.80, 106.68, 193.04, 106.68)
    sch.add_wire(157.48, 132.08, 157.48, 135.89)
    sch.add_symbol("Device:C", "C6", "1,0 нФ NP0", 157.48, 139.70, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(157.48, 143.51, 157.48, 147.32)
    sch.add_power("GND", 157.48, 147.32)

    sch.add_wire(185.42, 111.76, 193.04, 111.76)
    sch.add_wire(185.42, 111.76, 185.42, 119.38)
    sch.add_junction(185.42, 119.38)
    sch.add_power("GND", 185.42, 119.38)
    sch.add_pwr_flag(185.42, 119.38)

    sch.export_and_verify("p1-xadc", "pynq-sdr-p1-xadc-schematic")


def build_p1_ad9226_schematic():
    sch = KiCadSchematic("pynq-sdr-p1-ad9226-schematic", paper="A3")
    sch.add_symbol("PYNQSDR:SMA_50R", "J1", "ANT_HF_50R", 40.64, 96.52,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(50.80, 99.06, 53.34, 99.06)
    sch.add_wire(53.34, 99.06, 53.34, 104.14)
    sch.add_power("GND", 53.34, 104.14)

    sch.add_wire(50.80, 93.98, 60.96, 93.98)
    sch.add_junction(60.96, 93.98)
    sch.add_wire(60.96, 93.98, 68.58, 93.98)
    sch.add_symbol("Device:L", "L1", "330 нГн", 72.39, 93.98, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(76.20, 93.98, 83.82, 93.98)
    sch.add_junction(83.82, 93.98)
    sch.add_wire(83.82, 93.98, 91.44, 93.98)
    sch.add_symbol("Device:L", "L2", "470 нГн", 95.25, 93.98, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(99.06, 93.98, 106.68, 93.98)
    sch.add_junction(106.68, 93.98)
    sch.add_wire(106.68, 93.98, 114.30, 93.98)
    sch.add_symbol("Device:L", "L3", "330 нГн", 118.11, 93.98, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(121.92, 93.98, 129.54, 93.98)
    sch.add_junction(129.54, 93.98)

    for idx_c, (cx, cval) in enumerate([(60.96, "120 пФ"), (83.82, "220 пФ"), (106.68, "220 пФ"), (129.54, "120 пФ")], 1):
        sch.add_wire(cx, 93.98, cx, 101.60)
        sch.add_symbol("Device:C", f"C{idx_c}", cval, cx, 105.41, angle=0,
                       ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
        sch.add_wire(cx, 109.22, cx, 114.30)
        sch.add_power("GND", cx, 114.30)

    sch.add_symbol("PYNQSDR:AD9226_65MSPS", "U1", "AD9226 (12 біт, 65 MSPS)", 167.64, 96.52,
                   ref_offset=(0, -21.59, 0), val_offset=(0, 21.59, 0), justify="center")
    sch.add_wire(129.54, 93.98, 146.05, 93.98)

    sch.add_wire(137.16, 81.28, 146.05, 81.28)
    sch.add_wire(137.16, 73.66, 137.16, 81.28)
    sch.add_power("+5V", 137.16, 73.66)

    sch.add_wire(140.97, 86.36, 146.05, 86.36)
    sch.add_wire(140.97, 78.74, 140.97, 86.36)
    sch.add_power("+3V3", 140.97, 78.74)

    sch.add_wire(140.97, 111.76, 146.05, 111.76)
    sch.add_wire(140.97, 111.76, 140.97, 116.84)
    sch.add_power("GND", 140.97, 116.84)

    sch.add_wire(189.23, 111.76, 194.31, 111.76)
    sch.add_wire(194.31, 111.76, 194.31, 116.84)
    sch.add_power("GND", 194.31, 116.84)

    sch.add_symbol("PYNQSDR:PYNQ_Z1_PMOD_HS", "U2", "PYNQ-Z1 (Bank 34, 0 Ом)", 256.54, 93.98,
                   ref_offset=(0, -22.86, 0), val_offset=(0, 22.86, 0), justify="center")

    sch.add_wire(220.98, 76.20, 229.87, 76.20)
    sch.add_wire(220.98, 71.12, 220.98, 76.20)
    sch.add_power("+5V", 220.98, 71.12)

    sch.add_wire(224.79, 81.28, 229.87, 81.28)
    sch.add_wire(224.79, 73.66, 224.79, 81.28)
    sch.add_power("+3V3", 224.79, 73.66)

    sch.add_wire(189.23, 83.82, 205.74, 83.82)
    sch.add_wire(205.74, 83.82, 205.74, 88.90)
    sch.add_wire(205.74, 88.90, 229.87, 88.90)
    sch.add_label("ADC_D[7:0]", 208.28, 88.90)

    sch.add_wire(189.23, 91.44, 200.66, 91.44)
    sch.add_wire(200.66, 91.44, 200.66, 93.98)
    sch.add_wire(200.66, 93.98, 229.87, 93.98)
    sch.add_label("ADC_D[11:8]", 208.28, 93.98)

    sch.add_wire(189.23, 99.06, 229.87, 99.06)
    sch.add_label("ADC_OTR", 195.58, 99.06)

    sch.add_wire(220.98, 104.14, 229.87, 104.14)
    sch.add_symbol("Device:R", "R1", "33 Ом", 217.17, 104.14, angle=90,
                   ref_offset=(0, -3.30, 0), val_offset=(0, 3.30, 0), justify="center")
    sch.add_wire(203.20, 104.14, 213.36, 104.14)
    sch.add_wire(203.20, 104.14, 203.20, 127.00)
    sch.add_wire(134.62, 127.00, 203.20, 127.00)
    sch.add_wire(134.62, 101.60, 134.62, 127.00)
    sch.add_wire(134.62, 101.60, 146.05, 101.60)
    sch.add_label("ODDR_CLK_65M", 154.94, 127.00)

    sch.add_wire(210.82, 114.30, 224.79, 114.30)
    sch.add_wire(224.79, 109.22, 224.79, 114.30)
    sch.add_wire(224.79, 109.22, 229.87, 109.22)
    sch.add_label("MRCC_65M", 210.82, 114.30, angle=180)

    sch.add_symbol("PYNQSDR:Si5351A_CLK", "U3", "Si5351A (Кварц 25 МГц)", 332.74, 86.36,
                   ref_offset=(0, -13.97, 0), val_offset=(0, 13.97, 0), justify="center")
    sch.add_wire(283.21, 83.82, 316.23, 83.82)
    sch.add_label("I2C_SCL", 292.10, 83.82)
    sch.add_wire(283.21, 88.90, 316.23, 88.90)
    sch.add_label("I2C_SDA", 292.10, 88.90)

    sch.add_wire(309.88, 78.74, 316.23, 78.74)
    sch.add_wire(309.88, 73.66, 309.88, 78.74)
    sch.add_power("+3V3", 309.88, 73.66)

    sch.add_wire(309.88, 93.98, 316.23, 93.98)
    sch.add_wire(309.88, 93.98, 309.88, 99.06)
    sch.add_power("GND", 309.88, 99.06)

    sch.add_wire(349.25, 83.82, 360.68, 83.82)
    sch.add_label("MRCC_65M", 360.68, 83.82)

    sch.add_wire(283.21, 109.22, 290.83, 109.22)
    sch.add_wire(290.83, 109.22, 290.83, 114.30)
    sch.add_junction(290.83, 114.30)
    sch.add_power("GND", 290.83, 114.30)
    sch.add_pwr_flag(290.83, 114.30)

    sch.export_and_verify("p1-ad9226", "pynq-sdr-p1-ad9226-schematic")


def build_p2_vna_tx_schematic():
    sch = KiCadSchematic("pynq-sdr-p2-vna-tx-schematic", paper="A3")
    sch.add_symbol("PYNQSDR:PYNQ_Z1_VNA", "U1", "PYNQ-Z1 (MMCM 65 МГц)", 76.20, 96.52,
                   ref_offset=(0, -21.59, 0), val_offset=(0, 21.59, 0), justify="center")
    sch.add_wire(41.91, 81.28, 49.53, 81.28)
    sch.add_wire(41.91, 76.20, 41.91, 81.28)
    sch.add_power("+5V", 41.91, 76.20)

    sch.add_wire(45.72, 86.36, 49.53, 86.36)
    sch.add_wire(45.72, 78.74, 45.72, 86.36)
    sch.add_power("+3V3", 45.72, 78.74)

    sch.add_wire(41.91, 96.52, 49.53, 96.52)
    sch.add_label("RX_D[11:0]", 41.91, 96.52, angle=180)
    sch.add_wire(41.91, 104.14, 49.53, 104.14)
    sch.add_label("ADC_CLK_65M", 41.91, 104.14, angle=180)

    sch.add_wire(44.45, 111.76, 49.53, 111.76)
    sch.add_wire(44.45, 111.76, 44.45, 116.84)
    sch.add_junction(44.45, 116.84)
    sch.add_power("GND", 44.45, 116.84)
    sch.add_pwr_flag(44.45, 116.84)

    sch.add_symbol("PYNQSDR:AD9708_DAC", "U2", "AD9708 (8 біт ЦАП)", 147.32, 86.36,
                   ref_offset=(0, -16.51, 0), val_offset=(0, 16.51, 0), justify="center")
    sch.add_wire(102.87, 83.82, 128.27, 83.82)
    sch.add_label("TX_DB[7:0]", 109.22, 83.82)
    sch.add_wire(102.87, 91.44, 128.27, 91.44)
    sch.add_label("DAC_CLK_65M", 109.22, 91.44)

    sch.add_wire(121.92, 76.20, 128.27, 76.20)
    sch.add_wire(121.92, 71.12, 121.92, 76.20)
    sch.add_power("+5V", 121.92, 71.12)

    sch.add_wire(121.92, 96.52, 128.27, 96.52)
    sch.add_wire(121.92, 96.52, 121.92, 101.60)
    sch.add_power("GND", 121.92, 101.60)

    sch.add_wire(166.37, 83.82, 175.26, 83.82)
    sch.add_junction(175.26, 83.82)
    sch.add_wire(175.26, 83.82, 180.34, 83.82)
    sch.add_symbol("Device:L", "L1", "390 нГн", 184.15, 83.82, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(187.96, 83.82, 193.04, 83.82)
    sch.add_junction(193.04, 83.82)
    sch.add_wire(193.04, 83.82, 198.12, 83.82)
    sch.add_symbol("Device:L", "L2", "390 нГн", 201.93, 83.82, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(205.74, 83.82, 210.82, 83.82)
    sch.add_junction(210.82, 83.82)

    for idx_c, (cx, cv) in enumerate([(175.26, "120 пФ"), (193.04, "220 пФ"), (210.82, "120 пФ")], 1):
        sch.add_wire(cx, 83.82, cx, 91.44)
        sch.add_symbol("Device:C", f"C{idx_c}", cv, cx, 95.25, angle=0,
                       ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
        sch.add_wire(cx, 99.06, cx, 104.14)
        sch.add_power("GND", cx, 104.14)

    sch.add_wire(210.82, 83.82, 248.92, 83.82)
    sch.add_junction(248.92, 83.82)
    sch.add_wire(248.92, 83.82, 271.78, 83.82)

    sch.add_wire(248.92, 83.82, 248.92, 88.90)
    sch.add_symbol("Device:R", "R1", "49,9 Ом 0,1%", 248.92, 92.71, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(248.92, 96.52, 248.92, 104.14)
    sch.add_symbol("Device:R", "R2", "49,9 Ом 0,1%", 248.92, 107.95, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(248.92, 111.76, 248.92, 116.84)
    sch.add_power("GND", 248.92, 116.84)

    sch.add_wire(271.78, 83.82, 271.78, 88.90)
    sch.add_symbol("Device:R", "R3", "49,9 Ом 0,1%", 271.78, 92.71, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(271.78, 96.52, 271.78, 101.60)
    sch.add_junction(271.78, 101.60)

    sch.add_wire(271.78, 101.60, 271.78, 132.08)
    sch.add_wire(271.78, 132.08, 279.40, 132.08)
    sch.add_symbol("PYNQSDR:SMA_50R_L", "J1", "DUT_PORT (SOL / Антена)", 289.56, 134.62,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(274.32, 137.16, 279.40, 137.16)
    sch.add_wire(274.32, 137.16, 274.32, 142.24)
    sch.add_power("GND", 274.32, 142.24)

    sch.add_wire(271.78, 101.60, 297.18, 101.60)
    sch.add_junction(297.18, 101.60)
    sch.add_wire(297.18, 101.60, 304.80, 101.60)
    sch.add_symbol("Device:R", "R5", "71,2 Ом (-10 дБ)", 308.61, 101.60, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, -8.89, 0), justify="center")
    sch.add_wire(312.42, 101.60, 320.04, 101.60)
    sch.add_junction(320.04, 101.60)

    sch.add_wire(297.18, 101.60, 297.18, 105.41)
    sch.add_symbol("Device:R", "R4", "96,2 Ом", 297.18, 109.22, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(297.18, 113.03, 297.18, 116.84)
    sch.add_power("GND", 297.18, 116.84)

    sch.add_wire(320.04, 101.60, 320.04, 105.41)
    sch.add_symbol("Device:R", "R6", "96,2 Ом", 320.04, 109.22, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(320.04, 113.03, 320.04, 116.84)
    sch.add_power("GND", 320.04, 116.84)

    sch.add_symbol("PYNQSDR:AD9226_65MSPS", "U3", "AD9226 RX (65 MSPS)", 365.76, 104.14,
                   ref_offset=(0, -21.59, 0), val_offset=(0, 21.59, 0), justify="center")
    sch.add_wire(320.04, 101.60, 344.17, 101.60)

    sch.add_wire(335.28, 88.90, 344.17, 88.90)
    sch.add_wire(335.28, 81.28, 335.28, 88.90)
    sch.add_power("+5V", 335.28, 81.28)

    sch.add_wire(340.36, 93.98, 344.17, 93.98)
    sch.add_wire(340.36, 83.82, 340.36, 93.98)
    sch.add_power("+3V3", 340.36, 83.82)

    sch.add_wire(337.82, 109.22, 344.17, 109.22)
    sch.add_wire(337.82, 109.22, 337.82, 129.54)
    sch.add_wire(325.12, 129.54, 337.82, 129.54)
    sch.add_label("ADC_CLK_65M", 325.12, 129.54, angle=180)

    sch.add_wire(340.36, 119.38, 344.17, 119.38)
    sch.add_wire(340.36, 119.38, 340.36, 124.46)
    sch.add_power("GND", 340.36, 124.46)

    sch.add_wire(387.35, 91.44, 396.24, 91.44)
    sch.add_label("RX_D[11:0]", 396.24, 91.44)
    sch.add_no_connect(387.35, 99.06)
    sch.add_no_connect(387.35, 106.68)
    sch.add_wire(387.35, 119.38, 392.43, 119.38)
    sch.add_wire(392.43, 119.38, 392.43, 124.46)
    sch.add_power("GND", 392.43, 124.46)

    sch.export_and_verify("p2-vna-tx", "pynq-sdr-p2-vna-tx-schematic")


def build_p2_uhf_4ghz_schematic():
    sch = KiCadSchematic("pynq-sdr-p2-uhf-4ghz-schematic", paper="A3")
    sch.add_symbol("PYNQSDR:SMA_50R", "J1", "ANT_UHF_SHF", 38.10, 78.74,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(48.26, 81.28, 50.80, 81.28)
    sch.add_wire(50.80, 81.28, 50.80, 86.36)
    sch.add_power("GND", 50.80, 86.36)

    sch.add_wire(48.26, 76.20, 53.34, 76.20)
    sch.add_symbol("Device:C", "C1", "47 пФ NP0", 57.15, 76.20, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(60.96, 76.20, 66.04, 76.20)
    sch.add_symbol("PYNQSDR:SPF5189Z_LNA", "U1", "SPF5189Z (NF=0,6 дБ)", 81.28, 78.74,
                   ref_offset=(0, -11.43, 0), val_offset=(0, 11.43, 0), justify="center")
    sch.add_wire(60.96, 83.82, 66.04, 83.82)
    sch.add_wire(60.96, 83.82, 60.96, 88.90)
    sch.add_power("GND", 60.96, 88.90)

    sch.add_wire(96.52, 76.20, 104.14, 76.20)
    sch.add_junction(104.14, 76.20)
    sch.add_wire(104.14, 71.12, 104.14, 76.20)
    sch.add_symbol("Device:L_Ferrite", "L1", "470 нГн Bias-T", 104.14, 67.31, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(104.14, 60.96, 104.14, 63.50)
    sch.add_symbol("Device:R", "R1", "18 Ом", 104.14, 57.15, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(104.14, 50.80, 104.14, 53.34)
    sch.add_power("+5V", 104.14, 50.80)

    sch.add_wire(104.14, 76.20, 111.76, 76.20)
    sch.add_symbol("Device:C", "C2", "47 пФ NP0", 115.57, 76.20, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(119.38, 76.20, 127.00, 76.20)

    sch.add_symbol("PYNQSDR:ADE_25MH_Mixer", "U2", "ADE-25MH (Змішувач)", 143.51, 81.28,
                   ref_offset=(0, -17.78, 0), val_offset=(0, -13.97, 0), justify="center")
    sch.add_wire(143.51, 95.25, 143.51, 100.33)
    sch.add_power("GND", 143.51, 100.33)

    sch.add_symbol("PYNQSDR:ADF4351_PLL", "U3", "ADF4351 (35–4400 МГц)", 83.82, 129.54,
                   ref_offset=(0, -16.51, 0), val_offset=(0, 16.51, 0), justify="center")
    sch.add_wire(55.88, 119.38, 63.50, 119.38)
    sch.add_wire(55.88, 114.30, 55.88, 119.38)
    sch.add_power("+3V3", 55.88, 114.30)

    sch.add_wire(50.80, 124.46, 63.50, 124.46)
    sch.add_label("SPI_SCK", 50.80, 124.46, angle=180)
    sch.add_wire(50.80, 129.54, 63.50, 129.54)
    sch.add_label("SPI_MOSI", 50.80, 129.54, angle=180)
    sch.add_wire(50.80, 134.62, 63.50, 134.62)
    sch.add_label("SPI_LE", 50.80, 134.62, angle=180)

    sch.add_wire(55.88, 139.70, 63.50, 139.70)
    sch.add_wire(55.88, 139.70, 55.88, 144.78)
    sch.add_power("GND", 55.88, 144.78)

    sch.add_wire(104.14, 124.46, 109.22, 124.46)
    sch.add_symbol("Device:C", "C3", "47 пФ", 113.03, 124.46, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(116.84, 124.46, 121.92, 124.46)
    sch.add_wire(121.92, 86.36, 121.92, 124.46)
    sch.add_wire(121.92, 86.36, 127.00, 86.36)

    sch.add_wire(104.14, 134.62, 116.84, 134.62)
    sch.add_label("PLL_LOCK", 116.84, 134.62)

    sch.add_wire(160.02, 78.74, 165.10, 78.74)
    sch.add_symbol("Device:C", "C4", "18 пФ", 168.91, 78.74, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(172.72, 78.74, 180.34, 78.74)
    sch.add_junction(180.34, 78.74)
    sch.add_wire(180.34, 78.74, 190.50, 78.74)
    sch.add_junction(190.50, 78.74)
    sch.add_wire(190.50, 78.74, 210.82, 78.74)

    sch.add_wire(180.34, 78.74, 180.34, 86.36)
    sch.add_symbol("Device:L", "L2", "100 нГн", 180.34, 90.17, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(180.34, 93.98, 180.34, 99.06)
    sch.add_power("GND", 180.34, 99.06)

    sch.add_wire(190.50, 78.74, 190.50, 86.36)
    sch.add_symbol("Device:C", "C5", "41 пФ NP0", 190.50, 90.17, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(190.50, 93.98, 190.50, 99.06)
    sch.add_power("GND", 190.50, 99.06)

    sch.add_symbol("Device:C", "C6", "6,8 пФ", 214.63, 78.74, angle=90,
                   ref_offset=(0, -5.08, 0), val_offset=(0, 5.08, 0), justify="center")
    sch.add_wire(218.44, 78.74, 231.14, 78.74)
    sch.add_junction(231.14, 78.74)
    sch.add_wire(231.14, 78.74, 241.30, 78.74)
    sch.add_junction(241.30, 78.74)

    sch.add_wire(231.14, 78.74, 231.14, 86.36)
    sch.add_symbol("Device:L", "L3", "100 нГн", 231.14, 90.17, angle=0,
                   ref_offset=(-2.54, -1.27, 0), val_offset=(-2.54, 1.27, 0), justify="right")
    sch.add_wire(231.14, 93.98, 231.14, 99.06)
    sch.add_power("GND", 231.14, 99.06)

    sch.add_wire(241.30, 78.74, 241.30, 86.36)
    sch.add_symbol("Device:C", "C7", "41 пФ NP0", 241.30, 90.17, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(241.30, 93.98, 241.30, 99.06)
    sch.add_power("GND", 241.30, 99.06)

    sch.add_symbol("PYNQSDR:AD9226_65MSPS", "U4", "AD9226 (Андерсемплінг 65 MSPS)", 281.94, 81.28,
                   ref_offset=(0, -21.59, 0), val_offset=(0, 21.59, 0), justify="center")
    sch.add_wire(241.30, 78.74, 260.35, 78.74)

    sch.add_wire(251.46, 66.04, 260.35, 66.04)
    sch.add_wire(251.46, 58.42, 251.46, 66.04)
    sch.add_power("+5V", 251.46, 58.42)

    sch.add_wire(256.54, 71.12, 260.35, 71.12)
    sch.add_wire(256.54, 63.50, 256.54, 71.12)
    sch.add_power("+3V3", 256.54, 63.50)

    sch.add_wire(255.27, 86.36, 260.35, 86.36)
    sch.add_wire(255.27, 86.36, 255.27, 109.22)
    sch.add_wire(243.84, 109.22, 255.27, 109.22)
    sch.add_label("ADC_CLK_65M", 243.84, 109.22, angle=180)

    sch.add_wire(256.54, 96.52, 260.35, 96.52)
    sch.add_wire(256.54, 96.52, 256.54, 101.60)
    sch.add_power("GND", 256.54, 101.60)

    sch.add_no_connect(303.53, 76.20)
    sch.add_no_connect(303.53, 83.82)
    sch.add_wire(303.53, 96.52, 308.61, 96.52)
    sch.add_wire(308.61, 96.52, 308.61, 101.60)
    sch.add_power("GND", 308.61, 101.60)

    sch.add_symbol("PYNQSDR:PYNQ_Z1_UHF_CTRL", "U5", "PYNQ-Z1 (Zynq-7020)", 363.22, 83.82,
                   ref_offset=(0, -19.05, 0), val_offset=(0, 19.05, 0), justify="center")
    sch.add_wire(303.53, 68.58, 317.50, 68.58)
    sch.add_wire(317.50, 68.58, 317.50, 73.66)
    sch.add_wire(317.50, 73.66, 337.82, 73.66)
    sch.add_label("PMOD_D[11:0]", 320.04, 73.66)

    sch.add_wire(322.58, 81.28, 337.82, 81.28)
    sch.add_label("ADC_CLK_65M", 322.58, 81.28, angle=180)
    sch.add_wire(322.58, 86.36, 337.82, 86.36)
    sch.add_label("SPI_SCK", 322.58, 86.36, angle=180)
    sch.add_wire(322.58, 88.90, 337.82, 88.90)
    sch.add_label("SPI_MOSI", 322.58, 88.90, angle=180)
    sch.add_wire(322.58, 91.44, 337.82, 91.44)
    sch.add_label("SPI_LE", 322.58, 91.44, angle=180)
    sch.add_wire(322.58, 93.98, 337.82, 93.98)
    sch.add_label("PLL_LOCK", 322.58, 93.98, angle=180)

    sch.add_wire(388.62, 73.66, 393.70, 73.66)
    sch.add_wire(393.70, 66.04, 393.70, 73.66)
    sch.add_power("+3V3", 393.70, 66.04)

    sch.add_wire(388.62, 78.74, 400.05, 78.74)
    sch.add_wire(400.05, 68.58, 400.05, 78.74)
    sch.add_power("+5V", 400.05, 68.58)

    sch.add_wire(388.62, 93.98, 396.24, 93.98)
    sch.add_wire(396.24, 93.98, 396.24, 99.06)
    sch.add_junction(396.24, 99.06)
    sch.add_power("GND", 396.24, 99.06)
    sch.add_pwr_flag(396.24, 99.06)

    sch.export_and_verify("p2-uhf-4ghz", "pynq-sdr-p2-uhf-4ghz-schematic")


def build_p3_hetero_sync_schematic():
    sch = KiCadSchematic("pynq-sdr-p3-hetero-sync-schematic", paper="A3")
    sch.add_symbol("PYNQSDR:SMA_50R", "J0", "AD9226 (65 MSPS)", 27.94, 83.82,
                   ref_offset=(0, -7.62, 0), val_offset=(0, 7.62, 0), justify="center")
    sch.add_wire(38.10, 86.36, 40.64, 86.36)
    sch.add_wire(40.64, 86.36, 40.64, 91.44)
    sch.add_power("GND", 40.64, 91.44)

    sch.add_symbol("PYNQSDR:PYNQ_Z1_HETERO", "U1", "PYNQ-Z1 (ПЛІС DDC + Пакетувальник)", 76.20, 91.44,
                   ref_offset=(0, -20.32, 0), val_offset=(0, 20.32, 0), justify="center")
    sch.add_wire(38.10, 81.28, 49.53, 81.28)

    sch.add_wire(44.45, 88.90, 49.53, 88.90)
    sch.add_wire(44.45, 81.28, 44.45, 88.90)
    sch.add_power("+3V3", 44.45, 81.28)

    sch.add_wire(44.45, 104.14, 49.53, 104.14)
    sch.add_wire(44.45, 104.14, 44.45, 109.22)
    sch.add_junction(44.45, 109.22)
    sch.add_power("GND", 44.45, 109.22)
    sch.add_pwr_flag(44.45, 109.22)

    sch.add_wire(102.87, 78.74, 114.30, 78.74)
    sch.add_label("TP_RF_ENV", 114.30, 78.74)
    sch.add_wire(102.87, 83.82, 114.30, 83.82)
    sch.add_label("TP_TLAST", 114.30, 83.82)

    sch.add_symbol("PYNQSDR:TXS0108E_Shifter", "U2", "TXS0108E (Транслятор 3,3↔1,8 В)", 165.10, 91.44,
                   ref_offset=(0, -16.51, 0), val_offset=(0, 20.32, 0), justify="center")

    sch.add_wire(102.87, 88.90, 121.92, 88.90)
    sch.add_symbol("Device:R", "R1", "220 Ом", 125.73, 88.90, angle=90,
                   ref_offset=(-2.54, -2.79, 0), val_offset=(3.81, -2.79, 0), justify="center")
    sch.add_wire(129.54, 88.90, 146.05, 88.90)

    sch.add_wire(102.87, 93.98, 121.92, 93.98)
    sch.add_symbol("Device:R", "R2", "220 Ом", 125.73, 93.98, angle=90,
                   ref_offset=(-2.54, 3.05, 0), val_offset=(3.81, 3.05, 0), justify="center")
    sch.add_wire(129.54, 93.98, 146.05, 93.98)

    sch.add_wire(137.16, 81.28, 146.05, 81.28)
    sch.add_junction(137.16, 81.28)
    sch.add_wire(137.16, 73.66, 137.16, 81.28)
    sch.add_power("+3V3", 137.16, 73.66)

    sch.add_wire(137.16, 81.28, 137.16, 99.06)
    sch.add_wire(137.16, 99.06, 146.05, 99.06)

    sch.add_wire(165.10, 107.95, 165.10, 113.03)
    sch.add_power("GND", 165.10, 113.03)

    sch.add_symbol("PYNQSDR:Jetson_AGX_Orin_64GB", "U3", "Jetson AGX Orin 64GB", 256.54, 91.44,
                   ref_offset=(0, -21.59, 0), val_offset=(0, 21.59, 0), justify="center")

    sch.add_wire(184.15, 81.28, 195.58, 81.28)
    sch.add_wire(195.58, 78.74, 195.58, 81.28)
    sch.add_wire(195.58, 78.74, 229.87, 78.74)
    sch.add_junction(195.58, 78.74)
    sch.add_label("VDD_1V8", 205.74, 78.74)

    sch.add_wire(195.58, 68.58, 195.58, 78.74)
    sch.add_symbol("Device:C", "C1", "100 нФ", 195.58, 64.77, angle=0,
                   ref_offset=(2.54, -1.27, 0), val_offset=(2.54, 1.27, 0), justify="left")
    sch.add_wire(195.58, 58.42, 195.58, 60.96)
    sch.add_power("GND", 195.58, 58.42, angle=180)

    sch.add_wire(184.15, 88.90, 200.66, 88.90)
    sch.add_symbol("Device:R", "R3", "220 Ом", 204.47, 88.90, angle=90,
                   ref_offset=(-2.54, -2.79, 0), val_offset=(3.81, -2.79, 0), justify="center")
    sch.add_wire(208.28, 88.90, 229.87, 88.90)

    sch.add_wire(184.15, 93.98, 200.66, 93.98)
    sch.add_symbol("Device:R", "R4", "220 Ом", 204.47, 93.98, angle=90,
                   ref_offset=(-2.54, 3.05, 0), val_offset=(3.81, 3.05, 0), justify="center")
    sch.add_wire(208.28, 93.98, 229.87, 93.98)

    sch.add_wire(102.87, 101.60, 111.76, 101.60)
    sch.add_wire(111.76, 101.60, 111.76, 121.92)
    sch.add_wire(111.76, 121.92, 218.44, 121.92)
    sch.add_wire(218.44, 101.60, 218.44, 121.92)
    sch.add_wire(218.44, 101.60, 229.87, 101.60)
    sch.add_label("CAT6A_1000BASE_T_PTP", 139.70, 121.92)

    sch.add_wire(223.52, 106.68, 229.87, 106.68)
    sch.add_wire(223.52, 106.68, 223.52, 111.76)
    sch.add_power("GND", 223.52, 111.76)

    sch.add_wire(283.21, 83.82, 294.64, 83.82)
    sch.add_label("TP_ORIN_UDP", 294.64, 83.82)
    sch.add_wire(283.21, 91.44, 294.64, 91.44)
    sch.add_label("TP_CFAR_HIT", 294.64, 91.44)

    sch.add_symbol("PYNQSDR:LogicTracer_100MHz", "J1", "LogicTracer (100 МГц, 4 кан.)", 381.00, 88.90,
                   ref_offset=(0, -19.05, 0), val_offset=(0, -15.24, 0), justify="center")
    sch.add_wire(350.52, 81.28, 360.68, 81.28)
    sch.add_label("TP_RF_ENV", 350.52, 81.28, angle=180)
    sch.add_wire(350.52, 86.36, 360.68, 86.36)
    sch.add_label("TP_TLAST", 350.52, 86.36, angle=180)
    sch.add_wire(350.52, 91.44, 360.68, 91.44)
    sch.add_label("TP_ORIN_UDP", 350.52, 91.44, angle=180)
    sch.add_wire(350.52, 96.52, 360.68, 96.52)
    sch.add_label("TP_CFAR_HIT", 350.52, 96.52, angle=180)

    sch.add_wire(381.00, 104.14, 381.00, 109.22)
    sch.add_power("GND", 381.00, 109.22)

    sch.export_and_verify("p3-hetero-sync", "pynq-sdr-p3-hetero-sync-schematic")


if __name__ == "__main__":
    build_pynqsdr_lib()
    build_p1_xadc_schematic()
    build_p1_ad9226_schematic()
    build_p2_vna_tx_schematic()
    build_p2_uhf_4ghz_schematic()
    build_p3_hetero_sync_schematic()
    print("ALL 5 PYNQ+JETSON KICAD 10 SCHEMATICS PASSED ERC AND EXPORTED AT 300 DPI!")
