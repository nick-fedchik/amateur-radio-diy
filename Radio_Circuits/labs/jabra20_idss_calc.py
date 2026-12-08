#!/usr/bin/env python3
"""Electret JFET operating-point & 3.3V load-resistor calculator for Jabra 20 donor capsule (#8)."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path

E24_CANDIDATES_OHM = (1000.0, 1500.0, 2200.0, 3300.0, 4700.0, 6800.0, 10000.0)


@dataclass(frozen=True)
class ElectretCharacterization:
    v_supply_v: float
    v_drop_2k2_v: float
    v_drop_4k7_v: float | None
    idss_ma: float
    vds_at_2k2_v: float
    in_spec_idss: bool
    in_saturation: bool
    recommended_r_3v3_ohm: float
    expected_vds_3v3_v: float


def characterize_capsule(
    v_supply_v: float,
    v_drop_2k2_v: float,
    v_drop_4k7_v: float | None = None,
    r_ref_ohm: float = 2200.0,
) -> ElectretCharacterization:
    if v_supply_v <= 1.5 or v_drop_2k2_v <= 0.0 or v_drop_2k2_v >= v_supply_v:
        raise ValueError("Invalid supply or load resistor voltage drop")

    idss_a = v_drop_2k2_v / r_ref_ohm
    idss_ma = idss_a * 1000.0
    vds_2k2 = v_supply_v - v_drop_2k2_v

    # Standard electret JFET saturation region requires V_DS >= ~1.0 V and I_DSS in 0.1..0.8 mA;
    # if 4.7 kOhm cross-check is provided, drain current must remain constant within 15% (proving pinch-off saturation).
    in_spec = 0.10 <= idss_ma <= 0.80
    in_sat = vds_2k2 >= 1.00
    if v_drop_4k7_v is not None:
        if v_drop_4k7_v <= 0.0 or v_drop_4k7_v >= v_supply_v:
            raise ValueError("Invalid 4.7 kOhm voltage drop")
        i_4k7_a = v_drop_4k7_v / 4700.0
        vds_4k7 = v_supply_v - v_drop_4k7_v
        rel_drift = abs(i_4k7_a - idss_a) / max(idss_a, 1e-9)
        in_sat = in_sat and (vds_4k7 >= 0.80) and (rel_drift <= 0.15)

    # Target ~1.65 V drain voltage on a 3.30 V rail (maximizes symmetric AC swing while keeping V_DS >= 1.2 V)
    best_r = min(
        E24_CANDIDATES_OHM,
        key=lambda r: abs((3.30 - idss_a * r) - 1.65) + (100.0 if (3.30 - idss_a * r) < 1.15 else 0.0),
    )
    exp_vds_3v3 = 3.30 - idss_a * best_r

    return ElectretCharacterization(
        v_supply_v=v_supply_v,
        v_drop_2k2_v=v_drop_2k2_v,
        v_drop_4k7_v=v_drop_4k7_v,
        idss_ma=idss_ma,
        vds_at_2k2_v=vds_2k2,
        in_spec_idss=in_spec,
        in_saturation=in_sat,
        recommended_r_3v3_ohm=best_r,
        expected_vds_3v3_v=exp_vds_3v3,
    )


def format_report_markdown(ch: ElectretCharacterization) -> str:
    verdict = "PASS" if (ch.in_spec_idss and ch.in_saturation) else "OUT_OF_RANGE"
    extra_4k7 = (
        f"| Спад напруги на контрольному резисторі `4,7 кОм` | `{ch.v_drop_4k7_v:.3f} В` "
        f"(`I = {ch.v_drop_4k7_v / 4.7:.3f} мА`) |\n"
        if ch.v_drop_4k7_v is not None
        else ""
    )
    return (
        "# Паспорт стендових вимірів електретного капсуля з донора Jabra 20 (#8)\n\n"
        "| Параметр | Значення |\n"
        "|---|---|\n"
        f"| Напруга живлення стенда (Ni-MH збірка) | `{ch.v_supply_v:.3f} В` |\n"
        f"| Спад напруги на прецизійному резисторі `2,2 кОм (1%)` | `{ch.v_drop_2k2_v:.3f} В` |\n"
        f"{extra_4k7}"
        f"| Струм стоку вбудованого JFET (`I_DSS`) | `{ch.idss_ma:.3f} мА` (допуск `0,10..0,80 мА`) |\n"
        f"| Напруга стік-витік капсуля (`V_DS` при `2,2 кОм`) | `{ch.vds_at_2k2_v:.3f} В` |\n"
        f"| Рекомендований нагрузочний резистор для шини `3,30 В` | `{ch.recommended_r_3v3_ohm / 1000.0:.1f} кОм (1%)` |\n"
        f"| Розрахункова робоча точка `V_DS` на шині `3,30 В` | `{ch.expected_vds_3v3_v:.2f} В` |\n"
        f"| Підсумковий статус перевірки | `{verdict}` |\n"
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--v-supply", type=float, required=True, help="Measured Ni-MH rail voltage (V)")
    parser.add_argument("--v-drop-2k2", type=float, required=True, help="Measured DC drop across 2.2 kOhm (V)")
    parser.add_argument("--v-drop-4k7", type=float, default=None, help="Optional DC drop across 4.7 kOhm (V)")
    parser.add_argument("--write", type=Path, default=None, help="Optional output markdown path")
    args = parser.parse_args()

    ch = characterize_capsule(args.v_supply, args.v_drop_2k2, args.v_drop_4k7)
    md = format_report_markdown(ch)
    print(md)
    if args.write is not None:
        args.write.parent.mkdir(parents=True, exist_ok=True)
        args.write.write_text(md, encoding="utf-8")
    return 0 if (ch.in_spec_idss and ch.in_saturation) else 1


if __name__ == "__main__":
    raise SystemExit(main())
