"""Pytest suite for Jabra 20 electret JFET characterization calculator (#8)."""

from __future__ import annotations

from jabra20_idss_calc import characterize_capsule, format_report_markdown


def test_typical_350ua_capsule_selects_4k7_load() -> None:
    # 0.35 mA * 2.2 kOhm = 0.770 V drop on 3.65 V Ni-MH pack
    ch = characterize_capsule(v_supply_v=3.65, v_drop_2k2_v=0.770, v_drop_4k7_v=1.62)
    assert ch.in_spec_idss
    assert ch.in_saturation
    assert abs(ch.idss_ma - 0.350) < 0.002
    assert ch.recommended_r_3v3_ohm == 4700.0
    assert 1.50 <= ch.expected_vds_3v3_v <= 1.80
    md = format_report_markdown(ch)
    assert "PASS" in md


def test_out_of_range_shorted_or_open_capsule_flagged() -> None:
    # 0.03 mA (< 0.1 mA threshold) -> flagged out of spec
    ch_low = characterize_capsule(v_supply_v=3.60, v_drop_2k2_v=0.066)
    assert not ch_low.in_spec_idss


def test_boundary_currents_and_triode_knee_detection() -> None:
    # High-current capsule (~0.75 mA -> 1.65 V across 2.2 kOhm) selects 2.2 kOhm for 3.3 V rail
    ch_hi = characterize_capsule(v_supply_v=3.80, v_drop_2k2_v=1.650)
    assert ch_hi.in_spec_idss and ch_hi.in_saturation
    assert ch_hi.recommended_r_3v3_ohm == 2200.0

    # Low-current capsule (~0.15 mA -> 0.33 V across 2.2 kOhm) selects 10.0 kOhm for 3.3 V rail
    ch_lo = characterize_capsule(v_supply_v=3.60, v_drop_2k2_v=0.330, v_drop_4k7_v=0.700)
    assert ch_lo.in_spec_idss and ch_lo.in_saturation
    assert ch_lo.recommended_r_3v3_ohm == 10000.0

    # Ohmic / triode knee failure: current drops > 35% at 4.7 kOhm -> flagged not in saturation
    ch_knee = characterize_capsule(v_supply_v=3.60, v_drop_2k2_v=0.880, v_drop_4k7_v=1.100)
    assert not ch_knee.in_saturation

