# PYNQ-Z1 (XC7Z020-1CLG400C) Physical Constraints for #3: TXS0108E + Orin Sync Pulse Generator
# Bank 35 analog lines A0..A5 (VAUX1/9/5/13/6/15) and PMOD JA/JB are intentionally untouched.

# Heterogeneous Orin Sync & LogicTracer Header (Part 3 Fig. 1, ChipKit outer row)
# IO10 (T16): 1PPS 3.3 V -> 220 Ohm -> TXS0108E B2 -> A2 -> J501 J31 pin 9
set_property PACKAGE_PIN T16 [get_ports {pps_3v3_out}]
set_property IOSTANDARD LVCMOS33 [get_ports {pps_3v3_out}]

# IO9 (V18): WAKE_IRQ 3.3 V -> 220 Ohm -> TXS0108E B1 -> A1 -> J501 J31 pin 7
set_property PACKAGE_PIN V18 [get_ports {wake_3v3_out}]
set_property IOSTANDARD LVCMOS33 [get_ports {wake_3v3_out}]

# IO11 (R17): WAKE mirror on the UDP_STRB line (LogicTracer reference, J501 J31 pin 3)
set_property PACKAGE_PIN R17 [get_ports {tracer_ref_out}]
set_property IOSTANDARD LVCMOS33 [get_ports {tracer_ref_out}]

# IO12 (P18): return CFAR_HIT from J501 J31 pin 5 for hardware RTT counter
set_property PACKAGE_PIN P18 [get_ports {cfar_hit_in}]
set_property IOSTANDARD LVCMOS33 [get_ports {cfar_hit_in}]
set_property PULLDOWN true [get_ports {cfar_hit_in}]

# Status LEDs LD0..LD3
set_property PACKAGE_PIN R14 [get_ports {leds[0]}]
set_property IOSTANDARD LVCMOS33 [get_ports {leds[0]}]
set_property PACKAGE_PIN P14 [get_ports {leds[1]}]
set_property IOSTANDARD LVCMOS33 [get_ports {leds[1]}]
set_property PACKAGE_PIN N16 [get_ports {leds[2]}]
set_property IOSTANDARD LVCMOS33 [get_ports {leds[2]}]
set_property PACKAGE_PIN M14 [get_ports {leds[3]}]
set_property IOSTANDARD LVCMOS33 [get_ports {leds[3]}]
