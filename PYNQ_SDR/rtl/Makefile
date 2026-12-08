# SPDX-License-Identifier: MIT
# OpenXC7 reproducible bitstream & Icarus Verilog simulation Makefile for PYNQ-Z1 (xc7z020clg400-1)

SHELL       := /bin/bash
.SHELLFLAGS := -eu -o pipefail -c

PART        := xc7z020clg400-1
BUILD_DIR   ?= /tmp/pynq_sdr_openxc7

APIO_PKGS   ?= /home/mfedchyk/yocto/tools/openxc7-apio-data/packages
OPT_OPENXC7 ?= /home/mfedchyk/opt/openxc7

YOSYS       ?= $(firstword $(wildcard $(APIO_PKGS)/oss-cad-suite/bin/yosys $(OPT_OPENXC7)/bin/yosys))
NEXTPNR     ?= $(firstword $(wildcard $(APIO_PKGS)/openxc7/bin/nextpnr-xilinx $(OPT_OPENXC7)/bin/nextpnr-xilinx))
FASM2FRAMES ?= $(firstword $(wildcard $(APIO_PKGS)/openxc7/bin/fasm2frames $(OPT_OPENXC7)/venv/bin/fasm2frames))
FRAMES2BIT  ?= $(firstword $(wildcard $(APIO_PKGS)/openxc7/bin/xc7frames2bit $(OPT_OPENXC7)/bin/xc7frames2bit))
CHIPDB      ?= $(APIO_PKGS)/openxc7/chipdb/xc7z020clg400.bin
DB_ROOT     ?= $(OPT_OPENXC7)/share/nextpnr/prjxray-db/zynq7

VAUX_PATCH  := ../tools/enable_xadc_vaux_frames.py
BIT2ZYNQBIN := ../tools/bit2zynqbin.py

RX_DDC_SRCS := \
	common/pynq_sdr_ring_ctrl_bridge.v \
	rx_ddc_udp/axis_bram_dp_2048x32.v \
	rx_ddc_udp/axis_s2mm_hp0_dma.v \
	rx_ddc_udp/ddc_channel_65m.v \
	rx_ddc_udp/ddc_cic_decim64.v \
	rx_ddc_udp/ddc_fir_decim4.v \
	rx_ddc_udp/ddc_nco_dither.v \
	rx_ddc_udp/ddc_trig_rom_1024x12.v \
	rx_ddc_udp/iq_udp_axis_framer.v \
	rx_ddc_udp/ptp_ns_counter_65m.v \
	rx_ddc_udp/rx_ddc_stim_gen_65m.v \
	rx_ddc_udp/rx_ddc_udp_axi_top.v \
	rx_ddc_udp/rx_ddc_udp_ps7_top.v

VNA_SRCS := \
	common/pynq_sdr_ring_ctrl_bridge.v \
	vna_lockin/vna_trig_rom_1024x12.v \
	vna_lockin/vna_lockin_core.v \
	vna_lockin/vna_lockin_axi_top.v \
	vna_lockin/vna_lockin_ps7_top.v

P3_SYNC_SRCS := \
	common/pynq_sdr_ring_ctrl_bridge.v \
	p3_sync/p3_sync_pulse_gen.v \
	p3_sync/p3_sync_ps7_top.v

.PHONY: all rx_ddc_udp vna_lockin p3_sync sim clean

all: rx_ddc_udp vna_lockin p3_sync

rx_ddc_udp: $(BUILD_DIR)/rx_ddc_udp.bin
vna_lockin: $(BUILD_DIR)/vna_lockin.bin
p3_sync:    $(BUILD_DIR)/p3_sync.bin

define OPENXC7_FLOW
$(BUILD_DIR)/$(1).json: $(2)
	@mkdir -p $(BUILD_DIR)
	$(YOSYS) -q -p "read_verilog $(2); synth_xilinx -flatten -abc9 -nobram -arch xc7 -top $(3); write_json $$@"

$(BUILD_DIR)/$(1).fasm: $(BUILD_DIR)/$(1).json $(4)
	$(NEXTPNR) --chipdb $(CHIPDB) --xdc $(4) --json $$< --fasm $$@ --freq 65 2>&1 | tee $(BUILD_DIR)/$(1)_pnr.log

$(BUILD_DIR)/$(1).bin: $(BUILD_DIR)/$(1).fasm $(VAUX_PATCH) $(BIT2ZYNQBIN)
	$(FASM2FRAMES) --db-root $(DB_ROOT) --part $(PART) $$< $(BUILD_DIR)/$(1).raw.frames
	python3 $(VAUX_PATCH) $(BUILD_DIR)/$(1).raw.frames $(BUILD_DIR)/$(1).frames
	$(FRAMES2BIT) --part_file $(DB_ROOT)/$(PART)/part.yaml --part_name $(PART) \
		--frm_file $(BUILD_DIR)/$(1).frames --output_file $(BUILD_DIR)/$(1).bit
	python3 $(BIT2ZYNQBIN) $(BUILD_DIR)/$(1).bit $$@
endef

$(eval $(call OPENXC7_FLOW,rx_ddc_udp,$(RX_DDC_SRCS),rx_ddc_udp_ps7_top,rx_ddc_udp/rx_ddc_udp_pynq_z1.xdc))
$(eval $(call OPENXC7_FLOW,vna_lockin,$(VNA_SRCS),vna_lockin_ps7_top,vna_lockin/vna_lockin_pynq_z1.xdc))
$(eval $(call OPENXC7_FLOW,p3_sync,$(P3_SYNC_SRCS),p3_sync_ps7_top,p3_sync/p3_sync_pynq_z1.xdc))

sim:
	@mkdir -p $(BUILD_DIR)
	iverilog -g2012 -Wall -o $(BUILD_DIR)/tb_p3_sync.vvp p3_sync/p3_sync_pulse_gen.v p3_sync/tb_p3_sync.v
	vvp $(BUILD_DIR)/tb_p3_sync.vvp
	iverilog -g2012 -Wall -o $(BUILD_DIR)/tb_vna_lockin.vvp vna_lockin/vna_trig_rom_1024x12.v vna_lockin/vna_lockin_core.v vna_lockin/vna_lockin_axi_top.v vna_lockin/tb_vna_lockin.v
	vvp $(BUILD_DIR)/tb_vna_lockin.vvp

clean:
	@test -n "$(BUILD_DIR)" && test "$(BUILD_DIR)" != "/"
	rm -rf "$(BUILD_DIR)"
