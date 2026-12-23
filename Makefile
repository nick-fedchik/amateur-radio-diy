# ==============================================================================
# KiCad 11.0 Headless Build, Export & Strict Verification Makefile
# Stack: /home/mfedchyk/.local/bin/kicad11-cli + /home/mfedchyk/opt/kicad-11/venv/bin/python
# ==============================================================================

KICAD11_CLI ?= /home/mfedchyk/.local/bin/kicad11-cli
KICAD11_PY  ?= /home/mfedchyk/opt/kicad-11/venv/bin/python -u

RC_SCH_DIR   := Radio_Circuits/schematics
PYNQ_SCH_DIR := PYNQ_SDR/schematics

.PHONY: all libs projects dsp-plots verify

all: libs projects verify

libs:
	$(KICAD11_PY) $(RC_SCH_DIR)/radiocourse_lib11.py
	$(KICAD11_PY) $(PYNQ_SCH_DIR)/pynqsdr_lib11.py

projects: libs
	$(KICAD11_PY) $(RC_SCH_DIR)/build_p1_p2_kipy11.py
	$(KICAD11_PY) $(RC_SCH_DIR)/build_p3_kipy11.py
	$(KICAD11_PY) $(RC_SCH_DIR)/build_p4_p5_kipy11.py
	$(KICAD11_PY) $(PYNQ_SCH_DIR)/build_pynqsdr_kipy11.py

dsp-plots:
	python3 $(RC_SCH_DIR)/generate_part2_visuals.py
	python3 $(RC_SCH_DIR)/generate_part3_visuals.py
	python3 $(RC_SCH_DIR)/generate_part4_visuals.py
	python3 $(RC_SCH_DIR)/generate_part5_visuals.py
	python3 $(PYNQ_SCH_DIR)/generate_pynq_visuals.py

verify:
	$(KICAD11_PY) $(RC_SCH_DIR)/kipy_engine11.py --verify-repo
	python3 $(PYNQ_SCH_DIR)/netcheck11.py

