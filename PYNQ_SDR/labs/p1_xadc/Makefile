CC      ?= cc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra -Werror -pedantic -pthread
LDLIBS  := -lm

WAV_DIR ?= /tmp/pynq_sdr_wav_stimuli

YOCTO_BUILD ?= /home/mfedchyk/yocto/build-mainline
ARM_SYSROOT ?= $(YOCTO_BUILD)/tmp/work/pynq_z1-poky-linux-gnueabi/pynq-sdr-ring/1.0/recipe-sysroot
ARM_NAT     ?= $(YOCTO_BUILD)/tmp/work/pynq_z1-poky-linux-gnueabi/pynq-sdr-ring/1.0/recipe-sysroot-native
ARM_CC      ?= $(ARM_NAT)/usr/bin/arm-poky-linux-gnueabi/arm-poky-linux-gnueabi-gcc --sysroot=$(ARM_SYSROOT)
ARM_CFLAGS  ?= -std=c11 -O2 -Wall -Wextra -Werror -pedantic -pthread -march=armv7-a -mfpu=neon -mfloat-abi=hard

.PHONY: all arm kmod clean check wav push-mtp

all: xadc_iq_capture

xadc_iq_capture: xadc_iq_capture.c kmod/pynq_xadc_iq_uapi.h
	$(CC) $(CFLAGS) xadc_iq_capture.c -o $@ $(LDLIBS)

arm: xadc_iq_capture.arm kmod

xadc_iq_capture.arm: xadc_iq_capture.c kmod/pynq_xadc_iq_uapi.h
	PATH="$(ARM_NAT)/usr/bin/arm-poky-linux-gnueabi:$(ARM_NAT)/usr/bin:$$PATH" \
		$(ARM_CC) $(ARM_CFLAGS) xadc_iq_capture.c -o $@ $(LDLIBS)

kmod:
	$(MAKE) -C kmod

wav:
	python3 xadc_quadrature_wav_gen.py --out-dir "$(WAV_DIR)" --fs 48000 96000 --duration 15.0

push-mtp: wav
	@MTP_DEV=$$(gio mount -li | sed -nE 's/.*(mtp:\/\/[^[:space:]]+).*/\1/p' | head -n 1); \
	if [ -z "$$MTP_DEV" ]; then \
		echo "ERROR: No MTP phone detected via gio mount -li (wake/unlock phone USB File Transfer)" >&2; exit 1; \
	fi; \
	gio mount "$$MTP_DEV" 2>/dev/null || true; \
	GVFS_DIR="/run/user/$$(id -u)/gvfs/$$(echo "$$MTP_DEV" | sed -E 's|^mtp://([^/]+)/?$$|mtp:host=\1|')"; \
	STORAGE=$$(find "$$GVFS_DIR" -mindepth 1 -maxdepth 1 -type d 2>/dev/null | sort | head -n 1); \
	if [ -z "$$STORAGE" ]; then \
		echo "ERROR: Phone detected ($$MTP_DEV), but MTP storage is locked. Unlock phone screen and select File Transfer!" >&2; exit 2; \
	fi; \
	DEST="$$STORAGE/Music/PYNQ_SDR_IQ"; \
	mkdir -p "$$DEST"; \
	cp -v "$(WAV_DIR)"/*.wav "$$DEST/"; \
	echo "[PASS] Copied WAV stimuli to $$DEST"

check: all
	./xadc_iq_capture --self-test /tmp/xadc_seq.csv /tmp/xadc_sim.csv 10000
	python3 xadc_irr_analyze.py --skew-us 1.0 /tmp/xadc_seq.csv /tmp/xadc_sim.csv
	python3 xadc_quadrature_wav_gen.py --out-dir /tmp/xadc_wav_test --fs 48000 96000 --duration 0.25
	rm -rf /tmp/xadc_seq.csv /tmp/xadc_sim.csv /tmp/xadc_wav_test
	PYTHONPATH=. pytest -v test_xadc_irr.py

clean:
	rm -f xadc_iq_capture xadc_iq_capture.arm
	$(MAKE) -C kmod clean
