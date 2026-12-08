CC      ?= cc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra -Werror -pedantic -pthread

BINS    := orin_wake_irq_latency zynq_p3_sync_ctl

.PHONY: all clean check

all: $(BINS)

orin_wake_irq_latency: orin_wake_irq_latency.c
	$(CC) $(CFLAGS) $< -o $@

zynq_p3_sync_ctl: zynq_p3_sync_ctl.c ../../tools/pynq_sdr_ring_uapi.h
	$(CC) $(CFLAGS) $< -o $@

check: all
	./orin_wake_irq_latency --self-test 10000
	./zynq_p3_sync_ctl --self-test
	PYTHONPATH=. pytest -v test_vcd_signal_integrity.py

clean:
	rm -f $(BINS)
