CC      ?= cc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra -Werror -pedantic -pthread

.PHONY: all clean check

all: orin_wake_irq_latency

orin_wake_irq_latency: orin_wake_irq_latency.c
	$(CC) $(CFLAGS) $< -o $@

check: all
	./orin_wake_irq_latency --self-test 10000
	PYTHONPATH=. pytest -v test_vcd_signal_integrity.py

clean:
	rm -f orin_wake_irq_latency
