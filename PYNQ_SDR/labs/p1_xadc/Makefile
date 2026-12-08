CC      ?= cc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra -Werror -pedantic -pthread
LDLIBS  := -lm

.PHONY: all clean check

all: xadc_iq_capture

xadc_iq_capture: xadc_iq_capture.c
	$(CC) $(CFLAGS) $< -o $@ $(LDLIBS)

check: all
	./xadc_iq_capture --self-test /tmp/xadc_seq.csv /tmp/xadc_sim.csv 10000
	python3 xadc_irr_analyze.py /tmp/xadc_seq.csv /tmp/xadc_sim.csv
	rm -f /tmp/xadc_seq.csv /tmp/xadc_sim.csv
	PYTHONPATH=. pytest -v test_xadc_irr.py

clean:
	rm -f xadc_iq_capture
