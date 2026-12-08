# Build system for PYNQ_SDR #4: Jetson AGX Orin (SM 8.7) & Ampere Workstation (SM 8.6)
CC       ?= gcc
NVCC     ?= /usr/local/cuda/bin/nvcc

# Auto-detect TensorRT 10.x headers & library (native on Jetson AGX Orin)
TRT_HDR := $(firstword $(wildcard /usr/include/aarch64-linux-gnu/NvInfer.h /usr/include/x86_64-linux-gnu/NvInfer.h /usr/include/NvInfer.h))
ifneq ($(TRT_HDR),)
TRT_NVFLAGS := -DHAVE_TENSORRT=1
TRT_LIBS    := -lnvinfer
else
TRT_NVFLAGS :=
TRT_LIBS    :=
endif

CFLAGS   := -std=c11 -O3 -Wall -Wextra -Werror -pedantic -pthread
NVFLAGS  := -std=c++17 -O3 $(TRT_NVFLAGS) \
            -gencode arch=compute_86,code=sm_86 \
            -gencode arch=compute_87,code=sm_87 \
            -Xcompiler "-Wall,-Wextra,-Werror"

BINS     := orin_pipeline_bench orin_sdr3_tx_sim

.PHONY: all sm87_strict clean

all: $(BINS)

orin_iq_rx_ingest.o: orin_iq_rx_ingest.c sdr3_orin_ring.h
	$(CC) $(CFLAGS) -c $< -o $@

orin_pipeline_main.o: orin_pipeline_main.c sdr3_orin_ring.h
	$(CC) $(CFLAGS) -c $< -o $@

orin_cufft_cfar_gpu.o: orin_cufft_cfar_gpu.cu sdr3_orin_ring.h
	$(NVCC) $(NVFLAGS) -c $< -o $@

orin_pipeline_bench: orin_pipeline_main.o orin_iq_rx_ingest.o orin_cufft_cfar_gpu.o
	$(NVCC) $(NVFLAGS) $^ -o $@ -lcufft $(TRT_LIBS) -lm -lpthread

orin_sdr3_tx_sim: orin_sdr3_tx_sim.c sdr3_orin_ring.h
	$(CC) $(CFLAGS) $< -o $@ -lm

# Standalone Jetson AGX Orin (-arch=sm_87) DoD compilation check
sm87_strict: orin_cufft_cfar_gpu.cu orin_iq_rx_ingest.c orin_pipeline_main.c sdr3_orin_ring.h
	$(CC) $(CFLAGS) -c orin_iq_rx_ingest.c -o /tmp/orin_ingest_sm87.o
	$(CC) $(CFLAGS) -c orin_pipeline_main.c -o /tmp/orin_main_sm87.o
	$(NVCC) -std=c++17 -O3 $(TRT_NVFLAGS) -arch=sm_87 -Xcompiler "-Wall,-Wextra,-Werror" \
		/tmp/orin_main_sm87.o /tmp/orin_ingest_sm87.o orin_cufft_cfar_gpu.cu \
		-o /tmp/orin_pipeline_sm87 -lcufft $(TRT_LIBS) -lm -lpthread
	rm -f /tmp/orin_ingest_sm87.o /tmp/orin_main_sm87.o /tmp/orin_pipeline_sm87

clean:
	rm -f *.o $(BINS)
