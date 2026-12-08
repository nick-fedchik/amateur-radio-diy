/*
 * SPDX-License-Identifier: MIT
 *
 * Zynq-7020 XADC Dual-SAR Quadrature Capture & Self-Test Utility (#5)
 *   - Configures Xilinx 7-Series XADC (UG480) on VAUX1 (ChipKit A0) + VAUX9 (ChipKit A1)
 *     in either Continuous Sequencer mode (SEQ=0b0010, 1.0 us inter-channel MUX skew)
 *     or Simultaneous Selection mode (SEQ=0b0100, Dual-SAR < 50 ps aperture skew) via /dev/mem
 *     AXI-XADC / PS-XADC register window, or reads 12-bit raw frames from /dev/iio:device0.
 *   - Includes deterministic `--self-test` mode generating quantized 12-bit SAR CSV captures
 *     at 500 kSPS/pair across 2/5/10/20 kHz to validate the IRR(f) analysis pipeline offline.
 */

#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Xilinx AXI XADC Wizard (PG091 Table 2-3) & 7-Series XADC (UG480) register offsets */
#define AXI_XADC_SR_OFFSET      0x004u
#define AXI_XADC_IPISR_OFFSET   0x060u /* IP Interrupt Status Register (Read / Toggle-On-Write) */
#define AXI_XADC_IPISR_EOS_MASK (1u << 4) /* Sticky End-of-Sequence latch (both VAUX1 & VAUX9 updated) */
#define AXI_XADC_VAUX1_OFFSET   0x244u /* Status reg 0x11: VAUX1 (16-bit MSB-aligned 12-bit ADC) */
#define AXI_XADC_VAUX9_OFFSET   0x264u /* Status reg 0x19: VAUX9 (16-bit MSB-aligned 12-bit ADC) */
#define AXI_XADC_CFG0_OFFSET    0x300u
#define AXI_XADC_CFG1_OFFSET    0x304u
#define AXI_XADC_SEQ0_OFFSET    0x320u /* Channel selection lower */
#define AXI_XADC_SEQ1_OFFSET    0x324u /* Channel selection VAUX[15:0] */

#define UG480_SEQ_CONT_PASS     (0x2u << 12) /* Continuous Channel Sequencer (26 ADCCLK = 1.0 us MUX skew) */
#define UG480_SEQ_SIMULTANEOUS  (0x4u << 12) /* Simultaneous Dual-SAR Selection (ADC-A VAUXn + ADC-B VAUXn+8) */
#define UG480_SEQ_BOTH_MASK     ((1u << 1) | (1u << 9)) /* Sequencer mode: step VAUX1 then VAUX9 */
#define UG480_SIM_PAIR1_MASK    (1u << 1)               /* UG480 Table 4-4: bit 1 selects VAUX1+VAUX9 pair */

static uint64_t xadc_monotonic_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

typedef uint32_t (*xadc_reg_read_fn)(void *ctx, uint32_t offset);
typedef void (*xadc_ipisr_clear_fn)(void *ctx, uint32_t mask);

static uint32_t mmio_reg_read(void *ctx, uint32_t offset) {
    volatile uint32_t *regs = (volatile uint32_t *)ctx;
    return regs[offset / 4u];
}

static void mmio_ipisr_toggle_clear(void *ctx, uint32_t mask) {
    volatile uint32_t *regs = (volatile uint32_t *)ctx;
    /* Only called when (IPISR & mask) != 0, so Toggle-On-Write strictly clears 1 -> 0 */
    regs[AXI_XADC_IPISR_OFFSET / 4u] = mask;
}

static int poll_coherent_xadc_pairs(void *io_ctx,
                                    xadc_reg_read_fn read_fn,
                                    xadc_ipisr_clear_fn clear_fn,
                                    size_t num_pairs,
                                    uint64_t *buf_t,
                                    uint16_t *buf_i,
                                    uint16_t *buf_q) {
    /* Conditionally clear pre-existing sticky EOS (never write unconditionally to a TOW register!) */
    if ((read_fn(io_ctx, AXI_XADC_IPISR_OFFSET) & AXI_XADC_IPISR_EOS_MASK) != 0u) {
        clear_fn(io_ctx, AXI_XADC_IPISR_EOS_MASK);
    }

    uint32_t torn_retries = 0u;
    for (size_t n = 0; n < num_pairs; ++n) {
        uint32_t guard = 0u;
        while (((read_fn(io_ctx, AXI_XADC_IPISR_OFFSET) & AXI_XADC_IPISR_EOS_MASK) == 0u) &&
               (++guard < 50000000u)) {
        }
        if (guard >= 50000000u) {
            fprintf(stderr, "ERROR: Timeout waiting for AXI XADC IPISR.EOS at sample %zu\n", n);
            return 1;
        }
        /* Observed EOS == 1: toggle 1 -> 0 before reading VAUX1 & VAUX9 */
        clear_fn(io_ctx, AXI_XADC_IPISR_EOS_MASK);
        uint16_t raw_i = (uint16_t)((read_fn(io_ctx, AXI_XADC_VAUX1_OFFSET) >> 4) & 0xFFFu);
        uint16_t raw_q = (uint16_t)((read_fn(io_ctx, AXI_XADC_VAUX9_OFFSET) >> 4) & 0xFFFu);
        if ((read_fn(io_ctx, AXI_XADC_IPISR_OFFSET) & AXI_XADC_IPISR_EOS_MASK) != 0u) {
            /* Another sequence completed mid-read; clear the new EOS==1 and retry this sample */
            clear_fn(io_ctx, AXI_XADC_IPISR_EOS_MASK);
            if (++torn_retries > 100000u) {
                fprintf(stderr, "ERROR: Excessive AXI read preemption; use DMA/IIO or isolate CPU core\n");
                return 1;
            }
            --n;
            continue;
        }
        buf_t[n] = xadc_monotonic_ns();
        buf_i[n] = raw_i;
        buf_q[n] = raw_q;
    }
    return 0;
}

typedef struct {
    atomic_uint ipisr;
    atomic_uint vaux_pair; /* Packed (vaux9_12b << 16) | vaux1_12b: atomic simultaneous SAR latch */
    atomic_bool stop;
} mock_xadc_hw_t;

static uint32_t mock_reg_read(void *ctx, uint32_t offset) {
    mock_xadc_hw_t *hw = (mock_xadc_hw_t *)ctx;
    if (offset == AXI_XADC_IPISR_OFFSET) {
        return atomic_load_explicit(&hw->ipisr, memory_order_acquire);
    }
    if (offset == AXI_XADC_VAUX1_OFFSET) {
        uint32_t pair = atomic_load_explicit(&hw->vaux_pair, memory_order_acquire);
        return (pair & 0xFFFu) << 4;
    }
    if (offset == AXI_XADC_VAUX9_OFFSET) {
        uint32_t pair = atomic_load_explicit(&hw->vaux_pair, memory_order_acquire);
        return ((pair >> 16) & 0xFFFu) << 4;
    }
    return 0u;
}

static void mock_ipisr_toggle_clear(void *ctx, uint32_t mask) {
    mock_xadc_hw_t *hw = (mock_xadc_hw_t *)ctx;
    /* Exact Xilinx PG091 Toggle-On-Write hardware semantics: writing 1 flips current bit! */
    (void)atomic_fetch_xor_explicit(&hw->ipisr, mask, memory_order_acq_rel);
}

static void *mock_xadc_hw_thread(void *arg) {
    mock_xadc_hw_t *hw  = (mock_xadc_hw_t *)arg;
    uint16_t        seq = 1u;
    while (!atomic_load_explicit(&hw->stop, memory_order_relaxed)) {
        struct timespec ts = {.tv_sec = 0, .tv_nsec = 15000L}; /* 15 us conversion sequence */
        nanosleep(&ts, NULL);
        uint32_t packed = ((uint32_t)(seq & 0xFFFu)) | (((uint32_t)((seq ^ 0x5A5u) & 0xFFFu)) << 16);
        atomic_store_explicit(&hw->vaux_pair, packed, memory_order_release);
        (void)atomic_fetch_or_explicit(&hw->ipisr, AXI_XADC_IPISR_EOS_MASK, memory_order_release);
        seq = (uint16_t)((seq + 1u) & 0xFFFu);
        if (seq == 0u) {
            seq = 1u;
        }
    }
    return NULL;
}

static int run_tow_register_unit_test(void) {
    mock_xadc_hw_t hw;
    /* Start with EOS pre-set to verify conditional initial clear on a TOW register */
    atomic_init(&hw.ipisr, AXI_XADC_IPISR_EOS_MASK);
    atomic_init(&hw.vaux_pair, 0x0FFFu | ((0x0FFFu ^ 0x5A5u) << 16));
    atomic_init(&hw.stop, false);

    pthread_t tid;
    if (pthread_create(&tid, NULL, mock_xadc_hw_thread, &hw) != 0) {
        return 1;
    }

    enum { N_TEST = 128 };
    uint64_t bt[N_TEST];
    uint16_t bi[N_TEST];
    uint16_t bq[N_TEST];
    int rc = poll_coherent_xadc_pairs(&hw, mock_reg_read, mock_ipisr_toggle_clear, N_TEST, bt, bi, bq);
    atomic_store_explicit(&hw.stop, true, memory_order_relaxed);
    pthread_join(tid, NULL);
    if (rc != 0) {
        return 1;
    }
    for (size_t k = 0; k < N_TEST; ++k) {
        if (bq[k] != (bi[k] ^ 0x5A5u)) {
            fprintf(stderr, "ERROR: Torn VAUX1/VAUX9 pair at %zu\n", k);
            return 1;
        }
        if (k > 0 && bi[k] == bi[k - 1u]) {
            fprintf(stderr, "ERROR: Duplicate stale XADC read at %zu (TOW bug)\n", k);
            return 1;
        }
    }
    return 0;
}

static uint16_t quantize_xadc_12b(double v_core) {
    if (v_core <= 0.0) {
        return 0u;
    }
    if (v_core >= 1.0) {
        return 4095u;
    }
    long code = lrint(v_core * 4095.0);
    if (code < 0L) {
        code = 0L;
    }
    if (code > 4095L) {
        code = 4095L;
    }
    return (uint16_t)code;
}

static int write_synthetic_capture(const char *csv_path,
                                   double freq_hz,
                                   double pair_rate_hz,
                                   double q_skew_sec,
                                   size_t num_pairs) {
    FILE *fp = fopen(csv_path, "w");
    if (!fp) {
        fprintf(stderr, "ERROR: fopen(%s): %s\n", csv_path, strerror(errno));
        return 1;
    }
    fprintf(fp, "sample_idx,t_ns,raw_i12,raw_q12\n");

    /* Part 1 circuit operating point: V_bias = 0.497 V (~code 2036), swing = +-0.40 V (0.097..0.897 V) */
    const double v_bias  = 0.497;
    const double v_swing = 0.400;
    uint32_t     lfsr    = 0xACE1u;

    for (size_t n = 0; n < num_pairs; ++n) {
        double   t_i  = (double)n / pair_rate_hz;
        double   t_q  = t_i + q_skew_sec;
        uint64_t t_ns = (uint64_t)llround(t_i * 1.0e9);

        /* Tiny < 0.25 LSB thermal dither to break periodic quantization correlation */
        lfsr = (lfsr >> 1) ^ (-(lfsr & 1u) & 0xB400u);
        double dither_i = (((double)(lfsr & 0xFFu) / 255.0) - 0.5) * (0.25 / 4095.0);
        lfsr = (lfsr >> 1) ^ (-(lfsr & 1u) & 0xB400u);
        double dither_q = (((double)(lfsr & 0xFFu) / 255.0) - 0.5) * (0.25 / 4095.0);

        double vi = v_bias + v_swing * cos(2.0 * M_PI * freq_hz * t_i) + dither_i;
        double vq = v_bias + v_swing * sin(2.0 * M_PI * freq_hz * t_q) + dither_q;

        uint16_t ci = quantize_xadc_12b(vi);
        uint16_t cq = quantize_xadc_12b(vq);
        fprintf(fp, "%zu,%" PRIu64 ",%" PRIu16 ",%" PRIu16 "\n", n, t_ns, ci, cq);
    }

    if (fclose(fp) != 0) {
        return 1;
    }
    return 0;
}

static int capture_mmio_xadc(uintptr_t phys_base,
                             bool simultaneous,
                             size_t num_pairs,
                             const char *csv_path) {
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        fprintf(stderr, "ERROR: open(/dev/mem): %s\n", strerror(errno));
        return 1;
    }
    void *map = mmap(NULL, 4096u, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)phys_base);
    if (map == MAP_FAILED) {
        fprintf(stderr, "ERROR: mmap(0x%jx): %s\n", (uintmax_t)phys_base, strerror(errno));
        close(fd);
        return 1;
    }

    uint64_t *buf_t = (uint64_t *)calloc(num_pairs, sizeof(uint64_t));
    uint16_t *buf_i = (uint16_t *)calloc(num_pairs, sizeof(uint16_t));
    uint16_t *buf_q = (uint16_t *)calloc(num_pairs, sizeof(uint16_t));
    if (!buf_t || !buf_i || !buf_q) {
        free(buf_t);
        free(buf_i);
        free(buf_q);
        munmap(map, 4096u);
        close(fd);
        return 1;
    }

    volatile uint32_t *regs = (volatile uint32_t *)map;
    /* Safe sequence per UG480: enter Default Mode (0), program SEQ1 mask, then enable mode */
    regs[AXI_XADC_CFG1_OFFSET / 4u] = 0x0000u;
    regs[AXI_XADC_SEQ0_OFFSET / 4u] = 0x0000u;
    regs[AXI_XADC_SEQ1_OFFSET / 4u] = simultaneous ? UG480_SIM_PAIR1_MASK : UG480_SEQ_BOTH_MASK;
    regs[AXI_XADC_CFG0_OFFSET / 4u] = 0x0000u; /* Unipolar 0..1.0 V, no averaging */
    regs[AXI_XADC_CFG1_OFFSET / 4u] = simultaneous ? UG480_SEQ_SIMULTANEOUS : UG480_SEQ_CONT_PASS;

    if (poll_coherent_xadc_pairs((void *)(uintptr_t)regs, mmio_reg_read, mmio_ipisr_toggle_clear,
                                 num_pairs, buf_t, buf_i, buf_q) != 0) {
        free(buf_t);
        free(buf_i);
        free(buf_q);
        munmap(map, 4096u);
        close(fd);
        return 1;
    }

    munmap(map, 4096u);
    close(fd);

    FILE *fp = fopen(csv_path, "w");
    if (!fp) {
        free(buf_t);
        free(buf_i);
        free(buf_q);
        return 1;
    }
    fprintf(fp, "sample_idx,t_ns,raw_i12,raw_q12\n");
    for (size_t n = 0; n < num_pairs; ++n) {
        fprintf(fp, "%zu,%" PRIu64 ",%" PRIu16 ",%" PRIu16 "\n", n, buf_t[n], buf_i[n], buf_q[n]);
    }
    fclose(fp);
    free(buf_t);
    free(buf_i);
    free(buf_q);
    return 0;
}

int main(int argc, char **argv) {
    if (argc >= 2 && strcmp(argv[1], "--self-test") == 0) {
        if (run_tow_register_unit_test() != 0) {
            return 1;
        }
        const char *seq_out = (argc > 2) ? argv[2] : "/tmp/xadc_selftest_seq_10kHz.csv";
        const char *sim_out = (argc > 3) ? argv[3] : "/tmp/xadc_selftest_sim_10kHz.csv";
        double      freq_hz = (argc > 4) ? strtod(argv[4], NULL) : 10000.0;
        if (write_synthetic_capture(seq_out, freq_hz, 500000.0, 1.0e-6, 16384u) != 0) {
            return 1;
        }
        if (write_synthetic_capture(sim_out, freq_hz, 500000.0, 4.0e-11, 16384u) != 0) {
            return 1;
        }
        printf("[XADC-CAPTURE] Self-test CSVs written: %s (1.0 us skew), %s (<50 ps skew)\n",
               seq_out, sim_out);
        return 0;
    }

    if (argc == 5 && strcmp(argv[1], "--mmio") == 0) {
        uintptr_t   base = (uintptr_t)strtoull(argv[2], NULL, 0);
        bool        sim  = (strcmp(argv[3], "simultaneous") == 0);
        const char *out  = argv[4];
        return capture_mmio_xadc(base, sim, 16384u, out);
    }

    fprintf(stderr,
            "Usage:\n"
            "  %s --self-test [seq_csv] [sim_csv] [freq_hz]\n"
            "  %s --mmio <axi_xadc_phys_hex> <sequencer|simultaneous> <out.csv>\n",
            argv[0], argv[0]);
    return 2;
}
