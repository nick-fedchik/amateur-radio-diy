/*
 * SPDX-License-Identifier: MIT
 *
 * Zynq-7020 XADC Dual-SAR Quadrature Capture & Self-Test Utility (#5)
 *   - Captures Xilinx 7-Series XADC (UG480) on VAUX1 (ChipKit A0) + VAUX9 (ChipKit A1)
 *     via Linux IIO sysfs (`/sys/bus/iio/devices/iio:device0`, `CONFIG_IO_STRICT_DEVMEM=y`
 *     compliant, zero `/dev/mem`) with Bank 35 RIOB33 analog pass-transistors enabled in
 *     frames `0x24a6`/`0x24a7`.
 *   - Includes deterministic `--self-test` mode generating quantized 12-bit SAR CSV captures
 *     at 500 kSPS/pair across 2/5/10/20 kHz to validate the IRR(f) analysis pipeline offline.
 */

#define _GNU_SOURCE

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <limits.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include "kmod/pynq_xadc_iq_uapi.h"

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

static int find_iio_vaux_attr(const char *iio_sysfs_dir,
                              const char *suffix,
                              char *out_path,
                              size_t out_sz) {
    DIR *d = opendir(iio_sysfs_dir);
    if (!d) {
        return -1;
    }
    size_t sfx_len = strlen(suffix);
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        size_t nlen = strlen(de->d_name);
        if (nlen > sfx_len &&
            strncmp(de->d_name, "in_voltage", 10u) == 0 &&
            strcmp(de->d_name + nlen - sfx_len, suffix) == 0) {
            int w = snprintf(out_path, out_sz, "%s/%s", iio_sysfs_dir, de->d_name);
            closedir(d);
            return (w > 0 && (size_t)w < out_sz) ? 0 : -1;
        }
    }
    closedir(d);
    return -1;
}

static int pread_u12(int fd, uint16_t *out_val) {
    char buf[32];
    ssize_t n = pread(fd, buf, sizeof(buf) - 1u, 0);
    if (n <= 0) {
        return -1;
    }
    buf[n] = '\0';
    char *endp = NULL;
    long v = strtol(buf, &endp, 10);
    if (endp == buf || v < 0L || v > 4095L) {
        return -1;
    }
    *out_val = (uint16_t)v;
    return 0;
}

static double read_sysfs_double(const char *dir, const char *attr, double fallback) {
    char path[PATH_MAX];
    if (snprintf(path, sizeof(path), "%s/%s", dir, attr) <= 0) {
        return fallback;
    }
    FILE *fp = fopen(path, "r");
    if (!fp) {
        return fallback;
    }
    double val = fallback;
    if (fscanf(fp, "%lf", &val) != 1) {
        val = fallback;
    }
    fclose(fp);
    return val;
}

/*
 * Linux IIO capture (`CONFIG_IO_STRICT_DEVMEM=y` compliant, zero `/dev/mem`):
 * Discovers `in_voltage*_vaux1_raw` (ChipKit A0) and a selectable Q channel —
 * by default `vaux9` (ChipKit A1, paired `ADC-A + ADC-B` channel in `xilinx-xadc-core.c`)
 * or e.g. `vaux6` (ChipKit A2, lower-bank `ADC-A` sequential MUX channel) —
 * on Yocto Linux 7.3.7 PREEMPT_RT (`xlnx,zynq-xadc-1.00.a` or `xlnx,axi-xadc-1.00.a` with
 * Bank 35 RIOB33 analog pass-transistors enabled in frames 0x24a6/0x24a7).
 */
static int capture_iio_xadc(const char *iio_sysfs_dir,
                            const char *q_chan_name,
                            size_t num_pairs,
                            const char *csv_path) {
    if (num_pairs == 0u) {
        fprintf(stderr, "ERROR: num_pairs must be >= 1\n");
        return 1;
    }
    if (!q_chan_name || q_chan_name[0] == '\0') {
        q_chan_name = "vaux9";
    }
    if (strcmp(q_chan_name, "vaux1") == 0) {
        fprintf(stderr, "ERROR: Q channel cannot be 'vaux1' (already used as I channel; use vaux9 or vaux6)\n");
        return 2;
    }
    char q_suffix[64];
    int sw = snprintf(q_suffix, sizeof(q_suffix), "_%s_raw", q_chan_name);
    if (sw <= 0 || (size_t)sw >= sizeof(q_suffix)) {
        fprintf(stderr, "ERROR: Invalid Q channel name '%s'\n", q_chan_name);
        return 1;
    }

    char vaux_i_path[PATH_MAX];
    char vaux_q_path[PATH_MAX];
    if (find_iio_vaux_attr(iio_sysfs_dir, "_vaux1_raw", vaux_i_path, sizeof(vaux_i_path)) < 0 ||
        find_iio_vaux_attr(iio_sysfs_dir, q_suffix, vaux_q_path, sizeof(vaux_q_path)) < 0) {
        fprintf(stderr, "ERROR: Could not locate vaux1/%s IIO channels under %s\n",
                q_chan_name, iio_sysfs_dir);
        return 1;
    }

    int fd_i = open(vaux_i_path, O_RDONLY | O_CLOEXEC);
    int fd_q = open(vaux_q_path, O_RDONLY | O_CLOEXEC);
    if (fd_i < 0 || fd_q < 0) {
        fprintf(stderr, "ERROR: open(%s / %s): %s\n", vaux_i_path, vaux_q_path, strerror(errno));
        if (fd_i >= 0) close(fd_i);
        if (fd_q >= 0) close(fd_q);
        return 1;
    }

    uint64_t *buf_t = (uint64_t *)calloc(num_pairs, sizeof(uint64_t));
    uint16_t *buf_i = (uint16_t *)calloc(num_pairs, sizeof(uint16_t));
    uint16_t *buf_q = (uint16_t *)calloc(num_pairs, sizeof(uint16_t));
    if (!buf_t || !buf_i || !buf_q) {
        free(buf_t);
        free(buf_i);
        free(buf_q);
        close(fd_i);
        close(fd_q);
        return 1;
    }

    double scale_mv = read_sysfs_double(iio_sysfs_dir, "in_voltage_scale", 0.244140625);
    double fs_hz    = read_sysfs_double(iio_sysfs_dir, "sampling_frequency", 961538.0);
    double t_raw    = read_sysfs_double(iio_sysfs_dir, "in_temp0_raw", 0.0);
    double t_off    = read_sysfs_double(iio_sysfs_dir, "in_temp0_offset", -2219.0);
    double t_scl    = read_sysfs_double(iio_sysfs_dir, "in_temp0_scale", 123.040771484);
    double die_c    = (t_raw + t_off) * t_scl / 1000.0;

    char scan_dir[PATH_MAX];
    snprintf(scan_dir, sizeof(scan_dir), "%s/scan_elements", iio_sysfs_dir);
    bool has_iio_kfifo = (access(scan_dir, R_OK) == 0);
    const char *pairing_mode = (strcmp(q_chan_name, "vaux9") == 0)
                                   ? "A0+A1 paired (ADC-A vaux1 + ADC-B vaux9)"
                                   : ((strcmp(q_chan_name, "vaux6") == 0)
                                      ? "A0+A2 single-ADC MUX (ADC-A sequential)"
                                      : "custom VAUX pair (sysfs sequential)");

    uint64_t t0_ns = xadc_monotonic_ns();
    for (size_t n = 0; n < num_pairs; ++n) {
        uint16_t ci = 0u, cq = 0u;
        uint64_t ts = xadc_monotonic_ns();
        if (pread_u12(fd_i, &ci) < 0 || pread_u12(fd_q, &cq) < 0) {
            fprintf(stderr, "ERROR: pread(vaux1/%s) failed at sample %zu\n", q_chan_name, n);
            free(buf_t);
            free(buf_i);
            free(buf_q);
            close(fd_i);
            close(fd_q);
            return 1;
        }
        buf_t[n] = ts - t0_ns;
        buf_i[n] = ci;
        buf_q[n] = cq;
    }
    uint64_t dt_ns = xadc_monotonic_ns() - t0_ns;
    close(fd_i);
    close(fd_q);

    FILE *fp = fopen(csv_path, "w");
    if (!fp) {
        fprintf(stderr, "ERROR: fopen(%s): %s\n", csv_path, strerror(errno));
        free(buf_t);
        free(buf_i);
        free(buf_q);
        return 1;
    }
    fprintf(fp, "sample_idx,t_ns,raw_i12,raw_q12\n");
    double sum_i = 0.0, sum_q = 0.0;
    for (size_t n = 0; n < num_pairs; ++n) {
        fprintf(fp, "%zu,%" PRIu64 ",%" PRIu16 ",%" PRIu16 "\n", n, buf_t[n], buf_i[n], buf_q[n]);
        sum_i += (double)buf_i[n];
        sum_q += (double)buf_q[n];
    }
    fclose(fp);

    double mean_i_mv = (sum_i / (double)num_pairs) * scale_mv;
    double mean_q_mv = (sum_q / (double)num_pairs) * scale_mv;
    double eff_sps   = (dt_ns > 0ULL) ? ((double)num_pairs * 1.0e9 / (double)dt_ns) : 0.0;
    printf("[XADC-IIO] Captured %zu vaux1/%s pairs (%s, kfifo=%s) via %s -> %s\n"
           "[XADC-IIO] ADC fs=%.0f Hz, sysfs pair rate=%.1f SPS, die_temp=%.2f C, "
           "mean(vaux1)=%.2f mV, mean(%s)=%.2f mV\n",
           num_pairs, q_chan_name, pairing_mode, has_iio_kfifo ? "yes" : "ps7-devc-sysfs",
           iio_sysfs_dir, csv_path, fs_hz, eff_sps, die_c, mean_i_mv, q_chan_name, mean_q_mv);

    free(buf_t);
    free(buf_i);
    free(buf_q);
    return 0;
}

static int write_sysfs_string(const char *path, const char *val) {
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        return -errno;
    }
    size_t len = strlen(val);
    ssize_t nw = write(fd, val, len);
    int saved = errno;
    close(fd);
    if (nw != (ssize_t)len) {
        return (nw < 0) ? -saved : -EIO;
    }
    return 0;
}

static void try_autoload_kmod(void) {
    if (access("/sys/bus/platform/drivers/pynq-xadc-iq", F_OK) == 0) {
        return;
    }
    const char *candidates[] = {
        "/tmp/pynq-xadc-iq.ko",
        "/lib/modules/7.3.7/extra/pynq-xadc-iq.ko",
        "kmod/pynq-xadc-iq.ko",
    };
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
        int fd = open(candidates[i], O_RDONLY | O_CLOEXEC);
        if (fd >= 0) {
            (void)syscall(SYS_finit_module, fd, "", 0);
            close(fd);
            if (access("/sys/bus/platform/drivers/pynq-xadc-iq", F_OK) == 0) {
                return;
            }
        }
    }
}

static volatile sig_atomic_t g_need_iio_restore = 0;

static void restore_iio_xadc_driver(void) {
    (void)write_sysfs_string("/sys/bus/platform/drivers/pynq-xadc-iq/unbind", "f8007100.adc");
    (void)write_sysfs_string("/sys/bus/platform/devices/f8007100.adc/driver_override", "\n");
    (void)write_sysfs_string("/sys/bus/platform/drivers/xadc/bind", "f8007100.adc");
    g_need_iio_restore = 0;
}

static void atexit_restore_iio(void) {
    if (g_need_iio_restore) {
        restore_iio_xadc_driver();
    }
}

static void sig_restore_handler(int signo) {
    if (g_need_iio_restore) {
        restore_iio_xadc_driver();
    }
    _exit(128 + signo);
}

/*
 * High-speed 675,675.68 SPS cycle-locked PS7 XADCIF capture (`pynq-xadc-iq.ko`):
 *   - Zero `/dev/mem` (`CONFIG_IO_STRICT_DEVMEM=y` compliant).
 *   - Temporarily binds `f8007100.adc` to `pynq-xadc-iq` via `driver_override` and
 *     unconditionally restores `xilinx-xadc` (`iio:device0`) on exit or SIGINT/SIGTERM.
 *   - Supports true UG480 `simultaneous` (`0x4000`, `0.00 us` dual-SAR skew) vs
 *     `sequential` (`0x2000`, `~2.70 us` single-SAR MUX skew on internal osc) A/B comparison.
 */
static int capture_kmod_xadc(const char *csv_path,
                             const char *mode_str,
                             size_t num_pairs,
                             uint32_t q_vaux) {
    if (num_pairs < 4u || num_pairs > PYNQ_XADC_MAX_PAIRS) {
        fprintf(stderr, "ERROR: num_pairs (%zu) must be in 4..%u\n",
                num_pairs, PYNQ_XADC_MAX_PAIRS);
        return 1;
    }

    uint32_t mode = PYNQ_XADC_MODE_SIMULTANEOUS;
    if (mode_str && mode_str[0] != '\0') {
        if (strcmp(mode_str, "simultaneous") == 0 || strcmp(mode_str, "sim") == 0) {
            mode = PYNQ_XADC_MODE_SIMULTANEOUS;
        } else if (strcmp(mode_str, "sequential") == 0 || strcmp(mode_str, "seq") == 0) {
            mode = PYNQ_XADC_MODE_SEQUENTIAL;
        } else {
            fprintf(stderr, "ERROR: Unknown kmod mode '%s' (expected simultaneous|sequential)\n",
                    mode_str);
            return 2;
        }
    }
    if (q_vaux == 1u || q_vaux > 15u ||
        (mode == PYNQ_XADC_MODE_SIMULTANEOUS && q_vaux != 9u)) {
        fprintf(stderr,
                "ERROR: Invalid q_vaux=%u for mode '%s' (simultaneous requires 9; sequential allows 0,2..15)\n",
                q_vaux, mode_str ? mode_str : "simultaneous");
        return 2;
    }

    /* Pin capture thread to CPU1 when available so CPU0 continues servicing GbE/PTP/SSH */
    long ncpus = sysconf(_SC_NPROCESSORS_ONLN);
    if (ncpus >= 2L) {
        cpu_set_t mask;
        CPU_ZERO(&mask);
        CPU_SET(1, &mask);
        (void)sched_setaffinity(0, sizeof(mask), &mask);
    }

    bool swapped_from_iio = false;
    if (access(PYNQ_XADC_IQ_DEV_PATH, F_OK) != 0) {
        try_autoload_kmod();
        if (access("/sys/bus/platform/drivers/pynq-xadc-iq", F_OK) != 0) {
            fprintf(stderr, "ERROR: pynq-xadc-iq.ko is not loaded (load /lib/modules/7.3.7/extra/pynq-xadc-iq.ko)\n");
            return 1;
        }
        (void)atexit(atexit_restore_iio);
        struct sigaction sa;
        memset(&sa, 0, sizeof(sa));
        sa.sa_handler = sig_restore_handler;
        sigemptyset(&sa.sa_mask);
        (void)sigaction(SIGINT, &sa, NULL);
        (void)sigaction(SIGTERM, &sa, NULL);

        g_need_iio_restore = 1;
        swapped_from_iio   = true;
        (void)write_sysfs_string("/sys/bus/platform/drivers/xadc/unbind", "f8007100.adc");
        int rc = write_sysfs_string("/sys/bus/platform/devices/f8007100.adc/driver_override",
                                    "pynq-xadc-iq");
        if (rc == 0) {
            rc = write_sysfs_string("/sys/bus/platform/drivers/pynq-xadc-iq/bind", "f8007100.adc");
        }
        if (rc != 0) {
            fprintf(stderr, "ERROR: Failed to bind f8007100.adc to pynq-xadc-iq (%s)\n",
                    strerror(-rc));
            restore_iio_xadc_driver();
            return 1;
        }
    }

    int ret = 1;
    int fd  = open(PYNQ_XADC_IQ_DEV_PATH, O_RDWR | O_CLOEXEC);
    struct pynq_xadc_iq_sample *samples = NULL;
    if (fd < 0) {
        fprintf(stderr, "ERROR: open(%s): %s\n", PYNQ_XADC_IQ_DEV_PATH, strerror(errno));
        goto cleanup;
    }

    samples = (struct pynq_xadc_iq_sample *)calloc(num_pairs, sizeof(*samples));
    if (!samples) {
        fprintf(stderr, "ERROR: calloc(%zu) failed\n", num_pairs);
        goto cleanup;
    }

    struct pynq_xadc_iq_capture_req req;
    memset(&req, 0, sizeof(req));
    req.mode             = mode;
    req.num_pairs        = (uint32_t)num_pairs;
    req.q_vaux           = q_vaux;
    req.user_samples_ptr = (uint64_t)(uintptr_t)samples;

    if (ioctl(fd, PYNQ_XADC_IQ_IOC_CAPTURE, &req) != 0) {
        fprintf(stderr, "ERROR: ioctl(PYNQ_XADC_IQ_IOC_CAPTURE): %s\n", strerror(errno));
        goto cleanup;
    }

    close(fd);
    fd = -1;
    if (swapped_from_iio) {
        restore_iio_xadc_driver();
        swapped_from_iio = false;
    }

    FILE *fp = fopen(csv_path, "w");
    if (!fp) {
        fprintf(stderr, "ERROR: fopen(%s): %s\n", csv_path, strerror(errno));
        goto cleanup;
    }
    fprintf(fp, "sample_idx,t_ns,raw_i12,raw_q12\n");

    double hw_rate_hz = (req.dclk_hz > 0u && req.pair_dclk_cycles > 0u)
                            ? ((double)req.dclk_hz / (double)req.pair_dclk_cycles)
                            : 675675.6756756756;
    double   sum_i = 0.0, sum_q = 0.0;
    uint16_t min_c = 4095u, max_c = 0u;
    for (size_t n = 0; n < num_pairs; ++n) {
        uint64_t t_ns = (uint64_t)llround(((double)n * 1.0e9) / hw_rate_hz);
        uint16_t ci   = samples[n].raw_i12;
        uint16_t cq   = samples[n].raw_q12;
        fprintf(fp, "%zu,%" PRIu64 ",%" PRIu16 ",%" PRIu16 "\n", n, t_ns, ci, cq);
        sum_i += (double)ci;
        sum_q += (double)cq;
        if (ci < min_c) min_c = ci;
        if (cq < min_c) min_c = cq;
        if (ci > max_c) max_c = ci;
        if (cq > max_c) max_c = cq;
    }
    if (ferror(fp) || fclose(fp) != 0) {
        fprintf(stderr, "ERROR: failed writing CSV '%s'\n", csv_path);
        goto cleanup;
    }

    double wall_sps  = (req.elapsed_ns > 0ULL)
                           ? ((double)num_pairs * 1.0e9 / (double)req.elapsed_ns)
                           : 0.0;
    double die_c     = ((double)req.reg_temp_raw * 503.975 / 4096.0) - 273.15;
    double mean_i_mv = (sum_i / (double)num_pairs) * (1000.0 / 4095.0);
    double mean_q_mv = (sum_q / (double)num_pairs) * (1000.0 / 4095.0);
    double min_mv    = (double)min_c * (1000.0 / 4095.0);
    double max_mv    = (double)max_c * (1000.0 / 4095.0);

    printf("[XADC-KMOD] Mode=%s | VAUX1+VAUX%u | N=%zu -> %s\n"
           "[XADC-KMOD] DCLK=%u Hz, pair_cycles=%u, hw_rate=%.2f SPS, wall_rate=%.2f SPS (%.3f ms)\n"
           "[XADC-KMOD] torn_pairs=%u, sync_events=%u, fifo_underruns=%u, die_temp=%.2f C\n"
           "[XADC-KMOD] DRP CONF1=0x%04x CONF2=0x%04x SEQ00=0x%04x SEQ01=0x%04x\n"
           "[XADC-KMOD] Bias I=%.2f mV, Q=%.2f mV | swing=[%.2f .. %.2f] mV\n",
           (mode == PYNQ_XADC_MODE_SIMULTANEOUS)
               ? "SIMULTANEOUS (0x4000, 0.00 us dual-SAR)"
               : "SEQUENTIAL (0x2000, ~2.70 us single-SAR MUX skew)",
           q_vaux, num_pairs, csv_path,
           req.dclk_hz, req.pair_dclk_cycles, hw_rate_hz, wall_sps, (double)req.elapsed_ns / 1.0e6,
           req.torn_pairs, req.sync_events, req.fifo_underruns, die_c,
           req.reg_conf1, req.reg_conf2, req.reg_seq00, req.reg_seq01,
           mean_i_mv, mean_q_mv, min_mv, max_mv);

    ret = 0;

cleanup:
    free(samples);
    if (fd >= 0) {
        close(fd);
    }
    if (swapped_from_iio) {
        restore_iio_xadc_driver();
    }
    return ret;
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

    if (argc >= 3 && strcmp(argv[1], "--kmod") == 0) {
        const char *out_csv  = argv[2];
        const char *mode_str = (argc > 3) ? argv[3] : "simultaneous";
        size_t      npairs   = 16384u;
        uint32_t    q_vaux   = 9u;
        if (argc > 4) {
            char *endp = NULL;
            errno = 0;
            unsigned long long v = strtoull(argv[4], &endp, 0);
            if (errno != 0 || endp == argv[4] || *endp != '\0') {
                fprintf(stderr, "ERROR: Invalid num_pairs '%s'\n", argv[4]);
                return 2;
            }
            npairs = (size_t)v;
        }
        if (argc > 5) {
            char *endp = NULL;
            errno = 0;
            unsigned long qv = strtoul(argv[5], &endp, 0);
            if (errno != 0 || endp == argv[5] || *endp != '\0' || qv > 15UL) {
                fprintf(stderr, "ERROR: Invalid q_vaux '%s'\n", argv[5]);
                return 2;
            }
            q_vaux = (uint32_t)qv;
        }
        return capture_kmod_xadc(out_csv, mode_str, npairs, q_vaux);
    }

    if (argc >= 3 && strcmp(argv[1], "--iio") == 0) {
        const char *out_csv = argv[2];
        size_t      npairs  = (argc > 3) ? (size_t)strtoull(argv[3], NULL, 0) : 4096u;
        const char *iio_dir = (argc > 4) ? argv[4] : "/sys/bus/iio/devices/iio:device0";
        const char *q_chan  = (argc > 5) ? argv[5] : "vaux9";
        return capture_iio_xadc(iio_dir, q_chan, npairs, out_csv);
    }

    fprintf(stderr,
            "Usage:\n"
            "  %s --self-test [seq_csv] [sim_csv] [freq_hz]\n"
            "  %s --kmod <out.csv> [simultaneous|sequential] [num_pairs=16384] [q_vaux=9]\n"
            "  %s --iio <out.csv> [num_pairs=4096] [iio_sysfs=/sys/bus/iio/devices/iio:device0] [q_chan=vaux9|vaux6]\n",
            argv[0], argv[0], argv[0]);
    return 2;
}
