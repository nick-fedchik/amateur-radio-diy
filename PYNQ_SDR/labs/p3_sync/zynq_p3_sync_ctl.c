/*
 * SPDX-License-Identifier: MIT
 *
 * PYNQ-Z1 1PPS + WAKE_IRQ Hardware Pulse Generator Controller (#3)
 *   - Uses Yocto Linux 7.3.7 PREEMPT_RT `/dev/pynq-sdr-ring` (`CONFIG_IO_STRICT_DEVMEM=y` safe,
 *     zero `/dev/mem`, zero Python) via `pynq_sdr_ring_uapi.h` indirect AXI4-Lite child gateway.
 *   - Supports `--status`, `--stop` (cold-check 0 V state), `--continuous`, and `--burst N`.
 *   - Includes `--self-test` validating register bit-packing and period math on any host.
 */

#define _GNU_SOURCE

#include "../../tools/pynq_sdr_ring_uapi.h"

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define P3_SYNC_MAGIC           0x50335359U /* "P3SY" */
#define P3_SYNC_SUBCORE_SY      0x5359U     /* "SY"   */
#define P3_SYNC_CLK_HZ          65000000ULL

#define REG_MAGIC               0x00U
#define REG_CTRL                0x04U
#define REG_STATUS              0x08U
#define REG_PPS_PERIOD          0x0CU
#define REG_PPS_WIDTH           0x10U
#define REG_WAKE_PERIOD         0x14U
#define REG_WAKE_WIDTH          0x18U
#define REG_TARGET_WAKE         0x1CU
#define REG_PPS_COUNT           0x20U
#define REG_WAKE_COUNT          0x24U
#define REG_CFAR_COUNT          0x28U
#define REG_LAST_RTT            0x2CU

#define CTRL_ENABLE             (1U << 0)
#define CTRL_BURST_MODE         (1U << 1)
#define CTRL_PPS_EN             (1U << 2)
#define CTRL_WAKE_EN            (1U << 3)
#define CTRL_CLR_COUNTERS       (1U << 4)

static uint32_t us_to_cycles_65m(double us) {
    if (us <= 0.0) {
        return 2U;
    }
    double cyc = us * 65.0;
    if (cyc < 2.0) {
        return 2U;
    }
    if (cyc > 4294967295.0) {
        return 0xFFFFFFFFU;
    }
    return (uint32_t)(cyc + 0.5);
}

static int wr32_checked(int fd, uint32_t offset, uint32_t value) {
    if (pynq_sdr_app_wr32(fd, offset, value) < 0) {
        fprintf(stderr, "[P3-SYNC-CTL] pynq_sdr_app_wr32(0x%02x, 0x%08x) failed: %s\n",
                offset, value, strerror(errno));
        return -1;
    }
    return 0;
}

static int run_self_test(void) {
    if (us_to_cycles_65m(1000.0) != 65000U) {
        fprintf(stderr, "FAIL: 1000 us != 65000 cycles\n");
        return 1;
    }
    if (us_to_cycles_65m(10.0) != 650U) {
        fprintf(stderr, "FAIL: 10 us != 650 cycles\n");
        return 1;
    }
    if (us_to_cycles_65m(1000000.0) != 65000000U) {
        fprintf(stderr, "FAIL: 1 s != 65000000 cycles\n");
        return 1;
    }
    if (PYNQ_SDR_RING_MAGIC_ID != 0x53445231U ||
        sizeof(struct pynq_sdr_reg_io) != 8U ||
        sizeof(struct pynq_sdr_ring_info) != 32U ||
        sizeof(struct pynq_sdr_ring_status) != 32U ||
        (REG_LAST_RTT & 0x3U) != 0U ||
        REG_LAST_RTT > 0x3CU) {
        fprintf(stderr, "FAIL: pynq_sdr_ring_uapi.h ABI / register alignment mismatch\n");
        return 1;
    }
    printf("[P3-SYNC-CTL] self-test PASS (65.000 MHz cycle conversion & UAPI ABI verified)\n");
    return 0;
}

static int dump_status(int fd) {
    struct pynq_sdr_ring_info   info;
    struct pynq_sdr_ring_status st;
    memset(&info, 0, sizeof(info));
    memset(&st, 0, sizeof(st));
    if (ioctl(fd, PYNQ_SDR_IOC_GET_INFO, &info) < 0 ||
        ioctl(fd, PYNQ_SDR_IOC_GET_STATUS, &st) < 0) {
        perror("ioctl(PYNQ_SDR_IOC_GET_INFO/STATUS)");
        return 1;
    }

    uint32_t magic = 0U, ctrl = 0U, status = 0U;
    uint32_t pps_p = 0U, pps_w = 0U, wake_p = 0U, wake_w = 0U, target = 0U;
    uint32_t pps_c = 0U, wake_c = 0U, cfar_c = 0U, rtt_cyc = 0U;

    if (pynq_sdr_app_rd32(fd, REG_MAGIC, &magic) < 0 ||
        pynq_sdr_app_rd32(fd, REG_CTRL, &ctrl) < 0 ||
        pynq_sdr_app_rd32(fd, REG_STATUS, &status) < 0 ||
        pynq_sdr_app_rd32(fd, REG_PPS_PERIOD, &pps_p) < 0 ||
        pynq_sdr_app_rd32(fd, REG_PPS_WIDTH, &pps_w) < 0 ||
        pynq_sdr_app_rd32(fd, REG_WAKE_PERIOD, &wake_p) < 0 ||
        pynq_sdr_app_rd32(fd, REG_WAKE_WIDTH, &wake_w) < 0 ||
        pynq_sdr_app_rd32(fd, REG_TARGET_WAKE, &target) < 0 ||
        pynq_sdr_app_rd32(fd, REG_PPS_COUNT, &pps_c) < 0 ||
        pynq_sdr_app_rd32(fd, REG_WAKE_COUNT, &wake_c) < 0 ||
        pynq_sdr_app_rd32(fd, REG_CFAR_COUNT, &cfar_c) < 0 ||
        pynq_sdr_app_rd32(fd, REG_LAST_RTT, &rtt_cyc) < 0) {
        perror("pynq_sdr_app_rd32");
        return 1;
    }

    uint16_t subcore = (uint16_t)((st.status_reg >> 16) & 0xFFFFU);
    if (magic != P3_SYNC_MAGIC || subcore != P3_SYNC_SUBCORE_SY) {
        fprintf(stderr, "[P3-SYNC-CTL] Unexpected FPGA core: magic=0x%08x (expected 0x%08x), subcore=0x%04x\n",
                magic, P3_SYNC_MAGIC, (unsigned)subcore);
        return 1;
    }

    printf("=== PYNQ-Z1 #3 Heterogeneous Sync Generator Status ===\n");
    printf("  FPGA ID / Subcore : 0x%08x / 0x%04x (\"SY\"), FCLK1=%u Hz\n",
           info.hw_id, (unsigned)subcore, info.fclk1_hz);
    printf("  Child Magic       : 0x%08x (\"P3SY\")\n", magic);
    printf("  CTRL / STATUS     : 0x%08x / 0x%08x (enable=%u, burst_mode=%u, burst_done=%u)\n",
           ctrl, status, ctrl & 1U, (ctrl >> 1) & 1U, (status >> 2) & 1U);
    printf("  1PPS (T16 / IO10) : period=%" PRIu32 " cyc (%.6f s), width=%" PRIu32 " cyc (%.3f ms), emitted=%" PRIu32 "\n",
           pps_p, (double)pps_p / 65e6, pps_w, (double)pps_w / 65e3, pps_c);
    printf("  WAKE (V18 / IO9)  : period=%" PRIu32 " cyc (%.3f us), width=%" PRIu32 " cyc (%.3f us), emitted=%" PRIu32 " / target=%" PRIu32 "\n",
           wake_p, (double)wake_p / 65.0, wake_w, (double)wake_w / 65.0, wake_c, target);
    printf("  CFAR (U17 / IO7)  : captured=%" PRIu32 ", last_rtt=%" PRIu32 " cyc (%.3f us)\n",
           cfar_c, rtt_cyc, (double)rtt_cyc / 65.0);
    return 0;
}

int main(int argc, char **argv) {
    const char *dev_path   = "/dev/pynq-sdr-ring";
    bool        do_status  = false;
    bool        do_stop    = false;
    bool        do_cont    = false;
    bool        do_wait    = false;
    uint32_t    burst_n    = 0U;
    double      wake_khz   = 1.0;
    double      wake_w_us  = 10.0;

    if (argc == 2 && strcmp(argv[1], "--self-test") == 0) {
        return run_self_test();
    }

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--sdr-dev") == 0 && i + 1 < argc) {
            dev_path = argv[++i];
        } else if (strcmp(argv[i], "--status") == 0) {
            do_status = true;
        } else if (strcmp(argv[i], "--stop") == 0) {
            do_stop = true;
        } else if (strcmp(argv[i], "--continuous") == 0) {
            do_cont = true;
        } else if (strcmp(argv[i], "--wait") == 0) {
            do_wait = true;
        } else if (strcmp(argv[i], "--burst") == 0 && i + 1 < argc) {
            char *endp = NULL;
            errno = 0;
            unsigned long bn = strtoul(argv[++i], &endp, 0);
            if (errno != 0 || endp == argv[i] || *endp != '\0' || bn == 0UL || bn > 0xFFFFFFFFUL) {
                fprintf(stderr, "[P3-SYNC-CTL] Invalid --burst count '%s' (expected 1..2^32-1)\n",
                        argv[i]);
                return 2;
            }
            burst_n = (uint32_t)bn;
        } else if (strcmp(argv[i], "--wake-khz") == 0 && i + 1 < argc) {
            wake_khz = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--wake-width-us") == 0 && i + 1 < argc) {
            wake_w_us = strtod(argv[++i], NULL);
        } else {
            fprintf(stderr,
                    "Usage: %s [--self-test] [--sdr-dev /dev/pynq-sdr-ring]\n"
                    "          [--status | --stop | --continuous | --burst N [--wait]]\n"
                    "          [--wake-khz 1.0] [--wake-width-us 10.0]\n",
                    argv[0]);
            return 2;
        }
    }

    int fd = open(dev_path, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        perror(dev_path);
        return 1;
    }

    uint32_t magic = 0U;
    if (pynq_sdr_app_rd32(fd, REG_MAGIC, &magic) < 0 || magic != P3_SYNC_MAGIC) {
        fprintf(stderr, "[P3-SYNC-CTL] p3_sync core not loaded (magic=0x%08x, expected 0x%08x)\n",
                magic, P3_SYNC_MAGIC);
        close(fd);
        return 1;
    }

    int wr_err = 0;
    if (do_stop) {
        wr_err |= wr32_checked(fd, REG_CTRL, 0U);
    } else if (do_cont || burst_n > 0U) {
        uint32_t wake_period = us_to_cycles_65m(1000.0 / (wake_khz > 0.001 ? wake_khz : 1.0));
        uint32_t wake_width  = us_to_cycles_65m(wake_w_us);
        wr_err |= wr32_checked(fd, REG_CTRL, CTRL_CLR_COUNTERS);
        wr_err |= wr32_checked(fd, REG_PPS_PERIOD, 65000000U);
        wr_err |= wr32_checked(fd, REG_PPS_WIDTH, 6500000U);
        wr_err |= wr32_checked(fd, REG_WAKE_PERIOD, wake_period);
        wr_err |= wr32_checked(fd, REG_WAKE_WIDTH, wake_width);
        if (burst_n > 0U) {
            wr_err |= wr32_checked(fd, REG_TARGET_WAKE, burst_n);
            wr_err |= wr32_checked(fd, REG_CTRL, CTRL_ENABLE | CTRL_BURST_MODE | CTRL_PPS_EN | CTRL_WAKE_EN);
            if (wr_err == 0 && do_wait) {
                double est_s = (double)burst_n / ((wake_khz > 0.001 ? wake_khz : 1.0) * 1000.0);
                uint64_t max_polls = (uint64_t)((est_s + 2.0) * 500.0) + 100ULL;
                bool saw_done = false;
                for (uint64_t p = 0; p < max_polls; ++p) {
                    uint32_t st_reg = 0U;
                    if (pynq_sdr_app_rd32(fd, REG_STATUS, &st_reg) < 0) {
                        wr_err = 1;
                        break;
                    }
                    if (((st_reg >> 2) & 1U) != 0U) {
                        saw_done = true;
                        break;
                    }
                    struct timespec ts = { .tv_sec = 0, .tv_nsec = 2000000L };
                    nanosleep(&ts, NULL);
                }
                if (wr_err == 0 && !saw_done) {
                    fprintf(stderr,
                            "[P3-SYNC-CTL] ERROR: timed out waiting for burst_done (target=%" PRIu32 ")\n",
                            burst_n);
                    wr_err = 1;
                }
            }
        } else {
            wr_err |= wr32_checked(fd, REG_CTRL, CTRL_ENABLE | CTRL_PPS_EN | CTRL_WAKE_EN);
        }
    } else {
        do_status = true;
    }

    if (wr_err != 0) {
        close(fd);
        return 1;
    }

    int rc = 0;
    if (do_status || do_stop || do_cont || burst_n > 0U) {
        rc = dump_status(fd);
    }
    close(fd);
    return rc;
}
