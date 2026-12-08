/*
 * SPDX-License-Identifier: MIT
 *
 * zynq_rx_ddc_streamer.c — PYNQ-Z1 S_AXI_HP0 Ring-Buffer DMA -> 1000BASE-T UDP Streamer (#1)
 *
 * Streams 4112-byte 0x53445233 frames from rx_ddc_udp_ps7_top to Jetson AGX Orin (UDP port 5004)
 * via Yocto Linux 7.3.7 PREEMPT_RT driver `/dev/pynq-sdr-ring` (`CONFIG_IO_STRICT_DEVMEM=y` safe,
 * zero `/dev/mem`):
 *   - 32 MiB `no-map` DDR3 carveout @ 0x1C000000 mapped via `pgprot_writecombine`
 *   - Interrupt-driven `poll(POLLIN)` on Zynq `IRQ_F2P[1]` (GIC SPI 30)
 *   - Hardware Q5.27 IEEE-1588 PHC (`/dev/ptp0`) nanosecond timestamps embedded in each frame
 *   - Batched `sendmmsg()` UDP transmission + strict `seq_id` & `ptp_timestamp_ns` audit
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "pynq_sdr_ring_uapi.h"

#define SDR3_MAGIC       0x53445233U
#define SUBCORE_RX_DDC   0x4444U /* "DD" in STATUS[31:16] */
#define FRAME_WORDS      1028U
#define FRAME_BYTES      4112U
#define SLOT_STRIDE      8192U
#define RING_SLOTS       1024U   /* 1024 * 8192 B = 8 MiB active window inside 32 MiB carveout */
#define IRQ_BATCH_FRAMES 8U      /* Coalesce 8 frames (~8.06 ms) per IRQ_F2P[1] wakeup */
#define SEND_BATCH       16U

/* Child AXI4-Lite register offsets inside rx_ddc_udp_axi_top (accessed via indirect gateway) */
#define REG_CTRL         0x00U
#define REG_CH0_INC      0x04U
#define REG_CH1_INC      0x08U
#define REG_CH2_INC      0x0CU
#define REG_CH3_INC      0x10U
#define REG_STIM_INC1    0x14U
#define REG_STIM_INC2    0x18U
#define REG_THRESH_CFG   0x1CU
#define REG_DMA_WR_CNT   0x28U
#define REG_AXIS_PKT_CNT 0x2CU

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t seq_id;
    uint8_t  ch_enable;
    uint8_t  wake_mask;
    uint64_t ptp_timestamp_ns;
    int16_t  iq_interleaved[2048];
} sdr3_udp_frame_t;

_Static_assert(sizeof(sdr3_udp_frame_t) == FRAME_BYTES, "SDR3 frame must be 4112 bytes");

static uint64_t mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static int run_self_test(void) {
    sdr3_udp_frame_t f;
    memset(&f, 0, sizeof(f));
    f.magic            = SDR3_MAGIC;
    f.seq_id           = 42U;
    f.ch_enable        = 0x0FU;
    f.wake_mask        = 0x03U;
    f.ptp_timestamp_ns = 1008246ULL;
    f.iq_interleaved[0] = -12345;
    f.iq_interleaved[1] =  23456;

    const uint8_t *raw = (const uint8_t *)&f;
    uint32_t w0 = 0, w1 = 0;
    memcpy(&w0, raw + 0, 4);
    memcpy(&w1, raw + 4, 4);
    if (w0 != SDR3_MAGIC || w1 != 0x030F002AU) {
        fprintf(stderr, "FAIL: header layout mismatch w0=0x%08x w1=0x%08x\n", w0, w1);
        return 1;
    }
    printf("[ZYNQ-STREAMER] Self-test PASS: sizeof(sdr3_udp_frame_t)=%zu, w0=0x%08x, w1=0x%08x\n",
           sizeof(f), w0, w1);
    return 0;
}

int main(int argc, char **argv) {
    if (argc == 2 && strcmp(argv[1], "--self-test") == 0) {
        return run_self_test();
    }

    /* Extract optional --pulse-period-ms <T> and --pulse-on-ms <Ton> flags (#4 Step 4) */
    double pulse_period_ms = 0.0;
    double pulse_on_ms     = 0.0;
    bool   has_period      = false;
    bool   has_on          = false;
    int    pos_argc        = 1;
    char  *pos_argv[16];
    pos_argv[0] = argv[0];
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--pulse-period-ms") == 0) {
            if (i + 1 >= argc) {
                fprintf(stderr, "ERROR: --pulse-period-ms requires a positive value in ms\n");
                return 2;
            }
            char *ep = NULL;
            errno = 0;
            pulse_period_ms = strtod(argv[++i], &ep);
            if (errno != 0 || ep == argv[i] || *ep != '\0' || !isfinite(pulse_period_ms) ||
                pulse_period_ms < 1.0 || pulse_period_ms > 60000.0) {
                fprintf(stderr, "ERROR: Invalid --pulse-period-ms '%s' (expected 1..60000 ms)\n",
                        argv[i]);
                return 2;
            }
            has_period = true;
        } else if (strcmp(argv[i], "--pulse-on-ms") == 0) {
            if (i + 1 >= argc) {
                fprintf(stderr, "ERROR: --pulse-on-ms requires a positive value in ms\n");
                return 2;
            }
            char *ep = NULL;
            errno = 0;
            pulse_on_ms = strtod(argv[++i], &ep);
            if (errno != 0 || ep == argv[i] || *ep != '\0' || !isfinite(pulse_on_ms) ||
                pulse_on_ms < 0.5 || pulse_on_ms > 60000.0) {
                fprintf(stderr, "ERROR: Invalid --pulse-on-ms '%s' (expected 0.5..60000 ms)\n",
                        argv[i]);
                return 2;
            }
            has_on = true;
        } else if (strncmp(argv[i], "--", 2) == 0) {
            fprintf(stderr, "ERROR: Unknown option '%s'\n", argv[i]);
            return 2;
        } else if (pos_argc < 16) {
            pos_argv[pos_argc++] = argv[i];
        }
    }
    if (has_period != has_on || (has_period && pulse_on_ms >= pulse_period_ms)) {
        fprintf(stderr,
                "ERROR: Specify both --pulse-period-ms T and --pulse-on-ms Ton with 0.5 <= Ton < T\n");
        return 2;
    }
    argc = pos_argc;
    argv = pos_argv;

    if (argc < 4) {
        fprintf(stderr,
                "Usage:\n"
                "  %s --self-test\n"
                "  %s <orin_ip> <port> <num_frames> [sdr_dev=/dev/pynq-sdr-ring] [ext_adc=0] [stim_inc1=0x38100000] [stim_inc2=0x27F80000] [--pulse-period-ms T --pulse-on-ms Ton]\n",
                argv[0], argv[0]);
        return 2;
    }

    const char *dst_ip = argv[1];
    char *endp = NULL;
    errno = 0;
    unsigned long port_ul = strtoul(argv[2], &endp, 0);
    if (errno != 0 || endp == argv[2] || *endp != '\0' || port_ul == 0UL || port_ul > 65535UL) {
        fprintf(stderr, "ERROR: Invalid UDP port '%s' (expected 1..65535)\n", argv[2]);
        return 2;
    }
    uint16_t    dst_port   = (uint16_t)port_ul;
    uint64_t    max_frames = strtoull(argv[3], NULL, 0);
    const char *sdr_dev    = (argc > 4) ? argv[4] : "/dev/pynq-sdr-ring";
    bool        ext_adc    = (argc > 5) ? (strtoul(argv[5], NULL, 0) != 0UL) : false;
    if (ext_adc && has_period) {
        fprintf(stderr, "ERROR: --pulse-period-ms/--pulse-on-ms applies to internal DDS stimulus (ext_adc=0)\n");
        return 2;
    }
    uint32_t    stim_inc1  = 0x38100000U;
    uint32_t    stim_inc2  = 0x27F80000U;
    if (argc > 6) {
        errno = 0;
        unsigned long v1 = strtoul(argv[6], &endp, 0);
        if (errno != 0 || endp == argv[6] || *endp != '\0' || v1 > 0xFFFFFFFFUL) {
            fprintf(stderr, "ERROR: Invalid stim_inc1 '%s' (expected 32-bit unsigned integer)\n", argv[6]);
            return 2;
        }
        stim_inc1 = (uint32_t)v1;
    }
    if (argc > 7) {
        errno = 0;
        unsigned long v2 = strtoul(argv[7], &endp, 0);
        if (errno != 0 || endp == argv[7] || *endp != '\0' || v2 > 0xFFFFFFFFUL) {
            fprintf(stderr, "ERROR: Invalid stim_inc2 '%s' (expected 32-bit unsigned integer)\n", argv[7]);
            return 2;
        }
        stim_inc2 = (uint32_t)v2;
    }

    int sdr_fd = open(sdr_dev, O_RDWR | O_CLOEXEC);
    if (sdr_fd < 0) {
        perror("open(sdr_dev)");
        return 1;
    }

    struct pynq_sdr_ring_info info;
    memset(&info, 0, sizeof(info));
    if (ioctl(sdr_fd, PYNQ_SDR_IOC_GET_INFO, &info) < 0) {
        perror("PYNQ_SDR_IOC_GET_INFO");
        close(sdr_fd);
        return 1;
    }

    struct pynq_sdr_ring_status st0;
    memset(&st0, 0, sizeof(st0));
    if (ioctl(sdr_fd, PYNQ_SDR_IOC_GET_STATUS, &st0) < 0) {
        perror("PYNQ_SDR_IOC_GET_STATUS");
        close(sdr_fd);
        return 1;
    }
    uint32_t subcore_id = (st0.status_reg >> 16) & 0xFFFFU;
    if (info.hw_id != PYNQ_SDR_RING_MAGIC_ID || subcore_id != SUBCORE_RX_DDC) {
        fprintf(stderr, "ERROR: Unexpected bitstream hw_id=0x%08x subcore=0x%04x (expected 0x%08x / 0x%04x)\n",
                info.hw_id, subcore_id, PYNQ_SDR_RING_MAGIC_ID, SUBCORE_RX_DDC);
        close(sdr_fd);
        return 1;
    }

    size_t ring_bytes = (size_t)RING_SLOTS * SLOT_STRIDE;
    if (ring_bytes > info.ring_size_bytes) {
        ring_bytes = info.ring_size_bytes;
    }
    uint32_t active_slots = (uint32_t)(ring_bytes / SLOT_STRIDE);

    void *ring_map = mmap(NULL, ring_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, sdr_fd, 0);
    if (ring_map == MAP_FAILED) {
        perror("mmap(/dev/pynq-sdr-ring)");
        close(sdr_fd);
        return 1;
    }

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        perror("socket");
        munmap(ring_map, ring_bytes);
        close(sdr_fd);
        return 1;
    }
    int sndbuf = 8 * 1024 * 1024;
    (void)setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
#ifdef IP_MTU_DISCOVER
    /* Allow single-packet 4112B Jumbo UDP on MTU>=4140 links AND transparent fragmentation on MTU 1500 */
    int pmtudisc = IP_PMTUDISC_DONT;
    (void)setsockopt(sock, IPPROTO_IP, IP_MTU_DISCOVER, &pmtudisc, sizeof(pmtudisc));
#endif

    struct sockaddr_in dst_addr;
    memset(&dst_addr, 0, sizeof(dst_addr));
    dst_addr.sin_family = AF_INET;
    dst_addr.sin_port   = htons(dst_port);
    if (inet_pton(AF_INET, dst_ip, &dst_addr.sin_addr) != 1) {
        fprintf(stderr, "Invalid destination IP: %s\n", dst_ip);
        close(sock);
        munmap(ring_map, ring_bytes);
        close(sdr_fd);
        return 1;
    }

    /* Stop any prior DMA run and pre-clear slot headers before arming */
    (void)ioctl(sdr_fd, PYNQ_SDR_IOC_STOP);
    for (uint32_t s = 0; s < active_slots; s++) {
        volatile uint32_t *hdr = (volatile uint32_t *)((uint8_t *)ring_map + (size_t)s * SLOT_STRIDE);
        hdr[0] = 0U;
    }

    /* Configure 4xDDC NCOs, stimulus/external AD9226 mux, and L1 wake threshold */
    if (pynq_sdr_app_wr32(sdr_fd, REG_CTRL,       0x00000008U) < 0 || /* sync_rst=1, stream_en=0 */
        pynq_sdr_app_wr32(sdr_fd, REG_CH0_INC,    0x28000000U) < 0 || /* 10.15625 MHz */
        pynq_sdr_app_wr32(sdr_fd, REG_CH1_INC,    0x38000000U) < 0 || /* 14.21875 MHz */
        pynq_sdr_app_wr32(sdr_fd, REG_CH2_INC,    0x1C000000U) < 0 || /*  7.109375 MHz */
        pynq_sdr_app_wr32(sdr_fd, REG_CH3_INC,    0x54000000U) < 0 || /* 21.328125 MHz */
        pynq_sdr_app_wr32(sdr_fd, REG_STIM_INC1,  stim_inc1)   < 0 || /* default: CH1 +15.87 kHz (bin +16) */
        pynq_sdr_app_wr32(sdr_fd, REG_STIM_INC2,  stim_inc2)   < 0 || /* default: CH0 -7.93 kHz  (bin -8)  */
        pynq_sdr_app_wr32(sdr_fd, REG_THRESH_CFG, 0x000F04B0U) < 0) {
        perror("pynq_sdr_app_wr32(config)");
        close(sock);
        munmap(ring_map, ring_bytes);
        close(sdr_fd);
        return 1;
    }

    struct pynq_sdr_ring_start start_cfg = {
        .ring_size_bytes = (uint32_t)ring_bytes,
        .target_bursts   = IRQ_BATCH_FRAMES,
        .rate_div        = 0U,
        .oneshot         = 0U,
    };
    if (ioctl(sdr_fd, PYNQ_SDR_IOC_START, &start_cfg) < 0) {
        perror("PYNQ_SDR_IOC_START");
        close(sock);
        munmap(ring_map, ring_bytes);
        close(sdr_fd);
        return 1;
    }

    uint32_t ctrl_run = ext_adc ? 0x00000001U  /* stream_en=1, use_int_stim=0 */
                                : 0x00000017U; /* stream_en=1, use_int_stim=1, noise_en=1, tone2_en=1 */
    if (pynq_sdr_app_wr32(sdr_fd, REG_CTRL, ctrl_run) < 0) {
        perror("pynq_sdr_app_wr32(REG_CTRL run)");
        (void)ioctl(sdr_fd, PYNQ_SDR_IOC_STOP);
        close(sock);
        munmap(ring_map, ring_bytes);
        close(sdr_fd);
        return 1;
    }

    printf("[ZYNQ-STREAMER] Started on %s (FCLK1=%" PRIu32 " Hz, ring=0x%08x+%zu KiB, PHC=/dev/ptp%d) -> %s:%u\n",
           sdr_dev, info.fclk1_hz, info.ring_phys_base, ring_bytes / 1024U,
           info.phc_index, dst_ip, dst_port);
    const bool     pulsed_mode     = (!ext_adc && pulse_period_ms > 0.0 &&
                                      pulse_on_ms > 0.0 && pulse_on_ms < pulse_period_ms);
    const uint64_t pulse_period_ns = pulsed_mode ? (uint64_t)(pulse_period_ms * 1.0e6) : 0ULL;
    const uint64_t pulse_on_ns     = pulsed_mode ? (uint64_t)(pulse_on_ms * 1.0e6) : 0ULL;
    bool           pulse_is_on     = true;
    uint64_t       pulse_toggles   = 0ULL;
    if (pulsed_mode) {
        printf("[ZYNQ-STREAMER] Pulsed RF burst mode: period=%.1f ms, on=%.1f ms (duty=%.1f%%)\n",
               pulse_period_ms, pulse_on_ms, 100.0 * pulse_on_ms / pulse_period_ms);
    }

    uint32_t rd_cnt        = 0U;
    uint64_t sent_tot      = 0ULL;
    uint64_t seq_gaps      = 0ULL;
    uint64_t ring_overruns = 0ULL;
    uint64_t bad_ptp       = 0ULL;
    uint16_t exp_seq       = 0U;
    uint64_t prev_ptp_ns   = 0ULL;
    uint64_t first_ptp_ns  = 0ULL;
    bool     seq_init      = false;
    uint64_t t_start_ns    = mono_ns();

    while (sent_tot < max_frames) {
        if (pulsed_mode) {
            uint64_t phase_ns = (mono_ns() - t_start_ns) % pulse_period_ns;
            bool     want_on  = (phase_ns < pulse_on_ns);
            if (want_on != pulse_is_on) {
                (void)pynq_sdr_app_wr32(sdr_fd, REG_STIM_INC1, want_on ? stim_inc1 : 0x00000000U);
                (void)pynq_sdr_app_wr32(sdr_fd, REG_CTRL,      want_on ? 0x00000017U : 0x00000003U);
                pulse_is_on = want_on;
                pulse_toggles++;
            }
        }
        struct pynq_sdr_ring_status st;
        if (ioctl(sdr_fd, PYNQ_SDR_IOC_GET_STATUS, &st) < 0) {
            perror("PYNQ_SDR_IOC_GET_STATUS");
            break;
        }
        uint32_t hw_wr = st.burst_count;
        uint32_t avail = hw_wr - rd_cnt;
        if (avail == 0U) {
            struct pollfd pfd = { .fd = sdr_fd, .events = POLLIN, .revents = 0 };
            int prc = poll(&pfd, 1, 2000);
            if (prc < 0) {
                if (errno == EINTR) continue;
                perror("poll(/dev/pynq-sdr-ring)");
                break;
            }
            if (prc == 0) {
                fprintf(stderr, "ERROR: Timeout waiting for IRQ_F2P[1] frame completion (burst_count=%u)\n",
                        hw_wr);
                ring_overruns++;
                break;
            }
            continue;
        }

        if (avail >= (active_slots - SEND_BATCH)) {
            ring_overruns++;
            rd_cnt = hw_wr - SEND_BATCH;
            avail  = SEND_BATCH;
        }
        if (avail > SEND_BATCH) {
            avail = SEND_BATCH;
        }
        if ((uint64_t)avail > (max_frames - sent_tot)) {
            avail = (uint32_t)(max_frames - sent_tot);
        }

        __atomic_thread_fence(__ATOMIC_ACQUIRE);

        struct mmsghdr msgs[SEND_BATCH];
        struct iovec   iovs[SEND_BATCH];
        memset(msgs, 0, sizeof(msgs));

        for (uint32_t i = 0; i < avail; i++) {
            uint8_t *slot_ptr = (uint8_t *)ring_map +
                                (size_t)((rd_cnt + i) & (active_slots - 1U)) * SLOT_STRIDE;
            sdr3_udp_frame_t hdr_copy;
            memcpy(&hdr_copy, slot_ptr, 16U);

            if (hdr_copy.magic != SDR3_MAGIC) {
                fprintf(stderr, "ERROR: Bad magic 0x%08x at frame %" PRIu32 "\n",
                        hdr_copy.magic, rd_cnt + i);
                (void)ioctl(sdr_fd, PYNQ_SDR_IOC_STOP);
                close(sock);
                munmap(ring_map, ring_bytes);
                close(sdr_fd);
                return 1;
            }
            if (seq_init) {
                if (hdr_copy.seq_id != exp_seq) {
                    seq_gaps += (uint16_t)(hdr_copy.seq_id - exp_seq);
                }
                if (hdr_copy.ptp_timestamp_ns <= prev_ptp_ns) {
                    bad_ptp++;
                }
            } else {
                first_ptp_ns = hdr_copy.ptp_timestamp_ns;
                seq_init     = true;
            }
            exp_seq     = (uint16_t)(hdr_copy.seq_id + 1U);
            prev_ptp_ns = hdr_copy.ptp_timestamp_ns;

            iovs[i].iov_base            = slot_ptr;
            iovs[i].iov_len             = FRAME_BYTES;
            msgs[i].msg_hdr.msg_name    = &dst_addr;
            msgs[i].msg_hdr.msg_namelen = sizeof(dst_addr);
            msgs[i].msg_hdr.msg_iov     = &iovs[i];
            msgs[i].msg_hdr.msg_iovlen  = 1U;
        }

        int n = sendmmsg(sock, msgs, avail, 0);
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == ENOBUFS) {
                continue;
            }
            perror("sendmmsg");
            break;
        }

        struct pynq_sdr_ring_status st_post;
        if (ioctl(sdr_fd, PYNQ_SDR_IOC_GET_STATUS, &st_post) == 0) {
            if ((st_post.burst_count - rd_cnt) > active_slots) {
                ring_overruns++;
            }
        }
        rd_cnt   += (uint32_t)n;
        sent_tot += (uint64_t)n;
    }

    uint64_t elapsed_ns = mono_ns() - t_start_ns;
    struct pynq_sdr_ring_status st_end;
    memset(&st_end, 0, sizeof(st_end));
    (void)ioctl(sdr_fd, PYNQ_SDR_IOC_GET_STATUS, &st_end);

    (void)pynq_sdr_app_wr32(sdr_fd, REG_CTRL, 0x00000008U);
    (void)ioctl(sdr_fd, PYNQ_SDR_IOC_STOP);

    double sec  = (double)elapsed_ns * 1e-9;
    double mbps = (sec > 0.0) ? ((double)sent_tot * (double)FRAME_BYTES * 8.0 / (sec * 1e6)) : 0.0;
    printf("[ZYNQ-STREAMER] Sent %" PRIu64 " frames (%" PRIu64 " bytes) in %.3f s (%.3f Mbit/s)\n"
           "[ZYNQ-STREAMER] irq_count=%" PRIu64 ", seq_gaps=%" PRIu64 ", ring_overruns=%" PRIu64
           ", bad_ptp=%" PRIu64 ", pulse_toggles=%" PRIu64 ", ptp_first=%" PRIu64 " ns, ptp_last=%" PRIu64 " ns\n",
           sent_tot, sent_tot * FRAME_BYTES, sec, mbps,
           (uint64_t)st_end.irq_count, seq_gaps, ring_overruns, bad_ptp, pulse_toggles,
           first_ptp_ns, prev_ptp_ns);

    close(sock);
    munmap(ring_map, ring_bytes);
    close(sdr_fd);
    return (sent_tot == max_frames && seq_gaps == 0ULL && ring_overruns == 0ULL && bad_ptp == 0ULL) ? 0 : 1;
}
