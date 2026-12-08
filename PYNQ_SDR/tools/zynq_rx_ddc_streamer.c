/*
 * zynq_rx_ddc_streamer.c — PYNQ-Z1 S_AXI_HP0 Ring-Buffer DMA -> 1000BASE-T Jumbo UDP Streamer (#1)
 *
 * Streams 4112-byte 0x53445233 frames from rx_ddc_udp_ps7_top to Jetson AGX Orin (UDP port 5004)
 * using batched sendmmsg() from an S_AXI_HP0 physical DDR3 ring buffer (or MMIO spy readout),
 * auditing seq_id continuity across >= 10,000 frames.
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <netinet/in.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define SDR3_MAGIC       0x53445233U
#define FRAME_WORDS      1028U
#define FRAME_BYTES      4112U
#define SLOT_STRIDE      8192U
#define RING_SLOTS       256U
#define SEND_BATCH       16U

#define REG_CTRL         0x00U
#define REG_CH0_INC      0x04U
#define REG_CH1_INC      0x08U
#define REG_CH2_INC      0x0CU
#define REG_CH3_INC      0x10U
#define REG_STIM_INC1    0x14U
#define REG_STIM_INC2    0x18U
#define REG_THRESH_CFG   0x1CU
#define REG_RING_BASE    0x20U
#define REG_RING_MASK    0x24U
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

static inline void mmio_wr32(volatile uint32_t *base, uint32_t byte_off, uint32_t val) {
    base[byte_off >> 2] = val;
}

static inline uint32_t mmio_rd32(volatile const uint32_t *base, uint32_t byte_off) {
    return base[byte_off >> 2];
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
    if (argc < 4) {
        fprintf(stderr,
                "Usage:\n"
                "  %s --self-test\n"
                "  %s <orin_ip> <port> <num_frames> [reg_phys=0x40000000] [ring_phys=0x1e000000]\n"
                "Note: reserve ring_phys (2 MiB @ 0x1E000000) via kernel bootarg 'mem=480M'\n"
                "      or a Device Tree 'reserved-memory' no-map node before enabling S_AXI_HP0 DMA.\n",
                argv[0], argv[0]);
        return 2;
    }

    const char *dst_ip     = argv[1];
    uint16_t    dst_port   = (uint16_t)strtoul(argv[2], NULL, 0);
    uint64_t    max_frames = strtoull(argv[3], NULL, 0);
    off_t       reg_phys   = (argc > 4) ? (off_t)strtoull(argv[4], NULL, 0) : (off_t)0x40000000UL;
    off_t       ring_phys  = (argc > 5) ? (off_t)strtoull(argv[5], NULL, 0) : (off_t)0x1E000000UL;

    int mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (mem_fd < 0) {
        perror("open(/dev/mem)");
        return 1;
    }

    void *reg_map = mmap(NULL, 4096U, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd, reg_phys);
    if (reg_map == MAP_FAILED) {
        perror("mmap(reg_phys)");
        close(mem_fd);
        return 1;
    }

    size_t ring_bytes = (size_t)RING_SLOTS * SLOT_STRIDE;
    void *ring_map = mmap(NULL, ring_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd, ring_phys);
    if (ring_map == MAP_FAILED) {
        perror("mmap(ring_phys)");
        munmap(reg_map, 4096U);
        close(mem_fd);
        return 1;
    }

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        perror("socket");
        return 1;
    }
    int sndbuf = 8 * 1024 * 1024;
    (void)setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

    struct sockaddr_in dst_addr;
    memset(&dst_addr, 0, sizeof(dst_addr));
    dst_addr.sin_family = AF_INET;
    dst_addr.sin_port   = htons(dst_port);
    if (inet_pton(AF_INET, dst_ip, &dst_addr.sin_addr) != 1) {
        fprintf(stderr, "Invalid destination IP: %s\n", dst_ip);
        return 1;
    }

    volatile uint32_t *regs = (volatile uint32_t *)reg_map;
    mmio_wr32(regs, REG_CTRL,       0x00000008U); /* sync_rst=1 */
    mmio_wr32(regs, REG_CH0_INC,    0x28000000U);
    mmio_wr32(regs, REG_CH1_INC,    0x38000000U);
    mmio_wr32(regs, REG_CH2_INC,    0x1C000000U);
    mmio_wr32(regs, REG_CH3_INC,    0x54000000U);
    mmio_wr32(regs, REG_STIM_INC1,  0x38100000U);
    mmio_wr32(regs, REG_STIM_INC2,  0x27F80000U);
    mmio_wr32(regs, REG_THRESH_CFG, 0x000F04B0U);
    mmio_wr32(regs, REG_RING_BASE,  (uint32_t)ring_phys);
    mmio_wr32(regs, REG_RING_MASK,  RING_SLOTS - 1U);
    /* stream_en=1, use_int_stim=1, noise_en=1, sync_rst=0, tone2_en=1, dma_en=1 */
    mmio_wr32(regs, REG_CTRL,       0x00000037U);

    uint32_t rd_cnt        = 0;
    uint64_t sent_tot      = 0;
    uint64_t seq_gaps      = 0;
    uint64_t ring_overruns = 0;
    uint16_t exp_seq       = 0;
    bool     seq_init      = false;

    while (sent_tot < max_frames) {
        uint32_t hw_wr = mmio_rd32(regs, REG_DMA_WR_CNT);
        uint32_t avail = hw_wr - rd_cnt;
        if (avail == 0U) {
            struct timespec ts = { .tv_sec = 0, .tv_nsec = 100000L };
            nanosleep(&ts, NULL);
            continue;
        }
        if (avail >= (RING_SLOTS - SEND_BATCH)) {
            ring_overruns++;
            rd_cnt = hw_wr - SEND_BATCH;
            avail  = SEND_BATCH;
        }
        if (avail > SEND_BATCH) {
            avail = SEND_BATCH;
        }

        struct mmsghdr msgs[SEND_BATCH];
        struct iovec   iovs[SEND_BATCH];
        memset(msgs, 0, sizeof(msgs));

        for (uint32_t i = 0; i < avail; i++) {
            uint8_t *slot_ptr = (uint8_t *)ring_map + (((rd_cnt + i) & (RING_SLOTS - 1U)) * SLOT_STRIDE);
            const sdr3_udp_frame_t *frm = (const sdr3_udp_frame_t *)slot_ptr;
            if (frm->magic != SDR3_MAGIC) {
                fprintf(stderr, "Bad magic 0x%08x at frame %" PRIu32 "\n", frm->magic, rd_cnt + i);
                return 1;
            }
            if (seq_init && frm->seq_id != exp_seq) {
                seq_gaps += (uint16_t)(frm->seq_id - exp_seq);
            }
            seq_init = true;
            exp_seq  = (uint16_t)(frm->seq_id + 1U);

            iovs[i].iov_base            = slot_ptr;
            iovs[i].iov_len             = FRAME_BYTES;
            msgs[i].msg_hdr.msg_name    = &dst_addr;
            msgs[i].msg_hdr.msg_namelen = sizeof(dst_addr);
            msgs[i].msg_hdr.msg_iov     = &iovs[i];
            msgs[i].msg_hdr.msg_iovlen  = 1U;
        }

        int n = sendmmsg(sock, msgs, avail, 0);
        if (n < 0) {
            if (errno == EINTR) continue;
            perror("sendmmsg");
            return 1;
        }
        uint32_t hw_wr_post = mmio_rd32(regs, REG_DMA_WR_CNT);
        if ((hw_wr_post - rd_cnt) > RING_SLOTS) {
            ring_overruns++;
        }
        rd_cnt   += (uint32_t)n;
        sent_tot += (uint64_t)n;
    }

    mmio_wr32(regs, REG_CTRL, 0x00000008U);
    printf("[ZYNQ-STREAMER] Sent %" PRIu64 " frames (%" PRIu64 " bytes), seq_gaps=%" PRIu64
           ", ring_overruns=%" PRIu64 "\n",
           sent_tot, sent_tot * FRAME_BYTES, seq_gaps, ring_overruns);

    close(sock);
    munmap(ring_map, ring_bytes);
    munmap(reg_map, 4096U);
    close(mem_fd);
    return (seq_gaps == 0U && ring_overruns == 0U) ? 0 : 1;
}
