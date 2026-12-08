/* SPDX-License-Identifier: MIT */
/*
 * Userspace ABI & Indirect AXI4-Lite Gateway Helpers for /dev/pynq-sdr-ring
 * Matches Yocto Linux 7.3.7 PREEMPT_RT driver pynq-sdr-ring.ko (openxc7,pynq-z1-sdr-ring-1.0).
 */
#ifndef PYNQ_SDR_RING_UAPI_H
#define PYNQ_SDR_RING_UAPI_H

#include <linux/ioctl.h>
#include <linux/types.h>
#include <stdint.h>
#include <sys/ioctl.h>

#define PYNQ_SDR_RING_MAGIC_ID  0x53445231U /* "SDR1" */

#define PYNQ_SDR_REG_ID             0x00U
#define PYNQ_SDR_REG_CTRL           0x04U
#define PYNQ_SDR_REG_STATUS         0x08U
#define PYNQ_SDR_REG_CLK_COUNT      0x0CU
#define PYNQ_SDR_REG_RING_BASE      0x10U
#define PYNQ_SDR_REG_RING_MASK      0x14U
#define PYNQ_SDR_REG_IRQ_EN         0x18U
#define PYNQ_SDR_REG_IRQ_STAT       0x1CU
#define PYNQ_SDR_REG_IRQ_TRIG       0x20U /* Indirect AXI-Lite cmd/rdata when bit[31]=1 */
#define PYNQ_SDR_REG_TARGET_BURSTS  0x24U
#define PYNQ_SDR_REG_WR_OFFSET      0x28U
#define PYNQ_SDR_REG_BURST_COUNT    0x2CU
#define PYNQ_SDR_REG_RATE_DIV       0x30U /* Indirect AXI-Lite wdata staging */
#define PYNQ_SDR_REG_PTP_NS_LO      0x34U
#define PYNQ_SDR_REG_PTP_NS_HI      0x38U
#define PYNQ_SDR_REG_PTP_ADDEND     0x3CU

#define PYNQ_SDR_APP_CMD_READ       0x80000000U
#define PYNQ_SDR_APP_CMD_WRITE      0xC0000000U

struct pynq_sdr_ring_info {
    __u32 hw_id;
    __u32 fclk1_hz;
    __u32 ring_phys_base;
    __u32 ring_size_bytes;
    __u32 afi0_rdchan_ctrl;
    __u32 afi0_wrchan_ctrl;
    __s32 phc_index;
    __u32 reserved;
};

struct pynq_sdr_ring_start {
    __u32 ring_size_bytes;
    __u32 target_bursts;
    __u32 rate_div;
    __u32 oneshot;
};

struct pynq_sdr_ring_status {
    __u32 status_reg;
    __u32 wr_offset;
    __u32 burst_count;
    __u32 clk_counter;
    __u64 irq_count;
    __u64 ptp_ns;
};

struct pynq_sdr_reg_io {
    __u32 offset;
    __u32 value;
};

#define PYNQ_SDR_IOC_MAGIC       'S'
#define PYNQ_SDR_IOC_GET_INFO    _IOR(PYNQ_SDR_IOC_MAGIC, 0x01, struct pynq_sdr_ring_info)
#define PYNQ_SDR_IOC_START       _IOW(PYNQ_SDR_IOC_MAGIC, 0x02, struct pynq_sdr_ring_start)
#define PYNQ_SDR_IOC_STOP        _IO(PYNQ_SDR_IOC_MAGIC,  0x03)
#define PYNQ_SDR_IOC_GET_STATUS  _IOR(PYNQ_SDR_IOC_MAGIC, 0x04, struct pynq_sdr_ring_status)
#define PYNQ_SDR_IOC_REG_READ    _IOWR(PYNQ_SDR_IOC_MAGIC, 0x05, struct pynq_sdr_reg_io)
#define PYNQ_SDR_IOC_REG_WRITE   _IOW(PYNQ_SDR_IOC_MAGIC, 0x06, struct pynq_sdr_reg_io)

static inline int pynq_sdr_reg_wr32(int fd, uint32_t offset, uint32_t value) {
    struct pynq_sdr_reg_io rio = { .offset = offset, .value = value };
    return ioctl(fd, PYNQ_SDR_IOC_REG_WRITE, &rio);
}

static inline int pynq_sdr_reg_rd32(int fd, uint32_t offset, uint32_t *out_value) {
    struct pynq_sdr_reg_io rio = { .offset = offset, .value = 0U };
    if (ioctl(fd, PYNQ_SDR_IOC_REG_READ, &rio) < 0) {
        return -1;
    }
    *out_value = rio.value;
    return 0;
}

static inline int pynq_sdr_app_wr32(int fd, uint32_t sub_off, uint32_t value) {
    if (pynq_sdr_reg_wr32(fd, PYNQ_SDR_REG_RATE_DIV, value) < 0) {
        return -1;
    }
    return pynq_sdr_reg_wr32(fd, PYNQ_SDR_REG_IRQ_TRIG,
                             PYNQ_SDR_APP_CMD_WRITE | (sub_off & 0x3CU));
}

static inline int pynq_sdr_app_rd32(int fd, uint32_t sub_off, uint32_t *out_value) {
    if (pynq_sdr_reg_wr32(fd, PYNQ_SDR_REG_IRQ_TRIG,
                          PYNQ_SDR_APP_CMD_READ | (sub_off & 0x3CU)) < 0) {
        return -1;
    }
    return pynq_sdr_reg_rd32(fd, PYNQ_SDR_REG_IRQ_TRIG, out_value);
}

#endif /* PYNQ_SDR_RING_UAPI_H */
