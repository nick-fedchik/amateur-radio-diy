/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note OR MIT */
#ifndef PYNQ_XADC_IQ_UAPI_H
#define PYNQ_XADC_IQ_UAPI_H

#ifdef __KERNEL__
#include <linux/ioctl.h>
#include <linux/types.h>
#else
#include <linux/types.h>
#include <sys/ioctl.h>
#endif

#define PYNQ_XADC_IQ_DEV_PATH        "/dev/pynq-xadc-iq"
#define PYNQ_XADC_IQ_IOC_MAGIC       'X'

/* Sequencer modes (Xilinx UG480 Table 3-3 / Ch. 4) */
#define PYNQ_XADC_MODE_SIMULTANEOUS  0U /* CONF1=0x4000: ADC-A(VAUX1) + ADC-B(VAUX9), 0.00 us skew */
#define PYNQ_XADC_MODE_SEQUENTIAL    1U /* CONF1=0x2000: single ADC-A MUX VAUX1->VAUX_Q, ~2.70 us skew */

#define PYNQ_XADC_MAX_PAIRS          16384U

struct pynq_xadc_iq_sample {
	__u16 raw_i12;     /* VAUX1 12-bit unipolar code (0..4095) */
	__u16 raw_q12;     /* VAUX_Q (9 or 6) 12-bit unipolar code (0..4095) */
};

struct pynq_xadc_iq_capture_req {
	__u32 mode;              /* in:  PYNQ_XADC_MODE_SIMULTANEOUS or PYNQ_XADC_MODE_SEQUENTIAL */
	__u32 num_pairs;         /* in:  1 .. PYNQ_XADC_MAX_PAIRS */
	__u32 q_vaux;            /* in:  9 (A1, simultaneous or seq) or 0,2..15 (e.g. 6=A2, seq only) */
	__u32 reserved_in;       /* in:  must be 0 */
	__u64 user_samples_ptr;  /* in:  pointer to struct pynq_xadc_iq_sample[num_pairs] */

	/* Hardware telemetry returned by kernel after burst completes (exact 64-byte ABI) */
	__u64 elapsed_ns;        /* out: measured monotonic duration of N-pair burst */
	__u32 dclk_hz;           /* out: PS7 XADCIF serial TCK frequency (50,000,000 Hz) */
	__u32 pair_dclk_cycles;  /* out: exact TCK periods per IQ pair (2 * (35 + IGAP) = 74) */
	__u32 nom_pair_rate_hz;  /* out: dclk_hz / pair_dclk_cycles (675,675 Hz at IGAP=2) */
	__u32 torn_pairs;        /* out: raw pre-sync mid-pair latch straddles observed in FIFO stream */
	__u32 fifo_underruns;    /* out: count of CFIFO empty transitions during burst */
	__u16 reg_conf1;         /* out: readback of XADC CONF1 (0x41) */
	__u16 reg_conf2;         /* out: readback of XADC CONF2 (0x42) */
	__u16 reg_seq00;         /* out: readback of XADC SEQ00 (0x48) */
	__u16 reg_seq01;         /* out: readback of XADC SEQ01 (0x49) */
	__u16 reg_temp_raw;      /* out: 12-bit die temperature code */
	__u16 sync_events;       /* out: EOS latch / straddle synchronization events applied */
};

#if !defined(__KERNEL__)
#if defined(__cplusplus) && __cplusplus >= 201103L
static_assert(sizeof(struct pynq_xadc_iq_capture_req) == 64U,
	      "pynq_xadc_iq_capture_req ABI must be 64 bytes");
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(struct pynq_xadc_iq_capture_req) == 64U,
	       "pynq_xadc_iq_capture_req ABI must be 64 bytes");
#endif
#endif

#define PYNQ_XADC_IQ_IOC_CAPTURE _IOWR(PYNQ_XADC_IQ_IOC_MAGIC, 1, struct pynq_xadc_iq_capture_req)

#endif /* PYNQ_XADC_IQ_UAPI_H */
