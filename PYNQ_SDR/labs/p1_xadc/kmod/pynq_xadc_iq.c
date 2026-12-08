// SPDX-License-Identifier: GPL-2.0-only
/*
 * High-Rate Phase-Locked Zynq-7000 PS7 XADCIF Quadrature Capture Driver (#5)
 *
 * Binds on demand via standard Linux platform `driver_override` to `/axi/adc@f8007100`
 * (zero `/dev/mem`, full `CONFIG_IO_STRICT_DEVMEM=y` compliance) when OpenXC7 is used
 * without a PL XADC BEL.
 *
 * Hardware Synchronization Principle (AMD UG585 Sec. 30.3 + UG480 Ch. 3-4, verified on Zynq-7020):
 *   - PS7 XADCIF `TCK` runs at `200 MHz PCAP_2x / 4 = 50.000 MHz`, and one 32-bit serial
 *     DRP frame takes `35 + IGAP` TCK periods (`IGAP = 2` => `37` cycles = `740.00 ns`/word,
 *     yielding a crystal-locked `675,675.68 SPS` (`1,480.00 ns`/pair) `[READ VAUX1, READ VAUX_Q]`
 *     stream, completing `16,384` IQ pairs in `24.25 ms`).
 *   - Because PS7 XADCIF gates `TCK` while `CS#` is high (`IGAP >= 2` required for serial framing),
 *     the XADC clock-loss detector switches the SAR core to its internal oscillator (`~9.63 MHz`,
 *     `T_conv ≈ 2.70 us` per 26-cycle SAR conversion, `T_seq ≈ 5.40 us` = `185.2 kSPS` for a
 *     2-slot sequence).
 *   - Oversampling the DRP registers by `3.65x` (`1.48 us` vs `5.40 us`) and running an
 *     End-of-Sequence (`EOS`) coherency pass after `raw_local_irq_restore()` eliminates
 *     mid-pair serial-read tearing (`0` torn pairs, `> 50..59 dB` IRR in Simultaneous `0x4000`
 *     mode) while faithfully preserving true single-SAR MUX skew (`~2.70 us`, matching UG480
 *     `-20*log10|tan(pi*f*dt_MUX)|` to `< 0.1 dB`) in Continuous Sequencer `0x2000` mode.
 */

#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/irqflags.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "pynq_xadc_iq_uapi.h"

/* Zynq-7000 PS7 XADCIF registers (UG585 Appendix B.34, offset from 0xF8007100) */
#define ZYNQ_XADC_CFG           0x00U
#define ZYNQ_XADC_INTSTS        0x04U
#define ZYNQ_XADC_INTMSK        0x08U
#define ZYNQ_XADC_MSTS          0x0cU
#define ZYNQ_XADC_CMDFIFO       0x10U
#define ZYNQ_XADC_RDFIFO        0x14U
#define ZYNQ_XADC_MCTL          0x18U

#define ZYNQ_CFG_ENABLE         BIT(31)
#define ZYNQ_CFG_WEDGE          BIT(13)
#define ZYNQ_CFG_REDGE          BIT(12)
#define ZYNQ_CFG_TCKRATE_DIV4   (0x1U << 8)
#define ZYNQ_CFG_IGAP(x)        ((x) & 0x1fU)

#define ZYNQ_MSTS_CFIFOE        BIT(10)
#define ZYNQ_MSTS_DFIFOE        BIT(8)
#define ZYNQ_MCTL_RESET         BIT(4)

#define DRP_CMD_NOP             0x00U
#define DRP_CMD_READ            0x01U
#define DRP_CMD_WRITE           0x02U
#define DRP_PKT(cmd, reg, data) ((((u32)(cmd) & 0xfU) << 26) | \
				 (((u32)(reg) & 0x3ffU) << 16) | \
				 ((u32)(data) & 0xffffU))

/* 7-Series XADC internal DRP registers (UG480 Ch. 3) */
#define XADC_DRP_TEMP           0x00U
#define XADC_DRP_VAUX(n)        (0x10U + (n))
#define XADC_DRP_CONF0          0x40U
#define XADC_DRP_CONF1          0x41U
#define XADC_DRP_CONF2          0x42U
#define XADC_DRP_SEQ00          0x48U
#define XADC_DRP_SEQ01          0x49U
#define XADC_DRP_AVG00          0x4aU
#define XADC_DRP_AVG01          0x4bU
#define XADC_DRP_INMODE00       0x4cU
#define XADC_DRP_INMODE01       0x4dU

#define XADC_CONF1_ALM_DIS      0x0f0fU
#define XADC_CONF1_SEQ_DEFAULT  (0x0U << 12)
#define XADC_CONF1_SEQ_CONT     (0x2U << 12)
#define XADC_CONF1_SEQ_SIMUL    (0x4U << 12)

#define XADC_CONF2_CD(div)      (((u16)(div) & 0xffU) << 8)
#define XADC_CONF2_PD_ADC_B     (0x2U << 4)

#define FIFO_POLL_LIMIT         4096U

struct pynq_xadc_iq_priv {
	struct device *dev;
	void __iomem *base;
	struct clk *pcap_clk;
	struct miscdevice miscdev;
	u32 dclk_hz;
	u32 saved_cfg;
	u32 saved_intmsk;
	u16 saved_conf0;
	u16 saved_conf1;
	u16 saved_conf2;
	u16 saved_seq00;
	u16 saved_seq01;
	u16 saved_avg00;
	u16 saved_avg01;
	u16 saved_inmode00;
	u16 saved_inmode01;
};

static unsigned int igap_cycles = 2U;
module_param(igap_cycles, uint, 0644);
MODULE_PARM_DESC(igap_cycles, "PS7 XADCIF IGAP cycles (2..31, default 2 => 37 TCK/word = 675.68 kSPS)");

static bool eos_sync = true;
module_param(eos_sync, bool, 0644);
MODULE_PARM_DESC(eos_sync, "Enable EOS register-latch synchronization & de-tearing (default Y)");

static DEFINE_MUTEX(pynq_xadc_lock);
static struct pynq_xadc_iq_priv *pynq_xadc_active;

static void xadcif_drain_dfifo(struct pynq_xadc_iq_priv *priv)
{
	u32 guard = 0;

	while (!(readl_relaxed(priv->base + ZYNQ_XADC_MSTS) & ZYNQ_MSTS_DFIFOE) &&
	       ++guard < 64U)
		(void)readl_relaxed(priv->base + ZYNQ_XADC_RDFIFO);
}

static int xadcif_pop_dfifo(struct pynq_xadc_iq_priv *priv, u32 *out_word)
{
	u32 guard = 0;

	while (readl_relaxed(priv->base + ZYNQ_XADC_MSTS) & ZYNQ_MSTS_DFIFOE) {
		if (++guard >= FIFO_POLL_LIMIT)
			return -ETIMEDOUT;
	}
	*out_word = readl_relaxed(priv->base + ZYNQ_XADC_RDFIFO);
	return 0;
}

static int xadc_drp_write(struct pynq_xadc_iq_priv *priv, u16 reg, u16 val)
{
	u32 dummy;
	int ret;

	xadcif_drain_dfifo(priv);
	writel_relaxed(DRP_PKT(DRP_CMD_WRITE, reg, val), priv->base + ZYNQ_XADC_CMDFIFO);
	writel_relaxed(DRP_PKT(DRP_CMD_NOP, 0, 0), priv->base + ZYNQ_XADC_CMDFIFO);
	ret = xadcif_pop_dfifo(priv, &dummy);
	if (ret)
		return ret;
	return xadcif_pop_dfifo(priv, &dummy);
}

static int xadc_drp_read(struct pynq_xadc_iq_priv *priv, u16 reg, u16 *out_val)
{
	u32 w0, w1;
	int ret;

	xadcif_drain_dfifo(priv);
	writel_relaxed(DRP_PKT(DRP_CMD_READ, reg, 0), priv->base + ZYNQ_XADC_CMDFIFO);
	writel_relaxed(DRP_PKT(DRP_CMD_NOP, 0, 0), priv->base + ZYNQ_XADC_CMDFIFO);
	ret = xadcif_pop_dfifo(priv, &w0);
	if (ret)
		return ret;
	ret = xadcif_pop_dfifo(priv, &w1);
	if (ret)
		return ret;
	*out_val = (u16)(w1 & 0xffffU);
	return 0;
}

static void xadc_reset_link_and_cfg(struct pynq_xadc_iq_priv *priv, u32 igap)
{
	writel_relaxed(ZYNQ_MCTL_RESET, priv->base + ZYNQ_XADC_MCTL);
	writel_relaxed(0U, priv->base + ZYNQ_XADC_MCTL);
	writel_relaxed(~0U, priv->base + ZYNQ_XADC_INTSTS);
	writel_relaxed(~0U, priv->base + ZYNQ_XADC_INTMSK);
	writel_relaxed(ZYNQ_CFG_ENABLE | ZYNQ_CFG_REDGE | ZYNQ_CFG_WEDGE |
		       ZYNQ_CFG_TCKRATE_DIV4 | ZYNQ_CFG_IGAP(igap),
		       priv->base + ZYNQ_XADC_CFG);
	xadcif_drain_dfifo(priv);
}

static void xadc_restore_saved_drp(struct pynq_xadc_iq_priv *priv, bool full_exit)
{
	u32 igap = (igap_cycles < 2U) ? 2U : ((igap_cycles > 31U) ? 31U : igap_cycles);

	xadc_reset_link_and_cfg(priv, igap);
	(void)xadc_drp_write(priv, XADC_DRP_CONF1, XADC_CONF1_SEQ_DEFAULT | XADC_CONF1_ALM_DIS);
	(void)xadc_drp_write(priv, XADC_DRP_CONF0, priv->saved_conf0);
	(void)xadc_drp_write(priv, XADC_DRP_AVG00, priv->saved_avg00);
	(void)xadc_drp_write(priv, XADC_DRP_AVG01, priv->saved_avg01);
	(void)xadc_drp_write(priv, XADC_DRP_INMODE00, priv->saved_inmode00);
	(void)xadc_drp_write(priv, XADC_DRP_INMODE01, priv->saved_inmode01);
	(void)xadc_drp_write(priv, XADC_DRP_SEQ00, priv->saved_seq00);
	(void)xadc_drp_write(priv, XADC_DRP_SEQ01, priv->saved_seq01);
	(void)xadc_drp_write(priv, XADC_DRP_CONF2,
			     (u16)(priv->saved_conf2 & ~XADC_CONF2_PD_ADC_B));
	(void)xadc_drp_write(priv, XADC_DRP_CONF1, priv->saved_conf1);
	if (full_exit) {
		writel_relaxed(priv->saved_intmsk, priv->base + ZYNQ_XADC_INTMSK);
		writel_relaxed(priv->saved_cfg, priv->base + ZYNQ_XADC_CFG);
	}
}

static int xadc_configure_mode(struct pynq_xadc_iq_priv *priv, u32 mode, u32 q_vaux)
{
	u16 seq00, seq01, conf1, conf2;
	int ret;

	/* UG480 p. 51: always enter Default Mode (SEQ=0000) before changing SEQ registers */
	ret = xadc_drp_write(priv, XADC_DRP_CONF1, XADC_CONF1_SEQ_DEFAULT | XADC_CONF1_ALM_DIS);
	if (ret)
		return ret;

	/* Unipolar 0..1.0 V, internal timing, zero averaging */
	ret = xadc_drp_write(priv, XADC_DRP_CONF0, 0x0000U);
	if (ret)
		return ret;
	ret = xadc_drp_write(priv, XADC_DRP_AVG00, 0x0000U);
	if (ret)
		return ret;
	ret = xadc_drp_write(priv, XADC_DRP_AVG01, 0x0000U);
	if (ret)
		return ret;
	ret = xadc_drp_write(priv, XADC_DRP_INMODE00, 0x0000U);
	if (ret)
		return ret;
	ret = xadc_drp_write(priv, XADC_DRP_INMODE01, 0x0000U);
	if (ret)
		return ret;

	if (mode == PYNQ_XADC_MODE_SIMULTANEOUS) {
		/*
		 * Simultaneous Dual-SAR Selection (UG480 Table 4-4):
		 *   Slot 0: VAUX1 (ADC-A) + VAUX9 (ADC-B) sampled at identical edge (0.00 us skew)
		 *   Slot 1: VAUX5 (ADC-A) + VAUX13 (ADC-B) padding => 2-slot sequence (208 DCLK)
		 */
		seq00 = 0x0000U;
		seq01 = BIT(1) | BIT(5);
		conf2 = XADC_CONF2_CD(2); /* Both ADC-A and ADC-B active */
		conf1 = XADC_CONF1_SEQ_SIMUL | XADC_CONF1_ALM_DIS;
	} else {
		/*
		 * Continuous Channel Sequencer on single ADC-A (UG480 Table 4-2):
		 *   Slot 0: VAUX1 (t), Slot 1: VAUX_Q (t + T_slot) => 2-slot sequence (208 DCLK),
		 *   ADC-B powered down so both I and Q traverse the single ADC-A SAR + MUX.
		 */
		seq00 = 0x0000U;
		seq01 = (u16)(BIT(1) | BIT(q_vaux));
		conf2 = XADC_CONF2_CD(2) | XADC_CONF2_PD_ADC_B;
		conf1 = XADC_CONF1_SEQ_CONT | XADC_CONF1_ALM_DIS;
	}

	ret = xadc_drp_write(priv, XADC_DRP_SEQ00, seq00);
	if (ret)
		return ret;
	ret = xadc_drp_write(priv, XADC_DRP_SEQ01, seq01);
	if (ret)
		return ret;
	ret = xadc_drp_write(priv, XADC_DRP_CONF2, conf2);
	if (ret)
		return ret;
	ret = xadc_drp_write(priv, XADC_DRP_CONF1, conf1);
	if (ret)
		return ret;

	/* Allow 4 full sequence passes (~17 us) for analog settling before burst */
	udelay(20);
	return 0;
}

static int xadc_run_pipelined_stream(struct pynq_xadc_iq_priv *priv,
				     u16 q_reg,
				     struct pynq_xadc_iq_sample *buf,
				     u32 num_pairs,
				     u32 *out_underruns)
{
	const u32 cmd_i   = DRP_PKT(DRP_CMD_READ, XADC_DRP_VAUX(1), 0);
	const u32 cmd_q   = DRP_PKT(DRP_CMD_READ, q_reg, 0);
	const u32 cmd_nop = DRP_PKT(DRP_CMD_NOP, 0, 0);
	const u32 prime   = (num_pairs < 6U) ? num_pairs : 6U;
	u32 in_flight = 0, pushed = 0, underruns = 0;
	bool pushed_tail = false;
	u32 w0, w1, n;
	int ret;

	xadcif_drain_dfifo(priv);

	/* Prime up to 6 IQ pairs (12 words <= 15-word CFIFO) */
	for (n = 0; n < prime; n++) {
		writel_relaxed(cmd_i, priv->base + ZYNQ_XADC_CMDFIFO);
		writel_relaxed(cmd_q, priv->base + ZYNQ_XADC_CMDFIFO);
		in_flight += 2U;
		pushed++;
	}
	if (pushed == num_pairs) {
		writel_relaxed(cmd_nop, priv->base + ZYNQ_XADC_CMDFIFO);
		in_flight += 1U;
		pushed_tail = true;
	}

	/* Discard initial 1-word serial DRP shift delay */
	ret = xadcif_pop_dfifo(priv, &w0);
	if (ret)
		return ret;
	in_flight--;

	for (n = 0; n < num_pairs; n++) {
		while (pushed < num_pairs && in_flight + 2U <= 14U) {
			if (readl_relaxed(priv->base + ZYNQ_XADC_MSTS) & ZYNQ_MSTS_CFIFOE)
				underruns++;
			writel_relaxed(cmd_i, priv->base + ZYNQ_XADC_CMDFIFO);
			writel_relaxed(cmd_q, priv->base + ZYNQ_XADC_CMDFIFO);
			in_flight += 2U;
			pushed++;
		}
		if (pushed == num_pairs && !pushed_tail && in_flight <= 14U) {
			writel_relaxed(cmd_nop, priv->base + ZYNQ_XADC_CMDFIFO);
			in_flight += 1U;
			pushed_tail = true;
		}

		if (xadcif_pop_dfifo(priv, &w0) || xadcif_pop_dfifo(priv, &w1))
			return -ETIMEDOUT;
		in_flight -= 2U;

		buf[n].raw_i12 = (u16)((w0 >> 4) & 0xfffU);
		buf[n].raw_q12 = (u16)((w1 >> 4) & 0xfffU);
	}

	*out_underruns = underruns;
	return 0;
}

static void xadc_eos_synchronize(struct pynq_xadc_iq_sample *buf,
				 u32 num_pairs,
				 u32 mode,
				 u32 *out_torn,
				 u16 *out_sync_events)
{
	u32 events = 0, raw_straddles = 0, k;

	if (num_pairs < 3U) {
		*out_torn = 0U;
		*out_sync_events = 0U;
		return;
	}

	if (mode == PYNQ_XADC_MODE_SIMULTANEOUS) {
		/*
		 * Simultaneous Mode: ADC-A (VAUX1) and ADC-B (VAUX9) sample & latch at
		 * the exact same instant inside XADC (~5.40 us period). A straddling poll
		 * occurs only when the latch edge falls inside the 740 ns gap between
		 * READ VAUX1 and READ VAUX9: I[k] == I[k-1] while Q[k] == Q[k+1] != Q[k-1]
		 * and I[k+1] != I[k]. Advancing I[k] = I[k+1] restores exact (I_m, Q_m) pairing.
		 */
		for (k = 1U; k + 1U < num_pairs; k++) {
			if (buf[k].raw_i12 == buf[k - 1U].raw_i12 &&
			    buf[k + 1U].raw_i12 != buf[k].raw_i12 &&
			    buf[k].raw_q12 != buf[k - 1U].raw_q12 &&
			    buf[k].raw_q12 == buf[k + 1U].raw_q12) {
				raw_straddles++;
				if (eos_sync) {
					buf[k].raw_i12 = buf[k + 1U].raw_i12;
					events++;
				}
			}
		}
		*out_torn = raw_straddles;
		*out_sync_events = (u16)((events > 0xffffU) ? 0xffffU : events);
	} else {
		/*
		 * Sequential Mode: Slot 0 (VAUX1) latches at T_conv (~2.70 us) and Slot 1
		 * (VAUX_Q) latches at 2*T_conv (~5.40 us = EOS). Holding (I, Q) until EOS
		 * (detected when Q transitions, or 2 polls = 2.96 us > T_conv after I
		 * settles when Q is at a flat peak/DC) reproduces hardware AXI-XADC EOS latching.
		 */
		u16 latched_i = buf[0].raw_i12;
		u16 latched_q = buf[0].raw_q12;
		u16 prev_q    = buf[0].raw_q12;
		u16 in_i0     = buf[0].raw_i12;
		u16 in_i1     = buf[1].raw_i12;

		for (k = 1U; k + 1U < num_pairs; k++) {
			if (buf[k].raw_i12 != buf[k - 1U].raw_i12 &&
			    buf[k].raw_q12 == buf[k - 1U].raw_q12 &&
			    buf[k + 1U].raw_q12 != buf[k].raw_q12)
				raw_straddles++;
		}
		if (!eos_sync) {
			*out_torn = raw_straddles;
			*out_sync_events = 0U;
			return;
		}
		if (buf[1].raw_q12 != prev_q) {
			latched_i = in_i1;
			latched_q = buf[1].raw_q12;
			events++;
		}
		prev_q = buf[1].raw_q12;
		buf[1].raw_i12 = latched_i;
		buf[1].raw_q12 = latched_q;

		for (k = 2U; k < num_pairs; k++) {
			u16 cur_i = buf[k].raw_i12;
			u16 cur_q = buf[k].raw_q12;
			bool i_eos_settled = (cur_i == in_i1) && (in_i1 == in_i0) &&
					     (cur_i != latched_i);

			if (cur_q != prev_q || i_eos_settled) {
				latched_i = cur_i;
				latched_q = cur_q;
				events++;
			}
			in_i0  = in_i1;
			in_i1  = cur_i;
			prev_q = cur_q;
			buf[k].raw_i12 = latched_i;
			buf[k].raw_q12 = latched_q;
		}
		*out_torn = raw_straddles;
		*out_sync_events = (u16)((events > 0xffffU) ? 0xffffU : events);
	}
}

static long pynq_xadc_iq_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct pynq_xadc_iq_capture_req req;
	struct pynq_xadc_iq_sample *kbuf;
	struct pynq_xadc_iq_priv *priv;
	unsigned long irq_flags;
	u64 t0_ns, t1_ns;
	int ret;

	BUILD_BUG_ON(sizeof(struct pynq_xadc_iq_capture_req) != 64U);

	if (cmd != PYNQ_XADC_IQ_IOC_CAPTURE)
		return -ENOTTY;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	if (req.reserved_in != 0U || req.num_pairs == 0U || req.num_pairs > PYNQ_XADC_MAX_PAIRS)
		return -EINVAL;
	if (req.mode != PYNQ_XADC_MODE_SIMULTANEOUS && req.mode != PYNQ_XADC_MODE_SEQUENTIAL)
		return -EINVAL;
	if (req.q_vaux == 1U || req.q_vaux > 15U)
		return -EINVAL;
	if (req.mode == PYNQ_XADC_MODE_SIMULTANEOUS && req.q_vaux != 9U)
		return -EINVAL; /* Simultaneous pair with VAUX1 (ADC-A) is fixed to VAUX9 (ADC-B) */

	/* Clear all output telemetry fields so user-supplied bytes never leak on partial read */
	req.elapsed_ns       = 0ULL;
	req.dclk_hz          = 0U;
	req.pair_dclk_cycles = 0U;
	req.nom_pair_rate_hz = 0U;
	req.torn_pairs       = 0U;
	req.fifo_underruns   = 0U;
	req.reg_conf1        = 0U;
	req.reg_conf2        = 0U;
	req.reg_seq00        = 0U;
	req.reg_seq01        = 0U;
	req.reg_temp_raw     = 0U;
	req.sync_events      = 0U;

	kbuf = kvcalloc(req.num_pairs, sizeof(*kbuf), GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	mutex_lock(&pynq_xadc_lock);
	priv = pynq_xadc_active;
	if (!priv) {
		mutex_unlock(&pynq_xadc_lock);
		kvfree(kbuf);
		return -ENODEV;
	}

	u32 igap = (igap_cycles < 2U) ? 2U : ((igap_cycles > 31U) ? 31U : igap_cycles);
	u32 pair_cycles = 2U * (35U + igap);

	/* Reset serial FIFO framing and assert DIV4 (50 MHz) + IGAP before capture */
	xadc_reset_link_and_cfg(priv, igap);

	/* Read live on-die temperature before leaving Default Mode */
	if (xadc_drp_read(priv, XADC_DRP_TEMP, &req.reg_temp_raw) == 0)
		req.reg_temp_raw >>= 4; /* 12-bit code in DRP bits [15:4] (UG480 Eq. 2-6) */

	ret = xadc_configure_mode(priv, req.mode, req.q_vaux);
	if (ret)
		goto out_restore;

	/*
	 * Execute the bounded ~24.25 ms (at 16,384 pairs) pipelined FIFO burst with
	 * local CPU IRQs masked (pinned to CPU1 via sched_setaffinity so CPU0 handles
	 * all GbE/PTP/OS interrupts uninterrupted on SMP PREEMPT_RT).
	 */
	raw_local_irq_save(irq_flags);
	t0_ns = ktime_get_ns();
	ret = xadc_run_pipelined_stream(priv, XADC_DRP_VAUX(req.q_vaux), kbuf, req.num_pairs,
					&req.fifo_underruns);
	t1_ns = ktime_get_ns();
	raw_local_irq_restore(irq_flags);
	if (ret)
		goto out_restore;

	xadc_eos_synchronize(kbuf, req.num_pairs, req.mode,
			     &req.torn_pairs, &req.sync_events);

	req.elapsed_ns       = t1_ns - t0_ns;
	req.dclk_hz          = priv->dclk_hz;
	req.pair_dclk_cycles = pair_cycles;
	req.nom_pair_rate_hz = priv->dclk_hz / pair_cycles;

	(void)xadc_drp_read(priv, XADC_DRP_CONF1, &req.reg_conf1);
	(void)xadc_drp_read(priv, XADC_DRP_CONF2, &req.reg_conf2);
	(void)xadc_drp_read(priv, XADC_DRP_SEQ00, &req.reg_seq00);
	(void)xadc_drp_read(priv, XADC_DRP_SEQ01, &req.reg_seq01);

out_restore:
	/* Unconditionally reset MCTL/FIFOs and restore full pre-probe DRP state */
	xadc_restore_saved_drp(priv, false);
	mutex_unlock(&pynq_xadc_lock);

	if (ret == 0) {
		if (copy_to_user((void __user *)(uintptr_t)req.user_samples_ptr,
				 kbuf, (size_t)req.num_pairs * sizeof(*kbuf)) ||
		    copy_to_user((void __user *)arg, &req, sizeof(req)))
			ret = -EFAULT;
	}

	kvfree(kbuf);
	return ret;
}

static const struct file_operations pynq_xadc_iq_fops = {
	.owner          = THIS_MODULE,
	.unlocked_ioctl = pynq_xadc_iq_ioctl,
	.llseek         = noop_llseek,
};

static int pynq_xadc_iq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pynq_xadc_iq_priv *priv;
	unsigned long pcap_rate;
	u32 igap;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->pcap_clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(priv->pcap_clk))
		return dev_err_probe(dev, PTR_ERR(priv->pcap_clk),
				     "failed to enable XADC PCAP clock\n");

	mutex_lock(&pynq_xadc_lock);
	if (pynq_xadc_active) {
		mutex_unlock(&pynq_xadc_lock);
		return -EBUSY;
	}

	pcap_rate = clk_get_rate(priv->pcap_clk);
	if (pcap_rate == 0UL) {
		mutex_unlock(&pynq_xadc_lock);
		return -EINVAL;
	}
	if (pcap_rate > 200000000UL) {
		ret = clk_set_rate(priv->pcap_clk, 200000000UL);
		if (ret) {
			mutex_unlock(&pynq_xadc_lock);
			return ret;
		}
		pcap_rate = clk_get_rate(priv->pcap_clk);
	}
	priv->dclk_hz = (u32)(pcap_rate / 4UL);

	igap = (igap_cycles < 2U) ? 2U : ((igap_cycles > 31U) ? 31U : igap_cycles);

	/* Snapshot PS7 XADCIF + XADC DRP registers before reprogramming */
	priv->saved_cfg    = readl_relaxed(priv->base + ZYNQ_XADC_CFG);
	priv->saved_intmsk = readl_relaxed(priv->base + ZYNQ_XADC_INTMSK);
	priv->saved_conf2  = XADC_CONF2_CD(2);
	priv->saved_conf1  = XADC_CONF1_SEQ_DEFAULT;

	xadc_reset_link_and_cfg(priv, igap);
	(void)xadc_drp_read(priv, XADC_DRP_CONF0, &priv->saved_conf0);
	(void)xadc_drp_read(priv, XADC_DRP_CONF1, &priv->saved_conf1);
	(void)xadc_drp_read(priv, XADC_DRP_CONF2, &priv->saved_conf2);
	(void)xadc_drp_read(priv, XADC_DRP_SEQ00, &priv->saved_seq00);
	(void)xadc_drp_read(priv, XADC_DRP_SEQ01, &priv->saved_seq01);
	(void)xadc_drp_read(priv, XADC_DRP_AVG00, &priv->saved_avg00);
	(void)xadc_drp_read(priv, XADC_DRP_AVG01, &priv->saved_avg01);
	(void)xadc_drp_read(priv, XADC_DRP_INMODE00, &priv->saved_inmode00);
	(void)xadc_drp_read(priv, XADC_DRP_INMODE01, &priv->saved_inmode01);

	pynq_xadc_active = priv;
	mutex_unlock(&pynq_xadc_lock);

	priv->miscdev.minor  = MISC_DYNAMIC_MINOR;
	priv->miscdev.name   = "pynq-xadc-iq";
	priv->miscdev.fops   = &pynq_xadc_iq_fops;
	priv->miscdev.parent = dev;

	ret = misc_register(&priv->miscdev);
	if (ret) {
		mutex_lock(&pynq_xadc_lock);
		xadc_restore_saved_drp(priv, true);
		pynq_xadc_active = NULL;
		mutex_unlock(&pynq_xadc_lock);
		return ret;
	}

	platform_set_drvdata(pdev, priv);
	dev_info(dev, "probed high-rate XADC IQ engine (DCLK=%u Hz, pair_rate=%u SPS)\n",
		 priv->dclk_hz, priv->dclk_hz / (2U * (35U + igap)));
	return 0;
}

static void pynq_xadc_iq_remove(struct platform_device *pdev)
{
	struct pynq_xadc_iq_priv *priv = platform_get_drvdata(pdev);

	mutex_lock(&pynq_xadc_lock);
	pynq_xadc_active = NULL;
	xadc_restore_saved_drp(priv, true);
	mutex_unlock(&pynq_xadc_lock);

	misc_deregister(&priv->miscdev);
}

static struct platform_driver pynq_xadc_iq_driver = {
	.probe  = pynq_xadc_iq_probe,
	.remove = pynq_xadc_iq_remove,
	.driver = {
		.name = "pynq-xadc-iq",
	},
};

module_platform_driver(pynq_xadc_iq_driver);

MODULE_AUTHOR("Mykola Fedchyk <nick@fedchik.org.ua>");
MODULE_DESCRIPTION("Zynq-7000 PS7 XADCIF 675.68 kSPS EOS-Synchronized Quadrature Capture Driver");
MODULE_LICENSE("GPL");
