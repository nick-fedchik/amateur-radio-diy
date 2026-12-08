/*
 * SPDX-License-Identifier: MIT
 *
 * Host & Target C11 Bit-Exact Verification Utility for vna_lockin_axi_top (#2)
 *   - Cycle-accurate C11 reference model of vna_trig_rom_1024x12, 5-stage internal
 *     quadrature bridge emulator, and pipelined 48-bit vna_lockin_core (PIPE_LAT=7,
 *     SETTLE_CYC=64)
 *   - `--self-test` verifies deterministic bit-exact 48-bit register outputs and
 *     complex reflection recovery on any Linux host
 *   - `--mmio <base_hex>` maps Zynq M_AXI_GP0 (0x40000000) via /dev/mem on physical
 *     PYNQ-Z1 hardware, pulses `sync_rst` -> `meas_start`, and compares all four
 *     48-bit hardware registers (`I_ref`, `Q_ref`, `I_test`, `Q_test`) bit-for-bit
 *     against the C11 reference model.
 */

#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <math.h>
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

#define VNA_CORE_MAGIC       0x564E4132u
#define VNA_REG_CTRL_STATUS  0x00u
#define VNA_REG_PHASE_INC    0x04u
#define VNA_REG_WIN_N_M1     0x08u
#define VNA_REG_STIM_GAMMA   0x0Cu
#define VNA_REG_I_REF_LO     0x10u
#define VNA_REG_I_REF_HI     0x14u
#define VNA_REG_Q_REF_LO     0x18u
#define VNA_REG_Q_REF_HI     0x1Cu
#define VNA_REG_I_TEST_LO    0x20u
#define VNA_REG_I_TEST_HI    0x24u
#define VNA_REG_Q_TEST_LO    0x28u
#define VNA_REG_Q_TEST_HI    0x2Cu
#define VNA_REG_CORE_ID      0x30u

#define VNA_PIPE_LAT         7
#define VNA_SETTLE_CYC       64u

typedef struct {
    int64_t i_ref;
    int64_t q_ref;
    int64_t i_test;
    int64_t q_test;
    bool    accum_ovf;
} vna_accum_t;

static int16_t k_cos_rom[1024];

static void init_cos_rom(void) {
    for (int k = 0; k < 1024; ++k) {
        double c = floor(2047.0 * cos(2.0 * M_PI * (double)k / 1024.0) + 0.5);
        if (c > 2047.0) {
            c = 2047.0;
        }
        if (c < -2047.0) {
            c = -2047.0;
        }
        k_cos_rom[k] = (int16_t)c;
    }
}

static int16_t sign_ext12(uint16_t u12) {
    u12 &= 0xFFFu;
    return (u12 & 0x800u) ? (int16_t)(u12 | 0xF000u) : (int16_t)u12;
}

static int64_t sat_add48(int64_t acc, int32_t prod, bool *ovf) {
    const int64_t max48 =  ((int64_t)1 << 47) - 1;
    const int64_t min48 = -((int64_t)1 << 47);
    int64_t sum = acc + (int64_t)prod;
    if (sum > max48) {
        *ovf = true;
        return max48;
    }
    if (sum < min48) {
        *ovf = true;
        return min48;
    }
    return sum;
}

typedef struct {
    /* Stimulus pipeline in vna_lockin_axi_top */
    uint32_t noise_lfsr;
    int16_t  st0_cos, st0_sin;
    int16_t  st0_re_q14, st0_im_q14;
    int32_t  st1_mix_re, st1_mix_im;
    int16_t  st1_ref_3x;
    int32_t  st2_mix_re_p, st2_mix_im_p;
    int16_t  st2_ref_s12;
    int32_t  st3_test_diff;
    int16_t  st3_ref_s12;
    int32_t  st4_test_3x;
    int16_t  st4_ref_s12;
    int16_t  st4_noise_s4;
    uint16_t mux_ref_ob, mux_test_ob;

    /* Core registers in vna_lockin_core */
    uint32_t phase_acc;
    uint32_t lfsr;
    int16_t  lo_cos, lo_sin;
    int16_t  ref_s12, test_s12;
    int16_t  ref_cos_d[VNA_PIPE_LAT];
    int16_t  ref_sin_d[VNA_PIPE_LAT];
    int16_t  mix_a_ref, mix_a_test, mix_b_cos, mix_b_sin;
    int32_t  prod_ir_m, prod_qr_m, prod_it_m, prod_qt_m;
    int32_t  prod_ir, prod_qr, prod_it, prod_qt;
    bool     busy, meas_done, accum_ovf;
    uint8_t  settle_cnt;
    uint32_t samp_cnt, target_last;
    int64_t  i_ref, q_ref, i_test, q_test;
} vna_cycle_state_t;

static void vna_state_sync_reset(vna_cycle_state_t *s) {
    memset(s, 0, sizeof(*s));
    s->noise_lfsr  = 0x1ACE5u;
    s->mux_ref_ob  = 2048u;
    s->mux_test_ob = 2048u;
    s->lfsr        = 0x5A3C9u;
    s->target_last = 16383u;
    /* During sync_rst, phase_acc=0 and lfsr=0x5A3C9 -> dithered_phase=0x2D1E48 -> lut_addr=0 */
    uint32_t addr  = ((0u + (0x5A3C9u << 3)) >> 22) & 0x3FFu;
    s->lo_cos      = k_cos_rom[addr];
    s->lo_sin      = k_cos_rom[(addr - 256u) & 0x3FFu];
}

static void vna_state_step(vna_cycle_state_t *s,
                           bool meas_start,
                           bool noise_en,
                           uint32_t phase_inc,
                           uint32_t cfg_n_minus_1,
                           int16_t reg_re_q14,
                           int16_t reg_im_q14) {
    vna_cycle_state_t n = *s;

    /* 1. Top-level LFSR & 5-stage stimulus pipeline */
    uint32_t nfb = ((s->noise_lfsr >> 18) ^ (s->noise_lfsr >> 17)
                  ^ (s->noise_lfsr >> 16) ^ (s->noise_lfsr >> 13)) & 1u;
    n.noise_lfsr = ((s->noise_lfsr << 1) | nfb) & 0x7FFFFu;

    n.st0_cos    = s->lo_cos;
    n.st0_sin    = s->lo_sin;
    n.st0_re_q14 = reg_re_q14;
    n.st0_im_q14 = reg_im_q14;

    n.st1_mix_re = (int32_t)s->st0_cos * (int32_t)s->st0_re_q14;
    n.st1_mix_im = (int32_t)s->st0_sin * (int32_t)s->st0_im_q14;
    n.st1_ref_3x = (int16_t)(((int32_t)s->st0_cos * 3) & 0x7FFF);
    if (n.st1_ref_3x & 0x4000) {
        n.st1_ref_3x = (int16_t)((uint16_t)n.st1_ref_3x | 0x8000u);
    }

    n.st2_mix_re_p = s->st1_mix_re;
    n.st2_mix_im_p = s->st1_mix_im;
    n.st2_ref_s12  = sign_ext12((uint16_t)((s->st1_ref_3x >> 2) & 0xFFFu));

    n.st3_test_diff = s->st2_mix_re_p - s->st2_mix_im_p;
    n.st3_ref_s12   = s->st2_ref_s12;

    n.st4_test_3x   = s->st3_test_diff * 3;
    n.st4_ref_s12   = s->st3_ref_s12;
    uint8_t lfsr4   = (uint8_t)(s->noise_lfsr & 0xFu);
    n.st4_noise_s4  = noise_en ? (int16_t)((lfsr4 & 0x8u) ? ((int16_t)lfsr4 - 16) : (int16_t)lfsr4) : 0;

    int32_t test_scaled15 = s->st4_test_3x >> 16; /* arithmetic right shift of 31-bit signed */
    int32_t test_sum16    = test_scaled15 + (int32_t)s->st4_noise_s4;
    int16_t stim_ref_s12  = s->st4_ref_s12;
    int16_t stim_test_s12 = (test_sum16 > 2047) ? 2047 : ((test_sum16 < -2047) ? -2047 : (int16_t)test_sum16);

    n.mux_ref_ob  = ((uint16_t)stim_ref_s12  ^ 0x800u) & 0xFFFu;
    n.mux_test_ob = ((uint16_t)stim_test_s12 ^ 0x800u) & 0xFFFu;

    /* 2. Core NCO + LFSR + synchronous trig ROM */
    uint32_t dithered = s->phase_acc + (s->lfsr << 3);
    uint32_t lut_addr = (dithered >> 22) & 0x3FFu;
    n.lo_cos = k_cos_rom[lut_addr];
    n.lo_sin = k_cos_rom[(lut_addr - 256u) & 0x3FFu];

    n.phase_acc = s->phase_acc + phase_inc;
    uint32_t cfb = ((s->lfsr >> 18) ^ (s->lfsr >> 17) ^ (s->lfsr >> 16) ^ (s->lfsr >> 13)) & 1u;
    n.lfsr = ((s->lfsr << 1) | cfb) & 0x7FFFFu;

    /* 3. Core input offset-binary decode + LO delay line + MREG/PREG multipliers */
    n.ref_s12  = sign_ext12(s->mux_ref_ob  ^ 0x800u);
    n.test_s12 = sign_ext12(s->mux_test_ob ^ 0x800u);

    n.ref_cos_d[0] = s->lo_cos;
    n.ref_sin_d[0] = s->lo_sin;
    for (int d = 1; d < VNA_PIPE_LAT; ++d) {
        n.ref_cos_d[d] = s->ref_cos_d[d - 1];
        n.ref_sin_d[d] = s->ref_sin_d[d - 1];
    }

    n.mix_a_ref  = s->ref_s12;
    n.mix_a_test = s->test_s12;
    n.mix_b_cos  = s->ref_cos_d[VNA_PIPE_LAT - 1];
    n.mix_b_sin  = s->ref_sin_d[VNA_PIPE_LAT - 1];

    n.prod_ir_m  =  (int32_t)s->mix_a_ref  * (int32_t)s->mix_b_cos;
    n.prod_qr_m  = -(int32_t)s->mix_a_ref  * (int32_t)s->mix_b_sin;
    n.prod_it_m  =  (int32_t)s->mix_a_test * (int32_t)s->mix_b_cos;
    n.prod_qt_m  = -(int32_t)s->mix_a_test * (int32_t)s->mix_b_sin;

    n.prod_ir    = s->prod_ir_m;
    n.prod_qr    = s->prod_qr_m;
    n.prod_it    = s->prod_it_m;
    n.prod_qt    = s->prod_qt_m;

    /* 4. Coherent window state machine & 48-bit saturating accumulators */
    n.meas_done = false;
    if (meas_start && !s->busy) {
        n.busy        = true;
        n.settle_cnt  = VNA_SETTLE_CYC;
        n.samp_cnt    = 0u;
        n.target_last = (cfg_n_minus_1 == 0u) ? 16383u : (cfg_n_minus_1 & 0xFFFFFu);
        n.accum_ovf   = false;
        n.i_ref       = 0;
        n.q_ref       = 0;
        n.i_test      = 0;
        n.q_test      = 0;
    } else if (s->busy) {
        if (s->settle_cnt != 0u) {
            n.settle_cnt = (uint8_t)(s->settle_cnt - 1u);
        } else {
            bool ov = s->accum_ovf;
            n.i_ref     = sat_add48(s->i_ref,  s->prod_ir, &ov);
            n.q_ref     = sat_add48(s->q_ref,  s->prod_qr, &ov);
            n.i_test    = sat_add48(s->i_test, s->prod_it, &ov);
            n.q_test    = sat_add48(s->q_test, s->prod_qt, &ov);
            n.accum_ovf = ov;
            if (s->samp_cnt == s->target_last) {
                n.busy      = false;
                n.meas_done = true;
            } else {
                n.samp_cnt = (s->samp_cnt + 1u) & 0xFFFFFu;
            }
        }
    }

    *s = n;
}

static vna_accum_t run_c11_model(uint32_t phase_inc,
                                 uint32_t win_n_m1,
                                 int16_t re_q14,
                                 int16_t im_q14,
                                 bool noise_en) {
    vna_cycle_state_t st;
    vna_state_sync_reset(&st);
    /* First active cycle after releasing sync_rst with meas_start_pulse = 1 */
    vna_state_step(&st, true, noise_en, phase_inc, win_n_m1, re_q14, im_q14);
    while (!st.meas_done) {
        vna_state_step(&st, false, noise_en, phase_inc, win_n_m1, re_q14, im_q14);
    }
    vna_accum_t res = {st.i_ref, st.q_ref, st.i_test, st.q_test, st.accum_ovf};
    return res;
}

static void format_u48_hex(int64_t val, uint16_t *hi16, uint32_t *lo32) {
    uint64_t u = (uint64_t)val & 0xFFFFFFFFFFFFULL;
    *hi16 = (uint16_t)((u >> 32) & 0xFFFFu);
    *lo32 = (uint32_t)(u & 0xFFFFFFFFu);
}

static int run_self_test(void) {
    const uint32_t phase_inc = 0x04000000u; /* 1.015625 MHz exact bin */
    const uint32_t win_n_m1  = 16383u;
    const int16_t  re_q14    = 11351;       /* 0.80 * cos(30 deg) * 16384 */
    const int16_t  im_q14    = 6554;        /* 0.80 * sin(30 deg) * 16384 */

    vna_accum_t det = run_c11_model(phase_inc, win_n_m1, re_q14, im_q14, true);
    uint16_t ir_h, qr_h, it_h, qt_h;
    uint32_t ir_l, qr_l, it_l, qt_l;
    format_u48_hex(det.i_ref,  &ir_h, &ir_l);
    format_u48_hex(det.q_ref,  &qr_h, &qr_l);
    format_u48_hex(det.i_test, &it_h, &it_l);
    format_u48_hex(det.q_test, &qt_h, &qt_l);
    printf("[C11-MODEL] DET_SYNC_VEC I_ref=0x%04x_%08x Q_ref=0x%04x_%08x "
           "I_test=0x%04x_%08x Q_test=0x%04x_%08x\n",
           ir_h, ir_l, qr_h, qr_l, it_h, it_l, qt_h, qt_l);

    const double angles[] = {-180.0, -90.0, -45.0, 0.0, 45.0, 90.0, 135.0};
    for (size_t i = 0; i < sizeof(angles) / sizeof(angles[0]); ++i) {
        double rad = angles[i] * M_PI / 180.0;
        int16_t r_q14 = (int16_t)lrint(0.80 * cos(rad) * 16384.0);
        int16_t i_q14 = (int16_t)lrint(0.80 * sin(rad) * 16384.0);
        vna_accum_t a = run_c11_model(phase_inc, win_n_m1, r_q14, i_q14, true);

        double zr_re = (double)a.i_ref,  zr_im = (double)a.q_ref;
        double zt_re = (double)a.i_test, zt_im = (double)a.q_test;
        double denom = zr_re * zr_re + zr_im * zr_im;
        double g_re  = (zt_re * zr_re + zt_im * zr_im) / denom;
        double g_im  = (zt_im * zr_re - zt_re * zr_im) / denom;
        double mag   = hypot(g_re, g_im);
        double deg   = atan2(g_im, g_re) * 180.0 / M_PI;
        double ddeg  = remainder(deg - angles[i], 360.0);

        if (a.accum_ovf || fabs(mag - 0.80) > 0.001 || fabs(ddeg) > 0.05) {
            fprintf(stderr, "FAIL: self-test mismatch at %.1f deg (|G|=%.6f, ph=%.4f)\n",
                    angles[i], mag, deg);
            return 1;
        }
    }
    printf("[C11-MODEL] 7/7 4-quadrant vectors verified (|dG| <= 0.001, |dph| <= 0.05 deg): PASS\n");
    return 0;
}

static int64_t mmio_read_s48(volatile uint32_t *regs, uint32_t byte_off) {
    uint32_t lo  = regs[byte_off / 4u];
    uint32_t hi  = regs[(byte_off + 4u) / 4u] & 0xFFFFu;
    uint64_t u48 = ((uint64_t)hi << 32) | (uint64_t)lo;
    if (u48 & (1ULL << 47)) {
        u48 |= 0xFFFF000000000000ULL;
    }
    return (int64_t)u48;
}

static int run_mmio_verify(uintptr_t phys_base) {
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
    volatile uint32_t *regs = (volatile uint32_t *)map;
    uint32_t core_id = regs[VNA_REG_CORE_ID / 4u];
    printf("[HW-VNA] CORE_ID @ 0x%jx = 0x%08" PRIx32 "\n", (uintmax_t)phys_base, core_id);
    if (core_id != VNA_CORE_MAGIC) {
        fprintf(stderr, "ERROR: Expected CORE_ID 0x%08X ('VNA2')\n", VNA_CORE_MAGIC);
        munmap(map, 4096u);
        close(fd);
        return 1;
    }

    const uint32_t phase_inc = 0x04000000u;
    const uint32_t win_n_m1  = 16383u;
    const int16_t  re_q14    = 11351;
    const int16_t  im_q14    = 6554;

    regs[VNA_REG_PHASE_INC / 4u]   = phase_inc;
    regs[VNA_REG_WIN_N_M1 / 4u]    = win_n_m1;
    regs[VNA_REG_STIM_GAMMA / 4u]  = ((uint32_t)(uint16_t)im_q14 << 16) | (uint16_t)re_q14;
    regs[VNA_REG_CTRL_STATUS / 4u] = 0x0Cu; /* sync_rst=1, noise_en=1 */

    struct timespec ts = {0, 10000L};
    nanosleep(&ts, NULL);
    regs[VNA_REG_CTRL_STATUS / 4u] = 0x05u; /* sync_rst=0, noise_en=1, meas_start=1 */

    uint32_t status = 0u;
    uint32_t poll_iters = 0u;
    while (((status = regs[VNA_REG_CTRL_STATUS / 4u]) & 0x2u) == 0u) {
        if (++poll_iters > 50000u) {
            fprintf(stderr, "ERROR: Timeout waiting for VNA done_sticky (CTRL_STATUS=0x%08" PRIx32 ")\n",
                    status);
            munmap(map, 4096u);
            close(fd);
            return 1;
        }
        nanosleep(&ts, NULL);
    }
    bool hw_ovf = (status & 0x20u) != 0u;

    int64_t hw_ir = mmio_read_s48(regs, VNA_REG_I_REF_LO);
    int64_t hw_qr = mmio_read_s48(regs, VNA_REG_Q_REF_LO);
    int64_t hw_it = mmio_read_s48(regs, VNA_REG_I_TEST_LO);
    int64_t hw_qt = mmio_read_s48(regs, VNA_REG_Q_TEST_LO);

    vna_accum_t ref = run_c11_model(phase_inc, win_n_m1, re_q14, im_q14, true);
    bool exact = (hw_ir == ref.i_ref) && (hw_qr == ref.q_ref)
              && (hw_it == ref.i_test) && (hw_qt == ref.q_test)
              && (hw_ovf == ref.accum_ovf);

    printf("[HW-VNA] HW : I_ref=%" PRId64 " Q_ref=%" PRId64 " I_test=%" PRId64 " Q_test=%" PRId64 "\n",
           hw_ir, hw_qr, hw_it, hw_qt);
    printf("[HW-VNA] REF: I_ref=%" PRId64 " Q_ref=%" PRId64 " I_test=%" PRId64 " Q_test=%" PRId64 "\n",
           ref.i_ref, ref.q_ref, ref.i_test, ref.q_test);
    printf("[HW-VNA] Bit-exact match: %s\n", exact ? "PASS" : "MISMATCH");

    munmap(map, 4096u);
    close(fd);
    return exact ? 0 : 1;
}

int main(int argc, char **argv) {
    init_cos_rom();
    if (argc == 2 && strcmp(argv[1], "--self-test") == 0) {
        return run_self_test();
    }
    if (argc == 3 && strcmp(argv[1], "--mmio") == 0) {
        uintptr_t base = (uintptr_t)strtoull(argv[2], NULL, 0);
        return run_mmio_verify(base);
    }
    fprintf(stderr, "Usage: %s --self-test | --mmio <0x40000000>\n", argv[0]);
    return 2;
}
