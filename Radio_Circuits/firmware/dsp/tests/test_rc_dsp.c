/*
 * SPDX-License-Identifier: MIT
 *
 * Deterministic C11 Verification Suite for Radio_Circuits/firmware/dsp/ (#6):
 * 1. DC Blocker convergence on large RP2350 ADC mid-rail bias (+1.65 V)
 * 2. Asymmetric AGC +/-1.5 dB stabilization across +40 dB and -40 dB input steps
 *    plus noise-gate floor protection during silence
 * 3. Donald Weaver USB & LSB sideband suppression (>= 35 dB required) on dual-tone
 *    quadrature signal (+1.2 kHz wanted + -1.2 kHz image interferer)
 * 4. Analog I/Q amplitude & phase imbalance estimation & compensation
 * 5. AM & CW demodulation sanity checks
 */

#include "rc_dsp.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define TEST_PI 3.14159265358979323846
#define TEST_FS 16000.0f

static double compute_rms(const float *buf, size_t start, size_t end) {
    double acc = 0.0;
    size_t n = end - start;
    for (size_t i = start; i < end; ++i) {
        double v = (double)buf[i];
        acc += v * v;
    }
    return sqrt(acc / (double)n);
}

/* Narrowband coherent correlation (Goertzel / DFT bin magnitude) at freq_hz */
static double measure_tone_amplitude(const float *buf, size_t start, size_t count,
                                     double fs_hz, double freq_hz) {
    double re = 0.0;
    double im = 0.0;
    for (size_t k = 0; k < count; ++k) {
        double w = 0.5 - 0.5 * cos((2.0 * TEST_PI * (double)k) / (double)(count - 1u));
        double ang = (2.0 * TEST_PI * freq_hz * (double)k) / fs_hz;
        double s = (double)buf[start + k] * w;
        re += s * cos(ang);
        im -= s * sin(ang);
    }
    /* Coherent gain of Hann window is 0.5, single-sided real cosine factor is 2.0 -> *4/N */
    return (4.0 * hypot(re, im)) / (double)count;
}

static int test_dc_blocker(void) {
    enum { N = 8000 };
    static float in[N];
    static float out[N];

    for (size_t n = 0; n < N; ++n) {
        double t = (double)n / (double)TEST_FS;
        in[n] = 1.65f + 0.20f * (float)sin(2.0 * TEST_PI * 1000.0 * t);
    }

    rc_dc_blocker_t dc;
    rc_dc_blocker_init(&dc, 0.995f);
    rc_dc_blocker_process(&dc, in, out, N);

    double mean = 0.0;
    for (size_t n = 4000; n < N; ++n) {
        mean += (double)out[n];
    }
    mean /= 4000.0;
    double rms = compute_rms(out, 4000, N);
    double expected_rms = 0.20 / sqrt(2.0);
    double err_db = 20.0 * log10(rms / expected_rms);

    printf("[DC] residual_dc=%.6f V, tone_rms=%.5f (err=%.3f dB)\n", mean, rms, err_db);
    if (fabs(mean) > 1.0e-3 || fabs(err_db) > 0.2) {
        fprintf(stderr, "FAIL: DC blocker failed convergence check\n");
        return 1;
    }
    return 0;
}

static int test_agc_40db_steps(void) {
    /*
     * 3 segments of 0.5 s each (8000 samples @ 16 kHz = 24000 total):
     *   Segment 0: weak input A = 0.005 (-46 dBFS)
     *   Segment 1: +40 dB step -> strong input A = 0.500 (-6 dBFS)
     *   Segment 2: -40 dB step -> weak input A = 0.005 (-46 dBFS)
     *   Segment 3: silence / ADC thermal noise floor (A = 2e-5, below noise_floor_rms)
     */
    enum { SEG = 8000, TOTAL = SEG * 4 };
    static float in[TOTAL];
    static float out[TOTAL];

    for (size_t n = 0; n < TOTAL; ++n) {
        double t = (double)n / (double)TEST_FS;
        double amp = 0.005;
        if (n >= SEG && n < 2u * SEG) {
            amp = 0.500; /* Exact +40.0 dB (100x) amplitude step */
        } else if (n >= 2u * SEG && n < 3u * SEG) {
            amp = 0.005; /* Exact -40.0 dB (0.01x) amplitude drop */
        } else if (n >= 3u * SEG) {
            amp = 2.0e-5; /* Sub-threshold thermal floor */
        }
        in[n] = (float)(amp * sin(2.0 * TEST_PI * 1000.0 * t));
    }

    rc_agc_config_t cfg;
    rc_agc_default_config(&cfg, TEST_FS);
    cfg.target_rms      = 0.25f;
    cfg.noise_floor_rms = 1.0e-4f;

    rc_agc_t agc;
    if (!rc_agc_init(&agc, &cfg)) {
        fprintf(stderr, "FAIL: rc_agc_init returned false\n");
        return 1;
    }
    rc_agc_process(&agc, in, out, TOTAL);

    /* Measure settled second half of each active segment */
    double rms_seg0 = compute_rms(out, SEG / 2u, SEG);
    double rms_seg1 = compute_rms(out, SEG + SEG / 2u, 2u * SEG);
    double rms_seg2 = compute_rms(out, 2u * SEG + SEG / 2u, 3u * SEG);
    double rms_silence = compute_rms(out, 3u * SEG + SEG / 2u, 4u * SEG);

    double db_err0 = 20.0 * log10(rms_seg0 / (double)cfg.target_rms);
    double db_err1 = 20.0 * log10(rms_seg1 / (double)cfg.target_rms);
    double db_err2 = 20.0 * log10(rms_seg2 / (double)cfg.target_rms);

    /* Check transient overshoot & clipping after the +40 dB step at n = SEG */
    size_t clipped_samples = 0u;
    size_t settle_10ms = (size_t)(0.010 * (double)TEST_FS); /* 160 samples = 10 ms */
    double post_attack_peak = 0.0;
    for (size_t n = SEG; n < 2u * SEG; ++n) {
        double av = fabs((double)out[n]);
        if (av >= 0.9999) {
            clipped_samples++;
        }
        if (n >= SEG + settle_10ms && av > post_attack_peak) {
            post_attack_peak = av;
        }
    }

    /* Check NaN / Inf glitch immunity (must never latch IIR state) */
    float nan_val = (float)NAN;
    float inf_val = (float)INFINITY;
    (void)rc_agc_step(&agc, nan_val);
    (void)rc_agc_step(&agc, inf_val);
    (void)rc_agc_step(&agc, -inf_val);
    for (size_t n = 0; n < 2000u; ++n) {
        double t = (double)n / (double)TEST_FS;
        out[n] = rc_agc_step(&agc, (float)(0.05 * sin(2.0 * TEST_PI * 1000.0 * t)));
    }
    double rms_after_nan = compute_rms(out, 1000u, 2000u);
    double db_after_nan = 20.0 * log10(rms_after_nan / (double)cfg.target_rms);

    printf("[AGC] target_rms=%.4f | seg0(-46dB)=%.4f (%+.3f dB) | "
           "seg1(+40dB step)=%.4f (%+.3f dB, clips=%zu, peak_after_10ms=%.3f) | "
           "seg2(-40dB step)=%.4f (%+.3f dB) | silence=%.5f | post-NaN=%+.3f dB\n",
           (double)cfg.target_rms, rms_seg0, db_err0, rms_seg1, db_err1,
           clipped_samples, post_attack_peak,
           rms_seg2, db_err2, rms_silence, db_after_nan);

    if (fabs(db_err0) > 1.5 || fabs(db_err1) > 1.5 || fabs(db_err2) > 1.5) {
        fprintf(stderr, "FAIL: AGC output exceeded +/-1.5 dB window across 40 dB step\n");
        return 1;
    }
    /* Fast attack bounds +40 dB (100x) surge clipping to < 5 ms (< 80 samples) and settles cleanly */
    if (clipped_samples > 80u || post_attack_peak > 0.60) {
        fprintf(stderr, "FAIL: AGC +40 dB transient clipping/overshoot excessive\n");
        return 1;
    }
    if (!isfinite(rms_after_nan) || fabs(db_after_nan) > 1.5) {
        fprintf(stderr, "FAIL: AGC latched on NaN/Inf input\n");
        return 1;
    }
    if (rms_silence > 0.06) {
        fprintf(stderr, "FAIL: AGC amplified sub-threshold noise floor excessively\n");
        return 1;
    }
    return 0;
}

/* Exact coherent rectangular-window DFT over an integer number of periods (zero spectral leakage) */
static double exact_tone_amp(const float *buf, size_t start, size_t count,
                             double fs_hz, double freq_hz) {
    double re = 0.0;
    double im = 0.0;
    for (size_t k = 0; k < count; ++k) {
        double ang = (2.0 * TEST_PI * freq_hz * (double)k) / fs_hz;
        double s = (double)buf[start + k];
        re += s * cos(ang);
        im -= s * sin(ang);
    }
    return (2.0 * hypot(re, im)) / (double)count;
}

static int test_weaver_sideband_suppression(void) {
    /*
     * Comprehensive Weaver SSB verification:
     *   A) Multi-rate sweep (8 kHz, 16 kHz, 48 kHz) across full SSB voice passband
     *      edges and center (300 Hz, 1200 Hz, 3100 Hz): verify passband flatness
     *      (within +/-0.5 dB) AND opposite-sideband suppression >= 35 dB everywhere!
     *   B) Simultaneous dual-tone mixture (+1200 Hz wanted USB + -1950 Hz LSB jammer)
     *      evaluated over an exact integer period window (3200 samples = 200 ms @ 16 kHz)
     *      so orthogonal Fourier projection has zero window leakage.
     *   C) LSB frequency-non-inversion check (-1200 Hz -> +1200 Hz audio, -2400 Hz -> +2400 Hz)
     *      and dynamic mode switching via rc_rx_channel_set_mode().
     */
    static const float fs_list[3]   = { 8000.0f, 16000.0f, 48000.0f };
    static const double tone_hz[3]  = { 300.0, 1200.0, 3100.0 };
    enum { MAX_N = 24000 };
    static float i_pos[MAX_N], q_pos[MAX_N];
    static float i_neg[MAX_N], q_neg[MAX_N];
    static float aud[MAX_N];

    double worst_supp_db = 999.0;
    double worst_droop_db = 0.0;

    for (size_t r = 0; r < 3u; ++r) {
        float fs = fs_list[r];
        size_t total_n = (size_t)(0.40 * (double)fs);  /* 400 ms */
        size_t settle  = (size_t)(0.10 * (double)fs);  /* 100 ms (> 10 ms FIR length) */
        double ref_1200_rms = 0.0;

        for (size_t ti = 0; ti < 3u; ++ti) {
            double f = tone_hz[ti];
            for (size_t n = 0; n < total_n; ++n) {
                double ph = 2.0 * TEST_PI * f * ((double)n / (double)fs);
                i_pos[n] = (float)(0.40 * cos(ph));
                q_pos[n] = (float)(0.40 * sin(ph));
                i_neg[n] = (float)(0.40 * cos(ph));
                q_neg[n] = (float)(-0.40 * sin(ph));
            }

            rc_rx_channel_t rx;
            if (!rc_rx_channel_init(&rx, fs, RC_DEMOD_USB)) {
                return 1;
            }
            rc_rx_channel_set_agc_enabled(&rx, false);
            rc_rx_channel_process_iq(&rx, i_pos, q_pos, aud, total_n);
            double wanted_rms = compute_rms(aud, settle, total_n);
            if (ti == 1u) {
                ref_1200_rms = wanted_rms;
            }

            rc_rx_channel_init(&rx, fs, RC_DEMOD_USB);
            rc_rx_channel_set_agc_enabled(&rx, false);
            rc_rx_channel_process_iq(&rx, i_neg, q_neg, aud, total_n);
            double leak_rms = compute_rms(aud, settle, total_n);
            double supp_db = 20.0 * log10(wanted_rms / (leak_rms + 1.0e-15));
            if (supp_db < worst_supp_db) {
                worst_supp_db = supp_db;
            }
        }

        /* Check edge flatness at 300 Hz and 3100 Hz relative to 1200 Hz */
        for (size_t ti = 0; ti < 3u; ti += 2u) {
            double f = tone_hz[ti];
            for (size_t n = 0; n < total_n; ++n) {
                double ph = 2.0 * TEST_PI * f * ((double)n / (double)fs);
                i_pos[n] = (float)(0.40 * cos(ph));
                q_pos[n] = (float)(0.40 * sin(ph));
            }
            rc_rx_channel_t rx;
            rc_rx_channel_init(&rx, fs, RC_DEMOD_USB);
            rc_rx_channel_set_agc_enabled(&rx, false);
            rc_rx_channel_process_iq(&rx, i_pos, q_pos, aud, total_n);
            double edge_rms = compute_rms(aud, settle, total_n);
            double droop_db = fabs(20.0 * log10(edge_rms / ref_1200_rms));
            if (droop_db > worst_droop_db) {
                worst_droop_db = droop_db;
            }
        }
    }

    /* Simultaneous dual-tone mixture at 16 kHz (+1200 Hz wanted + -1950 Hz image)
     * Over MEAS = 3200 samples (0.200 s @ 16 kHz), BOTH 1200 Hz (240 cycles) and any
     * folded image frequencies (250 Hz, 1950 Hz, 3650 Hz) have exact integer cycles! */
    enum { N16 = 6400, SET16 = 1600, MEAS16 = 3200 };
    static float i_mix[N16], q_mix[N16];
    for (size_t n = 0; n < N16; ++n) {
        double t = (double)n / (double)TEST_FS;
        double ph1 = 2.0 * TEST_PI * 1200.0 * t;
        double ph2 = 2.0 * TEST_PI * 1950.0 * t;
        i_mix[n] = (float)(0.40 * cos(ph1) + 0.40 * cos(ph2));
        q_mix[n] = (float)(0.40 * sin(ph1) - 0.40 * sin(ph2));
    }

    rc_rx_channel_t rx;
    rc_rx_channel_init(&rx, TEST_FS, RC_DEMOD_USB);
    rc_rx_channel_set_agc_enabled(&rx, false);
    rc_rx_channel_process_iq(&rx, i_mix, q_mix, aud, N16);
    double amp_1200_usb = exact_tone_amp(aud, SET16, MEAS16, TEST_FS, 1200.0);
    double mix_total_rms = compute_rms(aud, SET16, SET16 + MEAS16);
    double wanted_rms = amp_1200_usb / sqrt(2.0);
    double residual_pwr = fmax(mix_total_rms * mix_total_rms - wanted_rms * wanted_rms, 1.0e-20);
    double supp_mix_usb_db = 10.0 * log10((wanted_rms * wanted_rms) / residual_pwr);

    /* Dynamic switch to LSB mode via rc_rx_channel_set_mode():
     * In the same mixture (+1200 Hz USB + -1950 Hz LSB), LSB must demodulate -1950 Hz
     * cleanly as a NON-INVERTED +1950 Hz audio tone while suppressing +1200 Hz! */
    if (!rc_rx_channel_set_mode(&rx, RC_DEMOD_LSB)) {
        return 1;
    }
    rc_rx_channel_process_iq(&rx, i_mix, q_mix, aud, N16);
    double amp_1950_lsb = exact_tone_amp(aud, SET16, MEAS16, TEST_FS, 1950.0);
    double leak_1200_lsb = exact_tone_amp(aud, SET16, MEAS16, TEST_FS, 1200.0);
    double supp_mix_lsb_db = 20.0 * log10(amp_1950_lsb / (leak_1200_lsb + 1.0e-15));

    printf("[WEAVER] worst suppression (8/16/48 kHz, 300..3100 Hz) = %.2f dB | "
           "max edge droop = %.3f dB | dual-tone USB = %.2f dB | dual-tone LSB(@1950Hz) = %.2f dB\n",
           worst_supp_db, worst_droop_db, supp_mix_usb_db, supp_mix_lsb_db);

    if (worst_supp_db < 35.0 || supp_mix_usb_db < 35.0 || supp_mix_lsb_db < 35.0 ||
        worst_droop_db > 0.5 || amp_1950_lsb < 0.15) {
        fprintf(stderr, "FAIL: Weaver SSB failed multi-rate suppression or frequency check\n");
        return 1;
    }
    return 0;
}

static int test_iq_imbalance_compensation(void) {
    /*
     * Inject severe analog Tayloe front-end hardware mismatch on a -1200 Hz LSB jammer:
     *   gain error = +12% (+0.98 dB), phase error = +6.0 degrees.
     * Without calibration, image rejection degrades to ~23 dB (< 35 dB!).
     * With rc_iq_balance_estimate + rc_iq_balance_set_params, rejection restores > 55 dB.
     */
    enum { N = 8192, SETTLE = 1024 };
    static float i_cal_tone[N], q_cal_tone[N];
    static float i_jam[N], q_jam[N];
    static float aud[N];

    const double gain_err = 1.12;
    const double phase_err = 6.0 * TEST_PI / 180.0;

    for (size_t n = 0; n < N; ++n) {
        double t = (double)n / (double)TEST_FS;
        double ph = 2.0 * TEST_PI * 1200.0 * t;

        /* Corrupted +1200 Hz USB tone */
        i_cal_tone[n] = (float)(0.40 * cos(ph));
        q_cal_tone[n] = (float)(0.40 * gain_err * sin(ph + phase_err));

        /* Corrupted -1200 Hz LSB jammer: ideal Q = -sin(ph), corrupted Q = -gain*sin(ph - phase_err) */
        i_jam[n] = (float)(0.40 * cos(-ph));
        q_jam[n] = (float)(0.40 * gain_err * sin(-ph + phase_err));
    }

    /* Uncompensated IRR */
    rc_rx_channel_t rx;
    rc_rx_channel_init(&rx, TEST_FS, RC_DEMOD_USB);
    rc_rx_channel_set_agc_enabled(&rx, false);
    rc_rx_channel_process_iq(&rx, i_cal_tone, q_cal_tone, aud, N);
    double uncomp_sig = compute_rms(aud, SETTLE, N);

    rc_rx_channel_init(&rx, TEST_FS, RC_DEMOD_USB);
    rc_rx_channel_set_agc_enabled(&rx, false);
    rc_rx_channel_process_iq(&rx, i_jam, q_jam, aud, N);
    double uncomp_jam = compute_rms(aud, SETTLE, N);
    double uncomp_irr_db = 20.0 * log10(uncomp_sig / (uncomp_jam + 1.0e-15));

    /* Estimate mismatch from calibration block and apply compensation */
    float est_gain = 1.0f;
    float est_phase = 0.0f;
    if (!rc_iq_balance_estimate(i_cal_tone, q_cal_tone, N, &est_gain, &est_phase)) {
        fprintf(stderr, "FAIL: rc_iq_balance_estimate failed\n");
        return 1;
    }

    rc_rx_channel_init(&rx, TEST_FS, RC_DEMOD_USB);
    rc_rx_channel_set_agc_enabled(&rx, false);
    if (!rc_iq_balance_set_params(&rx.iq_bal, est_gain, est_phase)) {
        return 1;
    }
    rc_rx_channel_process_iq(&rx, i_cal_tone, q_cal_tone, aud, N);
    double comp_sig = compute_rms(aud, SETTLE, N);

    rc_rx_channel_init(&rx, TEST_FS, RC_DEMOD_USB);
    rc_rx_channel_set_agc_enabled(&rx, false);
    (void)rc_iq_balance_set_params(&rx.iq_bal, est_gain, est_phase);
    rc_rx_channel_process_iq(&rx, i_jam, q_jam, aud, N);
    double comp_jam = compute_rms(aud, SETTLE, N);
    double comp_irr_db = 20.0 * log10(comp_sig / (comp_jam + 1.0e-15));

    printf("[IQ-BAL] est_gain=%.5f (true=%.5f), est_phase=%.3f deg (true=6.000 deg) | "
           "IRR before=%.2f dB -> after=%.2f dB\n",
           (double)est_gain, gain_err, (double)est_phase * 180.0 / TEST_PI,
           uncomp_irr_db, comp_irr_db);

    if (comp_irr_db < 50.0 || comp_irr_db - uncomp_irr_db < 25.0) {
        fprintf(stderr, "FAIL: IQ imbalance compensation insufficient\n");
        return 1;
    }
    return 0;
}

static int test_am_and_cw_modes(void) {
    enum { N = 8192, SETTLE = 2048 };
    static float ii[N], qq[N], aud[N];

    /* 1. AM signal at +200 Hz carrier offset modulated by 600 Hz audio (m = 0.7) */
    for (size_t n = 0; n < N; ++n) {
        double t = (double)n / (double)TEST_FS;
        double env = 0.30 * (1.0 + 0.70 * sin(2.0 * TEST_PI * 600.0 * t));
        double ph  = 2.0 * TEST_PI * 200.0 * t;
        ii[n] = (float)(env * cos(ph));
        qq[n] = (float)(env * sin(ph));
    }

    rc_rx_channel_t rx;
    rc_rx_channel_init(&rx, TEST_FS, RC_DEMOD_AM);
    rc_rx_channel_process_iq(&rx, ii, qq, aud, N);
    double am_600 = measure_tone_amplitude(aud, SETTLE, 4096, TEST_FS, 600.0);

    /* 2. Unmodulated CW carrier at 0 Hz offset -> produces clean 700 Hz BFO pitch */
    for (size_t n = 0; n < N; ++n) {
        ii[n] = 0.25f;
        qq[n] = 0.0f;
    }
    rc_rx_channel_init(&rx, TEST_FS, RC_DEMOD_CW);
    /* Inject tiny AC carrier at +50 Hz so input DC blocker passes it cleanly */
    for (size_t n = 0; n < N; ++n) {
        double t = (double)n / (double)TEST_FS;
        ii[n] = (float)(0.25 * cos(2.0 * TEST_PI * 50.0 * t));
        qq[n] = (float)(0.25 * sin(2.0 * TEST_PI * 50.0 * t));
    }
    rc_rx_channel_process_iq(&rx, ii, qq, aud, N);
    /* z(t) = exp(+j*2*pi*50*t), Re{z * exp(+j*2*pi*700*t)} = cos(2*pi*750*t) */
    double cw_750 = measure_tone_amplitude(aud, SETTLE, 4096, TEST_FS, 750.0);

    printf("[AM/CW] am_600Hz_amp=%.4f | cw_750Hz_amp=%.4f\n", am_600, cw_750);
    if (am_600 < 0.15 || cw_750 < 0.20) {
        fprintf(stderr, "FAIL: AM or CW demodulator tone missing\n");
        return 1;
    }
    return 0;
}

int main(void) {
    int rc = 0;
    rc |= test_dc_blocker();
    rc |= test_agc_40db_steps();
    rc |= test_weaver_sideband_suppression();
    rc |= test_iq_imbalance_compensation();
    rc |= test_am_and_cw_modes();
    if (rc == 0) {
        printf("ALL RC_DSP TESTS PASSED.\n");
    }
    return rc;
}
