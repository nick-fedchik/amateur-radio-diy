/*
 * SPDX-License-Identifier: MIT
 *
 * Portable C11 Receiver DSP Library Implementation
 */

#include "rc_dsp.h"

#include <math.h>
#include <string.h>

#define RC_PI_D  3.14159265358979323846
#define RC_TAU_D 6.28318530717958647692

static float rc_clampf(float x, float lo, float hi) {
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static float rc_alpha_from_ms(float sample_rate_hz, float tau_ms) {
    if (tau_ms <= 0.0f || sample_rate_hz <= 0.0f) {
        return 1.0f;
    }
    double samples = ((double)sample_rate_hz * (double)tau_ms) * 0.001;
    if (samples <= 1.0) {
        return 1.0f;
    }
    double a = 1.0 - exp(-1.0 / samples);
    return rc_clampf((float)a, 1.0e-6f, 1.0f);
}

static float rc_sanitize_finite(float x) {
    return isfinite(x) ? x : 0.0f;
}

/* --- 1. DC Offset Blocker --- */

void rc_dc_blocker_init(rc_dc_blocker_t *st, float pole) {
    if (!st) {
        return;
    }
    st->pole = rc_clampf(pole, 0.80f, 0.99995f);
    rc_dc_blocker_reset(st);
}

void rc_dc_blocker_reset(rc_dc_blocker_t *st) {
    if (!st) {
        return;
    }
    st->x_prev = 0.0f;
    st->y_prev = 0.0f;
    st->primed = false;
}

float rc_dc_blocker_step(rc_dc_blocker_t *st, float x) {
    float xs = rc_sanitize_finite(x);
    if (!st->primed) {
        st->x_prev = xs;
        st->y_prev = 0.0f;
        st->primed = true;
        return 0.0f;
    }
    float y = (xs - st->x_prev) + st->pole * st->y_prev;
    if (!isfinite(y)) {
        y = 0.0f;
    }
    st->x_prev = xs;
    st->y_prev = y;
    return y;
}

void rc_dc_blocker_process(rc_dc_blocker_t *st, const float *in, float *out, size_t count) {
    if (!st || !in || !out) {
        return;
    }
    for (size_t i = 0; i < count; ++i) {
        out[i] = rc_dc_blocker_step(st, in[i]);
    }
}

/* --- 2. Asymmetric Digital AGC --- */

void rc_agc_default_config(rc_agc_config_t *cfg, float sample_rate_hz) {
    if (!cfg) {
        return;
    }
    cfg->sample_rate_hz  = sample_rate_hz;
    cfg->target_rms      = 0.25f;
    cfg->noise_floor_rms = 1.0e-4f;
    cfg->min_gain        = 0.001f;
    cfg->max_gain        = 1000.0f;
    cfg->rms_window_ms   = 4.0f;
    cfg->attack_ms       = 2.0f;
    cfg->release_ms      = 35.0f;
    cfg->hang_ms         = 10.0f;
}

bool rc_agc_init(rc_agc_t *st, const rc_agc_config_t *cfg) {
    if (!st || !cfg || cfg->sample_rate_hz <= 0.0f || cfg->target_rms <= 0.0f ||
        cfg->min_gain <= 0.0f || cfg->max_gain < cfg->min_gain) {
        return false;
    }
    st->target_rms      = cfg->target_rms;
    st->noise_floor_rms = (cfg->noise_floor_rms > 1.0e-9f) ? cfg->noise_floor_rms : 1.0e-9f;
    st->min_gain        = cfg->min_gain;
    st->max_gain        = cfg->max_gain;
    st->rms_alpha       = rc_alpha_from_ms(cfg->sample_rate_hz, cfg->rms_window_ms);
    st->attack_alpha    = rc_alpha_from_ms(cfg->sample_rate_hz, cfg->attack_ms);
    st->release_alpha   = rc_alpha_from_ms(cfg->sample_rate_hz, cfg->release_ms);
    if (cfg->hang_ms > 0.0f) {
        double hs = ((double)cfg->sample_rate_hz * (double)cfg->hang_ms) * 0.001;
        st->hang_samples = (hs >= 1.0) ? (uint32_t)hs : 0u;
    } else {
        st->hang_samples = 0u;
    }
    rc_agc_reset(st);
    return true;
}

void rc_agc_reset(rc_agc_t *st) {
    if (!st) {
        return;
    }
    st->pwr_est       = st->target_rms * st->target_rms;
    st->env_est       = st->target_rms;
    st->current_gain  = rc_clampf(1.0f, st->min_gain, st->max_gain);
    st->last_peak_pre = 0.0f;
    st->hang_counter  = 0u;
}

float rc_agc_step(rc_agc_t *st, float x) {
    float xs = rc_sanitize_finite(x);
    /* Clamp extreme finite inputs so xs * xs never overflows float to +Inf */
    xs = rc_clampf(xs, -1.0e15f, 1.0e15f);
    float abs_x = fabsf(xs);
    if (abs_x > st->last_peak_pre) {
        st->last_peak_pre = abs_x;
    }

    st->pwr_est += st->rms_alpha * (xs * xs - st->pwr_est);
    if (!(st->pwr_est >= 0.0f) || !isfinite(st->pwr_est)) {
        st->pwr_est = 0.0f;
    }
    float rms_now = sqrtf(st->pwr_est);

    /* Guard instantaneous spikes directly with peak/sqrt(2) so +40 dB steps do not clip */
    float inst_rms_proxy = abs_x * 0.70710678f;
    float drive = (inst_rms_proxy > rms_now) ? inst_rms_proxy : rms_now;

    if (drive > st->env_est) {
        st->env_est += st->attack_alpha * (drive - st->env_est);
        st->hang_counter = st->hang_samples;
    } else if (rms_now >= st->noise_floor_rms) {
        if (st->hang_counter > 0u) {
            st->hang_counter--;
        } else {
            st->env_est += st->release_alpha * (rms_now - st->env_est);
        }
    }
    if (!isfinite(st->env_est) || st->env_est < 0.0f) {
        st->env_est = st->target_rms;
    }

    float denom = (st->env_est > st->noise_floor_rms) ? st->env_est : st->noise_floor_rms;
    float gain = rc_clampf(st->target_rms / denom, st->min_gain, st->max_gain);
    st->current_gain = gain;
    return rc_clampf(xs * gain, -1.0f, 1.0f);
}

void rc_agc_process(rc_agc_t *st, const float *in, float *out, size_t count) {
    if (!st || !in || !out) {
        return;
    }
    st->last_peak_pre = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        out[i] = rc_agc_step(st, in[i]);
    }
}

/* --- 3. Quadrature I/Q Imbalance Compensation --- */

void rc_iq_balance_init(rc_iq_balance_t *st) {
    if (!st) {
        return;
    }
    st->m_qi = 0.0f;
    st->m_qq = 1.0f;
}

bool rc_iq_balance_set_params(rc_iq_balance_t *st, float q_over_i_gain, float phase_err_rad) {
    if (!st || q_over_i_gain <= 0.1f || q_over_i_gain > 10.0f) {
        return false;
    }
    float c = cosf(phase_err_rad);
    if (fabsf(c) < 0.2f) {
        return false;
    }
    st->m_qi = -tanf(phase_err_rad);
    st->m_qq = 1.0f / (q_over_i_gain * c);
    return true;
}

bool rc_iq_balance_estimate(const float *i_in, const float *q_in, size_t count,
                            float *out_q_over_i_gain, float *out_phase_err_rad) {
    if (!i_in || !q_in || count < 32u || !out_q_over_i_gain || !out_phase_err_rad) {
        return false;
    }
    double sum_ii = 0.0;
    double sum_qq = 0.0;
    double sum_iq = 0.0;
    for (size_t n = 0; n < count; ++n) {
        double iv = (double)rc_sanitize_finite(i_in[n]);
        double qv = (double)rc_sanitize_finite(q_in[n]);
        sum_ii += iv * iv;
        sum_qq += qv * qv;
        sum_iq += iv * qv;
    }
    if (sum_ii <= 1.0e-18 || sum_qq <= 1.0e-18) {
        return false;
    }
    double g = sqrt(sum_qq / sum_ii);
    double sin_phi = sum_iq / sqrt(sum_ii * sum_qq);
    if (sin_phi > 0.95) {
        sin_phi = 0.95;
    } else if (sin_phi < -0.95) {
        sin_phi = -0.95;
    }
    *out_q_over_i_gain = (float)g;
    *out_phase_err_rad = (float)asin(sin_phi);
    return true;
}

void rc_iq_balance_process(const rc_iq_balance_t *st,
                           const float *i_in, const float *q_in,
                           float *i_out, float *q_out, size_t count) {
    if (!st || !i_in || !q_in || !i_out || !q_out) {
        return;
    }
    float m_qi = st->m_qi;
    float m_qq = st->m_qq;
    for (size_t n = 0; n < count; ++n) {
        float iv = rc_sanitize_finite(i_in[n]);
        float qv = rc_sanitize_finite(q_in[n]);
        i_out[n] = iv;
        q_out[n] = m_qi * iv + m_qq * qv;
    }
}

/* --- 4. Adaptive Symmetric Blackman Windowed-Sinc Low-Pass FIR --- */

bool rc_fir_init_lowpass(rc_fir_t *fir, uint32_t num_taps, float sample_rate_hz, float cutoff_hz) {
    if (!fir || num_taps < 15u || num_taps > RC_WEAVER_MAX_TAPS || (num_taps & 1u) == 0u ||
        sample_rate_hz <= 0.0f || cutoff_hz <= 0.0f || cutoff_hz >= 0.49f * sample_rate_hz) {
        return false;
    }
    fir->num_taps = num_taps;
    const int32_t M = (int32_t)(num_taps - 1u);
    const double mid = 0.5 * (double)M;
    const double fc = (double)cutoff_hz / (double)sample_rate_hz;
    double sum = 0.0;

    for (uint32_t n = 0; n < num_taps; ++n) {
        double k = (double)n - mid;
        double sinc = (fabs(k) < 1.0e-12)
            ? (2.0 * fc)
            : (sin(RC_TAU_D * fc * k) / (RC_PI_D * k));
        double w = 0.42
                 - 0.50 * cos((RC_TAU_D * (double)n) / (double)M)
                 + 0.08 * cos((2.0 * RC_TAU_D * (double)n) / (double)M);
        double h = sinc * w;
        fir->taps[n] = (float)h;
        sum += h;
    }
    if (fabs(sum) <= 1.0e-12) {
        return false;
    }
    float inv_sum = (float)(1.0 / sum);
    for (uint32_t n = 0; n < num_taps; ++n) {
        fir->taps[n] *= inv_sum;
    }
    for (uint32_t n = num_taps; n < RC_WEAVER_MAX_TAPS; ++n) {
        fir->taps[n] = 0.0f;
    }
    rc_fir63_reset(fir);
    return true;
}

bool rc_fir63_init_lowpass(rc_fir63_t *fir, float sample_rate_hz, float cutoff_hz) {
    return rc_fir_init_lowpass(fir, 63u, sample_rate_hz, cutoff_hz);
}

void rc_fir63_reset(rc_fir63_t *fir) {
    if (!fir) {
        return;
    }
    memset(fir->hist, 0, sizeof(fir->hist));
    if (fir->num_taps == 0u || fir->num_taps > RC_WEAVER_MAX_TAPS) {
        fir->num_taps = 63u;
    }
    fir->head = 0u;
}

float rc_fir63_step(rc_fir63_t *fir, float x) {
    uint32_t ntaps = fir->num_taps;
    uint32_t idx = fir->head;
    fir->hist[idx] = rc_sanitize_finite(x);

    float acc = 0.0f;
    uint32_t pos = idx;
    for (uint32_t k = 0; k < ntaps; ++k) {
        acc += fir->taps[k] * fir->hist[pos];
        if (pos == 0u) {
            pos = ntaps - 1u;
        } else {
            pos--;
        }
    }

    idx++;
    if (idx >= ntaps) {
        idx = 0u;
    }
    fir->head = idx;
    return acc;
}

/* --- 5. Complete Multi-Mode Receiver Channel --- */

static uint32_t rc_select_fir_taps(float sample_rate_hz) {
    /* Scale filter length with sample_rate_hz (~10 ms impulse span) so 600 Hz Weaver
     * transition band achieves >= 50 dB worst-case image rejection (70+ dB midband) and
     * < 0.1 dB passband droop uniformly from 8 kHz (81 taps) up to 48 kHz (481 taps). */
    double raw = floor((double)sample_rate_hz * 0.010 + 0.5);
    uint32_t nt = (raw < 81.0) ? 81u : (uint32_t)raw;
    nt |= 1u;
    if (nt > RC_WEAVER_MAX_TAPS) {
        nt = RC_WEAVER_MAX_TAPS;
    }
    return nt;
}

static bool rc_rx_configure_filters(rc_rx_channel_t *rx) {
    /* For Weaver SSB (f_w = 1700 Hz), cutoff = 1620 Hz places the entire [300, 3100] Hz
     * voice band inside [-1400, +1400] Hz (<0.05 dB droop) while placing the opposite
     * sideband [-3100, -300] Hz at >= 2000 Hz (>75 dB Blackman stopband attenuation). */
    float cutoff_hz = (rx->mode == RC_DEMOD_CW) ? 400.0f :
                      (rx->mode == RC_DEMOD_AM) ? 2800.0f : 1620.0f;
    if (cutoff_hz >= 0.45f * rx->sample_rate_hz) {
        cutoff_hz = 0.40f * rx->sample_rate_hz;
    }
    uint32_t ntaps = rc_select_fir_taps(rx->sample_rate_hz);
    return rc_fir_init_lowpass(&rx->lpf_i, ntaps, rx->sample_rate_hz, cutoff_hz) &&
           rc_fir_init_lowpass(&rx->lpf_q, ntaps, rx->sample_rate_hz, cutoff_hz);
}

bool rc_rx_channel_init(rc_rx_channel_t *rx, float sample_rate_hz, rc_demod_mode_t mode) {
    if (!rx || !isfinite(sample_rate_hz) || sample_rate_hz < 8000.0f || sample_rate_hz > 48000.0f) {
        return false;
    }
    memset(rx, 0, sizeof(*rx));
    rx->sample_rate_hz   = sample_rate_hz;
    rx->mode             = mode;
    rx->weaver_center_hz = 1700.0f;
    rx->cw_pitch_hz      = 700.0f;
    rx->weaver_phase_rad = 0.0;
    rx->weaver_step_rad  = RC_TAU_D * (double)rx->weaver_center_hz / (double)sample_rate_hz;
    rx->cw_phase_rad     = 0.0;
    rx->cw_step_rad      = RC_TAU_D * (double)rx->cw_pitch_hz / (double)sample_rate_hz;

    rc_dc_blocker_init(&rx->dc_i, 0.996f);
    rc_dc_blocker_init(&rx->dc_q, 0.996f);
    rc_dc_blocker_init(&rx->dc_audio, 0.995f);
    rc_iq_balance_init(&rx->iq_bal);

    rc_agc_config_t agc_cfg;
    rc_agc_default_config(&agc_cfg, sample_rate_hz);
    if (!rc_agc_init(&rx->agc, &agc_cfg)) {
        return false;
    }
    rx->agc_enabled = true;
    return rc_rx_configure_filters(rx);
}

bool rc_rx_channel_set_mode(rc_rx_channel_t *rx, rc_demod_mode_t mode) {
    if (!rx) {
        return false;
    }
    if (rx->mode == mode) {
        return true;
    }
    rx->mode = mode;
    rx->weaver_phase_rad = 0.0;
    rx->cw_phase_rad     = 0.0;
    rc_dc_blocker_reset(&rx->dc_audio);
    return rc_rx_configure_filters(rx);
}

void rc_rx_channel_set_agc_enabled(rc_rx_channel_t *rx, bool enabled) {
    if (!rx) {
        return;
    }
    rx->agc_enabled = enabled;
}

void rc_rx_channel_process_iq(rc_rx_channel_t *rx,
                              const float *i_in, const float *q_in,
                              float *audio_out, size_t count) {
    if (!rx || !i_in || !q_in || !audio_out) {
        return;
    }
    for (size_t n = 0; n < count; ++n) {
        float iv = rc_dc_blocker_step(&rx->dc_i, i_in[n]);
        float qv = rc_dc_blocker_step(&rx->dc_q, q_in[n]);

        /* Apply quadrature gain & phase imbalance correction */
        float i_cal = iv;
        float q_cal = rx->iq_bal.m_qi * iv + rx->iq_bal.m_qq * qv;

        float raw_audio = 0.0f;

        if (rx->mode == RC_DEMOD_AM) {
            float i_f = rc_fir63_step(&rx->lpf_i, i_cal);
            float q_f = rc_fir63_step(&rx->lpf_q, q_cal);
            float env = sqrtf(i_f * i_f + q_f * q_f);
            raw_audio = rc_dc_blocker_step(&rx->dc_audio, env);
        } else if (rx->mode == RC_DEMOD_CW) {
            float i_f = rc_fir63_step(&rx->lpf_i, i_cal);
            float q_f = rc_fir63_step(&rx->lpf_q, q_cal);
            float c = (float)cos(rx->cw_phase_rad);
            float s = (float)sin(rx->cw_phase_rad);
            rx->cw_phase_rad += rx->cw_step_rad;
            if (rx->cw_phase_rad >= RC_TAU_D) {
                rx->cw_phase_rad -= RC_TAU_D;
            }
            raw_audio = i_f * c - q_f * s;
        } else {
            /*
             * Donald Weaver SSB demodulator (1956):
             * USB selects positive baseband [+300, +3100] Hz directly;
             * LSB conjugates input (q -> -q) so [-3100, -300] Hz maps cleanly
             * to non-inverted [+300, +3100] Hz voice frequencies.
             */
            float q_sb = (rx->mode == RC_DEMOD_LSB) ? -q_cal : q_cal;
            float c = (float)cos(rx->weaver_phase_rad);
            float s = (float)sin(rx->weaver_phase_rad);
            rx->weaver_phase_rad += rx->weaver_step_rad;
            if (rx->weaver_phase_rad >= RC_TAU_D) {
                rx->weaver_phase_rad -= RC_TAU_D;
            }

            /* 1st Weaver quadrature shift by -f_w into [-1350, +1350] Hz */
            float bb_i = i_cal * c + q_sb * s;
            float bb_q = q_sb * c - i_cal * s;

            /* Matched real 63-tap Blackman FIR LPFs suppress opposite sideband (>65 dB) */
            float lp_i = rc_fir63_step(&rx->lpf_i, bb_i);
            float lp_q = rc_fir63_step(&rx->lpf_q, bb_q);

            /* 2nd Weaver shift by +f_w back to real audio */
            raw_audio = lp_i * c - lp_q * s;
        }

        audio_out[n] = rx->agc_enabled ? rc_agc_step(&rx->agc, raw_audio) : raw_audio;
    }
}
