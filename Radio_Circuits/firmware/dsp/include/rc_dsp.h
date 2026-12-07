/*
 * SPDX-License-Identifier: MIT
 *
 * Portable C11 Receiver DSP Library for Radio_Circuits Parts 2-3 (RP2350 / Host)
 * - Zero dynamic memory allocation on all initialization and block-processing paths
 * - Single-pole DC blocker with startup settling guard
 * - Two-stage RMS + asymmetric attack/release digital AGC with noise gate & hang timer
 * - Analog I/Q amplitude & phase imbalance compensator + blind block estimator
 * - Multi-mode baseband receiver: AM, CW, and Donald Weaver SSB (USB / LSB)
 */

#ifndef RC_DSP_H
#define RC_DSP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RC_WEAVER_MAX_TAPS 511u
#define RC_WEAVER_FIR_TAPS 161u /* Default tap count at 16 kHz */

typedef enum {
    RC_DEMOD_AM  = 0,
    RC_DEMOD_CW  = 1,
    RC_DEMOD_USB = 2,
    RC_DEMOD_LSB = 3
} rc_demod_mode_t;

/* 1. Single-pole high-pass DC offset blocker: y[n] = x[n] - x[n-1] + pole * y[n-1] */
typedef struct {
    float pole;
    float x_prev;
    float y_prev;
    bool  primed;
} rc_dc_blocker_t;

void  rc_dc_blocker_init(rc_dc_blocker_t *st, float pole);
void  rc_dc_blocker_reset(rc_dc_blocker_t *st);
float rc_dc_blocker_step(rc_dc_blocker_t *st, float x);
void  rc_dc_blocker_process(rc_dc_blocker_t *st, const float *in, float *out, size_t count);

/* 2. Asymmetric Digital Automatic Gain Control (AGC) */
typedef struct {
    float    target_rms;       /* Desired output RMS amplitude (e.g. 0.25f) */
    float    noise_floor_rms;  /* Below this RMS input, freeze/relax gain instead of boosting noise */
    float    min_gain;         /* Minimum linear gain (e.g. 0.001f = -60 dB) */
    float    max_gain;         /* Maximum linear gain (e.g. 1000.0f = +60 dB) */
    float    rms_alpha;        /* Short-window RMS power smoothing coefficient */
    float    attack_alpha;     /* Fast envelope rise coefficient when input increases */
    float    release_alpha;    /* Slow envelope decay coefficient when input drops */
    uint32_t hang_samples;     /* Hold duration in samples before release begins */

    float    pwr_est;          /* Short-term mean-square state */
    float    env_est;          /* Asymmetric tracked RMS envelope */
    float    current_gain;     /* Last applied linear gain */
    float    last_peak_pre;    /* Peak |x| before AGC in most recent block */
    uint32_t hang_counter;     /* Remaining hang samples */
} rc_agc_t;

typedef struct {
    float sample_rate_hz;
    float target_rms;
    float noise_floor_rms;
    float min_gain;
    float max_gain;
    float rms_window_ms;
    float attack_ms;
    float release_ms;
    float hang_ms;
} rc_agc_config_t;

void  rc_agc_default_config(rc_agc_config_t *cfg, float sample_rate_hz);
bool  rc_agc_init(rc_agc_t *st, const rc_agc_config_t *cfg);
void  rc_agc_reset(rc_agc_t *st);
float rc_agc_step(rc_agc_t *st, float x);
void  rc_agc_process(rc_agc_t *st, const float *in, float *out, size_t count);

/* 3. Quadrature I/Q Amplitude & Phase Imbalance Compensation */
typedef struct {
    float m_qi;   /* Cross-term coefficient: -tan(phase_err_rad) */
    float m_qq;   /* Quadrature scale: 1 / (gain_ratio * cos(phase_err_rad)) */
} rc_iq_balance_t;

void rc_iq_balance_init(rc_iq_balance_t *st);
bool rc_iq_balance_set_params(rc_iq_balance_t *st, float q_over_i_gain, float phase_err_rad);
bool rc_iq_balance_estimate(const float *i_in, const float *q_in, size_t count,
                            float *out_q_over_i_gain, float *out_phase_err_rad);
void rc_iq_balance_process(const rc_iq_balance_t *st,
                           const float *i_in, const float *q_in,
                           float *i_out, float *q_out, size_t count);

/* 4. Symmetric Blackman FIR Low-Pass Filter (up to RC_WEAVER_MAX_TAPS, zero heap allocation) */
typedef struct {
    float    taps[RC_WEAVER_MAX_TAPS];
    float    hist[RC_WEAVER_MAX_TAPS];
    uint32_t num_taps;
    uint32_t head;
} rc_fir_t;

typedef rc_fir_t rc_fir63_t;

bool  rc_fir_init_lowpass(rc_fir_t *fir, uint32_t num_taps, float sample_rate_hz, float cutoff_hz);
bool  rc_fir63_init_lowpass(rc_fir63_t *fir, float sample_rate_hz, float cutoff_hz);
void  rc_fir63_reset(rc_fir63_t *fir);
float rc_fir63_step(rc_fir63_t *fir, float x);

/* 5. Complete Quadrature Receiver Channel (DC block + IQ balance + AM/CW/Weaver SSB + AGC)
 * Supported sample_rate_hz range: [8000.0f, 48000.0f] (scales FIR length automatically;
 * note: at 48 kHz, 481-tap dual FIR uses ~46 MMAC/s — decimate to 12..16 kHz first on
 * Cortex-M33 / RP2350 for minimal power consumption). */
typedef struct {
    float            sample_rate_hz;
    rc_demod_mode_t  mode;
    float            weaver_center_hz;
    float            cw_pitch_hz;

    double           weaver_phase_rad;
    double           weaver_step_rad;
    double           cw_phase_rad;
    double           cw_step_rad;

    rc_dc_blocker_t  dc_i;
    rc_dc_blocker_t  dc_q;
    rc_dc_blocker_t  dc_audio;
    rc_iq_balance_t  iq_bal;
    rc_fir_t         lpf_i;
    rc_fir_t         lpf_q;
    rc_agc_t         agc;
    bool             agc_enabled;
} rc_rx_channel_t;

bool rc_rx_channel_init(rc_rx_channel_t *rx, float sample_rate_hz, rc_demod_mode_t mode);
bool rc_rx_channel_set_mode(rc_rx_channel_t *rx, rc_demod_mode_t mode);
void rc_rx_channel_set_agc_enabled(rc_rx_channel_t *rx, bool enabled);
void rc_rx_channel_process_iq(rc_rx_channel_t *rx,
                              const float *i_in, const float *q_in,
                              float *audio_out, size_t count);

#ifdef __cplusplus
}
#endif

#endif /* RC_DSP_H */
