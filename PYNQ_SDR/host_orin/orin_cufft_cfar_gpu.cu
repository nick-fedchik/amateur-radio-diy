#include "sdr3_orin_ring.h"

#include <cuda_runtime.h>
#include <cufft.h>

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CUDA_CHECK_RET(expr)                                                                     \
    do {                                                                                         \
        cudaError_t _err = (expr);                                                               \
        if (_err != cudaSuccess) {                                                               \
            fprintf(stderr, "[CUDA ERR] %s:%d: %s\n", __FILE__, __LINE__,                        \
                    cudaGetErrorString(_err));                                                   \
            return -1;                                                                           \
        }                                                                                        \
    } while (0)

#define CUFFT_CHECK_RET(expr)                                                                    \
    do {                                                                                         \
        cufftResult _res = (expr);                                                               \
        if (_res != CUFFT_SUCCESS) {                                                             \
            fprintf(stderr, "[CUFFT ERR] %s:%d: code=%d\n", __FILE__, __LINE__, (int)_res);      \
            return -1;                                                                           \
        }                                                                                        \
    } while (0)

#define BLOCK_T 16
#define BLOCK_F 32
#define RAD_T   (CFAR_TRAIN_T + CFAR_GUARD_T) /* 7  */
#define RAD_F   (CFAR_TRAIN_F + CFAR_GUARD_F) /* 13 */
#define TILE_T  (BLOCK_T + 2 * RAD_T)         /* 30 */
#define TILE_F  (BLOCK_F + 2 * RAD_F)         /* 58 */
#define SAT_STRIDE_F 60

struct orin_gpu_ctx {
    orin_zero_copy_ring_t *h_ring;
    orin_zero_copy_ring_t *d_ring;
    cudaStream_t           stream;
    cufftHandle            fft_plan;
    cudaEvent_t            ev_start;
    cudaEvent_t            ev_after_fft;
    cudaEvent_t            ev_end;

    float                 *d_bh_win;
    float                  win_power_norm;
    cufftComplex          *d_fft_in;     /* [4 * 512] */
    cufftComplex          *d_fft_out;    /* [4 * 512] */
    float                 *d_spec_hist;  /* [4 * CFAR_HIST_FRAMES * 512] */

    /* Mapped zero-copy status words (I/O-coherent after cudaStreamSynchronize on Orin & x86_64):
     * word 0: hit_count (lower 32 bits), word 1: atomicMax((snr_milli << 32) | (ch << 16) | bin) */
    unsigned long long    *h_hit_stats;
    unsigned long long    *d_hit_stats;

    double                 alpha;
    uint64_t               frames_pushed;
};

extern "C" double orin_cfar_alpha_from_pfa(int n_train, double p_fa) {
    return (double)n_train * (pow(p_fa, -1.0 / (double)n_train) - 1.0);
}

/* Unpack two consecutive 256-sample TDM frames (50% Welch overlap = 512 samples x 4 channels)
 * directly from zero-copy mapped memory and apply 4-term Blackman-Harris window (-92 dB). */
__global__ void k_unpack_window_512(const orin_zero_copy_ring_t * __restrict__ d_ring,
                                    uint32_t slot_prev,
                                    uint32_t slot_cur,
                                    const float * __restrict__ bh_win,
                                    cufftComplex * __restrict__ fft_in) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= SDR3_NUM_CHANNELS * SDR3_NFFT) {
        return;
    }
    uint32_t ch   = idx / SDR3_NFFT;
    uint32_t samp = idx % SDR3_NFFT;

    const int16_t *iq_src = (samp < SDR3_SAMPLES_PER_CH)
                                ? d_ring->slots[slot_prev].pkt.iq_interleaved
                                : d_ring->slots[slot_cur].pkt.iq_interleaved;
    uint32_t local_s = (samp < SDR3_SAMPLES_PER_CH) ? samp : (samp - SDR3_SAMPLES_PER_CH);
    uint32_t tdm_idx = (local_s * SDR3_NUM_CHANNELS + ch) * 2U;

    float w  = bh_win[samp] * (1.0f / 32768.0f);
    float re = (float)iq_src[tdm_idx + 0U] * w;
    float im = (float)iq_src[tdm_idx + 1U] * w;

    fft_in[idx] = make_cuFloatComplex(re, im);
}

/* Compute FFT-shifted power spectrum P[ch, hist_row, k_shifted] = (Re^2 + Im^2) / W_norm */
__global__ void k_power_history_update(const cufftComplex * __restrict__ fft_out,
                                       float inv_win_norm,
                                       uint32_t hist_row,
                                       float * __restrict__ spec_hist) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= SDR3_NUM_CHANNELS * SDR3_NFFT) {
        return;
    }
    uint32_t ch        = idx / SDR3_NFFT;
    uint32_t k         = idx % SDR3_NFFT;
    uint32_t k_shifted = (k + (SDR3_NFFT / 2U)) & (SDR3_NFFT - 1U);

    cufftComplex c = fft_out[idx];
    float pwr = (c.x * c.x + c.y * c.y) * inv_win_norm;

    size_t dst = ((size_t)ch * CFAR_HIST_FRAMES + (size_t)hist_row) * SDR3_NFFT + k_shifted;
    spec_hist[dst] = pwr;
}

__device__ __forceinline__ double sat_rect_sum(const double s_sat[TILE_T + 1][SAT_STRIDE_F],
                                               int r0, int c0, int r1, int c1) {
    return s_sat[r1 + 1][c1 + 1] - s_sat[r0][c1 + 1] - s_sat[r1 + 1][c0] + s_sat[r0][c0];
}

/* O(1)-per-pixel 2D CA-CFAR via tile-local fp64 2D Summed-Area Table (box-filter difference).
 * Evaluates interior cells [RAD_T .. num_rows - RAD_T - 1] x [RAD_F .. num_cols - RAD_F - 1]. */
__global__ void k_ca_cfar_2d_sat(const float * __restrict__ power_mat,
                                 uint32_t num_rows,
                                 uint32_t num_cols,
                                 double alpha,
                                 uint8_t * __restrict__ hit_mask,
                                 unsigned long long * __restrict__ total_hits) {
    __shared__ double s_sat[TILE_T + 1][SAT_STRIDE_F];

    const int tid      = threadIdx.y * BLOCK_F + threadIdx.x;
    const int nthreads = BLOCK_T * BLOCK_F; /* 512 */

    const int base_r = (int)(blockIdx.y * BLOCK_T);
    const int base_c = (int)(blockIdx.x * BLOCK_F);

    /* Zero first row & column of 1-indexed SAT */
    for (int c = tid; c <= TILE_F; c += nthreads) {
        s_sat[0][c] = 0.0;
    }
    if (tid <= TILE_T) {
        s_sat[tid][0] = 0.0;
    }

    /* Cooperatively load 30 x 58 tile (1740 elements) into s_sat[r+1][c+1] */
    const int tile_elems = TILE_T * TILE_F;
    for (int idx = tid; idx < tile_elems; idx += nthreads) {
        int tr = idx / TILE_F;
        int tc = idx % TILE_F;
        int gr = base_r + tr;
        int gc = base_c + tc;
        double val = 0.0;
        if (gr >= 0 && gr < (int)num_rows && gc >= 0 && gc < (int)num_cols) {
            val = (double)power_mat[(size_t)gr * num_cols + (size_t)gc];
        }
        s_sat[tr + 1][tc + 1] = val;
    }
    __syncthreads();

    /* Horizontal prefix sum across each of the 30 rows */
    if (tid < TILE_T) {
        int r = tid + 1;
        double acc = 0.0;
        for (int c = 1; c <= TILE_F; c++) {
            acc += s_sat[r][c];
            s_sat[r][c] = acc;
        }
    }
    __syncthreads();

    /* Vertical prefix sum across each of the 58 columns */
    if (tid < TILE_F) {
        int c = tid + 1;
        double acc = 0.0;
        for (int r = 1; r <= TILE_T; r++) {
            acc += s_sat[r][c];
            s_sat[r][c] = acc;
        }
    }
    __syncthreads();

    /* Each thread evaluates one interior CUT cell in O(1) via 2 box-filter lookups */
    int cut_r = base_r + RAD_T + (int)threadIdx.y;
    int cut_c = base_c + RAD_F + (int)threadIdx.x;

    unsigned int local_hit = 0U;
    if (cut_r < (int)num_rows - RAD_T && cut_c < (int)num_cols - RAD_F) {
        int tr = RAD_T + (int)threadIdx.y;
        int tc = RAD_F + (int)threadIdx.x;

        double outer_sum = sat_rect_sum(s_sat, tr - RAD_T, tc - RAD_F, tr + RAD_T, tc + RAD_F);
        double inner_sum = sat_rect_sum(s_sat, tr - CFAR_GUARD_T, tc - CFAR_GUARD_F,
                                        tr + CFAR_GUARD_T, tc + CFAR_GUARD_F);
        double noise_est = (outer_sum - inner_sum) * (1.0 / (double)CFAR_N_TRAIN);
        double cut_pwr   = (double)power_mat[(size_t)cut_r * num_cols + (size_t)cut_c];

        if (cut_pwr > alpha * noise_est) {
            local_hit = 1U;
        }
        if (hit_mask != NULL) {
            hit_mask[(size_t)cut_r * num_cols + (size_t)cut_c] = (uint8_t)local_hit;
        }
    }

    /* Block-wide warp reduction to minimize global atomic contention */
    unsigned int mask = 0xFFFFFFFFU;
    for (int offset = 16; offset > 0; offset >>= 1) {
        local_hit += __shfl_down_sync(mask, local_hit, offset);
    }
    __shared__ unsigned int s_warp_sums[16];
    if ((tid & 31) == 0) {
        s_warp_sums[tid >> 5] = local_hit;
    }
    __syncthreads();
    if (tid == 0) {
        unsigned int block_sum = 0U;
        for (int w = 0; w < (nthreads >> 5); w++) {
            block_sum += s_warp_sums[w];
        }
        if (block_sum > 0U) {
            atomicAdd(total_hits, (unsigned long long)block_sum);
        }
    }
}

/* Streaming circular-history 2D CA-CFAR for the 4 DDC channels (15 x 512 sliding window per channel).
 * Evaluates the center frame (t_center = hist_wr - RAD_T) across all valid bins [RAD_F .. 511 - RAD_F]. */
__global__ void k_streaming_cfar_4ch(const float * __restrict__ spec_hist,
                                     uint32_t latest_hist_row,
                                     double alpha,
                                     unsigned long long * __restrict__ hit_stats) {
    /* Grid: blockIdx.y = ch (0..3), blockIdx.x = freq tile (0..15), blockDim = (32, 1) */
    __shared__ double s_sat[CFAR_OUTER_T + 1][SAT_STRIDE_F];

    const uint32_t ch     = blockIdx.y;
    const int      tid    = (int)threadIdx.x; /* 0..31 */
    const int      base_c = (int)(blockIdx.x * BLOCK_F) - RAD_F;

    for (int c = tid; c <= TILE_F; c += BLOCK_F) {
        s_sat[0][c] = 0.0;
    }
    if (tid <= CFAR_OUTER_T) {
        s_sat[tid][0] = 0.0;
    }

    /* Chronological rows r = 0..14 map to circular history (latest_hist_row + 16 - 14 + r) % 16 */
    const size_t ch_base = (size_t)ch * CFAR_HIST_FRAMES * SDR3_NFFT;
    for (int r = 0; r < CFAR_OUTER_T; r++) {
        uint32_t h_row = (latest_hist_row + CFAR_HIST_FRAMES - (CFAR_OUTER_T - 1U) + (uint32_t)r) % CFAR_HIST_FRAMES;
        for (int c = tid; c < TILE_F; c += BLOCK_F) {
            int gc = base_c + c;
            /* Wrap frequency cyclically at edges or clamp to edge bin */
            int clamped_c = (gc < 0) ? 0 : ((gc >= (int)SDR3_NFFT) ? ((int)SDR3_NFFT - 1) : gc);
            s_sat[r + 1][c + 1] = (double)spec_hist[ch_base + (size_t)h_row * SDR3_NFFT + (size_t)clamped_c];
        }
    }
    __syncthreads();

    /* Horizontal prefix sum (15 rows) */
    if (tid < CFAR_OUTER_T) {
        int r = tid + 1;
        double acc = 0.0;
        for (int c = 1; c <= TILE_F; c++) {
            acc += s_sat[r][c];
            s_sat[r][c] = acc;
        }
    }
    __syncthreads();

    /* Vertical prefix sum (58 cols, 2 cols per thread) */
    for (int c = tid + 1; c <= TILE_F; c += BLOCK_F) {
        double acc = 0.0;
        for (int r = 1; r <= CFAR_OUTER_T; r++) {
            acc += s_sat[r][c];
            s_sat[r][c] = acc;
        }
    }
    __syncthreads();

    int cut_bin = (int)(blockIdx.x * BLOCK_F) + tid;
    if (cut_bin >= RAD_F && cut_bin < (int)SDR3_NFFT - RAD_F) {
        int tc = RAD_F + tid;
        int tr = RAD_T; /* Center row 7 of 0..14 */

        double outer_sum = s_sat[CFAR_OUTER_T][tc + RAD_F + 1]
                         - s_sat[0][tc + RAD_F + 1]
                         - s_sat[CFAR_OUTER_T][tc - RAD_F]
                         + s_sat[0][tc - RAD_F];
        double inner_sum = s_sat[tr + CFAR_GUARD_T + 1][tc + CFAR_GUARD_F + 1]
                         - s_sat[tr - CFAR_GUARD_T][tc + CFAR_GUARD_F + 1]
                         - s_sat[tr + CFAR_GUARD_T + 1][tc - CFAR_GUARD_F]
                         + s_sat[tr - CFAR_GUARD_T][tc - CFAR_GUARD_F];
        double noise_est = (outer_sum - inner_sum) * (1.0 / (double)CFAR_N_TRAIN);

        uint32_t center_h_row = (latest_hist_row + CFAR_HIST_FRAMES - RAD_T) % CFAR_HIST_FRAMES;
        double cut_pwr = (double)spec_hist[ch_base + (size_t)center_h_row * SDR3_NFFT + (size_t)cut_bin];

        if (cut_pwr > alpha * noise_est && noise_est > 0.0) {
            atomicAdd(&hit_stats[0], 1ULL);
            float snr_db = 10.0f * log10f((float)(cut_pwr / noise_est));
            uint32_t snr_milli = (snr_db > 0.0f) ? (uint32_t)(snr_db * 1000.0f) : 0U;
            unsigned long long packed_peak =
                ((unsigned long long)snr_milli << 32) |
                ((unsigned long long)(ch & 0xFFFFU) << 16) |
                (unsigned long long)((uint32_t)cut_bin & 0xFFFFU);
            atomicMax(&hit_stats[1], packed_peak);
        }
    }
}

/* SplitMix64 + Box-Muller complex AWGN power generator:
 * Under H0, z ~ CN(0, 1) => Re, Im ~ N(0, 1/2) => P = |z|^2 ~ Exp(1) exactly! */
__device__ __forceinline__ uint64_t splitmix64_step(uint64_t x) {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}

__global__ void k_generate_exp1_awgn_power(float * __restrict__ power_mat,
                                           size_t total_cells,
                                           uint64_t seed) {
    size_t idx = (size_t)blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= total_cells) {
        return;
    }
    /* Exact inverse-CDF of |CN(0, sigma^2=1)|^2 = -ln(U), with 53-bit uniform U in (0, 1] */
    uint64_t r = splitmix64_step(seed ^ (uint64_t)idx);
    double u = ((double)(r >> 11) + 0.5) * (1.0 / 9007199254740992.0);
    power_mat[idx] = (float)(-log(u));
}

__global__ void k_inject_test_targets(float * __restrict__ power_mat,
                                      uint32_t num_cols,
                                      uint32_t num_targets,
                                      float snr_linear) {
    uint32_t t = blockIdx.x * blockDim.x + threadIdx.x;
    if (t >= num_targets) {
        return;
    }
    /* Space targets 64 rows and 96 cols apart so their 15x27 CFAR windows never overlap */
    uint32_t r = 32U + (t / 20U) * 64U;
    uint32_t c = 48U + (t % 20U) * 96U;
    power_mat[(size_t)r * num_cols + c] += snr_linear;
}

extern "C" int orin_gpu_pipeline_init(orin_gpu_ctx_t **out_ctx,
                                      orin_zero_copy_ring_t **out_mapped_ring,
                                      double p_fa) {
    if (out_ctx == NULL || out_mapped_ring == NULL) {
        return -1;
    }
    cudaError_t flag_err = cudaSetDeviceFlags(cudaDeviceMapHost);
    if (flag_err != cudaSuccess && flag_err != cudaErrorSetOnActiveProcess) {
        return -1;
    }
    (void)cudaGetLastError();

    orin_gpu_ctx_t *ctx = (orin_gpu_ctx_t *)calloc(1U, sizeof(*ctx));
    if (ctx == NULL) {
        return -1;
    }
    ctx->alpha = orin_cfar_alpha_from_pfa(CFAR_N_TRAIN, p_fa);

    CUDA_CHECK_RET(cudaHostAlloc((void **)&ctx->h_ring, sizeof(orin_zero_copy_ring_t), cudaHostAllocMapped));
    memset(ctx->h_ring, 0, sizeof(orin_zero_copy_ring_t));
    CUDA_CHECK_RET(cudaHostGetDevicePointer((void **)&ctx->d_ring, ctx->h_ring, 0));

    CUDA_CHECK_RET(cudaHostAlloc((void **)&ctx->h_hit_stats, 2U * sizeof(unsigned long long), cudaHostAllocMapped));
    memset(ctx->h_hit_stats, 0, 2U * sizeof(unsigned long long));
    CUDA_CHECK_RET(cudaHostGetDevicePointer((void **)&ctx->d_hit_stats, ctx->h_hit_stats, 0));

    CUDA_CHECK_RET(cudaStreamCreateWithFlags(&ctx->stream, cudaStreamNonBlocking));
    CUDA_CHECK_RET(cudaEventCreate(&ctx->ev_start));
    CUDA_CHECK_RET(cudaEventCreate(&ctx->ev_after_fft));
    CUDA_CHECK_RET(cudaEventCreate(&ctx->ev_end));

    float h_win[SDR3_NFFT];
    double sum_sq = 0.0;
    const double two_pi = 6.28318530717958647692;
    for (uint32_t n = 0; n < SDR3_NFFT; n++) {
        double phase = two_pi * (double)n / (double)SDR3_NFFT;
        double w = 0.35875
                 - 0.48829 * cos(phase)
                 + 0.14128 * cos(2.0 * phase)
                 - 0.01168 * cos(3.0 * phase);
        h_win[n] = (float)w;
        sum_sq += w * w;
    }
    ctx->win_power_norm = (float)sum_sq;

    CUDA_CHECK_RET(cudaMalloc((void **)&ctx->d_bh_win, SDR3_NFFT * sizeof(float)));
    CUDA_CHECK_RET(cudaMemcpy(ctx->d_bh_win, h_win, SDR3_NFFT * sizeof(float), cudaMemcpyHostToDevice));

    CUDA_CHECK_RET(cudaMalloc((void **)&ctx->d_fft_in, SDR3_NUM_CHANNELS * SDR3_NFFT * sizeof(cufftComplex)));
    CUDA_CHECK_RET(cudaMalloc((void **)&ctx->d_fft_out, SDR3_NUM_CHANNELS * SDR3_NFFT * sizeof(cufftComplex)));

    size_t hist_bytes = (size_t)SDR3_NUM_CHANNELS * CFAR_HIST_FRAMES * SDR3_NFFT * sizeof(float);
    CUDA_CHECK_RET(cudaMalloc((void **)&ctx->d_spec_hist, hist_bytes));
    CUDA_CHECK_RET(cudaMemset(ctx->d_spec_hist, 0, hist_bytes));

    CUFFT_CHECK_RET(cufftPlan1d(&ctx->fft_plan, (int)SDR3_NFFT, CUFFT_C2C, (int)SDR3_NUM_CHANNELS));
    CUFFT_CHECK_RET(cufftSetStream(ctx->fft_plan, ctx->stream));

    *out_ctx         = ctx;
    *out_mapped_ring = ctx->h_ring;
    return 0;
}

extern "C" int orin_gpu_reset_history(orin_gpu_ctx_t *ctx) {
    if (ctx == NULL) {
        return -1;
    }
    size_t hist_bytes = (size_t)SDR3_NUM_CHANNELS * CFAR_HIST_FRAMES * SDR3_NFFT * sizeof(float);
    CUDA_CHECK_RET(cudaMemsetAsync(ctx->d_spec_hist, 0, hist_bytes, ctx->stream));
    CUDA_CHECK_RET(cudaStreamSynchronize(ctx->stream));
    ctx->frames_pushed = 0ULL;
    return 0;
}

extern "C" int orin_gpu_process_slot(orin_gpu_ctx_t *ctx,
                                     uint64_t slot_idx,
                                     orin_gpu_frame_metrics_t *out_metrics) {
    if (ctx == NULL || out_metrics == NULL) {
        return -1;
    }
    uint32_t slot_cur  = (uint32_t)(slot_idx % SDR3_RING_SLOTS);
    uint32_t slot_prev = (slot_idx == 0ULL) ? slot_cur : (uint32_t)((slot_idx - 1ULL) % SDR3_RING_SLOTS);
    uint32_t hist_row  = (uint32_t)(ctx->frames_pushed % CFAR_HIST_FRAMES);

    ctx->h_hit_stats[0] = 0ULL;
    ctx->h_hit_stats[1] = 0ULL;

    CUDA_CHECK_RET(cudaEventRecord(ctx->ev_start, ctx->stream));

    const uint32_t total_bins = SDR3_NUM_CHANNELS * SDR3_NFFT; /* 2048 */
    k_unpack_window_512<<<(total_bins + 255U) / 256U, 256U, 0, ctx->stream>>>(
        ctx->d_ring, slot_prev, slot_cur, ctx->d_bh_win, ctx->d_fft_in);

    CUFFT_CHECK_RET(cufftExecC2C(ctx->fft_plan, ctx->d_fft_in, ctx->d_fft_out, CUFFT_FORWARD));

    k_power_history_update<<<(total_bins + 255U) / 256U, 256U, 0, ctx->stream>>>(
        ctx->d_fft_out, 1.0f / ctx->win_power_norm, hist_row, ctx->d_spec_hist);

    CUDA_CHECK_RET(cudaEventRecord(ctx->ev_after_fft, ctx->stream));

    if (ctx->frames_pushed + 1ULL >= CFAR_OUTER_T) {
        dim3 grid(SDR3_NFFT / BLOCK_F, SDR3_NUM_CHANNELS);
        dim3 block(BLOCK_F, 1U);
        k_streaming_cfar_4ch<<<grid, block, 0, ctx->stream>>>(
            ctx->d_spec_hist, hist_row, ctx->alpha, ctx->d_hit_stats);
    }

    CUDA_CHECK_RET(cudaEventRecord(ctx->ev_end, ctx->stream));
    CUDA_CHECK_RET(cudaStreamSynchronize(ctx->stream));

    ctx->frames_pushed++;

    float fft_ms = 0.0f, cfar_ms = 0.0f, tot_ms = 0.0f;
    CUDA_CHECK_RET(cudaEventElapsedTime(&fft_ms, ctx->ev_start, ctx->ev_after_fft));
    CUDA_CHECK_RET(cudaEventElapsedTime(&cfar_ms, ctx->ev_after_fft, ctx->ev_end));
    CUDA_CHECK_RET(cudaEventElapsedTime(&tot_ms, ctx->ev_start, ctx->ev_end));

    unsigned long long pk = ctx->h_hit_stats[1];
    out_metrics->win_fft_ms   = fft_ms;
    out_metrics->cfar_ms      = cfar_ms;
    out_metrics->total_gpu_ms = tot_ms;
    out_metrics->hit_count    = (uint32_t)ctx->h_hit_stats[0];
    out_metrics->peak_ch      = (uint32_t)((pk >> 16) & 0xFFFFULL);
    out_metrics->peak_bin     = (uint32_t)(pk & 0xFFFFULL);
    out_metrics->peak_snr_db  = (float)((uint32_t)(pk >> 32)) * 0.001f;
    return 0;
}

extern "C" int orin_gpu_run_cfar_awgn_validation(double p_fa,
                                                 uint32_t num_rows,
                                                 uint32_t num_cols,
                                                 uint64_t seed,
                                                 orin_cfar_awgn_report_t *out_rep) {
    if (out_rep == NULL || num_rows <= 2U * RAD_T || num_cols <= 2U * RAD_F) {
        return -1;
    }
    const size_t total_cells = (size_t)num_rows * (size_t)num_cols;
    const uint64_t eval_rows = (uint64_t)(num_rows - 2U * RAD_T);
    const uint64_t eval_cols = (uint64_t)(num_cols - 2U * RAD_F);
    const uint64_t eval_cells = eval_rows * eval_cols;

    double alpha = orin_cfar_alpha_from_pfa(CFAR_N_TRAIN, p_fa);

    float *d_power = NULL;
    uint8_t *d_hits = NULL;
    unsigned long long *d_hit_cnt = NULL;
    cudaEvent_t ev0, ev1;

    CUDA_CHECK_RET(cudaMalloc((void **)&d_power, total_cells * sizeof(float)));
    CUDA_CHECK_RET(cudaMalloc((void **)&d_hits, total_cells * sizeof(uint8_t)));
    CUDA_CHECK_RET(cudaMalloc((void **)&d_hit_cnt, sizeof(unsigned long long)));
    CUDA_CHECK_RET(cudaEventCreate(&ev0));
    CUDA_CHECK_RET(cudaEventCreate(&ev1));

    /* 1. Pure H0 AWGN false-alarm verification over >= 10^7 cells */
    CUDA_CHECK_RET(cudaMemset(d_hits, 0, total_cells * sizeof(uint8_t)));
    CUDA_CHECK_RET(cudaMemset(d_hit_cnt, 0, sizeof(unsigned long long)));

    k_generate_exp1_awgn_power<<<(uint32_t)((total_cells + 255U) / 256U), 256U>>>(
        d_power, total_cells, seed);

    dim3 block(BLOCK_F, BLOCK_T);
    dim3 grid((uint32_t)((eval_cols + BLOCK_F - 1U) / BLOCK_F),
              (uint32_t)((eval_rows + BLOCK_T - 1U) / BLOCK_T));

    CUDA_CHECK_RET(cudaEventRecord(ev0));
    k_ca_cfar_2d_sat<<<grid, block>>>(d_power, num_rows, num_cols, alpha, d_hits, d_hit_cnt);
    CUDA_CHECK_RET(cudaEventRecord(ev1));
    CUDA_CHECK_RET(cudaEventSynchronize(ev1));

    float kernel_ms = 0.0f;
    CUDA_CHECK_RET(cudaEventElapsedTime(&kernel_ms, ev0, ev1));

    unsigned long long h_false_alarms = 0ULL;
    CUDA_CHECK_RET(cudaMemcpy(&h_false_alarms, d_hit_cnt, sizeof(unsigned long long), cudaMemcpyDeviceToHost));

    /* 2. Inject 200 isolated +16 dB (SNR_linear = 40.0) point targets and verify 100% detection */
    const uint32_t n_targets = 200U;
    k_inject_test_targets<<<1U, 256U>>>(d_power, num_cols, n_targets, 40.0f);
    CUDA_CHECK_RET(cudaMemset(d_hits, 0, total_cells * sizeof(uint8_t)));
    CUDA_CHECK_RET(cudaMemset(d_hit_cnt, 0, sizeof(unsigned long long)));
    k_ca_cfar_2d_sat<<<grid, block>>>(d_power, num_rows, num_cols, alpha, d_hits, d_hit_cnt);
    CUDA_CHECK_RET(cudaDeviceSynchronize());

    uint8_t *h_mask = (uint8_t *)malloc(total_cells);
    uint32_t det_targets = 0U;
    if (h_mask != NULL) {
        CUDA_CHECK_RET(cudaMemcpy(h_mask, d_hits, total_cells, cudaMemcpyDeviceToHost));
        for (uint32_t t = 0; t < n_targets; t++) {
            uint32_t r = 32U + (t / 20U) * 64U;
            uint32_t c = 48U + (t % 20U) * 96U;
            if (h_mask[(size_t)r * num_cols + c] != 0U) {
                det_targets++;
            }
        }
        free(h_mask);
    }

    cudaEventDestroy(ev0);
    cudaEventDestroy(ev1);
    cudaFree(d_hit_cnt);
    cudaFree(d_hits);
    cudaFree(d_power);

    out_rep->evaluated_cells  = eval_cells;
    out_rep->false_alarms     = (uint64_t)h_false_alarms;
    out_rep->empirical_pfa    = (double)h_false_alarms / (double)eval_cells;
    out_rep->target_pfa       = p_fa;
    out_rep->alpha_threshold  = alpha;
    out_rep->injected_targets = n_targets;
    out_rep->detected_targets = det_targets;
    out_rep->kernel_ms        = kernel_ms;
    return 0;
}

extern "C" void orin_gpu_pipeline_destroy(orin_gpu_ctx_t *ctx) {
    if (ctx == NULL) {
        return;
    }
    cufftDestroy(ctx->fft_plan);
    cudaFree(ctx->d_spec_hist);
    cudaFree(ctx->d_fft_out);
    cudaFree(ctx->d_fft_in);
    cudaFree(ctx->d_bh_win);
    cudaEventDestroy(ctx->ev_end);
    cudaEventDestroy(ctx->ev_after_fft);
    cudaEventDestroy(ctx->ev_start);
    cudaStreamDestroy(ctx->stream);
    cudaFreeHost(ctx->h_hit_stats);
    cudaFreeHost(ctx->h_ring);
    free(ctx);
}
