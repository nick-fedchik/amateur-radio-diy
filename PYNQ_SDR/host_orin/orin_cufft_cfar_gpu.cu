#include "sdr3_orin_ring.h"

#include <cuda_fp16.h>
#include <cuda_runtime.h>
#include <cufft.h>
#ifdef HAVE_TENSORRT
#include <NvInfer.h>
#endif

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

#ifdef HAVE_TENSORRT
namespace {
class OrinTrtLogger final : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char *msg) noexcept override {
        if (severity <= Severity::kWARNING) {
            fprintf(stderr, "[TRT] %s\n", msg);
        }
    }
};
} // namespace
#endif

struct orin_gpu_ctx {
    orin_zero_copy_ring_t *h_ring;
    orin_zero_copy_ring_t *d_ring;
    cudaStream_t           stream;
    cufftHandle            fft_plan;
    cudaEvent_t            ev_start;
    cudaEvent_t            ev_after_fft;
    cudaEvent_t            ev_after_cfar;
    cudaEvent_t            ev_end;

    float                 *d_bh_win;
    float                  win_power_norm;
    cufftComplex          *d_fft_in;     /* [4 * 512] */
    cufftComplex          *d_fft_out;    /* [4 * 512] */
    cufftComplex          *d_iq_hist;    /* [SDR3_MAX_NODES * CFAR_HIST_FRAMES * 4 * 256] */
    float                 *d_spec_hist;  /* [SDR3_MAX_NODES * 4 * CFAR_HIST_FRAMES * 512] */

    /* Mapped zero-copy status words (I/O-coherent after cudaStreamSynchronize on Orin & x86_64):
     * word 0: hit_count (lower 32 bits), word 1: atomicMax((pwr_f32_bits << 32) | (ch << 16) | bin) */
    unsigned long long    *h_hit_stats;
    unsigned long long    *d_hit_stats;

    /* TensorRT FP16 1D-ResNet I/O buffers (`iq_in`: FP16 [1,2,256], `logits`: mapped FP32 [1,6]) */
    __half                *d_trt_in;
    float                 *h_trt_logits;
    float                 *d_trt_logits;
    bool                   trt_loaded;
#ifdef HAVE_TENSORRT
    OrinTrtLogger               *trt_logger;
    nvinfer1::IRuntime          *trt_runtime;
    nvinfer1::ICudaEngine       *trt_engine;
    nvinfer1::IExecutionContext *trt_ctx;
#endif

    double                 alpha;
    uint64_t               node_frames[SDR3_MAX_NODES];
};

extern "C" const char *orin_amc_class_name(int class_id) {
    static const char *const kNames[SDR3_AMC_CLASSES] = {
        "CW", "AM", "NFM", "QPSK", "FHSS", "LFM"
    };
    if (class_id < 0 || class_id >= (int)SDR3_AMC_CLASSES) {
        return "NONE";
    }
    return kNames[class_id];
}

extern "C" double orin_cfar_alpha_from_pfa(int n_train, double p_fa) {
    return (double)n_train * (pow(p_fa, -1.0 / (double)n_train) - 1.0);
}

/* Per-node 50% Welch overlap unpacker + unwindowed circular I/Q history recorder.
 * Writes current 256-sample frame to disjoint row `hist_row` while reading previous 256 samples
 * from read-only row `prev_row = (hist_row + 15) % 16` (zero inter-block read/write hazard). */
__global__ void k_unpack_window_512(const orin_zero_copy_ring_t * __restrict__ d_ring,
                                    uint32_t slot_cur,
                                    uint32_t node_id,
                                    uint32_t hist_row,
                                    bool first_node_frame,
                                    const float * __restrict__ bh_win,
                                    cufftComplex * __restrict__ d_iq_hist,
                                    cufftComplex * __restrict__ fft_in) {
    uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= SDR3_NUM_CHANNELS * SDR3_NFFT) {
        return;
    }
    uint32_t ch   = idx / SDR3_NFFT;
    uint32_t samp = idx % SDR3_NFFT;

    const size_t frame_stride = (size_t)SDR3_NUM_CHANNELS * SDR3_SAMPLES_PER_CH;
    const size_t cur_base  = ((size_t)node_id * CFAR_HIST_FRAMES + (size_t)hist_row) * frame_stride;
    const uint32_t prev_row = (hist_row + CFAR_HIST_FRAMES - 1U) % CFAR_HIST_FRAMES;
    const size_t prev_base = ((size_t)node_id * CFAR_HIST_FRAMES + (size_t)prev_row) * frame_stride;

    cufftComplex raw;
    if (samp >= SDR3_SAMPLES_PER_CH) {
        uint32_t local_s = samp - SDR3_SAMPLES_PER_CH;
        const int16_t *iq_src = d_ring->slots[slot_cur].pkt.iq_interleaved;
        uint32_t tdm_idx = (local_s * SDR3_NUM_CHANNELS + ch) * 2U;
        raw = make_cuFloatComplex((float)iq_src[tdm_idx + 0U] * (1.0f / 32768.0f),
                                  (float)iq_src[tdm_idx + 1U] * (1.0f / 32768.0f));
        d_iq_hist[cur_base + (size_t)ch * SDR3_SAMPLES_PER_CH + local_s] = raw;
    } else if (first_node_frame) {
        const int16_t *iq_src = d_ring->slots[slot_cur].pkt.iq_interleaved;
        uint32_t tdm_idx = (samp * SDR3_NUM_CHANNELS + ch) * 2U;
        raw = make_cuFloatComplex((float)iq_src[tdm_idx + 0U] * (1.0f / 32768.0f),
                                  (float)iq_src[tdm_idx + 1U] * (1.0f / 32768.0f));
    } else {
        raw = d_iq_hist[prev_base + (size_t)ch * SDR3_SAMPLES_PER_CH + samp];
    }

    float w = bh_win[samp];
    fft_in[idx] = make_cuFloatComplex(raw.x * w, raw.y * w);
}

/* Extract the exact 256-sample time-domain burst at `center_h_row` that triggered 2D CA-CFAR,
 * mix down by coarse CFAR peak frequency, RMS-normalize, and convert to FP16 [1, 2, 256]. */
__global__ void k_prepare_trt_input_256(const cufftComplex * __restrict__ d_iq_hist,
                                        uint32_t node_id,
                                        uint32_t center_h_row,
                                        const unsigned long long * __restrict__ d_hit_stats,
                                        __half * __restrict__ d_trt_in) {
    __shared__ float s_pwr[SDR3_SAMPLES_PER_CH];
    const uint32_t tid = threadIdx.x;
    if (tid >= SDR3_SAMPLES_PER_CH) {
        return;
    }

    unsigned long long pk = d_hit_stats[1];
    uint32_t peak_ch  = (uint32_t)((pk >> 16) & 0x3ULL);
    uint32_t peak_bin = (uint32_t)(pk & 0x1FFULL);

    size_t src_off = (((size_t)node_id * CFAR_HIST_FRAMES + (size_t)center_h_row) * SDR3_NUM_CHANNELS
                      + (size_t)peak_ch) * SDR3_SAMPLES_PER_CH + tid;
    cufftComplex raw = d_iq_hist[src_off];

    float f_coarse = (float)((int)peak_bin - (int)(SDR3_NFFT / 2U)) * (1.0f / (float)SDR3_NFFT);
    float angle    = -6.283185307179586f * f_coarse * (float)tid;
    float sn = 0.0f, cs = 1.0f;
    __sincosf(angle, &sn, &cs);

    float re = raw.x * cs - raw.y * sn;
    float im = raw.x * sn + raw.y * cs;
    s_pwr[tid] = re * re + im * im;
    __syncthreads();

    for (uint32_t s = SDR3_SAMPLES_PER_CH / 2U; s > 0U; s >>= 1U) {
        if (tid < s) {
            s_pwr[tid] += s_pwr[tid + s];
        }
        __syncthreads();
    }

    float inv_rms = rsqrtf(s_pwr[0] * (1.0f / (float)SDR3_SAMPLES_PER_CH) + 1.0e-12f);
    d_trt_in[tid]                       = __float2half(re * inv_rms);
    d_trt_in[SDR3_SAMPLES_PER_CH + tid] = __float2half(im * inv_rms);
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
            /* Rank simultaneous CFAR-verified detections across CH0..CH3 by physical carrier power
             * (`__float_as_uint` preserves strict monotonic order on non-negative IEEE-754 floats)
             * so AMC classifies the dominant active emitter rather than a low-level spur in an idle channel. */
            uint32_t pwr_key = __float_as_uint(fmaxf((float)cut_pwr, 0.0f));
            unsigned long long packed_peak =
                ((unsigned long long)pwr_key << 32) |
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

#define INIT_CUDA_CHK(call)                                                   \
    do {                                                                      \
        cudaError_t err__ = (call);                                           \
        if (err__ != cudaSuccess) {                                           \
            fprintf(stderr, "[CUDA ERROR] %s:%d: %s\n", __FILE__, __LINE__,   \
                    cudaGetErrorString(err__));                               \
            orin_gpu_pipeline_destroy(ctx);                                   \
            return -1;                                                        \
        }                                                                     \
    } while (0)

#define INIT_CUFFT_CHK(call)                                                  \
    do {                                                                      \
        cufftResult res__ = (call);                                           \
        if (res__ != CUFFT_SUCCESS) {                                         \
            fprintf(stderr, "[CUFFT ERROR] %s:%d: code %d\n",                 \
                    __FILE__, __LINE__, (int)res__);                          \
            orin_gpu_pipeline_destroy(ctx);                                   \
            return -1;                                                        \
        }                                                                     \
    } while (0)

    INIT_CUDA_CHK(cudaHostAlloc((void **)&ctx->h_ring, sizeof(orin_zero_copy_ring_t), cudaHostAllocMapped));
    memset(ctx->h_ring, 0, sizeof(orin_zero_copy_ring_t));
    INIT_CUDA_CHK(cudaHostGetDevicePointer((void **)&ctx->d_ring, ctx->h_ring, 0));

    INIT_CUDA_CHK(cudaHostAlloc((void **)&ctx->h_hit_stats, 2U * sizeof(unsigned long long), cudaHostAllocMapped));
    memset(ctx->h_hit_stats, 0, 2U * sizeof(unsigned long long));
    INIT_CUDA_CHK(cudaHostGetDevicePointer((void **)&ctx->d_hit_stats, ctx->h_hit_stats, 0));

    INIT_CUDA_CHK(cudaHostAlloc((void **)&ctx->h_trt_logits, SDR3_AMC_CLASSES * sizeof(float), cudaHostAllocMapped));
    memset(ctx->h_trt_logits, 0, SDR3_AMC_CLASSES * sizeof(float));
    INIT_CUDA_CHK(cudaHostGetDevicePointer((void **)&ctx->d_trt_logits, ctx->h_trt_logits, 0));

    INIT_CUDA_CHK(cudaStreamCreateWithFlags(&ctx->stream, cudaStreamNonBlocking));
    INIT_CUDA_CHK(cudaEventCreate(&ctx->ev_start));
    INIT_CUDA_CHK(cudaEventCreate(&ctx->ev_after_fft));
    INIT_CUDA_CHK(cudaEventCreate(&ctx->ev_after_cfar));
    INIT_CUDA_CHK(cudaEventCreate(&ctx->ev_end));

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

    INIT_CUDA_CHK(cudaMalloc((void **)&ctx->d_bh_win, SDR3_NFFT * sizeof(float)));
    INIT_CUDA_CHK(cudaMemcpy(ctx->d_bh_win, h_win, SDR3_NFFT * sizeof(float), cudaMemcpyHostToDevice));

    INIT_CUDA_CHK(cudaMalloc((void **)&ctx->d_fft_in, SDR3_NUM_CHANNELS * SDR3_NFFT * sizeof(cufftComplex)));
    INIT_CUDA_CHK(cudaMalloc((void **)&ctx->d_fft_out, SDR3_NUM_CHANNELS * SDR3_NFFT * sizeof(cufftComplex)));
    INIT_CUDA_CHK(cudaMalloc((void **)&ctx->d_trt_in, 2U * SDR3_SAMPLES_PER_CH * sizeof(__half)));
    INIT_CUDA_CHK(cudaMemset(ctx->d_trt_in, 0, 2U * SDR3_SAMPLES_PER_CH * sizeof(__half)));

    size_t iq_hist_bytes = (size_t)SDR3_MAX_NODES * CFAR_HIST_FRAMES * SDR3_NUM_CHANNELS *
                           SDR3_SAMPLES_PER_CH * sizeof(cufftComplex);
    INIT_CUDA_CHK(cudaMalloc((void **)&ctx->d_iq_hist, iq_hist_bytes));
    INIT_CUDA_CHK(cudaMemset(ctx->d_iq_hist, 0, iq_hist_bytes));

    size_t hist_bytes = (size_t)SDR3_MAX_NODES * SDR3_NUM_CHANNELS * CFAR_HIST_FRAMES * SDR3_NFFT * sizeof(float);
    INIT_CUDA_CHK(cudaMalloc((void **)&ctx->d_spec_hist, hist_bytes));
    INIT_CUDA_CHK(cudaMemset(ctx->d_spec_hist, 0, hist_bytes));

    INIT_CUFFT_CHK(cufftPlan1d(&ctx->fft_plan, (int)SDR3_NFFT, CUFFT_C2C, (int)SDR3_NUM_CHANNELS));
    INIT_CUFFT_CHK(cufftSetStream(ctx->fft_plan, ctx->stream));

#undef INIT_CUFFT_CHK
#undef INIT_CUDA_CHK

    *out_ctx         = ctx;
    *out_mapped_ring = ctx->h_ring;
    return 0;
}

extern "C" int orin_gpu_load_trt_amc(orin_gpu_ctx_t *ctx, const char *engine_path) {
    if (ctx == NULL || engine_path == NULL || engine_path[0] == '\0') {
        return -1;
    }
#ifdef HAVE_TENSORRT
    FILE *fp = fopen(engine_path, "rb");
    if (fp == NULL) {
        perror("fopen(trt_engine)");
        return -1;
    }
    if (fseek(fp, 0, SEEK_END) != 0) {
        fclose(fp);
        return -1;
    }
    long fsz = ftell(fp);
    if (fsz <= 0 || fseek(fp, 0, SEEK_SET) != 0) {
        fclose(fp);
        return -1;
    }
    void *blob = malloc((size_t)fsz);
    if (blob == NULL) {
        fclose(fp);
        return -1;
    }
    if (fread(blob, 1U, (size_t)fsz, fp) != (size_t)fsz) {
        free(blob);
        fclose(fp);
        return -1;
    }
    fclose(fp);

    ctx->trt_logger  = new OrinTrtLogger();
    ctx->trt_runtime = nvinfer1::createInferRuntime(*ctx->trt_logger);
    if (ctx->trt_runtime == NULL) {
        free(blob);
        return -1;
    }
    ctx->trt_engine = ctx->trt_runtime->deserializeCudaEngine(blob, (size_t)fsz);
    free(blob);
    if (ctx->trt_engine == NULL) {
        return -1;
    }
    ctx->trt_ctx = ctx->trt_engine->createExecutionContext();
    if (ctx->trt_ctx == NULL) {
        return -1;
    }
    if (!ctx->trt_ctx->setTensorAddress("iq_in", ctx->d_trt_in) ||
        !ctx->trt_ctx->setTensorAddress("logits", ctx->d_trt_logits)) {
        fprintf(stderr, "[TRT] Failed to bind iq_in / logits tensor addresses\n");
        return -1;
    }
    /* Warm up Ampere Tensor Core kernels once during initialization */
    for (int w = 0; w < 4; w++) {
        if (!ctx->trt_ctx->enqueueV3(ctx->stream)) {
            fprintf(stderr, "[TRT] Warmup enqueueV3 failed\n");
            return -1;
        }
    }
    CUDA_CHECK_RET(cudaStreamSynchronize(ctx->stream));
    ctx->trt_loaded = true;
    return 0;
#else
    (void)ctx;
    fprintf(stderr, "[TRT] Built without TensorRT headers (NvInfer.h not present on this host)\n");
    return -1;
#endif
}

#ifdef HAVE_TENSORRT
static int cmp_flt_asc(const void *a, const void *b) {
    float fa = *(const float *)a;
    float fb = *(const float *)b;
    return (fa > fb) - (fa < fb);
}

static double pct_flt(const float *arr, size_t n, double p) {
    if (n == 0U) {
        return 0.0;
    }
    double pos = p * (double)(n - 1U);
    size_t idx = (size_t)pos;
    double frac = pos - (double)idx;
    if (idx + 1U < n) {
        return (double)arr[idx] * (1.0 - frac) + (double)arr[idx + 1U] * frac;
    }
    return (double)arr[idx];
}
#endif

extern "C" int orin_gpu_eval_trt_fp16_batch(orin_gpu_ctx_t *ctx,
                                            const uint16_t *h_fp16_iq,
                                            const int32_t *h_labels,
                                            size_t num_samples,
                                            uint32_t conf_mat[SDR3_AMC_CLASSES][SDR3_AMC_CLASSES],
                                            double *out_p50_ms,
                                            double *out_p99_ms,
                                            double *out_p999_ms) {
    if (ctx == NULL || !ctx->trt_loaded || h_fp16_iq == NULL || h_labels == NULL || num_samples == 0U) {
        return -1;
    }
#ifdef HAVE_TENSORRT
    memset(conf_mat, 0, sizeof(uint32_t) * SDR3_AMC_CLASSES * SDR3_AMC_CLASSES);
    float *lat_ms = (float *)calloc(num_samples, sizeof(float));
    if (lat_ms == NULL) {
        return -1;
    }
    const size_t samp_elems = 2U * SDR3_SAMPLES_PER_CH;
    for (size_t i = 0; i < num_samples; i++) {
        if (cudaMemcpyAsync(ctx->d_trt_in, h_fp16_iq + i * samp_elems,
                            samp_elems * sizeof(uint16_t),
                            cudaMemcpyHostToDevice, ctx->stream) != cudaSuccess ||
            cudaEventRecord(ctx->ev_after_cfar, ctx->stream) != cudaSuccess ||
            !ctx->trt_ctx->enqueueV3(ctx->stream) ||
            cudaEventRecord(ctx->ev_end, ctx->stream) != cudaSuccess ||
            cudaStreamSynchronize(ctx->stream) != cudaSuccess) {
            free(lat_ms);
            return -1;
        }

        float ms = 0.0f;
        if (cudaEventElapsedTime(&ms, ctx->ev_after_cfar, ctx->ev_end) != cudaSuccess) {
            free(lat_ms);
            return -1;
        }
        lat_ms[i] = ms;

        int best_c = 0;
        float best_v = ctx->h_trt_logits[0];
        for (int c = 1; c < (int)SDR3_AMC_CLASSES; c++) {
            if (ctx->h_trt_logits[c] > best_v) {
                best_v = ctx->h_trt_logits[c];
                best_c = c;
            }
        }
        int truth = h_labels[i];
        if (truth >= 0 && truth < (int)SDR3_AMC_CLASSES) {
            conf_mat[truth][best_c]++;
        }
    }
    qsort(lat_ms, num_samples, sizeof(float), cmp_flt_asc);
    if (out_p50_ms)  *out_p50_ms  = pct_flt(lat_ms, num_samples, 0.50);
    if (out_p99_ms)  *out_p99_ms  = pct_flt(lat_ms, num_samples, 0.99);
    if (out_p999_ms) *out_p999_ms = pct_flt(lat_ms, num_samples, 0.999);
    free(lat_ms);
    return 0;
#else
    (void)conf_mat;
    (void)out_p50_ms;
    (void)out_p99_ms;
    (void)out_p999_ms;
    return -1;
#endif
}

extern "C" int orin_gpu_reset_history(orin_gpu_ctx_t *ctx) {
    if (ctx == NULL) {
        return -1;
    }
    size_t iq_hist_bytes = (size_t)SDR3_MAX_NODES * CFAR_HIST_FRAMES * SDR3_NUM_CHANNELS *
                           SDR3_SAMPLES_PER_CH * sizeof(cufftComplex);
    size_t hist_bytes = (size_t)SDR3_MAX_NODES * SDR3_NUM_CHANNELS * CFAR_HIST_FRAMES * SDR3_NFFT * sizeof(float);
    CUDA_CHECK_RET(cudaMemsetAsync(ctx->d_iq_hist, 0, iq_hist_bytes, ctx->stream));
    CUDA_CHECK_RET(cudaMemsetAsync(ctx->d_spec_hist, 0, hist_bytes, ctx->stream));
    CUDA_CHECK_RET(cudaStreamSynchronize(ctx->stream));
    memset(ctx->node_frames, 0, sizeof(ctx->node_frames));
    return 0;
}

extern "C" int orin_gpu_process_slot(orin_gpu_ctx_t *ctx,
                                     uint64_t slot_idx,
                                     orin_gpu_frame_metrics_t *out_metrics) {
    if (ctx == NULL || out_metrics == NULL) {
        return -1;
    }
    uint32_t slot_cur = (uint32_t)(slot_idx % SDR3_RING_SLOTS);
    uint32_t node_id  = (uint32_t)(ctx->h_ring->slots[slot_cur].node_id % SDR3_MAX_NODES);
    uint64_t n_pushed = ctx->node_frames[node_id];
    uint32_t hist_row = (uint32_t)(n_pushed % CFAR_HIST_FRAMES);
    float   *node_spec_hist = ctx->d_spec_hist +
                              (size_t)node_id * SDR3_NUM_CHANNELS * CFAR_HIST_FRAMES * SDR3_NFFT;

    ctx->h_hit_stats[0] = 0ULL;
    ctx->h_hit_stats[1] = 0ULL;

    CUDA_CHECK_RET(cudaEventRecord(ctx->ev_start, ctx->stream));

    const uint32_t total_bins = SDR3_NUM_CHANNELS * SDR3_NFFT; /* 2048 */
    k_unpack_window_512<<<(total_bins + 255U) / 256U, 256U, 0, ctx->stream>>>(
        ctx->d_ring, slot_cur, node_id, hist_row, (n_pushed == 0ULL),
        ctx->d_bh_win, ctx->d_iq_hist, ctx->d_fft_in);

    CUFFT_CHECK_RET(cufftExecC2C(ctx->fft_plan, ctx->d_fft_in, ctx->d_fft_out, CUFFT_FORWARD));

    k_power_history_update<<<(total_bins + 255U) / 256U, 256U, 0, ctx->stream>>>(
        ctx->d_fft_out, 1.0f / ctx->win_power_norm, hist_row, node_spec_hist);

    CUDA_CHECK_RET(cudaEventRecord(ctx->ev_after_fft, ctx->stream));

    bool cfar_ready = (n_pushed + 1ULL >= CFAR_OUTER_T);
    if (cfar_ready) {
        dim3 grid(SDR3_NFFT / BLOCK_F, SDR3_NUM_CHANNELS);
        dim3 block(BLOCK_F, 1U);
        k_streaming_cfar_4ch<<<grid, block, 0, ctx->stream>>>(
            node_spec_hist, hist_row, ctx->alpha, ctx->d_hit_stats);
    }

    CUDA_CHECK_RET(cudaEventRecord(ctx->ev_after_cfar, ctx->stream));

    bool ran_trt = false;
#ifdef HAVE_TENSORRT
    if (cfar_ready && ctx->trt_loaded && ctx->trt_ctx != NULL) {
        uint32_t center_h_row = (hist_row + CFAR_HIST_FRAMES - RAD_T) % CFAR_HIST_FRAMES;
        k_prepare_trt_input_256<<<1U, SDR3_SAMPLES_PER_CH, 0, ctx->stream>>>(
            ctx->d_iq_hist, node_id, center_h_row, ctx->d_hit_stats, ctx->d_trt_in);
        if (!ctx->trt_ctx->enqueueV3(ctx->stream)) {
            return -1;
        }
        ran_trt = true;
    }
#endif

    CUDA_CHECK_RET(cudaEventRecord(ctx->ev_end, ctx->stream));
    CUDA_CHECK_RET(cudaStreamSynchronize(ctx->stream));

    ctx->node_frames[node_id] = n_pushed + 1ULL;

    float fft_ms = 0.0f, cfar_ms = 0.0f, trt_ms = 0.0f, tot_ms = 0.0f;
    CUDA_CHECK_RET(cudaEventElapsedTime(&fft_ms, ctx->ev_start, ctx->ev_after_fft));
    CUDA_CHECK_RET(cudaEventElapsedTime(&cfar_ms, ctx->ev_after_fft, ctx->ev_after_cfar));
    if (ran_trt) {
        CUDA_CHECK_RET(cudaEventElapsedTime(&trt_ms, ctx->ev_after_cfar, ctx->ev_end));
    }
    CUDA_CHECK_RET(cudaEventElapsedTime(&tot_ms, ctx->ev_start, ctx->ev_end));

    unsigned long long pk = ctx->h_hit_stats[1];
    uint32_t hits = (uint32_t)ctx->h_hit_stats[0];
    uint32_t pwr_bits = (uint32_t)(pk >> 32);
    float    peak_pwr = 0.0f;
    memcpy(&peak_pwr, &pwr_bits, sizeof(peak_pwr));
    out_metrics->win_fft_ms     = fft_ms;
    out_metrics->cfar_ms        = cfar_ms;
    out_metrics->amc_trt_ms     = trt_ms;
    out_metrics->total_gpu_ms   = tot_ms;
    out_metrics->hit_count      = hits;
    out_metrics->peak_ch        = (uint32_t)((pk >> 16) & 0xFFFFULL);
    out_metrics->peak_bin       = (uint32_t)(pk & 0xFFFFULL);
    out_metrics->peak_snr_db    = (peak_pwr > 1.0e-20f) ? (10.0f * log10f(peak_pwr)) : -200.0f;
    out_metrics->node_id        = (uint8_t)node_id;
    out_metrics->amc_class_id   = -1;
    out_metrics->amc_confidence = 0.0f;

    if (ran_trt && hits > 0U) {
        int   best_c = 0;
        float max_l  = ctx->h_trt_logits[0];
        for (int c = 1; c < (int)SDR3_AMC_CLASSES; c++) {
            if (ctx->h_trt_logits[c] > max_l) {
                max_l  = ctx->h_trt_logits[c];
                best_c = c;
            }
        }
        float sum_exp = 0.0f;
        for (int c = 0; c < (int)SDR3_AMC_CLASSES; c++) {
            sum_exp += expf(ctx->h_trt_logits[c] - max_l);
        }
        out_metrics->amc_class_id   = (int8_t)best_c;
        out_metrics->amc_confidence = (sum_exp > 0.0f) ? (1.0f / sum_exp) : 0.0f;
    }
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
#ifdef HAVE_TENSORRT
    delete ctx->trt_ctx;
    delete ctx->trt_engine;
    delete ctx->trt_runtime;
    delete ctx->trt_logger;
#endif
    cufftDestroy(ctx->fft_plan);
    cudaFree(ctx->d_spec_hist);
    cudaFree(ctx->d_iq_hist);
    cudaFree(ctx->d_trt_in);
    cudaFree(ctx->d_fft_out);
    cudaFree(ctx->d_fft_in);
    cudaFree(ctx->d_bh_win);
    cudaEventDestroy(ctx->ev_end);
    cudaEventDestroy(ctx->ev_after_cfar);
    cudaEventDestroy(ctx->ev_after_fft);
    cudaEventDestroy(ctx->ev_start);
    cudaStreamDestroy(ctx->stream);
    cudaFreeHost(ctx->h_trt_logits);
    cudaFreeHost(ctx->h_hit_stats);
    cudaFreeHost(ctx->h_ring);
    free(ctx);
}
