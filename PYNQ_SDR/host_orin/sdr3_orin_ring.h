#ifndef SDR3_ORIN_RING_H
#define SDR3_ORIN_RING_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
#define SDR3_ALIGN64 alignas(64)
#define SDR3_STATIC_ASSERT(cond, msg) static_assert((cond), msg)
extern "C" {
#else
#define SDR3_ALIGN64 _Alignas(64)
#define SDR3_STATIC_ASSERT(cond, msg) _Static_assert((cond), msg)
#endif

#define SDR3_MAGIC          0x53445233U
#define SDR3_NUM_CHANNELS   4U
#define SDR3_SAMPLES_PER_CH 256U
#define SDR3_PAYLOAD_WORDS  (SDR3_NUM_CHANNELS * SDR3_SAMPLES_PER_CH) /* 1024 words */
#define SDR3_FRAME_BYTES    (16U + SDR3_PAYLOAD_WORDS * 4U)           /* 4112 bytes */
#define SDR3_BATCH_PKTS     32U
#define SDR3_RING_SLOTS     512U
#define SDR3_NFFT           512U
#define SDR3_MAX_NODES      4U
#define SDR3_AMC_CLASSES    6U
#define SDR3_AMC_EVAL_MAGIC 0x414D4336U /* "AMC6" binary eval set magic */

/* 2D CA-CFAR geometry from DOU Part 3 Section 4.2 */
#define CFAR_TRAIN_T        5
#define CFAR_TRAIN_F        10
#define CFAR_GUARD_T        2
#define CFAR_GUARD_F        3
#define CFAR_OUTER_T        (2 * CFAR_TRAIN_T + 2 * CFAR_GUARD_T + 1) /* 15 */
#define CFAR_OUTER_F        (2 * CFAR_TRAIN_F + 2 * CFAR_GUARD_F + 1) /* 27 */
#define CFAR_INNER_T        (2 * CFAR_GUARD_T + 1)                    /* 5  */
#define CFAR_INNER_F        (2 * CFAR_GUARD_F + 1)                    /* 7  */
#define CFAR_N_TRAIN        (CFAR_OUTER_T * CFAR_OUTER_F - CFAR_INNER_T * CFAR_INNER_F) /* 370 */
#define CFAR_HIST_FRAMES    16U

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t seq_id;
    uint8_t  ch_enable;
    uint8_t  wake_mask;
    uint64_t ptp_timestamp_ns;
    int16_t  iq_interleaved[SDR3_PAYLOAD_WORDS * 2U]; /* 256 * 4 * {I16, Q16} */
} sdr3_udp_frame_t;

SDR3_STATIC_ASSERT(sizeof(sdr3_udp_frame_t) == SDR3_FRAME_BYTES, "Frame must be 4112 bytes");

/* 48B prefix metadata/pad + 16B header places iq_interleaved on an exact 64B cache-line boundary (4160B total). */
typedef struct {
    SDR3_ALIGN64 uint32_t src_ipv4_be;
    uint16_t              src_port_be;
    uint8_t               node_id;
    uint8_t               reserved0;
    uint8_t               align_pad[40];
    sdr3_udp_frame_t      pkt;
} sdr3_aligned_slot_t;

SDR3_STATIC_ASSERT(sizeof(sdr3_aligned_slot_t) == 4160U, "Slot size must be 65 * 64B = 4160B");
SDR3_STATIC_ASSERT(offsetof(sdr3_aligned_slot_t, pkt.iq_interleaved) == 64U, "IQ payload must be 64B-aligned");

typedef struct {
    uint32_t src_ipv4_be;
    uint16_t src_port_be;
    uint16_t exp_seq;
    bool     active;
    bool     seq_init;
    uint64_t rx_pkts;
    uint64_t lost_pkts;
} orin_node_state_t;

typedef struct {
    orin_node_state_t nodes[SDR3_MAX_NODES];
    uint32_t          num_active_nodes;
} orin_rx_tracker_t;

/* Zero-copy ring buffer shared between ARM Cortex-A78AE (or x86_64) and Ampere GPU via cudaHostAllocMapped. */
typedef struct {
    SDR3_ALIGN64 sdr3_aligned_slot_t slots[SDR3_RING_SLOTS];
    SDR3_ALIGN64 uint64_t            rx_mono_ns[SDR3_RING_SLOTS];
    SDR3_ALIGN64 uint64_t            wr_idx;
    SDR3_ALIGN64 uint64_t            rd_idx;
    uint64_t                         rx_valid_pkts;
    uint64_t                         lost_frames;
    uint64_t                         bad_frames;
    uint64_t                         wake_events;
    uint64_t                         ring_overruns;
} orin_zero_copy_ring_t;

typedef struct {
    float    win_fft_ms;
    float    cfar_ms;
    float    amc_trt_ms;
    float    total_gpu_ms;
    uint32_t hit_count;
    uint32_t peak_ch;
    uint32_t peak_bin;
    float    peak_snr_db;
    uint8_t  node_id;
    int8_t   amc_class_id;     /* -1 when AMC disabled or no CFAR hit, else 0..5 */
    float    amc_confidence;
} orin_gpu_frame_metrics_t;

typedef struct {
    uint64_t evaluated_cells;
    uint64_t false_alarms;
    double   empirical_pfa;
    double   target_pfa;
    double   alpha_threshold;
    uint32_t injected_targets;
    uint32_t detected_targets;
    float    kernel_ms;
} orin_cfar_awgn_report_t;

/* C11 network & GPIO helper API (orin_iq_rx_ingest.c) */
typedef struct {
    int  fd;
    bool is_chardev_v2;
} orin_gpio_sink_t;

uint64_t    orin_monotonic_raw_ns(void);
int         orin_open_udp_rx_socket(const char *bind_ip, uint16_t port, int rcvbuf_bytes, int timeout_ms);
int         orin_ingest_batch(int rx_fd, int wake_efd, orin_zero_copy_ring_t *ring,
                              uint16_t *exp_seq, bool *seq_init);
int         orin_ingest_batch_multi(int rx_fd, int wake_efd, orin_zero_copy_ring_t *ring,
                                    orin_rx_tracker_t *tracker);
int         orin_gpio_hit_open_file(orin_gpio_sink_t *sink, const char *sysfs_or_sim_path);
int         orin_gpio_hit_open_chardev(orin_gpio_sink_t *sink, const char *gpiochip_path, uint32_t line_offset);
int         orin_gpio_hit_pulse(const orin_gpio_sink_t *sink, uint64_t timestamp_ns, uint32_t hit_count);
void        orin_gpio_hit_close(orin_gpio_sink_t *sink);

/* CUDA Zero-Copy + cuFFT Welch + 2D CA-CFAR + TensorRT FP16 AMC API (orin_cufft_cfar_gpu.cu) */
typedef struct orin_gpu_ctx orin_gpu_ctx_t;

const char     *orin_amc_class_name(int class_id);
double          orin_cfar_alpha_from_pfa(int n_train, double p_fa);
int             orin_gpu_pipeline_init(orin_gpu_ctx_t **out_ctx, orin_zero_copy_ring_t **out_mapped_ring, double p_fa);
int             orin_gpu_load_trt_amc(orin_gpu_ctx_t *ctx, const char *engine_path);
int             orin_gpu_eval_trt_fp16_batch(orin_gpu_ctx_t *ctx, const uint16_t *h_fp16_iq,
                                             const int32_t *h_labels, size_t num_samples,
                                             uint32_t conf_mat[SDR3_AMC_CLASSES][SDR3_AMC_CLASSES],
                                             double *out_p50_ms, double *out_p99_ms, double *out_p999_ms);
int             orin_gpu_reset_history(orin_gpu_ctx_t *ctx);
int             orin_gpu_process_slot(orin_gpu_ctx_t *ctx, uint64_t slot_idx, orin_gpu_frame_metrics_t *out_metrics);
int             orin_gpu_run_cfar_awgn_validation(double p_fa, uint32_t num_rows, uint32_t num_cols,
                                                  uint64_t seed, orin_cfar_awgn_report_t *out_rep);
void            orin_gpu_pipeline_destroy(orin_gpu_ctx_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* SDR3_ORIN_RING_H */
