#define _GNU_SOURCE
#include "sdr3_orin_ring.h"

#include <arpa/inet.h>
#include <inttypes.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/eventfd.h>
#include <unistd.h>

typedef struct {
    int                    rx_fd;
    int                    wake_efd;
    orin_zero_copy_ring_t *ring;
    orin_rx_tracker_t      tracker;
    volatile sig_atomic_t *stop_flag;
} rx_thread_arg_t;

static void *rx_ingest_thread_fn(void *arg) {
    rx_thread_arg_t *ctx = (rx_thread_arg_t *)arg;

    while (!(*ctx->stop_flag)) {
        int n = orin_ingest_batch_multi(ctx->rx_fd, ctx->wake_efd, ctx->ring, &ctx->tracker);
        if (n < 0) {
            break;
        }
    }
    return NULL;
}

static int cmp_double_asc(const void *a, const void *b) {
    double da = *(const double *)a;
    double db = *(const double *)b;
    return (da > db) - (da < db);
}

static double percentile_sorted(const double *arr, size_t n, double p) {
    if (n == 0U) {
        return 0.0;
    }
    double pos = p * (double)(n - 1U);
    size_t idx = (size_t)pos;
    double frac = pos - (double)idx;
    if (idx + 1U < n) {
        return arr[idx] * (1.0 - frac) + arr[idx + 1U] * frac;
    }
    return arr[idx];
}

static int run_awgn_cfar_check(double p_fa) {
    /* 4110 x 2500 => (4110 - 14) * (2500 - 26) = 4096 * 2474 = 10,133,504 interior CUT cells (> 10^7) */
    orin_cfar_awgn_report_t rep;
    memset(&rep, 0, sizeof(rep));

    if (orin_gpu_run_cfar_awgn_validation(p_fa, 4110U, 2500U, 0x20260417A5A55A5AULL, &rep) != 0) {
        fprintf(stderr, "[CFAR-AWGN] GPU validation execution failed\n");
        return 1;
    }

    double expected_hits = (double)rep.evaluated_cells * p_fa;
    double sigma_hits    = sqrt(expected_hits * (1.0 - p_fa));
    double z_score       = fabs((double)rep.false_alarms - expected_hits) / sigma_hits;

    printf("=== 2D CA-CFAR AWGN Statistical Calibration ===\n");
    printf("  Window geometry  : Outer %dx%d (%d) - Guard %dx%d (%d) => N_train = %d\n",
           CFAR_OUTER_T, CFAR_OUTER_F, CFAR_OUTER_T * CFAR_OUTER_F,
           CFAR_INNER_T, CFAR_INNER_F, CFAR_INNER_T * CFAR_INNER_F, CFAR_N_TRAIN);
    printf("  Target P_fa      : %.3e (analytical alpha = %.6f = +%.2f dB)\n",
           rep.target_pfa, rep.alpha_threshold, 10.0 * log10(rep.alpha_threshold));
    printf("  Evaluated cells  : %" PRIu64 " (>= 10^7 requirement)\n", rep.evaluated_cells);
    printf("  False alarms     : %" PRIu64 " (expected %.2f +- 4*sigma=%.2f, |z|=%.2f)\n",
           rep.false_alarms, expected_hits, 4.0 * sigma_hits, z_score);
    printf("  Empirical P_fa   : %.3e\n", rep.empirical_pfa);
    printf("  Target detection : %u / %u (+16 dB isolated point targets)\n",
           rep.detected_targets, rep.injected_targets);
    printf("  GPU SAT kernel   : %.3f ms for %" PRIu64 " cells (%.2f Gcells/s)\n",
           (double)rep.kernel_ms, rep.evaluated_cells,
           ((double)rep.evaluated_cells / 1e9) / ((double)rep.kernel_ms * 1e-3));

    if (rep.evaluated_cells < 10000000ULL || z_score > 4.0 || rep.detected_targets != rep.injected_targets) {
        fprintf(stderr, "[CFAR-AWGN] FAILED statistical acceptance bounds!\n");
        return 1;
    }
    printf("[CFAR-AWGN] PASS\n");
    return 0;
}

static int run_trt_amc_eval(const char *engine_path, const char *eval_bin_path) {
    FILE *fp = fopen(eval_bin_path, "rb");
    if (fp == NULL) {
        perror("fopen(eval_bin)");
        return 1;
    }
    uint32_t hdr[2] = {0U, 0U};
    if (fread(hdr, sizeof(uint32_t), 2U, fp) != 2U || hdr[0] != SDR3_AMC_EVAL_MAGIC || hdr[1] == 0U) {
        fprintf(stderr, "[TRT-AMC] Invalid binary header in %s\n", eval_bin_path);
        fclose(fp);
        return 1;
    }
    size_t n_samples  = (size_t)hdr[1];
    size_t iq_elems   = n_samples * 2U * SDR3_SAMPLES_PER_CH;
    int32_t  *labels  = (int32_t *)malloc(n_samples * sizeof(int32_t));
    uint16_t *fp16_iq = (uint16_t *)malloc(iq_elems * sizeof(uint16_t));
    if (labels == NULL || fp16_iq == NULL) {
        free(labels);
        free(fp16_iq);
        fclose(fp);
        return 1;
    }
    if (fread(labels, sizeof(int32_t), n_samples, fp) != n_samples ||
        fread(fp16_iq, sizeof(uint16_t), iq_elems, fp) != iq_elems) {
        fprintf(stderr, "[TRT-AMC] Truncated eval dataset %s\n", eval_bin_path);
        free(labels);
        free(fp16_iq);
        fclose(fp);
        return 1;
    }
    fclose(fp);

    orin_gpu_ctx_t        *gpu_ctx = NULL;
    orin_zero_copy_ring_t *ring    = NULL;
    if (orin_gpu_pipeline_init(&gpu_ctx, &ring, 1e-5) != 0) {
        free(labels);
        free(fp16_iq);
        return 1;
    }
    if (orin_gpu_load_trt_amc(gpu_ctx, engine_path) != 0) {
        orin_gpu_pipeline_destroy(gpu_ctx);
        free(labels);
        free(fp16_iq);
        return 1;
    }

    uint32_t conf[SDR3_AMC_CLASSES][SDR3_AMC_CLASSES];
    double p50_ms = 0.0, p99_ms = 0.0, p999_ms = 0.0;
    int rc = orin_gpu_eval_trt_fp16_batch(gpu_ctx, fp16_iq, labels, n_samples, conf,
                                          &p50_ms, &p99_ms, &p999_ms);
    orin_gpu_pipeline_destroy(gpu_ctx);
    free(labels);
    free(fp16_iq);
    if (rc != 0) {
        fprintf(stderr, "[TRT-AMC] TensorRT FP16 batch evaluation failed\n");
        return 1;
    }

    uint32_t correct = 0U, total = 0U;
    printf("\n=== TensorRT 10 FP16 6-Class 1D-ResNet AMC Validation (SNR = 12 dB) ===\n");
    printf("  True \\ Pred |");
    for (int c = 0; c < (int)SDR3_AMC_CLASSES; c++) {
        printf(" %5s", orin_amc_class_name(c));
    }
    printf("\n  ------------+------------------------------------\n");
    for (int r = 0; r < (int)SDR3_AMC_CLASSES; r++) {
        printf("  %11s |", orin_amc_class_name(r));
        for (int c = 0; c < (int)SDR3_AMC_CLASSES; c++) {
            printf(" %5u", conf[r][c]);
            total += conf[r][c];
            if (r == c) {
                correct += conf[r][c];
            }
        }
        printf("\n");
    }
    double acc = (total > 0U) ? (100.0 * (double)correct / (double)total) : 0.0;
    printf("  Overall Accuracy  : %.2f%% (%u / %u bursts @ 12 dB SNR)\n", acc, correct, total);
    printf("  TRT FP16 Latency  : %.4f / %.4f / %.4f ms [p50 / p99 / p99.9]\n",
           p50_ms, p99_ms, p999_ms);
    if (acc < 96.0) {
        fprintf(stderr, "[TRT-AMC] FAILED accuracy requirement (< 96.0%%)\n");
        return 1;
    }
    printf("[TRT-AMC] PASS\n");
    return 0;
}

static int run_live_udp_benchmark(uint16_t port, double stream_seconds, const char *trt_engine_path,
                                  const char *gpio_sim_path, const char *gpio_chip, int gpio_line) {
    orin_gpu_ctx_t        *gpu_ctx = NULL;
    orin_zero_copy_ring_t *ring    = NULL;

    if (orin_gpu_pipeline_init(&gpu_ctx, &ring, 1e-5) != 0) {
        fprintf(stderr, "[STREAM] Failed to initialize Zero-Copy GPU pipeline\n");
        return 1;
    }
    bool has_trt = false;
    if (trt_engine_path != NULL && trt_engine_path[0] != '\0') {
        if (orin_gpu_load_trt_amc(gpu_ctx, trt_engine_path) != 0) {
            fprintf(stderr, "[STREAM] Failed to load TensorRT engine %s\n", trt_engine_path);
            orin_gpu_pipeline_destroy(gpu_ctx);
            return 1;
        }
        has_trt = true;
    }

    int rx_fd = orin_open_udp_rx_socket("0.0.0.0", port, 16 * 1024 * 1024, 100);
    if (rx_fd < 0) {
        perror("orin_open_udp_rx_socket");
        orin_gpu_pipeline_destroy(gpu_ctx);
        return 1;
    }

    int wake_efd = eventfd(0U, EFD_NONBLOCK | EFD_CLOEXEC);
    if (wake_efd < 0) {
        perror("eventfd");
        close(rx_fd);
        orin_gpu_pipeline_destroy(gpu_ctx);
        return 1;
    }

    orin_gpio_sink_t hit_sink = {.fd = -1, .is_chardev_v2 = false};
    if (gpio_chip != NULL && gpio_line >= 0) {
        if (orin_gpio_hit_open_chardev(&hit_sink, gpio_chip, (uint32_t)gpio_line) != 0) {
            perror("orin_gpio_hit_open_chardev");
            close(wake_efd);
            close(rx_fd);
            orin_gpu_pipeline_destroy(gpu_ctx);
            return 1;
        }
    } else if (gpio_sim_path != NULL && gpio_sim_path[0] != '\0') {
        (void)orin_gpio_hit_open_file(&hit_sink, gpio_sim_path);
    }

    volatile sig_atomic_t stop_flag = 0;
    rx_thread_arg_t th_arg;
    memset(&th_arg, 0, sizeof(th_arg));
    th_arg.rx_fd     = rx_fd;
    th_arg.wake_efd  = wake_efd;
    th_arg.ring      = ring;
    th_arg.stop_flag = &stop_flag;

    pthread_t rx_tid;
    if (pthread_create(&rx_tid, NULL, rx_ingest_thread_fn, &th_arg) != 0) {
        close(wake_efd);
        close(rx_fd);
        orin_gpio_hit_close(&hit_sink);
        orin_gpu_pipeline_destroy(gpu_ctx);
        return 1;
    }

    /* Size latency arrays for up to 4 concurrent PYNQ-Z1 nodes (4 * ~1000 pkt/s) */
    const size_t max_samples = (size_t)(stream_seconds * 4200.0) + 8192U;
    double *qwait_ms_arr = (double *)calloc(max_samples, sizeof(double));
    double *fft_ms_arr   = (double *)calloc(max_samples, sizeof(double));
    double *cfar_ms_arr  = (double *)calloc(max_samples, sizeof(double));
    double *trt_ms_arr   = (double *)calloc(max_samples, sizeof(double));
    double *gpio_us_arr  = (double *)calloc(max_samples, sizeof(double));
    double *gpu_ms_arr   = (double *)calloc(max_samples, sizeof(double));
    double *e2e_ms_arr   = (double *)calloc(max_samples, sizeof(double));
    if (!qwait_ms_arr || !fft_ms_arr || !cfar_ms_arr || !trt_ms_arr ||
        !gpio_us_arr || !gpu_ms_arr || !e2e_ms_arr) {
        stop_flag = 1;
        pthread_join(rx_tid, NULL);
        free(qwait_ms_arr);
        free(fft_ms_arr);
        free(cfar_ms_arr);
        free(trt_ms_arr);
        free(gpio_us_arr);
        free(gpu_ms_arr);
        free(e2e_ms_arr);
        close(wake_efd);
        close(rx_fd);
        orin_gpio_hit_close(&hit_sink);
        orin_gpu_pipeline_destroy(gpu_ctx);
        return 1;
    }

    /* Warm up GPU kernels on empty slot 0, then reset spectrogram history before measurement */
    orin_gpu_frame_metrics_t warm;
    (void)orin_gpu_process_slot(gpu_ctx, 0ULL, &warm);
    (void)orin_gpu_reset_history(gpu_ctx);

    uint64_t rd_idx        = 0ULL;
    size_t   recorded      = 0U;
    size_t   trt_recorded  = 0U;
    size_t   gpio_recorded = 0U;
    uint64_t cfar_bursts   = 0ULL;
    uint64_t amc_hist[SDR3_AMC_CLASSES] = {0};
    uint64_t t_start_ns    = 0ULL;
    uint64_t deadline_ns   = 0ULL;

    printf("[STREAM] Ready on UDP port %u (Zero-Copy%s, target %.1f s)...\n",
           (unsigned)port, has_trt ? " + TensorRT FP16 AMC" : "", stream_seconds);
    fflush(stdout);

    struct pollfd pfd = {.fd = wake_efd, .events = POLLIN, .revents = 0};

    for (;;) {
        uint64_t wr_idx = __atomic_load_n(&ring->wr_idx, __ATOMIC_ACQUIRE);
        if (rd_idx < wr_idx) {
            if (t_start_ns == 0ULL) {
                t_start_ns  = orin_monotonic_raw_ns();
                deadline_ns = t_start_ns + (uint64_t)(stream_seconds * 1e9) + 1500000000ULL;
            }
            uint64_t rx_ts     = ring->rx_mono_ns[rd_idx % SDR3_RING_SLOTS];
            uint64_t gpu_t0_ns = orin_monotonic_raw_ns();
            orin_gpu_frame_metrics_t m;
            if (orin_gpu_process_slot(gpu_ctx, rd_idx, &m) == 0) {
                if (m.hit_count > 0U) {
                    uint64_t g0_ns = orin_monotonic_raw_ns();
                    (void)orin_gpio_hit_pulse(&hit_sink, g0_ns, m.hit_count);
                    uint64_t g1_ns = orin_monotonic_raw_ns();
                    if (hit_sink.fd >= 0 && gpio_recorded < max_samples) {
                        gpio_us_arr[gpio_recorded++] = (double)(g1_ns - g0_ns) * 1e-3;
                    }
                    cfar_bursts++;
                    if (m.amc_class_id >= 0 && m.amc_class_id < (int8_t)SDR3_AMC_CLASSES) {
                        amc_hist[(int)m.amc_class_id]++;
                    }
                }
                uint64_t done_ns = orin_monotonic_raw_ns();
                if (recorded < max_samples) {
                    qwait_ms_arr[recorded] = (gpu_t0_ns > rx_ts)
                                                 ? ((double)(gpu_t0_ns - rx_ts) * 1e-6)
                                                 : 0.0;
                    fft_ms_arr[recorded]   = (double)m.win_fft_ms;
                    cfar_ms_arr[recorded]  = (double)m.cfar_ms;
                    gpu_ms_arr[recorded]   = (double)m.total_gpu_ms;
                    e2e_ms_arr[recorded]   = (double)(done_ns - rx_ts) * 1e-6;
                    recorded++;
                }
                if (m.amc_trt_ms > 0.0f && trt_recorded < max_samples) {
                    trt_ms_arr[trt_recorded++] = (double)m.amc_trt_ms;
                }
            }
            rd_idx++;
            __atomic_store_n(&ring->rd_idx, rd_idx, __ATOMIC_RELEASE);
        } else {
            uint64_t now = orin_monotonic_raw_ns();
            if (t_start_ns != 0ULL && now >= deadline_ns) {
                break;
            }
            if (poll(&pfd, 1U, 10) > 0) {
                uint64_t cnt = 0ULL;
                ssize_t  rd  = read(wake_efd, &cnt, sizeof(cnt));
                (void)rd;
            }
        }
    }

    stop_flag = 1;
    pthread_join(rx_tid, NULL);

    qsort(qwait_ms_arr, recorded, sizeof(double), cmp_double_asc);
    qsort(fft_ms_arr, recorded, sizeof(double), cmp_double_asc);
    qsort(cfar_ms_arr, recorded, sizeof(double), cmp_double_asc);
    if (trt_recorded > 0U) {
        qsort(trt_ms_arr, trt_recorded, sizeof(double), cmp_double_asc);
    }
    if (gpio_recorded > 0U) {
        qsort(gpio_us_arr, gpio_recorded, sizeof(double), cmp_double_asc);
    }
    qsort(gpu_ms_arr, recorded, sizeof(double), cmp_double_asc);
    qsort(e2e_ms_arr, recorded, sizeof(double), cmp_double_asc);

    printf("\n=== Zero-Copy UDP + cuFFT Welch + 2D CA-CFAR%s Live Stream Report ===\n",
           has_trt ? " + TensorRT FP16 AMC" : "");
    printf("  Active SDR nodes  : %u (%u total DDC channels)\n",
           th_arg.tracker.num_active_nodes,
           th_arg.tracker.num_active_nodes * SDR3_NUM_CHANNELS);
    for (uint32_t k = 0; k < th_arg.tracker.num_active_nodes; k++) {
        char ip_str[INET_ADDRSTRLEN] = {0};
        struct in_addr ina = {.s_addr = th_arg.tracker.nodes[k].src_ipv4_be};
        (void)inet_ntop(AF_INET, &ina, ip_str, sizeof(ip_str));
        printf("    Node[%u] %-15s:%-5u -> rx=%" PRIu64 " frames, lost=%" PRIu64 "\n",
               k, ip_str, (unsigned)ntohs(th_arg.tracker.nodes[k].src_port_be),
               th_arg.tracker.nodes[k].rx_pkts, th_arg.tracker.nodes[k].lost_pkts);
    }
    printf("  Valid SDR3 frames : %" PRIu64 " (processed on GPU: %zu)\n", ring->rx_valid_pkts, recorded);
    printf("  Lost UDP frames   : %" PRIu64 " | Ring overruns: %" PRIu64 "\n",
           ring->lost_frames, ring->ring_overruns);
    printf("  Malformed frames  : %" PRIu64 "\n", ring->bad_frames);
    printf("  L1 wake frames    : %" PRIu64 " | CFAR hit frames: %" PRIu64 "\n",
           ring->wake_events, cfar_bursts);
    if (has_trt && cfar_bursts > 0ULL) {
        printf("  AMC Classifications:");
        for (int c = 0; c < (int)SDR3_AMC_CLASSES; c++) {
            printf(" %s=%" PRIu64, orin_amc_class_name(c), amc_hist[c]);
        }
        printf("\n");
    }
    printf("  Stage Latencies [p50 / p99 / p99.9]:\n");
    printf("    Ring Queue Wait : %.4f / %.4f / %.4f ms\n",
           percentile_sorted(qwait_ms_arr, recorded, 0.50),
           percentile_sorted(qwait_ms_arr, recorded, 0.99),
           percentile_sorted(qwait_ms_arr, recorded, 0.999));
    printf("    Window + cuFFT  : %.4f / %.4f / %.4f ms\n",
           percentile_sorted(fft_ms_arr, recorded, 0.50),
           percentile_sorted(fft_ms_arr, recorded, 0.99),
           percentile_sorted(fft_ms_arr, recorded, 0.999));
    printf("    2D CA-CFAR SAT  : %.4f / %.4f / %.4f ms\n",
           percentile_sorted(cfar_ms_arr, recorded, 0.50),
           percentile_sorted(cfar_ms_arr, recorded, 0.99),
           percentile_sorted(cfar_ms_arr, recorded, 0.999));
    if (has_trt && trt_recorded > 0U) {
        printf("    TensorRT FP16   : %.4f / %.4f / %.4f ms (%zu enqueueV3 calls)\n",
               percentile_sorted(trt_ms_arr, trt_recorded, 0.50),
               percentile_sorted(trt_ms_arr, trt_recorded, 0.99),
               percentile_sorted(trt_ms_arr, trt_recorded, 0.999),
               trt_recorded);
    }
    if (gpio_recorded > 0U) {
        printf("    CFAR_HIT GPIO   : %.3f / %.3f / %.3f us (%zu %s pulses%s)\n",
               percentile_sorted(gpio_us_arr, gpio_recorded, 0.50),
               percentile_sorted(gpio_us_arr, gpio_recorded, 0.99),
               percentile_sorted(gpio_us_arr, gpio_recorded, 0.999),
               gpio_recorded,
               hit_sink.is_chardev_v2 ? "gpio_v2 ioctl" : "file",
               (gpio_recorded == max_samples && cfar_bursts > (uint64_t)max_samples)
                   ? ", capped at sample buffer"
                   : "");
    }
    printf("    Total GPU exec  : %.4f / %.4f / %.4f ms\n",
           percentile_sorted(gpu_ms_arr, recorded, 0.50),
           percentile_sorted(gpu_ms_arr, recorded, 0.99),
           percentile_sorted(gpu_ms_arr, recorded, 0.999));
    printf("    Host RX->GPIO   : %.4f / %.4f / %.4f ms (Orin p99 budget <= 1.6400 ms)\n",
           percentile_sorted(e2e_ms_arr, recorded, 0.50),
           percentile_sorted(e2e_ms_arr, recorded, 0.99),
           percentile_sorted(e2e_ms_arr, recorded, 0.999));
    printf("    2D-CFAR window  : %d frames lookahead (~%.3f ms symmetric %dx%d window)\n",
           (CFAR_OUTER_T - 1) / 2,
           ((double)((CFAR_OUTER_T - 1) / 2) * (double)SDR3_SAMPLES_PER_CH) / 253906.25 * 1000.0,
           CFAR_OUTER_T, CFAR_OUTER_F);

    uint64_t lost = ring->lost_frames;
    uint64_t ovrn = ring->ring_overruns;
    uint64_t bad  = ring->bad_frames;
    uint64_t rx_n = ring->rx_valid_pkts;

    free(qwait_ms_arr);
    free(fft_ms_arr);
    free(cfar_ms_arr);
    free(trt_ms_arr);
    free(gpio_us_arr);
    free(gpu_ms_arr);
    free(e2e_ms_arr);
    close(wake_efd);
    close(rx_fd);
    orin_gpio_hit_close(&hit_sink);
    orin_gpu_pipeline_destroy(gpu_ctx);

    if (rx_n == 0ULL || lost != 0ULL || ovrn != 0ULL || bad != 0ULL) {
        fprintf(stderr, "[STREAM] FAILED zero-loss criteria (rx=%" PRIu64 ", lost=%" PRIu64 ", ovrn=%" PRIu64 ")\n",
                rx_n, lost, ovrn);
        return 1;
    }
    printf("[STREAM] PASS (0 lost packets, 0 ring overruns)\n");
    return 0;
}

int main(int argc, char **argv) {
    bool        do_awgn       = false;
    bool        do_stream     = false;
    double      p_fa          = 1e-5;
    uint16_t    port          = 9999U;
    double      seconds       = 60.0;
    const char *trt_engine    = "";
    const char *trt_eval_bin  = "";
    const char *gpio_path     = "";
    const char *gpio_chip     = NULL;
    int         gpio_line     = -1;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--cfar-awgn-test") == 0) {
            do_awgn = true;
        } else if (strcmp(argv[i], "--stream-seconds") == 0 && i + 1 < argc) {
            do_stream = true;
            seconds   = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--trt-engine") == 0 && i + 1 < argc) {
            trt_engine = argv[++i];
        } else if (strcmp(argv[i], "--trt-eval-bin") == 0 && i + 1 < argc) {
            trt_eval_bin = argv[++i];
        } else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            char *endp = NULL;
            unsigned long pval = strtoul(argv[++i], &endp, 10);
            if (endp == NULL || *endp != '\0' || pval == 0UL || pval > 65535UL) {
                fprintf(stderr, "ERROR: Invalid UDP port '%s' (expected 1..65535)\n", argv[i]);
                return 2;
            }
            port = (uint16_t)pval;
        } else if (strcmp(argv[i], "--pfa") == 0 && i + 1 < argc) {
            p_fa = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--gpio-sink") == 0 && i + 1 < argc) {
            gpio_path = argv[++i];
        } else if (strcmp(argv[i], "--gpio-chip") == 0 && i + 1 < argc) {
            gpio_chip = argv[++i];
        } else if (strcmp(argv[i], "--gpio-line") == 0 && i + 1 < argc) {
            gpio_line = (int)strtol(argv[++i], NULL, 10);
        } else {
            fprintf(stderr,
                    "Usage: %s [--cfar-awgn-test] [--trt-engine ENGINE] [--trt-eval-bin BIN]\n"
                    "          [--stream-seconds SEC] [--port PORT]\n"
                    "          [--gpio-chip /dev/gpiochip0 --gpio-line N | --gpio-sink PATH]\n",
                    argv[0]);
            return 2;
        }
    }

    bool do_trt_eval = (trt_eval_bin[0] != '\0');
    if (!do_awgn && !do_stream && !do_trt_eval) {
        do_awgn = true;
    }

    if (do_awgn) {
        int rc = run_awgn_cfar_check(p_fa);
        if (rc != 0) {
            return rc;
        }
    }
    if (do_trt_eval) {
        if (trt_engine[0] == '\0') {
            fprintf(stderr, "[TRT-AMC] --trt-eval-bin requires --trt-engine\n");
            return 2;
        }
        int rc = run_trt_amc_eval(trt_engine, trt_eval_bin);
        if (rc != 0) {
            return rc;
        }
    }
    if (do_stream) {
        int rc = run_live_udp_benchmark(port, seconds, trt_engine, gpio_path, gpio_chip, gpio_line);
        if (rc != 0) {
            return rc;
        }
    }
    return 0;
}
