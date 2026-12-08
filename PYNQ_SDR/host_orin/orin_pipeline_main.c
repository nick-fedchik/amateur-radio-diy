#define _GNU_SOURCE
#include "sdr3_orin_ring.h"

#include <inttypes.h>
#include <math.h>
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
    volatile sig_atomic_t *stop_flag;
} rx_thread_arg_t;

static void *rx_ingest_thread_fn(void *arg) {
    rx_thread_arg_t *ctx      = (rx_thread_arg_t *)arg;
    uint16_t         exp_seq  = 0U;
    bool             seq_init = false;

    while (!(*ctx->stop_flag)) {
        int n = orin_ingest_batch(ctx->rx_fd, ctx->wake_efd, ctx->ring, &exp_seq, &seq_init);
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

static int run_live_udp_benchmark(uint16_t port, double stream_seconds,
                                  const char *gpio_sim_path, const char *gpio_chip, int gpio_line) {
    orin_gpu_ctx_t        *gpu_ctx = NULL;
    orin_zero_copy_ring_t *ring    = NULL;

    if (orin_gpu_pipeline_init(&gpu_ctx, &ring, 1e-5) != 0) {
        fprintf(stderr, "[STREAM] Failed to initialize Zero-Copy GPU pipeline\n");
        return 1;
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
    rx_thread_arg_t th_arg = {
        .rx_fd     = rx_fd,
        .wake_efd  = wake_efd,
        .ring      = ring,
        .stop_flag = &stop_flag,
    };

    pthread_t rx_tid;
    if (pthread_create(&rx_tid, NULL, rx_ingest_thread_fn, &th_arg) != 0) {
        close(wake_efd);
        close(rx_fd);
        orin_gpio_hit_close(&hit_sink);
        orin_gpu_pipeline_destroy(gpu_ctx);
        return 1;
    }

    const size_t max_samples = (size_t)(stream_seconds * 1200.0) + 4096U;
    double *fft_ms_arr  = (double *)calloc(max_samples, sizeof(double));
    double *cfar_ms_arr = (double *)calloc(max_samples, sizeof(double));
    double *gpu_ms_arr  = (double *)calloc(max_samples, sizeof(double));
    double *e2e_ms_arr  = (double *)calloc(max_samples, sizeof(double));
    if (!fft_ms_arr || !cfar_ms_arr || !gpu_ms_arr || !e2e_ms_arr) {
        stop_flag = 1;
        pthread_join(rx_tid, NULL);
        free(fft_ms_arr);
        free(cfar_ms_arr);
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

    uint64_t rd_idx       = 0ULL;
    size_t   recorded     = 0U;
    uint64_t cfar_bursts  = 0ULL;
    uint64_t t_start_ns   = 0ULL;
    uint64_t deadline_ns  = 0ULL;

    printf("[STREAM] Ready on UDP port %u (Zero-Copy cudaHostAllocMapped, target %.1f s)...\n",
           (unsigned)port, stream_seconds);
    fflush(stdout);

    struct pollfd pfd = {.fd = wake_efd, .events = POLLIN, .revents = 0};

    for (;;) {
        uint64_t wr_idx = __atomic_load_n(&ring->wr_idx, __ATOMIC_ACQUIRE);
        if (rd_idx < wr_idx) {
            if (t_start_ns == 0ULL) {
                t_start_ns  = orin_monotonic_raw_ns();
                deadline_ns = t_start_ns + (uint64_t)(stream_seconds * 1e9) + 1500000000ULL;
            }
            uint64_t rx_ts = ring->rx_mono_ns[rd_idx % SDR3_RING_SLOTS];
            orin_gpu_frame_metrics_t m;
            if (orin_gpu_process_slot(gpu_ctx, rd_idx, &m) == 0) {
                if (m.hit_count > 0U) {
                    (void)orin_gpio_hit_pulse(&hit_sink, orin_monotonic_raw_ns(), m.hit_count);
                    cfar_bursts++;
                }
                uint64_t done_ns = orin_monotonic_raw_ns();
                if (recorded < max_samples) {
                    fft_ms_arr[recorded]  = (double)m.win_fft_ms;
                    cfar_ms_arr[recorded] = (double)m.cfar_ms;
                    gpu_ms_arr[recorded]  = (double)m.total_gpu_ms;
                    e2e_ms_arr[recorded]  = (double)(done_ns - rx_ts) * 1e-6;
                    recorded++;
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

    qsort(fft_ms_arr, recorded, sizeof(double), cmp_double_asc);
    qsort(cfar_ms_arr, recorded, sizeof(double), cmp_double_asc);
    qsort(gpu_ms_arr, recorded, sizeof(double), cmp_double_asc);
    qsort(e2e_ms_arr, recorded, sizeof(double), cmp_double_asc);

    printf("\n=== Zero-Copy UDP + cuFFT Welch + 2D CA-CFAR Live Stream Report ===\n");
    printf("  Valid SDR3 frames : %" PRIu64 " (processed on GPU: %zu)\n", ring->rx_valid_pkts, recorded);
    printf("  Lost UDP frames   : %" PRIu64 " | Ring overruns: %" PRIu64 "\n",
           ring->lost_frames, ring->ring_overruns);
    printf("  Malformed frames  : %" PRIu64 "\n", ring->bad_frames);
    printf("  L1 wake frames    : %" PRIu64 " | CFAR hit frames: %" PRIu64 "\n",
           ring->wake_events, cfar_bursts);
    printf("  Stage Latencies (ms) [p50 / p99 / p99.9]:\n");
    printf("    Window + cuFFT  : %.4f / %.4f / %.4f ms\n",
           percentile_sorted(fft_ms_arr, recorded, 0.50),
           percentile_sorted(fft_ms_arr, recorded, 0.99),
           percentile_sorted(fft_ms_arr, recorded, 0.999));
    printf("    2D CA-CFAR SAT  : %.4f / %.4f / %.4f ms\n",
           percentile_sorted(cfar_ms_arr, recorded, 0.50),
           percentile_sorted(cfar_ms_arr, recorded, 0.99),
           percentile_sorted(cfar_ms_arr, recorded, 0.999));
    printf("    Total GPU exec  : %.4f / %.4f / %.4f ms\n",
           percentile_sorted(gpu_ms_arr, recorded, 0.50),
           percentile_sorted(gpu_ms_arr, recorded, 0.99),
           percentile_sorted(gpu_ms_arr, recorded, 0.999));
    printf("    Host RX->GPIO   : %.4f / %.4f / %.4f ms (frame budget <= 1.6400 ms)\n",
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

    free(fft_ms_arr);
    free(cfar_ms_arr);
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
    bool        do_awgn    = false;
    bool        do_stream  = false;
    double      p_fa       = 1e-5;
    uint16_t    port       = 9999U;
    double      seconds    = 60.0;
    const char *gpio_path  = "";
    const char *gpio_chip  = NULL;
    int         gpio_line  = -1;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--cfar-awgn-test") == 0) {
            do_awgn = true;
        } else if (strcmp(argv[i], "--stream-seconds") == 0 && i + 1 < argc) {
            do_stream = true;
            seconds   = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            port = (uint16_t)strtoul(argv[++i], NULL, 10);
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
                    "Usage: %s [--cfar-awgn-test] [--stream-seconds SEC] [--port PORT]\n"
                    "          [--gpio-chip /dev/gpiochip0 --gpio-line N | --gpio-sink PATH]\n",
                    argv[0]);
            return 2;
        }
    }

    if (!do_awgn && !do_stream) {
        do_awgn = true;
    }

    if (do_awgn) {
        int rc = run_awgn_cfar_check(p_fa);
        if (rc != 0) {
            return rc;
        }
    }
    if (do_stream) {
        int rc = run_live_udp_benchmark(port, seconds, gpio_path, gpio_chip, gpio_line);
        if (rc != 0) {
            return rc;
        }
    }
    return 0;
}
