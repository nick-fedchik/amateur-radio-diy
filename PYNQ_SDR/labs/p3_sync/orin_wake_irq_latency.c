/*
 * SPDX-License-Identifier: MIT
 *
 * Jetson AGX Orin WAKE_IRQ Monotonic Latency Logger (#3)
 *   - Uses Linux kernel GPIO v2 character device ABI (<linux/gpio.h>, kernel >= 5.10)
 *     directly via GPIO_V2_GET_LINE_IOCTL so it builds identically on JetPack 6 (Ubuntu 22.04)
 *     and Yocto Scarthgap without libgpiod v1/v2 shared-library ABI conflicts.
 *   - Measures kernel edge timestamp (`event.timestamp_ns`, CLOCK_MONOTONIC) to userspace
 *     realtime handler wakeup across >= 10,000 rising edges, reporting p50 / p99 / p99.9 / max.
 *   - Includes `--self-test` spawning a 10,000-event kernel pipe producer/consumer pair.
 */

#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <linux/gpio.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

static uint64_t monotonic_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static int cmp_u64_asc(const void *a, const void *b) {
    uint64_t ua = *(const uint64_t *)a;
    uint64_t ub = *(const uint64_t *)b;
    return (ua > ub) - (ua < ub);
}

static double percentile_us(const uint64_t *sorted_ns, size_t n, double p) {
    if (n == 0u) {
        return 0.0;
    }
    double pos  = p * (double)(n - 1u);
    size_t idx  = (size_t)pos;
    double frac = pos - (double)idx;
    double ns   = (idx + 1u < n)
                    ? ((double)sorted_ns[idx] * (1.0 - frac) + (double)sorted_ns[idx + 1u] * frac)
                    : (double)sorted_ns[idx];
    return ns * 1e-3;
}

static void try_enable_rt_fifo(void) {
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 80;
    (void)sched_setscheduler(0, SCHED_FIFO, &sp);
}

static int collect_event_latencies(int event_fd, int ack_fd, size_t target_events, const char *label) {
    uint64_t *lat_ns = (uint64_t *)calloc(target_events, sizeof(uint64_t));
    if (!lat_ns) {
        return 1;
    }

    try_enable_rt_fifo();

    struct pollfd pfd = {.fd = event_fd, .events = POLLIN, .revents = 0};
    size_t   collected       = 0u;
    uint64_t seq_drops       = 0u;
    uint64_t clock_skew_errs = 0u;
    uint32_t exp_seq         = 0u;
    bool     seq_init        = false;

    while (collected < target_events) {
        int prc = poll(&pfd, 1u, 5000);
        if (prc < 0) {
            if (errno == EINTR) {
                continue;
            }
            perror("poll(gpio_event_fd)");
            free(lat_ns);
            return 1;
        }
        if (prc == 0) {
            fprintf(stderr, "ERROR: Timeout waiting for WAKE_IRQ rising edge (%zu/%zu)\n",
                    collected, target_events);
            free(lat_ns);
            return 1;
        }

        struct gpio_v2_line_event ev;
        ssize_t rd = read(event_fd, &ev, sizeof(ev));
        if (rd != (ssize_t)sizeof(ev)) {
            if (rd < 0 && errno == EINTR) {
                continue;
            }
            fprintf(stderr, "ERROR: Short/failed gpio_v2_line_event read (%zd)\n", rd);
            free(lat_ns);
            return 1;
        }
        uint64_t now_ns = monotonic_ns();
        if (now_ns < ev.timestamp_ns) {
            clock_skew_errs++;
            lat_ns[collected++] = 0ULL;
        } else {
            lat_ns[collected++] = now_ns - ev.timestamp_ns;
        }

        if (seq_init && ev.line_seqno != exp_seq) {
            seq_drops += (uint32_t)(ev.line_seqno - exp_seq);
        }
        seq_init = true;
        exp_seq  = ev.line_seqno + 1u;

        if (ack_fd >= 0) {
            uint8_t ack = 1u;
            ssize_t wr  = write(ack_fd, &ack, 1u);
            (void)wr;
        }
    }

    qsort(lat_ns, collected, sizeof(uint64_t), cmp_u64_asc);

    printf("=== WAKE_IRQ Monotonic Edge-to-Userspace Latency (%s) ===\n", label);
    printf("  Captured events : %zu (kernel line_seqno drops: %" PRIu64 ", clock skews: %" PRIu64 ")\n",
           collected, seq_drops, clock_skew_errs);
    printf("  Median (p50)    : %.3f us\n", percentile_us(lat_ns, collected, 0.50));
    printf("  p99             : %.3f us\n", percentile_us(lat_ns, collected, 0.99));
    printf("  p99.9           : %.3f us\n", percentile_us(lat_ns, collected, 0.999));
    printf("  Max             : %.3f us\n", (double)lat_ns[collected - 1u] * 1e-3);

    free(lat_ns);
    return (seq_drops == 0u && clock_skew_errs == 0u) ? 0 : 1;
}

typedef struct {
    int    wr_fd;
    int    ack_rd_fd;
    size_t count;
} sim_irq_arg_t;

static void *sim_irq_producer_fn(void *arg) {
    sim_irq_arg_t *ctx = (sim_irq_arg_t *)arg;
    for (size_t i = 0; i < ctx->count; ++i) {
        struct gpio_v2_line_event ev;
        memset(&ev, 0, sizeof(ev));
        ev.timestamp_ns = monotonic_ns();
        ev.id           = GPIO_V2_LINE_EVENT_RISING_EDGE;
        ev.offset       = 0u;
        ev.seqno        = (uint32_t)(i + 1u);
        ev.line_seqno   = (uint32_t)(i + 1u);
        if (write(ctx->wr_fd, &ev, sizeof(ev)) != (ssize_t)sizeof(ev)) {
            break;
        }
        uint8_t ack = 0u;
        if (read(ctx->ack_rd_fd, &ack, 1u) != 1) {
            break;
        }
    }
    return NULL;
}

static int run_self_test(size_t count) {
    int fds[2];
    int ack_fds[2];
    if (pipe2(fds, O_CLOEXEC) != 0) {
        perror("pipe2");
        return 1;
    }
    if (pipe2(ack_fds, O_CLOEXEC) != 0) {
        perror("pipe2(ack)");
        close(fds[0]);
        close(fds[1]);
        return 1;
    }

    sim_irq_arg_t arg = {.wr_fd = fds[1], .ack_rd_fd = ack_fds[0], .count = count};
    pthread_t tid;
    if (pthread_create(&tid, NULL, sim_irq_producer_fn, &arg) != 0) {
        close(fds[0]);
        close(fds[1]);
        close(ack_fds[0]);
        close(ack_fds[1]);
        return 1;
    }

    int rc = collect_event_latencies(fds[0], ack_fds[1], count, "self-test-pipe");
    /* Close consumer read & ack write ends BEFORE pthread_join so producer unblocks on early error */
    close(fds[0]);
    close(ack_fds[1]);
    pthread_join(tid, NULL);
    close(fds[1]);
    close(ack_fds[0]);
    return rc;
}

int main(int argc, char **argv) {
    if (argc >= 2 && strcmp(argv[1], "--self-test") == 0) {
        size_t n = (argc > 2) ? (size_t)strtoull(argv[2], NULL, 10) : 10000u;
        return run_self_test(n);
    }

    if (argc < 3) {
        fprintf(stderr,
                "Usage:\n"
                "  %s --self-test [num_events=10000]\n"
                "  %s </dev/gpiochipN> <line_offset> [num_events=10000]\n",
                argv[0], argv[0]);
        return 2;
    }

    const char *chip_path   = argv[1];
    uint32_t    line_offset = (uint32_t)strtoul(argv[2], NULL, 10);
    size_t      num_events  = (argc > 3) ? (size_t)strtoull(argv[3], NULL, 10) : 10000u;

    int chip_fd = open(chip_path, O_RDONLY | O_CLOEXEC);
    if (chip_fd < 0) {
        perror("open(gpiochip)");
        return 1;
    }

    struct gpio_v2_line_request req;
    memset(&req, 0, sizeof(req));
    req.offsets[0]     = line_offset;
    req.num_lines      = 1u;
    req.config.flags   = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING;
    req.event_buffer_size = 1024u;
    snprintf(req.consumer, sizeof(req.consumer), "orin-wake-irq-lat");

    if (ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &req) < 0 || req.fd < 0) {
        perror("ioctl(GPIO_V2_GET_LINE_IOCTL)");
        close(chip_fd);
        return 1;
    }
    close(chip_fd);

    int rc = collect_event_latencies(req.fd, -1, num_events, chip_path);
    close(req.fd);
    return rc;
}
