#define _GNU_SOURCE
#include "sdr3_orin_ring.h"

#include <arpa/inet.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

/* Deterministic 64-bit SplitMix PRNG + Box-Muller AWGN + pulsed tone generator
 * emulating PYNQ-Z1 0x53445233 4112-byte Jumbo UDP stream at 65e6 / 65536 = 991.8213 pkt/s. */
static uint64_t prng_next(uint64_t *state) {
    uint64_t z = (*state += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

static void box_muller_pair(uint64_t *state, float sigma, float *out0, float *out1) {
    double u1 = ((double)(prng_next(state) >> 11) + 0.5) * (1.0 / 9007199254740992.0);
    double u2 = ((double)(prng_next(state) >> 11) + 0.5) * (1.0 / 9007199254740992.0);
    double r  = sigma * sqrt(-2.0 * log(u1));
    double th = 6.28318530717958647692 * u2;
    *out0 = (float)(r * cos(th));
    *out1 = (float)(r * sin(th));
}

static int16_t sat_i16(float x) {
    if (x > 32767.0f) {
        return 32767;
    }
    if (x < -32768.0f) {
        return -32768;
    }
    return (int16_t)lrintf(x);
}

int main(int argc, char **argv) {
    const char *dst_ip     = "127.0.0.1";
    uint16_t    dst_port   = 9999U;
    double      duration_s = 5.0;
    double      pkt_rate   = 65000000.0 / 65536.0; /* 991.821289 pkt/s */

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--ip") == 0 && i + 1 < argc) {
            dst_ip = argv[++i];
        } else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            dst_port = (uint16_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
            duration_s = strtod(argv[++i], NULL);
        } else if (strcmp(argv[i], "--rate") == 0 && i + 1 < argc) {
            pkt_rate = strtod(argv[++i], NULL);
        } else {
            fprintf(stderr, "Usage: %s [--ip IP] [--port PORT] [--seconds SEC] [--rate PKT_S]\n", argv[0]);
            return 2;
        }
    }

    int tx_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (tx_fd < 0) {
        perror("socket");
        return 1;
    }
    int sndbuf = 16 * 1024 * 1024;
    (void)setsockopt(tx_fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port   = htons(dst_port);
    if (inet_pton(AF_INET, dst_ip, &dst.sin_addr) != 1) {
        fprintf(stderr, "Invalid destination IP: %s\n", dst_ip);
        close(tx_fd);
        return 1;
    }

    const uint64_t total_pkts = (uint64_t)llround(duration_s * pkt_rate);
    const uint64_t period_ns  = (uint64_t)llround(1e9 / pkt_rate);

    sdr3_udp_frame_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic     = SDR3_MAGIC;
    pkt.ch_enable = 0x0FU;

    uint64_t rng = 0xC0FFEE123456789BULL;
    double   phase_rad = 0.0;
    const double dphi  = 6.28318530717958647692 * (32.0 / 512.0); /* Bin +32 in CH1 */

    struct timespec next_ts;
    clock_gettime(CLOCK_MONOTONIC, &next_ts);

    uint64_t sent_ok = 0ULL;
    for (uint64_t p = 0; p < total_pkts; p++) {
        pkt.seq_id           = (uint16_t)(p & 0xFFFFU);
        /* Inject a 2-frame pulsed narrowband burst every 100 frames on CH1 */
        bool burst_on        = ((p % 100ULL) == 50ULL) || ((p % 100ULL) == 51ULL);
        pkt.wake_mask        = burst_on ? 0x02U : 0x00U;
        pkt.ptp_timestamp_ns = p * 1008246ULL;

        for (uint32_t s = 0; s < SDR3_SAMPLES_PER_CH; s++) {
            for (uint32_t ch = 0; ch < SDR3_NUM_CHANNELS; ch++) {
                float n_re = 0.0f, n_im = 0.0f;
                box_muller_pair(&rng, 45.0f, &n_re, &n_im);
                if (burst_on && ch == 1U) {
                    n_re += 1800.0f * (float)cos(phase_rad);
                    n_im += 1800.0f * (float)sin(phase_rad);
                    phase_rad += dphi;
                }
                uint32_t idx = (s * SDR3_NUM_CHANNELS + ch) * 2U;
                pkt.iq_interleaved[idx + 0U] = sat_i16(n_re);
                pkt.iq_interleaved[idx + 1U] = sat_i16(n_im);
            }
        }

        ssize_t wr = sendto(tx_fd, &pkt, sizeof(pkt), 0,
                            (const struct sockaddr *)&dst, sizeof(dst));
        if (wr == (ssize_t)sizeof(pkt)) {
            sent_ok++;
        }

        uint64_t nsec_sum = (uint64_t)next_ts.tv_nsec + period_ns;
        next_ts.tv_sec  += (time_t)(nsec_sum / 1000000000ULL);
        next_ts.tv_nsec  = (long)(nsec_sum % 1000000000ULL);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_ts, NULL) == EINTR) {
        }
    }

    printf("[TX-SIM] Sent %" PRIu64 "/%" PRIu64 " SDR3 Jumbo frames (4112 B) to %s:%u\n",
           sent_ok, total_pkts, dst_ip, (unsigned)dst_port);
    close(tx_fd);
    return (sent_ok == total_pkts) ? 0 : 1;
}
