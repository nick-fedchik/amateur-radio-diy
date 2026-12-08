/*
 * SPDX-License-Identifier: MIT
 *
 * bench_rc_target.c — Hardware Throughput & Live Two-Node UDP Zero-Trust Mesh Benchmark
 * for Radio_Circuits (#6 C11 Receiver DSP + #7 Zero-Trust FidoNet/Codec2 Mesh).
 *
 * Modes:
 *   ./bench_rc_target --bench
 *   ./bench_rc_target --udp-node-b <listen_port>
 *   ./bench_rc_target --udp-node-a <node_b_ip> <node_b_port>
 */
#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "rc_dsp.h"
#include "mesh_crypto.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static uint64_t mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static void fill_codec2_750b(uint8_t out[750]) {
    for (size_t i = 0; i < 750u; ++i) {
        out[i] = (uint8_t)((i * 37u + 0x5Au) & 0xFFu);
    }
}

static void derive_demo_pki(mesh_passport_t *cert_a,
                            mesh_passport_t *cert_b,
                            uint8_t a_x_priv[32],
                            uint8_t b_x_priv[32],
                            uint8_t ca_pub[32],
                            uint8_t ifac_key[MESH_IFAC_KEY_BYTES],
                            uint8_t salt[MESH_SESSION_SALT_BYTES]) {
    uint8_t ca_seed[32], a_ed_seed[32], a_ed_pub[32], a_x_pub[32];
    uint8_t b_ed_seed[32], b_ed_pub[32], b_x_pub[32];
    for (uint8_t i = 0; i < 32u; ++i) {
        ca_seed[i]   = (uint8_t)(0x11u + i);
        a_ed_seed[i] = (uint8_t)(0x31u + i);
        a_x_priv[i]  = (uint8_t)(0x51u + i * 3u);
        b_ed_seed[i] = (uint8_t)(0x71u + i);
        b_x_priv[i]  = (uint8_t)(0x91u + i * 5u);
    }
    for (uint8_t i = 0; i < MESH_SESSION_SALT_BYTES; ++i) {
        salt[i] = (uint8_t)(0xC3u ^ (uint8_t)(i * 11u));
    }
    mesh_ed25519_public_key(ca_pub, ca_seed);
    mesh_ed25519_public_key(a_ed_pub, a_ed_seed);
    mesh_x25519_public_key(a_x_pub, a_x_priv);
    mesh_ed25519_public_key(b_ed_pub, b_ed_seed);
    mesh_x25519_public_key(b_x_pub, b_x_priv);

    mesh_hub_issue_passport(cert_a, 0x0101u, a_ed_pub, a_x_pub, ca_seed, ca_pub);
    mesh_hub_issue_passport(cert_b, 0x0201u, b_ed_pub, b_x_pub, ca_seed, ca_pub);
    mesh_derive_ifac_key("PYNQ-DUAL-NODE-ZERO-TRUST-BENCH", ifac_key);
}

static int run_microbenchmarks(void) {
    enum { BLK = 1024, BLKS_16K = 500, BLKS_48K = 200 };
    static float i_buf[BLK], q_buf[BLK], aud_buf[BLK];
    for (size_t n = 0; n < BLK; ++n) {
        double ph = 2.0 * M_PI * 1200.0 * ((double)n / 16000.0);
        i_buf[n] = 0.25f + (float)(0.30 * cos(ph));
        q_buf[n] = -0.15f + (float)(0.30 * sin(ph));
    }

    rc_rx_channel_t rx16;
    if (!rc_rx_channel_init(&rx16, 16000.0f, RC_DEMOD_USB)) {
        return 1;
    }
    (void)rc_iq_balance_set_params(&rx16.iq_bal, 1.03f, 0.02f);
    rc_rx_channel_process_iq(&rx16, i_buf, q_buf, aud_buf, BLK);

    volatile float sink = 0.0f;
    uint64_t t0 = mono_ns();
    for (size_t b = 0; b < BLKS_16K; ++b) {
        rc_rx_channel_process_iq(&rx16, i_buf, q_buf, aud_buf, BLK);
        sink += aud_buf[b & (BLK - 1u)];
    }
    uint64_t dt16_ns = mono_ns() - t0;
    double   tot16   = (double)(BLK * BLKS_16K);
    double   ksps16  = (tot16 * 1.0e6) / (double)dt16_ns;
    double   cpu16   = (16.0 / ksps16) * 100.0;

    rc_rx_channel_t rx48;
    if (!rc_rx_channel_init(&rx48, 48000.0f, RC_DEMOD_USB)) {
        return 1;
    }
    (void)rc_iq_balance_set_params(&rx48.iq_bal, 1.03f, 0.02f);
    rc_rx_channel_process_iq(&rx48, i_buf, q_buf, aud_buf, BLK);

    t0 = mono_ns();
    for (size_t b = 0; b < BLKS_48K; ++b) {
        rc_rx_channel_process_iq(&rx48, i_buf, q_buf, aud_buf, BLK);
        sink += aud_buf[b & (BLK - 1u)];
    }
    uint64_t dt48_ns = mono_ns() - t0;
    double   tot48   = (double)(BLK * BLKS_48K);
    double   ksps48  = (tot48 * 1.0e6) / (double)dt48_ns;
    double   cpu48   = (48.0 / ksps48) * 100.0;

    /* Cryptographic primitives benchmark */
    uint8_t sk[32], x25519_sk[32], pk[32], sh[32], sig[64];
    for (uint8_t i = 0; i < 32u; ++i) {
        sk[i]        = (uint8_t)(0x42u + i);
        x25519_sk[i] = sk[i];
    }
    mesh_ed25519_public_key(pk, sk);

    const int N_PK = 25;
    t0 = mono_ns();
    for (int i = 0; i < N_PK; ++i) {
        x25519_sk[0] = (uint8_t)(sk[0] ^ (uint8_t)i);
        mesh_x25519_scalarmult(sh, x25519_sk, pk);
    }
    double x25519_us = (double)(mono_ns() - t0) / ((double)N_PK * 1000.0);

    uint8_t msg98[98];
    memset(msg98, 0xA5, sizeof(msg98));
    t0 = mono_ns();
    for (int i = 0; i < N_PK; ++i) {
        mesh_ed25519_sign(sig, msg98, sizeof(msg98), sk, pk);
    }
    double ed_sign_us = (double)(mono_ns() - t0) / ((double)N_PK * 1000.0);

    int ok_cnt = 0;
    t0 = mono_ns();
    for (int i = 0; i < N_PK; ++i) {
        ok_cnt += mesh_ed25519_verify(sig, msg98, sizeof(msg98), pk) ? 1 : 0;
    }
    double ed_ver_us = (double)(mono_ns() - t0) / ((double)N_PK * 1000.0);

    uint8_t aad[16] = { 0x5A, 1 };
    uint8_t nonce[12] = { 1, 2, 3, 4 };
    uint8_t plain[150], cipher[150], out_plain[150], tag[16];
    memset(plain, 0x3C, sizeof(plain));

    const int N_AEAD = 10000;
    t0 = mono_ns();
    for (int i = 0; i < N_AEAD; ++i) {
        nonce[11] = (uint8_t)i;
        mesh_aead_seal(sh, nonce, aad, sizeof(aad), plain, sizeof(plain), cipher, tag);
        if (!mesh_aead_open(sh, nonce, aad, sizeof(aad), cipher, sizeof(cipher), tag, out_plain)) {
            return 1;
        }
    }
    uint64_t dt_aead_ns = mono_ns() - t0;
    double   aead_pair_us = (double)dt_aead_ns / ((double)N_AEAD * 1000.0);
    double   aead_mib_s   = ((double)N_AEAD * 300.0 * 1.0e9) / ((double)dt_aead_ns * 1048576.0);

    if (ok_cnt != N_PK || isnan(sink)) {
        return 1;
    }

    printf("=== Radio_Circuits Native Target Benchmark ===\n");
    printf("  [DSP 16 kHz Weaver+IQ+AGC, 161 taps] : %8.1f kSPS (%5.1fx RT, %4.2f%% of 1 core)\n",
           ksps16, ksps16 / 16.0, cpu16);
    printf("  [DSP 48 kHz Weaver+IQ+AGC, 481 taps] : %8.1f kSPS (%5.1fx RT, %4.2f%% of 1 core)\n",
           ksps48, ksps48 / 48.0, cpu48);
    printf("  [X25519 ECDH RFC 7748]               : %8.1f us/op\n", x25519_us);
    printf("  [Ed25519 Sign / Verify RFC 8032]     : %8.1f us / %8.1f us\n", ed_sign_us, ed_ver_us);
    printf("  [ChaCha20-Poly1305 150B Seal+Open]   : %8.2f us/pair (%.2f MiB/s)\n",
           aead_pair_us, aead_mib_s);
    return 0;
}

typedef struct {
    int                sock;
    struct sockaddr_in peer;
    size_t             tx_pkts;
    size_t             tx_bytes;
} udp_hal_ctx_t;

static bool udp_hal_tx(void *vctx, uint16_t sender_node, const uint8_t *data, size_t len) {
    (void)sender_node;
    udp_hal_ctx_t *u = (udp_hal_ctx_t *)vctx;
    ssize_t s = sendto(u->sock, data, len, 0,
                       (const struct sockaddr *)&u->peer, sizeof(u->peer));
    if (s == (ssize_t)len) {
        u->tx_pkts++;
        u->tx_bytes += len;
        return true;
    }
    return false;
}

typedef struct {
    mesh_repeater_t *rep;
    radio_hal_t     *net_hal;
} repeater_bridge_ctx_t;

static bool repeater_bridge_tx(void *vctx, uint16_t sender_node, const uint8_t *data, size_t len) {
    (void)sender_node;
    repeater_bridge_ctx_t *b = (repeater_bridge_ctx_t *)vctx;
    if (!mesh_repeater_on_rx(b->rep, data, len)) {
        return false;
    }
    while (b->rep->q_count > 0u) {
        const mesh_phy_slot_t *sl = &b->rep->queue[b->rep->q_head];
        (void)b->net_hal->tx_frame(b->net_hal->ctx, b->rep->repeater_id, sl->bytes, sl->len);
        b->rep->q_head = (b->rep->q_head + 1u) % MESH_REPEATER_QUEUE_CAP;
        b->rep->q_count--;
    }
    return true;
}

static int run_udp_node_b(uint16_t listen_port) {
    mesh_passport_t cert_a, cert_b;
    uint8_t a_priv[32], b_priv[32], ca_pub[32], ifac[MESH_IFAC_KEY_BYTES], salt[MESH_SESSION_SALT_BYTES];
    derive_demo_pki(&cert_a, &cert_b, a_priv, b_priv, ca_pub, ifac, salt);

    mesh_endpoint_t node_b;
    mesh_endpoint_init(&node_b, 0x0201u, ifac);
    if (!mesh_endpoint_pair_zero_trust(&node_b, b_priv, &cert_a, ca_pub, salt)) {
        return 1;
    }

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        perror("socket");
        return 1;
    }
    struct sockaddr_in bind_addr;
    memset(&bind_addr, 0, sizeof(bind_addr));
    bind_addr.sin_family      = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port        = htons(listen_port);
    if (bind(sock, (const struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        perror("bind");
        close(sock);
        return 1;
    }

    udp_hal_ctx_t uctx;
    memset(&uctx, 0, sizeof(uctx));
    uctx.sock = sock;
    radio_hal_t hal = { .ctx = &uctx, .tx_frame = udp_hal_tx };

    uint64_t deadline_ns = mono_ns() + 8000000000ULL;
    while (!node_b.rx_complete && mono_ns() < deadline_ns) {
        struct pollfd pfd = { .fd = sock, .events = POLLIN, .revents = 0 };
        int pr = poll(&pfd, 1, 250);
        if (pr <= 0) {
            continue;
        }
        uint8_t rx_pkt[256];
        struct sockaddr_in src;
        socklen_t slen = sizeof(src);
        ssize_t n = recvfrom(sock, rx_pkt, sizeof(rx_pkt), 0, (struct sockaddr *)&src, &slen);
        if (n <= 0) {
            continue;
        }
        uctx.peer = src;
        (void)mesh_endpoint_on_rx(&node_b, rx_pkt, (size_t)n, 2u, &hal);
    }

    uint8_t recovered[750], expected[750];
    size_t  rec_len = 0u;
    fill_codec2_750b(expected);
    bool was_complete = node_b.rx_complete;
    bool ok = was_complete &&
              mesh_endpoint_extract_message(&node_b, recovered, sizeof(recovered), &rec_len) &&
              (rec_len == 750u) &&
              (memcmp(recovered, expected, 750u) == 0);

    printf("[MESH-NODE-B] rx_complete=%d rec_len=%zu bit_exact=%s valid_frags=%u acks_sent=%zu\n",
           was_complete ? 1 : 0, rec_len, ok ? "YES" : "NO",
           node_b.stat_rx_valid, uctx.tx_pkts);
    close(sock);
    return ok ? 0 : 1;
}

static int run_udp_node_a(const char *dst_ip, uint16_t dst_port) {
    mesh_passport_t cert_a, cert_b;
    uint8_t a_priv[32], b_priv[32], ca_pub[32], ifac[MESH_IFAC_KEY_BYTES], salt[MESH_SESSION_SALT_BYTES];
    derive_demo_pki(&cert_a, &cert_b, a_priv, b_priv, ca_pub, ifac, salt);

    mesh_endpoint_t node_a;
    mesh_repeater_t repeater;
    mesh_endpoint_init(&node_a, 0x0101u, ifac);
    mesh_repeater_init(&repeater, 0x0010u, ifac);
    if (!mesh_endpoint_pair_zero_trust(&node_a, a_priv, &cert_b, ca_pub, salt)) {
        return 1;
    }

    uint8_t voice[750];
    fill_codec2_750b(voice);
    if (!mesh_endpoint_load_message(&node_a, 0x0042u, voice, sizeof(voice), 150u)) {
        return 1;
    }

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        perror("socket");
        return 1;
    }
    udp_hal_ctx_t uctx;
    memset(&uctx, 0, sizeof(uctx));
    uctx.sock            = sock;
    uctx.peer.sin_family = AF_INET;
    uctx.peer.sin_port   = htons(dst_port);
    if (inet_pton(AF_INET, dst_ip, &uctx.peer.sin_addr) != 1) {
        close(sock);
        return 1;
    }

    /* Route Node A outbound fragments through Blind Repeater 0x0010 (verifying IFAC admission
     * and TTL decrement) before transmitting over physical UDP to Node B */
    radio_hal_t           net_hal = { .ctx = &uctx, .tx_frame = udp_hal_tx };
    repeater_bridge_ctx_t bctx    = { .rep = &repeater, .net_hal = &net_hal };
    radio_hal_t           rep_hal = { .ctx = &bctx, .tx_frame = repeater_bridge_tx };

    uint64_t t0 = mono_ns();
    for (int round = 0; round < 10 && node_a.tx_active; ++round) {
        (void)mesh_endpoint_send_pending(&node_a, 3u, &rep_hal);

        uint64_t wait_until = mono_ns() + 150000000ULL;
        while (node_a.tx_active && mono_ns() < wait_until) {
            struct pollfd pfd = { .fd = sock, .events = POLLIN, .revents = 0 };
            if (poll(&pfd, 1, 20) <= 0) {
                continue;
            }
            uint8_t rx_pkt[256];
            ssize_t n = recvfrom(sock, rx_pkt, sizeof(rx_pkt), 0, NULL, NULL);
            if (n > 0) {
                /* Route inbound ACK through blind repeater IFAC + dedup check first */
                if (mesh_repeater_on_rx(&repeater, rx_pkt, (size_t)n)) {
                    (void)mesh_endpoint_on_rx(&node_a, repeater.queue[repeater.q_head].bytes,
                                              repeater.queue[repeater.q_head].len, 0u, NULL);
                    repeater.q_head = (repeater.q_head + 1u) % MESH_REPEATER_QUEUE_CAP;
                    repeater.q_count--;
                }
            }
        }
    }
    double rtt_ms = (double)(mono_ns() - t0) / 1.0e6;
    printf("[MESH-NODE-A -> %s:%u] tx_complete=%d frags_sent=%zu bytes_sent=%zu acked_mask=0x%04x elapsed=%.2f ms\n",
           dst_ip, dst_port, !node_a.tx_active ? 1 : 0, uctx.tx_pkts, uctx.tx_bytes,
           node_a.tx_acked_mask, rtt_ms);
    close(sock);
    return (!node_a.tx_active) ? 0 : 1;
}

static bool parse_u16_port(const char *s, uint16_t *out_port) {
    char *endp = NULL;
    unsigned long v = strtoul(s, &endp, 0);
    if (endp == s || *endp != '\0' || v == 0UL || v > 65535UL) {
        return false;
    }
    *out_port = (uint16_t)v;
    return true;
}

int main(int argc, char **argv) {
    if (argc >= 2 && strcmp(argv[1], "--bench") == 0) {
        return run_microbenchmarks();
    }
    if (argc >= 3 && strcmp(argv[1], "--udp-node-b") == 0) {
        uint16_t port = 0u;
        if (!parse_u16_port(argv[2], &port)) {
            fprintf(stderr, "ERROR: Invalid listen_port '%s' (expected 1..65535)\n", argv[2]);
            return 2;
        }
        return run_udp_node_b(port);
    }
    if (argc >= 4 && strcmp(argv[1], "--udp-node-a") == 0) {
        uint16_t port = 0u;
        if (!parse_u16_port(argv[3], &port)) {
            fprintf(stderr, "ERROR: Invalid node_b_port '%s' (expected 1..65535)\n", argv[3]);
            return 2;
        }
        return run_udp_node_a(argv[2], port);
    }
    fprintf(stderr,
            "Usage:\n"
            "  %s --bench\n"
            "  %s --udp-node-b <listen_port>\n"
            "  %s --udp-node-a <node_b_ip> <node_b_port>\n",
            argv[0], argv[0], argv[0]);
    return 2;
}
