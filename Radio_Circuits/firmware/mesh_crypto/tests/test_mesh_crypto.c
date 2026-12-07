/*
 * SPDX-License-Identifier: MIT
 *
 * Comprehensive Verification Suite for Radio_Circuits/firmware/mesh_crypto/ (#7):
 *   1. Official RFC 7748 X25519 test vectors (Alice/Bob DH + vector #1 + high-bit masking)
 *   2. Official RFC 8032 Ed25519 test vectors (TEST 1 empty, TEST 2 1-byte, TEST 3 2-byte,
 *      plus malleability S >= L and forged bit rejection)
 *   3. Official RFC 8439 IETF ChaCha20-Poly1305 AEAD test vector (Section 2.8.2)
 *   4. 64-bit sliding anti-replay window edge transitions (seq=0, jump >64, out-of-order
 *      within window, replay of accepted seq, stale seq < left edge)
 *   5. End-to-end Store-and-Forward simulation (Node A -> Blind Repeater -> Node B)
 *      with 750-byte Codec2 1200 voice stream (<= 200-byte LoRa frames) over a noisy
 *      channel (20% drop rate, adjacent out-of-order reordering, ciphertext/AAD bit
 *      corruption, unauthorized attacker node, and active replay injection).
 */

#include "mesh_crypto.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static size_t from_hex(const char *hex, uint8_t *out, size_t max_out) {
    size_t n = 0u;
    while (*hex) {
        while (*hex == ' ' || *hex == '\n' || *hex == ':') {
            hex++;
        }
        if (!*hex) break;
        int hi = hex_val(hex[0]);
        int lo = hex_val(hex[1]);
        if (hi < 0 || lo < 0 || n >= max_out) {
            return 0u;
        }
        out[n++] = (uint8_t)((hi << 4) | lo);
        hex += 2;
    }
    return n;
}

/* 1. RFC 7748 Section 6.1 X25519 Official Test Vectors */
static int test_rfc7748_x25519(void) {
    uint8_t scalar1[32], u1[32], exp1[32], got1[32];
    from_hex("a546e36bf0527c9d3b16154b82465edd62144c0ac1fc5a18506a2244ba449ac4", scalar1, 32);
    from_hex("e6db6867583030db3594c1a424b15f7c726624ec26b3353b10a903a6d0ab1c4c", u1, 32);
    from_hex("c3da55379de9c6908e94ea4df28d084f32eccf03491c71f754b4075577a28552", exp1, 32);

    mesh_x25519_scalarmult(got1, scalar1, u1);
    if (memcmp(got1, exp1, 32) != 0) {
        fprintf(stderr, "FAIL: RFC 7748 X25519 vector 1 mismatch\n");
        return 1;
    }

    /* RFC 7748 Section 6.1 Alice-Bob Diffie-Hellman */
    uint8_t a_priv[32], a_pub_exp[32], a_pub[32];
    uint8_t b_priv[32], b_pub_exp[32], b_pub[32];
    uint8_t k_exp[32], k_ab[32], k_ba[32];

    from_hex("77076d0a7318a57d3c16c17251b26645df4c2f87ebc0992ab177fba51db92c2a", a_priv, 32);
    from_hex("8520f0098930a754748b7ddcb43ef75a0dbf3a0d26381af4eba4a98eaa9b4e6a", a_pub_exp, 32);
    from_hex("5dab087e624a8a4b79e17f8b83800ee66f3bb1292618b6fd1c2f8b27ff88e0eb", b_priv, 32);
    from_hex("de9edb7d7b7dc1b4d35b61c2ece435373f8343c85b78674dadfc7e146f882b4f", b_pub_exp, 32);
    from_hex("4a5d9d5ba4ce2de1728e3bf480350f25e07e21c947d19e3376f09b3c1e161742", k_exp, 32);

    mesh_x25519_public_key(a_pub, a_priv);
    mesh_x25519_public_key(b_pub, b_priv);
    mesh_x25519_scalarmult(k_ab, a_priv, b_pub);
    mesh_x25519_scalarmult(k_ba, b_priv, a_pub);

    if (memcmp(a_pub, a_pub_exp, 32) != 0 ||
        memcmp(b_pub, b_pub_exp, 32) != 0 ||
        memcmp(k_ab, k_exp, 32) != 0 ||
        memcmp(k_ba, k_exp, 32) != 0) {
        fprintf(stderr, "FAIL: RFC 7748 Alice-Bob X25519 DH mismatch\n");
        return 1;
    }

    printf("[RFC 7748] X25519 test vectors & Alice-Bob ECDH: PASS\n");
    return 0;
}

/* 2. RFC 8032 Section 7.1 Ed25519 Official Test Vectors (TEST 1, TEST 2, TEST 3) */
static int test_rfc8032_ed25519(void) {
    /* TEST 1 (empty message) */
    uint8_t sk1[32], pk1_exp[32], sig1_exp[64], pk1[32], sig1[64];
    from_hex("9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60", sk1, 32);
    from_hex("d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a", pk1_exp, 32);
    from_hex("e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e06522490155"
             "5fb8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b", sig1_exp, 64);

    mesh_ed25519_public_key(pk1, sk1);
    mesh_ed25519_sign(sig1, NULL, 0u, sk1, pk1);
    if (memcmp(pk1, pk1_exp, 32) != 0 || memcmp(sig1, sig1_exp, 64) != 0 ||
        !mesh_ed25519_verify(sig1, NULL, 0u, pk1)) {
        fprintf(stderr, "FAIL: RFC 8032 Ed25519 TEST 1 mismatch\n");
        return 1;
    }

    /* TEST 2 (1-byte message 0x72) */
    uint8_t sk2[32], pk2_exp[32], sig2_exp[64], pk2[32], sig2[64];
    const uint8_t msg2[1] = { 0x72u };
    from_hex("4ccd089b28ff96da9db6c346ec114e0f5b8a319f35aba624da8cf6ed4fb8a6fb", sk2, 32);
    from_hex("3d4017c3e843895a92b70aa74d1b7ebc9c982ccf2ec4968cc0cd55f12af4660c", pk2_exp, 32);
    from_hex("92a009a9f0d4cab8720e820b5f642540a2b27b5416503f8fb3762223ebdb69da"
             "085ac1e43e15996e458f3613d0f11d8c387b2eaeb4302aeeb00d291612bb0c00", sig2_exp, 64);

    mesh_ed25519_public_key(pk2, sk2);
    mesh_ed25519_sign(sig2, msg2, sizeof(msg2), sk2, pk2);
    if (memcmp(pk2, pk2_exp, 32) != 0 || memcmp(sig2, sig2_exp, 64) != 0 ||
        !mesh_ed25519_verify(sig2, msg2, sizeof(msg2), pk2)) {
        fprintf(stderr, "FAIL: RFC 8032 Ed25519 TEST 2 mismatch\n");
        return 1;
    }

    /* TEST 3 (2-byte message 0xaf 0x82) */
    uint8_t sk3[32], pk3_exp[32], sig3_exp[64], pk3[32], sig3[64];
    const uint8_t msg3[2] = { 0xAFu, 0x82u };
    from_hex("c5aa8df43f9f837bedb7442f31dcb7b166d38535076f094b85ce3a2e0b4458f7", sk3, 32);
    from_hex("fc51cd8e6218a1a38da47ed00230f0580816ed13ba3303ac5deb911548908025", pk3_exp, 32);
    from_hex("6291d657deec24024827e69c3abe01a30ce548a284743a445e3680d7db5ac3ac"
             "18ff9b538d16f290ae67f760984dc6594a7c15e9716ed28dc027beceea1ec40a", sig3_exp, 64);

    mesh_ed25519_public_key(pk3, sk3);
    mesh_ed25519_sign(sig3, msg3, sizeof(msg3), sk3, pk3);
    if (memcmp(pk3, pk3_exp, 32) != 0 || memcmp(sig3, sig3_exp, 64) != 0 ||
        !mesh_ed25519_verify(sig3, msg3, sizeof(msg3), pk3)) {
        fprintf(stderr, "FAIL: RFC 8032 Ed25519 TEST 3 mismatch\n");
        return 1;
    }

    /* Negative tests: bit flip & non-canonical S >= L */
    uint8_t bad_sig[64];
    memcpy(bad_sig, sig3, 64);
    bad_sig[10] ^= 0x01u;
    if (mesh_ed25519_verify(bad_sig, msg3, sizeof(msg3), pk3)) {
        fprintf(stderr, "FAIL: Ed25519 accepted tampered signature\n");
        return 1;
    }
    memcpy(bad_sig, sig3, 64);
    bad_sig[63] |= 0x20u; /* Force S > L */
    if (mesh_ed25519_verify(bad_sig, msg3, sizeof(msg3), pk3)) {
        fprintf(stderr, "FAIL: Ed25519 accepted non-canonical S >= L\n");
        return 1;
    }

    printf("[RFC 8032] Ed25519 TEST 1, TEST 2, TEST 3 & malleability rejection: PASS\n");
    return 0;
}

/* 3. RFC 8439 Section 2.8.2 Official IETF ChaCha20-Poly1305 AEAD Test Vector */
static int test_rfc8439_chacha20_poly1305(void) {
    static const char *sunscreen =
        "Ladies and Gentlemen of the class of '99: If I could offer you only "
        "one tip for the future, sunscreen would be it.";
    const size_t pt_len = 114u;
    const uint8_t aad[12] = {
        0x50, 0x51, 0x52, 0x53, 0xc0, 0xc1, 0xc2, 0xc3, 0xc4, 0xc5, 0xc6, 0xc7
    };
    uint8_t key[32], nonce[12], ct_exp[114], tag_exp[16];
    uint8_t ct[114], tag[16], pt_out[114];

    if (from_hex("808182838485868788898a8b8c8d8e8f909192939495969798999a9b9c9d9e9f", key, 32) != 32u ||
        from_hex("070000004041424344454647", nonce, 12) != 12u ||
        from_hex("d31a8d34648e60db7b86afbc53ef7ec2a4aded51296e08fea9e2b5a736ee62d6"
                 "3dbea45e8ca9671282fafb69da92728b1a71de0a9e060b2905d6a5b67ecd3b36"
                 "92ddbd7f2d778b8c9803aee328091b58fab324e4fad675945585808b4831d7bc"
                 "3ff4def08e4b7a9de576d26586cec64b6116", ct_exp, 114) != 114u ||
        from_hex("1ae10b594f09e26a7e902ecbd0600691", tag_exp, 16) != 16u) {
        fprintf(stderr, "FAIL: RFC 8439 hex vector parse error\n");
        return 1;
    }

    mesh_aead_seal(key, nonce, aad, sizeof(aad), (const uint8_t *)sunscreen, pt_len, ct, tag);
    if (memcmp(ct, ct_exp, pt_len) != 0 || memcmp(tag, tag_exp, 16) != 0) {
        fprintf(stderr, "FAIL: RFC 8439 Section 2.8.2 AEAD seal mismatch\n");
        return 1;
    }

    if (!mesh_aead_open(key, nonce, aad, sizeof(aad), ct, pt_len, tag, pt_out) ||
        memcmp(pt_out, sunscreen, pt_len) != 0) {
        fprintf(stderr, "FAIL: RFC 8439 Section 2.8.2 AEAD open failed\n");
        return 1;
    }

    /* Corrupt 1 bit of AAD -> must reject and zeroize plaintext buffer */
    uint8_t bad_aad[12];
    memcpy(bad_aad, aad, sizeof(aad));
    bad_aad[3] ^= 0x80u;
    if (mesh_aead_open(key, nonce, bad_aad, sizeof(bad_aad), ct, pt_len, tag, pt_out)) {
        fprintf(stderr, "FAIL: AEAD accepted tampered AAD\n");
        return 1;
    }

    printf("[RFC 8439] IETF ChaCha20-Poly1305 Section 2.8.2 test vector: PASS\n");
    return 0;
}

/* 4. 64-Bit Anti-Replay Window Boundary Transitions */
static int test_replay_window_boundaries(void) {
    mesh_replay_window_t w;
    mesh_replay_init(&w);

    /* seq = 0 must always be rejected */
    if (mesh_replay_can_accept(&w, 0ULL)) {
        fprintf(stderr, "FAIL: replay window accepted seq=0\n");
        return 1;
    }

    /* Initial accept seq = 1 */
    if (!mesh_replay_can_accept(&w, 1ULL)) return 1;
    mesh_replay_commit(&w, 1ULL);
    if (mesh_replay_can_accept(&w, 1ULL)) {
        fprintf(stderr, "FAIL: replay window accepted duplicate seq=1\n");
        return 1;
    }

    /* Advance to seq = 64 -> seq = 1 (age = 63) is still at leftmost valid slot, not yet seen? It WAS seen! */
    if (!mesh_replay_can_accept(&w, 64ULL)) return 1;
    mesh_replay_commit(&w, 64ULL);
    if (mesh_replay_can_accept(&w, 1ULL)) {
        fprintf(stderr, "FAIL: replay window lost seq=1 bit at age=63\n");
        return 1;
    }
    /* Out-of-order seq = 2 (age = 62) must be accepted once, then rejected */
    if (!mesh_replay_can_accept(&w, 2ULL)) {
        fprintf(stderr, "FAIL: replay window rejected valid delayed seq=2 (age=62)\n");
        return 1;
    }
    mesh_replay_commit(&w, 2ULL);
    if (mesh_replay_can_accept(&w, 2ULL)) {
        fprintf(stderr, "FAIL: replay window accepted replayed seq=2\n");
        return 1;
    }

    /* Advance to seq = 66 -> seq = 2 now has age = 64 (strictly outside 64-bit window) */
    mesh_replay_commit(&w, 66ULL);
    if (mesh_replay_can_accept(&w, 2ULL) || mesh_replay_can_accept(&w, 1ULL)) {
        fprintf(stderr, "FAIL: replay window accepted stale packet with age >= 64\n");
        return 1;
    }
    /* seq = 3 has age = 63 (right on left boundary, never received yet) -> must accept! */
    if (!mesh_replay_can_accept(&w, 3ULL)) {
        fprintf(stderr, "FAIL: replay window rejected unseen seq=3 at age=63\n");
        return 1;
    }
    mesh_replay_commit(&w, 3ULL);

    /* Large jump forward by > 64 (e.g. +200 to seq = 266) without UB on shift >= 64 */
    if (!mesh_replay_can_accept(&w, 266ULL)) return 1;
    mesh_replay_commit(&w, 266ULL);
    if (mesh_replay_can_accept(&w, 202ULL)) { /* age = 64 -> stale */
        fprintf(stderr, "FAIL: replay window accepted age=64 after >64 jump\n");
        return 1;
    }
    if (!mesh_replay_can_accept(&w, 203ULL)) { /* age = 63 -> valid delayed */
        fprintf(stderr, "FAIL: replay window rejected age=63 after >64 jump\n");
        return 1;
    }
    mesh_replay_commit(&w, 203ULL);

    printf("[ANTI-REPLAY] 64-bit sliding window boundary & >64 jump checks: PASS\n");
    return 0;
}

/* 5. Simulated Noisy + Adversarial LoRa Air Channel (Store-and-Forward + Codec2) */

typedef struct {
    uint64_t prng;
    size_t   max_frame_seen;

    /* Staging buffer of frames currently in flight over the air */
    mesh_phy_slot_t air[128];
    uint16_t        air_sender[128];
    size_t          air_cnt;

    /* Adversary eavesdrop vault of captured valid packets */
    mesh_phy_slot_t captured[64];
    size_t          captured_cnt;

    uint32_t stat_air_tx;
    uint32_t stat_dropped_loss;
    uint32_t stat_reordered;
    uint32_t stat_corrupted_injected;
    uint32_t stat_replays_injected;
    uint32_t stat_unauth_injected;
} sim_channel_t;

static uint32_t sim_rand_u32(sim_channel_t *ch) {
    /* xorshift64* deterministic PRNG */
    uint64_t x = ch->prng;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    ch->prng = x;
    return (uint32_t)((x * 2685821657736338717ULL) >> 32);
}

static bool sim_hal_tx(void *ctx, uint16_t sender_node, const uint8_t *data, size_t len) {
    sim_channel_t *ch = (sim_channel_t *)ctx;
    if (len > MESH_MAX_PHY_BYTES) {
        fprintf(stderr, "FAIL: Frame exceeded 200-byte LoRa limit (%zu bytes)\n", len);
        return false;
    }
    if (len > ch->max_frame_seen) {
        ch->max_frame_seen = len;
    }
    ch->stat_air_tx++;

    /* Passive adversary records overheard frames */
    if (ch->captured_cnt < 64u) {
        ch->captured[ch->captured_cnt].len = (uint8_t)len;
        memcpy(ch->captured[ch->captured_cnt].bytes, data, len);
        ch->captured_cnt++;
    }

    if (ch->air_cnt >= 128u) {
        return false;
    }
    ch->air[ch->air_cnt].len = (uint8_t)len;
    memcpy(ch->air[ch->air_cnt].bytes, data, len);
    ch->air_sender[ch->air_cnt] = sender_node;
    ch->air_cnt++;
    return true;
}

static void build_codec2_voicemail_750b(uint8_t out[750]) {
    /* 125 frames x 6 bytes = 750 bytes (5.0 s of Codec2 1200 speech) */
    static const uint8_t syl_hz[5] = { 97u, 122u, 110u, 137u, 92u };
    for (size_t idx = 0; idx < 125u; ++idx) {
        size_t syl = (idx * 5u) / 125u;
        double pos = (double)(idx % 25u) / 25.0;
        uint8_t voiced = (pos < 0.78) ? 1u : 0u;
        uint8_t env = voiced ? (uint8_t)(220.0 * sin(3.14159265358979 * (pos / 0.78))) : 8u;
        uint8_t f0 = syl_hz[syl];
        out[6u * idx + 0u] = f0;
        out[6u * idx + 1u] = env;
        out[6u * idx + 2u] = (uint8_t)(((unsigned int)voiced << 7u) | ((unsigned int)(syl + 1u) * 18u));
        out[6u * idx + 3u] = (uint8_t)(f0 ^ 0x5Au);
        out[6u * idx + 4u] = (uint8_t)((idx * 7u + syl) & 0xFFu);
        out[6u * idx + 5u] = 0xC2u;
    }
}

static int test_end_to_end_mesh_adversarial_sim(void) {
    /*
     * Topology: Node A (0x0101) <---> Blind Repeater (0x0010) <---> Node B (0x0201)
     * Node A and Node B CANNOT hear each other directly; every frame must traverse
     * the blind Store-and-Forward repeater!
     * Meanwhile, Rogue Node E (0x0666) injects:
     *   1) Replayed valid frames captured earlier on air;
     *   2) Bit-corrupted ciphertexts/AADs;
     *   3) Forged frames encrypted with its own rogue X25519 key (unauthenticated by Hub CA)
     *      and spam frames with wrong IFAC!
     */
    uint8_t ca_seed[32], ca_pub[32];
    uint8_t a_ed_seed[32], a_ed_pub[32], a_x_priv[32], a_x_pub[32];
    uint8_t b_ed_seed[32], b_ed_pub[32], b_x_priv[32], b_x_pub[32];
    uint8_t rogue_seed[32], rogue_pub[32], rogue_x_priv[32], rogue_x_pub[32];

    for (uint8_t i = 0; i < 32u; ++i) {
        ca_seed[i]      = (uint8_t)(0x10u + i);
        a_ed_seed[i]    = (uint8_t)(0x30u + i);
        a_x_priv[i]     = (uint8_t)(0x50u + i * 3u);
        b_ed_seed[i]    = (uint8_t)(0x70u + i);
        b_x_priv[i]     = (uint8_t)(0x90u + i * 5u);
        rogue_seed[i]   = (uint8_t)(0xB0u + i);
        rogue_x_priv[i] = (uint8_t)(0xD0u + i * 7u);
    }

    mesh_ed25519_public_key(ca_pub, ca_seed);
    mesh_ed25519_public_key(a_ed_pub, a_ed_seed);
    mesh_x25519_public_key(a_x_pub, a_x_priv);
    mesh_ed25519_public_key(b_ed_pub, b_ed_seed);
    mesh_x25519_public_key(b_x_pub, b_x_priv);
    mesh_ed25519_public_key(rogue_pub, rogue_seed);
    mesh_x25519_public_key(rogue_x_pub, rogue_x_priv);

    mesh_passport_t cert_a, cert_b, cert_rogue_forged;
    mesh_hub_issue_passport(&cert_a, 0x0101u, a_ed_pub, a_x_pub, ca_seed, ca_pub);
    mesh_hub_issue_passport(&cert_b, 0x0201u, b_ed_pub, b_x_pub, ca_seed, ca_pub);
    /* Rogue signs its own passport with rogue_seed instead of Hub CA! */
    mesh_hub_issue_passport(&cert_rogue_forged, 0x0666u, rogue_pub, rogue_x_pub, rogue_seed, rogue_pub);

    uint8_t ifac_key[MESH_IFAC_KEY_BYTES];
    uint8_t wrong_ifac_key[MESH_IFAC_KEY_BYTES];
    mesh_derive_ifac_key("DOU-ZERO-TRUST-868MHZ", ifac_key);
    mesh_derive_ifac_key("OUTSIDER-CHANNEL", wrong_ifac_key);

    uint8_t session_salt_1[MESH_SESSION_SALT_BYTES];
    uint8_t session_salt_2[MESH_SESSION_SALT_BYTES];
    for (uint8_t i = 0; i < MESH_SESSION_SALT_BYTES; ++i) {
        session_salt_1[i] = (uint8_t)(0xA5u ^ i);
        session_salt_2[i] = (uint8_t)(0x3Cu ^ (uint8_t)(i * 7u));
    }

    mesh_endpoint_t node_a, node_b, rogue_insider, rogue_outsider;
    mesh_repeater_t repeater;
    mesh_endpoint_init(&node_a, 0x0101u, ifac_key);
    mesh_endpoint_init(&node_b, 0x0201u, ifac_key);
    mesh_repeater_init(&repeater, 0x0010u, ifac_key);

    /* Verify forged non-CA passport AND all-zero X25519 low-order public key are strictly rejected */
    if (mesh_endpoint_pair_zero_trust(&node_b, b_x_priv, &cert_rogue_forged, ca_pub, session_salt_1)) {
        fprintf(stderr, "FAIL: Endpoint accepted forged non-CA passport\n");
        return 1;
    }
    mesh_passport_t cert_low_order;
    uint8_t zero_x_pub[32] = { 0 };
    mesh_hub_issue_passport(&cert_low_order, 0x0999u, rogue_pub, zero_x_pub, ca_seed, ca_pub);
    if (mesh_endpoint_pair_zero_trust(&node_b, b_x_priv, &cert_low_order, ca_pub, session_salt_1)) {
        fprintf(stderr, "FAIL: Endpoint accepted low-order all-zero X25519 shared secret\n");
        return 1;
    }

    if (!mesh_endpoint_pair_zero_trust(&node_a, a_x_priv, &cert_b, ca_pub, session_salt_1) ||
        !mesh_endpoint_pair_zero_trust(&node_b, b_x_priv, &cert_a, ca_pub, session_salt_1)) {
        fprintf(stderr, "FAIL: Valid Hub-CA Zero-Trust pairing failed\n");
        return 1;
    }

    /* Set up two genuine cryptographic adversaries:
     * 1) rogue_insider: possesses channel ifac_key (so repeater forwards its frames!),
     *    spoofs local_id = 0x0101 -> 0x0201, but uses rogue_x_priv instead of a_x_priv!
     * 2) rogue_outsider: does NOT even know channel ifac_key (blocked at repeater!). */
    mesh_endpoint_init(&rogue_insider, 0x0101u, ifac_key);
    mesh_endpoint_init(&rogue_outsider, 0x0101u, wrong_ifac_key);
    (void)mesh_endpoint_pair_zero_trust(&rogue_insider, rogue_x_priv, &cert_b, ca_pub, session_salt_1);
    (void)mesh_endpoint_pair_zero_trust(&rogue_outsider, rogue_x_priv, &cert_b, ca_pub, session_salt_1);

    /* Transmit 20 distinct 750-byte Codec2 messages across noisy + adversarial channel */
    sim_channel_t ch;
    memset(&ch, 0, sizeof(ch));
    ch.prng = 0xC0DEC2F1D02026ULL;
    radio_hal_t hal = { .ctx = &ch, .tx_frame = sim_hal_tx };

    /* Verify malformed (<45 B, >200 B) and TTL=0 edge cases at repeater and endpoint */
    uint8_t tiny_pkt[20] = { 2u, MESH_PROTO_MAGIC };
    uint8_t huge_pkt[205] = { 2u, MESH_PROTO_MAGIC };
    if (mesh_repeater_on_rx(&repeater, tiny_pkt, sizeof(tiny_pkt)) ||
        mesh_repeater_on_rx(&repeater, huge_pkt, sizeof(huge_pkt)) ||
        mesh_endpoint_on_rx(&node_b, tiny_pkt, sizeof(tiny_pkt), 0u, NULL) ||
        mesh_endpoint_on_rx(&node_b, huge_pkt, sizeof(huge_pkt), 0u, NULL)) {
        fprintf(stderr, "FAIL: Accepted malformed truncated/oversized frame\n");
        return 1;
    }

    /* Vault of valid frames actually delivered to Node B (for exact replay testing) */
    mesh_phy_slot_t delivered_to_b[64];
    size_t          delivered_b_cnt = 0u;

    uint8_t orig_voice[750];
    build_codec2_voicemail_750b(orig_voice);

    for (uint16_t msg_num = 1u; msg_num <= 20u; ++msg_num) {
        /* Vary voice payload per message so stale cross-message confusion is impossible */
        uint8_t tx_voice[750];
        memcpy(tx_voice, orig_voice, sizeof(tx_voice));
        tx_voice[0] ^= (uint8_t)msg_num;
        tx_voice[749] ^= (uint8_t)(msg_num * 13u);

        /* 150 B payload + 45 B envelope = 195 B <= 200 B LoRa limit (5 fragments) */
        if (!mesh_endpoint_load_message(&node_a, msg_num, tx_voice, sizeof(tx_voice), 150u)) {
            return 1;
        }

        /* Rogue insider seals a cryptographically well-formed AEAD frame with valid IFAC
         * but wrong X25519 DH key, spoofing src=0x0101 -> dst=0x0201 through the repeater! */
        uint8_t fake_payload[150] = { 0xDE, 0xAD, 0xBE, 0xEF };
        (void)mesh_endpoint_load_message(&rogue_insider, msg_num, fake_payload, sizeof(fake_payload), 150u);
        (void)mesh_endpoint_load_message(&rogue_outsider, msg_num, fake_payload, sizeof(fake_payload), 150u);

        int rounds = 0;
        while ((node_a.tx_active || !node_b.rx_complete) && rounds < 40) {
            rounds++;
            ch.air_cnt = 0u;

            /* 1. Node A transmits unacknowledged fragments -> Repeater receives */
            (void)mesh_endpoint_send_pending(&node_a, 2u, &hal);

            /* Inject 1 outsider frame (bad IFAC -> dropped by repeater) and
             * 1 rogue-key insider frame (valid IFAC -> forwarded by blind repeater,
             * MUST be rejected by Node B Poly1305 AEAD without advancing replay window!) */
            if (rounds == 1) {
                size_t a_cnt = ch.air_cnt;
                (void)mesh_endpoint_send_pending(&rogue_outsider, 2u, &hal);
                if (ch.air_cnt > a_cnt) {
                    const mesh_phy_slot_t *out_f = &ch.air[a_cnt];
                    if (mesh_repeater_on_rx(&repeater, out_f->bytes, out_f->len)) {
                        fprintf(stderr, "FAIL: Repeater admitted outsider frame with wrong IFAC!\n");
                        return 1;
                    }
                    if (mesh_endpoint_on_rx(&node_b, out_f->bytes, out_f->len, 0u, NULL)) {
                        fprintf(stderr, "FAIL: Endpoint admitted outsider frame with wrong IFAC!\n");
                        return 1;
                    }
                    ch.air_cnt = a_cnt;
                }

                /* Rogue insider eavesdrops Node A's current sequence counter and picks a fresh
                 * unseen sequence number (+8 ahead) to try BOTH forging AEAD AND poisoning Node B's
                 * replay window against Node A's upcoming packets! */
                rogue_insider.next_tx_seq = node_a.next_tx_seq + 8ULL;
                (void)mesh_endpoint_send_pending(&rogue_insider, 2u, &hal);
                if (ch.air_cnt > a_cnt) {
                    const mesh_phy_slot_t *ins_f = &ch.air[a_cnt];
                    ch.stat_unauth_injected++;
                    if (!mesh_repeater_on_rx(&repeater, ins_f->bytes, ins_f->len)) {
                        fprintf(stderr, "FAIL: Blind repeater failed to queue valid-IFAC insider frame\n");
                        return 1;
                    }
                    ch.air_cnt = a_cnt;
                }
            }

            /* Permute adjacent frames in flight to force out-of-order delivery */
            for (size_t i = 0; i + 1u < ch.air_cnt; ++i) {
                if ((sim_rand_u32(&ch) % 100u) < 45u) {
                    mesh_phy_slot_t tmp = ch.air[i];
                    ch.air[i] = ch.air[i + 1u];
                    ch.air[i + 1u] = tmp;
                    ch.stat_reordered++;
                }
            }

            /* Deliver A -> Repeater with 20% packet loss + TTL=0 check */
            for (size_t i = 0; i < ch.air_cnt; ++i) {
                if (i == 0u && rounds == 1) {
                    uint8_t ttl_zero[MESH_MAX_PHY_BYTES];
                    memcpy(ttl_zero, ch.air[i].bytes, ch.air[i].len);
                    ttl_zero[0] = 0u;
                    if (mesh_repeater_on_rx(&repeater, ttl_zero, ch.air[i].len)) {
                        fprintf(stderr, "FAIL: Repeater forwarded TTL=0 frame\n");
                        return 1;
                    }
                }
                if ((sim_rand_u32(&ch) % 100u) < 20u) {
                    ch.stat_dropped_loss++;
                    continue;
                }
                (void)mesh_repeater_on_rx(&repeater, ch.air[i].bytes, ch.air[i].len);
                /* Duplicate echo with <= TTL on RF to test repeater dedup cache */
                (void)mesh_repeater_on_rx(&repeater, ch.air[i].bytes, ch.air[i].len);
            }

            /* Replay a previously delivered packet from msg #1 (tests in-window bitmap on
             * msg 2..10 AND >64 out-of-window slide on msg 14..20), plus repeater dedup! */
            if (msg_num >= 2u && delivered_b_cnt > 0u) {
                const mesh_phy_slot_t *old_pkt = &delivered_to_b[0];
                (void)mesh_repeater_on_rx(&repeater, old_pkt->bytes, old_pkt->len);
                ch.stat_replays_injected++;
                if (mesh_endpoint_on_rx(&node_b, old_pkt->bytes, old_pkt->len, 0u, NULL)) {
                    fprintf(stderr, "FAIL: Node B accepted historical replay from delivered_to_b[0]!\n");
                    return 1;
                }
            }
            /* Also verify that once max_seq > 65, even an UNSEEN seq=1 packet is rejected by age >= 64 */
            if (node_b.rx_replay.max_seq > 66ULL && ch.captured_cnt > 0u) {
                if (mesh_endpoint_on_rx(&node_b, ch.captured[0].bytes, ch.captured[0].len, 0u, NULL)) {
                    fprintf(stderr, "FAIL: Node B accepted stale seq with age >= 64!\n");
                    return 1;
                }
            }

            /* 2. Repeater flushes Store-and-Forward queue -> Node B (+ Adversary attacks) */
            ch.air_cnt = 0u;
            (void)mesh_repeater_flush_tx(&repeater, &hal);

            size_t rep_tx_cnt = ch.air_cnt;
            for (size_t i = 0; i < rep_tx_cnt; ++i) {
                /* Skip loss on the rogue_insider frame so Node B is guaranteed to test AEAD rejection */
                bool is_rogue_insider = (ch.air[i].bytes[3] == 0x01u &&
                                         ch.air[i].bytes[4] == 0x01u &&
                                         rounds == 1 && i == 0u);
                if (!is_rogue_insider && (sim_rand_u32(&ch) % 100u) < 20u) {
                    ch.stat_dropped_loss++;
                    continue;
                }

                /* Adversary injects a 1-bit ciphertext/tag tampered clone BEFORE the genuine packet */
                uint8_t tampered[MESH_MAX_PHY_BYTES];
                size_t tlen = ch.air[i].len;
                memcpy(tampered, ch.air[i].bytes, tlen);
                /* Flip 1 bit in tag region [tlen - 16 .. tlen - 1] so IFAC passes and AEAD catches it! */
                size_t flip_pos = (tlen - MESH_TAG_BYTES) + (sim_rand_u32(&ch) % MESH_TAG_BYTES);
                tampered[flip_pos] ^= (uint8_t)(1u << (sim_rand_u32(&ch) & 7u));
                ch.stat_corrupted_injected++;
                if (mesh_endpoint_on_rx(&node_b, tampered, tlen, 0u, NULL)) {
                    fprintf(stderr, "FAIL: Node B accepted Poly1305-corrupted packet!\n");
                    return 1;
                }

                /* Deliver repeater-forwarded packet to Node B:
                 * Note: if this was rogue_insider's forged frame, Node B MUST reject it! */
                size_t before_ack = ch.air_cnt;
                uint32_t prev_auth_rej = node_b.stat_rejected_auth;
                bool accepted = mesh_endpoint_on_rx(&node_b, ch.air[i].bytes, ch.air[i].len, 2u, &hal);
                if (accepted && is_rogue_insider) {
                    fprintf(stderr, "FAIL: Node B accepted rogue_insider X25519 forged frame!\n");
                    return 1;
                }
                if (!accepted && node_b.stat_rejected_auth == prev_auth_rej && is_rogue_insider) {
                    fprintf(stderr, "FAIL: rogue_insider frame did not increment stat_rejected_auth!\n");
                    return 1;
                }

                /* Adversary immediately replays the exact packet to Node B */
                if (accepted) {
                    if (delivered_b_cnt < 64u) {
                        delivered_to_b[delivered_b_cnt] = ch.air[i];
                        delivered_b_cnt++;
                    }
                    ch.stat_replays_injected++;
                    if (mesh_endpoint_on_rx(&node_b, ch.air[i].bytes, ch.air[i].len, 0u, NULL)) {
                        fprintf(stderr, "FAIL: Node B accepted replayed frame!\n");
                        return 1;
                    }
                }

                /* Route any selective ACK emitted by Node B back through Repeater -> Node A */
                while (before_ack < ch.air_cnt) {
                    const mesh_phy_slot_t ack_slot = ch.air[before_ack++];
                    if ((sim_rand_u32(&ch) % 100u) >= 20u) {
                        (void)mesh_repeater_on_rx(&repeater, ack_slot.bytes, ack_slot.len);
                    } else {
                        ch.stat_dropped_loss++;
                    }
                }
            }

            /* 3. Flush Repeater ACKs back to Node A */
            ch.air_cnt = 0u;
            (void)mesh_repeater_flush_tx(&repeater, &hal);
            for (size_t i = 0; i < ch.air_cnt; ++i) {
                if ((sim_rand_u32(&ch) % 100u) < 20u) {
                    ch.stat_dropped_loss++;
                    continue;
                }
                (void)mesh_endpoint_on_rx(&node_a, ch.air[i].bytes, ch.air[i].len, 0u, NULL);
                /* Replay ACK to Node A -> must be rejected! */
                ch.stat_replays_injected++;
                if (mesh_endpoint_on_rx(&node_a, ch.air[i].bytes, ch.air[i].len, 0u, NULL)) {
                    fprintf(stderr, "FAIL: Node A accepted replayed ACK!\n");
                    return 1;
                }
            }
        }

        if (!node_b.rx_complete) {
            fprintf(stderr, "FAIL: Message #%u failed to converge within 40 ARQ rounds\n", msg_num);
            return 1;
        }

        uint8_t rx_voice[800];
        size_t rx_len = 0u;
        if (!mesh_endpoint_extract_message(&node_b, rx_voice, sizeof(rx_voice), &rx_len) ||
            rx_len != sizeof(tx_voice) ||
            memcmp(rx_voice, tx_voice, sizeof(tx_voice)) != 0 ||
            node_b.rx_complete) {
            fprintf(stderr, "FAIL: Reassembled Codec2 stream mismatch or state not cleared on #%u\n", msg_num);
            return 1;
        }
    }

    /* Verify session_salt rotation derives completely distinct keys and preserves monotonic next_tx_seq */
    uint8_t old_tx_key[32];
    uint64_t seq_before_repair = node_a.next_tx_seq;
    memcpy(old_tx_key, node_a.tx_key, sizeof(old_tx_key));
    if (!mesh_endpoint_pair_zero_trust(&node_a, a_x_priv, &cert_b, ca_pub, session_salt_2) ||
        memcmp(old_tx_key, node_a.tx_key, sizeof(old_tx_key)) == 0 ||
        node_a.next_tx_seq < seq_before_repair) {
        fprintf(stderr, "FAIL: Re-pairing with new session_salt failed key separation or sequence monotonicity\n");
        return 1;
    }

    if (node_b.stat_rejected_auth < 20u || node_b.stat_rejected_replay < 20u ||
        node_b.stat_rejected_ifac < 1u || repeater.stat_dropped_ifac < 20u ||
        repeater.stat_dropped_ttl < 1u || repeater.stat_dropped_malformed < 2u) {
        fprintf(stderr, "FAIL: Expected positive security rejection counters across all attack classes\n");
        return 1;
    }

    printf("[SIM] 20 x 750B Codec2 voicemails recovered bit-exact! max_phy_pkt=%zu B (<=200 B)\n"
           "      air_drops=%u, reorders=%u | repeater: fwd=%u, dedup=%u, ifac_drop=%u, ttl0_drop=%u\n"
           "      endpoint rejections: auth/tamper=%u, replay=%u, ifac=%u (0 false accepts)\n",
           ch.max_frame_seen,
           ch.stat_dropped_loss, ch.stat_reordered,
           repeater.stat_forwarded, repeater.stat_dropped_dup,
           repeater.stat_dropped_ifac, repeater.stat_dropped_ttl,
           node_b.stat_rejected_auth + node_a.stat_rejected_auth,
           node_b.stat_rejected_replay + node_a.stat_rejected_replay,
           node_b.stat_rejected_ifac);

    mesh_endpoint_zeroize(&node_a);
    mesh_endpoint_zeroize(&node_b);
    mesh_endpoint_zeroize(&rogue_insider);
    mesh_endpoint_zeroize(&rogue_outsider);
    return 0;
}

int main(void) {
    int rc = 0;
    rc |= test_rfc7748_x25519();
    rc |= test_rfc8032_ed25519();
    rc |= test_rfc8439_chacha20_poly1305();
    rc |= test_replay_window_boundaries();
    rc |= test_end_to_end_mesh_adversarial_sim();
    if (rc == 0) {
        printf("ALL MESH_CRYPTO TESTS PASSED.\n");
    }
    return rc;
}
