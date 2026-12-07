/*
 * SPDX-License-Identifier: MIT
 *
 * Zero-Trust Store-and-Forward LoRa Mesh & AEAD Protocol Stack (#7)
 * Radio_Circuits Parts 4-5 (Codec2 Voicemail + RFC 7748 / RFC 8032 / RFC 8439)
 *
 * Wire format (strictly <= 200 bytes total):
 *   [0]        : hop_ttl (1 B, mutable outer hop limit, not in AEAD AAD)
 *   [1..16]    : AAD (16 B, authenticated cleartext: magic, type, src, dst,
 *                msg_id, frag_idx, frag_cnt, 6-byte IFAC queue admission tag)
 *   [17..28]   : Nonce (12 B: src_id[2] || dst_id[2] || seq_le64[8])
 *   [29..28+L] : ChaCha20 ciphertext (0 <= L <= 155 B; e.g. 25 * 6 B = 150 B Codec2)
 *   [29+L..44+L]: Poly1305 tag (16 B over AAD[16] and Ciphertext[L])
 *   Total wire length = 45 + L <= 200 bytes.
 */

#ifndef MESH_CRYPTO_H
#define MESH_CRYPTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MESH_MAX_PHY_BYTES       200u
#define MESH_HOP_HDR_BYTES         1u
#define MESH_AAD_BYTES            16u
#define MESH_NONCE_BYTES          12u
#define MESH_TAG_BYTES            16u
#define MESH_ENVELOPE_BYTES      (MESH_HOP_HDR_BYTES + MESH_AAD_BYTES + MESH_NONCE_BYTES + MESH_TAG_BYTES) /* 45 B */
#define MESH_MAX_FRAG_PAYLOAD    (MESH_MAX_PHY_BYTES - MESH_ENVELOPE_BYTES) /* 155 B */
#define MESH_IFAC_BYTES            6u
#define MESH_IFAC_KEY_BYTES       32u
#define MESH_SESSION_SALT_BYTES   16u
#define MESH_PROTO_MAGIC        0x5Au

#define MESH_MAX_FRAGMENTS        16u
#define MESH_MAX_MESSAGE_BYTES  (MESH_MAX_FRAGMENTS * MESH_MAX_FRAG_PAYLOAD)
#define MESH_REPEATER_QUEUE_CAP   32u
#define MESH_DEDUP_CACHE_CAP      64u

typedef enum {
    MESH_PKT_DATA = 0x01u,
    MESH_PKT_ACK  = 0x02u
} mesh_pkt_type_t;

/* --- 1. Portable Constant-Time Cryptographic Primitives (RFC 7748 / 8032 / 8439) --- */

void mesh_crypto_zeroize(void *buf, size_t len);
int  mesh_crypto_verify16(const uint8_t a[16], const uint8_t b[16]);

/* SHA-512 (FIPS 180-4 / RFC 6234) */
void mesh_sha512(const uint8_t *msg, size_t len, uint8_t out_hash[64]);

/* IETF ChaCha20 & Poly1305 AEAD (RFC 8439, 32-byte key, 12-byte nonce, 16-byte tag) */
void mesh_chacha20_xor(const uint8_t key[32], uint32_t initial_counter,
                       const uint8_t nonce[12], const uint8_t *in,
                       uint8_t *out, size_t len);
void mesh_poly1305_mac(const uint8_t otk[32], const uint8_t *msg, size_t len,
                       uint8_t out_tag[16]);
void mesh_aead_seal(const uint8_t key[32], const uint8_t nonce[12],
                    const uint8_t *aad, size_t aad_len,
                    const uint8_t *plain, size_t plain_len,
                    uint8_t *cipher, uint8_t out_tag[16]);
bool mesh_aead_open(const uint8_t key[32], const uint8_t nonce[12],
                    const uint8_t *aad, size_t aad_len,
                    const uint8_t *cipher, size_t cipher_len,
                    const uint8_t tag[16], uint8_t *plain_out);

/* X25519 Diffie-Hellman (RFC 7748) */
void mesh_x25519_scalarmult(uint8_t out_shared[32],
                            const uint8_t scalar[32],
                            const uint8_t u_coord[32]);
void mesh_x25519_public_key(uint8_t out_pub[32], const uint8_t secret_scalar[32]);

/* Ed25519 Signatures over SHA-512 (RFC 8032) */
void mesh_ed25519_public_key(uint8_t out_pub[32], const uint8_t seed32[32]);
void mesh_ed25519_sign(uint8_t out_sig[64], const uint8_t *msg, size_t msg_len,
                       const uint8_t seed32[32], const uint8_t pub_key[32]);
bool mesh_ed25519_verify(const uint8_t sig[64], const uint8_t *msg, size_t msg_len,
                         const uint8_t pub_key[32]);

/* --- 2. Two-Phase 64-Bit Anti-Replay Sliding Window (RFC 6479) --- */

typedef struct {
    uint64_t max_seq;
    uint64_t bitmap;
    bool     initialized;
} mesh_replay_window_t;

void mesh_replay_init(mesh_replay_window_t *win);
bool mesh_replay_can_accept(const mesh_replay_window_t *win, uint64_t seq);
void mesh_replay_commit(mesh_replay_window_t *win, uint64_t seq);

/* --- 3. Abstract Radio Hardware Interface (radio_hal_t) --- */

typedef struct {
    void *ctx;
    bool (*tx_frame)(void *ctx, uint16_t sender_node, const uint8_t *data, size_t len);
} radio_hal_t;

/* --- 4. Hub-CA Node Passport & Zero-Trust Session Context --- */

typedef struct {
    uint16_t node_id;
    uint8_t  ed25519_pub[32];
    uint8_t  x25519_pub[32];
    uint8_t  ca_sig[64];       /* Ed25519 signature by Hub CA over node_id || ed_pub || x_pub */
} mesh_passport_t;

void mesh_hub_issue_passport(mesh_passport_t *cert,
                             uint16_t node_id,
                             const uint8_t node_ed_pub[32],
                             const uint8_t node_x_pub[32],
                             const uint8_t ca_seed[32],
                             const uint8_t ca_pub[32]);
bool mesh_verify_passport(const mesh_passport_t *cert, const uint8_t ca_pub[32]);

/* --- 5. Blind Store-and-Forward Repeater (Zero Endpoint Keys) --- */

typedef struct {
    uint8_t  len;
    uint64_t dedup_hash;
    uint8_t  bytes[MESH_MAX_PHY_BYTES];
} mesh_phy_slot_t;

typedef struct {
    uint16_t        repeater_id;
    uint8_t         ifac_key[MESH_IFAC_KEY_BYTES];
    mesh_phy_slot_t queue[MESH_REPEATER_QUEUE_CAP];
    size_t          q_head;
    size_t          q_count;
    uint64_t        dedup_ring[MESH_DEDUP_CACHE_CAP];
    uint8_t         dedup_best_ttl[MESH_DEDUP_CACHE_CAP];
    bool            dedup_valid[MESH_DEDUP_CACHE_CAP];
    size_t          dedup_pos;

    uint32_t        stat_accepted;
    uint32_t        stat_dropped_ifac;
    uint32_t        stat_dropped_dup;
    uint32_t        stat_dropped_ttl;
    uint32_t        stat_dropped_malformed;
    uint32_t        stat_evicted_queue;
    uint32_t        stat_forwarded;
} mesh_repeater_t;

void   mesh_derive_ifac_key(const char *channel_secret, uint8_t out_ifac_key[MESH_IFAC_KEY_BYTES]);
void   mesh_repeater_init(mesh_repeater_t *rep, uint16_t repeater_id,
                          const uint8_t ifac_key[MESH_IFAC_KEY_BYTES]);
bool   mesh_repeater_on_rx(mesh_repeater_t *rep, const uint8_t *pkt, size_t len);
size_t mesh_repeater_flush_tx(mesh_repeater_t *rep, const radio_hal_t *hal);

/* --- 6. Authenticated Endpoint Node (Store-and-Forward + Selective ARQ) --- */

typedef struct {
    uint16_t             local_id;
    uint16_t             peer_id;
    uint8_t              ifac_key[MESH_IFAC_KEY_BYTES];
    uint8_t              tx_key[32];    /* Directional key local -> peer */
    uint8_t              rx_key[32];    /* Directional key peer -> local */
    uint64_t             next_tx_seq;
    mesh_replay_window_t rx_replay;
    bool                 paired;

    /* Outbound multi-fragment message state */
    uint16_t             tx_msg_id;
    uint8_t              tx_frag_cnt;
    uint16_t             tx_acked_mask;
    uint8_t              tx_frags[MESH_MAX_FRAGMENTS][MESH_MAX_FRAG_PAYLOAD];
    uint8_t              tx_frag_lens[MESH_MAX_FRAGMENTS];
    bool                 tx_active;

    /* Inbound reassembly buffer */
    uint16_t             rx_msg_id;
    uint16_t             last_completed_msg_id;
    uint8_t              rx_frag_cnt;
    uint8_t              last_completed_frag_cnt;
    uint16_t             rx_got_mask;
    uint8_t              rx_frags[MESH_MAX_FRAGMENTS][MESH_MAX_FRAG_PAYLOAD];
    uint8_t              rx_frag_lens[MESH_MAX_FRAGMENTS];
    bool                 rx_active;
    bool                 rx_complete;
    bool                 has_completed_msg;

    /* Audit counters */
    uint32_t             stat_rx_valid;
    uint32_t             stat_rejected_ifac;
    uint32_t             stat_rejected_replay;
    uint32_t             stat_rejected_auth;
    uint32_t             stat_rejected_malformed;
} mesh_endpoint_t;

/*
 * Zero-Trust Endpoint Pairing Contract (CRITICAL - Nonce/Key Uniqueness):
 *   `session_salt` (16 bytes) MUST be unique across every reboot / re-pairing epoch
 *   (e.g., mutual 64-bit random handshake nonces R_local || R_peer from a hardware TRNG,
 *   or a strictly monotonic boot epoch counter persisted in MCU NVS/flash BEFORE pairing).
 *   Never pass a hardcoded constant `session_salt` across power cycles when `next_tx_seq`
 *   resets to 1, as doing so with static X25519 passports would reuse ChaCha20 (key, nonce).
 *   Likewise, `channel_secret` passed to `mesh_derive_ifac_key()` should be a high-entropy
 *   >=128-bit pre-shared channel key rather than a human-guessable name.
 */
void mesh_endpoint_init(mesh_endpoint_t *ep, uint16_t local_id,
                        const uint8_t ifac_key[MESH_IFAC_KEY_BYTES]);
bool mesh_endpoint_pair_zero_trust(mesh_endpoint_t *ep,
                                   const uint8_t local_x25519_priv[32],
                                   const mesh_passport_t *peer_passport,
                                   const uint8_t hub_ca_pub[32],
                                   const uint8_t session_salt[MESH_SESSION_SALT_BYTES]);
void mesh_endpoint_reset_rx(mesh_endpoint_t *ep);
void mesh_endpoint_zeroize(mesh_endpoint_t *ep);

bool mesh_endpoint_load_message(mesh_endpoint_t *ep, uint16_t msg_id,
                                const uint8_t *payload, size_t payload_len,
                                size_t max_frag_payload);
size_t mesh_endpoint_send_pending(mesh_endpoint_t *ep, uint8_t initial_ttl,
                                  const radio_hal_t *hal);
bool mesh_endpoint_on_rx(mesh_endpoint_t *ep, const uint8_t *pkt, size_t len,
                         uint8_t ack_ttl, const radio_hal_t *hal);
bool mesh_endpoint_extract_message(mesh_endpoint_t *ep,
                                   uint8_t *out_buf, size_t max_len,
                                   size_t *out_len);

#ifdef __cplusplus
}
#endif

#endif /* MESH_CRYPTO_H */
