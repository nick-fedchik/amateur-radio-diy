/*
 * SPDX-License-Identifier: MIT
 *
 * Store-and-Forward Zero-Trust Protocol, Anti-Replay Window, Hub-CA Passports,
 * Blind Repeater, and Selective-ARQ Endpoint State Machine (#7).
 */

#include "mesh_crypto.h"

#include <string.h>

static inline uint16_t u16_load_le(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline void u16_store_le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline uint64_t u64_load_le(const uint8_t *p) {
    uint64_t v = 0ULL;
    for (unsigned int i = 0; i < 8u; ++i) {
        v |= ((uint64_t)p[i] << (8u * i));
    }
    return v;
}

static inline void u64_store_le(uint8_t *p, uint64_t v) {
    for (unsigned int i = 0; i < 8u; ++i) {
        p[i] = (uint8_t)(v >> (8u * i));
    }
}

static bool ct_eq6(const uint8_t a[6], const uint8_t b[6]) {
    uint32_t d = 0u;
    for (size_t i = 0; i < 6u; ++i) {
        d |= (uint32_t)(a[i] ^ b[i]);
    }
    return d == 0u;
}

/* =========================================================================
 * 1. Two-Phase 64-Bit Anti-Replay Sliding Window
 * ========================================================================= */

void mesh_replay_init(mesh_replay_window_t *win) {
    if (!win) {
        return;
    }
    win->max_seq     = 0ULL;
    win->bitmap      = 0ULL;
    win->initialized = false;
}

bool mesh_replay_can_accept(const mesh_replay_window_t *win, uint64_t seq) {
    if (!win || seq == 0ULL) {
        return false;
    }
    if (!win->initialized || seq > win->max_seq) {
        return true;
    }
    uint64_t age = win->max_seq - seq;
    if (age >= 64ULL) {
        return false;
    }
    return ((win->bitmap >> age) & 1ULL) == 0ULL;
}

void mesh_replay_commit(mesh_replay_window_t *win, uint64_t seq) {
    if (!win || seq == 0ULL) {
        return;
    }
    if (!win->initialized) {
        win->max_seq     = seq;
        win->bitmap      = 1ULL;
        win->initialized = true;
        return;
    }
    if (seq > win->max_seq) {
        uint64_t shift = seq - win->max_seq;
        win->bitmap = (shift >= 64ULL) ? 1ULL : ((win->bitmap << shift) | 1ULL);
        win->max_seq = seq;
    } else {
        uint64_t age = win->max_seq - seq;
        if (age < 64ULL) {
            win->bitmap |= (1ULL << age);
        }
    }
}

/* =========================================================================
 * 2. Hub-CA Node Passports & Zero-Trust Key Derivation
 * ========================================================================= */

static void build_passport_tbs(uint8_t tbs[74], uint16_t node_id,
                               const uint8_t ed_pub[32], const uint8_t x_pub[32]) {
    static const uint8_t k_domain[8] = { 'R', 'C', 'P', '5', '-', 'C', 'R', 'T' };
    memcpy(tbs, k_domain, 8u);
    u16_store_le(tbs + 8u, node_id);
    memcpy(tbs + 10u, ed_pub, 32u);
    memcpy(tbs + 42u, x_pub, 32u);
}

void mesh_hub_issue_passport(mesh_passport_t *cert,
                             uint16_t node_id,
                             const uint8_t node_ed_pub[32],
                             const uint8_t node_x_pub[32],
                             const uint8_t ca_seed[32],
                             const uint8_t ca_pub[32]) {
    if (!cert || !node_ed_pub || !node_x_pub || !ca_seed || !ca_pub || node_id == 0u) {
        return;
    }
    uint8_t tbs[74];
    cert->node_id = node_id;
    memcpy(cert->ed25519_pub, node_ed_pub, 32u);
    memcpy(cert->x25519_pub, node_x_pub, 32u);
    build_passport_tbs(tbs, node_id, node_ed_pub, node_x_pub);
    mesh_ed25519_sign(cert->ca_sig, tbs, sizeof(tbs), ca_seed, ca_pub);
}

bool mesh_verify_passport(const mesh_passport_t *cert, const uint8_t ca_pub[32]) {
    if (!cert || !ca_pub || cert->node_id == 0u) {
        return false;
    }
    uint8_t tbs[74];
    build_passport_tbs(tbs, cert->node_id, cert->ed25519_pub, cert->x25519_pub);
    return mesh_ed25519_verify(cert->ca_sig, tbs, sizeof(tbs), ca_pub);
}

void mesh_derive_ifac_key(const char *channel_secret, uint8_t out_ifac_key[MESH_IFAC_KEY_BYTES]) {
    static const uint8_t k_dom[9] = { 'R', 'C', 'P', '5', '-', 'I', 'F', 'A', 'C' };
    uint8_t buf[137];
    uint8_t digest[64];
    size_t n = channel_secret ? strlen(channel_secret) : 0u;
    if (n > 128u) {
        n = 128u;
    }
    memcpy(buf, k_dom, sizeof(k_dom));
    if (n > 0u) {
        memcpy(buf + sizeof(k_dom), channel_secret, n);
    }
    mesh_sha512(buf, sizeof(k_dom) + n, digest);
    memcpy(out_ifac_key, digest, MESH_IFAC_KEY_BYTES);
    mesh_crypto_zeroize(buf, sizeof(buf));
    mesh_crypto_zeroize(digest, sizeof(digest));
}

/* Keyed RFC 2104 HMAC-SHA-512 truncated to 48 bits over AAD[0..9] || Nonce[12] || Ciphertext[L] */
static void compute_packet_ifac(const uint8_t ifac_key[MESH_IFAC_KEY_BYTES],
                                const uint8_t aad_hdr10[10],
                                const uint8_t nonce[MESH_NONCE_BYTES],
                                const uint8_t *cipher,
                                size_t cipher_len,
                                uint8_t out_ifac[MESH_IFAC_BYTES]) {
    uint8_t inner[128u + 10u + MESH_NONCE_BYTES + MESH_MAX_FRAG_PAYLOAD];
    uint8_t outer[128u + 64u];
    uint8_t inner_hash[64];
    uint8_t outer_hash[64];

    for (size_t i = 0; i < 128u; ++i) {
        uint8_t kb = (i < MESH_IFAC_KEY_BYTES) ? ifac_key[i] : 0u;
        inner[i] = (uint8_t)(kb ^ 0x36u);
        outer[i] = (uint8_t)(kb ^ 0x5Cu);
    }
    memcpy(inner + 128u, aad_hdr10, 10u);
    memcpy(inner + 138u, nonce, MESH_NONCE_BYTES);
    if (cipher_len > 0u && cipher) {
        memcpy(inner + 150u, cipher, cipher_len);
    }
    mesh_sha512(inner, 150u + cipher_len, inner_hash);
    memcpy(outer + 128u, inner_hash, 64u);
    mesh_sha512(outer, sizeof(outer), outer_hash);
    memcpy(out_ifac, outer_hash, MESH_IFAC_BYTES);

    mesh_crypto_zeroize(inner, sizeof(inner));
    mesh_crypto_zeroize(outer, sizeof(outer));
    mesh_crypto_zeroize(inner_hash, sizeof(inner_hash));
    mesh_crypto_zeroize(outer_hash, sizeof(outer_hash));
}

static void derive_directional_key(uint8_t out_key[32],
                                   const uint8_t shared_secret[32],
                                   const uint8_t session_salt[MESH_SESSION_SALT_BYTES],
                                   uint16_t sender_id, uint16_t receiver_id) {
    uint8_t kdf_in[60];
    uint8_t digest[64];
    static const uint8_t k_label[8] = { 'R', 'C', 'P', '5', '-', 'K', 'D', 'F' };
    memcpy(kdf_in, k_label, 8u);
    memcpy(kdf_in + 8u, shared_secret, 32u);
    memcpy(kdf_in + 40u, session_salt, MESH_SESSION_SALT_BYTES);
    u16_store_le(kdf_in + 56u, sender_id);
    u16_store_le(kdf_in + 58u, receiver_id);
    mesh_sha512(kdf_in, sizeof(kdf_in), digest);
    memcpy(out_key, digest, 32u);
    mesh_crypto_zeroize(kdf_in, sizeof(kdf_in));
    mesh_crypto_zeroize(digest, sizeof(digest));
}

/* =========================================================================
 * 3. Blind Store-and-Forward Repeater
 * ========================================================================= */

/* Digest over immutable authenticated body (AAD + Nonce + Ciphertext + Tag) */
static uint64_t compute_frame_dedup_hash(const uint8_t *auth_body, size_t auth_len) {
    uint8_t h[64];
    mesh_sha512(auth_body, auth_len, h);
    uint64_t id = u64_load_le(h);
    return id;
}

void mesh_repeater_init(mesh_repeater_t *rep, uint16_t repeater_id,
                        const uint8_t ifac_key[MESH_IFAC_KEY_BYTES]) {
    if (!rep || !ifac_key) {
        return;
    }
    memset(rep, 0, sizeof(*rep));
    rep->repeater_id = repeater_id;
    memcpy(rep->ifac_key, ifac_key, MESH_IFAC_KEY_BYTES);
}

bool mesh_repeater_on_rx(mesh_repeater_t *rep, const uint8_t *pkt, size_t len) {
    if (!rep || !pkt) {
        return false;
    }
    if (len < MESH_ENVELOPE_BYTES || len > MESH_MAX_PHY_BYTES) {
        rep->stat_dropped_malformed++;
        return false;
    }
    uint8_t ttl = pkt[0];
    if (ttl == 0u) {
        rep->stat_dropped_ttl++;
        return false;
    }
    const uint8_t *aad = pkt + MESH_HOP_HDR_BYTES;
    if (aad[0] != MESH_PROTO_MAGIC) {
        rep->stat_dropped_malformed++;
        return false;
    }
    const uint8_t *nonce  = aad + MESH_AAD_BYTES;
    size_t cipher_len     = len - MESH_ENVELOPE_BYTES;
    const uint8_t *cipher = nonce + MESH_NONCE_BYTES;

    uint8_t calc_ifac[MESH_IFAC_BYTES];
    compute_packet_ifac(rep->ifac_key, aad, nonce, cipher, cipher_len, calc_ifac);
    bool ifac_ok = ct_eq6(aad + 10u, calc_ifac);
    mesh_crypto_zeroize(calc_ifac, sizeof(calc_ifac));
    if (!ifac_ok) {
        rep->stat_dropped_ifac++;
        return false;
    }

    uint64_t digest = compute_frame_dedup_hash(aad, len - MESH_HOP_HDR_BYTES);
    bool updated_existing = false;
    for (size_t i = 0; i < MESH_DEDUP_CACHE_CAP; ++i) {
        if (rep->dedup_valid[i] && rep->dedup_ring[i] == digest) {
            if (ttl <= rep->dedup_best_ttl[i]) {
                rep->stat_dropped_dup++;
                return false;
            }
            /* Higher-TTL copy arrived over a shorter route; upgrade stored TTL */
            rep->dedup_best_ttl[i] = ttl;
            updated_existing = true;
            break;
        }
    }

    if (!updated_existing) {
        rep->dedup_ring[rep->dedup_pos]     = digest;
        rep->dedup_best_ttl[rep->dedup_pos] = ttl;
        rep->dedup_valid[rep->dedup_pos]    = true;
        rep->dedup_pos = (rep->dedup_pos + 1u) % MESH_DEDUP_CACHE_CAP;
    }

    if (rep->q_count >= MESH_REPEATER_QUEUE_CAP) {
        /* Evict oldest untransmitted slot on congestion and clear its dedup entry
         * so an ARQ retransmission of that dropped frame can still traverse the repeater */
        uint64_t evicted_hash = rep->queue[rep->q_head].dedup_hash;
        for (size_t i = 0; i < MESH_DEDUP_CACHE_CAP; ++i) {
            if (rep->dedup_valid[i] && rep->dedup_ring[i] == evicted_hash) {
                rep->dedup_valid[i] = false;
            }
        }
        rep->q_head = (rep->q_head + 1u) % MESH_REPEATER_QUEUE_CAP;
        rep->q_count--;
        rep->stat_evicted_queue++;
    }

    size_t slot_idx = (rep->q_head + rep->q_count) % MESH_REPEATER_QUEUE_CAP;
    rep->queue[slot_idx].len        = (uint8_t)len;
    rep->queue[slot_idx].dedup_hash = digest;
    memcpy(rep->queue[slot_idx].bytes, pkt, len);
    rep->queue[slot_idx].bytes[0] = (uint8_t)(ttl - 1u); /* Decrement outer hop TTL */
    rep->q_count++;
    rep->stat_accepted++;
    return true;
}

size_t mesh_repeater_flush_tx(mesh_repeater_t *rep, const radio_hal_t *hal) {
    if (!rep || !hal || !hal->tx_frame) {
        return 0u;
    }
    size_t sent = 0u;
    while (rep->q_count > 0u) {
        const mesh_phy_slot_t *slot = &rep->queue[rep->q_head];
        if (!hal->tx_frame(hal->ctx, rep->repeater_id, slot->bytes, slot->len)) {
            break;
        }
        rep->q_head = (rep->q_head + 1u) % MESH_REPEATER_QUEUE_CAP;
        rep->q_count--;
        rep->stat_forwarded++;
        sent++;
    }
    return sent;
}

/* =========================================================================
 * 4. Endpoint Node (Zero-Trust Handshake + Store-and-Forward Selective ARQ)
 * ========================================================================= */

void mesh_endpoint_init(mesh_endpoint_t *ep, uint16_t local_id,
                        const uint8_t ifac_key[MESH_IFAC_KEY_BYTES]) {
    if (!ep || !ifac_key) {
        return;
    }
    memset(ep, 0, sizeof(*ep));
    ep->local_id    = local_id;
    ep->next_tx_seq = 1ULL;
    memcpy(ep->ifac_key, ifac_key, MESH_IFAC_KEY_BYTES);
    mesh_replay_init(&ep->rx_replay);
}

bool mesh_endpoint_pair_zero_trust(mesh_endpoint_t *ep,
                                   const uint8_t local_x25519_priv[32],
                                   const mesh_passport_t *peer_passport,
                                   const uint8_t hub_ca_pub[32],
                                   const uint8_t session_salt[MESH_SESSION_SALT_BYTES]) {
    if (!ep || !local_x25519_priv || !peer_passport || !hub_ca_pub || !session_salt) {
        return false;
    }
    if (!mesh_verify_passport(peer_passport, hub_ca_pub)) {
        return false;
    }
    if (peer_passport->node_id == ep->local_id) {
        return false;
    }

    uint8_t shared[32];
    mesh_x25519_scalarmult(shared, local_x25519_priv, peer_passport->x25519_pub);

    /* Reject low-order all-zero X25519 shared secret (RFC 7748 section 6.1) in constant time */
    uint32_t nz = 0u;
    for (size_t i = 0; i < 32u; ++i) {
        nz |= (uint32_t)shared[i];
    }
    if (nz == 0u) {
        mesh_crypto_zeroize(shared, sizeof(shared));
        return false;
    }

    /* Fold session_salt (e.g. mutual handshake nonces or persistent NVS boot epoch)
     * into KDF AND keep next_tx_seq strictly monotonic across re-pairings to prevent
     * ChaCha20-Poly1305 (key, nonce) reuse */
    ep->peer_id = peer_passport->node_id;
    derive_directional_key(ep->tx_key, shared, session_salt, ep->local_id, ep->peer_id);
    derive_directional_key(ep->rx_key, shared, session_salt, ep->peer_id, ep->local_id);
    if (ep->next_tx_seq == 0ULL) {
        ep->next_tx_seq = 1ULL;
    }
    mesh_replay_init(&ep->rx_replay);
    ep->tx_active         = false;
    ep->rx_active         = false;
    ep->rx_complete       = false;
    ep->has_completed_msg = false;
    ep->paired            = true;

    mesh_crypto_zeroize(shared, sizeof(shared));
    return true;
}

void mesh_endpoint_reset_rx(mesh_endpoint_t *ep) {
    if (!ep) {
        return;
    }
    mesh_crypto_zeroize(ep->rx_frags, sizeof(ep->rx_frags));
    mesh_crypto_zeroize(ep->rx_frag_lens, sizeof(ep->rx_frag_lens));
    ep->rx_got_mask = 0u;
    ep->rx_frag_cnt = 0u;
    ep->rx_active   = false;
    ep->rx_complete = false;
}

void mesh_endpoint_zeroize(mesh_endpoint_t *ep) {
    if (!ep) {
        return;
    }
    mesh_crypto_zeroize(ep->ifac_key, sizeof(ep->ifac_key));
    mesh_crypto_zeroize(ep->tx_key, sizeof(ep->tx_key));
    mesh_crypto_zeroize(ep->rx_key, sizeof(ep->rx_key));
    mesh_crypto_zeroize(ep->tx_frags, sizeof(ep->tx_frags));
    mesh_crypto_zeroize(ep->rx_frags, sizeof(ep->rx_frags));
    mesh_crypto_zeroize(ep->tx_frag_lens, sizeof(ep->tx_frag_lens));
    mesh_crypto_zeroize(ep->rx_frag_lens, sizeof(ep->rx_frag_lens));
    ep->tx_acked_mask     = 0u;
    ep->rx_got_mask       = 0u;
    ep->tx_frag_cnt       = 0u;
    ep->rx_frag_cnt       = 0u;
    ep->paired            = false;
    ep->tx_active         = false;
    ep->rx_active         = false;
    ep->rx_complete       = false;
    ep->has_completed_msg = false;
}

static size_t seal_wire_frame(mesh_endpoint_t *ep,
                              uint8_t hop_ttl,
                              uint8_t pkt_type,
                              uint16_t msg_id,
                              uint8_t frag_idx,
                              uint8_t frag_cnt,
                              const uint8_t *plain,
                              size_t plain_len,
                              uint8_t out_wire[MESH_MAX_PHY_BYTES]) {
    if (!ep->paired || plain_len > MESH_MAX_FRAG_PAYLOAD || ep->next_tx_seq == 0ULL) {
        return 0u;
    }
    out_wire[0] = hop_ttl;

    /* 16-byte AAD: [0..9] header fields, [10..15] keyed per-packet IFAC MAC */
    uint8_t *aad = out_wire + MESH_HOP_HDR_BYTES;
    aad[0] = MESH_PROTO_MAGIC;
    aad[1] = pkt_type;
    u16_store_le(aad + 2u, ep->local_id);
    u16_store_le(aad + 4u, ep->peer_id);
    u16_store_le(aad + 6u, msg_id);
    aad[8] = frag_idx;
    aad[9] = frag_cnt;

    /* 12-byte Nonce: src_id[2] || dst_id[2] || seq[8] */
    uint8_t *nonce = aad + MESH_AAD_BYTES;
    u16_store_le(nonce + 0u, ep->local_id);
    u16_store_le(nonce + 2u, ep->peer_id);
    uint64_t seq = ep->next_tx_seq++;
    u64_store_le(nonce + 4u, seq);

    uint8_t *cipher = nonce + MESH_NONCE_BYTES;
    uint8_t *tag    = cipher + plain_len;

    /* Encrypt ciphertext preview so keyed IFAC MAC covers AAD[0..9] || Nonce || Ciphertext */
    if (plain_len > 0u) {
        mesh_chacha20_xor(ep->tx_key, 1u, nonce, plain, cipher, plain_len);
    }
    compute_packet_ifac(ep->ifac_key, aad, nonce, cipher, plain_len, aad + 10u);

    /* Seal end-to-end ChaCha20-Poly1305 over full AAD[0..15] (including IFAC) and Ciphertext */
    mesh_aead_seal(ep->tx_key, nonce, aad, MESH_AAD_BYTES, plain, plain_len, cipher, tag);
    return MESH_ENVELOPE_BYTES + plain_len;
}

bool mesh_endpoint_load_message(mesh_endpoint_t *ep, uint16_t msg_id,
                                const uint8_t *payload, size_t payload_len,
                                size_t max_frag_payload) {
    if (!ep || !ep->paired || !payload || payload_len == 0u) {
        return false;
    }
    if (max_frag_payload == 0u || max_frag_payload > MESH_MAX_FRAG_PAYLOAD) {
        max_frag_payload = MESH_MAX_FRAG_PAYLOAD;
    }
    size_t cnt = (payload_len + max_frag_payload - 1u) / max_frag_payload;
    if (cnt > MESH_MAX_FRAGMENTS) {
        return false;
    }
    ep->tx_msg_id     = msg_id;
    ep->tx_frag_cnt   = (uint8_t)cnt;
    ep->tx_acked_mask = 0u;
    for (size_t i = 0; i < cnt; ++i) {
        size_t off = i * max_frag_payload;
        size_t chunk = payload_len - off;
        if (chunk > max_frag_payload) {
            chunk = max_frag_payload;
        }
        memcpy(ep->tx_frags[i], payload + off, chunk);
        ep->tx_frag_lens[i] = (uint8_t)chunk;
    }
    ep->tx_active = true;
    return true;
}

size_t mesh_endpoint_send_pending(mesh_endpoint_t *ep, uint8_t initial_ttl,
                                  const radio_hal_t *hal) {
    if (!ep || !ep->paired || !ep->tx_active || !hal || !hal->tx_frame || initial_ttl == 0u) {
        return 0u;
    }
    size_t sent = 0u;
    for (uint8_t i = 0; i < ep->tx_frag_cnt; ++i) {
        if ((ep->tx_acked_mask & (uint16_t)(1u << i)) != 0u) {
            continue;
        }
        uint8_t wire[MESH_MAX_PHY_BYTES];
        size_t wlen = seal_wire_frame(ep, initial_ttl, MESH_PKT_DATA,
                                      ep->tx_msg_id, i, ep->tx_frag_cnt,
                                      ep->tx_frags[i], ep->tx_frag_lens[i], wire);
        if (wlen == 0u || wlen > MESH_MAX_PHY_BYTES) {
            break;
        }
        if (!hal->tx_frame(hal->ctx, ep->local_id, wire, wlen)) {
            break;
        }
        sent++;
    }
    return sent;
}

bool mesh_endpoint_on_rx(mesh_endpoint_t *ep, const uint8_t *pkt, size_t len,
                         uint8_t ack_ttl, const radio_hal_t *hal) {
    if (!ep || !ep->paired || !pkt) {
        return false;
    }
    if (len < MESH_ENVELOPE_BYTES || len > MESH_MAX_PHY_BYTES) {
        ep->stat_rejected_malformed++;
        return false;
    }

    const uint8_t *aad = pkt + MESH_HOP_HDR_BYTES;
    if (aad[0] != MESH_PROTO_MAGIC) {
        ep->stat_rejected_malformed++;
        return false;
    }

    const uint8_t *nonce  = aad + MESH_AAD_BYTES;
    size_t cipher_len     = len - MESH_ENVELOPE_BYTES;
    const uint8_t *cipher = nonce + MESH_NONCE_BYTES;

    uint8_t calc_ifac[MESH_IFAC_BYTES];
    compute_packet_ifac(ep->ifac_key, aad, nonce, cipher, cipher_len, calc_ifac);
    bool ifac_ok = ct_eq6(aad + 10u, calc_ifac);
    mesh_crypto_zeroize(calc_ifac, sizeof(calc_ifac));
    if (!ifac_ok) {
        ep->stat_rejected_ifac++;
        return false;
    }

    uint8_t  pkt_type = aad[1];
    uint16_t src_id   = u16_load_le(aad + 2u);
    uint16_t dst_id   = u16_load_le(aad + 4u);
    uint16_t msg_id   = u16_load_le(aad + 6u);
    uint8_t  frag_idx = aad[8];
    uint8_t  frag_cnt = aad[9];

    /* Ignore frames addressed to other nodes on the broadcast air interface */
    if (dst_id != ep->local_id) {
        return false;
    }
    if (src_id != ep->peer_id) {
        ep->stat_rejected_auth++;
        return false;
    }

    if (u16_load_le(nonce + 0u) != src_id || u16_load_le(nonce + 2u) != dst_id) {
        ep->stat_rejected_auth++;
        return false;
    }
    uint64_t seq = u64_load_le(nonce + 4u);

    /* Phase 1: Anti-replay pre-check BEFORE mutating window state */
    if (!mesh_replay_can_accept(&ep->rx_replay, seq)) {
        ep->stat_rejected_replay++;
        return false;
    }

    const uint8_t *tag = cipher + cipher_len;
    uint8_t plain[MESH_MAX_FRAG_PAYLOAD];

    /* Phase 2: Constant-time Poly1305 verification before decryption or replay commit */
    if (!mesh_aead_open(ep->rx_key, nonce, aad, MESH_AAD_BYTES,
                        cipher, cipher_len, tag, plain)) {
        ep->stat_rejected_auth++;
        return false;
    }

    /* Phase 3: Commit sequence number to anti-replay bitmap only after authentic tag */
    mesh_replay_commit(&ep->rx_replay, seq);
    ep->stat_rx_valid++;

    if (pkt_type == MESH_PKT_DATA) {
        if (frag_cnt == 0u || frag_cnt > MESH_MAX_FRAGMENTS ||
            frag_idx >= frag_cnt || cipher_len == 0u) {
            mesh_crypto_zeroize(plain, sizeof(plain));
            ep->stat_rejected_malformed++;
            return false;
        }

        /* If sender retransmitted a fragment of an already-extracted message (because our
         * final ACK was lost on RF), re-ACK it without clobbering any newer RX message! */
        if (ep->has_completed_msg && msg_id == ep->last_completed_msg_id) {
            if (hal && hal->tx_frame && ack_ttl > 0u) {
                uint16_t done_mask = (uint16_t)((ep->last_completed_frag_cnt == 16u)
                                     ? 0xFFFFu : ((1u << ep->last_completed_frag_cnt) - 1u));
                uint8_t ack_payload[2];
                uint8_t ack_wire[MESH_MAX_PHY_BYTES];
                u16_store_le(ack_payload, done_mask);
                size_t awlen = seal_wire_frame(ep, ack_ttl, MESH_PKT_ACK,
                                               msg_id, 0u, ep->last_completed_frag_cnt,
                                               ack_payload, sizeof(ack_payload), ack_wire);
                if (awlen > 0u) {
                    (void)hal->tx_frame(hal->ctx, ep->local_id, ack_wire, awlen);
                }
            }
            mesh_crypto_zeroize(plain, sizeof(plain));
            return true;
        }

        if (!ep->rx_active) {
            mesh_crypto_zeroize(ep->rx_frags, sizeof(ep->rx_frags));
            mesh_crypto_zeroize(ep->rx_frag_lens, sizeof(ep->rx_frag_lens));
            ep->rx_msg_id   = msg_id;
            ep->rx_frag_cnt = frag_cnt;
            ep->rx_got_mask = 0u;
            ep->rx_complete = false;
            ep->rx_active   = true;
        } else if (ep->rx_msg_id != msg_id) {
            /* Only advance to a newer modular msg_id; ignore stale older msg_ids */
            uint16_t delta = (uint16_t)(msg_id - ep->rx_msg_id);
            if (delta == 0u || delta >= 0x8000u) {
                mesh_crypto_zeroize(plain, sizeof(plain));
                return true;
            }
            mesh_crypto_zeroize(ep->rx_frags, sizeof(ep->rx_frags));
            mesh_crypto_zeroize(ep->rx_frag_lens, sizeof(ep->rx_frag_lens));
            ep->rx_msg_id   = msg_id;
            ep->rx_frag_cnt = frag_cnt;
            ep->rx_got_mask = 0u;
            ep->rx_complete = false;
        } else if (ep->rx_frag_cnt != frag_cnt) {
            mesh_crypto_zeroize(plain, sizeof(plain));
            ep->stat_rejected_malformed++;
            return false;
        }

        if ((ep->rx_got_mask & (uint16_t)(1u << frag_idx)) == 0u) {
            memcpy(ep->rx_frags[frag_idx], plain, cipher_len);
            ep->rx_frag_lens[frag_idx] = (uint8_t)cipher_len;
            ep->rx_got_mask |= (uint16_t)(1u << frag_idx);
        }
        uint16_t full_mask = (uint16_t)((frag_cnt == 16u) ? 0xFFFFu : ((1u << frag_cnt) - 1u));
        if (ep->rx_got_mask == full_mask) {
            ep->rx_complete = true;
        }

        /* Emit authenticated selective-ACK bitmap back to sender if HAL provided */
        if (hal && hal->tx_frame && ack_ttl > 0u) {
            uint8_t ack_payload[2];
            uint8_t ack_wire[MESH_MAX_PHY_BYTES];
            u16_store_le(ack_payload, ep->rx_got_mask);
            size_t awlen = seal_wire_frame(ep, ack_ttl, MESH_PKT_ACK,
                                           msg_id, 0u, frag_cnt,
                                           ack_payload, sizeof(ack_payload), ack_wire);
            if (awlen > 0u) {
                (void)hal->tx_frame(hal->ctx, ep->local_id, ack_wire, awlen);
            }
        }
    } else if (pkt_type == MESH_PKT_ACK) {
        if (cipher_len != 2u || !ep->tx_active || msg_id != ep->tx_msg_id) {
            mesh_crypto_zeroize(plain, sizeof(plain));
            return true;
        }
        uint16_t mask = u16_load_le(plain);
        ep->tx_acked_mask |= mask;
        uint16_t full_mask = (uint16_t)((ep->tx_frag_cnt == 16u) ? 0xFFFFu : ((1u << ep->tx_frag_cnt) - 1u));
        if ((ep->tx_acked_mask & full_mask) == full_mask) {
            ep->tx_active = false;
        }
    } else {
        mesh_crypto_zeroize(plain, sizeof(plain));
        ep->stat_rejected_malformed++;
        return false;
    }

    mesh_crypto_zeroize(plain, sizeof(plain));
    return true;
}

bool mesh_endpoint_extract_message(mesh_endpoint_t *ep,
                                   uint8_t *out_buf, size_t max_len,
                                   size_t *out_len) {
    if (!ep || !ep->rx_complete || !out_buf || !out_len) {
        return false;
    }
    size_t total = 0u;
    for (uint8_t i = 0; i < ep->rx_frag_cnt; ++i) {
        total += ep->rx_frag_lens[i];
    }
    if (total > max_len) {
        return false;
    }
    size_t off = 0u;
    for (uint8_t i = 0; i < ep->rx_frag_cnt; ++i) {
        memcpy(out_buf + off, ep->rx_frags[i], ep->rx_frag_lens[i]);
        off += ep->rx_frag_lens[i];
    }
    *out_len = total;

    /* Record completed msg_id for late-ACK handling, then clear & zeroize RX state */
    ep->last_completed_msg_id   = ep->rx_msg_id;
    ep->last_completed_frag_cnt = ep->rx_frag_cnt;
    ep->has_completed_msg       = true;
    mesh_crypto_zeroize(ep->rx_frags, sizeof(ep->rx_frags));
    mesh_crypto_zeroize(ep->rx_frag_lens, sizeof(ep->rx_frag_lens));
    ep->rx_got_mask = 0u;
    ep->rx_frag_cnt = 0u;
    ep->rx_active   = false;
    ep->rx_complete = false;
    return true;
}
