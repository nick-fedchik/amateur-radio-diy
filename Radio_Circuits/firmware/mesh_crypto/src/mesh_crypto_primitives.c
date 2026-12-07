/*
 * SPDX-License-Identifier: MIT
 *
 * Portable Constant-Time C11 Cryptographic Primitives for Zero-Trust LoRa Mesh:
 *   - SHA-512 (FIPS 180-4 / RFC 6234)
 *   - IETF ChaCha20-Poly1305 AEAD (RFC 8439: 32B key, 12B nonce, 16B tag)
 *   - X25519 Elliptic-Curve Diffie-Hellman (RFC 7748)
 *   - Ed25519 Pure Digital Signatures over SHA-512 (RFC 8032)
 *
 * Zero heap allocations; 100% UB-clean under -fsanitize=address,undefined.
 */

#include "mesh_crypto.h"

#include <string.h>

static inline uint32_t rotl32(uint32_t x, unsigned int n) {
    return (x << n) | (x >> (32u - n));
}

static inline uint64_t rotr64(uint64_t x, unsigned int n) {
    return (x >> n) | (x << (64u - n));
}

static inline uint32_t load32_le(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static inline void store32_le(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v);
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static inline void store64_le(uint8_t *p, uint64_t v) {
    for (unsigned int i = 0; i < 8u; ++i) {
        p[i] = (uint8_t)(v >> (8u * i));
    }
}

static inline uint64_t load64_be(const uint8_t *p) {
    uint64_t v = 0;
    for (unsigned int i = 0; i < 8u; ++i) {
        v = (v << 8) | (uint64_t)p[i];
    }
    return v;
}

static inline void store64_be(uint8_t *p, uint64_t v) {
    for (unsigned int i = 0; i < 8u; ++i) {
        p[7u - i] = (uint8_t)(v >> (8u * i));
    }
}

void mesh_crypto_zeroize(void *buf, size_t len) {
    if (!buf) {
        return;
    }
    volatile uint8_t *p = (volatile uint8_t *)buf;
    while (len--) {
        *p++ = 0u;
    }
#if defined(__GNUC__) || defined(__clang__)
    __asm__ __volatile__("" : : "r"(buf) : "memory");
#endif
}

int mesh_crypto_verify16(const uint8_t a[16], const uint8_t b[16]) {
    uint32_t diff = 0u;
    for (size_t i = 0; i < 16u; ++i) {
        diff |= (uint32_t)(a[i] ^ b[i]);
    }
    return (int)((1u & ((diff - 1u) >> 8)) - 1u);
}

static int verify32(const uint8_t a[32], const uint8_t b[32]) {
    uint32_t diff = 0u;
    for (size_t i = 0; i < 32u; ++i) {
        diff |= (uint32_t)(a[i] ^ b[i]);
    }
    return (int)((1u & ((diff - 1u) >> 8)) - 1u);
}

/* =========================================================================
 * 1. SHA-512 (FIPS 180-4)
 * ========================================================================= */

static const uint64_t k_sha512_k[80] = {
    0x428a2f98d728ae22ULL, 0x7137449123ef65cdULL, 0xb5c0fbcfec4d3b2fULL, 0xe9b5dba58189dbbcULL,
    0x3956c25bf348b538ULL, 0x59f111f1b605d019ULL, 0x923f82a4af194f9bULL, 0xab1c5ed5da6d8118ULL,
    0xd807aa98a3030242ULL, 0x12835b0145706fbeULL, 0x243185be4ee4b28cULL, 0x550c7dc3d5ffb4e2ULL,
    0x72be5d74f27b896fULL, 0x80deb1fe3b1696b1ULL, 0x9bdc06a725c71235ULL, 0xc19bf174cf692694ULL,
    0xe49b69c19ef14ad2ULL, 0xefbe4786384f25e3ULL, 0x0fc19dc68b8cd5b5ULL, 0x240ca1cc77ac9c65ULL,
    0x2de92c6f592b0275ULL, 0x4a7484aa6ea6e483ULL, 0x5cb0a9dcbd41fbd4ULL, 0x76f988da831153b5ULL,
    0x983e5152ee66dfabULL, 0xa831c66d2db43210ULL, 0xb00327c898fb213fULL, 0xbf597fc7beef0ee4ULL,
    0xc6e00bf33da88fc2ULL, 0xd5a79147930aa725ULL, 0x06ca6351e003826fULL, 0x142929670a0e6e70ULL,
    0x27b70a8546d22ffcULL, 0x2e1b21385c26c926ULL, 0x4d2c6dfc5ac42aedULL, 0x53380d139d95b3dfULL,
    0x650a73548baf63deULL, 0x766a0abb3c77b2a8ULL, 0x81c2c92e47edaee6ULL, 0x92722c851482353bULL,
    0xa2bfe8a14cf10364ULL, 0xa81a664bbc423001ULL, 0xc24b8b70d0f89791ULL, 0xc76c51a30654be30ULL,
    0xd192e819d6ef5218ULL, 0xd69906245565a910ULL, 0xf40e35855771202aULL, 0x106aa07032bbd1b8ULL,
    0x19a4c116b8d2d0c8ULL, 0x1e376c085141ab53ULL, 0x2748774cdf8eeb99ULL, 0x34b0bcb5e19b48a8ULL,
    0x391c0cb3c5c95a63ULL, 0x4ed8aa4ae3418acbULL, 0x5b9cca4f7763e373ULL, 0x682e6ff3d6b2b8a3ULL,
    0x748f82ee5defb2fcULL, 0x78a5636f43172f60ULL, 0x84c87814a1f0ab72ULL, 0x8cc702081a6439ecULL,
    0x90befffa23631e28ULL, 0xa4506cebde82bde9ULL, 0xbef9a3f7b2c67915ULL, 0xc67178f2e372532bULL,
    0xca273eceea26619cULL, 0xd186b8c721c0c207ULL, 0xeada7dd6cde0eb1eULL, 0xf57d4f7fee6ed178ULL,
    0x06f067aa72176fbaULL, 0x0a637dc5a2c898a6ULL, 0x113f9804bef90daeULL, 0x1b710b35131c471bULL,
    0x28db77f523047d84ULL, 0x32caab7b40c72493ULL, 0x3c9ebe0a15c9bebcULL, 0x431d67c49c100d4cULL,
    0x4cc5d4becb3e42b6ULL, 0x597f299cfc657e2aULL, 0x5fcb6fab3ad6faecULL, 0x6c44198c4a475817ULL
};

static void sha512_compress(uint64_t st[8], const uint8_t block[128]) {
    uint64_t w[80];
    for (unsigned int i = 0; i < 16u; ++i) {
        w[i] = load64_be(block + 8u * i);
    }
    for (unsigned int i = 16u; i < 80u; ++i) {
        uint64_t s0 = rotr64(w[i - 15u], 1u) ^ rotr64(w[i - 15u], 8u) ^ (w[i - 15u] >> 7u);
        uint64_t s1 = rotr64(w[i -  2u], 19u) ^ rotr64(w[i -  2u], 61u) ^ (w[i -  2u] >> 6u);
        w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
    }

    uint64_t a = st[0], b = st[1], c = st[2], d = st[3];
    uint64_t e = st[4], f = st[5], g = st[6], h = st[7];

    for (unsigned int i = 0; i < 80u; ++i) {
        uint64_t S1 = rotr64(e, 14u) ^ rotr64(e, 18u) ^ rotr64(e, 41u);
        uint64_t ch = (e & f) ^ ((~e) & g);
        uint64_t t1 = h + S1 + ch + k_sha512_k[i] + w[i];
        uint64_t S0 = rotr64(a, 28u) ^ rotr64(a, 34u) ^ rotr64(a, 39u);
        uint64_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint64_t t2 = S0 + maj;

        h = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }

    st[0] += a; st[1] += b; st[2] += c; st[3] += d;
    st[4] += e; st[5] += f; st[6] += g; st[7] += h;
    mesh_crypto_zeroize(w, sizeof(w));
}

typedef struct {
    uint64_t st[8];
    uint8_t  buf[128];
    size_t   buf_used;
    uint64_t total_bytes;
} sha512_ctx_t;

static void sha512_init(sha512_ctx_t *ctx) {
    ctx->st[0] = 0x6a09e667f3bcc908ULL;
    ctx->st[1] = 0xbb67ae8584caa73bULL;
    ctx->st[2] = 0x3c6ef372fe94f82bULL;
    ctx->st[3] = 0xa54ff53a5f1d36f1ULL;
    ctx->st[4] = 0x510e527fade682d1ULL;
    ctx->st[5] = 0x9b05688c2b3e6c1fULL;
    ctx->st[6] = 0x1f83d9abfb41bd6bULL;
    ctx->st[7] = 0x5be0cd19137e2179ULL;
    ctx->buf_used = 0u;
    ctx->total_bytes = 0ULL;
}

static void sha512_update(sha512_ctx_t *ctx, const uint8_t *data, size_t len) {
    ctx->total_bytes += (uint64_t)len;
    while (len > 0u) {
        size_t take = 128u - ctx->buf_used;
        if (take > len) {
            take = len;
        }
        memcpy(ctx->buf + ctx->buf_used, data, take);
        ctx->buf_used += take;
        data += take;
        len -= take;
        if (ctx->buf_used == 128u) {
            sha512_compress(ctx->st, ctx->buf);
            ctx->buf_used = 0u;
        }
    }
}

static void sha512_final(sha512_ctx_t *ctx, uint8_t out[64]) {
    uint64_t bit_hi = ctx->total_bytes >> 61u;
    uint64_t bit_lo = ctx->total_bytes << 3u;

    ctx->buf[ctx->buf_used++] = 0x80u;
    if (ctx->buf_used > 112u) {
        memset(ctx->buf + ctx->buf_used, 0, 128u - ctx->buf_used);
        sha512_compress(ctx->st, ctx->buf);
        ctx->buf_used = 0u;
    }
    memset(ctx->buf + ctx->buf_used, 0, 112u - ctx->buf_used);
    store64_be(ctx->buf + 112u, bit_hi);
    store64_be(ctx->buf + 120u, bit_lo);
    sha512_compress(ctx->st, ctx->buf);

    for (unsigned int i = 0; i < 8u; ++i) {
        store64_be(out + 8u * i, ctx->st[i]);
    }
    mesh_crypto_zeroize(ctx, sizeof(*ctx));
}

void mesh_sha512(const uint8_t *msg, size_t len, uint8_t out_hash[64]) {
    sha512_ctx_t ctx;
    sha512_init(&ctx);
    if (len > 0u && msg) {
        sha512_update(&ctx, msg, len);
    }
    sha512_final(&ctx, out_hash);
}

/* =========================================================================
 * 2. IETF ChaCha20-Poly1305 AEAD (RFC 8439)
 * ========================================================================= */

#define CHACHA_QR(a, b, c, d) do { \
    (a) += (b); (d) ^= (a); (d) = rotl32((d), 16u); \
    (c) += (d); (b) ^= (c); (b) = rotl32((b), 12u); \
    (a) += (b); (d) ^= (a); (d) = rotl32((d),  8u); \
    (c) += (d); (b) ^= (c); (b) = rotl32((b),  7u); \
} while (0)

static void chacha20_block(const uint8_t key[32], uint32_t counter,
                           const uint8_t nonce[12], uint8_t out[64]) {
    uint32_t st[16] = {
        0x61707865u, 0x3320646Eu, 0x79622D32u, 0x6B206574u,
        load32_le(key +  0), load32_le(key +  4), load32_le(key +  8), load32_le(key + 12),
        load32_le(key + 16), load32_le(key + 20), load32_le(key + 24), load32_le(key + 28),
        counter, load32_le(nonce + 0), load32_le(nonce + 4), load32_le(nonce + 8)
    };
    uint32_t w[16];
    memcpy(w, st, sizeof(st));
    for (int i = 0; i < 10; ++i) {
        CHACHA_QR(w[0], w[4], w[ 8], w[12]);
        CHACHA_QR(w[1], w[5], w[ 9], w[13]);
        CHACHA_QR(w[2], w[6], w[10], w[14]);
        CHACHA_QR(w[3], w[7], w[11], w[15]);
        CHACHA_QR(w[0], w[5], w[10], w[15]);
        CHACHA_QR(w[1], w[6], w[11], w[12]);
        CHACHA_QR(w[2], w[7], w[ 8], w[13]);
        CHACHA_QR(w[3], w[4], w[ 9], w[14]);
    }
    for (unsigned int i = 0; i < 16u; ++i) {
        store32_le(out + 4u * i, w[i] + st[i]);
    }
    mesh_crypto_zeroize(w, sizeof(w));
}

void mesh_chacha20_xor(const uint8_t key[32], uint32_t initial_counter,
                       const uint8_t nonce[12], const uint8_t *in,
                       uint8_t *out, size_t len) {
    uint8_t ks[64];
    size_t off = 0u;
    uint64_t ctr = (uint64_t)initial_counter;
    while (off < len) {
        if (ctr > 0xFFFFFFFFULL) {
            /* RFC 8439 32-bit block counter exhausted; refuse keystream wraparound */
            memset(out + off, 0, len - off);
            break;
        }
        chacha20_block(key, (uint32_t)ctr, nonce, ks);
        ctr++;
        size_t chunk = (len - off < 64u) ? (len - off) : 64u;
        for (size_t i = 0; i < chunk; ++i) {
            out[off + i] = (uint8_t)(in[off + i] ^ ks[i]);
        }
        off += chunk;
    }
    mesh_crypto_zeroize(ks, sizeof(ks));
}

typedef struct {
    uint32_t r[5];
    uint32_t s[4];
    uint32_t h[5];
} poly1305_ctx_t;

static void poly1305_init(poly1305_ctx_t *ctx, const uint8_t otk[32]) {
    uint32_t t0 = load32_le(otk +  0) & 0x0FFFFFFFu;
    uint32_t t1 = load32_le(otk +  4) & 0x0FFFFFFCu;
    uint32_t t2 = load32_le(otk +  8) & 0x0FFFFFFCu;
    uint32_t t3 = load32_le(otk + 12) & 0x0FFFFFFCu;
    ctx->r[0] =  t0                        & 0x03FFFFFFu;
    ctx->r[1] = ((t0 >> 26) | (t1 <<  6)) & 0x03FFFFFFu;
    ctx->r[2] = ((t1 >> 20) | (t2 << 12)) & 0x03FFFFFFu;
    ctx->r[3] = ((t2 >> 14) | (t3 << 18)) & 0x03FFFFFFu;
    ctx->r[4] =  (t3 >>  8);
    for (unsigned int i = 0; i < 4u; ++i) {
        ctx->s[i] = load32_le(otk + 16u + 4u * i);
    }
    memset(ctx->h, 0, sizeof(ctx->h));
}

static void poly1305_blocks(poly1305_ctx_t *ctx, const uint8_t *m, size_t bytes, uint32_t hibit) {
    uint32_t r0 = ctx->r[0], r1 = ctx->r[1], r2 = ctx->r[2], r3 = ctx->r[3], r4 = ctx->r[4];
    uint32_t s1 = r1 * 5u, s2 = r2 * 5u, s3 = r3 * 5u, s4 = r4 * 5u;
    uint32_t h0 = ctx->h[0], h1 = ctx->h[1], h2 = ctx->h[2], h3 = ctx->h[3], h4 = ctx->h[4];
    while (bytes >= 16u) {
        uint32_t t0 = load32_le(m + 0), t1 = load32_le(m + 4);
        uint32_t t2 = load32_le(m + 8), t3 = load32_le(m + 12);
        h0 +=  t0                        & 0x03FFFFFFu;
        h1 += ((t0 >> 26) | (t1 <<  6)) & 0x03FFFFFFu;
        h2 += ((t1 >> 20) | (t2 << 12)) & 0x03FFFFFFu;
        h3 += ((t2 >> 14) | (t3 << 18)) & 0x03FFFFFFu;
        h4 +=  (t3 >>  8) | hibit;

        uint64_t d0 = (uint64_t)h0 * r0 + (uint64_t)h1 * s4 + (uint64_t)h2 * s3 + (uint64_t)h3 * s2 + (uint64_t)h4 * s1;
        uint64_t d1 = (uint64_t)h0 * r1 + (uint64_t)h1 * r0 + (uint64_t)h2 * s4 + (uint64_t)h3 * s3 + (uint64_t)h4 * s2;
        uint64_t d2 = (uint64_t)h0 * r2 + (uint64_t)h1 * r1 + (uint64_t)h2 * r0 + (uint64_t)h3 * s4 + (uint64_t)h4 * s3;
        uint64_t d3 = (uint64_t)h0 * r3 + (uint64_t)h1 * r2 + (uint64_t)h2 * r1 + (uint64_t)h3 * r0 + (uint64_t)h4 * s4;
        uint64_t d4 = (uint64_t)h0 * r4 + (uint64_t)h1 * r3 + (uint64_t)h2 * r2 + (uint64_t)h3 * r1 + (uint64_t)h4 * r0;

        uint32_t c;
        c = (uint32_t)(d0 >> 26); h0 = (uint32_t)d0 & 0x03FFFFFFu; d1 += c;
        c = (uint32_t)(d1 >> 26); h1 = (uint32_t)d1 & 0x03FFFFFFu; d2 += c;
        c = (uint32_t)(d2 >> 26); h2 = (uint32_t)d2 & 0x03FFFFFFu; d3 += c;
        c = (uint32_t)(d3 >> 26); h3 = (uint32_t)d3 & 0x03FFFFFFu; d4 += c;
        c = (uint32_t)(d4 >> 26); h4 = (uint32_t)d4 & 0x03FFFFFFu; h0 += c * 5u;
        c = h0 >> 26;             h0 &= 0x03FFFFFFu;               h1 += c;
        m += 16u;
        bytes -= 16u;
    }
    ctx->h[0] = h0; ctx->h[1] = h1; ctx->h[2] = h2; ctx->h[3] = h3; ctx->h[4] = h4;
}

static void poly1305_finish(poly1305_ctx_t *ctx, uint8_t tag[16]) {
    uint32_t h0 = ctx->h[0], h1 = ctx->h[1], h2 = ctx->h[2], h3 = ctx->h[3], h4 = ctx->h[4], c;
    c = h1 >> 26; h1 &= 0x03FFFFFFu; h2 += c;
    c = h2 >> 26; h2 &= 0x03FFFFFFu; h3 += c;
    c = h3 >> 26; h3 &= 0x03FFFFFFu; h4 += c;
    c = h4 >> 26; h4 &= 0x03FFFFFFu; h0 += c * 5u;
    c = h0 >> 26; h0 &= 0x03FFFFFFu; h1 += c;

    uint32_t g0 = h0 + 5u; c = g0 >> 26; g0 &= 0x03FFFFFFu;
    uint32_t g1 = h1 + c;  c = g1 >> 26; g1 &= 0x03FFFFFFu;
    uint32_t g2 = h2 + c;  c = g2 >> 26; g2 &= 0x03FFFFFFu;
    uint32_t g3 = h3 + c;  c = g3 >> 26; g3 &= 0x03FFFFFFu;
    uint32_t g4 = h4 + c - (1u << 26);

    uint32_t mask = (g4 >> 31) - 1u;
    g0 &= mask; g1 &= mask; g2 &= mask; g3 &= mask; g4 &= mask;
    mask = ~mask;
    h0 = (h0 & mask) | g0; h1 = (h1 & mask) | g1; h2 = (h2 & mask) | g2;
    h3 = (h3 & mask) | g3; h4 = (h4 & mask) | g4;

    uint64_t f0 = ((uint64_t)(h0 | (h1 << 26)) & 0xFFFFFFFFu) + ctx->s[0];
    uint64_t f1 = ((uint64_t)((h1 >> 6) | (h2 << 20)) & 0xFFFFFFFFu) + ctx->s[1] + (f0 >> 32);
    uint64_t f2 = ((uint64_t)((h2 >> 12) | (h3 << 14)) & 0xFFFFFFFFu) + ctx->s[2] + (f1 >> 32);
    uint64_t f3 = ((uint64_t)((h3 >> 18) | (h4 <<  8)) & 0xFFFFFFFFu) + ctx->s[3] + (f2 >> 32);
    store32_le(tag +  0, (uint32_t)f0);
    store32_le(tag +  4, (uint32_t)f1);
    store32_le(tag +  8, (uint32_t)f2);
    store32_le(tag + 12, (uint32_t)f3);
    mesh_crypto_zeroize(ctx, sizeof(*ctx));
}

void mesh_poly1305_mac(const uint8_t otk[32], const uint8_t *msg, size_t len,
                       uint8_t out_tag[16]) {
    poly1305_ctx_t ctx;
    poly1305_init(&ctx, otk);
    size_t full = len & ~(size_t)15u;
    if (full > 0u) {
        poly1305_blocks(&ctx, msg, full, 1u << 24);
    }
    if (len > full) {
        uint8_t rem[16] = { 0 };
        size_t left = len - full;
        memcpy(rem, msg + full, left);
        rem[left] = 1u;
        poly1305_blocks(&ctx, rem, 16u, 0u);
    }
    poly1305_finish(&ctx, out_tag);
}

static void poly1305_feed_aead_padded(poly1305_ctx_t *ctx, const uint8_t *data, size_t len) {
    size_t full = len & ~(size_t)15u;
    if (full > 0u) {
        poly1305_blocks(ctx, data, full, 1u << 24);
    }
    if (len > full) {
        uint8_t pad[16] = { 0 };
        memcpy(pad, data + full, len - full);
        poly1305_blocks(ctx, pad, 16u, 1u << 24);
    }
}

static void aead_compute_tag(const uint8_t otk[32],
                             const uint8_t *aad, size_t aad_len,
                             const uint8_t *cipher, size_t cipher_len,
                             uint8_t out_tag[16]) {
    poly1305_ctx_t mac;
    uint8_t lens[16];
    poly1305_init(&mac, otk);
    if (aad_len > 0u && aad) {
        poly1305_feed_aead_padded(&mac, aad, aad_len);
    }
    if (cipher_len > 0u && cipher) {
        poly1305_feed_aead_padded(&mac, cipher, cipher_len);
    }
    store64_le(lens + 0, (uint64_t)aad_len);
    store64_le(lens + 8, (uint64_t)cipher_len);
    poly1305_blocks(&mac, lens, 16u, 1u << 24);
    poly1305_finish(&mac, out_tag);
}

void mesh_aead_seal(const uint8_t key[32], const uint8_t nonce[12],
                    const uint8_t *aad, size_t aad_len,
                    const uint8_t *plain, size_t plain_len,
                    uint8_t *cipher, uint8_t out_tag[16]) {
    uint8_t otk[64];
    chacha20_block(key, 0u, nonce, otk);
    if (plain_len > 0u) {
        mesh_chacha20_xor(key, 1u, nonce, plain, cipher, plain_len);
    }
    aead_compute_tag(otk, aad, aad_len, cipher, plain_len, out_tag);
    mesh_crypto_zeroize(otk, sizeof(otk));
}

bool mesh_aead_open(const uint8_t key[32], const uint8_t nonce[12],
                    const uint8_t *aad, size_t aad_len,
                    const uint8_t *cipher, size_t cipher_len,
                    const uint8_t tag[16], uint8_t *plain_out) {
    uint8_t otk[64];
    uint8_t expected_tag[16];
    chacha20_block(key, 0u, nonce, otk);
    aead_compute_tag(otk, aad, aad_len, cipher, cipher_len, expected_tag);
    int diff = mesh_crypto_verify16(expected_tag, tag);
    mesh_crypto_zeroize(otk, sizeof(otk));
    mesh_crypto_zeroize(expected_tag, sizeof(expected_tag));
    if (diff != 0) {
        if (plain_out && cipher_len > 0u) {
            memset(plain_out, 0, cipher_len);
        }
        return false;
    }
    if (cipher_len > 0u && plain_out) {
        mesh_chacha20_xor(key, 1u, nonce, cipher, plain_out, cipher_len);
    }
    return true;
}

/* =========================================================================
 * 3. GF(2^255 - 19) Arithmetic (UB-clean constant-time 16x16-bit limbs)
 * ========================================================================= */

typedef int64_t gf25519[16];

static const gf25519 k_gf_0      = { 0 };
static const gf25519 k_gf_1      = { 1 };
static const gf25519 k_gf_121665 = { 0xDB41, 1 }; /* (486662 - 2) / 4 for RFC 7748 */
static const gf25519 k_gf_d      = {
    0x78a3, 0x1359, 0x4dca, 0x75eb, 0xd8ab, 0x4141, 0x0a4d, 0x0070,
    0xe898, 0x7779, 0x4079, 0x8cc7, 0xfe73, 0x2b6f, 0x6cee, 0x5203
};
static const gf25519 k_gf_2d     = {
    0xf159, 0x26b2, 0x9b94, 0xebd6, 0xb156, 0x8283, 0x149a, 0x00e0,
    0xd130, 0xeef3, 0x80f2, 0x198e, 0xfce7, 0x56df, 0xd9dc, 0x2406
};
static const gf25519 k_gf_bx     = {
    0xd51a, 0x8f25, 0x2d60, 0xc956, 0xa7b2, 0x9525, 0xc760, 0x692c,
    0xdc5c, 0xfdd6, 0xe231, 0xc0a4, 0x53fe, 0xcd6e, 0x36d3, 0x2169
};
static const gf25519 k_gf_by     = {
    0x6658, 0x6666, 0x6666, 0x6666, 0x6666, 0x6666, 0x6666, 0x6666,
    0x6666, 0x6666, 0x6666, 0x6666, 0x6666, 0x6666, 0x6666, 0x6666
};
static const gf25519 k_gf_sqrtm1 = {
    0xa0b0, 0x4a0e, 0x1b27, 0xc4ee, 0xe478, 0xad2f, 0x1806, 0x2f43,
    0xd7a7, 0x3dfb, 0x0099, 0x2b4d, 0xdf0b, 0x4fc1, 0x2480, 0x2b83
};

/* Exact floor(x / 2^bits) without signed bit-shift UB for any |x| < 2^47 */
static inline int64_t sar_ub_safe(int64_t x, unsigned int bits) {
    uint64_t biased = (uint64_t)(x + (1LL << 48));
    return (int64_t)(biased >> bits) - (int64_t)(1ULL << (48u - bits));
}

static inline int64_t sar16_ub_safe(int64_t x) {
    return sar_ub_safe(x, 16u);
}

static void gf_carry(gf25519 o) {
    for (unsigned int i = 0; i < 16u; ++i) {
        int64_t c = sar16_ub_safe(o[i]);
        o[i] -= (int64_t)((uint64_t)c << 16u);
        if (i < 15u) {
            o[i + 1u] += c;
        } else {
            o[0] += 38LL * c;
        }
    }
}

static void gf_copy(gf25519 dst, const gf25519 src) {
    memcpy(dst, src, sizeof(gf25519));
}

static void gf_cswap(gf25519 p, gf25519 q, uint64_t b) {
    uint64_t mask = 0ULL - (b & 1ULL);
    for (unsigned int i = 0; i < 16u; ++i) {
        uint64_t t = mask & ((uint64_t)p[i] ^ (uint64_t)q[i]);
        p[i] = (int64_t)((uint64_t)p[i] ^ t);
        q[i] = (int64_t)((uint64_t)q[i] ^ t);
    }
}

static void gf_add(gf25519 o, const gf25519 a, const gf25519 b) {
    for (unsigned int i = 0; i < 16u; ++i) {
        o[i] = a[i] + b[i];
    }
}

static void gf_sub(gf25519 o, const gf25519 a, const gf25519 b) {
    for (unsigned int i = 0; i < 16u; ++i) {
        o[i] = a[i] - b[i];
    }
}

static void gf_mul(gf25519 o, const gf25519 a, const gf25519 b) {
    int64_t t[31] = { 0 };
    for (unsigned int i = 0; i < 16u; ++i) {
        for (unsigned int j = 0; j < 16u; ++j) {
            t[i + j] += a[i] * b[j];
        }
    }
    for (unsigned int i = 0; i < 15u; ++i) {
        t[i] += 38LL * t[i + 16u];
    }
    for (unsigned int i = 0; i < 16u; ++i) {
        o[i] = t[i];
    }
    gf_carry(o);
    gf_carry(o);
}

static void gf_sqr(gf25519 o, const gf25519 a) {
    gf_mul(o, a, a);
}

static void gf_inv(gf25519 o, const gf25519 in) {
    gf25519 c;
    gf_copy(c, in);
    for (int a = 253; a >= 0; --a) {
        gf_sqr(c, c);
        if (a != 2 && a != 4) {
            gf_mul(c, c, in);
        }
    }
    gf_copy(o, c);
}

static void gf_pow2523(gf25519 o, const gf25519 in) {
    gf25519 c;
    gf_copy(c, in);
    for (int a = 250; a >= 0; --a) {
        gf_sqr(c, c);
        if (a != 1) {
            gf_mul(c, c, in);
        }
    }
    gf_copy(o, c);
}

static void gf_unpack_masked(gf25519 o, const uint8_t n[32]) {
    for (unsigned int i = 0; i < 16u; ++i) {
        o[i] = (int64_t)n[2u * i] + ((int64_t)n[2u * i + 1u] << 8);
    }
    o[15] &= 0x7FFFLL;
}

static void gf_pack(uint8_t o[32], const gf25519 n) {
    gf25519 t, m;
    gf_copy(t, n);
    gf_carry(t);
    gf_carry(t);
    gf_carry(t);
    for (int pass = 0; pass < 2; ++pass) {
        m[0] = t[0] - 0xFFEDLL;
        for (unsigned int i = 1; i < 15u; ++i) {
            m[i] = t[i] - 0xFFFFLL - ((sar16_ub_safe(m[i - 1u])) & 1LL);
            m[i - 1u] &= 0xFFFFLL;
        }
        m[15] = t[15] - 0x7FFFLL - ((sar16_ub_safe(m[14])) & 1LL);
        uint64_t borrow = (uint64_t)(sar16_ub_safe(m[15]) & 1LL);
        m[14] &= 0xFFFFLL;
        gf_cswap(t, m, 1ULL - borrow);
    }
    for (unsigned int i = 0; i < 16u; ++i) {
        o[2u * i]      = (uint8_t)(t[i] & 0xFFLL);
        o[2u * i + 1u] = (uint8_t)((t[i] >> 8) & 0xFFLL);
    }
}

static uint8_t gf_parity(const gf25519 a) {
    uint8_t d[32];
    gf_pack(d, a);
    return (uint8_t)(d[0] & 1u);
}

/* =========================================================================
 * 4. X25519 Diffie-Hellman (RFC 7748)
 * ========================================================================= */

void mesh_x25519_scalarmult(uint8_t out_shared[32],
                            const uint8_t scalar[32],
                            const uint8_t u_coord[32]) {
    uint8_t z[32];
    uint8_t u_masked[32];
    gf25519 x1, x2, z2, x3, z3, a, aa, b, bb, e, c, d, da, cb;

    memcpy(z, scalar, 32u);
    z[0]  &= 248u;
    z[31]  = (uint8_t)((z[31] & 127u) | 64u);

    memcpy(u_masked, u_coord, 32u);
    u_masked[31] &= 127u; /* RFC 7748 section 5: clear high bit 255 */

    gf_unpack_masked(x1, u_masked);
    gf_copy(x2, k_gf_1);
    gf_copy(z2, k_gf_0);
    gf_copy(x3, x1);
    gf_copy(z3, k_gf_1);

    uint64_t swap = 0ULL;
    for (int pos = 254; pos >= 0; --pos) {
        unsigned int upos = (unsigned int)pos;
        uint64_t kt = (uint64_t)(((unsigned int)z[upos >> 3u] >> (upos & 7u)) & 1u);
        swap ^= kt;
        gf_cswap(x2, x3, swap);
        gf_cswap(z2, z3, swap);
        swap = kt;

        gf_add(a, x2, z2);
        gf_sqr(aa, a);
        gf_sub(b, x2, z2);
        gf_sqr(bb, b);
        gf_sub(e, aa, bb);
        gf_add(c, x3, z3);
        gf_sub(d, x3, z3);
        gf_mul(da, d, a);
        gf_mul(cb, c, b);
        gf_add(x3, da, cb);
        gf_sqr(x3, x3);
        gf_sub(z3, da, cb);
        gf_sqr(z3, z3);
        gf_mul(z3, z3, x1);
        gf_mul(x2, aa, bb);
        gf_mul(z2, e, k_gf_121665);
        gf_add(z2, aa, z2);
        gf_mul(z2, e, z2);
    }
    gf_cswap(x2, x3, swap);
    gf_cswap(z2, z3, swap);

    gf_inv(z2, z2);
    gf_mul(x2, x2, z2);
    gf_pack(out_shared, x2);
    mesh_crypto_zeroize(z, sizeof(z));
}

void mesh_x25519_public_key(uint8_t out_pub[32], const uint8_t secret_scalar[32]) {
    static const uint8_t k_base9[32] = { 9u };
    mesh_x25519_scalarmult(out_pub, secret_scalar, k_base9);
}

/* =========================================================================
 * 5. Ed25519 Digital Signatures (RFC 8032 over SHA-512)
 * ========================================================================= */

static const uint64_t k_ed25519_L[32] = {
    0xedULL, 0xd3ULL, 0xf5ULL, 0x5cULL, 0x1aULL, 0x63ULL, 0x12ULL, 0x58ULL,
    0xd6ULL, 0x9cULL, 0xf7ULL, 0xa2ULL, 0xdeULL, 0xf9ULL, 0xdeULL, 0x14ULL,
    0x00ULL, 0x00ULL, 0x00ULL, 0x00ULL, 0x00ULL, 0x00ULL, 0x00ULL, 0x00ULL,
    0x00ULL, 0x00ULL, 0x00ULL, 0x00ULL, 0x00ULL, 0x00ULL, 0x00ULL, 0x10ULL
};

static bool ed_scalar_is_canonical(const uint8_t s[32]) {
    /* Return true iff s < L (little-endian 256-bit comparison) */
    for (int i = 31; i >= 0; --i) {
        if ((uint64_t)s[i] < k_ed25519_L[i]) {
            return true;
        }
        if ((uint64_t)s[i] > k_ed25519_L[i]) {
            return false;
        }
    }
    return false; /* Equal to L is non-canonical */
}

static void ed_modL(uint8_t r[32], int64_t x[64]) {
    for (int i = 63; i >= 32; --i) {
        int64_t carry = 0;
        int j;
        int k = i - 12;
        for (j = i - 32; j < k; ++j) {
            x[j] += carry - 16LL * x[i] * (int64_t)k_ed25519_L[j - (i - 32)];
            carry = sar_ub_safe(x[j] + 128LL, 8u);
            x[j] -= (int64_t)((uint64_t)carry << 8u);
        }
        x[j] += carry;
        x[i] = 0;
    }
    int64_t carry = 0;
    int64_t q31 = sar_ub_safe(x[31], 4u);
    for (int j = 0; j < 32; ++j) {
        x[j] += carry - (q31 * (int64_t)k_ed25519_L[j]);
        carry = sar_ub_safe(x[j], 8u);
        x[j] = (int64_t)((uint64_t)x[j] & 255ULL);
    }
    for (int j = 0; j < 32; ++j) {
        x[j] -= carry * (int64_t)k_ed25519_L[j];
    }
    for (int i = 0; i < 32; ++i) {
        x[i + 1] += sar_ub_safe(x[i], 8u);
        r[i] = (uint8_t)((uint64_t)x[i] & 255ULL);
    }
}

static void ed_reduce64(uint8_t out32[32], const uint8_t h64[64]) {
    int64_t x[64] = { 0 };
    for (int i = 0; i < 64; ++i) {
        x[i] = (int64_t)h64[i];
    }
    ed_modL(out32, x);
    mesh_crypto_zeroize(x, sizeof(x));
}

typedef struct {
    gf25519 c[4];
} ed_pt_t;

static void ed_add(ed_pt_t *p, const ed_pt_t *q) {
    gf25519 a, b, c, d, e, f, g, h, t;
    gf_sub(a, p->c[1], p->c[0]);
    gf_sub(t, q->c[1], q->c[0]);
    gf_mul(a, a, t);
    gf_add(b, p->c[0], p->c[1]);
    gf_add(t, q->c[0], q->c[1]);
    gf_mul(b, b, t);
    gf_mul(c, p->c[3], q->c[3]);
    gf_mul(c, c, k_gf_2d);
    gf_mul(d, p->c[2], q->c[2]);
    gf_add(d, d, d);
    gf_sub(e, b, a);
    gf_sub(f, d, c);
    gf_add(g, d, c);
    gf_add(h, b, a);
    gf_mul(p->c[0], e, f);
    gf_mul(p->c[1], h, g);
    gf_mul(p->c[2], g, f);
    gf_mul(p->c[3], e, h);
}

static void ed_cswap_pt(ed_pt_t *p, ed_pt_t *q, uint64_t b) {
    for (int i = 0; i < 4; ++i) {
        gf_cswap(p->c[i], q->c[i], b);
    }
}

static void ed_scalarmult(ed_pt_t *p, ed_pt_t *q, const uint8_t s[32]) {
    gf_copy(p->c[0], k_gf_0);
    gf_copy(p->c[1], k_gf_1);
    gf_copy(p->c[2], k_gf_1);
    gf_copy(p->c[3], k_gf_0);
    for (int i = 255; i >= 0; --i) {
        unsigned int ui = (unsigned int)i;
        uint64_t b = (uint64_t)(((unsigned int)s[ui >> 3u] >> (ui & 7u)) & 1u);
        ed_cswap_pt(p, q, b);
        ed_add(q, p);
        ed_add(p, p);
        ed_cswap_pt(p, q, b);
    }
}

static void ed_scalarbase(ed_pt_t *p, const uint8_t s[32]) {
    ed_pt_t q;
    gf_copy(q.c[0], k_gf_bx);
    gf_copy(q.c[1], k_gf_by);
    gf_copy(q.c[2], k_gf_1);
    gf_mul(q.c[3], k_gf_bx, k_gf_by);
    ed_scalarmult(p, &q, s);
}

static void ed_pack_point(uint8_t r[32], const ed_pt_t *p) {
    gf25519 tx, ty, zi;
    gf_inv(zi, p->c[2]);
    gf_mul(tx, p->c[0], zi);
    gf_mul(ty, p->c[1], zi);
    gf_pack(r, ty);
    r[31] ^= (uint8_t)(gf_parity(tx) << 7u);
}

static bool ed_unpack_neg(ed_pt_t *r, const uint8_t p[32]) {
    gf25519 t, chk, num, den, den2, den4, den6;
    uint8_t check_y[32];

    gf_copy(r->c[2], k_gf_1);
    gf_unpack_masked(r->c[1], p);

    /* Reject non-canonical field encodings Y >= 2^255 - 19 (RFC 8032 section 5.1.3) */
    gf_pack(check_y, r->c[1]);
    check_y[31] |= (uint8_t)(p[31] & 0x80u);
    if (verify32(check_y, p) != 0) {
        return false;
    }

    gf_sqr(num, r->c[1]);
    gf_mul(den, num, k_gf_d);
    gf_sub(num, num, r->c[2]);
    gf_add(den, r->c[2], den);

    gf_sqr(den2, den);
    gf_sqr(den4, den2);
    gf_mul(den6, den4, den2);
    gf_mul(t, den6, num);
    gf_mul(t, t, den);

    gf_pow2523(t, t);
    gf_mul(t, t, num);
    gf_mul(t, t, den);
    gf_mul(t, t, den);
    gf_mul(r->c[0], t, den);

    gf_sqr(chk, r->c[0]);
    gf_mul(chk, chk, den);
    uint8_t b1[32], b2[32];
    gf_pack(b1, chk);
    gf_pack(b2, num);
    if (verify32(b1, b2) != 0) {
        gf_mul(r->c[0], r->c[0], k_gf_sqrtm1);
    }

    gf_sqr(chk, r->c[0]);
    gf_mul(chk, chk, den);
    gf_pack(b1, chk);
    if (verify32(b1, b2) != 0) {
        return false;
    }

    /* RFC 8032: if x == 0 and sign bit == 1, invalid encoding */
    uint8_t x_bytes[32];
    static const uint8_t k_zero32[32] = { 0 };
    gf_pack(x_bytes, r->c[0]);
    if (verify32(x_bytes, k_zero32) == 0 && ((p[31] >> 7u) & 1u) != 0u) {
        return false;
    }

    if (gf_parity(r->c[0]) == ((p[31] >> 7u) & 1u)) {
        gf_sub(r->c[0], k_gf_0, r->c[0]);
    }
    gf_mul(r->c[3], r->c[0], r->c[1]);
    return true;
}

void mesh_ed25519_public_key(uint8_t out_pub[32], const uint8_t seed32[32]) {
    uint8_t d[64];
    ed_pt_t p;
    mesh_sha512(seed32, 32u, d);
    d[0]  &= 248u;
    d[31]  = (uint8_t)((d[31] & 127u) | 64u);
    ed_scalarbase(&p, d);
    ed_pack_point(out_pub, &p);
    mesh_crypto_zeroize(d, sizeof(d));
}

void mesh_ed25519_sign(uint8_t out_sig[64], const uint8_t *msg, size_t msg_len,
                       const uint8_t seed32[32], const uint8_t pub_key[32]) {
    uint8_t d[64], r_hash[64], hram[64], r_scalar[32];
    int64_t x[64] = { 0 };
    ed_pt_t p;
    sha512_ctx_t hs;

    mesh_sha512(seed32, 32u, d);
    d[0]  &= 248u;
    d[31]  = (uint8_t)((d[31] & 127u) | 64u);

    /* r = SHA-512(prefix || msg) mod L */
    sha512_init(&hs);
    sha512_update(&hs, d + 32u, 32u);
    if (msg_len > 0u && msg) {
        sha512_update(&hs, msg, msg_len);
    }
    sha512_final(&hs, r_hash);
    ed_reduce64(r_scalar, r_hash);

    /* R = [r]B */
    ed_scalarbase(&p, r_scalar);
    ed_pack_point(out_sig, &p);

    /* k = SHA-512(R || pub_key || msg) mod L */
    sha512_init(&hs);
    sha512_update(&hs, out_sig, 32u);
    sha512_update(&hs, pub_key, 32u);
    if (msg_len > 0u && msg) {
        sha512_update(&hs, msg, msg_len);
    }
    sha512_final(&hs, hram);
    uint8_t k_scalar[32];
    ed_reduce64(k_scalar, hram);

    /* S = (r + k * a) mod L */
    for (int i = 0; i < 32; ++i) {
        x[i] = (int64_t)r_scalar[i];
    }
    for (int i = 0; i < 32; ++i) {
        for (int j = 0; j < 32; ++j) {
            x[i + j] += (int64_t)k_scalar[i] * (int64_t)d[j];
        }
    }
    ed_modL(out_sig + 32u, x);

    mesh_crypto_zeroize(d, sizeof(d));
    mesh_crypto_zeroize(r_hash, sizeof(r_hash));
    mesh_crypto_zeroize(r_scalar, sizeof(r_scalar));
    mesh_crypto_zeroize(k_scalar, sizeof(k_scalar));
    mesh_crypto_zeroize(x, sizeof(x));
}

bool mesh_ed25519_verify(const uint8_t sig[64], const uint8_t *msg, size_t msg_len,
                         const uint8_t pub_key[32]) {
    if (!sig || !pub_key || !ed_scalar_is_canonical(sig + 32u)) {
        return false;
    }
    ed_pt_t p, q;
    if (!ed_unpack_neg(&q, pub_key)) {
        return false;
    }

    uint8_t hram[64], k_scalar[32], check_r[32];
    sha512_ctx_t hs;
    sha512_init(&hs);
    sha512_update(&hs, sig, 32u);
    sha512_update(&hs, pub_key, 32u);
    if (msg_len > 0u && msg) {
        sha512_update(&hs, msg, msg_len);
    }
    sha512_final(&hs, hram);
    ed_reduce64(k_scalar, hram);

    /* Compute [S]B - [k]A (since q = -A, [S]B + [k](-A) == R) */
    ed_pt_t sb;
    ed_scalarmult(&p, &q, k_scalar);
    ed_scalarbase(&sb, sig + 32u);
    ed_add(&p, &sb);
    ed_pack_point(check_r, &p);

    return verify32(sig, check_r) == 0;
}
