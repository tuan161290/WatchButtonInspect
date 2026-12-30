/*
 * VNC authentication (RFC 6143, 7.2.2): the server sends 16 random bytes, the viewer returns them encrypted with
 * DES, the password being the key (8 characters, each byte with its bits in reverse order). DES is what the
 * protocol asks for; it keeps colleagues out, not an attacker. The LAN only, never the Internet.
 */

#include <string.h>
#include "vnc_lume.h"

/* Bit numbers of the DES standard (FIPS 46-3): 1 is the most significant bit. */
static const uint8_t IP[64] = {58, 50, 42, 34, 26, 18, 10, 2, 60, 52, 44, 36, 28, 20, 12, 4, 62, 54, 46, 38, 30, 22,
                               14, 6,  64, 56, 48, 40, 32, 24, 16, 8, 57, 49, 41, 33, 25, 17, 9,  1, 59, 51, 43, 35,
                               27, 19, 11, 3,  61, 53, 45, 37, 29, 21, 13, 5, 63, 55, 47, 39, 31, 23, 15, 7};
static const uint8_t E[48] = {32, 1,  2,  3,  4,  5,  4,  5,  6,  7,  8,  9,  8,  9,  10, 11, 12, 13, 12, 13, 14, 15, 16, 17,
                              16, 17, 18, 19, 20, 21, 20, 21, 22, 23, 24, 25, 24, 25, 26, 27, 28, 29, 28, 29, 30, 31, 32, 1};
static const uint8_t P[32] = {16, 7, 20, 21, 29, 12, 28, 17, 1,  15, 23, 26, 5,  18, 31, 10,
                              2,  8, 24, 14, 32, 27, 3,  9,  19, 13, 30, 6,  22, 11, 4,  25};
static const uint8_t PC1[56] = {57, 49, 41, 33, 25, 17, 9,  1,  58, 50, 42, 34, 26, 18, 10, 2,  59, 51, 43,
                                35, 27, 19, 11, 3,  60, 52, 44, 36, 63, 55, 47, 39, 31, 23, 15, 7,  62, 54,
                                46, 38, 30, 22, 14, 6,  61, 53, 45, 37, 29, 21, 13, 5,  28, 20, 12, 4};
static const uint8_t PC2[48] = {14, 17, 11, 24, 1,  5,  3,  28, 15, 6,  21, 10, 23, 19, 12, 4,  26, 8,  16, 7,  27, 20, 13, 2,
                                41, 52, 31, 37, 47, 55, 30, 40, 51, 45, 33, 48, 44, 49, 39, 56, 34, 53, 46, 42, 50, 36, 29, 32};
static const uint8_t SHIFTS[16] = {1, 1, 2, 2, 2, 2, 2, 2, 1, 2, 2, 2, 2, 2, 2, 1};
static const uint8_t S[8][64] = {
    {14, 4,  13, 1, 2,  15, 11, 8,  3,  10, 6,  12, 5,  9,  0, 7, 0,  15, 7,  4,  14, 2,  13, 1,  10, 6, 12, 11, 9,  5,  3,  8,
     4,  1,  14, 8, 13, 6,  2,  11, 15, 12, 9,  7,  3,  10, 5, 0, 15, 12, 8,  2,  4,  9,  1,  7,  5,  11, 3, 14, 10, 0,  6,  13},
    {15, 1,  8,  14, 6,  11, 3, 4,  9,  7, 2,  13, 12, 0, 5, 10, 3,  13, 4,  7, 15, 2,  8,  14, 12, 0, 1,  10, 6,  9,  11, 5,
     0,  14, 7,  11, 10, 4,  13, 1, 5,  8, 12, 6,  9,  3, 2, 15, 13, 8,  10, 1, 3,  15, 4,  2,  11, 6, 7,  12, 0,  5,  14, 9},
    {10, 0,  9, 14, 6, 3,  15, 5, 1,  13, 12, 7,  11, 4,  2,  8, 13, 7,  0,  9,  3, 4, 6,  10, 2, 8,  5,  14, 12, 11, 15, 1,
     13, 6,  4, 9,  8, 15, 3,  0, 11, 1,  2,  12, 5,  10, 14, 7, 1,  10, 13, 0,  6, 9, 8,  7,  4, 15, 14, 3,  11, 5,  2,  12},
    {7,  13, 14, 3, 0,  6,  9,  10, 1,  2, 8, 5,  11, 12, 4, 15, 13, 8,  11, 5, 6,  15, 0,  3, 4, 7, 2,  12, 1,  10, 14, 9,
     10, 6,  9,  0, 12, 11, 7,  13, 15, 1, 3, 14, 5,  2,  8, 4,  3,  15, 0,  6, 10, 1,  13, 8, 9, 4, 5,  11, 12, 7,  2,  14},
    {2, 12, 4, 1,  7,  10, 11, 6, 8,  5, 3,  15, 13, 0, 14, 9,  14, 11, 2,  12, 4, 7,  13, 1,  5, 0,  15, 10, 3,  9, 8, 6,
     4, 2,  1, 11, 10, 13, 7,  8, 15, 9, 12, 5,  6,  3, 0,  14, 11, 8,  12, 7,  1, 14, 2,  13, 6, 15, 0,  9,  10, 4, 5, 3},
    {12, 1,  10, 15, 9, 2, 6,  8, 0, 13, 3, 4,  14, 7,  5,  11, 10, 15, 4, 2,  7, 12, 9,  5,  6,  1,  13, 14, 0, 11, 3, 8,
     9,  14, 15, 5,  2, 8, 12, 3, 7, 0,  4, 10, 1,  13, 11, 6,  4,  3,  2, 12, 9, 5,  15, 10, 11, 14, 1,  7,  6, 0,  8, 13},
    {4, 11, 2,  14, 15, 0,  8,  13, 3,  12, 9, 7,  5,  10, 6, 1, 13, 0,  11, 7, 4, 9, 1,  10, 14, 3, 5, 12, 2,  15, 8, 6,
     1, 4,  11, 13, 12, 3,  7,  14, 10, 15, 6, 8,  0,  5,  9, 2, 6,  11, 13, 8, 1, 4, 10, 7,  9,  5, 0, 15, 14, 2,  3, 12},
    {13, 2,  8, 4, 6,  15, 11, 1,  10, 9,  3,  14, 5, 0,  12, 7, 1, 15, 13, 8, 10, 3,  7, 4,  12, 5,  6, 11, 0, 14, 9, 2,
     7,  11, 4, 1, 9,  12, 14, 2,  0,  6,  10, 13, 15, 3, 5,  8, 2, 1,  14, 7, 4,  10, 8, 13, 15, 12, 9, 0,  3, 5,  6, 11}};

/* `n` bits of `v` (its `width` lowest bits, bit 1 the highest) picked by `t` */
static uint64_t pick(uint64_t v, int width, const uint8_t *t, int n)
{
    uint64_t r = 0;
    for (int i = 0; i < n; i++) {
        r = r << 1 | (v >> (width - t[i]) & 1);
    }
    return r;
}

static uint64_t des(uint64_t block, uint64_t key)
{
    uint64_t cd = pick(key, 64, PC1, 56);
    uint32_t c = (uint32_t)(cd >> 28), d = (uint32_t)(cd & 0xFFFFFFF);
    const uint64_t b = pick(block, 64, IP, 64);
    uint32_t l = (uint32_t)(b >> 32), r = (uint32_t)b;
    for (int i = 0; i < 16; i++) {
        const int s = SHIFTS[i];
        c = (c << s | c >> (28 - s)) & 0xFFFFFFF;
        d = (d << s | d >> (28 - s)) & 0xFFFFFFF;
        const uint64_t x = pick(r, 32, E, 48) ^ pick((uint64_t)c << 28 | d, 56, PC2, 48);
        uint32_t f = 0;
        for (int k = 0; k < 8; k++) {
            const unsigned v = (unsigned)(x >> (42 - 6 * k)) & 63;
            f = f << 4 | S[k][((v & 32) | (v & 1) << 4) | (v >> 1 & 15)];
        }
        const uint32_t next = l ^ (uint32_t)pick(f, 32, P, 32);
        l = r;
        r = next;
    }
    const uint64_t e = (uint64_t)r << 32 | l;
    uint64_t out = 0; /* the inverse of IP */
    for (int i = 0; i < 64; i++) {
        out |= (e >> (63 - i) & 1) << (64 - IP[i]);
    }
    return out;
}

static uint64_t be64(const uint8_t *p)
{
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) {
        v = v << 8 | p[i];
    }
    return v;
}

bool lume_vnc_auth_ok(const char *password, const uint8_t challenge[16], const uint8_t response[16])
{
    uint8_t key[8] = {0};
    for (int i = 0; i < 8 && password[i]; i++) {
        for (int k = 0; k < 8; k++) {
            key[i] |= (uint8_t)(((uint8_t)password[i] >> k & 1) << (7 - k));
        }
    }
    uint64_t diff = 0;
    for (int i = 0; i < 16; i += 8) {
        diff |= des(be64(challenge + i), be64(key)) ^ be64(response + i);
    }
    return password[0] && diff == 0;
}
