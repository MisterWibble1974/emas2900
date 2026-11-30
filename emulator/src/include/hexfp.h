/* 2900 floating point (Order Code chapter 9, figure 44; manual sheets 6413/0 chapter 15).
 *
 *   32 and 64 bits:  bit 0 sign, bits 1-7 characteristic (hexadecimal exponent biased by 64), then the fraction,
 *                    6 or 14 hex digits.  Value = sign * 0.F * 16^(C - 64).  Bit 0 is the MOST significant bit.
 *   128 bits:        two such 64-bit halves.  The second carries 14 more fraction digits; its bit 64 repeats the
 *                    sign and bits 65-71 hold C - 14 (modulo 128).  A true zero is all zeros.
 *
 * Values are held as sign, characteristic and an integer fraction of `nd` hex digits, so nothing here depends on the
 * host's floating point.  Results are truncated (towards zero) and normalised.  Overflow gives a characteristic 128
 * less than it should be; underflow gives a true zero.  Both are reported in *ovf. */
#ifndef HEXFP_H
#define HEXFP_H
#include <stdbool.h>
#include <stdint.h>

typedef unsigned __int128 hfp_u128;
typedef struct { bool neg; int c; hfp_u128 f; } hfp_t;

/* Fraction digits at ACS (or operand length code) 1, 2, 3 = 32, 64, 128 bits. */
static inline unsigned hfp_digits(unsigned acs) { return acs == 1 ? 6u : acs == 2 ? 14u : 28u; }

/* w[0] is the most significant word. */
static inline hfp_t hfp_unpack(const uint32_t w[4], unsigned acs)
{
    hfp_t r;
    r.neg = (w[0] >> 31) != 0u;
    r.c   = (int)((w[0] >> 24) & 0x7Fu);
    r.f   = w[0] & 0x00FFFFFFu;
    if (acs >= 2) r.f = (r.f << 32) | w[1];
    if (acs == 3) r.f = (((r.f << 24) | (w[2] & 0x00FFFFFFu)) << 32) | w[3];
    return r;
}

static inline void hfp_pack(hfp_t v, unsigned acs, uint32_t w[4])
{
    w[0] = w[1] = w[2] = w[3] = 0u;
    if (v.f == 0u && v.c == 0 && !v.neg) return;
    const uint32_t head = (v.neg ? 0x80000000u : 0u) | ((uint32_t)(v.c & 0x7F) << 24);
    if (acs == 1) {
        w[0] = head | ((uint32_t)v.f & 0x00FFFFFFu);
    } else if (acs == 2) {
        w[0] = head | ((uint32_t)(v.f >> 32) & 0x00FFFFFFu);
        w[1] = (uint32_t)v.f;
    } else {
        const hfp_u128 hi = v.f >> 56;
        const uint64_t lo = (uint64_t)v.f & 0x00FFFFFFFFFFFFFFull;
        w[0] = head | ((uint32_t)(hi >> 32) & 0x00FFFFFFu);
        w[1] = (uint32_t)hi;
        w[2] = (v.neg ? 0x80000000u : 0u) | ((uint32_t)((v.c - 14) & 0x7F) << 24) | (uint32_t)(lo >> 32);
        w[3] = (uint32_t)lo;
    }
}

static inline hfp_t hfp_zero(void) { hfp_t z = { false, 0, 0 }; return z; }

/* Normalise a fraction of nd digits and bring the characteristic into range. */
static inline hfp_t hfp_normalise(hfp_t v, unsigned nd, bool *ovf)
{
    if (v.f == 0u) return hfp_zero();
    while ((v.f >> (4u * nd - 4u)) == 0u) { v.f <<= 4; v.c--; }
    if (v.c < 0)   { *ovf = true; return hfp_zero(); }
    if (v.c > 127) { *ovf = true; v.c -= 128; }
    return v;
}

/* RAD's rules: align the smaller number keeping one guard digit, add, normalise, drop the guard digit. */
static inline hfp_t hfp_add(hfp_t a, hfp_t b, unsigned nd, bool *ovf)
{
    if (b.c > a.c) { hfp_t t = a; a = b; b = t; }
    const unsigned delta = (unsigned)(a.c - b.c);
    const hfp_u128 x = a.f << 4;
    const hfp_u128 y = delta > nd ? 0u : (b.f << 4) >> (4u * delta);
    hfp_t r = { a.neg, a.c, 0 };
    if (a.neg == b.neg)  r.f = x + y;
    else if (x >= y)     r.f = x - y;
    else                 { r.f = y - x; r.neg = b.neg; }
    if (r.f == 0u) return hfp_zero();
    if (r.f >> (4u * nd + 4u)) { r.f >>= 4; r.c++; }                  /* carry */
    while ((r.f >> (4u * nd)) == 0u) { r.f <<= 4; r.c--; }            /* nd + 1 digits, guard included */
    r.f >>= 4;
    if (r.c < 0)   { *ovf = true; return hfp_zero(); }
    if (r.c > 127) { *ovf = true; r.c -= 128; }
    return r;
}

/* Multiply two fractions of nd_in digits to one of nd_out (at most 2 * nd_in): exact when nd_out = 2 * nd_in. */
static inline hfp_t hfp_multiply(hfp_t a, hfp_t b, unsigned nd_in, unsigned nd_out, bool *ovf)
{
    if (a.f == 0u || b.f == 0u) return hfp_zero();
    /* the product as hex digits, least significant first: 56 of them hold 28 x 28 digits */
    unsigned d[57] = { 0 };
    for (unsigned i = 0; i < nd_in; i++)
        for (unsigned j = 0; j < nd_in; j++)
            d[i + j] += (unsigned)((a.f >> (4u * i)) & 0xFu) * (unsigned)((b.f >> (4u * j)) & 0xFu);
    for (unsigned i = 0; i < 56u; i++) { d[i + 1] += d[i] >> 4; d[i] &= 0xFu; }
    int top = (int)(2u * nd_in) - 1;
    hfp_t r = { a.neg != b.neg, a.c + b.c - 64, 0 };
    while (top > 0 && d[top] == 0u) { top--; r.c--; }
    for (int k = 0; k < (int)nd_out; k++)
        r.f = (r.f << 4) | (top - k >= 0 ? d[top - k] : 0u);
    if (r.c < 0)   { *ovf = true; return hfp_zero(); }
    if (r.c > 127) { *ovf = true; r.c -= 128; }
    return r;
}

/* num / den; the divisor's fraction must not be zero.  nn, nm, nq are the digit counts of the three numbers. */
static inline hfp_t hfp_divide(hfp_t num, unsigned nn, hfp_t den, unsigned nm, unsigned nq, bool *ovf)
{
    if (num.f == 0u) return hfp_zero();
    while ((num.f >> (4u * nn - 4u)) == 0u) { num.f <<= 4; num.c--; }
    while ((den.f >> (4u * nm - 4u)) == 0u) { den.f <<= 4; den.c--; }
    const hfp_u128 n = num.f << (4u * (28u - nn)), d = den.f << (4u * (28u - nm));
    hfp_u128 q = n / d, rem = n % d;                      /* the integer part is 0..15 */
    for (unsigned i = 0; i < 4u * nq; i++) {
        rem <<= 1; q <<= 1;
        if (rem >= d) { rem -= d; q |= 1u; }
    }
    hfp_t r = { num.neg != den.neg, num.c - den.c + 64, q };
    if (r.f >> (4u * nq)) { r.f >>= 4; r.c++; }
    if (r.c < 0)   { *ovf = true; return hfp_zero(); }
    if (r.c > 127) { *ovf = true; r.c -= 128; }
    return r;
}

/* Algebraic comparison: -1, 0 or 1. */
static inline int hfp_compare(hfp_t a, hfp_t b, unsigned nd)
{
    if (a.f) while ((a.f >> (4u * nd - 4u)) == 0u) { a.f <<= 4; a.c--; }
    if (b.f) while ((b.f >> (4u * nd - 4u)) == 0u) { b.f <<= 4; b.c--; }
    const int sa = a.f == 0u ? 0 : a.neg ? -1 : 1, sb = b.f == 0u ? 0 : b.neg ? -1 : 1;
    if (sa != sb) return sa < sb ? -1 : 1;
    if (sa == 0) return 0;
    int m = 0;
    if (a.c != b.c)      m = a.c < b.c ? -1 : 1;
    else if (a.f != b.f) m = a.f < b.f ? -1 : 1;
    return m * sa;
}
#endif
