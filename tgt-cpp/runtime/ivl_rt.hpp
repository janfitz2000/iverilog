#ifndef IVL_RT_HPP
#define IVL_RT_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <set>
#include <string>
#include <utility>
#include <vector>

struct fstWriterContext;
struct lt_trace;
struct lxt2_wr_trace;

namespace ivl_rt {

// 4-state bit encoding matching Icarus Verilog:
// 0 = (a=0, b=0), 1 = (a=1, b=0), Z = (a=0, b=1), X = (a=1, b=1)
static constexpr uint8_t BIT4_0 = 0;
static constexpr uint8_t BIT4_1 = 1;
static constexpr uint8_t BIT4_Z = 2;
static constexpr uint8_t BIT4_X = 3;

static inline bool is_posedge(uint8_t prev, uint8_t cur) noexcept {
    return (prev == BIT4_0 && cur != BIT4_0) || (cur == BIT4_1 && prev != BIT4_1);
}
static inline bool is_negedge(uint8_t prev, uint8_t cur) noexcept {
    return (prev == BIT4_1 && cur != BIT4_1) || (cur == BIT4_0 && prev != BIT4_0);
}
static inline bool is_edge(uint8_t prev, uint8_t cur) noexcept {
    return is_posedge(prev, cur) || is_negedge(prev, cur);
}

// ---------------------------------------------------------------------------
// Fixed-width 4-state vector Vec4<W> (zero heap allocation)
// ---------------------------------------------------------------------------
template <unsigned W, bool Narrow = (W <= 64)>
struct Vec4;

template <unsigned W>
struct Vec4<W, true> {
    static constexpr unsigned WIDTH = W;
    static constexpr unsigned NW = 1;
    static constexpr uint64_t MASK = (W == 64) ? ~0ULL : ((1ULL << W) - 1ULL);
    static constexpr uint64_t SIGN_BIT = 1ULL << (W - 1);

    uint64_t a;
    uint64_t b;

    static constexpr Vec4 zero() noexcept { return {0ULL, 0ULL}; }
    static constexpr Vec4 all_x() noexcept { return {MASK, MASK}; }
    static constexpr Vec4 all_z() noexcept { return {0ULL, MASK}; }
    static constexpr Vec4 from_u64(uint64_t v) noexcept { return {v & MASK, 0ULL}; }
    static constexpr Vec4 from_raw(uint64_t a0, uint64_t b0) noexcept {
        return {a0 & MASK, b0 & MASK};
    }
    static constexpr Vec4 from_bit4(uint8_t v) noexcept {
        return {uint64_t(v & 1U) & MASK, uint64_t((v >> 1) & 1U) & MASK};
    }

    constexpr bool is_2state() const noexcept { return b == 0; }
    constexpr bool has_xz() const noexcept { return b != 0; }
    constexpr bool is_true() const noexcept { return (a & ~b) != 0; }
    constexpr bool eeq(const Vec4& o) const noexcept { return a == o.a && b == o.b; }
    constexpr uint8_t bit0() const noexcept {
        return uint8_t((a & 1ULL) | ((b & 1ULL) << 1));
    }
    constexpr uint8_t get_bit(unsigned idx) const noexcept {
        if (idx >= W) return BIT4_X;
        return uint8_t(((a >> idx) & 1ULL) | (((b >> idx) & 1ULL) << 1));
    }
    constexpr void set_bit(unsigned idx, uint8_t v) noexcept {
        if (idx >= W) return;
        uint64_t m = 1ULL << idx;
        a = (a & ~m) | (uint64_t(v & 1U) << idx);
        b = (b & ~m) | (uint64_t((v >> 1) & 1U) << idx);
    }
    constexpr uint64_t to_u64() const noexcept { return a & ~b; }
    constexpr int64_t to_i64_signed() const noexcept {
        uint64_t v = a & MASK;
        if constexpr (W < 64) {
            if (v & SIGN_BIT) v |= ~MASK;
        }
        return static_cast<int64_t>(v);
    }

    constexpr Vec4 bit_not() const noexcept { return {(~a | b) & MASK, b}; }
    constexpr Vec4 buf_z2x() const noexcept { return {(a | b) & MASK, b}; }
    constexpr Vec4 cast_bool() const noexcept { return {(a & ~b) & MASK, 0ULL}; }

    constexpr Vec4 bit_and(const Vec4& y) const noexcept {
        uint64_t nb = (a | b) & (y.a | y.b) & (b | y.b);
        return {((a & y.a) | nb) & MASK, nb & MASK};
    }
    constexpr Vec4 bit_or(const Vec4& y) const noexcept {
        uint64_t nb = (b | y.b) & ~((a & ~b) | (y.a & ~y.b));
        return {((a | y.a) | nb) & MASK, nb & MASK};
    }
    constexpr Vec4 bit_xor(const Vec4& y) const noexcept {
        uint64_t nb = b | y.b;
        return {((a ^ y.a) | nb) & MASK, nb & MASK};
    }
    constexpr Vec4 bit_nand(const Vec4& y) const noexcept { return bit_and(y).bit_not(); }
    constexpr Vec4 bit_nor(const Vec4& y) const noexcept { return bit_or(y).bit_not(); }
    constexpr Vec4 bit_xnor(const Vec4& y) const noexcept { return bit_xor(y).bit_not(); }

    constexpr Vec4<1> red_or() const noexcept {
        if ((a & ~b) != 0) return {1ULL, 0ULL};
        if (b != 0) return {1ULL, 1ULL};
        return {0ULL, 0ULL};
    }
    constexpr Vec4<1> red_and() const noexcept {
        if ((~a & ~b & MASK) != 0) return {0ULL, 0ULL};
        if (b != 0) return {1ULL, 1ULL};
        return {1ULL, 0ULL};
    }
    constexpr Vec4<1> red_xor() const noexcept {
        if (b != 0) return {1ULL, 1ULL};
        return {uint64_t(__builtin_parityll(a)), 0ULL};
    }
    constexpr Vec4<1> red_nor() const noexcept { return red_or().bit_not(); }
    constexpr Vec4<1> red_nand() const noexcept { return red_and().bit_not(); }
    constexpr Vec4<1> red_xnor() const noexcept { return red_xor().bit_not(); }

    constexpr Vec4 add(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0, 0)) return all_x();
        return {(a + y.a) & MASK, 0ULL};
    }
    constexpr Vec4 sub(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0, 0)) return all_x();
        return {(a - y.a) & MASK, 0ULL};
    }
    constexpr Vec4 mul(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0, 0)) return all_x();
        return {(a * y.a) & MASK, 0ULL};
    }
    constexpr Vec4 neg() const noexcept {
        if (__builtin_expect(b != 0, 0)) return all_x();
        return {(0ULL - a) & MASK, 0ULL};
    }
    constexpr Vec4 abs_s() const noexcept {
        if (__builtin_expect(b != 0, 0)) return all_x();
        if (a & SIGN_BIT) return {(0ULL - a) & MASK, 0ULL};
        return {a, 0ULL};
    }
    constexpr Vec4 div_u(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0 || y.a == 0, 0)) return all_x();
        return {(a / y.a) & MASK, 0ULL};
    }
    constexpr Vec4 mod_u(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0 || y.a == 0, 0)) return all_x();
        return {(a % y.a) & MASK, 0ULL};
    }
    constexpr Vec4 div_s(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0 || y.a == 0, 0)) return all_x();
        int64_t lv = to_i64_signed();
        int64_t rv = y.to_i64_signed();
        if (lv == INT64_MIN && rv == -1) return {uint64_t(INT64_MIN) & MASK, 0ULL};
        return {uint64_t(lv / rv) & MASK, 0ULL};
    }
    constexpr Vec4 mod_s(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0 || y.a == 0, 0)) return all_x();
        int64_t lv = to_i64_signed();
        int64_t rv = y.to_i64_signed();
        if (lv == INT64_MIN && rv == -1) return zero();
        return {uint64_t(lv % rv) & MASK, 0ULL};
    }
    constexpr Vec4 pow_u(uint64_t exp, bool exp_xz) const noexcept {
        if (__builtin_expect(b != 0 || exp_xz, 0)) return all_x();
        uint64_t res = 1ULL, base = a;
        while (exp > 0) {
            if (exp & 1ULL) res = (res * base) & MASK;
            base = (base * base) & MASK;
            exp >>= 1;
        }
        return {res & MASK, 0ULL};
    }
    constexpr Vec4 pow_s(int64_t exp, bool exp_xz, bool base_signed) const noexcept {
        if (__builtin_expect(b != 0 || exp_xz, 0)) return all_x();
        if (exp == 0) return from_u64(1ULL);
        if (exp < 0) {
            int64_t bv = base_signed ? to_i64_signed() : int64_t(a);
            if (bv == 0) return all_x();
            if (bv == 1) return from_u64(1ULL);
            if (base_signed && bv == -1) return (exp & 1) ? from_u64(~0ULL) : from_u64(1ULL);
            return zero();
        }
        return pow_u(uint64_t(exp), false);
    }

    constexpr Vec4 shl(uint64_t s, bool s_xz) const noexcept {
        if (__builtin_expect(s_xz, 0)) return all_x();
        if (s == 0) return *this;
        if (s >= W) return zero();
        return {(a << s) & MASK, (b << s) & MASK};
    }
    constexpr Vec4 shr_u(uint64_t s, bool s_xz) const noexcept {
        if (__builtin_expect(s_xz, 0)) return all_x();
        if (s == 0) return *this;
        if (s >= W) return zero();
        return {a >> s, b >> s};
    }
    constexpr Vec4 shr_s(uint64_t s, bool s_xz) const noexcept {
        if (__builtin_expect(s_xz, 0)) return all_x();
        if (s == 0) return *this;
        uint64_t sa = (a & SIGN_BIT) ? MASK : 0ULL;
        uint64_t sb = (b & SIGN_BIT) ? MASK : 0ULL;
        if (s >= W) return {sa, sb};
        uint64_t fill_mask = MASK ^ (MASK >> s);
        return {(a >> s) | (sa & fill_mask), (b >> s) | (sb & fill_mask)};
    }

    constexpr Vec4<1> ceq(const Vec4& y) const noexcept { return {uint64_t(a == y.a && b == y.b), 0ULL}; }
    constexpr Vec4<1> cne(const Vec4& y) const noexcept { return {uint64_t(a != y.a || b != y.b), 0ULL}; }
    constexpr Vec4<1> eq(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) == 0, 1)) return {uint64_t(a == y.a), 0ULL};
        uint64_t known_diff = (a ^ y.a) & (~b) & (~y.b) & MASK;
        if (known_diff != 0) return {0ULL, 0ULL};
        return {1ULL, 1ULL};
    }
    constexpr Vec4<1> ne(const Vec4& y) const noexcept { return eq(y).bit_not(); }
    constexpr Vec4<1> weq(const Vec4& y) const noexcept {
        uint64_t care = (~y.b) & MASK;
        uint64_t known_diff = (a ^ y.a) & care & (~b);
        if (known_diff != 0) return {0ULL, 0ULL};
        if ((b & care) != 0) return {1ULL, 1ULL};
        return {1ULL, 0ULL};
    }
    constexpr Vec4<1> wne(const Vec4& y) const noexcept { return weq(y).bit_not(); }
    constexpr Vec4<1> lt_u(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0, 0)) return {1ULL, 1ULL};
        return {uint64_t(a < y.a), 0ULL};
    }
    constexpr Vec4<1> le_u(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0, 0)) return {1ULL, 1ULL};
        return {uint64_t(a <= y.a), 0ULL};
    }
    constexpr Vec4<1> gt_u(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0, 0)) return {1ULL, 1ULL};
        return {uint64_t(a > y.a), 0ULL};
    }
    constexpr Vec4<1> ge_u(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0, 0)) return {1ULL, 1ULL};
        return {uint64_t(a >= y.a), 0ULL};
    }
    constexpr Vec4<1> lt_s(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0, 0)) return {1ULL, 1ULL};
        return {uint64_t(to_i64_signed() < y.to_i64_signed()), 0ULL};
    }
    constexpr Vec4<1> le_s(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0, 0)) return {1ULL, 1ULL};
        return {uint64_t(to_i64_signed() <= y.to_i64_signed()), 0ULL};
    }
    constexpr Vec4<1> gt_s(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0, 0)) return {1ULL, 1ULL};
        return {uint64_t(to_i64_signed() > y.to_i64_signed()), 0ULL};
    }
    constexpr Vec4<1> ge_s(const Vec4& y) const noexcept {
        if (__builtin_expect((b | y.b) != 0, 0)) return {1ULL, 1ULL};
        return {uint64_t(to_i64_signed() >= y.to_i64_signed()), 0ULL};
    }

    constexpr bool casez_match(const Vec4& item) const noexcept {
        uint64_t wild = ((~a & b) | (~item.a & item.b)) & MASK;
        uint64_t care = (~wild) & MASK;
        return (((a ^ item.a) | (b ^ item.b)) & care) == 0;
    }
    constexpr bool casex_match(const Vec4& item) const noexcept {
        uint64_t wild = (b | item.b) & MASK;
        uint64_t care = (~wild) & MASK;
        return ((a ^ item.a) & care) == 0;
    }

    constexpr Vec4 resolve_wand(const Vec4& y) const noexcept {
        uint64_t xz = (~a & b) & MASK;
        uint64_t yz = (~y.a & y.b) & MASK;
        Vec4 band = bit_and(y);
        uint64_t both = (~xz & ~yz) & MASK;
        uint64_t na = (xz & y.a) | ((yz & ~xz) & a) | (both & band.a);
        uint64_t nb = (xz & y.b) | ((yz & ~xz) & b) | (both & band.b);
        return {na & MASK, nb & MASK};
    }
    constexpr Vec4 resolve_wor(const Vec4& y) const noexcept {
        uint64_t xz = (~a & b) & MASK;
        uint64_t yz = (~y.a & y.b) & MASK;
        Vec4 bor = bit_or(y);
        uint64_t both = (~xz & ~yz) & MASK;
        uint64_t na = (xz & y.a) | ((yz & ~xz) & a) | (both & bor.a);
        uint64_t nb = (xz & y.b) | ((yz & ~xz) & b) | (both & bor.b);
        return {na & MASK, nb & MASK};
    }
};

// Wide specialization (W > 64)
template <unsigned W>
struct Vec4<W, false> {
    static constexpr unsigned WIDTH = W;
    static constexpr unsigned NW = (W + 63) / 64;
    static constexpr unsigned TOP_BITS = (W % 64 == 0) ? 64 : (W % 64);
    static constexpr uint64_t TOP_MASK = (TOP_BITS == 64) ? ~0ULL : ((1ULL << TOP_BITS) - 1ULL);
    static constexpr uint64_t SIGN_BIT = 1ULL << (TOP_BITS - 1);

    uint64_t a[NW];
    uint64_t b[NW];

    static constexpr Vec4 zero() noexcept {
        Vec4 r{};
        return r;
    }
    static constexpr Vec4 all_x() noexcept {
        Vec4 r{};
        for (unsigned i = 0; i + 1 < NW; ++i) { r.a[i] = ~0ULL; r.b[i] = ~0ULL; }
        r.a[NW - 1] = TOP_MASK;
        r.b[NW - 1] = TOP_MASK;
        return r;
    }
    static constexpr Vec4 all_z() noexcept {
        Vec4 r{};
        for (unsigned i = 0; i + 1 < NW; ++i) { r.a[i] = 0ULL; r.b[i] = ~0ULL; }
        r.a[NW - 1] = 0ULL;
        r.b[NW - 1] = TOP_MASK;
        return r;
    }
    static constexpr Vec4 from_u64(uint64_t v) noexcept {
        Vec4 r{};
        r.a[0] = v;
        return r;
    }
    static Vec4 from_words(const uint64_t* ap, const uint64_t* bp) noexcept {
        Vec4 r{};
        for (unsigned i = 0; i < NW; ++i) { r.a[i] = ap[i]; r.b[i] = bp[i]; }
        r.a[NW - 1] &= TOP_MASK;
        r.b[NW - 1] &= TOP_MASK;
        return r;
    }

    constexpr bool is_2state() const noexcept {
        uint64_t acc = 0;
        for (unsigned i = 0; i < NW; ++i) acc |= b[i];
        return acc == 0;
    }
    constexpr bool has_xz() const noexcept { return !is_2state(); }
    constexpr bool is_true() const noexcept {
        uint64_t acc = 0;
        for (unsigned i = 0; i < NW; ++i) acc |= (a[i] & ~b[i]);
        return acc != 0;
    }
    constexpr bool eeq(const Vec4& o) const noexcept {
        for (unsigned i = 0; i < NW; ++i) {
            if (a[i] != o.a[i] || b[i] != o.b[i]) return false;
        }
        return true;
    }
    constexpr uint8_t bit0() const noexcept {
        return uint8_t((a[0] & 1ULL) | ((b[0] & 1ULL) << 1));
    }
    constexpr uint8_t get_bit(unsigned idx) const noexcept {
        if (idx >= W) return BIT4_X;
        unsigned w = idx >> 6, bit = idx & 63;
        return uint8_t(((a[w] >> bit) & 1ULL) | (((b[w] >> bit) & 1ULL) << 1));
    }
    constexpr void set_bit(unsigned idx, uint8_t v) noexcept {
        if (idx >= W) return;
        unsigned w = idx >> 6, bit = idx & 63;
        uint64_t m = 1ULL << bit;
        a[w] = (a[w] & ~m) | (uint64_t(v & 1U) << bit);
        b[w] = (b[w] & ~m) | (uint64_t((v >> 1) & 1U) << bit);
    }
    constexpr uint64_t to_u64() const noexcept { return a[0] & ~b[0]; }
    constexpr int64_t to_i64_signed() const noexcept { return static_cast<int64_t>(a[0]); }

    constexpr Vec4 bit_not() const noexcept {
        Vec4 r{};
        for (unsigned i = 0; i < NW; ++i) { r.b[i] = b[i]; r.a[i] = ~a[i] | b[i]; }
        r.a[NW - 1] &= TOP_MASK;
        return r;
    }
    constexpr Vec4 buf_z2x() const noexcept {
        Vec4 r{};
        for (unsigned i = 0; i < NW; ++i) { r.a[i] = a[i] | b[i]; r.b[i] = b[i]; }
        return r;
    }
    constexpr Vec4 cast_bool() const noexcept {
        Vec4 r{};
        for (unsigned i = 0; i < NW; ++i) { r.a[i] = a[i] & ~b[i]; r.b[i] = 0ULL; }
        return r;
    }
    constexpr Vec4 bit_and(const Vec4& y) const noexcept {
        Vec4 r{};
        for (unsigned i = 0; i < NW; ++i) {
            uint64_t nb = (a[i] | b[i]) & (y.a[i] | y.b[i]) & (b[i] | y.b[i]);
            r.a[i] = (a[i] & y.a[i]) | nb;
            r.b[i] = nb;
        }
        return r;
    }
    constexpr Vec4 bit_or(const Vec4& y) const noexcept {
        Vec4 r{};
        for (unsigned i = 0; i < NW; ++i) {
            uint64_t nb = (b[i] | y.b[i]) & ~((a[i] & ~b[i]) | (y.a[i] & ~y.b[i]));
            r.a[i] = (a[i] | y.a[i]) | nb;
            r.b[i] = nb;
        }
        return r;
    }
    constexpr Vec4 bit_xor(const Vec4& y) const noexcept {
        Vec4 r{};
        for (unsigned i = 0; i < NW; ++i) {
            uint64_t nb = b[i] | y.b[i];
            r.a[i] = (a[i] ^ y.a[i]) | nb;
            r.b[i] = nb;
        }
        return r;
    }
    constexpr Vec4 bit_nand(const Vec4& y) const noexcept { return bit_and(y).bit_not(); }
    constexpr Vec4 bit_nor(const Vec4& y) const noexcept { return bit_or(y).bit_not(); }
    constexpr Vec4 bit_xnor(const Vec4& y) const noexcept { return bit_xor(y).bit_not(); }

    constexpr Vec4<1> red_or() const noexcept {
        uint64_t ones = 0, xzs = 0;
        for (unsigned i = 0; i < NW; ++i) { ones |= (a[i] & ~b[i]); xzs |= b[i]; }
        if (ones) return {1ULL, 0ULL};
        if (xzs) return {1ULL, 1ULL};
        return {0ULL, 0ULL};
    }
    constexpr Vec4<1> red_and() const noexcept {
        uint64_t zeros = 0, xzs = 0;
        for (unsigned i = 0; i + 1 < NW; ++i) { zeros |= (~a[i] & ~b[i]); xzs |= b[i]; }
        zeros |= (~a[NW - 1] & ~b[NW - 1] & TOP_MASK);
        xzs |= b[NW - 1];
        if (zeros) return {0ULL, 0ULL};
        if (xzs) return {1ULL, 1ULL};
        return {1ULL, 0ULL};
    }
    constexpr Vec4<1> red_xor() const noexcept {
        uint64_t xzs = 0, xacc = 0;
        for (unsigned i = 0; i < NW; ++i) { xzs |= b[i]; xacc ^= a[i]; }
        if (xzs) return {1ULL, 1ULL};
        return {uint64_t(__builtin_parityll(xacc)), 0ULL};
    }
    constexpr Vec4<1> red_nor() const noexcept { return red_or().bit_not(); }
    constexpr Vec4<1> red_nand() const noexcept { return red_and().bit_not(); }
    constexpr Vec4<1> red_xnor() const noexcept { return red_xor().bit_not(); }

    Vec4 add(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz(), 0)) return all_x();
        __extension__ using u128 = unsigned __int128;
        Vec4 r{};
        u128 carry = 0;
        for (unsigned i = 0; i < NW; ++i) {
            u128 sum = u128(a[i]) + y.a[i] + carry;
            r.a[i] = uint64_t(sum);
            carry = sum >> 64;
        }
        r.a[NW - 1] &= TOP_MASK;
        return r;
    }
    Vec4 sub(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz(), 0)) return all_x();
        __extension__ using u128 = unsigned __int128;
        Vec4 r{};
        u128 borrow = 0;
        for (unsigned i = 0; i < NW; ++i) {
            u128 lhs = a[i];
            u128 rhs = u128(y.a[i]) + borrow;
            r.a[i] = uint64_t(lhs - rhs);
            borrow = (lhs < rhs) ? 1 : 0;
        }
        r.a[NW - 1] &= TOP_MASK;
        return r;
    }
    Vec4 mul(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz(), 0)) return all_x();
        __extension__ using u128 = unsigned __int128;
        Vec4 r{};
        for (unsigned i = 0; i < NW; ++i) {
            u128 carry = 0;
            for (unsigned j = 0; i + j < NW; ++j) {
                u128 cur = u128(r.a[i + j]) + u128(a[i]) * y.a[j] + carry;
                r.a[i + j] = uint64_t(cur);
                carry = cur >> 64;
            }
        }
        r.a[NW - 1] &= TOP_MASK;
        return r;
    }
    Vec4 neg() const noexcept { return zero().sub(*this); }
    Vec4 abs_s() const noexcept {
        if (__builtin_expect(has_xz(), 0)) return all_x();
        return (a[NW - 1] & SIGN_BIT) ? neg() : *this;
    }
    static bool u_is_zero(const Vec4& v) noexcept {
        uint64_t acc = 0;
        for (unsigned i = 0; i < NW; ++i) acc |= v.a[i];
        return acc == 0;
    }
    static int u_cmp(const Vec4& x, const Vec4& y) noexcept {
        for (int i = int(NW) - 1; i >= 0; --i) {
            if (x.a[i] < y.a[i]) return -1;
            if (x.a[i] > y.a[i]) return 1;
        }
        return 0;
    }
    static void u_divmod(const Vec4& num, const Vec4& den, Vec4& q, Vec4& rem) noexcept {
        q = zero();
        rem = zero();
        for (int bit = int(W) - 1; bit >= 0; --bit) {
            uint64_t overflow_bit = (rem.a[NW - 1] >> (TOP_BITS - 1)) & 1ULL;
            // rem = (rem << 1) | num[bit]
            uint64_t carry = (num.a[bit >> 6] >> (bit & 63)) & 1ULL;
            for (unsigned i = 0; i < NW; ++i) {
                uint64_t next_c = rem.a[i] >> 63;
                rem.a[i] = (rem.a[i] << 1) | carry;
                carry = next_c;
            }
            rem.a[NW - 1] &= TOP_MASK;
            if (overflow_bit || u_cmp(rem, den) >= 0) {
                rem = rem.sub(den);
                q.a[bit >> 6] |= (1ULL << (bit & 63));
            }
        }
    }
    Vec4 div_u(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz() || u_is_zero(y), 0)) return all_x();
        Vec4 q, rem;
        u_divmod(*this, y, q, rem);
        return q;
    }
    Vec4 mod_u(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz() || u_is_zero(y), 0)) return all_x();
        Vec4 q, rem;
        u_divmod(*this, y, q, rem);
        return rem;
    }
    Vec4 div_s(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz() || u_is_zero(y), 0)) return all_x();
        bool ln = (a[NW - 1] & SIGN_BIT) != 0;
        bool rn = (y.a[NW - 1] & SIGN_BIT) != 0;
        Vec4 lv = ln ? neg() : *this;
        Vec4 rv = rn ? y.neg() : y;
        Vec4 q, rem;
        u_divmod(lv, rv, q, rem);
        return (ln ^ rn) ? q.neg() : q;
    }
    Vec4 mod_s(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz() || u_is_zero(y), 0)) return all_x();
        bool ln = (a[NW - 1] & SIGN_BIT) != 0;
        bool rn = (y.a[NW - 1] & SIGN_BIT) != 0;
        Vec4 lv = ln ? neg() : *this;
        Vec4 rv = rn ? y.neg() : y;
        Vec4 q, rem;
        u_divmod(lv, rv, q, rem);
        return ln ? rem.neg() : rem;
    }
    Vec4 pow_u(uint64_t exp, bool exp_xz) const noexcept {
        if (__builtin_expect(has_xz() || exp_xz, 0)) return all_x();
        Vec4 res = from_u64(1ULL), base = *this;
        while (exp > 0) {
            if (exp & 1ULL) res = res.mul(base);
            base = base.mul(base);
            exp >>= 1;
        }
        return res;
    }
    Vec4 pow_s(int64_t exp, bool exp_xz, bool base_signed) const noexcept {
        if (__builtin_expect(has_xz() || exp_xz, 0)) return all_x();
        if (exp == 0) return from_u64(1ULL);
        if (exp < 0) {
            if (u_is_zero(*this)) return all_x();
            if (u_cmp(*this, from_u64(1ULL)) == 0) return from_u64(1ULL);
            if (base_signed && u_cmp(*this, zero().sub(from_u64(1ULL))) == 0)
                return (exp & 1) ? zero().sub(from_u64(1ULL)) : from_u64(1ULL);
            return zero();
        }
        return pow_u(uint64_t(exp), false);
    }

    Vec4 shl(uint64_t s, bool s_xz) const noexcept {
        if (__builtin_expect(s_xz, 0)) return all_x();
        if (s == 0) return *this;
        if (s >= W) return zero();
        Vec4 r{};
        unsigned ws = unsigned(s >> 6), bs = unsigned(s & 63);
        for (unsigned i = ws; i < NW; ++i) {
            uint64_t la = a[i - ws], lb = b[i - ws];
            if (bs == 0) {
                r.a[i] = la;
                r.b[i] = lb;
            } else {
                uint64_t pa = (i > ws) ? (a[i - ws - 1] >> (64 - bs)) : 0ULL;
                uint64_t pb = (i > ws) ? (b[i - ws - 1] >> (64 - bs)) : 0ULL;
                r.a[i] = (la << bs) | pa;
                r.b[i] = (lb << bs) | pb;
            }
        }
        r.a[NW - 1] &= TOP_MASK;
        r.b[NW - 1] &= TOP_MASK;
        return r;
    }
    Vec4 shr_u(uint64_t s, bool s_xz) const noexcept {
        if (__builtin_expect(s_xz, 0)) return all_x();
        if (s == 0) return *this;
        if (s >= W) return zero();
        Vec4 r{};
        unsigned ws = unsigned(s >> 6), bs = unsigned(s & 63);
        for (unsigned i = 0; i + ws < NW; ++i) {
            uint64_t la = a[i + ws], lb = b[i + ws];
            if (bs == 0) {
                r.a[i] = la;
                r.b[i] = lb;
            } else {
                uint64_t na = (i + ws + 1 < NW) ? (a[i + ws + 1] << (64 - bs)) : 0ULL;
                uint64_t nb = (i + ws + 1 < NW) ? (b[i + ws + 1] << (64 - bs)) : 0ULL;
                r.a[i] = (la >> bs) | na;
                r.b[i] = (lb >> bs) | nb;
            }
        }
        return r;
    }
    Vec4 shr_s(uint64_t s, bool s_xz) const noexcept {
        if (__builtin_expect(s_xz, 0)) return all_x();
        if (s == 0) return *this;
        uint64_t sa = (a[NW - 1] & SIGN_BIT) ? ~0ULL : 0ULL;
        uint64_t sb = (b[NW - 1] & SIGN_BIT) ? ~0ULL : 0ULL;
        if (s >= W) {
            Vec4 r{};
            for (unsigned i = 0; i < NW; ++i) { r.a[i] = sa; r.b[i] = sb; }
            r.a[NW - 1] &= TOP_MASK;
            r.b[NW - 1] &= TOP_MASK;
            return r;
        }
        Vec4 r = shr_u(s, false);
        unsigned start = W - unsigned(s);
        unsigned sw = start >> 6, sbit = start & 63;
        if (sbit != 0) {
            uint64_t fm = ~((1ULL << sbit) - 1ULL);
            r.a[sw] |= (sa & fm);
            r.b[sw] |= (sb & fm);
            sw += 1;
        }
        for (unsigned i = sw; i < NW; ++i) { r.a[i] = sa; r.b[i] = sb; }
        r.a[NW - 1] &= TOP_MASK;
        r.b[NW - 1] &= TOP_MASK;
        return r;
    }

    constexpr Vec4<1> ceq(const Vec4& y) const noexcept { return {uint64_t(eeq(y)), 0ULL}; }
    constexpr Vec4<1> cne(const Vec4& y) const noexcept { return {uint64_t(!eeq(y)), 0ULL}; }
    constexpr Vec4<1> eq(const Vec4& y) const noexcept {
        uint64_t xzs = 0;
        for (unsigned i = 0; i < NW; ++i) {
            uint64_t m = (i + 1 == NW) ? TOP_MASK : ~0ULL;
            uint64_t known_diff = (a[i] ^ y.a[i]) & (~b[i]) & (~y.b[i]) & m;
            if (known_diff != 0) return {0ULL, 0ULL};
            xzs |= (b[i] | y.b[i]);
        }
        if (xzs != 0) return {1ULL, 1ULL};
        return {1ULL, 0ULL};
    }
    constexpr Vec4<1> ne(const Vec4& y) const noexcept { return eq(y).bit_not(); }
    constexpr Vec4<1> weq(const Vec4& y) const noexcept {
        uint64_t xzs = 0;
        for (unsigned i = 0; i < NW; ++i) {
            uint64_t m = (i + 1 == NW) ? TOP_MASK : ~0ULL;
            uint64_t care = (~y.b[i]) & m;
            uint64_t known_diff = (a[i] ^ y.a[i]) & care & (~b[i]);
            if (known_diff != 0) return {0ULL, 0ULL};
            xzs |= (b[i] & care);
        }
        if (xzs != 0) return {1ULL, 1ULL};
        return {1ULL, 0ULL};
    }
    constexpr Vec4<1> wne(const Vec4& y) const noexcept { return weq(y).bit_not(); }
    Vec4<1> lt_u(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz(), 0)) return {1ULL, 1ULL};
        return {uint64_t(u_cmp(*this, y) < 0), 0ULL};
    }
    Vec4<1> le_u(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz(), 0)) return {1ULL, 1ULL};
        return {uint64_t(u_cmp(*this, y) <= 0), 0ULL};
    }
    Vec4<1> gt_u(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz(), 0)) return {1ULL, 1ULL};
        return {uint64_t(u_cmp(*this, y) > 0), 0ULL};
    }
    Vec4<1> ge_u(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz(), 0)) return {1ULL, 1ULL};
        return {uint64_t(u_cmp(*this, y) >= 0), 0ULL};
    }
    int s_cmp(const Vec4& y) const noexcept {
        bool ln = (a[NW - 1] & SIGN_BIT) != 0;
        bool rn = (y.a[NW - 1] & SIGN_BIT) != 0;
        if (ln != rn) return ln ? -1 : 1;
        return u_cmp(*this, y);
    }
    Vec4<1> lt_s(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz(), 0)) return {1ULL, 1ULL};
        return {uint64_t(s_cmp(y) < 0), 0ULL};
    }
    Vec4<1> le_s(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz(), 0)) return {1ULL, 1ULL};
        return {uint64_t(s_cmp(y) <= 0), 0ULL};
    }
    Vec4<1> gt_s(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz(), 0)) return {1ULL, 1ULL};
        return {uint64_t(s_cmp(y) > 0), 0ULL};
    }
    Vec4<1> ge_s(const Vec4& y) const noexcept {
        if (__builtin_expect(has_xz() || y.has_xz(), 0)) return {1ULL, 1ULL};
        return {uint64_t(s_cmp(y) >= 0), 0ULL};
    }

    constexpr bool casez_match(const Vec4& item) const noexcept {
        for (unsigned i = 0; i < NW; ++i) {
            uint64_t m = (i + 1 == NW) ? TOP_MASK : ~0ULL;
            uint64_t wild = ((~a[i] & b[i]) | (~item.a[i] & item.b[i])) & m;
            uint64_t care = (~wild) & m;
            if ((((a[i] ^ item.a[i]) | (b[i] ^ item.b[i])) & care) != 0) return false;
        }
        return true;
    }
    constexpr bool casex_match(const Vec4& item) const noexcept {
        for (unsigned i = 0; i < NW; ++i) {
            uint64_t m = (i + 1 == NW) ? TOP_MASK : ~0ULL;
            uint64_t wild = (b[i] | item.b[i]) & m;
            uint64_t care = (~wild) & m;
            if (((a[i] ^ item.a[i]) & care) != 0) return false;
        }
        return true;
    }

    Vec4 resolve_wand(const Vec4& y) const noexcept {
        Vec4 r{};
        Vec4 band = bit_and(y);
        for (unsigned i = 0; i < NW; ++i) {
            uint64_t m = (i + 1 == NW) ? TOP_MASK : ~0ULL;
            uint64_t xz = (~a[i] & b[i]) & m;
            uint64_t yz = (~y.a[i] & y.b[i]) & m;
            uint64_t both = (~xz & ~yz) & m;
            r.a[i] = ((xz & y.a[i]) | ((yz & ~xz) & a[i]) | (both & band.a[i])) & m;
            r.b[i] = ((xz & y.b[i]) | ((yz & ~xz) & b[i]) | (both & band.b[i])) & m;
        }
        return r;
    }
    Vec4 resolve_wor(const Vec4& y) const noexcept {
        Vec4 r{};
        Vec4 bor = bit_or(y);
        for (unsigned i = 0; i < NW; ++i) {
            uint64_t m = (i + 1 == NW) ? TOP_MASK : ~0ULL;
            uint64_t xz = (~a[i] & b[i]) & m;
            uint64_t yz = (~y.a[i] & y.b[i]) & m;
            uint64_t both = (~xz & ~yz) & m;
            r.a[i] = ((xz & y.a[i]) | ((yz & ~xz) & a[i]) | (both & bor.a[i])) & m;
            r.b[i] = ((xz & y.b[i]) | ((yz & ~xz) & b[i]) | (both & bor.b[i])) & m;
        }
        return r;
    }
};

// ---------------------------------------------------------------------------
// Generic Vec4 helpers: mux_blend, pad_u/pad_s, slice, part_select, concat, etc.
// ---------------------------------------------------------------------------
template <unsigned W>
inline uint64_t vec_word_a(const Vec4<W>& v, unsigned i) noexcept {
    if constexpr (W <= 64) return (i == 0) ? v.a : 0ULL;
    else return (i < Vec4<W>::NW) ? v.a[i] : 0ULL;
}
template <unsigned W>
inline uint64_t vec_word_b(const Vec4<W>& v, unsigned i) noexcept {
    if constexpr (W <= 64) return (i == 0) ? v.b : 0ULL;
    else return (i < Vec4<W>::NW) ? v.b[i] : 0ULL;
}
template <unsigned W>
inline uint64_t& vec_word_a_mut(Vec4<W>& v, unsigned i) noexcept {
    if constexpr (W <= 64) return v.a;
    else return v.a[i];
}
template <unsigned W>
inline uint64_t& vec_word_b_mut(Vec4<W>& v, unsigned i) noexcept {
    if constexpr (W <= 64) return v.b;
    else return v.b[i];
}
template <unsigned W>
inline void vec_mask_top(Vec4<W>& v) noexcept {
    if constexpr (W <= 64) { v.a &= Vec4<W>::MASK; v.b &= Vec4<W>::MASK; }
    else { v.a[Vec4<W>::NW - 1] &= Vec4<W>::TOP_MASK; v.b[Vec4<W>::NW - 1] &= Vec4<W>::TOP_MASK; }
}

template <unsigned W>
inline uint64_t vec4_to_index(const Vec4<W>& v) noexcept {
    if constexpr (W <= 64) return v.a;
    else {
        for (unsigned i = 1; i < Vec4<W>::NW; ++i) {
            if (v.a[i] != 0) return ~0ULL;
        }
        return v.a[0];
    }
}

template <unsigned W>
inline int64_t vec4_to_part_off(const Vec4<W>& v, bool is_signed) noexcept {
    if (is_signed) {
        if constexpr (W <= 64) return v.to_i64_signed();
        else {
            bool neg = (v.a[Vec4<W>::NW - 1] & Vec4<W>::SIGN_BIT) != 0;
            uint64_t expected = neg ? ~0ULL : 0ULL;
            for (unsigned i = 1; i + 1 < Vec4<W>::NW; ++i) {
                if (v.a[i] != expected) return neg ? (INT64_MIN / 2) : (INT64_MAX / 2);
            }
            uint64_t top_exp = expected & Vec4<W>::TOP_MASK;
            if (v.a[Vec4<W>::NW - 1] != top_exp || ((v.a[0] >> 63) != uint64_t(neg))) {
                return neg ? (INT64_MIN / 2) : (INT64_MAX / 2);
            }
            return static_cast<int64_t>(v.a[0]);
        }
    }
    uint64_t u = vec4_to_index(v);
    return (u > uint64_t(INT64_MAX / 2)) ? (INT64_MAX / 2) : static_cast<int64_t>(u);
}

template <unsigned W>
inline Vec4<W> mux_blend(Vec4<1> sel, const Vec4<W>& t, const Vec4<W>& f) noexcept {
    if (__builtin_expect(sel.b == 0, 1)) return sel.a ? t : f;
    Vec4<W> r{};
    if constexpr (W <= 64) {
        uint64_t rb = (t.b | f.b | (t.a ^ f.a)) & Vec4<W>::MASK;
        r.a = ((t.a & f.a) | rb) & Vec4<W>::MASK;
        r.b = rb;
    } else {
        for (unsigned i = 0; i < Vec4<W>::NW; ++i) {
            uint64_t rb = t.b[i] | f.b[i] | (t.a[i] ^ f.a[i]);
            r.a[i] = (t.a[i] & f.a[i]) | rb;
            r.b[i] = rb;
        }
        vec_mask_top(r);
    }
    return r;
}

template <unsigned W>
inline Vec4<W> blend_pair(const Vec4<W>& x, const Vec4<W>& y) noexcept {
    return mux_blend(Vec4<1>{1ULL, 1ULL}, x, y);
}

template <unsigned W2, unsigned W1>
inline Vec4<W2> pad_u(const Vec4<W1>& v) noexcept {
    if constexpr (W2 == W1) return v;
    Vec4<W2> r{};
    constexpr unsigned N = (Vec4<W1>::NW < Vec4<W2>::NW) ? Vec4<W1>::NW : Vec4<W2>::NW;
    for (unsigned i = 0; i < N; ++i) {
        vec_word_a_mut(r, i) = vec_word_a(v, i);
        vec_word_b_mut(r, i) = vec_word_b(v, i);
    }
    vec_mask_top(r);
    return r;
}

template <unsigned W2, unsigned W1>
inline Vec4<W2> pad_s(const Vec4<W1>& v) noexcept {
    if constexpr (W2 <= W1) return pad_u<W2>(v);
    Vec4<W2> r = pad_u<W2>(v);
    uint8_t msb = v.get_bit(W1 - 1);
    uint64_t sa = (msb & 1U) ? ~0ULL : 0ULL;
    uint64_t sb = (msb & 2U) ? ~0ULL : 0ULL;
    if (sa == 0 && sb == 0) return r;
    unsigned sw = W1 >> 6, sbit = W1 & 63;
    if (sbit != 0) {
        uint64_t fm = ~((1ULL << sbit) - 1ULL);
        vec_word_a_mut(r, sw) |= (sa & fm);
        vec_word_b_mut(r, sw) |= (sb & fm);
        sw += 1;
    }
    for (unsigned i = sw; i < Vec4<W2>::NW; ++i) {
        vec_word_a_mut(r, i) = sa;
        vec_word_b_mut(r, i) = sb;
    }
    vec_mask_top(r);
    return r;
}

template <unsigned Base, unsigned PW, unsigned W>
inline Vec4<PW> slice(const Vec4<W>& v) noexcept {
    if constexpr (Base == 0 && PW == W) return v;
    if constexpr (W <= 64 && PW <= 64) {
        if constexpr (Base >= W) return Vec4<PW>::all_x();
        uint64_t ra = v.a >> Base;
        uint64_t rb = v.b >> Base;
        if constexpr (Base + PW > W) {
            constexpr unsigned avail = W - Base;
            uint64_t oob = Vec4<PW>::MASK ^ ((1ULL << avail) - 1ULL);
            ra |= oob;
            rb |= oob;
        }
        return {ra & Vec4<PW>::MASK, rb & Vec4<PW>::MASK};
    } else {
        Vec4<PW> r{};
        constexpr unsigned bw = Base >> 6, bb = Base & 63;
        for (unsigned i = 0; i < Vec4<PW>::NW; ++i) {
            uint64_t la = vec_word_a(v, bw + i);
            uint64_t lb = vec_word_b(v, bw + i);
            if constexpr (bb == 0) {
                vec_word_a_mut(r, i) = la;
                vec_word_b_mut(r, i) = lb;
            } else {
                uint64_t ha = vec_word_a(v, bw + i + 1);
                uint64_t hb = vec_word_b(v, bw + i + 1);
                vec_word_a_mut(r, i) = (la >> bb) | (ha << (64 - bb));
                vec_word_b_mut(r, i) = (lb >> bb) | (hb << (64 - bb));
            }
        }
        if constexpr (Base + PW > W) {
            for (unsigned b = (Base < W ? W - Base : 0); b < PW; ++b) r.set_bit(b, BIT4_X);
        }
        vec_mask_top(r);
        return r;
    }
}

template <unsigned Base, unsigned PW, unsigned W>
inline void set_slice(Vec4<W>& dst, const Vec4<PW>& src) noexcept {
    if constexpr (Base == 0 && PW == W) { dst = src; return; }
    else if constexpr (Base >= W) { return; }
    else {
        if constexpr (W <= 64 && PW <= 64) {
            constexpr unsigned eff = (Base + PW <= W) ? PW : (W - Base);
            constexpr uint64_t smask = (eff == 64) ? ~0ULL : ((1ULL << eff) - 1ULL);
            uint64_t dmask = (smask << Base) & Vec4<W>::MASK;
            dst.a = (dst.a & ~dmask) | ((src.a << Base) & dmask);
            dst.b = (dst.b & ~dmask) | ((src.b << Base) & dmask);
        } else {
            constexpr unsigned eff = (Base + PW <= W) ? PW : (W - Base);
            constexpr unsigned bw = Base >> 6, bb = Base & 63;
            if constexpr (bb == 0 && (eff % 64) == 0) {
                for (unsigned i = 0; i < eff / 64; ++i) {
                    vec_word_a_mut(dst, bw + i) = vec_word_a(src, i);
                    vec_word_b_mut(dst, bw + i) = vec_word_b(src, i);
                }
            } else if constexpr (PW <= 64) {
                constexpr uint64_t smask = (eff == 64) ? ~0ULL : ((1ULL << eff) - 1ULL);
                uint64_t sa = src.a & smask;
                uint64_t sb = src.b & smask;
                if constexpr (bb + eff <= 64) {
                    uint64_t dmask = smask << bb;
                    vec_word_a_mut(dst, bw) = (vec_word_a(dst, bw) & ~dmask) | (sa << bb);
                    vec_word_b_mut(dst, bw) = (vec_word_b(dst, bw) & ~dmask) | (sb << bb);
                } else {
                    constexpr unsigned lo_bits = 64 - bb;
                    constexpr unsigned hi_bits = eff - lo_bits;
                    uint64_t lo_mask = ~0ULL << bb;
                    uint64_t hi_mask = (1ULL << hi_bits) - 1ULL;
                    vec_word_a_mut(dst, bw) = (vec_word_a(dst, bw) & ~lo_mask) | (sa << bb);
                    vec_word_b_mut(dst, bw) = (vec_word_b(dst, bw) & ~lo_mask) | (sb << bb);
                    vec_word_a_mut(dst, bw + 1) = (vec_word_a(dst, bw + 1) & ~hi_mask) | (sa >> lo_bits);
                    vec_word_b_mut(dst, bw + 1) = (vec_word_b(dst, bw + 1) & ~hi_mask) | (sb >> lo_bits);
                }
            } else {
                unsigned rem = eff;
                unsigned sb_pos = 0;
                unsigned db_pos = Base;
                while (rem > 0) {
                    unsigned sw = sb_pos >> 6, ssh = sb_pos & 63;
                    unsigned dw = db_pos >> 6, dsh = db_pos & 63;
                    unsigned s_avail = 64 - ssh;
                    unsigned d_avail = 64 - dsh;
                    unsigned chunk = rem;
                    if (s_avail < chunk) chunk = s_avail;
                    if (d_avail < chunk) chunk = d_avail;
                    uint64_t cmask = (chunk == 64) ? ~0ULL : ((1ULL << chunk) - 1ULL);
                    uint64_t sa = (vec_word_a(src, sw) >> ssh) & cmask;
                    uint64_t sb = (vec_word_b(src, sw) >> ssh) & cmask;
                    uint64_t dmask = cmask << dsh;
                    if (dw < Vec4<W>::NW) {
                        vec_word_a_mut(dst, dw) = (vec_word_a(dst, dw) & ~dmask) | (sa << dsh);
                        vec_word_b_mut(dst, dw) = (vec_word_b(dst, dw) & ~dmask) | (sb << dsh);
                    }
                    sb_pos += chunk;
                    db_pos += chunk;
                    rem -= chunk;
                }
            }
        }
    }
}

template <unsigned PW, unsigned W>
inline Vec4<PW> part_select(const Vec4<W>& v, int64_t off, bool off_xz) noexcept {
    if (__builtin_expect(off_xz, 0)) return Vec4<PW>::all_x();
    if (__builtin_expect(off >= 0 && uint64_t(off) + PW <= W, 1)) {
        uint64_t uoff = uint64_t(off);
        if constexpr (W <= 64 && PW <= 64) {
            return {(v.a >> uoff) & Vec4<PW>::MASK, (v.b >> uoff) & Vec4<PW>::MASK};
        } else {
            Vec4<PW> r{};
            unsigned bw = unsigned(uoff >> 6), bb = unsigned(uoff & 63);
            for (unsigned i = 0; i < Vec4<PW>::NW; ++i) {
                uint64_t la = vec_word_a(v, bw + i);
                uint64_t lb = vec_word_b(v, bw + i);
                if (bb == 0) {
                    vec_word_a_mut(r, i) = la;
                    vec_word_b_mut(r, i) = lb;
                } else {
                    uint64_t ha = vec_word_a(v, bw + i + 1);
                    uint64_t hb = vec_word_b(v, bw + i + 1);
                    vec_word_a_mut(r, i) = (la >> bb) | (ha << (64 - bb));
                    vec_word_b_mut(r, i) = (lb >> bb) | (hb << (64 - bb));
                }
            }
            vec_mask_top(r);
            return r;
        }
    }
    Vec4<PW> r = Vec4<PW>::all_x();
    for (unsigned i = 0; i < PW; ++i) {
        int64_t idx = off + int64_t(i);
        if (idx >= 0 && idx < int64_t(W)) r.set_bit(i, v.get_bit(unsigned(idx)));
    }
    return r;
}

template <unsigned PW, unsigned W>
inline void part_assign(Vec4<W>& dst, int64_t off, bool off_xz, const Vec4<PW>& src) noexcept {
    if (__builtin_expect(off_xz, 0)) return;
    if (__builtin_expect(off >= 0 && uint64_t(off) + PW <= W, 1)) {
        uint64_t uoff = uint64_t(off);
        if constexpr (W <= 64 && PW <= 64) {
            uint64_t dmask = Vec4<PW>::MASK << uoff;
            dst.a = (dst.a & ~dmask) | ((src.a << uoff) & dmask);
            dst.b = (dst.b & ~dmask) | ((src.b << uoff) & dmask);
            return;
        } else {
            unsigned rem = PW;
            unsigned sb_pos = 0;
            unsigned db_pos = unsigned(uoff);
            while (rem > 0) {
                unsigned sw = sb_pos >> 6, ssh = sb_pos & 63;
                unsigned dw = db_pos >> 6, dsh = db_pos & 63;
                unsigned s_avail = 64 - ssh;
                unsigned d_avail = 64 - dsh;
                unsigned chunk = rem;
                if (s_avail < chunk) chunk = s_avail;
                if (d_avail < chunk) chunk = d_avail;
                uint64_t cmask = (chunk == 64) ? ~0ULL : ((1ULL << chunk) - 1ULL);
                uint64_t sa = (vec_word_a(src, sw) >> ssh) & cmask;
                uint64_t sb = (vec_word_b(src, sw) >> ssh) & cmask;
                uint64_t dmask = cmask << dsh;
                if (dw < Vec4<W>::NW) {
                    vec_word_a_mut(dst, dw) = (vec_word_a(dst, dw) & ~dmask) | (sa << dsh);
                    vec_word_b_mut(dst, dw) = (vec_word_b(dst, dw) & ~dmask) | (sb << dsh);
                }
                sb_pos += chunk;
                db_pos += chunk;
                rem -= chunk;
            }
            return;
        }
    }
    for (unsigned i = 0; i < PW; ++i) {
        int64_t idx = off + int64_t(i);
        if (idx >= 0 && idx < int64_t(W)) dst.set_bit(unsigned(idx), src.get_bit(i));
    }
}

template <unsigned WH, unsigned WL>
inline Vec4<WH + WL> concat(const Vec4<WH>& hi, const Vec4<WL>& lo) noexcept {
    constexpr unsigned WT = WH + WL;
    if constexpr (WT <= 64) {
        return {lo.a | (hi.a << WL), lo.b | (hi.b << WL)};
    } else {
        Vec4<WT> r{};
        set_slice<0, WL>(r, lo);
        set_slice<WL, WH>(r, hi);
        return r;
    }
}

template <unsigned R, unsigned W>
inline Vec4<R * W> replicate(const Vec4<W>& v) noexcept {
    Vec4<R * W> r{};
    for (unsigned i = 0; i < R; ++i) {
        part_assign<W>(r, int64_t(i * W), false, v);
    }
    return r;
}

template <unsigned W>
inline Vec4<W> apply_force_mask(const Vec4<W>& unforced, const Vec4<W>& forced, const uint64_t* mask) noexcept {
    Vec4<W> r{};
    if constexpr (W <= 64) {
        uint64_t m = mask[0] & Vec4<W>::MASK;
        r.a = (unforced.a & ~m) | (forced.a & m);
        r.b = (unforced.b & ~m) | (forced.b & m);
    } else {
        for (unsigned i = 0; i < Vec4<W>::NW; ++i) {
            uint64_t m = mask[i];
            r.a[i] = (unforced.a[i] & ~m) | (forced.a[i] & m);
            r.b[i] = (unforced.b[i] & ~m) | (forced.b[i] & m);
        }
        vec_mask_top(r);
    }
    return r;
}

template <unsigned W>
inline bool force_mask_any(const uint64_t* mask) noexcept {
    uint64_t acc = 0;
    for (unsigned i = 0; i < Vec4<W>::NW; ++i) acc |= mask[i];
    return acc != 0;
}

template <unsigned W>
inline void set_force_mask_bits(uint64_t* mask, int64_t off, unsigned pw, bool set_val) noexcept {
    for (unsigned i = 0; i < pw; ++i) {
        int64_t idx = off + int64_t(i);
        if (idx >= 0 && idx < int64_t(W)) {
            unsigned w = unsigned(idx) >> 6, bit = unsigned(idx) & 63;
            if (set_val) mask[w] |= (1ULL << bit);
            else mask[w] &= ~(1ULL << bit);
        }
    }
}

template <unsigned W>
inline double vec4_to_real(const Vec4<W>& v, bool is_signed) noexcept {
    if (v.is_2state()) {
        if constexpr (W <= 64) {
            return is_signed ? double(v.to_i64_signed()) : double(v.a);
        } else {
            if (is_signed && (v.a[Vec4<W>::NW - 1] & Vec4<W>::SIGN_BIT)) {
                return -vec4_to_real(v.neg(), false);
            }
            double acc = 0.0, scale = 1.0;
            for (unsigned i = 0; i < Vec4<W>::NW; ++i) {
                acc += double(v.a[i]) * scale;
                scale *= 18446744073709551616.0;
            }
            return acc;
        }
    }
    if (v.get_bit(W - 1) != BIT4_1) {
        is_signed = false;
    }
    double res = 0.0;
    if (is_signed) {
        uint8_t carry = BIT4_1;
        for (unsigned idx = 0; idx < W; ++idx) {
            uint8_t b = v.get_bit(idx);
            uint8_t a = (b == BIT4_0) ? BIT4_1 : (b == BIT4_1 ? BIT4_0 : BIT4_X);
            if (a >= 2 || carry >= 2) {
                carry = BIT4_X;
            } else {
                uint8_t sum = a + carry;
                if (sum == 1) {
                    carry = BIT4_0;
                    res += std::ldexp(1.0, int(idx));
                } else if (sum == 2) {
                    carry = BIT4_1;
                }
            }
        }
        res *= -1.0;
    } else {
        for (unsigned idx = 0; idx < W; ++idx) {
            if (v.get_bit(idx) == BIT4_1) {
                res += std::ldexp(1.0, int(idx));
            }
        }
    }
    return res;
}

template <unsigned W>
inline Vec4<W> real_to_vec4(double d) noexcept {
    if (!std::isfinite(d)) return Vec4<W>::all_x();
    bool is_neg = false;
    if (d < 0.0) {
        is_neg = true;
        d = -d;
    }
    int exponent = 0;
    double fraction = std::frexp(d, &exponent);

    if (exponent < 62) {
        int64_t sval = static_cast<int64_t>(std::llround(d));
        if (is_neg) sval = -sval;
        Vec4<W> r = Vec4<W>::zero();
        if (sval < 0) {
            for (unsigned i = 0; i < Vec4<W>::NW; ++i) vec_word_a_mut(r, i) = ~0ULL;
        }
        vec_word_a_mut(r, 0) = static_cast<uint64_t>(sval);
        vec_mask_top(r);
        return r;
    }

    Vec4<W> r = Vec4<W>::zero();
    unsigned nwords = unsigned(exponent - 1) / 64U;
    unsigned my_words = Vec4<W>::NW - 1U;

    fraction = std::ldexp(fraction, (exponent - 1) % 64 + 1);

    // Skip any leading words above my_words
    for (int idx = int(nwords); idx > int(my_words); --idx) {
        uint64_t bits = static_cast<uint64_t>(fraction);
        fraction = fraction - double(bits);
        fraction = std::ldexp(fraction, 64);
    }

    if (my_words == 0) {
        uint64_t bits = static_cast<uint64_t>(fraction);
        vec_word_a_mut(r, 0) = bits;
        fraction = fraction - double(bits);
        vec_mask_top(r);
        if (fraction >= 0.5) r = r.add(Vec4<W>::from_u64(1ULL));
    } else {
        unsigned lim = (nwords < my_words) ? nwords : my_words;
        for (int idx = int(lim); idx >= 0; --idx) {
            uint64_t bits = static_cast<uint64_t>(fraction);
            vec_word_a_mut(r, unsigned(idx)) = bits;
            fraction = fraction - double(bits);
            fraction = std::ldexp(fraction, 64);
        }
        vec_mask_top(r);
        if (fraction >= std::ldexp(0.5, 64)) r = r.add(Vec4<W>::from_u64(1ULL));
    }

    if (is_neg) {
        r = r.neg();
    }
    return r;
}

static inline bool real_eeq(double a, double b) noexcept {
    uint64_t ua, ub;
    std::memcpy(&ua, &a, 8);
    std::memcpy(&ub, &b, 8);
    return ua == ub;
}

// ---------------------------------------------------------------------------
// Packed 8-level drive strengths (exact Icarus vvp_scalar_t bit layout)
// ---------------------------------------------------------------------------
extern uint8_t g_resolve_lut[256][256];
void init_resolve_lut() noexcept;

static inline constexpr uint8_t make_scalar8(uint8_t bit4, uint8_t str0, uint8_t str1) noexcept {
    if (str0 == 0 && str1 == 0) return 0x00;
    switch (bit4) {
        case BIT4_0: return str0 ? uint8_t(str0 | (str0 << 4)) : 0x00;
        case BIT4_1: return str1 ? uint8_t(str1 | (str1 << 4) | 0x88) : 0x00;
        case BIT4_X: return uint8_t(str0 | (str1 << 4) | 0x80);
        default:     return 0x00;
    }
}

static inline constexpr uint8_t scalar8_to_bit4(uint8_t raw) noexcept {
    if ((raw & 0x77) == 0) return BIT4_Z;
    switch (raw & 0x88) {
        case 0x00: return BIT4_0;
        case 0x88: return BIT4_1;
        default:   return BIT4_X;
    }
}

static inline uint8_t resolve_scalar8(uint8_t a, uint8_t b) noexcept {
    if ((a & 0x77) == 0) return b;
    if ((b & 0x77) == 0) return a;
    if (a == b) return a;
    return g_resolve_lut[a][b];
}

static inline constexpr uint8_t bufif_scalar8(uint8_t d_bit4, uint8_t en_bit4,
                                              bool en_inv, bool out_inv,
                                              uint8_t str0, uint8_t str1) noexcept {
    uint8_t b_en = en_inv ? (en_bit4 == BIT4_0 ? BIT4_1 : (en_bit4 == BIT4_1 ? BIT4_0 : BIT4_X)) : en_bit4;
    uint8_t b_bit = out_inv ? (d_bit4 == BIT4_0 ? BIT4_1 : (d_bit4 == BIT4_1 ? BIT4_0 : BIT4_X)) : d_bit4;
    if (b_en == BIT4_0) return make_scalar8(BIT4_Z, str0, str1);
    if (b_en == BIT4_1) {
        return make_scalar8((b_bit == BIT4_0 || b_bit == BIT4_1) ? b_bit : BIT4_X, str0, str1);
    }
    if (b_bit == BIT4_0) return make_scalar8(BIT4_X, str0, 0);
    if (b_bit == BIT4_1) return make_scalar8(BIT4_X, 0, str1);
    return make_scalar8(BIT4_X, str0, str1);
}

// wor/wand of unequal strengths (IEEE 1364-2005 7.10.4): each pair of possible
// signed levels keeps the stronger one, and wired logic only breaks a tie.
static inline uint8_t resolve_wired_scalar8(uint8_t a, uint8_t b, bool is_and) noexcept {
    if ((a & 0x77) == 0) return b;
    if ((b & 0x77) == 0) return a;
    auto range = [](uint8_t v, int& lo, int& hi) {
        int l0 = (v & 0x08) ? (v & 7) : -(v & 7);
        int l1 = (v & 0x80) ? ((v >> 4) & 7) : -((v >> 4) & 7);
        lo = l0 < l1 ? l0 : l1;
        hi = l0 < l1 ? l1 : l0;
    };
    int alo, ahi, blo, bhi, lo = 7, hi = -7;
    range(a, alo, ahi);
    range(b, blo, bhi);
    for (int p = alo; p <= ahi; ++p) {
        for (int q = blo; q <= bhi; ++q) {
            int ap = p < 0 ? -p : p, aq = q < 0 ? -q : q;
            int r = ap > aq ? p : aq > ap ? q : p == q ? p : is_and ? -ap : ap;
            if (r < lo) lo = r;
            if (r > hi) hi = r;
        }
    }
    if (lo == 0 && hi == 0) return 0x00;
    if (hi < 0) return uint8_t((-lo) | ((-hi) << 4));
    if (lo > 0) return uint8_t(0x88 | lo | (hi << 4));
    return uint8_t(0x80 | (-lo) | (hi << 4));
}

template <unsigned W>
struct Vec8 {
    uint8_t s[W];

    static constexpr Vec8 all_z() noexcept {
        Vec8 r{};
        return r;
    }
    static Vec8 from_vec4(const Vec4<W>& v, uint8_t str0, uint8_t str1) noexcept {
        Vec8 r{};
        for (unsigned i = 0; i < W; ++i) r.s[i] = make_scalar8(v.get_bit(i), str0, str1);
        return r;
    }
    static Vec8 from_bufif(const Vec4<W>& d, const Vec4<W>& en, bool en_inv, bool out_inv,
                           uint8_t str0, uint8_t str1) noexcept {
        Vec8 r{};
        for (unsigned i = 0; i < W; ++i)
            r.s[i] = bufif_scalar8(d.get_bit(i), en.get_bit(i), en_inv, out_inv, str0, str1);
        return r;
    }
    bool eeq(const Vec8& o) const noexcept {
        return std::memcmp(s, o.s, W) == 0;
    }
    Vec4<W> reduce4() const noexcept {
        Vec4<W> r{};
        for (unsigned i = 0; i < W; ++i) r.set_bit(i, scalar8_to_bit4(s[i]));
        return r;
    }
    Vec8 resolve(const Vec8& o) const noexcept {
        Vec8 r{};
        for (unsigned i = 0; i < W; ++i) r.s[i] = resolve_scalar8(s[i], o.s[i]);
        return r;
    }
    Vec8 resolve_wand(const Vec8& o) const noexcept {
        Vec8 r{};
        for (unsigned i = 0; i < W; ++i) r.s[i] = resolve_wired_scalar8(s[i], o.s[i], true);
        return r;
    }
    Vec8 resolve_wor(const Vec8& o) const noexcept {
        Vec8 r{};
        for (unsigned i = 0; i < W; ++i) r.s[i] = resolve_wired_scalar8(s[i], o.s[i], false);
        return r;
    }
    Vec8 apply_hiz_default(uint8_t hiz_s) const noexcept {
        Vec8 r{};
        if (hiz_s == 0) {
            std::memcpy(r.s, s, W);
            return r;
        }
        for (unsigned i = 0; i < W; ++i) r.s[i] = resolve_scalar8(s[i], hiz_s);
        return r;
    }
};

template <unsigned Base, unsigned PW, unsigned W>
inline Vec8<W> vec8_part_pv(const Vec8<PW>& src) noexcept {
    Vec8<W> r = Vec8<W>::all_z();
    for (unsigned i = 0; i < PW && Base + i < W; ++i) {
        r.s[Base + i] = src.s[i];
    }
    return r;
}

template <unsigned Base, unsigned PW, unsigned W>
inline Vec8<PW> vec8_slice(const Vec8<W>& src) noexcept {
    Vec8<PW> r{};
    constexpr uint8_t sx = make_scalar8(BIT4_X, 6, 6);
    for (unsigned i = 0; i < PW; ++i) {
        r.s[i] = (Base + i < W) ? src.s[Base + i] : sx;
    }
    return r;
}

template <unsigned WH, unsigned WL>
inline Vec8<WH + WL> vec8_concat(const Vec8<WH>& hi, const Vec8<WL>& lo) noexcept {
    Vec8<WH + WL> r{};
    for (unsigned i = 0; i < WL; ++i) r.s[i] = lo.s[i];
    for (unsigned i = 0; i < WH; ++i) r.s[WL + i] = hi.s[i];
    return r;
}

// ---------------------------------------------------------------------------
// Exact Rise/Fall/Decay Transition Delays (matching vvp/delay.cc)
// ---------------------------------------------------------------------------
static inline constexpr uint64_t bit_transition_delay(uint8_t from, uint8_t to,
                                                      uint64_t rise, uint64_t fall,
                                                      uint64_t decay) noexcept {
    if (from == to) return 0;
    switch (to) {
        case BIT4_0: return fall;
        case BIT4_1: return rise;
        case BIT4_Z: return decay;
        default: {
            uint64_t m = (rise < fall) ? rise : fall;
            return (decay < m) ? decay : m;
        }
    }
}

template <unsigned W>
inline uint64_t vec_transition_delay(const Vec4<W>& old_v, const Vec4<W>& new_v,
                                     uint64_t rise, uint64_t fall,
                                     uint64_t decay) noexcept {
    if (rise == fall && fall == decay) {
        return old_v.eeq(new_v) ? 0 : rise;
    }
    uint64_t min_d = (rise < fall) ? rise : fall;
    if (decay < min_d) min_d = decay;

    uint64_t to0 = 0, to1 = 0, toZ = 0, toX = 0;
    if constexpr (W <= 64) {
        uint64_t diff = ((old_v.a ^ new_v.a) | (old_v.b ^ new_v.b)) & Vec4<W>::MASK;
        if (diff == 0) return 0;
        to0 = diff & ~new_v.a & ~new_v.b;
        to1 = diff &  new_v.a & ~new_v.b;
        toZ = diff & ~new_v.a &  new_v.b;
        toX = diff &  new_v.a &  new_v.b;
    } else {
        for (unsigned i = 0; i < Vec4<W>::NW; ++i) {
            uint64_t m = (i + 1 == Vec4<W>::NW) ? Vec4<W>::TOP_MASK : ~0ULL;
            uint64_t diff = ((old_v.a[i] ^ new_v.a[i]) | (old_v.b[i] ^ new_v.b[i])) & m;
            if (diff == 0) continue;
            to0 |= diff & ~new_v.a[i] & ~new_v.b[i];
            to1 |= diff &  new_v.a[i] & ~new_v.b[i];
            toZ |= diff & ~new_v.a[i] &  new_v.b[i];
            toX |= diff &  new_v.a[i] &  new_v.b[i];
        }
    }
    uint64_t d = 0;
    if (to0 && fall > d) d = fall;
    if (to1 && rise > d) d = rise;
    if (toZ && decay > d) d = decay;
    if (toX && min_d > d) d = min_d;
    return d;
}

template <unsigned W>
inline uint64_t vec8_transition_delay(const Vec8<W>& old_v, const Vec8<W>& new_v,
                                      uint64_t rise, uint64_t fall,
                                      uint64_t decay) noexcept {
    if (old_v.eeq(new_v)) return 0;
    uint64_t d = 0;
    for (unsigned i = 0; i < W; ++i) {
        uint64_t bd = bit_transition_delay(scalar8_to_bit4(old_v.s[i]),
                                           scalar8_to_bit4(new_v.s[i]),
                                           rise, fall, decay);
        if (bd > d) d = bd;
    }
    return d;
}

// ---------------------------------------------------------------------------
// Lightweight Raw-Memory FIFO Queue (zero std::vector overhead on hot path)
// ---------------------------------------------------------------------------
template <typename T>
struct FastQueue {
    T* data = nullptr;
    uint32_t head = 0;
    uint32_t tail = 0;
    uint32_t cap = 0;

    FastQueue() = default;
    FastQueue(const FastQueue&) = delete;
    FastQueue& operator=(const FastQueue&) = delete;
    ~FastQueue() { std::free(data); }

    void reserve(uint32_t n) noexcept {
        if (n <= cap) return;
        T* nd = static_cast<T*>(std::realloc(data, size_t(n) * sizeof(T)));
        if (!nd) std::abort();
        data = nd;
        cap = n;
    }

    __attribute__((noinline, cold)) void grow() noexcept {
        uint32_t len = tail - head;
        if (head > 0 && len <= (cap >> 1)) {
            if (len > 0) std::memmove(data, data + head, size_t(len) * sizeof(T));
            head = 0;
            tail = len;
            return;
        }
        uint32_t ncap = cap ? (cap * 2U) : 64U;
        while (ncap <= len) ncap *= 2U;
        if (head > 0) {
            T* nd = static_cast<T*>(std::malloc(size_t(ncap) * sizeof(T)));
            if (!nd) std::abort();
            if (len > 0) std::memcpy(nd, data + head, size_t(len) * sizeof(T));
            std::free(data);
            data = nd;
            head = 0;
            tail = len;
            cap = ncap;
        } else {
            T* nd = static_cast<T*>(std::realloc(data, size_t(ncap) * sizeof(T)));
            if (!nd) std::abort();
            data = nd;
            cap = ncap;
        }
    }

    inline void push(const T& v) noexcept {
        if (__builtin_expect(tail == cap, 0)) grow();
        data[tail++] = v;
    }
    inline bool empty() const noexcept { return head == tail; }
    inline uint32_t size() const noexcept { return tail - head; }
    inline const T& front() const noexcept { return data[head]; }
    inline T& front() noexcept { return data[head]; }
    inline void pop_front() noexcept {
        if (++head == tail) { head = 0; tail = 0; }
    }
    inline T pop_val() noexcept {
        T v = data[head++];
        if (head == tail) { head = 0; tail = 0; }
        return v;
    }
    inline void clear() noexcept { head = 0; tail = 0; }
};

// ---------------------------------------------------------------------------
// Stratified IEEE 1364-2005 Scheduler + 4096-Slot Bitmap Timing Wheel
// ---------------------------------------------------------------------------
using EventFn = void (*)(void* sim, uint32_t id, uint32_t aux);
using Nba64Fn = void (*)(void* sim, uint32_t target_id, uint64_t a, uint64_t b);

enum SchedRegion : uint8_t {
    REG_ACTIVE   = 0,
    REG_INACTIVE = 1,
    REG_NBASSIGN = 2,
    REG_ROSYNC   = 3,
};

struct SchedItem {
    EventFn fn;
    uint32_t id;
    uint32_t aux;
};

struct NbaItem {
    EventFn fn;
    Nba64Fn fn64;
    uint32_t id;
    uint32_t aux;
    uint64_t a;
    uint64_t b;
};

struct Inertial1 {
    uint32_t gen = 0;
    uint8_t pending = BIT4_Z;
    uint8_t active = 0;
};

template <unsigned W>
struct InertialVec {
    uint32_t gen = 0;
    uint8_t active = 0;
    Vec4<W> pending = Vec4<W>::all_z();
};

template <unsigned W>
struct InertialVec8 {
    uint32_t gen = 0;
    uint8_t active = 0;
    Vec8<W> pending = Vec8<W>::all_z();
};

struct InertialReal {
    uint32_t gen = 0;
    uint8_t active = 0;
    double pending = 0.0;
};

struct Scheduler {
    static constexpr uint32_t WHEEL_BITS = 16;
    static constexpr uint32_t WHEEL_SIZE = 1U << WHEEL_BITS;
    static constexpr uint32_t WHEEL_MASK = WHEEL_SIZE - 1U;
    static constexpr uint32_t NIL = 0xFFFFFFFFU;

    struct WheelNode {
        uint64_t time;
        uint64_t seq;
        uint32_t next;
        uint8_t region;
        SchedItem item;
    };
    struct WheelSlot {
        uint32_t head = NIL;
        uint32_t tail = NIL;
    };
    struct OverflowEntry {
        uint64_t time;
        uint64_t seq;
        SchedItem item;
        uint8_t region;
        bool operator>(const OverflowEntry& o) const noexcept {
            if (time != o.time) return time > o.time;
            return seq > o.seq;
        }
    };

    uint64_t now = 0;
    bool finish_req = false;
    bool proc_abort = false;
    int exit_code = 0;

    FastQueue<SchedItem> start_q;
    FastQueue<SchedItem> active_q;
    FastQueue<SchedItem> inactive_q;
    FastQueue<NbaItem> nba_q;
    FastQueue<SchedItem> rosync_q;

    // Flat byte bump arena for zero-delay NBAs (reset once nba_q drains)
    uint8_t* nba_now_data = nullptr;
    size_t nba_now_len = 0;
    size_t nba_now_cap = 0;

    // Pooled arena for future NBAs (<= #d)
    struct FutBlob {
        std::vector<uint8_t> data;
        uint32_t next_free = NIL;
    };
    std::vector<FutBlob> nba_fut_pool;
    uint32_t nba_fut_free = NIL;

    // 65536-slot L0 timing wheel + 2-level occupancy bitmap (1024 words + 16 summary words)
    WheelSlot* l0 = nullptr;
    uint64_t l0_bitmap[WHEEL_SIZE / 64] = {};
    uint64_t l0_summary[WHEEL_SIZE / 4096] = {};
    uint64_t l0_count = 0;
    WheelNode* nodes = nullptr;
    uint32_t nodes_len = 0;
    uint32_t nodes_cap = 0;
    uint32_t free_node = NIL;

    // Min-heap overflow for dt >= 65536
    std::vector<OverflowEntry> overflow;
    uint64_t ovf_seq = 0;

    // Optional postponed hook (WaveDumper::flush)
    void (*postponed_hook)(void* sim, uint64_t t) = nullptr;
    void (*final_hook)(void* sim) = nullptr;
    void (*monitor_hook)(void* sim) = nullptr;

    Scheduler();
    ~Scheduler();
    Scheduler(const Scheduler&) = delete;
    Scheduler& operator=(const Scheduler&) = delete;

    inline void push_start(EventFn fn, uint32_t id = 0, uint32_t aux = 0) noexcept {
        start_q.push({fn, id, aux});
    }
    inline void push_active(EventFn fn, uint32_t id = 0, uint32_t aux = 0) noexcept {
        active_q.push({fn, id, aux});
    }
    inline void push_inactive(EventFn fn, uint32_t id = 0, uint32_t aux = 0) noexcept {
        inactive_q.push({fn, id, aux});
    }
    inline void push_nba(EventFn fn, uint32_t id = 0, uint32_t aux = 0) noexcept {
        nba_q.push({fn, nullptr, id, aux, 0, 0});
    }
    inline void push_nba64(Nba64Fn fn64, uint32_t target_id, uint64_t a, uint64_t b) noexcept {
        nba_q.push({nullptr, fn64, target_id, 0, a, b});
    }
    // $stop ends a non-interactive run at once (vvp -n): nothing still queued
    // in this time step runs, including $strobe and $monitor.
    void stop_now() noexcept {
        active_q.clear();
        inactive_q.clear();
        nba_q.clear();
        rosync_q.clear();
        monitor_hook = nullptr;
        finish_req = true;
    }

    inline void push_rosync(EventFn fn, uint32_t id = 0, uint32_t aux = 0) noexcept {
        rosync_q.push({fn, id, aux});
    }

    inline uint32_t alloc_nba_now(const void* src, size_t nbytes) noexcept {
        size_t off = (nba_now_len + 7U) & ~size_t(7U);
        size_t need = off + nbytes;
        if (__builtin_expect(need > nba_now_cap, 0)) grow_nba_now(need);
        if (nbytes > 0) std::memcpy(nba_now_data + off, src, nbytes);
        nba_now_len = need;
        return uint32_t(off);
    }
    inline const void* get_nba_now(uint32_t off) const noexcept {
        return nba_now_data + off;
    }

    uint32_t alloc_nba_fut(const void* src, size_t nbytes);
    const void* get_nba_fut(uint32_t idx) const noexcept { return nba_fut_pool[idx].data.data(); }
    void free_nba_fut(uint32_t idx) noexcept {
        nba_fut_pool[idx].next_free = nba_fut_free;
        nba_fut_free = idx;
    }

    inline void schedule_at(uint64_t dt, EventFn fn, uint32_t id, uint32_t aux, uint8_t region = REG_ACTIVE) {
        if (dt == 0) {
            switch (region) {
                case REG_ACTIVE:   active_q.push({fn, id, aux}); break;
                case REG_INACTIVE: inactive_q.push({fn, id, aux}); break;
                case REG_NBASSIGN: nba_q.push({fn, nullptr, id, aux, 0, 0}); break;
                case REG_ROSYNC:   rosync_q.push({fn, id, aux}); break;
            }
            return;
        }
        uint64_t target = now + dt;
        if (__builtin_expect(dt < WHEEL_SIZE, 1)) {
            uint32_t slot = uint32_t(target & WHEEL_MASK);
            uint32_t nidx = alloc_node();
            nodes[nidx] = {target, ovf_seq++, NIL, region, {fn, id, aux}};
            WheelSlot& ws = l0[slot];
            if (ws.head == NIL) {
                ws.head = ws.tail = nidx;
                uint32_t w = slot >> 6;
                l0_bitmap[w] |= (1ULL << (slot & 63));
                l0_summary[w >> 6] |= (1ULL << (w & 63));
            } else {
                nodes[ws.tail].next = nidx;
                ws.tail = nidx;
            }
            l0_count += 1;
        } else {
            schedule_overflow(target, fn, id, aux, region);
        }
    }

    void run(void* sim);

private:
    inline uint32_t find_next_l0_slot() const noexcept {
        uint32_t start = uint32_t((now + 1) & WHEEL_MASK);
        uint32_t start_w = start >> 6;
        uint32_t start_b = start & 63;
        uint64_t w0 = l0_bitmap[start_w] & (~0ULL << start_b);
        if (w0 != 0) {
            return (start_w << 6) | uint32_t(__builtin_ctzll(w0));
        }
        uint32_t sg = start_w >> 6;
        uint32_t sb = start_w & 63;
        uint32_t wi = 0;
        if (sb < 63) {
            uint64_t sm = l0_summary[sg] & (~0ULL << (sb + 1));
            if (sm != 0) {
                wi = (sg << 6) | uint32_t(__builtin_ctzll(sm));
                return (wi << 6) | uint32_t(__builtin_ctzll(l0_bitmap[wi]));
            }
        }
        for (uint32_t k = 1; k <= 16; ++k) {
            uint32_t g = (sg + k) & 15;
            uint64_t sm2 = l0_summary[g];
            if (sm2 != 0) {
                wi = (g << 6) | uint32_t(__builtin_ctzll(sm2));
                break;
            }
        }
        return (wi << 6) | uint32_t(__builtin_ctzll(l0_bitmap[wi]));
    }
    inline void clear_l0_slot_bit(uint32_t slot) noexcept {
        uint32_t w = slot >> 6;
        l0_bitmap[w] &= ~(1ULL << (slot & 63));
        if (l0_bitmap[w] == 0) {
            l0_summary[w >> 6] &= ~(1ULL << (w & 63));
        }
    }
    inline uint32_t alloc_node() noexcept {
        if (free_node != NIL) {
            uint32_t idx = free_node;
            free_node = nodes[idx].next;
            return idx;
        }
        if (__builtin_expect(nodes_len == nodes_cap, 0)) grow_nodes();
        return nodes_len++;
    }
    __attribute__((noinline, cold)) void grow_nodes() noexcept;
    __attribute__((noinline, cold)) void grow_nba_now(size_t need) noexcept;
    __attribute__((noinline, cold)) void schedule_overflow(uint64_t target, EventFn fn, uint32_t id, uint32_t aux, uint8_t region);
    bool advance_time();
};

// ---------------------------------------------------------------------------
// Compact Inertial Delay Evaluation Helpers
// ---------------------------------------------------------------------------
inline bool eval_inertial_1(Inertial1& del, uint8_t nv, uint8_t cv,
                            uint64_t rise, uint64_t fall, uint64_t decay,
                            Scheduler& sched, EventFn commit_cb, uint32_t did) {
    if (nv == cv) {
        del.gen++;
        del.active = 0;
        return false;
    }
    if (del.active && nv == del.pending) return false;
    uint64_t d = bit_transition_delay(cv, nv, rise, fall, decay);
    if (d == 0) {
        del.gen++;
        del.active = 0;
        return true;
    }
    uint32_t gen = ++del.gen;
    del.pending = nv;
    del.active = 1;
    sched.schedule_at(d, commit_cb, did, gen, REG_ACTIVE);
    return false;
}

template <unsigned W>
inline bool eval_inertial_vec4(InertialVec<W>& del, const Vec4<W>& nv, const Vec4<W>& cv,
                               uint64_t rise, uint64_t fall, uint64_t decay,
                               Scheduler& sched, EventFn commit_cb, uint32_t did) {
    if (nv.eeq(cv)) {
        del.gen++;
        del.active = 0;
        return false;
    }
    if (del.active && nv.eeq(del.pending)) return false;
    uint64_t d = vec_transition_delay(cv, nv, rise, fall, decay);
    if (d == 0) {
        del.gen++;
        del.active = 0;
        return true;
    }
    uint32_t gen = ++del.gen;
    del.pending = nv;
    del.active = 1;
    sched.schedule_at(d, commit_cb, did, gen, REG_ACTIVE);
    return false;
}

template <unsigned W>
inline bool eval_inertial_vec8(InertialVec8<W>& del, const Vec8<W>& nv, const Vec8<W>& cv,
                               uint64_t rise, uint64_t fall, uint64_t decay,
                               Scheduler& sched, EventFn commit_cb, uint32_t did) {
    if (nv.eeq(cv)) {
        del.gen++;
        del.active = 0;
        return false;
    }
    if (del.active && nv.eeq(del.pending)) return false;
    uint64_t d = vec8_transition_delay(cv, nv, rise, fall, decay);
    if (d == 0) {
        del.gen++;
        del.active = 0;
        return true;
    }
    uint32_t gen = ++del.gen;
    del.pending = nv;
    del.active = 1;
    sched.schedule_at(d, commit_cb, did, gen, REG_ACTIVE);
    return false;
}

inline bool eval_inertial_real(InertialReal& del, double nv, double cv,
                               uint64_t rise, uint64_t fall, uint64_t decay,
                               Scheduler& sched, EventFn commit_cb, uint32_t did) {
    if (real_eeq(nv, cv)) {
        del.gen++;
        del.active = 0;
        return false;
    }
    if (del.active && real_eeq(nv, del.pending)) return false;
    uint64_t d = (rise < fall) ? rise : fall;
    if (decay < d) d = decay;
    if (d == 0) {
        del.gen++;
        del.active = 0;
        return true;
    }
    uint32_t gen = ++del.gen;
    del.pending = nv;
    del.active = 1;
    sched.schedule_at(d, commit_cb, did, gen, REG_ACTIVE);
    return false;
}

// ---------------------------------------------------------------------------
// Data-Driven 1-Bit Delayed Gate Engine (FastGate1Engine)
// ---------------------------------------------------------------------------
static constexpr uint32_t FG1_CONST_0 = 0xFFFFFFFCU;
static constexpr uint32_t FG1_CONST_1 = 0xFFFFFFFDU;
static constexpr uint32_t FG1_CONST_Z = 0xFFFFFFFEU;
static constexpr uint32_t FG1_CONST_X = 0xFFFFFFFFU;

enum class Gate1Op : uint8_t {
    BUF = 0, BUFZ = 1, NOT = 2, AND = 3, NAND = 4,
    OR = 5, NOR = 6, XOR = 7, XNOR = 8,
    BUFIF0 = 9, BUFIF1 = 10, NOTIF0 = 11, NOTIF1 = 12,
    EQUIV = 13, IMPL = 14,
};

struct Gate1Desc {
    Gate1Op op;
    uint8_t str0;          // 0..7
    uint8_t str1;          // 0..7
    uint8_t is_strength;   // 1 if drives strength-aware 1-bit wire/slot
    uint8_t is_uniform;    // 1 if d_rise == d_fall == d_decay
    uint16_t n_in;         // number of inputs in gate_in[in_off .. in_off + n_in)
    uint16_t drv_slot;     // slot offset inside resolv[resolv_idx]
    int32_t resolv_idx;    // -1 for single-driver wire, else index into resolv[]
    uint32_t out_wire;     // index into b1[]
    uint32_t in_off;       // offset into gate_in[]
    uint64_t d_rise;
    uint64_t d_fall;
    uint64_t d_decay;
};

struct Resolv1Desc {
    uint32_t wire;         // index into b1[]
    uint32_t drv_off;      // offset into drv_s8[]
    uint16_t drv_cnt;      // total driver slots for this wire
    uint8_t hiz_default;   // 0x00 for TRI, make_scalar8(BIT4_0,5,5) for TRI0, make_scalar8(BIT4_1,5,5) for TRI1
    uint8_t is_wired;      // 0=strength(scalar8), 1=WAND(bit4), 2=WOR(bit4), 3=WAND(scalar8), 4=WOR(scalar8)
};

struct Gate1State {
    uint32_t gen = 0;
    uint8_t pending = 0;   // BIT4 or scalar8
    uint8_t active = 0;
    uint8_t dirty = 0;
    uint8_t cur_s8 = 0;    // current scalar8 for single-driver strength gate
};

using BridgeOutFn = void (*)(void* sim, uint32_t bridge_id, uint8_t bit4);

struct FastGate1Engine {
    const Gate1Desc* gates = nullptr;
    uint32_t n_gates = 0;
    const uint32_t* gate_in = nullptr;
    const Resolv1Desc* resolv = nullptr;
    uint32_t n_resolv = 0;
    const uint32_t* fan_off = nullptr;      // length n_wires + 1
    const uint32_t* fan_gates = nullptr;    // CSR gate indices
    const uint32_t* wire_bridge = nullptr;  // length n_wires (UINT32_MAX if internal)
    uint32_t n_wires = 0;

    std::vector<uint8_t> b1;                // current 4-state BIT4 per wire
    std::vector<uint8_t> drv_s8;            // scalar8 (or BIT4 for WAND/WOR) per driver slot
    std::vector<Gate1State> gstate;
    FastQueue<uint32_t> dirty_gates;
    bool sweep_queued = false;

    EventFn commit_cb = nullptr;
    EventFn sweep_cb = nullptr;
    BridgeOutFn bridge_out_cb = nullptr;

    void init(const Gate1Desc* g, uint32_t ng, const uint32_t* gin,
              const Resolv1Desc* r, uint32_t nr, uint32_t total_drv_slots,
              const uint32_t* foff, const uint32_t* fgates,
              const uint32_t* wbridge, uint32_t nw,
              const uint8_t* init_b1, const uint8_t* init_drv_s8,
              EventFn c_cb, EventFn s_cb, BridgeOutFn b_cb);

    inline void set_wire_from_sim(uint32_t w, uint8_t nv) noexcept {
        if (!gates) return;
        if (b1[w] == nv) return;
        b1[w] = nv;
        uint32_t beg = fan_off[w];
        uint32_t end = fan_off[w + 1];
        for (uint32_t i = beg; i < end; ++i) {
            uint32_t gid = fan_gates[i];
            if (!gstate[gid].dirty) {
                gstate[gid].dirty = 1;
                dirty_gates.push(gid);
            }
        }
    }
    inline bool has_dirty() const noexcept { return !dirty_gates.empty(); }

    void sweep(void* sim, Scheduler& sched);
    void eval_all_init(void* sim, Scheduler& sched);
    void commit(void* sim, Scheduler& sched, uint32_t gid, uint32_t gen);
};

// ---------------------------------------------------------------------------
// Direct Postponed-Region VCD, LZ4 FST, LXT and LXT2 Waveform Dumper
// ---------------------------------------------------------------------------
enum class DumpFormat : uint8_t {
    VCD = 0,
    FST_LZ4 = 1,
    FST_ZLIB = 2,
    NONE = 3,
    LXT = 4,
    LXT2 = 5,
};

struct DumpScopeMeta {
    const char* name;
    int32_t parent; // -1 for root
    uint8_t kind;   // 0=module, 1=task, 2=function, 3=begin, 4=fork, 5=generate, 6=package
    const char* defname; // module definition name (FST), else nullptr
};

struct WaveDumper;
using DumpEmitFn = void (*)(void* sim, WaveDumper& d, uint32_t item);

// A dumpable object. Items are grouped as vpi_iterate() visits them in upstream:
// 0=event, 1=net, 2=parameter, 3=reg, 4=integer/real variable.
struct DumpItem {
    const char* name;
    int32_t scope_idx;
    uint8_t group;
    uint8_t kind; // 0=wire, 1=reg, 2=integer, 3=real, 4=event, 5=parameter
    uint32_t width;
    bool has_range;
    int32_t msb;
    int32_t lsb;
    int32_t nex; // alias key, -1 if the item cannot be shared
    DumpEmitFn emit_fn;
    uint32_t word = 0; // array word index (dynamically added items only)
};

// Unpacked array; words are only dumped when named in $dumpvars.
struct DumpArray {
    const char* name;
    int32_t scope_idx;
    int32_t base;
    uint32_t count;
    uint32_t width;
    bool has_range;
    int32_t msb;
    int32_t lsb;
    bool is_real;
    bool is_var; // reg array (as opposed to net array)
    const int32_t* word_nex;
    DumpEmitFn emit_fn;
};

struct WaveDumper {
    DumpFormat format = DumpFormat::VCD;
    std::string file_path;
    std::string default_dump_path = "dump";
    int time_precision = -9;
    int status = 0; // 0=no $dumpvars yet, 1=declaring, 2=$enddefinitions done
    bool opened = false;
    bool open_failed = false; // upstream stops the simulation
    bool dump_off = false;
    bool dump_full = false;
    bool no_date = false;
    int64_t dump_limit = 0;
    uint64_t dumpvars_time = 0;
    uint64_t last_time = 0;
    uint64_t cur_time = 0;

    std::vector<DumpScopeMeta> scopes;
    std::vector<DumpItem> items; // static items first, then array words
    std::vector<DumpArray> arrays;
    std::vector<uint8_t> var_flags; // 0=not tracked, 1=tracked clean, 2=tracked dirty
    std::vector<uint32_t> dirty_list;

    // Buffered VCD output
    FILE* vcd_fp = nullptr;
    std::vector<char> vcd_buf;
    size_t vcd_pos = 0;

    // FST context (forward-declared to avoid pulling fstapi.h into generated C++)
    struct ::fstWriterContext* fst_ctx = nullptr;
    size_t fst_bytes_since_flush = 0;

    // LXT / LXT2 writers (vpi/lxt_write.c, vpi/lxt2_write.c)
    struct ::lt_trace* lxt_ctx = nullptr;
    struct ::lxt2_wr_trace* lxt2_ctx = nullptr;
    bool lxt_space = false; // -lxt-space / -lxt2-space

    // Saved CLI plusargs
    std::vector<std::string> plusargs;

    void parse_args(int argc, char** argv);
    void set_dumpfile(const char* path, const char* file, unsigned line);
    // $dumpvars: begin, then any number of dump_*() calls, one per argument
    bool begin_dumpvars(uint64_t now, const char* file, unsigned line);
    void dump_all_roots(int level);
    void dump_scope(int level, int32_t scope);
    void dump_item(int level, uint32_t item);
    void dump_word(int level, uint32_t array, uint64_t word);
    void set_dumplimit(int64_t limit);
    void set_dumpoff(void* sim, uint64_t now);
    void set_dumpon(void* sim, uint64_t now);
    void dumpall(void* sim, uint64_t now);
    void dumpflush();
    void close(uint64_t now);

    inline void mark_dirty(uint32_t item) {
        if (dump_off || dump_full) return;
        if (dump_limit > 0 && dirty_list.empty() && limit_reached()) return;
        dirty_list.push_back(item);
    }

    void flush_rosync(void* sim, uint64_t now);

    // Value emission helpers called by generated emit_fn thunks
    void emit_vec4_words(uint32_t item, uint32_t width, const uint64_t* a, const uint64_t* b);
    void emit_real(uint32_t item, double val);
    void emit_event(uint32_t item);

    template <unsigned W>
    inline void emit_vec4(uint32_t item, const Vec4<W>& v) {
        if constexpr (W <= 64) {
            emit_vec4_words(item, W, &v.a, &v.b);
        } else {
            emit_vec4_words(item, W, v.a, v.b);
        }
    }

    // Plusargs helpers
    bool test_plusargs(const char* prefix) const;

private:
    std::vector<std::string> vcd_ids;   // per item
    std::vector<uint32_t> fst_handles;  // per item
    std::vector<uint32_t> tracked;      // items with their own identifier, declaration order
    std::vector<uint32_t> consts;       // parameters, declaration order
    std::vector<uint32_t> polled;       // tracked array words (no setter to mark them)
    std::vector<std::string> polled_last;
    std::vector<uint8_t> scope_seen;    // $dumpvars scope already scanned
    // (scope, name) of items named directly in $dumpvars; upstream dedupes by name
    std::set<std::pair<int32_t, std::string>> listed;
    std::vector<int32_t> nex_owner;     // alias key -> first declared item
    std::vector<uint32_t> word_items;   // dynamically added array word items
    std::vector<uint32_t> word_arrays;  // owning array of each word item
    std::vector<std::string> word_names;
    uint32_t id_seq = 0;
    std::vector<void*> lxt_syms;        // per item: lt_symbol / lxt2_wr_symbol
    std::vector<std::string> lxt_names; // per item with its own symbol: full name
    std::string lxt_prefix;             // open scopes, each followed by '.'
    std::vector<size_t> lxt_prefix_len;

    bool is_lxt() const { return format == DumpFormat::LXT || format == DumpFormat::LXT2; }
    void open_lxt(const char* file, unsigned line);
    void declare_lxt(uint32_t item, int32_t owner);
    void set_lxt_space();

    void open_file(const char* file, unsigned line);
    void grow_item_state();
    bool limit_reached();
    void stamp();
    void emit_item(void* sim, uint32_t item);
    void emit_tracked(void* sim);
    bool poll_changed(uint32_t item, const char* text);
    void set_scope(int32_t sidx);
    void up_scope();
    int draw_scope(int32_t sidx);
    void declare(uint32_t item);
    void scan_scope(uint32_t depth, int32_t sidx);
    bool is_listed(uint32_t item) const;
    bool listed_item_ok(uint32_t item, int32_t check_scope);
    std::string full_name(int32_t sidx) const;
    void vcd_write(const char* data, size_t len);
    void vcd_putc(char c);
    void vcd_puts(const char* s);
    void vcd_flush_buf();
    void vcd_time(uint64_t t);
};

// ---------------------------------------------------------------------------
// Formatting ($display / $write / $strobe / $monitor) & System Helpers
// ---------------------------------------------------------------------------
struct FmtArg {
    enum Kind : uint8_t { VEC4, REAL, STR, TIME, STIME, REALTIME, STRENGTH };
    Kind kind;
    uint32_t width;
    bool is_signed;
    const uint64_t* a;
    const uint64_t* b;
    double dval;
    const char* sval;
    uint64_t tval;
    uint8_t s8 = 0;
    const uint8_t* s8v = nullptr;  // per-bit strengths of a vector net
};

template <unsigned W>
inline FmtArg make_arg(const Vec4<W>& v, bool is_signed = false) noexcept {
    if constexpr (W <= 64) return {FmtArg::VEC4, W, is_signed, &v.a, &v.b, 0.0, nullptr, 0, 0};
    else return {FmtArg::VEC4, W, is_signed, v.a, v.b, 0.0, nullptr, 0, 0};
}
inline FmtArg make_real_arg(double d) noexcept {
    return {FmtArg::REAL, 0, true, nullptr, nullptr, d, nullptr, 0, 0};
}
inline FmtArg make_realtime_arg(double d) noexcept {
    return {FmtArg::REALTIME, 0, true, nullptr, nullptr, d, nullptr, 0, 0};
}
inline FmtArg make_str_arg(const char* s) noexcept {
    return {FmtArg::STR, 0, false, nullptr, nullptr, 0.0, s, 0, 0};
}
inline FmtArg make_str_arg_len(const char* s, uint32_t len) noexcept {
    return {FmtArg::STR, len, false, nullptr, nullptr, 0.0, s, 0, 0};
}
inline FmtArg make_time_arg(uint64_t t) noexcept {
    return {FmtArg::TIME, 64, false, nullptr, nullptr, 0.0, nullptr, t, 0};
}
inline FmtArg make_stime_arg(uint64_t t) noexcept {
    return {FmtArg::STIME, 32, false, nullptr, nullptr, 0.0, nullptr, uint32_t(t), 0};
}
inline FmtArg make_strength_vec_arg(const uint8_t* s, uint32_t width) noexcept {
    return {FmtArg::STRENGTH, width, false, nullptr, nullptr, 0.0, nullptr, 0, 0, s};
}
inline FmtArg make_strength_arg(uint8_t s8) noexcept {
    return {FmtArg::STRENGTH, 1, false, nullptr, nullptr, 0.0, nullptr, 0, s8};
}

void reset_timeformat(int design_prec) noexcept;
void set_timeformat(int units, int prec, const char* suff, int width) noexcept;

void format_display(char default_fmt, bool newline, const char* scope_name,
                    int scope_units, int scope_prec, int design_prec,
                    const char* task, const char* file, unsigned line,
                    const FmtArg* args, size_t nargs);
void warn_unhandled_case(const char* file, unsigned line, uint64_t now, const char* scope) noexcept;

uint64_t scale_time_u64(uint64_t now, int scope_units, int design_prec) noexcept;
double scale_time_real(uint64_t now, int scope_units, int design_prec) noexcept;
int32_t verilog_random(int32_t* seed) noexcept;
uint32_t verilog_urandom(int32_t* seed = nullptr) noexcept;
uint32_t verilog_urandom_range(uint32_t maxval, uint32_t minval) noexcept;
int32_t verilog_dist_uniform(int32_t* seed, int32_t start, int32_t end) noexcept;
uint32_t verilog_clog2(const uint64_t* a, const uint64_t* b, uint32_t width) noexcept;

template <unsigned W>
inline Vec4<32> vec4_clog2(const Vec4<W>& v) noexcept {
    if (v.has_xz()) return Vec4<32>::all_x();
    if constexpr (W <= 64) return Vec4<32>::from_u64(verilog_clog2(&v.a, &v.b, W));
    else return Vec4<32>::from_u64(verilog_clog2(v.a, v.b, W));
}

} // namespace ivl_rt

#endif // IVL_RT_HPP
