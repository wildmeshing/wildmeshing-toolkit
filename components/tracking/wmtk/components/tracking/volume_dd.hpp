#pragma once

// Double-double arithmetic with proven error bounds: the middle precision between doubles and
// exact rationals.
//
// A double-double is a value hi + lo with |lo| <= ulp(hi) / 2, about 106 bits. The operations are
// those of Joldes, Muller and Popescu ("Tight and rigorous error bounds for basic building blocks
// of double-word arithmetic", ACM TOMS 2017), with their relative error bounds, as the 2D
// adaptive precision has them (segment_walk.cpp). Bounded carries a double-double and a bound on
// its distance to the exact value it stands for: every operation adds its own rounding to the
// bound, and the bounds themselves are computed in doubles rounded up (up()). A sign or a
// comparison is taken only where the bound proves it; otherwise the caller computes exactly.
// Inside this bounded double-double tier, no sign or comparison is decided by a tolerance.
//
// The bounds assume every double operation is rounded on its own (no fused multiply-adds but the
// explicit std::fma of two_prod and mul): the tracking component exports PUBLIC -ffp-contract=off
// (CMakeLists.txt), as wmtk/utils/dd.hpp needs too. No pragma here: one would change every file
// that includes the header.

#include <wmtk/utils/Rational.hpp>

#include <Eigen/Core>

#include <array>
#include <cfloat>
#include <cmath>
#include <utility>
#include <vector>

namespace wmtk::components::tracking::bounded {

/// Unit roundoff of IEEE double, round to nearest; its square; the absolute error of an
/// operation that underflows.
constexpr double kU = 0x1p-53;
constexpr double kU2 = 0x1p-106;
constexpr double kEta = 0x1p-1074;

/// A bound computed in doubles, made safe against its own rounding (a few operations' worth).
inline double up(const double b)
{
    return b * (1 + 16 * kU) + 4 * kEta;
}

struct DD
{
    double hi = 0, lo = 0;
};

inline DD two_sum(const double a, const double b)
{
    const double s = a + b;
    const double bb = s - a;
    return {s, (a - (s - bb)) + (b - bb)};
}
inline DD fast_two_sum(const double a, const double b)
{
    const double s = a + b;
    return {s, b - (s - a)};
}
inline DD two_prod(const double a, const double b)
{
    const double p = a * b;
    return {p, std::fma(a, b, -p)};
}
/// Within 3u^2 of a + b, relatively (JMP 2017, Algorithm 6).
inline DD add(const DD a, const DD b)
{
    const DD s = two_sum(a.hi, b.hi);
    const DD t = two_sum(a.lo, b.lo);
    const DD v = fast_two_sum(s.hi, s.lo + t.hi);
    return fast_two_sum(v.hi, t.lo + v.lo);
}
inline DD neg(const DD a)
{
    return {-a.hi, -a.lo};
}
inline DD sub(const DD a, const DD b)
{
    return add(a, neg(b));
}
/// Within 4u^2 of a b, relatively (JMP 2017, Algorithm 12, DWTimesDW3 with FMA).
inline DD mul(const DD a, const DD b)
{
    const DD c = two_prod(a.hi, b.hi);
    const double tl0 = a.lo * b.lo;
    const double tl1 = std::fma(a.hi, b.lo, tl0);
    const double cl2 = std::fma(a.lo, b.hi, tl1);
    return fast_two_sum(c.hi, c.lo + cl2);
}
/// Within 2u^2 of a b, relatively (JMP 2017, Algorithm 9, DWTimesFP3 with FMA).
inline DD mul(const DD a, const double b)
{
    const DD c = two_prod(a.hi, b);
    return fast_two_sum(c.hi, std::fma(a.lo, b, c.lo));
}
/// Within 16u^2 of a / b, relatively.
inline DD div(const DD a, const DD b)
{
    const double q1 = a.hi / b.hi;
    const DD r = add(a, neg(mul(b, q1)));
    const double q2 = r.hi / b.hi;
    const DD r2 = add(r, neg(mul(b, q2)));
    return add(fast_two_sum(q1, q2), DD{r2.hi / b.hi, 0});
}
inline double magnitude(const DD a)
{
    return std::abs(a.hi) + std::abs(a.lo);
}

/// A number known to within a bound: |exact - (v.hi + v.lo)| <= e.
///
/// Or, where it was computed from a box (a point known to within its bounds, as a box with
/// coordinates x in [-1, 1]^3), known to first order in x: the exact value at the box's point x
/// is v + g[0] x[0] + g[1] x[1] + g[2] x[2] + d, |d| <= e. An affine (centred) form: an
/// operation carries the terms in x exactly to first order, and only what is beyond them --
/// their products, the bounds' cross terms, roundings -- goes into e. A computation that stretches
/// the box by s takes its numbers to within about s times the box, where bounding every
/// intermediate value on its own (g folded into e at each operation) loses what the values share
/// and grows by the condition of each formula instead (the dependency problem: hundreds to
/// thousands of times a step of a map, which itself stretches by about 1). Without a box (g = 0:
/// every number but those) each operation is the plain one, bit for bit.
struct Bounded
{
    DD v;
    double e = 0;
    std::array<double, 3> g = {{0, 0, 0}};

    Bounded() = default;
    /// A double, exactly.
    explicit Bounded(const double d)
        : v{d, 0}
    {}
    Bounded(const DD d, const double err)
        : v(d)
        , e(err)
    {}
    double mag() const { return magnitude(v); }
    /// Whether it has terms in a box's coordinates.
    bool boxed() const { return g[0] != 0 || g[1] != 0 || g[2] != 0; }
    /// |g[0]| + |g[1]| + |g[2]|: how far the terms in x reach over the box (not rounded up).
    double spread() const { return std::abs(g[0]) + std::abs(g[1]) + std::abs(g[2]); }
    /// A bound on |exact - v| over the whole box: e, plus the reach of the terms in x.
    double rad() const { return boxed() ? up(e + spread()) : e; }
    /// 1 or -1 where the bound proves the sign, 0 where it cannot (an exact zero included).
    int sign() const
    {
        const double r = rad();
        if (!std::isfinite(v.hi) || !std::isfinite(v.lo) || !std::isfinite(r)) return 0;
        // |lo| <= u |hi|, so the value is at least |hi| (1 - u), and the product below, rounded,
        // is no more than that
        if (v.hi > 0 && v.hi * (1 - 4 * kU) > r) return 1;
        if (v.hi < 0 && -v.hi * (1 - 4 * kU) > r) return -1;
        return 0;
    }
    /// Whether the bound proves the value greater than the double x.
    bool above(const double x) const { return lower() > x; }
    /// A lower and an upper bound on the exact value, as doubles.
    double lower() const
    {
        const double r = rad();
        if (!std::isfinite(v.hi) || !std::isfinite(v.lo) || !std::isfinite(r)) return -INFINITY;
        return v.hi - up(r + std::abs(v.lo) + 4 * kU * std::abs(v.hi));
    }
    double upper() const
    {
        const double r = rad();
        if (!std::isfinite(v.hi) || !std::isfinite(v.lo) || !std::isfinite(r)) return INFINITY;
        return v.hi + up(r + std::abs(v.lo) + 4 * kU * std::abs(v.hi));
    }
};

/// a + b, or a - b (sign -1): the terms in x added, each sum within u of itself.
inline Bounded add_sub(const Bounded& a, const Bounded& b, const double sign)
{
    const double base = a.e + b.e + 4 * kU2 * (a.mag() + b.mag());
    Bounded r(add(a.v, DD{sign * b.v.hi, sign * b.v.lo}), 0);
    if (!a.boxed() && !b.boxed()) {
        r.e = up(base);
        return r;
    }
    for (int d = 0; d < 3; ++d) r.g[d] = a.g[d] + sign * b.g[d];
    r.e = up(base + kU * r.spread() + 4 * kEta);
    return r;
}
inline Bounded operator+(const Bounded& a, const Bounded& b)
{
    return add_sub(a, b, 1);
}
inline Bounded operator-(const Bounded& a, const Bounded& b)
{
    return add_sub(a, b, -1);
}
inline Bounded operator-(const Bounded& a)
{
    Bounded r(neg(a.v), a.e);
    for (int d = 0; d < 3; ++d) r.g[d] = -a.g[d];
    return r;
}
inline Bounded operator*(const Bounded& a, const Bounded& b)
{
    const double ma = a.mag(), mb = b.mag();
    const double base = ma * b.e + mb * a.e + a.e * b.e + 6 * kU2 * ma * mb;
    Bounded r(mul(a.v, b.v), 0);
    if (!a.boxed() && !b.boxed()) {
        r.e = up(base);
        return r;
    }
    // (va + ga x + da)(vb + gb x + db): the terms in x are va gb + vb ga, taken with the values'
    // high parts; beyond them the product of the terms in x, their products with the other's
    // bound, the low parts' share, and the coefficients' roundings (two products and a sum each)
    const double Ga = a.spread(), Gb = b.spread();
    for (int d = 0; d < 3; ++d) r.g[d] = a.v.hi * b.g[d] + b.v.hi * a.g[d];
    const double beyond = Ga * Gb + Ga * b.e + Gb * a.e + std::abs(a.v.lo) * Gb +
                          std::abs(b.v.lo) * Ga +
                          3 * kU * (std::abs(a.v.hi) * Gb + std::abs(b.v.hi) * Ga) + 12 * kEta;
    r.e = up(base + beyond);
    return r;
}
/// a / b, if the bound proves b away from zero (else false, nothing set).
inline bool divide(const Bounded& a, const Bounded& b, Bounded& out)
{
    const double Ga = a.spread(), Gb = b.spread();
    if (!std::isfinite(a.v.hi) || !std::isfinite(a.v.lo) || !std::isfinite(a.e) ||
        !std::isfinite(b.v.hi) || !std::isfinite(b.v.lo) || !std::isfinite(b.e) ||
        !std::isfinite(Ga) || !std::isfinite(Gb)) {
        return false;
    }
    const bool boxed = a.boxed() || b.boxed();
    // |b| at least this much: |b.v.hi| less |b.v.lo| (<= u|b.v.hi|), rounding, b's bound and the
    // reach of its terms in x
    const double reach_b = boxed ? up(Gb) : 0.0;
    const double low = (std::abs(b.v.hi) * (1 - 4 * kU) - b.e - reach_b) * (1 - 4 * kU);
    if (!(low > 0) || !std::isfinite(low)) return false;
    const DD q = div(a.v, b.v);
    if (!std::isfinite(q.hi) || !std::isfinite(q.lo)) return false;
    const double mq = magnitude(q);
    // x/y - a/b = ((x - a) - (a/b)(y - b)) / y, |y| >= low; + 16*kEta/low covers subnormal r
    const double base = (a.e + mq * (1 + 32 * kU2) * b.e + 16 * kEta) / low + 17 * kU2 * mq;
    Bounded r(q, 0);
    if (!boxed) {
        r.e = up(base);
    } else {
        // a/b - q = (a - q b) / b, and a - q b = (va - q vb) + h x + (da - q db), h = ga - q gb:
        // the terms in x are h / vb; beyond them h x (1/b - 1/vb), |1/b - 1/vb| <= (Gb + eb) /
        // low^2, and the coefficients' roundings (h's two operations, the division, vb's low
        // part: within 6u of H / low, H = sum |ga| + |q| |gb| >= sum |h|)
        double H = 0;
        for (int d = 0; d < 3; ++d) {
            r.g[d] = (a.g[d] - q.hi * b.g[d]) / b.v.hi;
            H += std::abs(a.g[d]) + mq * std::abs(b.g[d]);
        }
        const double beyond = up(H * (Gb + b.e) / low) / low + 6 * kU * H / low + 12 * kEta;
        r.e = up(base + beyond);
    }
    if (!std::isfinite(r.e) || !std::isfinite(r.spread())) return false;
    out = r;
    return true;
}

/// A rational, rounded to a double-double, with a bound on that rounding. A double (a dyadic
/// numerator of at most 53 bits over a power of two) exactly; otherwise from the integer
/// quotient of its numerator, scaled, by its denominator, to about 110 bits: no gcd, no
/// rational arithmetic.
inline Bounded of(const wmtk::Rational& x)
{
    const mpz_srcptr num = mpq_numref(x.value), den = mpq_denref(x.value);
    const int s = mpz_sgn(num);
    if (s == 0) return Bounded(0.);
    const size_t nb = mpz_sizeinbase(num, 2), db = mpz_sizeinbase(den, 2);
    const bool den_pow2 = (mpz_scan1(den, 0) == db - 1);
    if (nb <= 53 && den_pow2) {
        const double d = x.to_double(); // exact: a double, unless below the normal range or inf
        if (std::isfinite(d) && std::abs(d) >= DBL_MIN) return Bounded(d);
    }
    const long a = long(nb) - long(db); // 2^(a-1) < |x| < 2^(a+1)
    if (a < -900) {
        // far down the range: zero, within |x|
        return Bounded(DD{0, 0}, std::ldexp(1., int(std::max(a + 2, -1074L))) + 4 * kEta);
    }
    struct Scratch
    {
        mpz_t q, t;
        Scratch()
        {
            mpz_init(q);
            mpz_init(t);
        }
        ~Scratch()
        {
            mpz_clear(q);
            mpz_clear(t);
        }
    };
    thread_local Scratch sc;
    // q = trunc(num 2^k / den) with about 112 bits; x = (q + f) 2^-k, 0 <= |f| < 1
    const long k = 112 - a;
    if (den_pow2) {
        const long net = k - long(db - 1);
        if (net >= 0) {
            mpz_mul_2exp(sc.q, num, mp_bitcnt_t(net));
        } else {
            mpz_tdiv_q_2exp(sc.q, num, mp_bitcnt_t(-net));
        }
    } else {
        if (k >= 0) {
            mpz_mul_2exp(sc.t, num, mp_bitcnt_t(k));
        } else {
            mpz_tdiv_q_2exp(sc.t, num, mp_bitcnt_t(-k)); // dropped bits: |f| < 2 then
        }
        mpz_tdiv_q(sc.q, sc.t, den);
    }
    // q as two doubles, exactly where it fits in 106 bits, else hi, mid and the rest bounded
    const size_t qb = mpz_sizeinbase(sc.q, 2);
    const long drop = long(qb) > 106 ? long(qb) - 106 : 0;
    if (drop > 0) mpz_tdiv_q_2exp(sc.q, sc.q, mp_bitcnt_t(drop));
    // the top 53 bits, then the next ones
    mpz_tdiv_q_2exp(sc.t, sc.q, mp_bitcnt_t(qb - size_t(drop) > 53 ? qb - size_t(drop) - 53 : 0));
    const long shift_hi = long(qb - size_t(drop) > 53 ? qb - size_t(drop) - 53 : 0);
    const double h = mpz_get_d(sc.t); // exact: at most 53 bits
    mpz_mul_2exp(sc.t, sc.t, mp_bitcnt_t(shift_hi));
    mpz_sub(sc.t, sc.q, sc.t);
    const double l = mpz_get_d(sc.t); // exact: below 2^53
    const long e2 = drop - k; // x ~ (h 2^shift_hi + l) 2^e2
    const double hi = std::ldexp(h, int(shift_hi + e2)), lo = std::ldexp(l, int(e2));
    if (!std::isfinite(hi)) return Bounded(DD{hi, 0}, INFINITY);
    const DD v = two_sum(hi, lo);
    // the truncations: of the quotient (one unit), of the numerator's shift (two units), of
    // the drop (one unit at 2^drop): at most 4 units of 2^e2, plus any underflow of lo
    const double err = 4 * std::ldexp(1., int(e2)) + (lo == 0 && l != 0 ? DBL_MIN : 0) + 4 * kEta;
    return Bounded(v, up(err + 4 * kU2 * std::abs(hi)));
}

using Point = std::array<Bounded, 3>;

inline Point of(const std::array<wmtk::Rational, 3>& x)
{
    return {{of(x[0]), of(x[1]), of(x[2])}};
}
inline Point of(const Eigen::Vector3d& x)
{
    return {{Bounded(x[0]), Bounded(x[1]), Bounded(x[2])}};
}
inline Point operator-(const Point& a, const Point& b)
{
    return {{a[0] - b[0], a[1] - b[1], a[2] - b[2]}};
}
inline Point operator+(const Point& a, const Point& b)
{
    return {{a[0] + b[0], a[1] + b[1], a[2] + b[2]}};
}
inline Point operator*(const Bounded& s, const Point& a)
{
    return {{s * a[0], s * a[1], s * a[2]}};
}
/// The union of two bounds, in double-doubles: a's value and terms in x, within its own bound
/// and the reach of b's difference from it plus b's bound (the difference within its rounding,
/// as operator- bounds it). For each x in the box, the exact value b stands for is then within
/// the result's bound of a's value and terms there.
inline Bounded hull(const Bounded& a, const Bounded& b)
{
    const DD d = sub(b.v, a.v);
    double dg = 0;
    for (int k = 0; k < 3; ++k) dg += std::abs(b.g[k] - a.g[k]);
    const double reach =
        up(magnitude(d) + b.e + 4 * kU2 * (a.mag() + b.mag()) + dg * (1 + 4 * kU) + 4 * kEta);
    // unbounded where either is (std::max would drop a NaN)
    if (!std::isfinite(reach) || !std::isfinite(a.e) || !std::isfinite(a.v.hi) ||
        !std::isfinite(a.v.lo) || !std::isfinite(a.spread())) {
        return Bounded(a.v, INFINITY);
    }
    Bounded r(a.v, up(std::max(a.e, reach)));
    r.g = a.g;
    return r;
}
inline Point hull(const Point& a, const Point& b)
{
    return {{hull(a[0], b[0]), hull(a[1], b[1]), hull(a[2], b[2])}};
}
/// det[a; b; c] of three vectors.
inline Bounded det3(const Point& a, const Point& b, const Point& c)
{
    const Bounded m0 = b[1] * c[2] - b[2] * c[1];
    const Bounded m1 = b[0] * c[2] - b[2] * c[0];
    const Bounded m2 = b[0] * c[1] - b[1] * c[0];
    return a[0] * m0 - a[1] * m1 + a[2] * m2;
}
/// det(b - a, c - a, d - a): six times the signed volume of (a, b, c, d).
inline Bounded orient(const Point& a, const Point& b, const Point& c, const Point& d)
{
    return det3(b - a, c - a, d - a);
}

/// The double-double's two doubles as an exact rational.
inline wmtk::Rational exact(const DD v)
{
    return wmtk::Rational(v.hi) + wmtk::Rational(v.lo);
}

// ---- Exact sums of products of doubles, as floating-point expansions (Shewchuk, "Adaptive
// precision floating-point arithmetic and fast robust geometric predicates", 1997): a value is
// a sum of doubles, nonoverlapping and increasing in magnitude, computed with error-free
// transformations -- exactly, as long as no product underflows (`ok` is cleared then, and the
// caller computes with rationals instead).

struct Expansion
{
    std::vector<double> c; // nonoverlapping, increasing magnitude, no zeros
    bool ok = true;
};

/// e += b, exactly (Grow-Expansion with zero elimination), in place: each component is written
/// at or before the one just read, so it takes no new vector (the map places every point with a
/// few dozen of these).
inline void grow_into(Expansion& e, const double b)
{
    e.ok = e.ok && std::isfinite(b);
    if (!e.ok) {
        e.c.clear();
        return;
    }
    double q = b;
    size_t n = 0;
    for (size_t k = 0; k < e.c.size(); ++k) {
        const DD s = two_sum(q, e.c[k]);
        if (!std::isfinite(s.hi) || !std::isfinite(s.lo)) {
            e.ok = false;
            e.c.clear();
            return;
        }
        if (s.lo != 0) e.c[n++] = s.lo;
        q = s.hi;
    }
    e.c.resize(n);
    if (q != 0) e.c.push_back(q);
}
/// e + b, exactly.
inline Expansion grow(const Expansion& e, const double b)
{
    Expansion h = e;
    grow_into(h, b);
    return h;
}
/// e + f, exactly.
inline Expansion sum(Expansion e, const Expansion& f)
{
    e.ok = e.ok && f.ok;
    if (!e.ok) return e;
    for (const double x : f.c) grow_into(e, x);
    return e;
}
/// h = e b, exactly where no product underflows or overflows (Scale-Expansion, by growing); h's
/// vector is reused.
inline void scale_into(Expansion& h, const Expansion& e, const double b)
{
    h.c.clear();
    h.ok = e.ok && std::isfinite(b);
    if (!h.ok || b == 0) return;
    for (const double x : e.c) {
        const DD p = two_prod(x, b);
        // an error-free product needs both parts finite and its low part representable (far from
        // underflow, including complete underflow to 0 since x != 0 and b != 0)
        if (!std::isfinite(p.hi) || !std::isfinite(p.lo) || std::abs(p.hi) < 0x1p-960) {
            h.ok = false;
            return;
        }
        grow_into(h, p.lo);
        grow_into(h, p.hi);
    }
}
/// e b, exactly where no product underflows or overflows.
inline Expansion scale(const Expansion& e, const double b)
{
    Expansion h;
    scale_into(h, e, b);
    return h;
}
inline Expansion of_dd(const DD v)
{
    Expansion e;
    e.ok = std::isfinite(v.hi) && std::isfinite(v.lo);
    if (!e.ok) return e;
    if (v.lo != 0) e.c.push_back(v.lo);
    if (v.hi != 0) e.c.push_back(v.hi);
    return e;
}
/// The expansion's value as a double-double, with a bound: its components summed from the
/// smallest, each step within 4u^2 of the magnitudes so far.
inline Bounded bounded(const Expansion& e)
{
    if (!e.ok) return Bounded(DD{0, 0}, INFINITY);
    DD s{0, 0};
    double mag = 0, err = 0;
    for (const double x : e.c) {
        s = add(s, DD{x, 0});
        mag += std::abs(x);
        err += 4 * kU2 * mag + 2 * kEta;
    }
    return Bounded(s, up(err));
}
inline wmtk::Rational rational(const Expansion& e)
{
    wmtk::Rational r(0.);
    for (const double x : e.c) r = r + wmtk::Rational(x);
    return r;
}

} // namespace wmtk::components::tracking::bounded
