#pragma once

// Rational points on a fixed-point grid: a filter for orientations finer than double-doubles and
// far cheaper than the rationals.
//
// A coordinate x is kept as the integer floor(x 2^k), less than one unit from x 2^k, for a k the
// caller picks (one k for all the points of a predicate). An orientation of the integers is then
// computed exactly, and is off the orientation of the points by no more than their errors make
// of it, bounded from the lengths of the integers in bits: its sign is returned where it is past
// that bound, and 0 where not. So a sign returned is the exact one, and 0 says nothing -- unlike
// double-doubles, whose 106 bits run out on points closer than that, k is as fine as asked for;
// and unlike the rationals, whose denominators multiply, the integers stay k bits long.

#include <wmtk/utils/Rational.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace wmtk::components::tracking::fixed {

/// An mpz_t that cleans up after itself.
struct Int
{
    mpz_t z;
    Int() { mpz_init(z); }
    ~Int() { mpz_clear(z); }
    Int(Int&& o) noexcept
    {
        mpz_init(z);
        mpz_swap(z, o.z);
    }
    Int& operator=(Int&& o) noexcept
    {
        mpz_swap(z, o.z);
        return *this;
    }
    Int(const Int&) = delete;
    Int& operator=(const Int&) = delete;

    /// |z| < 2^bits().
    long bits() const { return mpz_sgn(z) == 0 ? 0 : long(mpz_sizeinbase(z, 2)); }
};

using Point = std::array<Int, 3>;

/// The integers of a point: floor(x 2^k).
inline void set(Point& out, const std::array<wmtk::Rational, 3>& x, const long k)
{
    thread_local Int t;
    for (int d = 0; d < 3; ++d) {
        const mpz_srcptr num = mpq_numref(x[d].value), den = mpq_denref(x[d].value);
        const mp_bitcnt_t den_bits = mpz_sizeinbase(den, 2);
        if (mpz_scan1(den, 0) + 1 == den_bits) { // a power of two
            const long s = k - long(den_bits - 1);
            if (s >= 0) {
                mpz_mul_2exp(out[d].z, num, mp_bitcnt_t(s));
            } else {
                mpz_fdiv_q_2exp(out[d].z, num, mp_bitcnt_t(-s));
            }
        } else if (k >= 0) {
            mpz_mul_2exp(t.z, num, mp_bitcnt_t(k));
            mpz_fdiv_q(out[d].z, t.z, den);
        } else {
            mpz_mul_2exp(t.z, den, mp_bitcnt_t(-k));
            mpz_fdiv_q(out[d].z, num, t.z);
        }
    }
}

// Below, every coordinate is off by less than one unit and always downwards, so a difference of
// two is off by less than one unit too.

/// Sign of the orientation of (a, b, c) in the plane of the axes u1, u2; 0 where not certain.
inline int orient2(const Point& a, const Point& b, const Point& c, const int u1, const int u2)
{
    struct Scratch
    {
        Int b1, b2, c1, c2, l, r;
    };
    thread_local Scratch s;
    mpz_sub(s.b1.z, b[u1].z, a[u1].z);
    mpz_sub(s.b2.z, b[u2].z, a[u2].z);
    mpz_sub(s.c1.z, c[u1].z, a[u1].z);
    mpz_sub(s.c2.z, c[u2].z, a[u2].z);
    mpz_mul(s.l.z, s.b1.z, s.c2.z);
    mpz_mul(s.r.z, s.b2.z, s.c1.z);
    mpz_sub(s.l.z, s.l.z, s.r.z);
    // A product p q of differences is off by less than |p| + |q| + 1, so the two together by less
    // than 4 2^m + 2 < 2^(m + 3), every |difference| < 2^m.
    const long m = std::max({s.b1.bits(), s.b2.bits(), s.c1.bits(), s.c2.bits()});
    return s.l.bits() >= m + 4 ? mpz_sgn(s.l.z) : 0; // then |l| >= 2^(m + 3)
}

/// The plane through three points, for the sides of other points.
struct Plane
{
    /// Through a, b, c (a is kept by reference).
    void set(const Point& a, const Point& b, const Point& c)
    {
        origin = &a;
        nu = nv = 0;
        for (int i = 0; i < 3; ++i) {
            mpz_sub(u[i].z, b[i].z, a[i].z);
            mpz_sub(v[i].z, c[i].z, a[i].z);
            nu = std::max(nu, u[i].bits());
            nv = std::max(nv, v[i].bits());
        }
        for (int i = 0; i < 3; ++i) {
            const int j = (i + 1) % 3, k = (i + 2) % 3;
            mpz_mul(n[i].z, u[j].z, v[k].z);
            mpz_submul(n[i].z, u[k].z, v[j].z);
        }
    }
    /// Sign of det(b - a, c - a, d - a); 0 where not certain.
    int side(const Point& d)
    {
        long nw = 0;
        mpz_set_ui(det.z, 0);
        for (int i = 0; i < 3; ++i) {
            mpz_sub(w.z, d[i].z, (*origin)[i].z);
            nw = std::max(nw, w.bits());
            mpz_addmul(det.z, n[i].z, w.z);
        }
        // Entries below 2^nu, 2^nv, 2^nw, each off by less than 1: a product of three is off by
        // less than 2^(nu + nv) + 2^(nu + nw + 1) + 2^(nv + nw + 2) <= 7 2^m, m the largest sum
        // of two of the lengths, and the six products together by less than 42 2^m < 2^(m + 6).
        const long m = nu + nv + nw - std::min({nu, nv, nw});
        return det.bits() >= m + 7 ? mpz_sgn(det.z) : 0;
    }

private:
    const Point* origin = nullptr;
    std::array<Int, 3> u, v, n;
    Int w, det;
    long nu = 0, nv = 0;
};

/// Sign of det(b - a, c - a, d - a); 0 where not certain.
inline int orient3(const Point& a, const Point& b, const Point& c, const Point& d)
{
    thread_local Plane p;
    p.set(a, b, c);
    return p.side(d);
}

using Triangle = std::array<const Point*, 3>;

/// Whether, in the plane of the axes u1, u2, triangle t is strictly beyond the line through an
/// edge of triangle s, seen from s (false where not certain). s may be degenerate there.
inline bool beyond_edge(const Triangle& s, const Triangle& t, const int u1, const int u2)
{
    struct Scratch
    {
        Int e1, e2, d1, d2;
        std::array<Int, 4> f;
        Int gap;
    };
    thread_local Scratch c;
    for (int k = 0; k < 3; ++k) {
        const Point& a = *s[k];
        const Point& b = *s[(k + 1) % 3];
        const std::array<const Point*, 4> x = {{s[(k + 2) % 3], t[0], t[1], t[2]}};
        mpz_sub(c.e1.z, b[u1].z, a[u1].z);
        mpz_sub(c.e2.z, b[u2].z, a[u2].z);
        long m = std::max(c.e1.bits(), c.e2.bits());
        for (int i = 0; i < 4; ++i) {
            mpz_sub(c.d1.z, (*x[i])[u1].z, a[u1].z);
            mpz_sub(c.d2.z, (*x[i])[u2].z, a[u2].z);
            m = std::max({m, c.d1.bits(), c.d2.bits()});
            mpz_mul(c.f[i].z, c.e1.z, c.d2.z);
            mpz_submul(c.f[i].z, c.e2.z, c.d1.z);
        }
        // Each value is off by less than 2^(m + 3) (see orient2), a difference of two by less
        // than 2^(m + 4). s takes the values between 0 and f[0], t those of its corners.
        const bool up = mpz_sgn(c.f[1].z) > 0;
        const Int* nearest = &c.f[1];
        for (int i = 2; i < 4; ++i) {
            const int cmp = mpz_cmp(c.f[i].z, nearest->z);
            if (up ? cmp < 0 : cmp > 0) nearest = &c.f[i];
        }
        if (mpz_sgn(nearest->z) != (up ? 1 : -1) || nearest->bits() < m + 5) continue;
        if (mpz_sgn(c.f[0].z) == (up ? 1 : -1)) {
            mpz_sub(c.gap.z, nearest->z, c.f[0].z);
            if (mpz_sgn(c.gap.z) != (up ? 1 : -1) || c.gap.bits() < m + 5) continue;
        }
        return true;
    }
    return false;
}

/// Whether triangles s and t (no corner in common) are certainly disjoint: their boxes apart, one
/// strictly on a side of the other's plane, or strictly beyond an edge of it in a projection.
inline bool apart(const Triangle& s, const Triangle& t)
{
    // floor is monotone: a smaller integer is a smaller coordinate
    const auto below = [](const Triangle& p, const Triangle& q, const int d) {
        for (const Point* a : p) {
            for (const Point* b : q) {
                if (mpz_cmp((*a)[d].z, (*b)[d].z) >= 0) return false;
            }
        }
        return true;
    };
    for (int d = 0; d < 3; ++d) {
        if (below(s, t, d) || below(t, s, d)) return true;
    }
    thread_local Plane plane;
    const auto one_side = [](const Triangle& p, const Triangle& q) {
        plane.set(*p[0], *p[1], *p[2]);
        const int o = plane.side(*q[0]);
        return o != 0 && plane.side(*q[1]) == o && plane.side(*q[2]) == o;
    };
    if (one_side(s, t) || one_side(t, s)) return true;
    for (int d = 0; d < 3; ++d) {
        const int u1 = (d + 1) % 3, u2 = (d + 2) % 3;
        if (beyond_edge(s, t, u1, u2) || beyond_edge(t, s, u1, u2)) return true;
    }
    return false;
}

/// Whether triangles (a, s1, s2) and (a, t1, t2) certainly meet only at a: one strictly on a side
/// of the other's plane but for a, or, in a projection, on the two sides of a line through a and
/// another corner.
inline bool
apart_but_corner(const Point& a, const Point& s1, const Point& s2, const Point& t1, const Point& t2)
{
    thread_local Plane plane;
    const auto one_side = [&a](const Point& p1, const Point& p2, const Point& q1, const Point& q2) {
        plane.set(a, p1, p2);
        const int o = plane.side(q1);
        return o != 0 && plane.side(q2) == o;
    };
    if (one_side(s1, s2, t1, t2) || one_side(t1, t2, s1, s2)) return true;
    for (int d = 0; d < 3; ++d) {
        const int u1 = (d + 1) % 3, u2 = (d + 2) % 3;
        const auto split = [&](const Point& r, const Point& o, const Point& p, const Point& q) {
            const int so = orient2(a, r, o, u1, u2);
            return so != 0 && orient2(a, r, p, u1, u2) == -so && orient2(a, r, q, u1, u2) == -so;
        };
        if (split(s1, s2, t1, t2) || split(s2, s1, t1, t2) || split(t1, t2, s1, s2) ||
            split(t2, t1, s1, s2)) {
            return true;
        }
    }
    return false;
}

/// Whether triangles (a, b, c) and (a, b, d) certainly meet only along (a, b): they are not
/// coplanar, or c and d are on the two sides of (a, b) in a projection.
inline bool apart_but_edge(const Point& a, const Point& b, const Point& c, const Point& d)
{
    if (orient3(a, b, c, d) != 0) return true;
    for (int k = 0; k < 3; ++k) {
        const int u1 = (k + 1) % 3, u2 = (k + 2) % 3;
        const int o = orient2(a, b, c, u1, u2);
        if (o != 0 && orient2(a, b, d, u1, u2) == -o) return true;
    }
    return false;
}

/// a - b as doubles, for points on the grid of 2^-k: each within 2^-52 of itself, relatively,
/// one unit (2^-k) of the exact difference, and 2^-1074 in the subnormal range (where finite).
inline std::array<double, 3> difference(const Point& a, const Point& b, const long k)
{
    thread_local Int t;
    std::array<double, 3> r;
    for (int d = 0; d < 3; ++d) {
        mpz_sub(t.z, a[d].z, b[d].z);
        signed long e = 0;
        const double f = mpz_get_d_2exp(&e, t.z); // truncated
        r[d] = std::ldexp(f, int(std::clamp(long(e) - k, -2000L, 2000L)));
    }
    return r;
}

/// How far a coordinate of difference(a, b, k), times 2^s in doubles, may be from the exact one
/// times 2^s, where all of them are below 2 then: by 2^-51 (relative), a unit of the grid, what
/// underflowed in difference (2^-1074 before the scaling), and what underflows in the scaling.
inline double scaled_difference_error(const int s, const long k)
{
    const auto pow2 = [](const long e) {
        return std::ldexp(1.0, int(std::clamp(e, -2000L, 2000L)));
    };
    return 1.02 * (0x1p-51 + pow2(long(s) - k) + pow2(long(s) - 1074L)) + 4e-308;
}

} // namespace wmtk::components::tracking::fixed
