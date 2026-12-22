// Points on a fixed-point grid (volume_fixed.hpp): every sign claimed must be the exact one, no
// triangles that meet may be called apart, and those the grid resolves must be.

#include <wmtk/components/tracking/volume_fixed.hpp>
#include <wmtk/utils/Rational.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <random>

using namespace wmtk::components::tracking;
using Rat = wmtk::Rational;
using Q3 = std::array<Rat, 3>;

namespace {

constexpr long kGrid = 384;

fixed::Point on_grid(const Q3& x, const long k = kGrid)
{
    fixed::Point p;
    fixed::set(p, x, k);
    return p;
}

Q3 operator+(const Q3& a, const Q3& b)
{
    return {{a[0] + b[0], a[1] + b[1], a[2] + b[2]}};
}
Q3 operator-(const Q3& a, const Q3& b)
{
    return {{a[0] - b[0], a[1] - b[1], a[2] - b[2]}};
}
Q3 operator*(const Rat& s, const Q3& a)
{
    return {{s * a[0], s * a[1], s * a[2]}};
}

Rat orient2_q(const Q3& a, const Q3& b, const Q3& c, const int u1, const int u2)
{
    return (b[u1] - a[u1]) * (c[u2] - a[u2]) - (b[u2] - a[u2]) * (c[u1] - a[u1]);
}
Rat orient3_q(const Q3& a, const Q3& b, const Q3& c, const Q3& d)
{
    const Q3 u = b - a, v = c - a, w = d - a;
    return u[0] * (v[1] * w[2] - v[2] * w[1]) + u[1] * (v[2] * w[0] - v[0] * w[2]) +
           u[2] * (v[0] * w[1] - v[1] * w[0]);
}

struct Random
{
    std::mt19937_64 rng{7};

    int below(const int n) { return std::uniform_int_distribution<int>(0, n - 1)(rng); }
    /// In [-1, 1], over an odd denominator now and then.
    Rat number()
    {
        const Rat x(std::uniform_real_distribution<double>(-1, 1)(rng));
        return below(2) ? x : x / Rat(3. + 2 * below(5));
    }
    /// 1, or down to 2^-450: finer than the grid.
    Rat scale() { return below(3) ? Rat(std::ldexp(1., -below(450))) : Rat(1.); }
    Q3 vector()
    {
        const Rat s = scale();
        Q3 x = {{s * number(), s * number(), s * number()}};
        if (below(4) == 0) x[below(3)] = Rat(0.);
        return x;
    }
    /// Convex weights of three corners, the last one positive; zeros now and then.
    std::array<Rat, 3> weights()
    {
        const double a = below(4) ? std::uniform_real_distribution<double>(0, 0.5)(rng) : 0.;
        const double b = below(4) ? std::uniform_real_distribution<double>(0, 0.25)(rng) : 0.;
        return {{Rat(a), Rat(b), Rat(1.) - Rat(a) - Rat(b)}};
    }
};

fixed::Triangle corners(const std::array<fixed::Point, 3>& t)
{
    return {{&t[0], &t[1], &t[2]}};
}

} // namespace

TEST_CASE("fixed-orientations", "[fixed]")
{
    // Points far closer to a plane, a line and each other than their coordinates' size.
    Random r;
    int certain2 = 0, certain3 = 0;
    constexpr int n = 4000;
    for (int i = 0; i < n; ++i) {
        const Q3 a = {{r.number(), r.number(), r.number()}};
        const Q3 b = a + r.vector(), c = a + r.vector();
        Q3 d = a + r.number() * (b - a) + r.number() * (c - a);
        if (r.below(4)) d = d + r.vector();
        const fixed::Point fa = on_grid(a), fb = on_grid(b), fc = on_grid(c), fd = on_grid(d);
        const int s3 = fixed::orient3(fa, fb, fc, fd);
        if (s3 != 0) {
            REQUIRE(s3 == orient3_q(a, b, c, d).get_sign());
            ++certain3;
        }
        for (int k = 0; k < 3; ++k) {
            const int u1 = (k + 1) % 3, u2 = (k + 2) % 3;
            const int s2 = fixed::orient2(fa, fb, fd, u1, u2);
            if (s2 == 0) continue;
            REQUIRE(s2 == orient2_q(a, b, d, u1, u2).get_sign());
            ++certain2;
        }
    }
    // it does tell most of them
    CHECK(certain3 > n / 4);
    CHECK(certain2 > n);
}

TEST_CASE("fixed-differences", "[fixed]")
{
    Random r;
    for (const long k : {-20L, 0L, 60L, 384L}) {
        const Rat unit(std::ldexp(1., int(-k)));
        for (int i = 0; i < 500; ++i) {
            const Q3 a = {{r.number(), r.number(), r.number()}};
            const Q3 b = a + r.vector();
            const auto d = fixed::difference(on_grid(b, k), on_grid(a, k), k);
            for (int c = 0; c < 3; ++c) {
                const Rat off = b[c] - a[c] - Rat(d[c]);
                const Rat bound = unit + Rat(0x1p-51 * std::abs(d[c]));
                REQUIRE(off <= bound);
                REQUIRE(Rat(0.) - off <= bound);
            }
        }
    }
    // Subnormal regime (k > 1074, e.g. coordinates around 2^-700): differences can flush to
    // subnormals or zero, adding up to 2^-1074 before scaling by 2^sc.
    {
        const long k = 1084L;
        const Rat half(0.5);
        Rat p1075(std::ldexp(1.0, -1000));
        for (int i = 0; i < 75; ++i) p1075 = p1075 * half;
        Rat unit_k(std::ldexp(1.0, -1000));
        for (int i = 0; i < 84; ++i) unit_k = unit_k * half;
        const Q3 a = {{Rat(0.), Rat(0.), Rat(0.)}};
        const Q3 b = {{Rat(std::ldexp(1.0, -1070)), Rat(0.), p1075}};
        const auto d = fixed::difference(on_grid(b, k), on_grid(a, k), k);
        const double m = std::max({std::abs(d[0]), std::abs(d[1]), std::abs(d[2])});
        REQUIRE(std::isfinite(m));
        REQUIRE(m > 0.0);
        const int sc = -std::ilogb(m);
        const double err_rel =
            1.02 * (0x1p-51 + std::ldexp(1.0, int(std::clamp(long(sc) - k, -2000L, 2000L))) +
                    std::ldexp(1.0, sc - 1074)) +
            4e-308;
        const Rat scale_sc(std::ldexp(1.0, sc / 2));
        const Rat scale_rem(std::ldexp(1.0, sc - sc / 2));
        const Rat scale = scale_sc * scale_rem;
        for (int c = 0; c < 3; ++c) {
            const double scaled_d = std::ldexp(d[c], sc);
            const Rat scaled_off = (b[c] - a[c]) * scale - Rat(scaled_d);
            REQUIRE(scaled_off <= Rat(err_rel));
            REQUIRE(Rat(0.) - scaled_off <= Rat(err_rel));
            const Rat unscaled_off = b[c] - a[c] - Rat(d[c]);
            const Rat unscaled_bound =
                unit_k + Rat(0x1p-51 * std::abs(d[c])) + Rat(std::ldexp(1.0, -1074));
            REQUIRE(unscaled_off <= unscaled_bound);
            REQUIRE(Rat(0.) - unscaled_off <= unscaled_bound);
        }
    }
    // Overflow regime: differences exceeding DBL_MAX return infinity cleanly without int overflow.
    {
        const long k = -600L;
        const Q3 a = {{Rat(std::ldexp(-1.0, 1023)), Rat(0.), Rat(0.)}};
        const Q3 b = {{Rat(std::ldexp(1.0, 1023)), Rat(0.), Rat(0.)}};
        const auto d = fixed::difference(on_grid(b, k), on_grid(a, k), k);
        REQUIRE(std::isinf(d[0]));
        REQUIRE(d[0] > 0.0);
    }
}

TEST_CASE("fixed-meeting-triangles-are-not-apart", "[fixed]")
{
    // Pairs made to have a point in common, x -- inside both, on an edge or at a corner -- at all
    // scales: never apart.
    Random r;
    // the triangle (p, q, .) with x at the weights w
    const auto through = [](const Q3& x, const Q3& p, const Q3& q, const std::array<Rat, 3>& w) {
        return (Rat(1.) / w[2]) * (x - w[0] * p - w[1] * q);
    };
    for (int i = 0; i < 4000; ++i) {
        const Q3 x = {{r.number(), r.number(), r.number()}};
        const Q3 s0 = x + r.vector(), s1 = x + r.vector();
        const Q3 s2 = through(x, s0, s1, r.weights());
        const Q3 t0 = r.below(3) ? x + r.vector() : x + r.number() * (s0 - x); // coplanar, too
        const Q3 t1 = r.below(3) ? x + r.vector() : x + r.number() * (s1 - x);
        const Q3 t2 = through(x, t0, t1, r.weights());
        const std::array<fixed::Point, 3> s = {{on_grid(s0), on_grid(s1), on_grid(s2)}};
        const std::array<fixed::Point, 3> t = {{on_grid(t0), on_grid(t1), on_grid(t2)}};
        REQUIRE_FALSE(fixed::apart(corners(s), corners(t)));
        REQUIRE_FALSE(fixed::apart(corners(t), corners(s)));

        // sharing the corner a, and x too
        const Q3 a = x + r.vector();
        if (a == x) continue;
        const Q3 v1 = through(x, a, s0, r.weights()), w1 = through(x, a, t0, r.weights());
        REQUIRE_FALSE(fixed::apart_but_corner(on_grid(a), s[0], on_grid(v1), t[0], on_grid(w1)));

        // sharing the edge (a, s0), the third corners on one side of it in one plane
        const Rat beta = r.scale() * Rat(1. + r.below(3));
        const Q3 d = a + r.number() * (s0 - a) + beta * (s1 - a);
        REQUIRE_FALSE(fixed::apart_but_edge(on_grid(a), s[0], s[1], on_grid(d)));
    }
}

TEST_CASE("fixed-triangles-closer-than-double-doubles-are-apart", "[fixed]")
{
    // Coplanar and stacked pairs a gap of 2^-200 apart, near a corner far from the origin and
    // over a denominator of 3: apart. A gap finer than the grid: nothing is claimed.
    const Rat third = Rat(1.) / Rat(3.);
    const Q3 o = {{Rat(1.) + third, Rat(2.) + third, Rat(-1.) - third}};
    const auto at = [&](const Rat& x, const Rat& y, const Rat& z) {
        return on_grid(o + Q3{{x, y, z}});
    };
    const Rat zero(0.), one(1.);
    for (const int e : {200, 450}) {
        const Rat gap(std::ldexp(1., -e));
        const bool seen = e < kGrid;
        CAPTURE(e);
        // coplanar (z = x + y), on the two sides of x = 0 but for the gap
        const std::array<fixed::Point, 3> s = {
            {at(zero, zero, zero), at(zero, one, one), at(zero - one, zero, zero - one)}};
        const std::array<fixed::Point, 3> t = {
            {at(gap, zero, gap), at(gap, one, gap + one), at(one, zero, one)}};
        CHECK(fixed::apart(corners(s), corners(t)) == seen);
        // over each other, slanted: only the planes tell them apart
        const std::array<fixed::Point, 3> u = {
            {at(zero, zero, gap), at(zero, one, one + gap), at(zero - one, zero, gap - one)}};
        CHECK(fixed::apart(corners(s), corners(u)) == seen);
        // two needles in one plane from a corner, their long edges the gap apart at the far end
        CHECK(
            fixed::apart_but_corner(
                s[0],
                at(one, zero, one),
                at(one, zero - one, zero),
                at(one, gap, one + gap),
                at(one, one, one + one)) == seen);
        // a fold open by the gap
        CHECK(
            fixed::apart_but_edge(s[0], s[1], at(one, zero, one), at(one, zero, one + gap)) ==
            seen);
    }
    // on the two sides of an edge, in one plane
    CHECK(
        fixed::apart_but_edge(
            at(zero, zero, zero),
            at(zero, one, one),
            at(one, zero, one),
            at(zero - one, zero, zero - one)));
}
