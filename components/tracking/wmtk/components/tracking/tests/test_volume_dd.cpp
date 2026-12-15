// Double-doubles with error bounds (dd.hpp): every bound must hold against exact rationals, and
// every sign it claims must be the exact sign.

#include <wmtk/components/tracking/volume_dd.hpp>
#include <wmtk/utils/Rational.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <random>

using namespace wmtk::components::tracking;
using Rat = wmtk::Rational;

namespace {

Rat abs_q(const Rat& x)
{
    return x.get_sign() < 0 ? Rat(0.) - x : x;
}

/// Whether |exact - b| <= b.e, exactly.
bool holds(const Rat& exact, const bounded::Bounded& b)
{
    return abs_q(exact - bounded::exact(b.v)) <= Rat(b.e);
}

/// A rational with a large odd denominator: what the exact map's arithmetic makes.
Rat random_rational(std::mt19937_64& rng)
{
    std::uniform_real_distribution<double> u(-1, 1);
    std::uniform_int_distribution<int> ex(-60, 60);
    Rat x(std::ldexp(u(rng), ex(rng)));
    for (int k = 0; k < 3; ++k) x = x + Rat(std::ldexp(u(rng), ex(rng) - 60)) / Rat(3. + 2 * k);
    return x;
}

} // namespace

TEST_CASE("dd-bounds", "[dd]")
{
    std::mt19937_64 rng(7);
    for (int it = 0; it < 2000; ++it) {
        const Rat x = random_rational(rng), y = random_rational(rng);
        const bounded::Bounded a = bounded::of(x), b = bounded::of(y);
        REQUIRE(holds(x, a));
        REQUIRE(holds(y, b));
        // the bound is tight: about 2^-104 of the value at most
        REQUIRE(a.e <= std::ldexp(std::abs(x.to_double()), -100) + 1e-300);
        REQUIRE(holds(x + y, a + b));
        REQUIRE(holds(x - y, a - b));
        REQUIRE(holds(x * y, a * b));
        bounded::Bounded q;
        if (bounded::divide(a, b, q)) REQUIRE(holds(x / y, q));
        // signs claimed are exact
        const bounded::Bounded d = a - b;
        if (d.sign() != 0) REQUIRE(d.sign() == (x - y).get_sign());
        // errors carried: an input known only to within a bound
        const bounded::Bounded fuzzy(a.v, std::ldexp(std::abs(a.v.hi), -80));
        const Rat moved = x + Rat(std::ldexp(std::abs(a.v.hi), -81));
        REQUIRE(holds(moved * y, fuzzy * b));
        REQUIRE(holds(moved - y, fuzzy - b));
    }
    // doubles and dyadic numbers convert exactly
    REQUIRE(bounded::of(Rat(0.1)).e == 0);
    REQUIRE(bounded::of(Rat(-3.5)).e == 0);
    // a value far below the normal range: zero within its bound
    const Rat tiny = Rat(std::ldexp(1., -1000)) * Rat(std::ldexp(1., -1000)) / Rat(3.);
    REQUIRE(holds(tiny, bounded::of(tiny)));
    // overflow / non-finite values must never claim a sign or valid quotient
    const bounded::Bounded big(1e308);
    const bounded::Bounded ov = big + big;
    REQUIRE(ov.sign() == 0);
    bounded::Bounded qov;
    REQUIRE_FALSE(bounded::divide(ov, bounded::Bounded(1.), qov));
    // huge dyadic rational above DBL_MAX must not claim finite exact conversion
    const Rat huge = Rat(std::ldexp(1., 1000)) * Rat(std::ldexp(1., 100));
    REQUIRE(bounded::of(huge).sign() == 0);
    // lower/upper bounds must enclose exact value even near ulp boundaries
    for (int it = 0; it < 500; ++it) {
        const Rat x = random_rational(rng);
        const bounded::Bounded a = bounded::of(x);
        REQUIRE(Rat(a.lower()) <= x);
        REQUIRE(x <= Rat(a.upper()));
    }
    // subnormal/tiny division keeps valid error bound or declines
    const Rat num_tiny = Rat(std::ldexp(1., -1010)) / Rat(3.);
    const Rat den_tiny = Rat(std::ldexp(1., -600)) / Rat(7.);
    bounded::Bounded qtiny;
    if (bounded::divide(bounded::of(num_tiny), bounded::of(den_tiny), qtiny)) {
        REQUIRE(holds(num_tiny / den_tiny, qtiny));
    }
}

TEST_CASE("dd-orient", "[dd]")
{
    // a nearly flat tet: its sign decided where the bound allows, and always right
    std::mt19937_64 rng(11);
    std::uniform_real_distribution<double> u(-1, 1);
    int decided = 0;
    for (int it = 0; it < 500; ++it) {
        std::array<std::array<Rat, 3>, 4> P;
        for (int k = 0; k < 3; ++k) {
            for (int d = 0; d < 3; ++d) P[k][d] = Rat(u(rng));
        }
        // the fourth corner on the plane of the first three, moved off it by 2^-n
        const Rat s(u(rng) * 0.5 + 0.25), t(u(rng) * 0.25 + 0.25);
        const int n = 40 + it % 80;
        for (int d = 0; d < 3; ++d) {
            P[3][d] = P[0][d] + s * (P[1][d] - P[0][d]) + t * (P[2][d] - P[0][d]) +
                      Rat(d == 2 ? std::ldexp(1., -n) : 0.) / Rat(3.);
        }
        std::array<bounded::Point, 4> D;
        for (int k = 0; k < 4; ++k) D[k] = bounded::of(P[k]);
        const bounded::Bounded o = bounded::orient(D[0], D[1], D[2], D[3]);
        std::array<Rat, 3> e1, e2, e3;
        for (int d = 0; d < 3; ++d) {
            e1[d] = P[1][d] - P[0][d];
            e2[d] = P[2][d] - P[0][d];
            e3[d] = P[3][d] - P[0][d];
        }
        const Rat det = e1[0] * (e2[1] * e3[2] - e2[2] * e3[1]) -
                        e1[1] * (e2[0] * e3[2] - e2[2] * e3[0]) +
                        e1[2] * (e2[0] * e3[1] - e2[1] * e3[0]);
        REQUIRE(holds(det, o));
        if (o.sign() != 0) {
            REQUIRE(o.sign() == det.get_sign());
            ++decided;
        }
    }
    // double-doubles tell far thinner tets than doubles can (2^-40 .. 2^-120 here)
    CHECK(decided > 250);
}

TEST_CASE("dd-expansions", "[dd]")
{
    std::mt19937_64 rng(3);
    std::uniform_real_distribution<double> u(-1, 1);
    for (int it = 0; it < 500; ++it) {
        bounded::Expansion e;
        Rat x(0.);
        for (int k = 0; k < 6; ++k) {
            const double c = std::ldexp(u(rng), -20 * k);
            e = bounded::grow(e, c);
            x = x + Rat(c);
        }
        REQUIRE(bounded::rational(e) == x);
        const double s = u(rng) * 1e3;
        const bounded::Expansion f = bounded::scale(e, s);
        REQUIRE(f.ok);
        REQUIRE(bounded::rational(f) == x * Rat(s));
        REQUIRE(bounded::rational(bounded::sum(e, f)) == x + x * Rat(s));
        REQUIRE(holds(x, bounded::bounded(e)));
    }
    // full underflow to zero and overflow must clear ok
    const bounded::Expansion tiny_e = bounded::grow(bounded::Expansion{}, 1e-200);
    REQUIRE_FALSE(bounded::scale(tiny_e, 1e-200).ok);
    const bounded::Expansion big_e = bounded::grow(bounded::Expansion{}, 1e200);
    REQUIRE_FALSE(bounded::scale(big_e, 1e200).ok);
    REQUIRE(bounded::bounded(bounded::scale(tiny_e, 1e-200)).sign() == 0);
}
