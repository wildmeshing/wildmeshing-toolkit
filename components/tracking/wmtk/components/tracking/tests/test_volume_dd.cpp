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

TEST_CASE("dd-affine", "[dd]")
{
    // Numbers with terms in a box's coordinates x in [-1, 1]^3: at every x the exact value is
    // within e of v + g.x, through every operation; and an operation keeps what its operands
    // share (the dependency problem) where bounding each value on its own would not.
    std::mt19937_64 rng(11);
    std::uniform_real_distribution<double> u(-1, 1);
    std::uniform_int_distribution<int> ex(-50, -10);
    // a number with terms in x (none for about one in four), and its exact value at x: v + g.x
    // and a share t in [-1, 1] of its bound
    struct Affine
    {
        bounded::Bounded b;
        Rat t;
        Rat at(const std::array<Rat, 3>& x) const
        {
            Rat r = bounded::exact(b.v) + t * Rat(b.e);
            for (int k = 0; k < 3; ++k) r = r + Rat(b.g[size_t(k)]) * x[size_t(k)];
            return r;
        }
    };
    const auto random_affine = [&]() {
        Affine a;
        const Rat x = random_rational(rng);
        a.b = bounded::of(x);
        if (std::uniform_int_distribution<int>(0, 3)(rng) > 0) {
            const double scale = std::ldexp(std::abs(a.b.v.hi) + 1e-30, ex(rng));
            for (int k = 0; k < 3; ++k) a.b.g[size_t(k)] = scale * u(rng);
        }
        a.b.e = bounded::up(a.b.e + std::ldexp(std::abs(a.b.v.hi), -90) * std::abs(u(rng)));
        a.t = Rat(u(rng));
        return a;
    };
    // |exact - (v + g.x)| <= e, and the exact value within the whole box's bounds
    const auto holds_at =
        [](const Rat& exact, const bounded::Bounded& r, const std::array<Rat, 3>& x) {
            Rat c = bounded::exact(r.v);
            for (int k = 0; k < 3; ++k) c = c + Rat(r.g[size_t(k)]) * x[size_t(k)];
            return abs_q(exact - c) <= Rat(r.e) && Rat(r.lower()) <= exact &&
                   exact <= Rat(r.upper()) && (r.sign() == 0 || r.sign() == exact.get_sign());
        };
    for (int it = 0; it < 400; ++it) {
        const Affine a = random_affine(), b = random_affine();
        const bounded::Bounded sum = a.b + b.b, diff = a.b - b.b, prod = a.b * b.b, neg = -a.b,
                               either = bounded::hull(a.b, b.b);
        bounded::Bounded quot;
        const bool divided = bounded::divide(a.b, b.b, quot);
        for (int s = 0; s < 12; ++s) {
            // the box's corners and points inside it
            std::array<Rat, 3> x;
            for (int k = 0; k < 3; ++k) {
                x[size_t(k)] = s < 8 ? Rat((s >> k & 1) ? 1. : -1.) : Rat(u(rng));
            }
            const Rat va = a.at(x), vb = b.at(x);
            CAPTURE(it, s);
            REQUIRE(holds_at(va, a.b, x));
            REQUIRE(holds_at(va + vb, sum, x));
            REQUIRE(holds_at(va - vb, diff, x));
            REQUIRE(holds_at(va * vb, prod, x));
            REQUIRE(holds_at(Rat(0.) - va, neg, x));
            if (divided) REQUIRE(holds_at(va / vb, quot, x));
            REQUIRE(holds_at(va, either, x));
            REQUIRE(holds_at(vb, either, x));
        }
    }
    // without terms in x, the plain operations bit for bit
    {
        const bounded::Bounded a = bounded::of(random_rational(rng)),
                               b = bounded::of(random_rational(rng));
        REQUIRE_FALSE((a * b).boxed());
        REQUIRE((a * b).rad() == (a * b).e);
    }
    // a box of reach 2^-20 about 3: (X + X) - 2 X is known to about the roundings, X X - X X
    // and X / X to about the box's square, where the same values bounded on their own are known
    // to about the box
    bounded::Bounded X(3.);
    X.g = {{std::ldexp(1., -20), 0, 0}};
    bounded::Bounded Xq;
    REQUIRE(bounded::divide(X, X, Xq));
    const bounded::Bounded Xs = (X * X - X * X), Xd = (X + X) - bounded::Bounded(2.) * X;
    CHECK(Xs.rad() < 1e-11);
    CHECK(Xd.rad() < 1e-20);
    CHECK(std::abs(Xq.v.hi - 1) < 1e-15);
    CHECK(Xq.rad() < 1e-10);
    const bounded::Bounded Xi(X.v, X.rad()); // the box as a plain bound
    CHECK((Xi * Xi - Xi * Xi).rad() > 1e-6);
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
