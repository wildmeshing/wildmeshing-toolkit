// wmtk::dd against exact rationals (GMP): every operation within its published error bound, on
// random and adversarial operands.

#include <wmtk/components/tracking/CurveMap.hpp>
#include <wmtk/utils/dd.hpp>
#include <wmtk/utils/predicates.hpp>

#include <catch2/catch_test_macros.hpp>
#include <gmp.h>

#include <cmath>
#include <random>
#include <vector>

using wmtk::dd;

namespace {

/// A rational, freed on scope exit.
struct Q
{
    mpq_t q;
    Q() { mpq_init(q); }
    explicit Q(const double d)
    {
        mpq_init(q);
        mpq_set_d(q, d);
    }
    explicit Q(const dd& x)
    {
        mpq_init(q);
        mpq_set_d(q, x.hi);
        Q l(x.lo);
        mpq_add(q, q, l.q);
    }
    Q(const Q& o)
    {
        mpq_init(q);
        mpq_set(q, o.q);
    }
    ~Q() { mpq_clear(q); }
};
Q operator+(const Q& a, const Q& b)
{
    Q r;
    mpq_add(r.q, a.q, b.q);
    return r;
}
Q operator-(const Q& a, const Q& b)
{
    Q r;
    mpq_sub(r.q, a.q, b.q);
    return r;
}
Q operator*(const Q& a, const Q& b)
{
    Q r;
    mpq_mul(r.q, a.q, b.q);
    return r;
}
Q operator/(const Q& a, const Q& b)
{
    Q r;
    mpq_div(r.q, a.q, b.q);
    return r;
}
double to_d(const Q& a)
{
    return mpq_get_d(a.q);
}

/// |got - want| / |want|, in units of u^2 = 2^-106.
double error_u2(const dd& got, const Q& want)
{
    if (mpq_sgn(want.q) == 0) return Q(got).q[0]._mp_num._mp_size == 0 ? 0 : INFINITY;
    const Q e = Q(got) - want;
    return std::abs(to_d(e) / to_d(want)) / std::ldexp(1., -106);
}

bool normalised(const dd& x)
{
    return x.hi + x.lo == x.hi;
}

dd random_dd(std::mt19937_64& rng)
{
    std::uniform_real_distribution<double> m(-1, 1);
    std::uniform_int_distribution<int> e(-30, 30);
    const double h = std::ldexp(m(rng), e(rng));
    const double l = h * std::ldexp(m(rng), -53);
    return dd::sum(h, l);
}

} // namespace

TEST_CASE("dd-error-bounds", "[tracking][dd]")
{
    std::mt19937_64 rng(7);
    double worst_add = 0, worst_mul = 0, worst_div = 0, worst_sqrt = 0, worst_fp = 0;
    std::vector<std::pair<dd, dd>> cases;
    for (int i = 0; i < 20000; ++i) cases.push_back({random_dd(rng), random_dd(rng)});
    // Adversarial: cancellation, a sliver's difference of nearly equal coordinates.
    for (int i = 0; i < 2000; ++i) {
        const dd a = random_dd(rng);
        const dd b = a + dd(std::ldexp(a.hi, -60 + int(rng() % 40)));
        cases.push_back({a, -b});
        cases.push_back({a, b});
    }
    for (const auto& [x, y] : cases) {
        const Q qx(x), qy(y);
        const dd s = x + y, p = x * y, d = x / y, f = dd::times(x, y.hi);
        CHECK(normalised(s));
        CHECK(normalised(p));
        CHECK(normalised(d));
        worst_add = std::max(worst_add, error_u2(s, qx + qy));
        worst_mul = std::max(worst_mul, error_u2(p, qx * qy));
        worst_div = std::max(worst_div, error_u2(d, qx / qy));
        worst_fp = std::max(worst_fp, error_u2(f, qx * Q(y.hi)));
        const dd ax = wmtk::abs(x);
        const dd r = wmtk::sqrt(ax);
        // sqrt: r^2 against |x|, which doubles the relative error.
        worst_sqrt = std::max(worst_sqrt, error_u2(r * r, Q(ax)) / 2);
    }
    INFO(
        "add " << worst_add << ", mul " << worst_mul << ", div " << worst_div << ", times double "
               << worst_fp << ", sqrt " << worst_sqrt << " (u^2)");
    CHECK(worst_add <= 3.1);
    CHECK(worst_mul <= 4);
    CHECK(worst_div <= 9.8);
    CHECK(worst_fp <= 2);
    CHECK(worst_sqrt <= 6); // r*r adds up to 4u^2 of its own
}

TEST_CASE("dd-a-sliver-keeps-its-width", "[tracking][dd]")
{
    // Two points 1e-18 apart near 1: in doubles the same, in double-doubles 1e-18 apart.
    const dd a = dd::sum(1, 0), b = dd::sum(1, 1e-18);
    CHECK(a.hi == b.hi);
    const dd w = b - a;
    CHECK(std::abs(w.hi - 1e-18) <= 1e-18 * std::ldexp(1., -50));
    // Eigen works on them.
    const wmtk::Vector3dd u(dd(1), dd(0), dd(0)), v(dd(0), b - a, dd(0));
    const wmtk::Vector3dd n = u.cross(v);
    CHECK(n[2].hi > 0);
    CHECK(std::abs(n.dot(n).hi - 1e-36) < 1e-50);
}

TEST_CASE("dd-predicates-against-gmp", "[tracking][dd][predicates]")
{
    using wmtk::Vector2dd;
    using wmtk::Vector3dd;
    using wmtk::utils::predicates::is_degenerate;
    using wmtk::utils::predicates::orient2d;
    using wmtk::utils::predicates::orient3d;
    using wmtk::utils::predicates::Orientation;

    // Sign convention matches double predicates.
    CHECK(
        orient2d(Vector2dd(dd(0), dd(0)), Vector2dd(dd(1), dd(0)), Vector2dd(dd(0), dd(1))) ==
        Orientation::POSITIVE);
    CHECK(
        orient2d(Vector2dd(dd(0), dd(0)), Vector2dd(dd(0), dd(1)), Vector2dd(dd(1), dd(0))) ==
        Orientation::NEGATIVE);
    CHECK(
        orient2d(
            Vector2dd(dd(0), dd(0)),
            Vector2dd(dd::sum(1, 1e-18), dd::sum(1, 1e-18)),
            Vector2dd(dd::sum(2, 2e-18), dd::sum(2, 2e-18))) == Orientation::COLLINEAR);

    // A sliver 1e-24 wide near (1, 1): invisible in doubles, exact in dd.
    const Vector2dd s0(dd(0), dd(0));
    const Vector2dd s1(dd::sum(1, 0), dd::sum(1, 0));
    const Vector2dd s2(dd::sum(1, 0), dd::sum(1, 1e-24));
    CHECK(orient2d(s0, s1, s2) == Orientation::POSITIVE);
    CHECK(orient2d(s0, s2, s1) == Orientation::NEGATIVE);
    CHECK_FALSE(is_degenerate(s0, s1, s2));

    // Shewchuk orient3d sign convention: unit simplex is NEGATIVE.
    CHECK(
        orient3d(
            Vector3dd(dd(0), dd(0), dd(0)),
            Vector3dd(dd(1), dd(0), dd(0)),
            Vector3dd(dd(0), dd(1), dd(0)),
            Vector3dd(dd(0), dd(0), dd(1))) == Orientation::NEGATIVE);
    CHECK(
        orient3d(
            Vector3dd(dd(0), dd(0), dd(0)),
            Vector3dd(dd(0), dd(1), dd(0)),
            Vector3dd(dd(1), dd(0), dd(0)),
            Vector3dd(dd(0), dd(0), dd(1))) == Orientation::POSITIVE);
    CHECK(
        orient3d(
            Vector3dd(dd(0), dd(0), dd(0)),
            Vector3dd(dd(1), dd(0), dd(0)),
            Vector3dd(dd(0), dd(1), dd(0)),
            Vector3dd(dd::sum(1, 1e-20), dd::sum(1, 1e-20), dd(0))) == Orientation::COPLANAR);

    const auto exact_o2 = [](const Vector2dd& a, const Vector2dd& b, const Vector2dd& c) {
        const Q adx = Q(a[0]) - Q(c[0]), ady = Q(a[1]) - Q(c[1]);
        const Q bdx = Q(b[0]) - Q(c[0]), bdy = Q(b[1]) - Q(c[1]);
        const Q d = adx * bdy - ady * bdx;
        return mpq_sgn(d.q);
    };
    const auto exact_o3 =
        [](const Vector3dd& a, const Vector3dd& b, const Vector3dd& c, const Vector3dd& d) {
            const Q adx = Q(a[0]) - Q(d[0]), ady = Q(a[1]) - Q(d[1]), adz = Q(a[2]) - Q(d[2]);
            const Q bdx = Q(b[0]) - Q(d[0]), bdy = Q(b[1]) - Q(d[1]), bdz = Q(b[2]) - Q(d[2]);
            const Q cdx = Q(c[0]) - Q(d[0]), cdy = Q(c[1]) - Q(d[1]), cdz = Q(c[2]) - Q(d[2]);
            const Q det = adx * (bdy * cdz - bdz * cdy) + ady * (bdz * cdx - bdx * cdz) +
                          adz * (bdx * cdy - bdy * cdx);
            return mpq_sgn(det.q);
        };

    std::mt19937_64 rng(12345);
    int ties2 = 0, near2 = 0, ties3 = 0, near3 = 0;

    // Adversarial 2D: collinear + 1-ulp-of-dd perturbations that force exact expansion fallback.
    for (int i = 0; i < 2000; ++i) {
        const Vector2dd a(random_dd(rng), random_dd(rng));
        const Vector2dd b(random_dd(rng), random_dd(rng));
        Vector2dd c;
        if (i % 4 == 0) {
            // Exact midpoint (collinear).
            c = Vector2dd(ldexp(a[0] + b[0], -1), ldexp(a[1] + b[1], -1));
        } else if (i % 4 == 1) {
            // Near-collinear: midpoint perturbed by 2^-105 (deep below dd filter).
            const dd eps(std::ldexp(1., -105) * (std::abs(a[0].hi) + std::abs(b[0].hi) + 1e-10));
            c = Vector2dd(ldexp(a[0] + b[0], -1) + eps, ldexp(a[1] + b[1], -1));
            ++near2;
        } else if (i % 4 == 2) {
            // Nearly equal points 2^-90 apart.
            const dd dx(std::ldexp(1., -90) * (std::abs(a[0].hi) + 1e-10));
            const dd dy(std::ldexp(1., -95) * (std::abs(a[1].hi) + 1e-10));
            c = Vector2dd(a[0] + dx, a[1] + dy);
            ++near2;
        } else {
            c = Vector2dd(random_dd(rng), random_dd(rng));
        }
        const int got = int(orient2d(a, b, c));
        const int want = exact_o2(a, b, c);
        REQUIRE(got == want);
        REQUIRE(int(orient2d(b, a, c)) == -got);
        if (want == 0) ++ties2;
    }

    // Adversarial 3D: exact coplanar + ~2^-105 near-coplanar perturbations that force exact fallback.
    for (int i = 0; i < 1000; ++i) {
        Vector3dd a(random_dd(rng), random_dd(rng), random_dd(rng));
        Vector3dd b(random_dd(rng), random_dd(rng), random_dd(rng));
        Vector3dd c(random_dd(rng), random_dd(rng), random_dd(rng));
        Vector3dd d;
        if (i % 5 == 0) {
            // Exact coplanar in a tilted plane z = x + y (constructed with non-overlapping dd bits).
            const auto pt = [&]() {
                const double xh = std::ldexp(double(int(rng() % 1024) - 512), -5);
                const double xl = std::ldexp(double(int(rng() % 1024) - 512), -65);
                const double yh = std::ldexp(double(int(rng() % 1024) - 512), -5);
                const double yl = std::ldexp(double(int(rng() % 1024) - 512), -65);
                const dd x = dd::sum(xh, xl), y = dd::sum(yh, yl);
                return Vector3dd(x, y, x + y);
            };
            a = pt();
            b = pt();
            c = pt();
            d = pt();
        } else if (i % 5 == 1) {
            // Near-coplanar: rounded dd midpoint of a and b (off the plane by ~2^-106).
            d = Vector3dd(
                ldexp(a[0] + b[0], -1),
                ldexp(a[1] + b[1], -1),
                ldexp(a[2] + b[2], -1));
            ++near3;
        } else if (i % 5 == 2) {
            // Perturbed off the plane by ~2^-105 (forces exact fallback).
            const dd eps(std::ldexp(1., -105) * (std::abs(a[2].hi) + std::abs(b[2].hi) + 1e-10));
            d = Vector3dd(
                ldexp(a[0] + b[0], -1),
                ldexp(a[1] + b[1], -1),
                ldexp(a[2] + b[2], -1) + eps);
            ++near3;
        } else if (i % 5 == 3) {
            // Nearly collinear triple + arbitrary 4th point.
            const dd eps(std::ldexp(1., -80) * (std::abs(a[0].hi) + 1e-10));
            d = Vector3dd(a[0] + eps, a[1] - eps, a[2] + eps);
            ++near3;
        } else {
            d = Vector3dd(random_dd(rng), random_dd(rng), random_dd(rng));
        }
        const int got = int(orient3d(a, b, c, d));
        const int want = exact_o3(a, b, c, d);
        REQUIRE(got == want);
        REQUIRE(int(orient3d(b, a, c, d)) == -got);
        if (want == 0) ++ties3;
    }
    CHECK(ties2 > 0);
    CHECK(near2 > 0);
    CHECK(ties3 > 0);
    CHECK(near3 > 0);
}

TEST_CASE("dd-curve-low-part-round-trip", "[tracking][dd][curves]")
{
    using namespace wmtk::components::tracking;
    // One input segment [0, 1] embedded into 3 consecutive segments:
    //   0: [0, 0.5]
    //   1: [0.5, 0.5 + 1e-18]  (zero length in doubles, 1e-18 in dd!)
    //   2: [0.5 + 1e-18, 1]
    wmtk::history::CurveHistory h;
    h.vertices = {Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0)};
    h.vertex_alive = {1, 1};
    h.faces = {{{0, 1}}};
    h.face_alive = {1};

    wmtk::history::Edit emb;
    emb.kind = wmtk::history::EditKind::embed;
    emb.v = {0, 1, 1, 2, 2, 3};
    emb.faces = {1, 0, 1, 0, 1, 0};
    emb.moves = {
        {0, Eigen::Vector3d(0, 0, 0), Eigen::Vector3d::Zero()},
        {1, Eigen::Vector3d(0.3, 0, 0), Eigen::Vector3d::Zero()},
        {2, Eigen::Vector3d(0.3, 0, 0), Eigen::Vector3d(1e-18, 0, 0)},
        {3, Eigen::Vector3d(1, 0, 0), Eigen::Vector3d::Zero()},
    };
    h.edits.push_back(emb);

    const auto reloaded = wmtk::history::CurveHistory::from_bytes(h.to_bytes());
    const CurveMap map(reloaded);
    CHECK(map.build_warnings().total() == 0);

    // Midpoint of the 1e-18 segment (segment 1), mapped to input and back.
    const std::vector<CurvePoint> out_pts = {
        {1, Eigen::Vector2d(0.25, 0.75)},
        {1, Eigen::Vector2d(0.5, 0.5)},
        {1, Eigen::Vector2d(0.75, 0.25)},
    };
    CurveMapWarnings w1, w2;
    const auto in_pts = map.to_input(out_pts, &w1);
    CHECK(w1.total() == 0);
    // Low parts carry the 1e-18 offset from 0.5 on the input segment.
    for (const auto& p : in_pts) {
        CHECK(p.segment == 0);
        CHECK(p.lo[1] != 0.0);
    }
    const auto back_pts = map.to_output(in_pts, &w2);
    CHECK(w2.total() == 0);
    for (size_t i = 0; i < out_pts.size(); ++i) {
        CHECK(back_pts[i].segment == 1);
        CHECK((back_pts[i].bary - out_pts[i].bary).norm() < 1e-12);
    }
    // Dropping the low parts loses the 1e-18 offset and fails to return inside segment 1.
    auto dropped = in_pts;
    for (auto& p : dropped) p.lo.setZero();
    const auto back_dropped = map.to_output(dropped);
    CHECK((back_dropped[0].bary - out_pts[0].bary).norm() > 0.1);
}
