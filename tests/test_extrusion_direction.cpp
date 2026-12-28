// The extrusion-direction solver (wmtk/utils/ExtrusionDirection.hpp): its optimum against a
// brute-force search, duplicate normals, infeasible cones and degenerate input.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <wmtk/utils/ExtrusionDirection.hpp>

#include <Eigen/Geometry>

#include <cmath>
#include <random>

using namespace wmtk::utils;
using Catch::Approx;
using Eigen::Vector3d;

namespace {

constexpr double pi = 3.14159265358979323846;

/// min over the normals of n . d.
double margin_of(const std::vector<Vector3d>& normals, const Vector3d& d)
{
    double m = std::numeric_limits<double>::infinity();
    for (const auto& n : normals) m = std::min(m, n.dot(d));
    return m;
}

/// The best margin by brute force: a Fibonacci sphere, then random local refinement.
double brute_force_margin(const std::vector<Vector3d>& normals)
{
    const int n = 20000;
    Vector3d best = Vector3d::UnitZ();
    double best_margin = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < n; ++i) {
        const double z = 1 - 2 * (i + 0.5) / n;
        const double r = std::sqrt(1 - z * z);
        const double phi = pi * (1 + std::sqrt(5.0)) * i;
        const Vector3d d(r * std::cos(phi), r * std::sin(phi), z);
        const double m = margin_of(normals, d);
        if (m > best_margin) {
            best_margin = m;
            best = d;
        }
    }
    std::mt19937 rng(7);
    std::normal_distribution<double> g;
    double step = 0.02;
    for (int it = 0; it < 20000; ++it) {
        const Vector3d d = (best + step * Vector3d(g(rng), g(rng), g(rng))).normalized();
        const double m = margin_of(normals, d);
        if (m > best_margin) {
            best_margin = m;
            best = d;
        } else {
            step *= 0.9997;
        }
    }
    return best_margin;
}

Vector3d spherical(double polar, double azimuth)
{
    return Vector3d(
        std::sin(polar) * std::cos(azimuth),
        std::sin(polar) * std::sin(azimuth),
        std::cos(polar));
}

} // namespace

TEST_CASE("extrusion_direction_max_margin", "[extrusion][utils]")
{
    SECTION("one normal")
    {
        const Vector3d n = Vector3d(1, 2, 3).normalized();
        const auto d = max_margin_extrusion_direction({n});
        CHECK((d.direction - n).norm() < 1e-15);
        CHECK(d.margin == Approx(1));
    }
    SECTION("two normals: the bisector")
    {
        const double angle = 2.0;
        const std::vector<Vector3d> normals = {spherical(angle / 2, 0), spherical(angle / 2, pi)};
        const auto d = max_margin_extrusion_direction(normals);
        CHECK((d.direction - Vector3d::UnitZ()).norm() < 1e-14);
        CHECK(d.margin == Approx(std::cos(angle / 2)));
    }
    SECTION("a cone around an axis the normals' sum misses")
    {
        // Five normals on a cone of half-angle 60 degrees around z, plus four bunched on one
        // side: the sum leans that way, but the optimum is still z, at margin cos 60.
        std::vector<Vector3d> normals;
        for (int i = 0; i < 5; ++i) normals.push_back(spherical(pi / 3, 2 * pi * i / 5));
        for (int i = 0; i < 4; ++i) normals.push_back(spherical(0.3, 0.1 * i));
        const auto d = max_margin_extrusion_direction(normals);
        CHECK(d.margin == Approx(0.5).margin(1e-12));
        CHECK((d.direction - Vector3d::UnitZ()).norm() < 1e-12);
        CHECK(margin_of(normals, d.direction) == Approx(d.margin).margin(1e-15));
    }
    SECTION("a triple's plane normal")
    {
        // Three normals with no pair's bisector optimal: the optimum is equidistant from all
        // three, the normal of the plane through them.
        const std::vector<Vector3d> normals = {
            spherical(1.0, 0.0),
            spherical(0.8, 2.0),
            spherical(1.2, 4.0)};
        const auto d = max_margin_extrusion_direction(normals);
        for (const auto& n : normals) CHECK(n.dot(d.direction) == Approx(d.margin).margin(1e-12));
        const double reference = brute_force_margin(normals);
        CHECK(d.margin >= reference - 1e-12);
        CHECK(d.margin <= reference + 1e-4);
    }
    SECTION("random cones against brute force")
    {
        std::mt19937 rng(42);
        std::uniform_real_distribution<double> u(0, 1);
        for (int trial = 0; trial < 30; ++trial) {
            const Vector3d axis = spherical(std::acos(1 - 2 * u(rng)), 2 * pi * u(rng));
            const Vector3d side = axis.unitOrthogonal();
            const double spread = 0.2 + 1.2 * u(rng); // some cones are wider than a hemisphere
            std::vector<Vector3d> normals;
            const int n = 3 + int(8 * u(rng));
            for (int i = 0; i < n; ++i) {
                const double polar = spread * u(rng);
                const Eigen::AngleAxisd spin(2 * pi * u(rng), axis);
                normals.push_back(
                    (spin * (std::cos(polar) * axis + std::sin(polar) * side)).normalized());
            }
            const auto d = max_margin_extrusion_direction(normals);
            const double reference = brute_force_margin(normals);
            INFO("trial " << trial << ", " << n << " normals, reference margin " << reference);
            CHECK(std::abs(d.direction.norm() - 1) < 1e-14);
            CHECK(margin_of(normals, d.direction) == Approx(d.margin).margin(1e-15));
            // The brute force is a lower bound within about 1e-5 of the optimum. The solver is
            // exact whenever the optimum is positive, and gives the best candidate otherwise.
            if (reference > 1e-4) CHECK(d.margin >= reference - 1e-12);
            CHECK(d.margin <= reference + 1e-4);
            // The feasibility test agrees with the optimum, away from the bound.
            for (const double bound : {0.05, 0.3, 0.7}) {
                if (std::abs(d.margin - bound) < 1e-9) continue;
                CHECK(has_extrusion_direction(normals, bound) == (d.margin >= bound));
            }
        }
    }
}

TEST_CASE("extrusion_direction_duplicates", "[extrusion][utils]")
{
    const Vector3d a = spherical(0.4, 0.0), b = spherical(0.4, pi);
    SECTION("one normal, many times")
    {
        const auto d = max_margin_extrusion_direction({a, a, a, a});
        CHECK((d.direction - a).norm() < 1e-15);
        CHECK(d.margin == Approx(1));
        CHECK(has_extrusion_direction({a, a, a}, 1));
    }
    SECTION("two normals, repeated unevenly")
    {
        // The sum leans toward a; the bisector is the optimum all the same.
        const std::vector<Vector3d> normals = {a, a, a, a, b};
        const auto d = max_margin_extrusion_direction(normals);
        CHECK((d.direction - Vector3d::UnitZ()).norm() < 1e-14);
        CHECK(d.margin == Approx(std::cos(0.4)));
    }
}

TEST_CASE("extrusion_direction_infeasible", "[extrusion][utils]")
{
    SECTION("opposite normals")
    {
        const std::vector<Vector3d> normals = {Vector3d::UnitZ(), -Vector3d::UnitZ()};
        CHECK_FALSE(has_extrusion_direction(normals, 1e-3));
        CHECK(max_margin_extrusion_direction(normals).margin <= 0);
    }
    SECTION("the six axis directions")
    {
        const std::vector<Vector3d> normals = {
            Vector3d::UnitX(),
            -Vector3d::UnitX(),
            Vector3d::UnitY(),
            -Vector3d::UnitY(),
            Vector3d::UnitZ(),
            -Vector3d::UnitZ()};
        CHECK_FALSE(has_extrusion_direction(normals, 1e-3));
        const auto d = max_margin_extrusion_direction(normals);
        CHECK(d.margin < 0);
        CHECK(d.direction.norm() == Approx(1));
    }
    SECTION("a cone just wider than the bound allows")
    {
        // Two normals 2 * alpha apart have margin cos(alpha): feasible for epsilon below it only.
        const double alpha = std::acos(0.01);
        const std::vector<Vector3d> normals = {spherical(alpha, 0), spherical(alpha, pi)};
        CHECK(max_margin_extrusion_direction(normals).margin == Approx(0.01));
        CHECK(has_extrusion_direction(normals, extrusion_direction_bound(0.01)));
        CHECK(has_extrusion_direction(normals, 0.0099));
        CHECK_FALSE(has_extrusion_direction(normals, 0.0101));
    }
    SECTION("a vertex star folded over")
    {
        // A fan of six faces whose last one is turned over, flat: no direction is on the
        // positive side of all.
        std::vector<Vector3d> normals;
        for (int i = 0; i < 5; ++i) normals.push_back(spherical(0.3, 2 * pi * i / 6));
        normals.push_back(-Vector3d::UnitZ());
        CHECK_FALSE(has_extrusion_direction(normals, 1e-3));
        CHECK(max_margin_extrusion_direction(normals).margin < 1e-3);
    }
}

TEST_CASE("extrusion_direction_degenerate", "[extrusion][utils]")
{
    SECTION("no normals")
    {
        const auto d = max_margin_extrusion_direction({});
        CHECK(d.direction == Vector3d::Zero());
        CHECK(d.margin == -std::numeric_limits<double>::infinity());
        CHECK(has_extrusion_direction({}, 1e-3));
    }
    SECTION("normals summing to zero")
    {
        // No candidate but the normals themselves has a length: the best is one of them.
        const Vector3d n = Vector3d(0, 3, 4).normalized();
        const auto d = max_margin_extrusion_direction({n, -n});
        CHECK(d.direction.norm() == Approx(1));
        CHECK(d.margin == Approx(-1));
    }
    SECTION("zero-area triangles have no normal")
    {
        const Vector3d a(0, 0, 0), b(1, 0, 0), c(0, 1, 0);
        const auto n = triangle_unit_normal(a, b, c);
        REQUIRE(n);
        CHECK((*n - Vector3d::UnitZ()).norm() < 1e-15);
        CHECK((*triangle_unit_normal(a, c, b) + Vector3d::UnitZ()).norm() < 1e-15);
        CHECK_FALSE(triangle_unit_normal(a, b, Vector3d(2, 0, 0))); // collinear
        CHECK_FALSE(triangle_unit_normal(a, a, c)); // two corners at one point
        CHECK_FALSE(triangle_unit_normal(a, b, Vector3d(0, std::nan(""), 0)));
        // Its area vector underflows: zero in doubles, so no normal either.
        CHECK_FALSE(triangle_unit_normal(a, 1e-200 * b, 1e-200 * c));
    }
    SECTION("the bound lets rounding pass")
    {
        CHECK(extrusion_direction_bound(1e-3) < 1e-3);
        CHECK(extrusion_direction_bound(1e-3) > 1e-3 * (1 - 1e-14));
    }
}

TEST_CASE("extrusion_direction_high_valence", "[extrusion][utils]")
{
    // A cone of n normals around a random axis, up to `spread` from it.
    const auto cone = [](std::mt19937& rng, int n, double spread) {
        std::uniform_real_distribution<double> u(0, 1);
        const Vector3d axis = spherical(std::acos(1 - 2 * u(rng)), 2 * pi * u(rng));
        const Vector3d side = axis.unitOrthogonal();
        std::vector<Vector3d> normals;
        for (int i = 0; i < n; ++i) {
            const double polar = spread * u(rng);
            const Eigen::AngleAxisd spin(2 * pi * u(rng), axis);
            normals.push_back(
                (spin * (std::cos(polar) * axis + std::sin(polar) * side)).normalized());
        }
        return normals;
    };

    SECTION("Wolfe's algorithm against the exhaustive search")
    {
        std::mt19937 rng(7);
        std::uniform_real_distribution<double> u(0, 1);
        for (int trial = 0; trial < 60; ++trial) {
            const int n = int(extrusion_direction_exhaustive_limit) + 1 + int(40 * u(rng));
            const double spread = 0.1 + 1.6 * u(rng); // some wider than a hemisphere
            const auto normals = cone(rng, n, spread);
            const auto wolfe = max_margin_extrusion_direction(normals);
            const auto exact = max_margin_extrusion_direction_exhaustive(normals);
            INFO("trial " << trial << ", " << n << " normals, exact margin " << exact.margin);
            REQUIRE(std::isfinite(wolfe.margin));
            CHECK(std::abs(wolfe.direction.norm() - 1) < 1e-14);
            CHECK(margin_of(normals, wolfe.direction) == Approx(wolfe.margin).margin(1e-15));
            // Exact whenever the optimum is positive; otherwise no better than it.
            if (exact.margin > 1e-9) {
                CHECK(wolfe.margin == Approx(exact.margin).margin(1e-12));
            } else {
                CHECK(wolfe.margin <= 1e-9);
            }
            for (const double bound : {1e-3, 0.05, 0.3, 0.7}) {
                if (std::abs(exact.margin - bound) < 1e-9) continue;
                CHECK(has_extrusion_direction(normals, bound) == (exact.margin >= bound));
                CHECK(has_extrusion_direction(normals, bound) == (wolfe.margin >= bound));
            }
        }
    }
    // Each of these would take hours through the exhaustive search: 5000 normals have about
    // 2e10 triples.
    SECTION("a cone vertex of high valence")
    {
        std::vector<Vector3d> normals;
        for (int i = 0; i < 5000; ++i) normals.push_back(spherical(pi / 3, 2 * pi * i / 5000));
        const auto d = max_margin_extrusion_direction(normals);
        CHECK(d.margin == Approx(0.5).margin(1e-12));
        CHECK((d.direction - Vector3d::UnitZ()).norm() < 1e-9);
        CHECK(has_extrusion_direction(normals, 0.5 - 1e-9));
        CHECK_FALSE(has_extrusion_direction(normals, 0.5 + 1e-9));
    }
    SECTION("an infeasible vertex of high valence")
    {
        std::mt19937 rng(3);
        std::uniform_real_distribution<double> u(0, 1);
        std::vector<Vector3d> normals;
        for (int i = 0; i < 5000; ++i) {
            normals.push_back(spherical(std::acos(1 - 2 * u(rng)), 2 * pi * u(rng)));
        }
        CHECK_FALSE(has_extrusion_direction(normals, 1e-3));
        CHECK(max_margin_extrusion_direction(normals).margin < 0);
        // A fan folded over: a cone of 2500 and its mirror image.
        std::mt19937 rng2(5);
        auto folded = cone(rng2, 2500, 0.4);
        for (int i = 0; i < 2500; ++i) folded.push_back(-folded[i]);
        CHECK_FALSE(has_extrusion_direction(folded, 1e-3));
    }
    SECTION("a few normals repeated many times")
    {
        const std::vector<Vector3d> three = {
            spherical(0.3, 0),
            spherical(0.5, 2 * pi / 3),
            spherical(0.4, 4 * pi / 3)};
        std::vector<Vector3d> normals;
        for (int r = 0; r < 2000; ++r) normals.push_back(three[r % 3]);
        const auto d = max_margin_extrusion_direction(normals);
        CHECK(d.margin == Approx(max_margin_extrusion_direction(three).margin).margin(1e-12));
    }
}
