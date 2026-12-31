#include <wmtk/utils/InputCover.hpp>

#include <igl/point_simplex_squared_distance.h>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <random>

using namespace wmtk;
using utils::InputCover;

namespace {

/// The squared distance from p to the segment or triangle s.
template <int Dim>
double distance2(const Eigen::Matrix<double, Dim, 1>& p, const typename InputCover<Dim>::Holder& s)
{
    Eigen::MatrixXd V(Dim, Dim);
    Eigen::MatrixXi F(1, Dim);
    for (int k = 0; k < Dim; ++k) V.row(k) = s[k], F(0, k) = k;
    double d;
    Eigen::Matrix<double, 1, Dim> c;
    igl::point_simplex_squared_distance<Dim>(p.transpose(), V, F, 0, d, c);
    return d;
}

/// within() and distance2() against sampled points of random segments, near random segments or
/// triangles, some of them degenerate.
template <int Dim>
void check_within(const unsigned seed)
{
    using Cover = InputCover<Dim>;
    using Vec = typename Cover::Vec;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(-1, 1);
    const auto point = [&]() {
        Vec p;
        for (int k = 0; k < Dim; ++k) p[k] = u(rng);
        return p;
    };
    int whole = 0, none = 0, part = 0;
    for (int trial = 0; trial < 3000; ++trial) {
        const double eps = 0.02 + 0.4 * std::abs(u(rng));
        typename Cover::Segment e{{point(), point()}};
        typename Cover::Holder s;
        for (auto& p : s) p = point();
        if (trial % 10 == 0) s[1] = s[0]; // no length, or a triangle that is a segment
        if (trial % 50 == 0) s[Dim - 1] = s[0]; // in 3D with the line above: a point
        if (trial % 3 == 0) e[1] = e[0] + 0.2 * (e[1] - e[0]); // short: often held whole
        if (trial % 7 == 0) e[1] = e[0]; // an input segment that is a point
        if (trial % 11 == 0) e[1] = e[0] + (s[1] - s[0]); // parallel to the holder
        const Cover cover({e}, eps);
        const auto [lo, hi] = cover.within(0, s);
        for (int k = 0; k <= 50; ++k) {
            const double t = k / 50.;
            const Vec p = e[0] + t * (e[1] - e[0]);
            const double d2 = distance2<Dim>(p, s);
            CHECK(std::abs(Cover::distance2(p, s) - d2) < 1e-12);
            const double off = std::sqrt(d2) - eps;
            if (std::abs(off) < 1e-9) continue;
            // Not CHECKed one by one: 150,000 of them.
            if ((off < 0) != (lo <= t && t <= hi)) {
                CAPTURE(trial, t, lo, hi, off);
                FAIL("within() and the distance disagree");
            }
        }
        if (lo > hi)
            ++none;
        else if (lo > 0 || hi < 1)
            ++part;
        else
            ++whole;
    }
    // The three kinds all occur.
    CHECK(whole > 50);
    CHECK(none > 50);
    CHECK(part > 50);
}

} // namespace

TEST_CASE("input-cover-within-is-exact", "[input_cover]")
{
    check_within<2>(1);
    check_within<3>(2);
}

TEST_CASE("input-cover-hands-a-stretch-over", "[input_cover]")
{
    using Cover = InputCover<2>;
    const double eps = 0.1;
    const Cover cover({{{Vector2d(0, 0), Vector2d(10, 0)}}}, eps);
    const auto any = [](uint32_t, size_t) { return true; };
    std::vector<std::pair<size_t, Cover::Piece>> out;
    const auto length = [&out]() {
        double l = 0;
        for (const auto& [k, p] : out) l += p.t1 - p.t0;
        return l;
    };

    SECTION("to several, cut where one takes over")
    {
        const std::vector<Cover::Holder> to = {
            {{Vector2d(4, 0.05), Vector2d(7, 0.05)}},
            {{Vector2d(7, 0.05), Vector2d(10, 0)}},
            {{Vector2d(0, 0), Vector2d(4, 0.05)}},
            {{Vector2d(0, 1), Vector2d(10, 1)}}};
        // Two pieces that touch are handed over as one.
        std::vector<Cover::Piece> pieces = {{0, 0.5, 1}, {0, 0, 0.5}};
        CHECK(cover.hand_over(pieces, to, any, out) == 0);
        CHECK(std::abs(length() - 1) < 1e-12);
        CHECK(out.size() == 3);
        for (const auto& [k, p] : out) {
            CHECK(k != 3);
            CHECK(cover.holds(to[k], p));
        }
    }
    SECTION("a gap is lost, and refused when asked to")
    {
        const std::vector<Cover::Holder> to = {
            {{Vector2d(0, 0), Vector2d(3, 0)}},
            {{Vector2d(5, 0), Vector2d(10, 0)}}};
        std::vector<Cover::Piece> pieces = {{0, 0, 1}};
        CHECK(cover.hand_over(pieces, to, any, out) > 0);
        const double lost = cover.hand_over(pieces, to, any, out, false);
        CHECK(std::abs(lost - (2 - 2 * eps) / 10) < 1e-9);
        CHECK(std::abs(length() + lost - 1) < 1e-9);
    }
    SECTION("only to one that may take it")
    {
        const std::vector<Cover::Holder> to = {{{Vector2d(0, 0), Vector2d(10, 0)}}};
        std::vector<Cover::Piece> pieces = {{0, 0.2, 0.4}};
        CHECK(cover.hand_over(pieces, to, any, out) == 0);
        const auto nobody = [](uint32_t, size_t) { return false; };
        CHECK(cover.hand_over(pieces, to, nobody, out) > 0);
    }
}
