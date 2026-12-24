// TOpsGrowExact on cases worked out by hand (coding_plan.md, stages 3, 4, 5, 7 and 13).
#include <catch2/catch_test_macros.hpp>

#include <wmtk/components/topological_offset/TOpsGrowExact.hpp>

#include <cmath>
#include <stdexcept>

using namespace wmtk;
using namespace wmtk::components::topological_offset::grow_exact;

namespace {
Rational Q(long n, long d = 1)
{
    return Rational(double(n)) / Rational(double(d));
}
Vector3r P3(const Rational& x, const Rational& y, const Rational& z = Rational(0))
{
    return Vector3r(x, y, z);
}
Vector2r P2(const Rational& x, const Rational& y)
{
    return Vector2r(x, y);
}
bool same(const Vector3r& a, const Vector3r& b)
{
    return a[0] == b[0] && a[1] == b[1] && a[2] == b[2];
}
CutParams
params(const Rational& delta, const Rational& tau, const Rational& max_tol, const Rational& tau_p)
{
    return {delta, tau, max_tol, tau_p};
}
} // namespace

// ---- f^2 at a point, the side, the queue order.

TEST_CASE("grow-exact-sq-dist-2d-segment", "[grow_exact]")
{
    const InputComplex I(std::vector<Vector2r>{P2(Q(0), Q(0)), P2(Q(4), Q(0))}, {{0, 1}});
    CHECK(I.sq_dist(P2(Q(1), Q(3))) == Q(9)); // on the edge
    CHECK(I.sq_dist(P2(Q(-3), Q(4))) == Q(25)); // at the vertex (0, 0)
    CHECK(I.sq_dist(P2(Q(6), Q(1))) == Q(5)); // at the vertex (4, 0)
    CHECK(I.sq_dist(P2(Q(1, 3), Q(0))) == Q(0));
}

TEST_CASE("grow-exact-sq-dist-3d-triangle", "[grow_exact]")
{
    const InputComplex I(
        std::vector<Vector3r>{P3(Q(0), Q(0)), P3(Q(4), Q(0)), P3(Q(0), Q(4))},
        {{0, 1, 2}});
    CHECK(I.sq_dist(P3(Q(1), Q(1), Q(2))) == Q(4)); // above the open triangle
    CHECK(I.sq_dist(P3(Q(3), Q(3), Q(1))) == Q(3)); // nearest on the edge x + y = 4: 2 + 1
    CHECK(I.sq_dist(P3(Q(-1), Q(-2), Q(2))) == Q(9)); // nearest at the vertex (0, 0, 0)
    CHECK(I.sq_dist(P3(Q(1, 3), Q(1, 7), Q(-1, 5))) == Q(1, 25));
}

TEST_CASE("grow-exact-side-and-order", "[grow_exact]")
{
    const auto p = params(Q(2), Q(1, 4), Q(1), Q(1, 8));
    CHECK(side(Q(49, 16), p) == Side::OnLevelSet); // f = 7/4 = delta - tau
    CHECK(side(Q(49, 16) - Q(1, 1000000), p) == Side::Inside);
    CHECK(side(Q(81, 16), p) == Side::OnLevelSet); // f = 9/4 = delta + tau
    CHECK(side(Q(81, 16) + Q(1, 1000000), p) == Side::Beyond);
    // A bound that is not positive decides alone.
    CHECK(f_ge(Q(0), Q(-1)));
    CHECK(!f_le(Q(0), Q(-1)));
    CHECK(f_le(Q(0), Q(0)));
    // Equal f in double, different f^2: ordered by f^2, not by the index.
    const Rational a = Q(1), b = Q(1) + Rational(std::ldexp(1.0, -60));
    CHECK(std::sqrt(a.to_double()) == std::sqrt(b.to_double()));
    CHECK(f_order_less(a, 5, b, 3));
    CHECK(!f_order_less(b, 3, a, 5));
    CHECK(f_order_less(a, 3, a, 5)); // equal f^2: the index decides
}
