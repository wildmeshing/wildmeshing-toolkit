// GrowthExact on cases worked out by hand.
#include <catch2/catch_test_macros.hpp>

#include <wmtk/components/topological_offset/GrowthExact.hpp>
#include <wmtk/components/topological_offset/GrowthShared.hpp>

#include <array>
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
CutParams params(const Rational& delta, const Rational& tau, const Rational& max_tol)
{
    return {delta, tau, max_tol};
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

// f is the distance to |I_0|, so 0 in a tetrahedron of I_0, not the distance to its faces.
TEST_CASE("grow-exact-tetrahedron-of-the-input", "[grow_exact]")
{
    const std::vector<Vector3r> V{
        P3(Q(0), Q(0)),
        P3(Q(10), Q(0)),
        P3(Q(0), Q(10)),
        P3(Q(0), Q(0), Q(10)),
        P3(Q(10), Q(10), Q(10))};
    const InputComplex I(V, {{0, 1, 2, 3}});
    CHECK(I.sq_dist(P3(Q(2), Q(2), Q(2))) == Q(0));
    CHECK(I.sq_dist(P3(Q(-2), Q(1), Q(1))) == Q(4));
    CHECK(I.sq_dist(P3(Q(12), Q(0), Q(0))) == Q(4));
    // Two tetrahedra that share the triangle (1, 2, 3), which is inside their union.
    const InputComplex J(V, {{0, 1, 2, 3}, {1, 2, 3, 4}, {1, 2, 3}, {1, 2}, {1}});
    CHECK(J.faces().size() == 5 + 9 + 6 + 2); // every vertex and edge is on the boundary
    CHECK(J.sq_dist(P3(Q(4), Q(4), Q(4))) == Q(0));
    CHECK(J.sq_dist(P3(Q(10, 3), Q(10, 3), Q(10, 3))) == Q(0)); // on the shared triangle
    CHECK(J.sq_dist(P3(Q(2), Q(2), Q(-3))) == Q(9));

    // From below the tetrahedron to a point above its slanted face, through the inside: the
    // distance to its faces reaches 2 there, f stays below delta + max_tol = 3/2.
    const CutParams p = params(Q(1), Q(1, 4), Q(1, 2));
    const Vector3r a = P3(Q(2), Q(2), Q(-1)), b = P3(Q(2), Q(2), Q(7));
    CHECK(I.sq_dist(a) == Q(1));
    CHECK(I.sq_dist(b) == Q(1, 3));
    CHECK_FALSE(edge_reaches(I, a, b, Q(3, 2)).has_value());
    CHECK(edge_reaches(I, a, b, Q(1)).has_value());
    CHECK_FALSE(rise_on_edge(I, a, b, I.sq_dist(a), I.sq_dist(b), p).has_value());
    const InputComplex faces(V, {{0, 1, 2}, {0, 1, 3}, {0, 2, 3}, {1, 2, 3}});
    CHECK(rise_on_edge(faces, a, b, Q(1), Q(1, 3), p).has_value());

    // A triangle inside the tetrahedron, its edges closer than 3/2 to the faces, its middle not.
    const Vector3r u = P3(Q(1, 2), Q(1, 2), Q(2)), v = P3(Q(7), Q(1, 2), Q(2)),
                   w = P3(Q(1, 2), Q(7), Q(2));
    CHECK_FALSE(rise_on_triangle(I, u, v, w, Q(0), Q(0), Q(0), p).has_value());
    CHECK(rise_on_triangle(faces, u, v, w, Q(1, 4), Q(1, 12), Q(1, 12), p).has_value());
}

TEST_CASE("grow-exact-side-and-order", "[grow_exact]")
{
    const auto p = params(Q(2), Q(1, 4), Q(1));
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

// ---- root, rise and dip on an edge.

TEST_CASE("grow-exact-root-on-edge", "[grow_exact]")
{
    const InputComplex I(std::vector<Vector2r>{P2(Q(0), Q(0))}, {{0}});
    const auto p = params(Q(2), Q(1, 4), Q(1));
    const Vector3r a = P3(Q(1), Q(0)), b = P3(Q(3), Q(0));
    const auto cut = root_on_edge(I, a, b, I.sq_dist(a), I.sq_dist(b), p);
    REQUIRE(cut);
    CHECK(same(cut->point, P3(Q(2), Q(0))));
    CHECK(cut->t == Q(1, 2));
    // The middle of the edge, 2.1 from I, is on the level set; the cut is at the root, not there.
    const Vector3r c = P3(Q(16, 5), Q(0));
    const auto root = root_on_edge(I, a, c, I.sq_dist(a), I.sq_dist(c), p);
    REQUIRE(root);
    CHECK(std::abs(root->point[0].to_double() - 2) < 1e-12);
    // Both ends inside: the rule does not apply.
    CHECK(!root_on_edge(I, a, P3(Q(3, 2), Q(0)), Q(1), Q(9, 4), p));
}

TEST_CASE("grow-exact-rise-on-edge", "[grow_exact]")
{
    // I = {(0,0), (4,0)}, the edge (0,1)-(4,1): max f = sqrt 5 at (2,1).
    const InputComplex I(std::vector<Vector2r>{P2(Q(0), Q(0)), P2(Q(4), Q(0))}, {{0}, {1}});
    const Vector3r a = P3(Q(0), Q(1)), b = P3(Q(4), Q(1));
    const auto p2 = params(Q(1), Q(1, 4), Q(1)); // bound 2
    const auto cut = rise_on_edge(I, a, b, I.sq_dist(a), I.sq_dist(b), p2);
    REQUIRE(cut);
    CHECK(same(cut->point, P3(Q(2), Q(1))));
    CHECK(edge_reaches(I, a, b, Q(2)).has_value());
    const auto p94 = params(Q(1), Q(1, 4), Q(5, 4)); // bound 9/4 > sqrt 5
    CHECK(!rise_on_edge(I, a, b, I.sq_dist(a), I.sq_dist(b), p94));
    CHECK_FALSE(edge_reaches(I, a, b, Q(9, 4)).has_value());
    // A beyond end: the rule does not apply.
    const auto pb = params(Q(1, 2), Q(1, 4), Q(3, 2));
    CHECK(!rise_on_edge(I, a, b, I.sq_dist(a), I.sq_dist(b), pb));
}

TEST_CASE("grow-exact-rise-on-edge-irrational", "[grow_exact]")
{
    // I = the point (0,0) and the segment x = 4; the edge (0,1)-(4,3). The two pieces are equal at
    // t* = (-9 + 4 sqrt 6) / 2, where f = 4 - 4 t* = 22 - 8 sqrt 6 (about 2.404).
    const InputComplex I(
        std::vector<Vector2r>{P2(Q(0), Q(0)), P2(Q(4), Q(-10)), P2(Q(4), Q(10))},
        {{0}, {1, 2}});
    const Vector3r a = P3(Q(0), Q(1)), b = P3(Q(4), Q(3));
    CHECK(edge_reaches(I, a, b, Q(12, 5)).has_value());
    CHECK_FALSE(edge_reaches(I, a, b, Q(5, 2)).has_value());
    const auto p = params(Q(2), Q(1, 4), Q(2, 5)); // bound 12/5
    const auto cut = rise_on_edge(I, a, b, I.sq_dist(a), I.sq_dist(b), p);
    REQUIRE(cut);
    CHECK(I.sq_dist(cut->point) >= Q(144, 25));
    CHECK(cut->t > Q(0));
    CHECK(cut->t < Q(1));
}

TEST_CASE("grow-exact-dip-on-edge", "[grow_exact]")
{
    // I = {(0,0)}, the edge (-3,1)-(3,1): ends at f = sqrt 10, on the level set; min f = 1 at
    // (0,1).
    const InputComplex I(std::vector<Vector2r>{P2(Q(0), Q(0))}, {{0}});
    const auto p = params(Q(3), Q(1, 2), Q(1));
    const Vector3r a = P3(Q(-3), Q(1)), b = P3(Q(3), Q(1));
    const auto cut = dip_on_edge(I, a, b, I.sq_dist(a), I.sq_dist(b), p);
    REQUIRE(cut);
    CHECK(same(cut->point, P3(Q(0), Q(1))));
    CHECK(cut->t == Q(1, 2));
    // An inside end: the rule does not apply.
    CHECK(!dip_on_edge(I, P3(Q(0), Q(1)), b, Q(1), Q(10), p));
}

TEST_CASE("grow-exact-edge-bounds-agree-with-the-tests", "[grow_exact]")
{
    // On the edges between the points of a grid, around a point, a segment and a triangle: an edge
    // that a bound settles fails the exact test, and the rules agree with the largest value of f on
    // the edge and with its values at 17 points: a dip that is missed is low at none of them.
    const InputComplex I(
        std::vector<Vector3r>{
            P3(Q(0), Q(0)),
            P3(Q(4), Q(-3)),
            P3(Q(4), Q(3), Q(1)),
            P3(Q(-5), Q(4)),
            P3(Q(-3), Q(5)),
            P3(Q(-4), Q(4), Q(2))},
        {{0}, {1, 2}, {3, 4, 5}});
    std::vector<Vector3r> g;
    for (int x = -4; x <= 5; x += 3)
        for (int y = -4; y <= 5; y += 3)
            for (int z = 0; z <= 2; z += 2) g.push_back(P3(Q(x), Q(2 * y + 1, 2), Q(z)));
    size_t rises = 0, dips = 0, rise_settled = 0, dip_settled = 0;
    for (const Rational& max_tol : {Q(5, 8), Q(3, 4), Q(1)}) {
        const auto p = params(Q(2), Q(1, 2), max_tol);
        for (size_t i = 0; i < g.size(); ++i) {
            for (size_t j = i + 1; j < g.size(); ++j) {
                const Rational fa = I.sq_dist(g[i]), fb = I.sq_dist(g[j]);
                const bool high = edge_reaches(I, g[i], g[j], p.delta + p.max_tol).has_value();
                bool low = false; // at one of the points
                for (int k = 0; k <= 16; ++k) {
                    const Vector3r x = g[i] + Q(k, 16) * (g[j] - g[i]);
                    low = low || f_le(I.sq_dist(x), p.delta - p.max_tol);
                }
                if (rise_ruled_out(g[i], g[j], fa, fb, p)) {
                    ++rise_settled;
                    CHECK(!high);
                }
                if (dip_ruled_out(g[i], g[j], fa, fb, p)) {
                    ++dip_settled;
                    CHECK(!low);
                }
                const bool beyond = side(fa, p) == Side::Beyond || side(fb, p) == Side::Beyond;
                const bool inside = side(fa, p) == Side::Inside || side(fb, p) == Side::Inside;
                const auto r = rise_on_edge(I, g[i], g[j], fa, fb, p);
                const auto d = dip_on_edge(I, g[i], g[j], fa, fb, p);
                CHECK(r.has_value() == (!beyond && high));
                CHECK(!(inside && d));
                CHECK((inside || !low || d));
                if (r) CHECK(f_ge(I.sq_dist(r->point), p.delta + p.max_tol));
                if (d) CHECK(f_le(I.sq_dist(d->point), p.delta - p.max_tol));
                rises += r.has_value();
                dips += d.has_value();
            }
        }
    }
    CHECK(rises > 0);
    CHECK(dips > 0);
    CHECK(rise_settled > 0);
    CHECK(dip_settled > 0);
}

TEST_CASE("grow-exact-rule-that-cannot-cut-throws", "[grow_exact]")
{
    // f^2 passed for the ends says inside and beyond, but f < delta on the whole edge: the root
    // rule applies by the ends and finds no point; it throws rather than cut elsewhere.
    const InputComplex I(std::vector<Vector2r>{P2(Q(0), Q(0))}, {{0}});
    const auto p = params(Q(10), Q(1, 4), Q(1));
    CHECK_THROWS_AS(
        root_on_edge(I, P3(Q(1), Q(0)), P3(Q(2), Q(0)), Q(1), Q(400), p),
        std::runtime_error);
}

// ---- the rise rule on a triangle (d = 3).

TEST_CASE("grow-exact-rise-on-triangle-circumcenter", "[grow_exact]")
{
    // I = the points (0,0,0), (4,0,0), (2,4,0), T the same triangle: the edge maximum is sqrt 5,
    // and f = 5/2 at the circumcenter (2, 3/2, 0).
    const std::vector<Vector3r> V{P3(Q(0), Q(0)), P3(Q(4), Q(0)), P3(Q(2), Q(4))};
    const InputComplex I(V, {{0}, {1}, {2}});
    CHECK(I.sq_dist(P3(Q(2), Q(3, 2))) == Q(25, 4));
    for (const auto& [bound, applies] : std::vector<std::pair<Rational, bool>>{
             {Q(12, 5), true},
             {Q(5, 2), true},
             {Q(51, 20), false}}) {
        const auto p = params(Q(2), Q(1, 4), bound - Q(2));
        const auto r = rise_on_triangle(I, V[0], V[1], V[2], Q(0), Q(0), Q(0), p);
        CHECK(r.has_value() == applies);
        if (!r) continue;
        CHECK(f_ge(I.sq_dist(*r), Q(5, 2) - Q(1, 20))); // the farthest point, up to tau / 5
        CHECK((*r)[2] == Q(0));
    }
    // A bound the edges reach: the rule applies to an edge, and T is not tested.
    const auto pe = params(Q(2), Q(1, 4), Q(1, 5)); // bound 11/5 < sqrt 5
    CHECK(rise_on_edge(I, V[1], V[2], Q(0), Q(0), pe).has_value());
}

TEST_CASE("grow-exact-rise-on-triangle-no-rational-point", "[grow_exact]")
{
    // f >= 1 on T only at an irrational point P, where f = 1.
    const std::vector<Vector3r> V{
        P3(Q(0), Q(1), Q(0)),
        P3(Q(1), Q(1), Q(1)),
        P3(Q(7, 5), Q(1, 2), Q(0)),
        P3(Q(17, 5), Q(3, 2), Q(-2)),
        P3(Q(59, 45), Q(88, 45), Q(8, 9))};
    const InputComplex I(V, {{0, 1}, {2, 3}, {4}});
    const Vector3r u = P3(Q(1), Q(3, 2)), v = P3(Q(3, 2), Q(3, 2)), w = P3(Q(5, 4), Q(2));
    const auto p = params(Q(9, 10), Q(1, 20), Q(1, 10));
    const auto r = rise_on_triangle(I, u, v, w, I.sq_dist(u), I.sq_dist(v), I.sq_dist(w), p);
    REQUIRE(r);
    CHECK(f_ge(I.sq_dist(*r), Q(1) - Q(1, 200)));
    CHECK(!f_ge(I.sq_dist(*r), Q(1))); // T has no rational point with f >= 1
    CHECK(!triangle_reaches(I, u, v, w, Q(1001, 1000)));
}

TEST_CASE("grow-exact-rise-on-triangle-strip", "[grow_exact]")
{
    // A segment of I parallel to the plane of T (its curve is a pair of parallel lines) and three
    // points. Sampled on a fine grid: f < 1.54 on the edges, max f about 1.681 inside.
    const std::vector<Vector3r> V{
        P3(Q(-10), Q(0), Q(1)),
        P3(Q(10), Q(0), Q(1)),
        P3(Q(0), Q(3)),
        P3(Q(-2), Q(3, 2)),
        P3(Q(2), Q(3, 2))};
    const InputComplex I(V, {{0, 1}, {2}, {3}, {4}});
    const Vector3r a = P3(Q(-1), Q(1)), b = P3(Q(1), Q(1)), c = P3(Q(0), Q(2));
    CHECK(triangle_reaches(I, a, b, c, Q(8, 5)));
    CHECK(!triangle_reaches(I, a, b, c, Q(17, 10)));
    // Cut at the farthest point, not at the first one past the bound.
    const auto p = params(Q(3, 2), Q(1, 20), Q(1, 10));
    const auto pt = rise_on_triangle(I, a, b, c, I.sq_dist(a), I.sq_dist(b), I.sq_dist(c), p);
    REQUIRE(pt);
    CHECK(f_ge(I.sq_dist(*pt), Q(167, 100)));
}

TEST_CASE("grow-exact-rise-on-triangle-four-points", "[grow_exact]")
{
    // Two lines through the origin with directions (1,0,1) and (0,1,1): on z = 0 their curves are
    // the ellipses x^2/2 + y^2 = c^2 and x^2 + y^2/2 = c^2, which meet in 4 points, two by two on
    // one line x = const; T's legs are along x and y, so two common points have the same first
    // coordinate and the coordinates must be sheared. A point caps the region. Sampled: f < 1.036
    // on the edges, max f about 1.0501 inside.
    const std::vector<Vector3r> V{
        P3(Q(-5), Q(0), Q(-5)),
        P3(Q(5), Q(0), Q(5)),
        P3(Q(0), Q(-5), Q(-5)),
        P3(Q(0), Q(5), Q(5)),
        P3(Q(8, 5), Q(8, 5))};
    const InputComplex I(V, {{0, 1}, {2, 3}, {4}});
    const Vector3r a = P3(Q(68, 100), Q(68, 100)), b = P3(Q(108, 100), Q(68, 100)),
                   c = P3(Q(68, 100), Q(108, 100));
    CHECK(triangle_reaches(I, a, b, c, Q(26, 25)));
    CHECK(!triangle_reaches(I, a, b, c, Q(53, 50)));
}

TEST_CASE("grow-exact-dip-on-triangle", "[grow_exact]")
{
    // I = the point (1,1,1); T = (0,0,0), (3,0,0), (0,3,0): min f = 1 at (1,1,0).
    const InputComplex I(std::vector<Vector3r>{P3(Q(1), Q(1), Q(1))}, {{0}});
    const Vector3r a = P3(Q(0), Q(0)), b = P3(Q(3), Q(0)), c = P3(Q(0), Q(3));
    // Vertices: f^2 = 3, 6, 6; with delta = 2, tau = 1/2 they are not inside; the edges' smallest
    // f is sqrt 2 (at (1,0,0) and (0,1,0)) and sqrt(3/2) on the edge x + y = 3.
    const auto p = params(Q(2), Q(1, 2), Q(4, 5)); // bound 6/5: T only
    const auto r = dip_on_triangle(I, a, b, c, I.sq_dist(a), I.sq_dist(b), I.sq_dist(c), p);
    REQUIRE(r);
    CHECK(same(*r, P3(Q(1), Q(1))));
    const auto pe = params(Q(2), Q(1, 2), Q(1, 2)); // bound 3/2 >= sqrt 2: an edge
    CHECK(dip_on_edge(I, a, b, I.sq_dist(a), I.sq_dist(b), pe).has_value());
}

TEST_CASE("grow-exact-triangle-rules-agree-with-samples", "[grow_exact]")
{
    // On the triangles between the points of a grid, around a point, a segment, a triangle and a
    // tetrahedron: where a rule applies to an edge the triangle is not tested, as the callers do;
    // otherwise f at the points of a lattice on the triangle never contradicts the answer, the cut
    // holds the bound of its rule, and the bounds of f hold f.
    const InputComplex I(
        std::vector<Vector3r>{
            P3(Q(0), Q(0)),
            P3(Q(4), Q(-3)),
            P3(Q(4), Q(3), Q(1)),
            P3(Q(-5), Q(4)),
            P3(Q(-3), Q(5)),
            P3(Q(-4), Q(4), Q(2)),
            P3(Q(0), Q(-5)),
            P3(Q(1), Q(-5)),
            P3(Q(0), Q(-4)),
            P3(Q(0), Q(-5), Q(1)),
            P3(Q(20), Q(0)),
            P3(Q(24), Q(0)),
            P3(Q(22), Q(4))},
        {{0}, {1, 2}, {3, 4, 5}, {6, 7, 8, 9}, {10}, {11}, {12}});
    std::vector<Vector3r> g;
    for (int x = -4; x <= 5; x += 3)
        for (int y = -4; y <= 5; y += 3) g.push_back(P3(Q(x), Q(2 * y + 1, 2), Q(x + y, 5)));
    // Near three points of I whose circumcenter is at distance 5/2 from them.
    for (const auto& [x, y] : {std::pair{20, 0}, std::pair{24, 0}, std::pair{22, 4}})
        for (int z = -1; z <= 1; ++z) g.push_back(P3(Q(x), Q(y), Q(z, 4)));
    for (const Vector3r& x : g) {
        const double f = std::sqrt(I.sq_dist(x).to_double());
        CHECK(I.lower_bound(x) <= f * (1 + 1e-14));
        CHECK(I.upper_bound(x) >= f * (1 - 1e-14));
        CHECK(I.upper_bound(x) - I.lower_bound(x) < 1e-11);
    }
    size_t rises = 0, dips = 0;
    const int n = 6;
    for (const Rational& max_tol : {Q(2, 5), Q(5, 8), Q(1)}) {
        const auto p = params(Q(2), Q(1, 4), max_tol);
        for (size_t i = 0; i < g.size(); ++i) {
            for (size_t j = i + 1; j < g.size(); ++j) {
                for (size_t k = j + 1; k < g.size(); ++k) {
                    const std::array<Vector3r, 3> t{{g[i], g[j], g[k]}};
                    const std::array<Rational, 3> f2{
                        {I.sq_dist(t[0]), I.sq_dist(t[1]), I.sq_dist(t[2])}};
                    bool high = false, low = false; // at a point of the lattice
                    for (int r = 0; r <= n; ++r)
                        for (int s = 0; r + s <= n; ++s) {
                            Vector3r x;
                            for (int c = 0; c < 3; ++c)
                                x[c] = (Q(r) * t[0][c] + Q(s) * t[1][c] + Q(n - r - s) * t[2][c]) /
                                       Q(n);
                            const Rational q = I.sq_dist(x);
                            high = high || f_ge(q, p.delta + p.max_tol);
                            low = low || f_le(q, p.delta - p.max_tol);
                        }
                    bool beyond = false, inside = false, rise_e = false, dip_e = false;
                    for (int e = 0; e < 3; ++e) {
                        const int h = (e + 1) % 3;
                        beyond = beyond || side(f2[e], p) == Side::Beyond;
                        inside = inside || side(f2[e], p) == Side::Inside;
                        rise_e = rise_e || rise_on_edge(I, t[e], t[h], f2[e], f2[h], p);
                        dip_e = dip_e || dip_on_edge(I, t[e], t[h], f2[e], f2[h], p);
                    }
                    if (!beyond && !rise_e) {
                        const auto r =
                            rise_on_triangle(I, t[0], t[1], t[2], f2[0], f2[1], f2[2], p);
                        if (high) CHECK(r.has_value());
                        if (r) CHECK(f_ge(I.sq_dist(*r), p.delta + p.max_tol - p.tau / Q(10)));
                        rises += r.has_value();
                    }
                    if (!inside && !dip_e) {
                        const auto d = dip_on_triangle(I, t[0], t[1], t[2], f2[0], f2[1], f2[2], p);
                        if (low) CHECK(d.has_value());
                        if (d) CHECK(f_le(I.sq_dist(*d), p.delta - p.max_tol));
                        dips += d.has_value();
                    }
                }
            }
        }
    }
    CHECK(rises > 0);
    CHECK(dips > 0);
}

// ---- the size of a d-simplex against the guard l.

// ---- The forbidden set's own level set (InputComplex::add_forbidden()).

// I_0 is the point 0, delta = 2, tau = 1/8; W is the segment x = 3/2 or x = 0, l = 1/2.
TEST_CASE("grow-exact-forbidden-set", "[grow_exact]")
{
    const CutParams p = params(Q(2), Q(1, 8), Q(1));
    const std::vector<Vector2r> at{
        P2(Q(3, 2), Q(-9)),
        P2(Q(3, 2), Q(9)),
        P2(Q(0), Q(0)),
        P2(Q(0), Q(9))};
    const auto pos = [&](const size_t v) { return lift(at[v]); };
    const auto on_i = [](const size_t v) { return v == 2; };
    const auto at_side = [&](const InputComplex& I, const Rational& x, const Rational& y) {
        return side(I.sq_dist(P2(x, y)), p);
    };

    // Apart from I_0: the level set is at x = 1, with the tolerance l / 2 = 1/4.
    InputComplex I(std::vector<Vector2r>{P2(Q(0), Q(0))}, {{0}});
    CHECK(I.lipschitz() == 1);
    I.add_forbidden({{{0, 1}, false}}, pos, on_i, .5, p);
    CHECK(at_side(I, Q(1, 2), Q(0)) == Side::Inside);
    CHECK(at_side(I, Q(13, 16), Q(0)) == Side::OnLevelSet);
    CHECK(at_side(I, Q(19, 16), Q(0)) == Side::OnLevelSet);
    CHECK(at_side(I, Q(21, 16), Q(0)) == Side::Beyond);
    CHECK(at_side(I, Q(3, 2), Q(0)) == Side::Beyond); // on W
    CHECK(at_side(I, Q(-2), Q(0)) == Side::OnLevelSet); // far from W: f_I alone
    CHECK_FALSE(I.on_touching_part(lift(at[0])));
    // the bounds hold f, and below() knows W
    for (int i = -12; i <= 12; ++i) {
        const Vector3r x = lift(P2(Q(i, 8), Q(1, 3)));
        const double f = std::sqrt(I.sq_dist(x).to_double());
        CHECK(I.lower_bound(x) <= f);
        CHECK(I.upper_bound(x) >= f);
        CHECK(std::abs(I.value(Vector3d(i / 8., 1 / 3., 0)) - f) < 1e-12);
    }
    CHECK_FALSE(I.below({lift(P2(Q(1), Q(0)))}, 1.9));
    CHECK(I.below({lift(P2(Q(1, 2), Q(0)))}, 1.9));
    const Vector3r a = lift(P2(Q(0), Q(1))), b = lift(at[0]);
    const auto r = root_on_edge(I, a, b, I.sq_dist(a), I.sq_dist(b), p, true);
    REQUIRE(r.has_value());
    CHECK(side(I.sq_dist(r->point), p) == Side::OnLevelSet);

    // max_tol < l: a triangle whose middle is nearer to a vertex of W than l - max_tol, its edges
    // not.
    const CutParams fine = params(Q(2), Q(1, 8), Q(1, 4));
    const std::vector<Vector3r> w3{P3(Q(0), Q(0), Q(1, 16)), P3(Q(0), Q(0), Q(9))};
    InputComplex K(std::vector<Vector3r>{P3(Q(0), Q(0), Q(-1))}, {{0}});
    K.add_forbidden(
        {{{0, 1}, false}},
        [&](const size_t v) { return w3[v]; },
        [](size_t) { return false; },
        .5,
        fine);
    const Vector3r u = P3(Q(-1), Q(-1, 2)), v = P3(Q(1), Q(-1, 2)), w = P3(Q(0), Q(1));
    const auto c = rise_on_triangle(K, u, v, w, K.sq_dist(u), K.sq_dist(v), K.sq_dist(w), fine);
    REQUIRE(c.has_value());
    CHECK(f_ge(K.sq_dist(*c), fine.delta + fine.max_tol - fine.tau / Q(10)));

    // In contact with I_0 at the point 0: the gap grows from 0 there to l at distance l.
    InputComplex J(std::vector<Vector2r>{P2(Q(0), Q(0))}, {{0}});
    J.add_forbidden({{{2, 3}, false}}, pos, on_i, .5, p);
    CHECK(J.on_touching_part(lift(at[2])));
    CHECK(at_side(J, Q(0), Q(0)) == Side::OnLevelSet);
    CHECK(at_side(J, Q(0), Q(1)) == Side::Beyond);
    CHECK(at_side(J, Q(1, 2), Q(1)) == Side::OnLevelSet);
    CHECK(at_side(J, Q(1), Q(1)) == Side::Inside);
    const Vector3r o = lift(at[2]), e = lift(P2(Q(4), Q(1)));
    const auto s = root_from_contact(J, o, e, J.sq_dist(e), p);
    REQUIRE(s.has_value());
    CHECK(side(J.sq_dist(s->point), p) == Side::OnLevelSet);
    CHECK(s->t > Q(1, 4)); // the level set of I_0, not the contact itself
    CHECK_FALSE(
        root_from_contact(J, o, lift(at[3]), J.sq_dist(lift(at[3])), p).has_value()); // in W

    // The same segment with a simplex of I_0 on it is no allowed contact.
    InputComplex L(std::vector<Vector2r>{P2(Q(0), Q(0))}, {{0}});
    L.add_forbidden({{{2, 3}, false}, {{2}, true}}, pos, on_i, .5, p);
    CHECK_FALSE(L.on_touching_part(lift(at[2])));
}

// The level set of the forbidden set W meets that of I_0 on the edge from their contact: where the
// search for the root cut starts, 0.006 from W, f = 0.30023, above delta = 0.3 and within tau. The
// cut is there.
TEST_CASE("grow-exact-root-from-contact-on-the-level-set", "[grow_exact]")
{
    const CutParams p = params(Q(3, 10), Q(3, 1000), Q(3, 100));
    const std::vector<Vector2r> at{P2(Q(0), Q(0)), P2(Q(0), Q(9)), P2(Q(1, 5), Q(1))};
    const auto pos = [&](const size_t v) { return lift(at[v]); };
    const auto check = [&](InputComplex I, const Vector2r& to) {
        I.add_forbidden({{{0, 1}, false}}, pos, [](const size_t v) { return v == 0; }, .006, p);
        const Vector3r a = lift(at[0]), b = lift(to);
        const auto r = root_from_contact(I, a, b, I.sq_dist(b), p);
        REQUIRE(r.has_value());
        CHECK(same(r->point, a + r->t * (b - a)));
        CHECK(std::abs(std::sqrt(I.sq_dist(r->point).to_double()) - .30023) < 1e-6);
        CHECK(std::abs(r->point[0].to_double() - .006) < 1e-12);
    };
    SECTION("f grows from there on")
    {
        const InputComplex I(std::vector<Vector2r>{at[0]}, {{0}});
        check(I, P2(Q(1, 100), Q(500283, 1000000)));
    }
    // The root behind the second point of I_0 is not the cut.
    SECTION("f grows past delta + tau, falls below delta near a second point and grows again")
    {
        const InputComplex I(std::vector<Vector2r>{at[0], at[2]}, {{0}, {1}});
        check(I, P2(Q(3, 100), Q(1500849, 1000000)));
    }
}

TEST_CASE("grow-exact-size", "[grow_exact]")
{
    // The right triangle with legs 1: size 2 - sqrt 2 (about 0.586).
    const std::array<Vector2r, 3> t{P2(Q(0), Q(0)), P2(Q(1), Q(0)), P2(Q(0), Q(1))};
    CHECK(volume(t) == Q(1, 2));
    CHECK(size_sign(t, Q(1, 2)) > 0);
    CHECK(size_sign(t, Q(585, 1000)) > 0);
    CHECK(size_sign(t, Q(586, 1000)) < 0);
    // The 3-4-5 triangle: size exactly 2.
    const std::array<Vector2r, 3> t345{P2(Q(0), Q(0)), P2(Q(4), Q(0)), P2(Q(0), Q(3))};
    CHECK(size_sign(t345, Q(2)) == 0);
    CHECK(size_sign(t345, Q(2) + Q(1, 1000000)) < 0);
    // The tetrahedron (0, e1, e2, e3): size 2 / (3 + sqrt 3) (about 0.4226).
    const std::array<Vector3r, 4> T{
        P3(Q(0), Q(0), Q(0)),
        P3(Q(1), Q(0), Q(0)),
        P3(Q(0), Q(1), Q(0)),
        P3(Q(0), Q(0), Q(1))};
    CHECK(volume(T) == Q(1, 6));
    CHECK(size_sign(T, Q(4226, 10000)) > 0);
    CHECK(size_sign(T, Q(4227, 10000)) < 0);
    // Off the origin, where the coordinates are no doubles and the edges are short next to them:
    // the same signs, also next to equality.
    const Rational o = Q(1000001, 3), tiny = Q(1, 1000000000000000);
    const std::array<Vector2r, 3> to{P2(o, o), P2(o + Q(4), o), P2(o, o + Q(3))};
    CHECK(size_sign(to, Q(2)) == 0);
    CHECK(size_sign(to, Q(2) + tiny * tiny) < 0);
    CHECK(size_sign(to, Q(2) - tiny * tiny) > 0);
    // The tetrahedron (0, 2 e1, 2 e2, e3): volume 2/3, facets 2, 1, 1 and sqrt 6; the size is
    // 4 / (4 + sqrt 6), about 0.62020410.
    const std::array<Vector3r, 4> To{
        P3(o, o, o),
        P3(o + Q(2), o, o),
        P3(o, o + Q(2), o),
        P3(o, o, o + Q(1))};
    CHECK(volume(To) == Q(2, 3));
    CHECK(size_sign(To, Q(62020410, 100000000)) > 0);
    CHECK(size_sign(To, Q(62020411, 100000000)) < 0);
    // sign_sum_sqrt with nested roots: sqrt 2 + sqrt 3 - sqrt 10 < 0 < sqrt 2 + sqrt 3 - sqrt 9.
    CHECK(sign_sum_sqrt(Q(0), {Q(1), Q(1), Q(-1)}, {Q(2), Q(3), Q(10)}) < 0);
    CHECK(sign_sum_sqrt(Q(0), {Q(1), Q(1), Q(-1)}, {Q(2), Q(3), Q(9)}) > 0);
    CHECK(sign_sum_sqrt(Q(-3), {Q(1), Q(1)}, {Q(1), Q(4)}) == 0);
}

// ---- the farthest point of an edge, and whether a gap can be claimed whole.

TEST_CASE("grow-exact-farthest-on-edge", "[grow_exact]")
{
    size_t n = 0;
    // the distance to two points, 1 and 5 on a line, from 0 to 6: farthest at 3, value 2
    const auto two = [&](const double t) {
        ++n;
        return std::min(std::abs(6 * t - 1), std::abs(6 * t - 5));
    };
    const auto [d, t] = farthest_on_edge(two, 6, 1e-3);
    CHECK(std::abs(d - 2) <= 1e-3);
    CHECK(std::abs(t - .5) <= 1e-3);
    CHECK(n < 100);
    // a narrow peak that a point every 1/32 misses: at .51, half as wide as 1/64
    const auto peak = [](const double x) { return std::max(0., 1 - 128 * std::abs(x - .51)); };
    CHECK(farthest_on_edge(peak, 128, 1e-2).first >= .99);
    // the largest at an end, and a constant
    CHECK(farthest_on_edge([](const double x) { return x; }, 1, 1e-3).second == 1.);
    CHECK(farthest_on_edge([](const double) { return 7.; }, 1, .1).first == 7.);
}

TEST_CASE("grow-exact-acyclic", "[grow_exact]")
{
    using X = std::array<std::vector<std::vector<size_t>>, 4>;
    // The gap is one tet (0, 1, 2, 3). Face (1, 2, 3) with its edges and vertices is in O: vertex
    // 0, the edges (0, 1), (0, 2), (0, 3), the faces (0, 1, 2), (0, 1, 3), (0, 2, 3) are not.
    X one{{{{}}, {{0}, {0}, {0}}, {{0, 1}, {0, 2}, {1, 2}}, {{0, 1, 2}}}};
    CHECK(acyclic(one));
    // Its four faces are in O: to claim it closes a void.
    X filled{{{}, {}, {}, {{}}}};
    CHECK(!acyclic(filled));
    // Its edges (0, 1) and (2, 3) are in O, two parts that face each other: the other four edges,
    // the faces and the tet are not. V - E + F - T = 0 - 4 + 4 - 1.
    X facing{{{}, {{}, {}, {}, {}}, {{0, 2}, {1, 3}, {0, 1}, {2, 3}}, {{0, 1, 2, 3}}}};
    CHECK(!acyclic(facing));
    // An edge between two parts of O and a triangle whose edges are in O: V - E + F - T = 0, and
    // two classes.
    X cancel{{{}, {{}}, {{}}, {}}};
    CHECK(!acyclic(cancel));
}
