#pragma once

#include <wmtk/Types.hpp>
#include <wmtk/utils/Rational.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <queue>
#include <set>
#include <utility>
#include <vector>

/**
 * The geometric tests of Growth, d = 2 and 3, on rational points; nothing here reads the mesh. f is
 * the distance to the input I; a 2D point (x, y) is read as (x, y, 0).
 * Exact: f^2 and its comparisons, whether and where a root, rise or dip cut is due, the size.
 * Bounds in doubles come first and settle only what is sure: they change the cost, not the answer.
 * In doubles: the forbidden set's part of f and the searches that need it, farthest_on_edge(),
 * and where the rise rule cuts a triangle.
 */
namespace wmtk::components::topological_growth::grow_exact {

/// delta > 0, tau, max_tol > tau. The setup checks them, not this file.
struct CutParams
{
    Rational delta;
    Rational tau;
    Rational max_tol;
};

inline Vector3r lift(const Vector2r& p)
{
    return Vector3r(p[0], p[1], Rational(0));
}
inline Vector3d lift(const Vector2d& p)
{
    return Vector3d(p[0], p[1], 0);
}
inline const Vector3d& lift(const Vector3d& p)
{
    return p;
}

/// f >= c, f > c, f <= c, f < c, through f2 = f^2; a bound c <= 0 decides alone.
bool f_ge(const Rational& f2, const Rational& c);
bool f_gt(const Rational& f2, const Rational& c);
bool f_le(const Rational& f2, const Rational& c);
bool f_lt(const Rational& f2, const Rational& c);

/// Inside: f < delta - tau. OnLevelSet: |f - delta| <= tau. Beyond: f > delta + tau.
enum class Side { Inside, OnLevelSet, Beyond };
Side side(const Rational& f2, const CutParams& p);

/// The queue's order: the smaller f first, then the smaller index.
bool f_order_less(const Rational& f2a, int64_t a, const Rational& f2b, int64_t b);

/// A simplex of the forbidden set: its vertices by the mesh's ids, and whether it is in I.
struct ForbiddenSimplex
{
    std::vector<size_t> v;
    bool in_i = false;
};

/// A cut of an edge (a, b): the point a + t (b - a), 0 < t < 1.
struct Cut
{
    Rational t;
    Vector3r point;
};

/// The input I with its faces: f(x)^2 is the least squared distance from x to the hull of a face
/// whose point nearest to x lies in the face. Flat faces and faces inside |I| are left out.
class InputComplex
{
public:
    /// simplices: each 1 to 4 indices into V.
    InputComplex(
        const std::vector<Vector3r>& V,
        const std::vector<std::vector<int64_t>>& simplices);
    InputComplex(
        const std::vector<Vector2r>& V,
        const std::vector<std::vector<int64_t>>& simplices);

    /// f(p)^2.
    Rational sq_dist(const Vector3r& p) const;
    Rational sq_dist(const Vector2r& p) const { return sq_dist(lift(p)); }

    /// dual[i] . (x - o): the barycentric coordinate at vertex i + 1 of the point of the hull
    /// nearest to x.
    struct Face
    {
        int n = 0; ///< 1 to 4 vertices
        Vector3r o; ///< vertex 0
        std::array<Vector3r, 3> e; ///< e[i] = vertex i + 1 less o
        std::array<Vector3r, 3> dual;
    };
    const std::vector<Face>& faces() const { return m_faces; }
    /// The faces within r of the hull of pts (1 to 3 points), maybe more; nearest: the nearest.
    std::vector<int> faces_within(const std::vector<Vector3r>& pts, double r, bool nearest = false)
        const;

    /// lower_bound(x) <= f(x) <= upper_bound(x).
    double upper_bound(const Vector3r& x) const;
    double lower_bound(const Vector3r& x) const { return lower_bound(x, upper_bound(x)); }
    double lower_bound(const Vector3r& x, double u) const; ///< u: upper_bound(x)
    /// True only if f < c on the hull of pts (1 to 3 points); false decides nothing.
    bool below(const std::vector<Vector3r>& pts, double c) const;
    /// As below(), W left out, on halves of the edge or triangle pts, each near its own simplex.
    bool below_on_parts(const std::vector<Vector3r>& pts, double c) const;

    /// Adds the forbidden set W, kept l from O: f = max(f_I, delta + g(l - d_W)), g rescaling the
    /// tolerance l / 2 to tau. A part touching I and holding none of it uses min(l, f_I) as l.
    void add_forbidden(
        const std::vector<ForbiddenSimplex>& W,
        const std::function<Vector3r(size_t)>& pos,
        const std::function<bool(size_t)>& on_i, ///< whether a vertex is in I
        double l,
        const CutParams& p);
    bool has_forbidden() const { return m_w[0] || m_w[1]; }
    /// Whether x is on a part of W that touches I: a contact, if x is also on I.
    bool on_touching_part(const Vector3r& x) const;

    /// f(x) in doubles.
    double value(const Vector3d& x) const;
    /// W's part of f(x), at least 0; 0 without W.
    double forbidden_term(const Vector3d& x) const;
    /// Where W's part is the larger one at x, sets dir to minus the direction in which it grows.
    void toward_forbidden(const Vector3d& x, Vector3d& dir) const;
    /// The direction in which f grows at x, in doubles, not normalized; 0 on I.
    Vector3d gradient(const Vector3d& x) const;
    /// f changes by at most lipschitz() times the distance; 1 without W.
    double lipschitz() const;
    /// The fraction t of a point of the edge (a, b) where W's part is at least bound.
    std::optional<Rational>
    forbidden_reaches(const Vector3r& a, const Vector3r& b, const Rational& bound) const;
    /// W's part is at least c at x only if d_W(x) <= reach_of_forbidden(c); nowhere if that is < 0.
    double reach_of_forbidden(double c) const;

    /// Whether v, all on the level set, has a vertex on I's level set alone and one on W's alone.
    /// The dip rule cuts it where f is least, down to between_tol(): l clamped to [tau, max_tol].
    bool between_sets(const std::vector<Vector3r>& v, const CutParams& p) const;
    Rational between_tol(const CutParams& p) const;
    /// Whether x is within eps of both level sets, |f_I - delta| <= eps and |d_W - l| <= eps.
    bool on_crossing(const Vector3d& x, double delta, double eps) const;
    /// The barycentric coordinates of such a point of the triangle t; parts below eps / 10 are not
    /// searched.
    std::optional<Vector3d> crossing(const std::array<Vector3d, 3>& t, double delta, double eps)
        const;

private:
    friend std::optional<Cut> root_from_contact(
        const InputComplex&,
        const Vector3r&,
        const Vector3r&,
        const Rational&,
        const CutParams&);

    /// The point of I nearest to x and its distance, up to rounding, W left out.
    Vector3d nearest(const Vector3d& x) const;
    double dist(const Vector3d& x) const;
    double dist_to_forbidden(const Vector3d& x) const;
    double forbidden_term(const Vector3d& x, double f) const;
    /// delta + the argument of g where d is the distance to m_w[k] and f that to I.
    double forbidden_level(int k, double d, double f) const;
    /// Whether W's part is below c on the convex hull of the points p; x is p[0], exact.
    bool clear_of_forbidden(const Vector3r& x, const std::vector<Vector3d>& p, double c) const;
    /// g and its inverse, as maps of delta + x: the tolerance `from` becomes `to`.
    double rescaled(double s, double from, double to) const;
    double g(double s) const { return rescaled(s, .5 * m_w_l, m_w_tau); }
    double g_inverse(double s) const { return rescaled(s, m_w_tau, .5 * m_w_l); }

    std::vector<Face> m_faces;
    struct Near;
    std::shared_ptr<const Near> m_near; ///< the faces in doubles and the tree of their boxes
    /// The parts of W that do not touch I, and those that touch it.
    std::array<std::shared_ptr<const InputComplex>, 2> m_w;
    double m_w_l = 0;
    double m_w_shift = 0; ///< delta + l
    double m_w_tau = 0; ///< tau, or 0 where l = 2 tau: g(x) = x
};

/// The cut rules on an edge (a, b), f2a and f2b f^2 at its ends; nothing if a rule does not apply.
/// With nearest, no point between the inside end and the root cut has f >= delta + tau.
std::optional<Cut> root_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p,
    const bool nearest = false);
std::optional<Cut> rise_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p);
std::optional<Cut> dip_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p);
/// The root cut of an edge from a, a contact of I with W, to b, beyond: searched from the first
/// point l from W, or from the deepest point if b is nearer than l to W.
std::optional<Cut> root_from_contact(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2b,
    const CutParams& p);
/// The deepest point of an edge with an end beyond for W, if it is more than tau inside.
std::optional<Cut> forbidden_dip_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const CutParams& p);

/// True only if the rise (dip) rule does not apply to the edge, from f at its ends alone.
bool rise_ruled_out(
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p);
bool dip_ruled_out(
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p);

/// The fraction t in [0, 1] of a rational point of the edge (a, b) with f >= bound, if any.
std::optional<Rational>
edge_reaches(const InputComplex& I, const Vector3r& a, const Vector3r& b, const Rational& bound);

/// The largest {f(t), t} on [0, 1] up to eps, in doubles, f changing by at most lip |t - t'|. It
/// chooses where to cut; whether to cut is decided exactly.
template <typename F>
std::pair<double, double> farthest_on_edge(const F& f, const double lip, const double eps)
{
    struct Part
    {
        double top, t0, f0, t1, f1;
        bool operator<(const Part& o) const { return top < o.top; }
    };
    std::priority_queue<Part> q;
    const auto push = [&](const double t0, const double f0, const double t1, const double f1) {
        q.push({(f0 + f1 + lip * (t1 - t0)) / 2, t0, f0, t1, f1});
    };
    const double fa = f(0.), fb = f(1.);
    auto best = std::max(std::pair(fa, 0.), std::pair(fb, 1.));
    push(0, fa, 1, fb);
    while (q.top().top > best.first + eps) {
        const Part p = q.top();
        q.pop();
        const double t = std::clamp((p.t0 + p.t1 + (p.f1 - p.f0) / lip) / 2, p.t0, p.t1);
        const double ft = f(t);
        if (ft > best.first) best = {ft, t};
        push(p.t0, p.f0, t, ft), push(t, ft, p.t1, p.f1);
    }
    return best;
}

/// Where the rise (dip) rule cuts a triangle, d = 3, asked only if it applies to no edge. The rise
/// point is the farthest from I up to min(tau, max_tol - tau) / 5.
std::optional<Vector3r> rise_on_triangle(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Vector3r& c,
    const Rational& f2a,
    const Rational& f2b,
    const Rational& f2c,
    const CutParams& p);
std::optional<Vector3r> dip_on_triangle(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Vector3r& c,
    const Rational& f2a,
    const Rational& f2b,
    const Rational& f2c,
    const CutParams& p);

/// Whether f >= bound somewhere on the triangle, W left out; f < bound on its edges and bound > 0.
bool triangle_reaches(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Vector3r& c,
    const Rational& bound);

/// The sign of r0 + sum_i r[i] sqrt(q[i]), q[i] >= 0, exact.
int sign_sum_sqrt(
    const Rational& r0,
    const std::vector<Rational>& r,
    const std::vector<Rational>& q);

/// The volume of a triangle (d = 2) or a tetrahedron (d = 3), not signed.
Rational volume(const std::array<Vector2r, 3>& tri);
Rational volume(const std::array<Vector3r, 4>& tet);

} // namespace wmtk::components::topological_growth::grow_exact

namespace wmtk::components::topological_growth {

/// Root: at the level set. Rise: at a point past delta + max_tol. Dip: below delta - max_tol.
enum class CutRule { None, Root, Rise, Dip };
inline bool past_max_tol(const CutRule r)
{
    return r == CutRule::Rise || r == CutRule::Dip;
}

/// (f^2, vertex), in the order of f_order_less().
using Key = std::pair<Rational, size_t>;
struct QueueOrder
{
    bool operator()(const Key& x, const Key& y) const
    {
        return grow_exact::f_order_less(x.first, int64_t(x.second), y.first, int64_t(y.second));
    }
};
using Queue = std::set<Key, QueueOrder>;

using OptionalCut = std::optional<grow_exact::Cut>;

} // namespace wmtk::components::topological_growth
