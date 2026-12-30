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
 * The geometric tests of Growth, for d = 2 and d = 3: the distance f to the input I, the cuts of
 * edges and triangles at the level set f = delta, and the size of a simplex. Functions of rational
 * points alone; nothing here reads the mesh. A 2D point (x, y) is read as (x, y, 0).
 *
 * Exact: f^2 at a point and its comparison with a bound, whether a root, rise or dip cut is due on
 * a simplex and where, and the size. Bounds of f in doubles, their rounding errors included, are
 * asked first; they settle only what is sure, so they change the cost of a test and not its answer.
 *
 * In doubles, not exact: the part of f that the forbidden set adds and every search for a cut that
 * needs it (InputComplex::add_forbidden()), farthest_on_edge(), and where a triangle is cut by the
 * rise rule.
 */
namespace wmtk::components::topological_offset::grow_exact {

/// The constants of the cut rules: delta > 0, tau and max_tol > tau. Not checked here; the setup
/// checks them.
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

/// f compared with a rational bound c, through f2 = f^2: a bound that is not positive decides alone.
bool f_ge(const Rational& f2, const Rational& c); ///< f >= c
bool f_gt(const Rational& f2, const Rational& c); ///< f > c
bool f_le(const Rational& f2, const Rational& c); ///< f <= c
bool f_lt(const Rational& f2, const Rational& c); ///< f < c

/// Inside: f < delta - tau. OnLevelSet: |f - delta| <= tau. Beyond: f > delta + tau.
enum class Side { Inside, OnLevelSet, Beyond };
Side side(const Rational& f2, const CutParams& p);

/// The order of the queue: the smaller f first, then the smaller index.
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

/**
 * The input I as loaded: points, segments, triangles and, in 3D, tetrahedra, with all their faces.
 * f is the distance to it: f(x)^2 is the least squared distance from x to the affine hull of a face
 * whose point nearest to x lies in the face.
 *
 * Left out are flat faces (their own faces cover them) and the faces of the tetrahedra inside |I|
 * (at a point outside, the nearest point is on the boundary). Neither changes f.
 */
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

    /// A face of I. The barycentric coordinate of a point x of its hull at vertex i + 1 is
    /// dual[i] . (x - o); at any x, that of the point of the hull nearest to x.
    struct Face
    {
        int n = 0; ///< 1 to 4 vertices
        Vector3r o; ///< vertex 0
        std::array<Vector3r, 3> e; ///< e[i] = vertex i + 1 less o
        std::array<Vector3r, 3> dual;
    };
    const std::vector<Face>& faces() const { return m_faces; }
    /// The faces within r of the convex hull of pts (1 to 3 points), and maybe others: a face left
    /// out is farther than r from it. nearest: of those, the ones at the least distance, and maybe
    /// others.
    std::vector<int> faces_within(const std::vector<Vector3r>& pts, double r, bool nearest = false)
        const;

    /// lower_bound(x) <= f(x) <= upper_bound(x).
    double upper_bound(const Vector3r& x) const;
    double lower_bound(const Vector3r& x) const { return lower_bound(x, upper_bound(x)); }
    double lower_bound(const Vector3r& x, double u) const; ///< u: upper_bound(x)
    /// True only if f < c on the convex hull of pts (1 to 3 points): the distance to one simplex of
    /// I is convex, so it is the largest at one of pts. False decides nothing.
    bool below(const std::vector<Vector3r>& pts, double c) const;
    /// True only if f, W left out, is below c on the edge or triangle pts, by the bound of below()
    /// on its parts, each with a simplex of its own: an edge is halved up to 6 times, a triangle up
    /// to 16 times. False decides nothing.
    bool below_on_parts(const std::vector<Vector3r>& pts, double c) const;

    /**
     * Adds the forbidden set W, the simplices that the tags forbid to O. O is to keep the distance
     * l from it, so f becomes the larger of the distance f_I to I and delta + g(l - d_W), d_W the
     * distance to W: the cut rules then bring the front to W's level set d_W = l as to that of I.
     *
     * A connected part of W that touches I and holds no simplex of I may be in contact with O
     * there: its l is min(l, f_I), so the gap between O and W grows from 0 at the contact to l.
     *
     * g gives W's level set the tolerance l / 2 in place of tau, so that a vertex on W is not on the
     * level set: g(x) = x tau / (l / 2) for |x| <= l / 2, and changes as x does farther out.
     *
     * W's part of f is read in doubles, from the exact squared distances at a point. A search for a
     * cut with it can miss a point that is less than lipschitz() tau / 10 past its bound, or
     * lipschitz() l / 1000 in forbidden_reaches().
     */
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

    /// Whether v, all on the level set, has a vertex on the level set of I alone and one on that of
    /// W alone. Such a simplex is cut by the dip rule at its deepest point, down to between_tol():
    /// l, the shortest length a cut leaves, but at least tau and at most max_tol.
    bool between_sets(const std::vector<Vector3r>& v, const CutParams& p) const;
    Rational between_tol(const CutParams& p) const;
    /// Whether x is within eps of both level sets, |f_I - delta| <= eps and |d_W - l| <= eps.
    bool on_crossing(const Vector3d& x, double delta, double eps) const;
    /// The barycentric coordinates of such a point of the triangle t, if there is one. Parts of t
    /// smaller than eps / 10 are not searched, so a point near the bound eps can be missed.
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
    /// forbidden_term(x) where f is the distance to I.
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
    double m_w_l = 0; ///< l
    double m_w_shift = 0; ///< delta + l
    double m_w_tau = 0; ///< tau, or 0 where l = 2 tau: g(x) = x
};

/**
 * The cut rules on an edge (a, b); f2a and f2b are f^2 at its ends. Each returns the cut, or
 * nothing if the rule does not apply.
 *
 * Root: one end is inside and the other beyond; cut where f = delta up to rounding, by halving.
 * With nearest, no point between the inside end and the cut has f >= delta + tau.
 * Rise: no end is beyond and f >= delta + max_tol at a point; cut at such a point.
 * Dip: no end is inside and f <= delta - max_tol at a point; cut at such a point, the one with the
 * least f if there is no forbidden set.
 */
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
/// The root cut of an edge from a, a contact of I with W, to b, beyond. f = delta at a, so the root
/// is searched from the first point of the edge that is l from W on or, if b is nearer than l to W,
/// from the deepest point of the edge on. That first point is the cut if it is on the level set of f
/// already and no root follows before f is past delta + tau.
std::optional<Cut> root_from_contact(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2b,
    const CutParams& p);
/// The deepest point of an edge with an end that is beyond for W, where that is more than tau
/// inside.
std::optional<Cut> forbidden_dip_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const CutParams& p);

/// True only if the rise (dip) rule does not apply to the edge, from f at its ends alone; the rules
/// ask it first. Rise: f changes by at most the distance. Dip: f^2 - |x|^2 is concave.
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

/// The fraction t, 0 <= t <= 1, of a rational point of the edge (a, b) with f >= bound, or nothing
/// if f < bound on the whole edge. On an edge f^2 is the least of some quadratics in t, each on an
/// interval, so its largest value is at an end of one or where two of them are equal.
std::optional<Rational>
edge_reaches(const InputComplex& I, const Vector3r& a, const Vector3r& b, const Rational& bound);

/// The largest value {f(t), t} of f on 0 <= t <= 1 up to eps, in doubles; f changes by at most lip
/// |t - t'|. The part with the largest bound is cut where the bounds from its two ends meet. It
/// chooses where to cut; whether to cut is exact.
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

/// The rise and the dip rule on a triangle, d = 3: the point where it cuts. The caller has tested the
/// edges and asks only if the rule applies to none, so the point is in the open triangle. The rise
/// is cut at the farthest point from I, up to a fifth of tau or of max_tol - tau, the smaller one,
/// so the point is beyond.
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

/**
 * Whether f >= bound somewhere on the triangle (a, b, c). f < bound on the edges, which the caller
 * has tested, and bound > 0; W is left out.
 *
 * If f reaches bound, it does so at a point where the squared distances to the hulls of two faces
 * both equal bound^2. In coordinates (X, Y) = (x - k y, y) of the plane these points are the real
 * roots X of a polynomial of degree at most 4, with Y a rational function of X. Every test at such
 * a point is the sign of a polynomial at a real root.
 */
bool triangle_reaches(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Vector3r& c,
    const Rational& bound);

/// The sign of r0 + sum_i r[i] sqrt(q[i]), q[i] >= 0, by removing one root after the other: beta +
/// gamma sqrt(q) has the sign of beta or gamma if they agree, else sign(beta) sign(beta^2 - gamma^2
/// q).
int sign_sum_sqrt(
    const Rational& r0,
    const std::vector<Rational>& r,
    const std::vector<Rational>& q);

/// The volume of a triangle (d = 2) or a tetrahedron (d = 3), not signed.
Rational volume(const std::array<Vector2r, 3>& tri);
Rational volume(const std::array<Vector3r, 4>& tet);

} // namespace wmtk::components::topological_offset::grow_exact

namespace wmtk::components::topological_offset {

/// The cut rules: at the level set, at a point farther than delta + max_tol, at one nearer than
/// delta - max_tol.
enum class CutRule { None, Root, Rise, Dip };
inline bool past_max_tol(const CutRule r)
{
    return r == CutRule::Rise || r == CutRule::Dip;
}

/// The queues take the smallest f first, compared exactly through f^2, then the smallest vertex id.
using Key = std::pair<Rational, size_t>; // (f^2, vertex)
struct QueueOrder
{
    bool operator()(const Key& x, const Key& y) const
    {
        return grow_exact::f_order_less(x.first, int64_t(x.second), y.first, int64_t(y.second));
    }
};
using Queue = std::set<Key, QueueOrder>;

/// A cut rule's answer on an edge: its cut, or none where the rule does not apply.
using OptionalCut = std::optional<grow_exact::Cut>;

} // namespace wmtk::components::topological_offset
