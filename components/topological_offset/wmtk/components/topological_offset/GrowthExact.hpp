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
#include <utility>
#include <vector>

/**
 * The exact arithmetic of the topological offset (Growth), d = 2 and d = 3, as its manuscript
 * states it. Every function here is a pure function of rational inputs; nothing reads the mesh.
 *
 * Implementation section: "The tests of the cut rules are decided exactly, with no tolerance. At a
 * vertex they compare f^2, a rational number, with the square of the rational bound when the
 * bound is positive; a bound that is not positive decides alone." The queue order "by the smallest
 * f first, compared exactly through f^2, ... then by the vertex index". Termination section:
 * whether a simplex is smaller than the guard l "is decided exactly".
 *
 * Points are Vector3r. A 2D point (x, y) is the 3D point (x, y, 0) (lift()): the distance to a
 * complex in the plane z = 0 is the same, so both dimensions use one set of functions.
 *
 * f is the Euclidean distance to |I_0|, I_0 the input complex at the start (sec:offset). For a
 * face phi of I_0 (a vertex, an edge, a triangle or a tetrahedron) let q_phi(x) be the squared
 * distance from x to the affine hull of phi (0 for a tetrahedron), and call phi active at x when
 * the point of that hull nearest to x lies in phi. Then f(x)^2 = min of q_phi(x) over the faces of
 * I_0 active at x (proof of lem:exact-triangle, "Deciding": the nearest point of a simplex lies in
 * the relative interior of one of its faces and is then the nearest point of that face's hull;
 * every active face gives a point of |I_0|). Every function below reads f through this identity.
 */
namespace wmtk::components::topological_offset::grow_exact {

/// The constants of the cut rules (sec:offset), all rational: delta > 0, tau, max_tol > tau and
/// 0 < tau' < min(tau, max_tol - tau). Not checked here; the setup checks them.
struct CutParams
{
    Rational delta;
    Rational tau;
    Rational max_tol;
    Rational tau_p; ///< tau'
};

inline Vector3r lift(const Vector2r& p)
{
    return Vector3r(p[0], p[1], Rational(0));
}

/// f compared with a rational bound c, through f^2 (Implementation: "a bound that is not
/// positive decides alone"). f2 = f^2 >= 0.
bool f_ge(const Rational& f2, const Rational& c); ///< f >= c
bool f_gt(const Rational& f2, const Rational& c); ///< f > c
bool f_le(const Rational& f2, const Rational& c); ///< f <= c
bool f_lt(const Rational& f2, const Rational& c); ///< f < c

/// sec:offset: "A point is beyond if f > delta + tau, on the level set if |f - delta| <= tau, and
/// inside if f < delta - tau."
enum class Side { Inside, OnLevelSet, Beyond };
Side side(const Rational& f2, const CutParams& p);

/// A simplex of the forbidden set W (InputComplex::add_forbidden()): its vertices by the mesh's
/// ids, and whether it is in I_0.
struct ForbiddenSimplex
{
    std::vector<size_t> v;
    bool in_i = false;
};

/// The queue order (Implementation): "by the smallest f first, compared exactly through f^2,
/// ..., then by the vertex index". True when (f2a, a) comes before (f2b, b).
bool f_order_less(const Rational& f2a, int64_t a, const Rational& f2b, int64_t b);

struct Cut;

/**
 * I_0 as loaded: rational vertices and its simplices (a point, a segment, a triangle, and in 3D a
 * tetrahedron). The complex is closed here: every face of every given simplex is a face of I_0. A
 * face whose affine hull has a lower dimension than the face (a zero-length edge, a triangle with
 * collinear corners, a flat tetrahedron) is dropped: its own faces cover the same points, so f does
 * not change.
 *
 * Of the faces of the tetrahedra those inside |I_0| are left out: a triangle in two of them, and an
 * edge or a vertex in one of them and in no triangle that is kept. f is 0 in the tetrahedra; at a
 * point outside them the nearest point of a tetrahedron lies on the boundary of their union, which
 * the triangles in one tetrahedron cover. So leaving them out changes no result.
 *
 * Certified bounds: faces_within(), upper_bound(), lower_bound(), below() and below_on_parts() read
 * doubles, with the rounding of every operation bounded (bound_error() in the .cpp). Each answers
 * only what is sure: a face they leave out, or a simplex they settle, is one that the exact test
 * would leave out or settle, so they change no result, only its cost (but see triangle_reaches() in
 * the .cpp for an exact test that throws).
 */
class InputComplex
{
public:
    /// simplices: each 1, 2, 3 or 4 indices into V.
    InputComplex(std::vector<Vector3r> V, const std::vector<std::vector<int64_t>>& simplices);
    /// 2D: (x, y) is read as (x, y, 0).
    InputComplex(
        const std::vector<Vector2r>& V,
        const std::vector<std::vector<int64_t>>& simplices);

    /// f(p)^2, exactly (lem:exact-edge: "f^2, a rational number" at a rational point).
    Rational sq_dist(const Vector3r& p) const;
    Rational sq_dist(const Vector2r& p) const { return sq_dist(lift(p)); }

    /// A face of I_0 with the data of its affine hull: origin o = its first vertex, directions
    /// e[i] = w_{i+1} - o, and the inverse of their Gram matrix. For a tetrahedron e holds the dual
    /// basis instead: the barycentric coordinate of x at w_{i+1} is e[i] . (x - o); Ginv is unused.
    struct Face
    {
        int n = 0; ///< 1, 2, 3 or 4 vertices
        std::array<int64_t, 4> v{{-1, -1, -1, -1}};
        Vector3r o;
        std::array<Vector3r, 3> e;
        std::array<std::array<Rational, 2>, 2> Ginv;
        std::array<double, 3> box_lo, box_hi; ///< rounded outward
    };
    const std::vector<Vector3r>& vertices() const { return m_V; }
    const std::vector<Face>& faces() const { return m_faces; }
    /// The faces within r of the convex hull of pts (1 to 3 points), and maybe others: a face left
    /// out is farther than r from it. nearest: of those, the ones at the least distance, and maybe
    /// others.
    std::vector<int> faces_within(const std::vector<Vector3r>& pts, double r, bool nearest = false)
        const;
    /// lower_bound(x) <= f(x) <= upper_bound(x).
    double upper_bound(const Vector3r& x) const;
    double lower_bound(const Vector3r& x) const;
    /// True only if f < c at every point of the convex hull of pts (1 to 3 points): the distance to
    /// one simplex of I_0, or to one of its points, is convex, so on the hull it is at most its
    /// largest value at pts, and for one of those nearest to the middle of the hull that value is
    /// below c. False decides nothing.
    bool below(const std::vector<Vector3r>& pts, double c) const;
    /// True only if f < c at every point of the triangle pts, by the bound of below() on parts of it,
    /// each with a simplex of its own: a part at whose vertices one simplex is closer than c is
    /// settled, another is halved into 4 at its edge midpoints, up to 16 times. The parts cover the
    /// triangle, so f < c on all of it once all are settled. False decides nothing.
    bool below_on_parts(const std::vector<Vector3r>& pts, double c) const;

    /**
     * The forbidden set W, the simplices that the tags forbid to O, with a level set of its own at
     * distance l: O is to cover the points with f_I <= delta and d_W >= l, f_I the distance to I_0
     * and d_W that to W. After add_forbidden(), the f of every function here is
     *     max(f_I, delta + g(l - d_W)),
     * so the cut rules bring the front to W's level set as to that of I_0, and stop it there. Why:
     * the front had no level set to reach beside W, only the gap cuts, which leave slits between O
     * and W (wall, r2_sphere_convex_c, r2_sphere_convex_d).
     *
     * A connected part of W that touches I_0 and holds no simplex of I_0 is one the tags allow O to
     * be in contact with, at I_0: its term is delta + g(min(l, f_I) - d_W), so the gap between O
     * and W is 0 at the contact and grows to l at distance l from I_0.
     *
     * g gives W's level set the tolerance l / 2: a point is on it, |g| <= tau, exactly where its
     * argument x has |x| <= l / 2. g(x) = x tau / (l / 2) there, and x -+ (l / 2 - tau) farther, so
     * a depth compared with max_tol stays a distance. Why: with tau > l the vertices on W itself
     * counted as on the level set (pocket, l = 0.02, tau = 0.03: 6 to 8 folds). g(x) = x where
     * l = 2 tau.
     *
     * In doubles, not exact: W's term is read from the exact d_W^2 and f_I^2 with square roots in
     * doubles, once per point, so two tests at one point agree; on an edge and on a triangle the
     * dip rule searches a point in doubles and can miss one that is less than tau / 10 past its
     * bound.
     */
    void add_forbidden(
        const std::vector<ForbiddenSimplex>& W,
        const std::function<Vector3r(size_t)>& pos,
        const std::function<bool(size_t)>& on_i, ///< whether a vertex is in I_0
        double l,
        const CutParams& p);
    bool has_forbidden() const { return m_w || m_w_touch; }
    /// Whether x is on a part of W that touches I_0: a contact, if x is also on I_0.
    bool on_touching_part(const Vector3r& x) const;
    /// f(x) in doubles.
    double value(const Vector3d& x) const;
    /// Where W's term is the largest at x, sets g to minus the direction in which it grows.
    void toward_forbidden(const Vector3d& x, Vector3d& g) const;
    /// f is lipschitz()-Lipschitz: 1 without W.
    double lipschitz() const;
    /// W's term is at least c at x only if d_W(x) <= reach_of_forbidden(c); nowhere if that is < 0.
    double reach_of_forbidden(double c) const;
    /// The cut between the two level sets: a simplex with all vertices on the level set, one on that of I alone
    /// and one on W's alone, is cut by the dip rule at its deepest point until that is within
    /// between_tol(): l, the shortest length a cut leaves (tau where l is shorter, max_tol where that
    /// is tighter). Why not tau: the vertices may be tau inside already, so an edge between two of
    /// them passes tau with nothing wrong at either (r2_sphere_convex_d: 7 rounds for 1 to 5 edges
    /// at 1.0 to 1.5 tau).
    Rational between_tol(const CutParams& p) const;
    bool between_sets(const std::vector<Vector3r>& v, const CutParams& p) const;
    /// The barycentric coordinates of a point of the triangle t where the two
    /// level sets cross, |f_I - delta| <= eps and |d_W - l| <= eps, in doubles; none if there is no
    /// crossing: the triangle is halved in both directions, and a part is dropped where one of the
    /// two, both 1-Lipschitz, cannot be zero on it.
    std::optional<std::array<double, 3>>
    crossing(const std::array<Vector3d, 3>& t, double delta, double eps) const;
    /// Whether x is within eps of both level sets, in doubles: |f_I - delta|, |d_W - l| <= eps.
    bool on_crossing(const Vector3d& x, double delta, double eps) const;
    /// W's term of f at x, in doubles; 0 without W.
    double forbidden_term(const Vector3d& x) const;

private:
    friend std::optional<Cut> root_from_contact(
        const InputComplex&,
        const Vector3r&,
        const Vector3r&,
        const Rational&,
        const CutParams&);
    friend std::optional<Rational>
    edge_reaches(const InputComplex&, const Vector3r&, const Vector3r&, const Rational&);
    /// The point of the complex nearest to x, up to rounding, W left out.
    Vector3d nearest(const Vector3d& x) const;
    /// Whether W's term is below c on the convex hull of the np points p; x is p[0], exact.
    bool clear_of_forbidden(const Vector3r& x, const Vector3d* p, int np, double c) const;
    double g(double s) const; ///< delta + g(x) for s = delta + x
    double g_inverse(double s) const;
    std::shared_ptr<const InputComplex> m_w; ///< the parts of W that do not touch I_0
    std::shared_ptr<const InputComplex> m_w_touch; ///< those that touch it
    double m_w_l = 0; ///< l
    double m_w_shift = 0; ///< delta + l
    double m_w_tau = 0; ///< tau, or 0 where l = 2 tau: g(x) = x
    struct Near;
    void build(const std::vector<std::vector<int64_t>>& simplices);
    std::vector<Vector3r> m_V;
    std::vector<Face> m_faces;
    std::shared_ptr<const Near> m_near; ///< the faces in doubles and the tree of their boxes
};

/// A cut of an edge (a, b): the rational point = a + t (b - a), 0 < t < 1.
struct Cut
{
    Rational t;
    Vector3r point;
};

/**
 * The cut rules on an edge (a, b), lem:exact-edge. f2a, f2b: f^2 at a and b (sq_dist). Each
 * returns nothing when the rule does not apply to the edge, and otherwise the point where it cuts,
 * a rational point of the open edge at which the rule's bound holds exactly. 2D edges are passed
 * lifted.
 *
 * Root: "an edge with an inside end and a beyond end is cut at a point r with |f(r) - delta| <=
 *   tau'". The point is found by halving the edge at rational points, keeping f < delta at one end
 *   and f > delta at the other, until a midpoint has |f - delta| <= tau'; f is 1-Lipschitz, so
 *   this ends once the part is shorter than 2 tau'.
 * Rise: "a simplex with no beyond vertex and a point with f >= delta + max_tol is cut at such a
 *   point." The largest value of f^2 on the edge is taken at an end, at a break point (where a
 *   face's active state changes, a rational t) or where two pieces q_phi, q_phi' are equal (a root
 *   a + b sqrt(D) of a polynomial of degree at most 2); each is tested by exact signs of numbers
 *   a + b sqrt(D) (edge_reaches()). The cut is at a rational such point with f >= c if there is
 *   one; otherwise at a rational point near an irrational one with f >= c, which the proof of
 *   lem:exact-edge shows exists, reached by halving an interval around that point.
 * Dip: "a simplex with no inside vertex and a point with f <= delta - max_tol is cut at such a
 *   point." min_e f^2 is rational and taken at a rational point (lem:exact-edge); the cut is there.
 *
 * Each checks its cut exactly before it returns and throws std::logic_error if the point fails
 * (a rule that applies always cuts: lem:exact-edge).
 */
bool root_applies(const Rational& f2a, const Rational& f2b, const CutParams& p);
/// True only if the rise (dip) rule does not apply to the edge, by a bound that reads f at the ends
/// alone; false decides nothing. rise_on_edge() and dip_on_edge() ask it first. With L = |b - a|:
///   rise: f is 1-Lipschitz, so f <= (f(a) + f(b) + L) / 2 on the edge; in doubles, each rounded
///     outward;
///   dip: f^2 - |x|^2 is the smallest over the points y of |I_0| of |x - y|^2 - |x|^2, affine in x,
///     so it is concave, and at a + t (b - a)
///       f^2 >= (1 - t) f(a)^2 + t f(b)^2 - t (1 - t) L^2,
///     whose smallest value over [0, 1] is rational: exact.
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
/// nearest: the root nearest to the inside end: no point of the piece from that
/// end to the cut has f >= delta + tau, decided exactly by edge_reaches(). Without it any root is
/// taken.
std::optional<Cut> root_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
    const CutParams& p,
    const bool nearest = false);
/// The root cut of an edge from a, a contact of I_0 with W that the tags allow, to b, beyond. a is
/// on both sets, where f = delta, so the root is searched from the first point of the edge that is
/// l from W on; if b is nearer than l to W, from the deepest point of the edge on. None if no such
/// point is inside, or the edge has no root from there on.
std::optional<Cut> root_from_contact(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2b,
    const CutParams& p);
/// The deepest point of an edge with both ends beyond, one of them for W,
/// where that is more than tau inside; none otherwise.
std::optional<Cut> forbidden_dip_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const CutParams& p);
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

/// max_e f >= bound on the edge (a, b), decided exactly (lem:exact-edge): the fraction t from a,
/// 0 <= t <= 1, of a rational point with f >= bound, or nothing if f < bound on the whole edge.
/// If the certified bound InputComplex::below() settles every part of the edge, halved a few times,
/// nothing else is read. The test reads the faces of I_0 within the bound of the edge alone: at a
/// point, f >= bound holds exactly when it holds for these. If f >= bound at a point of the edge,
/// it holds at an end or at a point that lem:exact-edge names for these faces: otherwise one q_phi
/// alone is the least one near a maximal interval with f >= bound and equals bound^2 at its ends,
/// and a convex q_phi that is smaller outside is then constant.
std::optional<Rational>
edge_reaches(const InputComplex& I, const Vector3r& a, const Vector3r& b, const Rational& bound);
/// The farthest point of an edge from I_0, up to eps: f(t), 0 <= t <= 1, in doubles, changes by at
/// most lip |t - t'|. Returns {f(t), t}. The part of the edge whose bound on f is the largest is
/// cut where the bounds from its two ends meet, until no bound is more than eps above the largest
/// f found: no sample count. It chooses where to cut; whether to cut stays exact. Why not the
/// exact maximum: it reads every face within the length of the edge, and one long edge near many
/// faces took minutes (t70565 of Thingi10K).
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

/// min f^2 over a simplex rho with 2 or 3 rational vertices (an edge or a triangle), rational,
/// and a rational point of rho where it is taken (lem:exact-edge, "The smallest value": the
/// smallest distance from rho to a face of I_0, a convex quadratic minimized over a product of
/// two simplices, solved on the face pair whose relative interior holds a minimizer).
std::pair<Rational, Vector3r> simplex_min_sq(
    const InputComplex& I,
    const std::vector<Vector3r>& rho);

/**
 * The rise rule on a triangle T = (a, b, c), d = 3 (Implementation; lem:exact-triangle): nothing if
 * the rule does not apply to T, else the point where it cuts. "The rise rule tests the edges of a
 * triangle T with no beyond vertex first. If f >= delta + max_tol at a point of an edge, the rule
 * applies to this edge, and T is not cut": the caller has tested the edges (rise_on_edge()) and
 * calls this only when the rule applies to none. "Otherwise the rule applies to T exactly when f >=
 * delta + max_tol at one of the finitely many points that lem:exact-triangle(a) names. ... If the
 * rule applies to T and to none of its edges, it cuts T at a rational point of the open triangle
 * with f >= delta + max_tol - tau', found from one of these points (lem:exact-triangle(b))."
 */
std::optional<Vector3r> rise_on_triangle(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Vector3r& c,
    const Rational& f2a,
    const Rational& f2b,
    const Rational& f2c,
    const CutParams& p);

/**
 * The dip rule on a triangle T (d = 3): "a simplex with no inside vertex and a point with f <=
 * delta - max_tol is cut at such a point". "A simplex is cut only when the same rule applies to
 * none of its faces": the caller has tested the edges (dip_on_edge()) and calls this only when the
 * rule applies to none. min_T f^2 is rational and taken at a rational point (simplex_min_sq),
 * which is then in the open triangle: the cut is there.
 */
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
 * lem:exact-triangle (a) and (b), for a triangle (a, b, c) with f < bound on its edges (the
 * caller has tested them), bound > 0. Returns nothing when f < bound on all of the triangle, and
 * otherwise a rational point of the open triangle with f >= bound - tau_p, checked exactly.
 *
 * The parts of T that the certified bound InputComplex::below() settles are dropped first. If f >=
 * bound somewhere on T, the proof of (a) names a point P of T with f(P) = bound on two curves of
 * faces of I_0 at distance bound from P; P lies in a part that is left, and the faces within the
 * bound of this part hold both. So (a) is read on each part that is left, with these faces alone.
 * If any is left, InputComplex::below_on_parts() is asked about T first; where it is true, nothing
 * is returned and (a) is not read.
 *
 * (a): the points are the common points of two curves C_rho = {q_rho = bound^2} on the plane of
 * T, for the faces rho of I_0 with q_rho not constant and smaller than bound^2 somewhere on the
 * plane, when the two curves have finitely many common points. In rational coordinates (X, Y) =
 * (x - k y, y), k the first of 0, 1, -1, 2, ... for which both have degree 2 in Y and no two real
 * common points have the same X, these are the real roots X of the resultant in Y (degree at most
 * 4), with Y a rational function of X. Every test at such a point (in the part; for each face, its
 * nearest point in the face; the squared distance against bound^2) is the sign of a polynomial
 * with rational coefficients at a real root, decided by the gcd with the squarefree resultant
 * (zero) or by halving the root's isolating interval until the polynomial has no root in it
 * (Sturm). (b): rational points that tend to the point of (a), by halving its isolating interval.
 */
std::optional<Vector3r> triangle_reaches(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Vector3r& c,
    const Rational& bound,
    const Rational& tau_p);

/**
 * The size of a d-simplex against the guard l (sec:termination): "Its size is 2d|sigma|/S, with S
 * the sum of the (d-1)-volumes of its facets, each the square root of a rational number; so
 * whether sigma is large, or smaller than l, is the exact sign of 2d|sigma| - l S". Returns that
 * sign: >= 0 large ("size at least l"), < 0 smaller than l. The sign is read in doubles first, with
 * the rounding of every operation bounded, and the exact form decides where that does not settle
 * it.
 */
int size_sign(const std::array<Vector2r, 3>& tri, const Rational& l);
int size_sign(const std::array<Vector3r, 4>& tet, const Rational& l);

/// The sign of r0 + sum_i r[i] sqrt(q[i]), q[i] >= 0 rational, decided as sec:termination states:
/// "written as beta + gamma sqrt(q), ... it has the sign of beta if gamma = 0 or the signs of beta
/// and gamma agree, that of gamma if beta = 0, and otherwise the sign of beta times that of
/// beta^2 - gamma^2 q, which lies in that field; each step removes one square root."
int sign_sum_sqrt(
    const Rational& r0,
    const std::vector<Rational>& r,
    const std::vector<Rational>& q);

/// |sigma| of a triangle (d = 2) or a tetrahedron (d = 3), rational, not signed.
Rational volume(const std::array<Vector2r, 3>& tri);
Rational volume(const std::array<Vector3r, 4>& tet);

/// Whether the homology over Z2 of a set of simplices is 0, relative to the simplices left out:
/// x[d], its d-simplices, each with the places in x[d - 1] of its facets that are in the set (not
/// sorted; reduced in place). The boundary matrices are reduced from the top dimension down; the
/// homology is 0 iff every simplex is then in a pair.
bool acyclic(std::array<std::vector<std::vector<size_t>>, 4>& x);

} // namespace wmtk::components::topological_offset::grow_exact
