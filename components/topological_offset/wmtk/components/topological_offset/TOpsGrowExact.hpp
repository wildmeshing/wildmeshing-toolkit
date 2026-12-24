#pragma once

#include <wmtk/Types.hpp>
#include <wmtk/utils/Rational.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

/**
 * The exact arithmetic of the topological offset (Growth), d = 2 and d = 3, as main.tex states
 * it. Every function here is a pure function of rational inputs; nothing reads the mesh.
 *
 * Implementation section: "The tests of the cut rules are decided exactly, with no tolerance. At a
 * vertex they compare f^2, a rational number, with the square of the rational bound when the
 * bound is positive; a bound that is not positive decides alone." The queue order "by the smallest
 * f first, compared exactly through f^2, ... then by the vertex index". Termination section:
 * whether a simplex is smaller than the guard l, and whether an operation raises Psi, "is decided
 * exactly".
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

/// The queue order (Implementation): "by the smallest f first, compared exactly through f^2,
/// ..., then by the vertex index". True when (f2a, a) comes before (f2b, b).
bool f_order_less(const Rational& f2a, int64_t a, const Rational& f2b, int64_t b);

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
 * Certified bounds: faces_within(), upper_bound(), lower_bound() and below() read doubles, with
 * the rounding of every operation bounded (bound_error() in the .cpp). Each answers only what is
 * sure: a face they leave out, or a simplex they settle, is one that the exact test would leave out
 * or settle, so they change no result, only its cost.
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
    /// out is farther than r from it.
    std::vector<int> faces_within(const std::vector<Vector3r>& pts, double r) const;
    /// lower_bound(x) <= f(x) <= upper_bound(x).
    double upper_bound(const Vector3r& x) const;
    double lower_bound(const Vector3r& x) const;
    /// True only if f < c at every point of the convex hull of pts (1 to 3 points): the distance to
    /// one simplex of I_0, or to one of its points, is convex, so on the hull it is at most its
    /// largest value at pts, and for one of those nearest to the middle of the hull that value is
    /// below c. False decides nothing.
    bool below(const std::vector<Vector3r>& pts, double c) const;

private:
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
 *   a + b sqrt(D) (edge_reaches()). This names t*: a rational such point with f >= c if there
 *   is one; otherwise a rational point near an irrational one with f >= c, which the proof of
 *   lem:exact-edge shows exists, reached by halving an interval around that point.
 * Dip: "a simplex with no inside vertex and a point with f <= delta - max_tol is cut at such a
 *   point." min_e f^2 is rational and taken at a rational point t* (lem:exact-edge).
 * Rise and dip cut at any point where the bound holds; of these, the first dyadic t = j / 2^k
 *   found by halving the edge towards t*, the bound tested exactly at each midpoint, and t* if no
 *   midpoint with fewer bits than t* passes (TOpsGrowExact.cpp, short_on_edge()).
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
std::optional<Cut> root_on_edge(
    const InputComplex& I,
    const Vector3r& a,
    const Vector3r& b,
    const Rational& f2a,
    const Rational& f2b,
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

/// min f^2 over a simplex rho with 2 or 3 rational vertices (an edge or a triangle), rational,
/// and a rational point of rho where it is taken (lem:exact-edge, "The smallest value": the
/// smallest distance from rho to a face of I_0, a convex quadratic minimized over a product of
/// two simplices, solved on the face pair whose relative interior holds a minimizer).
std::pair<Rational, Vector3r> simplex_min_sq(
    const InputComplex& I,
    const std::vector<Vector3r>& rho);

/// f > c at every point of a simplex rho with 2 or 3 rational vertices, decided exactly; c >= 0
/// rational. The faces of I_0 farther than c from rho (faces_within) are left out.
bool simplex_beyond(const InputComplex& I, const std::vector<Vector3r>& rho, const Rational& c);

/**
 * The rise rule on a triangle T = (a, b, c), d = 3 (Implementation; lem:exact-triangle): nothing if
 * the rule does not apply to T, else the point where it cuts. "The rise rule tests the edges of a
 * triangle T with no beyond vertex first. If f >= delta + max_tol at a point of an edge, the rule
 * applies to this edge, and T is not cut": the caller has tested the edges (rise_on_edge()) and
 * calls this only when the rule applies to none. "Otherwise the rule applies to T exactly when f >=
 * delta + max_tol at one of the finitely many points that lem:exact-triangle(a) names. ... If the
 * rule applies to T and to none of its edges, it cuts T at a rational point of the open triangle
 * with f >= delta + max_tol - tau', found from one of these points (lem:exact-triangle(b))."
 * The cut is at any point of the open triangle with f >= delta + max_tol - tau' (sec:offset): of
 * these, the first point with dyadic coordinates found by halving towards the point of
 * triangle_reaches(), the bound tested exactly (short_on_triangle()); that point if none passes.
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
 * which is then in the open triangle. The cut is at any point of the open triangle with f <=
 * delta - max_tol: of these, the first point with dyadic coordinates found by halving towards the
 * minimizer, the bound tested exactly (short_on_triangle()); the minimizer if none passes.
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

/**
 * The rule on Psi (sec:termination): "Let Delta V and Delta n be the changes of the total volume
 * and of the number of the d-simplices counted in Psi; then Psi is larger after than before exactly
 * when 2 Delta V - Delta n omega_d (l/2)^d > 0, with omega_d equal to 2, pi, 4 pi / 3 for d = 1, 2,
 * 3. If Delta n = 0 this is the sign of the rational number Delta V, and for d = 1 the number is
 * rational. For d = 2, 3 and Delta n != 0 it is not zero, as pi is irrational, so finitely many
 * digits of pi decide its sign." Returns that sign (> 0: the operation raises Psi).
 */
int psi_change_sign(int d, const Rational& dV, int64_t dn, const Rational& l);

/// Certified rational bounds lo < pi < hi from Machin's formula pi = 16 atan(1/5) - 4 atan(1/239),
/// each atan by its alternating series cut after n and after n + 1 terms (n even: lower, odd:
/// upper bound).
std::pair<Rational, Rational> pi_bounds(int n);

} // namespace wmtk::components::topological_offset::grow_exact
