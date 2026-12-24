#pragma once

#include <wmtk/Types.hpp>
#include <wmtk/utils/Rational.hpp>

#include <array>
#include <cstdint>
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
 * face phi of I_0 (a vertex, an edge or a triangle) let q_phi(x) be the squared distance from x to
 * the affine hull of phi, and call phi active at x when the point of that hull nearest to x lies
 * in phi. Then f(x)^2 = min of q_phi(x) over the faces of I_0 active at x (proof of
 * lem:exact-triangle, "Deciding": the nearest point of a simplex lies in the relative interior of
 * one of its faces and is then the nearest point of that face's hull; every active face gives a
 * point of |I_0|). Every function below reads f through this identity.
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
 * I_0 as loaded: rational vertices and its simplices of dimension 0, 1 and 2 (an isolated point,
 * a segment, a triangle). The complex is closed here: every face of every given simplex is a face
 * of I_0. A face whose affine hull has a lower dimension than the face (a zero-length edge, a
 * triangle with collinear corners) is dropped: its own faces cover the same points, so f does not
 * change.
 *
 * Certified filter: each face keeps a box rounded outward from its rational coordinates. For a
 * query on the convex hull H of some points, R is an upper bound of f on H (the largest distance
 * from H to one vertex of I_0, rounded up), and a face whose box is farther than R from the box of
 * H, rounded down, is left out. Such a face is farther than f from every point of H, so it is
 * never the nearest face there, and leaving it out changes no result.
 */
class InputComplex
{
public:
    /// simplices: each 1, 2 or 3 indices into V.
    InputComplex(std::vector<Vector3r> V, const std::vector<std::vector<int64_t>>& simplices);
    /// 2D: (x, y) is read as (x, y, 0).
    InputComplex(
        const std::vector<Vector2r>& V,
        const std::vector<std::vector<int64_t>>& simplices);

    /// f(p)^2, exactly (lem:exact-edge: "f^2, a rational number" at a rational point).
    Rational sq_dist(const Vector3r& p) const;
    Rational sq_dist(const Vector2r& p) const { return sq_dist(lift(p)); }

    /// A face of I_0 with the data of its affine hull: origin o = its first vertex, directions
    /// e[i] = w_{i+1} - o, and the inverse of their Gram matrix.
    struct Face
    {
        int n = 0; ///< 1, 2 or 3 vertices
        std::array<int64_t, 3> v{{-1, -1, -1}};
        Vector3r o;
        std::array<Vector3r, 2> e;
        std::array<std::array<Rational, 2>, 2> Ginv;
        std::array<double, 3> box_lo, box_hi;
    };
    const std::vector<Vector3r>& vertices() const { return m_V; }
    const std::vector<Face>& faces() const { return m_faces; }
    /// The faces that can be nearest at a point of the convex hull of pts (certified, above).
    std::vector<int> faces_near(const std::vector<Vector3r>& pts) const;

private:
    void build(const std::vector<std::vector<int64_t>>& simplices);
    std::vector<Vector3r> m_V;
    std::vector<std::array<double, 3>> m_Vlo, m_Vhi;
    std::vector<Face> m_faces;
};

} // namespace wmtk::components::topological_offset::grow_exact
