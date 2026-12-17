#pragma once

#include "volume_complex.hpp"
#include "volume_dd.hpp"

#include <wmtk/utils/Rational.hpp>

#include <Eigen/Core>

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

/// The geometry of a volume map's local maps: patches embedded star-shaped, and the radial map
/// between two of them.
namespace wmtk::components::tracking::volume {

/// Why an operation's map could not be built, or could not take a point: what catches it fails
/// that alone -- the pair being built (another is tried), the operation, or the one point.
struct Fail : std::runtime_error
{
    using std::runtime_error::runtime_error;
};

/// Positions by vertex id (local ids, then virtual ones); a vertex a patch does not use may hold
/// anything.
using Positions = std::vector<Eigen::Vector3d>;
/// A point exactly, and positions exactly (the same layout as Positions).
using QPoint = std::array<wmtk::Rational, 3>;
using QPositions = std::vector<QPoint>;
/// x exactly. A value that is not a number -- what a map in doubles gives where what it solved
/// on is degenerate -- is a Fail, the point's or the pair's, not the Rational's error, which
/// would fail every point of the call.
wmtk::Rational to_q(double x);
QPoint to_q(const Eigen::Vector3d& x);
Eigen::Vector3d to_d(const QPoint& x);
/// P exactly; a position that is not a number (a vertex no patch uses) as the origin.
QPositions to_q(const Positions& P);
/// det(b - a, c - a, d - a), exactly.
wmtk::Rational qdet(const QPoint& a, const QPoint& b, const QPoint& c, const QPoint& d);
/// The point with barycentric coordinates w (any non-negative weights, not all zero; normalized
/// exactly) at the corners `c` of positions Q. Weights summing to zero, which give no point, are
/// a Fail.
QPoint q_combine_impl(const wmtk::Rational* w, const QPoint* const* c, size_t n);
template <size_t N>
QPoint q_combine(const std::array<wmtk::Rational, N>& w, const std::array<const QPoint*, N>& c)
{
    return q_combine_impl(w.data(), c.data(), N);
}
/// p's barycentric coordinates in the tet (a, b, c, d) exactly; nothing if the tet is flat.
std::optional<std::array<wmtk::Rational, 4>>
q_barycentric(const QPoint& p, const QPoint& a, const QPoint& b, const QPoint& c, const QPoint& d);
/// A tet's exact integer-scaled barycentric frame (no intermediate GCDs when built or evaluated).
struct QTetFrameImpl;
struct QTetFrame
{
    std::shared_ptr<const QTetFrameImpl> impl;
    bool flat = true;
};
QTetFrame q_frame(const QPoint& a, const QPoint& b, const QPoint& c, const QPoint& d);
/// p's barycentric coordinates in the frame's tet, exactly (lambda_0 one minus the others).
std::array<wmtk::Rational, 4> q_barycentric(const QTetFrame& f, const QPoint& p);
/// An exact affine map between two non-degenerate tets (c -> img), evaluated directly in shared-
/// denominator integers with at most 3 canonicalizations per point (0 for an identity tet).
struct QAffineTetImpl;
struct QAffineTet
{
    std::shared_ptr<const QAffineTetImpl> impl;
    bool flat = true;
    bool is_identity = false;
};
QAffineTet q_affine_tet(const std::array<QPoint, 4>& c, const std::array<QPoint, 4>& img);
QPoint q_affine_eval(const QAffineTet& m, const QPoint& p);

/// p's coordinates in tet t of positions P (its corners exactly there), in doubles, where they
/// are provably within 2^-51 of the exact ones for the point p is the rounding of (by at most
/// `delta` in each coordinate): 1 if provably in the closed tet (and `b` then those
/// coordinates), -1 if provably out of it, 0 if the doubles cannot tell or are not that close
/// (then exact arithmetic decides).
int filtered_barycentric(
    const Positions& P,
    const Tet& t,
    const Eigen::Vector3d& p,
    double delta,
    Eigen::Vector4d& b);

/// The sign of det(b - a, c - a, d - a), exactly.
int orient(
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d);

/// Whether p is in the closed tet (a, b, c, d), exactly.
bool inside(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d);
/// p's barycentric coordinates in the tet (a, b, c, d), by a backward stable solve: in a tet
/// that is nearly flat they put p back where it is, to rounding, which an inverse of the edge
/// matrix computed once does not.
Eigen::Vector4d barycentric(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d);
/// barycentric(), exactly (rational volume ratios), rounded once: for a nearly flat tet, whose
/// coordinates in doubles are only right as a whole. -inf for a point that is not a number.
Eigen::Vector4d exact_barycentric(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d);
/// The planes of the tet's four faces p is outside of, exactly, each with p's distance to it:
/// the face opposite corner k for bit k of `faces`; all four for a flat tet.
struct Outside
{
    int faces = 0;
    double distance = 0; // the largest
};
Outside outside_of(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c,
    const Eigen::Vector3d& d);
/// The tet of `T` (positions X) holding p, among those `accept` takes: one that holds it
/// exactly; else, of those p is outside of by a rounding (its distance to each face plane it is
/// outside of below 1e-9 of the tet's size), the one whose smallest exact barycentric
/// coordinate is largest; nothing if p is farther out of them all. With p's coordinates in it,
/// clamped to it, and that smallest coordinate before clamping (0 if held exactly); nothing for
/// a point that is not a number. Coordinates that doubles get wrong -- outside the tet for a
/// point in it, as in a nearly flat tet -- are computed exactly.
struct Location
{
    size_t tet;
    Eigen::Vector4d b;
    double min_coordinate;
};
template <typename Accept>
std::optional<Location>
locate_in(const Tets& T, const Positions& X, const Eigen::Vector3d& p, const Accept& accept)
{
    if (!p.allFinite()) return std::nullopt;
    std::vector<size_t> within_rounding;
    for (size_t k = 0; k < T.size(); ++k) {
        if (!accept(k)) continue;
        const auto& t = T[k];
        // only a tet whose box (grown by a rounding) holds p can hold it or be a rounding off
        Eigen::Vector3d lo = X[t[0]], hi = lo;
        for (int c = 1; c < 4; ++c) {
            lo = lo.cwiseMin(X[t[c]]);
            hi = hi.cwiseMax(X[t[c]]);
        }
        const double size = (hi - lo).norm(), eps = 1e-9 * size;
        if (((p.array() < lo.array() - eps) || (p.array() > hi.array() + eps)).any()) continue;
        const Outside o = outside_of(p, X[t[0]], X[t[1]], X[t[2]], X[t[3]]);
        if (o.faces == 0) {
            Eigen::Vector4d b = barycentric(p, X[t[0]], X[t[1]], X[t[2]], X[t[3]]);
            if (!(b.minCoeff() >= -1e-9 && b.maxCoeff() <= 1 + 1e-9)) {
                b = exact_barycentric(p, X[t[0]], X[t[1]], X[t[2]], X[t[3]]);
            }
            b = b.cwiseMax(0.);
            return Location{k, b / b.sum(), 0.};
        }
        if (o.distance <= eps) within_rounding.push_back(k);
    }
    std::optional<Location> out;
    if (!within_rounding.empty()) {
        for (const size_t k : within_rounding) {
            const auto& t = T[k];
            const Eigen::Vector4d b = exact_barycentric(p, X[t[0]], X[t[1]], X[t[2]], X[t[3]]);
            if (!out || b.minCoeff() > out->min_coordinate) out = Location{k, b, b.minCoeff()};
        }
    }
    if (out) {
        out->b = out->b.cwiseMax(0.);
        out->b /= out->b.sum();
    }
    return out;
}

/// Where p (known to within its bounds) is with respect to the tet c: 1 if provably strictly
/// inside (and then its coordinates in `l`, if given), -1 if provably outside (strictly out of a
/// face's plane), 0 if the bounds cannot tell (or the tet is flat to them).
int dd_where(
    const bounded::Point& p,
    const std::array<bounded::Point, 4>& c,
    std::array<bounded::Bounded, 4>* l = nullptr);
/// For p the bounds may put on the tet c's boundary: -1 if p is provably outside; 1 if it may be
/// in the tet, with its coordinates there by the tet's formula in `l` -- within their bounds for
/// every point p stands for, in the tet or not -- and in `undecided` bit k for each face (the one
/// opposite c[k]) whose side the bounds cannot tell; 0 if the tet is flat to the bounds or a
/// coordinate cannot be bounded.
int dd_may_hold(
    const bounded::Point& p,
    const std::array<bounded::Point, 4>& c,
    std::array<bounded::Bounded, 4>& l,
    int& undecided);

/**
 * @brief Tets embedded with every one the same way round, and a centre that sees every
 * boundary face from inside: a ray from it leaves the patch through one face, once.
 */
class StarPatch
{
public:
    /// Nothing if a tet is flat, or the tets are not all the same way round (exactly: at Q where
    /// given, the exact positions P rounds, else at P). With Q, every predicate of the patch is
    /// decided at Q, and its centre may be a point no double is.
    static std::optional<StarPatch>
    make(const Tets& T, const Positions& P, const QPositions* Q = nullptr);

    const Tets& tets() const { return m_T; }
    const Positions& positions() const { return m_P; }
    /// Whether the patch holds exact positions (make() was given Q).
    bool has_exact() const { return !m_Q.empty(); }
    /// Vertex v's position exactly: Q's where given, else P's double.
    QPoint exact(Vid v) const { return has_exact() ? m_Q[v] : to_q(m_P[v]); }
    /// Whether some vertex of the patch is not at its double (Q differs from P).
    bool off_doubles() const { return m_off_doubles; }
    /// The boundary faces, sorted, and the same faces oriented outwards.
    const std::vector<Tri>& faces() const { return m_F; }
    /// The diameter of the patch's bounding box.
    double scale() const { return m_scale; }
    /// Whether every vertex is the apex of a cone: shared by every tet and on the boundary.
    std::optional<Vid> boundary_apex() const;
    /// The vertex every tet shares, inside the patch (the star of a vertex).
    std::optional<Vid> interior_apex() const;

    /// Whether `s` is strictly inside every boundary face's plane, exactly.
    bool sees_all(const Eigen::Vector3d& s) const;
    bool sees_all(const QPoint& s) const;
    /// Sets the centre; false (and nothing set) if it does not see every face.
    bool set_centre(const Eigen::Vector3d& s);
    bool set_centre(const QPoint& s);
    /// The centre, rounded, and exactly.
    const Eigen::Vector3d& centre() const { return m_s; }
    const QPoint& exact_centre() const { return m_sq; }
    /// Whether the centre is a double (centre() is it exactly).
    bool centre_is_double() const { return m_centre_double; }
    /// The centre's distance to the nearest face plane, over scale().
    double margin() const;
    /// The smallest volume, over the cube of its longest edge, of the patch's tets and of the
    /// cones from the centre over its faces, in doubles at P and centre(); 0 if one is not
    /// positive there. How well the patch's predicates and coordinates are conditioned in
    /// doubles.
    double conditioning() const;

    /// Where the ray from the centre through x leaves: the face (an index into faces()), the
    /// exit point's barycentric coordinates in its sorted corners, and |x - s| / |q - s|.
    struct Exit
    {
        size_t face;
        Eigen::Vector3d w;
        double t;
    };
    /// `min` is the smallest of the exit point's coordinates before they are made non-negative:
    /// negative where doubles could not place the exit on a face.
    Exit exit(const Eigen::Vector3d& x, double* min = nullptr) const;
    /// The same exactly, for x in the patch: the face whose cone from the centre holds x, the
    /// exit point's coordinates in its sorted corners and |x - s| / |q - s|, all exact.
    struct ExactExit
    {
        size_t face;
        std::array<wmtk::Rational, 3> w;
        wmtk::Rational t;
    };
    ExactExit exit(const QPoint& x) const;
    /// The tet holding y (the one whose smallest barycentric coordinate is largest) and the
    /// coordinates, in the order of tets()[tet], clamped to the tet. `exact` (if given) tells
    /// whether y is in it exactly (with coordinates computed exactly where doubles get them
    /// wrong), else only within a rounding.
    struct Located
    {
        size_t tet;
        Eigen::Vector4d b;
    };
    Located locate(const Eigen::Vector3d& y, bool* exact = nullptr) const;
    /// The tet holding y exactly and its coordinates, exact and rounded once; `hint` is a tet
    /// to try first. Nothing if y is in none (it is out of the patch).
    std::optional<Located> locate(const QPoint& y, std::optional<size_t> hint = std::nullopt) const;
    /// The same, the coordinates exact.
    std::optional<std::pair<size_t, std::array<wmtk::Rational, 4>>> locate_exact(
        const QPoint& y,
        std::optional<size_t> hint = std::nullopt) const;
    /// The index in tets() of a tet given by its vertices, any order.
    std::optional<size_t> index_of(const Tet& t) const;

    // ---- in double-doubles, with proven error bounds: each answers only where its bounds
    // decide every sign, and says no (false) otherwise, for the caller to compute exactly.

    /// Vertex v's exact position as double-doubles (exactly its double where it is at it).
    bounded::Point dd_exact(Vid v) const;
    /// Whether vertex v is exactly where it is in `o`, and whether the centres are the same
    /// point: on the doubles where both are at them, else exactly.
    bool same_position(Vid v, const StarPatch& o) const;
    bool same_centre(const StarPatch& o) const;
    /// The exact centre as double-doubles.
    const bounded::Point& dd_centre() const { return m_sdd; }
    /// exit(QPoint) for x known to within its bounds: every face whose cone from the centre may
    /// hold x (no coordinate provably of the other sign), with x's exit coordinates in its
    /// sorted corners and t, by that face's formula. One where the bounds tell the cone; more
    /// where x may be on a boundary between cones, as the vertices map_pieces makes there are.
    /// Empty where a face's formula cannot be bounded (then map x exactly).
    struct DDExit
    {
        size_t face;
        std::array<bounded::Bounded, 3> w;
        bounded::Bounded t;
        /// whether the cone provably holds x strictly inside (then it is the only one)
        bool strict = false;
    };
    /// With strict_only, only a face whose cone provably holds x strictly inside (else none).
    std::vector<DDExit> exit_dd(const bounded::Point& x, bool strict_only = false) const;
    /// locate_exact() for y known to within its bounds: the tet holding y strictly inside,
    /// provably, and y's coordinates there.
    std::optional<std::pair<size_t, std::array<bounded::Bounded, 4>>> locate_dd(
        const bounded::Point& y) const;
    /// locate_dd() for y the bounds may put on a face between tets: the tet holding y strictly
    /// inside, as locate_dd() finds it, if there is one; else every tet that may hold y, each
    /// with y's coordinates by its own formula. Empty where one of their formulas cannot be
    /// bounded (or no tet may hold y).
    std::vector<std::pair<size_t, std::array<bounded::Bounded, 4>>> locate_dd_all(
        const bounded::Point& y) const;
    /// About the memory it holds, in bytes.
    size_t bytes() const;

    /// The outward normal and a corner of each face (the plane is n.(x - a) = 0).
    std::vector<Eigen::Vector3d> normals, corners;

    /// The oriented boundary faces (outward): faces()[k] with its corners in that order.
    const std::vector<Tri>& oriented_faces() const { return m_Fo; }

private:
    /// Whether tet k may hold a point in [lo, hi]: the box meets the tet's exact box, padded
    /// outwards against rounding.
    bool box_meets(size_t k, const Eigen::Vector3d& lo, const Eigen::Vector3d& hi) const;

    Tets m_T;
    Positions m_P;
    QPositions m_Q;
    bool m_off_doubles = false;
    /// Per vertex, how far its exact position is from its double at most, per coordinate (0 at
    /// its double; empty without exact positions).
    std::vector<double> m_off;
    /// Cached double-double exact positions for patches with vertices off doubles (empty otherwise).
    std::vector<bounded::Point> m_Pdd;
    std::vector<Tri> m_F, m_Fo;
    std::vector<std::pair<Tet, uint32_t>> m_index; // by sorted vertices, sorted
    double m_scale = 0;
    Eigen::Vector3d m_s = Eigen::Vector3d::Zero();
    QPoint m_sq;
    bounded::Point m_sdd;
    bool m_centre_double = true;
};

/**
 * @brief max t subject to N_i . x + t <= b_i, |x - x0|_inf <= L and t <= t_max, by a dense
 * simplex: the largest ball (in the normals' metric) around a point of the polytope. `x0` need
 * not be inside: the start is t at its most negative. Returns (x, t), nothing if the solver
 * fails.
 */
std::optional<std::pair<Eigen::Vector3d, double>> chebyshev(
    const std::vector<Eigen::Vector3d>& N,
    const std::vector<double>& b,
    const Eigen::Vector3d& x0,
    double L,
    double t_max);

/// A centre every patch sees all its faces from, as far from the face planes as can be (the
/// farther, the better conditioned the radial map); checked exactly. Nothing if none.
std::optional<Eigen::Vector3d> kernel(const std::vector<const StarPatch*>& patches);
/// For a cone from a boundary apex c whose faces at c share an inward direction d: c + eps d,
/// eps halved from the patch size until the centre sees every face. Nothing otherwise.
std::optional<Eigen::Vector3d> apex_centre(const StarPatch& S);
/// A centre for S: kernel(), else apex_centre(), else an interior apex that sees every face.
/// `thin` tells whether the kernel was too thin for the LP.
std::optional<Eigen::Vector3d> centre_of(const StarPatch& S, bool* thin = nullptr);
/// Sets S's centre: centre_of()'s; else, for a patch with exact positions, a point no double
/// may be -- the interior apex exactly, or c + eps d off a boundary apex c in exact arithmetic,
/// eps halved down to 2^-200 of the patch. False if none.
bool place_centre(StarPatch& S, bool* thin = nullptr);
/// Sets one centre for both patches, so the radial map between them is the identity on the
/// cones over the faces they share: kernel() of both; else, exactly, either one's centre if
/// the other sees every face from it, or a vertex of both -- an apex of either, or one of
/// `vertices` (an operation's) -- (exactly, then off it as
/// place_centre() does, along a direction every face at it of both patches faces away from).
/// The survivor of a collapse sees every face of both stars, so a collapse always has one.
/// False (both centres as they were) if none.
bool common_centre(StarPatch& a, StarPatch& b, const std::vector<Vid>& vertices = {});

/**
 * @brief A fallback embedding of a cone from a boundary apex c: every vertex keeps its distance
 * from c, and its direction from c is laid out again, on the sphere, so the cone is
 * star-shaped about a point next to c. The directions live in the gnomonic plane of a direction
 * d; the link's triangles rest in the shapes of their real spherical triangles (near-degenerate
 * ones opened to a height of `fat` of their longest edge), the outline is kept star-shaped about
 * the origin by a scaffold of fan triangles (SLIM). Then the directions and radii are polished
 * by L-BFGS on the symmetric Dirichlet energy of the tets themselves. Nothing if T is not a
 * cone with a disk for a link.
 */
std::optional<Positions> spherical(const Tets& T, const Positions& P, double fat = 0.05);
/// A cone from a boundary apex: the disk of its faces away from the apex laid out by Tutte on
/// a circle and lifted into a convex bowl (Maxwell-Cremona), the apex above it. Scaled to the
/// size of P's patch.
std::optional<Positions> bowl(const Tets& T, const Positions& P);
/// A convex realization of a ball whose boundary holds every vertex but at most the one apex:
/// Tutte on the boundary sphere, Maxwell-Cremona lift, the apex at the centroid.
std::optional<Positions> convex(const Tets& T, const Positions& P);

} // namespace wmtk::components::tracking::volume
