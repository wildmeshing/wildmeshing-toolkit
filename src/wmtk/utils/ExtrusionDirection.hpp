#pragma once

#include <Eigen/Core>

#include <limits>
#include <optional>
#include <vector>

namespace wmtk::utils {

/**
 * @brief Extrusion directions of an oriented triangle surface, as in section 3.3 of "Bijective
 * Projection in a Shell" (Jiang et al. 2020).
 *
 * A vertex has a feasible extrusion direction when some unit vector d has d . n >= epsilon for the
 * unit normal n of every face around it. The best such d maximizes the margin, min_n d . n; the
 * paper's minimum-norm QP solution is d / margin.
 *
 * When the best margin is positive it is the distance from the origin to the normals' convex
 * hull, and the best direction points to the hull's nearest point. Two solvers find it:
 *
 * - Up to extrusion_direction_exhaustive_limit normals (every ordinary vertex), a finite candidate
 *   set: the normals' sum, every normal, the sum of every pair, and, for every triple, both normals
 *   of the plane through its three normals. The nearest point lies on a face of the hull spanned by
 *   at most three normals, so its direction is a normal, a pair's bisector or such a plane normal:
 *   the set holds the maximum-margin direction. O(n^4) at worst, though the margin bound prunes
 *   most candidates and the sum alone settles an ordinary vertex.
 * - Above it (a vertex of high valence, which a bad input can make), Wolfe's nearest-point
 *   algorithm ("Finding the nearest point in a polytope", 1976): the normals' sum, then the
 *   direction of each iterate, a point of the hull that moves towards the nearest one. Each
 *   iteration is O(n); it stops at the nearest point (up to 1e-15 in the margin). Where the
 *   origin is in the hull -- no feasible direction -- the best margin among those candidates.
 *
 * Both report every candidate's margin from all the normals, so a feasible answer is certified:
 * has_extrusion_direction() is true exactly when max_margin_extrusion_direction() reaches the
 * bound.
 */
struct ExtrusionDirection
{
    /// The unit direction of largest margin found; zero when no candidate has a length (no
    /// normals, or only opposite pairs).
    Eigen::Vector3d direction = Eigen::Vector3d::Zero();
    /// min over the normals of direction . n; -infinity with a zero direction.
    double margin = -std::numeric_limits<double>::infinity();
};

/**
 * @brief The maximum-margin direction for `normals`, unit vectors.
 *
 * Exact (up to rounding) whenever the best margin is positive. Otherwise -- no direction is on
 * the positive side of every face -- the best candidate, which need not be the best unit vector.
 */
ExtrusionDirection max_margin_extrusion_direction(const std::vector<Eigen::Vector3d>& normals);

/**
 * @brief Whether some unit d has d . n >= `bound` for every n in `normals`, unit vectors; stops
 * at the first candidate that does. True for no normals.
 */
bool has_extrusion_direction(const std::vector<Eigen::Vector3d>& normals, double bound);

/// Up to this many normals the exhaustive candidate set is searched, above it Wolfe's algorithm.
inline constexpr size_t extrusion_direction_exhaustive_limit = 20;

/// The exhaustive candidate search whatever the number of normals: the reference the tests hold
/// Wolfe's algorithm to. O(n^4).
ExtrusionDirection max_margin_extrusion_direction_exhaustive(
    const std::vector<Eigen::Vector3d>& normals);

/**
 * @brief The unit normal of the triangle (a, b, c), by the right-hand rule, or none when its
 * area vector (b - a) x (c - a), computed in doubles, is zero or not finite: a degenerate face.
 */
std::optional<Eigen::Vector3d>
triangle_unit_normal(const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Eigen::Vector3d& c);

/**
 * @brief The feasibility bound for `epsilon`: epsilon less 8 ulps, so a direction whose margin
 * is epsilon up to rounding passes.
 */
double extrusion_direction_bound(double epsilon);

} // namespace wmtk::utils
