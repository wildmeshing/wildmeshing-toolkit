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
 * The solvers search a finite candidate set: the normals' sum, every normal, the sum of every
 * pair, and, for every triple, both normals of the plane through its three normals. When the best
 * margin is positive, the closest point of the normals' convex hull to the origin lies on a
 * supporting plane spanned by at most three of them, and its direction is a normal, a pair's
 * bisector or such a plane normal: the set holds the maximum-margin direction. O(n^4) for n
 * normals at worst, but the margin bound prunes most candidates after a few normals, and the sum
 * alone settles an ordinary vertex.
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
