#include "ExtrusionDirection.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>

namespace wmtk::utils {

namespace {

/**
 * The candidate enumeration both solvers share. `accept(direction, margin)` is called with every
 * candidate that beats `floor()`, the margin it must exceed; it returns true to stop.
 */
template <typename Floor, typename Accept>
void for_each_candidate(
    const std::vector<Eigen::Vector3d>& normals,
    const Floor& floor,
    const Accept& accept)
{
    // The margin of `candidate`, if it beats the floor: the loop over the normals stops as soon
    // as one of them pulls it down to the floor.
    const auto consider = [&](const Eigen::Vector3d& candidate) {
        const double length = candidate.stableNorm();
        if (!(length > 0) || !std::isfinite(length)) return false;
        const Eigen::Vector3d direction = candidate / length;
        const double f = floor();
        double margin = std::numeric_limits<double>::infinity();
        for (const auto& n : normals) {
            margin = std::min(margin, n.dot(direction));
            if (!(margin > f)) return false;
        }
        return accept(direction, margin);
    };

    // The sum: on an ordinary vertex, the answer, or close to it.
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const auto& n : normals) sum += n;
    if (consider(sum)) return;
    for (size_t i = 0; i < normals.size(); ++i) {
        const auto& a = normals[i];
        if (consider(a)) return;
        for (size_t j = i + 1; j < normals.size(); ++j) {
            const auto& b = normals[j];
            if (consider(a + b)) return;
            for (size_t k = j + 1; k < normals.size(); ++k) {
                const Eigen::Vector3d axis = (b - a).cross(normals[k] - a);
                if (consider(axis) || consider(-axis)) return;
            }
        }
    }
}

} // namespace

ExtrusionDirection max_margin_extrusion_direction(const std::vector<Eigen::Vector3d>& normals)
{
    ExtrusionDirection best;
    for_each_candidate(
        normals,
        [&] { return best.margin; },
        [&](const Eigen::Vector3d& d, double margin) {
            best.direction = d;
            best.margin = margin;
            return false;
        });
    return best;
}

bool has_extrusion_direction(const std::vector<Eigen::Vector3d>& normals, const double bound)
{
    if (normals.empty()) return true;
    bool found = false;
    // The floor is just below the bound: a candidate whose margin reaches it is accepted.
    const double floor = std::nextafter(bound, -std::numeric_limits<double>::infinity());
    for_each_candidate(
        normals,
        [&] { return floor; },
        [&](const Eigen::Vector3d&, double) {
            found = true;
            return true;
        });
    return found;
}

std::optional<Eigen::Vector3d>
triangle_unit_normal(const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Eigen::Vector3d& c)
{
    const Eigen::Vector3d n = (b - a).cross(c - a);
    const double length = n.stableNorm();
    if (!(length > 0) || !std::isfinite(length)) return std::nullopt;
    return Eigen::Vector3d(n / length);
}

double extrusion_direction_bound(const double epsilon)
{
    return epsilon * (1 - 8 * std::numeric_limits<double>::epsilon());
}

} // namespace wmtk::utils
