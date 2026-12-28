#include "ExtrusionDirection.hpp"

#include <Eigen/Geometry>
#include <Eigen/QR>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>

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

/**
 * The affine combination a of the corral's points (sum a = 1) nearest the origin, from the
 * differences to its first point; false when they are affinely dependent (numerically).
 */
bool affine_nearest(
    const std::vector<Eigen::Vector3d>& normals,
    const std::array<size_t, 4>& corral,
    const int k,
    std::array<double, 4>& a)
{
    if (k == 1) {
        a[0] = 1;
        return true;
    }
    using Differences = Eigen::Matrix<double, 3, Eigen::Dynamic, Eigen::ColMajor, 3, 3>;
    Differences D(3, k - 1);
    for (int i = 1; i < k; ++i) D.col(i - 1) = normals[corral[i]] - normals[corral[0]];
    const Eigen::ColPivHouseholderQR<Differences> qr(D);
    if (qr.rank() < k - 1) return false;
    const Eigen::Matrix<double, Eigen::Dynamic, 1, Eigen::ColMajor, 3, 1> b =
        qr.solve(-normals[corral[0]]);
    a[0] = 1 - b.sum();
    for (int i = 1; i < k; ++i) a[i] = b(i - 1);
    return true;
}

/**
 * The candidates of Wolfe's nearest-point algorithm: the normals' sum, then the direction of each
 * iterate x, a convex combination of at most four normals (the corral) whose norm decreases to
 * the distance from the origin to the hull. `accept(direction, margin)`, the margin over all the
 * normals, returns true to stop. O(n) per iteration: the pass that computes the margin also
 * finds the normal the next iteration brings in.
 */
template <typename Accept>
void for_each_wolfe_candidate(const std::vector<Eigen::Vector3d>& normals, const Accept& accept)
{
    // The margin of the direction of `x`, and the normal that attains it.
    const auto evaluate = [&](const Eigen::Vector3d& x,
                              Eigen::Vector3d& direction,
                              size_t& lowest) -> std::optional<double> {
        const double length = x.stableNorm();
        if (!(length > 0) || !std::isfinite(length)) return std::nullopt;
        direction = x / length;
        double margin = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < normals.size(); ++i) {
            const double m = normals[i].dot(direction);
            if (m < margin) {
                margin = m;
                lowest = i;
            }
        }
        return margin;
    };

    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const auto& n : normals) sum += n;
    Eigen::Vector3d direction;
    size_t lowest = 0;
    if (const auto m = evaluate(sum, direction, lowest); m && accept(direction, *m)) return;

    // Start at the normal most aligned with the sum: all have norm 1.
    size_t start = 0;
    double best_dot = -std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < normals.size(); ++i) {
        const double d = normals[i].dot(sum);
        if (d > best_dot) {
            best_dot = d;
            start = i;
        }
    }
    std::array<size_t, 4> corral{{start, 0, 0, 0}};
    std::array<double, 4> weight{{1, 0, 0, 0}};
    int k = 1;
    Eigen::Vector3d x = normals[start];
    double previous = std::numeric_limits<double>::infinity();
    const size_t max_iterations = 100 + 4 * normals.size();
    for (size_t it = 0; it < max_iterations; ++it) {
        const double length = x.stableNorm();
        // The norm decreases at every iteration; rounding that stops it ends the search.
        if (!(length < previous)) return;
        previous = length;
        const auto m = evaluate(x, direction, lowest);
        if (!m) return; // x is the origin: it is in the hull, and no direction is feasible
        if (accept(direction, *m)) return;
        // Optimal: every normal is on the far side of the plane through x normal to it, so x is
        // the nearest point and its margin the distance.
        if (*m >= length - 1e-15) return;
        if (k == 4 || std::find(corral.begin(), corral.begin() + k, lowest) != corral.begin() + k) {
            return; // rounding: the normal to add is one the corral has
        }
        corral[k] = lowest;
        weight[k] = 0;
        ++k;
        // Minor cycles: the corral's nearest affine point, or as far towards it as the weights
        // stay nonnegative, dropping the points whose weight reaches zero.
        for (int minor = 0; minor < 4; ++minor) {
            std::array<double, 4> a{};
            if (!affine_nearest(normals, corral, k, a)) return;
            if (std::all_of(a.begin(), a.begin() + k, [](double v) { return v > 0; })) {
                weight = a;
                break;
            }
            // The step to the first weight that reaches zero; some a[i] <= 0, so one does.
            double theta = std::numeric_limits<double>::infinity();
            int drop = -1;
            for (int i = 0; i < k; ++i) {
                if (a[i] > 0) continue;
                const double gap = weight[i] - a[i];
                const double t = gap > 0 ? weight[i] / gap : 0;
                if (t < theta) {
                    theta = t;
                    drop = i;
                }
            }
            theta = std::min(theta, 1.0);
            for (int i = 0; i < k; ++i) weight[i] = (1 - theta) * weight[i] + theta * a[i];
            weight[drop] = 0;
            int kept = 0;
            for (int i = 0; i < k; ++i) {
                if (weight[i] > 0) {
                    corral[kept] = corral[i];
                    weight[kept] = weight[i];
                    ++kept;
                }
            }
            k = kept;
            if (k == 0) return;
        }
        x = Eigen::Vector3d::Zero();
        for (int i = 0; i < k; ++i) x += weight[i] * normals[corral[i]];
    }
}

} // namespace

ExtrusionDirection max_margin_extrusion_direction_exhaustive(
    const std::vector<Eigen::Vector3d>& normals)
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

ExtrusionDirection max_margin_extrusion_direction(const std::vector<Eigen::Vector3d>& normals)
{
    if (normals.size() <= extrusion_direction_exhaustive_limit) {
        return max_margin_extrusion_direction_exhaustive(normals);
    }
    ExtrusionDirection best;
    for_each_wolfe_candidate(normals, [&](const Eigen::Vector3d& d, double margin) {
        if (margin > best.margin) {
            best.direction = d;
            best.margin = margin;
        }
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
    const auto accept = [&](const Eigen::Vector3d&, double margin) {
        if (!(margin > floor)) return false;
        found = true;
        return true;
    };
    if (normals.size() <= extrusion_direction_exhaustive_limit) {
        for_each_candidate(normals, [&] { return floor; }, accept);
    } else {
        // The same candidates max_margin_extrusion_direction() takes, up to the first that
        // reaches the bound: true exactly when its best does.
        for_each_wolfe_candidate(normals, accept);
    }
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
