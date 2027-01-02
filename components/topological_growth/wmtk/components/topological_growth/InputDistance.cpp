#include "InputDistance.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace wmtk::components::topological_growth {

namespace {

/// The distance from p to the segment (s[0], s[1]), a point where the two are equal.
double distance_to(const std::array<Vector3d, 2>& s, const Vector3d& p)
{
    const Vector3d d = s[1] - s[0];
    const double dd = d.dot(d);
    const double t = dd > 0. ? std::clamp((p - s[0]).dot(d) / dd, 0., 1.) : 0.;
    return (p - s[0] - t * d).norm();
}

/// The distance from p to the triangle s: to its sides, and to its plane where p projects into it.
double distance_to(const std::array<Vector3d, 3>& s, const Vector3d& p)
{
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 3; ++i) {
        const Vector3d& a = s[i];
        const Vector3d d = s[(i + 1) % 3] - a;
        const double t = std::clamp((p - a).dot(d) / d.dot(d), 0., 1.);
        best = std::min(best, (p - a - t * d).norm());
    }
    const Vector3d v0 = s[1] - s[0], v1 = s[2] - s[0], w = p - s[0];
    const double d00 = v0.dot(v0), d01 = v0.dot(v1), d11 = v1.dot(v1);
    const double d20 = w.dot(v0), d21 = w.dot(v1);
    const double den = d00 * d11 - d01 * d01;
    const double l1 = (d11 * d20 - d01 * d21) / den;
    const double l2 = (d00 * d21 - d01 * d20) / den;
    if (l1 >= 0 && l2 >= 0 && l1 + l2 <= 1) {
        const Vector3d n = v0.cross(v1);
        best = std::min(best, std::abs(w.dot(n)) / n.norm());
    }
    return best;
}

/// min(d, the distance from x to the simplices s of `tree`); pad covers the rounding.
template <size_t N>
double least_distance(
    const std::vector<std::array<Vector3d, N>>& s,
    const Envelope& tree,
    const double pad,
    const Vector3d& x,
    double d)
{
    if (s.empty()) return d;
    std::vector<int64_t> ids;
    Vector3d foot;
    tree.nearest_point(x, foot);
    const Vector3d p = Vector3d::Constant(pad);
    tree.primitives_in_box(Vector3d(foot - p), Vector3d(foot + p), ids);
    for (const int64_t i : ids) d = std::min(d, distance_to(s[size_t(i)], x));
    const Vector3d r = Vector3d::Constant(d + pad);
    tree.primitives_in_box(Vector3d(x - r), Vector3d(x + r), ids);
    for (const int64_t i : ids) d = std::min(d, distance_to(s[size_t(i)], x));
    return d;
}

} // namespace

void InputDistance::build()
{
    std::vector<Vector3d> corners, ends;
    std::vector<Eigen::Vector3i> triangles;
    std::vector<Eigen::Vector2i> segments;
    for (const std::array<Vector3d, 3>& t : m_triangles) {
        const int n = int(corners.size());
        corners.insert(corners.end(), t.begin(), t.end());
        triangles.emplace_back(n, n + 1, n + 2);
    }
    for (const std::array<Vector3d, 2>& s : m_segments) {
        const int n = int(ends.size());
        ends.insert(ends.end(), s.begin(), s.end());
        segments.emplace_back(n, n + 1);
    }
    if (!triangles.empty()) m_triangle_tree.init(corners, triangles, 0.);
    if (!segments.empty()) m_segment_tree.init(ends, segments, 0.);
    Eigen::AlignedBox3d box;
    for (const Vector3d& p : corners) box.extend(p);
    for (const Vector3d& p : ends) box.extend(p);
    m_pad = 1e-9 * std::max(box.diagonal().norm(), 1e-300);
}

double InputDistance::operator()(const Vector3d& x) const
{
    double d = std::numeric_limits<double>::infinity();
    d = least_distance(m_triangles, m_triangle_tree, m_pad, x, d);
    return least_distance(m_segments, m_segment_tree, m_pad, x, d);
}

void InputDistance::nearer(const Vector3d& x, double& d, Vector3d& grad) const
{
    std::vector<int64_t> ids;
    Vector3d foot, g;
    for (const Envelope* tree : {&m_triangle_tree, &m_segment_tree}) {
        if (tree == &m_triangle_tree ? m_triangles.empty() : m_segments.empty()) continue;
        const Vector3d r = Vector3d::Constant(std::sqrt(tree->nearest_point(x, foot)) + m_pad);
        tree->primitives_in_box(Vector3d(x - r), Vector3d(x + r), ids); // ascending
        for (const int64_t i : ids) {
            const double di = tree->primitive_distance(i, x, &g);
            if (di < d) d = di, grad = g;
        }
    }
}

double distance_to_inputs(const std::vector<InputDistance>& inputs, const Vector3d& x)
{
    double d = std::numeric_limits<double>::infinity();
    for (const InputDistance& input : inputs) d = std::min(d, input(x));
    return d;
}

Vector3d gradient_to_inputs(const std::vector<InputDistance>& inputs, const Vector3d& x)
{
    double d = std::numeric_limits<double>::infinity();
    Vector3d grad = Vector3d::Zero();
    for (const InputDistance& input : inputs) input.nearer(x, d, grad);
    return grad;
}

} // namespace wmtk::components::topological_growth
