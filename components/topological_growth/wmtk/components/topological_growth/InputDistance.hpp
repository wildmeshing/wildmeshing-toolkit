#pragma once

#include <wmtk/envelope/Envelope.hpp>

#include <array>
#include <vector>

namespace wmtk::components::topological_growth {

/// The distance to the input of one offset, in doubles; a point is a segment with equal ends.
class InputDistance
{
public:
    void add_triangle(const Vector3d& a, const Vector3d& b, const Vector3d& c)
    {
        m_triangles.push_back({{a, b, c}});
    }
    void add_segment(const Vector3d& a, const Vector3d& b) { m_segments.push_back({{a, b}}); }
    void build();
    /// Infinity without simplices. Not Envelope::primitive_distance(): it can differ in the last
    /// digits, and the cut points, so the mesh, depend on them.
    double operator()(const Vector3d& x) const;
    /// If a simplex is nearer to x than d, sets d and grad to it. Of equally near ones: a triangle
    /// before a segment, then the first added.
    void nearer(const Vector3d& x, double& d, Vector3d& grad) const;

private:
    std::vector<std::array<Vector3d, 3>> m_triangles;
    std::vector<std::array<Vector3d, 2>> m_segments;
    Envelope m_triangle_tree{/*exact=*/true}, m_segment_tree{/*exact=*/true};
    double m_pad = 0; ///< added to a box asked of the trees, against rounding
};

double distance_to_inputs(const std::vector<InputDistance>& inputs, const Vector3d& x);
/// The gradient at x of the distance to the nearest simplex of the inputs.
Vector3d gradient_to_inputs(const std::vector<InputDistance>& inputs, const Vector3d& x);

} // namespace wmtk::components::topological_growth
