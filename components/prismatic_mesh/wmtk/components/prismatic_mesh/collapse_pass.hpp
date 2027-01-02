#pragma once

#include <cstddef>
#include <set>

namespace wmtk::components::prismatic_mesh {
struct PrismaticMeshInput;

namespace detail {
// Vertex IDs and surviving tet rows stay stable during a pass. Use live one-rings
// for traversal until finish() removes the holes and compacts offset_vertices.
struct CollapsePass
{
    std::set<size_t> removed_vertices;
    std::set<size_t> affected_vertices; // both pre-collapse stars, including background

    void finish(PrismaticMeshInput& input);
};

bool collapse_in_pass(
    PrismaticMeshInput& input,
    size_t removed,
    size_t survivor,
    double min_tet_volume,
    CollapsePass& pass);
} // namespace detail
} // namespace wmtk::components::prismatic_mesh
