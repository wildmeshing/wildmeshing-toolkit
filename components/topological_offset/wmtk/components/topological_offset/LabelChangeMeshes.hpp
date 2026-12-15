#pragma once

// Views of the engine's meshes in the shape LabelChangeTest.hpp asks for (its MESH CONCEPT). A face
// or edge with no second cell is on the box.

#include <wmtk/TetMesh.h>
#include <wmtk/TriMesh.h>

#include <array>
#include <optional>
#include <vector>

namespace wmtk::components::topological_offset::label_change {

struct TetView
{
    const wmtk::TetMesh& m;

    std::array<size_t, 4> cell_vertices(size_t c) const { return m.oriented_tet_vids(c); }

    std::optional<size_t> cell_across(size_t c, const std::array<size_t, 3>& face) const
    {
        const auto [t, fid] = m.tuple_from_face(face);
        (void)fid;
        if (t.tid(m) != c) return t.tid(m);
        const std::optional<wmtk::TetMesh::Tuple> o = t.switch_tetrahedron(m);
        if (!o) return std::nullopt;
        return o->tid(m);
    }

    std::vector<size_t> cells_around_vertex(size_t v) const
    {
        return m.get_one_ring_tids_for_vertex(v);
    }

    std::vector<size_t> cells_around_edge(size_t a, size_t b) const
    {
        return m.get_incident_tids_for_edge(a, b);
    }
};

struct TriView
{
    const wmtk::TriMesh& m;

    std::array<size_t, 3> cell_vertices(size_t c) const { return m.oriented_tri_vids(c); }

    std::optional<size_t> cell_across(size_t c, const std::array<size_t, 2>& edge) const
    {
        const auto [t, eid] = m.tuple_from_edge(edge);
        (void)eid;
        if (t.fid(m) != c) return t.fid(m);
        const std::optional<wmtk::TriMesh::Tuple> o = t.switch_face(m);
        if (!o) return std::nullopt;
        return o->fid(m);
    }

    std::vector<size_t> cells_around_vertex(size_t v) const
    {
        return m.get_one_ring_fids_for_vertex(v);
    }
};

} // namespace wmtk::components::topological_offset::label_change
