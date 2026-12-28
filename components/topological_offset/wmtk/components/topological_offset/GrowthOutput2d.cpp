#include "Growth2d.hpp"

namespace wmtk::components::topological_offset {

// The mesh and O at the start and at the end (DEBUG_output): every simplex, as 3D's.
void Growth2d::write_frame(const std::string& path)
{
    const std::vector<Tuple> verts = m_mesh.get_vertices();
    std::vector<int> row(m_mesh.vert_capacity(), -1);
    Eigen::MatrixXd V(verts.size(), 2);
    Eigen::VectorXd f(verts.size());
    for (size_t i = 0; i < verts.size(); ++i) {
        const size_t v = verts[i].vid(m_mesh);
        row[v] = int(i);
        V.row(i) = P(v);
        f[i] = dist(v);
    }
    std::vector<FrameCell> cells;
    for (const size_t fid : all_fids()) {
        const auto t = m_mesh.oriented_tri_vids(fid);
        cells.push_back(
            {{row[t[0]], row[t[1]], row[t[2]]},
             m_mesh.m_face_extra[fid].label,
             !allowed_face(fid),
             m_mesh.tracked_feature_f(m_tfs, fid)});
    }
    for (const auto& [a, b] : all_edges())
        cells.push_back(
            {{row[a], row[b]},
             m_mesh.m_edge_extra[eid_of(a, b)].label,
             !allowed_edge(a, b),
             m_mesh.tracked_feature_e(m_tfs, a, b)});
    for (const Tuple& t : verts) {
        const size_t v = t.vid(m_mesh);
        cells.push_back(
            {{row[v]},
             m_mesh.m_vertex_extra[v].label,
             !allowed_vertex(v),
             m_mesh.tracked_feature_v(m_tfs, v)});
    }
    write_growth_frame(path, V, f, cells);
}

// The tracked features of the input, each with its simplex counts and permission (the
// number is the "feature" cell value of the frames).
std::vector<std::array<size_t, 4>> Growth2d::feature_counts()
{
    std::vector<std::array<size_t, 4>> c;
    const auto add = [&](const int id, const int d) {
        if (c.size() <= size_t(id)) c.resize(size_t(id) + 1, {{0, 0, 0, 0}});
        ++c[size_t(id)][size_t(d)];
    };
    for (const size_t fid : all_fids()) add(m_mesh.tracked_feature_f(m_tfs, fid), 2);
    for (const auto& [a, b] : all_edges()) add(m_mesh.tracked_feature_e(m_tfs, a, b), 1);
    for (const Tuple& t : m_mesh.get_vertices())
        add(m_mesh.tracked_feature_v(m_tfs, t.vid(m_mesh)), 0);
    c.resize(m_tfs.names.size(), {{0, 0, 0, 0}});
    return c;
}


} // namespace wmtk::components::topological_offset
