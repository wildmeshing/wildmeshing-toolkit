#include "Growth3d.hpp"

namespace wmtk::components::topological_offset {

// The mesh and O at the start and at the end (DEBUG_output): every tet, and the faces, edges and
// vertices that are forbidden or of O on no tet of O. The exact positions rounded, f at them.
void Growth3d::write_frame(const std::string& path)
{
    const std::vector<Tuple> verts = m_mesh.get_vertices();
    std::vector<int> row(m_mesh.vert_capacity(), -1);
    Eigen::MatrixXd V(verts.size(), 3);
    Eigen::VectorXd f(verts.size());
    for (size_t i = 0; i < verts.size(); ++i) {
        const size_t v = verts[i].vid(m_mesh);
        row[v] = int(i);
        V.row(i) = P(v);
        f[i] = dist(v);
    }
    std::vector<FrameCell> cells;
    for (const size_t t : all_tids()) {
        const T4 q = m_mesh.oriented_tet_vids(t);
        cells.push_back(
            {{row[q[0]], row[q[1]], row[q[2]], row[q[3]]},
             label_t(t),
             !allowed_tet(t),
             m_mesh.tracked_feature_t(m_tfs, t)});
    }
    const auto add = [&](const std::vector<int>& vs,
                         const int label,
                         const bool allowed,
                         const int feature,
                         const std::vector<size_t>& tets) {
        const bool on_tet_of_O =
            std::any_of(tets.begin(), tets.end(), [&](const size_t t) { return inO_t(t); });
        if (label != 0 ? !on_tet_of_O : !allowed) cells.push_back({vs, label, !allowed, feature});
    };
    for (const F3& g : all_faces())
        add({row[g[0]], row[g[1]], row[g[2]]},
            label_f(g),
            allowed_face(g),
            m_mesh.tracked_feature_f(m_tfs, g),
            tids_at_face(g));
    for (const E2& e : all_edges())
        add({row[e[0]], row[e[1]]},
            label_e(e),
            allowed_edge(e[0], e[1]),
            m_mesh.tracked_feature_e(m_tfs, e[0], e[1]),
            tids_at_edge(e[0], e[1]));
    for (const Tuple& t : verts) {
        const size_t v = t.vid(m_mesh);
        add({row[v]},
            label_v(v),
            allowed_vertex(v),
            m_mesh.tracked_feature_v(m_tfs, v),
            tids_at(v));
    }
    write_growth_frame(path, V, f, cells);
}

// The tracked features of the input, each with its simplex counts and permission (the
// number is the "feature" cell value of the frames). As 2D's.
std::vector<std::array<size_t, 4>> Growth3d::feature_counts()
{
    std::vector<std::array<size_t, 4>> c;
    const auto add = [&](const int id, const int d) {
        if (c.size() <= size_t(id)) c.resize(size_t(id) + 1, {{0, 0, 0, 0}});
        ++c[size_t(id)][size_t(d)];
    };
    for (const size_t tid : all_tids()) add(m_mesh.tracked_feature_t(m_tfs, tid), 3);
    for (const F3& f : all_faces()) add(m_mesh.tracked_feature_f(m_tfs, f), 2);
    for (const auto& [a, b] : all_edges()) add(m_mesh.tracked_feature_e(m_tfs, a, b), 1);
    for (const Tuple& t : m_mesh.get_vertices())
        add(m_mesh.tracked_feature_v(m_tfs, t.vid(m_mesh)), 0);
    c.resize(m_tfs.names.size(), {{0, 0, 0, 0}});
    return c;
}


} // namespace wmtk::components::topological_offset
