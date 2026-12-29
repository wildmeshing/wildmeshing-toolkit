// What the engine's remeshing passes need of the growth loop on triangle meshes. The 3D twin is
// GrowthRemesh3d.cpp.
#include "Growth2d.hpp"

namespace wmtk::components::topological_offset {

void Growth2d::remesh()
{
    const bool all = m_redo_vs.empty(); // else the splits and the swaps alone, as in 3D
    const Parameters params = m_mesh.m_offset_params;
    set_remeshing(all);
    hold_front();
    m_mesh.m_edge_split_mode = EdgeSplitMode::Optimization;
    if (all && !std::exchange(m_coarsened, true)) { // the order, as in 3D
        m_mesh.collapse_all_edges(false);
        m_mesh.swap_all_edges();
    }
    const size_t first = m_mesh.vert_capacity(); // the id of the first vertex the splits make
    m_mesh.split_all_edges();
    if (all) {
        place_split_vertices(first);
        smooth();
        m_mesh.collapse_all_edges(true);
        smooth();
    }
    m_mesh.swap_all_edges();
    if (all) smooth();
    release_front();
    m_mesh.m_offset_params = params;
    m_mesh.m_op_rules = OpRules::Loop;
    m_mesh.m_construction_envelope_eps = 0.;
    m_mesh.NUM_THREADS = params.num_threads;
    m_oriented_from = 0;
    if (!positively_oriented()) m_stopped = true;
}

void Growth2d::smooth()
{
    m_mesh.m_growth = this;
    m_mesh.smooth_all_vertices(1); // a front vertex onto the front after the splits, as in 3D
    m_mesh.m_growth = nullptr;
    m_mesh.round_all_vertices();
}

void Growth2d::set_remeshing(const bool all)
{
    m_mesh.m_op_rules = OpRules::TriWild;
    m_mesh.m_params.limit_collapse_length = true;
    // Two vertices of one colour may be two edges apart, and the check for folds reads that far.
    m_mesh.m_params.colored_smoothing = false;
    m_mesh.m_params.debug_output = false; // the frames are Growth's
    m_mesh.m_construction_envelope_name = "l";
    m_mesh.m_construction_envelope_eps = m_l;
    if (!all) m_mesh.NUM_THREADS = 0;
}

void Growth2d::hold_front()
{
    m_mesh.label_offset_boundary();
    m_mesh.rebuild_offset_envelope();
    m_mesh.m_freeze_front = true;
    m_mesh.m_final_front_tube = true;
    m_mesh.partition_mesh_morton(); // for the threads
}

void Growth2d::release_front()
{
    m_mesh.m_freeze_front = false;
    m_mesh.m_final_front_tube = false;
    for (const Tuple& e : m_mesh.get_edges()) {
        const size_t eid = e.eid(m_mesh);
        if (!m_mesh.edge_is_offset(eid)) continue;
        m_mesh.m_edge_attribute[eid].m_is_surface_fs = false;
        m_mesh.m_edge_attribute[eid].m_surface_class = 0;
    }
    for (const size_t v : all_vids()) {
        m_mesh.m_vertex_extra[v].m_is_on_offset = false;
        m_mesh.m_vertex_attribute[v].m_is_on_surface = m_mesh.vertex_has_tracked_edge(v);
    }
    m_tfs.of_v.clear();
    m_tfs.of_e.clear();
    m_tfs.of_f.clear();
}

// The reason is 3D's.
void Growth2d::place_split_vertices(const size_t first)
{
    bool moved = false;
    for (size_t v = first; v < m_mesh.vert_capacity(); ++v)
        if (on_front(v) && place_on_level_set(v)) moved = true;
    if (moved) m_mesh.rebuild_offset_envelope();
}

bool Growth2d::place_on_level_set(const size_t v)
{
    if (f_at(v).side == grow_exact::Side::OnLevelSet) return false;
    if (label_v(v) == 1 || m_mesh.vertex_is_on_region(v)) return false;
    const std::vector<E2> es = front_edges_at({v});
    std::vector<size_t> vs{v}; // the angles of the front that change with v
    for (const E2& e : es) vs.push_back(e[0] == v ? e[1] : e[0]);
    const std::set<size_t> folds = folds_among(vs);
    const std::vector<size_t> fs = fids_at(v);

    VertexAttributes& at = m_mesh.m_vertex_attribute[v];
    const VertexAttributes middle = at;
    const Vector2d x = position(v);
    const Vector2d g = m_I0.gradient(Vector3d(x[0], x[1], 0)).head<2>();
    at.m_posf = x + (m_delta - dist_at(x)) / g.norm() * g;
    at.set_pos_to_posf();
    at.m_is_rounded = true;

    bool ok = f_at(v).side == grow_exact::Side::OnLevelSet;
    for (const size_t f : fs) ok = ok && !m_mesh.is_inverted(m_mesh.tuple_from_tri(f));
    ok = ok && set_includes(folds, folds_among(vs));
    for (const E2& e : es) ok = ok && !past_max_tol(edge_rule(e));
    if (!ok) {
        at = middle;
        return false;
    }
    for (const size_t f : fs) m_mesh.m_face_attribute[f].m_quality = m_mesh.get_quality(f);
    return true;
}

bool Growth2d::move_allowed(const size_t v, const Vector2d& from, const Vector2d& to)
{
    if (!inO_v(v)) return true;
    const Rational q = m_I0.sq_dist(to_rational(to));
    switch (grow_exact::side(q, m_cp)) {
    case grow_exact::Side::Beyond: return q <= m_I0.sq_dist(to_rational(from));
    case grow_exact::Side::Inside:
        return label_v(v) == 1 || !on_front(v) || q >= m_I0.sq_dist(to_rational(from));
    default: return true;
    }
}

} // namespace wmtk::components::topological_offset
