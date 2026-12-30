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
    m_mesh.m_growth = &m_operation;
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
    for (const size_t v : m_scaffold.all_vids()) {
        m_mesh.m_vertex_extra[v].m_is_on_offset = false;
        m_mesh.m_vertex_attribute[v].m_is_on_surface = m_mesh.vertex_has_tracked_edge(v);
    }
    m_scaffold.forget_features();
}

// The reason is 3D's.
void Growth2d::place_split_vertices(const size_t first)
{
    bool moved = false;
    for (size_t v = first; v < m_mesh.vert_capacity(); ++v)
        if (m_scaffold.on_front(v) && m_operation.place_on_level_set(v)) moved = true;
    if (moved) m_mesh.rebuild_offset_envelope();
}

} // namespace wmtk::components::topological_offset
