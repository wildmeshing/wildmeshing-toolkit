// What the engine's remeshing passes need of the growth loop on tet meshes. The 2D twin is
// GrowthRemesh2d.cpp.
#include "Growth3d.hpp"

namespace wmtk::components::topological_offset {

void Growth3d::remesh()
{
    // After an undone pass from I only the mesh gets finer. Not without the swaps: the next pass
    // would meet the same thin tets, and fold there again. On one thread: the order of the splits
    // decides how often the pass is undone, and a round of it takes far longer than they do.
    const bool all = m_redo_vs.empty();
    const Parameters params = m_mesh.m_offset_params; // put back below, with what else is set
    set_remeshing(all);
    hold_front();
    m_mesh.m_edge_split_mode = EdgeSplitMode::Optimization;
    // mesh_improvement()'s order with interleaved_smoothing on: once at the start collapses of
    // edges of any length and swaps, then splits, collapses and swaps, a smoothing pass after each.
    if (all && !std::exchange(m_coarsened, true)) {
        m_mesh.collapse_all_edges(false);
        m_mesh.swap_all_edges_all();
        m_mesh.swap_all_faces();
    }
    const size_t first = m_mesh.vert_capacity(); // the id of the first vertex the splits make
    m_mesh.split_all_edges();
    if (all) {
        place_split_vertices(first);
        smooth();
        m_mesh.collapse_all_edges(true);
        smooth();
    }
    m_mesh.swap_all_edges_all();
    m_mesh.swap_all_faces();
    if (all) smooth();
    release_front();
    m_mesh.m_offset_params = params;
    m_mesh.m_op_rules = OpRules::Loop;
    m_mesh.m_construction_envelope_eps = 0.;
    m_mesh.NUM_THREADS = params.num_threads;
    m_oriented_from = 0;
    if (!positively_oriented()) m_stopped = true;
}

void Growth3d::smooth()
{
    m_mesh.m_growth = &m_operation;
    // Each step of a front vertex is projected onto the front as it was after the splits,
    // the engine's rule for a tracked surface.
    m_mesh.smooth_all_vertices(1);
    m_mesh.m_growth = nullptr;
    m_mesh.round_all_vertices();
}

void Growth3d::set_remeshing(const bool all)
{
    m_mesh.m_op_rules = OpRules::TetWild;
    m_mesh.m_params.limit_collapse_length = true;
    m_mesh.m_params.check_surface_folds = true;
    m_mesh.m_params.debug_output = false; // the frames are Growth's
    m_mesh.m_construction_envelope_name = "l";
    m_mesh.m_construction_envelope_eps = m_l;
    if (!all) m_mesh.NUM_THREADS = 0;
}

void Growth3d::hold_front()
{
    m_mesh.label_offset_boundary();
    m_mesh.build_offset_envelope();
    m_mesh.m_tetwild_pass = true;
    m_mesh.init_vertex_order();
    m_mesh.compute_vertex_partition_morton(); // for the threads
}

void Growth3d::release_front()
{
    m_mesh.m_tetwild_pass = false;
    for (const Tuple& f : m_mesh.get_faces()) {
        const size_t fid = f.fid(m_mesh);
        if (!m_mesh.face_is_offset(fid)) continue;
        m_mesh.m_face_attribute[fid].m_is_surface_fs = false;
        m_mesh.m_face_attribute[fid].m_surface_class = 0;
    }
    for (const size_t v : m_scaffold.all_vids()) {
        m_mesh.m_vertex_extra[v].m_is_on_offset = false;
        m_mesh.m_vertex_attribute[v].m_is_on_surface = m_mesh.vertex_has_tracked_face(v);
    }
    m_scaffold.forget_features();
}

// A split puts its vertex in the middle of a front edge, off the curved level set by more than the
// tolerance. Left there, the next round of Growth cuts at it, the cuts leave thin tets, and the
// remeshing splits the front again to remove those. Of the front vertices that the splits made in
// the first 20 rounds, 26 % in the aeropress model and 23 % in lego-fire were off the level set
// after the remeshing without this step, and 4 % with it.
void Growth3d::place_split_vertices(const size_t first)
{
    bool moved = false;
    for (size_t v = first; v < m_mesh.vert_capacity(); ++v)
        if (m_scaffold.on_front(v) && m_operation.place_on_level_set(v)) moved = true;
    if (moved) m_mesh.build_offset_envelope();
}

} // namespace wmtk::components::topological_offset
