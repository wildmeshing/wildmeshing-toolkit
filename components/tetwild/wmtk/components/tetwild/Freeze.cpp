// tetwild's freeze_tracked_faces, freeze_boundary and carry_tet_fields (TetWildMesh.h, "Freezing").

#include "TetWildMesh.h"

#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/SizingField.hpp>

#include <algorithm>

namespace wmtk::components::tetwild {

size_t TetWildMesh::freeze(
    const bool tracked_faces,
    const bool boundary,
    const std::vector<int64_t>& input_rows)
{
    if (!tracked_faces && !boundary) return 0;
    throw_if_in_operation_pass("freeze");
    if (m_freezing) log_and_throw_error("freeze: the mesh is frozen already");
    m_vertex_attr_group.add(&m_freeze_id);
    m_vertex_attr_group.add(&m_input_vertex);
    m_freeze_id.resize(vert_storage_capacity());
    m_input_vertex.resize(vert_storage_capacity());
    m_freezing = true;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        m_input_vertex[vid] = vid < input_rows.size() ? input_rows[vid] : int64_t(vid);
    }
    // The vertex's id now, +-(v + 1): stable, as the slots are not (consolidate_mesh()).
    for (const Tuple& f : get_faces()) {
        const bool tracked = tracked_faces && m_face_attribute[f.fid(*this)].m_is_surface_fs;
        if (!tracked && !(boundary && f.is_boundary_face(*this))) continue;
        for (const size_t v : get_face_vids(f)) {
            int64_t& id = m_freeze_id[v];
            if (tracked)
                id = int64_t(v) + 1;
            else if (id == 0)
                id = -int64_t(v) - 1;
        }
    }
    // What the tets have among the frozen vertices, all invariants() lets them have.
    for (const Tuple& t : get_tets()) {
        std::array<int64_t, 4> ids;
        int n = 0;
        for (const size_t v : oriented_tet_vids(t))
            if (m_freeze_id.at(v) != 0) ids[n++] = m_freeze_id.at(v);
        std::sort(ids.begin(), ids.begin() + n);
        for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j) {
                m_frozen_edges.insert({ids[i], ids[j]});
                for (int k = j + 1; k < n; ++k) m_frozen_faces.insert({ids[i], ids[j], ids[k]});
            }
        if (n == 4) m_frozen_tets.insert(ids);
    }
    size_t n_frozen = 0;
    for (const Tuple& v : get_vertices())
        if (m_freeze_id.at(v.vid(*this)) != 0) ++n_frozen;
    return n_frozen;
}

void TetWildMesh::carry_tet_fields(const MeshAttributes& fields)
{
    throw_if_in_operation_pass("carry_tet_fields");
    if (fields.empty()) return;
    if (!m_carried_fields.empty()) log_and_throw_error("carry_tet_fields: called twice");
    const size_t n_tets = get_tets().size();
    if (n_tets != tet_capacity()) {
        log_and_throw_error("carry_tet_fields: before any operation, on the initial tets");
    }
    m_carried.resize(m_tet_attribute.size());
    m_tet_attr_group.add(&m_carried);
    for (const auto& [name, field] : fields) {
        if (size_t(field.rows()) != n_tets) {
            log_and_throw_error(
                "carry_tet_fields: field {} has {} rows for {} tets",
                name,
                field.rows(),
                n_tets);
        }
        const DataMatrix<double> values = field.doubles();
        for (size_t t = 0; t < n_tets; ++t)
            for (Eigen::Index j = 0; j < values.cols(); ++j)
                m_carried[t].push_back(values(Eigen::Index(t), j));
        MeshAttribute type = field;
        std::visit([](auto& m) { m.resize(0, m.cols()); }, type.values);
        m_carried_fields.emplace_back(name, std::move(type));
    }
    // A face between tets whose values differ: three frozen vertices, which no operation crosses
    // or removes (TetWildMesh.h), so the values stay apart as they are.
    for (const Tuple& f : get_faces()) {
        const auto other = f.switch_tetrahedron(*this);
        if (!other) continue;
        if (m_carried.at(f.tid(*this)) == m_carried.at(other->tid(*this))) continue;
        const auto vs = get_face_vids(f);
        if (!is_frozen(vs[0]) || !is_frozen(vs[1]) || !is_frozen(vs[2])) {
            log_and_throw_error(
                "carry_tet_fields: tets {} and {} differ across a face that is not frozen "
                "(vertices {}): the carried fields may change only across frozen faces, the "
                "tracked faces with freeze_tracked_faces",
                f.tid(*this),
                other->tid(*this),
                vs);
        }
    }
}

bool TetWildMesh::frozen_edge(const Tuple& t) const
{
    return is_frozen(t.vid(*this)) && is_frozen(t.switch_vertex(*this).vid(*this));
}

bool TetWildMesh::split_edge_is_due(const Tuple& e) const
{
    if (m_freezing) {
        const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
        const bool fa = is_frozen(a), fb = is_frozen(b);
        if (fa && fb) return false;
        if ((fa && b >= m_split_pass_first_vid) || (fb && a >= m_split_pass_first_vid)) {
            return false;
        }
        // From a frozen vertex, at the frozen end's sizing, not at the ends' mean: the mean
        // drops with the free end's, which the refinement lowers, and every split of such an
        // edge leaves the tets on the frozen vertex's faces flatter.
        if (fa || fb) {
            if (is_force_split_edge(a, b)) return true;
            const double s = m_vertex_attribute[fa ? a : b].m_sizing_scalar;
            return !(get_length2(e) < m_params.splitting_l2 * s * s);
        }
    }
    return TetOptimizerMesh::split_edge_is_due(e);
}

std::pair<size_t, size_t> TetWildMesh::refine_sizing_near_vertices(
    const std::vector<size_t>& seeds,
    int n_rings)
{
    if (!m_freezing) return TetOptimizerMesh::refine_sizing_near_vertices(seeds, n_rings);
    auto region = utils::grow_vertex_region(seeds, n_rings, [this](size_t v) {
        return get_one_ring_vids_for_vertex_adj(v);
    });
    for (auto it = region.begin(); it != region.end();)
        it = is_frozen(*it) ? region.erase(it) : std::next(it);
    const auto refined = utils::apply_sizing_refinement(
        region,
        m_params.stuck_refine_factor,
        m_params.stuck_refine_floor(),
        [this](size_t v) -> double& { return m_vertex_attribute[v].m_sizing_scalar; });
    // The gradation lowers whatever is near the refined vertices: the frozen ones keep theirs.
    std::vector<std::pair<size_t, double>> frozen_sizing;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (is_frozen(vid))
            frozen_sizing.emplace_back(vid, m_vertex_attribute[vid].m_sizing_scalar);
    }
    gradation_smooth_sizing(m_params.stuck_refine_gradation, refined);
    for (const auto& [vid, s] : frozen_sizing) m_vertex_attribute[vid].m_sizing_scalar = s;
    return {refined.size(), region.size()};
}

bool TetWildMesh::smooth_before(const Tuple& t)
{
    if (is_frozen(t.vid(*this))) return false;
    return TetOptimizerMesh::smooth_before(t);
}

bool TetWildMesh::collapse_edge_before(const Tuple& t)
{
    // The collapse removes t's vertex.
    if (is_frozen(t.vid(*this))) return false;
    return TetOptimizerMesh::collapse_edge_before(t);
}

bool TetWildMesh::split_edge_before(const Tuple& t)
{
    if (frozen_edge(t)) return false;
    return TetOptimizerMesh::split_edge_before(t);
}

bool TetWildMesh::swap_edge_before(const Tuple& t)
{
    if (frozen_edge(t)) return false;
    return TetOptimizerMesh::swap_edge_before(t);
}

bool TetWildMesh::swap_edge_44_before(const Tuple& t)
{
    if (frozen_edge(t)) return false;
    return TetOptimizerMesh::swap_edge_44_before(t);
}

bool TetWildMesh::swap_edge_56_before(const Tuple& t)
{
    if (frozen_edge(t)) return false;
    return TetOptimizerMesh::swap_edge_56_before(t);
}

bool TetWildMesh::swap_face_before(const Tuple& t)
{
    if (m_freezing) {
        const auto vs = get_face_vids(t);
        if (is_frozen(vs[0]) && is_frozen(vs[1]) && is_frozen(vs[2])) return false;
    }
    return TetOptimizerMesh::swap_face_before(t);
}

bool TetWildMesh::invariants(const std::vector<Tuple>& tets)
{
    if (m_freezing) {
        for (const Tuple& t : tets) {
            std::array<int64_t, 4> ids;
            int n = 0;
            for (const size_t v : oriented_tet_vids(t))
                if (m_freeze_id.at(v) != 0) ids[n++] = m_freeze_id.at(v);
            if (n < 2) continue;
            std::sort(ids.begin(), ids.begin() + n);
            // A tet's vertices are pairwise joined: its frozen ones must be an edge, a face or a
            // tet the mesh had. One it did not have would stay for good -- no operation splits,
            // swaps or moves what is between frozen vertices -- with whatever quality it was made
            // with: a collapse onto a frozen vertex that leaves a tet of four frozen vertices
            // fixes that tet's energy for the rest of the run.
            if (n == 2 && !m_frozen_edges.count({ids[0], ids[1]})) return false;
            if (n == 3 && !m_frozen_faces.count({ids[0], ids[1], ids[2]})) return false;
            if (n == 4 && !m_frozen_tets.count(ids)) return false;
        }
    }
    return TetOptimizerMesh::invariants(tets);
}

bool TetWildMesh::cache_carried(const std::vector<size_t>& tids)
{
    if (m_carried_fields.empty() || tids.empty()) return true;
    auto& cache = m_carried_cache.local();
    cache = m_carried.at(tids[0]);
    for (const size_t t : tids)
        if (m_carried.at(t) != cache) return false;
    return true;
}

void TetWildMesh::assign_carried(const std::vector<size_t>& tids)
{
    if (m_carried_fields.empty()) return;
    const auto& cache = m_carried_cache.local();
    for (const size_t t : tids) m_carried[t] = cache;
}

bool TetWildMesh::split_before_cells(const Tuple& loc, const std::vector<Tuple>& parents)
{
    if (!TetOptimizerMesh::split_before_cells(loc, parents)) return false;
    std::vector<size_t> tids;
    tids.reserve(parents.size());
    for (const Tuple& t : parents) tids.push_back(t.tid(*this));
    return cache_carried(tids);
}

bool TetWildMesh::split_after_cells(
    size_t v1,
    size_t v2,
    size_t v,
    const std::vector<Tuple>& children)
{
    if (!TetOptimizerMesh::split_after_cells(v1, v2, v, children)) return false;
    if (m_freezing) {
        m_freeze_id[v] = 0;
        m_input_vertex[v] = -1;
    }
    std::vector<size_t> tids;
    tids.reserve(children.size());
    for (const Tuple& t : children) tids.push_back(t.tid(*this));
    assign_carried(tids);
    return true;
}

bool TetWildMesh::swap_before_interior(const std::vector<size_t>& tids)
{
    if (!TetOptimizerMesh::swap_before_interior(tids)) return false;
    return cache_carried(tids);
}

bool TetWildMesh::swap_before_surface(
    const std::vector<size_t>& tids,
    size_t a,
    size_t b,
    size_t c,
    size_t d)
{
    // A surface flip makes tets on both sides of the tracked surface from tets on both sides:
    // which values they take, nothing says.
    if (!m_carried_fields.empty()) return false;
    return TetOptimizerMesh::swap_before_surface(tids, a, b, c, d);
}

bool TetWildMesh::swap_after_cells(const std::vector<size_t>& tids, const bool surface_flip)
{
    if (!TetOptimizerMesh::swap_after_cells(tids, surface_flip)) return false;
    assign_carried(tids);
    return true;
}

} // namespace wmtk::components::tetwild
