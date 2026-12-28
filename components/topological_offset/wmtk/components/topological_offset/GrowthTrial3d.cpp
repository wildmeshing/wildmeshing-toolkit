#include "Growth3d.hpp"

#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <numeric>
#include <tuple>

namespace {
// The mesh's connectivity, private in the engine, read and written back when a trial is put back.
// An explicit instantiation may name a private member.
auto kc_members();
template <auto V, auto T>
struct KcMembers
{
    friend auto kc_members() { return std::make_pair(V, T); }
};
template struct KcMembers<
    &wmtk::TetMesh::m_vertex_connectivity,
    &wmtk::TetMesh::m_tet_connectivity>;
} // namespace

namespace wmtk::components::topological_offset {

SlotPool<TetMesh::VertexConnectivity>& Growth3d::vertex_connectivity()
{
    return m_mesh.*kc_members().first;
}

SlotPool<TetMesh::TetrahedronConnectivity>& Growth3d::cell_connectivity()
{
    return m_mesh.*kc_members().second;
}

// The fold edges among es, read as count_folds() reads one edge: the live front faces at it with
// a normal out of O, exactly two of them, sorted by fold_test().
std::set<Growth3d::E2> Growth3d::folds_among(const std::vector<E2>& es)
{
    std::set<E2> out;
    for (const E2& e : es) {
        std::vector<std::pair<std::array<size_t, 3>, Vector3d>> fs;
        for (const F3& f : faces_at_edge(e[0], e[1])) {
            const auto found = m_mesh.try_tuple_from_face({{f[0], f[1], f[2]}});
            if (!found) continue;
            const Tuple& ft = std::get<0>(*found);
            if (!m_mesh.face_is_offset_surface_live(ft)) continue;
            Vector3d n;
            if (!m_mesh.offset_face_normal_out_of_band(ft, n)) continue;
            fs.push_back({m_mesh.get_face_vids(ft), n});
        }
        if (fs.size() != 2) continue;
        const auto field_angle = [&](const int q) {
            const auto& fv = fs[size_t(q)].first;
            return m_mesh.front_face_field_angle(fv[0], fv[1], fv[2]);
        };
        if (m_mesh.fold_test(
                fs[0].second,
                fs[1].second,
                field_angle,
                m_mesh.m_offset_params.foldover_angle) == FoldTest::fold)
            out.insert(e);
    }
    return out;
}

std::vector<size_t> Growth3d::cells_around(const std::vector<size_t>& x)
{
    std::vector<size_t> a;
    for (const size_t v : x)
        for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
            a.push_back(2 * t + size_t(inO_t(t)));
    return a;
}

bool Growth3d::skip_undone(const std::vector<size_t>& x)
{
    const auto it = m_undone_cuts.find(x);
    if (it == m_undone_cuts.end() || it->second != cells_around(x)) return false;
    ++m_trials_skipped;
    return true;
}

bool Growth3d::was_undone(const std::vector<size_t>& x)
{
    const auto it = m_undone_cuts.find(x);
    return it != m_undone_cuts.end() && it->second == cells_around(x);
}

bool Growth3d::off_level_set(const size_t v)
{ // a front vertex off the level set
    if (!inO_v(v) || vf(v).side == grow_exact::Side::OnLevelSet || fixed_input_vertex(v))
        return false;
    for (const size_t tid : m_mesh.get_one_ring_tids_for_vertex(v))
        if (!inO_t(tid)) return true;
    return false;
}

template <class To, class From>
void Growth3d::copy_entry(To& to, const From& from, const size_t i)
{
    if (i >= from.size()) return;
    if (i >= to.size()) to.resize(i + 1);
    to[i] = from[i];
}

void Growth3d::copy_cell(const size_t t, const bool back)
{
    const auto cp1 = [&](auto& live, auto& kept, const size_t i) {
        if (back)
            copy_entry(live, kept, i);
        else
            copy_entry(kept, live, i);
    };
    if (back)
        cell_connectivity()[t] = m_trial_copy.t[t];
    else {
        if (t >= m_trial_copy.t.size()) m_trial_copy.t.resize(t + 1);
        m_trial_copy.t[t] = cell_connectivity()[t];
    }
    cp1(m_mesh.m_tet_attribute.m_attributes, m_trial_copy.ta, t);
    for (size_t i = 0; i < 4; ++i) {
        cp1(m_mesh.m_face_attribute.m_attributes, m_trial_copy.fa, 4 * t + i);
        cp1(m_mesh.m_face_extra.m_attributes, m_trial_copy.fx, 4 * t + i);
    }
    for (size_t i = 0; i < 6; ++i) {
        cp1(m_mesh.m_edge_attribute.m_attributes, m_trial_copy.ea, 6 * t + i);
        cp1(m_mesh.m_feature_edge_attribute.m_attributes, m_trial_copy.ef, 6 * t + i);
    }
}

void Growth3d::copy_vertex(const size_t v, const bool back)
{
    if (back) {
        vertex_connectivity()[v] = m_trial_copy.v[v];
        m_mesh.m_vertex_attribute.m_attributes[v] = m_trial_copy.va[v];
        m_mesh.m_vertex_extra.m_attributes[v] = m_trial_copy.vx[v];
        return;
    }
    if (v >= m_trial_copy.v.size()) m_trial_copy.v.resize(v + 1);
    m_trial_copy.v[v] = vertex_connectivity()[v];
    copy_entry(m_trial_copy.va, m_mesh.m_vertex_attribute.m_attributes, v);
    copy_entry(m_trial_copy.vx, m_mesh.m_vertex_extra.m_attributes, v);
}

void Growth3d::copy_all()
{
    m_off_before.clear();
    for (size_t v = 0; v < m_mesh.vert_capacity(); ++v) {
        copy_vertex(v, false);
        if (!vertex_connectivity()[v].m_is_removed && off_level_set(v)) m_off_before.insert(v);
    }
    for (size_t t = 0; t < m_mesh.tet_capacity(); ++t) copy_cell(t, false);
}

double Growth3d::past_on_edge(const E2& e)
{
    if (const auto it = m_past_on_edge_memo.find(e); it != m_past_on_edge_memo.end())
        return it->second;
    double d = 0;
    if (edge_cut(e, true)) std::tie(d, m_rise_point[e]) = farthest_point(e);
    if (const OptionalCut& k = edge_cut(e, false))
        d = std::max(d, std::abs(dist_at(to_double(k->point)) - m_delta));
    return m_past_on_edge_memo[e] = d;
}

double Growth3d::past_on_triangle(const F3& f)
{
    const TriangleRule k = triangle_rule(f);
    if (k.rule <= 1) return 0.;
    // the point where the rule cuts, and 45 points on the triangle
    double d = std::abs(dist_at(to_double(k.point)) - m_delta);
    for (int i = 0; i <= 8; ++i)
        for (int j = 0; i + j <= 8; ++j)
            d = std::max(
                d,
                std::abs(
                    dist_at((i * P(f[0]) + j * P(f[1]) + (8 - i - j) * P(f[2])) / 8.) - m_delta));
    return d;
}


std::vector<Growth3d::E2> Growth3d::front_edges_at(const std::vector<size_t>& vs)
{
    std::set<E2> es;
    for (const size_t v : vs)
        if (!vertex_connectivity()[v].m_is_removed)
            for (const F3& f : front_faces_at(v))
                for (const E2& e : edges_of_face(f)) es.insert(e);
    return std::vector<E2>(es.begin(), es.end());
}

std::set<Growth3d::E2> Growth3d::folds_of(const std::vector<E2>& es)
{ // where the level set can be reached
    std::set<E2> f = folds_among(es);
    for (auto it = f.begin(); it != f.end();) {
        bool forb = false;
        for (const size_t v : *it)
            for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
                forb = forb || forbidden_in_gap(t) || (open_cell(t) && gap_kind(t) == 2);
        it = forb ? f.erase(it) : std::next(it);
    }
    return f;
}

void Growth3d::read_folds()
{
    std::vector<size_t> all(m_mesh.vert_capacity());
    std::iota(all.begin(), all.end(), size_t(0));
    m_gap_memo.clear();
    m_folds_before = folds_of(front_edges_at(all));
}

void Growth3d::trial_begin(const std::vector<size_t>& ts, const double d)
{
    m_trial_distance = d;
    m_trial_on = true;
    m_trial_vertices.clear(), m_trial_dump.clear();
    m_trial_first_vertex = m_mesh.vert_capacity(), m_trial_first_cell = m_mesh.tet_capacity();
    if (m_dump.is_open())
        m_dump_cells_before = m_dump_cells, m_dump_vertices_before = m_dump_vertices;
    for (const size_t t : ts)
        for (const size_t v : m_mesh.oriented_tet_vids(t)) m_trial_vertices.insert(v);
    m_cut_zone = m_trial_vertices;
}

// The trial's end: true if the cut is kept; undo: it is undone in any case.
bool Growth3d::trial_end(const bool gap, const bool undo)
{
    m_trial_on = false;
    for (size_t v = m_trial_first_vertex; v < m_mesh.vert_capacity(); ++v)
        m_trial_vertices.insert(v);
    bool ok = !undo;
    m_gap_memo.clear();
    std::vector<size_t> nearer; // the vertices it leaves
    for (const size_t v : m_trial_vertices)
        if (ok && !vertex_connectivity()[v].m_is_removed && !m_off_before.count(v) &&
            off_level_set(v) && !unreachable(v)) {
            ok = m_trial_vertex >= 0 && std::abs(dist(v) - m_delta) <= m_trial_vertex_off - m_tol;
            nearer.push_back(v);
        }
    if (ok && m_trial_vertex >= 0 && !vertex_connectivity()[size_t(m_trial_vertex)].m_is_removed &&
        off_level_set(size_t(m_trial_vertex)) && !unreachable(size_t(m_trial_vertex)))
        ok = false;
    m_undone_past += !ok && !undo;
    if (gap) ok = true;
    // the simplex x was on the front before: a tet of O and one that is not at it
    const auto was = [&](const std::vector<size_t>& x) {
        for (const size_t v : x)
            if (v >= m_trial_first_vertex) return false;
        bool in = false, out = false;
        for (const size_t t : m_trial_copy.v[x[0]].m_conn_tets) {
            const auto& q = m_trial_copy.t[t].m_indices;
            if (!std::all_of(x.begin(), x.end(), [&](const size_t v) {
                    return std::find(q.begin(), q.end(), v) != q.end();
                }))
                continue;
            (m_trial_copy.ta[t].label != 0 ? in : out) = true;
        }
        return in && out;
    };
    if (ok && !gap) {
        std::set<E2> es;
        std::set<F3> fs;
        for (const size_t v : m_trial_vertices)
            if (!vertex_connectivity()[v].m_is_removed)
                for (const F3& f : front_faces_at(v)) {
                    fs.insert(f);
                    for (const E2& e : edges_of_face(f)) es.insert(e);
                }
        for (const E2& e : es)
            if (ok && past_on_edge(e) >= m_trial_distance && !was({e[0], e[1]})) ok = false;
        for (const F3& f : fs)
            if (ok && past_on_triangle(f) >= m_trial_distance && !was({f[0], f[1], f[2]}))
                ok = false;
        m_undone_deeper += !ok;
        if (ok) {
            for (const E2& e : es)
                if (ok && m_trial_vertex < 0 && e[0] < m_trial_first_vertex &&
                    e[1] >= m_trial_first_vertex && (P(e[0]) - P(e[1])).norm() < m_l_term)
                    ok = false;
            m_undone_short += !ok;
        }
        if (ok) {
            const std::vector<E2> ev(es.begin(), es.end());
            const std::set<E2> now = folds_of(ev);
            ok =
                std::includes(m_folds_before.begin(), m_folds_before.end(), now.begin(), now.end());
            m_undone_fold += !ok;
            if (ok) {
                for (const E2& e : ev) m_folds_before.erase(e);
                m_folds_before.insert(now.begin(), now.end());
            }
        }
    }
    // The tets at the vertices of the tets at trial_vertices, before and after: an edge's
    // and a face's record is at its lowest tet, which may be one ring further out.
    const auto ring = [&](const std::set<size_t>& vs) {
        std::set<size_t> ts;
        for (const size_t v : vs) {
            ts.insert(
                vertex_connectivity()[v].m_conn_tets.begin(),
                vertex_connectivity()[v].m_conn_tets.end());
            if (v < m_trial_first_vertex)
                ts.insert(
                    m_trial_copy.v[v].m_conn_tets.begin(),
                    m_trial_copy.v[v].m_conn_tets.end());
        }
        return ts;
    };
    std::set<size_t> vs = m_trial_vertices;
    for (const size_t t : ring(m_trial_vertices)) {
        for (int i = 0; i < 4; ++i) vs.insert(cell_connectivity()[t][size_t(i)]);
        if (t < m_trial_first_cell)
            for (int i = 0; i < 4; ++i) vs.insert(m_trial_copy.t[t][size_t(i)]);
    }
    const std::set<size_t> ts = ring(vs);
    if (ok) {
        ++m_trials_kept;
        for (const size_t v : vs) {
            copy_vertex(v, false);
            if (m_off_before.count(v) &&
                (vertex_connectivity()[v].m_is_removed || !off_level_set(v)))
                m_off_before.erase(v);
            if (gap && !vertex_connectivity()[v].m_is_removed && off_level_set(v))
                m_off_before.insert(v);
        }
        m_off_before.insert(nearer.begin(), nearer.end());
        for (const size_t t : ts) copy_cell(t, false);
        for (size_t t = m_trial_first_cell; t < m_mesh.tet_capacity(); ++t) copy_cell(t, false);
        if (m_dump.is_open()) {
            m_dump << m_trial_dump;
        }
        return true;
    }
    ++m_trials_undone;
    m_gap_memo.clear(); // found on the trial's mesh
    for (const size_t v : vs)
        if (v < m_trial_first_vertex) copy_vertex(v, true);
    for (const size_t t : ts)
        if (t < m_trial_first_cell) copy_cell(t, true);
    for (size_t v = m_trial_first_vertex; v < m_mesh.vert_capacity(); ++v) {
        vertex_connectivity()[v].m_conn_tets.clear();
        vertex_connectivity()[v].m_is_removed = true;
        copy_vertex(v, false);
    }
    for (size_t t = m_trial_first_cell; t < m_mesh.tet_capacity(); ++t) {
        cell_connectivity()[t].m_is_removed = true;
        copy_cell(t, false);
    }
    m_queue1.clear(), m_queue2.clear();
    m_dump_cuts.clear();
    if (m_dump.is_open())
        m_dump_cells = m_dump_cells_before, m_dump_vertices = m_dump_vertices_before;
    return false;
}

void Growth3d::trials()
{
    const size_t n0 = m_off_before.size();
    size_t tries = 0, kept = 0, gaps = 0, wide = 0;
    for (bool again = true; again && !m_stopped;) {
        again = false;
        std::vector<std::pair<double, size_t>> L;
        for (const size_t v : m_off_before) L.emplace_back(-std::abs(dist(v) - m_delta), v);
        std::sort(L.begin(), L.end());
        m_gap_memo.clear();
        for (const auto& [d, v] : L) {
            const bool unr = unreachable(v); // no try, a gap cut only if due
            if (unr && !breaks_c(v)) continue;
            for (int att = unr ? 1 : 0; att < 2 && !m_stopped && m_off_before.count(v); ++att) {
                const std::vector<size_t> id(size_t(att) + 1,
                                             v); // {v}, {v, v}: its two tries
                if (!unr && !skip_undone(id)) { // else: undone before, and no tet at it
                    // has changed since
                    ++tries;
                    trial_begin(tids_at(v), std::numeric_limits<double>::infinity());
                    m_trial_vertex = long(v);
                    m_trial_vertex_off = std::abs(dist(v) - m_delta);
                    m_trial_takes_all = att == 1;
                    m_trial_took = {v};
                    m_queue1.insert(key(v));
                    swp_passes();
                    m_trial_takes_all = false;
                    const bool ok = trial_end();
                    m_trial_vertex = -1;
                    if (ok) {
                        again = true, ++kept, wide += att;
                        break;
                    }
                    for (const size_t w : m_trial_took) {
                        const std::vector<size_t> iw(size_t(att) + 1, w);
                        m_undone_cuts[iw] = cells_around(iw);
                    }
                }
                if (att == 0) continue;
                trial_begin(tids_at(v), std::numeric_limits<double>::infinity());
                m_claimed_vs.clear();
                note_pre(v);
                const bool cut = take(v, m_st, TAKE_GAP, m_claimed_vs);
                if (cut) dump_operation("GAP", ++m_batches, long(v), "operation");
                trial_end(true);
                if (cut) again = true, ++gaps;
            }
        }
    }
    logger().info(
        "\t[grow] round {} KEEP_FIRST: front vertices off the level set {}, trials "
        "{}, kept {} (with the others {}), gap cuts kept at a vertex {} times, "
        "left {}",
        m_round,
        n0,
        tries,
        kept,
        wide,
        gaps,
        m_off_before.size());
}

} // namespace wmtk::components::topological_offset
