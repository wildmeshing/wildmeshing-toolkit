#include "Growth2d.hpp"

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
auto kc_members_2d();
template <auto V, auto T>
struct KcMembers2d
{
    friend auto kc_members_2d() { return std::make_pair(V, T); }
};
template struct KcMembers2d<
    &wmtk::TriMesh::m_vertex_connectivity,
    &wmtk::TriMesh::m_tri_connectivity>;
} // namespace

namespace wmtk::components::topological_offset {

SlotPool<TriMesh::VertexConnectivity>& Growth2d::vertex_connectivity()
{
    return m_mesh.*kc_members_2d().first;
}

SlotPool<TriMesh::TriangleConnectivity>& Growth2d::cell_connectivity()
{
    return m_mesh.*kc_members_2d().second;
}

// The fold vertices among vs, read as count_folds() reads one vertex: the live front edges at it
// with a normal out of O, exactly two of them, sorted by fold_test().
std::set<size_t> Growth2d::folds_among(const std::vector<size_t>& vs)
{
    std::set<size_t> out;
    for (const size_t v : vs) {
        std::set<size_t> xs;
        for (const size_t fid : m_mesh.get_one_ring_fids_for_vertex(v))
            for (const size_t u : m_mesh.oriented_tri_vids(fid))
                if (u != v) xs.insert(u);
        std::vector<std::pair<std::array<size_t, 2>, Vector2d>> es;
        for (const size_t x : xs) {
            const Tuple e = edge_tuple(v, x);
            if (!m_mesh.edge_is_offset_surface_live(e)) continue;
            const size_t a = e.vid(m_mesh), b = e.switch_vertex(m_mesh).vid(m_mesh);
            Vector2d n;
            if (!m_mesh.front_edge_out_normal(a, b, n)) continue;
            es.push_back({{{a, b}}, n});
        }
        if (es.size() != 2) continue;
        const auto field_angle = [&](const int q) {
            const auto& ev = es[size_t(q)].first;
            return m_mesh.front_edge_field_angle(ev[0], ev[1]);
        };
        if (m_mesh.fold_test(
                es[0].second,
                es[1].second,
                field_angle,
                m_mesh.m_offset_params.foldover_angle) == FoldTest::fold)
            out.insert(v);
    }
    return out;
}

std::vector<size_t> Growth2d::cells_around(const std::vector<size_t>& x)
{
    std::vector<size_t> a;
    for (const size_t v : x)
        for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v))
            a.push_back(2 * f + size_t(inO_f(f)));
    return a;
}

bool Growth2d::skip_undone(const std::vector<size_t>& x)
{
    const auto it = m_undone_cuts.find(x);
    if (it == m_undone_cuts.end() || it->second != cells_around(x)) return false;
    ++m_trials_skipped;
    return true;
}

bool Growth2d::off_level_set(const size_t v)
{ // a front vertex off the level set
    if (!inO_v(v) || vf(v).side == grow_exact::Side::OnLevelSet || fixed_input_vertex(v))
        return false;
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v))
        if (!inO_f(f)) return true;
    return false;
}

template <class To, class From>
void Growth2d::copy_entry(To& to, const From& from, const size_t i)
{
    if (i >= from.size()) return;
    if (i >= to.size()) to.resize(i + 1);
    to[i] = from[i];
}

void Growth2d::copy_cell(const size_t f, const bool back)
{
    const auto cp1 = [&](auto& live, auto& kept, const size_t i) {
        if (back)
            copy_entry(live, kept, i);
        else
            copy_entry(kept, live, i);
    };
    if (back)
        cell_connectivity()[f] = m_trial_copy.t[f];
    else {
        if (f >= m_trial_copy.t.size()) m_trial_copy.t.resize(f + 1);
        m_trial_copy.t[f] = cell_connectivity()[f];
    }
    cp1(m_mesh.m_face_attribute.m_attributes, m_trial_copy.fa, f);
    cp1(m_mesh.m_face_extra.m_attributes, m_trial_copy.fx, f);
    for (size_t i = 0; i < 3; ++i) {
        cp1(m_mesh.m_edge_attribute.m_attributes, m_trial_copy.ea, 3 * f + i);
        cp1(m_mesh.m_edge_extra.m_attributes, m_trial_copy.ex, 3 * f + i);
    }
}

void Growth2d::copy_vertex(const size_t v, const bool back)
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

void Growth2d::copy_all()
{
    m_off_before.clear();
    for (size_t v = 0; v < m_mesh.vert_capacity(); ++v) {
        copy_vertex(v, false);
        if (!vertex_connectivity()[v].m_is_removed && off_level_set(v)) m_off_before.insert(v);
    }
    for (size_t f = 0; f < m_mesh.tri_capacity(); ++f) copy_cell(f, false);
}

double Growth2d::past_on_edge(const E2& e)
{
    if (const auto it = m_past_on_edge_memo.find(e); it != m_past_on_edge_memo.end())
        return it->second;
    double d = 0;
    const EdgeRule t = edge_rule(e);
    const auto at = [&](const Rational& x) {
        const double y = x.to_double();
        return std::abs(dist_at(P(e[0]) + y * (P(e[1]) - P(e[0]))) - m_delta);
    };
    if (t.rule == 2) {
        std::tie(d, m_rise_point[e]) = farthest_point(e);
        const VtxF &a = vf(e[0]), &b = vf(e[1]);
        if (const auto y = grow_exact::dip_on_edge(
                m_I0,
                grow_exact::lift(a.p),
                grow_exact::lift(b.p),
                a.f2,
                b.f2,
                m_cp))
            d = std::max(d, at(y->t));
    } else if (t.rule == 3)
        d = at(t.cut.t);
    return m_past_on_edge_memo[e] = d;
}

std::set<size_t> Growth2d::folds_of(const std::vector<size_t>& vs)
{ // as 3D's
    std::set<size_t> f = folds_among(vs);
    for (auto it = f.begin(); it != f.end();) {
        bool forb = false;
        for (const size_t t : m_mesh.get_one_ring_fids_for_vertex(*it))
            forb = forb || forbidden_in_gap(t) || (open_cell(t) && gap_kind(t) == 2);
        it = forb ? f.erase(it) : std::next(it);
    }
    return f;
}

std::vector<size_t> Growth2d::live_vertices()
{
    std::vector<size_t> all;
    for (const Tuple& t : m_mesh.get_vertices()) all.push_back(t.vid(m_mesh));
    return all;
}

void Growth2d::read_folds()
{
    m_gap_memo.clear();
    m_folds_before = folds_of(live_vertices());
}

void Growth2d::trial_begin(const std::vector<size_t>& fs, const double d)
{
    m_trial_distance = d;
    m_trial_on = true;
    m_trial_vertices.clear(), m_trial_dump.clear();
    m_trial_first_vertex = m_mesh.vert_capacity(), m_trial_first_cell = m_mesh.tri_capacity();
    if (m_dump.is_open())
        m_dump_cells_before = m_dump_cells, m_dump_vertices_before = m_dump_vertices;
    for (const size_t f : fs)
        for (const size_t v : m_mesh.oriented_tri_vids(f)) m_trial_vertices.insert(v);
    m_cut_zone = m_trial_vertices;
}

// The trial's end: true if the cut is kept; undo: it is undone in any case.
bool Growth2d::trial_end(const bool gap, const bool undo)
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
    // the edge x was on the front before: in exactly one triangle of O
    const auto was = [&](const E2& x) {
        if (x[0] >= m_trial_first_vertex || x[1] >= m_trial_first_vertex) return false;
        size_t n = 0;
        for (const size_t f : m_trial_copy.v[x[0]].m_conn_tris)
            n += m_trial_copy.t[f].find(x[1]) >= 0 && m_trial_copy.fx[f].label != 0;
        return n == 1;
    };
    if (ok && !gap) {
        std::set<E2> es;
        std::vector<size_t> live;
        for (const size_t v : m_trial_vertices) {
            if (vertex_connectivity()[v].m_is_removed) continue;
            live.push_back(v);
            for (const size_t y : link(v))
                if (front_edge(v, y)) es.insert(ekey(v, y)), live.push_back(y);
        }
        for (const E2& e : es)
            if (ok && past_on_edge(e) >= m_trial_distance && !was(e)) ok = false;
        m_undone_deeper += !ok;
        if (ok) {
            for (const E2& e : es)
                if (ok && m_trial_vertex < 0 && e[0] < m_trial_first_vertex &&
                    e[1] >= m_trial_first_vertex && (P(e[0]) - P(e[1])).norm() < m_l_term)
                    ok = false;
            m_undone_short += !ok;
        }
        if (ok) {
            const std::set<size_t> now = folds_of(live);
            ok =
                std::includes(m_folds_before.begin(), m_folds_before.end(), now.begin(), now.end());
            m_undone_fold += !ok;
            if (ok) {
                for (const size_t v : live) m_folds_before.erase(v);
                m_folds_before.insert(now.begin(), now.end());
            }
        }
    }
    // The triangles at the vertices of the triangles at trial_vertices, before and after: an
    // edge's record is at its lowest triangle, which may be one ring further out.
    const auto ring = [&](const std::set<size_t>& vs) {
        std::set<size_t> fs;
        for (const size_t v : vs) {
            fs.insert(
                vertex_connectivity()[v].m_conn_tris.begin(),
                vertex_connectivity()[v].m_conn_tris.end());
            if (v < m_trial_first_vertex)
                fs.insert(
                    m_trial_copy.v[v].m_conn_tris.begin(),
                    m_trial_copy.v[v].m_conn_tris.end());
        }
        return fs;
    };
    std::set<size_t> vs = m_trial_vertices;
    for (const size_t f : ring(m_trial_vertices)) {
        for (size_t i = 0; i < 3; ++i) vs.insert(cell_connectivity()[f][i]);
        if (f < m_trial_first_cell)
            for (size_t i = 0; i < 3; ++i) vs.insert(m_trial_copy.t[f][i]);
    }
    const std::set<size_t> fs = ring(vs);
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
        for (const size_t f : fs) copy_cell(f, false);
        for (size_t f = m_trial_first_cell; f < m_mesh.tri_capacity(); ++f) copy_cell(f, false);
        if (m_dump.is_open()) {
            m_dump << m_trial_dump;
        }
        return true;
    }
    ++m_trials_undone;
    m_gap_memo.clear(); // found on the trial's mesh
    for (const size_t v : vs)
        if (v < m_trial_first_vertex) copy_vertex(v, true);
    for (const size_t f : fs)
        if (f < m_trial_first_cell) copy_cell(f, true);
    for (size_t v = m_trial_first_vertex; v < m_mesh.vert_capacity(); ++v) {
        m_component_memo.erase(v);
        vertex_connectivity()[v].m_conn_tris.clear();
        vertex_connectivity()[v].m_is_removed = true;
        copy_vertex(v, false);
    }
    for (size_t f = m_trial_first_cell; f < m_mesh.tri_capacity(); ++f) {
        cell_connectivity()[f].m_is_removed = true;
        copy_cell(f, false);
    }
    m_queue1.clear(), m_queue2.clear();
    if (m_dump.is_open())
        m_dump_cells = m_dump_cells_before, m_dump_vertices = m_dump_vertices_before;
    return false;
}

void Growth2d::trials()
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
                if (!unr && !skip_undone(id)) { // else: undone before, and no triangle
                    // at it has changed since
                    ++tries;
                    trial_begin(
                        m_mesh.get_one_ring_fids_for_vertex(v),
                        std::numeric_limits<double>::infinity());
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
                        again = true, ++kept, wide += size_t(att);
                        break;
                    }
                    for (const size_t w : m_trial_took) {
                        const std::vector<size_t> iw(size_t(att) + 1, w);
                        m_undone_cuts[iw] = cells_around(iw);
                    }
                }
                if (att == 0) continue;
                trial_begin(
                    m_mesh.get_one_ring_fids_for_vertex(v),
                    std::numeric_limits<double>::infinity());
                m_claimed_vs.clear();
                note_pre(v);
                m_dump_queue = "GAP", m_dump_op = m_batches + 1, m_dump_vertex = long(v);
                const bool cut = take(v, m_st, TAKE_GAP, m_claimed_vs);
                m_batches += cut;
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
