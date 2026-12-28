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
// As 3D's (TOpsGrow3d.cpp).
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

SlotPool<TriMesh::VertexConnectivity>& Growth2d::kc_V()
{
    return m_mesh.*kc_members_2d().first;
}

SlotPool<TriMesh::TriangleConnectivity>& Growth2d::kc_T()
{
    return m_mesh.*kc_members_2d().second;
}

// The fold vertices among vs, read exactly as count_folds() reads one vertex: the live front
// edges at it with a normal out of the band, exactly two of them, sorted by fold_test().
std::set<size_t> Growth2d::nf_folds(const std::vector<size_t>& vs)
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

std::vector<size_t> Growth2d::kc_around(const std::vector<size_t>& x)
{
    std::vector<size_t> a;
    for (const size_t v : x)
        for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v))
            a.push_back(2 * f + size_t(inO_f(f)));
    return a;
}

bool Growth2d::kc_skip(const std::vector<size_t>& x)
{
    const auto it = m_kc_tried.find(x);
    if (it == m_kc_tried.end() || it->second != kc_around(x)) return false;
    ++m_kc_skipped;
    return true;
}

bool Growth2d::kc_left(const size_t v)
{ // a front vertex off the level set
    if (!inO_v(v) || vf(v).side == grow_exact::Side::OnLevelSet || held_i(v)) return false;
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v))
        if (!inO_f(f)) return true;
    return false;
}

template <class To, class From>
void Growth2d::kc_copy(To& to, const From& from, const size_t i)
{
    if (i >= from.size()) return;
    if (i >= to.size()) to.resize(i + 1);
    to[i] = from[i];
}

void Growth2d::kc_tri(const size_t f, const bool back)
{
    const auto cp1 = [&](auto& live, auto& kept, const size_t i) {
        if (back)
            kc_copy(live, kept, i);
        else
            kc_copy(kept, live, i);
    };
    if (back)
        kc_T()[f] = m_kc.t[f];
    else {
        if (f >= m_kc.t.size()) m_kc.t.resize(f + 1);
        m_kc.t[f] = kc_T()[f];
    }
    cp1(m_mesh.m_face_attribute.m_attributes, m_kc.fa, f);
    cp1(m_mesh.m_face_extra.m_attributes, m_kc.fx, f);
    for (size_t i = 0; i < 3; ++i) {
        cp1(m_mesh.m_edge_attribute.m_attributes, m_kc.ea, 3 * f + i);
        cp1(m_mesh.m_edge_extra.m_attributes, m_kc.ex, 3 * f + i);
    }
}

void Growth2d::kc_vtx(const size_t v, const bool back)
{
    if (back) {
        kc_V()[v] = m_kc.v[v];
        m_mesh.m_vertex_attribute.m_attributes[v] = m_kc.va[v];
        m_mesh.m_vertex_extra.m_attributes[v] = m_kc.vx[v];
        return;
    }
    if (v >= m_kc.v.size()) m_kc.v.resize(v + 1);
    m_kc.v[v] = kc_V()[v];
    kc_copy(m_kc.va, m_mesh.m_vertex_attribute.m_attributes, v);
    kc_copy(m_kc.vx, m_mesh.m_vertex_extra.m_attributes, v);
}

void Growth2d::kc_all()
{
    m_kc_off.clear();
    for (size_t v = 0; v < m_mesh.vert_capacity(); ++v) {
        kc_vtx(v, false);
        if (!kc_V()[v].m_is_removed && kc_left(v)) m_kc_off.insert(v);
    }
    for (size_t f = 0; f < m_mesh.tri_capacity(); ++f) kc_tri(f, false);
}

double Growth2d::kc_far(const E2& e)
{
    if (const auto it = m_kc_far_memo.find(e); it != m_kc_far_memo.end()) return it->second;
    double d = 0;
    const CrT t = cr_test(e);
    const auto at = [&](const Rational& x) {
        const double y = x.to_double();
        return std::abs(dist_at(P(e[0]) + y * (P(e[1]) - P(e[0]))) - m_delta);
    };
    if (t.rule == 2) {
        std::tie(d, m_kc_far_t[e]) = kc_top(e);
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
    return m_kc_far_memo[e] = d;
}

std::set<size_t> Growth2d::kc_folds_of(const std::vector<size_t>& vs)
{ // as 3D's
    std::set<size_t> f = nf_folds(vs);
    for (auto it = f.begin(); it != f.end();) {
        bool forb = false;
        for (const size_t t : m_mesh.get_one_ring_fids_for_vertex(*it))
            forb = forb || un_forb(t) || (un_open(t) && un_gap(t) == 2);
        it = forb ? f.erase(it) : std::next(it);
    }
    return f;
}

std::vector<size_t> Growth2d::kc_live()
{
    std::vector<size_t> all;
    for (const Tuple& t : m_mesh.get_vertices()) all.push_back(t.vid(m_mesh));
    return all;
}

void Growth2d::kc_all_folds()
{
    m_un_t.clear();
    m_kc_folds = kc_folds_of(kc_live());
}

void Growth2d::kc_begin(const std::vector<size_t>& fs, const double d)
{
    m_kc_d = d;
    m_kc_on = true;
    m_kc_vs.clear(), m_kc_dump.clear();
    m_kc_v0 = m_mesh.vert_capacity(), m_kc_t0 = m_mesh.tri_capacity();
    if (m_od_o.is_open()) m_kc_od_f = m_od_f, m_kc_od_v = m_od_v;
    for (const size_t f : fs)
        for (const size_t v : m_mesh.oriented_tri_vids(f)) m_kc_vs.insert(v);
    m_kc_zone = m_kc_vs;
}

// The trial's end: true if the cut is kept; undo: it is undone in any case.
bool Growth2d::kc_end(const bool gap, const bool undo)
{
    m_kc_on = false;
    for (size_t v = m_kc_v0; v < m_mesh.vert_capacity(); ++v) m_kc_vs.insert(v);
    bool ok = !undo;
    m_un_t.clear();
    std::vector<size_t> nearer; // the vertices it leaves
    for (const size_t v : m_kc_vs)
        if (ok && !kc_V()[v].m_is_removed && !m_kc_off.count(v) && kc_left(v) && !unreachable(v)) {
            ok = m_kc_s >= 0 && std::abs(dist(v) - m_delta) <= m_kc_s_off - m_tol;
            nearer.push_back(v);
        }
    if (ok && m_kc_s >= 0 && !kc_V()[size_t(m_kc_s)].m_is_removed && kc_left(size_t(m_kc_s)) &&
        !unreachable(size_t(m_kc_s)))
        ok = false;
    m_kc_far_n += !ok && !undo;
    if (gap) ok = true;
    // the edge x was on the front before: in exactly one triangle of O
    const auto was = [&](const E2& x) {
        if (x[0] >= m_kc_v0 || x[1] >= m_kc_v0) return false;
        size_t n = 0;
        for (const size_t f : m_kc.v[x[0]].m_conn_tris)
            n += m_kc.t[f].find(x[1]) >= 0 && m_kc.fx[f].label != 0;
        return n == 1;
    };
    if (ok && !gap) {
        std::set<E2> es;
        std::vector<size_t> live;
        for (const size_t v : m_kc_vs) {
            if (kc_V()[v].m_is_removed) continue;
            live.push_back(v);
            for (const size_t y : link(v))
                if (front_edge(v, y)) es.insert(ekey(v, y)), live.push_back(y);
        }
        for (const E2& e : es)
            if (ok && kc_far(e) >= m_kc_d && !was(e)) ok = false;
        m_kc_deep_n += !ok;
        if (ok) {
            for (const E2& e : es)
                if (ok && m_kc_s < 0 && e[0] < m_kc_v0 && e[1] >= m_kc_v0 &&
                    (P(e[0]) - P(e[1])).norm() < m_l_term)
                    ok = false;
            m_kc_short_n += !ok;
        }
        if (ok) {
            const std::set<size_t> now = kc_folds_of(live);
            ok = std::includes(m_kc_folds.begin(), m_kc_folds.end(), now.begin(), now.end());
            m_kc_fold_n += !ok;
            if (ok) {
                for (const size_t v : live) m_kc_folds.erase(v);
                m_kc_folds.insert(now.begin(), now.end());
            }
        }
    }
    // The triangles at the vertices of the triangles at kc_vs, before and after: an
    // edge's record is at its lowest triangle, which may be one ring further out.
    const auto ring = [&](const std::set<size_t>& vs) {
        std::set<size_t> fs;
        for (const size_t v : vs) {
            fs.insert(kc_V()[v].m_conn_tris.begin(), kc_V()[v].m_conn_tris.end());
            if (v < m_kc_v0) fs.insert(m_kc.v[v].m_conn_tris.begin(), m_kc.v[v].m_conn_tris.end());
        }
        return fs;
    };
    std::set<size_t> vs = m_kc_vs;
    for (const size_t f : ring(m_kc_vs)) {
        for (size_t i = 0; i < 3; ++i) vs.insert(kc_T()[f][i]);
        if (f < m_kc_t0)
            for (size_t i = 0; i < 3; ++i) vs.insert(m_kc.t[f][i]);
    }
    const std::set<size_t> fs = ring(vs);
    if (ok) {
        ++m_kc_kept;
        for (const size_t v : vs) {
            kc_vtx(v, false);
            if (m_kc_off.count(v) && (kc_V()[v].m_is_removed || !kc_left(v))) m_kc_off.erase(v);
            if (gap && !kc_V()[v].m_is_removed && kc_left(v)) m_kc_off.insert(v);
        }
        m_kc_off.insert(nearer.begin(), nearer.end());
        for (const size_t f : fs) kc_tri(f, false);
        for (size_t f = m_kc_t0; f < m_mesh.tri_capacity(); ++f) kc_tri(f, false);
        if (m_od_o.is_open()) {
            m_od_o << m_kc_dump;
        }
        return true;
    }
    ++m_kc_undone;
    m_un_t.clear(); // found on the trial's mesh
    for (const size_t v : vs)
        if (v < m_kc_v0) kc_vtx(v, true);
    for (const size_t f : fs)
        if (f < m_kc_t0) kc_tri(f, true);
    for (size_t v = m_kc_v0; v < m_mesh.vert_capacity(); ++v) {
        m_un_c.erase(v);
        kc_V()[v].m_conn_tris.clear();
        kc_V()[v].m_is_removed = true;
        kc_vtx(v, false);
    }
    for (size_t f = m_kc_t0; f < m_mesh.tri_capacity(); ++f) {
        kc_T()[f].m_is_removed = true;
        kc_tri(f, false);
    }
    m_queue1.clear(), m_queue2.clear();
    if (m_od_o.is_open()) m_od_f = m_kc_od_f, m_od_v = m_kc_od_v;
    return false;
}

void Growth2d::trials()
{
    const size_t n0 = m_kc_off.size();
    size_t tries = 0, kept = 0, gaps = 0, wide = 0;
    for (bool again = true; again && !m_stopped;) {
        again = false;
        std::vector<std::pair<double, size_t>> L;
        for (const size_t v : m_kc_off) L.emplace_back(-std::abs(dist(v) - m_delta), v);
        std::sort(L.begin(), L.end());
        m_un_t.clear();
        for (const auto& [d, v] : L) {
            const bool unr = unreachable(v); // no try, a gap cut only if due
            if (unr && !breaks_c(v)) continue;
            for (int att = unr ? 1 : 0; att < 2 && !m_stopped && m_kc_off.count(v); ++att) {
                const std::vector<size_t> id(size_t(att) + 1,
                                             v); // {v}, {v, v}: its two tries
                if (!unr && !kc_skip(id)) { // else: undone before, and no triangle
                                            // at it has changed since
                    ++tries;
                    kc_begin(
                        m_mesh.get_one_ring_fids_for_vertex(v),
                        std::numeric_limits<double>::infinity());
                    m_kc_s = long(v);
                    m_kc_s_off = std::abs(dist(v) - m_delta);
                    m_kc_wide = att == 1;
                    m_kc_took = {v};
                    m_queue1.insert(key(v));
                    swp_passes();
                    m_kc_wide = false;
                    const bool ok = kc_end();
                    m_kc_s = -1;
                    if (ok) {
                        again = true, ++kept, wide += size_t(att);
                        break;
                    }
                    for (const size_t w : m_kc_took) {
                        const std::vector<size_t> iw(size_t(att) + 1, w);
                        m_kc_tried[iw] = kc_around(iw);
                    }
                }
                if (att == 0) continue;
                kc_begin(
                    m_mesh.get_one_ring_fids_for_vertex(v),
                    std::numeric_limits<double>::infinity());
                m_claimed_vs.clear();
                note_pre(v);
                m_od_queue = "GAP", m_od_op = m_batches + 1, m_od_s = long(v);
                const bool cut = take(v, m_st, TAKE_GAP, m_claimed_vs);
                m_batches += cut;
                kc_end(true);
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
        m_kc_off.size());
}

} // namespace wmtk::components::topological_offset
