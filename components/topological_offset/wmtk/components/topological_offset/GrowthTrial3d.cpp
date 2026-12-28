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

SlotPool<TetMesh::VertexConnectivity>& Growth3d::kc_V()
{
    return m_mesh.*kc_members().first;
}

SlotPool<TetMesh::TetrahedronConnectivity>& Growth3d::kc_T()
{
    return m_mesh.*kc_members().second;
}

// The fold edges among es, read exactly as count_folds() reads one edge: the live front faces
// at it with a normal out of the band, exactly two of them, sorted by fold_test().
std::set<Growth3d::E2> Growth3d::nf_folds(const std::vector<E2>& es)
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

std::vector<size_t> Growth3d::kc_around(const std::vector<size_t>& x)
{
    std::vector<size_t> a;
    for (const size_t v : x)
        for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
            a.push_back(2 * t + size_t(inO_t(t)));
    return a;
}

bool Growth3d::kc_skip(const std::vector<size_t>& x)
{
    const auto it = m_kc_tried.find(x);
    if (it == m_kc_tried.end() || it->second != kc_around(x)) return false;
    ++m_kc_skipped;
    return true;
}

bool Growth3d::kc_was_tried(const std::vector<size_t>& x)
{
    const auto it = m_kc_tried.find(x);
    return it != m_kc_tried.end() && it->second == kc_around(x);
}

bool Growth3d::kc_left(const size_t v)
{ // a front vertex off the level set
    if (!inO_v(v) || vf(v).side == grow_exact::Side::OnLevelSet || held_i(v)) return false;
    for (const size_t tid : m_mesh.get_one_ring_tids_for_vertex(v))
        if (!inO_t(tid)) return true;
    return false;
}

template <class To, class From>
void Growth3d::kc_copy(To& to, const From& from, const size_t i)
{
    if (i >= from.size()) return;
    if (i >= to.size()) to.resize(i + 1);
    to[i] = from[i];
}

void Growth3d::kc_tet(const size_t t, const bool back)
{
    const auto cp1 = [&](auto& live, auto& kept, const size_t i) {
        if (back)
            kc_copy(live, kept, i);
        else
            kc_copy(kept, live, i);
    };
    if (back)
        kc_T()[t] = m_kc.t[t];
    else {
        if (t >= m_kc.t.size()) m_kc.t.resize(t + 1);
        m_kc.t[t] = kc_T()[t];
    }
    cp1(m_mesh.m_tet_attribute.m_attributes, m_kc.ta, t);
    for (size_t i = 0; i < 4; ++i) {
        cp1(m_mesh.m_face_attribute.m_attributes, m_kc.fa, 4 * t + i);
        cp1(m_mesh.m_face_extra.m_attributes, m_kc.fx, 4 * t + i);
    }
    for (size_t i = 0; i < 6; ++i) {
        cp1(m_mesh.m_edge_attribute.m_attributes, m_kc.ea, 6 * t + i);
        cp1(m_mesh.m_feature_edge_attribute.m_attributes, m_kc.ef, 6 * t + i);
    }
}

void Growth3d::kc_vtx(const size_t v, const bool back)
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

void Growth3d::kc_all()
{
    m_kc_off.clear();
    for (size_t v = 0; v < m_mesh.vert_capacity(); ++v) {
        kc_vtx(v, false);
        if (!kc_V()[v].m_is_removed && kc_left(v)) m_kc_off.insert(v);
    }
    for (size_t t = 0; t < m_mesh.tet_capacity(); ++t) kc_tet(t, false);
}

double Growth3d::kc_far(const E2& e)
{
    if (const auto it = m_kc_far_memo.find(e); it != m_kc_far_memo.end()) return it->second;
    double d = 0;
    if (cu_edge(e, true)) std::tie(d, m_kc_far_t[e]) = kc_top(e);
    if (const CuCut& k = cu_edge(e, false))
        d = std::max(d, std::abs(dist_at(to_double(k->point)) - m_delta));
    return m_kc_far_memo[e] = d;
}

double Growth3d::kc_far_f(const F3& f)
{
    const CuTri k = cu_tri(f);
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


std::vector<Growth3d::E2> Growth3d::kc_front_edges(const std::vector<size_t>& vs)
{
    std::set<E2> es;
    for (const size_t v : vs)
        if (!kc_V()[v].m_is_removed)
            for (const F3& f : front_faces_at(v))
                for (const E2& e : edges_of_face(f)) es.insert(e);
    return std::vector<E2>(es.begin(), es.end());
}

std::set<Growth3d::E2> Growth3d::kc_folds_of(const std::vector<E2>& es)
{ // where the level set can be reached
    std::set<E2> f = nf_folds(es);
    for (auto it = f.begin(); it != f.end();) {
        bool forb = false;
        for (const size_t v : *it)
            for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
                forb = forb || un_forb(t) || (un_open(t) && un_gap(t) == 2);
        it = forb ? f.erase(it) : std::next(it);
    }
    return f;
}

void Growth3d::kc_all_folds()
{
    std::vector<size_t> all(m_mesh.vert_capacity());
    std::iota(all.begin(), all.end(), size_t(0));
    m_un_t.clear();
    m_kc_folds = kc_folds_of(kc_front_edges(all));
}

void Growth3d::kc_begin(const std::vector<size_t>& ts, const double d)
{
    m_kc_d = d;
    m_kc_on = true;
    m_kc_vs.clear(), m_kc_dump.clear();
    m_kc_v0 = m_mesh.vert_capacity(), m_kc_t0 = m_mesh.tet_capacity();
    if (m_od_o.is_open()) m_kc_od_t = m_od_t, m_kc_od_v = m_od_v;
    for (const size_t t : ts)
        for (const size_t v : m_mesh.oriented_tet_vids(t)) m_kc_vs.insert(v);
    m_kc_zone = m_kc_vs;
}

// The trial's end: true if the cut is kept; undo: it is undone in any case.
bool Growth3d::kc_end(const bool gap, const bool undo)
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
    // the simplex x was on the front before: a tet of O and one that is not at it
    const auto was = [&](const std::vector<size_t>& x) {
        for (const size_t v : x)
            if (v >= m_kc_v0) return false;
        bool in = false, out = false;
        for (const size_t t : m_kc.v[x[0]].m_conn_tets) {
            const auto& q = m_kc.t[t].m_indices;
            if (!std::all_of(x.begin(), x.end(), [&](const size_t v) {
                    return std::find(q.begin(), q.end(), v) != q.end();
                }))
                continue;
            (m_kc.ta[t].label != 0 ? in : out) = true;
        }
        return in && out;
    };
    if (ok && !gap) {
        std::set<E2> es;
        std::set<F3> fs;
        for (const size_t v : m_kc_vs)
            if (!kc_V()[v].m_is_removed)
                for (const F3& f : front_faces_at(v)) {
                    fs.insert(f);
                    for (const E2& e : edges_of_face(f)) es.insert(e);
                }
        for (const E2& e : es)
            if (ok && kc_far(e) >= m_kc_d && !was({e[0], e[1]})) ok = false;
        for (const F3& f : fs)
            if (ok && kc_far_f(f) >= m_kc_d && !was({f[0], f[1], f[2]})) ok = false;
        m_kc_deep_n += !ok;
        if (ok) {
            for (const E2& e : es)
                if (ok && m_kc_s < 0 && e[0] < m_kc_v0 && e[1] >= m_kc_v0 &&
                    (P(e[0]) - P(e[1])).norm() < m_l_term)
                    ok = false;
            m_kc_short_n += !ok;
        }
        if (ok) {
            const std::vector<E2> ev(es.begin(), es.end());
            const std::set<E2> now = kc_folds_of(ev);
            ok = std::includes(m_kc_folds.begin(), m_kc_folds.end(), now.begin(), now.end());
            m_kc_fold_n += !ok;
            if (ok) {
                for (const E2& e : ev) m_kc_folds.erase(e);
                m_kc_folds.insert(now.begin(), now.end());
            }
        }
    }
    // The tets at the vertices of the tets at kc_vs, before and after: an edge's
    // and a face's record is at its lowest tet, which may be one ring further out.
    const auto ring = [&](const std::set<size_t>& vs) {
        std::set<size_t> ts;
        for (const size_t v : vs) {
            ts.insert(kc_V()[v].m_conn_tets.begin(), kc_V()[v].m_conn_tets.end());
            if (v < m_kc_v0) ts.insert(m_kc.v[v].m_conn_tets.begin(), m_kc.v[v].m_conn_tets.end());
        }
        return ts;
    };
    std::set<size_t> vs = m_kc_vs;
    for (const size_t t : ring(m_kc_vs)) {
        for (int i = 0; i < 4; ++i) vs.insert(kc_T()[t][size_t(i)]);
        if (t < m_kc_t0)
            for (int i = 0; i < 4; ++i) vs.insert(m_kc.t[t][size_t(i)]);
    }
    const std::set<size_t> ts = ring(vs);
    if (ok) {
        ++m_kc_kept;
        for (const size_t v : vs) {
            kc_vtx(v, false);
            if (m_kc_off.count(v) && (kc_V()[v].m_is_removed || !kc_left(v))) m_kc_off.erase(v);
            if (gap && !kc_V()[v].m_is_removed && kc_left(v)) m_kc_off.insert(v);
        }
        m_kc_off.insert(nearer.begin(), nearer.end());
        for (const size_t t : ts) kc_tet(t, false);
        for (size_t t = m_kc_t0; t < m_mesh.tet_capacity(); ++t) kc_tet(t, false);
        if (m_od_o.is_open()) {
            m_od_o << m_kc_dump;
        }
        return true;
    }
    ++m_kc_undone;
    m_un_t.clear(); // found on the trial's mesh
    for (const size_t v : vs)
        if (v < m_kc_v0) kc_vtx(v, true);
    for (const size_t t : ts)
        if (t < m_kc_t0) kc_tet(t, true);
    for (size_t v = m_kc_v0; v < m_mesh.vert_capacity(); ++v) {
        kc_V()[v].m_conn_tets.clear();
        kc_V()[v].m_is_removed = true;
        kc_vtx(v, false);
    }
    for (size_t t = m_kc_t0; t < m_mesh.tet_capacity(); ++t) {
        kc_T()[t].m_is_removed = true;
        kc_tet(t, false);
    }
    m_queue1.clear(), m_queue2.clear();
    m_od_cuts.clear();
    if (m_od_o.is_open()) m_od_t = m_kc_od_t, m_od_v = m_kc_od_v;
    return false;
}

void Growth3d::trials()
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
                if (!unr && !kc_skip(id)) { // else: undone before, and no tet at it
                                            // has changed since
                    ++tries;
                    kc_begin(tids_at(v), std::numeric_limits<double>::infinity());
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
                        again = true, ++kept, wide += att;
                        break;
                    }
                    for (const size_t w : m_kc_took) {
                        const std::vector<size_t> iw(size_t(att) + 1, w);
                        m_kc_tried[iw] = kc_around(iw);
                    }
                }
                if (att == 0) continue;
                kc_begin(tids_at(v), std::numeric_limits<double>::infinity());
                m_claimed_vs.clear();
                note_pre(v);
                const bool cut = take(v, m_st, TAKE_GAP, m_claimed_vs);
                if (cut) od_ev("GAP", ++m_batches, long(v), "operation");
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
