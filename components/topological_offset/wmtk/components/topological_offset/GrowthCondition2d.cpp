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

namespace wmtk::components::topological_offset {

// The tracked features: TrackedFeatures.hpp (the key and name helpers, shared with 3D).
int TopoOffsetTriMesh::tracked_feature_f(TrackedFeatures& tf, const size_t fid)
{
    const auto s = tf_cell_set(tf, m_face_attribute[fid].tags);
    FKey key{0};
    put_set(key, s);
    return tf_id(tf, key, 2, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
}

int TopoOffsetTriMesh::tracked_feature_e(TrackedFeatures& tf, const size_t a, const size_t b)
{
    std::set<std::vector<int64_t>> sides;
    const auto fids = get_incident_fids_for_edge(a, b);
    for (const size_t fid : fids) sides.insert(tf_cell_set(tf, m_face_attribute[fid].tags));
    if (fids.size() < 2) sides.insert({-1});
    std::vector<int64_t> tags;
    for (const int64_t id : edge_own_tags_held(get_tuple_from_edge(simplex::Edge(a, b)))) {
        if (!tf.skip.count(id)) tags.push_back(id);
    }
    if (tags.empty() && sides.size() == 1) {
        FKey key{0};
        put_set(key, *sides.begin());
        const auto s = *sides.begin();
        return tf_id(tf, key, 2, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
    }
    FKey key{1};
    put_set(key, tags);
    key.push_back(int64_t(sides.size()));
    for (const auto& s : sides) put_set(key, s);
    return tf_id(tf, key, 1, [&] {
        return "curve " +
               (tags.empty() ? std::string() : tf_set_name(m_tag_id_to_name, tags) + " in ") +
               tf_names_of(m_tag_id_to_name, sides, " | ");
    });
}

int TopoOffsetTriMesh::tracked_feature_v(TrackedFeatures& tf, const size_t v)
{
    std::vector<int64_t> pts;
    for (const auto& [id, bit] : m_point_tag_bit) {
        if (vertex_has_point(v, bit) && !tf.skip.count(id)) pts.push_back(id);
    }
    std::sort(pts.begin(), pts.end());
    std::set<std::vector<int64_t>> around;
    std::set<int64_t> etags;
    std::set<int> curves;
    int n = 0, region = -1;
    for (const Tuple& e : get_one_ring_edges_for_vertex(v)) {
        const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
        const int fe = tracked_feature_e(tf, a, b);
        const auto fids = get_incident_fids_for_edge(a, b);
        for (const size_t fid : fids) around.insert(tf_cell_set(tf, m_face_attribute[fid].tags));
        if (fids.size() < 2) around.insert({-1});
        if (tf.dims[size_t(fe)] == 1) {
            ++n;
            curves.insert(fe);
            for (const int64_t id : edge_own_tags_held(e)) {
                if (!tf.skip.count(id)) etags.insert(id);
            }
        } else {
            region = fe;
        }
    }
    if (pts.empty() && n == 0 && region >= 0) return region;
    if (pts.empty() && n == 2 && curves.size() == 1) return *curves.begin();
    const std::vector<int64_t> et(etags.begin(), etags.end());
    FKey key{2};
    put_set(key, pts);
    key.push_back(int64_t(around.size()));
    for (const auto& s : around) put_set(key, s);
    put_set(key, et);
    key.push_back(n == 1 ? 1 : 0);
    return tf_id(tf, key, 0, [&] {
        return "point " + (pts.empty() ? std::string() : tf_set_name(m_tag_id_to_name, pts) + " ") +
               "at " + tf_names_of(m_tag_id_to_name, around, ", ") +
               (et.empty() ? std::string() : "; curves " + tf_set_name(m_tag_id_to_name, et)) +
               (n == 1 ? " (end)" : "");
    });
}

std::vector<size_t> Growth2d::link(const size_t s)
{
    std::set<size_t> ring;
    for (const size_t fid : m_mesh.get_one_ring_fids_for_vertex(s)) {
        for (const size_t u : m_mesh.oriented_tri_vids(fid)) {
            if (u != s) ring.insert(u);
        }
    }
    return std::vector<size_t>(ring.begin(), ring.end());
}

void Growth2d::sync()
{
    while (m_forbidden.size() < m_tfs.names.size())
        m_forbidden.push_back(m_forbid_names.count(m_tfs.names[m_forbidden.size()]) ? 1 : 0);
}

template <class M, class K, class R>
int Growth2d::memo(M& m, const K& key, const R& read)
{
    const auto it = m.find(key);
    if (it != m.end()) return it->second;
    const int id = read();
    sync();
    m.emplace(key, id);
    return id;
}

int Growth2d::feature_f(const size_t fid)
{
    const auto t = m_mesh.oriented_tri_vids(fid);
    std::array<size_t, 3> key{{t[0], t[1], t[2]}};
    std::sort(key.begin(), key.end());
    return memo(m_memo_f, key, [&] { return m_mesh.tracked_feature_f(m_tfs, fid); });
}

int Growth2d::feature_e(const size_t a, const size_t b)
{
    const std::array<size_t, 2> key{{std::min(a, b), std::max(a, b)}};
    return memo(m_memo_e, key, [&] { return m_mesh.tracked_feature_e(m_tfs, a, b); });
}

int Growth2d::feature_v(const size_t v)
{
    return memo(m_memo_v, v, [&] { return m_mesh.tracked_feature_v(m_tfs, v); });
}

bool Growth2d::allowed_face(const size_t fid)
{
    const int id = feature_f(fid);
    return m_forbidden[size_t(id)] == 0;
}

bool Growth2d::allowed_edge(const size_t a, const size_t b)
{
    const int id = feature_e(a, b);
    return m_forbidden[size_t(id)] == 0;
}

bool Growth2d::allowed_vertex(const size_t v)
{
    const int id = feature_v(v);
    return m_forbidden[size_t(id)] == 0;
}

// Framework (Uday 12-17): forbidding governs claims only. A take claims only simplices of
// D(s), every face allowed, a vertex included; I may hold forbidden simplices (a forbidden
// curve on A's boundary is in O from the start). Whether claimed triangle fid (label 2) has a
// face its band forbids, a vertex included, by the config's permission (allowed_*(); not
// the self-touch clause, which is relative to a take vertex). R3 keeps the same rule (the (C)
// check below), and the round's log counts these triangles. As 3D's, with triangles.
bool Growth2d::claimed_forbidden(const size_t fid)
{
    if (m_mesh.m_face_extra[fid].label != 2) return false;
    if (!allowed_face(fid)) return true;
    const auto t = m_mesh.oriented_tri_vids(fid);
    for (size_t j = 0; j < 3; ++j) {
        if (!allowed_edge(t[j], t[(j + 1) % 3]) || !allowed_vertex(t[j])) return true;
    }
    return false;
}

size_t Growth2d::forbidden_in_O()
{
    size_t n = 0;
    for (const size_t fid : all_fids()) n += claimed_forbidden(fid) ? 1 : 0;
    return n;
}

Growth2d::GdLink Growth2d::gd_link(const size_t s)
{
    GdLink r;
    for (const size_t fid : m_mesh.get_one_ring_fids_for_vertex(s)) {
        GdE e{{0, 0}};
        size_t i = 0;
        for (const size_t u : m_mesh.oriented_tri_vids(fid))
            if (u != s && i < 2) e[i++] = u;
        std::sort(e.begin(), e.end());
        r[fid] = e;
    }
    return r;
}

// All of L: the link edges, and at s on dOmega two edges outside the domain, forbidden, that
// join the ends of the arc (the vertices in one link edge) to one more vertex. Why: on the arc
// alone, the test below refuses an X in its middle, whose complement is two pieces there and
// one piece on the circle.
std::set<Growth2d::GdE> Growth2d::gd_circle(const GdLink& lk)
{
    const size_t outside = size_t(-1); // no vertex of the mesh
    std::set<GdE> A;
    std::map<size_t, size_t> n;
    for (const auto& [f, e] : lk) {
        A.insert(e);
        ++n[e[0]];
        ++n[e[1]];
    }
    for (const auto& [v, k] : n)
        if (k == 1) A.insert(GdE{{v, outside}});
    return A;
}

// T connected through shared vertices
bool Growth2d::gd_conn(const std::vector<GdE>& T)
{
    if (T.empty()) return true;
    std::vector<size_t> p(T.size());
    std::iota(p.begin(), p.end(), size_t(0));
    const std::function<size_t(size_t)> r = [&](const size_t i) {
        return p[i] == i ? i : (p[i] = r(p[i]));
    };
    std::map<size_t, size_t> first;
    for (size_t i = 0; i < T.size(); ++i)
        for (const size_t v : T[i]) {
            const auto [it, ins] = first.insert({v, i});
            if (!ins) p[r(i)] = r(it->second);
        }
    size_t n = 0;
    for (size_t i = 0; i < T.size(); ++i) n += r(i) == i;
    return n == 1;
}

// The manifold rule (ball), the arc test: X a subset of A (A: all of L)
bool Growth2d::gd_arc(const std::set<GdE>& X, const std::set<GdE>& A)
{
    if (X.size() == A.size()) return true;
    if (X.empty()) return false;
    const std::vector<GdE> xv(X.begin(), X.end());
    std::vector<GdE> cv;
    for (const GdE& e : A)
        if (!X.count(e)) cv.push_back(e);
    return gd_conn(xv) && gd_conn(cv);
}

// Task LINKS2D (12-22): the manuscript's manifold rule (links) and meeting set
// (main.tex, sec:onedim and thm:meeting) on every local growth operation, claim or give-up.
// S and L are O before and after the operation, S the smaller (claim: S before; give-up: S
// after); C the changed triangles with their faces. The operation is made only if
//  - the manifold rule (links): in S and in L, for every vertex v of C, Lk_O(v) is an arc, the
//    whole circle, or empty, and empty only if v is not in O or is a point of I in no triangle
//    of O. Lk_O(v) holds the link edges of the triangles of O at v and every vertex x with the
//    edge (v, x) in O; such an x in no link edge (an edge of O in no triangle of O) is a point,
//    which is not a 1-ball: the rule refuses. Failure that motivated it: a give-up at s
//    that passes at s and turns the link of another vertex into two arcs (a strip one
//    triangle thick, give up (0,0),(1,0),(0,1) at s = (0,0): the link of (0,1) splits).
//  - unless O may touch itself (self_touch), the meeting set C n S is contractible: the
//    inclusion of S in L is then a homotopy equivalence (Theorem 3, thm:meeting). In 2D C n S
//    holds no triangle, so it is a graph: contractible iff non-empty, connected and
//    V - E = 1. Failure that motivated it: the give-up of the two triangles on the edge from s
//    across that strip splits O while every link stays an arc.
// The full test runs on every operation, claims included (no shortcut at s: it is exact only
// when O satisfies the manifold rule everywhere before, which inputs with curves of I break).
// The test reads the two states only; the state after is an overlay of the changed labels on
// the current ones (LkState), and what is written is exactly that state. Lk_O(v) for v != s
// reads Cl St(v), one ring outside Cl St(s), and writes nothing there.
// "The topological offset does not use the option of partial operations (Implementation): each
// claim and each give-up of the offset growth operation is made in full or not at all"
// (main.tex, sec:offset): a refused set changes nothing.
bool Growth2d::low_e(const size_t a, const size_t b)
{
    if (m_mesh.m_edge_extra[eid_of(a, b)].label != 1) return false;
    for (const size_t f : m_mesh.get_incident_fids_for_edge(a, b))
        if (m_mesh.m_face_extra[f].label == 1) return false;
    return true;
}

bool Growth2d::low_v(const size_t v)
{
    if (m_mesh.m_vertex_extra[v].label != 1) return false;
    for (const size_t y : link(v))
        if (low_e(v, y)) return true;
    return false;
}

Growth2d::GdE Growth2d::lk_ekey(const size_t a, const size_t b)
{
    return GdE{{std::min(a, b), std::max(a, b)}};
}

bool Growth2d::ov_f(const LkState& o, const size_t f)
{
    return o.f_on.count(f) > 0 || (inO_f(f) && o.f_off.count(f) == 0);
}

bool Growth2d::ov_e(const LkState& o, const size_t a, const size_t b)
{
    const GdE e = lk_ekey(a, b);
    return o.e_on.count(e) > 0 || (inO_e(a, b) && o.e_off.count(e) == 0);
}

bool Growth2d::ov_v(const LkState& o, const size_t v)
{
    return o.v_on.count(v) > 0 || (inO_v(v) && o.v_off.count(v) == 0);
}

// Lk_{O_k}(v) in state o: 0 empty, 1 an arc or the circle, 2 neither.
int Growth2d::lk_shape(const LkState& o, const size_t v)
{
    const GdLink lk = gd_link(v);
    std::set<GdE> X;
    for (const auto& [f, e] : lk)
        if (ov_f(o, f)) X.insert(e);
    return X.empty() ? 0 : gd_arc(X, gd_circle(lk)) ? 1 : 2;
}

// The manifold rule (links) at v in state o: Lk_{O_k}(v) is empty, an arc or the circle; every
// vertex of I_{<k} passes.
bool Growth2d::lk_rule2(const LkState& o, const size_t v)
{
    return low_v(v) || lk_shape(o, v) != 2;
}

// The meeting set C n S of the changed triangles T, S as an overlay: no triangle of T is in S,
// so C n S is a graph; contractible iff non-empty, connected and V - E = 1.
bool Growth2d::lk_meet(const std::vector<size_t>& T, const LkState& S)
{
    std::set<size_t> vs;
    std::set<GdE> es;
    for (const size_t f : T) {
        const auto t = m_mesh.oriented_tri_vids(f);
        for (size_t i = 0; i < 3; ++i) {
            if (ov_v(S, t[i])) vs.insert(t[i]);
            if (ov_e(S, t[i], t[(i + 1) % 3])) es.insert(lk_ekey(t[i], t[(i + 1) % 3]));
        }
    }
    if (vs.empty() || vs.size() != es.size() + 1) return false;
    std::map<size_t, size_t> p;
    for (const size_t v : vs) p[v] = v;
    const std::function<size_t(size_t)> r = [&](const size_t i) {
        return p[i] == i ? i : (p[i] = r(p[i]));
    };
    for (const GdE& e : es) p[r(e[0])] = r(e[1]);
    size_t n = 0;
    for (const size_t v : vs) n += r(v) == v;
    return n == 1;
}

// The state after the operation at s that changes the triangles T. Claim:
// T and their faces not in O (the take's claim(); under Rule 1 nothing else is claimed).
// Give-up: T; each edge (s, y) and s when no triangle of O is left on them (release_at()'s
// writes); Rule 1 (purity): each link edge of T with label 2 and no triangle of O left, each
// link vertex of T with label 2 and no triangle or edge of O left. Label 1 (I) never leaves
// (release_at() throws on it).
Growth2d::LkState Growth2d::lk_after(const size_t s, const std::vector<size_t>& T, const bool claim)
{
    LkState o;
    if (claim) {
        for (const size_t f : T) {
            o.f_on.insert(f);
            const auto t = m_mesh.oriented_tri_vids(f);
            for (size_t i = 0; i < 3; ++i) {
                if (!ov_v(o, t[i])) o.v_on.insert(t[i]);
                if (!ov_e(o, t[i], t[(i + 1) % 3])) o.e_on.insert(lk_ekey(t[i], t[(i + 1) % 3]));
            }
        }
        return o;
    }
    for (const size_t f : T) {
        o.f_on.erase(f);
        if (inO_f(f)) o.f_off.insert(f);
    }
    const auto off_e = [&](const size_t a, const size_t b) {
        o.e_on.erase(lk_ekey(a, b));
        if (inO_e(a, b) && m_mesh.m_edge_extra[eid_of(a, b)].label != 1)
            o.e_off.insert(lk_ekey(a, b));
    };
    const auto off_v = [&](const size_t v) {
        o.v_on.erase(v);
        if (inO_v(v) && m_mesh.m_vertex_extra[v].label != 1) o.v_off.insert(v);
    };
    bool s_left = true;
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(s)) s_left = s_left && !ov_f(o, f);
    for (const size_t y : link(s)) {
        if (!ov_e(o, s, y)) continue;
        bool kept = false;
        for (const size_t f : m_mesh.get_incident_fids_for_edge(s, y)) kept = kept || ov_f(o, f);
        if (!kept) off_e(s, y);
    }
    if (s_left) off_v(s);
    std::set<GdE> le;
    std::set<size_t> lv;
    for (const size_t f : T) {
        GdE e{{0, 0}};
        size_t i = 0;
        for (const size_t u : m_mesh.oriented_tri_vids(f))
            if (u != s && i < 2) e[i++] = u;
        std::sort(e.begin(), e.end());
        le.insert(e);
        lv.insert(e.begin(), e.end());
    }
    for (const GdE& e : le) {
        if (m_mesh.m_edge_extra[eid_of(e[0], e[1])].label != 2 || !ov_e(o, e[0], e[1])) continue;
        bool kept = false;
        for (const size_t f : m_mesh.get_incident_fids_for_edge(e[0], e[1]))
            kept = kept || ov_f(o, f);
        if (!kept) off_e(e[0], e[1]);
    }
    for (const size_t v : lv) {
        if (m_mesh.m_vertex_extra[v].label != 2 || !ov_v(o, v)) continue;
        bool kept = false;
        for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v)) kept = kept || ov_f(o, f);
        for (const size_t y : link(v)) kept = kept || ov_e(o, v, y);
        if (!kept) off_v(v);
    }
    return o;
}

// The operation at s that claims or gives up the triangles T, in full or not at all: true if it
// is made, with o the state after it (o is empty before: the labels as they are). Counts into
// side j of st (0 claim, 1 give-up): refused by the manifold rule (links) at s, by the manifold
// rule at another vertex of C only, by the meeting set only (tested only when O may not touch
// itself).
bool Growth2d::lk_operation(
    const size_t s,
    const std::vector<size_t>& T,
    const bool claim,
    const bool self,
    TakeStats& st,
    LkState& o)
{
    const size_t j = claim ? 0 : 1;
    auto& c = st.lk_op[j];
    ++c[0];
    const LkState after = lk_after(s, T, claim);
    // The manifold rule: "An operation at s is made only if, after it, ... The manifold rule
    // reads only the state after the operation, so it is the same for claims and give-ups"
    // (main.tex, sec:onedim). The state before is not read; the meeting set is taken in the
    // smaller state.
    const auto refused = [&]() -> size_t {
        if (!lk_rule2(after, s)) return 2;
        std::set<size_t> vs;
        for (const size_t f : T)
            for (const size_t u : m_mesh.oriented_tri_vids(f))
                if (u != s) vs.insert(u);
        for (const size_t v : vs)
            if (!lk_rule2(after, v)) return 3;
        return !self && !lk_meet(T, claim ? LkState() : after) ? 4 : 0;
    };
    const size_t w = refused();
    ++c[w == 0 ? 1 : w];
    if (w != 0) return false;
    o = after;
    return true;
}

// R3 reads the stored state. Where 2D differs from 3D: no stored vertex order to set here
// (3D's init_vertex_order()), 2D's orders being read live from the stored edges
// (TriMesh::get_order_of_vertex()).
void Growth2d::check_input()
{
    { // Task LINKS2D, log only: I against the premise of sec:onedim
        // Edges of I in no triangle of I; vertices of I in an edge of I but in no triangle of I;
        // vertices of O at the start where the manifold rule (links) fails. The rule decides on
        // these as written (no special case).
        size_t i_e = 0, i_v = 0, r2_bad = 0;
        for (const auto& [a, b] : all_edges()) {
            if (m_mesh.m_edge_extra[eid_of(a, b)].label != 1) continue;
            bool in_t = false;
            for (const size_t f : m_mesh.get_incident_fids_for_edge(a, b))
                in_t = in_t || m_mesh.m_face_extra[f].label == 1;
            i_e += !in_t;
        }
        for (const Tuple& tv : m_mesh.get_vertices()) {
            const size_t v = tv.vid(m_mesh);
            if (m_mesh.m_vertex_extra[v].label == 1) {
                bool in_t = false, in_e = false;
                for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v))
                    in_t = in_t || m_mesh.m_face_extra[f].label == 1;
                for (const size_t y : link(v))
                    in_e = in_e || m_mesh.m_edge_extra[eid_of(v, y)].label == 1;
                i_v += in_e && !in_t;
            }
            r2_bad += inO_v(v) && !lk_rule2(LkState(), v);
        }
        logger().info(
            "\t[grow] LINKS setup: edges of I in no triangle of I {}, vertices of I in an edge of "
            "I and in no triangle of I {}; vertices of O at the start where the manifold rule "
            "(links) fails {}",
            i_e,
            i_v,
            r2_bad);
    }
    // The outside of the domain is forbidden, and the rules at a vertex of I_{<k} are stated for a
    // vertex off dOmega only: the run stops where I_{<k} has a vertex on dOmega.
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (m_mesh.vertex_is_on_domain_boundary(v) && low_v(v))
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: vertex {} at ({:.6g}, {:.6g}), of an edge of the input "
                "complex that is in none of its triangles, lies on the boundary of the domain; the "
                "outside of the domain is forbidden, and the rules are not stated there",
                v,
                P(v).x(),
                P(v).y());
    }
}

// "A d-simplex is large if its size is at least l" (main.tex, sec:termination), decided
// exactly.
bool Growth2d::large(const size_t fid)
{
    const auto t = m_mesh.oriented_tri_vids(fid);
    return grow_exact::size_sign(
               std::array<Vector2r, 3>{
                   {m_mesh.m_vertex_attribute[t[0]].pos(),
                    m_mesh.m_vertex_attribute[t[1]].pos(),
                    m_mesh.m_vertex_attribute[t[2]].pos()}},
               m_l_exact) >= 0;
}

} // namespace wmtk::components::topological_offset
