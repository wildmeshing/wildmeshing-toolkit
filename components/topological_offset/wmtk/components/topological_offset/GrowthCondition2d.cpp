#include "Growth2d.hpp"

#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ManifoldCheck.hpp>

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
    const auto [it, unread] = tf.of_f.try_emplace(sorted<3>(oriented_tri_vids(fid)));
    if (!unread) return it->second;
    const auto s = tf_cell_set(tf, m_face_attribute[fid].tags);
    FKey key{0};
    put_set(key, s);
    return it->second =
               tf_id(tf, key, 2, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
}

int TopoOffsetTriMesh::tracked_feature_e(TrackedFeatures& tf, const size_t a, const size_t b)
{
    const auto [it, unread] = tf.of_e.try_emplace(sorted<2>({{a, b}}));
    if (!unread) return it->second;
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
        return it->second =
                   tf_id(tf, key, 2, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
    }
    FKey key{1};
    put_set(key, tags);
    key.push_back(int64_t(sides.size()));
    for (const auto& s : sides) put_set(key, s);
    return it->second = tf_id(tf, key, 1, [&] {
               return "curve " +
                      (tags.empty() ? std::string()
                                    : tf_set_name(m_tag_id_to_name, tags) + " in ") +
                      tf_names_of(m_tag_id_to_name, sides, " | ");
           });
}

int TopoOffsetTriMesh::tracked_feature_v(TrackedFeatures& tf, const size_t v)
{
    const auto [it, unread] = tf.of_v.try_emplace(v);
    if (!unread) return it->second;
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
    if (pts.empty() && n == 0 && region >= 0) return it->second = region;
    if (pts.empty() && n == 2 && curves.size() == 1) return it->second = *curves.begin();
    const std::vector<int64_t> et(etags.begin(), etags.end());
    FKey key{2};
    put_set(key, pts);
    key.push_back(int64_t(around.size()));
    for (const auto& s : around) put_set(key, s);
    put_set(key, et);
    key.push_back(n == 1 ? 1 : 0);
    return it->second = tf_id(tf, key, 0, [&] {
               return "point " +
                      (pts.empty() ? std::string() : tf_set_name(m_tag_id_to_name, pts) + " ") +
                      "at " + tf_names_of(m_tag_id_to_name, around, ", ") +
                      (et.empty() ? std::string()
                                  : "; curves " + tf_set_name(m_tag_id_to_name, et)) +
                      (n == 1 ? " (end)" : "");
           });
}

std::vector<size_t> Growth2d::link(const size_t s)
{
    std::vector<size_t> ring = m_mesh.get_one_ring_vids_for_vertex_duplicate(s);
    vector_unique(ring);
    set_erase(ring, s); // the engine's list has s in it
    return ring;
}

// Whether tracked feature `feature` is allowed, read once per feature.
bool Growth2d::allowed(const int feature)
{
    while (m_forbidden.size() < m_tfs.names.size())
        m_forbidden.push_back(m_forbid_names.count(m_tfs.names[m_forbidden.size()]) > 0);
    return !m_forbidden[size_t(feature)];
}

bool Growth2d::allowed_face(const size_t fid)
{
    return allowed(m_mesh.tracked_feature_f(m_tfs, fid));
}

bool Growth2d::allowed_edge(const size_t a, const size_t b)
{
    return allowed(m_mesh.tracked_feature_e(m_tfs, a, b));
}

bool Growth2d::allowed_vertex(const size_t v)
{
    return allowed(m_mesh.tracked_feature_v(m_tfs, v));
}

// Forbidding governs claims only: an operation claims only simplices of D(s), every face
// allowed; I may hold forbidden simplices. Whether claimed triangle fid (label 2) has a face, a
// vertex included, that the tags forbid (allowed_*(), not the self-touch clause, which is
// relative to s). The remeshing keeps the same rule (the (C) check).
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

// An operation is made only if, with C the changed triangles and their faces, (1) in O before and
// after, Lk_O(v) at every vertex v of C is an arc, the circle, or empty only if v is off O or a
// point of I (an edge of O in no triangle of O makes a point: refused); a give-up that passes at s
// can split another link; (2) unless O may touch itself, the meeting set C n S (S the smaller
// state) is contractible: a graph, non-empty, connected, V - E = 1. Reads the two states only.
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

bool Growth2d::ov_f(const LabelState& o, const size_t f)
{
    return o.f_on.count(f) > 0 || (inO_f(f) && o.f_off.count(f) == 0);
}

bool Growth2d::ov_e(const LabelState& o, const size_t a, const size_t b)
{
    const E2 e = sorted<2>({{a, b}});
    return o.e_on.count(e) > 0 || (inO_e(a, b) && o.e_off.count(e) == 0);
}

bool Growth2d::ov_v(const LabelState& o, const size_t v)
{
    return o.v_on.count(v) > 0 || (inO_v(v) && o.v_off.count(v) == 0);
}

// The manifold rule at v in state o: Lk_O(v) is empty, an arc or the circle; every vertex of
// I_{<k} passes.
bool Growth2d::links_ok(const LabelState& o, const size_t v)
{
    return low_v(v) ||
           utils::vertex_is_manifold(m_mesh, m_mesh.tuple_from_vertex(v), [&](const size_t f) {
               return ov_f(o, f);
           });
}

// The meeting set C n S of the changed triangles T, S as an overlay: no triangle of T is in S,
// so C n S is a graph; contractible iff non-empty, connected and V - E = 1.
bool Growth2d::meeting_set_ok(const std::vector<size_t>& T, const LabelState& S)
{
    std::map<size_t, size_t> vs; // each vertex's number
    std::set<E2> es;
    for (const size_t f : T) {
        const auto t = m_mesh.oriented_tri_vids(f);
        for (size_t i = 0; i < 3; ++i) {
            if (ov_v(S, t[i])) vs.emplace(t[i], vs.size());
            if (ov_e(S, t[i], t[(i + 1) % 3])) es.insert(sorted<2>({{t[i], t[(i + 1) % 3]}}));
        }
    }
    if (vs.size() != es.size() + 1) return false;
    label_change::detail::UnionFind parts(vs.size());
    for (const E2& e : es) parts.join(vs.at(e[0]), vs.at(e[1]));
    for (size_t i = 1; i < vs.size(); ++i)
        if (parts.find(i) != parts.find(0)) return false;
    return true;
}

// The state after the operation at s on triangles T. Claim: T and their faces not in O. Give-up:
// T; each edge (s, y) and s when no triangle of O is left on them; purity: each link edge of T
// with label 2 and no triangle of O left, each link vertex with label 2 and no triangle or edge
// of O left. Label 1 never leaves.
Growth2d::LabelState
Growth2d::state_after(const size_t s, const std::vector<size_t>& T, const bool claim)
{
    LabelState o;
    if (claim) {
        for (const size_t f : T) {
            o.f_on.insert(f);
            const auto t = m_mesh.oriented_tri_vids(f);
            for (size_t i = 0; i < 3; ++i) {
                if (!ov_v(o, t[i])) o.v_on.insert(t[i]);
                if (!ov_e(o, t[i], t[(i + 1) % 3]))
                    o.e_on.insert(sorted<2>({{t[i], t[(i + 1) % 3]}}));
            }
        }
        return o;
    }
    for (const size_t f : T) {
        o.f_on.erase(f);
        if (inO_f(f)) o.f_off.insert(f);
    }
    const auto off_e = [&](const size_t a, const size_t b) {
        o.e_on.erase(sorted<2>({{a, b}}));
        if (inO_e(a, b) && m_mesh.m_edge_extra[eid_of(a, b)].label != 1)
            o.e_off.insert(sorted<2>({{a, b}}));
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
    std::set<E2> le;
    std::set<size_t> lv;
    for (const size_t f : T) {
        E2 e{{0, 0}};
        size_t i = 0;
        for (const size_t u : m_mesh.oriented_tri_vids(f))
            if (u != s && i < 2) e[i++] = u;
        std::sort(e.begin(), e.end());
        le.insert(e);
        lv.insert(e.begin(), e.end());
    }
    for (const E2& e : le) {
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
// is made, with o the state after it. The manifold rule reads only the state after the operation,
// so it is the same for claims and give-ups; the meeting set is taken in the smaller state, and
// only when O may not touch itself.
bool Growth2d::pre_condition(
    const size_t s,
    const std::vector<size_t>& T,
    const bool claim,
    const bool self,
    LabelState& o)
{
    o = state_after(s, T, claim);
    std::set<size_t> vs{s};
    for (const size_t f : T)
        for (const size_t u : m_mesh.oriented_tri_vids(f)) vs.insert(u);
    for (const size_t v : vs)
        if (!links_ok(o, v)) return false;
    return self || meeting_set_ok(T, claim ? LabelState() : o);
}

// R3 reads the stored state. Where 2D differs from 3D: no stored vertex order to set here
// (3D's init_vertex_order()), 2D's orders being read live from the stored edges
// (TriMesh::get_order_of_vertex()).
void Growth2d::check_input()
{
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

// A d-simplex is large if its size is at least l, decided exactly.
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
