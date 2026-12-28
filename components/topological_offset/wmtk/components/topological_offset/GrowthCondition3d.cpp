#include "Growth3d.hpp"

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

// The tracked features (TrackedFeatures.hpp), 2D's one dimension up: 0 a region, 1 a surface, 2
// a curve, 3 a point. A face reads 2D's curve key, an edge 2D's point key, a vertex that with one
// more set. An edge is in a curve when it has edge tags, or lies on one face of a tracked surface
// (a rim), on three or more, or on two of different surfaces; else in its surface or region.
int TopoOffsetTetMesh::tracked_feature_t(TrackedFeatures& tf, const size_t tid)
{
    const auto [it, unread] = tf.of_t.try_emplace(sorted<4>(oriented_tet_vids(tid)));
    if (!unread) return it->second;
    const auto s = tf_cell_set(tf, m_tet_attribute[tid].tag);
    FKey key{0};
    put_set(key, s);
    return it->second =
               tf_id(tf, key, 3, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
}

int TopoOffsetTetMesh::tracked_feature_f(TrackedFeatures& tf, const std::array<size_t, 3>& f)
{
    const auto [it, unread] = tf.of_f.try_emplace(sorted<3>(f));
    if (!unread) return it->second;
    std::set<std::vector<int64_t>> sides;
    size_t n = 0; // the tets at f
    for (const size_t t : tets_of_face(f)) {
        sides.insert(tf_cell_set(tf, m_tet_attribute[t].tag));
        ++n;
    }
    if (n < 2) sides.insert({-1});
    std::vector<int64_t> tags;
    for (const int64_t id : face_own_tags_held(std::get<1>(tuple_from_face(f)))) {
        if (!tf.skip.count(id)) tags.push_back(id);
    }
    if (tags.empty() && sides.size() == 1) {
        FKey key{0};
        put_set(key, *sides.begin());
        const auto s = *sides.begin();
        return it->second =
                   tf_id(tf, key, 3, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
    }
    FKey key{1};
    put_set(key, tags);
    key.push_back(int64_t(sides.size()));
    for (const auto& s : sides) put_set(key, s);
    return it->second = tf_id(tf, key, 2, [&] {
               return "surface " +
                      (tags.empty() ? std::string()
                                    : tf_set_name(m_tag_id_to_name, tags) + " in ") +
                      tf_names_of(m_tag_id_to_name, sides, " | ");
           });
}

int TopoOffsetTetMesh::tracked_feature_e(TrackedFeatures& tf, const size_t a, const size_t b)
{
    const auto [it, unread] = tf.of_e.try_emplace(sorted<2>({{a, b}}));
    if (!unread) return it->second;
    // A plain edge: no edge tag, every tet at it of one tag set (the skipped tags left out), every
    // face at it in two tets and with no face tag. Then each face at it is in its region, and so is
    // the edge: the region of its tets' set. Why: tracked_feature_e() was 11 % of the run.
    {
        const std::vector<size_t> tids = get_incident_tids_for_edge(a, b);
        bool plain = !tids.empty();
        if (plain) {
            const CellTag& tag0 = m_tet_attribute[tids[0]].tag;
            const std::vector<int64_t> s0 = tf_cell_set(tf, tag0);
            for (size_t i = 1; plain && i < tids.size(); ++i) {
                const CellTag& ti = m_tet_attribute[tids[i]].tag;
                plain = ti == tag0 || tf_cell_set(tf, ti) == s0;
            }
        }
        // the faces at the edge by their third vertex: each exactly twice (two tets)
        std::vector<size_t> cs;
        if (plain) {
            for (const size_t t : tids) {
                for (const size_t c : oriented_tet_vids(t)) {
                    if (c != a && c != b) cs.push_back(c);
                }
            }
            std::sort(cs.begin(), cs.end());
            plain = cs.size() % 2 == 0;
            for (size_t i = 0; plain && i < cs.size(); i += 2) {
                plain = cs[i] == cs[i + 1] && (i + 2 >= cs.size() || cs[i + 2] != cs[i]);
            }
        }
        if (plain && !m_edge_tag_bit.empty()) {
            const size_t eid = tuple_from_edge({{a, b}}).eid(*this);
            for (const auto& [id, bit] : m_edge_tag_bit) {
                if (edge_has_tag(eid, bit) && !tf.skip.count(id)) plain = false;
            }
        }
        if (plain && (m_sheet_tag > 0 || !m_face_tag_bit.empty())) {
            for (size_t i = 0; plain && i < cs.size(); i += 2) {
                std::array<size_t, 3> f{{a, b, cs[i]}};
                std::sort(f.begin(), f.end());
                for (const int64_t id : face_own_tags_held(std::get<1>(tuple_from_face(f)))) {
                    if (!tf.skip.count(id)) plain = false;
                }
            }
        }
        if (plain) return it->second = tracked_feature_t(tf, tids[0]);
    }
    std::vector<int64_t> etags;
    const size_t eid = tuple_from_edge({{a, b}}).eid(*this);
    for (const auto& [id, bit] : m_edge_tag_bit) {
        if (edge_has_tag(eid, bit) && !tf.skip.count(id)) etags.push_back(id);
    }
    std::sort(etags.begin(), etags.end());
    std::set<std::vector<int64_t>> around;
    std::set<std::array<size_t, 3>> faces;
    for (const size_t t : get_incident_tids_for_edge(a, b)) {
        around.insert(tf_cell_set(tf, m_tet_attribute[t].tag));
        for (const size_t c : oriented_tet_vids(t)) {
            if (c == a || c == b) continue;
            std::array<size_t, 3> f{{a, b, c}};
            std::sort(f.begin(), f.end());
            faces.insert(f);
        }
    }
    std::set<int64_t> ftags;
    std::set<int> surfaces;
    int n = 0, region = -1;
    for (const auto& f : faces) {
        const int ff = tracked_feature_f(tf, f);
        if (tf.dims[size_t(ff)] == 2) {
            ++n;
            surfaces.insert(ff);
            for (const int64_t id : face_own_tags_held(std::get<1>(tuple_from_face(f)))) {
                if (!tf.skip.count(id)) ftags.insert(id);
            }
        } else {
            region = ff;
        }
        // on the mesh boundary: a face with one tet
        if (tets_of_face(f).size() < 2) around.insert({-1});
    }
    if (etags.empty() && n == 0 && region >= 0) return it->second = region;
    if (etags.empty() && n == 2 && surfaces.size() == 1) return it->second = *surfaces.begin();
    const std::vector<int64_t> ft(ftags.begin(), ftags.end());
    FKey key{2};
    put_set(key, etags);
    key.push_back(int64_t(around.size()));
    for (const auto& s : around) put_set(key, s);
    put_set(key, ft);
    key.push_back(n == 1 ? 1 : 0);
    return it->second = tf_id(tf, key, 1, [&] {
               return "curve " +
                      (etags.empty() ? std::string()
                                     : tf_set_name(m_tag_id_to_name, etags) + " in ") +
                      tf_names_of(m_tag_id_to_name, around, " | ") +
                      (ft.empty() ? std::string()
                                  : "; surfaces " + tf_set_name(m_tag_id_to_name, ft)) +
                      (n == 1 ? " (rim)" : "");
           });
}

int TopoOffsetTetMesh::tracked_feature_v(TrackedFeatures& tf, const size_t v)
{
    const auto [it, unread] = tf.of_v.try_emplace(v);
    if (!unread) return it->second;
    // A plain star, read without the features of its edges and faces: v has no point tag, every
    // tet at v has one tag set, every face at v is in two tets and has no face tag, and no edge at
    // v has an edge tag (the skipped tags left out). Then every face and edge at v is in the
    // region, so v is too: the region of its tets' set, the key tracked_feature_t() reads. Why:
    // tracked_feature_v() was 20 % of the collapse pass.
    {
        const std::vector<size_t> tids = get_one_ring_tids_for_vertex(v);
        bool plain = !tids.empty();
        for (const auto& [id, bit] : m_point_tag_bit) {
            if (plain && vertex_has_point(v, bit) && !tf.skip.count(id)) plain = false;
        }
        // one tag set without the skipped tags (tf_cell_set(), as the full reading compares them:
        // the output tags differ across the front)
        if (plain) {
            const CellTag& tag0 = m_tet_attribute[tids[0]].tag;
            const std::vector<int64_t> s0 = tf_cell_set(tf, tag0);
            for (size_t i = 1; plain && i < tids.size(); ++i) {
                const CellTag& ti = m_tet_attribute[tids[i]].tag;
                plain = ti == tag0 || tf_cell_set(tf, ti) == s0;
            }
        }
        // the faces at v by their other two vertices (x < y), packed when the ids fit 32 bits
        std::vector<std::pair<size_t, size_t>> fs;
        std::vector<uint64_t> fk;
        const bool pack = vert_capacity() < (size_t(1) << 32);
        if (plain) {
            for (const size_t t : tids) {
                std::array<size_t, 3> o;
                size_t j = 0;
                for (const size_t x : oriented_tet_vids(t)) {
                    if (x != v && j < 3) o[j++] = x;
                }
                std::sort(o.begin(), o.end());
                fs.push_back({o[0], o[1]});
                fs.push_back({o[0], o[2]});
                fs.push_back({o[1], o[2]});
            }
            if (pack) {
                for (const auto& [x, y] : fs) fk.push_back((uint64_t(x) << 32) | uint64_t(y));
                std::sort(fk.begin(), fk.end());
                fs.clear();
                for (const uint64_t k : fk)
                    fs.push_back({size_t(k >> 32), size_t(k & 0xffffffffu)});
            } else {
                std::sort(fs.begin(), fs.end());
            }
            // each face at v exactly twice
            plain = fs.size() % 2 == 0;
            for (size_t i = 0; plain && i < fs.size(); i += 2) {
                plain = fs[i] == fs[i + 1] && (i + 2 >= fs.size() || fs[i + 2] != fs[i]);
            }
        }
        if (plain && (m_sheet_tag > 0 || !m_face_tag_bit.empty())) {
            for (size_t i = 0; plain && i < fs.size(); i += 2) {
                std::array<size_t, 3> f{{fs[i].first, fs[i].second, v}};
                std::sort(f.begin(), f.end());
                for (const int64_t id : face_own_tags_held(std::get<1>(tuple_from_face(f)))) {
                    if (!tf.skip.count(id)) plain = false;
                }
            }
        }
        if (plain && !m_edge_tag_bit.empty()) {
            plain = !for_each_incident_edge_eid(v, [&](const size_t eid) {
                for (const auto& [id, bit] : m_edge_tag_bit)
                    if (edge_has_tag(eid, bit) && !tf.skip.count(id)) return true;
                return false;
            });
        }
        if (plain) return it->second = tracked_feature_t(tf, tids[0]);
    }
    std::vector<int64_t> pts;
    for (const auto& [id, bit] : m_point_tag_bit) {
        if (vertex_has_point(v, bit) && !tf.skip.count(id)) pts.push_back(id);
    }
    std::sort(pts.begin(), pts.end());
    std::set<std::vector<int64_t>> around;
    for (const size_t t : get_one_ring_tids_for_vertex(v))
        around.insert(tf_cell_set(tf, m_tet_attribute[t].tag));
    std::set<int64_t> etags, ftags;
    std::set<int> curves, surfaces;
    int n = 0, region = -1;
    for (const size_t u : get_one_ring_vids_for_vertex(v)) {
        const int fe = tracked_feature_e(tf, v, u);
        if (tf.dims[size_t(fe)] == 1) {
            ++n;
            curves.insert(fe);
            const size_t eid = tuple_from_edge({{v, u}}).eid(*this);
            for (const auto& [id, bit] : m_edge_tag_bit) {
                if (edge_has_tag(eid, bit) && !tf.skip.count(id)) etags.insert(id);
            }
        } else if (tf.dims[size_t(fe)] == 2) {
            surfaces.insert(fe);
        } else {
            region = fe;
        }
    }
    // The tracked faces at v (their face tags, and v on the mesh boundary).
    for (const auto& [f, fid, ts] : faces_at_vertex(v)) {
        if (ts.size() < 2) around.insert({-1});
        if (tf.dims[size_t(tracked_feature_f(tf, f))] != 2) continue;
        for (const int64_t id : face_own_tags_held(std::get<1>(tuple_from_face(f)))) {
            if (!tf.skip.count(id)) ftags.insert(id);
        }
    }
    if (pts.empty() && n == 0 && surfaces.empty() && region >= 0) return it->second = region;
    if (pts.empty() && n == 0 && surfaces.size() == 1) return it->second = *surfaces.begin();
    if (pts.empty() && n == 2 && curves.size() == 1) return it->second = *curves.begin();
    const std::vector<int64_t> et(etags.begin(), etags.end()), ft(ftags.begin(), ftags.end());
    FKey key{3};
    put_set(key, pts);
    key.push_back(int64_t(around.size()));
    for (const auto& s : around) put_set(key, s);
    put_set(key, et);
    put_set(key, ft);
    key.push_back(n == 1 ? 1 : 0);
    return it->second = tf_id(tf, key, 0, [&] {
               return "point " +
                      (pts.empty() ? std::string() : tf_set_name(m_tag_id_to_name, pts) + " ") +
                      "at " + tf_names_of(m_tag_id_to_name, around, ", ") +
                      (et.empty() ? std::string()
                                  : "; curves " + tf_set_name(m_tag_id_to_name, et)) +
                      (ft.empty() ? std::string()
                                  : "; surfaces " + tf_set_name(m_tag_id_to_name, ft)) +
                      (n == 1 ? " (end)" : "");
           });
}

// Whether tracked feature `feature` is allowed, read once per feature.
bool Growth3d::allowed(const int feature)
{
    while (m_forbidden.size() < m_tfs.names.size())
        m_forbidden.push_back(m_forbid_names.count(m_tfs.names[m_forbidden.size()]) > 0);
    return !m_forbidden[size_t(feature)];
}

bool Growth3d::allowed_tet(const size_t tid)
{
    return allowed(m_mesh.tracked_feature_t(m_tfs, tid));
}

bool Growth3d::allowed_face(const F3& f)
{
    return allowed(m_mesh.tracked_feature_f(m_tfs, f));
}

bool Growth3d::allowed_edge(const size_t a, const size_t b)
{
    return allowed(m_mesh.tracked_feature_e(m_tfs, a, b));
}

bool Growth3d::allowed_vertex(const size_t v)
{
    return allowed(m_mesh.tracked_feature_v(m_tfs, v));
}

// Forbidding governs claims only: an operation claims only simplices of D(s), every face
// allowed; I may hold forbidden simplices. Whether claimed tet tid (label 2) has a face, a vertex
// included, that the tags forbid (allowed_*(), not the self-touch clause, which is relative to
// s). The remeshing keeps the same rule (the (C) check).
bool Growth3d::claimed_forbidden(const size_t tid)
{
    if (m_mesh.m_tet_attribute[tid].label != 2) return false;
    const T4 t = sorted_tet(tid);
    if (!allowed_tet(tid)) return true;
    for (const F3& f : faces_of(t)) {
        if (!allowed_face(f)) return true;
    }
    for (const E2& e : edges_of_tet(t)) {
        if (!allowed_edge(e[0], e[1])) return true;
    }
    for (const size_t v : t) {
        if (!allowed_vertex(v)) return true;
    }
    return false;
}

int Growth3d::label_t(const size_t t)
{
    return m_mesh.m_tet_attribute[t].label;
}

int Growth3d::label_f(const F3& f)
{
    return m_mesh.m_face_extra[fid_of(f)].label;
}

int Growth3d::label_e(const E2& e)
{
    return m_mesh.m_edge_attribute[eid_of(e[0], e[1])].label;
}

int Growth3d::label_v(const size_t v)
{
    return m_mesh.m_vertex_extra[v].label;
}

int Growth3d::label_in_t(const size_t t, const LabelState& ov)
{
    const auto it = ov.t.find(t);
    return it != ov.t.end() ? it->second : label_t(t);
}

int Growth3d::label_in_f(const F3& f, const LabelState& ov)
{
    const auto it = ov.f.find(f);
    return it != ov.f.end() ? it->second : label_f(f);
}

int Growth3d::label_in_e(const E2& e, const LabelState& ov)
{
    const auto it = ov.e.find(e);
    return it != ov.e.end() ? it->second : label_e(e);
}

int Growth3d::label_in_v(const size_t v, const LabelState& ov)
{
    const auto it = ov.v.find(v);
    return it != ov.v.end() ? it->second : label_v(v);
}

// I_{<k} (k = 3): the edges and triangles of I in no tet of I, with their faces (not a point of I
// on no edge of I). Purity: every simplex of O is a face of a tet of O or in I. The manifold rule
// at a vertex or edge t of the changed tets: t not in I_{<k}: Lk_O(t) from the tets of O is a ball,
// a sphere or empty; t in I_{<k}: no test (it always holds); an edge only when both ends are in
// I_{<k}. I_{<k} is read from label 1, which every operation keeps on the image of I.
bool Growth3d::low_f(const F3& f)
{
    if (label_f(f) != 1) return false;
    for (const size_t t : tids_at_face(f))
        if (label_t(t) == 1) return false;
    return true;
}

bool Growth3d::low_e(const E2& e)
{
    if (label_e(e) != 1) return false;
    const std::vector<size_t> ts = tids_at_edge(e[0], e[1]);
    bool solid = false;
    for (const size_t t : ts) solid = solid || label_t(t) == 1;
    if (!solid) return true;
    for (const size_t t : ts) // an edge of a tet of I that is also on a triangle of I_{<k}
        for (const size_t x : sorted_tet(t))
            if (x != e[0] && x != e[1] && low_f(sorted<3>({{e[0], e[1], x}}))) return true;
    return false;
}

bool Growth3d::low_v(const size_t v)
{
    if (label_v(v) != 1) return false;
    std::set<size_t> ys;
    for (const size_t t : tids_at(v))
        for (const size_t y : sorted_tet(t))
            if (y != v) ys.insert(y);
    for (const size_t y : ys)
        if (low_e(sorted<2>({{v, y}}))) return true;
    return false;
}

// The manifold rule at v in the state ov: Lk_O(v) is a 2-ball, a 2-sphere or empty; every vertex
// of I_{<k} passes.
bool Growth3d::links_ok(const size_t v, const LabelState& ov)
{
    return low_v(v) ||
           utils::vertex_is_manifold(m_mesh, m_mesh.tuple_from_vertex(v), [&](const size_t t) {
               return label_in_t(t, ov) != 0;
           });
}

// The homology over Z2, relative to the simplices left out, of a set of simplices: numbered
// vertices, edges and faces, and tets.
bool Growth3d::acyclic(
    const std::map<size_t, size_t>& nv,
    const std::map<E2, size_t>& ne,
    const std::map<F3, size_t>& nf,
    const std::vector<size_t>& tets)
{
    std::array<std::vector<std::vector<size_t>>, 4> x;
    x[0].resize(nv.size()), x[1].resize(ne.size()), x[2].resize(nf.size());
    const auto put = [](std::vector<size_t>& c, const auto& m, const auto& k) {
        if (const auto it = m.find(k); it != m.end()) c.push_back(it->second);
    };
    for (const auto& [e, i] : ne)
        for (const size_t w : e) put(x[1][i], nv, w);
    for (const auto& [f, i] : nf)
        for (const E2& e : edges_of_face(f)) put(x[2][i], ne, e);
    for (const size_t t : tets) {
        x[3].emplace_back();
        for (const F3& f : faces_of(sorted_tet(t))) put(x[3].back(), nf, f);
    }
    return grow_exact::acyclic(x);
}

// Whether the meeting set C n S of the tets T and the state S (ov) is contractible: the vertices,
// edges and faces of T in O in that state (no tet of T is in S). It is iff it has the homology of
// a point, 0 relative to one of its vertices: a subcomplex of R^3 has no torsion, and Theorem 3's
// proof gives contractible from the homology of a point for d <= 3.
bool Growth3d::meeting_set_ok(const std::vector<size_t>& T, const LabelState& ov)
{
    size_t v0 = size_t(-1);
    std::map<size_t, size_t> nv;
    std::map<E2, size_t> ne;
    std::map<F3, size_t> nf;
    for (const size_t t : T) {
        const T4 q = sorted_tet(t);
        for (const size_t x : q) {
            if (label_in_v(x, ov) == 0) continue;
            if (v0 == size_t(-1)) v0 = x;
            if (x != v0) nv.emplace(x, nv.size());
        }
        for (const E2& e : edges_of_tet(q))
            if (label_in_e(e, ov) != 0) ne.emplace(e, ne.size());
        for (const F3& f : faces_of(q))
            if (label_in_f(f, ov) != 0) nf.emplace(f, nf.size());
    }
    return v0 != size_t(-1) && acyclic(nv, ne, nf, {});
}

// L for a claim of the tets T: T and their faces with label 0 get label 2 (claim() adds the
// faces not in O, and the commit writes label 2).
Growth3d::LabelState Growth3d::state_after_claim(const std::vector<size_t>& T)
{
    LabelState ov;
    for (const size_t t : T) {
        const T4 q = sorted_tet(t);
        ov.t[t] = 2;
        for (const F3& f : faces_of(q))
            if (label_in_f(f, ov) == 0) ov.f[f] = 2;
        for (const E2& e : edges_of_tet(q))
            if (label_in_e(e, ov) == 0) ov.e[e] = 2;
        for (const size_t x : q)
            if (label_in_v(x, ov) == 0) ov.v[x] = 2;
    }
    return ov;
}

// S for a give-up of the tets T, with Rule 1 (purity): T get label 0, then every face, edge
// and vertex of T with label 2 that lies in no tet of O gets label 0; label 1 (I, points of I
// included) is never changed. Reads the tets at the faces, edges and vertices of T, one ring
// outside the closed star of s, as the PURE removal at the release does.
Growth3d::LabelState Growth3d::state_after_give_up(const std::vector<size_t>& T)
{
    LabelState ov;
    for (const size_t t : T) ov.t[t] = 0;
    const auto none = [&](const std::vector<size_t>& ts) {
        for (const size_t u : ts)
            if (label_in_t(u, ov) != 0) return false;
        return true;
    };
    for (const size_t t : T) {
        const T4 q = sorted_tet(t);
        for (const F3& f : faces_of(q))
            if (label_in_f(f, ov) == 2 && none(tids_at_face(f))) ov.f[f] = 0;
        for (const E2& e : edges_of_tet(q))
            if (label_in_e(e, ov) == 2 && none(tids_at_edge(e[0], e[1]))) ov.e[e] = 0;
        for (const size_t x : q)
            if (label_in_v(x, ov) == 2 && none(tids_at(x))) ov.v[x] = 0;
    }
    return ov;
}

Growth3d::PreConditionResult Growth3d::pre_condition(
    const size_t s,
    const std::vector<size_t>& T,
    const bool is_claim,
    const bool self)
{
    PreConditionResult r;
    r.after = is_claim ? state_after_claim(T) : state_after_give_up(T);
    // The manifold rule reads only the state after the operation, so it is the same for claims and
    // give-ups; the meeting set is taken in the smaller state.
    const LabelState& Av = r.after;
    if (!links_ok(s, Av)) return r;
    std::set<size_t> vs;
    for (const size_t t : T)
        for (const size_t x : sorted_tet(t)) vs.insert(x);
    for (const size_t x : vs)
        if (x != s && !links_ok(x, Av)) return r;
    // the edges of C with both ends in I_{<k}, themselves not in it
    std::set<size_t> lo;
    for (const size_t x : vs)
        if (low_v(x)) lo.insert(x);
    std::set<E2> es;
    for (const size_t t : T)
        for (const E2& e : edges_of_tet(sorted_tet(t)))
            if (lo.count(e[0]) && lo.count(e[1]) && !low_e(e)) es.insert(e);
    // Lk_O(e) is an arc, a circle or empty: else O could touch itself along an edge between two
    // curve edges of I.
    for (const E2& e : es)
        if (!utils::edge_is_manifold(m_mesh, m_mesh.tuple_from_edge(e), [&](const size_t t) {
                return label_in_t(t, Av) != 0;
            }))
            return r;
    r.holds = self || meeting_set_ok(T, is_claim ? LabelState{} : Av);
    return r;
}

// The outside of the domain is forbidden, and the rules at a vertex of I_{<k} are stated for a
// vertex off dOmega only: the run stops where I_{<k} has a vertex on dOmega.
void Growth3d::check_input()
{
    for (const Tuple& tv : m_mesh.get_vertices()) {
        const size_t v = tv.vid(m_mesh);
        if (m_mesh.m_vertex_extra[v].label == 1 && m_mesh.vertex_is_on_domain_boundary(v) &&
            low_v(v))
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: vertex {} at ({:.6g}, {:.6g}, {:.6g}), of an edge or "
                "a triangle of the input complex that is in none of its tetrahedra, lies on "
                "the boundary of the domain; the outside of the domain is forbidden, and the "
                "rules are not stated there",
                v,
                P(v)[0],
                P(v)[1],
                P(v)[2]);
    }
}

// A d-simplex is large if its size is at least l, decided exactly.
bool Growth3d::large(const size_t tid)
{
    const T4 t = m_mesh.oriented_tet_vids(tid);
    return grow_exact::size_sign(
               std::array<Vector3r, 4>{
                   {m_mesh.m_vertex_attribute[t[0]].pos(),
                    m_mesh.m_vertex_attribute[t[1]].pos(),
                    m_mesh.m_vertex_attribute[t[2]].pos(),
                    m_mesh.m_vertex_attribute[t[3]].pos()}},
               m_l_exact) >= 0;
}

} // namespace wmtk::components::topological_offset
