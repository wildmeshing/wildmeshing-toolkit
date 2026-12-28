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

namespace wmtk::components::topological_offset {

// The tracked features (TopoOffsetTetMesh.h, TrackedFeatures; the key and name helpers in
// TrackedFeatures.hpp): 2D's (TOpsGrow2d.cpp) one dimension up. The keys: 0 a region, 1 a surface,
// 2 a curve, 3 a point. 2D's curve key (its edge tags and its two sides) is read in 3D for a face
// (a surface); 2D's point key (point tags, the tag sets around, the curves' edge tags, an end) is
// read in 3D for an edge (a curve: edge tags, the tag sets around, the surfaces' face tags, a rim)
// and, with one more set, for a vertex. PROVISIONAL (the design defines the features in 2D only):
// an edge is in a curve when it has edge tags, or lies on one face of a tracked surface (a rim),
// on three or more, or on two of two different surfaces; else it is in its surface or region.
int TopoOffsetTetMesh::tracked_feature_t(TrackedFeatures& tf, const size_t tid)
{
    const auto s = tf_cell_set(tf, m_tet_attribute[tid].tag);
    FKey key{0};
    put_set(key, s);
    return tf_id(tf, key, 3, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
}

int TopoOffsetTetMesh::tracked_feature_f(TrackedFeatures& tf, const std::array<size_t, 3>& f)
{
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
        return tf_id(tf, key, 3, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
    }
    FKey key{1};
    put_set(key, tags);
    key.push_back(int64_t(sides.size()));
    for (const auto& s : sides) put_set(key, s);
    return tf_id(tf, key, 2, [&] {
        return "surface " +
               (tags.empty() ? std::string() : tf_set_name(m_tag_id_to_name, tags) + " in ") +
               tf_names_of(m_tag_id_to_name, sides, " | ");
    });
}

// Exact (12-15 night): the grow loop's feature memo for the edge and
// face reads inside a vertex's and an edge's feature (each read below is of a simplex of the closed
// star, whose memo entry is true while only splits change it; collapses and swaps drop it, see
// memo_forget() in t_ops_grow()). MEASURED (prof2/one_edge, round 3's collapse pass): about 28% of
// the pass in tracked_feature_v() after each collapse dropped the vertices' entries.
namespace {

thread_local const std::function<int(size_t, size_t)>* g_feature_e_hook = nullptr;
thread_local const std::function<int(const std::array<size_t, 3>&)>* g_feature_f_hook = nullptr;
thread_local const TrackedFeatures* g_feature_tf =
    nullptr; // the memo's features; others read directly
} // namespace

int TopoOffsetTetMesh::tracked_feature_e(TrackedFeatures& tf, const size_t a, const size_t b)
{
    // Exact (12-16 night): a plain edge, as tracked_feature_v()'s plain star (below): no edge
    // tag, every tet at it of one tag set (the skipped tags left out), every face at it in two
    // tets and with no face tag. Then each face at it is in its region, so the edge is: the
    // region of its tets' set. MEASURED (macOS sample, n46 wall): tracked_feature_e() 11% of the
    // run, the edge memo's misses after each collapse.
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
        if (plain) return tracked_feature_t(tf, tids[0]);
    }
    const auto slow = [&]() -> int {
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
            const int ff = g_feature_f_hook && &tf == g_feature_tf ? (*g_feature_f_hook)(f)
                                                                   : tracked_feature_f(tf, f);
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
        if (etags.empty() && n == 0 && region >= 0) return region;
        if (etags.empty() && n == 2 && surfaces.size() == 1) return *surfaces.begin();
        const std::vector<int64_t> ft(ftags.begin(), ftags.end());
        FKey key{2};
        put_set(key, etags);
        key.push_back(int64_t(around.size()));
        for (const auto& s : around) put_set(key, s);
        put_set(key, ft);
        key.push_back(n == 1 ? 1 : 0);
        return tf_id(tf, key, 1, [&] {
            return "curve " +
                   (etags.empty() ? std::string() : tf_set_name(m_tag_id_to_name, etags) + " in ") +
                   tf_names_of(m_tag_id_to_name, around, " | ") +
                   (ft.empty() ? std::string()
                               : "; surfaces " + tf_set_name(m_tag_id_to_name, ft)) +
                   (n == 1 ? " (rim)" : "");
        });
    };
    return slow();
}

int TopoOffsetTetMesh::tracked_feature_v(TrackedFeatures& tf, const size_t v)
{
    // Exact (12-16 night): a plain star, read without the features of its edges and faces. v's star
    // is plain when v has no point tag, every tet at v has the same tag set, every face at v is in
    // two tets (none on the mesh boundary) and has no face tag, and no edge at v has an edge tag
    // (the tags tf skips not counted). Then each face at v is in its region (no tags, one side), so
    // each edge at v is (no edge tags, no face of a surface, a face of the region), so v is (no
    // point tag, no curve, no surface): the region of its tets' set, the key tracked_feature_t()
    // reads. MEASURED (macOS sample, n40 wall, round 1 R3b): tracked_feature_v() 20% of the pass,
    // after each collapse drops the entries at the vertices of the tets it removed (memo_forget()
    // in t_ops_grow()).
    {
        const std::vector<size_t> tids = get_one_ring_tids_for_vertex(v);
        bool plain = !tids.empty();
        for (const auto& [id, bit] : m_point_tag_bit) {
            if (plain && vertex_has_point(v, bit) && !tf.skip.count(id)) plain = false;
        }
        // one tag set without the skipped tags (tf_cell_set(), as the full reading compares
        // them: the bands' output tags differ across the front)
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
        if (plain) return tracked_feature_t(tf, tids[0]);
    }
    const auto slow = [&]() -> int {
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
            const int fe = g_feature_e_hook && &tf == g_feature_tf ? (*g_feature_e_hook)(v, u)
                                                                   : tracked_feature_e(tf, v, u);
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
            if (tf.dims[size_t(
                    g_feature_f_hook && &tf == g_feature_tf ? (*g_feature_f_hook)(f)
                                                            : tracked_feature_f(tf, f))] != 2)
                continue;
            for (const int64_t id : face_own_tags_held(std::get<1>(tuple_from_face(f)))) {
                if (!tf.skip.count(id)) ftags.insert(id);
            }
        }
        if (pts.empty() && n == 0 && surfaces.empty() && region >= 0) return region;
        if (pts.empty() && n == 0 && surfaces.size() == 1) return *surfaces.begin();
        if (pts.empty() && n == 2 && curves.size() == 1) return *curves.begin();
        const std::vector<int64_t> et(etags.begin(), etags.end()), ft(ftags.begin(), ftags.end());
        FKey key{3};
        put_set(key, pts);
        key.push_back(int64_t(around.size()));
        for (const auto& s : around) put_set(key, s);
        put_set(key, et);
        put_set(key, ft);
        key.push_back(n == 1 ? 1 : 0);
        return tf_id(tf, key, 0, [&] {
            return "point " +
                   (pts.empty() ? std::string() : tf_set_name(m_tag_id_to_name, pts) + " ") +
                   "at " + tf_names_of(m_tag_id_to_name, around, ", ") +
                   (et.empty() ? std::string() : "; curves " + tf_set_name(m_tag_id_to_name, et)) +
                   (ft.empty() ? std::string()
                               : "; surfaces " + tf_set_name(m_tag_id_to_name, ft)) +
                   (n == 1 ? " (end)" : "");
        });
    };
    return slow();
}

void Growth3d::sync()
{
    while (m_forbidden.size() < m_tfs.names.size())
        m_forbidden.push_back(m_forbid_names.count(m_tfs.names[m_forbidden.size()]) ? 1 : 0);
}

template <class M, class K, class R>
int Growth3d::memo(M& m, const K& key, const R& read)
{
    const auto it = m.find(key);
    if (it != m.end()) return it->second;
    const int id = read();
    sync();
    m.emplace(key, id);
    return id;
}

int Growth3d::feature_t(const size_t tid)
{
    return memo(m_memo_t, sorted_tet(tid), [&] { return m_mesh.tracked_feature_t(m_tfs, tid); });
}

int Growth3d::feature_f(const F3& f)
{
    const F3 key = fkey(f);
    return memo(m_memo_f, key, [&] { return m_mesh.tracked_feature_f(m_tfs, key); });
}

int Growth3d::feature_e(const size_t a, const size_t b)
{
    return memo(m_memo_e, ekey(a, b), [&] { return m_mesh.tracked_feature_e(m_tfs, a, b); });
}

int Growth3d::feature_v(const size_t v)
{
    return memo(m_memo_v, v, [&] { return m_mesh.tracked_feature_v(m_tfs, v); });
}

void Growth3d::set_feature_hooks()
{
    m_fe_hook = [&](const size_t a, const size_t b) { return feature_e(a, b); };
    m_ff_hook = [&](const F3& f) { return feature_f(f); };
    g_feature_e_hook = &m_fe_hook;
    g_feature_f_hook = &m_ff_hook;
    g_feature_tf = &m_tfs;
}

bool Growth3d::allowed_tet(const size_t tid)
{
    return m_forbidden[size_t(feature_t(tid))] == 0;
}

bool Growth3d::allowed_face(const F3& f)
{
    return m_forbidden[size_t(feature_f(f))] == 0;
}

bool Growth3d::allowed_edge(const size_t a, const size_t b)
{
    return m_forbidden[size_t(feature_e(a, b))] == 0;
}

bool Growth3d::allowed_vertex(const size_t v)
{
    return m_forbidden[size_t(feature_v(v))] == 0;
}

// Framework (Uday 12-17): forbidding governs claims only. A take claims only simplices of
// D(s), every face allowed, a vertex included; I may hold forbidden simplices (a forbidden
// curve on A's boundary is in O from the start). Whether claimed tet tid (label 2) has a face
// its band forbids, a vertex included, by the config's permission (allowed_*(); not the
// self-touch clause, which is relative to a take vertex). R3 keeps the same rule (the (C)
// check below), and the round's log counts these tets. As 2D's, with tets.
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

// The cuts are made in passes per offset growth operation (cu_star()), and lem:steps-fair
// proves that order fair.
size_t Growth3d::forbidden_in_O()
{
    size_t n = 0;
    for (const size_t tid : all_tids()) n += claimed_forbidden(tid) ? 1 : 0;
    return n;
}

int Growth3d::lk_cur_t(const size_t t)
{
    return m_mesh.m_tet_attribute[t].label;
}

int Growth3d::lk_cur_f(const F3& f)
{
    return m_mesh.m_face_extra[fid_of(f)].label;
}

int Growth3d::lk_cur_e(const E2& e)
{
    return m_mesh.m_edge_attribute[eid_of(e[0], e[1])].label;
}

int Growth3d::lk_cur_v(const size_t v)
{
    return m_mesh.m_vertex_extra[v].label;
}

int Growth3d::lk_t(const size_t t, const LkOver& ov)
{
    const auto it = ov.t.find(t);
    return it != ov.t.end() ? it->second : lk_cur_t(t);
}

int Growth3d::lk_f(const F3& f, const LkOver& ov)
{
    const auto it = ov.f.find(f);
    return it != ov.f.end() ? it->second : lk_cur_f(f);
}

int Growth3d::lk_e(const E2& e, const LkOver& ov)
{
    const auto it = ov.e.find(e);
    return it != ov.e.end() ? it->second : lk_cur_e(e);
}

int Growth3d::lk_v(const size_t v, const LkOver& ov)
{
    const auto it = ov.v.find(v);
    return it != ov.v.end() ? it->second : lk_cur_v(v);
}

// I_{<k} (main.tex, sec:onedim; k = 3): the edges and triangles of I in no tet of I, with their
// faces; a point of I on no edge of I is not in it. Rule 1 and the manifold rule for any input
// I: Rule 1, every simplex of O is a face of a tet of O or a simplex of I, and a give-up never
// removes a simplex of I (label 1; lk_after_giveup()). The manifold rule (thm:manifold), in S
// and in L, at every vertex and edge tau of C: tau not in I_{<k}, Lk_{O_k}(tau), read from the
// tets of O alone, is a ball, a sphere, or empty; tau in I_{<k}, no test, because for k = d the
// condition there (the link embeds in the sphere) always holds. An edge is tested only when
// both its ends are in I_{<k}: at any other edge the test at an end decides. Failure that
// motivated it: the rule without it reads the edges and triangles of a curve or surface of I as
// part of Lk_O(v), so it refused every claim there, already in S. MEASURED (12-22, the 9-case
// subset): the 6 cases whose I is a curve or a surface claimed nothing in 30 rounds. I_{<k} is
// not stored. It is read from label 1, which is set once from the input and which every
// operation keeps on the image of I: a split gives each new simplex the label of the open
// simplex it lies in; a claim and a give-up write no label 1 and change none; a swap keeps the
// labels of the old faces and edges it keeps, and a flip of two faces of I gives the new two
// label 1; a collapse gives merged simplices label 1 if either had it (closed_label()), and
// moves I only along itself.
bool Growth3d::lk_low_f(const F3& f)
{
    if (lk_cur_f(f) != 1) return false;
    for (const size_t t : tids_at_face(f))
        if (lk_cur_t(t) == 1) return false;
    return true;
}

bool Growth3d::lk_low_e(const E2& e)
{
    if (lk_cur_e(e) != 1) return false;
    const std::vector<size_t> ts = tids_at_edge(e[0], e[1]);
    bool solid = false;
    for (const size_t t : ts) solid = solid || lk_cur_t(t) == 1;
    if (!solid) return true;
    for (const size_t t : ts) // an edge of a tet of I that is also on a triangle of I_{<k}
        for (const size_t x : sorted_tet(t))
            if (x != e[0] && x != e[1] && lk_low_f(fkey(F3{{e[0], e[1], x}}))) return true;
    return false;
}

bool Growth3d::lk_low_v(const size_t v)
{
    if (lk_cur_v(v) != 1) return false;
    std::set<size_t> ys;
    for (const size_t t : tids_at(v))
        for (const size_t y : sorted_tet(t))
            if (y != v) ys.insert(y);
    for (const size_t y : ys)
        if (lk_low_e(ekey(v, y))) return true;
    return false;
}

// The manifold rule (links) at v in the state ov: Lk_O(v), the simplices of the link of v that
// span with v a simplex of O, is a 2-ball, a 2-sphere, or empty, and empty only if v is not in
// O or is a point of I (label 1) in no tet of O. X = the link triangles of the tets of O at v;
// a labelled edge (v, y) or face (v, a, b) whose link simplex is not a face of a triangle of X
// makes Lk_O(v) not pure, so neither a ball nor a sphere. Else X must have one fan at each of
// its vertices (joined through edges at that vertex), be connected through edges, and have V -
// E + F = 1 or 2: X lies in Lk(v), a 2-sphere (at a vertex of dOmega a disc and triangles
// outside the domain, forbidden and so not in X), and a connected planar surface has V - E + F
// = 2 minus its number of boundary circles. Reads the star of v only. lk_shape(), on X alone
// (Lk_{O_k}(v)): 0 empty, 1 a 2-ball or a 2-sphere, 2 neither. lk_links_ok() reads X alone and
// passes at I_{<k}.
int Growth3d::lk_shape(const size_t v, const LkOver& ov)
{
    const std::vector<size_t> ts = tids_at(v);
    std::vector<F3> X;
    std::set<E2> xe;
    std::set<size_t> xv;
    for (const size_t t : ts) {
        F3 f{{0, 0, 0}};
        size_t i = 0;
        for (const size_t x : sorted_tet(t))
            if (x != v && i < 3) f[i++] = x;
        if (lk_t(t, ov) == 0) continue;
        X.push_back(f);
        for (const E2& e : edges_of_face(f)) xe.insert(e);
        xv.insert(f.begin(), f.end());
    }
    if (X.empty()) return 0;
    std::vector<size_t> p(X.size());
    std::iota(p.begin(), p.end(), size_t(0));
    const std::function<size_t(size_t)> r = [&](const size_t i0) {
        return p[i0] == i0 ? i0 : (p[i0] = r(p[i0]));
    };
    std::map<size_t, std::vector<size_t>> at;
    for (size_t i0 = 0; i0 < X.size(); ++i0)
        for (const size_t w : X[i0]) at[w].push_back(i0);
    for (const auto& [w, idx] : at) { // one fan at w
        std::vector<size_t> q(idx.size());
        std::iota(q.begin(), q.end(), size_t(0));
        const std::function<size_t(size_t)> rq = [&](const size_t i0) {
            return q[i0] == i0 ? i0 : (q[i0] = rq(q[i0]));
        };
        for (size_t a = 0; a < idx.size(); ++a)
            for (size_t b = a + 1; b < idx.size(); ++b) {
                size_t common = 0;
                for (const size_t x : X[idx[a]])
                    common += std::find(X[idx[b]].begin(), X[idx[b]].end(), x) != X[idx[b]].end();
                if (common >= 2) q[rq(a)] = rq(b);
            }
        size_t n = 0;
        for (size_t a = 0; a < idx.size(); ++a) n += rq(a) == a;
        if (n > 1) return 2;
    }
    std::map<E2, size_t> first; // connected through edges
    for (size_t i0 = 0; i0 < X.size(); ++i0)
        for (const E2& e : edges_of_face(X[i0])) {
            const auto [it, ins] = first.insert({e, i0});
            if (!ins) p[r(i0)] = r(it->second);
        }
    size_t n = 0;
    for (size_t i0 = 0; i0 < X.size(); ++i0) n += r(i0) == i0;
    if (n != 1) return 2;
    const long chi = long(xv.size()) - long(xe.size()) + long(X.size());
    return chi == 1 || chi == 2 ? 1 : 2;
}

bool Growth3d::lk_links_ok(const size_t v, const LkOver& ov)
{
    return lk_low_v(v) || lk_shape(v, ov) != 2;
}

// The manifold rule (links) at an edge e in the state ov: Lk_{O_k}(e), the edges
// opposite e in the tets of O at e, is an arc, a circle, or empty. It lies in Lk(e), an arc or
// a circle, so it is one iff it is connected: the tets joined through the faces at e.
// Failure that motivated it: I = a tet (u,w,p,q) and a curve edge at u and one at w; the claim
// of (u,w,a,b), a and b not in O, passes at a and b, and O would touch itself along (u,w), an
// edge not in I_{<k} (gk_jprime.review.txt, A).
bool Growth3d::lk_edge_ok(const E2& e, const LkOver& ov)
{
    std::vector<E2> op;
    for (const size_t t : tids_at_edge(e[0], e[1])) {
        if (lk_t(t, ov) == 0) continue;
        E2 o{{0, 0}};
        size_t i = 0;
        for (const size_t x : sorted_tet(t))
            if (x != e[0] && x != e[1] && i < 2) o[i++] = x;
        op.push_back(o);
    }
    if (op.empty()) return true;
    std::vector<char> in(op.size(), 0);
    std::vector<size_t> stack{0};
    in[0] = 1;
    size_t n = 1;
    while (!stack.empty()) {
        const E2 c = op[stack.back()];
        stack.pop_back();
        for (size_t j = 0; j < op.size(); ++j)
            if (!in[j] &&
                (op[j][0] == c[0] || op[j][0] == c[1] || op[j][1] == c[0] || op[j][1] == c[1])) {
                in[j] = 1;
                ++n;
                stack.push_back(j);
            }
    }
    return n == op.size();
}

// Rank over Z2 of a 0/1 matrix given as rows of bits.
size_t Growth3d::lk_rank2(std::vector<std::vector<uint64_t>> m)
{
    size_t rank = 0;
    const size_t words = m.empty() ? 0 : m[0].size();
    for (size_t c = 0; c < words * 64 && rank < m.size(); ++c) {
        const size_t w = c / 64;
        const uint64_t bit = uint64_t(1) << (c % 64);
        size_t piv = rank;
        while (piv < m.size() && !(m[piv][w] & bit)) ++piv;
        if (piv == m.size()) continue;
        std::swap(m[piv], m[rank]);
        for (size_t i0 = 0; i0 < m.size(); ++i0)
            if (i0 != rank && (m[i0][w] & bit))
                for (size_t k0 = 0; k0 < words; ++k0) m[i0][k0] ^= m[rank][k0];
        ++rank;
    }
    return rank;
}

// The meeting set C n S of the tets T and the state S (ov): the vertices, edges and faces of T
// in O in that state (no tet of T is in S). Its Betti numbers over Z2, from the ranks r1, r2 of
// the edge-vertex and face-edge incidences: b0 = V - r1, b1 = E - r1 - r2, b2 = F - r2. C n S
// is contractible iff b0 = 1, b1 = b2 = 0: a subcomplex of R^3 has no torsion, and Theorem 3's
// proof gives contractible from the homology of a point for d <= 3.
std::array<long, 3> Growth3d::lk_betti(const std::vector<size_t>& T, const LkOver& ov)
{
    std::set<size_t> V;
    std::set<E2> E;
    std::set<F3> Fs;
    for (const size_t t : T) {
        const T4 q = sorted_tet(t);
        for (const size_t x : q)
            if (lk_v(x, ov) != 0) V.insert(x);
        for (const E2& e : edges_of_tet(q))
            if (lk_e(e, ov) != 0) E.insert(e);
        for (const F3& f : faces_of(q))
            if (lk_f(f, ov) != 0) Fs.insert(f);
    }
    std::map<size_t, size_t> vi;
    std::map<E2, size_t> ei;
    for (const size_t x : V) vi.emplace(x, vi.size());
    for (const E2& e : E) ei.emplace(e, ei.size());
    std::vector<std::vector<uint64_t>> d1(E.size(), std::vector<uint64_t>(V.size() / 64 + 1, 0));
    std::vector<std::vector<uint64_t>> d2(Fs.size(), std::vector<uint64_t>(E.size() / 64 + 1, 0));
    size_t i0 = 0;
    for (const E2& e : E) {
        for (const size_t x : e) {
            const auto it = vi.find(x);
            if (it != vi.end()) d1[i0][it->second / 64] |= uint64_t(1) << (it->second % 64);
        }
        ++i0;
    }
    i0 = 0;
    for (const F3& f : Fs) {
        for (const E2& e : edges_of_face(f)) {
            const auto it = ei.find(e);
            if (it != ei.end()) d2[i0][it->second / 64] |= uint64_t(1) << (it->second % 64);
        }
        ++i0;
    }
    const size_t r1 = lk_rank2(d1), r2 = lk_rank2(d2);
    return std::array<long, 3>{
        {long(V.size()) - long(r1),
         long(E.size()) - long(r1) - long(r2),
         long(Fs.size()) - long(r2)}};
}

// L for a claim of the tets T: T and their faces with label 0 get label 2 (claim() adds the
// faces not in O, and the commit writes label 2).
Growth3d::LkOver Growth3d::lk_after_claim(const std::vector<size_t>& T)
{
    LkOver ov;
    for (const size_t t : T) {
        const T4 q = sorted_tet(t);
        ov.t[t] = 2;
        for (const F3& f : faces_of(q))
            if (lk_f(f, ov) == 0) ov.f[f] = 2;
        for (const E2& e : edges_of_tet(q))
            if (lk_e(e, ov) == 0) ov.e[e] = 2;
        for (const size_t x : q)
            if (lk_v(x, ov) == 0) ov.v[x] = 2;
    }
    return ov;
}

// S for a give-up of the tets T, with Rule 1 (purity): T get label 0, then every face, edge
// and vertex of T with label 2 that lies in no tet of O gets label 0; label 1 (I, points of I
// included) is never changed. Reads the tets at the faces, edges and vertices of T, one ring
// outside the closed star of s, as the PURE removal at the release does.
Growth3d::LkOver Growth3d::lk_after_giveup(const std::vector<size_t>& T)
{
    LkOver ov;
    for (const size_t t : T) ov.t[t] = 0;
    const auto none = [&](const std::vector<size_t>& ts) {
        for (const size_t u : ts)
            if (lk_t(u, ov) != 0) return false;
        return true;
    };
    for (const size_t t : T) {
        const T4 q = sorted_tet(t);
        for (const F3& f : faces_of(q))
            if (lk_f(f, ov) == 2 && none(tids_at_face(f))) ov.f[f] = 0;
        for (const E2& e : edges_of_tet(q))
            if (lk_e(e, ov) == 2 && none(tids_at_edge(e[0], e[1]))) ov.e[e] = 0;
        for (const size_t x : q)
            if (lk_v(x, ov) == 2 && none(tids_at(x))) ov.v[x] = 0;
    }
    return ov;
}

Growth3d::LkRes Growth3d::lk_decide(
    const size_t s,
    const std::vector<size_t>& T,
    const bool is_claim,
    const bool self)
{
    LkRes r;
    r.after = is_claim ? lk_after_claim(T) : lk_after_giveup(T);
    // The manifold rule: "An operation at s is made only if, after it, ... The manifold
    // rule reads only the state after the operation, so it is the same for claims and
    // give-ups" (main.tex, sec:onedim). The state before is not read; the meeting set is
    // taken in the smaller state.
    const LkOver& Av = r.after;
    if (!lk_links_ok(s, Av)) {
        r.why = 1;
        return r;
    }
    std::set<size_t> vs;
    for (const size_t t : T)
        for (const size_t x : sorted_tet(t)) vs.insert(x);
    for (const size_t x : vs)
        if (x != s && !lk_links_ok(x, Av)) {
            r.why = 2;
            return r;
        }
    // the edges of C with both ends in I_{<k}, themselves not in it
    std::set<size_t> lo;
    for (const size_t x : vs)
        if (lk_low_v(x)) lo.insert(x);
    std::set<E2> es;
    for (const size_t t : T)
        for (const E2& e : edges_of_tet(sorted_tet(t)))
            if (lo.count(e[0]) && lo.count(e[1]) && !lk_low_e(e)) es.insert(e);
    for (const E2& e : es) {
        if (lk_edge_ok(e, Av)) continue;
        r.why = 2;
        r.edge = true;
        return r;
    }
    if (!self) {
        r.betti = lk_betti(T, is_claim ? LkOver{} : Av);
        if (!(r.betti[0] == 1 && r.betti[1] == 0 && r.betti[2] == 0)) r.why = 3;
    }
    return r;
}

// Task LK1, log only: the inputs outside main.tex section 4.1's premise (I = tets with their
// faces, and points), counted on the labels at the start of Growth (O = I here): faces and
// edges of label 1 in no tet of label 1; vertices of label 1 in no tet of label 1 (points of I,
// or vertices of such faces and edges); vertices of label 1 where the manifold rule (links)
// fails. No special case follows from them: the rule decides as written.
void Growth3d::check_input()
{
    {
        size_t nf = 0, ne = 0, nv_pt = 0, nv_low = 0, nv_bad = 0, nv1 = 0;
        const auto any1 = [&](const std::vector<size_t>& ts) {
            for (const size_t u : ts)
                if (m_mesh.m_tet_attribute[u].label == 1) return true;
            return false;
        };
        for (const F3& f : all_faces())
            if (m_mesh.m_face_extra[fid_of(f)].label == 1 && !any1(tids_at_face(f))) ++nf;
        for (const auto& [a, b] : all_edges())
            if (m_mesh.m_edge_attribute[eid_of(a, b)].label == 1 && !any1(tids_at_edge(a, b))) ++ne;
        for (const Tuple& tv : m_mesh.get_vertices()) {
            const size_t v = tv.vid(m_mesh);
            if (m_mesh.m_vertex_extra[v].label != 1) continue;
            ++nv1;
            // The outside of the domain is forbidden, and the rules at a vertex of I_{<k} are
            // stated for a vertex off dOmega only: the run stops where I_{<k} has a vertex on
            // dOmega.
            if (m_mesh.vertex_is_on_domain_boundary(v) && lk_low_v(v))
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: vertex {} at ({:.6g}, {:.6g}, {:.6g}), of an edge or "
                    "a triangle of the input complex that is in none of its tetrahedra, lies on "
                    "the boundary of the domain; the outside of the domain is forbidden, and the "
                    "rules are not stated there",
                    v,
                    P(v)[0],
                    P(v)[1],
                    P(v)[2]);
            if (!any1(tids_at(v))) {
                bool low = false;
                for (const size_t y : m_mesh.get_one_ring_vids_for_vertex(v))
                    low = low || m_mesh.m_edge_attribute[eid_of(v, y)].label != 0;
                ++(low ? nv_low : nv_pt);
            }
            if (!lk_links_ok(v, LkOver{})) ++nv_bad;
        }
        logger().info(
            "\t[grow] LINKS setup (start of Growth): vertices of label 1 {}; outside section 4.1's "
            "premise: faces of label 1 in no tet of label 1 {}, edges {}, vertices of label 1 in "
            "no tet of label 1 with a labelled edge {}; points of I {}; vertices of label 1 where "
            "the manifold rule (links) fails {}",
            nv1,
            nf,
            ne,
            nv_low,
            nv_pt,
            nv_bad);
    }
}

// Task LK1, log only: count an operation's refusal (side 0 claim, 1 give-up)
void Growth3d::lk_note(const int side, const size_t s, const LkRes& w, const size_t n)
{
    if (w.why == 0) return;
    (w.why == 1 ? m_lk_r2s : (w.why == 2 ? m_lk_r2o : m_lk_meet))[size_t(side)]++;
    m_lk_edge_n[size_t(side)] += w.edge;
    if (m_lk_lines++ < 40)
        logger().info(
            "\t[grow] LINKS {} at {} of {} tets refused by {}; Betti of the meeting set {} {} "
            "{}",
            side == 0 ? "claim" : "give-up",
            s,
            n,
            w.why == 1
                ? "the manifold rule (links) at s"
                : (w.why == 2 ? "the manifold rule (links) at another vertex" : "the meeting set"),
            w.betti[0],
            w.betti[1],
            w.betti[2]);
}

bool Growth3d::edge_exists(const size_t a, const size_t b)
{
    return !tids_at_edge(a, b).empty();
}

// "A d-simplex is large if its size is at least l" (main.tex, sec:termination), decided
// exactly.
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
