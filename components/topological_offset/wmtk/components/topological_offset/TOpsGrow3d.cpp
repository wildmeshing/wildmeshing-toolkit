#include "TOpsGrowExact.hpp"
#include "TOpsGrowR1253.hpp"
#include "TopoOffsetTetMesh.h"

#include "SimplicialComplexBVH.hpp"

#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/predicates.hpp>


#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {
// CANDU_KEEP_CUT (prototype): the mesh's connectivity, private in the engine, read and written back
// when a max_tol cut is undone. An explicit instantiation may name a private member.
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
    for (const size_t t : get_incident_tids_for_edge(f[0], f[1])) {
        const auto vs = oriented_tet_vids(t);
        if (std::find(vs.begin(), vs.end(), f[2]) == vs.end()) continue;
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

// DIAGNOSTIC DIAG_NO_FOLD_CLAIM (12-25), log only: the closest point of a triangle to p
// (Ericson, Real-Time Collision Detection, 5.1.5), for the distance of a fold edge to the
// forbidden simplices.
Eigen::Vector3d nf_closest_tri(
    const Eigen::Vector3d& p,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b,
    const Eigen::Vector3d& c)
{
    const Eigen::Vector3d ab = b - a, ac = c - a, ap = p - a;
    const double d1 = ab.dot(ap), d2 = ac.dot(ap);
    if (d1 <= 0 && d2 <= 0) return a;
    const Eigen::Vector3d bp = p - b;
    const double d3 = ab.dot(bp), d4 = ac.dot(bp);
    if (d3 >= 0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + (d1 / (d1 - d3)) * ab;
    const Eigen::Vector3d cp = p - c;
    const double d5 = ab.dot(cp), d6 = ac.dot(cp);
    if (d6 >= 0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + (d2 / (d2 - d6)) * ac;
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0)
        return b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b);
    const double den = va + vb + vc;
    if (!(std::abs(den) > 0)) return a;
    return a + ab * (vb / den) + ac * (vc / den);
}
thread_local const std::function<int(size_t, size_t)>* g_feature_e_hook = nullptr;
thread_local const std::function<int(const std::array<size_t, 3>&)>* g_feature_f_hook = nullptr;
thread_local const TrackedFeatures* g_feature_tf =
    nullptr; // the memo's features; others read directly
// 12-16 night, exact: a hash of a simplex's sorted vertices, for the feature memo and the
// band maps of t_ops_grow(), which are read by find, written by emplace or [] and erased, never
// walked in order, so a hashed map answers every read as the ordered one did. MEASURED (macOS
// sample, n37 wall, round 1 R3b): 44% of the pass in the ordered maps' lookups.
struct SimplexHash
{
    static uint64_t mix(uint64_t x)
    {
        x += 0x9e3779b97f4a7c15ULL;
        x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
        x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
        return x ^ (x >> 31);
    }
    template <size_t N>
    size_t operator()(const std::array<size_t, N>& a) const
    {
        uint64_t h = 0;
        for (const size_t x : a) h = mix(h ^ uint64_t(x));
        return size_t(h);
    }
    size_t operator()(const size_t v) const { return size_t(mix(uint64_t(v))); }
};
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
            size_t nt = 0;
            for (const size_t t : get_incident_tids_for_edge(f[0], f[1])) {
                const auto vs = oriented_tet_vids(t);
                nt += std::find(vs.begin(), vs.end(), f[2]) != vs.end();
            }
            if (nt < 2) around.insert({-1});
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
        std::vector<size_t> us;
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
                us.insert(us.end(), o.begin(), o.end());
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
            std::sort(us.begin(), us.end());
            us.erase(std::unique(us.begin(), us.end()), us.end());
            const std::vector<size_t>& tv = get_one_ring_tids_for_vertex(v);
            for (const size_t u : us) {
                // the engine's edge id (TetMesh::Tuple::eid()): the lowest tet at both ends
                // times 6 plus the edge's local index there; tv and u's list are sorted
                const std::vector<size_t>& tu = get_one_ring_tids_for_vertex(u);
                size_t i = 0, j = 0, eid = size_t(-1);
                while (i < tv.size() && j < tu.size() && eid == size_t(-1)) {
                    if (tv[i] < tu[j]) {
                        ++i;
                    } else if (tu[j] < tv[i]) {
                        ++j;
                    } else {
                        const std::array<size_t, 4> vs = oriented_tet_vids(tv[i]);
                        for (int le = 0; le < 6; ++le) {
                            const size_t x = vs[size_t(m_local_edges[size_t(le)][0])];
                            const size_t y = vs[size_t(m_local_edges[size_t(le)][1])];
                            if ((x == v && y == u) || (x == u && y == v))
                                eid = tv[i] * 6 + size_t(le);
                        }
                        if (eid == size_t(-1)) eid = tuple_from_edge({{v, u}}).eid(*this);
                    }
                }
                if (eid == size_t(-1)) eid = tuple_from_edge({{v, u}}).eid(*this);
                for (const auto& [id, bit] : m_edge_tag_bit) {
                    if (edge_has_tag(eid, bit) && !tf.skip.count(id)) plain = false;
                }
                if (!plain) break;
            }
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
        std::set<std::array<size_t, 3>> faces;
        for (const size_t t : get_one_ring_tids_for_vertex(v)) {
            const auto vs = oriented_tet_vids(t);
            for (int i = 0; i < 4; ++i) {
                if (vs[size_t(i)] != v) continue;
                for (int j = 0; j < 4; ++j) {
                    for (int l = j + 1; l < 4; ++l) {
                        if (j == i || l == i) continue;
                        std::array<size_t, 3> f{{v, vs[size_t(j)], vs[size_t(l)]}};
                        std::sort(f.begin(), f.end());
                        faces.insert(f);
                    }
                }
            }
        }
        for (const auto& f : faces) {
            size_t nt = 0;
            for (const size_t t : get_incident_tids_for_edge(f[0], f[1])) {
                const auto vs = oriented_tet_vids(t);
                nt += std::find(vs.begin(), vs.end(), f[2]) != vs.end();
            }
            if (nt < 2) around.insert({-1});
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

// EXPERIMENTAL_t_ops_grow on tet meshes: the 3D twin of TopoOffsetTriMesh::t_ops_grow()
// (TOpsGrow2d.cpp), the growth loop of offset-runs/loop_v01_cpp_2026-12-06/vertex_take/DESIGN.md
// (D relative to the take at s; precondition (C), PRECONDITION_C.md; termination open). 2D says
// what each rule is, why, and what measured it; the comments here say where 3D differs and why
// (the checks of vertex_take/PORT_3D_CHECK_12-13.md). Cells are tets: a simplex is a vertex, an
// edge, a face or a tet, and Lk(s) is a triangulated surface, so (C) also reads faces (s, x, y)
// and tets (s, x, y, z).
//
// Membership in O is per simplex: the vertex, edge, face and tet labels (1 on I, 2 on the rest of
// O, 0 off O). The split hooks (EdgeSplittingTet.cpp, THE SPLIT RULE) carry a simplex's label and
// its region and face tags to its pieces; the edge tags (curves), held by edge id in the engine's
// feature tags once hold_curves_and_points() has run, are carried by the edge split's hooks and,
// for the face and tet splits, here (split_cells(), below).
void TopoOffsetTetMesh::t_ops_grow()
{
    // No direction, as 2D's: I is what the selection names, a tag expression or tracked features
    // (label_input_complex()), and the side the band grows into is the forbidden features' alone.
    using Direction = Parameters::Offset::Direction;
    const size_t nb = m_offset_params.offsets.size();
    for (size_t k = 0; k < nb; ++k) {
        if (m_offset_params.direction(k) != Direction::Out)
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: no direction; select a region's boundary as tracked "
                "features and forbid the side not to grow into");
    }
    // Keys of the 12-12 rules, which 3D ran until this port (7063be466e); 2D refuses them too.
    if (m_offset_params.t_ops_grow_subcomplex || m_offset_params.t_ops_grow_no_refusals ||
        m_offset_params.t_ops_grow_claim_joinable || m_offset_params.t_ops_grow_ids_descending ||
        m_offset_params.t_ops_grow_split_unjoinable_notches) {
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: _subcomplex, _no_refusals, _claim_joinable, _ids_descending "
            "and _split_unjoinable_notches belong to the 12-12 rules, which no loop runs now");
    }
    if (!m_band_exact)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the band integral is not built");
    if (NUM_THREADS != 0) log_and_throw_error("EXPERIMENTAL_t_ops_grow: num_threads 0 only");
    const auto t_start = std::chrono::steady_clock::now();
    const auto elapsed = [&]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    };
    const double delta = region_delta(-1);
    const std::shared_ptr<const ExactBandIntegral>& bx = band_exact_for(-1);
    // Contract, the metric: f = the exact distance to I. tol is tau, the vertex tolerance, fixed
    // for the run (main.tex, sec:offset); init() checked max_tol > tau and 0 < tau' < min(tau,
    // max_tol - tau) exactly. As 2D's.
    const double tol = m_offset_params.t_ops_grow_tau;
    const auto P = [&](const size_t v) -> const Vector3d& { return m_vertex_attribute[v].m_posf; };
    // 12-16 night, exact: bx->distance(P(v)) kept per vertex with the position it was
    // read at, and read again when the position differs in any bit (a move, a new vertex in a
    // freed slot). MEASURED (macOS sample, n40 wall, round 1 R3b): 7% of the pass in the
    // distances of the claim probe's within(x).
    std::vector<std::array<double, 4>> dist_memo;
    const auto dist = [&](const size_t v) {
        const Vector3d& p = P(v);
        if (v >= dist_memo.size()) {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            dist_memo.resize(std::max(v + 1, 2 * dist_memo.size()), {{nan, nan, nan, nan}});
        }
        std::array<double, 4>& m = dist_memo[v];
        if (std::memcmp(m.data(), p.data(), 3 * sizeof(double)) == 0) return m[3];
        const double d = bx->distance(p);
        m = {{p[0], p[1], p[2], d}};
        return d;
    };
    // I_0, "the input complex at the start" (main.tex, sec:offset), read from the labels before
    // Growth changes the mesh: the simplices of label 1, at their exact positions.
    //
    // The outside of the domain is forbidden: O may lie on the boundary of the domain, dOmega (the
    // faces in exactly one tet, with their edges and vertices), and may not cross it, by the same
    // rules as at any forbidden simplex. The mesh has no tet outside, so the places that read one
    // say so themselves:
    //  - a vertex, an edge or a face of O on dOmega is on the front whatever the tets at it are
    //    (on_front(), exit_front(), count_folds());
    //  - the link of a vertex of dOmega, a disc of the mesh, is closed to a sphere by triangles
    //    outside, never in O (lk_shape()).
    // Every other rule reads the mesh alone: a simplex outside breaks no pre-condition, as it is
    // forbidden and a face of no allowed simplex, and it has no f, no size and no energy. As 2D's.
    const grow_exact::InputComplex I0 = [&]() {
        std::vector<Vector3r> V;
        std::vector<int64_t> at(vert_capacity(), -1);
        std::vector<std::vector<int64_t>> S;
        const auto add = [&](const auto& vs) {
            S.emplace_back();
            for (const size_t v : vs) {
                if (at[v] < 0) {
                    at[v] = int64_t(V.size());
                    V.push_back(m_vertex_attribute[v].pos());
                }
                S.back().push_back(at[v]);
            }
        };
        for (const Tuple& t : get_tets())
            if (m_tet_attribute[t.tid(*this)].label == 1) add(oriented_tet_vids(t));
        for (const Tuple& t : get_faces())
            if (m_face_extra[t.fid(*this)].label == 1) add(get_face_vids(t));
        for (const Tuple& t : get_edges())
            if (m_edge_attribute[t.eid(*this)].label == 1)
                add(std::array<size_t, 2>{{t.vid(*this), t.switch_vertex(*this).vid(*this)}});
        for (const Tuple& t : get_vertices())
            if (m_vertex_extra[t.vid(*this)].label == 1) add(std::array<size_t, 1>{{t.vid(*this)}});
        return grow_exact::InputComplex(std::move(V), S);
    }();
    // l_k: EXPERIMENTAL_t_ops_growth_termination_len, explicit and separate from the trace's
    // tolerance. As 2D's.
    const double l_term = m_offset_params.t_ops_growth_termination_len;
    if (!(l_term > 0.))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: EXPERIMENTAL_t_ops_growth_termination_len must be set (> 0)");
    const Rational l_exact(l_term); // the guard l of the pre-condition
    // The stall refinement's state and its log counts (the exit check, below).
    double sr_prev = 0.;
    int sr_cooldown = 0;
    size_t gap_opp_cuts = 0; // the gap cut's bisections of edges off s with a forbidden end
    // DIAGNOSTIC CANDIDATE U: the four switches, as 2D's (TOpsGrow2d.cpp says each).
    //  CANDU_CUTWHEN (with CANDU_WAIT 1; default "first"): "first" = part 1 makes a gap cut at
    //   every front vertex where one is due; "waited" = part 1 makes a gap cut only at a front
    //   vertex that waited in the previous round's Growth phase (taken in part 2, the pre-condition
    //   failed) and where one is due now; the round 1 Growth phase makes none.
    //  CANDU_N 0 (the default here, 1fefe54e81 port): the candidate is off and every other switch
    //   with it: today's Growth phase, operation, gap cut and exit test (stage 25, byte for byte).
    //  CANDU_SMEASURE 1 (log only, with CANDU_N 0): read the per-round counts of the CANDU line
    //   (pre-condition, dry run) in today's code too.
    //  CANDU_ONEPASS 1 (default 0; with CANDU_N 0): today's two queues, but the Growth phase ends
    //   after the first pass through queue2, and what that pass changes puts nothing into queue1.
    //  CANDU_ONEPASS 2: the pass through queue2 fills queue1 as today; queue1 is then drained once
    //   more, a vertex whose pre-condition fails there goes into no queue, and the Growth phase
    //   ends.
    //  CANDU_NO_QUEUE_NEW 1 (default 0; with CANDU_N 0; may be set with CANDU_ONEPASS): a vertex
    //   made in this Growth phase by a cut of an offset growth operation (the root, rise and dip
    //   cuts, cu_star()) is put in no queue in this Growth phase; a vertex made by an edge split of
    //   a gap cut is put in queue1 as today, and every other insertion into queue1 is today's. The
    //   cut's vertex gets its turn in the next round's Growth phase, which puts every front vertex
    //   in queue1. Diagnostic (Uday 12-25 only).
    //  CANDU_CUT_AT_S 1 (default 0; with CANDU_N 0; may be set with CANDU_ONEPASS or
    //   CANDU_NO_QUEUE_NEW): the cut of an offset growth operation at s applies the cut rules only
    //   to the faces of the d-simplices that contain s, in passes, until no rule applies to such a
    //   face; the d-simplices at s that its own cuts make are read, the vertices its cuts made add
    //   none (the CANDU_LOCAL reading of the cut). Everything else is today's. Diagnostic (Uday
    //   12-25, "may one operation's cuts travel, or do they stop at the cells at s?").
    const auto u_env = [](const char* name, const int dflt) {
        const char* e = std::getenv(name);
        return e && *e ? std::atoi(e) : dflt;
    };
    const int u_n = std::max(0, u_env("CANDU_N", 0));
    const bool u_on = u_n > 0;
    const bool u_cutats = !u_on && u_env("CANDU_CUT_AT_S", 0) == 1;
    // CANDU_CUT_LISTED=1 (with CANDU_CUT_AT_S=1; unset = no change; Uday 12-26): the
    // faces of the d-simplices at s are listed when a pass starts, and every listed face still in
    // the mesh is cut, also one that an earlier cut of the same pass took out of the d-simplices at
    // s. The vertices made add no d-simplices, so an operation still cuts only faces that were at
    // s. Motivation: screw_tip out, max_tol 5 tau: the root cut of the edge from s to a beyond
    // vertex took the triangle opposite s (lowest point 5.49 tau inside, a dip cut due) out of the
    // tets at s; it was passed over, a smaller triangle was cut at the same point instead, and the
    // new vertex was the next s with the same tet: 28 operations at one point, the Growth phase
    // never ended.
    const bool u_listed = u_cutats && u_env("CANDU_CUT_LISTED", 0) == 1;
    // CANDU_MT_SWEEP=3 (diagnostic; unset = no change; Uday 12-25, 12-26, "bring the front to the
    // tol with max_tol off (no canyons), and then handle max_tol"): 2D's CANDU_MT_SWEEP 3, one
    // dimension up. An offset growth operation makes root cuts
    // only. After the Q1 / Q2 passes of a Growth phase, a sweep lists every edge and every triangle
    // of the tets at the front vertices to which a rise or a dip rule applies and cuts each once
    // (an edge's rise at its largest f), edges first, no claim, no give-up; then the front vertices
    // it
    // made go into queue1 and the Q1 / Q2 passes run again. The pair repeats until a sweep cuts
    // nothing (guard: 100 sweeps). Why: screw_tip out, max_tol 5 tau, claims that make a fold
    // refused: the first canyons start at vertices of dip cuts made while the front still advances
    // (144 front vertices left inside); with max_tol off none is left and there is no fold.
    // CANDU_MT_SWEEP=1: one sweep in a Growth phase, not repeated (as 2D's 1); the rest is left to
    // the next round, after the remeshing (Uday 12-26). Why: with 3, screw_tip out,
    // 39 % of the front triangles end thinner than 5 tau, none before the first sweep, and 142 of
    // the 164 folds are at such a triangle; the remeshing removes them, Growth cannot.
    // CANDU_MT_SWEEP=4 (Uday 12-26, for
    // every single cut): as 3, but one max_tol cut at a time: the cut, then the Q1 / Q2 passes until both
    // queues are empty, then the next listed face, if the rule still applies to it and it is still
    // at a front vertex that Growth takes. So every max_tol cut starts from a front at the level
    // set. Why: clipped screw out, 3 with no fold allowed: the vertices of a sweep lie next to each
    // other up to 36 tau inside; Growth lifts one while its neighbour is still deep, and 5 canyons
    // stay, the deepest 27 tau.
    const int u_swp = u_on ? 0 : u_env("CANDU_MT_SWEEP", 0);
    const int u_qr = u_env("CANDU_QUEUE_RULE", 0); // the comment at qr_takes
    // CANDU_KEEP_CUT=1 (with CANDU_MT_SWEEP 4; unset = no change; 12-26, "make sure growth never
    // creates a fold", "avoid ever forming a canyon"): a max_tol cut is kept only if Growth
    // finishes it. Before the cut every front vertex is on the level set or was left before; if,
    // after the cut
    // and the Q1 / Q2 passes that follow, a front vertex is off the level set that was not one
    // before, the mesh and O are put back as they were before the cut, and the edge or triangle
    // stays past max_tol. It is tried again once a tet at one of its vertices has changed; the
    // sweeps end when one keeps no cut. Only front edges and front triangles are listed: they alone
    // are part of the result, and next to an undone cut the cuts of other faces repeated for ever.
    // The farthest edge from the level set is cut first, and an edge waits while a farther one of
    // its two front triangles is past max_tol. Why: next to an edge whose cut is undone, every cut
    // made new front edges to its ends, past max_tol again (609 -> 1404 in 14 sweeps). For the same
    // reason a cut is also undone when it gives the front a new edge or triangle past max_tol that
    // is as far from the level set as the one that was cut, or farther: each kept cut replaces one
    // by nearer ones only. It is undone too when it puts a new vertex on the front at an edge
    // shorter than l, the length the remeshing works to, from a front vertex that was there: so
    // only finitely many cuts are kept. Such a vertex is never needed: f is 1-Lipschitz, so a point
    // past max_tol is at least max_tol - tau = 2 l from both ends of its edge. Two new vertices may
    // be nearer to each other; the remeshing collapses their edge. Why: one long edge was cut again
    // in every sweep, its end moving by 0.1 to 2 tau each time. The growth of a trial is local: a
    // vertex is taken only if it is new or a vertex of the tets at the edge, triangle or front
    // vertex the trial is for. Why: clipped screw out, round 2: a trial also took the other edges
    // past max_tol around it and made up to 2000 vertices before it was undone; clipped screw in,
    // round 3: the trials of some 90 front vertices off the level set each took all the others next
    // to them too, 450 splits and 0.35 s each, and were undone. A front vertex whose trial is
    // undone has a second one that takes the other front vertices off the level set too, and all
    // those it took wait until a tet at them changes. Why: without it 40 front vertices next to
    // each other stay beyond (clipped screw in). The fold test is read at the end of the trial, the
    // cut and all the growth after it being one operation: it is undone if it makes a fold. Why:
    // the test at every claim refuses a claim that covers a thin cell next to it, which the claim
    // at a neighbour would take (screw, 6 of the first 9 undone cuts). A cut undone so is tried a
    // second time with the test at every claim. Why: clipped screw out, one cut at a time, no fold
    // allowed: 147 of 1864 cuts of round 1 leave front vertices inside (1 to 12 each), later cuts
    // next to them leave more, and 101 are inside at the end. From round 2 on, the first part of
    // the Growth phase is made of trials too: each front vertex off the level set, the farthest
    // first, is taken with all the growth after it, and that is kept only if the vertex is then not
    // off the level set any more, no other one is that was not before, and there is no new fold. A
    // front vertex on the level set is left to the max_tol cuts. Where both tries at a vertex are
    // undone, the gap cuts due at it are made and kept, and it is tried again: a gap cut changes
    // neither O nor the shape of the front, so there is nothing to undo in it. Why: clipped screw
    // in ended with one vertex at which a gap cut was due and undone in every round. Why: clipped
    // screw out, 4 front vertices are off the level set after round 1's remeshing, 26 after that
    // part.
    const bool u_keep = u_swp == 4 && u_env("CANDU_KEEP_CUT", 0) != 0;
    // CANDU_KEEP_SIZE (with CANDU_KEEP_CUT; unset = no change; 12-26, after Uday's): after each
    // Growth phase, at every front edge and triangle still past max_tol, and every front vertex off
    // the level set, the sizing scalar of the vertices of the tets at it is halved, each vertex
    // once per round, floored at l_term / l, then graded outward (gradation_smooth_sizing()); the
    // remeshing splits by it. Why: such an edge is left because a claim at its cut puts an old mesh
    // edge of 80 to 200 tau, as far from the level set, on the front (clipped screw out, 21 of the
    // last 36 undone tries); shorter edges there leave none that far. 1 = the exit test as it is, 2
    // = the run also goes on while such an edge has a vertex above the floor. CANDU_KEEP_WAIT=1
    // (unset = no change): an edge past max_tol waits for a farther one of a front triangle at it
    // only while that one is still to be tried. Why: it also waited for one whose try was undone,
    // which is not cut again: clipped screw out, max_tol 10 tau, 70 of the 98 edges left after
    // round 1 were waiting, none of them tried.
    const bool u_kwait = u_env("CANDU_KEEP_WAIT", 0) != 0;
    // CANDU_KEEP_STOP=1 (unset = until a sweep makes no cut): a sweep of max_tol cuts is repeated
    // only while it lowers the number of front edges and triangles past max_tol; the others wait
    // for the remeshing. Why: t100033 in, max_tol 20 tau, round 4: 24 sweeps, 100 s, and the number
    // went from 1326 to 2319.
    const bool u_kstop = u_env("CANDU_KEEP_STOP", 0) != 0;
    // CANDU_REDO=1 (unset = no change): the pass over the whole front that starts from I is undone
    // if it leaves a front vertex of the mesh it started from off the level set, or a fold; the
    // sizing is halved at the tets at those vertices and at the tets of that mesh that hold the
    // middle of a fold edge, the remeshing follows, and the next round starts with the pass again.
    // Why: such a vertex stays on I with the front around it at delta, and no operation gets it out
    // without a fold or a long run of gap cuts (screw15: two vertices out, two in, all lasting
    // folds around them).
    const bool u_redo = u_env("CANDU_REDO", 0) != 0;
    // CANDU_START_CUT=1 (prototype; with CANDU_REDO; unset = no change): before every pass from I,
    // every edge of the mesh outside O that has a point beyond the level set and no vertex beyond
    // is cut at its farthest point. One sweep: each new edge holds the new vertex, which is beyond.
    // Why: where the body is 1.0 to 1.2 times 2 delta thick (t126196, t100026, in) all mesh
    // vertices are within delta, the claims go through the gap between two sheets of the front, and
    // the pass was undone 10 rounds and more.
    const bool u_scut = u_env("CANDU_START_CUT", 0) != 0;
    // CANDU_UNREACH=1 (unset = no change): a front vertex off the level set does not count as left
    // behind where two parts of O face each other: the cells at it that are not in O and have no
    // vertex beyond lie in a gap that touches two components of O, which may not merge. Uday 12-25:
    // such vertices are left out of the count. Why: two_segments (1.25 apart, delta 1): 76, 1051,
    // 8702 vertices left at the plane between the two parts, the pass from I undone every round,
    // the mesh finer without end. A gap cut that is due there is still made, and the mesh is still
    // refined there while one is due (clause 1 of the exit test). Not covered: one part facing
    // itself around a hole. A test by V - E + F that did also took a few vertices in the grooves of
    // screw15 for such ones (out, max_tol 20 tau: two rounds more).
    const bool u_unr = u_env("CANDU_UNREACH", 0) != 0;
    // Value 1: of the remeshing after an undone pass only the splits run; 2: all of it. Why: the
    // other steps coarsen the input around I before the first pass (screw15 out: front vertices
    // 4460 -> 2549, and with max_tol on the runs that end in 41 s and 56 s do not end in 200 s).
    const bool u_redo_split = u_env("CANDU_REDO", 0) == 1;
    bool redo_first = true; // the next Growth phase starts from I
    size_t redo_n = 0;
    std::vector<size_t>
        redo_vs; // the vertices left by the pass just undone, and of the tets at its folds
    const int u_ksize = u_keep ? u_env("CANDU_KEEP_SIZE", 0) : 0;
    bool kc_on = false; // a max_tol cut is on trial
    std::set<size_t> kc_vs; // the vertices whose stars the trial may have changed
    std::set<size_t> kc_zone; // the vertices of the tets at what is cut
    bool kc_wide = false; // the trial also takes the other front vertices off the level set
    std::set<size_t> kc_took; // those it took
    size_t kc_v0 = 0; // the first vertex index of the trial
    std::string kc_dump; // the operation dump of the trial
    bool kc_buf = false; // CANDU_REDO: the dump of a pass that may be undone goes there too
    const bool u_local = (u_on && u_env("CANDU_LOCAL", 1) != 0) || u_cutats,
               u_onecut = u_on && u_env("CANDU_ONECUT", 1) != 0,
               u_wait = u_on && u_env("CANDU_WAIT", 1) != 0,
               u_onepass = !u_on && u_env("CANDU_ONEPASS", 0) == 1,
               u_thenq1 = !u_on && u_env("CANDU_ONEPASS", 0) == 2,
               u_noqnew = !u_on && u_env("CANDU_NO_QUEUE_NEW", 0) == 1,
               u_smeasure = u_env("CANDU_SMEASURE", 0) != 0;
    // CANDU_EXIT_AFTER_GROWTH 1 or 2 (default 0, unset = today's exit test): the 3D mirror of
    // 2D's switch (Uday 12-25 18:01 asked for the 3D page with it). The exit test is read at one
    // place, the end of each Growth phase, before the remeshing (Uday 12-25 17:40). 1 = the first
    // reading of clause 1 (a front vertex off the level set fails when the pre-condition holds);
    // 2 = Uday's correction 12-25 17:40 (it fails when a gap cut is due, i.e. the pre-condition
    // fails). The test and its log are at the exit check below.
    const int u_eag_mode = u_env("CANDU_EXIT_AFTER_GROWTH", 0);
    const bool u_eag = u_eag_mode == 1 || u_eag_mode == 2;
    const bool u_eag2 = u_eag_mode == 2;
    const bool u_cutwaited = [] {
        const char* e = std::getenv("CANDU_CUTWHEN");
        return e && std::string(e) == "waited";
    }();
    if (u_cutwaited && !u_wait)
        log_and_throw_error(
            "CANDU_CUTWHEN=waited is defined with CANDU_N >= 1 and CANDU_WAIT 1 only");
    // Log only: cuts of an operation at an edge or triangle that is not a face of a tet at s when
    // it is cut (0 by construction with CANDU_LOCAL), and listed ones passed over for that reason.
    size_t u_cut_off_star = 0, u_skip_off_star = 0;
    // CANDU_CUT_AT_S, log only (the CUT_AT_S line): per Growth phase, the cuts of offset growth
    // operations (ca_cuts) and those of them whose face (an edge or triangle) was in no d-simplex
    // at s when it was cut (ca_off; 0 with the switch); per run, the largest number of cuts in one
    // offset growth operation (ca_max; ca_op counts the take running now), with its round,
    // its s and the largest distance from s to a vertex its cuts made, in delta.
    size_t ca_cuts = 0, ca_off = 0, ca_op = 0, ca_max = 0;
    long ca_max_s = -1;
    int ca_max_round = 0;
    double ca_op_far = 0, ca_max_far = 0;
    // Per band: delta_k, its tolerance and f_k. As 2D's.
    std::vector<double> deltas(nb), tols(nb);
    std::vector<std::vector<int>> pieces(nb);
    for (size_t k = 0; k < nb; ++k) {
        deltas[k] = nb == 1 ? delta : m_offset_params.offsets[k].target_distance;
        tols[k] = m_offset_params.t_ops_grow_max_tol; // max_tol, fixed for the run
    }
    if (nb > 1) {
        for (size_t r = 0; r < m_region_band_exact.size() && r < m_region_offset.size(); ++r) {
            if (m_region_offset[r] >= 0 && size_t(m_region_offset[r]) < nb)
                pieces[size_t(m_region_offset[r])].push_back(int(r));
        }
        for (size_t k = 0; k < nb; ++k) {
            if (pieces[k].empty())
                log_and_throw_error("EXPERIMENTAL_t_ops_grow: entry {} has no input", k);
        }
    }
    const auto dist_k = [&](const int k, const Vector3d& q) {
        if (nb == 1) {
            return bx->distance(q);
        }
        double d = std::numeric_limits<double>::infinity();
        for (const int r : pieces[size_t(k)]) d = std::min(d, band_exact_for(r)->distance(q));
        return d;
    };
    // The two tolerances of main.tex, each fixed for the run: vtols[k] = tau, the vertex
    // tolerance (beyond f > delta + tau, inside f < delta - tau), and tols[k] = max_tol > tau, the
    // tolerance of the exit test and of the rise and dip cut rules. tols0[k] is tau too: the
    // vertex tests and the units of the logs that read it.
    std::vector<double> vtols(nb, tol);
    const std::vector<double> tols0 = vtols;
    // f^2 at a vertex, exact: "At a vertex they compare f^2, a rational number (lem:exact-edge),
    // with the square of the rational bound when the bound is positive; a bound that is not
    // positive decides alone" (main.tex, Implementation). Kept with the exact position it was read
    // at, the side of the level set there, and an id that no other vertex and no other position
    // has: what depends on the positions of some vertices alone is kept with their ids. cp: the
    // constants of the tests, exact values of the numbers given. dist() and dist_k(), in doubles,
    // are for the log and the pictures.
    const grow_exact::CutParams cp{
        Rational(delta),
        Rational(tol),
        Rational(m_offset_params.t_ops_grow_max_tol),
        Rational(m_offset_params.t_ops_grow_tau_prime)};
    struct VtxF
    {
        size_t id = 0; // 0: not read
        bool in_d = false; // the position is the doubles pd
        Vector3d pd;
        Vector3r p;
        Rational f2;
        grow_exact::Side side = grow_exact::Side::OnLevelSet;
    };
    std::deque<VtxF> vf_memo; // a deque: growing it keeps the references that vf() gave
    size_t vf_ids = 0;
    const auto vf = [&](const size_t v) -> const VtxF& {
        if (v >= vf_memo.size()) vf_memo.resize(v + 1);
        VtxF& m = vf_memo[v];
        const VertexAttributes& at = m_vertex_attribute[v];
        // Two positions held as doubles are equal exactly when their doubles are. Why: the rational
        // of each coordinate, made for this comparison alone, was 19 to 30 % of Growth and 36 %
        // of the collapses (v05_input1_out, screw15_out).
        const bool in_d = !at.m_exact.stored();
        bool same = m.id != 0;
        if (same && in_d && m.in_d)
            same = at.m_posf == m.pd;
        else
            for (int i = 0; i < 3 && same; ++i) same = at.pos_coord_equals(i, m.p[i]);
        m.in_d = in_d;
        if (in_d) m.pd = at.m_posf;
        if (!same) {
            m.id = ++vf_ids;
            m.p = at.pos();
            m.f2 = I0.sq_dist(m.p);
            m.side = grow_exact::side(m.f2, cp);
        }
        return m;
    };
    const auto f2 = [&](const size_t v) -> Rational { return vf(v).f2; };
    // "A point is beyond if f > delta + tau, on the level set if |f - delta| <= tau, and inside if
    // f < delta - tau" (main.tex, sec:offset).
    const auto beyond = [&](const size_t v) { return vf(v).side == grow_exact::Side::Beyond; };

    std::vector<CellTag> out_ids_k(nb);
    CellTag out_ids;
    for (size_t k = 0; k < nb; ++k) {
        for (const std::string& name : m_offset_params.offsets[k].output_tags) {
            const auto it = m_tag_name_to_id.find(name);
            if (it == m_tag_name_to_id.end()) {
                log_and_throw_error("EXPERIMENTAL_t_ops_grow: output tag {} is not a tag", name);
            }
            out_ids_k[k].insert(it->second);
            out_ids.insert(it->second);
        }
    }
    // Entries with the same output tags are one O. As 2D's.
    for (size_t k = 1; k < nb; ++k) {
        if (out_ids_k[k] != out_ids_k[0]) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: entry {} has other output tags than entry 1; entries "
                "with different output tags are not read yet (entries with the same output tags "
                "are one band)",
                k + 1);
        }
    }

    // The mesh's simplices, each by its sorted vertices.
    using E2 = std::array<size_t, 2>;
    using F3 = std::array<size_t, 3>;
    using T4 = std::array<size_t, 4>;
    const auto ekey = [](const size_t a, const size_t b) {
        return E2{{std::min(a, b), std::max(a, b)}};
    };
    const auto fkey = [](F3 f) {
        std::sort(f.begin(), f.end());
        return f;
    };
    const auto tkey = [](T4 t) {
        std::sort(t.begin(), t.end());
        return t;
    };
    // 12-16 night, exact: the engine's edge id, the lowest tet at both ends times 6 plus
    // the edge's local index there (TetMesh::Tuple::eid()), read by merging the two ends' sorted
    // tet lists, without tuple_from_edge()'s intersection, which builds the whole list first.
    // MEASURED (macOS sample, n43 wall, round 1 R3b): tuple_from_edge() 13% of the pass, inO_e()'s
    // reads mostly.
    const auto eid_of = [&](const size_t a, const size_t b) {
        const std::vector<size_t>& ta = get_one_ring_tids_for_vertex(a);
        const std::vector<size_t>& tb = get_one_ring_tids_for_vertex(b);
        size_t i = 0, j = 0, r = std::numeric_limits<size_t>::max();
        while (i < ta.size() && j < tb.size()) {
            if (ta[i] < tb[j]) {
                ++i;
            } else if (tb[j] < ta[i]) {
                ++j;
            } else {
                const std::array<size_t, 4> vs = oriented_tet_vids(ta[i]);
                for (int le = 0; le < 6; ++le) {
                    const size_t x = vs[size_t(m_local_edges[size_t(le)][0])];
                    const size_t y = vs[size_t(m_local_edges[size_t(le)][1])];
                    if ((x == a && y == b) || (x == b && y == a)) {
                        r = ta[i] * 6 + size_t(le);
                        break;
                    }
                }
                break;
            }
        }
        if (r == std::numeric_limits<size_t>::max()) return tuple_from_edge({{a, b}}).eid(*this);
        return r;
    };
    const auto fid_of = [&](const F3& f) { return std::get<1>(tuple_from_face(f)); };
    const auto sorted_tet = [&](const size_t tid) { return tkey(oriented_tet_vids(tid)); };
    const auto tid_of = [&](const T4& t) {
        return tuple_from_vids(t[0], t[1], t[2], t[3]).tid(*this);
    };
    const auto faces_of = [](const T4& t) {
        return std::array<F3, 4>{
            {{{t[0], t[1], t[2]}},
             {{t[0], t[1], t[3]}},
             {{t[0], t[2], t[3]}},
             {{t[1], t[2], t[3]}}}};
    };
    const auto edges_of_tet = [](const T4& t) {
        return std::array<E2, 6>{
            {{{t[0], t[1]}},
             {{t[0], t[2]}},
             {{t[0], t[3]}},
             {{t[1], t[2]}},
             {{t[1], t[3]}},
             {{t[2], t[3]}}}};
    };
    const auto edges_of_face = [](const F3& f) {
        return std::array<E2, 3>{{{{f[0], f[1]}}, {{f[0], f[2]}}, {{f[1], f[2]}}}};
    };
    const auto tids_at = [&](const size_t v) {
        return std::vector<size_t>(get_one_ring_tids_for_vertex(v)); // a copy: splits change it
    };
    const auto tids_at_edge = [&](const size_t a, const size_t b) {
        return get_incident_tids_for_edge(a, b);
    };
    // The tets at face f (one on the mesh boundary, else two).
    const auto tids_at_face = [&](const F3& f) {
        std::vector<size_t> ts;
        for (const size_t t : tids_at_edge(f[0], f[1])) {
            const T4 vs = oriented_tet_vids(t);
            if (std::find(vs.begin(), vs.end(), f[2]) != vs.end()) ts.push_back(t);
        }
        return ts;
    };
    // The faces at edge (a, b) and at vertex v, sorted.
    const auto faces_at_edge = [&](const size_t a, const size_t b) {
        std::set<F3> fs;
        for (const size_t t : tids_at_edge(a, b)) {
            for (const F3& f : faces_of(sorted_tet(t))) {
                if (std::find(f.begin(), f.end(), a) != f.end() &&
                    std::find(f.begin(), f.end(), b) != f.end())
                    fs.insert(f);
            }
        }
        return std::vector<F3>(fs.begin(), fs.end());
    };
    // 12-16 night, exact: sorted and unique as the std::set it replaces gave them.
    const auto faces_at = [&](const size_t v) {
        std::vector<F3> fs;
        for (const size_t t : tids_at(v)) {
            for (const F3& f : faces_of(sorted_tet(t))) {
                if (std::find(f.begin(), f.end(), v) != f.end()) fs.push_back(f);
            }
        }
        std::sort(fs.begin(), fs.end());
        fs.erase(std::unique(fs.begin(), fs.end()), fs.end());
        return fs;
    };
    const auto link = [&](const size_t s) {
        std::vector<size_t> r = get_one_ring_vids_for_vertex(s);
        std::sort(r.begin(), r.end());
        return r;
    };
    const auto all_edges = [&]() {
        std::vector<E2> es;
        for (const Tuple& e : get_edges())
            es.push_back(ekey(e.vid(*this), e.switch_vertex(*this).vid(*this)));
        return es;
    };
    const auto all_faces = [&]() {
        std::vector<F3> fs;
        for (const Tuple& f : get_faces()) fs.push_back(fkey(get_face_vids(f)));
        return fs;
    };
    const auto all_tids = [&]() {
        std::vector<size_t> ts;
        for (const Tuple& t : get_tets()) ts.push_back(t.tid(*this));
        return ts;
    };

    // Framework, the permission, as 2D's (TOpsGrow2d.cpp, "an opt-out way, where everything is
    // allowed, and the user specifies the forbidden ones"): every simplex lies in exactly one
    // tracked feature (TopoOffsetTetMesh::tracked_feature_*, 2D's one dimension up: a tet in its
    // region; a face in its surface if tracked, else in its tets' region; an edge in its curve,
    // else in the surface of its two tracked faces, else in its tets' region; a vertex in its
    // point, else in the curve of its two curve edges, else in its one surface, else in its tets'
    // region), and a simplex's permission is its feature's, with no union of objects. An entry [t,
    // name, "forbid"] of EXPERIMENTAL_t_ops_allow_contact, t an output tag of the band, forbids the
    // feature with that name; the start log lists every feature by name. Two parts of O are told
    // apart by the self-contact rule, which is not a feature of the input.
    std::vector<char> self_touch(nb, 0);
    std::vector<std::set<std::string>> forbid_names(nb);
    std::string unread;
    for (const auto& [n1, n2, type] : m_offset_params.t_ops_allow_contact) {
        const auto i1 = m_tag_name_to_id.find(n1);
        if (i1 == m_tag_name_to_id.end()) {
            log_and_throw_error("EXPERIMENTAL_t_ops_allow_contact: unknown tag {}", n1);
        }
        if (type == "forbid") {
            for (size_t k = 0; k < nb; ++k) {
                if (out_ids_k[k].count(i1->second)) forbid_names[k].insert(n2);
            }
            continue;
        }
        // Band k may touch itself iff an entry pairs its output tags. As 2D's.
        const auto i2 = m_tag_name_to_id.find(n2);
        bool read = false;
        for (size_t k = 0; i2 != m_tag_name_to_id.end() && k < nb; ++k) {
            // 12-15 (Uday: "self-contact should never be allowed, unless explicitly
            // asked"): the weld pair (output tag, selection) that Parameters.h adds under
            // no_march is no self pair, even when the output tag is the selection (2D's m6 had
            // self contact on through it).
            if (type == "weld" && out_ids_k[k].count(i1->second) &&
                n2 == m_offset_params.offsets[k].selection) {
                read = true;
                continue;
            }
            if (out_ids_k[k].count(i1->second) && out_ids_k[k].count(i2->second)) {
                self_touch[k] = 1;
                read = true;
            }
            read = read ||
                   (out_ids_k[k].count(i1->second) && n2 == m_offset_params.offsets[k].selection);
        }
        if (!read) unread += fmt::format(" [{}, {}, {}]", n1, n2, type);
    }
    if (!unread.empty()) {
        logger().warn(
            "\t[grow] entries not read (everything is allowed unless an entry [band, feature, "
            "\"forbid\"] forbids it; [band, band] lets the band touch itself):{}",
            unread);
    }
    // The features, with the bands' output tags left out, and per band and feature whether it is
    // forbidden, kept in step as features are met. As 2D's.
    TrackedFeatures tfs;
    tfs.skip = out_ids;
    const std::vector<std::string>& feature_names = tfs.names;
    const std::vector<int>& feature_dim = tfs.dims;
    std::vector<std::vector<char>> forbidden_k(nb); // per band, per feature
    const auto sync = [&]() {
        for (size_t k = 0; k < nb; ++k) {
            while (forbidden_k[k].size() < tfs.names.size())
                forbidden_k[k].push_back(
                    forbid_names[k].count(tfs.names[forbidden_k[k].size()]) ? 1 : 0);
        }
    };
    // Speed-up, exact (3D only): each simplex's feature is read once and kept by its sorted
    // vertices. A feature depends only on the tags in the simplex's closed star, which every split
    // carries to the pieces (THE SPLIT RULE; Lemma P, PORT_3D_CHECK_12-13.md: a split changes no
    // simplex's permission), so a kept entry stays true while only splits change the mesh;
    // R3's collapses and swaps drop the entries they make untrue (memo_forget(),
    // below). Why: a vertex's feature reads every face at every edge at it (about 70 faces), and a
    // take reads the permission of every simplex of Cl St(s) several times. MEASURED
    // (runs3d_grow_12-14, stage 2 against a build that never finds an entry, 7 cases): the end
    // meshes byte for byte the same; plain_point 2.6 -> 51 s, one_edge 4.0 -> 330 s, r2_cube 17 ->
    // 333 s.
    std::unordered_map<size_t, int, SimplexHash> memo_v;
    std::unordered_map<E2, int, SimplexHash> memo_e;
    std::unordered_map<F3, int, SimplexHash> memo_f;
    std::unordered_map<T4, int, SimplexHash> memo_t;
    const auto memo = [&](auto& m, const auto& key, const auto& read) {
        const auto it = m.find(key);
        if (it != m.end()) return it->second;
        const int id = read();
        sync();
        m.emplace(key, id);
        return id;
    };
    const auto feature_t = [&](const size_t tid) {
        return memo(memo_t, sorted_tet(tid), [&] { return tracked_feature_t(tfs, tid); });
    };
    const auto feature_f = [&](const F3& f) {
        const F3 key = fkey(f);
        return memo(memo_f, key, [&] { return tracked_feature_f(tfs, key); });
    };
    const auto feature_e = [&](const size_t a, const size_t b) {
        return memo(memo_e, ekey(a, b), [&] { return tracked_feature_e(tfs, a, b); });
    };
    const auto feature_v = [&](const size_t v) {
        return memo(memo_v, v, [&] { return tracked_feature_v(tfs, v); });
    };
    const std::function<int(size_t, size_t)> fe_hook = [&](const size_t a, const size_t b) {
        return feature_e(a, b);
    };
    const std::function<int(const F3&)> ff_hook = [&](const F3& f) { return feature_f(f); };
    g_feature_e_hook = &fe_hook;
    g_feature_f_hook = &ff_hook;
    g_feature_tf = &tfs;
    const auto allowed_tet_k = [&](const int k, const size_t tid) {
        return forbidden_k[size_t(k)][size_t(feature_t(tid))] == 0;
    };
    const auto allowed_face_k = [&](const int k, const F3& f) {
        return forbidden_k[size_t(k)][size_t(feature_f(f))] == 0;
    };
    const auto allowed_edge_k = [&](const int k, const size_t a, const size_t b) {
        return forbidden_k[size_t(k)][size_t(feature_e(a, b))] == 0;
    };
    const auto allowed_vertex_k = [&](const int k, const size_t v) {
        return forbidden_k[size_t(k)][size_t(feature_v(v))] == 0;
    };

    // Membership in O (labels, see the top).
    const auto inO_v = [&](const size_t v) { return m_vertex_extra[v].label != 0; };
    const auto inO_e = [&](const size_t a, const size_t b) {
        return m_edge_attribute[eid_of(a, b)].label != 0;
    };
    const auto inO_f = [&](const F3& f) { return m_face_extra[fid_of(f)].label != 0; };
    const auto inO_t = [&](const size_t tid) { return m_tet_attribute[tid].label != 0; };
    // The band of a simplex of O, by its sorted vertices. As 2D's, with tets.
    std::vector<int> vband;
    std::unordered_map<E2, int, SimplexHash> eband;
    std::unordered_map<F3, int, SimplexHash> fband;
    std::unordered_map<T4, int, SimplexHash> tband;
    const auto band_v = [&](const size_t v) {
        if (m_vertex_extra[v].label == 0) return -1;
        return v < vband.size() && vband[v] >= 0 ? vband[v] : -2;
    };
    const auto band_e = [&](const size_t a, const size_t b) {
        if (!inO_e(a, b)) return -1;
        const auto it = eband.find(ekey(a, b));
        return it == eband.end() ? -2 : it->second;
    };
    const auto band_f = [&](const F3& f) {
        if (!inO_f(f)) return -1;
        const auto it = fband.find(fkey(f));
        return it == fband.end() ? -2 : it->second;
    };
    const auto band_t = [&](const size_t tid) {
        if (!inO_t(tid)) return -1;
        const auto it = tband.find(sorted_tet(tid));
        return it == tband.end() ? -2 : it->second;
    };
    // The tag part as the frames show it: for its band if in one, else forbidden to every band.
    const auto any_band = [&](const int b, const std::function<bool(int)>& ok) {
        if (b >= 0) return ok(b);
        for (size_t j = 0; j < nb; ++j) {
            if (ok(int(j))) return true;
        }
        return false;
    };
    const auto allowed_vertex = [&](const size_t v) {
        return any_band(band_v(v), [&](const int k) { return allowed_vertex_k(k, v); });
    };
    const auto allowed_edge = [&](const size_t a, const size_t b) {
        return any_band(band_e(a, b), [&](const int k) { return allowed_edge_k(k, a, b); });
    };
    const auto allowed_face = [&](const F3& f) {
        return any_band(band_f(f), [&](const int k) { return allowed_face_k(k, f); });
    };
    const auto allowed_tet = [&](const size_t tid) {
        return any_band(band_t(tid), [&](const int k) { return allowed_tet_k(k, tid); });
    };

    // R3 reads the stored vertex order (m_order). The order of a vertex a split here makes without
    // the engine's split (which writes it, split_edge_after()), by init_vertex_order()'s rule on
    // the stored faces (compute_vertex_order()): the split edge's order, 1 inside a tracked face,
    // 0 inside a tet, as the engine's split writes it. Swaps and moves change no vertex's order,
    // and the engine's collapse keeps it (collapse_apply_cache()).
    const auto keep_order = [&](const size_t v) {
        m_vertex_attribute[v].m_order = compute_vertex_order(v);
    };
    // Task N-3 (12-20), log only: the vertices Growth makes in a round (between the
    // round's start and the end of its Growth), logged after R3 with how many of them are still
    // there.
    bool n3_in_growth = false;
    std::unordered_set<size_t> n3_made;
    // DEBUG_growth_round_log: the per-round diagnostics below that only feed the log (marked "log
    // only" or "measure only") run, or are skipped and logged as "not read". Each reads labels,
    // positions and the cut tests' answers and writes only its own counts, so the end mesh does
    // not depend on it. Why: MEASURED (screw15_out, max_tol 5 tau, 1fefe54e81, frames off) they
    // took 111 of 481 s, the faces at front vertices to which a cut rule applies (CUTS1) 70 s.
    const bool rlog = m_offset_params.debug_growth_round_log;
    const auto read_or = [&](const auto& x) {
        return rlog ? fmt::format("{}", x) : std::string("not read");
    };
    const auto cut_note = [&](const size_t m) {
        if (n3_in_growth) n3_made.insert(m);
    };
    // Diagnostic, off by default, as 2D's: with the environment variable WMTK_GROW_OP_DUMP set, the
    // file <output>_operations.txt gets the mesh and O after every operation that changed something
    // and after every remeshing, as changes from the state before: "F round queue operation s what"
    // heads an event; "E why a b m" and "T a b c m" are its cuts, of an edge and of a triangle, m
    // the new vertex; "+ t a b c d label" is a tet that is new or changed (label 0: not in O, 1: in
    // I, 2: the rest of O), "- t" one that is gone, "V v x y z t" a vertex that is new or moved,
    // with
    // t = (f - delta) / tau. It reads the mesh and changes nothing.
    std::ofstream od_o;
    if (std::getenv("WMTK_GROW_OP_DUMP") != nullptr)
        od_o.open(m_offset_params.output_path + "_operations.txt");
    // CANDU_CUT_DUMP (environment, dump and log only; 12-25, screw15_partial_3d; the 3D mirror of
    // 2D's): the dump is flushed after each record, so a run stopped by its pid at its wall-time
    // cap keeps the records of every operation that finished, and its page can be built from them.
    // screw15_out ran 66 minutes with no log line after round 1 began and nothing could be shown.
    // With it, one log line per take that can change the mesh (TAKE_NO_SPLIT, TAKE_RESTORED,
    // TAKE_GAP), flushed: its number, s (id, class), the cuts it made by rule (root, rise, dip;
    // rise and dip count edges and triangles) and its seconds; and one line every 1000 cuts of a
    // take that is still running, so a take that does not end is seen in the log.
    const bool od_flush = std::getenv("CANDU_CUT_DUMP") != nullptr;
    size_t tk_n = 0, tk_cur = 0,
           tk_s = 0; // CANDU_CUT_DUMP: takes so far, the running one (0: none), its s
    std::array<size_t, 6> tk_split0{};
    std::chrono::steady_clock::time_point tk_t0;
    struct TkEnd // CANDU_CUT_DUMP: the take's log line, on every way out of take()
    {
        std::function<void()> f;
        ~TkEnd()
        {
            try {
                if (f) f();
            } catch (...) {
            }
        }
    };
    int od_round = 0;
    std::string od_why = "cut", od_cuts;
    // CANDU_NO_QUEUE_NEW: how each vertex made in this Growth phase was made, recorded where it is
    // made (tv_note()): 1 by a cut of an offset growth operation (cu_split_e(), cu_split_f()), 2
    // by an edge split of a gap cut (take()); 0 for every other vertex. Cleared at the start of
    // each Growth phase; vertex indices are never reused before the end of the run, so an index
    // names one vertex. Log only but for the switch: the vertices made of each kind in this Growth
    // phase.
    std::vector<char> tv_kind;
    size_t tv_made_cut = 0, tv_made_gap = 0;
    const auto tv_note = [&](const size_t m, const char kind) {
        if (tv_kind.size() <= m) tv_kind.resize(m + 1, 0);
        tv_kind[m] = kind;
        ++(kind == 1 ? tv_made_cut : tv_made_gap);
    };
    const auto tv_is = [&](const size_t v, const char kind) {
        return v < tv_kind.size() && tv_kind[v] == kind;
    };
    std::vector<std::array<long, 5>> od_t; // by tet: vertices, label; label -1: not in the mesh
    std::vector<std::array<double, 3>> od_v;
    const auto od_ev = [&](const std::string& queue,
                           const size_t op,
                           const long s,
                           const char* what) {
        if (!od_o.is_open()) return;
        std::string b = fmt::format("F {} {} {} {} {}\n", od_round, queue, op, s, what) + od_cuts;
        od_cuts.clear();
        std::vector<char> seen(od_t.size(), 0);
        std::set<size_t> vs;
        for (const size_t t : all_tids()) {
            const auto q = oriented_tet_vids(t);
            if (t >= od_t.size()) od_t.resize(t + 1, {{0, 0, 0, 0, -1}}), seen.resize(t + 1, 0);
            seen[t] = 1;
            const std::array<long, 5> x{
                {long(q[0]), long(q[1]), long(q[2]), long(q[3]), long(m_tet_attribute[t].label)}};
            for (const size_t v : q) {
                if (v >= od_v.size()) od_v.resize(v + 1, {{1e300, 1e300, 1e300}});
                const Vector3d& p = P(v);
                if (od_v[v][0] != p.x() || od_v[v][1] != p.y() || od_v[v][2] != p.z()) vs.insert(v);
            }
            if (od_t[t] == x) continue;
            od_t[t] = x;
            b += fmt::format("+ {} {} {} {} {} {}\n", t, x[0], x[1], x[2], x[3], x[4]);
        }
        for (size_t t = 0; t < od_t.size(); ++t)
            if (!seen[t] && od_t[t][4] >= 0) od_t[t][4] = -1, b += fmt::format("- {}\n", t);
        for (const size_t v : vs) {
            const Vector3d& p = P(v);
            od_v[v] = {{p.x(), p.y(), p.z()}};
            b += fmt::format(
                "V {} {:.17g} {:.17g} {:.17g} {:.9g}\n",
                v,
                p.x(),
                p.y(),
                p.z(),
                (std::sqrt(f2(v).to_double()) - delta) / tol);
        }
        if (kc_on || kc_buf) {
            kc_dump += b;
            return;
        }
        od_o << b;
        if (od_flush) od_o.flush(); // CANDU_CUT_DUMP, dump only
    };

    // Framework, restoring (C)'s splits: a tet at its centroid (split_tet), a face at its
    // centroid (split_face), an edge at its midpoint (split_edge at EdgeSplitMode::Midpoint),
    // never refused; the hooks place the vertex (split_mid()). Each new simplex takes the
    // membership in O, the permission and here the band of the old open simplex it lies in. As
    // 2D's, with tets.
    const auto set_vband = [&](const size_t v, const int b) {
        if (v >= vband.size()) vband.resize(vert_capacity(), -1);
        vband[v] = b;
    };
    // The curve tags through a face or tet split (PORT_3D_CHECK_12-13.md, the reliances table, "TO
    // CHECK in code"): split_face_after() and split_tet_after() do not carry the engine's feature
    // tags, which are kept by edge id, and an edge's id is its lowest tet's (Tuple::eid()), which
    // a split can change; the edge split carries them (marching_split_edge_before() /
    // _after(), feature_edges_cache() / feature_edges_restore_region()). So the old edges keep
    // their tags here by the same two engine calls over the tets the split replaces and makes; a
    // new edge, inside the split face or tet, is on no curve. Without it a split could change a
    // simplex's permission, which Lemma P (PORT_3D_CHECK_12-13.md) rules out. 2D's face split
    // hooks carry the curve tags themselves (EdgeSplittingTri.cpp).
    const auto split_cells = [&](const Tuple& t, const std::vector<size_t>& tids) {
        std::map<std::array<size_t, 2>, FeatureEdgeAttributes> cache;
        if (m_track_feature_edges) feature_edges_cache(tids, cache);
        const size_t m = vert_capacity(); // as split_mid()'s
        reserve_free_slots(cell_slot_bound(t), 1);
        std::vector<Tuple> made;
        if (!split_face(t, made) || vert_capacity() != m + 1) return size_t(-1);
        if (m_track_feature_edges) feature_edges_restore_region(made, cache);
        cut_note(m);
        return m;
    };
    const auto split_face_c = [&](const F3& f3) {
        const int bf = band_f(f3);
        std::vector<std::pair<size_t, int>> beyond; // each tet at f3: its fourth vertex, band
        const std::vector<size_t> ts = tids_at_face(f3);
        for (const size_t t : ts) {
            for (const size_t d : oriented_tet_vids(t)) {
                if (d != f3[0] && d != f3[1] && d != f3[2]) beyond.push_back({d, band_t(t)});
            }
        }
        const size_t m = split_cells(std::get<0>(tuple_from_face(f3)), ts);
        if (m == size_t(-1)) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: the split of face ({}, {}, {}) failed",
                f3[0],
                f3[1],
                f3[2]);
        }
        keep_order(m);
        if (bf >= 0) {
            set_vband(m, bf);
            for (int i = 0; i < 3; ++i) {
                eband[ekey(f3[size_t(i)], m)] = bf;
                fband[fkey({{f3[size_t(i)], f3[size_t((i + 1) % 3)], m}})] = bf;
            }
        }
        for (const auto& [d, bd] : beyond) {
            if (bd < 0) continue;
            eband[ekey(m, d)] = bd;
            for (int i = 0; i < 3; ++i) {
                fband[fkey({{f3[size_t(i)], m, d}})] = bd;
                tband[tkey({{f3[size_t(i)], f3[size_t((i + 1) % 3)], m, d}})] = bd;
            }
        }
    };
    // The split of edge (a, b) at a + from_a (b - a): the gap cut's midpoints and the cut rules'
    // points. The hook places the new vertex as the engine's split does (place_split_vertex_at()):
    // at the double position of that point, or, if a tet is inverted or flat there, at the exact
    // point, un-rounded. So a piece lies in the simplex it is a piece of up to that rounding.
    const auto split_mid = [&](const size_t a, const size_t b, const Rational& from_a) {
        const int be = band_e(a, b);
        std::vector<std::pair<size_t, int>> beyond_f; // each face at (a, b): its third vertex, band
        for (const F3& f : faces_at_edge(a, b)) {
            for (const size_t c : f) {
                if (c != a && c != b) beyond_f.push_back({c, band_f(f)});
            }
        }
        std::vector<std::pair<E2, int>> beyond_t; // each tet at (a, b): its other two, band
        for (const size_t t : tids_at_edge(a, b)) {
            std::vector<size_t> cd;
            for (const size_t u : oriented_tet_vids(t)) {
                if (u != a && u != b) cd.push_back(u);
            }
            beyond_t.push_back({ekey(cd[0], cd[1]), band_t(t)});
        }
        if (od_o.is_open())
            od_cuts += fmt::format("E {} {} {} {}\n", od_why, a, b, vert_capacity());
        const Tuple t = tuple_from_edge({{a, b}});
        // "A vertex that a split makes ... takes an index larger than that of every other vertex of
        // the mesh" (main.tex, Implementation): m is the first index never used; a split that gave
        // another throws.
        const size_t m = vert_capacity();
        reserve_free_slots(cell_slot_bound(t), 1);
        m_edge_split_mode = EdgeSplitMode::TSplit;
        m_t_split.local().from = a;
        m_t_split.local().fraction = from_a;
        m_t_split.local().new_vertex = size_t(-1);
        std::vector<Tuple> made;
        if (!split_edge(t, made) || vert_capacity() != m + 1 || m_t_split.local().new_vertex != m) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow: the split of edge ({}, {}) failed", a, b);
        }
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        keep_order(m);
        cut_note(m);
        if (be >= 0) {
            set_vband(m, be);
            eband[ekey(a, m)] = be;
            eband[ekey(m, b)] = be;
        }
        for (const auto& [c, bc] : beyond_f) {
            if (bc < 0) continue;
            eband[ekey(m, c)] = bc;
            fband[fkey({{a, m, c}})] = bc;
            fband[fkey({{m, b, c}})] = bc;
        }
        for (const auto& [cd, bt] : beyond_t) {
            if (bt < 0) continue;
            fband[fkey({{m, cd[0], cd[1]}})] = bt;
            tband[tkey({{a, m, cd[0], cd[1]}})] = bt;
            tband[tkey({{m, b, cd[0], cd[1]}})] = bt;
        }
    };

    // Framework (Uday 12-17): forbidding governs claims only. A take claims only simplices of
    // D(s), every face allowed, a vertex included; I may hold forbidden simplices (a forbidden
    // curve on A's boundary is in O from the start). Whether claimed tet tid (label 2) has a face
    // its band forbids, a vertex included, by the config's permission (allowed_*_k(); not the
    // self-touch clause, which is relative to a take vertex). R3 keeps the same rule (the (C)
    // check below), and the round's log counts these tets. As 2D's, with tets.
    const auto claimed_forbidden = [&](const size_t tid) {
        if (m_tet_attribute[tid].label != 2) return false;
        int k = band_t(tid);
        if (k < 0 && nb == 1) k = 0;
        if (k < 0) return false;
        const T4 t = sorted_tet(tid);
        if (!allowed_tet_k(k, tid)) return true;
        for (const F3& f : faces_of(t)) {
            if (!allowed_face_k(k, f)) return true;
        }
        for (const E2& e : edges_of_tet(t)) {
            if (!allowed_edge_k(k, e[0], e[1])) return true;
        }
        for (const size_t v : t) {
            if (!allowed_vertex_k(k, v)) return true;
        }
        return false;
    };
    // The cuts are made in passes per offset growth operation (cu_star()), and lem:steps-fair
    // proves that order fair.
    if ((nb != 1))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUTS=rules needs WMTK_GROW_CUT=sheet (its tau and "
            "max_tol) and one band");
    const auto sc_t = [&](const int k, const size_t tid) {
        const int lab = m_tet_attribute[tid].label;
        if (lab == 2) return true;
        if (lab != 0 || !allowed_tet_k(k, tid)) return false;
        const T4 t = sorted_tet(tid);
        for (const F3& f : faces_of(t))
            if (!allowed_face_k(k, f)) return false;
        for (const E2& e : edges_of_tet(t))
            if (!allowed_edge_k(k, e[0], e[1])) return false;
        for (const size_t v : t)
            if (!allowed_vertex_k(k, v)) return false;
        return true;
    };
    // Task M-1 (12-20): an edge (a, b) is also in scope if a split of it makes a claimable piece.
    // The split at an inner point m of (a, b) cuts an unclaimed holder tet t = (a, b, c, d) into
    // (a, m, c, d) and (m, b, c, d). By the split rule (a split changes no simplex's permission)
    // a simplex with m carries the permission of the simplex of t that holds it, which holds both
    // a and b; so the piece without a is claimable iff t is allowed and every simplex of t
    // except a, (a, c), (a, d) and (a, c, d) is allowed (the same with a and b swapped). sc_t()
    // reads t before the cut, so a tet the band may never claim only through its vertex a (or a's
    // edges and face away from b) put its edges at a out of scope. MEASURED (12-20, wall,
    // M1_b_wall_log, binary m1): the first cut where SCOPE departs from no SCOPE (cut log line 954,
    // round 1, R1) is the inside-outside edge (0, -0.75, -0.5)-(0, -0.75, -0.25), whose inside end
    // lies on the forbidden surface Wall; every holder is unclaimed and may never be claimed, one
    // (tet 9748) only through that vertex. Round 1 then made 2890 R1 cuts against 1409.
    const auto sc_piece = [&](const int k, const size_t tid, const size_t x, const size_t y) {
        // the piece of unclaimed tet tid without x, at a split of (x, y): claimable?
        const auto drop = [&](const auto& s) {
            const bool hx = std::find(s.begin(), s.end(), x) != s.end();
            const bool hy = std::find(s.begin(), s.end(), y) != s.end();
            return hx && !hy;
        };
        const T4 t = sorted_tet(tid);
        for (const F3& f : faces_of(t))
            if (!drop(f) && !allowed_face_k(k, f)) return false;
        for (const E2& e : edges_of_tet(t))
            if (!drop(e) && !allowed_edge_k(k, e[0], e[1])) return false;
        for (const size_t v : t)
            if (v != x && !allowed_vertex_k(k, v)) return false;
        return true;
    };
    const auto sc_e = [&](const int k, const size_t a, const size_t b) {
        for (const size_t tid : tids_at_edge(a, b))
            if (sc_t(k, tid)) return true;
        for (const size_t tid : tids_at_edge(a, b)) {
            if (m_tet_attribute[tid].label != 0 || !allowed_tet_k(k, tid)) continue;
            if (sc_piece(k, tid, a, b) || sc_piece(k, tid, b, a)) {
                return true;
            }
        }
        return false;
    };
    const auto forbidden_in_O = [&]() {
        size_t n = 0;
        for (const size_t tid : all_tids()) n += claimed_forbidden(tid) ? 1 : 0;
        return n;
    };
    // The shortest edge in units of l_k: of O, and with an end in O. As 2D's.
    const auto shortest_edges = [&]() {
        double of_o = std::numeric_limits<double>::infinity(), at_o = of_o;
        for (const auto& [a, b] : all_edges()) {
            if (band_v(a) == -1 && band_v(b) == -1) continue;
            const double r = (P(a) - P(b)).norm() / l_term;
            at_o = std::min(at_o, r);
            if (inO_e(a, b)) of_o = std::min(of_o, r);
        }
        return std::make_pair(of_o, at_o);
    };
    const auto no_band = [&]() {
        size_t n = 0;
        for (const Tuple& t : get_vertices()) n += band_v(t.vid(*this)) == -2;
        for (const auto& [a, b] : all_edges()) n += band_e(a, b) == -2;
        for (const F3& f : all_faces()) n += band_f(f) == -2;
        for (const size_t tid : all_tids()) n += band_t(tid) == -2;
        return n;
    };
    // Each simplex of I to its entry's band. As 2D's, with tets.
    size_t band_fallbacks = 0;
    const auto assign_bands = [&]() {
        vband.assign(vert_capacity(), -1);
        eband.clear();
        fband.clear();
        tband.clear();
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!inO_v(v)) continue;
            int k = nb == 1 ? 0 : m_vertex_extra[v].offset;
            if (k < 0 || size_t(k) >= nb) {
                ++band_fallbacks;
                k = 0;
                for (size_t j = 1; j < nb; ++j) {
                    if (dist_k(int(j), P(v)) < dist_k(k, P(v))) k = int(j);
                }
            }
            vband[v] = k;
        }
        const auto first_band = [&](const std::vector<size_t>& vs) {
            Vector3d c = Vector3d::Zero();
            for (const size_t v : vs) {
                if (vband[v] >= 0) return vband[v];
                c += P(v) / double(vs.size());
            }
            if (nb == 1) return 0;
            ++band_fallbacks;
            int k = 0;
            for (size_t j = 1; j < nb; ++j) {
                if (dist_k(int(j), c) < dist_k(k, c)) k = int(j);
            }
            return k;
        };
        for (const auto& [a, b] : all_edges()) {
            if (inO_e(a, b)) eband[{{a, b}}] = first_band({a, b});
        }
        for (const F3& f : all_faces()) {
            if (inO_f(f)) fband[f] = first_band({f[0], f[1], f[2]});
        }
        for (const size_t tid : all_tids()) {
            const T4 t = sorted_tet(tid);
            if (inO_t(tid)) tband[t] = first_band({t[0], t[1], t[2], t[3]});
        }
    };
    // Topology of a set of simplices that need not be closed: its order complex, (components,
    // Euler characteristic), as 2D's; chi = sum over the set of g(s), g(s) = 1 - sum of g over the
    // proper faces of s in the set (the chains reach length 4 with tets). In the plane b2 = 0, so
    // 2D's two numbers fix b1; in 3D they fix only b2 - b1 (a filled void and a closed tunnel
    // together keep chi; PORT_3D_CHECK_12-13.md, the reliances table), so 3D also logs b1 and b2
    // of a closed set: b2 by Alexander duality in the box, the components of the box minus the
    // set that reach no point of the mesh boundary outside the set (the open simplices off the
    // set, joined by face relations: two tets off a closed set are joined iff they share a simplex
    // off it), and b1 = b0 + b2 - chi (b3 = 0). member(band, label) of each simplex.
    struct Topo
    {
        size_t b0 = 0;
        int64_t chi = 0, b1 = -1, b2 = -1; // b1, b2 = -1: the set is not closed
        bool operator==(const Topo& o) const
        {
            return b0 == o.b0 && chi == o.chi && b1 == o.b1 && b2 == o.b2;
        }
    };
    const auto topology = [&](const std::function<bool(int, int)>& member) {
        std::map<std::vector<size_t>, size_t> node;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (member(band_v(v), m_vertex_extra[v].label))
                node.emplace(std::vector<size_t>{v}, node.size());
        }
        for (const auto& [a, b] : all_edges()) {
            if (member(band_e(a, b), m_edge_attribute[eid_of(a, b)].label))
                node.emplace(std::vector<size_t>{a, b}, node.size());
        }
        for (const F3& f : all_faces()) {
            if (member(band_f(f), m_face_extra[fid_of(f)].label))
                node.emplace(std::vector<size_t>{f[0], f[1], f[2]}, node.size());
        }
        for (const size_t tid : all_tids()) {
            if (member(band_t(tid), m_tet_attribute[tid].label)) {
                const T4 vs = sorted_tet(tid);
                node.emplace(std::vector<size_t>{vs[0], vs[1], vs[2], vs[3]}, node.size());
            }
        }
        std::vector<size_t> parent(node.size());
        std::iota(parent.begin(), parent.end(), 0);
        const std::function<size_t(size_t)> find = [&](size_t i) {
            while (parent[i] != i) i = parent[i] = parent[parent[i]];
            return i;
        };
        std::vector<int64_t> g(node.size(), 0);
        Topo r;
        bool closed = true;
        for (size_t d = 1; d <= 4; ++d) {
            for (const auto& [s, i] : node) {
                if (s.size() != d) continue;
                int64_t gi = 1;
                for (unsigned mask = 1; mask + 1 < (1u << d); ++mask) {
                    std::vector<size_t> u;
                    for (size_t a = 0; a < d; ++a) {
                        if (mask & (1u << a)) u.push_back(s[a]);
                    }
                    const auto it = node.find(u);
                    if (it == node.end()) {
                        closed = false;
                        continue;
                    }
                    gi -= g[it->second];
                    parent[find(i)] = find(it->second);
                }
                g[i] = gi;
                r.chi += gi;
            }
        }
        std::set<size_t> roots;
        for (size_t i = 0; i < node.size(); ++i) roots.insert(find(i));
        r.b0 = roots.size();
        if (!closed) return r;
        const auto in = [&](std::vector<size_t> s) {
            std::sort(s.begin(), s.end());
            return node.count(s) > 0;
        };
        std::map<size_t, size_t> cell; // tet off the set -> union-find index
        std::vector<size_t> up;
        for (const size_t tid : all_tids()) {
            const T4 t = sorted_tet(tid);
            if (in({t[0], t[1], t[2], t[3]})) continue;
            cell.emplace(tid, up.size());
            up.push_back(up.size());
        }
        const std::function<size_t(size_t)> find_up = [&](size_t i) {
            while (up[i] != i) i = up[i] = up[up[i]];
            return i;
        };
        const auto join = [&](const std::vector<size_t>& ts) {
            for (size_t j = 1; j < ts.size(); ++j)
                up[find_up(cell.at(ts[j]))] = find_up(cell.at(ts[0]));
        };
        for (const Tuple& t : get_vertices()) {
            if (!in({t.vid(*this)})) join(tids_at(t.vid(*this)));
        }
        for (const auto& [a, b] : all_edges()) {
            if (!in({a, b})) join(tids_at_edge(a, b));
        }
        std::set<size_t> reaches;
        for (const F3& f : all_faces()) {
            const std::vector<size_t> ts = tids_at_face(f);
            if (!in({f[0], f[1], f[2]})) join(ts);
            if (ts.size() != 1) continue;
            bool off = !in({f[0], f[1], f[2]});
            for (const auto& [a, b] : edges_of_face(f)) off = off || !in({a, b});
            for (const size_t v : f) off = off || !in({v});
            if (off) reaches.insert(ts[0]);
        }
        std::set<size_t> comps, reach_comps;
        for (const auto& [tid, i] : cell) comps.insert(find_up(i));
        for (const size_t tid : reaches) reach_comps.insert(find_up(cell.at(tid)));
        r.b2 = int64_t(comps.size() - reach_comps.size());
        r.b1 = int64_t(r.b0) + r.b2 - r.chi;
        return r;
    };
    const auto topo_fmt = [](const Topo& t) {
        return t.b1 < 0 ? fmt::format("({}, {}; not closed)", t.b0, t.chi)
                        : fmt::format("({}, {}; b1 {}, b2 {})", t.b0, t.chi, t.b1, t.b2);
    };
    const auto topo_str = [&]() {
        const Topo o = topology([](const int b, const int l) { return b >= 0 && l != 0; });
        const Topo i = topology([](const int b, const int l) { return b >= 0 && l == 1; });
        return fmt::format("O {}, I {}{}", topo_fmt(o), topo_fmt(i), o == i ? "" : " DIFFERENT");
    };
    const auto counts_str = [&]() {
        size_t nv = 0, ne = 0, nf = 0, nt = 0;
        for (const Tuple& t : get_vertices()) nv += inO_v(t.vid(*this));
        for (const auto& [a, b] : all_edges()) ne += inO_e(a, b);
        for (const F3& f : all_faces()) nf += inO_f(f);
        for (const size_t tid : all_tids()) nt += inO_t(tid);
        return fmt::format("O holds {} vertices, {} edges, {} faces, {} tets", nv, ne, nf, nt);
    };

    // DEBUG_output: frames as small .vtu files of our own, as 2D's. 3D writes fewer simplices: a
    // round's frame holds O's tets and the simplices of O on no tet of O; the start and end
    // frames every tet, and the faces, edges and vertices that are forbidden or of O on no tet of
    // O (2D writes every simplex there; in 3D the faces and edges alone are ~3x the tets). Point
    // data f; cell data band (the label), forbidden, dim, band_id (the band + 1, 0 off O).
    std::vector<std::string> band_frames;
    const auto write_cells = [&](const std::string& path,
                                 const std::vector<
                                     std::pair<std::vector<size_t>, std::array<int, 4>>>& cells) {
        std::map<size_t, size_t> idx;
        std::vector<size_t> vids;
        for (const Tuple& t : get_vertices()) {
            idx[t.vid(*this)] = vids.size();
            vids.push_back(t.vid(*this));
        }
        std::ofstream o(path);
        o << "<?xml version=\"1.0\"?>\n<VTKFile type=\"UnstructuredGrid\" version=\"0.1\" "
             "byte_order=\"LittleEndian\">\n<UnstructuredGrid>\n";
        o << fmt::format(
            "<Piece NumberOfPoints=\"{}\" NumberOfCells=\"{}\">\n",
            vids.size(),
            cells.size());
        o << "<PointData Scalars=\"f\"><DataArray type=\"Float64\" Name=\"f\" format=\"ascii\">\n";
        for (const size_t v : vids) o << fmt::format("{:.17g}\n", dist(v));
        for (size_t k = 0; nb > 1 && k < nb; ++k) {
            o << fmt::format(
                "</DataArray><DataArray type=\"Float64\" Name=\"f{}\" format=\"ascii\">\n",
                k + 1);
            for (const size_t v : vids) o << fmt::format("{:.17g}\n", dist_k(int(k), P(v)));
        }
        o << "</DataArray></PointData>\n<Points><DataArray type=\"Float64\" "
             "NumberOfComponents=\"3\" format=\"ascii\">\n";
        for (const size_t v : vids)
            o << fmt::format("{:.17g} {:.17g} {:.17g}\n", P(v)[0], P(v)[1], P(v)[2]);
        o << "</DataArray></Points>\n<Cells>\n<DataArray type=\"Int64\" Name=\"connectivity\" "
             "format=\"ascii\">\n";
        for (const auto& [vs, d] : cells) {
            for (const size_t v : vs) o << idx.at(v) << " ";
            o << "\n";
        }
        o << "</DataArray>\n<DataArray type=\"Int64\" Name=\"offsets\" format=\"ascii\">\n";
        size_t off = 0;
        for (const auto& [vs, d] : cells) o << (off += vs.size()) << "\n";
        o << "</DataArray>\n<DataArray type=\"UInt8\" Name=\"types\" format=\"ascii\">\n";
        const std::array<int, 5> vtk = {{0, 1, 3, 5, 10}};
        for (const auto& [vs, d] : cells) o << vtk[vs.size()] << "\n";
        o << "</DataArray>\n</Cells>\n<CellData Scalars=\"band\">\n";
        const std::array<const char*, 4> names = {{"band", "forbidden", "dim", "band_id"}};
        for (int k = 0; k < 4; ++k) {
            o << fmt::format("<DataArray type=\"Int32\" Name=\"{}\" format=\"ascii\">\n", names[k]);
            for (const auto& [vs, d] : cells) o << d[size_t(k)] << "\n";
            o << "</DataArray>\n";
        }
        o << "<DataArray type=\"Int32\" Name=\"feature\" format=\"ascii\">\n";
        for (const auto& [vs, d] : cells) {
            o << (vs.size() == 1   ? feature_v(vs[0])
                  : vs.size() == 2 ? feature_e(vs[0], vs[1])
                  : vs.size() == 3 ? feature_f({{vs[0], vs[1], vs[2]}})
                                   : feature_t(tid_of(tkey({{vs[0], vs[1], vs[2], vs[3]}}))))
              << "\n";
        }
        o << "</DataArray>\n";
        o << "</CellData>\n</Piece>\n</UnstructuredGrid>\n</VTKFile>\n";
    };
    const auto frame = [&](const std::string& path, const bool whole) {
        std::vector<std::pair<std::vector<size_t>, std::array<int, 4>>> cells;
        std::set<std::vector<size_t>> on_O_tet; // the faces, edges and vertices of O's tets
        for (const size_t tid : all_tids()) {
            const int l = m_tet_attribute[tid].label;
            const T4 vs = sorted_tet(tid);
            if (l != 0) {
                for (unsigned mask = 1; mask + 1 < 16u; ++mask) {
                    std::vector<size_t> u;
                    for (size_t a = 0; a < 4; ++a) {
                        if (mask & (1u << a)) u.push_back(vs[a]);
                    }
                    on_O_tet.insert(u);
                }
            }
            if (whole || l != 0) {
                const T4 o = oriented_tet_vids(tid); // positively oriented when the mesh is
                cells.push_back(
                    {{o[0], o[1], o[2], o[3]},
                     {{l, allowed_tet(tid) ? 0 : 1, 3, band_t(tid) + 1}}});
            }
        }
        const auto keep = [&](const std::vector<size_t>& s, const int l, const bool allowed) {
            if (l != 0) return !on_O_tet.count(s);
            return whole && !allowed;
        };
        for (const F3& f : all_faces()) {
            const int l = m_face_extra[fid_of(f)].label;
            const std::vector<size_t> s{f[0], f[1], f[2]};
            const bool a = allowed_face(f);
            if (keep(s, l, a)) cells.push_back({s, {{l, a ? 0 : 1, 2, band_f(f) + 1}}});
        }
        for (const auto& [x, y] : all_edges()) {
            const int l = m_edge_attribute[eid_of(x, y)].label;
            const std::vector<size_t> s{x, y};
            const bool a = allowed_edge(x, y);
            if (keep(s, l, a)) cells.push_back({s, {{l, a ? 0 : 1, 1, band_e(x, y) + 1}}});
        }
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            const int l = m_vertex_extra[v].label;
            const bool a = allowed_vertex(v);
            if (keep({v}, l, a)) cells.push_back({{v}, {{l, a ? 0 : 1, 0, band_v(v) + 1}}});
        }
        write_cells(path, cells);
    };
    const bool frames = m_offset_params.debug_output;
    const std::string& out = m_offset_params.output_path;
    const auto band_frame = [&](const int round) {
        if (!frames) return;
        const std::string p = fmt::format("{}_grow_r{:03d}.vtu", out, round);
        frame(p, false);
        band_frames.push_back(p.substr(p.find_last_of("/\\") + 1));
        std::ofstream f(out + "_grow_band.pvd");
        f << "<?xml version=\"1.0\"?>\n<VTKFile type=\"Collection\" version=\"0.1\" "
             "byte_order=\"LittleEndian\">\n  <Collection>\n";
        for (size_t i = 0; i < band_frames.size(); ++i) {
            f << fmt::format(
                "    <DataSet timestep=\"{}\" group=\"\" part=\"0\" file=\"{}\"/>\n",
                i,
                band_frames[i]);
        }
        f << "  </Collection>\n</VTKFile>\n";
    };

    // "Every point of a tracked complex is within env of the set that this complex covered at the
    // start" (main.tex, sec:brief): an envelope of its own for each, not one around all of them.
    if (!m_params.per_input_envelopes)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow needs per_input_envelopes");
    // ---- Setup: O = I (labels 1, as the construction left them). As 2D's.
    for (const Tuple& t : get_vertices()) {
        int& l = m_vertex_extra[t.vid(*this)].label;
        if (l != 0) l = 1;
    }
    for (const auto& [a, b] : all_edges()) {
        int& l = m_edge_attribute[eid_of(a, b)].label;
        if (l != 0) l = 1;
    }
    for (const F3& f : all_faces()) {
        int& l = m_face_extra[fid_of(f)].label;
        if (l != 0) l = 1;
    }
    for (const size_t tid : all_tids()) {
        int& l = m_tet_attribute[tid].label;
        if (l != 0) l = 1;
    }
    // The rule on the envelope for I: "after a collapse, a swap or a smoothing move, every point of
    // |I| is within env of |I_0|" (main.tex, Implementation). The engine holds a tracked face in
    // the envelopes around the start of the boundaries whose labels it carries. So the rule holds
    // at a face of I with a label that no tracked face off I carries, as every point of that
    // boundary is in |I_0|, and at one between two tets of I, where f = 0. Any other face of I (I
    // an intersection or a difference of tags) gets one more label, whose envelope is around the
    // tracked faces of I_0. As 2D's.
    {
        const LabelId l_I = LabelId(m_input_envelopes.size());
        std::vector<char> off(l_I, 0); // per label: a tracked face off I carries it
        std::vector<Eigen::Vector3i> tube;
        std::vector<size_t> open;
        for (const bool in_I : {false, true}) {
            for (const F3& f : all_faces()) {
                const size_t fid = fid_of(f);
                if (!m_face_attribute[fid].m_is_surface_fs) continue;
                if ((m_face_extra[fid].label == 1) != in_I) continue;
                const LabelIds& ls = m_face_attribute[fid].labels();
                if (!in_I) {
                    for (const LabelId l : ls) off[l] = 1;
                    continue;
                }
                tube.emplace_back(int(f[0]), int(f[1]), int(f[2]));
                const auto ts = tids_at_face(f);
                if (std::any_of(ls.begin(), ls.end(), [&](const LabelId l) { return !off[l]; }) ||
                    std::all_of(ts.begin(), ts.end(), [&](const size_t t) {
                        return m_tet_attribute[t].label == 1;
                    }))
                    continue;
                open.push_back(fid);
            }
        }
        if (!open.empty()) {
            for (const size_t fid : open) m_face_attribute[fid].labels_mut().insert(l_I);
            std::vector<Eigen::Vector3d> V(vert_capacity());
            for (size_t i = 0; i < V.size(); ++i) V[i] = P(i);
            std::vector<std::shared_ptr<Envelope>> members;
            for (size_t l = 0; l < l_I; ++l) members.push_back(m_input_envelopes.member(l));
            members.push_back(std::make_shared<Envelope>(/*exact=*/true));
            members.back()->init(V, tube, m_envelope_eps);
            m_input_envelopes.set(std::move(members));
        }
        logger().info(
            "\t[grow] envelope of I: {} of its {} faces in an envelope around I_0 of its own",
            open.size(),
            tube.size());
    }
    assign_bands();
    std::string bands_str;
    for (size_t k = 0; nb > 1 && k < nb; ++k) {
        bands_str += fmt::format(
            "{}band {} delta {:.6g} ({} pieces of I)",
            k == 0 ? "; " : ", ",
            k + 1,
            deltas[k],
            pieces[k].size());
    }
    // The tracked features of the input, each with its simplex counts and permission per band (the
    // number is the "feature" cell value of the frames); a forbidden name that names no feature is
    // an error. As 2D's.
    const auto feature_counts = [&]() {
        std::vector<std::array<size_t, 4>> c;
        const auto add = [&](const int id, const int d) {
            if (c.size() <= size_t(id)) c.resize(size_t(id) + 1, {{0, 0, 0, 0}});
            ++c[size_t(id)][size_t(d)];
        };
        for (const size_t tid : all_tids()) add(feature_t(tid), 3);
        for (const F3& f : all_faces()) add(feature_f(f), 2);
        for (const auto& [a, b] : all_edges()) add(feature_e(a, b), 1);
        for (const Tuple& t : get_vertices()) add(feature_v(t.vid(*this)), 0);
        c.resize(feature_names.size(), {{0, 0, 0, 0}});
        return c;
    };
    const auto features_json = [&](const std::vector<std::array<size_t, 4>>& c) {
        std::string s;
        for (size_t i = 0; i < feature_names.size(); ++i) {
            std::vector<int> fb;
            for (size_t k = 0; k < nb; ++k) fb.push_back(forbidden_k[k][i]);
            s += fmt::format(
                "{}{{\"id\": {}, \"name\": \"{}\", \"dim\": {}, \"vertices\": {}, \"edges\": {}, "
                "\"faces\": {}, \"tets\": {}, \"forbidden\": [{}]}}",
                i == 0 ? "" : ",\n",
                i,
                feature_names[i],
                feature_dim[i],
                c[i][0],
                c[i][1],
                c[i][2],
                c[i][3],
                fmt::join(fb, ", "));
        }
        return "[\n" + s + "\n]\n";
    };
    {
        const auto c = feature_counts();
        for (size_t k = 0; k < nb; ++k) {
            for (const std::string& name : forbid_names[k]) {
                if (std::find(feature_names.begin(), feature_names.end(), name) ==
                    feature_names.end()) {
                    log_and_throw_error(
                        "EXPERIMENTAL_t_ops_allow_contact: no tracked feature is named '{}'; the "
                        "features: {}",
                        name,
                        fmt::join(feature_names, "; "));
                }
            }
        }
        for (size_t i = 0; i < feature_names.size(); ++i) {
            std::string by;
            for (size_t k = 0; k < nb; ++k)
                by += fmt::format(
                    "{}{}",
                    nb == 1 ? "" : fmt::format(" band {}:", k + 1),
                    forbidden_k[k][i] ? " forbidden" : " allowed");
            logger().info(
                "\t[grow] feature {}: {} ({} vertices, {} edges, {} faces, {} tets):{}",
                i,
                feature_names[i],
                c[i][0],
                c[i][1],
                c[i][2],
                c[i][3],
                by);
        }
        if (frames) std::ofstream(out + "_grow_features.json") << features_json(c);
    }
    const size_t forbidden_start = forbidden_in_O();
    size_t forbidden_max = 0;
    logger().info(
        "\t[grow] start (3D): delta {:.6g}, tol {:.3g}, l {:.3g}{}, max_rounds {}, the band may "
        "touch itself: {}; {}; topology {}; claimed tets with a face their band forbids {} (must "
        "be 0)",
        delta,
        tol,
        l_term,
        bands_str,
        m_offset_params.max_rounds,
        self_touch[0] ? "yes" : "no",
        counts_str(),
        topo_str(),
        forbidden_start);
    if (nb > 1 || band_fallbacks > 0) {
        logger().info(
            "\t[grow] bands from the entries: vertices of I with no entry recorded {}",
            band_fallbacks);
    }
    if (frames) frame(out + "_grow_mesh_start.vtu", true);
    band_frame(0);

    // ---- Rounds.
    const int max_rounds = m_offset_params.max_rounds;
    bool converged = false;
    // Check: every tet positively oriented in its exact positions, at the vertices made since the
    // last check (every tet at the first); a failure stops the run. A tet inverted only in the
    // rounding of its corners is no failure. As 2D's.
    bool stopped = false;
    size_t oriented_from = 0;
    const auto positively_oriented = [&](const int r, const size_t b) {
        std::set<size_t> tids;
        for (size_t v = oriented_from; v < vert_capacity(); ++v) {
            if (!tuple_from_vertex(v).is_valid(*this)) continue;
            for (const size_t tid : get_one_ring_tids_for_vertex(v)) tids.insert(tid);
        }
        oriented_from = vert_capacity();
        size_t nx = 0, ex = size_t(-1);
        for (const size_t tid : tids) {
            if (!is_inverted(tuple_from_tet(tid))) continue;
            if (nx++ == 0) ex = tid;
        }
        if (nx == 0) return true;
        const T4 vs = oriented_tet_vids(ex);
        logger().error(
            "\t[grow] round {} batch {}: tets not positively oriented: {} (e.g. tet {}: vertices "
            "{}, "
            "{}, {}, {}); the run stops",
            r,
            b,
            nx,
            ex,
            vs[0],
            vs[1],
            vs[2],
            vs[3]);
        return false;
    };
    int round = 0;
    size_t in_two_bands = 0;
    // A take's counts. As 2D's.
    struct TakeStats
    {
        size_t n_claimed = 0, n_nothing = 0, simplices = 0;
        size_t passes = 0, split_e = 0;
        size_t left = 0;
        size_t cuts = 0, outside_D = 0;
        size_t no_take = 0;
        // Step 6 S4: releases, their edges split at a root, their edges leaving whole (no root).
        size_t releases = 0;
        size_t splits() const { return split_e + cuts; }
        void add(const TakeStats& o)
        {
            n_claimed += o.n_claimed;
            n_nothing += o.n_nothing;
            simplices += o.simplices;
            passes += o.passes;
            split_e += o.split_e;
            left += o.left;
            cuts += o.cuts;
            outside_D += o.outside_D;
            no_take += o.no_take;
            releases += o.releases;
        }
    };
    TakeStats run_st;
    size_t left_last = 0;
    // Step 6, the root rule (STEP6_PLAN.md; 2D's the same). A vertex is inside if f_k < delta_k -
    // tol_k, on the level set if |f_k - delta_k| <= tol_k, past if f_k > delta_k + tol_k. The take
    // says the metric cut's rule (S2) and the third-edge splits (S3); R1 skips a past front
    // vertex (the release, S4, removed 12-18: growth is root finding only, Uday). Per
    // round, the third-edge splits, those of an edge with one root found from both ends, and their
    // distance to the nearer end of the edge in l_k bins (near_bin()).
    const auto f_band = [&](const int k, const size_t v) {
        return nb == 1 ? dist(v) : dist_k(k, P(v));
    };
    // Task B1 (12-21; Uday 19:15: the manuscript's step plus
    // two rules for the
    // volumetric case; agents/rule_G_guard.txt, REVIEW 4 and REVIEW 5, both proved and reviewed).
    // Rule A (purity): when release_at() gives tets up, every face, edge and
    // vertex of them with label 2 that no solid tet (label 1 or 2) holds any more, and no simplex
    // of O one dimension up, leaves O, link simplices included. Simplices of label 1 and simplices
    // of the tracked complex (a feature of dimension <= 2) are never touched. Why: REVIEW 3 (F3)
    // and A2's record 5: a link face left in O by a release counts in Cl St_O of its vertices, so S
    // full can fail at a later take and a whole star can make the band touch itself (K3). Rule B,
    // (the disc condition, REVIEW 4 C* and REVIEW 5 E2, E3). L is the link of
    // s, a sphere, closed outside the domain at a vertex of dOmega (the comment at I0). The disc
    // test of a set X of triangles of L: X = L passes; else X must be non-empty, connected through
    // shared edges, one fan at each of its vertices, and the rest of L connected through shared
    // edges (REVIEW 4, point 4). Take: D u P must pass (D the link triangles of the solid tets at
    // s, P those of the tets to be claimed). Release: the mirror, with U (the link triangles of the
    // open tets at s) and the mirrored forbidden rule. MEASURED (Task A2, 26 runs): every place
    // where the band touches itself at the end was made by a change that fails this test. Rule 1
    // and the manifold rule as the manuscript states them (Uday 12-23): Rule A above (purity, Rule
    // 1), rule B (disc), the manifold rule (links, Task LK1 below, which replaces the disc test
    // wherever it decides), the manifold rule at the lower-dimensional part of I and the gap cut on
    // simplices of every dimension. "The topological offset does not use the option of partial
    // operations (Implementation): each claim and each give-up of the offset growth operation is
    // made in full or not at all" (main.tex, sec:offset): a refused set changes nothing. As 2D's.
    // Task LK1 (12-22): claims and give-ups decided by main.tex's Rule 1 (purity), its manifold
    // rule (links) and the meeting set (the comment at LkOver below), for any input I (the comment
    // at lk_low_f() below); the gap cut on simplices of every dimension (the comment at Breaking in
    // the take).
    logger().info(
        "\t[grow] WMTK_GROW_RULES 1 (LINKS_ILOW 1, GAP_ALLDIM 1), WMTK_GROW_GAP_GIVEUP 0");
    // over the run, [0] claims, [1] give-ups: operations refused by the manifold rule at an edge
    // with both ends in I_{<k}
    std::array<size_t, 2> lk_edge_n{};
    // per round, [0] claims, [1] give-ups: refused by the manifold rule at s; by the manifold rule
    // at another vertex of C only; by the meeting set only
    std::array<size_t, 2> lk_r2s{}, lk_r2o{}, lk_meet{};
    size_t lk_lines = 0; // refusal lines printed this round (first 40)
    const auto lk_cur_t = [&](const size_t t) { return m_tet_attribute[t].label; };
    const auto lk_cur_f = [&](const F3& f) { return m_face_extra[fid_of(f)].label; };
    const auto lk_cur_e = [&](const E2& e) { return m_edge_attribute[eid_of(e[0], e[1])].label; };
    const auto lk_cur_v = [&](const size_t v) { return m_vertex_extra[v].label; };
    // Task LK1 (12-22): the local growth operation of main.tex section 4.1 (growth in one
    // dimension, g = k = 3). S and L are O before and after the operation, S the smaller (claim: S
    // before; give-up: S after); C = the changed tets with their faces. An operation is made only
    // if Rule 1 (purity) holds after it, the manifold rule (links) holds at every vertex of C in S
    // and in L, and, unless O may touch itself, C n S is contractible (the meeting set, Theorem 3:
    // then S in L is a homotopy equivalence). The tests read two states: the current labels, and an
    // overlay of the changed labels on them (LkOver); nothing is written before the decision, and
    // the write applies the overlay that was tested. Why: the give-up of the base code tests the
    // open side W with "W outside its closed star at s is forbidden", the front clause removed from
    // main.tex on 12-22 (gk_mirror.review.txt); it accepts a give-up that leaves a point of I apart
    // from the rest of O (2D: I = {p}, O = (p,a,b) + (a,b,c), give up (p,a,b) at p), which the
    // meeting set refuses.
    struct LkOver
    {
        std::map<size_t, int> t; // tet id -> label
        std::map<F3, int> f; // sorted face -> label
        std::map<E2, int> e; // sorted edge -> label
        std::map<size_t, int> v; // vertex -> label
    };
    const auto lk_t = [&](const size_t t, const LkOver& ov) {
        const auto it = ov.t.find(t);
        return it != ov.t.end() ? it->second : lk_cur_t(t);
    };
    const auto lk_f = [&](const F3& f, const LkOver& ov) {
        const auto it = ov.f.find(f);
        return it != ov.f.end() ? it->second : lk_cur_f(f);
    };
    const auto lk_e = [&](const E2& e, const LkOver& ov) {
        const auto it = ov.e.find(e);
        return it != ov.e.end() ? it->second : lk_cur_e(e);
    };
    const auto lk_v = [&](const size_t v, const LkOver& ov) {
        const auto it = ov.v.find(v);
        return it != ov.v.end() ? it->second : lk_cur_v(v);
    };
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
    // moves I only along itself. lk_low_state() checks its topology each round (log only).
    const auto lk_low_f = [&](const F3& f) {
        if (lk_cur_f(f) != 1) return false;
        for (const size_t t : tids_at_face(f))
            if (lk_cur_t(t) == 1) return false;
        return true;
    };
    const auto lk_low_e = [&](const E2& e) {
        if (lk_cur_e(e) != 1) return false;
        const std::vector<size_t> ts = tids_at_edge(e[0], e[1]);
        bool solid = false;
        for (const size_t t : ts) solid = solid || lk_cur_t(t) == 1;
        if (!solid) return true;
        for (const size_t t : ts) // an edge of a tet of I that is also on a triangle of I_{<k}
            for (const size_t x : sorted_tet(t))
                if (x != e[0] && x != e[1] && lk_low_f(fkey(F3{{e[0], e[1], x}}))) return true;
        return false;
    };
    const auto lk_low_v = [&](const size_t v) {
        if (lk_cur_v(v) != 1) return false;
        std::set<size_t> ys;
        for (const size_t t : tids_at(v))
            for (const size_t y : sorted_tet(t))
                if (y != v) ys.insert(y);
        for (const size_t y : ys)
            if (lk_low_e(ekey(v, y))) return true;
        return false;
    };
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
    const auto lk_shape = [&](const size_t v, const LkOver& ov) {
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
                        common +=
                            std::find(X[idx[b]].begin(), X[idx[b]].end(), x) != X[idx[b]].end();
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
    };
    const auto lk_links_ok = [&](const size_t v, const LkOver& ov) {
        return lk_low_v(v) || lk_shape(v, ov) != 2;
    };
    // The manifold rule (links) at an edge e in the state ov: Lk_{O_k}(e), the edges
    // opposite e in the tets of O at e, is an arc, a circle, or empty. It lies in Lk(e), an arc or
    // a circle, so it is one iff it is connected: the tets joined through the faces at e.
    // Failure that motivated it: I = a tet (u,w,p,q) and a curve edge at u and one at w; the claim
    // of (u,w,a,b), a and b not in O, passes at a and b, and O would touch itself along (u,w), an
    // edge not in I_{<k} (gk_jprime.review.txt, A).
    const auto lk_edge_ok = [&](const E2& e, const LkOver& ov) {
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
                if (!in[j] && (op[j][0] == c[0] || op[j][0] == c[1] || op[j][1] == c[0] ||
                               op[j][1] == c[1])) {
                    in[j] = 1;
                    ++n;
                    stack.push_back(j);
                }
        }
        return n == op.size();
    };
    // Rank over Z2 of a 0/1 matrix given as rows of bits.
    const auto lk_rank2 = [](std::vector<std::vector<uint64_t>> m) {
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
    };
    // The meeting set C n S of the tets T and the state S (ov): the vertices, edges and faces of T
    // in O in that state (no tet of T is in S). Its Betti numbers over Z2, from the ranks r1, r2 of
    // the edge-vertex and face-edge incidences: b0 = V - r1, b1 = E - r1 - r2, b2 = F - r2. C n S
    // is contractible iff b0 = 1, b1 = b2 = 0: a subcomplex of R^3 has no torsion, and Theorem 3's
    // proof gives contractible from the homology of a point for d <= 3.
    const auto lk_betti = [&](const std::vector<size_t>& T, const LkOver& ov) {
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
        std::vector<std::vector<uint64_t>> d1(
            E.size(),
            std::vector<uint64_t>(V.size() / 64 + 1, 0));
        std::vector<std::vector<uint64_t>> d2(
            Fs.size(),
            std::vector<uint64_t>(E.size() / 64 + 1, 0));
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
    };
    // L for a claim of the tets T: T and their faces with label 0 get label 2 (claim() adds the
    // faces not in O, and the commit writes label 2).
    const auto lk_after_claim = [&](const std::vector<size_t>& T) {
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
    };
    // S for a give-up of the tets T, with Rule 1 (purity): T get label 0, then every face, edge
    // and vertex of T with label 2 that lies in no tet of O gets label 0; label 1 (I, points of I
    // included) is never changed. Reads the tets at the faces, edges and vertices of T, one ring
    // outside the closed star of s, as the PURE removal at the release does.
    const auto lk_after_giveup = [&](const std::vector<size_t>& T) {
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
    };
    // The operation at s that claims or gives up the tets T, in full or not at all: why 0 made
    // (after: the state after it), 1 refused by the manifold rule at s, 2 by the manifold rule at
    // another vertex of C only, 3 by the meeting set. edge: the manifold rule refused at an edge
    // with both ends in I_{<k} (why 2).
    struct LkRes
    {
        int why = 0;
        bool edge = false;
        std::array<long, 3> betti{{0, 0, 0}};
        LkOver after;
    };
    const auto lk_decide =
        [&](const size_t s, const std::vector<size_t>& T, const bool is_claim, const bool self) {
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
        };
    // Task LK1, log only: the inputs outside main.tex section 4.1's premise (I = tets with their
    // faces, and points), counted on the labels at the start of Growth (O = I here): faces and
    // edges of label 1 in no tet of label 1; vertices of label 1 in no tet of label 1 (points of I,
    // or vertices of such faces and edges); vertices of label 1 where the manifold rule (links)
    // fails. No special case follows from them: the rule decides as written.
    {
        size_t nf = 0, ne = 0, nv_pt = 0, nv_low = 0, nv_bad = 0, nv1 = 0;
        const auto any1 = [&](const std::vector<size_t>& ts) {
            for (const size_t u : ts)
                if (m_tet_attribute[u].label == 1) return true;
            return false;
        };
        for (const F3& f : all_faces())
            if (m_face_extra[fid_of(f)].label == 1 && !any1(tids_at_face(f))) ++nf;
        for (const auto& [a, b] : all_edges())
            if (m_edge_attribute[eid_of(a, b)].label == 1 && !any1(tids_at_edge(a, b))) ++ne;
        for (const Tuple& tv : get_vertices()) {
            const size_t v = tv.vid(*this);
            if (m_vertex_extra[v].label != 1) continue;
            ++nv1;
            // The outside of the domain is forbidden, and the rules at a vertex of I_{<k} are
            // stated for a vertex off dOmega only: the run stops where I_{<k} has a vertex on
            // dOmega.
            if (vertex_is_on_domain_boundary(v) && lk_low_v(v))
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
                for (const size_t y : get_one_ring_vids_for_vertex(v))
                    low = low || m_edge_attribute[eid_of(v, y)].label != 0;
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
    // Task LK1, log only: count an operation's refusal (side 0 claim, 1 give-up)
    const auto lk_note = [&](const int side, const size_t s, const LkRes& w, const size_t n) {
        if (w.why == 0) return;
        (w.why == 1 ? lk_r2s : (w.why == 2 ? lk_r2o : lk_meet))[size_t(side)]++;
        lk_edge_n[size_t(side)] += w.edge;
        if (lk_lines++ < 40)
            logger().info(
                "\t[grow] LINKS {} at {} of {} tets refused by {}; Betti of the meeting set {} {} "
                "{}",
                side == 0 ? "claim" : "give-up",
                s,
                n,
                w.why == 1 ? "the manifold rule (links) at s"
                           : (w.why == 2 ? "the manifold rule (links) at another vertex"
                                         : "the meeting set"),
                w.betti[0],
                w.betti[1],
                w.betti[2]);
    };
    // Task RC1, measure only: the label-2 faces, edges and vertices that no tet of O has as a face,
    // after Growth and after each remeshing operation of R3 (close_labels() after an operation only
    // raises labels from the tets, so an operation can leave such a simplex). The first three
    // operations that make the count grow are named in the log.
    std::array<size_t, 3> p1_free_last{};
    size_t p1_named = 0;
    const auto p1_free = [&](const int rnd, const char* op) {
        std::array<size_t, 3> c{};
        if (!rlog) return c;
        std::string ex;
        for (const Tuple& t : get_faces()) {
            if (m_face_extra[t.fid(*this)].label != 2) continue;
            bool in_o = m_tet_attribute[t.tid(*this)].label != 0;
            if (const std::optional<Tuple> o = t.switch_tetrahedron(*this))
                in_o = in_o || m_tet_attribute[o->tid(*this)].label != 0;
            if (in_o) continue;
            if (c[0]++ == 0) {
                const auto f = get_face_vids(t);
                ex += fmt::format(
                    " face ({} {} {}) feature {}",
                    f[0],
                    f[1],
                    f[2],
                    feature_dim[size_t(feature_f(fkey(f)))]);
            }
        }
        for (const Tuple& e : get_edges()) {
            if (m_edge_attribute[e.eid(*this)].label != 2) continue;
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            bool in_o = false;
            for (const size_t t : tids_at_edge(a, b)) in_o = in_o || m_tet_attribute[t].label != 0;
            if (in_o) continue;
            if (c[1]++ == 0)
                ex += fmt::format(
                    " edge ({} {}) feature {}",
                    a,
                    b,
                    feature_dim[size_t(feature_e(a, b))]);
        }
        for (const Tuple& vt : get_vertices()) {
            const size_t v = vt.vid(*this);
            if (m_vertex_extra[v].label != 2) continue;
            bool in_o = false;
            for (const size_t t : tids_at(v)) in_o = in_o || m_tet_attribute[t].label != 0;
            if (in_o) continue;
            if (c[2]++ == 0)
                ex += fmt::format(" vertex {} feature {}", v, feature_dim[size_t(feature_v(v))]);
        }
        const bool grew =
            c[0] > p1_free_last[0] || c[1] > p1_free_last[1] || c[2] > p1_free_last[2];
        if (grew && p1_named < 3) {
            ++p1_named;
            logger().info(
                "\t[grow] RULE1 round {} after {}: label-2 simplices that no tet of O has as a "
                "face grew from {}/{}/{} "
                "to {}/{}/{} (faces/edges/vertices); first of each:{}",
                rnd,
                op,
                p1_free_last[0],
                p1_free_last[1],
                p1_free_last[2],
                c[0],
                c[1],
                c[2],
                ex);
        }
        p1_free_last = c;
        return c;
    };
    // The local form of the scan, on Cl St(s): the edges of the tets at s with more than two front
    // faces, the vertices of the tets at s whose front faces form more than one group. A label
    // change at s changes front faces only on faces of tets at s, so a place it makes is among
    // these. Read before and after each change.
    if ((nb != 1))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUT=sheet runs without "
            "WMTK_GROW_ROOT_SEARCH and WMTK_GROW_CLEAVE, one band");
    // R3's running operation, for the refusal counts by kind (r3_forb_refused): 1 collapses,
    // 2 swaps, 3 moves, 0 splits.
    int fd_phase = 0;
    const auto edge_exists = [&](const size_t a, const size_t b) {
        return !tids_at_edge(a, b).empty();
    };
    // The cut rules (main.tex, sec:offset, "Cut rules"), one band:
    //   1 root: "an edge with an inside end and a beyond end is cut at a point r with
    //     |f(r) - delta| <= tau'";
    //   2 rise, on an edge, and 4, on a triangle: "a simplex with no beyond vertex and a point with
    //     f >= delta + max_tol is cut at such a point";
    //   3 dip, on an edge, and 5, on a triangle: "a simplex with no inside vertex and a point with
    //     f <= delta - max_tol is cut at such a point".
    // Where the rise and the dip rule both apply "either may cut it": the rise rule does. "The
    // tests of the cut rules are decided exactly, with no tolerance ... and when a rule applies it
    // cuts at a rational point (lem:exact-edge)" (Implementation): the tests read
    // the exact positions and f^2, the new vertex is at that point, rounded (split_mid()), and a
    // rule that applies and finds no point throws (TOpsGrowExact.hpp). The rise rule cuts a
    // triangle at a point with f >= delta + max_tol - tau', the others at a point where their bound
    // holds. The tests are closed: with > in place of >= a fair order need not end where the
    // largest f on an edge is exactly delta + max_tol (thm:cuts-finite). Every test reads the
    // simplex's vertices and f alone, nothing of the labels.
    // The counts of a round, for CUTS1.
    struct CuStats
    {
        std::array<size_t, 6> split{}; // by rule
        size_t tracked = 0, box = 0; // splits of tracked, bounding-box triangles
        size_t pass_max = 0; // the largest number of passes of a take
    } cus;
    // The rise's (hi) or the dip's (!hi) cut of edge e (sorted), t from e[0]; none if the rule does
    // not apply. The answer depends on the ends' positions alone, so it is kept with their ids
    // (vf()); cu_star() reads the edges of a star again at every step near it.
    using CuCut = std::optional<grow_exact::Cut>;
    struct CuEdge
    {
        std::array<size_t, 2> at{};
        std::array<std::optional<CuCut>, 2> cut; // rise, dip; empty: not read
    };
    std::unordered_map<E2, CuEdge, SimplexHash> cu_e_memo;
    // DIAG_CHECK_SAVINGS=1 (environment, a check of this code only): every answer read from
    // cu_e_memo or cu_t_memo is compared with the exact test run again on the same vertices; the
    // first difference throws. cu_checked counts the answers compared.
    const bool cu_check = [] {
        const char* e = std::getenv("DIAG_CHECK_SAVINGS");
        return e != nullptr && std::strcmp(e, "1") == 0;
    }();
    size_t cu_checked = 0;
    const auto same_cut = [](const CuCut& x, const CuCut& y) {
        return x.has_value() == y.has_value() && (!x || (x->t == y->t && x->point == y->point));
    };
    const auto cu_edge = [&](const E2& e, const bool hi) -> const CuCut& {
        const VtxF &a = vf(e[0]), &b = vf(e[1]);
        CuEdge& k = cu_e_memo[e];
        const std::array<size_t, 2> at{{a.id, b.id}};
        if (k.at != at) k = {at, {}};
        std::optional<CuCut>& x = k.cut[hi ? 0 : 1];
        const auto test = [&]() {
            return hi ? grow_exact::rise_on_edge(I0, a.p, b.p, a.f2, b.f2, cp)
                      : grow_exact::dip_on_edge(I0, a.p, b.p, a.f2, b.f2, cp);
        };
        if (!x)
            x = test();
        else if (cu_check) {
            ++cu_checked;
            if (!same_cut(*x, test()))
                log_and_throw_error(
                    "DIAG_CHECK_SAVINGS: the kept {} answer of edge ({}, {}) differs from the "
                    "exact test",
                    hi ? "rise" : "dip",
                    e[0],
                    e[1]);
        }
        return *x;
    };
    // The rule that applies to edge e (sorted), 0 if none.
    const auto cu_eclause = [&](const E2& e) {
        const grow_exact::Side a = vf(e[0]).side, b = vf(e[1]).side;
        if (a != b && a != grow_exact::Side::OnLevelSet && b != grow_exact::Side::OnLevelSet)
            return 1;
        return cu_edge(e, true) ? 2 : (cu_edge(e, false) ? 3 : 0);
    };
    // The rule that applies to triangle f (sorted) and to none of its edges, 0 if none, and the
    // point where it cuts: "a simplex is cut only when the same rule applies to none of its faces".
    // Kept as cu_edge().
    struct CuTri
    {
        std::array<size_t, 3> at{};
        int rule = 0;
        Vector3r point;
    };
    std::unordered_map<F3, CuTri, SimplexHash> cu_t_memo;
    const auto cu_tri_test = [&](const F3& f) {
        const VtxF &a = vf(f[0]), &b = vf(f[1]), &c = vf(f[2]);
        CuTri k{{{a.id, b.id, c.id}}, 0, Vector3r()};
        const auto none = [&](const grow_exact::Side bad, const bool hi) {
            if (a.side == bad || b.side == bad || c.side == bad) return false;
            for (const E2& e : edges_of_face(f))
                if (cu_edge(e, hi)) return false;
            return true;
        };
        std::optional<Vector3r> x;
        if (none(grow_exact::Side::Beyond, true) &&
            (x = grow_exact::rise_on_triangle(I0, a.p, b.p, c.p, a.f2, b.f2, c.f2, cp)))
            k.rule = 4;
        else if (
            none(grow_exact::Side::Inside, false) &&
            (x = grow_exact::dip_on_triangle(I0, a.p, b.p, c.p, a.f2, b.f2, c.f2, cp)))
            k.rule = 5;
        if (x) k.point = *x;
        return k;
    };
    const auto cu_tri = [&](const F3& f) -> const CuTri& {
        CuTri& k = cu_t_memo[f];
        const std::array<size_t, 3> at{{vf(f[0]).id, vf(f[1]).id, vf(f[2]).id}};
        if (k.at != at)
            k = cu_tri_test(f);
        else if (cu_check) {
            ++cu_checked;
            const CuTri y = cu_tri_test(f);
            if (y.rule != k.rule || (k.rule != 0 && y.point != k.point))
                log_and_throw_error(
                    "DIAG_CHECK_SAVINGS: the kept answer of triangle ({}, {}, {}) differs from the "
                    "exact test",
                    f[0],
                    f[1],
                    f[2]);
        }
        return k;
    };
    // Whether a rule applies to an edge or a triangle of tet t, kept with the ids of its vertices
    // (vf()), which name their positions: the answer depends on nothing else. cu_star() lists only
    // the faces of tets for which it is true; a face to which a rule applies is in such a tet, so
    // every pass lists the same faces. Why: the tets at a vertex are read again at every offset
    // growth operation near it; sorting their edges and triangles anew was 20 to 31 % of Growth
    // (v05_input1_out, screw15_out, no point between vertices tested).
    struct CuTet
    {
        std::array<size_t, 4> at{};
        bool cut = false;
    };
    std::vector<CuTet> cu_q_memo; // by tet
    const auto cu_tet = [&](const size_t t) {
        const T4 q = sorted_tet(t);
        const std::array<size_t, 4> at{{vf(q[0]).id, vf(q[1]).id, vf(q[2]).id, vf(q[3]).id}};
        if (t >= cu_q_memo.size()) cu_q_memo.resize(t + 1);
        if (cu_q_memo[t].at != at) {
            const auto es = edges_of_tet(q);
            const auto fs = faces_of(q);
            cu_q_memo[t] = {
                at,
                std::any_of(
                    es.begin(),
                    es.end(),
                    [&](const E2& e) { return cu_eclause(e) != 0; }) ||
                    std::any_of(fs.begin(), fs.end(), [&](const F3& f) {
                        return cu_tri(f).rule != 0;
                    })};
        }
        return cu_q_memo[t].cut;
    };
    // The cuts by rule c: of an edge (split_mid()), of a triangle at a point of the open triangle,
    // which inverts no child, rounded as split_mid()'s (place_split_vertex()). A tracked or box
    // simplex is split as any: split_face_after() gives the pieces the face's tags with their
    // orientation and the new vertex the corners' common box faces, keep_order() its vertex order;
    // cu_tc_state() checks the complexes per round.
    const auto cu_split_e = [&](const E2& e, const int c) {
        const VtxF &a = vf(e[0]), &b = vf(e[1]);
        const Rational from_a = c > 1 ? cu_edge(e, c == 2)->t
                                      : grow_exact::root_on_edge(I0, a.p, b.p, a.f2, b.f2, cp)->t;
        ++cus.split[size_t(c)];
        const size_t m = vert_capacity();
        split_mid(e[0], e[1], from_a);
        tv_note(m, 1); // CANDU_NO_QUEUE_NEW: made by a cut of an offset growth operation
        return m;
    };
    const auto cu_split_f = [&](const F3& f, const int c) {
        const Vector3r q = cu_tri(f).point;
        ++cus.split[size_t(c)];
        if (feature_dim[size_t(feature_f(f))] != 3) ++cus.tracked;
        if (!wmtk::set_intersection(
                 wmtk::set_intersection(
                     m_vertex_attribute[f[0]].on_bbox_faces,
                     m_vertex_attribute[f[1]].on_bbox_faces),
                 m_vertex_attribute[f[2]].on_bbox_faces)
                 .empty())
            ++cus.box;
        const size_t m = vert_capacity();
        if (od_o.is_open()) od_cuts += fmt::format("T {} {} {} {}\n", f[0], f[1], f[2], m);
        split_face_c(f);
        place_split_vertex(m, q, get_one_ring_tets_for_vertex(tuple_from_vertex(m)));
        tv_note(m, 1); // CANDU_NO_QUEUE_NEW: made by a cut of an offset growth operation
        return m;
    };
    // The cut of the offset growth operation at s; the cuts made. main.tex, sec:offset, Cut: "It
    // cuts the faces of dimension 1 to d - 1 of the d-simplices at s and of the d-simplices at the
    // vertices that its cuts made, whether in O or not, by the cut rules below, in passes: each
    // pass lists, at its start and lower dimensions first, the faces to which a rule applies while
    // the same rule applies to none of their faces, and cuts each that is still in the mesh; the
    // passes repeat until no rule applies to such a face." cu_tri() applies a rule to a triangle
    // only when the same rule applies to none of its edges. A face listed at a pass's start and
    // still in the mesh is unchanged, so the rule still applies when it is cut. As 2D's cr_at().
    // after(m) runs after each split; true ends the step (ended).
    const auto cu_star =
        [&](const size_t s, const std::function<bool(size_t)>& after, bool& ended) -> size_t {
        std::vector<size_t> at{s}; // s and the vertices that the step's cuts made
        size_t made = 0;
        for (int pass = 1;; ++pass) {
            std::vector<E2> es;
            std::vector<F3> fs;
            for (const size_t v : at)
                for (const size_t t : tids_at(v)) {
                    if (!cu_tet(t)) continue; // no rule applies to a face of it
                    const T4 q = sorted_tet(t);
                    for (const E2& e : edges_of_tet(q)) es.push_back(e);
                    for (const F3& f : faces_of(q)) fs.push_back(f);
                }
            std::sort(es.begin(), es.end());
            es.erase(std::unique(es.begin(), es.end()), es.end());
            std::sort(fs.begin(), fs.end());
            fs.erase(std::unique(fs.begin(), fs.end()), fs.end());
            std::vector<std::pair<E2, int>> le; // the pass's list: edges, then triangles
            std::vector<std::pair<F3, int>> lf;
            for (const E2& e : es)
                if (const int c = cu_eclause(e); c > 0 && (!u_swp || c == 1)) le.emplace_back(e, c);
            if (!u_swp) // CANDU_MT_SWEEP: root cuts only
                for (const F3& f : fs)
                    if (const int c = cu_tri(f).rule; c > 0) lf.emplace_back(f, c);
            if (le.empty() && lf.empty()) return made;
            const auto done = [&](const size_t m) {
                ++made;
                if (tk_cur != 0 && made % 1000 == 0) { // CANDU_CUT_DUMP, log only
                    const auto& z = cus.split;
                    logger().info(
                        "\t[grow] round {} take {} at s {}: still running, cuts so far root {} "
                        "rise {} dip {}; {:.1f} s",
                        od_round,
                        tk_cur,
                        tk_s,
                        z[1] - tk_split0[1],
                        z[2] + z[4] - tk_split0[2] - tk_split0[4],
                        z[3] + z[5] - tk_split0[3] - tk_split0[5],
                        std::chrono::duration<double>(std::chrono::steady_clock::now() - tk_t0)
                            .count());
                    logger().flush();
                }
                if (!u_local) at.push_back(m);
                ended = after(m);
                return ended;
            };
            // DIAGNOSTIC CANDIDATE U: whether a listed edge or triangle (still in the mesh) is
            // still a face of a tet at s; with CANDU_LOCAL one that is not is passed over, the
            // next pass reads St(s) again.
            const auto at_s = [&](const std::vector<size_t>& vs) {
                if (std::find(vs.begin(), vs.end(), s) != vs.end()) return true;
                for (const size_t t : tids_at(s)) {
                    const T4 q = sorted_tet(t);
                    bool all = true;
                    for (const size_t v : vs)
                        all = all && std::find(q.begin(), q.end(), v) != q.end();
                    if (all) return true;
                }
                return false;
            };
            const auto u_pass_over = [&](const std::vector<size_t>& vs) {
                const bool in = at_s(vs);
                if (!in && u_local && !u_listed) {
                    ++u_skip_off_star;
                    return true;
                }
                u_cut_off_star += !in;
                ca_off += !in; // CANDU_CUT_AT_S, log only
                return false;
            };
            for (const auto& [e, c] : le) {
                if (!edge_exists(e[0], e[1])) continue;
                if (u_pass_over({e[0], e[1]})) continue;
                if (done(cu_split_e(e, c))) return made;
            }
            for (const auto& [f, c] : lf) {
                if (tids_at_face(f).empty()) continue;
                if (u_pass_over({f[0], f[1], f[2]})) continue;
                if (done(cu_split_f(f, c))) return made;
            }
            if (pass >= 1000)
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: the cut at {} made a cut in each of 1000 passes (a "
                    "cycle)",
                    s);
        }
    };
    // "A d-simplex is large if its size is at least l" (main.tex, sec:termination), decided
    // exactly.
    const auto large = [&](const size_t tid) {
        const T4 t = oriented_tet_vids(tid);
        return grow_exact::size_sign(
                   std::array<Vector3r, 4>{
                       {m_vertex_attribute[t[0]].pos(),
                        m_vertex_attribute[t[1]].pos(),
                        m_vertex_attribute[t[2]].pos(),
                        m_vertex_attribute[t[3]].pos()}},
                   l_exact) >= 0;
    };
    // The take at front vertex s of band k; modes as 2D's (TAKE_CHECK: nothing happens; whether
    // the pre-condition fails at s).
    // DIAGNOSTIC CANDIDATE U: TAKE_CHECK returns whether a gap cut is due at s; TAKE_PRE,
    // TAKE_GAP, TAKE_DRY and the change of TAKE_RESTORED as 2D's.
    enum TakeMode { TAKE_NO_SPLIT, TAKE_RESTORED, TAKE_CHECK, TAKE_PRE, TAKE_GAP, TAKE_DRY };
    // DIAGNOSTIC DIAG_NO_FOLD_CLAIM (12-25, Uday). With
    // DIAG_NO_FOLD_CLAIM=1, after the cuts of the offset growth operation at s and before its
    // claim is written, the front is read as it would be after the claim: if a fold
    // (count_folds()'s definition, the domain boundary read as the Growth phase's log reads it)
    // would be at an edge of the closed star of s where there is none now, the claim is refused: no
    // label changes. The cuts already made stay; nothing else follows from the refusal (s is not
    // put in queue2, no gap cut is made for it). Give-ups are not tested; the exit test is
    // unchanged. Unset: today's code (the counts are logged either way). nf_last[v]: the last claim
    // at v was refused by this test.
    const bool nf_on = [] {
        const char* e = std::getenv("DIAG_NO_FOLD_CLAIM");
        return e != nullptr && std::atoi(e) >= 1;
    }();
    // DIAG_NO_FOLD_CLAIM=2 (Uday 12-26): the same test on a give-up.
    // A give-up after which a fold would be in the closed star of s where there is none now is
    // refused: no label changes, and nothing else follows from the refusal.
    const bool nf_give = u_env("DIAG_NO_FOLD_CLAIM", 0) == 2;
    // CANDU_NF_STEP=1 (with CANDU_MT_SWEEP; unset = no change; Uday 12-26): the
    // fold test on claims and give-ups applies only after the round's first sweep of max_tol cuts,
    // not while the front is brought to the level set by root cuts. Why: screw 2D, the test on in
    // the first step leaves 217 front vertices inside, off none, with no fold at its end either
    // way. Value 2: off only in that part of round 1. From round 2 on the front starts at the level
    // set, and a give-up there makes the same fold again in every round (clipped screw in, one
    // edge, rounds 5 to 10).
    const int nf_step = int(u_env("CANDU_NF_STEP", 0));
    const bool nf_star = u_env("DIAG_NF_STAR", 0) == 1;
    bool nf_live = true;
    size_t nf_gtried = 0, nf_grefused = 0;
    size_t nf_tried = 0, nf_refused = 0;
    std::unordered_map<size_t, char> nf_last;
    std::map<size_t, std::string>
        nf_why; // DIAG_NF_STAR=1, log only: how the last take at a vertex ended
    std::map<size_t, size_t> nf_nref; // refusals by the fold test at each vertex, log only
    // The fold edges among es, read exactly as count_folds() reads one edge: the live front faces
    // at it with a normal out of the band, exactly two of them, sorted by fold_test().
    const auto nf_folds = [&](const std::vector<E2>& es) {
        std::set<E2> out;
        for (const E2& e : es) {
            std::vector<std::pair<std::array<size_t, 3>, Vector3d>> fs;
            for (const F3& f : faces_at_edge(e[0], e[1])) {
                const auto found = try_tuple_from_face({{f[0], f[1], f[2]}});
                if (!found) continue;
                const Tuple& ft = std::get<0>(*found);
                if (!face_is_offset_surface_live(ft)) continue;
                Vector3d n;
                if (!offset_face_normal_out_of_band(ft, n)) continue;
                fs.push_back({get_face_vids(ft), n});
            }
            if (fs.size() != 2) continue;
            const auto field_angle = [&](const int q) {
                const auto& fv = fs[size_t(q)].first;
                return front_face_field_angle(fv[0], fv[1], fv[2]);
            };
            if (fold_test(
                    fs[0].second,
                    fs[1].second,
                    field_angle,
                    m_offset_params.foldover_angle) == FoldTest::fold)
                out.insert(e);
        }
        return out;
    };
    const auto take = [&](const size_t s,
                          TakeStats& st,
                          const TakeMode mode,
                          std::vector<size_t>& claimed_vs) -> bool {
        ca_op = 0, ca_op_far = 0; // CANDU_CUT_AT_S, log only
        TkEnd tk_end; // CANDU_CUT_DUMP, log only
        if (od_flush && (mode == TAKE_NO_SPLIT || mode == TAKE_RESTORED || mode == TAKE_GAP)) {
            const size_t n = ++tk_n;
            const grow_exact::Side sd = vf(s).side;
            const char* cl = sd == grow_exact::Side::Inside   ? "inside"
                             : sd == grow_exact::Side::Beyond ? "beyond"
                                                              : "within tau";
            const char* md = mode == TAKE_NO_SPLIT ? "Q1" : mode == TAKE_RESTORED ? "Q2" : "gap";
            tk_cur = n, tk_s = s, tk_split0 = cus.split, tk_t0 = std::chrono::steady_clock::now();
            tk_end.f = [&, n, s, cl, md]() {
                const auto& z = cus.split;
                logger().info(
                    "\t[grow] round {} take {} ({}) s {} ({}): cuts root {} rise {} dip {}; {:.3f} "
                    "s",
                    od_round,
                    n,
                    md,
                    s,
                    cl,
                    z[1] - tk_split0[1],
                    z[2] + z[4] - tk_split0[2] - tk_split0[4],
                    z[3] + z[5] - tk_split0[3] - tk_split0[5],
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - tk_t0)
                        .count());
                logger().flush();
                tk_cur = 0;
            };
        }
        const int k = band_v(s);
        const auto within = [&](const size_t v) { return !beyond(v); };
        const auto on = [&](const size_t v) { return vf(v).side == grow_exact::Side::OnLevelSet; };
        // Framework, the permission for this take, as 2D's: a simplex is forbidden if a tagged
        // object forbids it to the band, or if the band has no contact with itself and the simplex
        // is in O but not in Cl St_O(s). In 3D a link simplex rho is in Cl St_O(s) iff s * rho is
        // in O: a link edge through the face (s, a, b), a link face through the tet (s, a, b, c)
        // (PORT_3D_CHECK_12-13.md, the reliances table). Read only on Cl St(s).
        const bool self = self_touch[size_t(k)] != 0;
        const auto has_s_t = [&](const size_t tid) {
            const T4 vs = oriented_tet_vids(tid);
            return std::find(vs.begin(), vs.end(), s) != vs.end();
        };
        const auto has_s = [&](const auto& vs) {
            return std::find(vs.begin(), vs.end(), s) != vs.end();
        };
        const auto inX_v = [&](const size_t v) { return inO_v(v); };
        const auto inX_e = [&](const size_t a, const size_t b) { return inO_e(a, b); };
        const auto inX_f = [&](const F3& f) { return inO_f(f); };
        const auto inX_t = [&](const size_t tid) { return inO_t(tid); };
        const auto clst_o_v = [&](const size_t v) { return v == s || inX_e(s, v); };
        const auto clst_o_e = [&](const size_t a, const size_t b) {
            if (a == s || b == s) return inX_e(a, b);
            return inX_f({{s, a, b}});
        };
        const auto clst_o_f = [&](const F3& f) {
            if (has_s(f)) return inX_f(f);
            return inX_t(tid_of({{s, f[0], f[1], f[2]}}));
        };
        const auto forb_v = [&](const size_t v) {
            return (!allowed_vertex_k(k, v)) || (!self && inX_v(v) && !clst_o_v(v));
        };
        const auto forb_e = [&](const size_t a, const size_t b) {
            return (!allowed_edge_k(k, a, b)) || (!self && inX_e(a, b) && !clst_o_e(a, b));
        };
        const auto forb_f = [&](const F3& f) {
            return (!allowed_face_k(k, f)) || (!self && inX_f(f) && !clst_o_f(f));
        };
        const auto forb_t = [&](const size_t tid) {
            return !allowed_tet_k(k, tid) || (!self && inO_t(tid) && !has_s_t(tid));
        };
        // D(s): the largest subcomplex of allowed simplices.
        const auto ds_e = [&](const size_t a, const size_t b) {
            return !forb_e(a, b) && !forb_v(a) && !forb_v(b);
        };
        const auto ds_f = [&](const F3& f) {
            if (forb_f(f)) return false;
            for (const auto& [a, b] : edges_of_face(f)) {
                if (!ds_e(a, b)) return false;
            }
            return true;
        };
        const auto ds_t = [&](const size_t tid) {
            if (forb_t(tid)) return false;
            for (const F3& f : faces_of(sorted_tet(tid))) {
                if (!ds_f(f)) return false;
            }
            return true;
        };
        // The pre-condition at s, as 2D's: "every allowed simplex of St(s) of dimension at most g
        // has all its faces allowed"; "with the guard l > 0, the pre-condition holds at s when
        // every breaking simplex of St(s) of dimension at most g is smaller than l"; "the size of a
        // d-simplex is the diameter of its inscribed ball; a lower-dimensional simplex is smaller
        // than l when every d-simplex that contains it is" (main.tex, sec:brief). A breaking
        // simplex is "through s if a forbidden face of it contains s" (sec:enforcement); that face
        // is s itself "at a front vertex s that its tags forbid". This one reading serves the
        // operation, the gap cut and the exit test.
        struct Breaking
        {
            size_t n = 0; // the breaking simplices of St(s) not smaller than l
            size_t n_far = 0; // DIAGNOSTIC CANDIDATE U: of them, with no forbidden face through s
            // "The gap cut splits edges, each once, at its midpoint: for a simplex of B through s,
            // every edge (s, w); for any other simplex of B, the edges (s, w) with w a vertex of a
            // forbidden face of it; and every edge of a simplex of B that does not contain s, is
            // not forbidden, and has a forbidden end" (sec:enforcement): the w, and the edges off
            // s.
            std::set<size_t> ws;
            std::set<E2> opp;
        };
        const auto breaking = [&]() {
            Breaking br;
            // Whether a simplex of Cl St(s) is forbidden is answered once per call, kept by its
            // place in the link of s: a link vertex v and the edge (s, v) in lk_v, a link edge and
            // the face it spans with s in lk_e, a link face and the tet it spans with s in lk_f.
            // Why: each link edge is in two tets, each edge (s, v) in about five.
            std::vector<size_t> lk_v;
            std::vector<E2> lk_e;
            std::vector<std::pair<F3, size_t>> lk_f; // with the tet
            for (const size_t t : tids_at(s)) {
                F3 f;
                size_t j = 0;
                for (const size_t v : sorted_tet(t)) {
                    if (v != s) f[j++] = v;
                }
                lk_f.push_back({f, t});
                lk_e.push_back(E2{{f[0], f[1]}});
                lk_e.push_back(E2{{f[0], f[2]}});
                lk_e.push_back(E2{{f[1], f[2]}});
                lk_v.insert(lk_v.end(), f.begin(), f.end());
            }
            std::sort(lk_v.begin(), lk_v.end());
            lk_v.erase(std::unique(lk_v.begin(), lk_v.end()), lk_v.end());
            std::sort(lk_e.begin(), lk_e.end());
            lk_e.erase(std::unique(lk_e.begin(), lk_e.end()), lk_e.end());
            const auto at_v = [&](const size_t v) {
                return size_t(std::lower_bound(lk_v.begin(), lk_v.end(), v) - lk_v.begin());
            };
            const auto at_e = [&](const E2& e) {
                return size_t(std::lower_bound(lk_e.begin(), lk_e.end(), e) - lk_e.begin());
            };
            const bool forb_s = forb_v(s);
            std::vector<char> f_v(lk_v.size()), f_sv(lk_v.size());
            for (size_t i = 0; i < lk_v.size(); ++i) {
                f_v[i] = forb_v(lk_v[i]);
                f_sv[i] = forb_e(s, lk_v[i]);
            }
            std::vector<char> f_e(lk_e.size()), f_se(lk_e.size());
            for (size_t i = 0; i < lk_e.size(); ++i) {
                f_e[i] = forb_e(lk_e[i][0], lk_e[i][1]);
                f_se[i] = forb_f(fkey({{s, lk_e[i][0], lk_e[i][1]}}));
            }
            std::vector<signed char> f_large(
                lk_f.size(),
                -1); // whether the tet is, read when needed
            const auto large_i = [&](const size_t i) {
                if (f_large[i] < 0) f_large[i] = large(lk_f[i].second);
                return f_large[i] != 0;
            };
            // Whether a tet at the simplex (s, x) or (s, x, y) is large.
            const auto large_at = [&](const size_t x, const size_t y) {
                for (size_t i = 0; i < lk_f.size(); ++i) {
                    const F3& f = lk_f[i].first;
                    if (std::find(f.begin(), f.end(), x) != f.end() &&
                        std::find(f.begin(), f.end(), y) != f.end() && large_i(i))
                        return true;
                }
                return false;
            };
            for (size_t i = 0; i < lk_v.size(); ++i) { // the edges (s, x)
                if (!(forb_s || f_v[i]) || f_sv[i] || !large_at(lk_v[i], lk_v[i])) continue;
                ++br.n;
                br.n_far += !forb_s;
                br.ws.insert(lk_v[i]);
            }
            for (size_t i = 0; i < lk_e.size(); ++i) { // the faces (s, x, y)
                if (f_se[i]) continue;
                const auto [x, y] = lk_e[i];
                const size_t ix = at_v(x), iy = at_v(y);
                const bool through = forb_s || f_sv[ix] || f_sv[iy];
                if (!(through || f_v[ix] || f_v[iy] || f_e[i]) || !large_at(x, y)) continue;
                ++br.n;
                br.n_far += !through;
                if (through || f_v[ix] || f_e[i]) br.ws.insert(x);
                if (through || f_v[iy] || f_e[i]) br.ws.insert(y);
                if (!f_e[i] && (f_v[ix] || f_v[iy])) br.opp.insert(lk_e[i]);
            }
            for (size_t i = 0; i < lk_f.size(); ++i) { // the tets (s, x, y, z)
                const auto& [f, t] = lk_f[i];
                if (forb_t(t)) continue;
                const bool forb_xyz = forb_f(f);
                bool through = forb_s;
                std::array<bool, 3> w{{forb_xyz, forb_xyz, forb_xyz}};
                std::array<size_t, 3> iv, ie; // ie[j]: the edge (f[j], f[(j + 1) % 3])
                for (size_t j = 0; j < 3; ++j) {
                    iv[j] = at_v(f[j]);
                    ie[j] = at_e(ekey(f[j], f[(j + 1) % 3]));
                    through = through || f_sv[iv[j]] || f_se[ie[j]];
                    if (f_v[iv[j]]) w[j] = true;
                    if (f_e[ie[j]]) w[j] = w[(j + 1) % 3] = true;
                }
                if (!(through || w[0] || w[1] || w[2]) || !large_i(i)) continue;
                ++br.n;
                br.n_far += !through;
                for (size_t j = 0; j < 3; ++j) {
                    if (through || w[j]) br.ws.insert(f[j]);
                    if (!f_e[ie[j]] && (f_v[iv[j]] || f_v[iv[(j + 1) % 3]]))
                        br.opp.insert(lk_e[ie[j]]);
                }
            }
            return br;
        };
        // "Where it fails, one gap cut, made each time s is taken from Q2"; "the edges at s are
        // split first" (main.tex, sec:brief). A split of a link edge splits every tet around it,
        // which is why a batch's closed stars are disjoint. Why the midpoint: 2D says it.
        // DIAGNOSTIC CANDIDATE U: whether a gap cut is due, and the repetition, as 2D's.
        const auto u_due = [&](const Breaking& b) { return u_onecut ? b.n_far > 0 : b.n > 0; };
        {
            Breaking br = breaking();
            if (mode == TAKE_CHECK) return u_due(br);
            if (mode == TAKE_PRE) return br.n > 0;
            if (nf_star && br.n > 0) nf_why[s] = fmt::format("pre-condition fails at {}", br.n);
            if (br.n > 0 && (mode == TAKE_NO_SPLIT || mode == TAKE_DRY)) return false;
            bool cut = false;
            for (int rep = 0; rep < 64 && u_due(br); ++rep) {
                const Rational half(0.5);
                od_why = "gap";
                // CANDU_NO_QUEUE_NEW: each split_mid() makes vertex vert_capacity() or throws.
                for (const size_t w : br.ws) {
                    tv_note(vert_capacity(), 2); // made by an edge split of a gap cut
                    split_mid(s, w, half);
                }
                for (const auto& [a, b] : br.opp) {
                    tv_note(vert_capacity(), 2);
                    split_mid(a, b, half);
                }
                od_why = "cut";
                ++st.passes;
                st.split_e += br.ws.size() + br.opp.size();
                gap_opp_cuts += br.opp.size();
                cut = true;
                if (u_onecut || !u_on) break; // !u_on: today's one gap cut per take
                br = breaking();
            }
            if (mode == TAKE_GAP) return cut;
        }
        // "One gap cut if the pre-condition still fails, then the operation if it holds" (main.tex,
        // sec:brief).
        const size_t left = breaking().n;
        st.left += left;
        if (mode == TAKE_RESTORED && left > 0) {
            ++st.no_take;
            return true;
        }
        // The claim's vertex test.
        const auto claim_v = [&](const size_t v) { return within(v); };
        // The claim, as 2D's: every simplex of St(s) in D(s) and in no band, with every vertex at
        // f_k <= delta_k, with its faces not in O; no join test. 3D claims edges (s, x), faces
        // (s, x, y) and tets (s, x, y, z); a claimed tet brings its faces, edges and vertices.
        std::set<std::vector<size_t>> C;
        const auto in_any = [&](const std::vector<size_t>& t) {
            if (t.size() == 1) return inO_v(t[0]);
            if (t.size() == 2) return inO_e(t[0], t[1]);
            if (t.size() == 3) return inO_f({{t[0], t[1], t[2]}});
            return inO_t(tid_of({{t[0], t[1], t[2], t[3]}}));
        };
        const auto allowed_s = [&](const std::vector<size_t>& t) {
            if (t.size() == 1) return allowed_vertex_k(k, t[0]);
            if (t.size() == 2) return allowed_edge_k(k, t[0], t[1]);
            if (t.size() == 3) return allowed_face_k(k, {{t[0], t[1], t[2]}});
            return allowed_tet_k(k, tid_of({{t[0], t[1], t[2], t[3]}}));
        };
        const auto in_D = [&](const std::vector<size_t>& t) {
            if (t.size() == 1) return !forb_v(t[0]);
            if (t.size() == 2) return ds_e(t[0], t[1]);
            if (t.size() == 3) return ds_f({{t[0], t[1], t[2]}});
            return ds_t(tid_of({{t[0], t[1], t[2], t[3]}}));
        };
        const auto claim = [&](const std::vector<size_t>& sigma) {
            C.insert(sigma);
            const size_t d = sigma.size();
            for (unsigned mask = 1; mask + 1 < (1u << d); ++mask) {
                std::vector<size_t> f;
                for (size_t a = 0; a < d; ++a) {
                    if (mask & (1u << a)) f.push_back(sigma[a]);
                }
                if (!C.count(f) && !in_any(f) && allowed_s(f)) C.insert(f);
            }
        };
        // Contract, which simplices of D(s) the star claims, as 2D's: a simplex is claimed on its
        // own only where its tracked feature has its dimension, a tet (always in a region), a face
        // of a surface, an edge of a curve; every other simplex joins only as a face of a claimed
        // one, and a vertex is never claimed alone.
        // The offset growth operation "at a vertex s where the pre-condition holds" cuts first,
        // also at a beyond s; it claims only "if s is not beyond" (main.tex, sec:offset): cand is
        // empty at a beyond s, and the give-up below follows the cuts.
        {
            for (size_t pass = 1;; ++pass) {
                std::vector<std::vector<size_t>> cand;
                std::vector<std::vector<size_t>> tets;
                for (const size_t tid : tids_at(s)) {
                    if (inO_t(tid) || !ds_t(tid)) continue;
                    const T4 t = sorted_tet(tid);
                    if (!(claim_v(t[0]) && claim_v(t[1]) && claim_v(t[2]) && claim_v(t[3])))
                        continue;
                    // Claim: "all d-simplices of GD(s) at s that are not in O and whose vertices
                    // all have f <= delta + tau" (main.tex, sec:offset); a tet refused earlier in
                    // the round is not left out.
                    tets.push_back({t[0], t[1], t[2], t[3]});
                }
                std::sort(tets.begin(), tets.end());
                cand.insert(cand.end(), tets.begin(), tets.end());
                if (!within(s)) cand.clear(); // Claim: "If s is not beyond, it claims"
                // Change A2, the take's cut phase: the rules on St(s) (cu_star()); a pass that
                // splits is followed by another, one that splits nothing claims or gives up. A
                // split "keeps the permission relative to every vertex that existed before it"
                // (main.tex, thm:split-permissions), so a cut keeps the pre-condition at s where it
                // held before the cuts: a cut that leaves it broken throws, as 2D's.
                if (mode == TAKE_DRY) { // DIAGNOSTIC CANDIDATE U: would a rule cut at s
                    for (const size_t t : tids_at(s)) {
                        const T4 q = sorted_tet(t);
                        for (const E2& e : edges_of_tet(q))
                            if (cu_eclause(e) != 0) return true;
                        for (const F3& f : faces_of(q))
                            if (cu_tri(f).rule != 0) return true;
                    }
                } else {
                    cus.pass_max = std::max(cus.pass_max, pass);
                    if (pass > 1000)
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUTS=rules: the take at {} made a "
                            "cut in each of 1000 passes (a cycle)",
                            s);
                    const auto after = [&](const size_t m) {
                        ++st.cuts;
                        if (left > 0) return false;
                        const auto ring = get_one_ring_vids_for_vertex(m);
                        if (std::find(ring.begin(), ring.end(), s) == ring.end()) return false;
                        const size_t n = breaking().n;
                        if (n == 0) return false;
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: the cut rules at {} left {} breaking "
                            "simplices "
                            "not smaller than l, where the pre-condition held before the cuts",
                            s,
                            n);
                    };
                    bool ended = false;
                    size_t made = 0;
                    const size_t ca_vc0 = vert_capacity();
                    made = cu_star(s, after, ended);
                    // CANDU_CUT_AT_S, log only: the cuts of this offset growth operation, and how
                    // far from s the vertices they made lie (a cut makes one vertex, with the next
                    // index).
                    ca_cuts += made;
                    ca_op += made;
                    for (size_t v = ca_vc0; v < vert_capacity(); ++v)
                        if (tuple_from_vertex(v).is_valid(*this))
                            ca_op_far = std::max(ca_op_far, (P(v) - P(s)).norm() / delta);
                    if (ca_op > ca_max)
                        ca_max = ca_op, ca_max_s = long(s), ca_max_round = round,
                        ca_max_far = ca_op_far;
                    if (ended) return true;
                    if (made > 0) continue;
                }
                for (const auto& sigma : cand) {
                    claim(sigma);
                }
                break;
            }
        }
        if (mode != TAKE_DRY) nf_last.erase(s); // DIAG_NO_FOLD_CLAIM
        if (nf_star) nf_why[s] = fmt::format("no cell to claim, C {}", C.size());
        // The manifold rule (links) at every vertex of C after the claim, and the meeting set
        // unless the band may touch itself (lk_decide()): the claim is made in full or not at all.
        std::vector<size_t> Pt;
        for (const auto& t : C)
            if (t.size() == 4) Pt.push_back(tid_of({{t[0], t[1], t[2], t[3]}}));
        if (!Pt.empty()) {
            const LkRes r = lk_decide(s, Pt, true, self);
            if (mode != TAKE_DRY) lk_note(0, s, r, Pt.size());
            if (r.why != 0) C.clear();
            if (nf_star)
                nf_why[s] =
                    fmt::format("claim rule {} edge {} of {}", r.why, int(r.edge), Pt.size());
        }
        // Give up: "If s is beyond, it gives up, if this is allowed and satisfies the manifold
        // rule, all d-simplices of GD(s) at s that are in O" (main.tex, sec:offset), after the cuts
        // above; Definition (purity): a give-up "removes from T k-simplices of GD(s) that contain s
        // and are not in I". Made in full or not at all; the writes are exactly the tested state
        // (lk_after_giveup()): the tets, and the simplices of O on them that no tet of O contains
        // after it, leave O.
        if (!within(s)) {
            std::vector<size_t> gv;
            for (const size_t tid : tids_at(s))
                if (inO_t(tid) && m_tet_attribute[tid].label != 1 && ds_t(tid)) gv.push_back(tid);
            LkRes gr;
            if (!gv.empty()) {
                gr = lk_decide(s, gv, false, self);
                if (mode != TAKE_DRY) lk_note(1, s, gr, gv.size());
            }
            if (nf_star)
                nf_why[s] = fmt::format(
                    "giveup rule {} edge {} of {}",
                    gv.empty() ? -1 : gr.why,
                    int(gr.edge),
                    gv.size());
            if (gv.empty() || gr.why != 0) {
                ++st.n_nothing;
                return mode != TAKE_DRY;
            }
            if (mode == TAKE_DRY) return true;
            ++nf_gtried;
            if (nf_give && nf_live) { // DIAG_NO_FOLD_CLAIM=2 (the comment at nf_give)
                std::vector<E2> es;
                for (const size_t t : tids_at(s))
                    for (const E2& e : edges_of_tet(sorted_tet(t))) es.push_back(e);
                std::sort(es.begin(), es.end());
                es.erase(std::unique(es.begin(), es.end()), es.end());
                const std::set<E2> now = nf_folds(es);
                std::vector<std::pair<size_t, decltype(m_tet_attribute[0].label)>> saved;
                for (const auto& [tid, l] : gr.after.t) {
                    saved.push_back({tid, m_tet_attribute[tid].label});
                    m_tet_attribute[tid].label = l;
                }
                const std::set<E2> after = nf_folds(es);
                for (const auto& [tid, l] : saved) m_tet_attribute[tid].label = l;
                if (!std::includes(now.begin(), now.end(), after.begin(), after.end())) {
                    ++nf_grefused;
                    return true;
                }
            }
            for (const auto& [tid, l] : gr.after.t) {
                m_tet_attribute[tid].label = l;
                if (l == 0) tband.erase(sorted_tet(tid));
            }
            for (const auto& [f, l] : gr.after.f) {
                m_face_extra[fid_of(f)].label = l;
                if (l == 0) fband.erase(f);
            }
            for (const auto& [e, l] : gr.after.e) {
                m_edge_attribute[eid_of(e[0], e[1])].label = l;
                if (l == 0) eband.erase(e);
            }
            for (const auto& [v, l] : gr.after.v) {
                m_vertex_extra[v].label = l;
                if (l == 0) set_vband(v, -1);
            }
            ++st.releases;
            claimed_vs = link(s);
            claimed_vs.push_back(s);
            return true;
        }
        for (const auto& t : C) {
            if (!in_D(t)) ++st.outside_D;
        }
        if (C.empty()) {
            ++st.n_nothing;
            return mode != TAKE_DRY;
        }
        if (mode == TAKE_DRY) return true;
        // DIAG_NO_FOLD_CLAIM: the fold test on the claim (the comment at nf_on).
        ++nf_tried;
        if (nf_on && nf_live) {
            std::vector<E2> es;
            for (const size_t t : tids_at(s))
                for (const E2& e : edges_of_tet(sorted_tet(t))) es.push_back(e);
            std::sort(es.begin(), es.end());
            es.erase(std::unique(es.begin(), es.end()), es.end());
            const std::set<E2> now = nf_folds(es);
            std::vector<std::pair<size_t, decltype(m_tet_attribute[0].label)>> saved;
            for (const auto& t : C) {
                if (t.size() != 4) continue;
                const size_t tid = tid_of({{t[0], t[1], t[2], t[3]}});
                saved.push_back({tid, m_tet_attribute[tid].label});
                m_tet_attribute[tid].label = 2;
            }
            const std::set<E2> after = nf_folds(es);
            for (const auto& [tid, l] : saved) m_tet_attribute[tid].label = l;
            bool made = false;
            std::string made_at;
            for (const E2& e : after)
                if (!now.count(e)) {
                    made = true;
                    made_at += fmt::format(" {}-{}", e[0], e[1]);
                }
            if (made) {
                logger().info(
                    "\t[grow] NOFOLD refused at v{} ({:.4g}, {:.4g}, {:.4g}): new fold edges{}",
                    s,
                    m_vertex_attribute[s].m_posf[0],
                    m_vertex_attribute[s].m_posf[1],
                    m_vertex_attribute[s].m_posf[2],
                    made_at);
                if (nf_star) { // DIAG_NF_STAR=1, log only: the first refusal at s
                    std::set<size_t> vs, cl;
                    std::string o =
                        fmt::format("\t[grow] NFSTAR round {} s {} new{} |", od_round, s, made_at);
                    for (const auto& [tid, l] : saved) cl.insert(tid);
                    for (const size_t t : tids_at(s))
                        for (const size_t v : oriented_tet_vids(t)) vs.insert(v);
                    std::set<size_t> near;
                    for (const size_t v : vs)
                        for (const size_t t : tids_at(v)) near.insert(t);
                    for (const size_t t : near) {
                        const T4 q = oriented_tet_vids(t);
                        o += fmt::format(
                            " {} {} {} {} {} {},",
                            q[0],
                            q[1],
                            q[2],
                            q[3],
                            m_tet_attribute[t].label,
                            int(cl.count(t)));
                        for (const size_t v : q) vs.insert(v);
                    }
                    o += " |";
                    for (const size_t v : vs)
                        o += fmt::format(
                            " {} {:.12g} {:.12g} {:.12g} {},",
                            v,
                            P(v)[0],
                            P(v)[1],
                            P(v)[2],
                            int(vf(v).side));
                    logger().info("{}", o);
                }
                ++nf_refused;
                nf_last[s] = 1;
                ++nf_nref[s];
                return true;
            }
        }
        for (const auto& t : C) {
            if (t.size() == 1) {
                if (inO_v(t[0])) ++in_two_bands;
                m_vertex_extra[t[0]].label = 2;
                m_vertex_extra[t[0]].m_is_on_input = false; // label 1 iff on I (close_labels())
                set_vband(t[0], k);
            } else if (t.size() == 2) {
                if (inO_e(t[0], t[1])) ++in_two_bands;
                m_edge_attribute[eid_of(t[0], t[1])].label = 2;
                eband[{{t[0], t[1]}}] = k;
            } else if (t.size() == 3) {
                const F3 f{{t[0], t[1], t[2]}};
                if (inO_f(f)) ++in_two_bands;
                m_face_extra[fid_of(f)].label = 2;
                fband[f] = k;
            } else {
                const T4 q{{t[0], t[1], t[2], t[3]}};
                const size_t tid = tid_of(q);
                if (inO_t(tid)) ++in_two_bands;
                m_tet_attribute[tid].label = 2;
                tband[q] = k;
            }
        }
        ++st.n_claimed;
        st.simplices += C.size();
        for (const auto& t : C) claimed_vs.insert(claimed_vs.end(), t.begin(), t.end());
        return true;
    };
    // A front vertex: a vertex of O whose star holds a simplex in no band. As 2D's, read from the
    // tets at v alone (exact, 12-16 night): O is closed (a face of a simplex of O is in O; R3's
    // end checks it, "simplices of O or of I with a face outside it 0 (must be 0)"), and every
    // simplex of O has its band written with it (assign_bands(), and each R3 operation's hook for
    // the tets it makes), so when every tet at v is in O with a band, so is every face and edge
    // at v. MEASURED (macOS sample, n44 wall, round 1 R3b): the reading of every face and edge at
    // v was 8% of the pass, nearly all of it at vertices inside O. A vertex of O on dOmega is one
    // whatever its star, as the outside of the domain is forbidden (the comment at I0). The
    // engine's box planes tell dOmega: the domain is a box (require_box_boundary()).
    const auto on_front = [&](const size_t v) {
        if (band_v(v) < 0) return false;
        if (vertex_is_on_domain_boundary(v)) return true;
        for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
            if (band_t(tid) < 0) return true;
        }
        return false;
    };
    // R3 runs on the engine's passes under the engine's rules for the tracked features (the
    // envelopes, the curve tubes, the point ball), with the loop's own rules (O, the level set,
    // (C)) as the passes' hooks (Uday, step 4). Each rule says, where it runs, what measured it.
    //
    // Every tracked face is held to its labels' envelopes from the start of the loop
    // (m_t_ops_grow_hold_tracked: face_is_held(), surface_envelope_for_face()), the faces where
    // O's front lies on a tracked surface included, which would otherwise have no envelope and
    // which no operation's containment check would read. Why: without it R3b's collapses along a
    // curved input surface leave chords outside the surface's envelope there, and nothing refuses
    // them (r10_sphere_convex_a_in 145 faces from round 1's R3b on, worst point 5.0 eps off the
    // surface; r10_sphere_convex_d_in 90). MEASURED (s45 against s44, the loop without the hold,
    // the 8 cases): the faces outside their labels' envelopes 0 at every R3 start and after every
    // phase, in every round of every case, and R3a's containment check never throws; outputs
    // identical in 6, different in r10_sphere_convex_a_in (rounds 2, final worst AMIPS 35.48 ->
    // 35.56) and r10_sphere_convex_d_in (rounds 4, 73.13 -> 73.34); wall within 3%. Again with
    // the grow path's splits keeping m_is_on_input and the stored quality (u5 against s45):
    // identical but r2_sphere_convex_c (rounds 3, final worst AMIPS 60.16, both unchanged), whose
    // 30 app_leaves_input and 2 AMIPS refusals on the stale state are gone; the outside count 0 at
    // every R3 start, no throw.
    m_t_ops_grow_hold_tracked = true;
    if (nb != 1)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the growth loop takes one entry only");
    if (!envelope_for(-1))
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the growth loop needs the input's envelope");
    // settle_mark: the tested points of the exit test's max_tol clause, "the front vertices, and
    // optionally the midpoints of the front edges or the centroids of the front faces" (main.tex,
    // Implementation): "vertex", "edge" or "face". As 2D's.
    // The spec's default, "vertex_edge", is the offset loop's, so a growth config must set the key.
    const std::string& mark = m_offset_params.settle_mark;
    const int settle_level = mark == "vertex" ? 0 : mark == "edge" ? 1 : mark == "face" ? 2 : -1;
    if (settle_level < 0)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: settle_mark is \"vertex\", \"edge\" or \"face\" in the "
            "growth loop, not \"{}\"; a growth config must set it (the default, "
            "\"vertex_edge\", is the offset loop's)",
            mark);
    // s of an edge: the mean of its ends' sizing scalars, as the engine's gates read it.
    const auto sizing = [&](const size_t a, const size_t b) {
        return 0.5 *
               (m_vertex_attribute[a].m_sizing_scalar + m_vertex_attribute[b].m_sizing_scalar);
    };
    const double fdelta = deltas[0]; // the one entry's
    const double fvtol = vtols[0]; // the vertex tolerance (tau)
    // CANDU_REMESH_1253=1 (diagnostic; unset: today's remeshing, bit for bit; Uday 12-26, "but
    // let's not mirror code please"): the remeshing between Growth phases is PR 1253's (commit
    // 4ce4603ec9, TOpsGrow3d.cpp, remesh_r3()): R3a split, R3b collapse, the quality step on the
    // tets above stop_energy, R3c edge and face swaps with surface flips, R3d smoothing (a
    // within-tol front vertex slides on the level set), the orientation check; every operation
    // under 1253's (C) after-check. The rules are written once for 2D and 3D (TOpsGrowR1253.hpp,
    // grow_r1253::); this file calls them, and keeps what is 3D's alone (the face swaps and surface
    // flips, the order of O's faces and edges, the tets' quality step swaps). Its tol is tau (1253:
    // tols[k] = sphere_trace_tol(delta)); here tols[k] is max_tol, so the switch reads fvtol. Not
    // brought (they read 1253's exit check, which this file does not run): its contact slide (role
    // 3) and its after-R3 splits with the sizing halved. Not brought either: the scratch logs of
    // its quality step and R3d, and check_in (1253's speed-up of the (C) reading in R3d, the same
    // answers by its own comment). The Growth phase, the exit test and where the remeshing runs are
    // today's.
    const bool r1253 = grow_r1253::switch_on();
    const double ftol = fvtol; // CANDU_REMESH_1253: 1253's tol, tau
    size_t q_C = 0; // CANDU_REMESH_1253: the quality step's splits refused by (C), summed
    size_t smooth_contact_n = 0; // CANDU_REMESH_1253, log: R3d's front vertices off the level set
    size_t smooth_contact_band_n = 0; // CANDU_REMESH_1253, log: of their tries, refused by G'
    size_t collapse_contact_n = 0; // CANDU_REMESH_1253, log: R3b's faces off the level set passed
    // The domain wall: the faces with one tet (untracked in the engine, as 2D's wall edges; the
    // envelope check, below). R3's substructure for O and for I ("the substructure of I, defined
    // as that of O with I in place of O", main.tex, Implementation): the faces of the complex in at
    // most one of its tets (its boundary, the wall included, and its two-dimensional part) and its
    // edges in none of its faces (its one-dimensional part); 2D's sub_edge() (the edges in at most
    // one triangle) one dimension up. of_i: I, the label 1, else O, any label.
    const auto wall_f = [&](const F3& f) { return tids_at_face(f).size() == 1; };
    const auto in_c = [](const bool of_i, const int label) {
        return of_i ? label == 1 : label != 0;
    };
    const auto sub_face = [&](const bool of_i, const F3& f) {
        if (!in_c(of_i, m_face_extra[fid_of(f)].label)) return false;
        size_t n = 0;
        for (const size_t t : tids_at_face(f)) n += in_c(of_i, m_tet_attribute[t].label);
        return n <= 1;
    };
    const auto sub_edge1 = [&](const bool of_i, const size_t a, const size_t b) {
        if (!in_c(of_i, m_edge_attribute[eid_of(a, b)].label)) return false;
        for (const F3& f : faces_at_edge(a, b)) {
            if (in_c(of_i, m_face_extra[fid_of(f)].label)) return false;
        }
        return true;
    };
    // The substructure orders (TetMesh's: 0 off it, 1 on a surface, 2 on a curve, 3 a point) the
    // engine's link condition reads (m_t_ops_grow_sub), for O, and for I the same way (of_i): an
    // edge is of order 2 on O's one-dimensional part, else by how many faces of O's substructure it
    // is in (0: 0, 2: 1, else 2, TetMesh::get_order_of_edge()); a vertex of order 3 on no edge of O
    // (O's zero-dimensional part), else the engine's order from O's substructure faces
    // (TetMesh::compute_vertex_order(), through the hook), raised by the edges of the
    // one-dimensional part at it as the engine raises it by its feature edges (two: at least 2; one
    // or three and more: 3; TetOptimizerMesh::substructure_order_of_vertex()).
    using SubFn = std::function<size_t(int, const std::array<size_t, 3>&)>;
    const auto sub_order_e = [&](const bool of_i, const size_t a, const size_t b) -> size_t {
        if (sub_edge1(of_i, a, b)) return 2;
        size_t n = 0;
        for (const F3& f : faces_at_edge(a, b)) n += sub_face(of_i, f);
        return n == 0 ? 0 : n == 2 ? 1 : 2;
    };
    const auto sub_order_v = [&](const bool of_i, const size_t v) -> size_t {
        if (!in_c(of_i, m_vertex_extra[v].label)) return 0;
        bool on_edge = false;
        size_t n1 = 0;
        for (const size_t u : link(v)) {
            if (!in_c(of_i, m_edge_attribute[eid_of(v, u)].label)) continue;
            on_edge = true;
            n1 += sub_edge1(of_i, v, u);
        }
        if (!on_edge) return 3;
        size_t o = compute_vertex_order(v);
        if (n1 == 2) o = std::max<size_t>(o, 2);
        if (n1 == 1 || n1 >= 3) o = 3;
        return o;
    };
    const auto sub_order = [&](const bool of_i, const int dim, const std::array<size_t, 3>& x) {
        if (dim == 2) return sub_face(of_i, x) ? size_t(1) : size_t(0);
        return dim == 1 ? sub_order_e(of_i, x[0], x[1]) : sub_order_v(of_i, x[0]);
    };
    const SubFn o_sub = [&](const int dim, const std::array<size_t, 3>& x) {
        return sub_order(false, dim, x);
    };
    const SubFn i_sub = [&](const int dim, const std::array<size_t, 3>& x) {
        return sub_order(true, dim, x);
    };
    // The engine's substructure link condition (TetMesh::substructure_link_condition(), after
    // Vivodtzev et al.) on edge (a, b) with the substructure sub. Each answer of sub, and of
    // whether a vertex lies on a face of it (m_t_ops_grow_sub_on), is kept in kept while the mesh
    // does not change: over R3b's tries, emptied whenever a try reaches the engine's collapse
    // (applied or rolled back; the guards before it only read), as the old loop caches its orders
    // there (m_t_ops_order_cache). The condition asks the order of a link vertex once per
    // substructure face at the edge's ends; O's vertex order (TetMesh::compute_vertex_order())
    // asks whether a vertex is on the substructure of each of its neighbours and of the two other
    // vertices of each face at it, and each such answer walks every face at that vertex. MEASURED
    // (runs3d_grow_12-14, plain_point with remeshing, the same end meshes byte for byte): R3b
    // with no answer kept 207 s (s4), kept per condition call 108 s (s4b), per try 36 s (s4e),
    // over the tries until a collapse runs 10.6 s (s4g).
    struct SubKept
    {
        std::map<std::pair<int, std::array<size_t, 3>>, size_t> sub;
        std::map<size_t, bool> on;
    };
    const auto sub_install = [&](const SubFn& sub, SubKept& kept) {
        m_t_ops_grow_sub = [&sub, &kept](const int dim, const std::array<size_t, 3>& x) {
            std::array<size_t, 3> k = x; // the simplex's dim + 1 vertices, sorted
            std::sort(k.begin(), k.begin() + (dim + 1));
            const auto it = kept.sub.find({dim, k});
            if (it != kept.sub.end()) return it->second;
            const size_t r = sub(dim, k);
            kept.sub.emplace(std::make_pair(dim, k), r);
            return r;
        };
        m_t_ops_grow_sub_on = [&](const size_t v) {
            const auto it = kept.on.find(v);
            if (it != kept.on.end()) return it->second;
            bool r = false;
            for (const F3& f : faces_at(v)) {
                if (m_t_ops_grow_sub(2, f) != 0) {
                    r = true;
                    break;
                }
            }
            kept.on.emplace(v, r);
            return r;
        };
    };
    struct Kept2 // O's answers and I's (R3b's tries)
    {
        SubKept o, i;
    };
    // Exact (12-16 night): R3b keeps the answers through its pass
    // (nothing but its collapses changes the mesh there), and a collapse a -> b drops only those
    // it can change. Each answer reads the closed star of its simplex alone: a vertex's order and
    // whether it is on a face of the substructure read the faces, edges and tets at it; an edge's
    // order the faces at it and the tets at those; a face's the tets at it (O's labels). The
    // collapse changes the stars of the vertices, edges and faces of the tets it removes, and of
    // the edges and faces with b of the tets it makes (the removed ones with a renamed b, some
    // there before it). A refused collapse rolls the mesh back to what the kept answers read
    // (their keys are sorted vertex ids, not tet ids), so it drops none.
    // MEASURED (macOS sample, n44 wall, round 1 R3b): the link conditions 19% of the pass, most
    // of it reading again, after each collapse, answers far from it. It also keeps O's vertex
    // order (sub_order_v(): St(v) alone; MEASURED, n42 wall, round 1 R3b: compute_vertex_order()
    // 16% of the pass, inside O's link condition).
    const auto kept_drop =
        [&](Kept2& k, const std::vector<T4>& removed, const size_t a, const size_t b) {
            std::vector<size_t> vs;
            std::vector<E2> es;
            std::vector<F3> fs;
            const auto put = [&](const T4& t) {
                for (const E2& e : edges_of_tet(t)) es.push_back(e);
                for (const F3& f : faces_of(t)) fs.push_back(f);
            };
            for (const T4& t : removed) {
                vs.insert(vs.end(), t.begin(), t.end());
                put(t);
                if (std::find(t.begin(), t.end(), b) != t.end()) continue;
                T4 m = t;
                for (size_t& x : m) {
                    if (x == a) x = b;
                }
                put(tkey(m));
            }
            const size_t none = size_t(-1);
            for (SubKept* s : {&k.o, &k.i}) {
                for (const size_t v : vs) {
                    s->on.erase(v);
                    s->sub.erase({0, {{v, none, none}}});
                }
                for (const E2& e : es) s->sub.erase({1, {{e[0], e[1], none}}});
                for (const F3& f : fs) s->sub.erase({2, f});
            }
        };
    const auto sub_clear = [&]() {
        m_t_ops_grow_sub = nullptr;
        m_t_ops_grow_sub_on = nullptr;
    };
    const auto link_ok_with = [&](const size_t a, const size_t b, const SubFn& sub, SubKept& kept) {
        sub_install(sub, kept);
        const bool ok = substructure_link_condition(tuple_from_edge({{a, b}}));
        sub_clear();
        return ok;
    };
    // CANDU_REMESH_1253: PR 1253's helpers its rules read (its TOpsGrow3d.cpp, copied): f on the
    // level set; the least and the greatest f on a triangle (min_triangle_distance() on the
    // input's envelope, the band integral's max_distance()); the exact plane and line tests; O's
    // substructure orders (o_order_e(), o_order_v(), o_sub_1253, 1253's o_sub); the front by the
    // labels (front_lbl()); a simplex off O at w after a collapse (off_o_after()); the tet with
    // sorted vertices t, if still there (alive_tet()).
    const auto on_level_set = [&](const size_t v) {
        return grow_r1253::on_level_set(dist(v), fdelta, ftol);
    };
    const auto tri_lo = [&](const Vector3d& p, const Vector3d& q, const Vector3d& r) {
        return min_triangle_distance(*envelope_for(-1), m_input_complex_pad, p, q, r);
    };
    const auto tri_hi = [&](const Vector3d& p, const Vector3d& q, const Vector3d& r) {
        return bx->max_distance({{p, q, r}});
    };
    const auto in_band = [&](const Vector3d& p, const Vector3d& q, const Vector3d& r) {
        return grow_r1253::in_band(
            [&] { return tri_lo(p, q, r); },
            [&] { return tri_hi(p, q, r); },
            fdelta,
            ftol);
    };
    const auto coplanar = [&](const F3& f, const size_t x) {
        return is_inverted(T4{{f[0], f[1], f[2], x}}) && is_inverted(T4{{f[1], f[0], f[2], x}});
    };
    const auto collinear = [&](const size_t c, const size_t a, const size_t b) {
        const Vector3r pc = m_vertex_attribute[c].pos();
        const Vector3r u = m_vertex_attribute[a].pos() - pc, w = m_vertex_attribute[b].pos() - pc;
        return (u[1] * w[2] - u[2] * w[1]).get_sign() == 0 &&
               (u[2] * w[0] - u[0] * w[2]).get_sign() == 0 &&
               (u[0] * w[1] - u[1] * w[0]).get_sign() == 0;
    };
    const auto o_tets_at = [&](const F3& f) {
        size_t n = 0;
        for (const size_t t : tids_at_face(f)) n += inO_t(t);
        return n;
    };
    const auto o_face = [&](const F3& f) { return inO_f(f) && o_tets_at(f) <= 1; };
    const auto o_edge1 = [&](const size_t a, const size_t b) {
        if (!inO_e(a, b)) return false;
        for (const F3& f : faces_at_edge(a, b)) {
            if (inO_f(f)) return false;
        }
        return true;
    };
    const auto o_order_e = [&](const size_t a, const size_t b) -> size_t {
        if (o_edge1(a, b)) return 2;
        size_t n = 0;
        for (const F3& f : faces_at_edge(a, b)) n += o_face(f);
        return n == 0 ? 0 : n == 2 ? 1 : 2;
    };
    const auto o_order_v = [&](const size_t v) -> size_t {
        if (!inO_v(v)) return 0;
        bool on_edge = false;
        size_t n1 = 0;
        for (const size_t u : link(v)) {
            if (!inO_e(v, u)) continue;
            on_edge = true;
            n1 += o_edge1(v, u);
        }
        if (!on_edge) return 3;
        size_t o = compute_vertex_order(v);
        if (n1 == 2) o = std::max<size_t>(o, 2);
        if (n1 == 1 || n1 >= 3) o = 3;
        return o;
    };
    const SubFn o_sub_1253 = [&](const int dim, const std::array<size_t, 3>& x) -> size_t {
        if (dim == 2) return o_face({{x[0], x[1], x[2]}}) ? 1 : 0;
        return dim == 1 ? o_order_e(x[0], x[1]) : o_order_v(x[0]);
    };
    const auto front_lbl = [&](const size_t v) {
        if (!inO_v(v)) return false;
        for (const size_t t : tids_at(v)) {
            if (!inO_t(t)) return true;
        }
        for (const F3& f : faces_at(v)) {
            if (!inO_f(f)) return true;
        }
        for (const size_t u : link(v)) {
            if (!inO_e(v, u)) return true;
        }
        return false;
    };
    const auto off_o_after = [&](const size_t a, const size_t b, const size_t w) {
        const auto rn = [&](const size_t x) { return x == a ? b : x; };
        const auto both = [&](const auto& vs) {
            return std::find(vs.begin(), vs.end(), a) != vs.end() &&
                   std::find(vs.begin(), vs.end(), b) != vs.end();
        };
        std::set<size_t> ts;
        for (const size_t t : tids_at(w)) ts.insert(t);
        if (w == b) {
            for (const size_t t : tids_at(a)) ts.insert(t);
        }
        for (const size_t t : ts) {
            if (!both(oriented_tet_vids(t)) && !inO_t(t)) return true;
        }
        std::vector<F3> fs = faces_at(w);
        if (w == b) {
            const std::vector<F3> fa = faces_at(a);
            fs.insert(fs.end(), fa.begin(), fa.end());
        }
        std::map<F3, bool> f_in;
        for (const F3& f : fs) {
            if (both(f)) continue;
            bool& in = f_in[fkey({{rn(f[0]), rn(f[1]), rn(f[2])}})];
            in = in || inO_f(f);
        }
        for (const auto& [g, in] : f_in) {
            if (!in) return true;
        }
        std::map<size_t, bool> e_in; // by the other end, after the collapse
        for (const size_t u : link(w)) {
            if (w == b && u == a) continue;
            bool& in = e_in[rn(u)];
            in = in || inO_e(w, u);
        }
        if (w == b) {
            for (const size_t u : link(a)) {
                if (u == b) continue;
                bool& in = e_in[u];
                in = in || inO_e(a, u);
            }
        }
        for (const auto& [u, in] : e_in) {
            if (!in) return true;
        }
        return false;
    };
    const auto alive_tet = [&](const T4& t) -> std::optional<size_t> {
        for (const size_t x : tids_at_edge(t[0], t[1])) {
            if (sorted_tet(x) == t) return x;
        }
        return std::nullopt;
    };
    // CANDU_REMESH_1253: PR 1253's failing front vertices of its exit check, with their targets,
    // which this file's exit test does not make: empty here.
    std::map<size_t, Vector3d> contact_to;
    // Whether vertex w (b, or a vertex of Lk(a, b)) has a simplex off O in its star after the
    // collapse a -> b, read from the labels before it: the simplices at w (and, for w = b, at a)
    // that do not hold both a and b, with a renamed b; two that meet in one simplex (a face or an
    // edge) are merged, in O if either was (closed_label(), as the collapse's hooks write it). As
    // 2D's b_front_after and front_after_c(), with tets and merged faces.
    struct RemeshStats
    {
        size_t splits = 0, collapses = 0, short_left = 0, swaps = 0, face_swaps = 0;
        // R3b's refusals by the loop's own rules, over its pass (the collapse hooks count them):
        // O (a vertex of O on no edge of O; a vertex of O's substructure off it, of order 3 in it,
        // or where it is not kept (not straight, or a face neither kept in its plane nor of O's
        // boundary); a new front face off the tolerance band
        // (EXPERIMENTAL_t_ops_grow_collapse_front_band); the link condition of O), the same rules
        // read for I (c_i), the level set (b newly on the front off the level set; Rule V), a new
        // tet flat. The engine counts its own (m_collapse_reject).
        size_t c_o_alone = 0, c_off_o = 0, c_o_branch = 0, c_o_bend = 0, c_band = 0, c_o_link = 0,
               c_i = 0, c_join = 0, c_flat = 0;
        // The rule on the front (m_t_ops_grow_collapse_vertex), per try, as 2D's: collapses
        // removing a front vertex along an edge of no front face at it (c_front), refused by (a),
        // by (b), admitted by both; smoothing moves of a front vertex refused by the rule on f, by
        // (a), by (b) (R3d).
        size_t c_front = 0, c_env_a = 0, c_env_b = 0, c_env_ok = 0, d_env_f = 0, d_env_a = 0,
               d_env_b = 0;
        // R3c's and the quality step's swap refusals by the swap hook: the removed edge, off a
        // tracked surface, of stored order other than 0 or on the box, or on one, between two
        // tracked triangles of unlike tags; in O's substructure (every front face is); in I's
        // (s_i). The quality step's swaps also count the engine's refusals (its rules, its AMIPS
        // rule, an inverted tet, the new simplex already there).
        size_t s_tracked = 0, s_o = 0, s_i = 0;
        size_t c_after = 0; // front vertices where the pre-condition fails after R3
        // Tracked curve edges and tracked surface faces, the wall left out, after R3: all of
        // them, and those the held collapse does not test (a curve edge with no engine tags, so
        // no tube; a surface face without the stored tracking or an envelope), per feature.
        size_t env_edges = 0, env_faces = 0;
        std::map<int, size_t> env_untested;
        // The worst AMIPS of the mesh (get_quality()) where R3 starts and after R3a, R3b and R3c
        // (after R3d: remesh_state()), and the time of each of the three.
        double q_start = 0, q_a = 0, q_b = 0, q_c = 0, t_a = 0, t_b = 0, t_c = 0;
        // R3d, the smoothing pass, as 2D's: vertices moved, of them on the front, on a tracked
        // curve or surface, tracked points; frozen (the vertices on dOmega); refused by the side
        // rule; the engine's counts; front vertices off the level set by more than tol before and
        // after.
        size_t d_moved = 0, d_moved_front = 0, d_moved_feature = 0, d_moved_point = 0, d_wall = 0,
               d_side = 0, d_accepted = 0, d_pre_inverted = 0, d_envelope = 0, d_inverted = 0,
               d_quality = 0, d_off_before = 0, d_off_after = 0;
        double t_smooth = 0;
        // The vertices R3d's rounding sweep rounded, and the un-rounded left after it; anchored
        // tracked points R3d gave a move.
        size_t d_rounded = 0, ur_left = 0, d_ball = 0;
        // CANDU_REMESH_1253: PR 1253's counters (its RemeshStats): Rule V; the quality step's
        // engine refusals; (C) refusals of R3b, R3c, R3a and R3d; (C) state disagreeing with a
        // fresh reading after R3; R3d frozen tracked points and front vertices on a curve or a
        // surface; slide positions refused by G', the sliding vertices it left, and those of
        // them with a front face outside the band where the pass started.
        size_t c_rule_v = 0, c_engine = 0, s_engine = 0, c_C = 0, s_C = 0, a_C = 0, c_stale = 0,
               d_point = 0, d_front_feature = 0, d_C = 0, d_band = 0, d_band_v = 0, d_band_pre = 0,
               d_band_v_pre = 0;
    };
    // The engine's after-check of every R3 operation (m_t_ops_grow_check, from invariants(),
    // which rolls a refusal back): the band maps of the tets the operation made, and the rule "No
    // remeshing operation leaves a d-simplex of O that is not in I and that its tags forbid or
    // that has a face its tags forbid" (main.tex, Implementation). The pre-condition at the front
    // vertices is not read (A18). As 2D's.
    // The feature memo (feature_t() and the others, above) holds only while nothing but splits
    // changes the mesh. A collapse or a swap changes the closed stars of the simplices of the tets
    // it removes and of the tets it makes, and nothing else: their entries go (memo_forget())
    // before (C) is read on the new mesh, and again after a refusal, whose rollback brings the old
    // closed stars back (and may give a refused split's vertex id to a later one).
    // The hooks' state (the collapse hooks and the swap hook, below), for the operation under
    // way: the counts and kept answers of the running pass or try (null elsewhere: try_collapse()
    // and try_swap() set them around their engine call, R3b's and R3c's engine passes around the
    // pass); hook_refused / swap_hook_refused: a hook refused it (counted there, not as the
    // engine's); the collapse the vertex hook let through (hook_a onto hook_b, hook_pending),
    // whose kept answers the (C) check's accept path drops; flip_pending, a surface flip the hook
    // let through, counted (n_flips) in the accept path.
    RemeshStats* hook_rs = nullptr;
    Kept2* hook_kept = nullptr;
    bool hook_refused = false, hook_pending = false;
    size_t hook_a = 0, hook_b = 0;
    RemeshStats* swap_hook_rs = nullptr;
    bool flip_pending = false;
    size_t n_flips = 0;
    std::vector<T4> r3_removed, r3_made; // the running operation's tets, sorted vertices
    // The collapse's new tets (hook_a onto hook_b): the images of the tets of St(a) without b.
    // The engine hands the (C) check every tet of St(b), and those of St(b) the collapse did not
    // make keep their closed stars, so their entries stay (memo_forget(r3_new), the (C) check).
    std::vector<T4> r3_images;
    // CANDU_REMESH_1253: PR 1253's (C) state of each vertex as R3 has left it (brk_c), the
    // refusal count of the running operation's kind, and a swap the hook refused.
    std::vector<char> brk_c;
    size_t* r3_c_refused = nullptr;
    bool swap_hook_refused = false;
    const auto memo_forget = [&](const std::vector<T4>& ts) {
        for (const T4& t : ts) {
            memo_t.erase(t);
            for (const F3& f : faces_of(t)) memo_f.erase(f);
            for (const E2& e : edges_of_tet(t)) memo_e.erase(e);
            for (const size_t v : t) memo_v.erase(v);
        }
    };
    // The comment at u_unr. un_t: per tet of a gap, whether it touches two components (cleared when
    // the mesh or O changes); un_c: the component of O of a vertex, found once, as no operation
    // joins or splits them.
    std::unordered_map<size_t, char> un_t;
    std::unordered_map<size_t, size_t> un_c;
    const auto un_open = [&](const size_t t) {
        if (inO_t(t)) return false;
        for (const size_t v : oriented_tet_vids(t))
            if (vf(v).side == grow_exact::Side::Beyond) return false;
        return true;
    };
    const auto un_comp = [&](const size_t v0) {
        if (const auto it = un_c.find(v0); it != un_c.end()) return it->second;
        std::vector<size_t> q{v0};
        std::unordered_set<size_t> seen{v0};
        size_t c = v0;
        for (size_t i = 0; i < q.size(); ++i) {
            if (const auto it = un_c.find(q[i]); it != un_c.end()) {
                c = it->second;
                break;
            }
            for (const size_t w : get_one_ring_vids_for_vertex(q[i]))
                if (!seen.count(w) && inO_e(q[i], w)) seen.insert(w), q.push_back(w);
        }
        for (const size_t v : q) un_c.emplace(v, c);
        return c;
    };
    const auto unreachable = [&](const size_t v) {
        if (!u_unr) return false;
        bool any = false;
        for (const size_t t0 : get_one_ring_tids_for_vertex(v)) {
            if (!un_open(t0)) continue;
            if (!un_t.count(t0)) {
                std::vector<size_t> q{t0};
                std::set<size_t> T{t0}, nv, comps;
                std::set<E2> ne;
                const auto add = [&](const std::vector<size_t>& ts) {
                    for (const size_t t : ts)
                        if (!T.count(t) && un_open(t)) T.insert(t), q.push_back(t);
                };
                for (size_t i = 0; i < q.size(); ++i) { // joined through a simplex that is not in O
                    const T4 x = sorted_tet(q[i]);
                    for (const size_t w : x)
                        if (inO_v(w))
                            comps.insert(un_comp(w));
                        else if (nv.insert(w).second)
                            add(tids_at(w));
                    for (const E2& e : edges_of_tet(x))
                        if (!inO_e(e[0], e[1]) && ne.insert(e).second)
                            add(tids_at_edge(e[0], e[1]));
                    for (const F3& f : faces_of(x))
                        if (!inO_f(f)) add(tids_at_face(f));
                }
                for (const size_t t : T) un_t[t] = comps.size() > 1;
            }
            any = any || un_t[t0] != 0;
        }
        if (!any) return false;
        // An edge of those cells with a point beyond the level set: the mesh is too coarse there to
        // show it. Why: prism in, v510 at 0.96 delta, counted as unreachable without this line; the
        // finer mesh of round 3 gets it to the level set.
        for (const size_t t : get_one_ring_tids_for_vertex(v))
            if (un_open(t))
                for (const E2& e : edges_of_tet(sorted_tet(t)))
                    if (grow_exact::edge_reaches(I0, vf(e[0]).p, vf(e[1]).p, cp.delta + cp.tau))
                        return false;
        return true;
    };
    const auto breaks_c = [&](const size_t v) {
        TakeStats none;
        std::vector<size_t> none_vs;
        return on_front(v) && take(v, none, TAKE_CHECK, none_vs);
    };
    // R3 has no claim test (Uday 12-17): an R3 operation may leave a front vertex that would
    // claim or cut, and the next round's growth takes it. The test (an operation refused if a
    // vertex of its new tets newly would claim or cut; the quality step's operations refused for
    // a new metric cut only) existed only to make a round's growth quiet, which the exit no
    // longer asks (see the exit check). MEASURED (side by side, the exit without quiet growth,
    // with the test and without): SUBSET9 9 of 9 converge, rounds 22 -> 23, wall 105 -> 100 s,
    // worst AMIPS 88.6 -> 88.6; the most growth after an R3, two_segments' first R1 pass claims
    // 388, 161, 68 in rounds 2-4 (with the test 7, 0), decaying, no cycle.
    std::array<size_t, 4> r3_forb_refused{}; // the forbidden-face refusals, by fd_phase, per round
    const auto ks_cls = [&](const size_t v) { // the take's cls(): -1 inside, 0 on, 1 outside
        const double g = f_band(0, v) - deltas[0];
        return g < -vtols[0] ? -1 : (g > vtols[0] ? 1 : 0);
    };
    // Task K-3 (12-20), log only: the in-scope (sc_e())
    // inside-outside edges after Growth and after R3d, and after R3d those not there after
    // Growth (by vertex ids): the edges the next Growth phase's R1 cuts. About 0.1 s a call.
    std::set<E2> r1io_growth;
    const auto r1_io_count = [&](const bool after_growth) -> size_t {
        if (!rlog) return 0;
        std::set<E2> io;
        for (const E2& e : all_edges())
            if (ks_cls(e[0]) * ks_cls(e[1]) < 0 && sc_e(0, e[0], e[1])) io.insert(e);
        size_t fresh = 0;
        for (const E2& e : io) fresh += r1io_growth.count(e) == 0;
        if (after_growth) {
            logger().info(
                "\t[grow] round {} in-scope inside-outside edges after growth: {}",
                round,
                io.size());
            r1io_growth = io;
        } else
            logger().info(
                "\t[grow] round {} in-scope inside-outside edges after R3: {}, new since growth {}",
                round,
                io.size(),
                fresh);
        return io.size();
    };
    const auto front_face = [&](const F3& f) {
        size_t n = 0;
        for (const size_t t : tids_at_face(f)) n += m_tet_attribute[t].label != 0;
        return n == 1;
    };
    // CANDU_NF_REMESH=1 (unset = no change; Uday 12-26): a collapse, a swap or a move of the
    // remeshing after which the front has a fold (nf_folds(), as Growth's test) that was not there
    // before is refused. nfr_now: the fold edges now. A collapse a -> b carries a fold at (a, x) to
    // (b, x); a split carries the fold of the edge it halves, so splits are not tested. Why:
    // clipped screw out, the front has no fold when the remeshing of round 1 starts and 9 to 13
    // when it ends.
    const bool nfr_on = u_env("CANDU_NF_REMESH", 0) == 1;
    std::set<E2> nfr_now;
    size_t nfr_split = 0;
    size_t nfr_refused = 0, nfr_start = 0;
    const auto nfr_edges = [&](const std::vector<T4>& ts) { // the edges of the front faces of ts
        std::vector<E2> es;
        for (const T4& t4 : ts)
            for (const F3& f : faces_of(t4))
                if (inO_f(f) && front_face(f))
                    for (const E2& e : edges_of_face(f)) es.push_back(e);
        std::sort(es.begin(), es.end());
        es.erase(std::unique(es.begin(), es.end()), es.end());
        return es;
    };
    const auto r3_begin = [&]() {
        assign_bands();
        if (nfr_on) {
            std::vector<T4> all;
            for (const Tuple& t : get_tets()) all.push_back(sorted_tet(t.tid(*this)));
            nfr_now = nf_folds(nfr_edges(all));
            nfr_refused = 0, nfr_split = 0, nfr_start = nfr_now.size();
        }
        if (r1253) { // CANDU_REMESH_1253: PR 1253's r3_begin()
            brk_c.assign(vert_capacity(), 0);
            for (const Tuple& t : get_vertices()) {
                const size_t v = t.vid(*this);
                brk_c[v] = breaks_c(v) ? 1 : 0;
            }
        }
        m_t_ops_grow_check = [&](const std::vector<Tuple>& tets) {
            r3_made.clear();
            for (const Tuple& t : tets) r3_made.push_back(sorted_tet(t.tid(*this)));
            // Exact: R3d's moves (fd_phase 3) change positions only, and a feature reads the tags
            // and simplices of a closed star, never a position, so a move leaves every entry
            // true, its rollback too. Why: MEASURED (macOS sample, r10_sphere_convex_d, the run
            // sampled): tracked_feature_v() 6.2% of the run inside R3d, the entries each move
            // dropped read again. With the rule, side by side (step 7 off): R3d 38.7 -> 24.1 s
            // there, 30.4 -> 23.4 s summed over SUBSET9, every out.msh md5-identical. 2D's memo
            // keeps its entries through R3d's moves the same way (r3_moves, TOpsGrow2d.cpp).
            const bool forget = fd_phase != 3;
            // Exact: a collapse changes the closed stars of the faces of the tets it removes
            // (r3_removed) and of the tets it makes (r3_images) alone; the other tets the engine
            // hands here, St(b)'s, keep theirs, and a feature reads only its simplex's closed star
            // (tracked_feature_*()), so their entries stay. Other operations hand only the tets
            // they make. Why: MEASURED (log only, par_2026-12-18 runs/L3b: wall, two_segments,
            // r2_sphere_convex_c, checkpoint 10): 55-57% of the memo's misses in the collapse
            // checks were entries of closed stars the collapse did not change, and none of the
            // 6.6M entries so kept would have read differently. Side by side (checkpoint 11
            // candidate): SUBSET9 and the 2D 65 md5-identical; CPU time wall 47.1 -> 44.8 s,
            // two_segments 28.1 -> 27.4 s, r2_sphere_convex_c 3.8% less.
            const std::vector<T4>& r3_new = hook_pending ? r3_images : r3_made;
            if (forget) {
                memo_forget(r3_removed);
                memo_forget(r3_new);
            }
            for (const T4& t4 : r3_made) {
                if (inO_t(tid_of(t4))) tband[t4] = 0;
                for (const F3& f : faces_of(t4)) {
                    if (inO_f(f)) fband[f] = 0;
                }
                for (const E2& e : edges_of_tet(t4)) {
                    if (inO_e(e[0], e[1])) eband[e] = 0;
                }
                for (const size_t v : t4) {
                    if (inO_v(v)) set_vband(v, 0);
                }
            }
            // Uday 12-17: R3 keeps the take's rule (claimed_forbidden() says it): an operation that
            // leaves a claimed tet with a face its band forbids is refused. Why: MEASURED (log
            // only, r2_sphere_convex_c and r10_sphere_convex_c, checkpoint 8 settings) R3b's
            // collapses made 560 and 586 such tets in round 1 and R3c's swaps 35 each; R1, R2,
            // R3a, the quality step and R3d made none; 143 and 154 were left after round 1's R3.
            for (const T4& t4 : r3_made) {
                if (!claimed_forbidden(tid_of(t4))) continue;
                ++r3_forb_refused[size_t(fd_phase)];
                if (forget) {
                    memo_forget(r3_removed);
                    memo_forget(r3_new);
                }
                return false;
            }
            if (r1253) { // CANDU_REMESH_1253: PR 1253's after-check, (C) newly broken
                std::set<size_t> vs;
                for (const T4& t4 : r3_made) vs.insert(t4.begin(), t4.end());
                if (!grow_r1253::c_after_check(vs, breaks_c, brk_c)) {
                    ++*r3_c_refused;
                    if (forget) {
                        memo_forget(r3_removed);
                        memo_forget(r3_new);
                    }
                    return false;
                }
            }
            if (nfr_on) { // the comment at nfr_on
                const std::vector<E2> es = nfr_edges(r3_made);
                const std::set<E2> now = nf_folds(es);
                const bool col = hook_pending;
                for (const E2& e : now) {
                    bool had = fd_phase == 0 || nfr_now.count(e) > 0;
                    if (!had && col && (e[0] == hook_b || e[1] == hook_b)) {
                        const size_t x = e[0] == hook_b ? e[1] : e[0];
                        had = nfr_now.count(ekey(hook_a, x)) > 0;
                    }
                    if (fd_phase == 0 && nfr_now.count(e) == 0) ++nfr_split; // log only
                    if (had) continue;
                    ++nfr_refused;
                    if (forget) {
                        memo_forget(r3_removed);
                        memo_forget(r3_new);
                    }
                    return false;
                }
                for (const E2& e : es) nfr_now.erase(e);
                nfr_now.insert(now.begin(), now.end());
            }
            // The collapse is accepted (no check runs after this one), so the kept answers it
            // changes go.
            if (hook_pending) {
                hook_pending = false;
                kept_drop(*hook_kept, r3_removed, hook_a, hook_b);
            }
            if (flip_pending) {
                flip_pending = false;
                ++n_flips;
            }
            return true;
        };
    };
    // The end of R3: the hook off; the band maps from the labels. As 2D's.
    const auto r3_end = [&]() {
        m_t_ops_grow_check = nullptr;
        logger().info(
            "\t[grow] round {} (R3): operations refused for leaving a claimed tet with a face its "
            "band forbids: splits {}, collapses {}, swaps {}, moves {}",
            round,
            r3_forb_refused[0],
            r3_forb_refused[1],
            r3_forb_refused[2],
            r3_forb_refused[3]);
        r3_forb_refused = {};
        if (nfr_on)
            logger().info(
                "\t[grow] round {} (R3) CANDU_NF_REMESH: fold edges at the start {}, operations "
                "refused for a new fold {}, fold edges at the end {}, counted first after a split "
                "{}",
                round,
                nfr_start,
                nfr_refused,
                nfr_now.size(),
                nfr_split);
        assign_bands();
    };
    // R3a, length splits, the old loop's (t_ops_loop(), length splits): the engine's pass
    // (split_all_edges()), longest first until no edge has length >= 4/3 l s
    // (split_edge_is_due()), through the engine's split (EdgeSplitMode::Optimization,
    // TetOptimizerMesh::split_edge_before() / _after()), which keeps the stored state R3 reads:
    // the vertex order (the split edge's), the surface flag, the box planes, the tags; the labels
    // as the marching split leaves them where O is closed (split_after_cells(), close_labels()).
    // It brings the component's longest-edge wait (TopoOffsetTetMesh::split_edge_before()): a
    // split is refused while a tet at its edge has a strictly longer edge over the split gate.
    // Why: MEASURED (double_sphere_through, stall refinement in every round, no quality step, at
    // the midpoint without the wait), R3a never ended: its longest edge was refused every time,
    // the shorter due edges of the same tets were split, their new vertices tended to the longest
    // edge's points at 1/3 and 2/3, and the new edges, under the lowered sizing, stayed over the
    // gate. It also brings the engine's containment check on a tracked face's halves, which
    // throws. Returns the splits. As 2D's.
    const auto r3a_split = [&]() {
        m_edge_split_mode = EdgeSplitMode::Optimization;
        r3_removed.clear();
        const size_t before = get_vertices().size();
        const long waits0 = m_split_order_waits.load();
        split_all_edges();
        logger().info(
            "\t[grow] R3a: {} splits refused by the longest-edge order",
            m_split_order_waits.load() - waits0);
        return get_vertices().size() - before;
    };
    // The loop's rules for a collapse a -> b on O and on I (rules_sub(), rules_link()) and the
    // rule on f (o_rules_front()), which the collapse hooks ask inside the engine's collapse. Each
    // returns false and counts the rule that refused. As 2D's.
    const auto o_rules_front = [&](const size_t a, const size_t b, RemeshStats& rs) {
        // EXPERIMENTAL_t_ops_grow_collapse_front_band, off by default: PR 1253's rule, kept for
        // comparison, with its test and its arithmetic (doubles). For each front face at a whose
        // plane does not hold b, the new front face, with b for a, lies in delta - tau <= f and
        // f <= delta + tau at every point (min_triangle_distance(), max_distance()); with a vertex
        // of the face off the level set, where O stopped before the forbidden set, only in f <=
        // delta + tau, as no such face lies in the band. A front face is a face in one tet of O. As
        // 2D's.
        if (m_offset_params.t_ops_grow_collapse_front_band && inO_v(a)) {
            const Envelope& env = *envelope_for(-1);
            const auto on = [&](const size_t v) { return std::abs(dist(v) - fdelta) <= fvtol; };
            for (const F3& f : faces_at(a)) {
                if (std::find(f.begin(), f.end(), b) != f.end()) continue;
                size_t n_o = 0;
                for (const size_t t : tids_at_face(f)) n_o += m_tet_attribute[t].label != 0;
                if (n_o != 1) continue;
                if (is_inverted(T4{{f[0], f[1], f[2], b}}) &&
                    is_inverted(T4{{f[1], f[0], f[2], b}}))
                    continue;
                std::array<Vector3d, 3> g;
                for (size_t j = 0; j < 3; ++j) g[j] = P(f[j] == a ? b : f[j]);
                bool off = bx->max_distance(g) > fdelta + fvtol;
                if (!off && on(f[0]) && on(f[1]) && on(f[2]))
                    off = min_triangle_distance(env, m_input_complex_pad, g[0], g[1], g[2]) <
                          fdelta - fvtol;
                if (off) {
                    ++rs.c_band;
                    return false;
                }
            }
        }
        // The rule on f: "After a smoothing or a collapse, a vertex of O may have f > delta + tau
        // only if it was already a vertex of O with f > delta + tau before the operation, and the
        // operation did not raise f at it" (main.tex, Implementation). A collapse of (a, b) into b
        // moves no vertex, and the only vertex whose membership in O it can change is b, which
        // is in O after it exactly when a or b was before.
        if (inO_v(a) && !inO_v(b) && beyond(b)) {
            ++rs.c_join;
            return false;
        }
        return true;
    };
    const auto rules_sub = [&](const bool of_i, const size_t a, const size_t b, RemeshStats& rs) {
        // The rules on a collapse of (a, b) into b (main.tex, Implementation): it "does not remove
        // a vertex a of O that lies on no edge of O"; "If a is in the substructure, then (a,b) is
        // an edge of the substructure, and a curve edge if a lies on one; the curve edges at a are
        // none, or two that lie in the same number of triangles of the substructure; and the
        // triangles of the substructure at a are connected through their edges at a". The
        // substructure of O: its faces in at most one tet of O (sub_face()) and its simplices in
        // no tet of O, with their faces; an edge of O in no tet of O lies in a face of the
        // substructure or in no face of O (sub_edge1()). Its curve edges: its edges in a number of
        // its triangles other than two. Every curve edge at a is counted, those of O's
        // one-dimensional part and those on its faces alike. "A collapse also satisfies the rules
        // above on a collapse with I in place of O" (of_i). For O they are read only where a is a
        // front vertex (m_t_ops_grow_collapse_vertex): a vertex of O off the front is off dOmega
        // with every tet at it in O, so each face at it lies in two tets of O and each edge at it
        // in faces of O, and it is on no simplex of O's substructure, and they cannot refuse. The
        // substructure link condition is rules_link(). As 2D's.
        const auto refuse = [&](size_t& n) {
            ++(of_i ? rs.c_i : n);
            return false;
        };
        const auto in_e = [&](const size_t x, const size_t y) {
            return in_c(of_i, m_edge_attribute[eid_of(x, y)].label);
        };
        if (!in_c(of_i, m_vertex_extra[a].label)) return true;
        bool on_edge = false;
        for (const size_t y : link(a)) on_edge = on_edge || in_e(a, y);
        if (!on_edge) return refuse(rs.c_o_alone);
        const auto sub_tris = [&](const size_t x, const size_t y) {
            size_t n = 0;
            for (const F3& f : faces_at_edge(x, y)) n += sub_face(of_i, f);
            return n;
        };
        const auto in_sub_e = [&](const size_t x, const size_t y) {
            return in_e(x, y) && (sub_edge1(of_i, x, y) || sub_tris(x, y) > 0);
        };
        std::vector<std::pair<size_t, size_t>> curve; // (y, its number of substructure triangles)
        bool a_in_sub = false;
        for (const size_t y : link(a)) {
            if (!in_sub_e(a, y)) continue;
            a_in_sub = true;
            const size_t n = sub_tris(a, y);
            if (n != 2) curve.push_back({y, n});
        }
        if (!a_in_sub) return true;
        if (!in_sub_e(a, b)) return refuse(rs.c_off_o);
        if (!curve.empty()) {
            bool ab_curve = false;
            for (const auto& [y, n] : curve) ab_curve = ab_curve || y == b;
            if (!ab_curve) return refuse(rs.c_off_o);
            if (curve.size() != 2 || curve[0].second != curve[1].second)
                return refuse(rs.c_o_branch);
        }
        // The triangles of the substructure at a, connected through their edges at a.
        std::vector<F3> ts;
        for (const F3& f : faces_at(a))
            if (sub_face(of_i, f)) ts.push_back(f);
        if (ts.size() > 1) {
            const auto other = [&](const F3& f, const size_t y) {
                return std::find(f.begin(), f.end(), y) != f.end();
            };
            std::vector<char> seen(ts.size(), 0);
            std::vector<size_t> stack{0};
            seen[0] = 1;
            size_t reached = 1;
            while (!stack.empty()) {
                const F3 f = ts[stack.back()];
                stack.pop_back();
                for (size_t j = 0; j < ts.size(); ++j) {
                    if (seen[j]) continue;
                    bool shared = false; // an edge (a, y) of both
                    for (const size_t y : f) shared = shared || (y != a && other(ts[j], y));
                    if (!shared) continue;
                    seen[j] = 1;
                    ++reached;
                    stack.push_back(j);
                }
            }
            if (reached != ts.size()) return refuse(rs.c_o_bend);
        }
        return true;
    };
    const auto rules_link =
        [&](const bool of_i, const size_t a, const size_t b, RemeshStats& rs, Kept2& kept) {
            if (!in_c(of_i, m_vertex_extra[a].label)) return true;
            if (link_ok_with(a, b, of_i ? i_sub : o_sub, of_i ? kept.i : kept.o)) return true;
            ++(of_i ? rs.c_i : rs.c_o_link);
            return false;
        };
    // The rule on the front (lead_12-23/front_hold/envelope_rule.tex), in the remeshing alone, as
    // 2D's (TOpsGrow2d.cpp, front_eps, says what it keeps, what measured it and why eps = l / 4).
    // F: the front faces (the faces in exactly one tet of O, those on dOmega among them) where
    // the round's remeshing starts (front_F, remesh_r3()). A collapse a -> b that removes a front
    // vertex runs only along an edge of a front face at a and under O's rules on a collapse
    // (rules_sub()); a smoothing move of a front vertex answers to the rule on f at a front
    // vertex (R3d). Then every front face the operation makes or moves lies (a) within eps of F
    // and (b) within eps of the front faces at the removed or moved vertex just before it;
    // otherwise it is refused. The test is the engine's exact envelope (fastEnvelope: doubles
    // in, exact predicates), a prism of half-width eps / sqrt(3) about each triangle: it admits
    // every triangle within eps / sqrt(3) and none farther than eps.
    const double front_eps = l_term / 4.;
    // DIAGNOSTIC CANDU_ENV_L (12-25): 1 = the envelope of F (front_F, rule (a)) has width l in
    // place of l / 4; the envelope of the front faces at the vertex before (rule (b)) keeps
    // eps = l / 4. Unset = today's behaviour. Asked to see whether the remeshing, with more room
    // around the front, changes the front on r10_prism, r2_sphere_convex_c and wall.
    // 2 (12-25) = both envelopes have width l: that of F (rule (a)) and that of the front faces
    // at the vertex before (rule (b)); with 1 alone rule (b) still held the front within l / 4.
    const int env_l_switch = [] {
        const char* e = std::getenv("CANDU_ENV_L");
        if (e == nullptr) return 0;
        if (std::string(e) == "1") return 1;
        if (std::string(e) == "2") return 2;
        return 0;
    }();
    const double front_F_eps = env_l_switch >= 1 ? l_term : front_eps;
    const double front_b_eps = env_l_switch == 2 ? l_term : front_eps;
    std::unique_ptr<Envelope> front_F; // the envelope of F; none if F is empty
    using FrontTri = std::array<Vector3d, 3>;
    const auto front_tri = [&](const F3& f, const size_t x, const Vector3d& px) {
        FrontTri g;
        for (size_t j = 0; j < 3; ++j) g[j] = f[j] == x ? px : P(f[j]);
        return g;
    };
    const auto front_faces_at = [&](const size_t v) {
        std::vector<F3> fs;
        for (const F3& f : faces_at(v))
            if (front_face(f)) fs.push_back(f);
        return fs;
    };
    // The front faces at v, with v at p.
    const auto front_at = [&](const size_t v, const Vector3d& p) {
        std::vector<FrontTri> g;
        for (const F3& f : front_faces_at(v)) g.push_back(front_tri(f, v, p));
        return g;
    };
    const auto front_envelope = [&](const std::vector<FrontTri>& g, const double eps) {
        std::unique_ptr<Envelope> env;
        if (g.empty()) return env;
        std::vector<Eigen::Vector3d> V;
        std::vector<Eigen::Vector3i> T;
        for (const FrontTri& t : g) {
            for (const Vector3d& x : t) V.push_back(x);
            T.emplace_back(int(V.size() - 3), int(V.size() - 2), int(V.size() - 1));
        }
        env = std::make_unique<Envelope>(/*exact=*/true);
        env->init(V, T, eps);
        return env;
    };
    const auto in_envelope = [&](const Envelope* env, const std::vector<FrontTri>& g) {
        for (const FrontTri& t : g)
            if (env == nullptr || env->empty() || env->is_outside(t)) return false;
        return true;
    };
    // (a) and (b) for the front faces made or moved, given those at the vertex before.
    const auto front_within = [&](const std::vector<FrontTri>& made,
                                  const std::vector<FrontTri>& before,
                                  size_t& n_a,
                                  size_t& n_b) {
        if (!in_envelope(front_F.get(), made)) {
            ++n_a;
            return false;
        }
        if (!in_envelope(front_envelope(before, front_b_eps).get(), made)) {
            ++n_b;
            return false;
        }
        return true;
    };
    // A collapse a -> b, a a front vertex: the front faces it makes are b sigma for each front
    // face a sigma with b not in sigma (envelope_rule.tex, Lemma 1); one in whose plane b lies
    // is tested too, as it can be new geometry.
    const auto front_collapse_ok = [&](const size_t a, const size_t b, RemeshStats& rs) {
        const std::vector<F3> fa = front_faces_at(a);
        bool along = false;
        for (const F3& f : fa) along = along || std::find(f.begin(), f.end(), b) != f.end();
        if (!along) {
            ++rs.c_front;
            return false;
        }
        if (!rules_sub(false, a, b, rs)) return false;
        std::vector<FrontTri> made, before;
        for (const F3& f : fa) {
            before.push_back(front_tri(f, a, P(a)));
            if (std::find(f.begin(), f.end(), b) == f.end()) made.push_back(front_tri(f, a, P(b)));
        }
        if (!made.empty() && !front_within(made, before, rs.c_env_a, rs.c_env_b)) return false;
        ++rs.c_env_ok;
        return true;
    };
    // The rules above run inside the engine's collapse, through its application hooks
    // (m_t_ops_grow_collapse_vertex: the first of the component's rules in collapse_edge_before(),
    // after the base's; it starts with the test for a new tet flat, get_quality() >= MAX_ENERGY,
    // which the engine's AMIPS rule admits where a is un-rounded or its star holds one;
    // m_t_ops_grow_collapse_last: O's and I's link conditions, last there), counting
    // into hook_rs (declared with the (C) check). The vertex hook also records the try (r3_removed,
    // a, b) for the (C) check, whose accept path drops the kept answers the collapse changes. The
    // hooks keep state (brk_c, the memo, the kept answers) and the engine screens with dry runs
    // only in its parallel passes: the loop runs at num_threads 0 only (thrown where it starts).
    // Each rule only reads the mesh, so where it runs decides only which guard counts a refusal.
    // MEASURED (u7 against u6, the same rules ahead of the engine's call, the 8 cases): out.msh md5
    // identical in all 8, rounds and worst AMIPS the same, wall within 5%.
    //
    // The front moves in the remeshing only under the rule on the front (front_collapse_ok(),
    // above): a collapse that removes a front vertex (on_front(), the exit test's) is admitted
    // only by it; a swap neither removes nor makes a front face (the swap hook); splits as
    // before, so a split of an edge of a front face adds a front vertex. A collapse a -> b with a
    // off the front, onto any b, changes no front face and moves no vertex. The Growth phase is
    // not restricted. As 2D's.
    // CANDU_REMESH_1253: PR 1253's rules for a collapse a -> b (o_rules_front(), o_rules_sub(),
    // o_rules_link()), copied; the band, the join rule and Rule V are grow_r1253::'s, as 2D's.
    const auto o_rules_front_1253 = [&](const size_t a, const size_t b, RemeshStats& rs) {
        // 2a. O's faces at a, held: each either keeps its plane with a renamed b, or is a face of
        // O's boundary whose new face lies in the band (with a vertex off the level set, only f
        // <= delta + tol on all of it). See 2D's o_rules_sub_1253 for the measurements.
        if (inO_v(a)) {
            for (const F3& f : faces_at(a)) {
                if (std::find(f.begin(), f.end(), b) != f.end() || !o_face(f)) continue;
                if (coplanar(f, b)) continue;
                if (o_tets_at(f) != 1) {
                    ++rs.c_o_bend;
                    return false;
                }
                std::array<Vector3d, 3> g;
                for (size_t j = 0; j < 3; ++j) g[j] = P(f[j] == a ? b : f[j]);
                const bool contact_f = grow_r1253::front_contact(
                    {f[0], f[1], f[2]},
                    on_level_set,
                    contact_to.count(a) > 0);
                if (!grow_r1253::collapse_band_ok(
                        contact_f,
                        [&] { return tri_lo(g[0], g[1], g[2]); },
                        [&] { return tri_hi(g[0], g[1], g[2]); },
                        fdelta,
                        ftol)) {
                    ++rs.c_band;
                    return false;
                }
                if (contact_f) ++collapse_contact_n;
            }
        }
        // 3. The level set: the join rule and Rule V (grow_r1253::).
        std::set<size_t> opp; // the vertices of Lk(a, b)
        for (const size_t t : tids_at_edge(a, b)) {
            for (const size_t u : oriented_tet_vids(t)) {
                if (u != a && u != b) opp.insert(u);
            }
        }
        const bool b_front_after = (inO_v(a) || inO_v(b)) && off_o_after(a, b, b);
        if (grow_r1253::join_refused(b_front_after, front_lbl(b), on_level_set(b))) {
            ++rs.c_join;
            return false;
        }
        if (!on_level_set(b)) {
            const auto front_after_c = [&](const size_t c) {
                return inO_v(c) && off_o_after(a, b, c);
            };
            if (grow_r1253::rule_v_refused(
                    a,
                    b,
                    opp,
                    dist,
                    on_level_set,
                    front_lbl,
                    front_after_c,
                    fdelta)) {
                ++rs.c_rule_v;
                return false;
            }
        }
        return true;
    };
    const auto o_rules_sub_1253 =
        [&](const size_t a, const size_t b, RemeshStats& rs, Kept2& kept) {
            // 2. O, as 2D's: a vertex of O on no edge of O has nothing to collapse along; a vertex
            // of O's substructure collapses only along it, not at a point of it (order 3); a
            // curve of it only where its two edges at a are exactly collinear.
            if (inO_v(a)) {
                bool on_edge = false;
                for (const size_t y : link(a)) on_edge = on_edge || inO_e(a, y);
                if (!on_edge) {
                    ++rs.c_o_alone;
                    return false;
                }
                sub_install(o_sub_1253, kept.o);
                const size_t oa = m_t_ops_grow_sub(0, {{a, size_t(-1), size_t(-1)}});
                sub_clear();
                if (oa == 3) {
                    ++rs.c_o_branch;
                    return false;
                }
                if (oa >= 1) {
                    if (o_order_e(a, b) < oa) {
                        ++rs.c_off_o;
                        return false;
                    }
                    if (oa == 2) {
                        size_t c = a; // the other end of a's other edge of order 2
                        for (const size_t y : link(a)) {
                            if (y != b && o_order_e(a, y) == 2) c = y;
                        }
                        if (c == a || !collinear(c, a, b)) {
                            ++rs.c_o_bend;
                            return false;
                        }
                    }
                }
            }
            return true;
        };
    const auto o_rules_link_1253 =
        [&](const size_t a, const size_t b, RemeshStats& rs, Kept2& kept) {
            if (inO_v(a) && !link_ok_with(a, b, o_sub_1253, kept.o)) {
                ++rs.c_o_link;
                return false;
            }
            return true;
        };
    m_t_ops_grow_collapse_vertex = [&](const size_t a, const size_t b) {
        if (hook_rs == nullptr) return true;
        hook_pending = false;
        for (const size_t t : tids_at(a)) {
            T4 ws = oriented_tet_vids(t);
            if (std::find(ws.begin(), ws.end(), b) != ws.end()) continue;
            for (size_t& w : ws) {
                if (w == a) w = b;
            }
            if (get_quality(ws) >= MAX_ENERGY) {
                ++hook_rs->c_flat;
                hook_refused = true;
                return false;
            }
        }
        if (r1253) // CANDU_REMESH_1253: PR 1253's rules
            hook_refused = !(
                o_rules_front_1253(a, b, *hook_rs) && o_rules_sub_1253(a, b, *hook_rs, *hook_kept));
        else
            hook_refused =
                !(o_rules_front(a, b, *hook_rs) && rules_sub(true, a, b, *hook_rs) &&
                  (!on_front(a) || front_collapse_ok(a, b, *hook_rs)));
        // The try, for the (C) check (r3_removed: the engine's hook forgets their entries,
        // memo_forget()) and its accept path (the kept answers).
        if (!hook_refused) {
            r3_removed.clear();
            for (const size_t t : tids_at(a)) r3_removed.push_back(tkey(oriented_tet_vids(t)));
            r3_images.clear();
            for (T4 t : r3_removed) {
                if (std::find(t.begin(), t.end(), b) != t.end()) continue;
                for (size_t& w : t) {
                    if (w == a) w = b;
                }
                r3_images.push_back(tkey(t));
            }
            r3_made.clear();
            hook_a = a;
            hook_b = b;
            hook_pending = true;
        }
        return !hook_refused;
    };
    m_t_ops_grow_collapse_last = [&](const size_t a, const size_t b) {
        if (hook_rs == nullptr) return true;
        hook_refused = r1253 ? !o_rules_link_1253(a, b, *hook_rs, *hook_kept) // CANDU_REMESH_1253
                             : !(rules_link(false, a, b, *hook_rs, *hook_kept) &&
                                 rules_link(true, a, b, *hook_rs, *hook_kept));
        return !hook_refused;
    };
    // R3b, length collapses: the engine's collapse pass (collapse_all_edges(true)), as TetWild's
    // loop calls it: the edges shorter than 4/5 l s (collapsing_l2), shortest first, both
    // directions, the new tets' edges queued again, a refused try retried where the mesh changed.
    // Its rules are TetWild's: m_t_ops off (the component's collapse hooks run their rules, not
    // the bookkeeping alone), TetWild's rules (m_op_rules), limit_collapse_length on
    // (step 9), the engine's after-check on the tracked faces; the loop's own
    // rules run as the collapse hooks (above).
    //
    // The AMIPS rule is TetWild's (TetOptimizerMesh::collapse_quality_allowed()): each new tet no
    // worse than the worst tet at a before, on the stored quality, refreshed where R3b starts
    // (the operations keep it after that), and no test where a is un-rounded.
    // Why: decided (Uday, step 4), the AMIPS rule per dimension, each its engine's: 3D's has no
    // stop_energy term, 2D's (TriWild's) has. MEASURED (s43 against s42, TriWild's allowance up to
    // stop_energy^3, the 8 cases, every output changed): R3b's last pass refuses 10k-65k
    // directions per round for the AMIPS rise (171-4137 before), and leaves 1.06x (point) to 2.9x
    // (r10_sphere_convex_a_in) the short edges; rounds the same but two_segments 3 -> 4,
    // r10_sphere_convex_a_in 8 -> 2; the final worst AMIPS lower in 7 cases (r2_sphere_convex_c
    // 94.5 -> 60.2), higher in one_edge (38.1 -> 41.7); wall time within 10% but
    // r10_sphere_convex_a_in 33.5 -> 15.0 s.
    //
    // The engine's rules in place of the same tests ahead of its call (the wall's planes, the
    // curve tubes, an inverted tet, an edge left long, the link condition of the tracked
    // features): MEASURED (s44 against s43, the 8 cases): outputs identical in 6, different in
    // r10_sphere_convex_d_in and r2_sphere_convex_c (rounds and final worst AMIPS the same), from
    // two engine-only refusals that read stale state: app_leaves_input (a vertex of I with
    // m_is_on_input unset) and the AMIPS rule on a stale stored quality. The grow path's splits
    // keep that state since (marching_split_edge_after(), which gives the counts): with it (u4
    // against u3, the tests ahead of the call) outputs identical in all 8; the stored quality is
    // stale only at round 1's R3 start, from the construction (21417-43032 tets), so the refresh
    // where R3b starts matters in round 1 alone.
    //
    // No order rule holds the tracked features (a tracked point never removed; a vertex of order 1
    // or 2 only along an edge of its order); the engine's rules for them decide: the point ball
    // (collapse_breaks_feature_point()), the curves' tubes, every tracked face left at b in its
    // labels' envelopes (the hold, above), the order-2 chord, the link condition of the tracked
    // features, and the component's app_leaves_region and app_order2. Why: decided (Uday, step 4),
    // the engine's tracked-feature rules in place of the order rule. MEASURED (u6 against u5, the
    // order rule, the 8 cases): the order rule's refusals (R3b's last pass, summed over rounds:
    // 33-1376 tracked point, 24-81955 off its feature) are 0, and the engine's rules refuse in
    // their place (over R3b and the quality step: feature_point 39-43 in one_edge and
    // double_sphere_through, surface_leaves_envelope 92-7108, app_order2 5-723, app_leaves_region
    // 173-276, app_leaves_input 7-28, edge_leaves_envelope 11-102, feature_leaves_tube 10,
    // substructure_link 8). Outputs identical in 7; double_sphere_through differs (rounds 5, final
    // worst AMIPS 83.95, R3b's collapses per round the same). Every anchor kept within its radius
    // (feature_retention()), the tracked curve edges and surface faces counted as with the order
    // rule, the volume of I as with it (double_sphere_through 1.33764 -> 1.33710 against 1.33707,
    // r2_sphere_convex_c 0.45633 -> 0.45584 both), the outside count 0 at every R3 start. Wall
    // time within 5%.
    //
    // The engine's pass in place of R3b's own passes (each short edge tried a -> b, then b -> a,
    // passes until one collapses none, a refused edge skipped until a collapse came within 3 edges
    // of it): MEASURED (u8 against u7, the 8 cases, every one changed): each converges, in the
    // same rounds but two_segments (4 -> 5); final worst AMIPS higher in wall (47.49 -> 53.01),
    // two_segments (63.81 -> 72.62), r10_sphere_convex_d_in (73.34 -> 78.15), r2_sphere_convex_c
    // (60.16 -> 70.3), lower in point, one_edge, r10_sphere_convex_a_in, the same in
    // double_sphere_through. The edges still shorter than 4/5 l s after R3b within 1% of u7's
    // (higher by 0.6-1.0% in every round of r10_sphere_convex_d_in and r2_sphere_convex_c, lower
    // in the others); front vertices breaking (C) after R3 as u7. R3b slower in every round after
    // the first (wall time 180.6 -> 225.5 s in r10_sphere_convex_d_in, 202.7 -> 236.4 s in
    // r2_sphere_convex_c): the tries the geometry tests (flat, inverted, the AMIPS rule) refused
    // ahead of the engine's call now reach the engine's rules that run before its AMIPS rule and
    // the hooks, surface_leaves_envelope among them (r10_sphere_convex_d_in, round 2: 31339
    // refusals against 985). Called once: the pass retries a refused try only where an end of it
    // changed, and some of the rules read up to 3 edges away (the link conditions, O's order,
    // (C)), but MEASURED (u8r against u8, the pass called again while the last call collapsed an
    // edge, the 8 cases): in round 1 the later calls collapse 0-19 edges; rounds the same, final
    // worst AMIPS the same but wall's (53.01 -> 52.98); the edges still shorter than 4/5 l s after
    // R3b fewer by 0-0.2%; R3b 1.2-2.3 times slower (wall time 225.5 -> 305.2 s and 236.4 ->
    // 309.7 s in the two largest). The localized retry misses little.
    const auto r3b_collapse = [&](RemeshStats& rs) {
        Kept2 kept; // through the pass
        hook_rs = &rs;
        hook_kept = &kept;
        r3_c_refused = &rs.c_C; // CANDU_REMESH_1253's (C) after-check count
        const bool t_ops_was = m_t_ops;
        const OpRules rules_was = m_op_rules;
        const bool limit_was = m_params.limit_collapse_length;
        m_t_ops = false;
        m_op_rules = OpRules::TetWild;
        m_params.limit_collapse_length = true;
        const size_t nv0 = get_vertices().size();
        collapse_all_edges(true);
        rs.collapses += nv0 - get_vertices().size();
        m_t_ops = t_ops_was;
        m_op_rules = rules_was;
        m_params.limit_collapse_length = limit_was;
        hook_rs = nullptr;
        hook_kept = nullptr;
        hook_pending = false;
        for (const E2& ab : all_edges()) {
            const double sr = sizing(ab[0], ab[1]), l2 = (P(ab[0]) - P(ab[1])).squaredNorm();
            if (l2 < m_params.collapsing_l2 * sr * sr) ++rs.short_left;
        }
    };
    // The swap hook's order-0 rule reads the engine's stored state: an interior edge may be
    // removed if of stored order 0 (no tracked face, no feature tag) and off the box
    // (is_edge_on_bbox()).
    const auto edge_free = [&](const size_t a, const size_t b) {
        return substructure_order_of_edge({{a, b}}) == 0 &&
               !is_edge_on_bbox(tuple_from_edge({{a, b}}));
    };
    // R3c's rule for O (nothing the swap removes in O's substructure: the
    // edge of O's order 0, the face not O's) and the order-0 rule (an edge removed of stored order
    // 0, off the box) run in the engine's swap through m_t_ops_grow_swap_hook (first in
    // swap_before_interior() and in swap_before_surface()), counting into swap_hook_rs. The hook
    // reads the removed edge (two common vertices) or face (three) from the ring, and records the
    // swap (r3_removed) for the (C) check. MEASURED (u8a against u8, the same rules ahead of the
    // engine's call, the 8 cases): outputs identical in all 8.
    //
    // No swap changes a front face (m_t_ops_grow_collapse_vertex): a front face (a face of O in a
    // tet not in O, or on dOmega: exit_front()'s) is a face of O's substructure, so a face swap
    // removing one is refused, and so is an edge swap at one (the edge's order is not 0). A swap
    // makes no front face: with no front face at the removed edge or face the ring's tets are all
    // in O or all not, and the new tets take the ring's label (swap_capture_tag()) or, in a
    // surface flip, the label of a ring vertex's tet (swap_capture_surface_sides()). MEASURED
    // (remesh_minimal, 407 remeshings of 18 runs, 2D and 3D, the front fixed in the remeshing): no
    // swap made a front simplex. As 2D's.
    //
    // An edge on a tracked surface is not refused in swap_before_surface(): the engine's surface
    // flip decides (prepare_surface_flip(), the component's swap_before_surface(), both new faces
    // in their envelopes); the rule for O still runs there. MEASURED in R3c's pass (u9 against
    // u8b, the hook refusing such an edge, the 8 cases): outputs identical in point, one_edge,
    // two_segments (no flip), different in the others; surface flips per round: wall 5/13/0,
    // double_sphere_through 58/12/5, r10_sphere_convex_a_in 11/3, r10_sphere_convex_d_in
    // 99/27/13/4, r2_sphere_convex_c 443/92/40/22. Each converges, in the same rounds but
    // double_sphere_through (4 -> 3); final worst AMIPS the same but double_sphere_through (86.44
    // -> 83.74) and r10_sphere_convex_a_in (36.84 -> 36.54); tracked faces outside their labels'
    // envelopes 0 after every R3 phase; every anchored tracked point keeps a vertex within its
    // radius (feature_retention()); the qclaim refusals of swaps 5498 -> 5525
    // (r10_sphere_convex_d_in), 7133 -> 7208 (r2_sphere_convex_c).
    m_t_ops_grow_swap_hook = [&](const std::vector<size_t>& tids, const bool surface) {
        if (swap_hook_rs == nullptr) return true;
        flip_pending = false;
        std::vector<size_t> common;
        for (const size_t v : oriented_tet_vids(tids[0])) {
            bool all = true;
            for (const size_t t : tids) {
                const T4 vs = oriented_tet_vids(t);
                all = all && std::find(vs.begin(), vs.end(), v) != vs.end();
            }
            if (all) common.push_back(v);
        }
        std::sort(common.begin(), common.end());
        if (r1253) { // CANDU_REMESH_1253: PR 1253's hook (no rule on I's substructure, no tag rule)
            swap_hook_refused = true;
            if (common.size() == 2) {
                if (!surface && !edge_free(common[0], common[1])) {
                    ++swap_hook_rs->s_tracked;
                    return false;
                }
                if (o_order_e(common[0], common[1]) != 0) {
                    ++swap_hook_rs->s_o;
                    return false;
                }
            } else if (common.size() == 3 && o_face(F3{{common[0], common[1], common[2]}})) {
                ++swap_hook_rs->s_o;
                return false;
            }
            swap_hook_refused = false;
            r3_removed.clear();
            for (const size_t t : tids) r3_removed.push_back(sorted_tet(t));
            r3_made.clear();
            flip_pending = surface;
            return true;
        }
        if (common.size() == 2) {
            if (!surface && !edge_free(common[0], common[1])) {
                ++swap_hook_rs->s_tracked;
                return false;
            }
            // "for d = 3 a swap may instead replace two triangles of a tracked surface, both in I
            // or both not, by the other two triangles on their four vertices, which are in I
            // exactly when the replaced ones are"; "Membership in every tracked complex follows
            // these rules for I, with that complex in place of I" (main.tex, Implementation). The
            // engine gives both new triangles the union of the replaced ones' tags, so the two must
            // carry the same: the face tags here; I's own label, and the tag sets of the tets on
            // the two sides, in swap_before_surface().
            if (surface) {
                std::vector<CellTag> own; // of the tracked triangles at the edge, the two replaced
                for (const F3& f : faces_at_edge(common[0], common[1])) {
                    const size_t fid = fid_of(f);
                    if (m_face_attribute[fid].m_is_surface_fs)
                        own.push_back(face_own_tags_held(fid));
                }
                if (own.size() != 2 || own[0] != own[1]) {
                    ++swap_hook_rs->s_tracked;
                    return false;
                }
            }
            if (sub_order_e(false, common[0], common[1]) != 0) {
                ++swap_hook_rs->s_o;
                return false;
            }
            // "A swap removes no simplex of the substructure of I, except that, for d = 3, in a
            // replacement of two triangles of a tracked surface, it may remove two triangles uvx,
            // uvy of the substructure of I and their edge (u,v), if it removes no other simplex of
            // the substructure of I and (x,y) is not an edge of I before the swap" (main.tex,
            // Implementation). A swap of (u,v) removes the edge and the triangles at it.
            if (sub_order_e(true, common[0], common[1]) != 0) {
                std::vector<size_t> xy; // the apexes of the substructure's triangles at (u,v)
                bool replaced = surface; // each of them one of the two tracked triangles
                for (const F3& f : faces_at_edge(common[0], common[1])) {
                    if (!sub_face(true, f)) continue;
                    replaced = replaced && m_face_attribute[fid_of(f)].m_is_surface_fs;
                    for (const size_t v : f)
                        if (v != common[0] && v != common[1]) xy.push_back(v);
                }
                bool ok = replaced && xy.size() == 2;
                if (ok) {
                    const std::vector<size_t> lx = link(xy[0]);
                    ok = !std::binary_search(lx.begin(), lx.end(), xy[1]) ||
                         m_edge_attribute[eid_of(xy[0], xy[1])].label != 1;
                }
                if (!ok) {
                    ++swap_hook_rs->s_i;
                    return false;
                }
            }
        } else if (common.size() == 3) {
            const F3 f{{common[0], common[1], common[2]}};
            if (sub_face(false, f)) {
                ++swap_hook_rs->s_o;
                return false;
            }
            if (sub_face(true, f)) {
                ++swap_hook_rs->s_i;
                return false;
            }
        }
        r3_removed.clear();
        for (const size_t t : tids) r3_removed.push_back(sorted_tet(t));
        r3_made.clear();
        flip_pending = surface;
        return true;
    };
    // R3c, swaps: the engine's swap passes, once each, as TetWild's loop calls them, on the
    // refreshed stored quality, under TetWild's rules: swap_all_edges_all(), then
    // swap_all_faces(), each to convergence, longest first, with the swap hook (above). The ring
    // of one tag set and one label is the engine's (swap_capture_tag()). MEASURED (u8b against
    // u8, R3c's own pass over the edges, longest first, then one over the faces, each by its
    // longest edge, the 8 cases, every one changed): each converges; rounds fewer in
    // double_sphere_through (5 -> 4) and two_segments (5 -> 3), one more in r2_sphere_convex_c (3
    // -> 4, its worst AMIPS 70.3 in each of the last three), the same in the others; final worst
    // AMIPS 13.52-86.44 (u8: 14.2-83.95), higher in one_edge (32.8 -> 44.18), two_segments (72.62
    // -> 79.45), r10_sphere_convex_d_in (78.15 -> 80.61). Round 1 makes more edge swaps (point
    // 874 -> 1838, r10_sphere_convex_d_in 7269 -> 11580, r2_sphere_convex_c 12173 -> 19724) and
    // fewer face swaps (30 -> 0, 470 -> 337, 749 -> 528). The swaps refused for (C) and the
    // qclaim refusals of swaps rise, the latter over the run 484 -> 915 (wall), 3077 -> 5498
    // (r10_sphere_convex_d_in), 3367 -> 7133 (r2_sphere_convex_c). R3c 1.2-1.7 times slower in
    // round 1 (r10_sphere_convex_d_in 5.5 -> 7.3 s, r2_sphere_convex_c 7.9 -> 10.8 s), about as
    // fast after it.
    const auto r3c_swap = [&](RemeshStats& rs) {
        for (const Tuple& t : get_tets()) {
            m_tet_attribute[t.tid(*this)].m_quality = get_quality(t);
        }
        swap_hook_rs = &rs;
        r3_c_refused = &rs.s_C; // CANDU_REMESH_1253's (C) after-check count
        const OpRules saved_rules = m_op_rules;
        m_op_rules = OpRules::TetWild;
        const size_t f0 = n_flips;
        rs.swaps = swap_all_edges_all();
        rs.face_swaps = swap_all_faces();
        m_op_rules = saved_rules;
        swap_hook_rs = nullptr;
        flip_pending = false;
        logger().info(
            "\t[grow] round {} (R3c): edge swaps {}, face swaps {}, of them surface flips {}",
            round,
            rs.swaps,
            rs.face_swaps,
            n_flips - f0);
    };
    // CANDU_REMESH_1253: PR 1253's quality step (r3q_ops()), copied, with its try_collapse() and
    // try_swap(): each tet with AMIPS above stop_energy, worst first, removed by R3b's collapse of
    // one of its edges (shortest first, both directions), else by R3c's swap of one of its edges
    // (3-2, 4-4, 5-6, longest first) or faces (2-3), else by the split of its longest edge
    // (grow_r1253::quality_cell(); the swaps are 3D's alone).
    const auto try_collapse_1253 =
        [&](const size_t a, const size_t b, RemeshStats& rs, Kept2& kept) {
            r3_removed.clear(); // the engine's hook forgets their entries (memo_forget())
            for (const size_t t : tids_at(a)) r3_removed.push_back(tkey(oriented_tet_vids(t)));
            Tuple e = tuple_from_edge({{a, b}});
            if (e.vid(*this) != a) e = e.switch_vertex(*this); // the engine retires the tuple's
            r3_made.clear();
            r3_c_refused = &rs.c_C;
            const size_t c_C0 = rs.c_C;
            const bool t_ops_was = m_t_ops;
            const OpRules rules_was = m_op_rules;
            const bool limit_was = m_params.limit_collapse_length;
            m_t_ops = false;
            m_op_rules = OpRules::TetWild;
            m_params.limit_collapse_length = true;
            std::vector<Tuple> made;
            hook_rs = &rs;
            hook_kept = &kept;
            hook_refused = false;
            const bool done = collapse_edge(e, made);
            hook_rs = nullptr;
            hook_kept = nullptr;
            hook_pending = false;
            m_t_ops = t_ops_was;
            m_op_rules = rules_was;
            m_params.limit_collapse_length = limit_was;
            if (!done) {
                memo_forget(r3_removed);
                memo_forget(r3_made);
            }
            r3_removed.clear();
            if (!done && rs.c_C == c_C0 && !hook_refused) ++rs.c_engine;
            return done;
        };
    const auto try_swap_1253 =
        [&](const std::vector<size_t>& ring, const Tuple& t, const int kind, RemeshStats& rs) {
            r3_removed.clear();
            for (const size_t r : ring) {
                r3_removed.push_back(sorted_tet(r));
                m_tet_attribute[r].m_quality = get_quality(tuple_from_tet(r));
            }
            r3_made.clear();
            r3_c_refused = &rs.s_C;
            const size_t s_C0 = rs.s_C;
            const OpRules saved_rules = m_op_rules;
            m_op_rules = OpRules::TetWild;
            std::vector<Tuple> made;
            swap_hook_rs = &rs;
            swap_hook_refused = false;
            const bool done = kind == 3   ? swap_edge(t, made)
                              : kind == 4 ? swap_edge_44(t, made)
                              : kind == 5 ? swap_edge_56(t, made)
                                          : swap_face(t, made);
            swap_hook_rs = nullptr;
            flip_pending = false;
            m_op_rules = saved_rules;
            if (!done) {
                memo_forget(r3_removed);
                memo_forget(r3_made);
            }
            r3_removed.clear();
            if (!done && rs.s_C == s_C0 && !swap_hook_refused) ++rs.s_engine;
            return done;
        };
    const auto r3q_ops_1253 = [&]() {
        std::vector<std::pair<double, T4>> bad;
        for (const size_t tid : all_tids()) {
            const double q = std::cbrt(get_quality(oriented_tet_vids(tid)));
            if (q > m_params.stop_energy) bad.push_back({q, sorted_tet(tid)});
        }
        grow_r1253::sort_worst_first(bad);
        RemeshStats qrs;
        size_t n_col = 0, n_swap = 0, n_split = 0, n_none = 0, n_split_C = 0, n_split_other = 0;
        const size_t flips0 = n_flips;
        const auto valid_v = [&](const size_t v) { return tuple_from_vertex(v).is_valid(*this); };
        const auto edge_ok = [&](const size_t a, const size_t b) {
            return valid_v(a) && valid_v(b) && !get_incident_tids_for_edge(a, b).empty();
        };
        for (const auto& [q, t4] : bad) {
            if (!alive_tet(t4).has_value()) continue;
            std::vector<std::pair<double, std::array<size_t, 2>>> es;
            for (const E2& e : edges_of_tet(t4))
                es.push_back({(P(e[0]) - P(e[1])).squaredNorm(), e});
            std::sort(es.begin(), es.end());
            const auto collapse = [&](const size_t a, const size_t b) {
                fd_phase = 1;
                Kept2 kept;
                const bool done = try_collapse_1253(a, b, qrs, kept);
                fd_phase = 0;
                return done;
            };
            const auto swaps = [&]() {
                bool done = false;
                fd_phase = 2;
                for (auto it = es.rbegin(); it != es.rend() && !done; ++it) {
                    const size_t a = it->second[0], b = it->second[1];
                    if (!valid_v(a) || !valid_v(b)) continue;
                    const std::vector<size_t> ring = tids_at_edge(a, b);
                    if (ring.size() < 3 || ring.size() > 5) continue;
                    done = try_swap_1253(ring, tuple_from_edge({{a, b}}), int(ring.size()), qrs);
                }
                if (!done && alive_tet(t4).has_value()) {
                    for (const F3& f : faces_of(t4)) {
                        if (!try_tuple_from_face(f).has_value()) continue;
                        const std::vector<size_t> ring = tids_at_face(f);
                        if (ring.size() != 2) continue;
                        done = try_swap_1253(ring, std::get<0>(tuple_from_face(f)), 2, qrs);
                        if (done) break;
                    }
                }
                fd_phase = 0;
                return done;
            };
            const auto split = [&](const size_t a, const size_t b) {
                if (!valid_v(a) || !valid_v(b) || get_incident_tids_for_edge(a, b).empty())
                    return false;
                m_edge_split_mode = EdgeSplitMode::Midpoint;
                r3_c_refused = &q_C;
                r3_removed.clear();
                const Tuple t = tuple_from_edge({{a, b}});
                reserve_free_slots(cell_slot_bound(t), 1);
                const size_t m0 = vert_capacity(), c0 = q_C;
                std::vector<Tuple> made;
                const bool ok = split_edge(t, made);
                if (ok) {
                    ++n_split;
                    for (size_t v = m0; v < vert_capacity(); ++v) {
                        if (tuple_from_vertex(v).is_valid(*this)) keep_order(v);
                    }
                } else if (q_C > c0) {
                    ++n_split_C;
                } else {
                    ++n_split_other;
                }
                return ok;
            };
            switch (grow_r1253::quality_cell(
                es,
                [&] { return alive_tet(t4).has_value(); },
                edge_ok,
                collapse,
                swaps,
                split)) {
            case grow_r1253::QOutcome::Collapse: ++n_col; break;
            case grow_r1253::QOutcome::Swap: ++n_swap; break;
            case grow_r1253::QOutcome::Split: break;
            default: ++n_none; break; // 3D counts a tet gone and a refused split as "neither"
            }
        }
        size_t after = 0;
        for (const size_t tid : all_tids())
            after += std::cbrt(get_quality(oriented_tet_vids(tid))) > m_params.stop_energy;
        logger().info(
            "\t[grow] round {} (R3 of PR 1253) quality step: tets with AMIPS > {} before {}, "
            "removed by a collapse {}, by a swap {}, split {} (refused: (C) {}, other {}), neither "
            "{}; after {}; refusals, collapses: O-alone {} off-O {} O-branch {} O-bend {} band {} "
            "O-link {} join {} rule-V {} flat {} engine {} (C) {}; swaps: tracked {} O {} (C) {} "
            "engine {}, surface flips {}",
            round,
            m_params.stop_energy,
            bad.size(),
            n_col,
            n_swap,
            n_split,
            n_split_C,
            n_split_other,
            n_none,
            after,
            qrs.c_o_alone,
            qrs.c_off_o,
            qrs.c_o_branch,
            qrs.c_o_bend,
            qrs.c_band,
            qrs.c_o_link,
            qrs.c_join,
            qrs.c_rule_v,
            qrs.c_flat,
            qrs.c_engine,
            qrs.c_C,
            qrs.s_tracked,
            qrs.s_o,
            qrs.s_C,
            qrs.s_engine,
            n_flips - flips0);
    };
    // R3d, one smoothing pass, the old loop's (t_ops_loop(), smoothing): the engine's pass
    // (smooth_all_vertices(1)) under TetWild's rules, AMIPS, the stored quality refreshed first,
    // the frames off, m_t_ops on as in the old loop. The vertex rules read the grow loop's O
    // (on_front(), the labels) through m_t_ops_grow_smooth_role and m_t_ops_grow_side_ok, not the
    // loop's cell-label sides, as 2D's (which says what measured each):
    //  - the domain wall frozen; a tracked point moves inside its anchor's ball; a
    //    vertex of a tracked curve or surface moves by the engine's held move, inside its tube or
    //    envelope, as in the old loop;
    //  - a vertex of O off the front may not end with f above max(delta + tol, f where it
    //    started) (side[v] 1); a front vertex moves under the rule on f at a front vertex, with
    //    its lower side, and the rule on the front (side[v] 2, as 2D's). A vertex off O has no
    //    such rule
    //    (Uday 12-17): its rule (f not below min(delta - tol, f where it started)) existed only
    //    to keep the next round's growth quiet, which the exit no longer asks. MEASURED (side by
    //    side, the exit without quiet growth, no claim test, no quality step; with the rule and
    //    without): rounds the same in all 9 of SUBSET9 and the 65 2D cases, outputs different in 4
    //    and 5, worst AMIPS the same in SUBSET9 and lower in 3 2D cases (dd_d_in 60.3 -> 54.9);
    //    R3d's side refusals over SUBSET9 2888 -> 1674 (the rest by the rule for O);
    //  - every move refused if a tet inverts, by the engine's quality veto, or by the after-check
    //    (invariants(), m_t_ops_grow_check: the forbidden-face rule); a move off the tracked
    //    surfaces and curves whose full step is refused tries shorter steps.
    // Its moves are not changes for convergence (of R3's changes the exit test reads only the
    // quality). R3 reads the engine's stored state: a vertex's feature dimension is 3 minus its
    // stored order (TetOptimizerMesh::substructure_order_of_vertex()), and the wall is the box
    // rule's planes alone (on_bbox_faces; the engine's smooth_before() refuses those vertices too).
    const auto feature_dim_v = [&](const size_t v) {
        return 3 - int(substructure_order_of_vertex(v));
    };
    // Log only: vert_capacity() where the last R3 started and ended (new vertices since).
    const auto r3d_smooth = [&](RemeshStats& rs) {
        const double t0 = elapsed();
        const auto front_off = [&]() {
            size_t n = 0;
            for (const Tuple& t : get_vertices()) {
                const size_t v = t.vid(*this);
                n += on_front(v) && std::abs(dist(v) - fdelta) > fvtol;
            }
            return n;
        };
        rs.d_off_before = front_off();
        const size_t nv = vert_capacity();
        std::vector<char> role(nv, 0), side(nv, 0);
        std::vector<Rational> f2_was(nv); // f^2 before the pass, at a vertex of O
        std::vector<Vector3d> was(nv);
        // The front faces at v, each by its two other vertices.
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            was[v] = P(v);
            const bool wall = !m_vertex_attribute[v].on_bbox_faces.empty();
            if (wall) {
                ++rs.d_wall;
            } else {
                // A smoothing move answers to the rules on smoothing moves of main.tex,
                // Implementation (the rule on f below, the forbidden-face rule and the inversion
                // test in the after-check, the engine's envelopes and anchors); on a tracked curve
                // or surface by the engine's held move. As 2D's.
                role[v] = 1;
                side[v] = on_front(v) ? 2 : inO_v(v) ? 1 : 0;
                if (side[v]) f2_was[v] = f2(v);
                rs.d_ball += feature_dim_v(v) == 0; // a tracked point, held in its anchor's ball
            }
        }
        m_t_ops_grow_smooth_role = [&](const size_t v) { // called where the move of v starts
            if (v >= nv || role[v] == 0) return 0;
            return 1;
        };
        m_t_ops_grow_side_ok = [&](const size_t v, const Vector3d& p) {
            if (v >= nv || side[v] == 0) return true;
            const Rational q = I0.sq_dist(Vector3r(Rational(p[0]), Rational(p[1]), Rational(p[2])));
            if (side[v] == 2) {
                bool ok = true;
                if (grow_exact::f_gt(q, cp.delta + cp.tau))
                    ok = grow_exact::f_gt(f2_was[v], cp.delta + cp.tau) && q <= f2_was[v];
                else if (grow_exact::f_lt(q, cp.delta - cp.tau) && m_vertex_extra[v].label != 1)
                    ok = grow_exact::f_lt(f2_was[v], cp.delta - cp.tau) && q >= f2_was[v];
                if (!ok) {
                    ++rs.d_env_f;
                    return false;
                }
                return front_within(front_at(v, p), front_at(v, was[v]), rs.d_env_a, rs.d_env_b);
            }
            const bool up_ok = grow_exact::f_le(q, cp.delta + cp.tau) || q <= f2_was[v];
            rs.d_side += up_ok ? 0 : 1;
            return up_ok;
        };
        r3_removed.clear();
        for (const Tuple& t : get_tets()) {
            m_tet_attribute[t.tid(*this)].m_quality = get_quality(t);
        }
        const OpRules saved_rules = m_op_rules;
        const bool t_ops_was = m_t_ops, frames_on = m_params.debug_output;
        m_op_rules = OpRules::TetWild;
        m_t_ops = true;
        m_params.debug_output = false;
        // R3d's moves of vertices off the input take 2D's tries (Optimize3d.cpp smooth_after()).
        smooth_all_vertices(1);
        logger().info(
            "\t[grow] round {} (R3d) contact slide offered again: offers 0, vertices offered "
            "0 (distinct 0), moves taken 0, of the offered within l_k of the forbidden set "
            "where the pass ends 0",
            round);
        logger().info(
            "\t[grow] round {} (R3d) contact slide: failing front vertices 0 (removed by R3 0, off "
            "the front 0, frozen 0), given the slide 0; taken at t 0, at a shorter try 0, refused "
            "at "
            "every try 0 (for quality alone 0, inversion alone 0, otherwise 0; a reason at some "
            "try: "
            "inverted 0, quality 0, position 0, front rule 0, (C) 0; none reported 0; inversion "
            "and "
            "quality alone 0); the first try refused: inverted 0, quality 0, position 0, front "
            "rule "
            "0, (C) 0; the worst AMIPS of a moved vertex's tets: median 0, max 0, above "
            "stop_energy 0; the front rule's F zone decided 0, accepted 0; tracked vertices given "
            "the slide 0, moved 0, refused at every try (halved) 0; moves to the target farther "
            "than "
            "l_k from the forbidden set where R3d ends 0, of them within l_k where it started 0",
            round);
        // The engine's rounding sweep (round_all_vertices()), as TetWild's local_operations()
        // follows every smoothing pass with it (TetOptimizerMesh::mesh_improvement()). Without it
        // a vertex rounds only where smooth_before() visits it, before its move, so one whose
        // rounding inverted a tet there stays exact although the moves after it may have made its
        // rounding possible. A rounding moves no double position (it sets the exact position to
        // it) and is refused if a tet at the vertex inverts; it asks no invariants(). MEASURED (s41
        // against s40, the 8 cases, 30 rounds): the sweep rounded 0 vertices in every round, the
        // outputs byte-identical to the loop without it; every vertex was rounded where R3b starts
        // and after R3d's smoothing (s40).
        rs.d_rounded = round_all_vertices();
        rs.ur_left = count_unrounded();
        m_params.debug_output = frames_on;
        m_t_ops = t_ops_was;
        m_op_rules = saved_rules;
        m_t_ops_grow_smooth_role = nullptr;
        m_t_ops_grow_side_ok = nullptr;
        rs.d_accepted = m_smooth_rejects.accepted.load();
        rs.d_pre_inverted = m_smooth_rejects.already_inverted.load();
        rs.d_envelope = m_smooth_rejects.envelope.load();
        rs.d_inverted = m_smooth_rejects.inverted.load();
        rs.d_quality = m_smooth_rejects.quality.load();
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (v >= nv || P(v) == was[v]) continue;
            ++rs.d_moved;
            rs.d_moved_front += side[v] == 2;
            const int fd = feature_dim_v(v);
            rs.d_moved_feature += fd == 1 || fd == 2;
            rs.d_moved_point += fd == 0;
        }
        rs.d_off_after = front_off();
        rs.t_smooth = elapsed() - t0;
        logger().info(
            "\t[grow] round {} (R3d): one smoothing pass, vertices moved {}, of "
            "them on the front {}, on a tracked curve or surface {}, tracked points {}; frozen: "
            "the domain wall {}, front vertices on a curve or a surface 0; "
            "refused: the side of the level set {}, a front vertex newly breaking (C) 0, a front "
            "face further outside delta +- tol than before the slide (change G') 0 positions (of "
            "them AMIPS moves of front vertices off the level set 0), the sliding vertices it "
            "left in place 0 (of them with a front face outside delta +- tol "
            "where the pass started 0; such sliding vertices 0); the engine (its counts include "
            "the level-set slide's inner solves): accepted {}, pre-inverted {}, envelope {}, "
            "inverted {}, quality {}; front vertices off the level set by more than tol {} -> {}; "
            "R3d {:.3f} s",
            round,
            rs.d_moved,
            rs.d_moved_front,
            rs.d_moved_feature,
            rs.d_moved_point,
            rs.d_wall,
            rs.d_side,
            rs.d_accepted,
            rs.d_pre_inverted,
            rs.d_envelope,
            rs.d_inverted,
            rs.d_quality,
            rs.d_off_before,
            rs.d_off_after,
            rs.t_smooth);
        logger().info(
            "\t[grow] round {} (R3d): the rounding sweep rounded {} vertices, un-rounded left {}; "
            "side-face refusals (run total) 0; faces refined (WMTK_GROW_R3_EXACT, run total) 0; "
            "refusals the bounds alone would accept (WMTK_GROW_R3X_TRACE, run total) 0; "
            "branch-and-bound reads (WMTK_GROW_R3_BB, run total) 0",
            round,
            rs.d_rounded,
            rs.ur_left);
        {
            double worst = 0.;
            const auto [kept, total] = feature_retention(&worst);
            logger().info(
                "\t[grow] round {} (R3d): anchored tracked points given a move {}, moved {}; "
                "anchors with a vertex within their radius {} of {} (feature_retention(); the "
                "others' worst distance / radius {:.4g})",
                round,
                rs.d_ball,
                rs.d_moved_point,
                kept,
                total,
                worst);
        }
    };
    // CANDU_REMESH_1253: PR 1253's R3d (r3d_smooth()), copied, with anchored_v() and
    // forbidden_trees() it reads; the roles, the side rule, out_F and the front rule are
    // grow_r1253::'s, as 2D's. Roles at the pass start: the domain wall frozen; a tracked point
    // with no anchor, or on the front, frozen; a front vertex on a tracked curve or surface frozen;
    // a front vertex more than tol off the level set moves as a vertex of O (the side rule) under
    // the front rule (m_t_ops_grow_front_ok); a front vertex within tol slides on the level set
    // (smooth_front_on_level_set(), projected, the front rule and (C) on each try); any other
    // vertex, the side rule at a vertex of O. Role 3 (its contact slide), its offers again, and its
    // scratch logs are not brought: contact_to is empty here (its exit check makes it).
    const auto anchored_v = [&](const size_t v) {
        return m_track_feature_points &&
               m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT;
    };
    const auto forbidden_trees = [&](const auto& faces, const auto& edges, size_t& forb) {
        // The forbidden set of each band (allowed_*_k() false) as a spatial tree over the current
        // mesh: the faces of forbidden tets not between two of them, and the forbidden faces,
        // edges and vertices.
        Eigen::MatrixXd V = Eigen::MatrixXd::Zero(Eigen::Index(vert_capacity()), 3);
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            V.row(Eigen::Index(v)) = P(v).transpose();
        }
        std::vector<std::shared_ptr<SimplicialComplexBVH>> fbvh(nb);
        for (size_t k = 0; k < nb; ++k) {
            const int kk = int(k);
            std::vector<F3> fs;
            std::vector<E2> es;
            std::vector<size_t> ps;
            for (const F3& f : faces) {
                const std::vector<size_t> ts = tids_at_face(f);
                size_t n_forbidden = 0;
                for (const size_t t : ts) n_forbidden += !allowed_tet_k(kk, t);
                if (!allowed_face_k(kk, f) ||
                    (n_forbidden > 0 && (n_forbidden < ts.size() || ts.size() == 1)))
                    fs.push_back(f);
            }
            for (const E2& e : edges) {
                if (!allowed_edge_k(kk, e[0], e[1])) es.push_back(e);
            }
            for (const Tuple& t : get_vertices()) {
                if (!allowed_vertex_k(kk, t.vid(*this))) ps.push_back(t.vid(*this));
            }
            forb += fs.size() + es.size() + ps.size();
            if (fs.empty() && es.empty() && ps.empty()) continue;
            Eigen::MatrixXi F(Eigen::Index(fs.size()), 3), E(Eigen::Index(es.size()), 2),
                Pm(Eigen::Index(ps.size()), 1);
            for (size_t i = 0; i < fs.size(); ++i)
                F.row(Eigen::Index(i)) << int(fs[i][0]), int(fs[i][1]), int(fs[i][2]);
            for (size_t i = 0; i < es.size(); ++i)
                E.row(Eigen::Index(i)) << int(es[i][0]), int(es[i][1]);
            for (size_t i = 0; i < ps.size(); ++i) Pm(Eigen::Index(i), 0) = int(ps[i]);
            fbvh[k] = std::make_shared<SimplicialComplexBVH>();
            fbvh[k]->init(V, Eigen::MatrixXi(0, 4), F, E, Pm);
        }
        return fbvh;
    };
    const auto r3d_smooth_1253 = [&](RemeshStats& rs) {
        const double t0 = elapsed();
        const size_t band1_0 = smooth_contact_band_n;
        const auto front_off = [&]() {
            size_t n = 0;
            for (const Tuple& t : get_vertices()) {
                const size_t v = t.vid(*this);
                n += on_front(v) && !on_level_set(v);
            }
            return n;
        };
        rs.d_off_before = front_off();
        const size_t nv = vert_capacity();
        std::vector<char> role(nv, 0), side(nv, 0), front1(nv, 0);
        std::vector<double> f0(nv, 0.);
        std::vector<Vector3d> was(nv);
        // The front faces at v, each by its two other vertices.
        const auto front_faces = [&](const size_t v) {
            std::vector<E2> out;
            for (const F3& f : faces_at(v)) {
                if (!o_face(f)) continue;
                E2 uw{{0, 0}};
                int j = 0;
                for (const size_t x : f) {
                    if (x != v) uw[size_t(j++)] = x;
                }
                out.push_back(uw);
            }
            return out;
        };
        const auto front_in_band = [&](const size_t v, const Vector3d& q) {
            for (const E2& uw : front_faces(v)) {
                if (!in_band(q, P(uw[0]), P(uw[1]))) return false;
            }
            return true;
        };
        std::vector<char> pre_out(nv, 0);
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            was[v] = P(v);
            f0[v] = dist(v);
            const bool wall = !m_vertex_attribute[v].on_bbox_faces.empty();
            const int fd = feature_dim_v(v);
            using R = grow_r1253::Role;
            const R rl = grow_r1253::smooth_role(
                3,
                wall,
                fd,
                fd == 0 && anchored_v(v),
                on_front(v),
                contact_to.count(v) > 0,
                on_level_set(v));
            if (rl == R::Wall) {
                ++rs.d_wall;
            } else if (rl == R::Point) {
                ++rs.d_point;
            } else if (rl == R::Contact) {
                role[v] = 3;
                side[v] = 1;
            } else if (rl == R::FrontFeature) {
                ++rs.d_front_feature;
            } else if (rl == R::FrontOff) {
                role[v] = 1;
                side[v] = 1;
                front1[v] = 1;
                ++smooth_contact_n;
            } else if (rl == R::Slide) {
                role[v] = 2;
                if (!front_in_band(v, P(v))) {
                    pre_out[v] = 1;
                    ++rs.d_band_pre;
                }
            } else {
                role[v] = 1;
                side[v] = inO_v(v) ? 1 : 0;
                rs.d_ball += fd == 0; // an anchored tracked point
            }
        }
        m_t_ops_grow_smooth_role = [&](const size_t v) { return v < nv ? int(role[v]) : 0; };
        m_t_ops_grow_side_ok = [&](const size_t v, const Vector3d& p) {
            if (v >= nv || side[v] == 0) return true;
            const bool ok = grow_r1253::side_ok(bx->distance(p), f0[v], fdelta, ftol);
            rs.d_side += ok ? 0 : 1;
            if (!ok || !front1[v]) return ok;
            const bool front_ok = m_t_ops_grow_front_ok(v, was[v], p);
            smooth_contact_band_n += front_ok ? 0 : 1;
            return front_ok;
        };
        std::vector<char> band_refused(nv, 0);
        size_t forb_n = 0, fz_n = 0, fz_ok = 0;
        const auto ftree = forbidden_trees(all_faces(), all_edges(), forb_n);
        const auto out_F = [&](const size_t v, const Vector3d& p) {
            const auto& t = ftree[size_t(std::max(0, band_v(v)))];
            if (!t) return std::numeric_limits<double>::infinity();
            return grow_r1253::out_f(t->squared_dist(p), l_term);
        };
        m_t_ops_grow_front_ok = [&](const size_t v, const Vector3d& x, const Vector3d& q) {
            const double of0 = out_F(v, x), of1 = out_F(v, q);
            for (const E2& uw : front_faces(v)) {
                const Vector3d &pu = P(uw[0]), &pw = P(uw[1]);
                const double lo0 = tri_lo(x, pu, pw), hi0 = tri_hi(x, pu, pw);
                const double lo1 = tri_lo(q, pu, pw), hi1 = tri_hi(q, pu, pw);
                if (grow_r1253::
                        front_move_ok(lo0, hi0, lo1, hi1, of0, of1, fdelta, ftol, fz_n, fz_ok))
                    continue;
                ++rs.d_band;
                if (v < nv) band_refused[v] = 1;
                return false;
            }
            return true;
        };
        r3_c_refused = &rs.d_C;
        r3_removed.clear();
        for (const Tuple& t : get_tets()) {
            m_tet_attribute[t.tid(*this)].m_quality = get_quality(t);
        }
        const OpRules saved_rules = m_op_rules;
        const bool t_ops_was = m_t_ops, frames_on = m_params.debug_output;
        m_op_rules = OpRules::TetWild;
        m_t_ops = true;
        m_params.debug_output = false;
        m_t_ops_grow_smooth_tries = true;
        m_t_ops_grow_slide_tries = true;
        m_t_ops_grow_r1253 = true;
        smooth_all_vertices(1);
        m_t_ops_grow_smooth_tries = false;
        m_t_ops_grow_slide_tries = false;
        m_t_ops_grow_r1253 = false;
        rs.d_rounded = round_all_vertices();
        rs.ur_left = count_unrounded();
        m_params.debug_output = frames_on;
        m_t_ops = t_ops_was;
        m_op_rules = saved_rules;
        m_t_ops_grow_smooth_role = nullptr;
        m_t_ops_grow_side_ok = nullptr;
        m_t_ops_grow_front_ok = nullptr;
        rs.d_accepted = m_smooth_rejects.accepted.load();
        rs.d_pre_inverted = m_smooth_rejects.already_inverted.load();
        rs.d_envelope = m_smooth_rejects.envelope.load();
        rs.d_inverted = m_smooth_rejects.inverted.load();
        rs.d_quality = m_smooth_rejects.quality.load();
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (v < nv && band_refused[v] && P(v) == was[v]) {
                ++rs.d_band_v;
                rs.d_band_v_pre += pre_out[v];
            }
            if (v >= nv || P(v) == was[v]) continue;
            ++rs.d_moved;
            rs.d_moved_front += role[v] == 2;
            const int fd = feature_dim_v(v);
            rs.d_moved_feature += fd == 1 || fd == 2;
            rs.d_moved_point += fd == 0;
        }
        rs.d_off_after = front_off();
        rs.t_smooth = elapsed() - t0;
        logger().info(
            "\t[grow] round {} (R3 of PR 1253, R3d): one smoothing pass, vertices moved {}, of "
            "them sliding on the level set {}, on a tracked curve or surface {}, tracked points "
            "{}; "
            "frozen: the domain wall {}, tracked points {}, front vertices on a curve or a surface "
            "{}; refused: the side rule {}, (C) {}, slide positions by the front rule {} (of them "
            "moves of front vertices off the level set {}; F zone decided {}, accepted {}), "
            "sliding "
            "vertices left in place by it {} (of them with a front face outside the band where the "
            "pass started {}; such sliding vertices {}); the engine: accepted {}, pre-inverted {}, "
            "envelope {}, inverted {}, quality {}; front vertices off the level set by more than "
            "tol {} -> {}; rounding sweep {}, un-rounded left {}; R3d {:.3f} s",
            round,
            rs.d_moved,
            rs.d_moved_front,
            rs.d_moved_feature,
            rs.d_moved_point,
            rs.d_wall,
            rs.d_point,
            rs.d_front_feature,
            rs.d_side,
            rs.d_C,
            rs.d_band,
            smooth_contact_band_n - band1_0,
            fz_n,
            fz_ok,
            rs.d_band_v,
            rs.d_band_v_pre,
            rs.d_band_pre,
            rs.d_accepted,
            rs.d_pre_inverted,
            rs.d_envelope,
            rs.d_inverted,
            rs.d_quality,
            rs.d_off_before,
            rs.d_off_after,
            rs.d_rounded,
            rs.ur_left,
            rs.t_smooth);
    };
    // Front vertices where the pre-condition fails (the take's own test, TAKE_CHECK).
    const auto front_breaking_C = [&]() {
        size_t n = 0;
        for (const Tuple& t : get_vertices()) n += breaks_c(t.vid(*this)) ? 1 : 0;
        return n;
    };
    // The envelopes' reach after R3: each tracked curve edge and tracked surface face, the wall
    // left out, and whether the held collapse tests it: a curve edge with the engine's tags (its
    // tube, tagged_edge_leaves_tube()); a surface face with the stored tracking (m_is_surface_fs,
    // which the held collapse's after-check reads) and an envelope (surface_envelope_for_face()).
    // As 2D's for its curves. The stored state is the engine's, set at load from the tags and
    // carried by the operations, not the tracked features read here.
    const auto envelope_reach = [&](RemeshStats& rs) {
        for (const E2& ab : all_edges()) {
            const int fe = feature_e(ab[0], ab[1]);
            if (feature_dim[size_t(fe)] != 1) continue;
            bool on_wall = false;
            for (const F3& f : faces_at_edge(ab[0], ab[1])) on_wall = on_wall || wall_f(f);
            if (on_wall) continue;
            ++rs.env_edges;
            if (!m_track_feature_edges ||
                !m_feature_edge_attribute[eid_of(ab[0], ab[1])].is_tagged())
                ++rs.env_untested[fe];
        }
        for (const F3& f : all_faces()) {
            const int ff = feature_f(f);
            if (feature_dim[size_t(ff)] != 2 || wall_f(f)) continue;
            ++rs.env_faces;
            const FaceAttributes& at = m_face_attribute[fid_of(f)];
            if (!at.m_is_surface_fs || !surface_envelope_for_face(f, at)) ++rs.env_untested[ff];
        }
    };
    // The worst AMIPS of the mesh. get_quality() is its cube (the engine's energy, which the
    // collapse and swap rules compare); the log gives AMIPS itself (3 on a regular tet), as 2D's
    // gives AMIPS2D_energy(). MEASURED (runs3d_grow_12-14/s4, plain_point): the logged 2827 was
    // 14.14 cubed, AMIPS from the positions.
    const auto worst_amips = [&]() {
        double q = 0.;
        for (const size_t tid : all_tids()) q = std::max(q, get_quality(oriented_tet_vids(tid)));
        return std::cbrt(q);
    };
    // CANDU_REMESH_1253: PR 1253's remesh_r3(), its order (grow_r1253::run_order()): R3a, R3b,
    // the quality step, R3c, R3d, the end of R3 (c_stale), the orientation check, the (C) count.
    // Its after-R3 splits are not brought (see the switch). The op dump (od_ev) as today's.
    const auto remesh_r3_1253 = [&](RemeshStats& rs) {
        od_ev("-", 0, -1, "end-of-growth");
        r3_begin();
        const auto refresh_quality = [&]() {
            for (const Tuple& t : get_tets()) {
                m_tet_attribute[t.tid(*this)].m_quality = get_quality(t);
            }
        };
        std::array<long, size_t(CollapseReject::COUNT)> rej0{};
        grow_r1253::Order order;
        order.split = [&]() {
            double t0 = elapsed();
            r3_c_refused = &rs.a_C;
            rs.splits = r3a_split();
            rs.t_a = elapsed() - t0;
            logger().info(
                "\t[grow] round {} (R3 of PR 1253) R3a split: splits {}, refused by (C) {}",
                round,
                rs.splits,
                rs.a_C);
        };
        order.collapse = [&]() {
            refresh_quality();
            for (size_t i = 0; i < rej0.size(); ++i) rej0[i] = m_collapse_reject[i].load();
            const double t0 = elapsed();
            fd_phase = 1;
            r3b_collapse(rs);
            fd_phase = 0;
            rs.t_b = elapsed() - t0;
            logger().info(
                "\t[grow] round {} (R3 of PR 1253) R3b collapse: collapses {}, refused: flat {}, "
                "O-alone {}, off-O {}, O-branch {}, O-bend {}, band {}, O-link {}, join {}, rule-V "
                "{}, (C) {}",
                round,
                rs.collapses,
                rs.c_flat,
                rs.c_o_alone,
                rs.c_off_o,
                rs.c_o_branch,
                rs.c_o_bend,
                rs.c_band,
                rs.c_o_link,
                rs.c_join,
                rs.c_rule_v,
                rs.c_C);
        };
        order.quality = [&]() {
            refresh_quality();
            r3q_ops_1253();
            std::string by;
            for (size_t i = 0; i < rej0.size(); ++i) {
                const long d = m_collapse_reject[i].load() - rej0[i];
                if (d != 0)
                    by += fmt::format(
                        "{}{} {}",
                        by.empty() ? "" : ", ",
                        collapse_reject_name(CollapseReject(i)),
                        d);
            }
            logger().info(
                "\t[grow] round {} (R3 of PR 1253): the engine's collapse refusals in R3b and the "
                "quality step, by reason: {}",
                round,
                by.empty() ? "none" : by);
        };
        order.swap = [&]() {
            const double t0 = elapsed();
            fd_phase = 2;
            r3c_swap(rs);
            fd_phase = 0;
            rs.t_c = elapsed() - t0;
            logger().info(
                "\t[grow] round {} (R3 of PR 1253) R3c swap: edge swaps {}, face swaps {}, "
                "refused: "
                "tracked {}, O {}, (C) {}",
                round,
                rs.swaps,
                rs.face_swaps,
                rs.s_tracked,
                rs.s_o,
                rs.s_C);
        };
        order.smooth = [&]() {
            fd_phase = 3;
            r3d_smooth_1253(rs);
            fd_phase = 0;
        };
        order.end = [&]() {
            r3_end();
            od_ev("-", 0, -1, "remeshing");
            for (const Tuple& t : get_vertices()) { // PR 1253's r3_end(): brk_c against a reading
                const size_t v = t.vid(*this);
                rs.c_stale += (breaks_c(v) ? 1 : 0) != (v < brk_c.size() ? brk_c[v] : 0);
            }
            envelope_reach(rs);
            oriented_from = 0;
            const bool oriented = positively_oriented(round, 0);
            if (!oriented) stopped = true;
            rs.c_after = front_breaking_C();
            logger().info(
                "\t[grow] round {} (R3 of PR 1253) end: orientation check {}, (C) state stale {}, "
                "front vertices breaking (C) {}; after-R3 splits: not run (they read PR 1253's "
                "exit check)",
                round,
                oriented ? "passed" : "failed",
                rs.c_stale,
                rs.c_after);
        };
        grow_r1253::run_order(order);
    };
    const auto remesh_r3 = [&](RemeshStats& rs) {
        if (r1253) {
            remesh_r3_1253(rs);
            return;
        }
        od_ev("-", 0, -1, "end-of-growth");
        r3_begin();
        {
            std::vector<FrontTri> g;
            for (const F3& f : all_faces())
                if (front_face(f)) g.push_back(front_tri(f, f[0], P(f[0])));
            front_F = front_envelope(g, front_F_eps);
        }
        logger().info(
            "\t[grow] round {} (R3): the envelope of the front faces where the remeshing starts, "
            "width {:.6g} = {:.6g} l (CANDU_ENV_L {}); of the front faces at the vertex before, "
            "width {:.6g} = {:.6g} l",
            round,
            front_F_eps,
            front_F_eps / l_term,
            env_l_switch,
            front_b_eps,
            front_b_eps / l_term);
        const auto worst_log = [&]() {
            return rlog ? worst_amips() : std::numeric_limits<double>::quiet_NaN();
        };
        rs.q_start = worst_log();
        r1_io_count(true); // Task K-3, log only
        double t0 = elapsed();
        rs.splits = r3a_split();
        rs.t_a = elapsed() - t0;
        if (frames) write_debug_frame(fmt::format("r{}S1_split", round));
        rs.q_a = worst_log();
        if (!redo_vs.empty() && u_redo_split) { // CANDU_REDO=1: the splits alone
            r1_io_count(false);
            r3_end();
            od_ev("-", 0, -1, "remeshing");
            front_F.reset();
            return;
        }
        p1_free(round, "R3a (length splits)"); // Task RC1, measure only
        // The stored quality the engine's AMIPS rule reads, fresh (r3b_collapse()); the engine's
        // collapse refusals in R3b, by reason.
        const auto refresh_quality = [&]() {
            for (const Tuple& t : get_tets()) {
                m_tet_attribute[t.tid(*this)].m_quality = get_quality(t);
            }
        };
        std::array<long, size_t(CollapseReject::COUNT)> rej0{};
        refresh_quality();
        for (size_t i = 0; i < rej0.size(); ++i) rej0[i] = m_collapse_reject[i].load();
        t0 = elapsed();
        fd_phase = 1;
        r3b_collapse(rs);
        fd_phase = 0;
        if (frames) write_debug_frame(fmt::format("r{}S2_collapse", round));
        rs.t_b = elapsed() - t0;
        rs.q_b = worst_log();
        p1_free(round, "R3b (length collapses)"); // Task RC1, measure only
        p1_free(round, "the quality step"); // Task RC1, measure only
        {
            std::string by;
            for (size_t i = 0; i < rej0.size(); ++i) {
                const long d = m_collapse_reject[i].load() - rej0[i];
                if (d != 0)
                    by += fmt::format(
                        "{}{} {}",
                        by.empty() ? "" : ", ",
                        collapse_reject_name(CollapseReject(i)),
                        d);
            }
            logger().info(
                "\t[grow] round {} (R3b): the engine's collapse refusals in R3b, by reason: {}",
                round,
                by.empty() ? "none" : by);
        }
        t0 = elapsed();
        fd_phase = 2;
        r3c_swap(rs);
        fd_phase = 0;
        if (frames) write_debug_frame(fmt::format("r{}S3_swap", round));
        rs.t_c = elapsed() - t0;
        rs.q_c = worst_log();
        p1_free(round, "R3c (swaps)"); // Task RC1, measure only
        fd_phase = 3;
        r3d_smooth(rs);
        fd_phase = 0;
        if (frames) write_debug_frame(fmt::format("r{}S4_smooth", round));
        if (rlog) { // Task RC1, measure only: after remeshing
            const std::array<size_t, 3> c = p1_free(round, "R3d (smoothing)");
            logger().info(
                "\t[grow] RULE1 round {} after remeshing: label-2 simplices that no tet of O has "
                "as a face: faces {}, "
                "edges {}, vertices {}",
                round,
                c[0],
                c[1],
                c[2]);
        }
        r1_io_count(false); // Task K-3, log only
        r3_end();
        od_ev("-", 0, -1, "remeshing");
        front_F.reset();
        logger().info(
            "\t[grow] round {} (R3): the rule on the front, eps = l / 4 = {:.6g}: collapses of "
            "front vertices admitted {}, refused off a front edge {}, by (a) {}, by (b) {}; "
            "smoothing moves of front vertices refused by the rule on f {}, by (a) {}, by (b) {}; "
            "front vertices smoothed {}",
            round,
            front_eps,
            rs.c_env_ok,
            rs.c_front,
            rs.c_env_a,
            rs.c_env_b,
            rs.d_env_f,
            rs.d_env_a,
            rs.d_env_b,
            rs.d_moved_front);
        envelope_reach(rs);
        oriented_from = 0;
        if (!positively_oriented(round, 0)) stopped = true;
        rs.c_after = front_breaking_C();
    };
    // The round's log after R3: the front's f / delta, edge length / (l s), the worst AMIPS, and
    // the simplices of O (of I) with a face outside O (outside I), which must be none. As 2D's.
    const auto remesh_state = [&]() {
        double fmin = std::numeric_limits<double>::infinity(), fmax = -fmin, lmin = fmin,
               lmax = -fmin, qmax = 0.;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!on_front(v)) continue;
            fmin = std::min(fmin, dist(v) / fdelta);
            fmax = std::max(fmax, dist(v) / fdelta);
        }
        size_t open = 0;
        const auto lab_v = [&](const size_t v) { return m_vertex_extra[v].label; };
        const auto lab_e = [&](const size_t a, const size_t b) {
            return m_edge_attribute[eid_of(a, b)].label;
        };
        const auto lab_f = [&](const F3& f) { return m_face_extra[fid_of(f)].label; };
        // a face of a simplex with label l: in O if l != 0, in I if l == 1
        const auto under = [](const int l, const int lf) {
            return l == 0 || (lf != 0 && (l != 1 || lf == 1));
        };
        for (const E2& ab : all_edges()) {
            const double r = (P(ab[0]) - P(ab[1])).norm() / (m_params.l * sizing(ab[0], ab[1]));
            lmin = std::min(lmin, r);
            lmax = std::max(lmax, r);
            const int l = lab_e(ab[0], ab[1]);
            open += !under(l, lab_v(ab[0])) || !under(l, lab_v(ab[1]));
        }
        for (const F3& f : all_faces()) {
            const int l = lab_f(f);
            for (const auto& [x, y] : edges_of_face(f)) open += !under(l, lab_e(x, y));
        }
        for (const size_t tid : all_tids()) {
            qmax = std::max(qmax, std::cbrt(get_quality(oriented_tet_vids(tid)))); // AMIPS
            const int l = m_tet_attribute[tid].label;
            for (const F3& f : faces_of(sorted_tet(tid))) open += !under(l, lab_f(f));
        }
        return fmt::format(
            "front f/delta {:.4f} to {:.4f}, edge length / (l s) {:.4g} to {:.4g}, worst AMIPS "
            "{:.4g}, simplices of O or of I with a face outside it {} (must be 0)",
            fmin,
            fmax,
            lmin,
            lmax,
            qmax,
            open);
    };
    struct ExitFront
    {
        size_t edges = 0, faces = 0, verts = 0; // front simplices tested
        size_t e_fail = 0, f_fail = 0, v_fail = 0; // failing
        size_t v_beyond = 0; // log only: the front vertices that are beyond
        // Log only: every front vertex that fails the front part of the exit test, by its clause:
        // beyond (the v_beyond counted), or not beyond with a gap cut due (v_fail - v_beyond).
        // Complete, in vertex order; the log line after the test prints them all.
        std::vector<size_t> beyond_vs, due;
        // The front vertices on dOmega; of them, failing; exempt, that is, inside and not failing;
        // of the exempt, those with every tet at them in O. A pass says nothing of f at the exempt
        // ones, so their number is reported.
        size_t dom = 0, dom_fail = 0, dom_exempt = 0, dom_full = 0;
    };
    // The exit test's clauses on the front (main.tex, Implementation): "every front vertex lies
    // within the vertex tolerance of the target level set, unless it lies inside the level set,
    // no gap cut is due at it ..., and the local growth operation at it changes nothing (at the
    // end of a round this follows from the previous condition, lem:queue, and need not be
    // tested); no tested point of the front (the front vertices, and optionally the midpoints of
    // the front edges or the centroids of the front faces) has f > delta + max_tol; and the round
    // deferred no local growth operation to a later round, that is, no gap cut is due at a front
    // vertex at the end of the round". A gap cut is due at v when a breaking simplex of St(v) is
    // not smaller than l (breaks_c()). So a front vertex fails when it is beyond or a gap cut is
    // due at it; a tested midpoint or centroid fails when f > delta + max_tol there. settle_mark
    // "edge" tests the midpoints of the front edges, "face" the centroids of the front faces, those
    // of the edges and faces of O on dOmega among them (the comment at I0). No excuse, no split, no
    // change of the sizing.
    const auto exit_front = [&]() {
        ExitFront x;
        // f > delta + max_tol at the mean of the vertices of a front edge or face, exact.
        const auto past_max_tol = [&](const std::vector<size_t>& vs) {
            Vector3r m(Rational(0), Rational(0), Rational(0));
            for (const size_t v : vs) {
                const Vector3r p = m_vertex_attribute[v].pos();
                for (int i = 0; i < 3; ++i) m[i] = m[i] + p[i];
            }
            for (int i = 0; i < 3; ++i) m[i] = m[i] / Rational(double(vs.size()));
            return grow_exact::f_gt(I0.sq_dist(m), cp.delta + cp.max_tol);
        };
        const auto front_at = [&](const std::vector<size_t>& ts) {
            for (const size_t t : ts)
                if (band_t(t) < 0) return true;
            return false;
        };
        for (const E2& e : (settle_level == 1 ? all_edges() : std::vector<E2>{})) {
            if (band_e(e[0], e[1]) < 0) continue;
            const std::vector<F3> fs = faces_at_edge(e[0], e[1]);
            if (!front_at(tids_at_edge(e[0], e[1])) && std::none_of(fs.begin(), fs.end(), wall_f))
                continue;
            ++x.edges;
            x.e_fail += past_max_tol({e[0], e[1]});
        }
        for (const F3& f : (settle_level == 2 ? all_faces() : std::vector<F3>{})) {
            if (band_f(f) < 0 || !(front_at(tids_at_face(f)) || wall_f(f))) continue;
            ++x.faces;
            x.f_fail += past_max_tol({f[0], f[1], f[2]});
        }
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!on_front(v)) continue;
            ++x.verts;
            const bool out = beyond(v);
            const bool fails = out || breaks_c(v);
            x.v_beyond += out;
            x.v_fail += fails;
            if (out) x.beyond_vs.push_back(v);
            if (fails && !out) x.due.push_back(v);
            if (!vertex_is_on_domain_boundary(v)) continue;
            ++x.dom;
            x.dom_fail += fails;
            if (fails || vf(v).side != grow_exact::Side::Inside) continue;
            ++x.dom_exempt;
            x.dom_full += !front_at(tids_at(v));
        }
        return x;
    };
    // DIAG_NO_FOLD_CLAIM, log only: the folds (count_folds(), domain boundary read), their
    // distance to the forbidden simplices (of band 1 by the tags: tets by their faces, faces,
    // edges, vertices; midpoint of the fold edge), the fold edges not there after this round's
    // Growth phase, and the front vertices whose last claim the fold test refused.
    std::set<E2> nf_growth_folds;
    const auto nf_tally = [&](const size_t rnd, const char* when, const bool at_growth) {
        std::vector<std::array<size_t, 3>> ff;
        const size_t nfold = count_folds(&ff, true).folds;
        std::vector<E2> fe;
        for (size_t i = 0; i + 1 < ff.size(); i += 2) {
            std::vector<size_t> c;
            for (const size_t v : ff[i])
                if (std::find(ff[i + 1].begin(), ff[i + 1].end(), v) != ff[i + 1].end())
                    c.push_back(v);
            if (c.size() == 2) fe.push_back(ekey(c[0], c[1]));
        }
        const auto X = [&](const size_t v) -> Eigen::Vector3d {
            return m_vertex_attribute[v].m_posf;
        };
        std::vector<std::array<size_t, 3>> ftri;
        std::vector<E2> fseg;
        std::vector<size_t> fpt;
        if (!fe.empty()) {
            for (const size_t tid : all_tids())
                if (!allowed_tet_k(0, tid))
                    for (const F3& f : faces_of(sorted_tet(tid))) ftri.push_back(f);
            for (const F3& f : all_faces())
                if (!allowed_face_k(0, f)) ftri.push_back(f);
            for (const E2& e : all_edges())
                if (!allowed_edge_k(0, e[0], e[1])) fseg.push_back(e);
            for (const Tuple& t : get_vertices())
                if (!allowed_vertex_k(0, t.vid(*this))) fpt.push_back(t.vid(*this));
        }
        size_t far = 0, fresh = 0;
        for (const E2& e : fe) {
            const Eigen::Vector3d q = 0.5 * (X(e[0]) + X(e[1]));
            double d = std::numeric_limits<double>::infinity();
            for (const auto& f : ftri)
                d = std::min(d, (nf_closest_tri(q, X(f[0]), X(f[1]), X(f[2])) - q).norm());
            for (const E2& g : fseg)
                d = std::min(d, (nf_closest_tri(q, X(g[0]), X(g[1]), X(g[1])) - q).norm());
            for (const size_t v : fpt) d = std::min(d, (X(v) - q).norm());
            far += d > 2 * l_term;
            fresh += !nf_growth_folds.count(e);
        }
        if (at_growth) nf_growth_folds = std::set<E2>(fe.begin(), fe.end());
        size_t nfront = 0, nin = 0, nin_ref = 0, nfail = 0, nfail_ref = 0;
        std::string fail_list;
        size_t nref_many = 0, nref_max = 0, nref_at = 0;
        for (const auto& [v, c] : nf_nref) {
            nref_many += c > 1;
            if (c > nref_max) nref_max = c, nref_at = v;
        }
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!on_front(v)) continue;
            ++nfront;
            const bool ref = nf_last.count(v) > 0;
            if (vf(v).side == grow_exact::Side::Inside) {
                ++nin;
                nin_ref += ref;
            }
            const bool by = beyond(v), gd = !by && breaks_c(v);
            if (by || gd) {
                ++nfail;
                nfail_ref += ref;
                if (fail_list.size() < 600) {
                    const auto it = nf_nref.find(v);
                    fail_list += fmt::format(
                        " [v{} at {:.4g} {:.4g}{}: {}{}, refused {} times, last claim refused {}]",
                        v,
                        m_vertex_attribute[v].m_posf[0],
                        m_vertex_attribute[v].m_posf[1],
                        fmt::format(" {:.4g}", m_vertex_attribute[v].m_posf[2]),
                        by ? "beyond" : "gap cut due",
                        vf(v).side == grow_exact::Side::Inside ? ", inside" : "",
                        it == nf_nref.end() ? 0 : it->second,
                        ref ? "yes" : "no");
                }
            }
        }
        logger().info(
            "\t[grow] round {} NOFOLD {} (DIAG_NO_FOLD_CLAIM {}): claims tried {}, refused by the "
            "fold test {} (both since the run's start); fold edges {} (pairs {}), farther than 2 l "
            "from the forbidden simplices {}, not fold edges after this round's Growth phase {}; "
            "front vertices {}, inside {}, inside with the last claim refused by the fold test {}, "
            "failing the exit test {}, of them with the last claim refused by the fold test {}; "
            "vertices refused at "
            "least once {}, more than once {}, most refusals at one vertex {} (v{}); failing:{}",
            rnd,
            when,
            nf_on ? "on" : "off",
            nf_tried,
            nf_refused,
            nfold,
            fe.size(),
            far,
            at_growth ? std::string("-") : std::to_string(fresh),
            nfront,
            nin,
            nin_ref,
            nfail,
            nfail_ref,
            nf_nref.size(),
            nref_many,
            nref_max,
            nref_at,
            fail_list);
    };
    // CANDU_SIZE_INPUT=1 (prototype; unset = no change; Uday 12-26): the sizing
    // field starts from the input mesh: at every vertex, the scalar at which its longest edge is
    // just not split. So the remeshing splits an edge for its length only where the front asked for
    // a finer mesh. Why: clipped
    // screw out, 2550 tets: the first remeshing split every edge longer than 4/3 l in the whole box, 6662
    // splits, 24966 tets, and every later pass went over all of them.
    const bool u_s0 = u_env("CANDU_SIZE_INPUT", 0) != 0;
    if (u_s0)
        for (const Tuple& t : get_edges()) {
            const size_t a = t.vid(*this), b = t.switch_vertex(*this).vid(*this);
            const double x =
                1.000001 * std::sqrt((P(a) - P(b)).squaredNorm() / m_params.splitting_l2);
            for (const size_t v : {a, b})
                m_vertex_attribute[v].m_sizing_scalar =
                    std::max(m_vertex_attribute[v].m_sizing_scalar, x);
        }
    {
        double smin = std::numeric_limits<double>::infinity(), smax = 0;
        for (const Tuple& t : get_vertices()) {
            smin = std::min(smin, m_vertex_attribute[t.vid(*this)].m_sizing_scalar);
            smax = std::max(smax, m_vertex_attribute[t.vid(*this)].m_sizing_scalar);
        }
        logger().info(
            "\t[grow] R3: target length l {:.6g} ({:.4g} delta, {:.4g} l_k), sizing "
            "scalars s {:.4g} to {:.4g}; split at >= {:.4g} l s, collapse below {:.4g} l s; the "
            "feature tubes {}",
            m_params.l,
            m_params.l / fdelta,
            m_params.l / l_term,
            smin,
            smax,
            std::sqrt(m_params.splitting_l2) / m_params.l,
            std::sqrt(m_params.collapsing_l2) / m_params.l,
            m_track_feature_edges ? "on" : "off (no curve is held in a tube)");
    }
    init_vertex_order();
    // Log only: I_{<k} as the labels give it now. Its number of components, V - E + F and the
    // number of vertices on no triangle of it with other than two of its edges (ends and junctions
    // of its curves) are the input's for the whole run (the comment at lk_low_f()); lk_low_bad
    // counts the rounds where they are not (must be 0). len: of its edges on no triangle of it;
    // area: of its triangles.
    struct LkLow
    {
        size_t v = 0, e = 0, f = 0, comp = 0, ends = 0;
        double len = 0, area = 0;
        bool same_topology(const LkLow& o) const
        {
            return comp == o.comp && ends == o.ends && v + f + o.e == o.v + o.f + e;
        }
    };
    const auto lk_low_state = [&]() {
        LkLow r;
        std::map<size_t, std::vector<size_t>> adj;
        std::set<size_t> on_f;
        std::set<E2> e_f;
        for (const F3& f : all_faces()) {
            if (!lk_low_f(f)) continue;
            ++r.f;
            r.area += 0.5 * (P(f[1]) - P(f[0])).cross(P(f[2]) - P(f[0])).norm();
            on_f.insert(f.begin(), f.end());
            for (const E2& e : edges_of_face(f)) e_f.insert(e);
        }
        for (const E2& e : all_edges()) {
            if (!lk_low_e(e)) continue;
            ++r.e;
            if (!e_f.count(e)) r.len += (P(e[0]) - P(e[1])).norm();
            adj[e[0]].push_back(e[1]);
            adj[e[1]].push_back(e[0]);
        }
        r.v = adj.size();
        std::set<size_t> seen;
        for (const auto& [v, ys] : adj) {
            r.ends += ys.size() != 2 && !on_f.count(v);
            if (!seen.insert(v).second) continue;
            ++r.comp;
            std::vector<size_t> stack{v};
            while (!stack.empty()) {
                const size_t x = stack.back();
                stack.pop_back();
                for (const size_t y : adj[x])
                    if (seen.insert(y).second) stack.push_back(y);
            }
        }
        return r;
    };
    const LkLow lk_low0 = lk_low_state();
    size_t lk_low_bad = 0;
    // Log only: the tracked complexes as the faces give them now, each tracked
    // surface (by its feature) and each bounding-box face (by its id) with its number of
    // components and V - E + F; CUTS1 counts those that differ from the start (must be 0). Why:
    // under the rules tracked and box triangles are split, which keeps them (comment at
    // cu_split_f()); this checks it as ILOW checks I_{<k}.
    const auto cu_tc_state = [&]() {
        std::map<std::string, std::vector<F3>> groups;
        for (const F3& f : all_faces()) {
            const int fd = feature_f(f);
            if (feature_dim[size_t(fd)] == 2)
                groups[fmt::format("surface {}", feature_names[size_t(fd)])].push_back(f);
            for (const auto b : wmtk::set_intersection(
                     wmtk::set_intersection(
                         m_vertex_attribute[f[0]].on_bbox_faces,
                         m_vertex_attribute[f[1]].on_bbox_faces),
                     m_vertex_attribute[f[2]].on_bbox_faces))
                groups[fmt::format("box {}", b)].push_back(f);
        }
        std::map<std::string, std::array<long, 2>> r; // components, V - E + F
        for (const auto& [name, fs] : groups) {
            std::map<size_t, size_t> up;
            std::set<E2> es;
            const auto root = [&](size_t v) {
                while (up[v] != v) v = up[v] = up[up[v]];
                return v;
            };
            for (const F3& f : fs) {
                for (const size_t v : f) up.emplace(v, v);
                for (const E2& e : edges_of_face(f)) es.insert(e);
                up[root(f[1])] = root(f[0]);
                up[root(f[2])] = root(f[0]);
            }
            long comp = 0;
            for (const auto& [v, u] : up) comp += root(v) == v;
            r[name] = {{comp, long(up.size()) - long(es.size()) + long(fs.size())}};
        }
        return r;
    };
    const auto cu_tc0 = cu_tc_state();
    std::set<size_t> u_waited_prev; // DIAGNOSTIC CANDIDATE U: the vertices that waited last round
    logger().info(
        "\t[grow] CANDU switches: n {}, LOCAL {}, ONECUT {}, WAIT {}, CUTWHEN {}",
        u_n,
        int(u_local),
        int(u_onecut),
        int(u_wait),
        u_cutwaited ? "waited" : "first");
    for (round = 1; round <= max_rounds; ++round) {
        const double t_round = elapsed();
        if (rlog && !lk_low_state().same_topology(lk_low0)) ++lk_low_bad;
        n3_made.clear(); // Task N-3, log only
        n3_in_growth = rlog;
        // The round's R3 counts.
        RemeshStats rs;
        bool round_stop = false; // the exit test passed: G after Growth, quality after R3
        double t_r3 = 0;
        // DIAGNOSTIC CANDIDATE U: the round's counts, as 2D's.
        struct UCounts
        {
            size_t front0 = 0, passes = 0, gap = 0, gap_max_pass = 0, gap_max_round = 0,
                   gap_new = 0, listed = 0, ch = 0, no = 0, waited = 0, waited_due = 0, off = 0,
                   op_cuts = 0, ops_over_list = 0, ops_over_front0 = 0;
            double t_growth = 0;
        } u;
        std::map<size_t, size_t> u_gap_round;
        std::set<size_t> u_waited_now, u_changed_now;
        // SCRATCH 12-19 night, measurement only: the growth and exit-check times.
        double tl_grow = 0, tl_exit = 0;
        // The cut tests kept from earlier rounds stay: an answer is kept with the ids of its
        // simplex's vertices (vf()), and a vertex gets a new id whenever its position is not the
        // one the id was given for, so a kept answer is read only where every vertex of the
        // simplex is where it was when the test ran, and the test reads those positions, f^2
        // there and the constants cp alone. A simplex split or removed by the remeshing is not
        // asked again under its vertices unless they are again a simplex, at the same positions,
        // with the same answer. Only the answers of simplices with a vertex no longer in the mesh
        // are dropped, to bound the memory. Why: the remeshing leaves most front vertices where
        // they were, and each round's offset growth operations ask the same tests on their stars
        // again.
        const auto gone = [&](const auto& vs) {
            for (const size_t v : vs)
                if (v >= vert_capacity() || !tuple_from_vertex(v).is_valid(*this)) return true;
            return false;
        };
        for (auto it = cu_e_memo.begin(); it != cu_e_memo.end();)
            it = gone(it->first) ? cu_e_memo.erase(it) : std::next(it);
        for (auto it = cu_t_memo.begin(); it != cu_t_memo.end();)
            it = gone(it->first) ? cu_t_memo.erase(it) : std::next(it);
        std::vector<size_t> F; // the front vertices at the round's start
        for (const Tuple& t : get_vertices())
            if (on_front(t.vid(*this))) F.push_back(t.vid(*this));
        size_t batches = 0;
        od_round = round;
        if (round == 1) od_ev("Q1", 0, -1, "start");
        TakeStats st;
        std::vector<size_t> claimed_vs;
        size_t q1_takes = 0, q1_after_q2 = 0, q2_takes = 0;
        // CANDU_NO_QUEUE_NEW: the kinds of the vertices made in this Growth phase (tv_note()).
        // Log only: (a) insertions into queue1 of a front vertex made by a cut of an offset growth
        // operation (skipped with the switch, made without it); (b) takes from queue1 or queue2 at
        // such a vertex (0 with the switch); (c) takes at a vertex made by an edge split of a gap
        // cut; (d) tv_made_cut, tv_made_gap.
        tv_kind.clear();
        tv_made_cut = tv_made_gap = 0;
        const size_t tv_vcap0 = vert_capacity(); // log only: all vertices made, for the sum
        size_t tv_skipped = 0, tv_takes_cut = 0, tv_takes_gap = 0;
        const auto tv_take = [&](const size_t s) {
            tv_takes_cut += tv_is(s, 1);
            tv_takes_gap += tv_is(s, 2);
        };
        std::set<size_t> q2_pushed, q2_no_restore;
        {
            // "The loop takes the vertices of Q1, and those of Q2, by the smallest f first,
            // compared exactly through f^2, which is rational at a vertex, then by the vertex
            // index" (main.tex, Implementation).
            using Key = std::pair<Rational, size_t>; // (f^2, index)
            const auto key = [&](const size_t v) { return Key{f2(v), v}; };
            const auto before = [](const Key& x, const Key& y) {
                return grow_exact::f_order_less(
                    x.first,
                    int64_t(x.second),
                    y.first,
                    int64_t(y.second));
            };
            std::set<Key, decltype(before)> queue1(before), queue2(before);
            // The gap cuts made at each vertex taken from Q2 in the round, and the longest edge
            // at it when it was first taken (the log line after the round).
            std::map<size_t, std::pair<size_t, double>> gap_cuts_at;
            for (const size_t v : F) queue1.insert(key(v));
            std::vector<size_t> pre_ring;
            size_t pre_vcap = 0;
            const auto note_pre = [&](const size_t s) {
                pre_ring = link(s);
                pre_ring.push_back(s);
                pre_vcap = vert_capacity();
                if (kc_on) kc_vs.insert(pre_ring.begin(), pre_ring.end());
            };
            const auto after_take =
                [&](const size_t s, const size_t splits0, const bool fill = true) {
                    ++batches;
                    stopped = !positively_oriented(round, batches);
                    if (!fill) return; // CANDU_ONEPASS
                    // After an operation (or a gap cut and an operation) at s that changed the mesh
                    // or O: "insert in queue Q1 the front vertices in the closed stars of s, of the
                    // vertices of Lk(s) before the operation, and of the vertices that the
                    // operation made"; after a vertex of Q2, Lk(s) is read before the gap cut
                    // (main.tex, Implementation). pre_ring holds s and Lk(s) as note_pre() read
                    // them; the vertices made have indices from pre_vcap on. Q2 is left as it is.
                    // Nothing is inserted after an operation that changed nothing.
                    if (claimed_vs.empty() && st.splits() == splits0) return;
                    std::vector<size_t> w = pre_ring;
                    w.push_back(s);
                    for (size_t v = pre_vcap; v < vert_capacity(); ++v)
                        if (tuple_from_vertex(v).is_valid(*this)) w.push_back(v);
                    const auto put = [&](const size_t x) {
                        if (!on_front(x)) return;
                        if (tv_is(x, 1)) { // made by a cut of an offset growth operation
                            ++tv_skipped;
                            if (u_noqnew) return; // CANDU_NO_QUEUE_NEW
                        }
                        queue1.insert(key(x));
                    };
                    for (const size_t x : w) {
                        put(x);
                        for (const size_t y : get_one_ring_vids_for_vertex(x)) put(y);
                    }
                };
            const auto take_no_split = [&](const size_t s) {
                claimed_vs.clear();
                const size_t splits0 = st.splits();
                note_pre(s);
                const bool ft_took = take(s, st, TAKE_NO_SPLIT, claimed_vs);
                if (!ft_took) return false;
                if (q2_pushed.count(s)) q2_no_restore.insert(s);
                if (!claimed_vs.empty() || st.splits() != splits0)
                    od_ev("Q1", batches + 1, long(s), "operation");
                after_take(s, splits0);
                return true;
            };
            // "For each s in Q1 ... check if the pre-condition is satisfied. If yes, perform the
            // local growth operation and, if it changed the mesh or O, insert in queue Q1 [the
            // three sets]. If not, insert the vertex s in queue Q2. Keep repeating until Q1 is
            // empty" (main.tex, Implementation). Q1 is taken by the queue key, a vertex off the
            // front dropped. thm:round-ends proves that a round ends (d <= 3); more than 100 x the
            // vertex slots taken from Q1 in one round contradicts it and throws.
            size_t q1_pops = 0, r2_passes = 0;
            // CANDU_QUEUE_RULE=1 (unset = no change; Uday 12-26): Growth
            // takes a front vertex, from either queue or in a sweep of max_tol cuts, only if it is
            // not on the level set (within tau) or a front edge or triangle at it is past max_tol.
            // Why: clipped screw out, from round 5 on no front triangle is past max_tol after the
            // remeshing, then the first step of the next round claims the cells across the grooves
            // again (75 triangles past max_tol, up to 44 tau) and the sweeps cut at the same 50
            // places in every round. Value 2: a front vertex on the level set is never taken from a
            // queue; what is past max_tol at it is left to the max_tol cuts, whose sweep still
            // visits it. Why: clipped screw out, one cut at a time, value 1: 27 operations per
            // max_tol cut, claims at finished vertices among them.
            const auto qr_takes = [&](const size_t s, const bool queue = false) {
                if (kc_on && s < kc_v0 && !kc_zone.count(s) &&
                    (!kc_wide || vf(s).side == grow_exact::Side::OnLevelSet))
                    return false; // CANDU_KEEP_CUT
                if (vf(s).side != grow_exact::Side::OnLevelSet) {
                    if (kc_wide && s < kc_v0) kc_took.insert(s);
                    return true;
                }
                if (queue && u_qr == 2) return false;
                for (const F3& f : front_faces_at(s)) {
                    if (cu_tri(f).rule > 1) return true;
                    for (const E2& e : edges_of_face(f))
                        if ((e[0] == s || e[1] == s) && cu_eclause(e) > 1) return true;
                }
                return false;
            };
            size_t qr_left = 0;
            const auto drain_q1 = [&]() {
                while (!queue1.empty() && !stopped) {
                    if (++q1_pops > 100 * vert_capacity())
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: round {}: queue1 popped {} times, more than "
                            "100 x the {} vertices (thm:round-ends says a round ends)",
                            round,
                            q1_pops,
                            vert_capacity());
                    const size_t s = queue1.begin()->second;
                    queue1.erase(queue1.begin());
                    if (!on_front(s)) continue;
                    if (u_qr && !qr_takes(s, true)) {
                        ++qr_left;
                        continue;
                    }
                    tv_take(s);
                    // A beyond front vertex is taken as every other: the offset growth operation at
                    // it cuts, then gives up (take()).
                    if (take_no_split(s)) {
                        ++q1_takes;
                        q1_after_q2 += q2_takes > 0;
                        continue;
                    }
                    if (u_thenq1 && r2_passes > 0)
                        continue; // CANDU_ONEPASS 2: nothing happens to it
                    queue2.insert(key(s));
                    q2_pushed.insert(s);
                }
            };
            const auto drain = [&]() { drain_q1(); };
            const auto drain_e = [&]() {
                drain();
                return;
            };
            size_t r1_passes = 0, n_restored = 0, n_nothing = 0;
            std::string per_r1 = "-";
            // DIAGNOSTIC CANDIDATE U: the Growth phase (the comment at u_n) in place of the two
            // queues: n passes, each vertex taken at most once per part, nothing put back.
            const auto u_front = [&]() {
                std::vector<Key> L;
                for (const Tuple& t : get_vertices()) {
                    const size_t v = t.vid(*this);
                    if (on_front(v)) L.push_back(key(v));
                }
                std::sort(L.begin(), L.end(), before);
                return L;
            };
            const auto u_batch = [&]() {
                ++batches;
                stopped = !positively_oriented(round, batches);
            };
            const auto u_op_cuts = [&]() { return st.cuts; };
            TakeStats u_none;
            std::vector<size_t> u_none_vs;
            const double u_t0 = elapsed();
            if (!u_on) {
                u.front0 = F.size();
                // CANDU_MT_SWEEP: the Q1 / Q2 passes, run once, and once more after each sweep that cut.
                const auto swp_passes = [&](const bool swp_first) {
                    drain_e();
                    // The round order (Uday 12-16, both dimensions): the drain above is the round's
                    // first R1, over the whole front. While a vertex of queue2 is restorable (on
                    // the front), R2 takes each restorable vertex of queue2 once and R1 runs again
                    // over the whole front. Then the exit test, read where each part is certified
                    // (Uday 12-24): its conditions on Growth's work, settle_mark's tests on the
                    // front (G: every front vertex within tau of delta or exempt, no tested point
                    // past max_tol, no gap cut due), on the state after the Growth phase; its
                    // quality clause (every tet has AMIPS <= stop_energy) on the mesh after R3,
                    // which runs in every round. The loop stops after the first round with both.
                    // The test does not ask that the round's growth was quiet (claimed, cut and
                    // released nothing; Uday 12-17): after the drain no front vertex can claim or
                    // cut, so a quiet round says only that the last R3 gave growth nothing to do.
                    // MEASURED (side by side, quiet growth asked and not): SUBSET9 9 of 9 converge,
                    // rounds 26 -> 22, wall 124 -> 105 s; the 65 2D cases 65 of 65, rounds 151 ->
                    // 75, wall 32 -> 19 s, 56 of them ending in round 1 with no R3; worst AMIPS up
                    // in 3 of 9 (point 19.1 -> 88.0) and 47 of 65, all within stop_energy
                    // (largest 88.6 and 94.7). Why the quality after R3: Growth cuts to make its
                    // claims, and R3 moves the front only under the rule on the front
                    // (front_collapse_ok()), as 2D's: within eps = l / 4 of where R3 started, so what G
                    // certifies at the front vertices holds after R3, except at the front vertices
                    // R3's splits make; a tested midpoint or centroid (settle_mark "edge", "face")
                    // can end up to eps above where G read it. The quality is the result's.
                    // MEASURED (remesh_minimal, 18 runs, the front fixed in R3): 14 converge,
                    // against 11 with the whole test read before R3 (and R3 skipped in the last
                    // round, as from 12-17) and 13 with it read again after R3; none lost. Why R2
                    // and R1 alternate until nothing is restorable, whether or not the last R1
                    // claimed: MEASURED (r1a, R2 only after an R1 that claimed nothing), the R1
                    // after R2 usually claims (the restored vertex takes), so R3 runs and the
                    // vertices the gap cut made wait a round: one halving per round (wall 3
                    // -> 26 rounds; r10_sphere_convex_d_in and r2_sphere_convex_c capped at 30).
                    // The changed round (Uday 12-24): "Q1 empty: take each front vertex s of Q2: a
                    // gap cut if the pre-condition still fails, then the operation if it holds,
                    // then L3. When all are taken, back to L2"; "the round ends when Q1 is empty
                    // and Q2 holds no front vertex". A vertex may be taken from Q2 more than once
                    // in a round: after a gap cut at s, L3 puts s in Q1 again and L2 puts it in Q2
                    // if the pre-condition still fails, so the gap cut is repeated at s until every
                    // simplex that breaks the pre-condition at s is smaller than l. No cap: at one
                    // vertex the gap cuts stop after at most
                    // 1 + log2(longest edge at s / l), because each gap cut splits the edges at s before
                    // the others. Why: with at most one gap cut per vertex in a round, a remeshing
                    // without a rule on Psi can undo that gap cut in every round (a 2D example: one
                    // gap cut at s, three collapses give back the same state), and no round ends
                    // with no gap cut due. take(TAKE_RESTORED) checks again, makes the gap cut if
                    // the pre-condition still fails, and the operation if it then holds.
                    const auto restorable = [&](const size_t s) { return on_front(s); };
                    const auto any_restorable = [&]() {
                        for (const Key& q : queue2)
                            if (restorable(q.second)) return true;
                        return false;
                    };
                    if (swp_first) {
                        r1_passes = 1;
                        per_r1 = fmt::format("{}/{}", st.n_claimed, st.cuts);
                    } else
                        ++r1_passes;
                    logger().info(
                        "\t[grow] round {} R1 pass 1 over the whole front: "
                        "claims {}, metric cuts {}; queue2 {}",
                        round,
                        st.n_claimed,
                        st.cuts,
                        queue2.size());
                    while (!stopped && any_restorable()) {
                        // R2: each restorable vertex of queue2 once.
                        ++r2_passes;
                        const size_t q2_size = queue2.size(), restored0 = n_restored,
                                     nothing0 = n_nothing, claimed0 = st.n_claimed,
                                     splits00 = st.splits();
                        const std::vector<Key> q2(queue2.begin(), queue2.end());
                        for (const Key& q : q2) {
                            if (stopped) break;
                            const size_t s = q.second;
                            if (!queue2.count(q) || !restorable(s)) continue;
                            queue2.erase(q);
                            if (u_qr && !qr_takes(s, true)) {
                                ++qr_left;
                                continue;
                            }
                            ++q2_takes;
                            tv_take(s);
                            ++n_restored;
                            claimed_vs.clear();
                            const size_t splits0 = st.splits(), passes0 = st.passes;
                            if (!gap_cuts_at.count(s)) {
                                double longest = 0;
                                for (const size_t x : get_one_ring_vids_for_vertex(s))
                                    longest = std::max(longest, (P(x) - P(s)).norm());
                                gap_cuts_at[s] = {0, longest};
                            }
                            note_pre(s);
                            take(s, st, TAKE_RESTORED, claimed_vs);
                            gap_cuts_at[s].first += st.passes - passes0;
                            n_nothing += claimed_vs.empty() && st.splits() == splits0;
                            if (!claimed_vs.empty() || st.splits() != splits0)
                                od_ev("Q2", batches + 1, long(s), "operation");
                            after_take(s, splits0, !u_onepass);
                        }
                        logger().info(
                            "\t[grow] round {} R2 pass {}: queue2 {}, taken {} (changed nothing "
                            "{}), "
                            "splits {}, claims {}",
                            round,
                            r2_passes,
                            q2_size,
                            n_restored - restored0,
                            n_nothing - nothing0,
                            st.splits() - splits00,
                            st.n_claimed - claimed0);
                        if (u_onepass) break;
                        const size_t c0 = st.n_claimed, k0 = st.cuts;
                        drain_e();
                        ++r1_passes;
                        per_r1 += fmt::format(", {}/{}", st.n_claimed - c0, st.cuts - k0);
                        logger().info(
                            "\t[grow] round {} R1 pass {}: claims {}, cuts {}; queue2 {}",
                            round,
                            r1_passes,
                            st.n_claimed - c0,
                            st.cuts - k0,
                            queue2.size());
                        if (u_thenq1) break;
                    }
                };
                const bool first = u_redo ? redo_first : round == 1;
                const auto first_pass = [&]() {
                    nf_live = nf_step == 0 || (nf_step == 2 && !first); // CANDU_NF_STEP
                    if (u_keep && !first) queue1.clear();
                    swp_passes(true);
                    nf_live = true;
                };
                redo_vs.clear();
                if (!(u_redo && first)) first_pass();
                // CANDU_KEEP_CUT: kc is the mesh and O as they were before the cut on trial, a copy
                // kept up to date over the stars that a kept cut changed. Vertex and tet indices of
                // an undone cut are not used again (they stay removed), as everything kept by index
                // relies on it.
                const auto [kc_mv, kc_mt] = kc_members();
                auto& kc_V = this->*kc_mv;
                auto& kc_T = this->*kc_mt;
                struct
                {
                    std::vector<std::decay_t<decltype(kc_V[0])>> v;
                    std::vector<std::decay_t<decltype(kc_T[0])>> t;
                    std::decay_t<decltype(m_vertex_attribute.m_attributes)> va;
                    std::decay_t<decltype(m_vertex_extra.m_attributes)> vx;
                    std::decay_t<decltype(m_face_attribute.m_attributes)> fa;
                    std::decay_t<decltype(m_face_extra.m_attributes)> fx;
                    std::decay_t<decltype(m_edge_attribute.m_attributes)> ea;
                    std::decay_t<decltype(m_feature_edge_attribute.m_attributes)> ef;
                    std::decay_t<decltype(m_tet_attribute.m_attributes)> ta;
                } kc;
                std::unordered_set<size_t>
                    kc_off; // the front vertices off the level set before the cut
                size_t kc_t0 = 0, kc_kept = 0, kc_undone = 0, kc_skipped = 0, kc_far_n = 0;
                // The undone cuts: the edge or triangle, and the tets (index, O or not) at its
                // vertices then.
                std::map<std::vector<size_t>, std::vector<size_t>> kc_tried;
                const auto kc_around = [&](const std::vector<size_t>& x) {
                    std::vector<size_t> a;
                    for (const size_t v : x)
                        for (const size_t t : get_one_ring_tids_for_vertex(v))
                            a.push_back(2 * t + size_t(inO_t(t)));
                    return a;
                };
                const auto kc_skip = [&](const std::vector<size_t>& x) {
                    if (!u_keep) return false;
                    const auto it = kc_tried.find(x);
                    if (it == kc_tried.end() || it->second != kc_around(x)) return false;
                    ++kc_skipped;
                    return true;
                };
                const auto kc_was_tried = [&](const std::vector<size_t>& x) {
                    const auto it = kc_tried.find(x);
                    return it != kc_tried.end() && it->second == kc_around(x);
                };
                auto kc_od_t = od_t;
                auto kc_od_v = od_v;
                const auto kc_left = [&](const size_t v) { // a front vertex off the level set
                    if (band_v(v) < 0 || vf(v).side == grow_exact::Side::OnLevelSet) return false;
                    for (const size_t tid : get_one_ring_tids_for_vertex(v))
                        if (band_t(tid) < 0) return true;
                    return false;
                };
                un_t.clear(), un_c.clear();
                const auto kc_copy = [&](auto& to, const auto& from, const size_t i) {
                    if (i >= from.size()) return;
                    if (i >= to.size()) to.resize(i + 1);
                    to[i] = from[i];
                };
                const auto kc_tet = [&](const size_t t, const bool back) {
                    const auto cp1 = [&](auto& live, auto& kept, const size_t i) {
                        if (back)
                            kc_copy(live, kept, i);
                        else
                            kc_copy(kept, live, i);
                    };
                    if (back)
                        kc_T[t] = kc.t[t];
                    else {
                        if (t >= kc.t.size()) kc.t.resize(t + 1);
                        kc.t[t] = kc_T[t];
                    }
                    cp1(m_tet_attribute.m_attributes, kc.ta, t);
                    for (size_t i = 0; i < 4; ++i) {
                        cp1(m_face_attribute.m_attributes, kc.fa, 4 * t + i);
                        cp1(m_face_extra.m_attributes, kc.fx, 4 * t + i);
                    }
                    for (size_t i = 0; i < 6; ++i) {
                        cp1(m_edge_attribute.m_attributes, kc.ea, 6 * t + i);
                        cp1(m_feature_edge_attribute.m_attributes, kc.ef, 6 * t + i);
                    }
                };
                const auto kc_vtx = [&](const size_t v, const bool back) {
                    if (back) {
                        kc_V[v] = kc.v[v];
                        m_vertex_attribute.m_attributes[v] = kc.va[v];
                        m_vertex_extra.m_attributes[v] = kc.vx[v];
                        return;
                    }
                    if (v >= kc.v.size()) kc.v.resize(v + 1);
                    kc.v[v] = kc_V[v];
                    kc_copy(kc.va, m_vertex_attribute.m_attributes, v);
                    kc_copy(kc.vx, m_vertex_extra.m_attributes, v);
                };
                const auto kc_all = [&]() {
                    if (nb != 1) log_and_throw_error("CANDU_KEEP_CUT is written for one band only");
                    kc_off.clear();
                    for (size_t v = 0; v < vert_capacity(); ++v) {
                        kc_vtx(v, false);
                        if (!kc_V[v].m_is_removed && kc_left(v)) kc_off.insert(v);
                    }
                    for (size_t t = 0; t < tet_capacity(); ++t) kc_tet(t, false);
                };
                if (u_keep && !stopped) kc_all();
                // How far the farthest point of an edge or a triangle past max_tol is from the
                // level set, 0 for one that no rise or dip rule applies to. The rise side in
                // floating point: 33 points on the edge, then a golden-section search next to the
                // highest. It orders the cuts and compares edges, and decides no cut: whether a
                // rule applies, and where it cuts, stay exact. Why: the exact largest f
                // (edge_f_range()) was 48 % of the run (clipped screw in).
                std::map<E2, double> kc_far_memo,
                    kc_far_t; // kc_far_t: where on the edge, the rise side
                const auto kc_top =
                    [&](const E2& e,
                        double tb) { // largest f - delta on e found from tb on, and where
                        const Vector3d a = P(e[0]), u = P(e[1]) - a;
                        const auto f = [&](const double t) { return dist_k(0, a + t * u) - delta; };
                        double d = f(tb);
                        for (int i = 1; i < 32; ++i)
                            if (const double x = f(i / 32.); x > d) d = x, tb = i / 32.;
                        double tm = tb;
                        const double g = 0.6180339887498949;
                        double lo = std::max(0., tb - 1. / 32), hi = std::min(1., tb + 1. / 32);
                        double t1 = hi - g * (hi - lo), t2 = lo + g * (hi - lo), f1 = f(t1),
                               f2 = f(t2);
                        for (int i = 0; i < 20; ++i) {
                            if (f1 > d) d = f1, tm = t1;
                            if (f2 > d) d = f2, tm = t2;
                            if (f1 < f2)
                                lo = t1, t1 = t2, f1 = f2, t2 = lo + g * (hi - lo), f2 = f(t2);
                            else
                                hi = t2, t2 = t1, f2 = f1, t1 = hi - g * (hi - lo), f1 = f(t1);
                        }
                        return std::pair<double, double>(d, tm);
                    };
                const auto kc_far = [&](const E2& e) {
                    if (const auto it = kc_far_memo.find(e); it != kc_far_memo.end())
                        return it->second;
                    double d = 0;
                    if (cu_edge(e, true))
                        std::tie(d, kc_far_t[e]) = kc_top(e, cu_edge(e, true)->t.to_double());
                    if (const CuCut& k = cu_edge(e, false))
                        d = std::max(d, std::abs(dist_k(0, to_double(k->point)) - delta));
                    return kc_far_memo[e] = d;
                };
                const auto kc_far_f = [&](const F3& f) {
                    const CuTri k = cu_tri(f);
                    if (k.rule <= 1) return 0.;
                    // the point where the rule cuts, and 45 points on the triangle
                    double d = std::abs(dist_k(0, to_double(k.point)) - delta);
                    for (int i = 0; i <= 8; ++i)
                        for (int j = 0; i + j <= 8; ++j)
                            d = std::max(
                                d,
                                std::abs(
                                    dist_k(
                                        0,
                                        (i * P(f[0]) + j * P(f[1]) + (8 - i - j) * P(f[2])) / 8.) -
                                    delta));
                    return d;
                };
                double kc_d = 0; // of the edge or triangle cut
                E2 kc_x{}; // the edge cut, log only
                long kc_s = -1; // the front vertex a trial of the first part is for
                std::set<E2> kc_folds; // the folds before the cut
                size_t kc_fold_n = 0, kc_deep_n = 0, kc_short_n = 0, kc_second = 0;
                const auto kc_front_edges = [&](const auto& vs) {
                    std::set<E2> es;
                    for (const size_t v : vs)
                        if (!kc_V[v].m_is_removed)
                            for (const F3& f : front_faces_at(v))
                                for (const E2& e : edges_of_face(f)) es.insert(e);
                    return std::vector<E2>(es.begin(), es.end());
                };
                const auto kc_all_folds = [&]() {
                    std::vector<size_t> all(vert_capacity());
                    std::iota(all.begin(), all.end(), size_t(0));
                    kc_folds = nf_folds(kc_front_edges(all));
                };
                if (u_keep) kc_all_folds();
                const auto kc_begin = [&](const std::vector<size_t>& ts, const double d) {
                    if (!u_keep) return;
                    kc_d = d;
                    kc_on = true;
                    kc_vs.clear(), kc_dump.clear();
                    kc_v0 = vert_capacity(), kc_t0 = tet_capacity();
                    if (od_o.is_open()) kc_od_t = od_t, kc_od_v = od_v;
                    for (const size_t t : ts)
                        for (const size_t v : oriented_tet_vids(t)) kc_vs.insert(v);
                    kc_zone = kc_vs;
                };
                // The trial's end: true if the cut is kept; undo: it is undone in any case.
                const auto kc_end = [&](const bool gap = false, const bool undo = false) {
                    if (!u_keep) return true;
                    kc_on = false;
                    for (size_t v = kc_v0; v < vert_capacity(); ++v) kc_vs.insert(v);
                    bool ok = !undo;
                    un_t.clear();
                    for (const size_t v : kc_vs)
                        if (ok && !kc_V[v].m_is_removed && !kc_off.count(v) && kc_left(v) &&
                            !unreachable(v))
                            ok = false;
                    if (ok && kc_s >= 0 && !kc_V[size_t(kc_s)].m_is_removed &&
                        kc_left(size_t(kc_s)) && !unreachable(size_t(kc_s)))
                        ok = false;
                    kc_far_n += !ok && !undo;
                    if (nf_star &&
                        !ok) { // DIAG_NF_STAR=1, log only: the trial that is undone, its tets
                        std::string o = fmt::format(
                            "\t[grow] UNDONE round {} cut {}-{} s {} far {:.4g} tol, first new "
                            "vertex {}, left",
                            round,
                            kc_x[0],
                            kc_x[1],
                            kc_s,
                            kc_d / tol,
                            kc_v0);
                        std::set<size_t> vq = kc_vs, tq;
                        for (const size_t v : kc_vs)
                            if (!kc_V[v].m_is_removed) {
                                if (!kc_off.count(v) && kc_left(v))
                                    o += fmt::format(
                                        " {} (side {}, {})",
                                        v,
                                        int(vf(v).side),
                                        nf_why.count(v) ? nf_why[v] : "never taken");
                                tq.insert(kc_V[v].m_conn_tets.begin(), kc_V[v].m_conn_tets.end());
                            }
                        o += " |";
                        for (const size_t t : tq) {
                            const T4 q = oriented_tet_vids(t);
                            o += fmt::format(
                                " {} {} {} {} {} 0,",
                                q[0],
                                q[1],
                                q[2],
                                q[3],
                                m_tet_attribute[t].label);
                            for (const size_t v : q) vq.insert(v);
                        }
                        o += " |";
                        for (const size_t v : vq)
                            if (!kc_V[v].m_is_removed)
                                o += fmt::format(
                                    " {} {:.12g} {:.12g} {:.12g} {},",
                                    v,
                                    P(v)[0],
                                    P(v)[1],
                                    P(v)[2],
                                    int(vf(v).side));
                        logger().info("{}", o);
                    }
                    if (gap) ok = true;
                    // the simplex x was on the front before: a tet of O and one that is not at it
                    const auto was = [&](const std::vector<size_t>& x) {
                        for (const size_t v : x)
                            if (v >= kc_v0) return false;
                        bool in = false, out = false;
                        for (const size_t t : kc.v[x[0]].m_conn_tets) {
                            const auto& q = kc.t[t].m_indices;
                            if (!std::all_of(x.begin(), x.end(), [&](const size_t v) {
                                    return std::find(q.begin(), q.end(), v) != q.end();
                                }))
                                continue;
                            (kc.ta[t].label != 0 ? in : out) = true;
                        }
                        return in && out;
                    };
                    if (ok && !gap) {
                        std::set<E2> es;
                        std::set<F3> fs;
                        for (const size_t v : kc_vs)
                            if (!kc_V[v].m_is_removed)
                                for (const F3& f : front_faces_at(v)) {
                                    fs.insert(f);
                                    for (const E2& e : edges_of_face(f)) es.insert(e);
                                }
                        for (const E2& e : es)
                            if (ok && kc_far(e) >= kc_d && !was({e[0], e[1]})) {
                                ok = false;
                                if (nf_star)
                                    logger().info(
                                        "\t[grow] NOTNEARER round {} cut {}-{} far {:.4g} tol: new "
                                        "front edge {}-{} far {:.4g} tol, length {:.4g} tol, first "
                                        "new vertex {}",
                                        round,
                                        kc_x[0],
                                        kc_x[1],
                                        kc_d / tol,
                                        e[0],
                                        e[1],
                                        kc_far(e) / tol,
                                        (P(e[0]) - P(e[1])).norm() / tol,
                                        kc_v0);
                            }
                        for (const F3& f : fs)
                            if (ok && kc_far_f(f) >= kc_d && !was({f[0], f[1], f[2]})) ok = false;
                        kc_deep_n += !ok;
                        if (ok) {
                            for (const E2& e : es)
                                if (ok && kc_s < 0 && e[0] < kc_v0 && e[1] >= kc_v0 &&
                                    (P(e[0]) - P(e[1])).norm() < l_term)
                                    ok = false;
                            kc_short_n += !ok;
                        }
                        if (ok) {
                            const std::vector<E2> ev(es.begin(), es.end());
                            const std::set<E2> now = nf_folds(ev);
                            ok = std::includes(
                                kc_folds.begin(),
                                kc_folds.end(),
                                now.begin(),
                                now.end());
                            kc_fold_n += !ok;
                            if (ok) {
                                for (const E2& e : ev) kc_folds.erase(e);
                                kc_folds.insert(now.begin(), now.end());
                            }
                        }
                    }
                    // The tets at the vertices of the tets at kc_vs, before and after: an edge's
                    // and a face's record is at its lowest tet, which may be one ring further out.
                    const auto ring = [&](const std::set<size_t>& vs) {
                        std::set<size_t> ts;
                        for (const size_t v : vs) {
                            ts.insert(kc_V[v].m_conn_tets.begin(), kc_V[v].m_conn_tets.end());
                            if (v < kc_v0)
                                ts.insert(kc.v[v].m_conn_tets.begin(), kc.v[v].m_conn_tets.end());
                        }
                        return ts;
                    };
                    std::set<size_t> vs = kc_vs;
                    for (const size_t t : ring(kc_vs)) {
                        for (int i = 0; i < 4; ++i) vs.insert(kc_T[t][size_t(i)]);
                        if (t < kc_t0)
                            for (int i = 0; i < 4; ++i) vs.insert(kc.t[t][size_t(i)]);
                    }
                    const std::set<size_t> ts = ring(vs);
                    if (ok) {
                        ++kc_kept;
                        for (const size_t v : vs) {
                            kc_vtx(v, false);
                            if (kc_off.count(v) && (kc_V[v].m_is_removed || !kc_left(v)))
                                kc_off.erase(v);
                            if (gap && !kc_V[v].m_is_removed && kc_left(v)) kc_off.insert(v);
                        }
                        for (const size_t t : ts) kc_tet(t, false);
                        for (size_t t = kc_t0; t < tet_capacity(); ++t) kc_tet(t, false);
                        if (od_o.is_open()) {
                            od_o << kc_dump;
                            if (od_flush) od_o.flush();
                        }
                        return true;
                    }
                    ++kc_undone;
                    un_t.clear(); // found on the trial's mesh
                    for (const size_t v : vs)
                        if (v < kc_v0) kc_vtx(v, true);
                    for (const size_t t : ts)
                        if (t < kc_t0) kc_tet(t, true);
                    for (size_t v = kc_v0; v < vert_capacity(); ++v) {
                        un_c.erase(v);
                        kc_V[v].m_conn_tets.clear();
                        kc_V[v].m_is_removed = true;
                        kc_vtx(v, false);
                    }
                    for (size_t t = kc_t0; t < tet_capacity(); ++t) {
                        kc_T[t].m_is_removed = true;
                        kc_tet(t, false);
                    }
                    for (const size_t t : ts) {
                        if (t >= kc_t0 || kc_T[t].m_is_removed) continue;
                        const T4 q = sorted_tet(t);
                        if (inO_t(t)) tband[q] = 0;
                        for (const F3& f : faces_of(q))
                            if (inO_f(f)) fband[f] = 0;
                        for (const E2& e : edges_of_tet(q))
                            if (inO_e(e[0], e[1])) eband[e] = 0;
                        for (const size_t v : q) set_vband(v, inO_v(v) ? 0 : -1);
                    }
                    queue1.clear(), queue2.clear();
                    od_cuts.clear();
                    if (od_o.is_open()) od_t = kc_od_t, od_v = kc_od_v;
                    return false;
                };
                // DIAG_KEEP_CUT_CHECK=1: after a sweep the kept copy equals the mesh, record by
                // record.
                const auto kc_check = [&]() {
                    size_t bad = 0, n = 0;
                    for (size_t v = 0; v < vert_capacity(); ++v) {
                        if (kc_V[v].m_is_removed != kc.v[v].m_is_removed) ++bad;
                        if (kc_V[v].m_is_removed) continue;
                        ++n;
                        bad += !(kc_V[v] == kc.v[v]) || m_vertex_extra[v].label != kc.vx[v].label ||
                               m_vertex_attribute[v].m_posf != kc.va[v].m_posf;
                    }
                    for (const size_t t : all_tids()) {
                        ++n;
                        bad += kc_T[t].m_indices != kc.t[t].m_indices ||
                               m_tet_attribute[t].label != kc.ta[t].label;
                        const T4 q = sorted_tet(t);
                        for (const F3& f : faces_of(q)) {
                            const size_t i = fid_of(f);
                            bad += m_face_extra[i].label != kc.fx[i].label ||
                                   inO_f(f) != (band_f(f) == 0);
                        }
                        for (const E2& e : edges_of_tet(q)) {
                            const size_t i = eid_of(e[0], e[1]);
                            bad += m_edge_attribute[i].label != kc.ea[i].label ||
                                   inO_e(e[0], e[1]) != (band_e(e[0], e[1]) == 0);
                        }
                        bad += inO_t(t) != (band_t(t) == 0);
                    }
                    size_t left = 0;
                    for (const Tuple& vt : get_vertices()) left += kc_left(vt.vid(*this));
                    logger().info(
                        "\t[grow] KEEP_CUT_CHECK: records read {}, different {}; front vertices "
                        "off the level set {}, kept list {}",
                        n,
                        bad,
                        left,
                        kc_off.size());
                };
                if (u_redo && first && u_scut) { // the comment at u_scut
                    std::vector<E2> es;
                    for (const size_t t : all_tids())
                        for (const E2& e : edges_of_tet(sorted_tet(t))) es.push_back(e);
                    std::sort(es.begin(), es.end());
                    es.erase(std::unique(es.begin(), es.end()), es.end());
                    size_t n_c = 0;
                    for (const E2& e : es) {
                        if (inO_e(e[0], e[1]) || beyond(e[0]) || beyond(e[1])) continue;
                        if (0.5 * (dist(e[0]) + dist(e[1]) + (P(e[0]) - P(e[1])).norm()) < delta)
                            continue; // f <= that on e
                        const Rational x(kc_top(e, 0.5).second);
                        const Vector3r a = vf(e[0]).p, b = vf(e[1]).p, q = a + (b - a) * x;
                        if (Rational(0) < x && x < Rational(1) &&
                            grow_exact::f_gt(I0.sq_dist(q), cp.delta + cp.tau))
                            split_mid(e[0], e[1], x), ++n_c;
                    }
                    logger().info(
                        "\t[grow] round {} START_CUT: edges {}, cut {}",
                        round,
                        es.size(),
                        n_c);
                    if (n_c > 0) kc_all(), kc_all_folds();
                }
                if (u_redo && first) {
                    kc_begin(all_tids(), std::numeric_limits<double>::infinity());
                    kc_on = false;
                    kc_buf = true;
                    first_pass();
                    kc_buf = false;
                    std::string l;
                    un_t.clear();
                    size_t n_unr = 0;
                    if (!stopped)
                        for (size_t v = 0; v < kc_v0; ++v)
                            if (!kc_V[v].m_is_removed && kc_left(v)) {
                                if (unreachable(v)) {
                                    ++n_unr;
                                    continue;
                                }
                                redo_vs.push_back(v);
                                l += fmt::format(
                                    " v{} f/delta {:.3g} at {:.5g} {:.5g} {:.5g};",
                                    v,
                                    dist(v) / delta,
                                    P(v)[0],
                                    P(v)[1],
                                    P(v)[2]);
                            }
                    std::vector<Vector3d> mid; // of the fold edges
                    if (!stopped) {
                        std::vector<size_t> all(vert_capacity());
                        std::iota(all.begin(), all.end(), size_t(0));
                        for (const E2& e : nf_folds(kc_front_edges(all)))
                            if (!kc_folds.count(e)) mid.push_back(0.5 * (P(e[0]) + P(e[1])));
                    }
                    if ((!redo_vs.empty() || !mid.empty()) && redo_n < 12) {
                        ++redo_n;
                        kc_end(false, true);
                        for (const Vector3d& p :
                             mid) { // the tet with the largest smallest barycentric coordinate
                            double best = -std::numeric_limits<double>::infinity();
                            T4 at{};
                            for (const size_t t : all_tids()) {
                                const T4 q = oriented_tet_vids(t);
                                Eigen::Matrix3d M;
                                for (int i = 0; i < 3; ++i)
                                    M.col(i) = P(q[size_t(i) + 1]) - P(q[0]);
                                const Vector3d b = M.inverse() * (p - P(q[0]));
                                const double m = std::min(b.minCoeff(), 1 - b.sum());
                                if (m > best) best = m, at = q;
                            }
                            l += fmt::format(" fold at {:.5g} {:.5g} {:.5g};", p[0], p[1], p[2]);
                            redo_vs.insert(redo_vs.end(), at.begin(), at.end());
                        }
                    } else {
                        redo_vs.clear();
                        redo_first = false;
                        if (od_o.is_open()) od_o << kc_dump;
                        kc_all();
                        kc_all_folds();
                    }
                    logger().info(
                        "\t[grow] round {} REDO: the pass from I {}, vertices where the level set "
                        "cannot be reached {}, vertices it left {}",
                        round,
                        redo_first ? "undone" : "kept",
                        n_unr,
                        l);
                }
                if (u_keep && redo_vs.empty() && round > 1) { // the first part, from round 2 on
                    const size_t n0 = kc_off.size();
                    size_t tries = 0, kept = 0, gaps = 0, wide = 0;
                    for (bool again = true; again && !stopped;) {
                        again = false;
                        std::vector<std::pair<double, size_t>> L;
                        for (const size_t v : kc_off) L.emplace_back(-std::abs(dist(v) - delta), v);
                        std::sort(L.begin(), L.end());
                        un_t.clear();
                        for (const auto& [d, v] : L) {
                            const bool unr = unreachable(
                                v); // no try, a gap cut only if due: the comment at u_unr
                            if (unr && !breaks_c(v)) continue;
                            for (int att = unr ? 1 : 0; att < 2 && !stopped && kc_off.count(v);
                                 ++att) {
                                const std::vector<size_t> id(
                                    size_t(att) + 1,
                                    v); // {v}, {v, v}: its two tries
                                if (!unr && !kc_skip(id)) { // else: undone before, and no tet at it
                                                            // has changed since
                                    ++tries;
                                    kc_begin(tids_at(v), std::numeric_limits<double>::infinity());
                                    kc_s = long(v);
                                    nf_live = false;
                                    kc_wide = att == 1;
                                    kc_took = {v};
                                    queue1.insert(key(v));
                                    swp_passes(false);
                                    nf_live = true;
                                    kc_wide = false;
                                    const bool ok = kc_end();
                                    kc_s = -1;
                                    if (ok) {
                                        again = true, ++kept, wide += att;
                                        break;
                                    }
                                    for (const size_t w : kc_took) {
                                        const std::vector<size_t> iw(size_t(att) + 1, w);
                                        kc_tried[iw] = kc_around(iw);
                                    }
                                }
                                if (att == 0) continue;
                                kc_begin(tids_at(v), std::numeric_limits<double>::infinity());
                                claimed_vs.clear();
                                note_pre(v);
                                const bool cut = take(v, st, TAKE_GAP, claimed_vs);
                                if (cut) od_ev("GAP", ++batches, long(v), "operation");
                                kc_end(true);
                                if (cut) again = true, ++gaps;
                            }
                        }
                    }
                    logger().info(
                        "\t[grow] round {} KEEP_FIRST: front vertices off the level set {}, trials "
                        "{}, kept {} (with the others {}), gap cuts kept at a vertex {} times, "
                        "left {}",
                        round,
                        n0,
                        tries,
                        kept,
                        wide,
                        gaps,
                        kc_off.size());
                }
                size_t kc_past =
                    std::numeric_limits<size_t>::max(); // past max_tol after the sweep before
                for (int sw_k = 1; u_swp && !stopped && redo_vs.empty();
                     ++sw_k) { // the comment at u_swp
                    const size_t kc_k0 = kc_kept, kc_u0 = kc_undone;
                    std::vector<E2> es;
                    std::vector<F3> fs;
                    for (const Tuple& vt : get_vertices()) {
                        const size_t v = vt.vid(*this);
                        if (!on_front(v)) continue;
                        if (u_qr && !qr_takes(v)) continue;
                        for (const size_t t : tids_at(v)) {
                            if (!cu_tet(t)) continue; // no rule applies to a face of it
                            const T4 q = sorted_tet(t);
                            if (u_keep) {
                                for (const F3& g : faces_of(q))
                                    if (front_face(g)) {
                                        fs.push_back(g);
                                        for (const E2& e : edges_of_face(g)) es.push_back(e);
                                    }
                                continue;
                            }
                            for (const E2& e : edges_of_tet(q)) es.push_back(e);
                            for (const F3& g : faces_of(q)) fs.push_back(g);
                        }
                    }
                    std::sort(es.begin(), es.end());
                    es.erase(std::unique(es.begin(), es.end()), es.end());
                    std::sort(fs.begin(), fs.end());
                    fs.erase(std::unique(fs.begin(), fs.end()), fs.end());
                    std::vector<std::pair<E2, int>> le;
                    std::vector<std::pair<F3, int>> lf;
                    for (const E2& e : es)
                        if (const int c = cu_eclause(e); c > 1) le.emplace_back(e, c);
                    for (const F3& g : fs)
                        if (const int c = cu_tri(g).rule; c > 1) lf.emplace_back(g, c);
                    std::vector<size_t> made;
                    size_t n_rise = 0, n_dip = 0, n_put = 0, ops1 = 0;
                    const bool one = u_swp == 4;
                    const auto due = [&](const std::vector<size_t>& ts) {
                        for (const size_t t : ts)
                            for (const size_t v : oriented_tet_vids(t))
                                if (on_front(v) && (!u_qr || qr_takes(v))) return true;
                        return false;
                    };
                    const auto finish = [&](const size_t m) { // Growth at the cut just made
                        ++batches;
                        stopped = !positively_oriented(round, batches);
                        od_ev(
                            "SWEEP",
                            size_t(sw_k),
                            long(n_rise),
                            fmt::format("{}", n_dip).c_str());
                        if (stopped) return;
                        if (on_front(m)) n_put += queue1.insert(key(m)).second;
                        const size_t b0 = batches;
                        swp_passes(false);
                        ops1 += batches - b0;
                    };
                    const auto& len = kc_far;
                    if (u_keep)
                        std::sort(le.begin(), le.end(), [&](const auto& x, const auto& y) {
                            const double a = len(x.first), b = len(y.first);
                            return a != b ? a > b : x.first < y.first;
                        });
                    const auto waits =
                        [&](const E2& e) { // for a farther edge of a front triangle at e
                            if (!u_keep) return false;
                            const double l = len(e);
                            for (const F3& f : faces_at_edge(e[0], e[1])) {
                                if (!front_face(f)) continue;
                                for (const E2& x : edges_of_face(f))
                                    if (x != e && (len(x) > l || (len(x) == l && x < e)) &&
                                        cu_eclause(x) > 1 &&
                                        !(u_kwait && kc_was_tried({x[0], x[1]})))
                                        return true;
                            }
                            return false;
                        };
                    size_t n_wait = 0;
                    for (const auto& [e, c] : le) {
                        if (stopped) break;
                        if (!edge_exists(e[0], e[1])) continue;
                        if (waits(e)) {
                            ++n_wait;
                            continue;
                        }
                        if (one && !due(tids_at_edge(e[0], e[1]))) continue;
                        if (kc_skip({e[0], e[1]})) continue;
                        const VtxF a = vf(e[0]), b = vf(e[1]);
                        Rational x = cu_edge(e, c == 2)->t;
                        if (c == 2 && u_keep) { // the rise next to the largest f: kc_far()'s point,
                                                // if the rule
                            // allows it (read exactly), else the rule's own. Why: the exact largest
                            // f was 35 % of the run (clipped screw in, max_tol 10 tau).
                            kc_far(e);
                            if (const auto it = kc_far_t.find(e); it != kc_far_t.end()) {
                                const Rational y(it->second);
                                const Vector3r q = a.p + (b.p - a.p) * y;
                                if (Rational(0) < y && y < Rational(1) &&
                                    grow_exact::f_ge(I0.sq_dist(q), cp.delta + cp.max_tol))
                                    x = y;
                            }
                        } else if (c == 2) { // the rise at the largest f of the edge
                            const auto rg = grow_exact::edge_f_range(I0, a.p, b.p, a.f2, b.f2);
                            if (rg.ok && Rational(0) < rg.t_max && rg.t_max < Rational(1))
                                x = rg.t_max;
                        }
                        ++cus.split[size_t(c)];
                        for (int att = 0; att < (u_keep ? 2 : 1); ++att) {
                            kc_begin(tids_at_edge(e[0], e[1]), u_keep ? kc_far(e) : 0.);
                            kc_x = e;
                            if (u_keep) nf_live = att == 1;
                            const size_t m = vert_capacity();
                            split_mid(e[0], e[1], x);
                            tv_note(m, 1);
                            made.push_back(m);
                            ++(c == 2 ? n_rise : n_dip);
                            if (one) finish(m);
                            nf_live = true;
                            if (kc_end()) {
                                kc_second += att;
                                break;
                            }
                            made.pop_back(), --(c == 2 ? n_rise : n_dip);
                            if (u_keep && att == 1)
                                kc_tried[{e[0], e[1]}] = kc_around({e[0], e[1]});
                        }
                    }
                    for (const auto& [g, c] : lf) {
                        if (stopped) break;
                        if (tids_at_face(g).empty()) continue;
                        if (one && !due(tids_at_face(g))) continue;
                        if (kc_skip({g[0], g[1], g[2]})) continue;
                        for (int att = 0; att < (u_keep ? 2 : 1); ++att) {
                            kc_begin(tids_at_face(g), u_keep ? kc_far_f(g) : 0.);
                            if (u_keep) nf_live = att == 1;
                            made.push_back(cu_split_f(g, c));
                            ++(c == 4 ? n_rise : n_dip);
                            if (one) finish(made.back());
                            nf_live = true;
                            if (kc_end()) {
                                kc_second += att;
                                break;
                            }
                            made.pop_back(), --(c == 4 ? n_rise : n_dip);
                            if (u_keep && att == 1)
                                kc_tried[{g[0], g[1], g[2]}] = kc_around({g[0], g[1], g[2]});
                        }
                    }
                    size_t ops0 = batches;
                    if (!made.empty() && !one) {
                        ++batches;
                        stopped = !positively_oriented(round, batches);
                        od_ev(
                            "SWEEP",
                            size_t(sw_k),
                            long(n_rise),
                            fmt::format("{}", n_dip).c_str());
                        for (const size_t v : made)
                            if (tuple_from_vertex(v).is_valid(*this) && on_front(v))
                                n_put += queue1.insert(key(v)).second;
                        ops0 = batches;
                        if (!stopped) swp_passes(false);
                    }
                    logger().info(
                        "\t[grow] round {} MT_SWEEP3: sweep {}, rise cuts {}, dip cuts {}, "
                        "vertices queued {}, "
                        "operations after it {}",
                        round,
                        sw_k,
                        n_rise,
                        n_dip,
                        n_put,
                        one ? ops1 : batches - ops0);
                    if (u_keep) {
                        // the front edges and triangles still past max_tol, the farthest, in tau
                        size_t p_e = 0, p_f = 0;
                        double far = 0;
                        std::set<E2> fe;
                        std::set<F3> ff;
                        for (const Tuple& vt : get_vertices())
                            for (const F3& f : front_faces_at(vt.vid(*this))) ff.insert(f);
                        for (const F3& f : ff) {
                            if (cu_tri(f).rule > 1) ++p_f, far = std::max(far, kc_far_f(f) / tol);
                            for (const E2& e : edges_of_face(f)) fe.insert(e);
                        }
                        for (const E2& e : fe)
                            if (const double d = kc_far(e); d > 0)
                                ++p_e, far = std::max(far, d / tol);
                        logger().info(
                            "\t[grow] round {} KEEP_CUT: sweep {}, kept {} (at the second try {}), "
                            "undone tries {} (front vertices left {}, not nearer {}, shorter than "
                            "l {}, fold {}), not tried again {}, waiting {}; front edges past "
                            "max_tol {}, "
                            "front triangles {}, farthest {:.3g} tol; front vertices off the level "
                            "set {}",
                            round,
                            sw_k,
                            kc_kept - kc_k0,
                            std::exchange(kc_second, 0),
                            kc_undone - kc_u0,
                            std::exchange(kc_far_n, 0),
                            std::exchange(kc_deep_n, 0),
                            std::exchange(kc_short_n, 0),
                            std::exchange(kc_fold_n, 0),
                            std::exchange(kc_skipped, 0),
                            n_wait,
                            p_e,
                            p_f,
                            far,
                            kc_off.size());
                        if (u_kstop && p_e + p_f >= std::exchange(kc_past, p_e + p_f)) break;
                        if (u_env("DIAG_KEEP_CUT_CHECK", 0) != 0) kc_check();
                        if (u_env("DIAG_DUE", 0) !=
                            0) { // log only: the front with its edges past max_tol
                            std::string o = fmt::format("\t[grow] DUE {} |", sw_k);
                            std::set<size_t> vs;
                            for (const F3& f : ff) o += fmt::format(" {} {} {},", f[0], f[1], f[2]);
                            o += " |";
                            for (const E2& e : fe)
                                if (const double d = kc_far(e); d > 0)
                                    o += fmt::format(
                                        " {} {} {:.4g} {},",
                                        e[0],
                                        e[1],
                                        (cu_edge(e, true) ? d : -d) / tol,
                                        int(kc_tried.count({e[0], e[1]})));
                            o += " |";
                            for (const F3& f : ff) vs.insert(f.begin(), f.end());
                            for (const size_t v : vs)
                                o += fmt::format(
                                    " {} {:.12g} {:.12g} {:.12g},",
                                    v,
                                    P(v)[0],
                                    P(v)[1],
                                    P(v)[2]);
                            logger().info("{}", o);
                        }
                    }
                    if (made.empty() || u_swp < 3) break;
                    if (sw_k >= 100) {
                        logger().info(
                            "\t[grow] round {} MT_SWEEP_GUARD: 100 sweeps, stop repeating",
                            round);
                        break;
                    }
                }
                if (rlog)
                    logger().info(
                        "\t[grow] round {} NO_QUEUE_NEW {}: vertices made in this Growth phase {}: "
                        "by a cut of an offset growth operation {}, by an edge split of a gap cut "
                        "{}; "
                        "insertions into queue1 of a front vertex made by a cut {} ({}); takes at "
                        "a "
                        "vertex made by a cut {}; takes at a vertex made by a gap cut {}",
                        round,
                        int(u_noqnew),
                        vert_capacity() - tv_vcap0,
                        tv_made_cut,
                        tv_made_gap,
                        tv_skipped,
                        u_noqnew ? "skipped" : "made",
                        tv_takes_cut,
                        tv_takes_gap);
            } else {
                for (int pass = 1; pass <= u_n && !stopped; ++pass) {
                    ++u.passes;
                    const size_t gap0 = st.passes, ch0 = u.ch, ops0 = u.ch + u.no,
                                 listed0 = u.listed;
                    std::map<size_t, size_t> cuts_at; // the gap cuts at each vertex in this pass
                    const std::vector<Key> L0 = u_front();
                    if (pass == 1) u.front0 = L0.size();
                    if (u_wait) {
                        // Part 1: the gap cuts over the front, smallest f first, no claim; the
                        // front vertices that these cuts make get theirs too.
                        std::set<Key, decltype(before)> q(before);
                        for (const Key& x : L0) q.insert(x);
                        while (!q.empty() && !stopped) {
                            const size_t s = q.begin()->second;
                            q.erase(q.begin());
                            if (!on_front(s) || cuts_at.count(s)) continue;
                            // CANDU_CUTWHEN "waited": only at a vertex that waited in the previous
                            // round's Growth phase; the front vertices these cuts make get none.
                            if (u_cutwaited && !u_waited_prev.count(s)) continue;
                            claimed_vs.clear();
                            const size_t p0 = st.passes, vcap = vert_capacity();
                            if (!take(s, st, TAKE_GAP, claimed_vs)) continue;
                            cuts_at[s] = st.passes - p0;
                            u_batch();
                            for (size_t v = vcap; v < vert_capacity(); ++v)
                                if (tuple_from_vertex(v).is_valid(*this) && on_front(v)) {
                                    q.insert(key(v));
                                    ++u.gap_new;
                                }
                        }
                        // Part 2: the front as it is now, each vertex taken once, nothing added.
                        const std::vector<Key> L = u_front();
                        u.listed += L.size();
                        for (const Key& x : L) {
                            if (stopped) break;
                            const size_t s = x.second;
                            if (!on_front(s)) {
                                ++u.off;
                                continue;
                            }
                            claimed_vs.clear();
                            const size_t c0 = u_op_cuts();
                            if (!take(s, st, TAKE_NO_SPLIT, claimed_vs)) {
                                ++u.waited;
                                if (take(s, u_none, TAKE_CHECK, u_none_vs)) ++u.waited_due;
                                u_waited_now.insert(s);
                                continue;
                            }
                            u_batch();
                            const size_t made = u_op_cuts() - c0;
                            u.op_cuts += made;
                            if (!claimed_vs.empty() || made > 0) {
                                ++u.ch;
                                u_changed_now.insert(s);
                            } else {
                                ++u.no;
                            }
                        }
                    } else {
                        // The theory note's variant: the front at the pass's start, each vertex
                        // taken once: the gap cut if one is due, then the operation if the
                        // pre-condition holds.
                        u.listed += L0.size();
                        for (const Key& x : L0) {
                            if (stopped) break;
                            const size_t s = x.second;
                            if (!on_front(s)) {
                                ++u.off;
                                continue;
                            }
                            claimed_vs.clear();
                            const size_t c0 = u_op_cuts(), p0 = st.passes, nt0 = st.no_take;
                            take(s, st, TAKE_RESTORED, claimed_vs);
                            if (st.passes > p0) cuts_at[s] = st.passes - p0;
                            u_batch();
                            if (st.no_take > nt0) { // the pre-condition fails after the gap cut
                                ++u.waited;
                                if (take(s, u_none, TAKE_CHECK, u_none_vs)) ++u.waited_due;
                                u_waited_now.insert(s);
                                continue;
                            }
                            const size_t made = u_op_cuts() - c0;
                            u.op_cuts += made;
                            if (!claimed_vs.empty() || made > 0) {
                                ++u.ch;
                                u_changed_now.insert(s);
                            } else {
                                ++u.no;
                            }
                        }
                    }
                    const size_t gap_pass = st.passes - gap0;
                    u.gap += gap_pass;
                    for (const auto& [v, c] : cuts_at) {
                        u.gap_max_pass = std::max(u.gap_max_pass, c);
                        u_gap_round[v] += c;
                    }
                    // Operations in the pass against its list and the front at its start.
                    u.ops_over_list += u.ch + u.no - ops0 > u.listed - listed0;
                    u.ops_over_front0 += u.ch + u.no - ops0 > L0.size();
                    if (gap_pass == 0 && u.ch == ch0) break; // the pass changed nothing
                }
                for (const auto& [v, c] : u_gap_round)
                    u.gap_max_round = std::max(u.gap_max_round, c);
            }
            // The largest number of gap cuts made at one vertex in the round, beside that vertex's
            // bound 1 + log2(longest edge at s / l), 1 if that edge is shorter than l, with the
            // longest edge read when s was first taken from Q2 in the round.
            {
                size_t v_max = 0, n_max = 0;
                double longest = 0;
                for (const auto& [v, x] : gap_cuts_at) {
                    if (x.first <= n_max) continue;
                    v_max = v;
                    n_max = x.first;
                    longest = x.second;
                }
                logger().info(
                    "\t[grow] round {}: largest number of gap cuts at one vertex {} (vertex {}), "
                    "its bound 1 + log2(longest edge at it / l) {:.3f}",
                    round,
                    n_max,
                    v_max,
                    longest < l_term ? 1. : 1. + std::log2(longest / l_term));
            }
            // st starts the round at 0: its claims and cuts are the round's.
            logger().info(
                "\t[grow] round {}: R1 passes {} (claims/metric cuts "
                "per pass: {}), R2 passes {}, vertices restored {} (changed nothing {}), (C) "
                "held on re-check 0",
                round,
                r1_passes,
                per_r1,
                r2_passes,
                n_restored,
                n_nothing);
            logger().info("\t[grow] round {}: R1 takes skipped, closed star unchanged 0", round);
            queue1.clear();
            queue2.clear();
            nf_tally(round, "after Growth", true); // DIAG_NO_FOLD_CLAIM, log only
            // The exit test's part after the Growth phase: G, and the quality there (log only,
            // and the stall refinement's input).
            const double t_growth_end = elapsed(); // DIAGNOSTIC CANDIDATE U
            ExitFront gx; // DIAGNOSTIC CANDIDATE U: exit_front()'s counts
            bool g_ok = false; // G: the conditions on Growth's work passed
            size_t n_bad = 0;
            double worst = 0;
            std::string sr_what = "not read";
            const auto exit_check = [&]() {
                if (stopped) return;
                for (const size_t tid : all_tids()) {
                    const double q = std::cbrt(get_quality(oriented_tet_vids(tid)));
                    worst = std::max(worst, q);
                    n_bad += q > m_params.stop_energy;
                }
                if (n_bad > 0) {
                    sr_what = "cooldown";
                    if (sr_cooldown > 0) {
                        --sr_cooldown;
                    } else if (sr_prev > 0. && optimization_stalled(sr_prev, worst)) {
                        for (const size_t tid : all_tids())
                            m_tet_attribute[tid].m_quality = get_quality(oriented_tet_vids(tid));
                        const size_t r = refine_sizing_around_worst(worst);
                        sr_cooldown = m_params.stuck_refine_cooldown;
                        sr_what = fmt::format(
                            "worst stalled (before {:.4g}): sizing lowered at {} vertices, {} "
                            "longest edges queued for the next R3a",
                            sr_prev,
                            r,
                            m_force_split_edges.size());
                    } else {
                        sr_what = sr_prev > 0. ? "not stalled" : "no earlier value";
                    }
                    sr_prev = worst;
                }
                {
                    const double t0 = elapsed();
                    const ExitFront x = exit_front();
                    gx = x;
                    g_ok = x.e_fail == 0 && x.f_fail == 0 && x.v_fail == 0;
                    logger().info(
                        "\t[grow] round {} exit check, front (settle_mark \"{}\"): edges {} "
                        "failing "
                        "{}, faces {} failing {}, vertices {} failing {}, of them beyond {}; "
                        "{:.3f} "
                        "s",
                        round,
                        mark,
                        x.edges,
                        x.e_fail,
                        x.faces,
                        x.f_fail,
                        x.verts,
                        x.v_fail,
                        x.v_beyond,
                        elapsed() - t0);
                    logger().info(
                        "\t[grow] round {} exit check, front vertices on the boundary of the "
                        "domain {}: failing {}, exempt (inside, no gap cut due) {}, of them with "
                        "every tet at them in O {}",
                        round,
                        x.dom,
                        x.dom_fail,
                        x.dom_exempt,
                        x.dom_full);
                    // Log only: every front vertex that fails the front part of the exit test,
                    // one line per clause, each vertex with its id and position (double).
                    for (const bool by_beyond : {true, false}) {
                        const std::vector<size_t>& vs = by_beyond ? x.beyond_vs : x.due;
                        std::string list;
                        for (const size_t v : vs)
                            list += fmt::format(
                                " [v{} at {:.17g} {:.17g} {:.17g}]",
                                v,
                                m_vertex_attribute[v].m_posf[0],
                                m_vertex_attribute[v].m_posf[1],
                                m_vertex_attribute[v].m_posf[2]);
                        logger().info(
                            "\t[grow] round {} exit check, front vertices that fail, clause \"{}\" "
                            "{}:{}",
                            round,
                            by_beyond ? "beyond" : "a gap cut is due",
                            vs.size(),
                            list);
                    }
                }
            };
            tl_grow = elapsed() - t_round;
            n3_in_growth = false; // Task N-3: the positions Growth left its vertices at
            std::unordered_map<size_t, Vector3d> n3_pos;
            if (rlog) {
                std::unordered_set<size_t> live;
                for (const Tuple& t : get_vertices()) live.insert(t.vid(*this));
                for (const size_t v : n3_made)
                    if (live.count(v)) n3_pos[v] = P(v);
            }
            { // Log only: this round's cut rules (the comment at CuStats)
                // The faces of the tets at front vertices to which a rule applies now, at the end
                // of Growth: main.tex leaves none at a vertex whose step ran last.
                std::set<E2> left_e;
                std::set<F3> left_f;
                // CANDU_CUT_AT_S, log only: the edges of those tets with an inside end and a
                // beyond end (the root rule's edges, not cut).
                std::set<E2> root_left;
                for (const Tuple& tv : get_vertices()) {
                    const size_t v = tv.vid(*this);
                    if (!rlog || !on_front(v)) continue;
                    for (const size_t t : tids_at(v)) {
                        const T4 q = sorted_tet(t);
                        for (const E2& e : edges_of_tet(q)) {
                            if (cu_eclause(e) != 0) left_e.insert(e);
                            const auto a = vf(e[0]).side, b = vf(e[1]).side;
                            if ((a == grow_exact::Side::Inside && b == grow_exact::Side::Beyond) ||
                                (a == grow_exact::Side::Beyond && b == grow_exact::Side::Inside))
                                root_left.insert(e);
                        }
                        for (const F3& f : faces_of(q))
                            if (cu_tri(f).rule != 0) left_f.insert(f);
                    }
                }
                const auto tc = rlog ? cu_tc_state() : cu_tc0;
                size_t tc_bad = 0;
                for (const auto& [name, v] : tc) {
                    const auto it = cu_tc0.find(name);
                    tc_bad += it == cu_tc0.end() || it->second != v;
                }
                for (const auto& [name, v] : cu_tc0) tc_bad += tc.count(name) == 0;
                if (u_env("CANDU_NO_CLAIM_ON", 0) != 0 || nf_give) { // log only
                    size_t in_o = 0, out_o = 0;
                    for (const Tuple& t : get_tets()) {
                        const size_t tid = t.tid(*this);
                        const T4 q = sorted_tet(tid);
                        if (!std::all_of(q.begin(), q.end(), [&](const size_t v) {
                                return vf(v).side == grow_exact::Side::OnLevelSet;
                            }))
                            continue;
                        (inO_t(tid) ? in_o : out_o) += 1;
                    }
                    logger().info(
                        "\t[grow] CLAIMED round {}: at the end cells with all vertices on: in O "
                        "{}, outside {}; give-ups tried {}, refused for a fold {}",
                        round,
                        in_o,
                        out_o,
                        nf_gtried,
                        nf_grefused);
                }
                logger().info(
                    "\t[grow] CUTS1 round {}: tau {:.6g}, tau' {:.6g}, max_tol {:.6g}; cuts of "
                    "edges root {}, rise {}, dip {}, of triangles rise {}, dip {}, of the "
                    "triangles tracked {}, on the bounding box {}; most passes of a take {}; "
                    "tracked complexes whose components or V - E + F differ from the start's {} of "
                    "{} (must be 0); faces of the tets at front vertices to which a rule applies "
                    "at the end of Growth: edges {}, triangles {}; folds {}",
                    round,
                    vtols[0],
                    m_offset_params.t_ops_grow_tau_prime,
                    tols[0],
                    cus.split[1],
                    cus.split[2],
                    cus.split[3],
                    cus.split[4],
                    cus.split[5],
                    cus.tracked,
                    cus.box,
                    cus.pass_max,
                    read_or(tc_bad),
                    std::max(tc.size(), cu_tc0.size()),
                    read_or(left_e.size()),
                    read_or(left_f.size()),
                    rlog ? fmt::format("{}", count_folds(nullptr, true).folds) : "not read");
                cus = CuStats{};
                logger().info(
                    "\t[grow] CUT_AT_S round {}: switch {}; cuts of offset growth operations {}, "
                    "of "
                    "them of a face in no d-simplex at s {}; edges with an inside end and a beyond "
                    "end "
                    "in the d-simplices at front vertices at the end of Growth {}; largest number "
                    "of "
                    "cuts in one offset growth operation so far {} (round {}, s {}, farthest "
                    "vertex its "
                    "cuts made {:.4f} delta from s)",
                    round,
                    int(u_cutats),
                    ca_cuts,
                    ca_off,
                    read_or(root_left.size()),
                    ca_max,
                    ca_max_round,
                    ca_max_s,
                    ca_max_far);
                ca_cuts = ca_off = 0;
            }
            exit_check();
            tl_exit = elapsed() - t_round - tl_grow;
            if (frames) write_debug_frame(fmt::format("r{}G_growth", round));
            // CANDU_EXIT_AFTER_GROWTH 1 or 2: the exit test, read here only (Uday 12-25 17:40),
            // as 2D's. Clause 1, at every front vertex v (exit_front()'s set): v passes when it is
            // on the level set (|f - delta| <= tau, vf(v).side, exact); otherwise (inside or
            // beyond), with 2 (Uday's correction): v fails when a gap cut is due (breaks_c(v): the
            // pre-condition of the offset growth operation fails at v) and passes when no gap cut
            // is due; with 1 (the first reading): the reverse.
            // Clause 2: no cell above stop_energy, read on the same state (n_bad, exit_check()).
            // Both pass: the run stops here, this state is the output, no remeshing follows.
            // Otherwise the remeshing and the next round; nothing is tested after the remeshing;
            // the round cap stays. Log, complete lists: the front vertices that fail clause 1,
            // and those not on the level set that pass.
            bool eag_stop = false;
            if (u_eag && !stopped) {
                std::string l_fail, l_pre;
                size_t n_fail = 0, n_pre = 0;
                for (const Tuple& t : get_vertices()) {
                    const size_t v = t.vid(*this);
                    if (!on_front(v)) continue;
                    const auto sd = vf(v).side;
                    if (sd == grow_exact::Side::OnLevelSet) continue;
                    const std::string item = fmt::format(
                        " [v{} at {:.17g} {:.17g} {:.17g}: {}]",
                        v,
                        m_vertex_attribute[v].m_posf[0],
                        m_vertex_attribute[v].m_posf[1],
                        m_vertex_attribute[v].m_posf[2],
                        sd == grow_exact::Side::Inside ? "inside" : "beyond");
                    if (breaks_c(v) != u_eag2) {
                        ++n_pre;
                        l_pre += item;
                    } else {
                        ++n_fail;
                        l_fail += item;
                    }
                }
                eag_stop = n_fail == 0 && n_bad == 0;
                logger().info(
                    "\t[grow] round {} exit test after Growth, clause 1, front vertices that fail "
                    "({}) {}:{}",
                    round,
                    u_eag2 ? "not on the level set, a gap cut is due"
                           : "not on the level set, the pre-condition holds",
                    n_fail,
                    l_fail);
                logger().info(
                    "\t[grow] round {} exit test after Growth, clause 1, front vertices not on the "
                    "level set that pass ({}) {}:{}",
                    round,
                    u_eag2 ? "no gap cut is due" : "the pre-condition fails",
                    n_pre,
                    l_pre);
                logger().info(
                    "\t[grow] round {} exit test after Growth, clause 2 (no cell above stop_energy "
                    "{}): {} (cells above {}); exit {}",
                    round,
                    m_params.stop_energy,
                    n_bad == 0 ? "pass" : "fail",
                    n_bad,
                    eag_stop ? "yes" : "no");
            }
            if (u_ksize && !stopped) { // the comment at u_ksize
                un_t.clear(), un_c.clear();
                const double s_floor = std::max(
                    m_offset_params.min_sizing_scalar,
                    l_term / std::max(m_params.l, 1e-300));
                std::set<E2> fe;
                std::set<F3> ff;
                for (const Tuple& vt : get_vertices())
                    for (const F3& f : front_faces_at(vt.vid(*this))) {
                        ff.insert(f);
                        for (const E2& e : edges_of_face(f)) fe.insert(e);
                    }
                std::vector<std::vector<size_t>>
                    past; // the tets at each front edge and triangle past max_tol
                for (const E2& e : fe)
                    if (cu_edge(e, true) || cu_edge(e, false))
                        past.push_back(tids_at_edge(e[0], e[1]));
                for (const F3& f : ff)
                    if (cu_tri(f).rule > 1) past.push_back(tids_at_face(f));
                size_t n_past = past.size(), n_floor = 0;
                for (const Tuple& vt :
                     get_vertices()) { // and at each front vertex off the level set
                    const size_t v = vt.vid(*this);
                    if (!on_front(v) || vf(v).side == grow_exact::Side::OnLevelSet) continue;
                    if (unreachable(v) && !breaks_c(v)) continue;
                    const std::vector<size_t> ts = tids_at(v);
                    if (std::any_of(ts.begin(), ts.end(), [&](const size_t t) {
                            return !inO_t(t);
                        }))
                        past.push_back(ts);
                }
                if (!redo_vs.empty()) { // CANDU_REDO: only at the vertices the undone pass left
                    past.clear(), n_past = 0;
                    for (const size_t v : redo_vs) past.push_back(tids_at(v));
                }
                const size_t n_left = past.size() - n_past;
                std::set<size_t> lower;
                for (const auto& ts : past) {
                    bool can = false;
                    for (const size_t t : ts)
                        for (const size_t v : oriented_tet_vids(t))
                            if (m_vertex_attribute[v].m_sizing_scalar > s_floor)
                                can = true, lower.insert(v);
                    n_floor += !can;
                }
                double s_min = 1;
                for (const size_t v : lower) {
                    double& sc = m_vertex_attribute[v].m_sizing_scalar;
                    sc = std::max(0.5 * sc, s_floor);
                    s_min = std::min(s_min, sc);
                }
                if (u_s0) { // gradation_smooth_sizing() without its stop at 1
                    std::deque<size_t> q(lower.begin(), lower.end());
                    while (!q.empty()) {
                        const double cap = m_offset_params.sizing_gradation *
                                           m_vertex_attribute[q.front()].m_sizing_scalar;
                        for (const size_t w : get_one_ring_vids_for_vertex(q.front()))
                            if (double& sw = m_vertex_attribute[w].m_sizing_scalar; sw > cap)
                                sw = cap, q.push_back(w);
                        q.pop_front();
                    }
                } else if (!lower.empty())
                    gradation_smooth_sizing(
                        m_offset_params.sizing_gradation,
                        std::vector<size_t>(lower.begin(), lower.end()));
                if (u_ksize == 2 && past.size() > n_floor) eag_stop = false;
                if (!redo_vs.empty()) eag_stop = false;
                logger().info(
                    "\t[grow] round {} KEEP_SIZE: front edges and triangles past max_tol {}, front "
                    "vertices off the level set {}, at the floor {}; sizing halved at {} vertices, "
                    "smallest target length {:.4g} tau; exit {}",
                    round,
                    n_past,
                    n_left,
                    n_floor,
                    lower.size(),
                    s_min * m_params.l / tol,
                    eag_stop ? "yes" : "no");
            }
            if (!stopped) {
                // DIAGNOSTIC CANDIDATE U: G, the front conditions read on the state at the end of
                // the Growth phase (exit_front(), its "gap cut due" by u_due()), and with the
                // candidate also: at every inside front vertex where the pre-condition holds the
                // operation changes nothing (a dry run, TAKE_DRY). Counted beside them: front
                // vertices (not beyond) where the pre-condition fails, of them with no gap cut due
                // (a forbidden simplex through s). Read in today's code only with CANDU_SMEASURE.
                size_t g_op = 0, g_inside = 0, g_through = 0, g_pre = 0;
                if (u_on || u_smeasure) {
                    for (const Tuple& t : get_vertices()) {
                        const size_t v = t.vid(*this);
                        if (!on_front(v) || beyond(v)) continue;
                        if (take(v, u_none, TAKE_PRE, u_none_vs)) {
                            ++g_pre;
                            g_through += !take(v, u_none, TAKE_CHECK, u_none_vs);
                            continue;
                        }
                        if (vf(v).side != grow_exact::Side::Inside) continue;
                        ++g_inside;
                        g_op += take(v, u_none, TAKE_DRY, u_none_vs);
                    }
                }
                if (u_on) g_ok = g_ok && g_op == 0;
                // The front vertices and their exact positions where the remeshing starts
                // (log only: read only by the CANDU round line).
                std::vector<std::pair<size_t, Vector3r>> u_fr;
                if (rlog)
                    for (const Tuple& t : get_vertices()) {
                        const size_t v = t.vid(*this);
                        if (on_front(v)) u_fr.emplace_back(v, m_vertex_attribute[v].pos());
                    }
                // Log only: the front vertices R3's splits of front edges made, counted at the stop
                // as the front vertices with an index >= r3_first. In R3 only splits make
                // vertices, a split's vertex takes an index larger than that of every other vertex
                // of the mesh (main.tex, Implementation; the engine renumbers only in
                // consolidate_mesh(), which R3 does not call), and a front vertex is made only by a
                // split of a front edge. MEASURED: comparing positions instead also counted the
                // front vertices R3's smoothing moves (since 1fefe54e81): 493 against 12 over the
                // stops of the 9 3D cases.
                const size_t r3_first = vert_capacity();
                const double t0 = elapsed();
                if (eag_stop) { // CANDU_EXIT_AFTER_GROWTH: no remeshing; the dump's picture
                    od_ev("-", 0, -1, "end-of-growth");
                } else {
                    remesh_r3(rs);
                }
                t_r3 = elapsed() - t0;
                size_t q_bad = 0;
                double q_worst = 0;
                for (const size_t tid : all_tids()) {
                    const double q = std::cbrt(get_quality(oriented_tet_vids(tid)));
                    q_worst = std::max(q_worst, q);
                    q_bad += q > m_params.stop_energy;
                }
                round_stop = u_eag ? eag_stop : g_ok && q_bad == 0;
                logger().info(
                    "\t[grow] round {} exit test: front conditions after Growth {}; tets above "
                    "stop_energy {} after Growth {} (worst {:.4g}), after R3 {} (worst {:.4g}); "
                    "stall refinement: {}; exit {}",
                    round,
                    g_ok ? "pass" : "fail",
                    m_params.stop_energy,
                    n_bad,
                    worst,
                    q_bad,
                    q_worst,
                    sr_what,
                    round_stop ? "yes" : "no");
                if (round_stop) {
                    size_t made = 0, made_beyond = 0;
                    for (const Tuple& t : get_vertices()) {
                        const size_t v = t.vid(*this);
                        if (v < r3_first || !on_front(v)) continue;
                        ++made;
                        made_beyond += beyond(v);
                    }
                    logger().info(
                        "\t[grow] round {} at the stop: front vertices made by R3's splits of "
                        "front edges {}, of them beyond delta + tau {}",
                        round,
                        made,
                        made_beyond);
                }
                if (rlog) { // Task N-3, log only
                    std::unordered_set<size_t> live;
                    for (const Tuple& t : get_vertices()) live.insert(t.vid(*this));
                    size_t same = 0, moved = 0;
                    for (const auto& [v, p] : n3_pos)
                        if (live.count(v)) (P(v) == p ? same : moved)++;
                    logger().info(
                        "\t[grow] round {} Growth's vertices and cuts (Task N-3, log only): "
                        "vertices made "
                        "{}, there at Growth's end {}, after R3 there at the same position {}, "
                        "there at "
                        "another position (moved, or the id reused) {}, gone {}; cuts of "
                        "split_at() and "
                        "face_split_w() by kind and holder (O / claimable / neither):",
                        round,
                        n3_made.size(),
                        n3_pos.size(),
                        same,
                        moved,
                        n3_pos.size() - same - moved);
                }
                size_t s_tol = 0, s_in = 0, s_beyond = 0; // front vertices after the remeshing
                if (rlog) // log only: read only by the CANDU round line
                    for (const Tuple& t : get_vertices()) {
                        const size_t v = t.vid(*this);
                        if (!on_front(v)) continue;
                        const auto sd = vf(v).side;
                        s_tol += sd == grow_exact::Side::OnLevelSet;
                        s_in += sd == grow_exact::Side::Inside;
                        s_beyond += sd == grow_exact::Side::Beyond;
                    }
                if (!u_on) u.gap = st.passes;
                u.t_growth = t_growth_end - u_t0;
                size_t gone = 0, off = 0, moved = 0;
                for (const auto& [v, p] : u_fr) {
                    if (!tuple_from_vertex(v).is_valid(*this)) {
                        ++gone;
                        continue;
                    }
                    off += !on_front(v);
                    moved += !(m_vertex_attribute[v].pos() == p);
                }
                size_t adv = 0, again = 0;
                for (const size_t v : u_waited_prev) {
                    adv += u_changed_now.count(v);
                    again += u_waited_now.count(v);
                }
                logger().info(
                    "\t[grow] CANDU round {}: n {} LOCAL {} ONECUT {} WAIT {} CUTWHEN {}; front "
                    "vertices at the "
                    "start {}; passes {}; gap cuts {} (most at one vertex in a pass {}, in the "
                    "round "
                    "{}; new front vertices given theirs {}); listed {}; operations changed "
                    "something "
                    "{}, changed nothing {}, waited {} (of them gap cut due {}), no longer on the "
                    "front {}; passes with more operations than listed {}, than front vertices at "
                    "the pass's start {}; new cuts by operations {}; cuts off the tets at s {}, "
                    "passed over {}; waited in the round before {}, of them changed something now "
                    "{}, "
                    "waited again {}; G {}: front vertices {}, beyond {}, failing not beyond {}, "
                    "edge points "
                    "or face points past max_tol {}, inside front vertices dry-run {} of them "
                    "operation changes "
                    "something {}; pre-condition fails with no gap cut due {}; pre-condition fails "
                    "or operation changes something {} (of them pre-condition {}); cells above "
                    "stop_energy {} after Growth {} (worst {:.4g}), after the remeshing {} (worst "
                    "{:.4g}); front at the remeshing's start: {} vertices, gone {}, off the front "
                    "{}, moved {}; after the remeshing front vertices within tau {}, inside {}, "
                    "beyond {}; cells {}; "
                    "seconds Growth {:.3f}, remeshing {:.3f}; stop {}",
                    round,
                    u_n,
                    int(u_local),
                    int(u_onecut),
                    int(u_wait),
                    u_cutwaited ? "waited" : "first",
                    u.front0,
                    u.passes,
                    u.gap,
                    u.gap_max_pass,
                    u.gap_max_round,
                    u.gap_new,
                    u.listed,
                    u.ch,
                    u.no,
                    u.waited,
                    u.waited_due,
                    u.off,
                    u.ops_over_list,
                    u.ops_over_front0,
                    u.op_cuts,
                    u_cut_off_star,
                    u_skip_off_star,
                    u_waited_prev.size(),
                    adv,
                    again,
                    g_ok ? "pass" : "fail",
                    gx.verts,
                    gx.v_beyond,
                    gx.v_fail - gx.v_beyond,
                    gx.e_fail + gx.f_fail,
                    g_inside,
                    g_op,
                    g_through,
                    g_pre + g_op,
                    g_pre,
                    m_params.stop_energy,
                    n_bad,
                    worst,
                    q_bad,
                    q_worst,
                    read_or(u_fr.size()),
                    read_or(gone),
                    read_or(off),
                    read_or(moved),
                    read_or(s_tol),
                    read_or(s_in),
                    read_or(s_beyond),
                    all_tids().size(),
                    u.t_growth,
                    t_r3,
                    round_stop ? "yes" : "no");
                u_cut_off_star = u_skip_off_star = 0;
                u_waited_prev = u_waited_now;
            }
        }
        run_st.add(st);
        left_last = st.left;
        const size_t forbidden_now = forbidden_in_O();
        forbidden_max = std::max(forbidden_max, forbidden_now);
        // The topology of O and I (topo_str()) is not in the round's line: it only feeds the log,
        // and computed in every round it took 8 to 11 % of a run (MEASURED, vertex convergence:
        // screw15_out, v05_input1_out, r2_sphere_convex_a). It is logged once, at the end of the
        // run, where the mesh is the last round's.
        logger().info(
            "\t[grow] round {}: {} front vertices in {} batches; takes: {} claimed ({} simplices), "
            "{} nothing to take; {} gap cuts, splits of edges {}; breaking simplices not smaller "
            "than l left when the take runs {} (summed over the takes); metric cuts {}; claimed "
            "simplices outside D(s) {} (must be 0); claimed tets with a face their band forbids "
            "{} (must be 0); "
            "{}; tets not positively oriented after the batches: {}; round {:.3f} s, total "
            "{:.3f} s",
            round,
            F.size(),
            batches,
            st.n_claimed,
            st.simplices,
            st.n_nothing,
            st.passes,
            st.split_e,
            st.left,
            st.cuts,
            st.outside_D,
            forbidden_now,
            rlog ? counts_str() : std::string("O's counts not read"),
            stopped ? "SOME (see above)" : "none",
            elapsed() - t_round,
            elapsed());
        {
            // SCRATCH 12-19 night, measurement only: where the round's time goes.
            const double r3_steps = rs.t_a + rs.t_b + rs.t_c + rs.t_smooth;
            logger().info(
                "\t[grow] round {} time (s): growth {:.3f} (R1 search 0.000, R2 search 0.000, "
                "crease 0.000, c(t) integrals 0.000, face hold 0.000, rest {:.3f}); exit check "
                "{:.3f}; R3 {:.3f} (split {:.3f}, collapse {:.3f}, quality step 0.000, swap "
                "{:.3f}, smooth {:.3f}, rest {:.3f}); round {:.3f}; tets at the end {}",
                round,
                tl_grow,
                tl_grow,
                tl_exit,
                t_r3,
                rs.t_a,
                rs.t_b,
                rs.t_c,
                rs.t_smooth,
                t_r3 - r3_steps,
                elapsed() - t_round,
                get_tets().size());
        }
        logger().info(
            "\t[grow] round {}: third-edge splits 0, edges split at one root found from both "
            "ends 0, by distance to the nearer end / l_k in "
            "[0,1e-3,1e-2,.1,.5,1,inf): 0 0 0 0 0 0",
            round);
        {
            logger().info(
                "\t[grow] round {} (R1 and R2): takes from queue1 {}, of them after a "
                "take from queue2 {}; vertices pushed to queue2 {}, of them later took without "
                "restoring {}; restoring takes {}, restoring passes {}, takes not run because a "
                "simplex still broke (C) with size >= l_k after the pass {}; vertices breaking "
                "(C) again after their own restoring take (wait for the next round) 0",
                round,
                q1_takes,
                q1_after_q2,
                q2_pushed.size(),
                q2_no_restore.size(),
                q2_takes,
                st.passes,
                st.no_take);
        }
        {
            size_t untested = 0;
            std::string per;
            for (const auto& [f, k] : rs.env_untested) {
                untested += k;
                per +=
                    fmt::format("{} {}: {}", per.empty() ? " (" : ",", feature_names[size_t(f)], k);
            }
            if (!per.empty()) per += ")";
            logger().info(
                "\t[grow] round {} (R3): R3a length splits {}, split attempts "
                "refused for a front vertex newly breaking (C) 0; R3b length collapses {}, edges "
                "still shorter than 4/5 l s {}, refused by the loop's rules (over the pass, per "
                "try): vertex of O on no edge of O {}, vertex of O's substructure off it {}, at a "
                "point of it {}, where it would not be kept {}, a new front face off the tolerance "
                "band {}, link condition of O {}, the same rules read for I {}, b newly on the "
                "front off the level set {}, Rule "
                "V 0, a new tet flat {}, a front vertex newly breaking (C) 0; R3c swaps of edges "
                "{}, of faces {}, refused: the removed edge off a tracked surface of stored order "
                "other than 0 or on the box, or between two tracked faces of unlike tags {}, in "
                "O's substructure {}, in I's {}, a front vertex newly "
                "breaking (C) 0; front vertices "
                "breaking (C) with size >= l_k after R3 {}; vertices whose (C) state as R3 kept it "
                "disagrees with a fresh reading 0 (must be 0); tracked curve edges, the wall left "
                "out, {}, tracked surface faces, the wall left out, {}, not tested by the held "
                "collapse {}{}; worst AMIPS where R3 starts {:.4g}, after R3a {:.4g}, after R3b "
                "{:.4g}, after R3c {:.4g}; {}; R3 {:.3f} s, R3a {:.3f} s, R3b {:.3f} s, R3c {:.3f} "
                "s",
                round,
                rs.splits,
                rs.collapses,
                rs.short_left,
                rs.c_o_alone,
                rs.c_off_o,
                rs.c_o_branch,
                rs.c_o_bend,
                rs.c_band,
                rs.c_o_link,
                rs.c_i,
                rs.c_join,
                rs.c_flat,
                rs.swaps,
                rs.face_swaps,
                rs.s_tracked,
                rs.s_o,
                rs.s_i,
                rs.c_after,
                rs.env_edges,
                rs.env_faces,
                untested,
                per,
                rs.q_start,
                rs.q_a,
                rs.q_b,
                rs.q_c,
                rlog ? remesh_state() : std::string("the front's state not read"),
                t_r3,
                rs.t_a,
                rs.t_b,
                rs.t_c);
        }
        {
            const size_t nob = no_band();
            if (nb > 1 || nob > 0 || in_two_bands > 0) {
                std::vector<std::array<size_t, 4>> n(nb, {{0, 0, 0, 0}});
                for (const Tuple& t : get_vertices()) {
                    const int b = band_v(t.vid(*this));
                    if (b >= 0) ++n[size_t(b)][0];
                }
                for (const auto& [a, b] : all_edges()) {
                    const int c = band_e(a, b);
                    if (c >= 0) ++n[size_t(c)][1];
                }
                for (const F3& f : all_faces()) {
                    const int c = band_f(f);
                    if (c >= 0) ++n[size_t(c)][2];
                }
                for (const size_t tid : all_tids()) {
                    const int c = band_t(tid);
                    if (c >= 0) ++n[size_t(c)][3];
                }
                std::string per;
                for (size_t k = 0; k < nb; ++k) {
                    per += fmt::format(
                        "{}band {} holds {} vertices, {} edges, {} faces, {} tets",
                        k == 0 ? "" : ", ",
                        k + 1,
                        n[k][0],
                        n[k][1],
                        n[k][2],
                        n[k][3]);
                }
                logger().info(
                    "\t[grow] round {} bands: {}; simplices of O with no band {}; claims of a "
                    "simplex already in a band {}",
                    round,
                    per,
                    nob,
                    in_two_bands);
            }
        }
        band_frame(round);
        logger().info(
            "\t[grow] round {} sheet: at the round's end folds {}, R3d slides refused at tau "
            "0",
            round,
            rlog ? fmt::format("{}", count_folds(nullptr, true).folds) : "not read");
        if (frames) write_debug_frame(fmt::format("r{}S_end", round));
        nf_tally(round, "at the round's end", false); // DIAG_NO_FOLD_CLAIM, log only
        if (stopped) break;
        // Stop when the exit test passed (G after Growth, quality after R3).
        if (round_stop) {
            converged = true;
            break;
        }
    }
    logger().info(
        "\t[grow] {} after {} rounds; total {:.3f} s",
        converged ? "converged"
        : stopped ? "STOPPED (a tet not positively oriented)"
                  : "NOT CONVERGED (round cap max_rounds)",
        converged || stopped ? round : max_rounds,
        elapsed());
    // The count at the end: vertices un-rounded, and
    // tets inverted in double positions (what the output holds).
    {
        size_t unr = 0, dinv = 0;
        for (const size_t v : all_vertex_ids()) unr += !m_vertex_attribute[v].m_is_rounded;
        for (const Tuple& t : get_tets()) dinv += is_inverted_f(t);
        logger().info(
            "\t[grow] at the end: vertices un-rounded {}, tets inverted in double positions {}",
            unr,
            dinv);
    }
    // Log only: where O touches itself at the end (main.tex, sec:onedim, Touches): Lk_{O_k}(x) not
    // empty and neither a 2-ball nor a 2-sphere; by the manifold rule only at vertices of I_{<k}. A
    // forbidden simplex in the star of x: x, an edge, a face or a tet at x that a tag forbids to
    // x's band. And whether each vertex of I_{<k} has its whole star in O.
    {
        const auto forb_in_star = [&](const size_t x) {
            const int k = std::max(band_v(x), 0);
            bool r = !allowed_vertex_k(k, x);
            for (const size_t y : link(x)) r = r || !allowed_edge_k(k, x, y);
            for (const F3& f : faces_at(x)) r = r || !allowed_face_k(k, f);
            for (const size_t t : tids_at(x)) r = r || !allowed_tet_k(k, t);
            return r;
        };
        size_t n_touch = 0, touch_low = 0, touch_forb = 0, n_low = 0, open = 0, open_forb = 0,
               open_allowed = 0;
        for (const Tuple& tv : get_vertices()) {
            const size_t x = tv.vid(*this);
            if (!inO_v(x)) continue;
            const bool low = lk_low_v(x);
            if (low) {
                ++n_low;
                bool whole = true, left = false; // left: an allowed tet at x not in O
                for (const size_t t : tids_at(x)) {
                    whole = whole && inO_t(t);
                    left = left || (!inO_t(t) && allowed_tet_k(std::max(band_v(x), 0), t));
                }
                open += !whole;
                open_forb += !whole && forb_in_star(x);
                open_allowed += left;
            }
            if (lk_shape(x, LkOver{}) != 2) continue;
            const bool forb = forb_in_star(x);
            ++n_touch;
            touch_low += low;
            touch_forb += forb;
            logger().info(
                "\t[grow] LINKS touch: vertex {} at ({:.6g}, {:.6g}, {:.6g}), in I_{{<k}} {}, a "
                "forbidden simplex in its star {}",
                x,
                P(x)[0],
                P(x)[1],
                P(x)[2],
                low ? "yes" : "no",
                forb ? "yes" : "no");
        }
        logger().info(
            "\t[grow] LINKS end: O touches itself at {} vertices, in I_{{<k}} {}, with a forbidden "
            "simplex in the star {}; vertices of I_{{<k}} {}, star not wholly in O {}, of them "
            "with a forbidden simplex in the star {}, with an allowed tet at it not in O {}; fold "
            "edges {}",
            n_touch,
            touch_low,
            touch_forb,
            n_low,
            open,
            open_forb,
            open_allowed,
            count_folds(nullptr, true).folds);
        const LkLow low1 = lk_low_state();
        lk_low_bad += !low1.same_topology(lk_low0);
        logger().info(
            "\t[grow] LINKS end: I_{{<k}} at the start and the end: vertices {} {}, edges {} {}, "
            "faces {} {}, components {} {}, ends and junctions {} {}, length {:.6g} {:.6g}, area "
            "{:.6g} {:.6g}; times its topology was not the input's {} (must be 0)",
            lk_low0.v,
            low1.v,
            lk_low0.e,
            low1.e,
            lk_low0.f,
            low1.f,
            lk_low0.comp,
            low1.comp,
            lk_low0.ends,
            low1.ends,
            lk_low0.len,
            low1.len,
            lk_low0.area,
            low1.area,
            rlog ? fmt::format("{}", lk_low_bad)
                 : fmt::format("{} (rounds not read, the end only)", lk_low_bad));
        logger().info(
            "\t[grow] LINKS run: refused by the manifold rule (links) at an edge with both ends in "
            "I_{{<k}}: claims {}, give-ups {}",
            lk_edge_n[0],
            lk_edge_n[1]);
    }
    if (cu_check)
        logger().info(
            "\t[grow] DIAG_CHECK_SAVINGS: kept answers of the cut tests compared with the exact "
            "test {}, all equal",
            cu_checked);
    // Log only: the topology of O and I, once, at the end of the run (the rounds' lines leave it
    // out, see there); the mesh is the last round's, so it is that round's topology.
    logger().info(
        "\t[grow] at the end: topology (components, Euler characteristic; b1, b2) {}",
        topo_str());
    const auto [short_o, short_at_o] = shortest_edges();
    logger().info(
        "\t[grow] run summary: {} after {} rounds; claimed simplices {}; {} gap cuts, splits "
        "of edges {}; breaking simplices not smaller than l left when the take runs, in the last "
        "round {}; metric cuts {}; claimed simplices outside D(s) {} (must be 0); claimed "
        "tets with a face their band forbids at the start {}, the most after a round {} (must be "
        "0); shortest edge of O {:.4g} l_k, with an end in O {:.4g} l_k; total {:.3f} s",
        converged ? "converged"
        : stopped ? "stopped"
                  : "round cap",
        converged || stopped ? round : max_rounds,
        run_st.simplices,
        run_st.passes,
        run_st.split_e,
        left_last,
        run_st.cuts,
        run_st.outside_D,
        forbidden_start,
        forbidden_max,
        short_o,
        short_at_o,
        elapsed());
    logger().info(
        "\t[grow] gap cuts over the run: edges off s with a forbidden end split {}; R3d's tries: "
        "moves "
        "taken at a shorter try {}, refused at every try {}; R3d: front vertices off the level set "
        "given a move, summed over the R3d passes 0, their tries refused by the front rule 0; R3b: "
        "faces off the level set passed 0",
        gap_opp_cuts,
        m_grow_smooth_tries_taken,
        m_grow_smooth_tries_none);
    if (frames) frame(out + "_grow_mesh_end.vtu", true);

    // The output: band k's tets carry entry k's output tags (the loop's add_band()); O's faces,
    // edges and vertices without a tet are in the frames only. As 2D's with tets for faces.
    for (const size_t tid : all_tids()) {
        if (!inO_t(tid) || m_tet_attribute[tid].label == 1 || band_t(tid) < 0) continue;
        CellTag t = m_tet_attribute[tid].tag;
        t.insert(out_ids_k[size_t(band_t(tid))].begin(), out_ids_k[size_t(band_t(tid))].end());
        if (has_body(t)) {
            t.erase(0);
        } else {
            t.insert(0);
        }
        m_tet_attribute[tid].tag = t;
    }
    m_edge_split_mode = EdgeSplitMode::Midpoint;
    consolidate_mesh();
}

} // namespace wmtk::components::topological_offset
