#include "LabelChangeBall.hpp" // Task G1 (WMTK_GROW_LC_GUARD)
#include "LabelChangeMeshes.hpp"
#include "LabelChangeTest.hpp"
#include "TopoOffsetTetMesh.h"

#include <wmtk/utils/AMIPS.h>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/SizingField.hpp>
#include <wmtk/utils/predicates.hpp>

#include <Eigen/QR>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <queue>
#include <random>
#include <set>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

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
// Change A2 (12-23, code_A/plan_A.txt section 3), the decisions of the cut rules (main.tex,
// paragraph "Cut rules"; t_ops_grow(), comment at cu_on), free of the mesh so that they are
// checked alone (code_A/a2_3d/t0). A vertex class: -1 inside (f < delta - tau), 0 on the level
// set, 1 beyond (f > delta + tau).
//
// cu_seg_search(): the closed test on a segment [0, L], for g = f (the beyond side, thr = delta +
// max_tol) or g = -f (the inside side, thr = max_tol - delta): whether some point has g >= thr.
// ub(g0, g1, h) bounds g from above on an interval of length h with end values g0, g1. Branch and
// bound on the interval of largest bound, g read at its midpoint. ans 1: a point read with g >=
// thr, refined until no interval can hold more than best + eps (the extreme point to eps), t its
// parameter; ans 0: every interval's bound is below thr, so no point reaches thr (certified); ans
// 2: undecided, an interval of length eps or less, or the read cap, left with a bound at or above
// thr and no point read at thr. Why closed: thm:cuts-finite needs f >= delta + max_tol, not >;
// with > a fair order can fail to end when the largest f on an edge is exactly delta + max_tol
// (main.tex, the note after the theorem). Why the undecided answer is kept apart: e12_edge_max()
// stops within eps and answers "no" there, the open test near the tie (plan_A.txt U11); the
// rules count it (CUTS1) and split nothing.
struct CuSeg
{
    int ans = 0;
    double t = 0., best = 0.;
    size_t evals = 0;
};
template <class G, class UB>
CuSeg cu_seg_search(
    const G& g,
    const UB& ub,
    const double L,
    const double g0,
    const double g1,
    const double thr,
    const double eps,
    const size_t cap)
{
    struct Iv
    {
        double ub, t0, t1, g0, g1;
        bool operator<(const Iv& o) const { return ub < o.ub; }
    };
    CuSeg r;
    r.best = std::max(g0, g1);
    r.t = g0 >= g1 ? 0. : L;
    std::priority_queue<Iv> q;
    q.push({ub(g0, g1, L), 0., L, g0, g1});
    bool open = false; // an interval left with a bound at or above thr
    while (!q.empty()) {
        const Iv iv = q.top();
        if (r.best >= thr ? iv.ub <= r.best + eps : iv.ub < thr) break;
        q.pop();
        if (iv.t1 - iv.t0 <= eps) {
            open = true;
            continue;
        }
        if (r.evals >= cap) {
            open = true;
            break;
        }
        const double tm = 0.5 * (iv.t0 + iv.t1);
        const double gm = g(tm);
        ++r.evals;
        if (gm > r.best) r.best = gm, r.t = tm;
        q.push({ub(iv.g0, gm, tm - iv.t0), iv.t0, tm, iv.g0, gm});
        q.push({ub(gm, iv.g1, iv.t1 - tm), tm, iv.t1, gm, iv.g1});
    }
    r.ans = r.best >= thr ? 1 : (open ? 2 : 0);
    return r;
}
// cu_edge_clause(): the clause that applies to an edge with end classes ca, cb: 1 R1 (an inside
// end and a beyond end), 2 X (no beyond end, a point with f >= delta + max_tol), 3 D (no inside
// end, a point with f <= delta - max_tol), 0 none, -1 undecided. hi() and lo() are the two closed
// tests (cu_seg_search()'s ans), read only where their clause can apply. X before D (Uday 12-23,
// plan_A.txt U14): on an edge with both ends on the level set both can apply and the proof fixes
// no order. An undecided X leaves the edge undecided (lo() is not read), so D is never chosen
// where X may apply.
template <class H, class L>
int cu_edge_clause(const int ca, const int cb, const H& hi, const L& lo)
{
    if (ca * cb < 0) return 1;
    if (ca != 1 && cb != 1) {
        const int x = hi();
        if (x == 1) return 2;
        if (x == 2) return -1;
    }
    if (ca != -1 && cb != -1) {
        const int d = lo();
        if (d == 1) return 3;
        if (d == 2) return -1;
    }
    return 0;
}
// cu_face_clause(): the clause that applies to a triangle with vertex classes c: 4 TF (no beyond
// vertex, X applies to none of its edges, a point with f >= delta + max_tol), 5 DF (no inside
// vertex, D applies to none of its edges, a point with f <= delta - max_tol), 0 none, -1
// undecided. ex(i), ed(i): X, D on edge i (the edge's own closed test, cu_seg_search()'s ans);
// hi(), lo(): the triangle's closed tests, read only where their clause can apply. TF before DF,
// as X before D; an undecided TF leaves the triangle undecided.
template <class EX, class ED, class H, class L>
int cu_face_clause(
    const std::array<int, 3>& c,
    const EX& ex,
    const ED& ed,
    const H& hi,
    const L& lo)
{
    const auto side = [&](const int bad, const auto& edge, const auto& tri) {
        for (const int v : c)
            if (v == bad) return 0;
        bool open = false;
        for (int i = 0; i < 3; ++i) {
            const int a = edge(i);
            if (a == 1) return 0; // the same clause applies to an edge: not to the triangle
            open = open || a == 2;
        }
        return open ? 2 : tri();
    };
    const int x = side(1, ex, hi);
    if (x == 1) return 4;
    if (x == 2) return -1;
    const int d = side(-1, ed, lo);
    if (d == 1) return 5;
    if (d == 2) return -1;
    return 0;
}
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
    // l_k: EXPERIMENTAL_t_ops_growth_termination_len, explicit and separate from the trace's
    // tolerance. As 2D's.
    const double l_term = m_offset_params.t_ops_growth_termination_len;
    if (!(l_term > 0.))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: EXPERIMENTAL_t_ops_growth_termination_len must be set (> 0)");
    // The stall refinement's state and its log counts (the exit check, below).
    double sr_prev = 0.;
    int sr_cooldown = 0;
    size_t smooth_contact_band_n = 0; // log: of their tries, those the front rule refused, summed
    // Step 9 (the only path since step 9, before it env WMTK_GROW_COLLAPSE_LIMIT_LEN=1): R3b's
    // collapses run with TetWild's limit_collapse_length: the engine
    // refuses a collapse that leaves an edge longer than 4/3 of its target
    // (TetOptimizerMesh::collapse_leaves_long_edge()). 2D: with TriWild's AMIPS rule alone,
    // 110-185 such edges per round, split again by the next round's R3a.
    size_t gap_opp_cuts = 0; // the gap cut's bisections of edges off s with a forbidden end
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
    // Task S1 (12-20), EXPERIMENTAL env WMTK_GROW_FMEMO=1: one band's f kept per query point,
    // keyed by the point's exact bits (a stored value is what bx->distance() returned for those
    // bits, so every result is bit-identical). Cleared when it holds 8M points (memory).
    // Counters by caller (m_caller: Growth, R3b, ...), logged with the TIMES line.
    const int* fmemo_caller = nullptr; // m_caller, declared below
    const auto dist_k = [&](const int k, const Vector3d& q) {
        if (nb == 1) {
            return bx->distance(q);
        }
        double d = std::numeric_limits<double>::infinity();
        for (const int r : pieces[size_t(k)]) d = std::min(d, band_exact_for(r)->distance(q));
        return d;
    };
    // SCRATCH, ablation for the port's milestones only (env WMTK_GROW_SHEET_STAGE): "R" runs the
    // classes, L and R; "RM" adds the tip edges and M without S; unset, the whole rule set.
    // EXPERIMENTAL, not agreed (env WMTK_GROW_SHEET_LABEL=centroid, with WMTK_GROW_CUT=sheet):
    // label rule L'. A tet whose four corners are all on (|f - delta| <= tau) is in the band only
    // if f(centroid) <= delta; it is treated as a tet with an outside corner: not claimed, not
    // read for tips, and taken out of the band if it is in it (a child of a cut, or made by R3).
    // Why it is safe: for an all-on tet with no tip (S and M ran) the whole tet lies at or below
    // delta + tol, so either label meets the volume contract; the sign of f - delta at the
    // centroid only chooses which pair of its faces the front uses, and a sign flip by round-off
    // on a flat tet in a flat sheet changes nothing that is measured. The centroid is read in
    // doubles. Why: the exact model (10 L cases), inward folds c1/c1/b1c1/b1c2 -> 0/0/0/0,
    // overshoot unchanged (<= 0.99 tol), inward M splits ~450 -> 2-15 (coordinator 12-19 21:06).
    // EXPERIMENTAL, not agreed (env WMTK_GROW_SHEET_LABEL=inside): label rule L''. A tet is in
    // the band iff it has an inside corner and no outside corner; a tet with four corners on is
    // never in it (taken out as under L', no centroid test, no sign test anywhere). With rule D
    // on, an all-on tet that dips below delta - tol gets an inside vertex from D and its children
    // are claimed; one that does not dip lies inside the slab and stays out (coordinator 12-19
    // 21:30).
    // EXPERIMENTAL (Task J 12-20, PLAN.md section 4g; each needs WMTK_GROW_CUT=sheet). Three
    // corrections to rule S, each behind its own switch so each can be ablated:
    // - WMTK_GROW_SHEET_CONE=1: the sheet at a corner is the offset of the tangent cone of the
    //   input at the corner's foot a: s(x) = min over the input triangles T containing a of
    //   dist(x, cone_a(T)) - delta, negative distance on the far side of the cone. cone_a(T) is T
    //   continued away from a: its plane (a inside T), the half-plane bounded by the edge's line
    //   (a on an edge), the planar sector at the vertex (a a vertex of T). So a foot on an edge
    //   gives plane, cylinder sector, plane in place of the infinite cylinder, and a foot at a
    //   vertex gives sphere patch, cylinder sectors, planes in place of the full sphere. Why: the
    //   infinite cylinder and the full sphere are not continuations of the level set; past the
    //   sector of a convex input edge the level set goes on as the neighbouring triangle's plane.
    //   MEASURED in the model (RESULTS_S.md section 17): a cut on the cylinder beyond its sector
    //   made a vertex 33 tol inside, which then stood in for every later crossing, and the M + R1
    //   fan followed.
    // - WMTK_GROW_SHEET_X=1 (needs CONE): the crossing rule for a curved sheet. The roots of s on
    //   an edge split it into intervals of one sign; S cuts at a root iff |s| > tau somewhere on
    //   the interval before it and somewhere on the interval after it (for a plane: the old rule,
    //   both ends more than tau away). MEASURED in the model (section 18b, 18c): an edge with ends
    //   at +34.2 and 0.0 tol of the sheet that goes to -4.67 tol between has a root 195 tol from
    //   the on end; the old rule could not cut it, and the M-edge + R-dip chain started there;
    //   with X that case reaches a fixed point in 3 passes.
    // - WMTK_GROW_SHEET_T2=1: for a tip simplex, S uses the sheets at the feet of all corners of
    //   the tets that hold it, not only the simplex's own corners. MEASURED in the model (section
    //   18d): M splits with an inside vertex in the link go to 0 in all 7 inward runs (1-9
    //   before), for +0.7 to +4.6% vertices.
    // EXPERIMENTAL (env WMTK_GROW_SHEET_DFACE=edge, off by default; needs WMTK_GROW_SHEET_D=1):
    // a D-face candidate (a face with no inside corner, lowest point below delta - tol, no edge
    // of it a dip edge, after roots first) is not split at its lowest point; its longest edge is
    // split at its midpoint (the split R3a makes), kind 25 in the cut log. The new vertex takes
    // the class its f gives; R1 and R-dip then act as always, and the faces are judged again.
    // Why (PROVEN, PLAN.md section 4f): for f a distance and a face with corners v_i and longest
    // edge c, f(x)^2 >= min f(v_i)^2 - c^2/3 on the face; so a face with no inside corner and
    // longest edge at most 0.173 delta is not a dip face. A dip face whose edges all pass is too
    // wide for the round part of the input it spans, and halving its longest edge is the
    // refinement that cures it. The midpoint of an edge that is not a dip edge is at most tol
    // below delta, so an R1 cut from it lands next to it. (Termination: the usual longest-edge
    // argument, not proven here.) MEASURED 12-20 (PORT.md section 23): with the lowest-point
    // split, double_sphere_through stops in round 1 on a D-face + R1 chain (rows 19208-20199 of
    // runs/J_s9_double_sphere_through_cxt_k/cuts.txt): each D-face split makes an inside vertex
    // at -1.73 tol, R1 cuts from it toward one fixed outside vertex, and the next dip face is
    // split 0.25 times as far away; the lowest point, the root and the outside vertex become
    // collinear (the tet above the face goes flat), so the chain does not end even in exact
    // arithmetic.
    // EXPERIMENTAL (env WMTK_GROW_SHEET_DEDGE=mid, off by default; needs WMTK_GROW_SHEET_D=1):
    // a D-edge candidate (an edge with no inside end whose lowest point is below delta - tol,
    // after roots first) is halved at its midpoint (kind 26 in the cut log) instead of split at
    // its lowest point. The new vertex takes the class its f gives; R1 and R-dip then act as
    // always. Why: the model's arm DL2 (RESULTS_S.md section 19): with the split at the lowest
    // point, a small delta gives the chain "D-edge at the lowest point near one end, then R1
    // from the new inside vertex, the long piece dips again", which the midpoint ends in 5
    // passes. MEASURED 12-20 (PORT.md section 26): screw15_out stops in round 1 on a take that
    // alternates D-edge (at t = 0.5 of its edge) and R1, positions repeating every 4 generations.
    // EXPERIMENTAL (env WMTK_GROW_SHEET_S=incident, with WMTK_GROW_CUT=sheet): rule S cuts only
    // the edges with an end at a corner of the tip simplex: its own edges first, then each edge
    // (p, c), p a corner, c a vertex of a tet holding the simplex. Why S needs no more: S is there
    // so that no tet holding the simplex keeps a vertex on the far side of a sheet, and one cut of
    // an edge from a corner to that vertex removes it from the tet. MEASURED 12-19 night,
    // t100033_in, the take at 253: the unbounded sheets crossed an edge of the input surface
    // (f = 0, never cut) 100 tol below the level set, and S cut the edges next to it in every
    // sweep, the new vertices converging on two points of that edge; 1445 of the round's 2887 S
    // cuts landed inside.
    // The two tolerances of main.tex, each fixed for the run: vtols[k] = tau, the vertex
    // tolerance (beyond f > delta + tau, inside f < delta - tau), and tols[k] = max_tol > tau, the
    // tolerance of the exit test and of the rise and dip cut rules. tols0[k] is tau too: the
    // vertex tests and the units of the logs that read it.
    std::vector<double> vtols(nb, tol);
    const std::vector<double> tols0 = vtols;
    const auto within_k = [&](const int k, const size_t v) {
        return (nb == 1 ? dist(v) : dist_k(k, P(v))) <= deltas[size_t(k)] + vtols[size_t(k)];
    };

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
    // Task E2, log only: over the tets at the vertices vs, the fold edges (fold_edge_test()) among
    // their edges and the tets above stop_energy.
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
    // The tet with sorted vertices t, if the mesh still has it.
    const auto alive_tet = [&](const T4& t) -> std::optional<size_t> {
        for (const size_t x : tids_at_edge(t[0], t[1])) {
            if (sorted_tet(x) == t) return x;
        }
        return std::nullopt;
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
    // SCRATCH 12-19 night, measurement only (env WMTK_GROW_CUTLOG = a file path): every split here,
    // one line: round, kind (the call site, cut_kind; -1 unset), the new vertex id, the new vertex
    // and the split edge's two ends, doubles.
    int cut_kind = -1, cut_round = 0;
    std::unique_ptr<std::ofstream> cutlog;
    // SCRATCH 12-19 evening, measurement only (env WMTK_GROW_FOLD_TRACE=1): the fold count
    // (count_folds()) after every growth take that changed the mesh; the take's operations
    // (ft_ops: splits by call site, claims, releases) and refusals (ft_ref) kept for the log.
    // WMTK_GROW_FOLD_TRACE_S=<v>: every take at v logged in full, folds or not.
    const size_t ft_s = [] {
        const char* e = static_cast<const char*>(nullptr);
        return e != nullptr ? size_t(std::stoull(e)) : size_t(-1);
    }();
    // Task N-3 (12-20), log only: the vertices Growth makes in a round (every cut-log vertex
    // between the round's start and the end of its Growth), and Growth's cuts by kind and by the
    // tets holding the cut edge or face at the time (0 one of O, 1 else one the band may claim,
    // 2 neither); both logged after R3 with how many of those vertices are still there.
    bool n3_in_growth = false;
    // Task O-2 (12-20), log only, env WMTK_GROW_SHEET_O2TRACE=1: the cut-log row (1-based, over
    // the run) and kind that made each vertex and each tet (the tets at the new vertex after
    // its cut-log row), and whether the tet was positive in double orientation then (for a
    // face split: at the split's own point, before face_split_w() moves the vertex); a dump of
    // the cut edge's star from the 997th pass of a take on (the cycle stops at 1000).
    size_t o2_row = 0;
    // EXPERIMENTAL (env WMTK_GROW_SHEET_VALID=1, with WMTK_GROW_CUT=sheet), Task O-4 (ii): a
    // sheet rule's edge cut (split_at(): R1, R2, R-dip, S, M-edge, D-edge, D-face by its longest
    // edge) that valid_cut() refuses (a child not positive in double orientation) is not made in
    // this pass; the simplex stays as it is and is judged again in the next pass and the next
    // round. Growth never makes a fold; a cut that cannot be made now waits a round. MEASURED
    // 12-20 (PORT.md section 27, O2b_* runs, WMTK_GROW_SHEET_O2TRACE=1): in each of the eight
    // cases that stop in round 1, the cycle's cuts make children not positive in doubles
    // (r2_prism: 445 of 477 D-face cuts by the longest edge, 445 of 4146 R1 cuts; screw15_in: the
    // tets inverted in doubles were born 2 rows after the first such R-dip cut).
    // Task X10 (port_2; EXPERIMENTAL, off by default): WMTK_GROW_TAKE_DEFER=<N>, a take that has
    // made a cut in N passes is ended for the round (no further cut or claim), its vertex left as
    // it is and given no further take this round. MEASURED (port_2 PORT.md section 49): no take of
    // nine runs cut in more than 38 passes, a chain inside one take in 1000; N = 39 changed no md5.
    const size_t take_defer = [] {
        const char* e = static_cast<const char*>(nullptr);
        if (e == nullptr) return size_t(0);
        const long n = std::atol(e);
        return n > 0 ? size_t(n) : size_t(0);
    }();
    std::vector<size_t> x10_def; // per round: the deferred take vertices, in order
    std::map<size_t, std::vector<int>>
        x10_def_rounds; // over the run: rounds in which the vertex was deferred
    std::vector<std::pair<int, std::array<double, 3>>>
        x10_def_pos; // over the run: (round, position) at deferral
    // Task X11 / M (port_2; EXPERIMENTAL, off by default): WMTK_GROW_DEPTH_DEFER=<N>. A vertex's depth in the
    // round: 0 for the vertices Growth began with, depth(s) + 1 for a vertex a take (or a release)
    // at s made. No take at a vertex of depth above N this round, and no exit in a round whose
    // Growth left one (the exit check reads tets alone). MEASURED (port_2 PORT.md sections 50, 51):
    // depth at most 14 over about 43,000 takes of nine runs; the chains of screw15_out at "20" pass
    // 260; N = 15 changed no md5.
    const long depth_defer = [] {
        const char* e = static_cast<const char*>(nullptr);
        if (e == nullptr) return -1L;
        const long n = std::atol(e);
        return n >= 0 ? n : -1L;
    }();
    std::vector<uint32_t> x11_depth; // per round, by vertex id
    const auto x11_dep = [&](const size_t v) { return v < x11_depth.size() ? x11_depth[v] : 0u; };
    std::vector<size_t> x11_left; // per round: the vertices left, in order
    std::vector<double> x11_left_near; // per round, beside x11_left: nearest position left in an
                                       // earlier round, in tau
    // EXPERIMENTAL (Task P, 12-20; Uday's direction: Growth need not do everything in one pass,
    // later rounds keep making it better). Both off by default; unset, sheet39 exactly.
    // WMTK_GROW_SHEET_R1ROUNDS=n: in rounds 1..n Growth applies only R1 and the label (no S, M,
    // D-edge, D-face, R-dip), as #1253 reaches the front; the round's exit check does not end
    // the run in those rounds. Why: PORT.md section 28.10, screw15_out: round 1's Growth made
    // 167614 vertices and R3b's collapse removed 133062 of them (244.6 s of 648.5 s).
    // WMTK_GROW_SHEET_ONESWEEP=1: S, M, D-edge, D-face and R-dip treat only simplices that existed
    // when the round's Growth began (every corner older than it), each at most once per round
    // (S: one sweep); R1 still runs to exhaustion. Tips and dips the cuts leave or make wait for
    // the next round: no sweep loop, no chain inside one Growth. Why: section 28.10, 39240 of
    // screw15_out's 54766 round-1 D-edge splits cut edges whose ends R1 made in the same round.
    const int sheet_r1rounds = [] {
        const char* e = static_cast<const char*>(nullptr);
        return e == nullptr ? 0 : std::atoi(e);
    }();
    // EXPERIMENTAL (T6, 12-22; STATEMENT G' of agents/rule_exit_driven_cuts.txt), env
    // WMTK_GROW_EXIT_CUTS=1, off by default; unset, m26 (TOpsGrow3d_c10a.cpp) exactly.
    // G'1: in every round the take makes only R1 and the label: the three R1ROUNDS gates (R-dip,
    // tips_now() for S and M, rule D) are closed in every round, and unlike R1ROUNDS the exit may
    // pass. G'2: after Growth's fixed point (drain, step passes, STEP_FIX, the R2/R1 alternation)
    // the exit's own scan (keep_scan()'s loops and scope: ks_tip_tet(), ks_dip_tet(),
    // ks_edge_tip() ... ks_face_dip()) lists the failing simplices and each gets ONE split at
    // its extreme point, by the point functions the take's cuts use: a tip edge at its highest
    // point (sheet_tip(), M-edge's point; cut log kind 41), a tip face at its witness
    // (sheet_tip_face(), M-face's; kind 42), a dip edge at the point edge_min() returns below
    // delta - tol (D-edge's; kind 43), a dip face at face_min()'s point (D-face's; kind 44), or
    // under WMTK_GROW_SHEET_DFACE=edge at its longest edge's midpoint, as the take's D-face does
    // then (kind 45). A face is listed only if none of its edges fails (ks_face_tip() and
    // ks_face_dip() return false then). G'3: back to the fixed point (queue1 = every front
    // vertex, drain_e(), the R2/R1 alternation); G'2 and G'3 repeat until the scan finds
    // nothing, a sweep makes no split, or 12 sweeps. Requires WMTK_GROW_SHEET_KEEP=1 (REVIEW 11,
    // L3: KEEP's refusal of an R3 operation that makes or changes a tip or dip simplex closes the
    // split / collapse cycle) and WMTK_GROW_STEP_FIX=1 (the fixed point G'3 returns to). Why:
    // T2 (port_runs_i/T2/T2_report.txt), t100033_in at max_tol 20: round 1's Growth made 16858
    // cut vertices and R3 removed 15316, at least 98% of them made by that Growth.
    std::set<std::array<size_t, 2>> os_done_tip_e, os_done_d_e, os_done_rdip; // per round: treated
    std::set<std::array<size_t, 3>> os_done_tip_f, os_done_d_f;
    std::unordered_map<size_t, std::pair<size_t, int>> o2_vborn;
    std::map<std::array<size_t, 4>, std::tuple<size_t, int, int>> o2_tborn;
    // the star dump: each tet at the edge, its exact and double 6V, its birth; each corner's
    // (f - delta) / tol, class, rounding, birth
    std::function<void(const char*, size_t, size_t, int)> o2_star;
    const auto o2_v6 = [&](const std::array<size_t, 4>& q, double& v6f, double& v6x) {
        const Vector3d e1 = P(q[1]) - P(q[0]), e2 = P(q[2]) - P(q[0]), e3 = P(q[3]) - P(q[0]);
        v6f = e1.dot(e2.cross(e3));
        const Vector3r r0 = m_vertex_attribute[q[0]].pos();
        const Vector3r r1 = m_vertex_attribute[q[1]].pos() - r0,
                       r2 = m_vertex_attribute[q[2]].pos() - r0,
                       r3 = m_vertex_attribute[q[3]].pos() - r0;
        const Rational v6r = r1[0] * (r2[1] * r3[2] - r2[2] * r3[1]) -
                             r1[1] * (r2[0] * r3[2] - r2[2] * r3[0]) +
                             r1[2] * (r2[0] * r3[1] - r2[1] * r3[0]);
        v6x = v6r.to_double();
        // positive in double orientation: is_inverted_f()'s test (orient3d NEGATIVE is positive)
        return wmtk::utils::predicates::orient3d(P(q[0]), P(q[1]), P(q[2]), P(q[3])) ==
               wmtk::utils::predicates::Orientation::NEGATIVE;
    };
    std::unordered_set<size_t> n3_made;
    std::map<int, std::array<size_t, 3>> n3_hold;
    // Task X5 (12-20 night), log only (env WMTK_GROW_X5=1): per vertex, how it was made. At round
    // 1's start every vertex gets a record "original"; every split's new vertex gets one at the
    // split (m_x5_split_hook: the phase, the split edge's two ends with their class at tau and
    // f - delta, and the new vertex's one-ring, as record ids); cut_note() adds Growth's call site
    // (cut_kind). The position and f - delta are read at the next phase boundary (x5_fill()),
    // when the split's own placement is done. Records follow the vertex through consolidations
    // (VertexExtra::m_x5).
    const auto x5_c = [&](const size_t v) {
        const double g = dist(v) - deltas[0];
        return g < -vtols[0] ? -1 : (g > vtols[0] ? 1 : 0);
    };
    const auto cut_note = [&](const size_t m, const size_t a, const size_t b) {
        if (n3_in_growth) n3_made.insert(m);
        ++o2_row;
        if (cutlog) {
            const auto w = [&](const size_t v) {
                const Vector3d& p = m_vertex_attribute[v].m_posf;
                *cutlog << ' ' << p[0] << ' ' << p[1] << ' ' << p[2];
            };
            *cutlog << cut_round << ' ' << cut_kind << ' ' << m;
            w(m);
            if (a != size_t(-1)) {
                w(a);
                w(b);
            }
            *cutlog << '\n';
        }
        cut_kind = -1;
    };
    // WMTK_GROW_ROUND8 (below): run on the vertex each split here makes, once set.
    std::function<void(size_t)> post_split;
    // The split of edge (s, x) at s + fraction (x - s), exact. As 2D's.
    const auto split_from = [&](const size_t s, const size_t x, const Rational& fraction) {
        const Tuple e = tuple_from_edge({{s, x}});
        reserve_free_slots(cell_slot_bound(e), 1);
        m_edge_split_mode = EdgeSplitMode::TSplit;
        m_t_split.local().from = s;
        m_t_split.local().fraction = fraction;
        m_t_split.local().new_vertex = size_t(-1);
        std::vector<Tuple> made;
        if (!split_edge(e, made) || m_t_split.local().new_vertex == size_t(-1)) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow: the split of edge ({}, {}) failed", s, x);
        }
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        keep_order(m_t_split.local().new_vertex);
        cut_note(m_t_split.local().new_vertex, s, x);
        if (post_split) post_split(m_t_split.local().new_vertex);
        return m_t_split.local().new_vertex;
    };

    // Framework, restoring (C)'s splits: a tet at its centroid (split_tet), a face at its
    // centroid (split_face), an edge at its midpoint (split_edge at EdgeSplitMode::Midpoint), at
    // the exact point, never refused. Each new simplex takes the membership in O, the permission
    // and here the band of the old open simplex it lies in. As 2D's, with tets.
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
    const auto split_cells = [&](const Tuple& t, const std::vector<size_t>& tids, const bool tet) {
        std::map<std::array<size_t, 2>, FeatureEdgeAttributes> cache;
        if (m_track_feature_edges) feature_edges_cache(tids, cache);
        const size_t m = vert_capacity();
        reserve_free_slots(cell_slot_bound(t), 1);
        std::vector<Tuple> made;
        if (!(tet ? split_tet(t, made) : split_face(t, made)) || vert_capacity() != m + 1)
            return size_t(-1);
        if (m_track_feature_edges) feature_edges_restore_region(made, cache);
        // kind 11 (a face or tet split), unless the caller is face_split_w() (M-face 21, D-face
        // 23): up to sheet27 those rows carried 11 too (PORT.md section 23). The logged position
        // is the split's own point; face_split_w() then moves the vertex to its exact point.
        if (cut_kind != 21 && cut_kind != 23 && cut_kind != 28 && cut_kind != 42 && cut_kind != 44)
            cut_kind = 11; // T6: 42, 44 // 28: Task X
        cut_note(m, size_t(-1), size_t(-1));
        if (post_split) post_split(m);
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
        const size_t m = split_cells(std::get<0>(tuple_from_face(f3)), ts, false);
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
    // At the midpoint, or with `from_a` at a + *from_a (b - a), exact (the gap cut, below).
    const auto split_mid = [&](const size_t a, const size_t b, const Rational* from_a = nullptr) {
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
        const Tuple t = tuple_from_edge({{a, b}});
        const size_t m = vert_capacity();
        reserve_free_slots(cell_slot_bound(t), 1);
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        if (from_a != nullptr) {
            m_edge_split_mode = EdgeSplitMode::TSplit;
            m_t_split.local().from = a;
            m_t_split.local().fraction = *from_a;
            m_t_split.local().new_vertex = size_t(-1);
        }
        std::vector<Tuple> made;
        if (!split_edge(t, made) || vert_capacity() != m + 1 ||
            (from_a != nullptr && m_t_split.local().new_vertex != m)) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow: the split of edge ({}, {}) failed", a, b);
        }
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        keep_order(m);
        cut_note(m, a, b);
        if (post_split) post_split(m);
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
    // Change A2, Rule F (env WMTK_GROW_CUTS_FAIR=1, needs WMTK_GROW_CUTS=rules; U10): one FIFO
    // list of edges and triangles (sorted vertex ids and a membership set) that lives across
    // takes and rounds. Every split of the grow loop appends the edges, then the triangles, of the
    // tets at its new vertex (post_split); a take at s appends those of the tets at s and empties
    // the list before its claim; every give-up (release_at(), also the step at vertices that are
    // not beyond) empties it first; when queue1 is empty the drain empties it once more, requeues
    // the new vertices' one-rings, and the round goes on. A pop skips a simplex no longer in the
    // mesh, tests it, and splits it if a clause applies. Why: the order is fair (main.tex, the
    // definition before thm:cuts-finite): an edge or triangle E to which a clause applies, in a
    // tet that a split splits, is a face of a tet at the split's new vertex, so it is appended
    // then, behind finitely many items, and popped after finitely many more splits. Without the
    // switch the rules act on St(s) at each take only (main.tex's words), which the note after
    // thm:cuts-finite does not show fair.
    // Rule F's list across operations and rounds is not the manuscript's: the cuts are made in
    // passes per offset step (cu_star()), and lem:steps-fair proves that order fair. Its branches
    // are unreachable.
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
    // 2D's WMTK_GROW_STEP_DUMP and WMTK_GROW_TAKE_FRAMES (log only, 2D's figures) are not ported.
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
    // 12-16 afternoon, output only (WMTK_GROW_END_FRAMES=1): the features file and the
    // start and end frames with the frames off, for the viewer of timing runs.
    const bool end_frames = frames;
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
    assign_bands();
    // Task C6 (12-22 night), EXPERIMENTAL env WMTK_GROW_INIT_BAND_TAG=<tag name> (off by default):
    // the shrink test. The tets carrying that input tag, unless of I, start in O as a claim would
    // put them there: label 2 and a band entry; so do their faces, edges and vertices not of I
    // (vertices: m_is_on_input false, as the take sets it). f stays the distance to I (the distance
    // tree is built from the label-1 complex before t_ops_grow()). Why here: Task C5 gave the label
    // in topological_offset.cpp, before t_ops_grow(), and the setup above set it back to 1 (Z17C5S:
    // 0 label-2 tets with a vertex beyond delta + tau before the first Growth, every release
    // "releasable 0"). One band only.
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
        if (end_frames) std::ofstream(out + "_grow_features.json") << features_json(c);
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
    if (end_frames) frame(out + "_grow_mesh_start.vtu", true);
    band_frame(0);

    // ---- Rounds.
    const int max_rounds = m_offset_params.max_rounds;
    bool converged = false;
    // Check: every tet positively oriented, in its double positions and in its exact ones, at the
    // vertices made since the last check (every tet at the first); a failure stops the run. As
    // 2D's.
    bool stopped = false;
    size_t oriented_from = 0;
    const auto positively_oriented = [&](const int r, const size_t b) {
        std::set<size_t> tids;
        for (size_t v = oriented_from; v < vert_capacity(); ++v) {
            if (!tuple_from_vertex(v).is_valid(*this)) continue;
            for (const size_t tid : get_one_ring_tids_for_vertex(v)) tids.insert(tid);
        }
        oriented_from = vert_capacity();
        size_t nf = 0, nx = 0, ex = size_t(-1);
        for (const size_t tid : tids) {
            const Tuple t = tuple_from_tet(tid);
            const bool f = is_inverted_f(t), x = is_inverted(t);
            nf += f;
            nx += x;
            if ((f || x) && ex == size_t(-1)) ex = tid;
        }
        if (nf + nx == 0) return true;
        // EXPERIMENTAL env WMTK_GROW_CARRY=1 (12-19 morning): only an exact inversion stops the
        // run; a tet inverted in its double positions alone (a corner un-rounded) is carried.
        // Why: the check's premise, "no vertex moves in this loop" (2D's), stopped holding with
        // R3. The engine already carries such a tet: get_quality() reads exact positions when a
        // corner is un-rounded (its true AMIPS, so the exit check counts it bad), and R3d's
        // round_all_vertices() retries the rounding each round, as TetWild does. A tet passing
        // the exit check (AMIPS <= stop_energy) cannot be inverted by rounding its corners.
        // input1_in under c4s: round 2 stopped on 124 tets positive in exact positions.
        const T4 vs = oriented_tet_vids(ex);
        logger().error(
            "\t[grow] round {} batch {}: tets not positively oriented: {} in double positions, {} "
            "in exact positions (e.g. tet {}: vertices {}, {}, {}, {}); the run stops",
            r,
            b,
            nf,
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
        double left_diam = 0;
        size_t cuts = 0, outside_D = 0;
        size_t no_take = 0;
        size_t third = 0; // step 6 S3's third-edge splits
        // Step 6 S4: releases, their edges split at a root, their edges leaving whole (no root).
        size_t releases = 0, release_splits = 0, release_whole = 0;
        size_t splits() const { return split_e + cuts + third + release_splits; }
        void add(const TakeStats& o)
        {
            n_claimed += o.n_claimed;
            n_nothing += o.n_nothing;
            simplices += o.simplices;
            passes += o.passes;
            split_e += o.split_e;
            left += o.left;
            left_diam = std::max(left_diam, o.left_diam);
            cuts += o.cuts;
            outside_D += o.outside_D;
            no_take += o.no_take;
            third += o.third;
            releases += o.releases;
            release_splits += o.release_splits;
            release_whole += o.release_whole;
        }
    };
    TakeStats run_st;
    size_t left_last = 0;
    // EXPERIMENTAL 12-14 (log only, Uday 12-14): why restoring (C) splits. A tet breaks (C)
    // when it has a forbidden face; the face is forbidden by the config (allowed_*_k() false), or
    // only by the band's no-self-contact rule (in O, not in Cl St_O(s)). And the tets' sizes, in
    // l_k: [1, 2), [2, 4), [4, 8), [8, 16), >= 16. MEASURED (contact runs without remeshing,
    // r2_sphere_convex c_in and c): 93k-137k splits restoring (C), 0 in the runs with nothing
    // forbidden or a region forbidden; O's edges within 0.25 delta of a forbidden simplex have a
    // median length of 2.7-3.7 l_k, those beyond 0.5 delta 15-25 l_k.
    struct PassWhy
    {
        size_t by_config = 0, self_only = 0, at_s = 0;
        std::array<size_t, 5> by_size{};
    } pass_why;
    // A distance to the nearer end of a cut edge / l_k, binned in [0, 1e-3, 1e-2, 0.1, 0.5, 1, inf).
    const auto near_bin = [](const double r) {
        return size_t(r < 1e-3 ? 0 : r < 1e-2 ? 1 : r < 0.1 ? 2 : r < 0.5 ? 3 : r < 1 ? 4 : 5);
    };
    // Step 6, the root rule (STEP6_PLAN.md; 2D's the same). A vertex is inside if f_k < delta_k -
    // tol_k, on the level set if |f_k - delta_k| <= tol_k, past if f_k > delta_k + tol_k. The take
    // says the metric cut's rule (S2) and the third-edge splits (S3); R1 skips a past front
    // vertex (the release, S4, removed 12-18: growth is root finding only, Uday). Per
    // round, the third-edge splits, those of an edge with one root found from both ends, and their
    // distance to the nearer end of the edge in l_k bins (near_bin()).
    size_t third_n = 0, third_same = 0;
    std::array<size_t, 6> third_bin{};
    const auto f_band = [&](const int k, const size_t v) {
        return nb == 1 ? dist(v) : dist_k(k, P(v));
    };
    std::function<double(const T4&)> il_fmin_f;
    std::function<double(const T4&, bool&)> il_rise_f; // sets its bool as IlVal::lat
    std::function<std::string(const T4&)> il_tips_f;
    // wanted by the band: an open tet at a take vertex; `old` is the vertex test
    const auto il_band_wants = [&](const T4& t, const bool old) { return old; };
    // The trace from a toward b finds an interior root (0 < fraction < 1, exact).
    const auto root_from = [&](const int k, const size_t a, const size_t b, Rational& fraction) {
        Vector3d p;
        size_t steps = 0;
        return sphere_trace_on_edge(
                   [&](const Vector3d& q) { return dist_k(k, q); },
                   deltas[size_t(k)],
                   P(a),
                   P(b),
                   p,
                   steps,
                   fraction) &&
               fraction > Rational(0) && fraction < Rational(1);
    };
    // EXPERIMENTAL env WMTK_GROW_ROOT_SEARCH=1 (12-18, scratch only, Uday's rule): roots of
    // f_k - delta_k are searched along whole edges, whatever the ends' values (no inside / past
    // case split). R1: at the take, every edge (s, x) not in O and in D(s) is searched from s and
    // cut at its first interior root (replaces S2's skips Q1 and Q2). R2: before the claim, every
    // edge of every candidate is searched; a candidate with an edge past delta_k + tol_k anywhere
    // is not claimed, and such an edge not in O with an interior root is split there as S3
    // splits. The zone cut (Uday, 12-18), for R1's edges and R2's edges not in O alike: an edge
    // l_k or longer with no interior root, both ends in the zone [delta_k - tol_k, delta_k +
    // tol_k], whose middle leaves the zone, is cut where it leaves the zone and where it comes
    // back (the roots of f_k - (delta_k + tol_k) for a stretch past, of f_k - (delta_k - tol_k)
    // for a dip below). R2 decides the pieces again. Why: t100033_in, 1524 of band volume past
    // delta + tol after round 1's growth (1102 such edges with both ends on the level set, 453
    // with one), claimed whole by the vertex test.
    // The value "1" runs R1 and R2; "r1" or "r2" one part alone (ablation); a suffix "nodip"
    // drops the zone cut's dips (ablation: zone cuts for stretches past only).
    std::string root_search_v = [] { return std::string(""); }();
    // SCRATCH 12-19, env WMTK_GROW_CLEAVE=1 ("cut once, then claim"; lattice cleaving's order,
    // Bronson, Levine and Whitaker 2012): each round's growth starts with one cut phase
    // (cleave_phase() below, before the round's takes) that cuts the mesh near the level set by
    // each of its sheets in turn, with the sheet's full surface, and the takes make no contract
    // cut and no contract refusal: every WMTK_GROW_ROOT_SEARCH variant, S2's metric cut, S3's
    // third-edge splits and the face hold are off; a tet is claimed iff its corners pass the
    // vertex test and its side is the band's (the claim's side test, below). The gap cut, (C),
    // R2's restores and the release stay. The value 2 adds the dent splits (cleave_phase()). Why:
    // every failure of the root-search variants came from cuts made inside takes: each cut's new
    // vertex starts a take that searches the new edges and cuts again near the same point (L_out,
    // ROOT_SEARCH c4s with WMTK_GROW_CREASE_EXACT=2: a root cut ping-pong on edge (3449, 4853),
    // copies converging to 1e-9 until a tet flipped in doubles), the spacing rule that braked it,
    // and the slivers among claimed tets that the refusals left, which became the folds (=3: 24 of
    // 63 folds at a root cut the spacing rule refused). One band only (the scratch variants'
    // scope).
    // SCRATCH 12-19, env WMTK_GROW_CUT=e12 (Uday, agreed; spec as the Python model
    // scratchpad/conform/test_e12.py with "v2 mid"): growth's cuts are three splits, made in each
    // take on the edges and faces of the tets of St(s), before the claim:
    //  - E1 (chord): an edge with f(a), f(b) <= delta whose max of f exceeds delta + tol, and
    //    with a claimable tet at it (every corner passes the claim's vertex test), split at its
    //    argmax (e12_edge_max(); skipped without a search when (f(a) + f(b) + |ab|) / 2
    //    <= delta + tol, which bounds the max as f is 1-Lipschitz). Without a claimable tet the
    //    chord bounds no claim (the model's rule; in it, without the gate, folds of 2-9 faces).
    //  - E2 (crossing): an edge with f(a) < delta - tol and f(b) > delta, split at a root of
    //    f = l, l = delta - tol / 2 (e12_root()). Not l = delta: there the claim's vertex test
    //    would decide the new vertex by rounding.
    //  - the face hold's argmax split, with its l_k floor, on faces of vertices older than the
    //    round.
    // Order, in each take: E1 on the star's edges, then E2 on them; the pieces are decided again
    // until a pass splits nothing. E1 is on edges whose vertices are all older than the round
    // (id below n0, the vertex count at the round's growth start, e12_n0); E2 also on edges at a
    // vertex this round's E1 made (e12_e1v), so E2 runs to completion in the round.
    // PROVEN, f 1-Lipschitz (|f(p) - f(q)| <= |p - q|) read at the end values: E1's point p has
    // f(p) > delta + tol >= f(a) + tol, so |pa|, |pb| > tol; E2's has f(p) = l with
    // l - f(a) > tol / 2 and f(b) - l > tol / 2, so |pa|, |pb| > tol / 2. An edge split at
    // fraction t gives each tet at the edge two children of t and 1 - t of its volume, so each
    // child has at least (tol / 2) / |ab| of its parent's.
    // PROVEN, no edge is split twice in a round and the passes end: E1 splits only edges older
    // than the round, each once; an E2 vertex has f in [delta - tol, delta], so no edge at it
    // meets E2's trigger, and an E2 split removes one E2 edge and makes none.
    // Off in this mode, every other growth split site: c3's spacing rule (every site), the
    // crease cuts (c2 / c4, cx_solve()), R1 and R2's root searches, S2 and S3's contract cuts and
    // third-edge splits, WMTK_GROW_CLAIM_REFUSED, warp (c4w / c7w), the dents and the cleave
    // phase. Why: they pile up -- cuts land next to vertices not on the cut edge, which the
    // spacing rule then refuses, leaving the refused cells as slits (FINDINGS_12-18_night.md,
    // the pile-up; WMTK_GROW_CREASE_EXACT=1 / 2 below: with the rule off, root cuts within 1e-12
    // of live vertices until a tet inverted in doubles). Kept: (C)'s splits, the gap cut, O and
    // the bands, the claim (its vertex test, every corner at f <= delta + tol, and the face
    // hold's hold), the release (S4), R3 and the exit check. Edges and faces of I are not split
    // (I is the input, not the band). A candidate edge (a tracked curve's) is held if its max
    // exceeds delta + tol, as the face hold holds faces.
    // WMTK_GROW_E12_CLAIM=delta (measurement): the claim's vertex test (and E1's claimable tet)
    // at f <= delta, the model's claim, instead of f <= delta + tol.
    // The round's counts: splits by kind (0 E1, 1 E2, 2 the face hold's), of them on an edge of O
    // (E1, E2); E1's prefilter skips, searches and their f evaluations; the least distance from a
    // new vertex to its edge's ends (tol) and the least child volume ratio, by kind; faces the
    // hold could not split because a vertex is new; E1's vertices on an edge of O the release
    // later freed; E2 splits of an edge at an E1 vertex.
    struct E12Stats
    {
        std::array<size_t, 3> n{}, in_O{};
        size_t skip = 0, searches = 0, evals = 0, capped = 0, fh_new = 0, released = 0,
               held_edges = 0;
        size_t e2_at_e1 = 0;
        std::vector<double> e2o_hi; // E2 on an edge of O: f - delta at the high end, tol (log only)
        std::array<double, 3> end_min{
            {std::numeric_limits<double>::infinity(),
             std::numeric_limits<double>::infinity(),
             std::numeric_limits<double>::infinity()}};
        std::array<double, 3> ratio_min{{1., 1., 1.}};
    } e12x;
    // The round's counts: edges read, skipped by the prefilter, by one nearest triangle, by the
    // two-line bound; slid; without a target; by end (0 the nearer, 1 the other): full, partial,
    // blocked; the blocks by reason (0 not free, 1 projection, 2 f off delta, 3 inverted, 4 fold);
    // vertices marked on a crease; sizing lowered; edges the halving made splittable and of them
    // split by R3a; collapses refused for a crease vertex; crease vertices R3d froze.
    // The round's counts: edges read, skipped by the prefilter, by the two-line bound, exact
    // maxima read (capped), tip edges, vertices whose sizing it lowered; of the tip edges, split
    // by R3a; after R3, tip edges back (a, b adjacent again) and tip midpoints removed.
    // The cut phase's counts (one round's, logged at its end; by the sheet's dimension: 2 a
    // plane, 1 a cylinder, 0 a sphere), and the takes' tets left unclaimed by the centroid test.
    const bool rs_nodip =
        root_search_v.size() > 5 && root_search_v.substr(root_search_v.size() - 5) == "nodip";
    if (rs_nodip) root_search_v.resize(root_search_v.size() - 5);
    // The value "h" (12-18 night, from the zone cut's pile-up): R1 and R2 with every new vertex
    // exactly on delta_k or past the zone (h_search() below).
    // The value "c" (12-19 night): h, its crease split replaced by a vertex on the level set's
    // crease line (c_crease below).
    // The value "c2" (12-19 night): c, its bisection replaced by Dual Contouring's point (Ju et
    // al. 2002) from Hermite data, the feet and normals at the edge's ends.
    // The value "c3" (12-19 night, PROVISIONAL): c2, and no new vertex (a root cut, p* or q)
    // within tol of a vertex of the cells around the edge it cuts (c3_near() below).
    // The value "c4" (12-19 night): c3, and where c2's construction cuts nothing (singular, p* off
    // the edge, within tol of an end, or not past), h's step: e split at its highest sample p,
    // then (v, p) at its first crossing of delta from p; c3's rule on both, both or neither.
    // The value "c6" (12-19 night): c4, and a past edge refuses its candidates unless it is in
    // O, or its crease attempt (c2, then h's step) made no cut because c3's rule refused p or q.
    // The value "c6x": c6 with the exit check after R3 (growth, R3, the exit check).
    // The value "c7" (12-19 night): c4, and when a pass cuts nothing, a candidate tet with a past
    // edge is kept for the claim iff c(t) = int_t (f - delta) dV < 0 (ExactBandIntegral::value(),
    // main's band term), whatever made its cut impossible. Why: main's band term is minimised by
    // {f < delta}, so for one cell growth can no longer split, its sign is the optimal decision.
    // Faces and edges with a past edge stay refused (c(t) is a volume integral).
    // The values "c4s" and "c7s" (12-19 night): c4 and c7, with c3's rule checked against every
    // live vertex within tol (a uniform grid of cell size tol), not only the vertices of the
    // cells around the edge. Why: t100033_in under c7, round 1, the take at s 9240 ran a 7-pass
    // cycle that made the same p and q again (within 1e-9 delta) for 500 passes; at pass 60 the
    // new p had 5 live vertices within 1e-9 delta, none in the cells around the edge it cut
    // (layers of near-flat cells between the copies).
    // The values "c4t" and "c7t" (12-19 night): c4s and c7s, and where the deepest corner's
    // crease attempt (c2, then h's step where c2's construction cuts nothing) makes no cut, the
    // next corner below the zone, in order of depth, until one cuts or none is left. Why: any
    // corner below the zone gives a cut between the part inside and the part past; the deepest
    // was an arbitrary choice.
    // The values "c4v" and "c7v" (12-19 night, PROVISIONAL: a split refusal): c4s and c7s, and a
    // growth cut (R1's or R2's root cut, the crease p and q, h's step's p and q) is made only if
    // every child tet is positive in double orientation at the double position the split keeps
    // (valid_cut() below); a crease pair both or neither. Why: input1_in under c4s, round 2, the
    // 54th take made 124 tets positive in exact positions and negative in double ones (6V exact
    // 2e-18 to 2e-17), and the run stopped.
    // The value "e" (12-19 night, EXPERIMENTAL): #1253's growth unchanged (the switch-off path:
    // S2's and S3's cuts, the vertex-test claim), and at the claim a candidate tet with a corner
    // in the zone (|f - delta| <= tol) is claimed only if c(t) = int_t (f - delta) dV < 0
    // (ExactBandIntegral::value(), main's band term, as c7). Faces, edges and tets with no corner
    // in the zone: #1253's rule. No new cut. Why (Uday's volumetric idea, simplest form): the
    // cells near the level set labelled by the sign of main's band term on the current mesh;
    // R3 refines and the next round decides again.
    const bool rs_e = root_search_v == "e";
    // The values "c4w" and "c7w" (12-19 night, EXPERIMENTAL; Isosurface Stuffing's warp, Labelle
    // and Shewchuk 2007): c4s and c7s, and where growth would cut edge (a, b) at a root p (R1's
    // and R2's root cuts) three options: cut at p, move a to p, or move b to p (w_options()
    // below). "c4wc" and "c7wc" add the per-edge crease vertex (w_crease() below).
    const bool rs_c4wc = root_search_v == "c4wc", rs_c7wc = root_search_v == "c7wc";
    const bool rs_c4w = root_search_v == "c4w" || rs_c4wc;
    const bool rs_c7w = root_search_v == "c7w" || rs_c7wc;
    const bool rs_w = rs_c4w || rs_c7w, rs_wc = rs_c4wc || rs_c7wc;
    const bool rs_c7v = root_search_v == "c7v";
    const bool rs_c4v = root_search_v == "c4v";
    const bool rs_cv = rs_c4v || rs_c7v;
    const bool rs_c7t = root_search_v == "c7t";
    const bool rs_c4t = root_search_v == "c4t";
    const bool rs_ct = rs_c4t || rs_c7t;
    const bool rs_c7s = root_search_v == "c7s" || rs_c7t || rs_c7v || rs_c7w;
    const bool rs_c4s = root_search_v == "c4s" || rs_c4t || rs_c4v || rs_c4w;
    const bool rs_sgrid = rs_c4s || rs_c7s;
    const bool rs_c7 = root_search_v == "c7" || rs_c7s;
    const bool rs_c6x = root_search_v == "c6x";
    const bool rs_c6 = root_search_v == "c6" || rs_c6x;
    const bool rs_c4 = root_search_v == "c4" || rs_c6 || rs_c7 || rs_c4s;
    const bool rs_c3 = root_search_v == "c3" || rs_c4;
    const bool rs_c2 = root_search_v == "c2" || rs_c3;
    const bool rs_c = root_search_v == "c" || rs_c2;
    const bool rs_h = root_search_v == "h" || rs_c;
    // Task C10: =tet keeps C9's form (B's other side bounded on the whole tet); =1 reads it on T's
    // edges and faces
    // Task G1 (12-21), EXPERIMENTAL env WMTK_GROW_LC_GUARD=1 (off by default; agents/rule_G_guard.txt, its
    // SPECIFICATION FOR THE CODER). Invariant: every change of a tet's label that Growth makes
    // passes main's one-cell label-change test (label_change::keeps_topology_3d,
    // LabelChangeTest.hpp, Theorem 2), main's ball rule (keeps_topology_ball_3d) or main's sequence
    // of proven steps (steps_ok, Optimize3d.cpp), read on the labels as they stand, so each change
    // keeps every stratum of tet types (the band, its front, the input region, the box) up to a
    // homeomorphism isotopic to the identity, and the front stays a manifold surface from a
    // manifold start. Types: main's (label, topology tag set) plus the band index for label 2; the
    // box is the test's own outside. Marks: a face of the input complex (face label 1) or with no
    // tet across (the box); an edge of label 1 or on a marked face; a vertex of label 1 or on a
    // marked edge. Tagged feature edges and anchors are not marked (task
    // G1, point 3). Why: Task N1 (port_runs_i/N1/N1_report.txt) found every edge with more than two front faces and
    // every vertex whose front faces form more than one group, in three traced runs, made by a
    // statement of Growth that sets a tet's label with no topology test: release_at() (PR 1253's
    // cases) and the take's commit (ours: labels 2 0 0 2 0 0 around an edge). The guard acts only
    // for a band whose self_touch is 0.
    std::vector<char> g_act(nb, 0);
    bool g_any = false;
    for (const char a : g_act) g_any = g_any || a != 0;
    // Task G1b (T3): the scope of the two types, checked at the start with the guard on; each is an
    // error that stops the run: more than one band (a band other than the tet's own would need a
    // type of its own, not coded); a face of the input complex that no tet of label 1 holds
    // (lower-dimensional input: the solid region has no volume there). Both counts are logged in
    // any case.
    std::set<int> g_exit_guard_rounds; // Task G1b: rounds whose exit check was held only by the
                                       // guard (definition at the exit check)
    const auto g_on_k = [&](const int k) {
        return k >= 0 && size_t(k) < nb && g_act[size_t(k)] != 0;
    };
    using GTags = std::decay_t<decltype(m_offset_params.topology_tags(m_tet_attribute[0].tag))>;
    struct GType
    {
        int label = 0, band = -1;
        GTags tags;
        bool operator==(const GType& o) const
        {
            return label == o.label && band == o.band && tags == o.tags;
        }
    };
    const label_change::TetView g_view{*this};
    // Task G1b (T1, rule_G_guard.txt's CORRECTION AFTER THE FIRST MEASUREMENT): two kinds of type.
    // SOLID (label 1, set here as 1): a tet of label 1 (the input complex) or 2 (the band), with no
    // tag set; OPEN (0): a tet of label 0 with its topology tag set as main has it. A change is
    // asked as OPEN -> SOLID (the take's commit) or SOLID -> OPEN (a release); the label written
    // stays 2 or 0. Why: with main's types (label 1 and 2 apart) rule L1 refused every first tet
    // next to the input complex, as no neighbour had the band's type. MEASURED (Task G1, m9): 0
    // tets committed; 26668 (p05_piece15_in, PR 1253's behaviour) and 575160 (t100033_in at 0.20
    // delta) refused by L1.
    const auto g_type = [&](const size_t c) {
        GType r;
        r.label = m_tet_attribute[c].label != 0 ? 1 : 0;
        r.band = -1;
        if (r.label == 0) r.tags = m_offset_params.topology_tags(m_tet_attribute[c].tag);
        return r;
    };
    const auto g_to = [&](const size_t c, const int to_label, const int to_band) {
        (void)to_band;
        GType r;
        r.label = to_label != 0 ? 1 : 0;
        r.band = -1;
        if (r.label == 0) r.tags = m_offset_params.topology_tags(m_tet_attribute[c].tag);
        return r;
    };
    // Task G1b (T2): marks, the box only: a face with no tet across, and the edges and vertices of
    // such a face. Nothing of the input complex: the band's first layer changes exactly the tets on
    // the input complex's boundary.
    const auto g_mark_face = [&](const std::array<size_t, 3>& fv) {
        F3 f{{fv[0], fv[1], fv[2]}};
        std::sort(f.begin(), f.end());
        return tids_at_face(f).size() < 2; // the box
    };
    const auto g_mark_edge = [&](const size_t a, const size_t b) {
        for (const size_t t : tids_at_edge(a, b))
            for (const size_t z : sorted_tet(t)) {
                if (z == a || z == b) continue;
                if (g_mark_face({{a, b, z}})) return true;
            }
        return false;
    };
    const auto g_mark_vertex = [&](const size_t v) {
        for (const size_t t : tids_at(v))
            for (const size_t w : sorted_tet(t))
                if (w != v && g_mark_edge(v, w)) return true;
        return false;
    };
    // G1: tet t to (to_label, to_band), on the labels as they stand
    const auto g1 =
        [&](const size_t t, const int to_label, const int to_band, label_change::Refusal* why) {
            return label_change::keeps_topology_3d(
                g_view,
                t,
                g_to(t, to_label, to_band),
                g_type,
                g_mark_face,
                g_mark_edge,
                g_mark_vertex,
                why);
        };
    // Task G2 (12-21), log only (WMTK_GROW_LC_LEFT=1): where main's test refuses tet t's change to
    // to_label: the rule and the simplex of t, read in the test's own order (LabelChangeTest.hpp,
    // keeps_topology_3d: L1; M on the four faces; the edges i < j: M, then L2; the vertices: M,
    // then L3 (i), (ii), (iii)) with the guard's types and marks, and with the header's own
    // helpers. The test returns the rule only; the lead asked for the simplex (Task G2, A.2). why
    // None: the test passes now.
    const auto g_set = [&](const size_t t, const int to_label, const int to_band) {
        const T4 q = sorted_tet(t);
        m_tet_attribute[t].label = to_label;
        if (to_label == 2 && to_band >= 0)
            tband[q] = to_band;
        else
            tband.erase(q);
    };
    // The tets a take's commit refused in the round, each with its vertices' positions (logs
    // only). A refused tet stays a candidate of every later claim: the claim takes "all
    // d-simplices of GD(s) at s that are not in O and whose vertices all have f <= delta + tau"
    // (main.tex, sec:offset).
    // Task G2 (12-21), log only, EXPERIMENTAL env WMTK_GROW_LC_LEFT=1 (off by default; needs
    // WMTK_GROW_LC_GUARD=1): the rule and the simplex of each tet the take's commit refused this
    // round, read when it was refused (g_where()).
    struct GRound
    {
        std::array<size_t, 5>
            why{}; // the take's refused tets by their last refusal (index: Refusal)
        size_t refused = 0, inside = 0, tests = 0, committed = 0, rel_ref = 0, other_ref = 0,
               lc_ref = 0, v3_ref = 0;
        double inside_min = std::numeric_limits<double>::infinity(),
               rel_max = -std::numeric_limits<double>::infinity();
    };
    GRound g_round, g_total;
    size_t g_scan_n = 0, g_scan_max_e = 0, g_scan_max_v = 0, g_scan_bad = 0;
    double g_scan_s = 0;
    // G5: the whole-mesh scan. A front face is a face between a tet of label 1 or 2 and a tet of
    // label 0 (task G1's words; the box is not a tet). Counts: edges with more than two front
    // faces, vertices whose front faces form more than one group (faces joined across the edges at
    // the vertex). With the guard on both must be 0.
    const auto g_ring = [&](const size_t a,
                            const size_t b) { // the labels around edge a-b in cyclic order
        const std::vector<size_t> ts = tids_at_edge(a, b);
        const auto across = [&](const size_t t, const size_t z) -> size_t {
            F3 f{{a, b, z}};
            std::sort(f.begin(), f.end());
            for (const size_t t2 : tids_at_face(f))
                if (t2 != t) return t2;
            return size_t(-1);
        };
        size_t start = ts.empty() ? size_t(-1) : ts[0];
        for (const size_t t : ts)
            for (const size_t z : sorted_tet(t))
                if (z != a && z != b && across(t, z) == size_t(-1)) start = t;
        std::string r;
        std::set<size_t> seen;
        for (size_t cur = start; cur != size_t(-1) && seen.insert(cur).second;) {
            r += fmt::format(" {}", m_tet_attribute[cur].label);
            size_t nx = size_t(-1);
            for (const size_t z : sorted_tet(cur))
                if (z != a && z != b) {
                    const size_t o = across(cur, z);
                    if (o != size_t(-1) && !seen.count(o)) nx = o;
                }
            cur = nx;
        }
        return fmt::format("edge {}-{}: labels around it (tets {}):{}", a, b, ts.size(), r);
    };
    const auto g_scan = [&](const int rnd, const char* when) {
        const double t0 = elapsed();
        std::map<E2, size_t> ec;
        std::map<size_t, std::vector<F3>> vf;
        for (const Tuple& t : get_faces()) {
            const std::optional<Tuple> o = t.switch_tetrahedron(*this);
            if (!o) continue;
            if ((m_tet_attribute[t.tid(*this)].label != 0) ==
                (m_tet_attribute[o->tid(*this)].label != 0))
                continue;
            const auto fv = get_face_vids(t);
            F3 f{{fv[0], fv[1], fv[2]}};
            std::sort(f.begin(), f.end());
            for (int i = 0; i < 3; ++i) {
                ++ec[ekey(f[size_t(i)], f[size_t((i + 1) % 3)])];
                vf[f[size_t(i)]].push_back(f);
            }
        }
        std::vector<E2> bad_e;
        for (const auto& [e, n] : ec)
            if (n > 2) bad_e.push_back(e);
        size_t bad_v = 0;
        std::vector<size_t> bad_vs;
        for (const auto& [x, ff] : vf) {
            std::vector<size_t> p(ff.size());
            std::iota(p.begin(), p.end(), size_t(0));
            const std::function<size_t(size_t)> root = [&](const size_t i) {
                return p[i] == i ? i : (p[i] = root(p[i]));
            };
            std::map<size_t, size_t> first;
            for (size_t i = 0; i < ff.size(); ++i)
                for (const size_t v : ff[i]) {
                    if (v == x) continue;
                    const auto [it, ins] = first.insert({v, i});
                    if (!ins) p[root(i)] = root(it->second);
                }
            size_t g = 0;
            for (size_t i = 0; i < p.size(); ++i) g += root(i) == i ? 1 : 0;
            if (g > 1) {
                ++bad_v;
                if (bad_vs.size() < 5) bad_vs.push_back(x);
            }
        }
        const double dt = elapsed() - t0;
        g_scan_s += dt;
        ++g_scan_n;
        g_scan_max_e = std::max(g_scan_max_e, bad_e.size());
        g_scan_max_v = std::max(g_scan_max_v, bad_v);
        logger().info(
            "\t[grow] round {} LC_GUARD scan {}: edges with more than two front faces {}, vertices "
            "whose front faces form "
            "more than one group {}; scan {:.3f} s",
            rnd,
            when,
            bad_e.size(),
            bad_v,
            dt);
        if (bad_e.empty() && bad_v == 0) return;
        ++g_scan_bad;
        std::string w;
        for (size_t i = 0; i < bad_e.size() && i < 5; ++i)
            w += " [" + g_ring(bad_e[i][0], bad_e[i][1]) + "]";
        for (const size_t x : bad_vs) w += fmt::format(" [vertex {}]", x);
        logger().error(
            "\t[grow] round {} LC_GUARD scan {}: the front is not a manifold surface with the "
            "guard on: edges with more "
            "than two front faces {}, vertices whose front faces form more than one group {};{}",
            rnd,
            when,
            bad_e.size(),
            bad_v,
            w);
    };
    // Task B1 (12-21), EXPERIMENTAL, both OFF BY DEFAULT (Uday 19:15: the manuscript's step plus
    // two rules for the
    // volumetric case; agents/rule_G_guard.txt, REVIEW 4 and REVIEW 5, both proved and reviewed).
    // Rule A, env WMTK_GROW_PURE=1 (purity): when release_at() gives tets up, every face, edge and
    // vertex of them with label 2 that no solid tet (label 1 or 2) holds any more, and no simplex
    // of O one dimension up, leaves O, link simplices included. Simplices of label 1 and simplices
    // of the tracked complex (a feature of dimension <= 2) are never touched. Why: REVIEW 3 (F3)
    // and A2's record 5: a link face left in O by a release counts in Cl St_O of its vertices, so S
    // full can fail at a later take and a whole star can make the band touch itself (K3). Rule B,
    // env WMTK_GROW_DISC=1 (the disc condition, REVIEW 4 C* and REVIEW 5 E2, E3). L is the link of
    // s, closed on the box by a cone over its boundary edges from one extra point (its triangles
    // are not solid). The disc test of a set X of triangles of L: X = L passes; else X must be
    // non-empty, connected through shared edges, one fan at each of its vertices, and the rest of L
    // connected through shared edges (REVIEW 4, point 4). Take: D u P must pass (D the link
    // triangles of the solid tets at s, P those of the tets to be claimed); else each piece Q of P
    // (pieces joined through a vertex) is claimed iff D u Q passes, the others are left out.
    // Release: the mirror, with U (the link triangles of the open tets at s, plus the cone) and the
    // mirrored forbidden rule. MEASURED (Task A2, 26 runs): every place where the band touches
    // itself at the end was made by a change that fails this test.
    // One switch, env WMTK_GROW_RULES=1 (Uday 12-23): Rules 1 and 2 as the manuscript states them.
    // It sets what were five switches, all together: Rule A above (purity, Rule 1), rule B (disc),
    // Rule 2 (links, Task LK1 below, which replaces the disc test wherever it decides), Rule 2 at
    // the lower-dimensional part of I (LINKS_ILOW) and the gap cut on simplices of every dimension
    // (GAP_ALLDIM). Unset: every path as before, md5-identical.
    const size_t b1_omega = std::numeric_limits<size_t>::max(); // the cone's extra point
    struct B1Link
    {
        std::map<size_t, F3> tri; // per tet at s, its link triangle (sorted)
        std::vector<F3> cone; // one triangle per boundary edge of L (s on the box)
    };
    const auto b1_link = [&](const size_t s) {
        B1Link r;
        std::map<E2, size_t> ec;
        for (const size_t t : tids_at(s)) {
            F3 f{{0, 0, 0}};
            size_t i = 0;
            for (const size_t v : sorted_tet(t))
                if (v != s && i < 3) f[i++] = v;
            r.tri[t] = f;
            for (const E2& e : edges_of_face(f)) ++ec[e];
        }
        for (const auto& [e, n] : ec)
            if (n == 1) r.cone.push_back(F3{{e[0], e[1], b1_omega}});
        return r;
    };
    // the pieces of a set of tets at s, by their link triangles joined through a vertex
    const auto b1_pieces = [&](const std::vector<size_t>& ts, const B1Link& lk) {
        std::vector<size_t> p(ts.size());
        std::iota(p.begin(), p.end(), size_t(0));
        const std::function<size_t(size_t)> r = [&](const size_t i) {
            return p[i] == i ? i : (p[i] = r(p[i]));
        };
        std::map<size_t, size_t> first;
        for (size_t i = 0; i < ts.size(); ++i)
            for (const size_t v : lk.tri.at(ts[i])) {
                const auto [it, ins] = first.insert({v, i});
                if (!ins) p[r(i)] = r(it->second);
            }
        std::map<size_t, std::vector<size_t>> g;
        for (size_t i = 0; i < ts.size(); ++i) g[r(i)].push_back(ts[i]);
        std::vector<std::vector<size_t>> out;
        for (auto& [k0, v] : g) out.push_back(v);
        return out;
    };
    // sig (sorted vertices) lies on the box: it is a face of a face with one tet
    const auto b1_on_box = [&](const std::vector<size_t>& sig) {
        for (const size_t t : tids_at(sig[0]))
            for (const F3& f : faces_of(sorted_tet(t))) {
                bool all = true;
                for (const size_t x : sig) all = all && std::find(f.begin(), f.end(), x) != f.end();
                if (all && tids_at_face(f).size() == 1) return true;
            }
        return false;
    };
    // Task PO1 (12-22), the manuscript's "Partial operations (option)", env WMTK_GROW_DISC_PARTS=1
    // (off by default; read only under WMTK_GROW_DISC=1). Unset: when the tets an operation would
    // change at s fail Rule 2 together, the operation is not made and no part is tried (the claim
    // at the take's commit, the give-up in c2_rule_b(), which the step's evaluation, the release
    // and the exit's evaluation share, so all of them read one rule). =1: the set is split into the
    // pieces of b1_pieces() and each piece that passes Rule 2 alone is made (the behaviour before
    // PO1). Why an option: the result of the parts depends on the order in which they are made, and
    // the manuscript states the rule without it. A refused set is recorded as before (g_R for the
    // claim, the tets left at s for the give-up).
    const bool po_parts_on = [] {
        const char* e = std::getenv("WMTK_GROW_DISC_PARTS");
        return e != nullptr && std::string(e) == "1";
    }();
    // per round, [0] claims at the take's commit, [1] give-ups at the release: whole sets refused
    // by Rule 2; of them made in parts (at least one part made, WMTK_GROW_DISC_PARTS=1); of them
    // not made (no part made, or the switch unset)
    std::array<size_t, 2> po_parts{}, po_none{};
    // Task LK1 (12-22), env WMTK_GROW_LINKS=1 (off by default; read only under WMTK_GROW_DISC=1):
    // claims and give-ups decided by main.tex's Rule 1 (purity), Rule 2 (links) and the meeting
    // set (the comment at LkOver below). Unset: every path as before (outputs md5-identical).
    // Refused at start: without WMTK_GROW_PURE=1 (Theorem 7 assumes Rule 1, which the give-up
    // applies only under it); with WMTK_GROW_DISC_GAP (its cut serves only the give-up side's take
    // on W, which this switch no longer calls); with WMTK_GROW_LC_GUARD (a second test on the same
    // operations). WMTK_GROW_LINKS_CHECK=1 (diagnostic, changes no decision): after each write,
    // the labels of the changed simplices are compared with the tested state; mismatches counted
    // (expected 0).
    // Three switches read only under WMTK_GROW_LINKS=1, EXPERIMENTAL, off by default; unset, the
    // outputs are md5-identical to WMTK_GROW_LINKS=1 alone. WMTK_GROW_LINKS_ILOW=1: Rules 1 and 2
    // for any input I (the comment at lk_low_f() below). WMTK_GROW_GAP_ALLDIM=1: the gap cut on
    // simplices of every dimension (the comment at breaking_raw() in the take).
    // WMTK_GROW_GAP_GIVEUP=1: the gap cut at s before a give-up (the comment in release_at()).
    logger().info(
        "\t[grow] WMTK_GROW_RULES 1 (LINKS_ILOW 1, GAP_ALLDIM 1), WMTK_GROW_GAP_GIVEUP {}",
        0);
    // over the run, [0] claims, [1] give-ups: whole sets refused by Rule 2 whose refusing vertex
    // lies in I_{<k} (0 under WMTK_GROW_LINKS_ILOW, which tests no such vertex); whole sets refused
    // by Rule 2 at an edge with both ends in I_{<k}
    std::array<size_t, 2> lk_low_n{}, lk_edge_n{};
    // over the run, WMTK_GROW_GAP_ALLDIM: breaking edges and faces at s in the gap cuts, and the
    // edges split that no breaking tet's cut splits
    size_t gap_lo_e = 0, gap_lo_f = 0, gap_lo_cuts = 0;
    // over the run, the pre-condition at s before a give-up (counted where release_at() makes the
    // cut under WMTK_GROW_GAP_GIVEUP): give-ups looked at; with a breaking simplex of size >= l_k;
    // of them with one through s; of them where the gap cut splits an edge of O at s; cuts made
    std::array<size_t, 5> gap_gu{};
    // per round, [0] claims, [1] give-ups, applied operations only (a whole set; a part is not
    // counted): refused by Rule 2 at s; by Rule 2 at another vertex of C only; by the meeting set;
    // of the Rule 2 refusals, those failing already in S; whole sets made; LINKS_CHECK mismatches
    std::array<size_t, 2> lk_r2s{}, lk_r2o{}, lk_meet{};
    size_t lk_lines = 0; // refusal lines printed this round (first 40)
    const auto lk_cur_t = [&](const size_t t) { return m_tet_attribute[t].label; };
    const auto lk_cur_f = [&](const F3& f) { return m_face_extra[fid_of(f)].label; };
    const auto lk_cur_e = [&](const E2& e) { return m_edge_attribute[eid_of(e[0], e[1])].label; };
    const auto lk_cur_v = [&](const size_t v) { return m_vertex_extra[v].label; };
    // Task LK1 (12-22), env WMTK_GROW_LINKS=1 (read only under WMTK_GROW_DISC=1; needs
    // WMTK_GROW_PURE=1): the local growth operation of main.tex section 4.1 (growth in one
    // dimension, g = k = 3). S and L are O before and after the operation, S the smaller (claim: S
    // before; give-up: S after); C = the changed tets with their faces. An operation is made only
    // if Rule 1 (purity) holds after it, Rule 2 (links) holds at every vertex of C in S and in L,
    // and, unless O may touch itself, C n S is contractible (the meeting set, Theorem 3: then S in
    // L is a homotopy equivalence). The tests read two states: the current labels, and an overlay
    // of the changed labels on them (LkOver); nothing is written before the decision, and the write
    // applies the overlay that was tested. Why: the give-up of the base code tests the open side W
    // with "W outside its closed star at s is forbidden", the front clause removed from main.tex on
    // 12-22 (gk_mirror.review.txt); it accepts a give-up that leaves a point of I apart from the
    // rest of O (2D: I = {p}, O = (p,a,b) + (a,b,c), give up (p,a,b) at p), which the meeting set
    // refuses.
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
    // faces; a point of I on no edge of I is not in it. WMTK_GROW_LINKS_ILOW=1, Rules 1 and 2 for
    // any input I: Rule 1, every simplex of O is a face of a tet of O or a simplex of I, and a
    // give-up never removes a simplex of I (label 1; lk_after_giveup()). Rule 2 (thm:manifold), in
    // S and in L, at every vertex and edge tau of C: tau not in I_{<k}, Lk_{O_k}(tau), read from
    // the tets of O alone, is a ball, a sphere, or empty; tau in I_{<k}, no test, because for
    // k = d the condition there (the link embeds in the sphere) always holds. An edge is tested
    // only when both its ends are in I_{<k}: at any other edge the test at an end decides.
    // Failure that motivated it: the rule without it reads the edges and triangles of a curve or
    // surface of I as part of Lk_O(v), so it refused every claim there, already in S. MEASURED
    // (12-22, the 9-case subset): the 6 cases whose I is a curve or a surface claimed nothing in 30
    // rounds. I_{<k} is not stored. It is read from label 1, which is set once from the input and
    // which every operation keeps on the image of I: a split gives each new simplex the label of
    // the open simplex it lies in; a claim and a give-up write no label 1 and change none; a swap
    // keeps the labels of the old faces and edges it keeps, and a flip of two faces of I gives the
    // new two label 1; a collapse gives merged simplices label 1 if either had it (closed_label()),
    // and moves I only along itself. lk_low_state() checks its topology each round (log only).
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
    // Rule 2 (links) at v in the state ov: Lk_O(v), the simplices of the link of v that span with v
    // a simplex of O, is a 2-ball, a 2-sphere, or empty, and empty only if v is not in O or is a
    // point of I (label 1) in no tet of O. X = the link triangles of the tets of O at v; a labelled
    // edge (v, y) or face (v, a, b) whose link simplex is not a face of a triangle of X makes
    // Lk_O(v) not pure, so neither a ball nor a sphere. Else X must have one fan at each of its
    // vertices (joined through edges at that vertex), be connected through edges, and have V - E +
    // F = 1 or 2: X lies in Lk(v), a 2-sphere or a 2-disc, so it is a planar surface, and a
    // connected planar surface has V - E + F = 2 minus its number of boundary circles. Reads the
    // star of v only. lk_shape(), on X alone (Lk_{O_k}(v)): 0 empty, 1 a 2-ball or a 2-sphere, 2
    // neither. Under WMTK_GROW_LINKS_ILOW lk_links_ok() reads X alone and passes at I_{<k}.
    const auto lk_shape = [&](const size_t v, const LkOver& ov) {
        const std::vector<size_t> ts = tids_at(v);
        std::vector<F3> X;
        std::set<E2> xe;
        std::set<size_t> xv;
        for (const size_t t : ts) {
            if (lk_t(t, ov) == 0) continue;
            F3 f{{0, 0, 0}};
            size_t i = 0;
            for (const size_t x : sorted_tet(t))
                if (x != v && i < 3) f[i++] = x;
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
    // Rule 2 (links) at an edge e in the state ov (WMTK_GROW_LINKS_ILOW): Lk_{O_k}(e), the edges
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
    const auto lk_after_claim = [&](const std::vector<size_t>& T, LkOver ov) {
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
    const auto lk_after_giveup = [&](const std::vector<size_t>& T, LkOver ov) {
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
    // One operation at s on the tets T from the state before (an overlay; empty = the labels):
    // why 0 made, 1 refused by Rule 2 at s, 2 by Rule 2 at another vertex of C only, 3 by the
    // meeting set; in_S: always false (Rule 2 reads the state after only). low: the refusing vertex
    // is in I_{<k}; edge: Rule 2 refused at an edge with both ends in I_{<k} (why 2,
    // WMTK_GROW_LINKS_ILOW).
    struct LkRes
    {
        int why = 0;
        bool in_S = false, low = false, edge = false;
        std::array<long, 3> betti{{0, 0, 0}};
        LkOver after;
    };
    const auto lk_decide = [&](const size_t s,
                               const std::vector<size_t>& T,
                               const bool is_claim,
                               const bool self,
                               const LkOver& before) {
        LkRes r;
        r.after = is_claim ? lk_after_claim(T, before) : lk_after_giveup(T, before);
        // S, the smaller of the states before and after; the meeting set is taken in it.
        const LkOver& Sv = is_claim ? before : r.after;
        // Rule 2: "An operation at s is made only if, after it, ... Rule 2 reads only the state
        // after the operation, so it is the same for claims and give-ups" (main.tex, sec:onedim).
        // The state before is not read.
        const LkOver& Av = r.after;
        const auto test = [&](const size_t v) { return lk_links_ok(v, Av); };
        if (!test(s)) {
            r.why = 1;
            r.low = lk_low_v(s);
            return r;
        }
        std::set<size_t> vs;
        for (const size_t t : T)
            for (const size_t x : sorted_tet(t)) vs.insert(x);
        for (const size_t x : vs)
            if (x != s && !test(x)) {
                r.why = 2;
                r.low = lk_low_v(x);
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
        r.in_S = false;
        if (!self) {
            r.betti = lk_betti(T, Sv);
            if (!(r.betti[0] == 1 && r.betti[1] == 0 && r.betti[2] == 0)) r.why = 3;
        }
        return r;
    };
    // The local growth operation at s on the tets T: the whole set if it can be made; else, under
    // WMTK_GROW_DISC_PARTS=1 (pieces != nullptr), main.tex's partial operations: each piece in
    // turn, tested against the state with the earlier pieces made, made if it passes.
    struct LkRun
    {
        std::set<size_t> made;
        LkOver after;
        LkRes whole;
    };
    const auto lk_run = [&](const size_t s,
                            const std::vector<size_t>& T,
                            const bool is_claim,
                            const bool self,
                            const std::vector<std::vector<size_t>>* pieces) {
        LkRun out;
        out.whole = lk_decide(s, T, is_claim, self, LkOver{});
        if (out.whole.why == 0) {
            out.made.insert(T.begin(), T.end());
            out.after = out.whole.after;
            return out;
        }
        if (pieces != nullptr)
            for (const auto& g : *pieces) {
                LkRes p = lk_decide(s, g, is_claim, self, out.after);
                if (p.why != 0) continue;
                out.made.insert(g.begin(), g.end());
                out.after = std::move(p.after);
            }
        return out;
    };
    // Task LK1, log only: the inputs outside main.tex section 4.1's premise (I = tets with their
    // faces, and points), counted on the labels at the start of Growth (O = I here, unless
    // WMTK_GROW_INIT_BAND_TAG): faces and edges of label 1 in no tet of label 1; vertices of label
    // 1 in no tet of label 1 (points of I, or vertices of such faces and edges); vertices of label
    // 1 where Rule 2 (links) fails. No special case follows from them: the rule decides as written.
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
            "Rule 2 (links) fails {}",
            nv1,
            nf,
            ne,
            nv_low,
            nv_pt,
            nv_bad);
    }
    // Task LK1, log only: count an applied operation's whole-set decision (side 0 claim, 1 give-up)
    const auto lk_note = [&](const int side, const size_t s, const LkRun& r, const size_t n) {
        const LkRes& w = r.whole;
        if (w.why == 0) {
            return;
        }
        (w.why == 1 ? lk_r2s : (w.why == 2 ? lk_r2o : lk_meet))[size_t(side)]++;
        lk_low_n[size_t(side)] += w.low;
        lk_edge_n[size_t(side)] += w.edge;
        if (lk_lines++ < 40)
            logger().info(
                "\t[grow] LINKS {} at {} of {} tets refused by {}{}; Betti of the meeting set {} "
                "{} "
                "{}; made in parts {} tets",
                side == 0 ? "claim" : "give-up",
                s,
                n,
                w.why == 1 ? "Rule 2 (links) at s"
                           : (w.why == 2 ? "Rule 2 (links) at another vertex" : "the meeting set"),
                w.why != 3 && w.in_S ? " (failing already in S)" : "",
                w.betti[0],
                w.betti[1],
                w.betti[2],
                r.made.size());
    };
    // WMTK_GROW_DISC_GAP=w (test, 12-21 night): the give-up side cuts (s, w) at min(l/2, |s w|/2) from w, the gap cut's
    // first form (12-14), which the take left for the midpoint on 12-15 (the comment at the cut
    // gives the measurement). Why test it here: the midpoint form leaves the new vertex halfway
    // out, past the level set, and the halving goes on (C1 (a), p05_piece15_in PR-1253: cap at 10
    // rounds, 793 band vertices past the level set at the end).
    struct C1Side
    {
        std::set<size_t> releasable; // label-2 tets at s in D_W(s), after the cut
        size_t thin = 0, thick = 0; // label-2 tets at s not in D_W(s): thinner than l, or not
        std::map<size_t, std::pair<std::vector<size_t>, size_t>>
            forb; // log: per such tet, its first forbidden link
                  // simplex (lowest dimension) and how many
        size_t breaking = 0; // Task C3: tets at s breaking (C) on side 1 with size >= l after the
                             // cut (or with no cut)
    };
    const auto c1_inW_v = [&](const size_t v) {
        for (const size_t t : tids_at(v))
            if (m_tet_attribute[t].label == 0) return true;
        return b1_on_box({v});
    };
    const auto c1_inW_e = [&](const size_t a, const size_t b) {
        for (const size_t t : tids_at_edge(a, b))
            if (m_tet_attribute[t].label == 0) return true;
        return b1_on_box({std::min(a, b), std::max(a, b)});
    };
    const auto c1_inW_f = [&](const F3& f) {
        const auto ts = tids_at_face(f);
        if (ts.size() == 1) return true;
        for (const size_t t : ts)
            if (m_tet_attribute[t].label == 0) return true;
        return false;
    };
    // Task LK1: the give-up at s under WMTK_GROW_LINKS, one routine for the release (applied,
    // counted) and the evaluations (c3_step(), c2_eval()), as c2_rule_b() is today. relb: the
    // band tets at s that may be given up, read from the labels (label 2; a tet of I is never given
    // up); no take() on W, whose clause "W outside its closed star at s is forbidden" is the front
    // clause removed from main.tex. Rule 1, Rule 2 (links) and the meeting set decide (lk_run()).
    const auto lk_giveup = [&](const size_t s, const std::vector<size_t>& relb, const bool count) {
        LkRun r;
        if (relb.empty()) return r;
        const int k = band_v(s);
        const bool self = k >= 0 && self_touch[size_t(k)] != 0;
        std::vector<std::vector<size_t>> pcs;
        if (po_parts_on) pcs = b1_pieces(relb, b1_link(s));
        r = lk_run(s, relb, false, self, po_parts_on ? &pcs : nullptr);
        if (count) {
            lk_note(1, s, r, relb.size());
            if (r.whole.why != 0) {
                ++(r.made.empty() ? po_none[1] : po_parts[1]);
            }
        }
        return r;
    };
    // per round, the give-up side under WMTK_GROW_DISC_GAP
    // Log only (WMTK_GROW_STAR_LOG=1), CONTRA: label-2 tets with a vertex beyond delta + tau (band
    // 0; every run has one band), and those new since the previous count (a new tet, or a vertex
    // moved beyond). REVIEW 6, Q3 (ii).
    // Task C1 (A), log only: the tets a release of this Growth opened, by sorted vertices, with the
    // release's vertex (a tet split after it has new vertices and is not found).
    size_t b1_take_lines =
        0; // b1_rel_u0: releases with U empty (REVIEW 5 asks U non-empty), log only
    // Task RC1, measure only: the label-2 faces, edges and vertices that no tet of O has as a face,
    // after Growth and after each remeshing operation of R3 (close_labels() after an operation only
    // raises labels from the tets, so an operation can leave such a simplex). The first three
    // operations that make the count grow are named in the log.
    std::array<size_t, 3> p1_free_last{};
    size_t p1_named = 0;
    const auto p1_free = [&](const int rnd, const char* op) {
        std::array<size_t, 3> c{};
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
    const auto g_add = [](GRound& t, const GRound& r) {
        for (size_t i = 0; i < 5; ++i) t.why[i] += r.why[i];
        t.refused += r.refused;
        t.inside += r.inside;
        t.tests += r.tests;
        t.committed += r.committed;
        t.rel_ref += r.rel_ref;
        t.other_ref += r.other_ref;
        t.lc_ref += r.lc_ref;
        t.v3_ref += r.v3_ref;
        t.inside_min = std::min(t.inside_min, r.inside_min);
        t.rel_max = std::max(t.rel_max, r.rel_max);
    };
    const auto g_fmt = [](const GRound& r) {
        return fmt::format(
            "the take's tets committed {}, refused {} (Sides {}, Edge {}, Vertex {}, Held {}), of "
            "them with an inside "
            "vertex {} (lowest vertex value {:.4g} tol), tests on refused tets {}; releases "
            "refused {} (largest f(s) - "
            "delta {:.4g} tol); other statements' tets refused {} (WMTK_GROW_SHEET_LABEL {}, "
            "WMTK_GROW_SHEET_V3 {})",
            r.committed,
            r.refused,
            r.why[1],
            r.why[2],
            r.why[3],
            r.why[4],
            r.inside,
            r.inside == 0 ? 0. : r.inside_min,
            r.tests,
            r.rel_ref,
            r.rel_ref == 0 ? 0. : r.rel_max,
            r.other_ref,
            r.lc_ref,
            r.v3_ref);
    };
    if ((!root_search_v.empty() || nb != 1))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUT=sheet runs without "
            "WMTK_GROW_ROOT_SEARCH and WMTK_GROW_CLEAVE, one band");
    // WMTK_GROW_CUT=e12: the max of f on segment [A, B] (end values fa, fb) by branch and bound
    // on f's 1-Lipschitz bound: on [t0, t1] with end values f0, f1, f <= (f0 + f1 + t1 - t0) / 2.
    // The interval of largest bound is halved (f read exactly at its midpoint) until no interval
    // can hold a value above max(thr, best + eps); an interval shorter than eps is dropped.
    // best > thr is a witness (exact f at a point, its t returned); otherwise the max is at most
    // thr + eps. Capped at 20000 reads (counted).
    struct EMax
    {
        double best = 0., t = 0.;
        size_t evals = 0;
        bool capped = false;
    };
    const auto e12_edge_max = [&](const int k,
                                  const Vector3d& A,
                                  const Vector3d& B,
                                  const double fa,
                                  const double fb,
                                  const double thr,
                                  const double eps) {
        const double L = (B - A).norm();
        EMax r;
        r.best = std::max(fa, fb);
        r.t = fa >= fb ? 0. : L;
        struct Iv
        {
            double ub, t0, t1, f0, f1;
            bool operator<(const Iv& o) const { return ub < o.ub; }
        };
        std::priority_queue<Iv> q;
        q.push({(fa + fb + L) / 2., 0., L, fa, fb});
        while (!q.empty()) {
            const Iv iv = q.top();
            if (iv.ub <= std::max(thr, r.best + eps)) break;
            q.pop();
            if (iv.t1 - iv.t0 <= eps) continue;
            if (r.evals >= 20000) {
                r.capped = true;
                break;
            }
            const double tm = 0.5 * (iv.t0 + iv.t1);
            const double fm = dist_k(k, Vector3d(A + (tm / L) * (B - A)));
            ++r.evals;
            if (fm > r.best) r.best = fm, r.t = tm;
            q.push({(iv.f0 + fm + tm - iv.t0) / 2., iv.t0, tm, iv.f0, fm});
            q.push({(fm + iv.f1 + iv.t1 - tm) / 2., tm, iv.t1, fm, iv.f1});
        }
        return r;
    };
    // WMTK_GROW_CUT=e12: a root of f = lv on [A, B] with f(A) - lv = ga < 0 < gb = f(B) - lv, by
    // the Illinois method with a bisection step where its point leaves the bracket, until the
    // bracket stops shrinking in doubles (as h_search()'s refinement). The t from A.
    const auto e12_root = [&](const int k,
                              const Vector3d& A,
                              const Vector3d& B,
                              double ga,
                              double gb,
                              const double lv) {
        const double L = (B - A).norm();
        double t0 = 0., t1 = L;
        int side = 0;
        for (int it = 0; it < 400; ++it) {
            double t = (t0 * gb - t1 * ga) / (gb - ga);
            if (!(t > t0 && t < t1)) t = 0.5 * (t0 + t1);
            if (!(t > t0 && t < t1)) break;
            const double g = dist_k(k, Vector3d(A + (t / L) * (B - A))) - lv;
            if (g < 0.) {
                t0 = t, ga = g;
                if (side == -1) gb *= 0.5;
                side = -1;
            } else if (g > 0.) {
                t1 = t, gb = g;
                if (side == 1) ga *= 0.5;
                side = 1;
            } else
                return t;
        }
        return 0.5 * (t0 + t1);
    };
    const bool rs_r1 = root_search_v == "1" || root_search_v == "r1" || rs_h;
    const bool rs_r2 = root_search_v == "1" || root_search_v == "r2" || rs_h;
    // SCRATCH 12-19, log only: WMTK_GROW_DIAG_INSIDE=1 logs, at a take's last pass at a front
    // vertex s below delta - tol, why each tet at s not in O stays unclaimed.
    const bool root_search = rs_r1 || rs_r2;
    // The search along segment ab: a march from a, the step |g| where |g| > tol_k (f_k is
    // 1-Lipschitz, so no crossing of delta_k is passed), else tol_k; g = f_k - delta_k, the zone
    // |g| <= tol_k. A root: the first sample that enters the zone after the march has been outside
    // it (a outside it counts), when the march leaves the zone again before b, b included. So a's
    // own zone stretch is a's root and does not count, and a stretch that runs into b is b's own
    // and is not interior. With `full` the march runs to b and records whether a sample is past
    // delta_k + tol_k, and every pair of consecutive samples where it leaves or enters the zone
    // (the zone cut's brackets); else it stops at the first root.
    struct ZoneBracket
    {
        double tz, to; // the sample in the zone, the one outside
        int side; // +1 past (the crossing of delta + tol), -1 below (of delta - tol)
    };
    struct EdgeSearch
    {
        bool root = false, past = false, below = false;
        Rational fraction; // the first root from a, 0 < fraction < 1
        double len = 0;
        size_t steps = 0;
        std::vector<ZoneBracket> zb;
    };
    struct RootSearchStats
    {
        size_t r1_edges = 0, r1_steps = 0, r1_cuts = 0, r1_cuts_s_ls = 0, r1_cuts_x_ls = 0;
        size_t r1_zone_past = 0, r1_zone_dip = 0;
        size_t r2_edges = 0, r2_steps = 0, r2_past = 0, r2_past_in_O = 0, r2_refused = 0;
        size_t r2_root_splits = 0, r2_zone_past = 0, r2_zone_dip = 0, r2_short = 0;
        size_t r2_past_uncut = 0, r2_iter_max = 0;
        double search_s = 0;
    } rsx;
    const auto edge_search =
        [&](const int k, const Vector3d& a, const Vector3d& b, const bool full) -> EdgeSearch {
        const auto t0 = std::chrono::steady_clock::now();
        const double D = deltas[size_t(k)],
                     tk = tols0[size_t(k)] /* Task E1: placement precision unscaled */;
        EdgeSearch r;
        const Vector3d dir = b - a;
        r.len = dir.norm();
        if (r.len > 0.) {
            const Vector3d u = dir / r.len;
            double t = 0., t_in = -1., t_prev = 0.;
            int z_prev = 0; // the previous sample: 0 in the zone, +1 past, -1 below
            bool out = false;
            while (true) {
                const bool end = t >= r.len;
                const double g = dist_k(k, end ? b : Vector3d(a + t * u)) - D;
                ++r.steps;
                const double tt = end ? r.len : t;
                const int z = g > tk ? 1 : g < -tk ? -1 : 0;
                // Task E3: past / below at an interior sample at the volume tolerance; at the two ends
                // (vertices) at the config's. The zone z (placement) stays at the config's.
                const double tp = (t == 0. || end) ? tk : tols[size_t(k)];
                if (g > tp) r.past = true;
                if (g < -tp) r.below = true;
                if (full && r.steps > 1 && (z == 0) != (z_prev == 0)) {
                    if (z == 0)
                        r.zb.push_back({tt, t_prev, z_prev});
                    else
                        r.zb.push_back({t_prev, tt, z});
                }
                if (z == 0) {
                    if (out && t_in < 0.) t_in = tt;
                } else {
                    if (t_in >= 0. && !r.root) {
                        r.root = true;
                        r.fraction = Rational(t_in) / Rational(r.len);
                        if (!full) break;
                    }
                    t_in = -1.;
                    out = true;
                }
                if (end) break;
                z_prev = z;
                t_prev = tt;
                t += z == 0 ? tk : std::abs(g);
            }
        }
        rsx.search_s +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        return r;
    };
    // The zone cut's points along segment ab of length r.len, from a, ascending: each bracket of
    // r bisected until its length is at most tol_k, the point kept the one in the zone (so the
    // new vertex is in the zone, within tol_k of the crossing). A crossing whose point lies
    // within tol_k of an end (the march's step in the zone) is that end's own and does not
    // count: the piece between two cuts then holds no counted crossing, and is not cut again.
    const auto zone_points = [&](const int k, const Vector3d& a, const Vector3d& b, EdgeSearch& r) {
        const auto t0 = std::chrono::steady_clock::now();
        const double D = deltas[size_t(k)],
                     tk = tols0[size_t(k)] /* Task E1: placement precision unscaled */;
        const Vector3d u = (b - a) / r.len;
        std::vector<std::pair<double, int>> pts;
        for (const ZoneBracket& z : r.zb) {
            if (rs_nodip && z.side < 0) continue;
            double tz = z.tz, to = z.to;
            while (std::abs(to - tz) > tk) {
                const double tm = 0.5 * (tz + to);
                const double g = dist_k(k, Vector3d(a + tm * u)) - D;
                ++r.steps;
                ((z.side > 0 ? g <= tk : g >= -tk) ? tz : to) = tm;
            }
            if (tz > tk && tz < r.len - tk) pts.push_back({tz, z.side});
        }
        std::sort(pts.begin(), pts.end());
        rsx.search_s +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        return pts;
    };
    const auto log_root_search = [&](const std::string& when) {
        logger().info(
            "\t[grow] root search ({}, run totals): R1 edges searched {}, steps {}, root cuts {} "
            "(s on the level set {}, else x on it {}), zone cuts past {}, below {}; R2 edges "
            "searched {}, steps {}, past delta + tol {} (in O, not split {}), candidates refused "
            "{}, splits at a root {}, zone cuts past {}, below {}, leaving the zone with no root "
            "and shorter than l_k {}, past with every zone crossing at an end {}, most passes in "
            "a take {}; search time {:.3f} s",
            when,
            rsx.r1_edges,
            rsx.r1_steps,
            rsx.r1_cuts,
            rsx.r1_cuts_s_ls,
            rsx.r1_cuts_x_ls,
            rsx.r1_zone_past,
            rsx.r1_zone_dip,
            rsx.r2_edges,
            rsx.r2_steps,
            rsx.r2_past,
            rsx.r2_past_in_O,
            rsx.r2_refused,
            rsx.r2_root_splits,
            rsx.r2_zone_past,
            rsx.r2_zone_dip,
            rsx.r2_short,
            rsx.r2_past_uncut,
            rsx.r2_iter_max,
            rsx.search_s);
    };
    // WMTK_GROW_ROOT_SEARCH=h. Why: under the zone cut every new vertex sat on an edge of the zone
    // (delta +- tol), edges between such vertices left the zone by hair widths and were cut again
    // next to earlier cuts, the cut points piled up (3.5e-10 apart) and a child's rounding to
    // doubles inverted it (t100033_in, round 1). Under h a new vertex is exactly on delta or past
    // the zone, so the zone's half-width works as hysteresis: f is 1-Lipschitz, so from a vertex at
    // delta an edge needs tol of length to leave the zone, and every cut point is at least tol from
    // both ends of its edge. The march is edge_search()'s (step |g| outside the zone, tol inside).
    //  - A root: a zone stretch entered after the march was outside the zone (a outside counts)
    //    and left again before b (b included), holding a sign change of g: the bracket is the last
    //    sample outside the zone before the stretch and the first sample after it on the other
    //    side of delta. A stretch with no sign change (a touch) is no root; a's own stretch and a
    //    stretch that runs into b are no root (a vertex in the zone counts as on the level set).
    //  - The root is refined to g = 0 by the Illinois method, a bisection step whenever a step
    //    does not halve the bracket, until the bracket stops shrinking in doubles (no tolerance).
    //  - With `full`: whether a sample at least tol from both ends is past delta + tol, and the
    //    highest such sample (the crease split's point).
    struct HSearch
    {
        bool root = false, past = false;
        double t_root = 0, t_max = 0, g_max = -std::numeric_limits<double>::infinity(), len = 0;
        double t_past_lo = -1, t_past_hi = -1; // the first and the last past sample (with `full`)
        size_t steps = 0;
    };
    struct HStats
    {
        size_t r1_edges = 0, r1_steps = 0, r1_cuts = 0;
        size_t r2_edges = 0, r2_steps = 0, r2_root_cuts = 0, r2_crease = 0, r2_crease_short = 0;
        size_t r2_past = 0, r2_past_in_O = 0, r2_refused = 0, r2_pass_max = 0;
        size_t refine_iters = 0, refine_n = 0;
        double root_gap_min = std::numeric_limits<double>::infinity(); // min(t, L - t) / tol
        double crease_gap_min = std::numeric_limits<double>::infinity();
        double root_g_max = 0; // the largest |f - delta| / tol at a root cut's new vertex
        double new_edge_min = std::numeric_limits<double>::infinity(); // at a cut's new vertex
        std::vector<double> nn; // per new vertex, its nearest neighbour at its making
        double search_s = 0;
    } hsx;
    // EXPERIMENTAL env WMTK_GROW_SEARCH_CERT=1 (12-19 night): h_search()'s march skipped on an
    // edge certified in the zone (h_search()). Per site (0 R1, 1 R2): edges certified or not,
    // skipped, and the search time (kept with the switch off too).
    // =2 (12-19 night): the upper test from the feet c_a, c_b of a and b instead (h_search()).
    struct CertStats
    {
        std::array<size_t, 2> edges{}, skipped{};
        std::array<double, 2> time_s{};
    } certx;
    // SCRATCH 12-19 night, measurement only: with WMTK_GROW_ROOT_SEARCH unset, the take's
    // searches (0 R1's sphere trace on (s, x); 1 S3's third-edge traces, the off path's
    // counterpart of R2's search), for the per-round time line.
    std::array<double, 2> off_search_s{};
    // The shortest edge at a cut's new vertex, at its making: every edge a split makes ends there.
    const auto h_note = [&](const size_t m) {
        double d = std::numeric_limits<double>::infinity();
        for (const size_t y : link(m)) d = std::min(d, (P(m) - P(y)).norm());
        hsx.new_edge_min = std::min(hsx.new_edge_min, d);
        hsx.nn.push_back(d);
    };
    // c3: the vertices of the tets at edge (a, b), and whether point x is within tol of one.
    const auto star_e_verts = [&](const size_t a, const size_t b) {
        std::vector<size_t> r;
        for (const size_t t : tids_at_edge(a, b)) {
            for (const size_t u : oriented_tet_vids(t)) r.push_back(u);
        }
        std::sort(r.begin(), r.end());
        r.erase(std::unique(r.begin(), r.end()), r.end());
        return r;
    };
    const auto c3_near = [&](const Vector3d& x, const std::vector<size_t>& vs, const double tk) {
        for (const size_t u : vs) {
            if ((P(u) - x).norm() <= tk) return true;
        }
        return false;
    };
    o2_star = [&](const char* what, const size_t a, const size_t b, const int kind) {
        const auto vb = [&](const size_t v) {
            const auto it = o2_vborn.find(v);
            return it == o2_vborn.end()
                       ? std::string("before the trace")
                       : fmt::format("row {} kind {}", it->second.first, it->second.second);
        };
        const auto vtxt = [&](const size_t v) {
            const double g = (f_band(0, v) - deltas[0]) / tols[0];
            const char* c =
                g * tols[0] < -vtols[0] ? "inside" : (g * tols[0] > vtols[0] ? "outside" : "on");
            return fmt::format(
                "v{} ({:.17g} {:.17g} {:.17g}) f-delta {:.4g} tol {} rounded {} born {}",
                v,
                P(v)[0],
                P(v)[1],
                P(v)[2],
                g,
                c,
                m_vertex_attribute[v].m_is_rounded ? 1 : 0,
                vb(v));
        };
        std::string st;
        for (const size_t tid : tids_at_edge(a, b)) {
            const T4 q = oriented_tet_vids(tid);
            double v6f = 0., v6x = 0.;
            const bool pf = o2_v6({{q[0], q[1], q[2], q[3]}}, v6f, v6x);
            const auto it = o2_tborn.find(sorted_tet(tid));
            const std::string tb = it == o2_tborn.end()
                                       ? std::string("before the trace")
                                       : fmt::format(
                                             "row {} kind {} positive in doubles then {}",
                                             std::get<0>(it->second),
                                             std::get<1>(it->second),
                                             std::get<2>(it->second));
            st += fmt::format(
                " [tet {} ({} {} {} {}) label {} 6V exact {:.6g} double {:.6g} positive in doubles "
                "{} born {}]",
                tid,
                q[0],
                q[1],
                q[2],
                q[3],
                m_tet_attribute[tid].label,
                v6x,
                v6f,
                pf ? 1 : 0,
                tb);
        }
        std::set<size_t> vs;
        for (const size_t tid : tids_at_edge(a, b))
            for (const size_t v : oriented_tet_vids(tid)) vs.insert(v);
        std::string vt;
        for (const size_t v : vs) vt += " {" + vtxt(v) + "}";
        logger().info(
            "\t[grow] O2 star at row {} ({}, kind {}): edge ({}, {});{} corners:{}",
            o2_row + 1,
            what,
            kind,
            a,
            b,
            st,
            vt);
    };
    // c4s / c7s: the live vertices in a uniform grid of cell size h = the largest tol, so a ball
    // of radius tol around x meets only the 27 cells around x's. Built at a round's first query
    // (R3 moves and removes vertices), then brought up to date before every query with the
    // vertices made since (a split's vertex takes the next slot; growth removes none).
    struct SGKeyHash
    {
        size_t operator()(const std::array<int64_t, 3>& c) const
        {
            return size_t(c[0] * 73856093) ^ size_t(c[1] * 19349663) ^ size_t(c[2] * 83492791);
        }
    };
    // EXPERIMENTAL env WMTK_GROW_SPACING_LK=1 (12-19 morning, scratch): the spacing rule's radius
    // l_k (the length below which growth need not resolve, (C)'s exemption) instead of tol, at
    // every
    // site (root cuts, crease p and q, the face hold's cut). Why: t100033 at delta / 2, growth's
    // crease vertices 0.86 - 1.05 l_k from front vertices, made again every round (a cycle with
    // R3b).
    const double sg_h = std::max(*std::max_element(tols.begin(), tols.end()), 0.);
    std::unordered_map<std::array<int64_t, 3>, std::vector<size_t>, SGKeyHash> sg;
    size_t sg_n = 0; // vertex slots in the grid
    bool sg_valid = false;
    const auto sg_cell = [&](const Vector3d& x) {
        return std::array<int64_t, 3>{
            {int64_t(std::floor(x[0] / sg_h)),
             int64_t(std::floor(x[1] / sg_h)),
             int64_t(std::floor(x[2] / sg_h))}};
    };
    const auto sg_sync = [&]() {
        if (!sg_valid) {
            sg.clear();
            for (const Tuple& t : get_vertices()) {
                const size_t u = t.vid(*this);
                sg[sg_cell(P(u))].push_back(u);
            }
            sg_n = vert_capacity();
            sg_valid = true;
        }
        for (; sg_n < vert_capacity(); ++sg_n) sg[sg_cell(P(sg_n))].push_back(sg_n);
    };
    // checks, refusals, and refusals with no vertex within tol among the cells around the edge;
    // by site: 0 R1's root cut, 1 R2's root cut (pass), 2 crease p, 3 crease q, 4 R2's root cut
    // (at the split)
    struct SGStats
    {
        std::array<size_t, 5> checks{}, refused{}, outside{};
    } sgx;
    // c3's rule at a new point x: the vertices of vs (the cells around the edge) within tol, or
    // with c4s / c7s every live vertex within tol.
    // SCRATCH 12-19 night, measurement only (single ablations of c4s on input1_in's round 1),
    // each env =1: ABL_NOBRENT a root cut at the root stretch's first sample in the zone (as
    // #1253's sphere trace), not refined to delta; ABL_NARROW_R2 R2's root cuts only on edges of
    // the candidates (the vertex test), not of every star cell; ABL_NOCREASE no crease attempt
    // (c2 or h's step), the candidates refused; ABL_NOSPACING c3's rule off at every site.
    // The value 3 (ablation, SCRATCH 12-19): the crease face splits alone; every other rule as
    // without the flag (c3's spacing rule refuses root cuts and the face hold's argmax split, and
    // the floor holds). Why: =2 stopped too (round 1, batch 4443): R1 and R2 root cuts made new
    // vertices within 1e-12 of live ones, a chain between two roots of one chord of the level
    // set, until a tet was negative in doubles.
    const auto spacing_near_rule =
        [&](const Vector3d& x, const std::vector<size_t>& vs, const double tk0, const int site) {
            const double tk = tk0;
            const bool star = c3_near(x, vs, tk);
            if (!rs_sgrid) return star;
            sg_sync();
            ++sgx.checks[size_t(site)];
            bool within_tk = false; // not `near`: <windows.h> defines it empty
            const std::array<int64_t, 3> c = sg_cell(x);
            for (int64_t i = -1; i <= 1 && !within_tk; ++i) {
                for (int64_t j = -1; j <= 1 && !within_tk; ++j) {
                    for (int64_t m = -1; m <= 1 && !within_tk; ++m) {
                        const auto it = sg.find({{c[0] + i, c[1] + j, c[2] + m}});
                        if (it == sg.end()) continue;
                        for (const size_t u : it->second) {
                            if ((P(u) - x).norm() <= tk) {
                                within_tk = true;
                                break;
                            }
                        }
                    }
                }
            }
            if (within_tk) {
                ++sgx.refused[size_t(site)];
                sgx.outside[size_t(site)] += !star;
            }
            return within_tk || star;
        };
    const auto spacing_near =
        [&](const Vector3d& x, const std::vector<size_t>& vs, const double tk0, const int site) {
            // not `near`: <windows.h> defines it empty
            const bool within_tk = spacing_near_rule(x, vs, tk0, site);
            return within_tk;
        };
    // c4v / c7v: a split simulated before it is made. A corner: a vertex's double and exact
    // positions and whether it is rounded. A parent: a tet at the split edge, its corners in
    // oriented order, and the places of the edge's two ends in it.
    struct SCorner
    {
        Vector3d f;
        Vector3r r;
        bool rounded = true;
    };
    struct SParent
    {
        std::array<SCorner, 4> c;
        int ia = -1, ib = -1;
    };
    struct SSplit
    {
        SCorner m; // the new vertex as the split places it
        bool ok = false; // every child positive in double orientation there
    };
    const auto s_corner = [&](const size_t v) {
        const auto& va = m_vertex_attribute[v];
        return SCorner{va.m_posf, va.pos(), va.m_is_rounded};
    };
    // positive in double orientation (is_inverted_f()'s test: orient3d NEGATIVE is positive)
    const auto pos_f = [](const std::array<const SCorner*, 4>& c) {
        return wmtk::utils::predicates::orient3d(c[0]->f, c[1]->f, c[2]->f, c[3]->f) ==
               wmtk::utils::predicates::Orientation::NEGATIVE;
    };
    // is_inverted()'s test: on the doubles if every corner is rounded, else exact
    const auto inv_x = [&](const std::array<const SCorner*, 4>& c) {
        if (c[0]->rounded && c[1]->rounded && c[2]->rounded && c[3]->rounded) return !pos_f(c);
        const Vector3r n = (c[1]->r - c[0]->r).cross(c[2]->r - c[0]->r);
        return !(n.dot(c[3]->r - c[0]->r) > 0);
    };
    // The split of edge (A, B) at fraction fr from A over parents ps: the T-split's double point
    // (marching_split_edge_before()), kept if no child is inverted by is_inverted()'s test there,
    // else the exact point, un-rounded, its double its rounding (place_split_vertex()); then
    // whether every child is positive in double orientation at the kept double.
    const auto sim_split = [&](const SCorner& A,
                               const SCorner& B,
                               const Rational& fr,
                               const std::vector<SParent>& ps) {
        const auto any = [&](const SCorner& m, const bool inverted_test) {
            for (const SParent& p : ps) {
                for (int side = 0; side < 2; ++side) {
                    std::array<const SCorner*, 4> c{{&p.c[0], &p.c[1], &p.c[2], &p.c[3]}};
                    c[size_t(side == 0 ? p.ia : p.ib)] = &m;
                    if (inverted_test ? inv_x(c) : !pos_f(c)) return true;
                }
            }
            return false;
        };
        SSplit s;
        const Vector3d pn = A.f + fr.to_double() * (B.f - A.f);
        s.m = SCorner{pn, wmtk::to_rational(pn), true};
        if (any(s.m, true)) {
            Vector3r ex;
            for (int i = 0; i < 3; ++i) ex[i] = A.r[i] + (B.r[i] - A.r[i]) * fr;
            s.m = SCorner{wmtk::to_double(ex), ex, false};
        }
        s.ok = !any(s.m, false);
        return s;
    };
    const auto parents_at = [&](const size_t a, const size_t b) {
        std::vector<SParent> ps;
        for (const size_t t : tids_at_edge(a, b)) {
            const T4 vs = oriented_tet_vids(t);
            SParent p;
            for (int i = 0; i < 4; ++i) {
                p.c[size_t(i)] = s_corner(vs[size_t(i)]);
                if (vs[size_t(i)] == a) p.ia = i;
                if (vs[size_t(i)] == b) p.ib = i;
            }
            ps.push_back(p);
        }
        return ps;
    };
    // The split of edge (from, to) at fraction fr from `from`, as split_from() and split_mid()
    // make it.
    const auto valid_cut = [&](const size_t from, const size_t to, const Rational& fr) {
        return sim_split(s_corner(from), s_corner(to), fr, parents_at(from, to));
    };
    // Per cut site (0 R1's root cut, 1 R2's root cut, 2 crease p, 3 crease q, 4 h's step's p,
    // 5 its q): checks, refusals, and made cuts whose new vertex's double position or rounding
    // differs from the simulation's (must be 0).
    struct VStats
    {
        std::array<size_t, 6> checks{}, refused{}, mismatch{};
    } vsx;
    const auto v_note = [&](const int site, const size_t m, const SCorner& sim) {
        const auto& va = m_vertex_attribute[m];
        if (!(va.m_posf == sim.f) || va.m_is_rounded != sim.rounded) ++vsx.mismatch[size_t(site)];
    };
    // c4w / c7w (12-19 night, EXPERIMENTAL): where growth would cut edge (a, b) at root p, three
    // options: cut at p (today), move a to p, move b to p. p: the exact root rounded to doubles;
    // it must lie in the zone. A vertex may move only if free (order 0, i.e. off the input
    // surface and every tracked curve and point; off the bbox; not in I, label 1; f > 0) and not
    // already in the zone (it sits on the level set; moving it would undo a capture). A move is
    // valid only if every tet of the vertex's star stays positive in exact and in double
    // orientation, and c3's spacing holds at p (no other live vertex within tol). Choice, no
    // knob: among the valid options the lowest worst AMIPS over St(a) U St(b) after it, the rest
    // unchanged; a tie keeps the cut. After a move the edge is resolved without a new vertex.
    // Why: Isosurface Stuffing (Labelle and Shewchuk 2007, section 3.2) proves that cutting a
    // mesh at level-set points near its vertices makes arbitrarily bad tets and that warping the
    // vertices fixes it; c4s on input1_in left 13094 tets above AMIPS 100 after round 1's growth
    // (switch off 344). Per site (0 R1's root cut, 1 R2's root cut, 2 the crease vertex): edges
    // tried, moves made, cuts made; why a vertex could not move; moves undone because they broke
    // (C) at the take.
    struct WStats
    {
        std::array<size_t, 3> tried{}, warps{}, cuts{};
        size_t not_free = 0, in_zone = 0, off_zone = 0, spacing = 0, inverted = 0, c_undone = 0;
        void add(const WStats& o)
        {
            for (size_t i = 0; i < 3; ++i) {
                tried[i] += o.tried[i];
                warps[i] += o.warps[i];
                cuts[i] += o.cuts[i];
            }
            not_free += o.not_free;
            in_zone += o.in_zone;
            off_zone += o.off_zone;
            spacing += o.spacing;
            inverted += o.inverted;
            c_undone += o.c_undone;
        }
    } wsx, wsx_run;
    using WSaved = std::decay_t<decltype(m_vertex_attribute[0])>;
    const auto amips_d = [](const std::array<Vector3d, 4>& q) {
        std::array<double, 12> T;
        for (size_t i = 0; i < 4; ++i)
            for (size_t j = 0; j < 3; ++j) T[i * 3 + j] = q[i][int(j)];
        const double e = wmtk::AMIPS_energy_stable_p3<wmtk::Rational>(T);
        if (std::isinf(e) || std::isnan(e) || e < 27 - 1e-3)
            return std::numeric_limits<double>::infinity();
        return std::cbrt(e);
    };
    const auto w_free = [&](const int k, const size_t v) {
        return substructure_order_of_vertex(v) == 0 &&
               m_vertex_attribute[v].on_bbox_faces.empty() && m_vertex_extra[v].label != 1 &&
               f_band(k, v) > 0.;
    };
    // the grid of c4s / c7s's spacing rule follows a moved vertex
    const auto sg_move = [&](const size_t v, const Vector3d& from, const Vector3d& to) {
        if (!sg_valid || v >= sg_n) return;
        auto& c = sg[sg_cell(from)];
        const auto it = std::find(c.begin(), c.end(), v);
        if (it != c.end()) c.erase(it);
        sg[sg_cell(to)].push_back(v);
    };
    const auto w_spacing_ok = [&](const size_t v, const Vector3d& p, const double tk0) {
        const double tk = tk0;
        sg_sync();
        const std::array<int64_t, 3> c = sg_cell(p);
        for (int64_t i = -1; i <= 1; ++i)
            for (int64_t j = -1; j <= 1; ++j)
                for (int64_t m = -1; m <= 1; ++m) {
                    const auto it = sg.find({{c[0] + i, c[1] + j, c[2] + m}});
                    if (it == sg.end()) continue;
                    for (const size_t u : it->second)
                        if (u != v && (P(u) - p).norm() <= tk) return false;
                }
        return true;
    };
    const auto w_place = [&](const size_t v, const Vector3d& p) {
        auto& va = m_vertex_attribute[v];
        va.m_posf = p;
        va.m_is_rounded = true;
        va.set_pos_to_posf();
    };
    const auto w_move = [&](const size_t v, const Vector3d& p) {
        const WSaved saved = m_vertex_attribute[v];
        const Vector3d from = P(v);
        w_place(v, p);
        sg_move(v, from, p);
        return saved;
    };
    const auto w_undo = [&](const size_t v, const WSaved& saved) {
        const Vector3d from = P(v);
        m_vertex_attribute[v] = saved;
        sg_move(v, from, P(v));
    };
    // Whether v can move to p (free, outside the zone, p in the zone, spacing, every tet of St(v)
    // positive in exact and double orientation); if so, the worst AMIPS over the tets U after it.
    const auto w_move_worst = [&](const int k,
                                  const size_t v,
                                  const Vector3d& p,
                                  const std::vector<size_t>& U,
                                  double& worst) {
        const double dk = deltas[size_t(k)],
                     tk = tols0[size_t(k)] /* Task E1: placement precision unscaled */;
        if (!w_free(k, v)) {
            ++wsx.not_free;
            return false;
        }
        if (std::abs(f_band(k, v) - dk) <= tk) {
            ++wsx.in_zone;
            return false;
        }
        if (!(std::abs(dist_k(k, p) - dk) <= tk)) {
            ++wsx.off_zone;
            return false;
        }
        if (!w_spacing_ok(v, p, tk)) {
            ++wsx.spacing;
            return false;
        }
        const WSaved saved = m_vertex_attribute[v];
        w_place(v, p);
        wmtk::utils::predicates::exactinit();
        bool ok = true;
        worst = 0.;
        for (const size_t tid : U) {
            const T4 vs = oriented_tet_vids(tid);
            if (std::find(vs.begin(), vs.end(), v) != vs.end() &&
                (is_inverted(vs) ||
                 wmtk::utils::predicates::orient3d(P(vs[0]), P(vs[1]), P(vs[2]), P(vs[3])) !=
                     wmtk::utils::predicates::Orientation::NEGATIVE)) {
                ok = false;
                break;
            }
            worst = std::max(worst, amips_d({{P(vs[0]), P(vs[1]), P(vs[2]), P(vs[3])}}));
        }
        m_vertex_attribute[v] = saved;
        if (!ok) ++wsx.inverted;
        return ok;
    };
    // The valid options for cutting (a, b) at a + fr (b - a), by worst AMIPS over St(a) U St(b)
    // after each (the cut first on a tie): -1 the cut, 0 move a, 1 move b; p the target.
    const auto w_options = [&](const int k,
                               const size_t a,
                               const size_t b,
                               const Rational& fr,
                               Vector3d& p,
                               const int site) {
        ++wsx.tried[size_t(site)];
        const Vector3r pa = m_vertex_attribute[a].pos(), pb = m_vertex_attribute[b].pos();
        const Vector3r pr = pa + (pb - pa) * fr;
        p = Vector3d(pr[0].to_double(), pr[1].to_double(), pr[2].to_double());
        const Vector3d pm = P(a) + fr.to_double() * (P(b) - P(a)); // the split's double point
        std::vector<size_t> U = tids_at(a);
        for (const size_t t : tids_at(b)) U.push_back(t);
        std::sort(U.begin(), U.end());
        U.erase(std::unique(U.begin(), U.end()), U.end());
        double w_cut = 0.;
        for (const size_t tid : U) {
            const T4 vs = oriented_tet_vids(tid);
            std::array<Vector3d, 4> q{{P(vs[0]), P(vs[1]), P(vs[2]), P(vs[3])}};
            int ia = -1, ib = -1;
            for (int i = 0; i < 4; ++i) {
                if (vs[size_t(i)] == a) ia = i;
                if (vs[size_t(i)] == b) ib = i;
            }
            if (ia >= 0 && ib >= 0) {
                std::array<Vector3d, 4> q1 = q, q2 = q;
                q1[size_t(ib)] = pm;
                q2[size_t(ia)] = pm;
                w_cut = std::max({w_cut, amips_d(q1), amips_d(q2)});
            } else
                w_cut = std::max(w_cut, amips_d(q));
        }
        std::vector<std::pair<double, int>> out{{w_cut, -1}};
        for (int who = 0; who < 2; ++who) {
            double w = 0.;
            if (w_move_worst(k, who == 0 ? a : b, p, U, w)) out.push_back({w, who});
        }
        std::stable_sort(out.begin(), out.end(), [](const auto& x, const auto& y) {
            return x.first < y.first;
        });
        return out;
    };
    // EXPERIMENTAL env WMTK_GROW_SEARCH_CACHE=1 (12-19 night): h_search()'s result at R1's and
    // R2's sites kept for the round's growth, keyed on k, `full` and the two end positions bit
    // for bit, in the order given (the march starts at a, so it is not symmetric; R2 always asks
    // from the lower id, R1 from s). Exact: growth moves no vertex, and the search reads only a,
    // b, k's delta and tol, and f_k. Cleared at each round's start (R3 moves vertices). Per site
    // (0 R1, 1 R2): lookups and hits (counted with the switch on only).
    struct SCKeyHash
    {
        size_t operator()(const std::array<uint64_t, 7>& c) const
        {
            uint64_t h = 0;
            for (uint64_t x : c) {
                x += h + 0x9e3779b97f4a7c15ull;
                x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
                x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
                h = x ^ (x >> 31);
            }
            return size_t(h);
        }
    };
    // site: 0 R1's search, 1 R2's, 2 a measurement (never skipped by the certificate).
    const auto h_search_raw = [&](const int k,
                                  const Vector3d& a,
                                  const Vector3d& b,
                                  const bool full,
                                  const int site) -> HSearch {
        const auto t0 = std::chrono::steady_clock::now();
        const auto clock_site = [&] {
            if (site < 2)
                certx.time_s[size_t(site)] +=
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        };
        const double D = deltas[size_t(k)],
                     tk = tols0[size_t(k)]; // Task E1: the search's precision unscaled (R1 and R2)
        // Task E3: the past test at the edge's interior samples, and the upper certificate that no
        // sample is past, at the volume tolerance tv (the zone, the march step and the end margin
        // stay at tk).
        const double tv = tols[size_t(k)];
        HSearch r;
        const Vector3d dir = b - a;
        r.len = dir.norm();
        if (!(r.len > 0.)) return r;
        const Vector3d u = dir / r.len;
        // WMTK_GROW_SEARCH_CERT: the march is skipped when every point of ab is certified in the
        // zone, where it would find no root and no past sample (the outcome callers read; g_max,
        // t_max and the past samples are read only when past). Upper: f is 1-Lipschitz, so f <=
        // (f(a) + f(b) + L) / 2 on ab. Lower: f^2 - |x|^2 is concave (a min of affine functions),
        // so f^2(t) >= (1 - t) f(a)^2 + t f(b)^2 - t (1 - t) L^2, a convex quadratic in t whose
        // minimum over [0, 1] is in closed form. Both tested with a margin m of 64 eps times the
        // coordinates' and lengths' scale, above the rounding of the distances and the samples.
        const auto g_at = [&](const double t) {
            ++r.steps;
            // with the certificate, f(a) and f(b) as read for it (the same evaluation)
            return dist_k(k, t >= r.len ? b : Vector3d(a + t * u)) - D;
        };
        // The march: t_o / g_o the last sample outside the zone (t_o < 0 while in a's own
        // stretch); in a stretch entered after it, t_x / g_x the first sample on the other side
        // of delta (t_x < 0 if none yet).
        double t = 0., t_o = -1., g_o = 0., t_x = -1., g_x = 0., lo = 0., hi = 0., glo = 0.,
               ghi = 0.;
        // ABL_NOBRENT: the current stretch's first sample in the zone, and the root stretch's
        double t_in = -1.;
        bool in_stretch = false;
        while (true) {
            const bool end = t >= r.len;
            const double tt = end ? r.len : t;
            const double g = g_at(tt);
            if (tt >= tk && tt <= r.len - tk) {
                if (g > tv) { // Task E3
                    if (!r.past) r.t_past_lo = tt;
                    r.past = true;
                    r.t_past_hi = tt;
                }
                if (g > r.g_max) {
                    r.g_max = g;
                    r.t_max = tt;
                }
            }
            const bool in = std::abs(g) <= tk;
            if (!in) {
                // Leaving a stretch entered from outside. A step from outside never passes delta,
                // so two outside samples in a row lie on one side of it.
                if (!r.root && t_o >= 0. && (t_x >= 0. || (g > 0.) != (g_o > 0.))) {
                    // A sign change between the last sample outside and t_x, or this sample.
                    r.root = true;
                    lo = t_o;
                    glo = g_o;
                    if (t_x >= 0.) {
                        hi = t_x;
                        ghi = g_x;
                    } else {
                        hi = tt;
                        ghi = g;
                    }
                    if (!full) break;
                }
                t_o = tt;
                g_o = g;
                t_x = -1.;
                t_in = -1.;
                in_stretch = false;
            } else {
                if (t_o >= 0.) in_stretch = true;
                if (in_stretch && t_in < 0.) t_in = tt;
                if (in_stretch && t_x < 0. && (g > 0.) != (g_o > 0.)) {
                    t_x = tt;
                    g_x = g;
                }
            }
            if (end) break;
            t += in ? tk : std::abs(g);
        }
        if (r.root) {
            // Illinois on [lo, hi], glo and ghi of opposite signs; flo / fhi the true values.
            double flo = glo, fhi = ghi;
            int last = 0; // +1 the last step replaced hi, -1 lo
            bool bisect = false;
            size_t it = 0;
            while (true) {
                double tm = (lo * ghi - hi * glo) / (ghi - glo);
                if (bisect || !(tm > lo && tm < hi)) tm = 0.5 * (lo + hi);
                if (!(tm > lo && tm < hi)) break; // the bracket no longer shrinks in doubles
                const double w0 = hi - lo;
                const double gm = g_at(tm);
                ++it;
                if (gm == 0.) {
                    lo = hi = tm;
                    flo = fhi = 0.;
                    break;
                }
                if ((gm > 0.) == (flo > 0.)) {
                    lo = tm;
                    glo = flo = gm;
                    if (last == -1) ghi *= 0.5;
                    last = -1;
                } else {
                    hi = tm;
                    ghi = fhi = gm;
                    if (last == 1) glo *= 0.5;
                    last = 1;
                }
                bisect = hi - lo > 0.5 * w0;
            }
            r.t_root = std::abs(flo) <= std::abs(fhi) ? lo : hi;
            hsx.refine_iters += it;
            ++hsx.refine_n;
        }
        hsx.search_s +=
            std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        clock_site();
        return r;
    };
    const auto h_search = [&](const int k,
                              const Vector3d& a,
                              const Vector3d& b,
                              const bool full,
                              const int site = 2) -> HSearch {
        return h_search_raw(k, a, b, full, site);
        // the lookup's and the store's time, added to the search time as the march's is
    };
    const auto log_h = [&](const std::string& when) {
        std::vector<double> nn = hsx.nn;
        std::sort(nn.begin(), nn.end());
        logger().info(
            "\t[grow] root search h ({}): nearest neighbour of a new vertex at its making, over "
            "{} new vertices: min {:.4g} tol, 1st percentile {:.4g} tol, median {:.4g} tol",
            when,
            nn.size(),
            nn.empty() ? 0. : nn[0] / tols[0],
            nn.empty() ? 0. : nn[nn.size() / 100] / tols[0],
            nn.empty() ? 0. : nn[nn.size() / 2] / tols[0]);
        logger().info(
            "\t[grow] root search h ({}, run totals): R1 edges searched {}, steps {}, root cuts "
            "{}; R2 edges searched {}, steps {}, root cuts {}, crease splits {} (past with no root "
            "shorter than l_k, not cut {}), edges past delta + tol {} (in O {}), candidates "
            "refused {}, most passes in a take {}; root refinement {} iterations over {} roots; "
            "cut points' least distance to an end of their edge: root cuts {:.4g} tol, crease "
            "splits {:.4g} tol; root cuts' new vertices: largest |f - delta| {:.3g} tol; shortest "
            "edge at a cut's new vertex, at its making, {:.4g} l_k ({:.4g} tol); search time "
            "{:.3f} s",
            when,
            hsx.r1_edges,
            hsx.r1_steps,
            hsx.r1_cuts,
            hsx.r2_edges,
            hsx.r2_steps,
            hsx.r2_root_cuts,
            hsx.r2_crease,
            hsx.r2_crease_short,
            hsx.r2_past,
            hsx.r2_past_in_O,
            hsx.r2_refused,
            hsx.r2_pass_max,
            hsx.refine_iters,
            hsx.refine_n,
            hsx.root_gap_min / tols[0],
            hsx.crease_gap_min / tols[0],
            hsx.root_g_max,
            hsx.new_edge_min / l_term,
            hsx.new_edge_min / tols[0],
            hsx.search_s);
    };
    // WMTK_GROW_ROOT_SEARCH=c, the crease vertex (h's crease split replaced). Near a crease of
    // the level set, {f <= delta} is the union of two pieces, the offsets of two parts of the
    // input; a point q on the crease line is in both, so a chord from q to a vertex on either
    // sheet stays in that sheet's piece. h's root cut on (v, p) lands on one sheet, and the chord
    // to the other sheet crosses the crease again (t100033_in, s 6600: > 900 passes). The
    // feature vertex on the intersection of the two surfaces, as Extended Marching Cubes (Kobbelt
    // et al. 2001) and Dual Contouring (Ju et al. 2002), with the exact distance.
    // c6: the edges a candidate was let in past, (i) in O, (ii) spacing-refused crease attempt;
    // the largest bulge (f - delta at the highest sample, in tol) of each.
    std::array<std::map<std::array<size_t, 2>, double>, 2> c6_ign;
    size_t c6_let_in = 0; // candidates kept only by (i) or (ii)
    // c7: the decisions (claimed, refused) by the set of reasons the tet's past edges had no cut
    // (bit 0 in O, 1 root cut refused by c3's rule, 2 shorter than l_k, 3 crease refused by c3's
    // rule at p or q, 4 crease corner not below the zone, 5 other); per side the extremes of
    // c(t) / (vol(t) tol), the claimed ones' largest bulge (f - delta at the highest sample, in
    // tol), the decisions with rule-(a) volume (ExactBandIntegral: an upper bound) and of them
    // refused, the faces and edges still refused, and the value() calls' count and time.
    if (rs_c7 && nb != 1)
        log_and_throw_error(
            "WMTK_GROW_ROOT_SEARCH=c7: one offset only (the band integral of several pieces' min "
            "distance has no per-tet entry point)");
    struct C7Stats
    {
        std::map<int, std::array<size_t, 2>> by_mask;
        double c_min[2] = {
            std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity()};
        double c_max[2] = {
            -std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity()};
        double bulge_claimed = 0.;
        size_t rule_a = 0, rule_a_refused = 0, low_dim_refused = 0, calls = 0;
        double time_s = 0.;
        std::set<std::array<size_t, 4>> distinct[2];
        std::set<size_t> claim_v; // SCRATCH diag: vertices of the tets c7 kept
    } c7x;
    if (rs_e && nb != 1) log_and_throw_error("WMTK_GROW_ROOT_SEARCH=e: one offset only (as c7)");
    // e: the gate's decisions (candidate tets with a corner in the zone), per round: decided,
    // claimed, refused, the distinct refused tets, and the range of c(t) / (vol(t) tol).
    struct EStats
    {
        size_t decided = 0, claimed = 0, refused = 0;
        std::set<std::array<size_t, 4>> refused_t;
        double c_min = std::numeric_limits<double>::infinity(),
               c_max = -std::numeric_limits<double>::infinity();
    } egx, egx_run;
    // c4 and later, log only: at each take's pass that cut nothing, the candidate tets with a past
    // edge (no cut possible), by the set of reasons (as c7x's), and the distinct ones.
    struct NoCutStats
    {
        std::map<int, size_t> by_mask;
        std::set<std::array<size_t, 4>> distinct;
    } nocut;
    // SCRATCH 12-19, log only: WMTK_GROW_DIAG_C7=1 logs c7's kept tets, and the crease vertices
    // and root cuts of a take's passes N to N + 15 (N = WMTK_GROW_DIAG_C7_PASS, default 60).
    struct CStats
    {
        size_t crease = 0, no_v = 0, same = 0, one_sample = 0, not_past = 0, no_edge = 0,
               short_ve = 0, cross_fail = 0;
        size_t c2_singular = 0, c2_outside = 0, c2_near_end = 0; // c2's no-cut reasons
        size_t chain_max = 0, chain_logged = 0; // the longest chain (a q at an end of e: a link)
        size_t c3_ref_r1 = 0, c3_ref_r2 = 0, c3_ref_p = 0, c3_ref_q = 0; // c3's refusals
        size_t ct_c2 = 0, ct_fb = 0; // c4t / c7t: cuts by a corner other than the deepest
        // c4: h's step tried, its crease vertices made, refused by c3's rule at p, at q
        size_t c4_fb = 0, c4_made = 0, c4_ref_p = 0, c4_ref_q = 0;
        size_t bisect_steps = 0, foot_queries = 0;
        double jump_min = std::numeric_limits<double>::infinity(), jump_max = 0; // / delta
        double fq_max = 0; // |f(q) - delta| / tol at a crease vertex
        double foot_err = 0; // the largest | |x - foot| - f(x) | / tol over the foot queries
        double time_s = 0;
        size_t logged = 0;
    } csx;
    // The nearest input point (the envelope's, of the band's pieces).
    const auto c_foot = [&](const int k, const Vector3d& x) {
        Vector3d best = x;
        double bd = std::numeric_limits<double>::infinity();
        if (nb == 1) {
            bd = envelope_for(-1)->nearest_point(x, best);
        } else {
            for (const int r : pieces[size_t(k)]) {
                Vector3d f;
                const double d2 = envelope_for(r)->nearest_point(x, f);
                if (d2 < bd) bd = d2, best = f;
            }
        }
        ++csx.foot_queries;
        csx.foot_err =
            std::max(csx.foot_err, std::abs(std::sqrt(bd) - dist_k(k, x)) / tols[size_t(k)]);
        return best;
    };
    // The scan: tets with exact 6V / longest^3 < 1e-12 (flat), of them not positive in double
    // orientation, and with an un-rounded corner.
    // SCRATCH 12-19 morning, measurement only (env WMTK_GROW_OVERSTEPS=1): the band overshoot
    // (as the final mesh's, below: every edge of a label-2 tet marched by h_search()) after each
    // step; the past edges by their ends' (f - delta) / tol: both in the zone, one, none.
    const auto over_scan = [&](const std::string& tag) { return; };
    // SCRATCH 12-19 morning, log only (env WMTK_GROW_VCAP=1): the vertex slots after each step, to
    // name the step that made a vertex by its id.
    // SCRATCH 12-20 evening (Task F1), log only (env WMTK_GROW_FOLD_PHASE=1): at every
    // flat_scan() site (the round start, after growth, after each R3 step) and at the round's
    // end, the fold edges of count_folds(), diffed with the previous scan. For each fold edge new
    // since the previous scan: the vertices of its two faces, each marked NEW (a slot past the
    // previous scan's vertex capacity), MOVED (a slot whose position differs in any bit, so a
    // moved vertex or a freed slot reused) or nothing; the faces' largest f (exact,
    // max_distance()) and smallest f (15 x 15 barycentric samples), over delta; and the angle
    // between the distance field's gradients (central differences of bx->distance()) at the two
    // faces' centroids. At the round's end every fold edge is listed so.
    // Task R4 (12-21): the three counts of rule R' with the larger start set
    // (WMTK_GROW_FOLD_RELEASE_STARTS, at the fold release), with count_folds()'s front face (a live
    // offset face with a normal out of the band): the fold edges (count_folds()), the front edges
    // whose number of front faces is not two, and the front vertices whose front faces form more
    // than one group (faces joined across the edges at the vertex). count_folds() and
    // fold_edge_test() see only edges with exactly two front faces (Optimize3d.cpp 4851, 2119), so
    // the two other counts are blind to them. Logged before and after the pass, and per round
    // (after Growth, after R3) under WMTK_GROW_FOLD_LEFT=1: the lead asked which of the two makes
    // the edges with four front faces.
    const auto fold_phase_scan = [&](const std::string& tag) { return; };
    const auto flat_scan = [&](const std::string& tag) {
        fold_phase_scan(tag); // Task F1, log only
        over_scan(tag);
        return;
    };
    // The first crossing of delta on segment p -> v, f(v) < delta - tol: h_search()'s march
    // from p, then Illinois to machine precision (as h_search()'s); p itself if g(p) <= 0.
    const auto c_cross = [&](const int k, const Vector3d& p, const Vector3d& v) -> Vector3d {
        const double D = deltas[size_t(k)],
                     tk = tols0[size_t(k)] /* Task E1: placement precision unscaled */;
        const Vector3d dir = v - p;
        const double len = dir.norm();
        const Vector3d u = dir / len;
        const auto at = [&](const double t) { return t >= len ? v : Vector3d(p + t * u); };
        const auto g_at = [&](const double t) { return dist_k(k, at(t)) - D; };
        double t = 0., g = g_at(0.);
        if (!(g > 0.)) return p;
        double lo = 0., glo = 0., hi = 0., ghi = 0.;
        while (true) {
            const double tn = std::min(t + (std::abs(g) <= tk ? tk : std::abs(g)), len);
            const double gn = g_at(tn);
            if (!(gn > 0.)) {
                lo = t;
                glo = g;
                hi = tn;
                ghi = gn;
                break;
            }
            if (tn >= len) return v; // not reached: f(v) < delta - tol
            t = tn;
            g = gn;
        }
        if (ghi == 0.) return at(hi);
        double flo = glo, fhi = ghi;
        int last = 0;
        bool bisect = false;
        while (true) {
            double tm = (lo * ghi - hi * glo) / (ghi - glo);
            if (bisect || !(tm > lo && tm < hi)) tm = 0.5 * (lo + hi);
            if (!(tm > lo && tm < hi)) break;
            const double w0 = hi - lo;
            const double gm = g_at(tm);
            if (gm == 0.) return at(tm);
            if ((gm > 0.) == (flo > 0.)) {
                lo = tm;
                glo = flo = gm;
                if (last == -1) ghi *= 0.5;
                last = -1;
            } else {
                hi = tm;
                ghi = fhi = gm;
                if (last == 1) glo *= 0.5;
                last = 1;
            }
            bisect = hi - lo > 0.5 * w0;
        }
        return std::abs(flo) <= std::abs(fhi) ? at(lo) : at(hi);
    };
    // The crease point on edge (a, b) (r its full h_search()) toward corner v: bisection on t
    // over [t_lo, t_hi], the first and the last past samples, r(t) = c_cross(p(t), v): t_lo
    // moves to t where r(t)'s foot is nearer r(t_lo)'s foot than r(t_hi)'s, else t_hi; until
    // t_lo and t_hi are adjacent doubles. False, no crease, if r(t_lo) and r(t_hi) have the
    // same foot at the start. `jump`: the final feet's distance.
    const auto c_crease = [&](const int k,
                              const Vector3d& a,
                              const Vector3d& b,
                              const HSearch& r,
                              const Vector3d& v,
                              double& t_out,
                              double& jump) -> bool {
        const Vector3d u = (b - a) / r.len;
        const auto p_at = [&](const double t) { return t >= r.len ? b : Vector3d(a + t * u); };
        double lo = r.t_past_lo, hi = r.t_past_hi;
        Vector3d f_lo = c_foot(k, c_cross(k, p_at(lo), v));
        Vector3d f_hi = c_foot(k, c_cross(k, p_at(hi), v));
        if (f_lo == f_hi) return false;
        while (true) {
            const double tm = 0.5 * (lo + hi);
            if (!(tm > lo && tm < hi)) break;
            const Vector3d n = c_foot(k, c_cross(k, p_at(tm), v));
            ++csx.bisect_steps;
            if ((n - f_lo).squaredNorm() < (n - f_hi).squaredNorm()) {
                lo = tm;
                f_lo = n;
            } else {
                hi = tm;
                f_hi = n;
            }
        }
        t_out = hi;
        jump = (f_lo - f_hi).norm();
        return true;
    };
    // c4wc / c7wc (12-19 night, EXPERIMENTAL; Dual Contouring's rule, one vertex per crossing,
    // placed on the feature): the crease vertex of past edge e = (a, b) per edge, not per tet. L
    // = P_a cap P_b, the sheet planes of a's and b's feet (as c2's: n = (x - foot) / |x - foot|,
    // n . (y - foot) = delta); p* the point of e closest to L, clamped into the edge at least tol
    // from each end; q the point of L closest to e. e is split at p* once and p* moved to q,
    // valid as a warp is: p* free, every child tet around e positive in exact and in double
    // orientation with p* at q (q rounded to doubles), c3's spacing at q. Checked before the
    // split; if invalid nothing is made and the edge goes to today's per-tet construction. The
    // new vertex, or size_t(-1). Why: a is on P_a and q on L in P_a, so when both feet lie inside
    // one flat input triangle the segment a-q stays at distance delta from it (f <= delta along
    // it), and so does q-b: (a, q) and (q, b) bulge no more, whatever the other corners; today
    // each tet around e gets its own q in plane(v, a, b), and c4s's crease q's from one input
    // vertex v were 52% of input1_in's near-coincident zone pairs.
    WSaved wc_saved{};
    // A cell claimed so: its past edges with their refusals (via_O: one is an edge of O that
    // entered O so), its floor faces (the distance from the argmax to the nearest edge, that
    // edge's highest f - delta, in tol; whether that edge is past), its rise (max f - delta over
    // its edges' samples, corners and faces' max, in tol).
    struct CRStats
    {
        std::array<size_t, 3> cells{}; // by type: 0 crease spacing, 1 root spacing, 2 face floor
        size_t via_O = 0, sp_only = 0, face_only = 0, both = 0;
        size_t sp_assume = 0, sp_bound = 0; // spacing only: f(z) > delta + tol or x not highest;
                                            // rise > 2 tol
        size_t face_assume = 0, face_bound = 0; // face only: the nearest edge's highest f -
                                                // delta > tol; rise > tol + l_k
        std::vector<double> rise;
        std::vector<std::string> rows;
    } crx;
    struct FHStats
    {
        size_t evals = 0, refused = 0, cuts = 0, floor = 0, spacing = 0, at_centroid = 0,
               tracked = 0, floor_claimed = 0, floor_logged = 0, fail_seen = 0, fail_ra = 0,
               fail_ra_at_in = 0, refined = 0, refined_past = 0, refine_evals = 0;
        double worst = 0., time_s = 0., floor_worst = 0., floor_true = 0.;
    } fhx;
    // EXPERIMENTAL env WMTK_GROW_FH_EXACT=1 (12-19 morning): the face hold's max, decided where
    // max_distance() answers by rule (a) (an upper bound only, MaxInfo::rule_a) above the bar
    // thr = delta + tol. fh_refine(): a face whose bound is at most thr passes; an exact (not rule
    // (a)) max above thr, or a point of it with f above thr (the bound's point), fails there;
    // else the face is split into 4 at its edge midpoints and each piece decided the same way. A
    // piece of diameter at most (sqrt(3) / 2) tol with every corner at most thr passes: each of
    // its points is within diameter / sqrt(3) = tol / 2 of a corner, so f <= delta + 1.5 tol
    // there (f is 1-Lipschitz), the bound the edge march certifies edges to. Why: t100033 (order
    // after R3, minimal set), 5640 of the hold's 6097 failing faces were rule-(a) bounds, and f
    // at every one's argmax was at most delta + tol (down to -50 tol); input1_in's front vertices
    // left inside were held by them.
    struct FX
    {
        bool ex = false; // the face exceeds thr
        double v = 0.; // past: f or the exact piece max there; else the largest bound read
        Vector3d at = Vector3d::Zero();
    };
    // EXPERIMENTAL env WMTK_GROW_FACE_CACHE (12-19 morning, speed): the exact face results --
    // max_distance() with its rule-(a) flag and point (tri_hi(), hi_ok(), fh_refine()),
    // min_triangle_distance() (tri_lo()), and fh_refine()'s verdict -- kept by the three corner
    // positions bit for bit, with delta and tol (and fh_refine()'s bar), as the search cache keeps
    // edges. 1: the corners in sorted order, the result computed on that order; 2: the corners in
    // the order asked. Positions do not change in place (a moved vertex has new coordinates), so
    // an entry stays true.
    const int face_cache_mode = [] {
        const char* e = static_cast<const char*>(nullptr);
        return e == nullptr ? 0 : std::atoi(e);
    }();
    struct FCKey
    {
        std::array<uint64_t, 12> b{};
        bool operator==(const FCKey& o) const { return b == o.b; }
    };
    struct FCHash
    {
        size_t operator()(const FCKey& k) const
        {
            uint64_t h = 1469598103934665603ull;
            for (const uint64_t x : k.b) h = (h ^ x) * 1099511628211ull;
            return size_t(h ^ (h >> 29));
        }
    };
    struct FCMax
    {
        double mx;
        bool ra;
        Vector3d at;
    };
    std::unordered_map<FCKey, FCMax, FCHash> fc_max;
    std::unordered_map<FCKey, double, FCHash> fc_lo;
    size_t fc_queries = 0, fc_hits = 0; // run totals, all three tables
    const auto fc_order = [&](std::array<Vector3d, 3>& pf) {
        if (face_cache_mode != 1) return;
        const auto lt = [](const Vector3d& a, const Vector3d& b) {
            for (int i = 0; i < 3; ++i) {
                uint64_t x, y;
                std::memcpy(&x, &a[i], 8);
                std::memcpy(&y, &b[i], 8);
                if (x != y) return x < y;
            }
            return false;
        };
        std::sort(pf.begin(), pf.end(), lt);
    };
    const auto fc_key = [&](const std::array<Vector3d, 3>& pf, const int kind, const double a) {
        FCKey k;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) std::memcpy(&k.b[size_t(3 * i + j)], &pf[size_t(i)][j], 8);
        const double d = deltas[0], t = tols[0];
        std::memcpy(&k.b[9], &d, 8);
        std::memcpy(&k.b[10], &t, 8);
        uint64_t ab;
        std::memcpy(&ab, &a, 8);
        k.b[11] = ab ^ (uint64_t(kind) << 62);
        return k;
    };
    const auto cmax = [&](std::array<Vector3d, 3> pf, ExactBandIntegral::MaxInfo* info) {
        if (face_cache_mode == 0) return bx->max_distance(pf, info);
        fc_order(pf);
        const FCKey key = fc_key(pf, 0, 0.);
        ++fc_queries;
        const auto it = fc_max.find(key);
        if (it != fc_max.end()) {
            ++fc_hits;
            if (info != nullptr) {
                info->rule_a = it->second.ra;
                info->at = it->second.at;
            }
            return it->second.mx;
        }
        ExactBandIntegral::MaxInfo li;
        const double mx = bx->max_distance(pf, &li);
        fc_max.emplace(key, FCMax{mx, li.rule_a, li.at});
        if (info != nullptr) *info = li;
        return mx;
    };
    std::function<FX(const std::array<Vector3d, 3>&, double, double)> fh_refine, fh_refine_raw;
    std::unordered_map<FCKey, FX, FCHash> fc_ref; // WMTK_GROW_FACE_CACHE: fh_refine()'s verdicts
    fh_refine = [&](const std::array<Vector3d, 3>& pf0, const double thr, const double tk) -> FX {
        if (face_cache_mode == 0 || tk != tols[0]) return fh_refine_raw(pf0, thr, tk);
        std::array<Vector3d, 3> pf = pf0;
        fc_order(pf);
        const FCKey key = fc_key(pf, 1, thr);
        ++fc_queries;
        const auto it = fc_ref.find(key);
        if (it != fc_ref.end()) {
            ++fc_hits;
            return it->second;
        }
        const FX r = fh_refine_raw(pf, thr, tk);
        fc_ref.emplace(key, r);
        return r;
    };
    fh_refine_raw =
        [&](const std::array<Vector3d, 3>& pf, const double thr, const double tk) -> FX {
        ExactBandIntegral::MaxInfo info;
        const double mx = cmax(pf, &info);
        ++fhx.refine_evals;
        if (!(mx > thr)) return {false, mx, info.at};
        if (!info.rule_a) return {true, mx, info.at};
        const double fa = bx->distance(info.at);
        if (fa > thr) return {true, fa, info.at};
        std::array<double, 3> fc;
        for (size_t i = 0; i < 3; ++i) {
            fc[i] = bx->distance(pf[i]);
            if (fc[i] > thr) return {true, fc[i], pf[i]};
        }
        const double diam =
            std::max({(pf[0] - pf[1]).norm(), (pf[1] - pf[2]).norm(), (pf[2] - pf[0]).norm()});
        if (diam <= 0.5 * std::sqrt(3.) * tk)
            return {false, *std::max_element(fc.begin(), fc.end()), pf[0]};
        const Vector3d m01 = 0.5 * (pf[0] + pf[1]), m12 = 0.5 * (pf[1] + pf[2]),
                       m20 = 0.5 * (pf[2] + pf[0]);
        const std::array<std::array<Vector3d, 3>, 4> ch{
            {{{pf[0], m01, m20}}, {{m01, pf[1], m12}}, {{m20, m12, pf[2]}}, {{m01, m12, m20}}}};
        FX best{false, -std::numeric_limits<double>::infinity(), pf[0]};
        for (const auto& c : ch) {
            const FX r = fh_refine(c, thr, tk);
            if (r.ex) return r;
            if (r.v > best.v) best = r;
        }
        return best;
    };
    // SCRATCH 12-19 morning, measurement only: an upper bound on a face's true max of f, at most
    // tol / 20 above it. Branch and bound over 4-way splits: an exact (not rule (a)) piece gives
    // its max; a piece whose bound is at most the best point value found is dropped; a rule-(a)
    // piece of diameter at most (sqrt(3) / 20) tol is bounded by its largest corner f +
    // diameter / sqrt(3) (f 1-Lipschitz).
    const auto face_max_bounds = [&](const std::array<Vector3d, 3>& pf0, const double tk) {
        double lo = -std::numeric_limits<double>::infinity(), ub = lo;
        std::vector<std::array<Vector3d, 3>> st{pf0};
        while (!st.empty()) {
            const std::array<Vector3d, 3> pf = st.back();
            st.pop_back();
            ExactBandIntegral::MaxInfo info;
            const double mx = bx->max_distance(pf, &info);
            if (mx <= lo) continue;
            if (!info.rule_a) {
                lo = std::max(lo, mx);
                continue;
            }
            double fc = bx->distance(info.at);
            for (const Vector3d& x : pf) fc = std::max(fc, bx->distance(x));
            lo = std::max(lo, fc);
            const double diam =
                std::max({(pf[0] - pf[1]).norm(), (pf[1] - pf[2]).norm(), (pf[2] - pf[0]).norm()});
            if (diam <= std::sqrt(3.) / 20. * tk) {
                ub = std::max(ub, std::min(mx, fc + diam / std::sqrt(3.)));
                continue;
            }
            const Vector3d m01 = 0.5 * (pf[0] + pf[1]), m12 = 0.5 * (pf[1] + pf[2]),
                           m20 = 0.5 * (pf[2] + pf[0]);
            st.push_back({{pf[0], m01, m20}});
            st.push_back({{m01, pf[1], m12}});
            st.push_back({{m20, m12, pf[2]}});
            st.push_back({{m01, m12, m20}});
        }
        return std::pair<double, double>{lo, std::max(lo, ub)}; // a point value, an upper bound
    };
    const auto face_max_ub = [&](const std::array<Vector3d, 3>& pf, const double tk) {
        return face_max_bounds(pf, tk).second;
    };
    const auto w_crease = [&](const int k, const size_t a, const size_t b) -> size_t {
        const double dk = deltas[size_t(k)],
                     tk = tols0[size_t(k)] /* Task E1: placement precision unscaled */;
        ++wsx.tried[2];
        const Vector3d A = P(a), B = P(b), fa = c_foot(k, A), fb = c_foot(k, B);
        const Vector3d na = (A - fa).normalized(), nb_ = (B - fb).normalized();
        const Vector3d d = na.cross(nb_);
        const double len = (B - A).norm();
        if (!(d.norm() > 1e-12) || !(len > 2. * tk)) return size_t(-1);
        Eigen::Matrix3d M;
        M.row(0) = na.transpose();
        M.row(1) = nb_.transpose();
        M.row(2) = d.transpose();
        const Vector3d y0 =
            M.fullPivLu().solve(Vector3d(dk + na.dot(fa), dk + nb_.dot(fb), d.dot(A)));
        // closest points of line(A, B) and line(y0, d)
        const Vector3d u = B - A, w0 = A - y0;
        const double aa = u.dot(u), bb = u.dot(d), cc = d.dot(d), dd = u.dot(w0), ee = d.dot(w0);
        const double den = aa * cc - bb * bb;
        if (!(den > 1e-14 * aa * cc)) return size_t(-1);
        double ts = (bb * ee - cc * dd) / den;
        const double tq = (aa * ee - bb * dd) / den;
        const Vector3d q = y0 + tq * d;
        ts = std::min(std::max(ts, tk / len), 1. - tk / len);
        // p* free: e inside a region (no tracked curve or surface) and off the bbox
        if (feature_dim[size_t(feature_e(a, b))] != 3 ||
            is_edge_on_bbox(tuple_from_edge({{a, b}}))) {
            ++wsx.not_free;
            return size_t(-1);
        }
        if (!w_spacing_ok(size_t(-1), q, tk)) {
            ++wsx.spacing;
            return size_t(-1);
        }
        // the children of each tet around e with the new vertex at q: exact and double orientation
        wmtk::utils::predicates::exactinit();
        const Vector3r qr{Rational(q[0]), Rational(q[1]), Rational(q[2])};
        for (const size_t tid : tids_at_edge(a, b)) {
            const T4 vs = oriented_tet_vids(tid);
            for (const size_t gone : {b, a}) {
                std::array<Vector3d, 4> cf;
                std::array<Vector3r, 4> cr;
                for (size_t i = 0; i < 4; ++i) {
                    const bool is_q = vs[i] == gone;
                    cf[i] = is_q ? q : P(vs[i]);
                    cr[i] = is_q ? qr : m_vertex_attribute[vs[i]].pos();
                }
                const bool pos_d = wmtk::utils::predicates::orient3d(cf[0], cf[1], cf[2], cf[3]) ==
                                   wmtk::utils::predicates::Orientation::NEGATIVE;
                const bool pos_x =
                    ((cr[1] - cr[0]).cross(cr[2] - cr[0])).dot(cr[3] - cr[0]) > Rational(0);
                if (!pos_d || !pos_x) {
                    ++wsx.inverted;
                    return size_t(-1);
                }
            }
        }
        const size_t m = vert_capacity();
        const Rational fr(ts);
        cut_kind = 14;
        split_mid(a, b, &fr);
        wc_saved = m_vertex_attribute[m]; // p*, the split's own point: the caller's (C) undo
        w_place(m, q);
        ++wsx.warps[2];
        return m;
    };
    const auto log_c = [&](const std::string& when) {
        logger().info(
            "\t[grow] crease vertices c ({}, run totals): made {}; no cut: no corner below the "
            "zone {}, same foot at both ends {} (of which one past sample {}), crease point not "
            "past {}, (v, p) not an edge or "
            "in O {}, (v, p) shorter than l_k {}; bisection steps {}, foot queries {}; final "
            "foot jump {:.4g} to {:.4g} delta; largest |f(q) - delta| {:.3g} tol; foot vs "
            "distance largest gap {:.3g} tol; time {:.3f} s; no crossing from p* {}; c2: "
            "singular {}, p* off the edge {}, p* within tol of an end {}; longest chain {}; c3 "
            "refused, a new vertex within tol of a vertex around its edge: root cuts R1 {}, R2 "
            "{} (edges, per take), p* {}, q {}; c4, h's step after c2's no cut: tried {}, crease "
            "vertices made {}, refused by c3's rule at p {}, at q {}",
            when,
            csx.crease,
            csx.no_v,
            csx.same + csx.one_sample,
            csx.one_sample,
            csx.not_past,
            csx.no_edge,
            csx.short_ve,
            csx.bisect_steps,
            csx.foot_queries,
            csx.jump_min / deltas[0],
            csx.jump_max / deltas[0],
            csx.fq_max,
            csx.foot_err,
            csx.time_s,
            csx.cross_fail,
            csx.c2_singular,
            csx.c2_outside,
            csx.c2_near_end,
            csx.chain_max,
            csx.c3_ref_r1,
            csx.c3_ref_r2,
            csx.c3_ref_p,
            csx.c3_ref_q,
            csx.c4_fb,
            csx.c4_made,
            csx.c4_ref_p,
            csx.c4_ref_q);
    };
    // R3's running operation, for the refusal counts by kind (r3_forb_refused): 1 collapses,
    // 2 swaps, 3 moves, 0 splits.
    int fd_phase = 0;
    // WMTK_GROW_CUT=sheet (see cut_sheet at the top): the pieces its take reads. PLAN.md section
    // 4c and volumetric_12-19/PORT.md say what each rule is and why it needs no refusal.
    // The round's counts: R1 and R2 root cuts; S cuts by the new vertex's class (0 inside, 1 on,
    // 2 outside), S cuts of edges of I (left uncut up to sheet13; Task A), tip edges whose two
    // sheets are one; M splits, the
    // inside vertices in a tip edge's link when M splits it (M_link_inside), M vertices not
    // outside, root cuts whose vertex is not on; tip searches (e12_edge_max) and their reads; the
    // largest pass count of a take and S sweep count; the sheet roots that fell back to bisection.
    struct SheetStats
    {
        size_t r1 = 0, r2 = 0, s_cut = 0, s_I = 0, s_same = 0, m = 0, m_link_inside = 0,
               m_not_out = 0, r_not_on = 0, tip_search = 0, tip_evals = 0, pass_max = 0,
               sweep_max = 0, s_bisect = 0, dip_search = 0, dip_evals = 0, slide_off = 0;
        std::array<size_t, 3> s_cls{};
        // tip edges and tip faces found (summed over the passes that found any); S cuts by the
        // sheet's feature dimension (0 sphere, 1 cylinder, 2 plane); M face splits, of them the
        // inside vertices opposite the face, tracked or bounding-box faces not split, witnesses
        // clamped into the face, children inverted in doubles; face witnesses fh_refine() gave
        // whose f read at the point was not above delta + tol (no tip then)
        size_t tips_found = 0, tipf_found = 0, mf = 0, mf_opp_inside = 0, mf_tracked = 0,
               mf_clamped = 0, mf_inv_double = 0, face_unverified = 0, face_search = 0,
               sweep_cap = 0, // takes that hit the S sweep cap (30, the model's)
            lc_declined = 0, lc_released = 0, // L': all-on tets declined (distinct), taken out
            // rule D: edge and face splits, edge searches (reads), face searches (reads),
            // face minima on the face's boundary (not split), not verified by the read at the
            // exact point, tracked or bounding-box faces (not split)
            d_edge = 0, d_face = 0, d_esearch = 0, d_eevals = 0, d_fsearch = 0, d_fevals = 0,
               d_fbound = 0, d_funver = 0, d_ftracked = 0,
               d_tet = 0, // tets with no inside corner, no D edge or face, lowest f below delta -
                          // tol (counted, not split; WMTK_GROW_SHEET_TRACE=1 only)
            d_ended = 0; // takes ended by a D split that left (C) broken at s (s requeued)
        // WMTK_GROW_SHEET_RDIP=1: R-dip cuts, the edges they cut, R-dip searches that reached the
        // outside end with no root (not cut; expected 0), D candidates deferred by roots first
        size_t rdip = 0, rdip_edges = 0, rdip_noroot = 0, d_deferred = 0;
        // Task I-1 (12-20), log only: the cuts of R1, S and M-edge by the tets that hold the cut
        // edge: one of O, else one the band may claim (unclaimed, allowed), else neither (only
        // tets of I or tets whose tet, face, edge or vertex the config forbids)
        std::array<std::array<size_t, 3>, 3> cut_scope{};
        // Task K-1, log only: what WMTK_GROW_SHEET_SCOPE=1 skipped: edges R would have read, tip
        // edges and faces, S edges, D edge and face candidates
        size_t sc_skip_r = 0, sc_skip_tip = 0, sc_skip_s = 0, sc_skip_d = 0;
        // Task J: S cuts by the piece of the sheet nearest the new vertex (0 plane, 1 cylinder
        // sector, 2 sphere patch; CONE only); cone sheets made by the foot's feature dimension
        // (2, 1, 0) and those that fell back to the old sheet (foot not matched to the input's
        // triangles); X: roots met, cuts beyond the old rule, old-rule cuts X does not make,
        // edges cut at two or more roots, intervals refined; T2: sheets added beyond the own
        // corners' sheets
        std::array<size_t, 3> s_piece{}, cone_dim{};
        size_t cone_fallback = 0, x_roots = 0, x_beyond = 0, x_dropped = 0, x_multi = 0,
               x_refine = 0, t2_added = 0;
        // WMTK_GROW_SHEET_DFACE=edge: D-face candidates cured by the split of the longest edge at
        // its midpoint, and the class of each new midpoint (0 inside, 1 on, 2 outside)
        size_t d_face_edge = 0;
        size_t d_edge_mid =
            0; // WMTK_GROW_SHEET_DEDGE=mid: D-edge splits at the midpoint (of d_edge)
        std::array<size_t, 3> d_mid_cls{};
        // WMTK_GROW_D_EXIT=1: D-edge splits by the new arm; refusals of its guard r.best < delta -
        // tau (the exit's test said the edge dips) in the D-edge loop and in the D-face loop's edge
        // test; D-face decisions changed by the new edge test (face skipped); D-faces that
        // ks_face_dip() admits and the present test does not, and of them split
        size_t dx_edge = 0, dx_guard_e = 0, dx_guard_f = 0, dx_fchanged = 0, dx_fcand = 0,
               dx_fsplit = 0;
        std::set<T4> d_tet_seen;
        std::set<T4> lc_seen;
        std::array<size_t, 3> s_kind{};
    } shx;
    // The two-line bound (WMTK_GROW_CUT=slide's, which says why it is an upper bound of f on
    // [A, B]): Aa the nearest input piece of A at A0 = d_Aa(A), Ab B's at B1 = d_Ab(B).
    const auto two_line_bound = [&](const Vector3d& A,
                                    const Vector3d& B,
                                    const int Aa,
                                    const double A0,
                                    const int Ab,
                                    const double B1) {
        Vector3d g;
        const double A1 = bx->piece_distance(Aa, B, g);
        const double B0 = bx->piece_distance(Ab, A, g);
        double bound = std::max(std::min(A0, B0), std::min(A1, B1));
        const double den = (A1 - A0) - (B1 - B0);
        if (den != 0.) {
            const double t = (B0 - A0) / den;
            if (t > 0. && t < 1.) bound = std::max(bound, A0 + t * (A1 - A0));
        }
        return bound;
    };
    // sheet: whether edge (a, b) is a tip edge (its highest point above delta + tol); t its
    // witness from a (e12_edge_max(), certified to 1e-3 tol), L |ab|. Skipped, with no tip, by
    // f's 1-Lipschitz bound, by one nearest piece at both ends (f <= d_T, convex), or by the
    // two-line bound. Kept for the round by the ends' positions bit for bit (growth moves no
    // vertex; cleared at each round's start, as the search cache).
    struct SheetTip
    {
        bool tip = false;
        double t = 0., L = 0., best = 0.;
    };
    std::unordered_map<std::array<uint64_t, 7>, SheetTip, SCKeyHash> sheet_tip_memo;
    const auto edge_exists = [&](const size_t a, const size_t b) {
        return !tids_at_edge(a, b).empty();
    };
    const auto sheet_tip = [&](const int k, const size_t a, const size_t b) {
        std::array<uint64_t, 7> key{};
        key[0] = uint64_t(k);
        std::memcpy(&key[1], P(a).data(), 3 * sizeof(double));
        std::memcpy(&key[4], P(b).data(), 3 * sizeof(double));
        const auto it = sheet_tip_memo.find(key);
        if (it != sheet_tip_memo.end()) return it->second;
        const double dk = deltas[size_t(k)], tk = tols[size_t(k)];
        SheetTip r;
        const Vector3d A = P(a), B = P(b);
        const double fa = dist_k(k, A), fb = dist_k(k, B);
        r.L = (B - A).norm();
        bool maybe = (fa + fb + r.L) / 2. > dk + tk;
        if (maybe) {
            const auto na = bx->nearest_pieces(A, 1e-9), nbp = bx->nearest_pieces(B, 1e-9);
            if (!na.empty() && !nbp.empty()) {
                if (na[0].second == nbp[0].second)
                    maybe = false;
                else
                    maybe = two_line_bound(
                                A,
                                B,
                                na[0].second,
                                na[0].first,
                                nbp[0].second,
                                nbp[0].first) > dk + tk;
            }
        }
        if (maybe) {
            ++shx.tip_search;
            const EMax m = e12_edge_max(k, A, B, fa, fb, dk + tk, 1e-3 * tols0[0]);
            shx.tip_evals += m.evals;
            r.tip = m.best > dk + tk;
            r.t = m.t;
            r.best = m.best;
        }
        sheet_tip_memo.emplace(key, r);
        return r;
    };
    // sheet: whether face f is a tip face: its highest point above delta + tol, with a witness
    // point `at`. Skipped, with no tip, if the largest corner f plus the longest edge / sqrt(3)
    // (every point of a triangle is that near a corner) is at most delta + tol, or if the three
    // corners have one nearest input piece (f <= d_T, convex). Else fh_refine() (the face max
    // with its point, refined where max_distance() gives only a rule-(a) bound), and the witness
    // stands only if f read at its point is above delta + tol: that read is the certificate
    // (max_distance() can be wrong, CODEMAP section 4). Kept by the corners' positions.
    struct SheetTipFace
    {
        bool tip = false;
        Vector3d at = Vector3d::Zero();
    };
    std::map<std::array<double, 9>, SheetTipFace> sheet_tipf_memo;
    std::map<std::array<double, 6>, EMax> d_edge_memo; // rule D: edge_min() by the ends' positions
    // Task H (12-20): an exact pre-filter for the dip tests, from a proven bound (PLAN.md section
    // 4f). f = distance to a closed set. For a simplex with corners v_i, dimension k, longest
    // edge c, at every point x of it
    //     f(x)^2 >= min_i f(v_i)^2 - kappa_k c^2,  kappa = 1/4 (edge), 1/3 (face), 3/8 (tet).
    // Proof. f^2 - |x|^2 is concave (it is the infimum over the set's points y of |x - y|^2 -
    // |x|^2 = -2 x.y + |y|^2, affine in x). So at x = sum w_i v_i, f(x)^2 - |x|^2 >= sum w_i
    // (f(v_i)^2 - |v_i|^2), i.e. f(x)^2 >= sum w_i f(v_i)^2 - sum w_i |v_i - x|^2 >= min_i
    // f(v_i)^2 - sum w_i |v_i - x|^2. And sum w_i |v_i - x|^2 = sum_{i<j} w_i w_j |v_i - v_j|^2
    // <= c^2 sum_{i<j} w_i w_j, whose largest value over the simplex is at the barycentre:
    // (1 - 1/(k+1)) / 2 = 1/4, 1/3, 3/8 for k = 1, 2, 3.
    // So a simplex is not a dip simplex when min_i f(v_i)^2 - kappa_k c^2 >= (delta - tol)^2. With
    // all corners at delta - tau or more that holds for every edge up to 0.199 delta, face up to
    // 0.173 delta, tet up to 0.163 delta. In floating point it must never say "no dip" wrongly:
    // the corner value is rounded down and c up by 1e-12 relative (the values carry a few ulps),
    // and the comparison carries 1e-12 more; when in doubt the full test runs. It decides
    // nothing new: the full test answers "no dip" wherever it holds (edge_min() and face_min()
    // return f read at points of the simplex, which the bound bounds below).
    // Where it stands: before edge_min() in low() (Growth) and in ks_edge_dip() (KEEP, the scan),
    // after the 1-Lipschitz test there; before face_min() in Growth's D-face scan; in
    // ks_face_dip() after the 1-Lipschitz test and before ks_tri_lb(). edge_min()'s own first
    // bound (dip_lb(), the concavity bound on the whole edge, minimized exactly) and ks_tri_lb()
    // (the same on a face) are never weaker than this one, which only saves their cost. The D-tet
    // count (WMTK_GROW_SHEET_TRACE=1 only) is not filtered; the exit check tests no dip.
    const auto no_dip_4f =
        [](const double fmin, const double c, const double kappa, const double thr) {
            const double fl = fmin * (1. - 1e-12), cu = c * (1. + 1e-12);
            if (!(fl > thr)) return false;
            return (fl - thr) * (fl + thr) * (1. - 1e-12) >= kappa * cu * cu * (1. + 1e-12);
        };
    // Task H, log only: dip tests per round by caller (0 Growth, 1 KEEP in collapses (R3b and the
    // quality step's), 2 KEEP in the quality step's splits, 3 KEEP in swaps (R3c and the quality
    // step's), 4 KEEP in R3d's moves, 5 the KEEP scan), by dimension (edge, face), and by outcome
    // (asked, settled by an existing bound, settled by the bound above, searched).
    // Index 6 (WMTK_GROW_D_EXIT=1, below): Growth's rule D reading the exit's tests.
    std::array<std::array<std::array<size_t, 4>, 2>, 7> dipc{};
    bool ks_in_scan = false;
    // Task D1 (12-21), EXPERIMENTAL env WMTK_GROW_D_EXIT=1 (off by default; needs
    // WMTK_GROW_SHEET_DIPQ=1 and WMTK_GROW_SHEET_DFACE=edge): rule D also decides with the exit's
    // dip test (ks_edge_dip(), ks_face_dip(): the envelope's distance query). Invariant: a dip
    // simplex the exit counts in the tets rule D reads is one rule D splits. A D-edge is split at
    // low()'s point r.t iff r.best < delta - tol (the present arm) or the query says the edge dips
    // and r.best < delta - tau (the new arm, read only when r.best >= delta - tol). The guard makes
    // the new vertex inside, so the split itself makes no dip simplex; it also refuses an r.t at an
    // end, which an early bound gives when it settles low(). edge_min()'s guarantee: not capped =>
    // the true minimum >= min(delta - tol, r.best - eps). A D-face (three corners on) is a
    // candidate iff the present test passes or ks_face_dip() says yes, read before the loop's early
    // continues; "an edge of the face dips" is read with the D-edge test (both arms). The new face
    // arm has no point of its own, so it splits the longest edge at its midpoint (DFACE=edge).
    // MEASURED 12-21 (vol_1219_port3/runs/Z17h20_v025_input1_in_v5, m = 5, 20 rounds, switch off):
    // the run never exits; the exit reports "dip edges 1" every round from round 1 while Growth
    // reports D edges 0 and "minimum on the face's boundary" 6. The edge has both ends on (delta
    // +- 0.0000 tol), length 0.75 delta, lowest f delta - 5.000025 tol: 2.5e-5 tol below
    // delta - tol, 40 times finer than edge_min()'s eps (1e-3 tol), so low() does not find it;
    // face_min() finds it on the six faces around the edge and discards it as on the face's
    // boundary. KEEP refuses every remeshing operation whose new tets hold a dip simplex, so
    // remeshing never removes the edge.
    bool d_exit_in_growth = false; // ks_caller() gives 6 (Growth's own count) while set
    std::function<bool(const E2&)> d_exit_edge_dip; // assigned after ks_face_dip() (below)
    std::function<bool(const F3&)> d_exit_face_dip;
    const auto sheet_tip_face = [&](const int k, const F3& f) {
        std::array<double, 9> key{};
        for (size_t i = 0; i < 3; ++i)
            for (size_t c = 0; c < 3; ++c) key[3 * i + c] = P(f[i])[Eigen::Index(c)];
        auto& tmemo = sheet_tipf_memo; // Task G1
        const auto it = tmemo.find(key);
        if (it != tmemo.end()) return it->second;
        const double dk = deltas[size_t(k)], tk = tols[size_t(k)];
        SheetTipFace r;
        const std::array<Vector3d, 3> pf{{P(f[0]), P(f[1]), P(f[2])}};
        double fm = 0., lm = 0.;
        for (size_t i = 0; i < 3; ++i) {
            fm = std::max(fm, dist_k(k, pf[i]));
            lm = std::max(lm, (pf[i] - pf[(i + 1) % 3]).norm());
        }
        bool maybe = fm + lm / std::sqrt(3.) > dk + tk;
        if (maybe) {
            const auto n0 = bx->nearest_pieces(pf[0], 1e-9), n1 = bx->nearest_pieces(pf[1], 1e-9),
                       n2 = bx->nearest_pieces(pf[2], 1e-9);
            if (!n0.empty() && !n1.empty() && !n2.empty() && n0[0].second == n1[0].second &&
                n1[0].second == n2[0].second)
                maybe = false;
        }
        if (maybe) {
            ++shx.face_search;
            const FX x = fh_refine(pf, dk + tk, tols0[0]);
            if (x.ex) {
                if (dist_k(k, x.at) > dk + tk) {
                    r.tip = true;
                    r.at = x.at;
                } else
                    ++shx.face_unverified;
            }
        }
        tmemo.emplace(key, r);
        return r;
    };
    // sheet, R2: a point of [A, B] (end values fa, fb) with f < thr, its t from A, or -1 if none.
    // Branch and bound on two lower bounds of f on [t0, t1] with end values f0, f1 and length
    // h: (f0 + f1 - h) / 2 (1-Lipschitz), and the concavity bound of h_search()'s certificate,
    // f^2 >= (1 - u) f0^2 + u f1^2 - u (1 - u) h^2. The interval of least bound is halved (f read
    // at its midpoint) until a read is below thr or no bound is; one shorter than 1e-3 tol is
    // dropped. Capped at 20000 reads, as e12_edge_max().
    // Task M (12-20), log only: seconds and calls per round. TAcc adds the wall time of its scope
    // to a counter. m_caller: 0 Growth (a take), 1 R3b, 2 the quality step's collapses, 3 its
    // swaps, 4 R3c, 5 R3d, 6 the quality step's split, 7 elsewhere (the scans).
    struct TAcc
    {
        double& a;
        std::chrono::steady_clock::time_point t0;
        explicit TAcc(double& x)
            : a(x)
            , t0(std::chrono::steady_clock::now())
        {}
        ~TAcc()
        {
            a += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        }
    };
    int m_caller = 7;
    fmemo_caller = &m_caller; // Task S1's counters
    const auto dip_lb = [](const double f0, const double f1, const double h) {
        const double h2 = h * h;
        const double u =
            h2 > 0. ? std::min(1., std::max(0., (h2 + f0 * f0 - f1 * f1) / (2. * h2))) : 0.;
        const double q = h2 * u * u + (f1 * f1 - f0 * f0 - h2) * u + f0 * f0;
        return std::max(0.5 * (f0 + f1 - h), std::sqrt(std::max(0., q)));
    };
    // rule D: the lowest f on [A, B] and its t from A, as e12_edge_max() turned around: branch
    // and bound on dip_lb() (the 1-Lipschitz and the concavity lower bounds), the interval of
    // least bound halved until no bound is below min(thr, best - 1e-3 tol); capped at 20000
    // reads. best >= thr: no point of the edge below thr.
    const auto edge_min = [&](const int k,
                              const Vector3d& A,
                              const Vector3d& B,
                              const double fa,
                              const double fb,
                              const double thr) {
        const double L = (B - A).norm(), eps = 1e-3 * tols0[0]; // Task E1
        EMax r;
        r.best = std::min(fa, fb);
        r.t = fa <= fb ? 0. : L;
        struct Iv
        {
            double lb, t0, t1, f0, f1;
            bool operator<(const Iv& o) const { return lb > o.lb; }
        };
        std::priority_queue<Iv> q;
        q.push({dip_lb(fa, fb, L), 0., L, fa, fb});
        ++shx.d_esearch;
        while (!q.empty()) {
            const Iv iv = q.top();
            if (iv.lb >= std::min(thr, r.best - eps)) break;
            q.pop();
            if (iv.t1 - iv.t0 <= eps) continue;
            if (r.evals >= 20000) {
                r.capped = true;
                break;
            }
            const double tm = 0.5 * (iv.t0 + iv.t1);
            const double fm = dist_k(k, Vector3d(A + (tm / L) * (B - A)));
            ++r.evals;
            if (fm < r.best) r.best = fm, r.t = tm;
            q.push({dip_lb(iv.f0, fm, tm - iv.t0), iv.t0, tm, iv.f0, fm});
            q.push({dip_lb(fm, iv.f1, iv.t1 - tm), tm, iv.t1, fm, iv.f1});
        }
        shx.d_eevals += r.evals;
        return r;
    };
    // rule D: the lowest f over triangle pf, as the model's face_low() (vol_S.py) but on f itself
    // and not per input piece: f on the barycentric lattice of step 1/8; none if the lattice
    // minimum less the longest edge / 8 (every point is that near a lattice point, f 1-Lipschitz)
    // is at least thr; else pattern descent from the lattice minimum along the six moves of
    // weight between two corners, the step halved when no move lowers f, until 1e-10 or 400
    // moves. The weights and the value.
    struct FMin
    {
        bool found = false;
        std::array<double, 3> w{};
        double best = 0.;
    };
    // Kept by the corners' positions in order and thr (exact: the same input gives the same
    // answer). MEASURED 12-19, L outward, D on, unkept: 533k face searches, 87M reads of f, most
    // of the 225 s of Growth.
    std::map<std::array<double, 10>, FMin> d_face_memo;
    const auto face_min = [&](const int k, const std::array<Vector3d, 3>& pf, const double thr) {
        std::array<double, 10> key{};
        for (size_t i = 0; i < 3; ++i)
            for (int c = 0; c < 3; ++c) key[3 * i + size_t(c)] = pf[i][c];
        key[9] = thr;
        if (const auto it = d_face_memo.find(key); it != d_face_memo.end()) return it->second;
        FMin r;
        const int R = 8;
        double lm = 0.;
        for (size_t i = 0; i < 3; ++i) lm = std::max(lm, (pf[i] - pf[(i + 1) % 3]).norm());
        const auto at = [&](const std::array<double, 3>& w) {
            ++shx.d_fevals;
            return dist_k(k, Vector3d(w[0] * pf[0] + w[1] * pf[1] + w[2] * pf[2]));
        };
        ++shx.d_fsearch;
        double v = std::numeric_limits<double>::infinity();
        std::array<double, 3> w{};
        for (int i = 0; i <= R; ++i)
            for (int j = 0; i + j <= R; ++j) {
                const std::array<double, 3> u{
                    {double(i) / R, double(j) / R, double(R - i - j) / R}};
                const double fu = at(u);
                if (fu < v) v = fu, w = u;
            }
        if (v - lm / R >= thr) return d_face_memo.emplace(key, r).first->second;
        double step = 1. / R;
        for (int moves = 0; step > 1e-10 && moves < 400; ++moves) {
            bool imp = false;
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) {
                    if (a == b) continue;
                    std::array<double, 3> u = w;
                    u[size_t(a)] += step;
                    u[size_t(b)] -= step;
                    if (u[size_t(b)] < 0.) continue;
                    const double fu = at(u);
                    if (fu < v) v = fu, w = u, imp = true;
                }
            if (!imp) step /= 2.;
        }
        r.found = true;
        r.w = w;
        r.best = v;
        return d_face_memo.emplace(key, r).first->second;
    };
    // WMTK_GROW_SHEET_V4=1 (Task X, PLAN.md 4k addendum 5, THEORY v4): Growth is R1 to
    // exhaustion and the label (the takes, with no S, M, D-edge, D-face or R-dip: the gates of
    // V3 and R1ROUNDS), then ONE sweep of rule T* (below, after the R2/R1 alternation), then the
    // label again (a whole-front drain, as V3 after its plane cuts). The split step also bisects
    // the longest edge of each tet of kind (ii) (v3_kind() == 2); not kind (i). No certificate,
    // release pass, plane cut or rule K. Why: v3's label breaks precondition (C) and its plane
    // cuts made more uncertified tets than they removed (PORT.md section 30).
    std::function<bool(const T4&)> v3_no_tip; // assigned after KEEP's tests (below)
    // Change A2 (12-23, code_A/plan_A.txt section 3; the switches and the rules at cu_on): the cut
    // rules' tests and splits, read by the take's cut phase, by KEEP (keep_breaks()), by Rule F's
    // list and by the round's CUTS1 line. One band (cu_on's start check): delta = deltas[0], tau
    // = vtols[0] (x5_c()'s class), max_tol = tols[0], the search window eps = 1e-3 tols0[0] as
    // e12_edge_max()'s and edge_min()'s. Every test reads the simplex's vertices and f alone,
    // nothing of the labels, so a test at a pop of Rule F's list is the test at its append
    // (plan_A.txt section 3a).
    // CUTS1's counters, per round. Those that must read 0 mark where the code differs from
    // main.tex: nopoint (a clause applies, no point found passes its test: the rule says "cut at
    // such a point", the code cannot), undec (U11), off (the new vertex, at the position the split
    // gave it, misses the clause's bound), again (U18: KEEP lets a cut come back).
    struct CuStats
    {
        std::array<size_t, 6> split{}, nopoint{}; // by clause: 1 R1, 2 X, 3 D, 4 TF, 5 DF
        size_t undec_e = 0, undec_f = 0, off = 0, again = 0;
        size_t tracked = 0, box = 0; // triangle splits of tracked, bounding-box triangles (U12)
        size_t ended = 0; // takes ended by (C) broken after a split (plan_A.txt section 3g)
        size_t rel = 0, rel_tau = 0; // give-ups; their root cuts with |f - delta| > tau'
        size_t pops = 0, end_splits = 0; // Rule F: pops; splits at queue1's end
        size_t keep = 0; // remeshing operations KEEP refused by the rules
    } cus;
    // Per round: a simplex counted once per counter (by its corners' positions, sorted).
    std::set<std::pair<int, std::vector<double>>> cu_seen;
    const auto cu_key = [&](std::vector<size_t> vs) {
        std::vector<std::array<double, 3>> ps;
        for (const size_t v : vs) ps.push_back({{P(v)[0], P(v)[1], P(v)[2]}});
        std::sort(ps.begin(), ps.end());
        std::vector<double> k;
        for (const auto& p : ps) k.insert(k.end(), p.begin(), p.end());
        return k;
    };
    const auto cu_once = [&](const int what, const std::vector<size_t>& vs) {
        return cu_seen.emplace(what, cu_key(vs)).second;
    };
    // A bound read in doubles, moved outward by 1e-12 relative: the closed tests drop a piece only
    // when its bound is strictly past the threshold, and rounding must not move a bound at the
    // threshold past it.
    const auto cu_up = [](const double x) { return x + 1e-12 * std::abs(x); };
    const auto cu_dn = [](const double x) { return x - 1e-12 * std::abs(x); };
    // The closed test of X (hi) or D (!hi) on edge e (sorted): cu_seg_search()'s ans and the
    // extreme point's t from e[0]. Settled first, with no entry kept, by f's 1-Lipschitz bound
    // (hi: (f_a + f_b + L) / 2; !hi: (f_a + f_b - L) / 2) and, hi, the two-line bound
    // (two_line_bound(), which is max(f_a, f_b) when both ends have one nearest piece), !hi, Task
    // H's bound (no_dip_4f()); the searched answers are kept by the ends' positions and the
    // threshold. The search's bounds: hi, (g0 + g1 + h) / 2; !hi, dip_lb() (both as the present
    // searches').
    struct CuE
    {
        int ans = 0;
        double t = 0.;
    };
    std::array<std::map<std::array<double, 7>, CuE>, 2> cu_e_memo;
    const auto cu_edge_eval = [&](const E2& e, const bool hi) -> CuE {
        const double dk = deltas[0], mt = tols[0], eps = 1e-3 * tols0[0];
        const double thr = hi ? dk + mt : dk - mt;
        const Vector3d A = P(e[0]), B = P(e[1]);
        const double fa = dist(e[0]), fb = dist(e[1]), L = (B - A).norm();
        if (hi ? cu_up((fa + fb + L) / 2.) < thr
               : cu_dn((fa + fb - L) / 2.) > thr || no_dip_4f(std::min(fa, fb), L, 0.25, thr))
            return {};
        auto& memo = cu_e_memo[hi ? 0 : 1];
        const std::array<double, 7> key{{A[0], A[1], A[2], B[0], B[1], B[2], thr}};
        if (const auto it = memo.find(key); it != memo.end()) return it->second;
        bool maybe = true;
        if (hi) {
            const auto na = bx->nearest_pieces(A, 1e-9), nbp = bx->nearest_pieces(B, 1e-9);
            if (!na.empty() && !nbp.empty())
                maybe = cu_up(two_line_bound(
                            A,
                            B,
                            na[0].second,
                            na[0].first,
                            nbp[0].second,
                            nbp[0].first)) >= thr;
        }
        CuE r;
        if (maybe) {
            const auto f_at = [&](const double t) {
                return dist_k(0, Vector3d(A + (t / L) * (B - A)));
            };
            const CuSeg q = hi ? cu_seg_search(
                                     f_at,
                                     [&](const double g0, const double g1, const double h) {
                                         return cu_up((g0 + g1 + h) / 2.);
                                     },
                                     L,
                                     fa,
                                     fb,
                                     thr,
                                     eps,
                                     20000)
                               : cu_seg_search(
                                     [&](const double t) { return -f_at(t); },
                                     [&](const double g0, const double g1, const double h) {
                                         return -cu_dn(dip_lb(-g0, -g1, h));
                                     },
                                     L,
                                     -fa,
                                     -fb,
                                     -thr,
                                     eps,
                                     20000);
            r = {q.ans, q.t};
        }
        return memo.emplace(key, r).first->second;
    };
    // TF's closed test on triangle pf: 1 a point `at` with f >= thr, 0 none, 2 undecided. As
    // cu_seg_search() on a triangle: max_distance() (cmax()) is exact unless rule (a) gives it
    // and never below the true max (ExactBandIntegral.hpp, max_distance()), so a piece whose max
    // is below thr is dropped; f read at a piece's max point (or a corner) at or above thr is the
    // witness; a rule-(a) piece is quartered, the largest max first; an exact max at thr whose
    // point reads below it, a piece of diameter 2 eps or less, or a piece past 256 reads of the
    // max (a bound on one triangle's cost; the triangle is then counted undecided) is left open.
    const auto cu_tri_hi = [&](const std::array<Vector3d, 3>& pf0, const double thr, Vector3d& at) {
        const double eps = 1e-3 * tols0[0];
        struct Pc
        {
            double ub;
            std::array<Vector3d, 3> pf;
            Vector3d at;
            bool ra;
            bool operator<(const Pc& o) const { return ub < o.ub; }
        };
        std::priority_queue<Pc> q;
        size_t reads = 0;
        const auto push = [&](const std::array<Vector3d, 3>& pf) {
            ExactBandIntegral::MaxInfo info;
            const double mx = cmax(pf, &info);
            ++reads;
            if (cu_up(mx) >= thr) q.push({cu_up(mx), pf, info.at, info.rule_a});
        };
        push(pf0);
        bool open = false;
        while (!q.empty()) {
            const Pc c = q.top();
            q.pop();
            if (dist_k(0, c.at) >= thr) {
                at = c.at;
                return 1;
            }
            if (!c.ra) {
                open = true;
                continue;
            }
            for (const Vector3d& x : c.pf)
                if (dist_k(0, x) >= thr) {
                    at = x;
                    return 1;
                }
            double diam = 0.;
            for (size_t i = 0; i < 3; ++i)
                diam = std::max(diam, (c.pf[i] - c.pf[(i + 1) % 3]).norm());
            if (diam <= 2. * eps || reads + 4 > 256) {
                open = true;
                continue;
            }
            const Vector3d m01 = 0.5 * (c.pf[0] + c.pf[1]), m12 = 0.5 * (c.pf[1] + c.pf[2]),
                           m20 = 0.5 * (c.pf[2] + c.pf[0]);
            push({{c.pf[0], m01, m20}});
            push({{m01, c.pf[1], m12}});
            push({{m20, m12, c.pf[2]}});
            push({{m01, m12, m20}});
        }
        return open ? 2 : 0;
    };
    // TF's (hi) and DF's (!hi) closed test on triangle f (sorted): ans 1, 0, 2 as cu_tri_hi(), and
    // the point (has: TF's `at`, DF's weights w; DF can apply with no point, then has is false).
    // Settled first, with no entry kept, by f's 1-Lipschitz bound (every point of a triangle is
    // within its longest edge / sqrt(3) of a corner) and, !hi, Task H's bound; then, hi, one
    // nearest piece at the three corners (f <= d_T, convex, so f <= the corners' max < thr: the
    // corners are not beyond), else cu_tri_hi(); !hi, the envelope's distance from the triangle
    // (dipq_min(), the exit's query: exact, a point of the triangle within thr of the input iff
    // it is at most thr), then face_min()'s lowest point. Kept by the corners' positions and thr.
    struct CuT
    {
        int ans = 0;
        bool has = false;
        Vector3d at = Vector3d::Zero();
        std::array<double, 3> w{};
    };
    std::array<std::map<std::array<double, 10>, CuT>, 2> cu_t_memo;
    std::function<double(const std::array<Vector3d, 3>&, double)> cu_dipq; // after dipq_min()
    const auto cu_tri_eval = [&](const F3& f, const bool hi) -> CuT {
        const double dk = deltas[0], mt = tols[0];
        const double thr = hi ? dk + mt : dk - mt;
        const std::array<Vector3d, 3> pf{{P(f[0]), P(f[1]), P(f[2])}};
        double fmin = std::numeric_limits<double>::infinity(), fmax = 0., lm = 0.;
        for (size_t i = 0; i < 3; ++i) {
            fmin = std::min(fmin, dist(f[i]));
            fmax = std::max(fmax, dist(f[i]));
            lm = std::max(lm, (pf[i] - pf[(i + 1) % 3]).norm());
        }
        if (hi ? cu_up(fmax + lm / std::sqrt(3.)) < thr
               : cu_dn(fmin - lm / std::sqrt(3.)) > thr || no_dip_4f(fmin, lm, 1. / 3., thr))
            return {};
        auto& memo = cu_t_memo[hi ? 0 : 1];
        std::array<double, 10> key{};
        for (size_t i = 0; i < 3; ++i)
            for (int c = 0; c < 3; ++c) key[3 * i + size_t(c)] = pf[i][c];
        key[9] = thr;
        if (const auto it = memo.find(key); it != memo.end()) return it->second;
        CuT r;
        if (hi) {
            const auto n0 = bx->nearest_pieces(pf[0], 1e-9), n1 = bx->nearest_pieces(pf[1], 1e-9),
                       n2 = bx->nearest_pieces(pf[2], 1e-9);
            const bool one = !n0.empty() && !n1.empty() && !n2.empty() &&
                             n0[0].second == n1[0].second && n1[0].second == n2[0].second;
            if (!(one && fmax < thr)) r.ans = cu_tri_hi(pf, thr, r.at);
            r.has = r.ans == 1;
        } else if (!(cu_dipq(pf, thr) > thr)) {
            r.ans = 1;
            const FMin m = face_min(0, pf, thr);
            r.has = m.found && m.best <= thr;
            r.w = m.w;
        }
        return memo.emplace(key, r).first->second;
    };
    // The clause that applies to edge e and triangle f (sorted), cu_edge_clause() and
    // cu_face_clause() on the tests above; -1 undecided (counted once per round).
    const auto cu_eclause = [&](const E2& e) {
        const int c = cu_edge_clause(
            x5_c(e[0]),
            x5_c(e[1]),
            [&] { return cu_edge_eval(e, true).ans; },
            [&] { return cu_edge_eval(e, false).ans; });
        if (c < 0 && cu_once(0, {e[0], e[1]})) ++cus.undec_e;
        return c;
    };
    const auto cu_fclause = [&](const F3& f) {
        const auto es = edges_of_face(f);
        const int c = cu_face_clause(
            {{x5_c(f[0]), x5_c(f[1]), x5_c(f[2])}},
            [&](const int i) { return cu_edge_eval(es[size_t(i)], true).ans; },
            [&](const int i) { return cu_edge_eval(es[size_t(i)], false).ans; },
            [&] { return cu_tri_eval(f, true).ans; },
            [&] { return cu_tri_eval(f, false).ans; });
        if (c < 0 && cu_once(1, {f[0], f[1], f[2]})) ++cus.undec_f;
        return c;
    };
    // Whether f at a split point passes clause c's bound: R1 |f - delta| <= tau' (the constant of
    // the cut rules, fixed for the run), X and TF f >= delta + max_tol, D and DF f <= delta -
    // max_tol.
    const auto cu_point_ok = [&](const int c, const double fx) {
        const double dk = deltas[0], mt = tols[0];
        if (c == 1) return std::abs(fx - dk) <= m_offset_params.t_ops_grow_tau_prime;
        return c == 2 || c == 4 ? fx >= dk + mt : fx <= dk - mt;
    };
    // The cuts. The point, checked at the position the split gives the new vertex: an edge at
    // from + fr (to - from), the TSplit's double point (EdgeSplittingTet.cpp; R1 from the inside
    // end at e12_root()'s root, X and D at the search's extreme point); a triangle at the exact
    // point of weights w (TF's `at` in the triangle's plane, DF's face_min() weights; clamped to
    // 1e-9 as face_split_w()), the vertex then placed there exactly, so it lies on the triangle
    // and inverts no child. No point passes: nothing is split (counted). A tracked or box triangle
    // is split as any (U12): split_face_after() gives the pieces the face's tags with their
    // orientation and the new vertex the corners' common box faces, keep_order() its vertex
    // order; cu_tc_state() checks the complexes per round.
    std::map<std::vector<double>, int> cu_cut_round; // the run: each cut simplex, its last round
    const auto cu_note = [&](const std::vector<size_t>& vs, const int c) {
        const auto [it, fresh] = cu_cut_round.emplace(cu_key(vs), round);
        if (!fresh && it->second < round) ++cus.again;
        it->second = round;
        ++cus.split[size_t(c)];
    };
    const auto cu_split_e = [&](const E2& e, const int c) {
        size_t from = e[0], to = e[1];
        double t;
        if (c == 1) {
            if (x5_c(e[0]) > 0) std::swap(from, to);
            const double dk = deltas[0];
            t = e12_root(0, P(from), P(to), dist(from) - dk, dist(to) - dk, dk);
        } else
            t = cu_edge_eval(e, c == 2).t;
        const Rational fr = Rational(t) / Rational((P(to) - P(from)).norm());
        if (!(fr > Rational(0.) && fr < Rational(1.)) ||
            !cu_point_ok(c, dist_k(0, Vector3d(P(from) + fr.to_double() * (P(to) - P(from)))))) {
            if (cu_once(10 + c, {e[0], e[1]})) ++cus.nopoint[size_t(c)];
            return size_t(-1);
        }
        cu_note({e[0], e[1]}, c);
        cut_kind = c == 1 ? 17 : (c == 2 ? 20 : 22);
        const size_t m = vert_capacity();
        split_mid(from, to, &fr);
        if (!cu_point_ok(c, dist(m))) ++cus.off;
        return m;
    };
    const auto cu_split_f = [&](const F3& f, const int c) {
        const CuT r = cu_tri_eval(f, c == 4);
        std::array<double, 3> w = r.w;
        if (c == 4) { // `at` in the triangle's plane, by least squares
            const Vector3d p0 = P(f[0]), u = P(f[1]) - p0, v = P(f[2]) - p0, d = r.at - p0;
            const double uu = u.dot(u), uv = u.dot(v), vv = v.dot(v), du = d.dot(u), dv = d.dot(v),
                         den = uu * vv - uv * uv;
            const double b = (vv * du - uv * dv) / den, g = (uu * dv - uv * du) / den;
            w = {{1. - b - g, b, g}};
        }
        bool ok = r.has;
        for (double& x : w) {
            ok = ok && std::isfinite(x);
            x = std::max(x, 1e-9);
        }
        Vector3r q;
        if (ok) {
            const Rational W0(w[0]), W1(w[1]), W2(w[2]);
            const Rational Ws = W0 + W1 + W2;
            const auto& p0 = m_vertex_attribute[f[0]].pos();
            const auto& p1 = m_vertex_attribute[f[1]].pos();
            const auto& p2 = m_vertex_attribute[f[2]].pos();
            for (int i = 0; i < 3; ++i) q[i] = (W0 * p0[i] + W1 * p1[i] + W2 * p2[i]) / Ws;
            ok = cu_point_ok(c, dist_k(0, to_double(q)));
        }
        if (!ok) {
            if (cu_once(10 + c, {f[0], f[1], f[2]})) ++cus.nopoint[size_t(c)];
            return size_t(-1);
        }
        cu_note({f[0], f[1], f[2]}, c);
        if (feature_dim[size_t(feature_f(f))] != 3) ++cus.tracked;
        if (!wmtk::set_intersection(
                 wmtk::set_intersection(
                     m_vertex_attribute[f[0]].on_bbox_faces,
                     m_vertex_attribute[f[1]].on_bbox_faces),
                 m_vertex_attribute[f[2]].on_bbox_faces)
                 .empty())
            ++cus.box;
        cut_kind = c == 4 ? 21 : 23;
        const size_t m = vert_capacity();
        split_face_c(f);
        set_exact_vertex_position(m, q);
        if (!cu_point_ok(c, dist(m))) ++cus.off;
        return m;
    };
    // The cut of the offset step at s; the cuts made. main.tex, sec:offset, Cut: "It cuts the
    // faces of dimension 1 to d - 1 of the d-simplices at s and of the d-simplices at the vertices
    // that its cuts made, whether in O or not, by the cut rules below, in passes: each pass lists,
    // at its start and lower dimensions first, the faces to which a rule applies while the same
    // rule applies to none of their faces, and cuts each that is still in the mesh; the passes
    // repeat until no rule applies to such a face." cu_fclause() applies a rule to a triangle only
    // when the same rule applies to none of its edges. A face listed at a pass's start and still in
    // the mesh is unchanged, so the rule still applies when it is cut. As 2D's cr_at(). after(m)
    // runs after each split; true ends the step (ended).
    const auto cu_star =
        [&](const size_t s, const std::function<bool(size_t)>& after, bool& ended) -> size_t {
        std::vector<size_t> at{s}; // s and the vertices that the step's cuts made
        size_t made = 0;
        for (int pass = 1;; ++pass) {
            std::vector<E2> es;
            std::vector<F3> fs;
            for (const size_t v : at)
                for (const size_t t : tids_at(v)) {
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
                if (const int c = cu_eclause(e); c > 0) le.emplace_back(e, c);
            for (const F3& f : fs)
                if (const int c = cu_fclause(f); c > 0) lf.emplace_back(f, c);
            if (le.empty() && lf.empty()) return made;
            size_t pass_made = 0;
            const auto done = [&](const size_t m) {
                ++made;
                ++pass_made;
                at.push_back(m);
                ended = after(m);
                return ended;
            };
            for (const auto& [e, c] : le) {
                if (!edge_exists(e[0], e[1])) continue;
                const size_t m = cu_split_e(e, c);
                if (m != size_t(-1) && done(m)) return made;
            }
            for (const auto& [f, c] : lf) {
                if (tids_at_face(f).empty()) continue;
                const size_t m = cu_split_f(f, c);
                if (m != size_t(-1) && done(m)) return made;
            }
            if (pass_made == 0) return made; // every listed face found no point (counted)
            if (pass >= 1000)
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: the cut at {} made a cut in each of 1000 passes (a "
                    "cycle)",
                    s);
        }
    };
    // Rule F (WMTK_GROW_CUTS_FAIR=1, comment at cu_fair): the list, an edge stored as (a, b, -1).
    // cu_push() appends the edges, then the triangles, of tets tids that are not in it yet;
    // cu_drain() pops until it is empty (after(m) true ends it, ended), skipping a simplex no
    // longer in the mesh, and returns its splits.
    std::deque<std::array<size_t, 3>> cu_q;
    // Label L is applied after the takes (v3_release in the round, below), not inside the take.
    // MEASURED, two builds refused: (1) the label in the claim loop (runs/YH_t33): an uncertified
    // tet stays unclaimed while its faces enter O through its claimed neighbours, so every take at
    // one of its corners broke (C) and the gap cut halved it again: 783440 tets, 68949 R1 and
    // 89218 gap cuts in 44 s of round 1 (#1253: 1074 R1 cuts in all of round 1); (2) the same tet
    // also forbidden to the take (forb_t(); runs/YH2_t33): 557203 tets, 46781 R1 and 77843 gap
    // cuts in 44 s; R1 pass 1 already made 2294 cuts and 772 restore candidates (arm A1: 1074, 0).
    // The take at front vertex s of band k; modes as 2D's (TAKE_CHECK: nothing happens; whether a
    // simplex of St(s) breaks (C) with size >= l_k).
    // TAKE_GAP (WMTK_GROW_GAP_GIVEUP): the gap cut at s alone, then the take ends.
    // TAKE_ALL: the batch path's mode (9523167344 removed the path and the mode), kept for
    // the line's switch paths that call take() with it.
    enum TakeMode { TAKE_ALL, TAKE_NO_SPLIT, TAKE_RESTORED, TAKE_CHECK, TAKE_GAP };
    // The tets (C) is read on in TAKE_CHECK mode when not all of St(s): set by R3d's (C) check
    // around one vertex's reading (see there), null elsewhere.
    const std::vector<T4>* check_in = nullptr;
    // Log only: when set, a TAKE_CHECK that finds a breaking simplex writes whether one is through
    // s, and whether the gap cut would split an edge of O at s.
    std::array<bool, 2>* gap_look = nullptr;
    // Task X4, diagnostic only: when set, each TAKE_CHECK appends (s, breaking tet, its size, l_k).
    std::vector<std::tuple<size_t, T4, double, double>>* x4_br = nullptr;
    const auto take =
        [&](const size_t s,
            TakeStats& st,
            const TakeMode mode,
            std::vector<size_t>& claimed_vs,
            const int c1_side =
                0, // Task C1: 0 claims (O), 1 gives up (W); side 1 ends after the gap cut
            C1Side* side_out = nullptr) -> bool {
        if (mode != TAKE_CHECK) m_caller = 0;
        const int k = band_v(s);
        const auto within = [&](const size_t v) { return within_k(k, v); };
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
        // Task C1: the side's complex, O for claims, W for give-ups (W: the open tets with their
        // faces and the box boundary; no tags on the give-up side; a label-1 tet is never given
        // up).
        const auto inX_v = [&](const size_t v) { return c1_side == 0 ? inO_v(v) : c1_inW_v(v); };
        const auto inX_e = [&](const size_t a, const size_t b) {
            return c1_side == 0 ? inO_e(a, b) : c1_inW_e(a, b);
        };
        const auto inX_f = [&](const F3& f) { return c1_side == 0 ? inO_f(f) : c1_inW_f(f); };
        const auto inX_t = [&](const size_t tid) {
            return c1_side == 0 ? inO_t(tid) : m_tet_attribute[tid].label == 0;
        };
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
            return (c1_side == 0 && !allowed_vertex_k(k, v)) || (!self && inX_v(v) && !clst_o_v(v));
        };
        const auto forb_e = [&](const size_t a, const size_t b) {
            return (c1_side == 0 && !allowed_edge_k(k, a, b)) ||
                   (!self && inX_e(a, b) && !clst_o_e(a, b));
        };
        const auto forb_f = [&](const F3& f) {
            return (c1_side == 0 && !allowed_face_k(k, f)) || (!self && inX_f(f) && !clst_o_f(f));
        };
        const auto forb_t = [&](const size_t tid) {
            if (c1_side == 1)
                return m_tet_attribute[tid].label == 1 || (!self && inX_t(tid) && !has_s_t(tid));
            return !allowed_tet_k(k, tid) || (!self && inO_t(tid) && !has_s_t(tid));
        };
        // 12-15 night, exact: inside breaking() (no mesh change there) the link of s is
        // built once per call (its vertices, edges and faces, sorted), for breaking()'s answers
        // once per simplex of Cl St(s) (below).
        bool lk_built = false;
        std::vector<size_t> lk_v;
        std::vector<E2> lk_e;
        std::vector<F3> lk_f;
        const auto lk_build = [&]() {
            if (lk_built) return;
            lk_built = true;
            lk_v.clear();
            lk_e.clear();
            lk_f.clear();
            for (const size_t t : tids_at(s)) {
                const T4 vs = sorted_tet(t);
                F3 f;
                size_t j = 0;
                for (const size_t v : vs) {
                    if (v != s) f[j++] = v;
                }
                lk_f.push_back(f);
                lk_e.push_back(E2{{f[0], f[1]}});
                lk_e.push_back(E2{{f[0], f[2]}});
                lk_e.push_back(E2{{f[1], f[2]}});
                lk_v.insert(lk_v.end(), f.begin(), f.end());
            }
            std::sort(lk_v.begin(), lk_v.end());
            lk_v.erase(std::unique(lk_v.begin(), lk_v.end()), lk_v.end());
            std::sort(lk_e.begin(), lk_e.end());
            lk_e.erase(std::unique(lk_e.begin(), lk_e.end()), lk_e.end());
            std::sort(lk_f.begin(), lk_f.end());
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
        // Framework, precondition (C) whenever the contract is called (PRECONDITION_C.md), as
        // 2D's: the simplices that break it are the allowed simplices of St(s) with a forbidden
        // face: an edge (s, x), a face (s, x, y), a tet (s, x, y, z). s itself is not read as a
        // forbidden face (2D says why). "Smaller": the size is read on tets only, the diameter of
        // the largest ball inside the tet, 6 volume / surface area; a face or an edge of St(s) is
        // smaller than l_k when every tet holding it is (PROVISIONAL, the 3D form of 2D's inside
        // disk, 4 area / perimeter, read on triangles only, with an edge smaller when every
        // triangle holding it is; 2D says why the size is an inside ball and not the longest edge:
        // a tet long along a forbidden face or edge while its height goes to 0 keeps a long edge,
        // and a tet whose ball has diameter >= l_k has volume >= pi l_k^3 / 6, so passes are
        // bounded as 2D argues for areas, by the same argument, not checked). A face or an edge
        // carries no volume; a tet at it with a large inside ball holds its forbidden face too, so
        // it breaks (C) itself and its pass splits the face or edge; so no face or edge gets a
        // pass on its own (2D: the edges' own lengths kept the passes going, MEASURED there).
        // Returns the breaking tets with size >= l_k.
        const double l = l_term;
        struct Breaking
        {
            std::vector<T4> tets;
            std::vector<double> sizes; // each tet's, for pass_why
            // WMTK_GROW_GAP_ALLDIM: the x of the breaking edges (s, x), their far ends;
            // not `far`: <windows.h> defines it empty
            std::vector<size_t> far_ends;
            std::vector<E2> opp; // and the (x, y) of the breaking faces (s, x, y)
            double diam = 0; // the largest size among them
            size_t size() const { return tets.size() + far_ends.size() + opp.size(); }
        };
        const auto breaking_raw = [&]() {
            Breaking br;
            // 12-16 night, exact: forb_v, forb_e and forb_f answered once per simplex of
            // Cl St(s) in this call (nothing changes the mesh here), each kept by its place in the
            // link of s: a vertex other than s is in lk_v, an edge with s by its other end in lk_v,
            // one without s in lk_e, a face with s by its other two in lk_e, one without s in lk_f.
            // Each tet's tests run in the same order and stop at the same first true, so every
            // answer is the one read before. Why: each link edge is in two tets, each edge (s, v)
            // in about five, and a tet of St(s) without a forbidden face read all 13 each time.
            // MEASURED (macOS sample, n37 wall, round 1 R3b): breaking() 33% of the pass, forb_v
            // alone 20%.
            lk_build();
            std::vector<char> m_v(lk_v.size(), -1), m_sv(lk_v.size(), -1);
            std::vector<char> m_e(lk_e.size(), -1), m_se(lk_e.size(), -1), m_f(lk_f.size(), -1);
            const auto at_v = [&](const size_t v) {
                return size_t(std::lower_bound(lk_v.begin(), lk_v.end(), v) - lk_v.begin());
            };
            const auto at_e = [&](const E2& e) {
                return size_t(std::lower_bound(lk_e.begin(), lk_e.end(), e) - lk_e.begin());
            };
            const auto once = [](char& c, const auto& read) {
                if (c < 0) c = read() ? 1 : 0;
                return c != 0;
            };
            const auto d_v = [&](const size_t v) {
                return once(m_v[at_v(v)], [&] { return forb_v(v); });
            };
            const auto d_e = [&](const size_t a, const size_t b) { // a < b
                if (a == s || b == s)
                    return once(m_sv[at_v(a == s ? b : a)], [&] { return forb_e(a, b); });
                return once(m_e[at_e(E2{{a, b}})], [&] { return forb_e(a, b); });
            };
            const auto d_f = [&](const F3& f) { // sorted
                if (has_s(f)) {
                    E2 o;
                    size_t j = 0;
                    for (const size_t v : f) {
                        if (v != s) o[j++] = v;
                    }
                    return once(m_se[at_e(o)], [&] { return forb_f(f); });
                }
                const size_t i =
                    size_t(std::lower_bound(lk_f.begin(), lk_f.end(), f) - lk_f.begin());
                return once(m_f[i], [&] { return forb_f(f); });
            };
            // The inside ball's diameter: 6 V / A = |det(u, w, z)| / A, A the sum of the four
            // face areas.
            const auto ball = [&](const T4& vs) {
                const Vector3d u = P(vs[1]) - P(vs[0]), w = P(vs[2]) - P(vs[0]),
                               z = P(vs[3]) - P(vs[0]);
                double area = 0;
                for (const F3& f : faces_of(vs))
                    area += 0.5 * (P(f[1]) - P(f[0])).cross(P(f[2]) - P(f[0])).norm();
                return area > 0 ? std::abs(u.dot(w.cross(z))) / area : 0.0;
            };
            for (const size_t tid : tids_at(s)) {
                if (check_in != nullptr &&
                    std::find(check_in->begin(), check_in->end(), sorted_tet(tid)) ==
                        check_in->end())
                    continue;
                if (forb_t(tid)) continue;
                const T4 vs = sorted_tet(tid);
                bool forb_face = false;
                for (const size_t v : vs) forb_face = forb_face || (v != s && d_v(v));
                for (const auto& [a, b] : edges_of_tet(vs)) forb_face = forb_face || d_e(a, b);
                for (const F3& f : faces_of(vs)) forb_face = forb_face || d_f(f);
                if (!forb_face) continue;
                const double d = ball(vs);
                if (d < l) continue;
                br.tets.push_back(vs);
                br.sizes.push_back(d);
                br.diam = std::max(br.diam, d);
            }
            // WMTK_GROW_GAP_ALLDIM: B holds the allowed simplices of St(s) of every dimension with
            // a forbidden face (main.tex, sec:enforcement), so also the edges (s, x) with x
            // forbidden and the faces (s, x, y) with a forbidden vertex or edge. Their size: an
            // edge or a face is smaller than l_k when every tet holding it is, allowed or not
            // (sec:termination), so it is the largest inside ball among the tets at it. Failure
            // that motivated it: the comment above has the cut of a face or an edge come from a
            // tet at it, but when all tets at it are forbidden none is in B, and the simplex
            // breaks the pre-condition for ever (2D: s = (0,0), x = (1,0), y = (0,1), the triangle
            // and x forbidden, the edge (s, x) allowed: a curve through a forbidden region to a
            // forbidden point). A gap cut halves the simplex and the tets at it at s, so its size
            // falls below l_k.
            if (c1_side == 0) {
                const auto size_at = [&](const size_t x, const size_t y) { // y == s: the edge
                    double r = 0;
                    for (const size_t tid : tids_at(s)) {
                        const T4 vs = sorted_tet(tid);
                        if (std::find(vs.begin(), vs.end(), x) == vs.end() ||
                            std::find(vs.begin(), vs.end(), y) == vs.end())
                            continue;
                        r = std::max(r, ball(vs));
                    }
                    return r;
                };
                for (const size_t x : lk_v) {
                    if (!d_v(x) || d_e(std::min(s, x), std::max(s, x))) continue;
                    const double d = size_at(x, s);
                    if (d < l) continue;
                    br.far_ends.push_back(x);
                    br.diam = std::max(br.diam, d);
                }
                for (const auto& [x, y] : lk_e) {
                    if (!(d_v(x) || d_v(y) || d_e(x, y) || d_e(std::min(s, x), std::max(s, x)) ||
                          d_e(std::min(s, y), std::max(s, y))) ||
                        d_f(fkey({{s, x, y}})))
                        continue;
                    const double d = size_at(x, y);
                    if (d < l) continue;
                    br.opp.push_back({{x, y}});
                    br.diam = std::max(br.diam, d);
                }
            }
            return br;
        };
        const auto breaking = [&]() {
            lk_built = false;
            return breaking_raw();
        };
        // Framework, restoring (C), as 2D's: if a tet breaks (C) with size >= l_k, those tets get
        // ONE gap cut (below). Not repeated. A split of a link edge splits every tet around it,
        // which is why a batch's closed stars are disjoint.
        {
            const Breaking br = breaking();
            if (mode == TAKE_CHECK && x4_br)
                for (size_t i = 0; i < br.tets.size(); ++i)
                    x4_br->push_back({s, br.tets[i], br.sizes[i], l});
            if (mode == TAKE_CHECK && gap_look != nullptr) { // log only
                // the (s, w) the cut splits
                std::set<size_t> cut(br.far_ends.begin(), br.far_ends.end());
                const auto look = [&](const std::vector<size_t>& vs) { // the simplex's link part
                    bool through = false;
                    for (const size_t x : vs) through = through || forb_e(s, x);
                    for (size_t i = 0; i < vs.size(); ++i)
                        for (size_t j = i + 1; j < vs.size() && vs.size() == 3; ++j)
                            through = through || forb_f(fkey({{s, vs[i], vs[j]}}));
                    (*gap_look)[0] = (*gap_look)[0] || through;
                    if (through) cut.insert(vs.begin(), vs.end());
                    for (const size_t x : vs)
                        if (forb_v(x)) cut.insert(x);
                    for (size_t i = 0; i < vs.size(); ++i)
                        for (size_t j = i + 1; j < vs.size(); ++j)
                            if (forb_e(vs[i], vs[j])) cut.insert({vs[i], vs[j]});
                    if (vs.size() == 3 && forb_f({{vs[0], vs[1], vs[2]}}))
                        cut.insert(vs.begin(), vs.end());
                };
                for (const T4& t : br.tets) {
                    std::vector<size_t> vs;
                    for (const size_t x : t)
                        if (x != s) vs.push_back(x);
                    look(vs);
                }
                for (const E2& e : br.opp) look({e[0], e[1]});
                for (const size_t w : cut) (*gap_look)[1] = (*gap_look)[1] || inO_e(s, w);
            }
            if (mode == TAKE_CHECK) return br.size() > 0;
            if (br.size() > 0 && mode == TAKE_NO_SPLIT) {
                return false;
            }
            if (br.size() > 0 && (c1_side == 0)) { // Task C1: the give-up side cuts under
                                                   // WMTK_GROW_DISC_GAP; C3: not when evaluating
                std::vector<bool> at_s(br.tets.size(), false);
                for (size_t i = 0; i < br.tets.size(); ++i) {
                    const T4& vs = br.tets[i];
                    bool cfg = false;
                    for (const size_t v : vs) cfg = cfg || (v != s && !allowed_vertex_k(k, v));
                    for (const auto& [a, b] : edges_of_tet(vs))
                        cfg = cfg || !allowed_edge_k(k, a, b);
                    for (const F3& f : faces_of(vs)) cfg = cfg || !allowed_face_k(k, f);
                    ++(cfg ? pass_why.by_config : pass_why.self_only);
                    for (const auto& [a, b] : edges_of_tet(vs))
                        at_s[i] = at_s[i] || ((a == s || b == s) && forb_e(a, b));
                    for (const F3& f : faces_of(vs)) at_s[i] = at_s[i] || (has_s(f) && forb_f(f));
                    pass_why.at_s += at_s[i];
                    const double r = br.sizes[i] / l;
                    ++pass_why.by_size[r < 2 ? 0 : r < 4 ? 1 : r < 8 ? 2 : r < 16 ? 3 : 4];
                }
                // The gap cut (12-14; the only path since 12-17, before it env WMTK_GROW_GAP_CUT=1;
                // Uday 12-15: "edit the gap-cut step to just bisect, instead of use l explicitly"):
                // edges of the breaking tets split once each, at their midpoints, collected before
                // the cuts:
                //  - of a breaking tet with a forbidden edge or face at s, every edge (s, w);
                //  - of one without, (s, w) only for w a vertex of a forbidden simplex of the tet.
                //    Its pieces at s then hold no forbidden simplex, as with every edge cut (each
                //    forbidden simplex off s has all its vertices cut away from s). Why not every
                //    edge: the cut of every edge also bisects the edges from s to its fellow front
                //    vertices, refining the front itself at each halving. MEASURED (n60, r2_c):
                //    round 1's gap cut 63,434 edge splits, the contact surface refined to about
                //    l_k;
                //  - every edge not at s, not forbidden, with a forbidden end (Uday: "Gap cut also
                //    bisects x-y"). Why: without it the cuts at s halve only toward the forbidden
                //    vertex x and never cut (x, y) (2D, MEASURED there).
                // A tet with a forbidden edge or face at s keeps it in every piece at s, so no
                // piece of it at s is ever in D(s); each take halves its piece at s. Each edge is
                // cut at a point of its own, so the tets sharing it agree. Why the gap cut and not
                // the derived pass (the path before 12-17: each breaking tet split at its centroid,
                // then every face of them at its centroid, then every edge of them at its midpoint,
                // each face and edge once): MEASURED (r2_sphere_convex c_in, no remeshing), the
                // derived pass split 11234 tets, 79% of them in their last halving (1-2 l_k), each
                // halving 4-5 times as many as the one before: it refines the whole contact to l_k,
                // where only the distance to it matters. Why the midpoint and not the cut at
                // min(l_k / 2, |s w| / 2) from w (from s at a tet with a forbidden simplex at s),
                // the first form: MEASURED (the 28 cases, runs3d_grow_12-14, s9all_off and
                // s9all_on), all converge, but with remeshing the worst AMIPS of the last remesh
                // rises from 35-95 to 5117-19350 in every case that restores (C): the cut at
                // l_k / 2 from w leaves pieces next to w as thin as l_k / 2 and as wide as the tet
                // (TOpsGrow2d.cpp traces the same in 2D).
                std::set<size_t> ws;
                for (size_t i = 0; i < br.tets.size(); ++i) {
                    const T4& t4 = br.tets[i];
                    // The vertices of the tet's forbidden simplices off s.
                    std::set<size_t> wf;
                    if (!at_s[i]) {
                        for (const size_t w : t4)
                            if (w != s && forb_v(w)) wf.insert(w);
                        for (const auto& [a, b] : edges_of_tet(t4))
                            if (a != s && b != s && forb_e(a, b)) wf.insert({a, b});
                        for (const F3& f : faces_of(t4))
                            if (!has_s(f) && forb_f(f)) wf.insert(f.begin(), f.end());
                    }
                    for (const size_t w : t4) {
                        if (w == s) continue;
                        if (!at_s[i] && !wf.empty() && !wf.count(w)) continue;
                        ws.insert(w);
                    }
                }
                size_t cuts_made = 0;
                // The edges of the breaking tets not at s, not forbidden, with a forbidden end.
                std::set<E2> opp;
                for (const T4& t4 : br.tets) {
                    for (const auto& [a, b] : edges_of_tet(t4)) {
                        if (a == s || b == s || forb_e(a, b)) continue;
                        if (forb_v(a) || forb_v(b)) opp.insert(ekey(a, b));
                    }
                }
                // WMTK_GROW_GAP_ALLDIM: the breaking edges and faces at s, cut by the same rule,
                // the edges at s first (thm:enforcement); none unless the switch is set.
                const size_t ws_tets = ws.size(), opp_tets = opp.size();
                ws.insert(br.far_ends.begin(), br.far_ends.end());
                for (const auto& [x, y] : br.opp) {
                    const bool all = forb_e(s, x) || forb_e(s, y) || forb_e(x, y);
                    if (all || forb_v(x)) ws.insert(x);
                    if (all || forb_v(y)) ws.insert(y);
                    if (!forb_e(x, y) && (forb_v(x) || forb_v(y))) opp.insert(ekey(x, y));
                }
                gap_lo_e += br.far_ends.size();
                gap_lo_f += br.opp.size();
                gap_lo_cuts += ws.size() - ws_tets + opp.size() - opp_tets;
                for (const size_t w : ws) {
                    const double len = (P(w) - P(s)).norm();
                    const Rational from_s = Rational(0.5); // Task C1: =w, the give-up side
                    cut_kind = 9;
                    split_mid(s, w, &from_s);
                    ++cuts_made;
                }
                for (const auto& [a, b] : opp) {
                    const auto ring = get_one_ring_vids_for_vertex(a);
                    if (std::find(ring.begin(), ring.end(), b) == ring.end()) continue;
                    cut_kind = 10;
                    split_mid(a, b);
                    ++cuts_made;
                    ++gap_opp_cuts;
                }
                ++st.passes;
                st.split_e += cuts_made;
            }
        }
        if (mode == TAKE_GAP) return true;
        const Breaking left = breaking();
        if (c1_side == 1) { // Task C1: the give-up side ends here; release_at() applies rule B to
                            // the tets in D_W(s)
            if (side_out != nullptr) {
                side_out->breaking = left.size(); // Task C3
                const std::set<T4> thick(left.tets.begin(), left.tets.end());
                for (const size_t t : tids_at(s)) {
                    if (m_tet_attribute[t].label != 2) continue;
                    if (ds_t(t)) {
                        side_out->releasable.insert(t);
                        continue;
                    }
                    ++(thick.count(sorted_tet(t)) ? side_out->thick : side_out->thin);
                    continue;
                }
            }
            return true;
        }
        st.left += left.size();
        st.left_diam = std::max(st.left_diam, left.diam / l);
        if (mode == TAKE_RESTORED && left.size() > 0) {
            ++st.no_take;
            return true;
        }
        // c4w / c7w: the move or the cut of edge (a, b) at a + fr (b - a) (w_options(), above);
        // the moved vertex, or size_t(-1) for the cut. A move that breaks (C) at the take where
        // it held is undone and the next option tried.
        const auto w_try = [&](const size_t a, const size_t b, const Rational& fr, const int site) {
            if (!rs_w) return size_t(-1);
            Vector3d p;
            for (const auto& [w, who] : w_options(k, a, b, fr, p, site)) {
                if (who < 0) break;
                const size_t v = who == 0 ? a : b;
                const WSaved saved = w_move(v, p);
                if (left.size() == 0 && breaking().size() > 0) {
                    w_undo(v, saved);
                    ++wsx.c_undone;
                    continue;
                }
                // EXPERIMENTAL env WMTK_GROW_WARP_HOLD=1 (12-19 morning): every edge of O at v
                // marched again at v's new place (h_search(), the claim's own edge test); one
                // with a sample past delta + tol undoes the move. Why: the claim marched those
                // edges with v where it was; input1_in under c4wc, after round 1's growth, 19
                // band edges past delta + tol (the largest 28.6 tol), none under c4s.
                ++wsx.warps[size_t(site)];
                return v;
            }
            ++wsx.cuts[size_t(site)];
            return size_t(-1);
        };
        // Contract, the metric cut. As 2D's: each edge of D(s) from s, not in O, whose far end is
        // past the level set, split where f_k crosses delta_k; after each cut, (C) checked (the
        // cut keeps it, PROVEN; a breaking simplex with size >= l_k throws).
        const double dk = deltas[size_t(k)],
                     tk =
                         tols[size_t(k)] /* Task E3: the take's triggers at the volume tolerance */,
                     tk0 = tols0[size_t(k)] /* Task E3: vertex tests and precision */;
        // The claim's vertex test (WMTK_GROW_E12_CLAIM=delta: f <= delta, the model's).
        const auto claim_v = [&](const size_t v) { return within(v); };
        if (within(s) &&
            false) { // WMTK_GROW_CLEAVE, WMTK_GROW_CUT=e12 / sheet: no contract cut in a take
            // Step 6 S2: the edges (s, x) to an x inside or past the level set are traced (before
            // step 6, only those to an x past it). PROVISIONAL (Q1): an x on the level set is not
            // traced, the edge joins unsplit (the 12-10 rule and label growth's). PROVISIONAL (Q2):
            // s on the level set traces nothing; its trace stops at t = 0, so the fraction test
            // below cuts no edge, and its cells join by the vertex test. MEASURED 12-17
            // (checkpoint 4 settings, max_rounds 10; the step's log, since removed): edges between
            // inside vertices with an interior root, which the claim took whole before S2, in
            // r10_sphere_convex_d_in (3) and two_segments (2) of the 8 3D cases and m6 (4) of the
            // 65 2D cases; S2 changed only those 3 cases (m6: 3 rounds instead of 12). The roots Q1
            // and Q2 leave unsplit, (d) 733 and (e) 221 in 3D: all but 2 lie within 1 tol of the
            // level set up to the end (sampled at tol / 10), though 28% and 40% lie more than l_k
            // from it.
            for (const size_t x : link(s)) {
                // The cuts of edge (s, x): each a fraction from the vertex the cut before made
                // (s for the first), toward x. One cut but under WMTK_GROW_ROOT_SEARCH's zone cut.
                std::vector<Rational> cuts;
                SSplit r1_sim; // c4v / c7v: R1's root cut as simulated
                if (rs_h) {
                    // WMTK_GROW_ROOT_SEARCH=h, R1: every edge (s, x) not in O and in D(s), cut at
                    // its first root (h_search()), on delta.
                    if (inO_e(s, x) || !ds_e(s, x)) continue;
                    const HSearch r = h_search(k, P(s), P(x), false, 0);
                    ++hsx.r1_edges;
                    hsx.r1_steps += r.steps;
                    if (!r.root) continue;
                    if (rs_c3 && spacing_near(
                                     Vector3d(P(s) + r.t_root * ((P(x) - P(s)) / r.len)),
                                     star_e_verts(s, x),
                                     tk0,
                                     0)) {
                        ++csx.c3_ref_r1;
                        continue;
                    }
                    if (rs_cv) {
                        ++vsx.checks[0];
                        r1_sim = valid_cut(s, x, Rational(r.t_root) / Rational(r.len));
                        if (!r1_sim.ok) {
                            ++vsx.refused[0];
                            continue;
                        }
                    }
                    cuts.push_back(Rational(r.t_root) / Rational(r.len));
                    ++hsx.r1_cuts;
                    hsx.root_gap_min =
                        std::min(hsx.root_gap_min, std::min(r.t_root, r.len - r.t_root));
                } else if (rs_r1) {
                    // WMTK_GROW_ROOT_SEARCH, R1: every edge (s, x) not in O and in D(s) is
                    // searched from s (edge_search()), no skip by f(s) or f(x).
                    if (inO_e(s, x) || !ds_e(s, x)) continue;
                    EdgeSearch r = edge_search(k, P(s), P(x), true);
                    ++rsx.r1_edges;
                    const bool s_ls = std::abs(f_band(k, s) - dk) <= tk0;
                    const bool x_ls = std::abs(f_band(k, x) - dk) <= tk0;
                    if (r.root) {
                        cuts.push_back(r.fraction);
                        ++rsx.r1_cuts;
                        if (s_ls)
                            ++rsx.r1_cuts_s_ls;
                        else if (x_ls)
                            ++rsx.r1_cuts_x_ls;
                    } else if (s_ls && x_ls && (r.past || r.below) && !(r.len < l)) {
                        double t_prev = 0.;
                        for (const auto& [t, side] : zone_points(k, P(s), P(x), r)) {
                            cuts.push_back(Rational(t - t_prev) / Rational(r.len - t_prev));
                            t_prev = t;
                            ++(side > 0 ? rsx.r1_zone_past : rsx.r1_zone_dip);
                        }
                    }
                    rsx.r1_steps += r.steps;
                } else {
                    // 12-16 night, exact: within(x), a distance, read first (the three
                    // are reads; their order changes no answer).
                    if (std::abs(f_band(k, x) - dk) <= tk0 || inO_e(s, x) || !ds_e(s, x)) continue;
                    Vector3d p;
                    size_t steps = 0;
                    Rational fraction;
                    const auto ts0 = std::chrono::steady_clock::now();
                    const bool found = sphere_trace_on_edge(
                        [&](const Vector3d& q) { return dist_k(k, q); },
                        deltas[size_t(k)],
                        P(s),
                        P(x),
                        p,
                        steps,
                        fraction);
                    off_search_s[0] +=
                        std::chrono::duration<double>(std::chrono::steady_clock::now() - ts0)
                            .count();
                    if (!found) continue;
                    cuts.push_back(fraction);
                }
                size_t from = s;
                for (const Rational& fraction : cuts) {
                    if (!(fraction > Rational(0)) || !(fraction < Rational(1))) continue;
                    if (rs_w && rs_h && w_try(from, x, fraction, 0) != size_t(-1)) continue;
                    cut_kind = 0;
                    from = split_from(from, x, fraction);
                    if (rs_cv) v_note(0, from, r1_sim.m);
                    ++st.cuts;
                    if (rs_h) {
                        hsx.root_g_max =
                            std::max(hsx.root_g_max, std::abs(f_band(k, from) - dk) / tk);
                        h_note(from);
                    }
                    if (left.size() > 0) continue;
                    const Breaking after = breaking();
                    if (after.size() > 0) {
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: the contract broke (C): the metric cut of "
                            "edge ({}, {}) of D(s) left {} simplices breaking (C) with size >= l_k "
                            "(the largest {:.4g} l_k) in the star of {}, where (C) held up to l_k "
                            "before the cut",
                            s,
                            x,
                            after.size(),
                            after.diam / l,
                            s);
                    }
                }
            }
            // Step 6 S3 (STEP6_PLAN.md section 4): the third edges of the
            // joining cells after the cuts (tets at s, faces at s of a surface, every vertex
            // within; their edges not at s), not in O (PROVISIONAL (Q3)), both ends inside
            // (PROVISIONAL (Q1)), in sorted order. Each is traced from both ends on the edge as it
            // is, and split at each interior root: at a from x, then at b from y if its point
            // lies strictly between that split and y (b < 1 - a; one split if b = 1 - a). One
            // pass, PROVEN by construction: a split vertex is on the level set, so no edge it ends
            // is traced again, and a split removes only its own edge. (C) checked after each, as
            // after a cut. A probe answers yes where a third edge would split (PROVISIONAL (Q10)).
            // MEASURED 12-17 (S2 on, the 8 cases): outputs change only where S0's (c) > 0
            // (double_sphere_through, r10_sphere_convex_a_in, r10_sphere_convex_d_in,
            // two_segments), 35 splits, all >= 0.5 l_k from the nearer end; (c) after the take 0;
            // rounds unchanged; worst AMIPS 36.5 -> 45.5 in r10_sphere_convex_a_in, else +0.6% at
            // most; R3 time +13% to +15% in point, one_edge, wall, two_segments (the probes trace
            // the third edges). WMTK_GROW_ROOT_SEARCH=h skips S3: R2's root cuts on every edge of
            // the star's cells replace it, with their vertices on delta (S3's sit on an edge of the
            // zone; t100033_in: S3 splits 0 under #1253).
            if (!rs_h) {
                std::set<std::array<size_t, 2>> third;
                const auto add_third = [&](const std::vector<size_t>& c) {
                    for (size_t i = 0; i < c.size(); ++i) {
                        for (size_t j = i + 1; j < c.size(); ++j) {
                            if (c[i] != s && c[j] != s)
                                third.insert({{std::min(c[i], c[j]), std::max(c[i], c[j])}});
                        }
                    }
                };
                // Exact: the loop below traces an edge only if both its ends are inside, and they
                // are vertices other than s of the cell that adds it. So only the tets at s with
                // two such vertices are read, and only the faces at s whose other two are inside
                // (each lies in such a tet): every cell left out adds only edges the loop skips.
                // The tests are reads and positions do not change here, so their order changes no
                // answer, and `third` is the same set. 2D's block keeps the plain filter: 2D's R3
                // asks no probes. Why: MEASURED (wall, two_segments, r10_prism) the claim test's
                // probes (R3's, removed 12-17) reached this block 508376 times, with 0.32 third
                // edges each (0.10 with both ends inside), and spent 9.0 s in it, 24% of the
                // probes' time; with the rule 2.8 s. SUBSET9 side by side with the binary before
                // (step 7 off): R3 116.3 -> 108.2 s summed, every out.msh md5-identical, and the 65
                // 2D cases' too.
                std::vector<F3> fs;
                for (const size_t tid : tids_at(s)) {
                    const T4 t = sorted_tet(tid);
                    std::array<size_t, 3> in{};
                    size_t n = 0;
                    for (const size_t v : t) {
                        if (v != s && f_band(k, v) < dk - tk0) in[n++] = v;
                    }
                    if (n < 2) continue;
                    for (size_t i = 0; i < n; ++i) {
                        for (size_t j = i + 1; j < n; ++j) {
                            F3 f{{s, in[i], in[j]}};
                            std::sort(f.begin(), f.end());
                            fs.push_back(f);
                        }
                    }
                    if (inO_t(tid) || !ds_t(tid)) continue;
                    if (within(t[0]) && within(t[1]) && within(t[2]) && within(t[3]))
                        add_third({t[0], t[1], t[2], t[3]});
                }
                std::sort(fs.begin(), fs.end());
                fs.erase(std::unique(fs.begin(), fs.end()), fs.end());
                for (const F3& f : fs) {
                    if (feature_dim[size_t(feature_f(f))] != 2 || inO_f(f) || !ds_f(f)) continue;
                    if (within(f[0]) && within(f[1]) && within(f[2])) {
                        // Task RC1, Rule 1 (purity): no tracked face on its own
                        continue;
                    }
                }
                for (const auto& e : third) {
                    const size_t x = e[0], y = e[1];
                    if (inO_e(x, y) || !(f_band(k, x) < dk - tk0) || !(f_band(k, y) < dk - tk0))
                        continue;
                    Rational a, b;
                    const auto ts0 = std::chrono::steady_clock::now();
                    const bool ra = root_from(k, x, y, a), rb = root_from(k, y, x, b);
                    off_search_s[1] +=
                        std::chrono::duration<double>(std::chrono::steady_clock::now() - ts0)
                            .count();
                    if (!ra && !rb) continue;
                    const double len = (P(y) - P(x)).norm();
                    const auto bin = [&](const Rational& fr) {
                        const double r = fr.to_double();
                        ++third_bin[near_bin(std::min(r, 1. - r) * len / l)];
                    };
                    if (ra) {
                        const size_t m1 = vert_capacity();
                        cut_kind = 1;
                        split_mid(x, y, &a);
                        bin(a);
                        ++st.third;
                        ++third_n;
                        if (rb && b < Rational(1) - a) {
                            const Rational g = b / (Rational(1) - a);
                            cut_kind = 1;
                            split_mid(y, m1, &g);
                            bin(b);
                            ++st.third;
                            ++third_n;
                        } else if (rb)
                            ++third_same;
                    } else {
                        cut_kind = 1;
                        split_mid(y, x, &b);
                        bin(b);
                        ++st.third;
                        ++third_n;
                    }
                    if (left.size() > 0) continue;
                    const Breaking after = breaking();
                    if (after.size() > 0) {
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: the contract broke (C): the split of third "
                            "edge ({}, {}) at its roots left {} simplices breaking (C) with size "
                            ">= l_k (the largest {:.4g} l_k) in the star of {}",
                            x,
                            y,
                            after.size(),
                            after.diam / l,
                            s);
                    }
                }
            }
        }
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
        // The offset step "at a vertex s where the pre-condition holds" cuts first, also at a
        // beyond s; it claims only "if s is not beyond" (main.tex, sec:offset): cand is empty at a
        // beyond s, and the give-up below follows the cuts.
        {
            // WMTK_GROW_ROOT_SEARCH, R2: each edge's search, by its sorted ends (positions do not
            // change in a take, and a split's vertex has a new id, so an entry stays true).
            struct EdgeVerdict
            {
                EdgeSearch fa; // the full march from the lower end
                bool rb = false; // a root from the higher end (searched only if past)
                Rational b;
                std::vector<std::pair<double, int>> zone; // the zone cut's points, from fa
            };
            std::map<E2, EdgeVerdict> verdict;
            std::map<E2, HSearch> hverdict; // WMTK_GROW_ROOT_SEARCH=h's, as verdict
            std::set<std::array<size_t, 3>> c_tried; // c: (e, v) that made no crease vertex
            std::set<std::array<size_t, 3>> c_spacing; // c6: (e, v) whose p or q c3's rule refused
            // WMTK_GROW_CLAIM_REFUSED: the refusals' records (log only), by edge (root cuts) and
            // by (e, v) (crease cuts); the pass's cells claimed so
            // SCRATCH diag: the vertex of vs nearest x, its distance and f - delta in tol, and
            // whether it is in O inside (band), in O with a tet not in O at it (front), or not in
            // O.
            size_t c_take = 0, c_take_roots = 0; // c: this take's crease vertices, root cuts
            std::map<size_t, size_t> c_link; // c: a crease vertex's link in its chain
            std::set<E2> c3_ref_seen; // c3: the edges whose root cut was refused in the take
            std::set<E2> wc_tried; // c4wc / c7wc: the edges whose per-edge crease vertex was tried
            std::set<E2> v_ref_e; // c4v / c7v: the edges whose root cut valid_cut() refused
            std::set<std::array<size_t, 3>> c_valid; // c4v / c7v: (e, v) whose pair it refused
            // WMTK_GROW_CREASE_EXACT: per face and corner pair, cx_solve()'s answer (positions do
            // not change in a take); the faces around a past edge skipped for a corner past
            size_t x10_pc = 0; // Task X10: the passes in which this take made a cut
            bool x10_d = false; // Task X10: the take is deferred
            for (size_t pass = 1;; ++pass) {
                x10_pc = pass - 1;
                if (take_defer > 0 &&
                    pass > take_defer) { // Task X10: a cut in each of N passes: deferred
                    x10_d = true;
                    break;
                }
                if (rs_c && pass % 50 == 0)
                    logger().info(
                        "\t[grow] crease vertices c: s {} (f - delta {:.4g} tol) at pass {}: "
                        "crease vertices {}, root cuts {} in this take, vertices {}",
                        s,
                        (f_band(k, s) - dk) / tk,
                        pass,
                        c_take,
                        c_take_roots,
                        vert_capacity());
                std::vector<std::vector<size_t>> cand;
                for (const size_t x : link(s)) {
                    if (!inO_e(s, x) && ds_e(s, x) && claim_v(x) &&
                        feature_dim[size_t(feature_e(s, x))] == 1) {
                    }
                }
                std::vector<std::vector<size_t>> faces, tets;
                for (const F3& f : faces_at(s)) {
                    if (inO_f(f) || !ds_f(f) || feature_dim[size_t(feature_f(f))] != 2) continue;
                    if (!(claim_v(f[0]) && claim_v(f[1]) && claim_v(f[2]))) continue;
                    // Task RC1, Rule 1 (purity): no tracked face on its own
                    continue;
                }
                for (const size_t tid : tids_at(s)) {
                    if (inO_t(tid) || !ds_t(tid)) continue;
                    const T4 t = sorted_tet(tid);
                    if (!il_band_wants(
                            t,
                            claim_v(t[0]) && claim_v(t[1]) && claim_v(t[2]) && claim_v(t[3])))
                        continue; // Task IL1: the label of a tet on the level set
                    // Claim: "all d-simplices of GD(s) at s that are not in O and whose vertices
                    // all have f <= delta + tau" (main.tex, sec:offset); a tet refused earlier in
                    // the round is not left out.
                    tets.push_back({t[0], t[1], t[2], t[3]});
                }
                std::sort(tets.begin(), tets.end());
                cand.insert(cand.end(), faces.begin(), faces.end());
                cand.insert(cand.end(), tets.begin(), tets.end());
                if (!within(s)) cand.clear(); // Claim: "If s is not beyond, it claims"
                // Change A2 (comment at cu_on), the take's cut phase: the rules on St(s)
                // (cu_star()), or under Rule F the list with the tets at s appended (cu_drain());
                // a pass that splits is followed by another, one that splits nothing claims or
                // gives up. A split "keeps the permission relative to every vertex that existed
                // before it" (main.tex, thm:split-permissions), so a cut keeps the pre-condition
                // at s where it held before the cuts: a cut that leaves it broken throws, as 2D's.
                {
                    shx.pass_max = std::max(shx.pass_max, pass);
                    if (pass > 1000)
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUTS=rules: the take at {} made a "
                            "cut in each of 1000 passes (a cycle)",
                            s);
                    const auto after = [&](const size_t m) {
                        ++st.cuts;
                        if (left.size() > 0) return false;
                        const auto ring = get_one_ring_vids_for_vertex(m);
                        if (std::find(ring.begin(), ring.end(), s) == ring.end()) return false;
                        const Breaking br_after = breaking();
                        if (br_after.size() == 0) return false;
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: the cut rules at {} left {} simplices "
                            "breaking (C) with size >= l_k (the largest {:.4g} l_k), where (C) "
                            "held up to l_k before the cuts",
                            s,
                            br_after.size(),
                            br_after.diam / l);
                        return true;
                    };
                    bool ended = false;
                    size_t made = 0;
                    made = cu_star(s, after, ended);
                    if (ended) return true;
                    if (made > 0) continue;
                }
                // WMTK_GROW_CUT=sheet, one pass: R on every edge of the tets at s; then, over the
                // tip edges of the candidates, S until a sweep cuts nothing, then M; after any cut
                // the pieces and the classes are decided again. A pass that cuts nothing claims
                // every candidate (rule L: the claim below, every corner in V, no refusal). Every
                // split is an exact edge split, and (C) is checked after each, as after every cut
                // of a take.
                if (rs_h) {
                    // WMTK_GROW_ROOT_SEARCH=h, R2. The star's cells: the candidates' kinds at s,
                    // not in O, in D(s), without the vertex test. Each edge of one, not in O, is
                    // searched in full from its lower end (h_search()) and cut at its first root,
                    // on delta, more than tol from both ends. An edge of a candidate, not in O,
                    // past delta + tol with no root is split at its highest sample (the crease
                    // split): its vertex is past, so no cell at it is a candidate, and its edges
                    // to vertices below the zone get a root cut in the next pass. A candidate
                    // with a past edge is refused. The pieces are decided again until a pass cuts
                    // nothing.
                    hsx.r2_pass_max = std::max(hsx.r2_pass_max, pass);
                    std::vector<std::vector<size_t>> star;
                    for (const size_t x : link(s)) {
                        if (!inO_e(s, x) && ds_e(s, x) &&
                            feature_dim[size_t(feature_e(s, x))] == 1) {
                        }
                    }
                    for (const F3& f : faces_at(s)) {
                        if (!inO_f(f) && ds_f(f) && feature_dim[size_t(feature_f(f))] == 2) {
                        }
                    }
                    for (const size_t tid : tids_at(s)) {
                        if (inO_t(tid) || !ds_t(tid)) continue;
                        const T4 t = sorted_tet(tid);
                        star.push_back({t[0], t[1], t[2], t[3]});
                    }
                    const auto search = [&](const E2& e) -> const HSearch& {
                        auto it = hverdict.find(e);
                        if (it == hverdict.end()) {
                            const HSearch r = h_search(k, P(e[0]), P(e[1]), true, 1);
                            ++hsx.r2_edges;
                            hsx.r2_steps += r.steps;
                            if (r.past) {
                                ++hsx.r2_past;
                                hsx.r2_past_in_O += inO_e(e[0], e[1]);
                                if (!r.root && r.len < l) ++hsx.r2_crease_short;
                            }
                            it = hverdict.emplace(e, r).first;
                        }
                        return it->second;
                    };
                    // WMTK_GROW_CUT=e12: E1, then E2, on the edges (not of I) of the tets of
                    // St(s), in sorted order; after a pass that split, the pieces are decided
                    // again. (C) is checked after each split, as after a root cut.
                    std::map<E2, int> cut; // 1 a root cut, 2 a crease split; in sorted order
                    for (const auto& sigma : (star)) {
                        for (size_t i = 0; i < sigma.size(); ++i) {
                            for (size_t j = i + 1; j < sigma.size(); ++j) {
                                const E2 e = ekey(sigma[i], sigma[j]);
                                if (inO_e(e[0], e[1]) || !search(e).root) continue;
                                if (rs_c3) {
                                    const HSearch& r = search(e);
                                    const Vector3d x =
                                        P(e[0]) + r.t_root * ((P(e[1]) - P(e[0])) / r.len);
                                    if (spacing_near(x, star_e_verts(e[0], e[1]), tk0, 1)) {
                                        if (c3_ref_seen.insert(e).second) ++csx.c3_ref_r2;
                                        continue;
                                    }
                                }
                                cut[e] = 1;
                            }
                        }
                    }
                    std::vector<std::vector<size_t>> keep;
                    size_t refused = 0;
                    // c: per past edge of a candidate with no root, the corner of least f over
                    // the candidates at it (f, id: the lower id on a tie).
                    std::map<E2, std::pair<double, size_t>> cv;
                    // c4t / c7t: per such edge, every corner of the candidates at it (f, id), in
                    // order of depth
                    std::map<E2, std::set<std::pair<double, size_t>>> cvs;
                    for (const auto& sigma : cand) {
                        bool past = false;
                        for (size_t i = 0; i < sigma.size(); ++i) {
                            for (size_t j = i + 1; j < sigma.size(); ++j) {
                                const E2 e = ekey(sigma[i], sigma[j]);
                                const HSearch& r = search(e);
                                past = past || r.past;
                                if (r.past && !r.root && !(r.len < l) && !inO_e(e[0], e[1])) {
                                    cut.emplace(e, 2);
                                    if (rs_c) {
                                        auto it = cv.emplace(
                                                        e,
                                                        std::make_pair(
                                                            std::numeric_limits<double>::infinity(),
                                                            size_t(-1)))
                                                      .first;
                                        for (const size_t w : sigma)
                                            it->second = std::min(
                                                it->second,
                                                std::make_pair(f_band(k, w), w));
                                        if (rs_ct)
                                            for (const size_t w : sigma)
                                                cvs[e].insert({f_band(k, w), w});
                                    }
                                }
                            }
                        }
                        if (past) {
                            ++refused;
                        } else
                            keep.push_back(sigma);
                    }
                    hsx.r2_refused += refused;
                    const auto check_c = [&](const size_t x, const size_t y) {
                        if (left.size() > 0) return;
                        const Breaking after = breaking();
                        if (after.size() > 0) {
                            log_and_throw_error(
                                "EXPERIMENTAL_t_ops_grow: the contract broke (C): the root "
                                "search's split of edge ({}, {}) left {} simplices breaking (C) "
                                "with size >= l_k (the largest {:.4g} l_k) in the star of {}",
                                x,
                                y,
                                after.size(),
                                after.diam / l,
                                s);
                        }
                    };
                    // WMTK_GROW_CREASE_EXACT: face F split at the crease point of its corners pa
                    // and pb (cx_solve()) if F is free (as the face hold's: inside a region, off
                    // the bbox) and every child is positive in exact and double orientation
                    // (checked before the split, as WMTK_GROW_CREASE_FACE's); src 0 the crease
                    // step, 1 the face hold. Whether it split.
                    if (rs_c) {
                        // c: the root cuts first, in a pass of their own; then one crease vertex a
                        // pass, its two splits made on the cells it was found in. The crease
                        // vertex of past edge e = (a, b) and corner v (cv; f(v) < delta - tol):
                        // c_crease()'s point p* on e, then q = c_cross(p*, v), on the crease line;
                        // split e at p*, then (v, p*) at q. An (e, v) that makes none is not tried
                        // again in the take (positions do not change in a take).
                        bool any_root = false;
                        for (const auto& [e, kind] : cut) any_root = any_root || kind == 1;
                        if (!any_root) {
                            bool made = false;
                            for (const auto& [e, kind] : cut) {
                                // c4wc / c7wc: the per-edge crease vertex first (w_crease());
                                // if invalid, today's per-tet construction for the edge.
                                if (rs_wc && wc_tried.insert(e).second) {
                                    const size_t m = w_crease(k, e[0], e[1]);
                                    // (C), as a warp's (w_try()): the split at p* keeps it
                                    // (PROVEN), the move to q need not. Broken where it held
                                    // (r10_sphere_convex_a_in, round 1: the run threw), m goes
                                    // back to p*: the split alone, a past edge's cut.
                                    if (m != size_t(-1) && left.size() == 0 &&
                                        breaking().size() > 0) {
                                        const Vector3d at_q = P(m);
                                        m_vertex_attribute[m] = wc_saved;
                                        if (sg_valid && sg_n > m) sg_move(m, at_q, P(m));
                                        ++wsx.c_undone;
                                    }
                                    if (m != size_t(-1)) {
                                        hverdict.erase(e);
                                        h_note(m);
                                        check_c(e[0], e[1]);
                                        made = true;
                                        break;
                                    }
                                    ++wsx.cuts[2];
                                }
                                // c4t / c7t: the corners below the zone in order of depth (the
                                // deepest alone when none is below); otherwise the deepest. Each
                                // corner's attempt below; a `continue` in it goes to the next
                                // corner. (Body not re-indented, scratch.)
                                std::vector<std::pair<double, size_t>> corners{cv.at(e)};
                                if (rs_ct) {
                                    corners.clear();
                                    for (const auto& c : cvs.at(e))
                                        if (c.first < dk - tk0) corners.push_back(c);
                                    if (corners.empty()) corners.push_back(cv.at(e));
                                }
                                for (size_t ci = 0; ci < corners.size(); ++ci) {
                                    const auto [fv, v] = corners[ci];
                                    const std::array<size_t, 3> key{{e[0], e[1], v}};
                                    if (c_tried.count(key)) continue;
                                    const auto tc0 = std::chrono::steady_clock::now();
                                    const auto clock = [&] {
                                        csx.time_s += std::chrono::duration<double>(
                                                          std::chrono::steady_clock::now() - tc0)
                                                          .count();
                                    };
                                    if (!(fv < dk - tk0)) {
                                        ++csx.no_v;
                                        c_tried.insert(key);
                                        clock();
                                        continue;
                                    }
                                    const HSearch r = hverdict.at(e);
                                    const Vector3d A = P(e[0]), B = P(e[1]);
                                    double t_hi = 0., jump = 0.;
                                    Vector3d q0 = Vector3d::Zero();
                                    bool c4_fallback = false; // c4: this attempt is h's step
                                    if (rs_c2) {
                                        // c2: the sheet planes at a and b (foot, unit normal n,
                                        // n . (y - foot) = delta) and plane(v, a, b) meet at q0; p*
                                        // = line(v, q0) cap line(a, b). No cut: 1 singular, 2 p*
                                        // off the edge, 3 p* within tol of an end, 4 p* not past.
                                        const int no_cut = [&]() -> int {
                                            const Vector3d V = P(v), fa = c_foot(k, A),
                                                           fb = c_foot(k, B);
                                            const Vector3d n_a = (A - fa).normalized(),
                                                           n_b = (B - fb).normalized();
                                            const Vector3d mv = (A - V).cross(B - V);
                                            Eigen::Matrix3d M;
                                            M.row(0) = n_a.transpose();
                                            M.row(1) = n_b.transpose();
                                            M.row(2) = mv.transpose();
                                            if (M.determinant() == 0.) return 1;
                                            q0 = M.inverse() * Vector3d(
                                                                   n_a.dot(fa) + dk,
                                                                   n_b.dot(fb) + dk,
                                                                   mv.dot(V));
                                            const Vector3d d1 = B - A, d2 = q0 - V,
                                                           w = d1.cross(d2);
                                            const double ww = w.squaredNorm();
                                            const double tf =
                                                ww > 0. ? (V - A).cross(d2).dot(w) / ww : -1.;
                                            if (!(tf > 0. && tf < 1.)) return 2;
                                            t_hi = tf * r.len;
                                            if (t_hi < tk0 || t_hi > r.len - tk0) return 3;
                                            if (!(dist_k(k, Vector3d(A + tf * d1)) - dk > tk))
                                                return 4;
                                            return 0;
                                        }();
                                        if (no_cut != 0) {
                                            ++(no_cut == 1   ? csx.c2_singular
                                               : no_cut == 2 ? csx.c2_outside
                                               : no_cut == 3 ? csx.c2_near_end
                                                             : csx.not_past);
                                            if (!rs_c4) {
                                                c_tried.insert(key);
                                                clock();
                                                continue;
                                            }
                                            // c4: h's step, the highest sample (samples within tol
                                            // of an end not read, h_search()); q below, as c2's.
                                            c4_fallback = true;
                                            ++csx.c4_fb;
                                            t_hi = r.t_max;
                                        }
                                    } else if (r.t_past_lo == r.t_past_hi) {
                                        ++csx.one_sample; // t_lo = t_hi: the same foot
                                        c_tried.insert(key);
                                        clock();
                                        continue;
                                    }
                                    if (!rs_c2 && !c_crease(k, A, B, r, P(v), t_hi, jump)) {
                                        ++csx.same;
                                        c_tried.insert(key);
                                        clock();
                                        continue;
                                    }
                                    const Vector3d pt =
                                        t_hi >= r.len ? B : Vector3d(A + t_hi * ((B - A) / r.len));
                                    if (!rs_c2 && !(dist_k(k, pt) - dk > 0.)) {
                                        ++csx.not_past;
                                        c_tried.insert(key);
                                        clock();
                                        continue;
                                    }
                                    if (rs_c3) {
                                        // Both or neither: p* against the tets at e; q (found from
                                        // p* before either split) against those at e and v, and p*.
                                        const std::vector<size_t> se = star_e_verts(e[0], e[1]);
                                        if (spacing_near(pt, se, tk0, 2)) {
                                            ++(c4_fallback ? csx.c4_ref_p : csx.c3_ref_p);
                                            c_spacing.insert(key);
                                            c_tried.insert(key);
                                            clock();
                                            continue;
                                        }
                                        std::vector<size_t> sv;
                                        for (const size_t t : tids_at_edge(e[0], e[1])) {
                                            const T4 vs = oriented_tet_vids(t);
                                            if (std::find(vs.begin(), vs.end(), v) == vs.end())
                                                continue;
                                            sv.insert(sv.end(), vs.begin(), vs.end());
                                        }
                                        const Vector3d qx = c_cross(k, pt, P(v));
                                        if (((qx - pt).norm() <= tk0) ||
                                            spacing_near(qx, sv, tk0, 3)) {
                                            ++(c4_fallback ? csx.c4_ref_q : csx.c3_ref_q);
                                            c_spacing.insert(key);
                                            c_tried.insert(key);
                                            clock();
                                            continue;
                                        }
                                    }
                                    // c4v / c7v: p, then q as the code below makes it from p's
                                    // simulated vertex (the tets at (p, v) are the children at p of
                                    // the tets at e that hold v); both or neither.
                                    const int vsite = c4_fallback ? 4 : 2;
                                    SSplit vp, vq;
                                    bool vq_on = false;
                                    if (rs_cv) {
                                        ++vsx.checks[size_t(vsite)];
                                        vp =
                                            valid_cut(e[0], e[1], Rational(t_hi) / Rational(r.len));
                                        int fail = vp.ok ? -1 : vsite;
                                        if (vp.ok) {
                                            std::vector<SParent> qps;
                                            for (const size_t t : tids_at_edge(e[0], e[1])) {
                                                const T4 vs = oriented_tet_vids(t);
                                                int ia = -1, ib = -1, iv = -1;
                                                for (int i = 0; i < 4; ++i) {
                                                    if (vs[size_t(i)] == e[0]) ia = i;
                                                    if (vs[size_t(i)] == e[1]) ib = i;
                                                    if (vs[size_t(i)] == v) iv = i;
                                                }
                                                if (iv < 0) continue;
                                                for (int side = 0; side < 2; ++side) {
                                                    SParent c;
                                                    for (int i = 0; i < 4; ++i)
                                                        c.c[size_t(i)] = s_corner(vs[size_t(i)]);
                                                    c.ia = side == 0 ? ia : ib;
                                                    c.c[size_t(c.ia)] = vp.m;
                                                    c.ib = iv;
                                                    qps.push_back(c);
                                                }
                                            }
                                            if (!qps.empty() && !inO_f(fkey({{e[0], e[1], v}}))) {
                                                const double Lq = (P(v) - vp.m.f).norm();
                                                if (!(Lq < l)) {
                                                    const Vector3d qp = c_cross(k, vp.m.f, P(v));
                                                    const double tq = (qp - vp.m.f).norm();
                                                    if (tq > 0. && tq < Lq) {
                                                        ++vsx.checks[size_t(vsite + 1)];
                                                        vq = sim_split(
                                                            vp.m,
                                                            s_corner(v),
                                                            Rational(tq) / Rational(Lq),
                                                            qps);
                                                        vq_on = true;
                                                        if (!vq.ok) fail = vsite + 1;
                                                    }
                                                }
                                            }
                                        }
                                        if (fail >= 0) {
                                            ++vsx.refused[size_t(fail)];
                                            c_valid.insert(key);
                                            c_tried.insert(key);
                                            clock();
                                            continue;
                                        }
                                    }
                                    made = true;
                                    if (ci > 0) ++(c4_fallback ? csx.ct_fb : csx.ct_c2);
                                    const Rational fr = Rational(t_hi) / Rational(r.len);
                                    const size_t pm = vert_capacity();
                                    cut_kind = c4_fallback ? 3 : 2;
                                    split_mid(e[0], e[1], &fr);
                                    if (rs_cv) v_note(vsite, pm, vp.m);
                                    hverdict.erase(e);
                                    h_note(pm);
                                    check_c(e[0], e[1]);
                                    const std::vector<size_t> lk = link(pm);
                                    const double L = (P(v) - P(pm)).norm();
                                    if (!std::binary_search(lk.begin(), lk.end(), v) ||
                                        inO_e(pm, v)) {
                                        ++csx.no_edge;
                                    } else if (L < l) {
                                        ++csx.short_ve;
                                    } else {
                                        const Vector3d qp = c_cross(k, P(pm), P(v));
                                        const double tq = (qp - P(pm)).norm();
                                        if (!(tq > 0. && tq < L)) {
                                            ++csx.cross_fail;
                                        } else {
                                            const Rational fq = Rational(tq) / Rational(L);
                                            const size_t q = vert_capacity();
                                            cut_kind = c4_fallback ? 5 : 4;
                                            split_mid(pm, v, &fq);
                                            if (rs_cv) {
                                                if (vq_on)
                                                    v_note(vsite + 1, q, vq.m);
                                                else
                                                    ++vsx.mismatch[size_t(vsite + 1)];
                                            }
                                            ++csx.crease;
                                            csx.c4_made += c4_fallback;
                                            ++c_take;
                                            csx.jump_min = std::min(csx.jump_min, jump);
                                            csx.jump_max = std::max(csx.jump_max, jump);
                                            csx.fq_max = std::max(
                                                csx.fq_max,
                                                std::abs(f_band(k, q) - dk) / tk);
                                            h_note(q);
                                            check_c(pm, v);
                                            const size_t lnk =
                                                1 + std::max(
                                                        c_link.count(e[0]) ? c_link.at(e[0]) : 0,
                                                        c_link.count(e[1]) ? c_link.at(e[1]) : 0);
                                            c_link[q] = lnk;
                                            csx.chain_max = std::max(csx.chain_max, lnk);
                                            const bool chain_log =
                                                lnk >= 2 && lnk <= 12 && csx.chain_logged < 200;
                                            csx.chain_logged += chain_log;
                                            if (csx.logged < 40 || chain_log) {
                                                csx.logged += csx.logged < 40;
                                                logger().info(
                                                    "\t[grow] crease vertex c: s {} edge ({}, {}) "
                                                    "corner {} (f - delta {:.4g} tol): p* {} (f - "
                                                    "delta {:.4g} tol, {:.4g} tol from the nearer "
                                                    "end), q {} (f - delta {:.4g} tol, {:.4g} tol "
                                                    "from p*), final foot jump {:.4g} delta, link "
                                                    "{}; "
                                                    "Q0 {:.17g} {:.17g} {:.17g} V {:.17g} {:.17g} "
                                                    "{:.17g} Q "
                                                    "{:.17g} {:.17g} {:.17g} A {:.17g} {:.17g} "
                                                    "{:.17g} B {:.17g} {:.17g} {:.17g}",
                                                    s,
                                                    e[0],
                                                    e[1],
                                                    v,
                                                    (fv - dk) / tk,
                                                    pm,
                                                    (f_band(k, pm) - dk) / tk,
                                                    std::min(t_hi, r.len - t_hi) / tk,
                                                    q,
                                                    (f_band(k, q) - dk) / tk,
                                                    tq / tk,
                                                    jump / dk,
                                                    lnk,
                                                    q0[0],
                                                    q0[1],
                                                    q0[2],
                                                    P(v)[0],
                                                    P(v)[1],
                                                    P(v)[2],
                                                    P(q)[0],
                                                    P(q)[1],
                                                    P(q)[2],
                                                    A[0],
                                                    A[1],
                                                    A[2],
                                                    B[0],
                                                    B[1],
                                                    B[2]);
                                            }
                                        }
                                    }
                                    clock();
                                    break;
                                } // the corners
                                if (made) break;
                            }
                            if (made) continue; // the pieces, decided again
                            cut.clear();
                        } else {
                            for (auto it = cut.begin(); it != cut.end();)
                                it = it->second == 2 ? cut.erase(it) : std::next(it);
                            c_take_roots += cut.size();
                        }
                    }
                    if (!cut.empty()) {
                        size_t made_cuts = 0;
                        for (const auto& [e, kind] : cut) {
                            // c4w / c7w: an edge at a vertex an earlier move of the loop moved
                            // has no verdict left; it is decided again in the next pass.
                            if (rs_w && hverdict.find(e) == hverdict.end()) continue;
                            const HSearch r = hverdict.at(e);
                            const double t = kind == 1 ? r.t_root : r.t_max;
                            // c3: checked again at the split, against the vertices the pass's
                            // earlier splits made.
                            if (rs_c3 && kind == 1 &&
                                spacing_near(
                                    Vector3d(P(e[0]) + t * ((P(e[1]) - P(e[0])) / r.len)),
                                    star_e_verts(e[0], e[1]),
                                    tk0,
                                    4)) {
                                if (c3_ref_seen.insert(e).second) ++csx.c3_ref_r2;
                                continue;
                            }
                            const Rational fr = Rational(t) / Rational(r.len);
                            SSplit vsim;
                            if (rs_cv) {
                                ++vsx.checks[1];
                                vsim = valid_cut(e[0], e[1], fr);
                                if (!vsim.ok) {
                                    ++vsx.refused[1];
                                    v_ref_e.insert(e);
                                    continue;
                                }
                            }
                            if (rs_w && kind == 1) {
                                const size_t mv = w_try(e[0], e[1], fr, 1);
                                if (mv != size_t(-1)) {
                                    ++made_cuts; // the pieces, decided again
                                    for (auto it = hverdict.begin(); it != hverdict.end();)
                                        it = (it->first[0] == mv || it->first[1] == mv)
                                                 ? hverdict.erase(it)
                                                 : std::next(it);
                                    continue;
                                }
                            }
                            ++made_cuts;
                            const size_t m = vert_capacity();
                            cut_kind = kind == 1 ? 6 : 7;
                            split_mid(e[0], e[1], &fr);
                            if (rs_cv) v_note(1, m, vsim.m);
                            const double gap = std::min(t, r.len - t);
                            if (kind == 1) {
                                ++hsx.r2_root_cuts;
                                hsx.root_gap_min = std::min(hsx.root_gap_min, gap);
                                hsx.root_g_max =
                                    std::max(hsx.root_g_max, std::abs(f_band(k, m) - dk) / tk);
                            } else {
                                ++hsx.r2_crease;
                                hsx.crease_gap_min = std::min(hsx.crease_gap_min, gap);
                            }
                            h_note(m);
                            hverdict.erase(e);
                            if (left.size() > 0) continue;
                            const Breaking after = breaking();
                            if (after.size() > 0) {
                                log_and_throw_error(
                                    "EXPERIMENTAL_t_ops_grow: the contract broke (C): the root "
                                    "search's split of edge ({}, {}) left {} simplices breaking "
                                    "(C) with size >= l_k (the largest {:.4g} l_k) in the star "
                                    "of {}",
                                    e[0],
                                    e[1],
                                    after.size(),
                                    after.diam / l,
                                    s);
                            }
                        }
                        if (made_cuts > 0) continue; // the pieces, decided again
                    }
                    // The pass cut nothing. Per candidate, the reasons its past edges have no
                    // cut (bit 0 in O, 1 root cut refused by c3's rule, 2 shorter than l_k, 3
                    // crease refused by c3's rule at p or q -- with c4t / c7t at any corner below
                    // the zone, 4 crease corner not below the zone, 5 other, 6 the root cut or the
                    // crease pair refused by valid_cut() under c4v / c7v), 0 if none is past;
                    // bulge: the largest f - delta at a past edge's highest sample, in tol.
                    const auto nocut_mask = [&](const std::vector<size_t>& sigma, double& bulge) {
                        int mask = 0;
                        for (size_t i = 0; i < sigma.size(); ++i) {
                            for (size_t j = i + 1; j < sigma.size(); ++j) {
                                const E2 e = ekey(sigma[i], sigma[j]);
                                const HSearch& r = search(e);
                                if (!r.past) continue;
                                bulge = std::max(bulge, r.g_max / tk);
                                int why = 5;
                                if (inO_e(e[0], e[1]))
                                    why = 0;
                                else if (r.root)
                                    why = v_ref_e.count(e) ? 6 : 1;
                                else if (r.len < l)
                                    why = 2;
                                else if (const auto c = cv.find(e); c != cv.end()) {
                                    bool sp = c_spacing.count({{e[0], e[1], c->second.second}}) > 0;
                                    if (rs_ct && !sp)
                                        for (const auto& w : cvs.at(e))
                                            sp = sp || (w.first < dk - tk0 &&
                                                        c_spacing.count({{e[0], e[1], w.second}}));
                                    if (sp)
                                        why = 3;
                                    else if (c_valid.count({{e[0], e[1], c->second.second}}))
                                        why = 6;
                                    else if (!(c->second.first < dk - tk0))
                                        why = 4;
                                }
                                mask |= 1 << why;
                            }
                        }
                        return mask;
                    };
                    if (rs_c4) {
                        // log only: the candidate tets with a past edge, by reason
                        for (const auto& sigma : cand) {
                            if (sigma.size() != 4) continue;
                            double bulge = 0.;
                            const int mask = nocut_mask(sigma, bulge);
                            if (mask == 0) continue;
                            ++nocut.by_mask[mask];
                            nocut.distinct.insert({{sigma[0], sigma[1], sigma[2], sigma[3]}});
                        }
                    }
                    if (rs_c6) {
                        // c6: a past edge refuses its candidates unless (i) it is in O, or (ii) its
                        // crease attempt (the corner cv gave it this pass) made no cut because
                        // c3's rule refused p or q. Decided after the pass's crease attempts.
                        keep.clear();
                        for (const auto& sigma : cand) {
                            bool refuse = false;
                            std::vector<std::pair<int, std::pair<E2, double>>> ex;
                            for (size_t i = 0; i < sigma.size() && !refuse; ++i) {
                                for (size_t j = i + 1; j < sigma.size(); ++j) {
                                    const E2 e = ekey(sigma[i], sigma[j]);
                                    const HSearch& r = search(e);
                                    if (!r.past) continue;
                                    if (inO_e(e[0], e[1])) {
                                        ex.push_back({0, {e, r.g_max / tk}});
                                        continue;
                                    }
                                    if (!r.root && !(r.len < l)) {
                                        const auto c = cv.find(e);
                                        if (c != cv.end() &&
                                            c_spacing.count({{e[0], e[1], c->second.second}})) {
                                            ex.push_back({1, {e, r.g_max / tk}});
                                            continue;
                                        }
                                    }
                                    refuse = true;
                                    break;
                                }
                            }
                            if (refuse) continue;
                            keep.push_back(sigma);
                            if (ex.empty()) continue;
                            ++c6_let_in;
                            for (const auto& [kind, eg] : ex) {
                                double& m = c6_ign[size_t(kind)][eg.first];
                                m = std::max(m, eg.second);
                            }
                        }
                    }
                    if (rs_c7) {
                        // c7: the pass cut nothing, so no cell here can be split further; a
                        // candidate tet with a past edge is kept iff c(t) = int_t (f - delta) dV
                        // < 0 (main's band term, ExactBandIntegral::value()).
                        keep.clear();
                        for (const auto& sigma : cand) {
                            double bulge = 0.;
                            const int mask = nocut_mask(sigma, bulge);
                            if (mask == 0) {
                                keep.push_back(sigma);
                                continue;
                            }
                            if (sigma.size() != 4) {
                                ++c7x.low_dim_refused;
                                continue;
                            }
                            const std::array<Vector3d, 4> pt{
                                {P(sigma[0]), P(sigma[1]), P(sigma[2]), P(sigma[3])}};
                            ExactBandIntegral::Stats st;
                            const auto t0 = std::chrono::steady_clock::now();
                            const double c = bx->value(pt, dk, &st);
                            c7x.time_s +=
                                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
                                    .count();
                            ++c7x.calls;
                            const bool claim = c < 0.;
                            const double vol =
                                std::abs(
                                    (pt[1] - pt[0]).dot((pt[2] - pt[0]).cross(pt[3] - pt[0]))) /
                                6.;
                            const double cv_t = vol > 0. ? c / (vol * tk) : 0.;
                            const size_t side = claim ? 0 : 1;
                            ++c7x.by_mask[mask][side];
                            c7x.c_min[side] = std::min(c7x.c_min[side], cv_t);
                            c7x.c_max[side] = std::max(c7x.c_max[side], cv_t);
                            c7x.distinct[side].insert({{sigma[0], sigma[1], sigma[2], sigma[3]}});
                            if (st.rule_a_vol > 0.) {
                                ++c7x.rule_a;
                                c7x.rule_a_refused += !claim;
                            }
                            if (!claim) continue;
                            c7x.bulge_claimed = std::max(c7x.bulge_claimed, bulge);
                            keep.push_back(sigma);
                        }
                    }
                    // EXPERIMENTAL env WMTK_GROW_FACE_HOLD=1 (12-19 morning): the claim's
                    // guarantee raised from edges to faces. A kept candidate is claimed only if
                    // each of its faces not in O has its exact max of f (tri_hi(),
                    // max_distance()) at most delta + tol. The pass cut nothing, so the worst
                    // such face (largest max) is cut at its argmax by the engine's face split
                    // (split_face_c()) with the new vertex moved to the argmax, if the argmax is
                    // at least l_k from each edge of the face, keeps c3's spacing, and leaves
                    // every tet at it positive in exact and double orientation (checked before
                    // the split); the pieces are decided again (the new vertex lies past the
                    // level set, so its edges get root cuts). A face failing all of these is not
                    // cut, and its candidates stay refused.
                    // Why: input1_in under c4s, a claimed tet with every edge at most -1.8 tol
                    // and a face at +67.6 tol (a large tet over a concave dip of A); R3's splits
                    // later exposed it as band edges past delta + tol (43 tol). A first version
                    // floored on the corners only and fell back to the centroid: t100033 cut one
                    // face per pass for 3400+ passes in one take.
                    cand = std::move(keep);
                } else if (rs_r2) {
                    rsx.r2_iter_max = std::max(rsx.r2_iter_max, pass);
                    std::vector<std::vector<size_t>> keep;
                    std::set<E2> cut; // edges not in O to split, in sorted order
                    size_t refused = 0;
                    for (const auto& sigma : cand) {
                        bool past = false;
                        for (size_t i = 0; i < sigma.size(); ++i) {
                            for (size_t j = i + 1; j < sigma.size(); ++j) {
                                const E2 e = ekey(sigma[i], sigma[j]);
                                auto it = verdict.find(e);
                                if (it == verdict.end()) {
                                    EdgeVerdict v;
                                    v.fa = edge_search(k, P(e[0]), P(e[1]), true);
                                    ++rsx.r2_edges;
                                    const bool in_o = inO_e(e[0], e[1]);
                                    if (v.fa.past) {
                                        const EdgeSearch fb =
                                            edge_search(k, P(e[1]), P(e[0]), false);
                                        rsx.r2_steps += fb.steps;
                                        v.rb = fb.root;
                                        v.b = fb.fraction;
                                        ++rsx.r2_past;
                                        rsx.r2_past_in_O += in_o;
                                    }
                                    // The zone cut: no root, both ends in the zone, leaving it.
                                    const bool ends_in = std::abs(f_band(k, e[0]) - dk) <= tk0 &&
                                                         std::abs(f_band(k, e[1]) - dk) <= tk0;
                                    if (!in_o && !v.fa.root && !v.rb && ends_in &&
                                        (v.fa.past || v.fa.below)) {
                                        if (v.fa.len < l)
                                            ++rsx.r2_short;
                                        else
                                            v.zone = zone_points(k, P(e[0]), P(e[1]), v.fa);
                                        if (v.fa.past && v.zone.empty()) ++rsx.r2_past_uncut;
                                    }
                                    rsx.r2_steps += v.fa.steps;
                                    it = verdict.emplace(e, std::move(v)).first;
                                }
                                const EdgeVerdict& v = it->second;
                                past = past || v.fa.past;
                                // Not in O (S3's PROVISIONAL (Q3)): a past edge with a root, or
                                // an edge with zone cuts.
                                if (!inO_e(e[0], e[1]) &&
                                    ((v.fa.past && (v.fa.root || v.rb)) || !v.zone.empty()))
                                    cut.insert(e);
                            }
                        }
                        if (past)
                            ++refused;
                        else
                            keep.push_back(sigma);
                    }
                    rsx.r2_refused += refused;
                    if (!cut.empty()) {
                        for (const E2& e : cut) {
                            const size_t x = e[0], y = e[1];
                            const EdgeVerdict v = verdict.at(e);
                            if (v.fa.past && v.fa.root) { // S3's: at a from x, then b from y
                                const Rational& a = v.fa.fraction;
                                const size_t m1 = vert_capacity();
                                cut_kind = 8;
                                split_mid(x, y, &a);
                                ++rsx.r2_root_splits;
                                if (v.rb && v.b < Rational(1) - a) {
                                    const Rational g = v.b / (Rational(1) - a);
                                    cut_kind = 8;
                                    split_mid(y, m1, &g);
                                    ++rsx.r2_root_splits;
                                }
                            } else if (v.fa.past && v.rb) {
                                cut_kind = 8;
                                split_mid(y, x, &v.b);
                                ++rsx.r2_root_splits;
                            } else { // the zone cut, from x
                                size_t from = x;
                                double t_prev = 0.;
                                for (const auto& [t, side] : v.zone) {
                                    const Rational fr =
                                        Rational(t - t_prev) / Rational(v.fa.len - t_prev);
                                    const size_t m = vert_capacity();
                                    cut_kind = 8;
                                    split_mid(from, y, &fr);
                                    from = m;
                                    t_prev = t;
                                    ++(side > 0 ? rsx.r2_zone_past : rsx.r2_zone_dip);
                                }
                            }
                            verdict.erase(e);
                            if (left.size() > 0) continue;
                            const Breaking after = breaking();
                            if (after.size() > 0) {
                                log_and_throw_error(
                                    "EXPERIMENTAL_t_ops_grow: the contract broke (C): the root "
                                    "search's split of edge ({}, {}) left {} simplices breaking "
                                    "(C) with size >= l_k (the largest {:.4g} l_k) in the star of "
                                    "{}",
                                    x,
                                    y,
                                    after.size(),
                                    after.diam / l,
                                    s);
                            }
                        }
                        continue; // the pieces, decided again
                    }
                    cand = std::move(keep);
                }
                if (rs_c && (c_take >= 4 || pass >= 30))
                    logger().info(
                        "\t[grow] crease vertices c: take at s {} (f - delta {:.4g} tol) ended "
                        "after {} passes: crease vertices {}, root cuts {}",
                        s,
                        (f_band(k, s) - dk) / tk,
                        pass,
                        c_take,
                        c_take_roots);
                for (const auto& sigma : cand) {
                    // WMTK_GROW_CLEAVE: a tet is claimed iff, besides the vertex test, its side
                    // is the band's: told by the corner of largest |f - delta| if that exceeds
                    // tol (f < delta there), else, every corner in the zone, by f at the centroid
                    // <= delta. Why: after the cut phase a tet lies within tol on one side of each
                    // of its sheets, so a corner beyond tol tells the side for certain; the
                    // centroid alone is a sign test near zero on a sliver.
                    if (rs_e && sigma.size() == 4) {
                        // e: a tet with a corner in the zone, by the sign of c(t)
                        bool zone = false;
                        for (const size_t w : sigma)
                            zone = zone || std::abs(f_band(k, w) - dk) <= tk0;
                        if (zone) {
                            const std::array<Vector3d, 4> pt{
                                {P(sigma[0]), P(sigma[1]), P(sigma[2]), P(sigma[3])}};
                            ExactBandIntegral::Stats est;
                            const double c = bx->value(pt, dk, &est);
                            const double vol =
                                std::abs(
                                    (pt[1] - pt[0]).dot((pt[2] - pt[0]).cross(pt[3] - pt[0]))) /
                                6.;
                            const double cn = vol > 0. ? c / (vol * tk) : 0.;
                            for (EStats* g : {&egx, &egx_run}) {
                                ++g->decided;
                                g->c_min = std::min(g->c_min, cn);
                                g->c_max = std::max(g->c_max, cn);
                            }
                            if (!(c < 0.)) {
                                for (EStats* g : {&egx, &egx_run}) {
                                    ++g->refused;
                                    g->refused_t.insert({{sigma[0], sigma[1], sigma[2], sigma[3]}});
                                }
                                continue;
                            }
                            ++egx.claimed;
                            ++egx_run.claimed;
                        }
                    }
                    claim(sigma);
                }
                break;
            }
            if (x10_d) { // Task X10: deferred, nothing claimed; the vertex gets no further take
                         // this round
                C.clear();
                x10_def.push_back(s);
                std::string before;
                for (const int r0 : x10_def_rounds[s]) before += fmt::format(" {}", r0);
                // not `near`: <windows.h> defines it empty
                double nearest = std::numeric_limits<double>::infinity();
                int near_r = 0;
                for (const auto& [r0, x] : x10_def_pos) {
                    if (r0 == round) continue;
                    const double d = (P(s) - Vector3d(x[0], x[1], x[2])).norm();
                    if (d < nearest) {
                        nearest = d;
                        near_r = r0;
                    }
                }
                x10_def_rounds[s].push_back(round);
                x10_def_pos.push_back({round, {{P(s)[0], P(s)[1], P(s)[2]}}});
                logger().info(
                    "\t[grow] X10 DEFER round {} take {} (f - delta {:.4g} tol, at {:.17g} {:.17g} "
                    "{:.17g}) after a cut "
                    "in each of {} passes; deferred before (same id) in rounds:{}; nearest "
                    "position deferred in an "
                    "earlier round {:.4g} tau (round {})",
                    round,
                    s,
                    (f_band(k, s) - dk) / tk,
                    P(s)[0],
                    P(s)[1],
                    P(s)[2],
                    x10_pc,
                    before.empty() ? " none" : before,
                    nearest / vtols[size_t(k)],
                    near_r);
                return true;
            }
        }
        LkOver lk_claim_ov; // Task LK1: the tested state after the claim (LINKS_CHECK reads it)
        // Task B1, rule B at the take's commit
        std::vector<size_t> Pt;
        for (const auto& t : C)
            if (t.size() == 4) Pt.push_back(tid_of({{t[0], t[1], t[2], t[3]}}));
        if (!Pt.empty()) {
            const double bg = f_band(k, s) - deltas[size_t(k)];
            const B1Link lk = b1_link(s);
            std::set<F3> D;
            for (const auto& [t, f] : lk.tri) {
                if (m_tet_attribute[t].label != 0) D.insert(f);
            }
            // Task LK1: under WMTK_GROW_LINKS, Rule 2 (links) at every vertex of C in S and
            // L, and the meeting set unless the band may touch itself, replace the disc test
            // at s; the parts (WMTK_GROW_DISC_PARTS=1) are made in sequence (lk_run()).
            LkRun lkr;
            const std::vector<std::vector<size_t>> lk_pcs =
                po_parts_on ? b1_pieces(Pt, lk) : std::vector<std::vector<size_t>>{};
            lkr = lk_run(s, Pt, true, self, po_parts_on ? &lk_pcs : nullptr);
            lk_note(0, s, lkr, Pt.size());
            lk_claim_ov = lkr.after;
            if (lkr.whole.why != 0) {
                std::set<size_t> acc, rej;
                // Task PO1: the pieces only under WMTK_GROW_DISC_PARTS=1; unset, every tet of
                // the set is refused
                const std::vector<std::vector<size_t>> pcs =
                    po_parts_on ? b1_pieces(Pt, lk) : std::vector<std::vector<size_t>>{Pt};
                for (const size_t t : Pt) (lkr.made.count(t) ? acc : rej).insert(t);
                ++(acc.empty() ? po_none[0] : po_parts[0]);
                // C keeps the accepted tets, the simplices claimed on their own (a face of a
                // tracked surface, an edge of a tracked curve), and the faces of those; the
                // rest only a rejected tet held. Task RC1, Rule 1 (purity): under
                // WMTK_GROW_PURE, C keeps only the accepted tets and their faces.
                std::set<std::vector<size_t>> top, C2;
                std::vector<std::vector<size_t>>
                    p1_skip; // entries kept on their own before RC1, log only
                for (const auto& t : C) {
                    if (t.size() == 4) {
                        if (acc.count(tid_of({{t[0], t[1], t[2], t[3]}}))) top.insert(t);
                    } else if (
                        t.size() == 3 && feature_dim[size_t(feature_f({{t[0], t[1], t[2]}}))] == 2)
                        (p1_skip.push_back(t));
                    else if (t.size() == 2 && feature_dim[size_t(feature_e(t[0], t[1]))] == 1)
                        (p1_skip.push_back(t));
                    else if (t.size() == 1 && feature_dim[size_t(feature_v(t[0]))] == 0)
                        (p1_skip.push_back(t));
                }
                for (const auto& t : C)
                    for (const auto& q : top) {
                        bool sub = true;
                        for (const size_t x : t)
                            sub = sub && std::find(q.begin(), q.end(), x) != q.end();
                        if (sub) {
                            C2.insert(t);
                            break;
                        }
                    }
                for (const auto& q :
                     p1_skip) // Task RC1: counted only if no accepted tet has it as a face
                    if (!C2.count(q)) {
                    }
                C.swap(C2);
                if (b1_take_lines++ < 40)
                    logger().info(
                        "\t[grow] DISC round {} take at {} (f(s) - delta {:.4g} tol) cut down: "
                        "tets to claim {} in {} "
                        "pieces, solid at s {} of {}; claimed {}, left unclaimed {}",
                        round,
                        s,
                        bg / tols0[size_t(k)],
                        Pt.size(),
                        pcs.size(),
                        D.size(),
                        lk.tri.size(),
                        acc.size(),
                        rej.size());
            }
        }
        // Give up: "If s is beyond, it gives up, if this is allowed and satisfies Rule 2, all
        // d-simplices of GD(s) at s that are in O" (main.tex, sec:offset), after the cuts above;
        // Definition (purity): a give-up "removes from T k-simplices of GD(s) that contain s and
        // are not in I". Made in full or not at all; the writes are exactly the tested state
        // (lk_after_giveup()): the tets, and the simplices of O on them that no tet of O contains
        // after it, leave O.
        if (!within(s)) {
            std::vector<size_t> gv;
            for (const size_t tid : tids_at(s))
                if (inO_t(tid) && m_tet_attribute[tid].label != 1 && ds_t(tid)) gv.push_back(tid);
            const LkRun gr = lk_giveup(s, gv, true);
            if (gr.made.empty()) {
                ++st.n_nothing;
                return true;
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
            return true;
        }
        // Task G1 (G2): with the guard, C's tets are committed as main's sequence of proven steps,
        // each by G1 on the labels the steps before it left: passes over the tets with an inside
        // vertex until a pass commits none, then over all remaining, until a pass commits none. The
        // tets left go into the round's R; of C's faces, edges and vertices, those of a committed
        // tet or of no tet left are committed, the others are left out of O.
        std::set<std::vector<size_t>> g_skip, g_done;
        if (g_on_k(k)) {
            std::set<size_t> left;
            std::map<size_t, label_change::Refusal> last;
            std::map<size_t, size_t> tests;
            for (const auto& t : C)
                if (t.size() == 4) left.insert(tid_of({{t[0], t[1], t[2], t[3]}}));
            const double g_dk = deltas[size_t(k)], g_tk0 = tols0[size_t(k)];
            const auto inside_t = [&](const size_t tid) {
                for (const size_t v : sorted_tet(tid))
                    if (f_band(k, v) - g_dk < -vtols[size_t(k)]) return true;
                return false;
            };
            const auto g_pass = [&](const bool only_inside) {
                bool any = false;
                for (const size_t tid : std::vector<size_t>(left.begin(), left.end())) {
                    if (only_inside && !inside_t(tid)) continue;
                    ++tests[tid];
                    label_change::Refusal w = label_change::Refusal::None;
                    if (g1(tid, 2, k, &w)) {
                        g_set(tid, 2, k);
                        left.erase(tid);
                        any = true;
                    } else
                        last[tid] = w;
                }
                return any;
            };
            while (g_pass(true)) {
            }
            while (g_pass(false)) {
            }
            std::vector<T4> refused;
            for (const auto& t : C) {
                if (t.size() != 4) continue;
                const size_t tid = tid_of({{t[0], t[1], t[2], t[3]}});
                if (left.count(tid)) {
                    g_skip.insert(t);
                    refused.push_back({{t[0], t[1], t[2], t[3]}});
                } else {
                    g_done.insert(t);
                    ++g_round.committed;
                }
            }
            for (const size_t tid : left) {
                const T4 q = sorted_tet(tid);
                ++g_round.refused;
                ++g_round.why[size_t(last[tid])];
                g_round.tests += tests[tid];
                double lo = std::numeric_limits<double>::infinity();
                bool ins = false;
                for (const size_t v : q) {
                    lo = std::min(lo, (f_band(k, v) - g_dk) / g_tk0);
                    ins = ins || f_band(k, v) - g_dk < -vtols[size_t(k)];
                }
                if (ins) {
                    ++g_round.inside;
                    g_round.inside_min = std::min(g_round.inside_min, lo);
                }
            }
            if (!refused.empty())
                for (const auto& t : C) {
                    if (t.size() == 4) continue;
                    bool of_done = false, of_left = false;
                    for (const auto& d : g_done)
                        of_done = of_done || std::includes(d.begin(), d.end(), t.begin(), t.end());
                    for (const T4& q : refused)
                        of_left = of_left || std::includes(q.begin(), q.end(), t.begin(), t.end());
                    if (!of_done && of_left) g_skip.insert(t);
                }
        }
        for (const auto& t : C) {
            if (g_skip.count(t)) continue; // Task G1 (G2): left out of O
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
                if (!g_done.count(t)) { // Task G1 (G2): a tet the guard committed is already in O
                    if (inO_t(tid)) ++in_two_bands;
                    m_tet_attribute[tid].label = 2;
                    tband[q] = k;
                }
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
    // v was 8% of the pass, nearly all of it at vertices inside O.
    const auto on_front = [&](const size_t v) {
        if (band_v(v) < 0) return false;
        for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
            if (band_t(tid) < 0) return true;
        }
        return false;
    };
    // (Task E2's WMTK_GROW_ENERGY_SKIP is not brought here: it never fired; Task E3 dropped it.)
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
    // settle_mark (step 7, Uday 12-16 and 12-17): the growth loop's exit test, four levels, each
    // adding to the one before. "vertex": every front vertex on the level set (|f_k - delta_k| <=
    // tol_k) or within l_k of the forbidden set (the simplices whose tags forbid them to the
    // band). "edge": also every front edge's midpoint. "face": also every front face's centroid.
    // "max": every point of every front face in the tolerance band, exactly (in_band() below;
    // exempt, as under "face", a face whose centroid lies within l_k of the forbidden set). A
    // front edge or face: a simplex of O in a band with a tet in no band at it (on_front() one
    // dimension up). Above "vertex" the test runs at every round's check, on the edges and faces
    // whose vertices all lie on the level set; an edge shorter than l_k and a face whose longest
    // edge is are exempt (Uday 12-17). A failure holds the exit; after R3, on the mesh R3 leaves,
    // the sizing scalar is halved at the failing edges' and faces' vertices and each failing edge
    // is split at its midpoint, each failing face at its centroid and then each new edge that
    // fails. The distance to the forbidden set is exact (Uday: "exact over sampled"), by a
    // spatial tree over the current mesh's forbidden simplices, built at each check. Why: a front
    // whose vertices all pass can still leave its edges and faces off the level set (a chord
    // across a curved level set, a face spanning a notch of A). The growth loop reads only these
    // four values; the spec's default, "vertex_edge", is the offset loop's, so a growth config
    // must set the key.
    // MEASURED (wall and two_segments, max_rounds 30), each part of the rule: testing edges and
    // faces with a vertex off the level set, neither converges: at quiet checks 689-2597 front
    // vertices fail the same test, and the splits grow each round (wall: 3478 -> 7796 in rounds 4
    // to 12). These are fronts stopped by contact off the level set: wall's 1-16 l_k from the
    // forbidden surface (663 of 689 with a forbidden simplex in a tet at them); two_segments' at
    // the band's contact with itself, with no tag-forbidden set. Splitting at the check, before
    // R3, neither converges either: R3b collapses each split vertex before R1 reads it (wall,
    // round 20: 12 splits, 12 R3b length collapses; the mesh the same in rounds 12-30). Splitting
    // after R3 without halving the sizing: of the 9 cases of SUBSET9, r10_sphere_convex_a_in
    // reaches the cap (2 -> 30 rounds: 1-3 face splits every other round from round 5 on), and of
    // the 65 2D cases scene_d0.2_in (2 -> 100 rounds): the next R3's collapses removed 416 of the
    // 461 split vertices on r10_sphere_convex_a_in, 1493 of 1610 in double_sphere_through's round
    // 2. With the halving, every level converges on SUBSET9 and on the 65 2D cases (12-17; rounds,
    // wall in s, worst AMIPS; "vertex": 26, 118, 83.7 and 151, 31, 94.7): "edge" 47, 233, 95.4
    // and 298, 63, 94.1; "face" 55, 277, 69.4 (2D: as "edge"); "max" 77, 402, 98.7 and 366, 79,
    // 94.1. The most rounds: double_sphere_through 4 -> 7, 10, 11 ("edge", "face", "max"),
    // two_segments 4 -> 6, 8, 15, scene_d0.2_in 2 -> 27, 35 ("edge", "max"). Dropped (12-17),
    // against the halving: the sizing halved alone, with R3a's length splits doing the splitting,
    // as the offset loop's stall refinement does (wall reaches the cap, 27 vertices halved in every
    // round from round 7 on); a failing face split at its longest edge's midpoint
    // (double_sphere_through reaches the cap, 1-3 face splits in every round from round 14 on); the
    // sizing lowered to L sqrt(tol / err) (rounds fewer, wall up: double_sphere_through 79 -> 158
    // s, R3a splits up to 12457 in a round); the split vertices moved onto the level set
    // (r10_sphere_convex_a_in 9 -> 11 rounds, worst AMIPS 27.9 -> 64.9).
    const std::string& mark = m_offset_params.settle_mark;
    // The tested points of the exit test's max_tol clause: the front vertices, and optionally
    // the midpoints of the front edges or the centroids of the front faces (main.tex,
    // Implementation): "vertex", "edge" or "face".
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
    const double& ftol = tols[0]; // max_tol
    const double fvtol = vtols[0]; // its vertex tolerance (tau under WMTK_GROW_CUT=sheet)
    const auto on_level_set = [&](const size_t v) { return std::abs(dist(v) - fdelta) <= fvtol; };
    // Whether triangle pqr lies in the trace's tolerance band, delta - tol <= f <= delta + tol on
    // all of it: its least f by min_triangle_distance() on the input's envelope (the settle
    // test's), its greatest by the band integral's max_distance(). 2D's min_distance() and
    // max_distance() over an edge, one dimension up.
    const auto tri_lo = [&](const Vector3d& p, const Vector3d& q, const Vector3d& r) {
        if (face_cache_mode == 0)
            return min_triangle_distance(*envelope_for(-1), m_input_complex_pad, p, q, r);
        std::array<Vector3d, 3> pf{{p, q, r}};
        fc_order(pf);
        const FCKey key = fc_key(pf, 2, 0.);
        ++fc_queries;
        const auto it = fc_lo.find(key);
        if (it != fc_lo.end()) {
            ++fc_hits;
            return it->second;
        }
        const double lo =
            min_triangle_distance(*envelope_for(-1), m_input_complex_pad, pf[0], pf[1], pf[2]);
        fc_lo.emplace(key, lo);
        return lo;
    };
    const auto tri_hi = [&](const Vector3d& p, const Vector3d& q, const Vector3d& r) {
        return cmax({{p, q, r}}, nullptr);
    };
    // Exact tests, at the exact positions: whether x lies in the plane of face f (orient3d 0:
    // is_inverted() both ways round, a flat tet being inverted), and whether c, a, b lie on one
    // line (the cross product of the exact differences 0). 2D's collinear test (is_inverted() of
    // a triangle both ways round) for the faces and the edges of 3D.
    // The domain wall: the faces with one tet (untracked in the engine, as 2D's wall edges; the
    // envelope check, below). R3's substructure for O: its faces in at most one tet of O (its
    // boundary, the wall included, and its two-dimensional part) and its edges in no face of O
    // (its one-dimensional part); 2D's o_edge_e() (O's edges in at most one triangle of O) one
    // dimension up.
    const auto wall_f = [&](const F3& f) { return tids_at_face(f).size() == 1; };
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
    // The substructure orders (TetMesh's: 0 off it, 1 on a surface, 2 on a curve, 3 a point) the
    // engine's link condition reads (m_t_ops_grow_sub), for O: an edge is of order 2 on O's
    // one-dimensional part, else by how many faces of O's substructure it is in (0: 0, 2: 1, else
    // 2, TetMesh::get_order_of_edge()); a vertex of order 3 on no edge of O (O's zero-dimensional
    // part), else the engine's order from O's substructure faces (TetMesh::compute_vertex_order(),
    // through the hook), raised by the edges of the one-dimensional part at it as the engine
    // raises it by its feature edges (two: at least 2; one or three and more: 3;
    // TetOptimizerMesh::substructure_order_of_vertex()).
    using SubFn = std::function<size_t(int, const std::array<size_t, 3>&)>;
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
    const SubFn o_sub = [&](const int dim, const std::array<size_t, 3>& x) -> size_t {
        if (dim == 2) return o_face({{x[0], x[1], x[2]}}) ? 1 : 0;
        return dim == 1 ? o_order_e(x[0], x[1]) : o_order_v(x[0]);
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
    struct Kept2 // O's answers (R3b's tries)
    {
        SubKept o;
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
    // order (o_order_v(): St(v) alone; MEASURED, n42 wall, round 1 R3b: compute_vertex_order()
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
            for (const size_t v : vs) {
                k.o.on.erase(v);
                k.o.sub.erase({0, {{v, none, none}}});
            }
            for (const E2& e : es) k.o.sub.erase({1, {{e[0], e[1], none}}});
            for (const F3& f : fs) k.o.sub.erase({2, f});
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
        // boundary); a new front face off the tolerance band; the link condition of O), the level
        // set (b newly on the front off the level set; Rule V), a new tet flat; and, for the
        // quality step's collapses, the engine's refusals (c_engine). The engine counts its own
        // (m_collapse_reject).
        size_t c_o_alone = 0, c_off_o = 0, c_o_branch = 0, c_o_bend = 0, c_band = 0, c_o_link = 0,
               c_join = 0, c_rule_v = 0, c_flat = 0, c_engine = 0;
        // R3c's and the quality step's swap refusals by the swap hook: the removed edge, off a
        // tracked surface, of stored order other than 0 or on the box; in O's substructure. The
        // quality step's swaps also count the engine's refusals (its rules, its AMIPS rule, an
        // inverted tet, the new simplex already there).
        size_t s_tracked = 0, s_o = 0, s_engine = 0;
        size_t c_after = 0; // front vertices breaking (C) with size >= l_k after R3
        // (C) kept: operations refused because a front vertex whose star they changed broke (C)
        // after them and not before: R3a split attempts, R3b collapses, R3c swaps. c_stale:
        // vertices whose (C) state as R3 kept it (brk_c) disagrees with a fresh reading after R3
        // (must be 0).
        size_t c_C = 0, s_C = 0, a_C = 0, c_stale = 0;
        // Tracked curve edges and tracked surface faces, the wall left out, after R3: all of
        // them, and those the held collapse does not test (a curve edge with no engine tags, so
        // no tube; a surface face without the stored tracking or an envelope), per feature.
        size_t env_edges = 0, env_faces = 0;
        std::map<int, size_t> env_untested;
        // The worst AMIPS of the mesh (get_quality()) where R3 starts and after R3a, R3b and R3c
        // (after R3d: remesh_state()), and the time of each of the three.
        double q_start = 0, q_a = 0, q_b = 0, q_c = 0, t_a = 0, t_b = 0, t_c = 0;
        double t_q = 0; // SCRATCH 12-19 night: the quality step's time
        // R3d, the smoothing pass, as 2D's: vertices moved, of them on the front, on a tracked
        // curve or surface, tracked points; frozen (the domain wall, tracked points, front
        // vertices on a curve or a surface); refused by the side rule and by (C); slide positions
        // refused by the front faces' band (change G'), the sliding vertices it left in place, the
        // sliding vertices with a front face outside the band where the pass starts and those of
        // them it left in place; the engine's counts; front vertices off the level set by more than
        // tol before and after.
        size_t d_moved = 0, d_moved_front = 0, d_moved_feature = 0, d_moved_point = 0, d_wall = 0,
               d_point = 0, d_front_feature = 0, d_side = 0, d_C = 0, d_band = 0, d_band_v = 0,
               d_band_pre = 0, d_band_v_pre = 0, d_accepted = 0, d_pre_inverted = 0, d_envelope = 0,
               d_inverted = 0, d_quality = 0, d_off_before = 0, d_off_after = 0;
        double t_smooth = 0;
        // The vertices R3d's rounding sweep rounded, and the un-rounded left after it; anchored
        // tracked points R3d gave a move.
        size_t d_rounded = 0, ur_left = 0, d_ball = 0;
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
    std::set<size_t>
        vtr; // SCRATCH, env WMTK_GROW_VTRACE=1: the exit check's new vertices in bad tets
    RemeshStats* swap_hook_rs = nullptr;
    bool swap_hook_refused = false, flip_pending = false;
    size_t n_flips = 0;
    size_t* r3_c_refused = nullptr; // the refusal count of the running operation's kind
    std::vector<T4> r3_removed, r3_made; // the running operation's tets, sorted vertices
    // The collapse's new tets (hook_a onto hook_b): the images of the tets of St(a) without b.
    // The engine hands the (C) check every tet of St(b), and those of St(b) the collapse did not
    // make keep their closed stars, so their entries stay (memo_forget(r3_new), the (C) check).
    std::vector<T4> r3_images;
    // Log only (settle_mark above "vertex"): the vertices the last after-R3 splits made, and
    // how many of them R3's collapses removed since.
    std::unordered_set<size_t> xw;
    std::vector<Vector3d> xf_prev; // log only: the last after-R3 failing points
    size_t xw_n = 0, xw_gone = 0;
    const auto memo_forget = [&](const std::vector<T4>& ts) {
        for (const T4& t : ts) {
            memo_t.erase(t);
            for (const F3& f : faces_of(t)) memo_f.erase(f);
            for (const E2& e : edges_of_tet(t)) memo_e.erase(e);
            for (const size_t v : t) memo_v.erase(v);
        }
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
    // Task B1 / B2 (12-20). Growth's tip and dip simplices, read by Growth's own functions:
    // - a tip simplex: an edge (sheet_tip()) or a face with no tip edge (sheet_tip_face()) of a
    //   tet not of I with four corners in V, not declined (the tets tips_now() reads);
    // - a dip simplex: an edge (edge_min() below delta - tol) of a tet not of I with no inside
    //   corner, or a face of such a tet with three corners on and no dipping edge (face_min()
    //   below delta - tol), as rule D reads them.
    // Not read: the candidate feature faces and edges at a take vertex (tips_now() adds them).
    // Skips by f's 1-Lipschitz bound are exact, so they change no answer: an edge ab dips only if
    // (f(a) + f(b) - |ab|) / 2 < delta - tol (sheet_tip() has the mirror bound); a face rises
    // above delta + tol only if min f(v_i) + its diameter does, and dips only if max f(v_i) - its
    // diameter is below delta - tol.
    const auto ks_cls = [&](const size_t v) { // the take's cls(): -1 inside, 0 on, 1 outside
        const double g = f_band(0, v) - deltas[0];
        return g < -vtols[0] ? -1 : (g > vtols[0] ? 1 : 0);
    };
    // Task I-1 (12-20), the scope of KEEP: the test and the scan read only tets of O (label 2)
    // and unclaimed tets the band may claim; a tet the band may never claim is not read. "May
    // claim" is the config's permission as claimed_forbidden() reads it (allowed_*_k(): the tet,
    // its faces, edges and vertices; the take's D(s) without its self-touch clause, which is
    // relative to a take vertex). Up to sheet26 they read every tet not of I (ks_*_all below).
    // MEASURED 12-20 (PORT_I.md, I-1): on r10_sphere_convex_a_in (the config forbids the regions
    // ambient, sphere_0 and body+sphere_0) the 95 tip edges and 7 dip edges sheet26's scan finds
    // after round 1's Growth are all in tets the band may never claim, and every one of KEEP's
    // refusals there (round 1: 806 collapses, 24 swaps, 66 moves) was for such a tet. Why tets of
    // O are kept for dips and unclaimed claimable tets for tips, although the contract alone
    // would not count them: Growth reads both (rule D splits the dips of tets of O with no
    // inside corner; tips_now() reads unclaimed tets with every corner in V). With the
    // contract's narrower scope (tips in tets of O only, dips in claimable unclaimed tets only),
    // R3 left 1 tip edge in a claimable unclaimed tet on the L inward (round 2: M-edge 1) and 11
    // dip edges and 4 dip faces in tets of O on the L outward (round 2: D-edge 10, D-face 4,
    // 3 rounds instead of 2): runs/I5_L_in_scan, I5_L_out_scan (binary i5).
    const auto ks_claimable = [&](const size_t tid, const T4& t4) {
        if (m_tet_attribute[tid].label != 0) return false;
        if (!allowed_tet_k(0, tid)) return false;
        for (const F3& f : faces_of(t4))
            if (!allowed_face_k(0, f)) return false;
        for (const E2& e : edges_of_tet(t4))
            if (!allowed_edge_k(0, e[0], e[1])) return false;
        for (const size_t v : t4)
            if (!allowed_vertex_k(0, v)) return false;
        return true;
    };
    const auto ks_tip_tet_all = [&](const size_t tid, const T4& t4) { // sheet26's scope, log only
        if (m_tet_attribute[tid].label == 1) return false;
        for (const size_t v : t4)
            if (!within_k(0, v)) return false;
        return true;
    };
    const auto ks_dip_tet_all = [&](const size_t tid, const T4& t4) { // sheet26's scope, log only
        if (m_tet_attribute[tid].label == 1) return false;
        for (const size_t v : t4)
            if (ks_cls(v) < 0) return false;
        return true;
    };
    const auto ks_tip_tet = [&](const size_t tid, const T4& t4) {
        return ks_tip_tet_all(tid, t4) &&
               (m_tet_attribute[tid].label == 2 || ks_claimable(tid, t4));
    };
    const auto ks_dip_tet = [&](const size_t tid, const T4& t4) {
        return ks_dip_tet_all(tid, t4) &&
               (m_tet_attribute[tid].label == 2 || ks_claimable(tid, t4));
    };
    // the proofs, by the same keys as the functions' memos (positions), kept for the run
    std::unordered_set<std::array<uint64_t, 7>, SCKeyHash> keep_below_e;
    std::set<std::array<double, 9>> keep_below_f;
    std::map<std::array<double, 6>, char> dipq_edge_memo; // by the ends' positions, as d_edge_memo
    const auto ks_below_edge = [&](const Vector3d& A, const Vector3d& B, const double thr) {
        std::vector<std::pair<Vector3d, Vector3d>> st{{A, B}};
        for (int spent = 0; !st.empty();) {
            const auto [x0, x1] = st.back();
            st.pop_back();
            const std::array<Vector3d, 2> pp{{x0, x1}};
            if (++spent > 32) return false;
            if (bx->distance_bound(pp.data(), 2) <= thr - 1e-9) continue;
            const Vector3d xm = 0.5 * (x0 + x1);
            st.push_back({x0, xm});
            st.push_back({xm, x1});
        }
        return true;
    };
    const auto ks_below_face = [&](const std::array<Vector3d, 3>& pf, const double thr) {
        std::vector<std::array<Vector3d, 3>> st{pf};
        for (int spent = 0; !st.empty();) {
            const std::array<Vector3d, 3> t = st.back();
            st.pop_back();
            if (++spent > 32) return false;
            if (bx->distance_bound(t.data(), 3) <= thr - 1e-9) continue;
            const Vector3d m01 = 0.5 * (t[0] + t[1]), m12 = 0.5 * (t[1] + t[2]),
                           m02 = 0.5 * (t[0] + t[2]);
            st.push_back({{t[0], m01, m02}});
            st.push_back({{m01, t[1], m12}});
            st.push_back({{m02, m12, t[2]}});
            st.push_back({{m01, m12, m02}});
        }
        return true;
    };
    const auto ks_edge_tip = [&](const E2& e) {
        const double L = (P(e[1]) - P(e[0])).norm();
        if (!((f_band(0, e[0]) + f_band(0, e[1]) + L) / 2. > deltas[0] + tols[0])) return false;
        std::array<uint64_t, 7> key{}; // sheet_tip()'s memo key
        std::memcpy(&key[1], P(e[0]).data(), 3 * sizeof(double));
        std::memcpy(&key[4], P(e[1]).data(), 3 * sizeof(double));
        if (keep_below_e.count(key)) return false; // proven before (positions unchanged)
        if (sheet_tip_memo.find(key) == sheet_tip_memo.end() &&
            ks_below_edge(P(e[0]), P(e[1]), deltas[0] + tols[0])) {
            keep_below_e.insert(key);
            return false;
        }
        return sheet_tip(0, e[0], e[1]).tip;
    };
    const auto ks_face_tip = [&](const F3& f) {
        double fmin = std::numeric_limits<double>::infinity(), fmax = 0., diam = 0.;
        for (size_t i = 0; i < 3; ++i) {
            fmin = std::min(fmin, f_band(0, f[i]));
            fmax = std::max(fmax, f_band(0, f[i]));
            diam = std::max(diam, (P(f[i]) - P(f[(i + 1) % 3])).norm());
        }
        if (fmin + diam <= deltas[0] + tols[0]) return false;
        if (!(fmax + diam / std::sqrt(3.) > deltas[0] + tols[0]))
            return false; // sheet_tip_face()'s
        for (const E2& e : edges_of_face(f))
            if (ks_edge_tip(ekey(e[0], e[1]))) return false; // the edge is the tip simplex
        std::array<double, 9> key{}; // sheet_tip_face()'s memo key
        for (size_t i = 0; i < 3; ++i)
            for (size_t c = 0; c < 3; ++c) key[3 * i + c] = P(f[i])[Eigen::Index(c)];
        if (keep_below_f.count(key)) return false; // proven before (positions unchanged)
        if (sheet_tipf_memo.find(key) == sheet_tipf_memo.end() &&
            ks_below_face({{P(f[0]), P(f[1]), P(f[2])}}, deltas[0] + tols[0])) {
            keep_below_f.insert(key);
            return false;
        }
        return sheet_tip_face(0, f).tip;
    };
    // Task M-2 (12-20), EXPERIMENTAL env WMTK_GROW_SHEET_DIPQ=1 (off by default): KEEP's dip
    // test as one distance query against the input. f is the distance to the input I (bx, or
    // with several entries the min over band 0's pieces), so the lowest f on a segment or a
    // triangle is its distance to I, the min over I's primitives of the triangle-primitive
    // distance; "is it a dip" is whether some primitive is closer than thr = delta - tol. The
    // primitives are the ones of the envelope the distance object reads (envelope_for(), the
    // same envelope and the same primitive ids as bx->distance()), listed by its box query
    // (Envelope::primitives_in_box()) on the simplex's box grown by thr: a primitive closer than
    // thr has its box within thr of the simplex's box. Each is read with
    // Envelope::primitive_triangle_distance() (a segment as the triangle (A, B, B)), the first
    // one below thr answers yes. Exact: the crossing test (orient3d signs: a primitive the
    // simplex crosses is at 0). Floating point: the distances (Ericson's feet, in double) and
    // the comparison with thr, the same kind of decision as the present test, which compares f
    // read at a point (point_tri_dist(), in double) with thr; the box is grown by a relative
    // 1e-9 so that rounding of the box never drops a primitive. What differs: the present search
    // reads f at points (edge_min(): bisection on the Lipschitz and concavity bounds, capped at
    // 20000 reads; face_min(): a lattice of step 1/8, then pattern descent), so it answers no
    // where it misses a dip shallower than its resolution; the query has no resolution. The
    // tests that need the lowest point (Growth's low(): rule D splits there, R-dip) keep the
    // search. WMTK_GROW_SHEET_DIPQ=2 (check, log only): the present test decides, the query is
    // read too, and every disagreement is counted, the first ones logged with both values.
    // MEASURED 12-20 (M2_b_in1, input1_in, round 1, binary m1): KEEP's dip tests took 44.6 s of
    // the 57.4 s of KEEP, face_min() 40.2 s of that (R3b 23.9 s, 267k calls; R3d 15.5 s, 59k).
    const int dipq_mode = [] {
        const char* e = static_cast<const char*>(nullptr);
        if (e == nullptr) return 0;
        const std::string s(e);
        return s == "1" ? 1 : (s == "2" ? 2 : 0);
    }();
    // Change A2: the switches that name another cut rule are refused under WMTK_GROW_CUTS=rules
    // (each selects a cut form of the replaced block, or makes cuts of its own outside the rules:
    // the sweep and the one-sweep gates, rule Q, the exit-driven cuts, the V3 / V4 cuts, the
    // exit's front splits, the root searches, the cleave phase; L' gives up tets inside the
    // replaced block; valid_cut() refuses cuts the rules make).
    {
        const std::vector<std::pair<bool, const char*>> other{
            {false, "WMTK_GROW_SHEET_D"},
            {false, "WMTK_GROW_SHEET_RDIP"},
            {false, "WMTK_GROW_SHEET_DEDGE=mid"},
            {false, "WMTK_GROW_SHEET_DFACE=edge"},
            {false, "WMTK_GROW_SHEET_S=incident"},
            {false, "WMTK_GROW_SHEET_CONE"},
            {false, "WMTK_GROW_SHEET_X"},
            {false, "WMTK_GROW_SHEET_T2"},
            {false, "WMTK_GROW_SHEET_STAGE"},
            {sheet_r1rounds > 0, "WMTK_GROW_SHEET_R1ROUNDS"},
            {false, "WMTK_GROW_SHEET_ONESWEEP"},
            {false, "WMTK_GROW_SHEET_VALID"},
            {false, "WMTK_GROW_SHEET_SCOPE (U16: unscoped)"},
            {false, "WMTK_GROW_SHEET_LABEL"},
            {false, "WMTK_GROW_SHEET_V3"},
            {false, "WMTK_GROW_SHEET_V4"},
            {false, "WMTK_GROW_EXIT_CUTS"},
            {false, "WMTK_GROW_FOURON"},
            {!root_search_v.empty(), "WMTK_GROW_ROOT_SEARCH"},
            {false, "WMTK_GROW_CLEAVE"},
            {settle_level != 0, "settle_mark other than vertex"}};
        for (const auto& [on, name] : other)
            if (on)
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUTS=rules replaces the cut rule {} names",
                    name);
    }
    std::vector<const Envelope*> dipq_env;
    if (nb == 1) {
        dipq_env.push_back(envelope_for(-1).get());
    } else {
        for (const int r : pieces[0]) dipq_env.push_back(envelope_for(r).get());
    }
    size_t dipq_logged = 0; // per round (log)
    // the lowest distance found below thr (yes), or with full = true the min over every listed
    // primitive (for the log); +inf when no primitive is listed
    const auto dipq_min =
        [&](const std::array<Vector3d, 3>& tri, const double thr, const bool full) {
            Vector3d lo = tri[0], hi = tri[0];
            for (const Vector3d& x : tri) lo = lo.cwiseMin(x), hi = hi.cwiseMax(x);
            const double g =
                thr + 1e-9 * (thr + std::max(lo.cwiseAbs().maxCoeff(), hi.cwiseAbs().maxCoeff()));
            double m = std::numeric_limits<double>::infinity();
            std::vector<int64_t> ids;
            for (const Envelope* env : dipq_env) {
                env->primitives_in_box(Vector3d(lo.array() - g), Vector3d(hi.array() + g), ids);
                for (const int64_t id : ids) {
                    m = std::min(m, env->primitive_triangle_distance(id, tri));
                    if (m < thr && !full) {
                        return m;
                    }
                }
            }
            return m;
        };
    cu_dipq = [&](const std::array<Vector3d, 3>& tri, const double thr) {
        return dipq_min(tri, thr, false); // Change A2: DF's test (cu_tri_eval())
    };
    const auto dipq_note = [&](const char* what,
                               const std::array<Vector3d, 3>& tri,
                               const double thr,
                               const bool old_yes,
                               const double old_v) {
        if (dipq_logged >= 20) return;
        ++dipq_logged;
        const double q = dipq_min(tri, thr, true);
        logger().info(
            "\t[grow] DIPQ differs ({}): present test {} (its lowest f read {:.17g}), query {} "
            "(distance {:.17g}), thr {:.17g}, at ({:.17g} {:.17g} {:.17g}) ({:.17g} {:.17g} "
            "{:.17g}) "
            "({:.17g} {:.17g} {:.17g}), caller {}",
            what,
            old_yes ? "yes" : "no",
            old_v,
            q < thr ? "yes" : "no",
            q,
            thr,
            tri[0][0],
            tri[0][1],
            tri[0][2],
            tri[1][0],
            tri[1][1],
            tri[1][2],
            tri[2][0],
            tri[2][1],
            tri[2][2],
            m_caller);
    };
    // Task IL1: RULE F2's pieces (see il_val()); the same code as the final fold pass's tet_fmin(),
    // tet_fmax() and c10_other(q, true), copied here because those are defined inside the pass
    il_fmin_f = [&](const T4& t) {
        double m = std::numeric_limits<double>::infinity();
        for (const F3& f : faces_of(t))
            m = std::min(m, dipq_min({{P(f[0]), P(f[1]), P(f[2])}}, 2. * deltas[0], true));
        return (m - deltas[0]) / tols0[0];
    };
    il_rise_f = [&](const T4& t, bool& lat) {
        lat = false;
        double m = -std::numeric_limits<double>::infinity();
        for (const F3& f : faces_of(t)) {
            ExactBandIntegral::MaxInfo li;
            double mx = bx->max_distance({{P(f[0]), P(f[1]), P(f[2])}}, &li);
            if (li.rule_a) {
                lat = true;
                mx = bx->distance(li.at);
                const int n = 16;
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; i + j <= n; ++j)
                        mx = std::max(
                            mx,
                            bx->distance(
                                (double(i) * P(f[0]) + double(j) * P(f[1]) +
                                 double(n - i - j) * P(f[2])) /
                                double(n)));
            }
            m = std::max(m, mx);
        }
        return (m - deltas[0]) / tols0[0];
    };
    il_tips_f = [&](const T4& q) -> std::string {
        for (const E2& e0 : edges_of_tet(q)) {
            const E2 e = ekey(e0[0], e0[1]);
            if (ks_edge_tip(e))
                return fmt::format("edge ({} {}) fails the exit's rise test", e[0], e[1]);
        }
        for (const F3& f : faces_of(q))
            if (ks_face_tip(f))
                return fmt::format("face ({} {} {}) fails the exit's rise test", f[0], f[1], f[2]);
        return std::string();
    };
    // Task H: the caller of a KEEP dip test, for dipc (above)
    const auto ks_caller = [&]() -> size_t {
        if (d_exit_in_growth) return 6; // WMTK_GROW_D_EXIT: Growth's rule D
        if (ks_in_scan) return 5;
        return (2);
    };
    const auto ks_edge_dip = [&](const E2& e) { // the take's low(), with its memo
        const double thr = deltas[0] - tols[0];
        auto& dc = dipc[ks_caller()][0];
        ++dc[0];
        const double fa = f_band(0, e[0]), fb = f_band(0, e[1]);
        const double Le = (P(e[1]) - P(e[0])).norm();
        if ((fa + fb - Le) / 2. >= thr) {
            ++dc[1];
            return false;
        }
        if (no_dip_4f(std::min(fa, fb), Le, 0.25, thr)) { // Task H
            ++dc[2];
            return false;
        }
        const auto key = std::array<double, 6>{
            {P(e[0])[0], P(e[0])[1], P(e[0])[2], P(e[1])[0], P(e[1])[1], P(e[1])[2]}};
        if (dipq_mode == 1) { // Task M-2: the query decides (its own memo, by the same key)
            auto jt = dipq_edge_memo.find(key);
            if (jt == dipq_edge_memo.end()) {
                ++dc[3];
                jt = dipq_edge_memo
                         .emplace(
                             key,
                             dipq_min({{P(e[0]), P(e[1]), P(e[1])}}, thr, false) < thr ? 1 : 0)
                         .first;
            }
            return jt->second != 0;
        }
        auto it = d_edge_memo.find(key);
        if (it == d_edge_memo.end()) {
            ++dc[3];
            it = d_edge_memo.emplace(key, edge_min(0, P(e[0]), P(e[1]), fa, fb, thr)).first;
        }
        if (dipq_mode == 2) { // Task M-2 check, log only: the present test decides
            const std::array<Vector3d, 3> tri{{P(e[0]), P(e[1]), P(e[1])}};
            const bool q = dipq_min(tri, thr, false) < thr;
            if (q != (it->second.best < thr))
                dipq_note("edge", tri, thr, it->second.best < thr, it->second.best);
        }
        return it->second.best < thr;
    };
    // Task E: the lower bound of f over face f (see ks_face_dip()), positions taken from corner 0
    // (coordinates near 1e3, so |p|^2 is not formed).
    const auto ks_tri_lb = [&](const std::array<Vector3d, 3>& pt, const std::array<double, 3>& fv) {
        const Vector3d q1 = pt[1] - pt[0], q2 = pt[2] - pt[0];
        const double s0 = fv[0], s1 = fv[1], s2 = fv[2];
        const double a0 = s0 * s0, b1 = s1 * s1 - a0 - q1.squaredNorm(),
                     b2 = s2 * s2 - a0 - q2.squaredNorm();
        const double g11 = q1.squaredNorm(), g12 = q1.dot(q2), g22 = q2.squaredNorm();
        // g(s, t) = a0 + s b1 + t b2 + |s q1 + t q2|^2 over s, t >= 0, s + t <= 1
        const auto g = [&](const double s, const double t) {
            return a0 + s * b1 + t * b2 + s * s * g11 + 2. * s * t * g12 + t * t * g22;
        };
        double best = std::numeric_limits<double>::infinity();
        const double det = g11 * g22 - g12 * g12;
        if (det > 0.) { // the stationary point: 2 G (s, t) = -(b1, b2)
            const double s = (-b1 * g22 + b2 * g12) / (2. * det),
                         t = (-b2 * g11 + b1 * g12) / (2. * det);
            if (s >= 0. && t >= 0. && s + t <= 1.) best = g(s, t);
        }
        if (!(best < std::numeric_limits<double>::infinity())) {
            // the edges: t = 0, s = 0, and s + t = 1 (s = 1 - t); each a quadratic in one variable,
            // its minimum clamped to [0, 1]
            const auto edge1 =
                [&](const double c0, const double c1, const double c2) { // c0 + c1 u + c2 u^2
                    double u = c2 > 0. ? -c1 / (2. * c2) : (c1 < 0. ? 1. : 0.);
                    u = std::min(1., std::max(0., u));
                    return std::min({c0 + c1 * u + c2 * u * u, c0, c0 + c1 + c2});
                };
            best = std::min(best, edge1(a0, b1, g11));
            best = std::min(best, edge1(a0, b2, g22));
            // s = 1 - u, t = u
            const double c0 = g(1., 0.), c2 = g11 - 2. * g12 + g22;
            const double c1 = g(0., 1.) - c0 - c2;
            best = std::min(best, edge1(c0, c1, c2));
        }
        return std::sqrt(std::max(0., best));
    };
    const auto ks_face_lb = [&](const F3& f) {
        return ks_tri_lb(
            {{P(f[0]), P(f[1]), P(f[2])}},
            {{f_band(0, f[0]), f_band(0, f[1]), f_band(0, f[2])}});
    };
    const auto ks_face_dip = [&](const F3& f) {
        const double thr = deltas[0] - tols[0];
        for (const size_t v : f)
            if (ks_cls(v) != 0) return false; // D-face: three corners on
        for (const E2& e : edges_of_face(f))
            if (ks_edge_dip(ekey(e[0], e[1]))) return false; // the edge is the dip simplex
        auto& dc = dipc[ks_caller()][1];
        ++dc[0];
        double fmax = 0., diam = 0., fmin = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < 3; ++i) {
            fmax = std::max(fmax, f_band(0, f[i]));
            fmin = std::min(fmin, f_band(0, f[i]));
            diam = std::max(diam, (P(f[i]) - P(f[(i + 1) % 3])).norm());
        }
        if (fmax - diam >= thr) {
            ++dc[1];
            return false;
        }
        if (no_dip_4f(fmin, diam, 1. / 3., thr)) { // Task H; keep_face_lb_skips now counts the rest
            ++dc[2];
            return false;
        }
        // Task E (12-20): face_min() is skipped when the concavity bound proves no point of the
        // face is below thr. f(x)^2 - |x|^2 is concave (f is a distance to a set), so at x =
        // sum w_i p_i, f(x)^2 >= sum w_i f_i^2 - sum w_i |p_i - x|^2 (dip_lb()'s certificate,
        // on a triangle); the right side is a convex quadratic in w, its minimum over the
        // triangle found exactly (interior stationary point, else the edges). face_min()'s
        // answer is f read at a point of the face, so it is >= the bound: the skip changes no
        // answer (margin 1e-9 against rounding). MEASURED 12-20 (runs/in1_p1, macOS sample of
        // round 1's R3b, sheet19): face_min() under this test 25% of the collapse pass. Tried
        // and dropped (sheet23, runs/in1_e4): quartering the face with this bound on each part
        // (f read at the midpoints, up to 300 reads) proved 75821 faces in round 1 but the test
        // took 62.3 s against 59.3 s without it: the reads cost what face_min() did.
        if (ks_face_lb(f) >= thr + 1e-9) {
            ++dc[1];
            return false;
        }
        ++dc[3];
        const std::array<Vector3d, 3> tri{{P(f[0]), P(f[1]), P(f[2])}};
        if (dipq_mode == 1) return dipq_min(tri, thr, false) < thr; // Task M-2: the query decides
        const auto r = face_min(0, tri, thr);
        if (dipq_mode == 2) { // Task M-2 check, log only: the present test decides
            const bool q = dipq_min(tri, thr, false) < thr;
            if (q != (r.found && r.best < thr))
                dipq_note("face", tri, thr, r.found && r.best < thr, r.found ? r.best : -1.);
        }
        return r.found && r.best < thr;
    };
    // WMTK_GROW_D_EXIT: rule D (in take(), above) reads the two tests through these; their dipc
    // counts go to index 6, not to a KEEP caller
    d_exit_edge_dip = [&](const E2& e) {
        d_exit_in_growth = true;
        const bool y = ks_edge_dip(e);
        d_exit_in_growth = false;
        return y;
    };
    d_exit_face_dip = [&](const F3& f) {
        d_exit_in_growth = true;
        const bool y = ks_face_dip(f);
        d_exit_in_growth = false;
        return y;
    };
    // Task B1 (WMTK_GROW_SHEET_TRACE=1 or WMTK_GROW_SHEET_KEEPSCAN=1, log only): the tip and dip
    // simplices of the whole mesh, after Growth and after each R3 step. The memos it fills are
    // keyed by positions, so the output does not change (check: out.msh md5 against the run
    // without it). KEEPSCAN runs the scan alone: MEASURED 12-20, input1_in, TRACE's other logging
    // makes round 1's Growth about 4x slower (runs/in1_b1: 160000 pops at 293 s; in1_a1 without
    // TRACE: 460000 pops at 65.7 s), so 10 rounds do not fit in the 10-minute cap.
    // WMTK_GROW_SHEET_KEEPSCAN=end: after Growth and after R3d only (2.8 s a scan on input1_in).
    // Task I-1 (12-20), log only, with the scan: the tip and dip simplices under sheet26's scope
    // (ks_*_all: every tet not of I), each sorted by the tets of that scope that hold it: in O
    // (label 2), unclaimed and claimable (ks_claimable()), or unclaimed and not claimable (the
    // config forbids the tet, a face, an edge or a vertex of it); first match in that order. And
    // by the simplex's tracked feature: on a tracked surface or curve (feature dimension <= 2), a
    // corner on one, or neither. The regions of the not-claimable holders are counted by name.
    const auto ks_scope_log = [&](const char* when) {
        std::map<E2, int> te_h, de_h; // holder kind: 0 O, 1 claimable, 2 not claimable
        std::map<F3, int> tf_h, df_h;
        std::map<E2, std::set<std::string>> e_reg;
        std::map<F3, std::set<std::string>> f_reg;
        const auto kind = [&](const size_t tid, const T4& t4) {
            return m_tet_attribute[tid].label == 2 ? 0 : (ks_claimable(tid, t4) ? 1 : 2);
        };
        for (const size_t tid : all_tids()) {
            const T4 t4 = sorted_tet(tid);
            const bool tp = ks_tip_tet_all(tid, t4), dp = ks_dip_tet_all(tid, t4);
            if (!tp && !dp) continue;
            const int kd = kind(tid, t4);
            const std::string rn = tfs.names[size_t(feature_t(tid))];
            for (const E2& e0 : edges_of_tet(t4)) {
                const E2 e = ekey(e0[0], e0[1]);
                if (tp) {
                    auto it = te_h.find(e);
                    if (it == te_h.end())
                        te_h.emplace(e, kd);
                    else
                        it->second = std::min(it->second, kd);
                }
                if (dp) {
                    auto it = de_h.find(e);
                    if (it == de_h.end())
                        de_h.emplace(e, kd);
                    else
                        it->second = std::min(it->second, kd);
                }
                if (kd == 2) e_reg[e].insert(rn);
            }
            for (const F3& f : faces_of(t4)) {
                if (tp) {
                    auto it = tf_h.find(f);
                    if (it == tf_h.end())
                        tf_h.emplace(f, kd);
                    else
                        it->second = std::min(it->second, kd);
                }
                if (dp) {
                    auto it = df_h.find(f);
                    if (it == df_h.end())
                        df_h.emplace(f, kd);
                    else
                        it->second = std::min(it->second, kd);
                }
                if (kd == 2) f_reg[f].insert(rn);
            }
        }
        // [simplex type][holder kind][tracked: 0 on, 1 a corner on, 2 neither]
        std::array<std::array<std::array<size_t, 3>, 3>, 4> n{};
        std::map<std::string, size_t> regs;
        const auto trk_e = [&](const E2& e) {
            if (feature_dim[size_t(feature_e(e[0], e[1]))] <= 2) return 0;
            return (feature_dim[size_t(feature_v(e[0]))] <= 2 ||
                    feature_dim[size_t(feature_v(e[1]))] <= 2)
                       ? 1
                       : 2;
        };
        const auto trk_f = [&](const F3& f) {
            if (feature_dim[size_t(feature_f(f))] <= 2) return 0;
            for (const E2& e : edges_of_face(f))
                if (trk_e(ekey(e[0], e[1])) == 0) return 1;
            for (const size_t v : f)
                if (feature_dim[size_t(feature_v(v))] <= 2) return 1;
            return 2;
        };
        for (const auto& [e, kd] : te_h)
            if (ks_edge_tip(e)) {
                ++n[0][size_t(kd)][size_t(trk_e(e))];
                if (kd == 2)
                    for (const auto& r : e_reg[e]) ++regs["tip edge " + r];
            }
        for (const auto& [f, kd] : tf_h)
            if (ks_face_tip(f)) {
                ++n[1][size_t(kd)][size_t(trk_f(f))];
                if (kd == 2)
                    for (const auto& r : f_reg[f]) ++regs["tip face " + r];
            }
        for (const auto& [e, kd] : de_h)
            if (ks_edge_dip(e)) {
                ++n[2][size_t(kd)][size_t(trk_e(e))];
                if (kd == 2)
                    for (const auto& r : e_reg[e]) ++regs["dip edge " + r];
            }
        for (const auto& [f, kd] : df_h)
            if (ks_face_dip(f)) {
                ++n[3][size_t(kd)][size_t(trk_f(f))];
                if (kd == 2)
                    for (const auto& r : f_reg[f]) ++regs["dip face " + r];
            }
        std::string s, rs;
        const char* tn[4] = {"tip edges", "tip faces", "dip edges", "dip faces"};
        for (size_t i = 0; i < 4; ++i)
            s += fmt::format(
                " {}: O {}/{}/{}, claimable {}/{}/{}, not claimable {}/{}/{};",
                tn[i],
                n[i][0][0],
                n[i][0][1],
                n[i][0][2],
                n[i][1][0],
                n[i][1][1],
                n[i][1][2],
                n[i][2][0],
                n[i][2][1],
                n[i][2][2]);
        for (const auto& [r, c] : regs) rs += fmt::format(" [{}: {}]", r, c);
        logger().info(
            "\t[grow] round {} KEEP scope {} (sheet26's scope, by holder; each a/b/c = on a "
            "tracked "
            "surface or curve / a corner on one / neither):{} not-claimable holder regions:{}",
            round,
            when,
            s,
            rs);
    };
    // Task I-2 (12-20), log only, with the scan: the edges with an inside end and an outside end
    // (R1's invariant: Growth leaves none), all edges of the mesh, and of them those in a tet of
    // O and those in a claimable unclaimed tet. For the edges new since the last scan (in the
    // same round), up to 3 examples per step: both ends' (f - delta) / tol now and at the last
    // scan ("new" for a vertex id not alive then, "moved" when its position changed).
    std::set<E2> io_prev, io_eprev; // io_eprev: every edge at the last scan
    std::unordered_map<size_t, std::pair<Vector3d, double>> io_vprev;
    std::unordered_map<size_t, int> io_cprev; // the class at the last scan
    const auto ks_io_log = [&](const char* when) {
        const double ft = tols[0];
        // io: the edges in a tet with a corner in O (the tets a take at a front vertex reads; R1
        // reads every edge of every tet at s, whatever the tet's label or permission)
        std::set<E2> io;
        size_t n_all = 0, n_o = 0, n_c = 0;
        for (const E2& e : all_edges()) {
            if (ks_cls(e[0]) * ks_cls(e[1]) >= 0) continue;
            ++n_all;
            bool o = false, c = false, fr = false;
            for (const size_t tid : tids_at_edge(e[0], e[1])) {
                const T4 t4 = sorted_tet(tid);
                o = o || m_tet_attribute[tid].label == 2;
                c = c || ks_claimable(tid, t4);
                for (const size_t v : t4) fr = fr || inO_v(v);
            }
            n_o += o, n_c += c;
            if (fr) io.insert(e);
        }
        const bool first = std::string(when) == "after growth";
        size_t fresh = 0, shown = 0;
        // the new edges of io by why: [0] the edge was there at the last scan (it now has a tet
        // with a corner in O), [1] a new edge between vertices whose classes did not change, [2]
        // an end changed class (moved), [3] an end is a new vertex
        std::array<size_t, 4> why{};
        std::set<size_t> io_alive;
        for (const size_t tid : all_tids())
            for (const size_t v : sorted_tet(tid)) io_alive.insert(v);
        std::string ex;
        for (const E2& e : io) {
            if (first || io_prev.count(e)) continue;
            ++fresh;
            bool nv = false, cc = false;
            for (const size_t v : e) {
                const auto it = io_cprev.find(v);
                if (it == io_cprev.end())
                    nv = true;
                else if (it->second != ks_cls(v))
                    cc = true;
            }
            const size_t w = nv ? 3 : (cc ? 2 : (io_eprev.count(e) ? 0 : 1));
            ++why[w];
            if (shown >= 3) continue;
            ++shown;
            ex += fmt::format(
                " ({}, {}) [{}]:",
                e[0],
                e[1],
                w == 0 ? "edge there before"
                       : (w == 1 ? "new edge, classes kept"
                                 : (w == 2 ? "an end changed class" : "an end is new")));
            if (w == 1) { // a new edge: the vertices gone since the last scan that were adjacent to
                          // both ends
                for (const auto& [x, cx] : io_cprev) {
                    if (x == e[0] || x == e[1] || !io_eprev.count(ekey(x, e[0])) ||
                        !io_eprev.count(ekey(x, e[1])))
                        continue;
                    if (io_alive.count(x)) continue; // still alive
                    const auto it = io_vprev.find(x);
                    ex += fmt::format(
                        " gone v{} ({}, {:.4g} tol at the last scan);",
                        x,
                        cx < 0 ? "inside" : (cx > 0 ? "outside" : "on"),
                        it == io_vprev.end() ? 0. : it->second.second);
                }
            }
            for (const size_t v :
                 e) { // a new vertex: the edge it split (gone now, there at the last scan)
                if (io_cprev.count(v)) continue;
                const std::vector<size_t> r = link(v);
                for (size_t i = 0; i < r.size(); ++i)
                    for (size_t j = i + 1; j < r.size(); ++j) {
                        const E2 q = ekey(r[i], r[j]);
                        if (!io_eprev.count(q) || edge_exists(q[0], q[1])) continue;
                        if (((P(q[0]) + P(q[1])) / 2. - P(v)).norm() >
                            1e-12 * (P(q[0]) - P(q[1])).norm())
                            continue;
                        ex += fmt::format(
                            " v{} is the midpoint of the split edge ({}, {}): {:.4g} / {:.4g} tol;",
                            v,
                            q[0],
                            q[1],
                            (f_band(0, q[0]) - deltas[0]) / ft,
                            (f_band(0, q[1]) - deltas[0]) / ft);
                    }
            }
            for (const size_t v : e) {
                const double now = (f_band(0, v) - deltas[0]) / ft;
                const auto it = io_vprev.find(v);
                if (it == io_vprev.end())
                    ex += fmt::format(" v{} {:.4g} tol (new)", v, now);
                else
                    ex += fmt::format(
                        " v{} {:.4g} tol (was {:.4g}{})",
                        v,
                        now,
                        it->second.second,
                        it->second.first == P(v) ? "" : ", moved");
            }
            ex += ";";
        }
        logger().info(
            "\t[grow] round {} inside-outside edges {}: {} (in a tet of O {}, in a claimable "
            "unclaimed tet {}, in a tet with a corner in O {}); of the last, new since the last "
            "scan {} (edge there before {}, new edge with classes kept {}, an end changed class "
            "{}, "
            "an end new {}); examples:{}",
            round,
            when,
            n_all,
            n_o,
            n_c,
            io.size(),
            fresh,
            why[0],
            why[1],
            why[2],
            why[3],
            ex);
        io_prev = io;
        io_eprev.clear();
        for (const E2& e : all_edges()) io_eprev.insert(e);
        io_cprev.clear();
        for (const size_t tid : all_tids())
            for (const size_t v : sorted_tet(tid)) io_cprev.emplace(v, ks_cls(v));
        io_vprev.clear();
        for (const size_t tid : all_tids())
            for (const size_t v : sorted_tet(tid))
                if (!io_vprev.count(v))
                    io_vprev.emplace(v, std::make_pair(P(v), (f_band(0, v) - deltas[0]) / ft));
    };
    // Task K-3 (12-20), log only, every run under WMTK_GROW_CUT=sheet: the in-scope (sc_e())
    // inside-outside edges after Growth and after R3d, and after R3d those not there after
    // Growth (by vertex ids): the edges the next Growth phase's R1 cuts. About 0.1 s a call.
    std::set<E2> r1io_growth;
    const auto r1_io_count = [&](const bool after_growth, const char* when = nullptr) -> size_t {
        std::set<E2> io;
        for (const E2& e : all_edges())
            if (ks_cls(e[0]) * ks_cls(e[1]) < 0 && sc_e(0, e[0], e[1])) io.insert(e);
        if (when != nullptr) { // WMTK_GROW_EXIT_FULL: the same count at the exit check
            logger().info(
                "\t[grow] round {} in-scope inside-outside edges {}: {}",
                round,
                when,
                io.size());
            return io.size();
        }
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
    const auto keep_scan = [&](const char* when, std::array<size_t, 4>* out = nullptr) {
        if (out == nullptr) return;
        if (out == nullptr && std::string(when) != "after growth" &&
            std::string(when) != "after R3d")
            return;
        ks_in_scan = true; // Task H, log only: dipc's caller
        const double t0 = elapsed();
        std::set<E2> s_te, s_de;
        std::set<F3> s_tf, s_df;
        size_t te = 0, tf = 0, de = 0, df = 0;
        for (const size_t tid : all_tids()) {
            const T4 t4 = sorted_tet(tid);
            if (ks_tip_tet(tid, t4)) {
                for (const E2& e0 : edges_of_tet(t4)) {
                    const E2 e = ekey(e0[0], e0[1]);
                    if (s_te.insert(e).second && ks_edge_tip(e)) ++te;
                }
                for (const F3& f : faces_of(t4))
                    if (s_tf.insert(f).second && ks_face_tip(f)) ++tf;
            }
            if (ks_dip_tet(tid, t4)) {
                for (const E2& e0 : edges_of_tet(t4)) {
                    const E2 e = ekey(e0[0], e0[1]);
                    if (s_de.insert(e).second && ks_edge_dip(e)) ++de;
                }
                for (const F3& f : faces_of(t4))
                    if (s_df.insert(f).second && ks_face_dip(f)) ++df;
            }
        }
        // Task E (12-20): also the candidates tips_now() adds at a take vertex, read for the
        // whole mesh as a superset (without the take's D(s) test): the edges of faces of tracked
        // surfaces (feature dimension 2) not in O with three corners in V, and the edges of
        // tracked curves (dimension 1) not in O with both ends in V. tips_now() reads only their
        // edges (sheet_tip()); log only.
        std::set<E2> s_fe;
        size_t fte = 0, fn = 0;
        const auto in_v = [&](const size_t v) { return within_k(0, v); };
        for (const size_t tid : std::vector<size_t>{}) {
            const T4 t4 = sorted_tet(tid);
            for (const F3& f : faces_of(t4)) {
                if (inO_f(f) || feature_dim[size_t(feature_f(f))] != 2) continue;
                if (!in_v(f[0]) || !in_v(f[1]) || !in_v(f[2])) continue;
                for (const E2& e0 : edges_of_face(f)) {
                    const E2 e = ekey(e0[0], e0[1]);
                    if (s_fe.insert(e).second) fn += 1, fte += ks_edge_tip(e);
                }
            }
            for (const E2& e0 : edges_of_tet(t4)) {
                const E2 e = ekey(e0[0], e0[1]);
                if (inO_e(e[0], e[1]) || feature_dim[size_t(feature_e(e[0], e[1]))] != 1) continue;
                if (!in_v(e[0]) || !in_v(e[1])) continue;
                if (s_fe.insert(e).second) fn += 1, fte += ks_edge_tip(e);
            }
        }
        logger().info(
            "\t[grow] round {} KEEP scan {}: tip edges {} tip faces {} dip edges {} dip faces {}; "
            "tracked-feature candidates: edges read {}, tip edges {} "
            "({:.2f} s; WMTK_GROW_SHEET_TRACE=1 or WMTK_GROW_SHEET_KEEPSCAN=1 only)",
            round,
            when,
            te,
            tf,
            de,
            df,
            fn,
            fte,
            elapsed() - t0);
        if (out != nullptr) { // WMTK_GROW_EXIT_FULL
            *out = {{te, tf, de, df}};
            ks_in_scan = false;
            return;
        }
        ks_scope_log(when);
        ks_io_log(when);
        ks_in_scan = false;
    };
    // the step running R3's after-check, for the per-step counts (log only): 0 R3b, 1 the
    // quality step's collapses, 2 its swaps, 3 R3c, 4 R3d
    int r3_step = 0;
    // Task V (WMTK_GROW_SHEET_V3=1): the work list W (PLAN.md 4k addendum 3, B7). Kind (i): an
    // unclaimed tet with no outside corner and an inside corner. Kind (ii): an unclaimed tet with
    // an outside corner that fails the length test min f(v_i)^2 - (3/8) c^2 >= (delta - tol)^2
    // (c its longest edge; B5) and dips by KEEP's exact dip test (ks_edge_dip(), ks_face_dip(),
    // on its edges and faces). The split step bisects each one's longest edge (v3_split, read by
    // r3a_split()); rule K refuses a collapse, swap or move that makes a tet of W, or a claimed
    // tet the certificate (and, under TIPTEST, the tip test) does not pass (v3_breaks()).
    v3_no_tip = [&](const T4& t) {
        for (const E2& e0 : edges_of_tet(t))
            if (ks_edge_tip(ekey(e0[0], e0[1]))) return false;
        for (const F3& f : faces_of(t))
            if (ks_face_tip(f)) return false;
        return true;
    };
    // Task G', log only (WMTK_GROW_STUCK=N): the first failing test of R3's tries at the tets above
    // stop_energy, from round N; the reason each test sets when it refuses (st_why).
    const int st_round = [] {
        const char* e = static_cast<const char*>(nullptr);
        return e ? std::atoi(e) : 0;
    }();
    std::string st_why, st_also;
    bool st_reached = false, st_track = false, in_r3 = false;
    std::function<void(int, size_t, size_t, const std::vector<size_t>&)> st_begin_fn;
    // Task F (12-20): EXPERIMENTAL env WMTK_GROW_R3D=off | far (unset: R3d as before).
    // off: no R3d (no smoothing pass, no rounding sweep after it). far: R3d moves a vertex only if
    // every edge and face at it, in the tets at it, is settled by the KEEP test's 1-Lipschitz
    // bounds with no search (ks_*: an edge of a tip tet with (f_a + f_b + L) / 2 <= delta + tol,
    // of a dip tet with (f_a + f_b - L) / 2 >= delta - tol; a face of a tip tet with f_min + diam <=
    // delta + tol or f_max + diam / sqrt(3) <= delta + tol; a face of a dip tet with a corner not
    // on, or f_max - diam >= delta - tol), at the start of R3d and after the move: vertices away
    // from the level set. No new tolerance. Why: the owner's "smooth only if necessary"; with
    // KEEP, R3d is 110.9 s of input1_in's 406.9 s (runs/in1_e5), 95% of its KEEP test in moves of
    // vertices within 10 tol of the level set (section 20).
    const int r3d_mode = [] {
        const char* e = static_cast<const char*>(nullptr);
        if (e == nullptr) return 0;
        const std::string v(e);
        if (v == "off") return 1;
        if (v == "far") return 2;
        log_and_throw_error("WMTK_GROW_R3D: off or far, not {}", v);
        return 0;
    }();
    const auto ks_settled = [&](const size_t v, const std::vector<std::pair<size_t, T4>>& ring) {
        const double hi = deltas[0] + tols[0], lo = deltas[0] - tols[0];
        for (const auto& [tid, t4] : ring) {
            const bool tip = ks_tip_tet(tid, t4), dip = ks_dip_tet(tid, t4);
            if (!tip && !dip) continue;
            for (const E2& e0 : edges_of_tet(t4)) {
                if (e0[0] != v && e0[1] != v) continue;
                const double fa = f_band(0, e0[0]), fb = f_band(0, e0[1]);
                const double L = (P(e0[1]) - P(e0[0])).norm();
                if (tip && (fa + fb + L) / 2. > hi) return false;
                if (dip && (fa + fb - L) / 2. < lo) return false;
            }
            for (const F3& f : faces_of(t4)) {
                if (f[0] != v && f[1] != v && f[2] != v) continue;
                double fmin = std::numeric_limits<double>::infinity(), fmax = 0., diam = 0.;
                for (size_t i = 0; i < 3; ++i) {
                    fmin = std::min(fmin, f_band(0, f[i]));
                    fmax = std::max(fmax, f_band(0, f[i]));
                    diam = std::max(diam, (P(f[i]) - P(f[(i + 1) % 3])).norm());
                }
                if (tip && fmin + diam > hi && fmax + diam / std::sqrt(3.) > hi) return false;
                if (dip && ks_cls(f[0]) == 0 && ks_cls(f[1]) == 0 && ks_cls(f[2]) == 0 &&
                    fmax - diam < lo)
                    return false;
            }
        }
        return true;
    };
    std::vector<char> far_ok; // WMTK_GROW_R3D=far: settled at the start of R3d, per vertex
    size_t far_refused = 0, far_start = 0, far_all = 0; // per round, logged
    // C3: label 1 kept; an outside corner: unclaimed; stored claimed: claimed; else claimed iff the
    // config allows the tet, its faces, edges and vertices at band 0 (ks_claimable();
    // claimed_forbidden()'s permission; one band in every run here) and no edge or face holds a
    // point above delta + v (KEEP's tip tests, v = tols[0]: Growth would cut that tet and its
    // children stay unclaimed).
    if (st_round > 0)
        m_g2_move_hook = [&](const size_t v) {
            if (fd_phase != 3) return;
            if (st_begin_fn && in_r3) st_begin_fn(2, v, v, tids_at(v)); // Task G', log only
        };
    if (st_round > 0)
        m_g2_split_hook = [&](const size_t a, const size_t b) {
            if (!in_r3) return;
            const std::vector<size_t> ring = tids_at_edge(a, b);
            if (st_begin_fn) st_begin_fn(3, a, b, ring); // Task G', log only
        };
    const auto r3_begin = [&]() {
        assign_bands();
        m_t_ops_grow_check = [&](const std::vector<Tuple>& tets) {
            r3_made.clear();
            st_reached = true; // Task G', log only
            st_why = "a test of the after-check not named here";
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
                st_why = "forbidden face (claimed_forbidden())";
                if (forget) {
                    memo_forget(r3_removed);
                    memo_forget(r3_new);
                }
                return false;
            }
            // Task F: WMTK_GROW_R3D=far, a move (fd_phase 3) only of a vertex settled at the start
            // of R3d and after the move (ks_settled(), above).
            if (r3d_mode == 2 && fd_phase == 3 && !r3_made.empty()) {
                size_t mv = size_t(-1);
                for (const size_t v : r3_made[0]) {
                    bool all = true;
                    for (const T4& t4 : r3_made)
                        all = all && std::find(t4.begin(), t4.end(), v) != t4.end();
                    if (all) mv = v;
                }
                std::vector<std::pair<size_t, T4>> ring;
                for (const Tuple& t : tets)
                    ring.push_back({t.tid(*this), sorted_tet(t.tid(*this))});
                if (mv == size_t(-1) || mv >= far_ok.size() || !far_ok[mv] ||
                    !ks_settled(mv, ring)) {
                    ++far_refused;
                    st_why = "R3D far";
                    return false;
                }
            }
            // The collapse is accepted (no check runs after this one), so the kept answers it
            // changes go.
            if (hook_pending) {
                hook_pending = false;
                kept_drop(*hook_kept, r3_removed, hook_a, hook_b);
                if (vtr.count(hook_a) + vtr.count(hook_b) > 0)
                    logger().info(
                        "\t[grow] VTRACE R3 phase {} collapse {} -> {}: (f - delta) / tol {:.3g} "
                        "-> {:.3g}, b on the front {}",
                        fd_phase,
                        hook_a,
                        hook_b,
                        (dist(hook_a) - fdelta) / ftol,
                        (dist(hook_b) - fdelta) / ftol,
                        on_front(hook_b));
                if (xw.erase(hook_a) > 0) ++xw_gone; // log only
            }
            if (flip_pending) {
                flip_pending = false;
                ++n_flips;
            }
            st_why = "passed every test of the after-check";
            return true;
        };
    };
    // The end of R3: the hook off; the band maps from the labels. As 2D's.
    const auto r3_end = [&](RemeshStats& rs) {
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
        assign_bands();
        (void)rs;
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
    // Log only (EXPERIMENTAL step 8, seventh try): each vertex the last R3a made, with the two
    // neighbours whose midpoint it is closest to (its split edge; a split keeps positions).
    const auto r3a_split = [&](RemeshStats& rs) {
        m_edge_split_mode = EdgeSplitMode::Optimization;
        r3_c_refused = &rs.a_C;
        r3_removed.clear();
        const size_t before = get_vertices().size();
        const long waits0 = m_split_order_waits.load();
        const size_t cap0 = vert_capacity();
        split_all_edges();
        for (size_t m = cap0; m < vert_capacity(); ++m) {
            if (!tuple_from_vertex(m).is_valid(*this)) continue;
            const std::vector<size_t> ns = link(m);
            double best = std::numeric_limits<double>::infinity();
            for (size_t i = 0; i < ns.size(); ++i) {
                for (size_t j = i + 1; j < ns.size(); ++j) {
                    const double e = (P(m) - 0.5 * (P(ns[i]) + P(ns[j]))).norm();
                    if (e < best) {
                        best = e;
                    }
                }
            }
        }
        logger().info(
            "\t[grow] R3a: {} splits refused by the longest-edge order",
            m_split_order_waits.load() - waits0);
        return get_vertices().size() - before;
    };
    // EXPERIMENTAL step 8, fourth try (the contact slide): the failing front vertices of the
    // round's exit check (exit_front(false)), each with its target t = q + (v - q) (l_k / 2) /
    // |v - q|, q its closest point of the forbidden set; and the vertices R3d's contact slide
    // moved, which the after-R3 check does not halve at (exit_front(true)).
    std::map<size_t, Vector3d> contact_to;
    // The loop's rules for a collapse a -> b on O (o_rules_sub(), o_rules_link()) and the rule on
    // f (o_rules_front()), which the collapse hooks ask inside the engine's collapse. Each returns
    // false and counts the rule that refused. As 2D's.
    const auto o_rules_front = [&](const size_t a, const size_t b, RemeshStats& rs) {
        // The rule on f: "After a smoothing or a collapse, a vertex of O may have f > delta + tau
        // only if it was already a vertex of O with f > delta + tau before the operation, and the
        // operation did not raise f at it" (main.tex, Implementation). A collapse of (a, b) into b
        // moves no vertex, and the only vertex whose membership in O it can change is b, which
        // is in O after it exactly when a or b was before. fvtol is tau.
        if (inO_v(a) && !inO_v(b) && dist(b) > fdelta + fvtol) {
            ++rs.c_join;
            return false;
        }
        return true;
    };
    const auto o_rules_sub = [&](const size_t a, const size_t b, RemeshStats& rs, Kept2& kept) {
        // The rules on a collapse of (a, b) into b (main.tex, Implementation): it "does not remove
        // a vertex a of O that lies on no edge of O"; "If a is in the substructure, then (a,b) is
        // an edge of the substructure, and a curve edge if a lies on one; the curve edges at a are
        // none, or two that lie in the same number of triangles of the substructure; and the
        // triangles of the substructure at a are connected through their edges at a". The
        // substructure of O: its faces in at most one tet of O (o_face()) and its simplices in no
        // tet of O, with their faces; an edge of O in no tet of O lies in a face of the
        // substructure or in no face of O (o_edge1()). Its curve edges: its edges in a number of
        // its triangles other than two. Every curve edge at a is counted, those of O's
        // one-dimensional part and those on its faces alike. The substructure link condition is
        // o_rules_link().
        (void)kept;
        if (!inO_v(a)) return true;
        bool on_edge = false;
        for (const size_t y : link(a)) on_edge = on_edge || inO_e(a, y);
        if (!on_edge) {
            ++rs.c_o_alone;
            return false;
        }
        const auto sub_tris = [&](const size_t x, const size_t y) {
            size_t n = 0;
            for (const F3& f : faces_at_edge(x, y)) n += o_face(f);
            return n;
        };
        const auto in_sub_e = [&](const size_t x, const size_t y) {
            return inO_e(x, y) && (o_edge1(x, y) || sub_tris(x, y) > 0);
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
        if (!in_sub_e(a, b)) {
            ++rs.c_off_o;
            return false;
        }
        if (!curve.empty()) {
            bool ab_curve = false;
            for (const auto& [y, n] : curve) ab_curve = ab_curve || y == b;
            if (!ab_curve) {
                ++rs.c_off_o;
                return false;
            }
            if (curve.size() != 2 || curve[0].second != curve[1].second) {
                ++rs.c_o_branch;
                return false;
            }
        }
        // The triangles of the substructure at a, connected through their edges at a.
        std::vector<F3> ts;
        for (const F3& f : faces_at(a))
            if (o_face(f)) ts.push_back(f);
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
            if (reached != ts.size()) {
                ++rs.c_o_bend;
                return false;
            }
        }
        return true;
    };
    const auto o_rules_link = [&](const size_t a, const size_t b, RemeshStats& rs, Kept2& kept) {
        if (inO_v(a) && !link_ok_with(a, b, o_sub, kept.o)) {
            ++rs.c_o_link;
            return false;
        }
        return true;
    };
    // The rules above run inside the engine's collapse, through its application hooks
    // (m_t_ops_grow_collapse_vertex: the first of the component's rules in collapse_edge_before(),
    // after the base's; it starts with the test for a new tet flat, get_quality() >= MAX_ENERGY,
    // which the engine's AMIPS rule admits where a is un-rounded or its star holds one;
    // m_t_ops_grow_collapse_last: O's link condition, last in collapse_edge_before()), counting
    // into hook_rs (declared with the (C) check). The vertex hook also records the try (r3_removed,
    // a, b) for the (C) check, whose accept path drops the kept answers the collapse changes. The
    // hooks keep state (brk_c, the memo, the kept answers) and the engine screens with dry runs
    // only in its parallel passes: the loop runs at num_threads 0 only (thrown where it starts).
    // Each rule only reads the mesh, so where it runs decides only which guard counts a refusal.
    // MEASURED (u7 against u6, the same rules ahead of the engine's call, the 8 cases): out.msh md5
    // identical in all 8, rounds and worst AMIPS the same, wall within 5%.
    m_t_ops_grow_collapse_vertex = [&](const size_t a, const size_t b) {
        if (hook_rs == nullptr) return true;
        hook_pending = false;
        // WMTK_GROW_BAND_ENERGY: no collapse with an end on the front (see the switch).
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
        hook_refused = !(o_rules_front(a, b, *hook_rs) && o_rules_sub(a, b, *hook_rs, *hook_kept));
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
        hook_refused = !o_rules_link(a, b, *hook_rs, *hook_kept);
        return !hook_refused;
    };
    // The quality step's collapse a -> b (b keeps its place): the engine's collapse_edge() under
    // the rules of R3b's pass (r3b_collapse(), below, which says what measured them), with the
    // collapse hooks counting into rs; invariants() refuses an inverted tet, then reads (C)
    // (m_t_ops_grow_check).
    const auto try_collapse = [&](const size_t a, const size_t b, RemeshStats& rs, Kept2& kept) {
        r3_removed.clear(); // the engine's hook forgets their entries (memo_forget())
        for (const size_t t : tids_at(a)) r3_removed.push_back(tkey(oriented_tet_vids(t)));
        Tuple e = tuple_from_edge({{a, b}});
        if (e.vid(*this) != a) e = e.switch_vertex(*this); // the engine retires the tuple's vertex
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
        r3_c_refused = &rs.c_C;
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
    };
    // The quality step's swap removing t's edge (kind 3, 4 or 5: a 3-2, 4-4 or 5-6 by its ring of
    // tets) or t's face (kind 2: a 2-3): the engine's single swap (TetMesh::swap_edge(),
    // swap_edge_44(), swap_edge_56(), swap_face()) with the swap hook, under the rules of R3c's
    // pass, whose operations these are: TetWild's (its AMIPS rule: the worst AMIPS of the new tets
    // strictly below the old ones'; an inverted new tet or an existing new simplex refused), the
    // box and the tagged edges, the tracked and box faces, the ring of one tag set and one label
    // (swap_capture_tag(), so the new simplices, which close_labels() labels from the tets, keep O
    // and I), an edge on a tracked surface by the engine's surface flip; the ring's stored quality
    // refreshed first. 2D tests its AMIPS rule itself on the two new triangles; 3D's 4-4 and 5-6
    // choose among several, which the engine's rule does. Why the engine's flip here too: the
    // quality step's per-operation rules are R3c's. MEASURED against the quality step's own swap,
    // which refused every edge on a tracked surface (the 8 3D cases): 7 cases byte-identical;
    // double_sphere_through flips 6 tracked edges in the quality step (the own swap refused 60),
    // still converges after 3 rounds with 0 tracked faces outside their labels' envelopes after
    // every phase and 40 of 40 anchors kept; its final worst AMIPS 83.74 -> 92.52, below
    // stop_energy 100.
    const auto try_swap =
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
        r3_c_refused = &rs.s_C;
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
    // R3d, one smoothing pass, the old loop's (t_ops_loop(), smoothing): the engine's pass
    // (smooth_all_vertices(1)) under TetWild's rules, AMIPS, the stored quality refreshed first,
    // the frames off, m_t_ops on as in the old loop. The vertex rules read the grow loop's O
    // (on_front(), the labels) through m_t_ops_grow_smooth_role and m_t_ops_grow_side_ok, not the
    // loop's cell-label sides, as 2D's (which says what measured each):
    //  - the domain wall frozen, and a tracked point with no anchor or on the front (below); a
    //    vertex of a tracked curve or surface moves by the engine's held move, inside its tube or
    //    envelope, as in the old loop;
    //  - a front vertex frozen on a curve or a surface (PROVISIONAL: 2D freezes a front vertex
    //    on a curve, its one tracked dimension below the regions; in 3D the level set and a
    //    tracked surface leave a front vertex a curve to slide on, which the old loop's
    //    "level_set" smoothing does not slide on either); off the level set by more than tol it
    //    moves as a vertex of O does (below, and where its role is set); else it slides on the
    //    level set (smooth_front_on_level_set()), (C) asked on each of the slide's tries
    //    (m_t_ops_grow_slide_tries). Invariant (change G', 2D's): a slide takes no front face at
    //    the vertex (O's faces at it in at most one tet of O) further outside [delta - tol, delta
    //    + tol] than it was before the slide, on either side: with g_min and g_max the least and
    //    greatest f on all of the face (tri_lo(), tri_hi()), a position is accepted iff after the
    //    move g_min >= min(delta - tol, g_min before) and g_max <= max(delta + tol, g_max before)
    //    (m_t_ops_grow_front_ok). The front envelope was measured in its place and dropped (step
    //    5, a04bef6612 and a930ca6a1e): it is stricter than the zone delta - tol <= f <= delta +
    //    tol, and lost quality in 8 of 8 cases (Uday 12-17);
    //  - a vertex of O off the front, or a front vertex off the level set, may not end with f
    //    above max(delta + tol, f where it started) (side[v] 1). A vertex off O has no such rule
    //    (Uday 12-17): its rule (f not below min(delta - tol, f where it started)) existed only
    //    to keep the next round's growth quiet, which the exit no longer asks. MEASURED (side by
    //    side, the exit without quiet growth, no claim test, no quality step; with the rule and
    //    without): rounds the same in all 9 of SUBSET9 and the 65 2D cases, outputs different in 4
    //    and 5, worst AMIPS the same in SUBSET9 and lower in 3 2D cases (dd_d_in 60.3 -> 54.9);
    //    R3d's side refusals over SUBSET9 2888 -> 1674 (the rest by the rule for O);
    //  - every move refused if a tet inverts, by the engine's quality veto, or if a front vertex
    //    whose star it changed newly breaks (C) (invariants(), m_t_ops_grow_check); a move off the
    //    tracked surfaces and curves whose full step (C) refuses tries shorter steps
    //    (m_t_ops_grow_smooth_tries).
    // Its moves are not changes for convergence (the exit check reads none of R3's changes).
    // R3 reads the engine's stored state: a vertex's feature dimension is 3 minus its stored
    // order (TetOptimizerMesh::substructure_order_of_vertex()), and the wall is the box rule's
    // planes alone (on_bbox_faces; the engine's smooth_before() refuses those vertices too).
    const auto feature_dim_v = [&](const size_t v) {
        return 3 - int(substructure_order_of_vertex(v));
    };
    // Whether v has a feature point anchor, the engine's ball (feature_point_ball_contains()). An
    // anchored tracked point (stored order 3) off the wall and off the front moves as any vertex
    // of its side: the engine's smoother holds it inside its anchor's ball
    // (smoothing_position_is_allowed()) and its tracked curves and faces in their tubes and
    // envelopes. A tracked point with no anchor has no ball and stays frozen. Why: decided (Uday,
    // step 4), the engine's tracked-feature rules (the point ball) in place of the freeze.
    // MEASURED (s42 against s41, the freeze, the 8 cases, every tracked point anchored, off the
    // wall and the front): moved per round one_edge 3, 1 of 4; wall 1, 1, 0 of 2;
    // double_sphere_through 3, 4, 3, 1, 0 of 40; two_segments 2, 0, 0 of 4; none in point,
    // r10_sphere_convex_a_in, r10_sphere_convex_d_in, r2_sphere_convex_c (outputs identical
    // there). Most refusals are the engine's position checks (its envelope count: the ball, a
    // tube, containment): per round 2 of 2 in r10_sphere_convex_a_in, r10_sphere_convex_d_in and
    // r2_sphere_convex_c, 1 of 3 in point (the other 2 its quality veto). The ball's radius is the
    // envelope's eps, l / 50, and the smoother refuses a solve that ends outside it rather than
    // shortening the step. Rounds unchanged, c_stale 0, every anchor kept within its radius
    // (feature_retention()).
    const auto anchored_v = [&](const size_t v) {
        return m_track_feature_points &&
               m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT;
    };
    // SCRATCH 12-19 morning, log only (env WMTK_GROW_R3X_TRACE=1): refusals where the rule read
    // with bounds alone (today's) would accept: run count, and the first 60 at a corner of a tet
    // the last exit check counted (vtr).
    // The forbidden set of each band as a spatial tree (exit_front(), and the front rule's F zone
    // in R3d, EXPERIMENTAL step 8, sixth try); forb counts its simplices.
    const auto forbidden_trees =
        [&](const std::vector<F3>& faces, const std::vector<E2>& edges, size_t& forb) {
            // The forbidden set of each band (allowed_*_k() false) as a spatial tree over the
            // current mesh: the faces of forbidden tets not between two of them (a point of O lies
            // outside every forbidden tet, so its distance to the closed tet is to these faces),
            // and the forbidden faces, edges and vertices.
            MatrixXd V = MatrixXd::Zero(Eigen::Index(vert_capacity()), 3);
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
                MatrixXi F(Eigen::Index(fs.size()), 3), E(Eigen::Index(es.size()), 2),
                    Pm(Eigen::Index(ps.size()), 1);
                for (size_t i = 0; i < fs.size(); ++i)
                    F.row(Eigen::Index(i)) << int(fs[i][0]), int(fs[i][1]), int(fs[i][2]);
                for (size_t i = 0; i < es.size(); ++i)
                    E.row(Eigen::Index(i)) << int(es[i][0]), int(es[i][1]);
                for (size_t i = 0; i < ps.size(); ++i) Pm(Eigen::Index(i), 0) = int(ps[i]);
                fbvh[k] = std::make_shared<SimplicialComplexBVH>();
                fbvh[k]->init(V, MatrixXi(0, 4), F, E, Pm);
            }
            return fbvh;
        };
    // Log only: each vertex the contact slide moved, its distance to the forbidden set where R3d
    // ends (a tree over the positions then), and whether it took the target itself.
    std::map<size_t, std::pair<double, bool>> slid_end;
    // Log only: vert_capacity() where the last R3 started and ended (new vertices since).
    const auto r3d_smooth = [&](RemeshStats& rs) {
        const double t0 = elapsed();
        if (r3d_mode == 2) { // Task F: the vertices settled where R3d starts
            far_ok.assign(vert_capacity(), 0);
            for (const Tuple& t : get_vertices()) {
                const size_t v = t.vid(*this);
                std::vector<std::pair<size_t, T4>> ring;
                for (const size_t tid : tids_at(v)) ring.push_back({tid, sorted_tet(tid)});
                far_ok[v] = ks_settled(v, ring) ? 1 : 0;
                far_start += far_ok[v];
                ++far_all;
            }
        }
        const size_t band1_0 = smooth_contact_band_n;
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
        std::vector<char> pre_out(nv, 0); // log only (no vertex slides on the level set)
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            was[v] = P(v);
            f0[v] = dist(v);
            const bool wall = !m_vertex_attribute[v].on_bbox_faces.empty();
            const int fd = feature_dim_v(v);
            if (wall) {
                ++rs.d_wall;
            } else if (fd == 0 && !anchored_v(v)) {
                ++rs.d_point;
            } else {
                // A smoothing move answers to the rules on smoothing moves of main.tex,
                // Implementation (the rule on f below, the forbidden-face rule and the inversion
                // test in the after-check, the engine's envelopes and anchors); a front vertex
                // moves as every other vertex, on a tracked curve or surface by the engine's held
                // move. No slide along the level set, no front rule on the front faces at a moved
                // vertex (G') and no freeze of a front vertex on a tracked curve or surface:
                // main.tex states none of them. As 2D's.
                role[v] = 1;
                side[v] = inO_v(v) ? 1 : 0;
                rs.d_ball += fd == 0; // an anchored tracked point
            }
        }
        // WMTK_GROW_BAND_ENERGY: every front vertex given a move above (role 1 or 2; a front
        // vertex on a tracked curve or surface, on the wall or a tracked point stays frozen) is
        // placed by the old loop's front step (role 5, Optimize3d.cpp smooth_after()), with no
        // side rule: the energy decides where it goes. A failing vertex of the exit check (role 3,
        // step 8's contact slide) keeps its slide.
        const double be_t0 = elapsed();
        const double be_tE = elapsed() - be_t0;
        // WMTK_GROW_CUT=slide: R3d does not move a crease vertex (no slide on the level set, no
        // projection, no free move).
        m_t_ops_grow_smooth_role = [&](const size_t v) { return v < nv ? int(role[v]) : 0; };
        m_t_ops_grow_side_ok = [&](const size_t v, const Vector3d& p) {
            if (v >= nv || side[v] == 0) return true;
            const double f = bx->distance(p);
            const bool up_ok = f <= std::max(fdelta + fvtol, f0[v]);
            // Task G3 (WMTK_GROW_R3D_LOW=1): the mirror, f >= min(delta - tau, f before), for a
            // front vertex more than tau off the level set.
            if (!up_ok) { // Task G', log only
                st_reached = true;
                st_why = !up_ok ? "the side bound f <= max(delta + tau, f before)"
                                : "R3D_LOW's lower bound";
            }
            const bool ok = up_ok;
            rs.d_side += ok ? 0 : 1;
            // EXPERIMENTAL env WMTK_GROW_SIDE_FACES=1 (12-19 morning): the front faces at v
            // (a front vertex off the level set) held as the collapse's contact rule holds them
            // and as the slide holds its own: g_max = tri_hi() over all of the face, after the
            // move, at most max(delta + tol, g_max before). Why: the side rule reads v alone;
            // t100033 under c4s, R3d made 11 band edges past delta + tol (up to 1.53 tol) in
            // round 1, each a front edge at a moved front vertex 4.4 tol below the level set.
            // The candidate is written at v already (SmoothVertex.hpp); was[v] is where it was.
            if (!ok || !front1[v]) return ok;
            const bool front_ok = m_t_ops_grow_front_ok(v, was[v], p);
            smooth_contact_band_n += front_ok ? 0 : 1;
            return front_ok;
        };
        std::vector<char> band_refused(nv, 0);
        // EXPERIMENTAL step 8, sixth try: the front rule over the exit's two zones, as 2D's. For
        // a front face at v, out_LS = max(0, delta - tol - g_min, g_max - delta - tol) and out_F
        // = max(0, d_F(v) - l_k) (PROVISIONAL: at v alone, the tree over the positions where the
        // pass starts; no forbidden set: infinite). After the move, where out_F < out_LS the
        // face may end no further outside the union of the zones than before (out_F' <=
        // min(out_LS, out_F)); elsewhere G' as before. fz_n, fz_ok: faces the F zone decided, of
        // them accepted (log only).
        size_t forb_n = 0, fz_n = 0, fz_ok = 0;
        const auto ftree = forbidden_trees(all_faces(), all_edges(), forb_n);
        const auto out_F = [&](const size_t v, const Vector3d& p) {
            const auto& t = ftree[size_t(std::max(0, band_v(v)))];
            if (!t) return std::numeric_limits<double>::infinity();
            return std::max(0., std::sqrt(t->squared_dist(p)) - l_term);
        };
        m_t_ops_grow_front_ok = [&](const size_t v, const Vector3d& x, const Vector3d& q) {
            // WMTK_GROW_CUT=sheet: the slide's own test (|f(q) - delta| <= tol,
            // smooth_front_on_level_set()) read at tau, so a slid vertex stays on the level set.
            // The slide's alone (role 2): step 8's contact slide (role 3) and the moves of front
            // vertices off the level set (front1) ask this rule too, and leave the level set.
            if (v < nv && role[v] == 2 && std::abs(bx->distance(q) - fdelta) > fvtol) {
                ++shx.slide_off;
                return false;
            }
            const double of0 = out_F(v, x), of1 = out_F(v, q);
            for (const E2& uw : front_faces(v)) {
                const Vector3d &pu = P(uw[0]), &pw = P(uw[1]);
                const double lo0 = tri_lo(x, pu, pw), hi0 = tri_hi(x, pu, pw);
                const double lo1 = tri_lo(q, pu, pw), hi1 = tri_hi(q, pu, pw);
                const double ol0 = std::max({0., fdelta - ftol - lo0, hi0 - fdelta - ftol});
                const double ol1 = std::max({0., fdelta - ftol - lo1, hi1 - fdelta - ftol});
                bool ok;
                if (of1 < ol1) {
                    ++fz_n;
                    ok = of1 <= std::min(ol0, of0);
                    fz_ok += ok;
                } else {
                    ok = lo1 >= std::min(fdelta - ftol, lo0) && hi1 <= std::max(fdelta + ftol, hi0);
                }
                if (ok) continue;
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
        // R3d's level-set slides ask (C) on each try (m_t_ops_grow_slide_tries, TOpsLoop3d.cpp),
        // and its moves of vertices off the input take 2D's tries (m_t_ops_grow_smooth_tries,
        // Optimize3d.cpp smooth_after()). 12-16 night; the only path since 12-17, before it env
        // WMTK_GROW_SLIDE_TRIES=1 and WMTK_GROW_SMOOTH_TRIES=1.
        m_t_ops_grow_smooth_tries = true;
        m_t_ops_grow_slide_tries = true;
        m_grow_contact_why = {};
        m_t_ops_grow_contact_target = [&](const size_t v) { return contact_to.at(v); };
        std::map<size_t, int> refused_why;
        m_t_ops_grow_contact_refused = [&](const size_t v, const int mask) {
            refused_why[v] = mask;
        };
        smooth_all_vertices(1);
        // EXPERIMENTAL step 8, tenth try: the contact slide offered again in the same R3d, after
        // the pass's other moves, as the engine's smoothing iterates, to each vertex v whose last
        // move took it closer to its target t by at least the shortest try's share and that is
        // still farther than l_k / 2 from t and farther than l_k from the forbidden set (the tree
        // where the pass started), until no vertex is offered. A move's rules are unchanged, and
        // so is the fallback (a vertex the pass moved is not halved). The offers end: t is fixed
        // for the pass (the exit check's, within l_k / 2 of the forbidden set there) and only v's
        // own slide moves v between offers; an offer either stops v or has moved it closer to t
        // by the factor 1 - 2^-K at least (K the slide's tries: a free try x + 2^-k (t - x), k <
        // K, shrinks |x - t| by 1 - 2^-k; a held vertex's try is projected onto its curve or
        // surface, so the factor is asked of it), so v is offered at most log(|x0 - t| /
        // (l_k / 2)) / -log(1 - 2^-K) + 1 times, and every offer but the last moves some vertex.
        // The bound needs the test at l_k / 2 from t: the tree alone is built after R3a-c, which
        // can move the forbidden set away from t. MEASURED (s8v8, without the offers):
        // r10_sphere_convex_c_in took 30 rounds (c10: 3); its failing vertices in rounds 15-29 lay
        // within [1, 2) l_k of F, nearly all slid at a shorter try, and from round 19 on none was
        // refused at every try. one_edge took 27 rounds: one vertex took a shorter try in rounds
        // 4-7, 10-15 and 19-22, each run ending only when every try was refused.
        size_t again_offers = 0, again_n = 0, again_moved = 0, again_near = 0;
        {
            const double keep =
                1. - std::ldexp(1., -std::max(1, m_params.project_line_search_steps));
            const auto again_ok = [&](const size_t v, const Vector3d& from) {
                const Vector3d& t = contact_to.at(v);
                const double d1 = (P(v) - t).norm();
                return d1 <= keep * (from - t).norm() && d1 > 0.5 * l_term && out_F(v, P(v)) > 0;
            };
            std::vector<size_t> set;
            for (const auto& [v, tg] : contact_to) {
                if (v < nv && role[v] == 3 && tuple_from_vertex(v).is_valid(*this) &&
                    again_ok(v, was[v]))
                    set.push_back(v);
            }
            const std::vector<char> role0 = role;
            const auto why0 = m_grow_contact_why; // the log's first-try reasons: the first offer
            std::set<size_t> offered;
            while (!set.empty()) {
                std::fill(role.begin(), role.end(), char(0));
                std::vector<Vector3d> at;
                for (const size_t v : set) {
                    role[v] = 3;
                    at.push_back(P(v));
                }
                ++again_offers;
                again_n += set.size();
                offered.insert(set.begin(), set.end());
                smooth_all_vertices(1);
                std::vector<size_t> next;
                for (size_t i = 0; i < set.size(); ++i) {
                    const size_t v = set[i];
                    if (!tuple_from_vertex(v).is_valid(*this) || P(v) == at[i]) continue;
                    ++again_moved;
                    if (again_ok(v, at[i])) next.push_back(v);
                }
                set.swap(next);
            }
            role = role0;
            m_grow_contact_why = why0;
            for (const size_t v : offered) {
                if (tuple_from_vertex(v).is_valid(*this)) again_near += out_F(v, P(v)) == 0;
            }
            logger().info(
                "\t[grow] round {} (R3d) contact slide offered again: offers {}, vertices offered "
                "{} (distinct {}), moves taken {}, of the offered within l_k of the forbidden set "
                "where the pass ends {}",
                round,
                again_offers,
                again_n,
                offered.size(),
                again_moved,
                again_near);
        }
        m_t_ops_grow_contact_target = nullptr;
        m_t_ops_grow_contact_refused = nullptr;
        m_t_ops_grow_smooth_tries = false;
        m_t_ops_grow_slide_tries = false;
        // EXPERIMENTAL step 8, fourth try, log: the contact slides taken at t (the first try),
        // taken at a shorter try, refused at every try; and the worst AMIPS of the star of each
        // moved vertex after the pass (its tets reach the forbidden set).
        {
            size_t at_t = 0, shorter = 0, refused = 0, over = 0, gone = 0, off = 0, frozen = 0;
            // Refused at every try: for quality alone, for inversion alone, otherwise.
            size_t r_quality = 0, r_inverted = 0, r_other = 0;
            // Log only: refused at every try, by a reason met at some try (bits as the mask's),
            // with no reason reported, and for inversion and quality alone.
            std::array<size_t, 5> r_bit{};
            size_t r_none = 0, r_inv_q = 0;
            // Tracked vertices (on a tracked curve or surface) given the slide, moved, refused.
            const auto tracked = [&](const size_t v) {
                return size_t(feature_dim_v(v) == 1 || feature_dim_v(v) == 2);
            };
            size_t t_given = 0, t_moved = 0, t_refused = 0;
            slid_end.clear();
            std::vector<double> qs;
            for (const auto& [v, tg] : contact_to) {
                if (v >= nv || !tuple_from_vertex(v).is_valid(*this)) {
                    ++gone;
                    continue;
                }
                if (role[v] != 3) {
                    (on_front(v) ? frozen : off) += 1;
                    continue;
                }
                t_given += tracked(v);
                if (P(v) == was[v]) {
                    ++refused;
                    const auto it = refused_why.find(v);
                    const int mask = it == refused_why.end() ? -1 : it->second;
                    t_refused += tracked(v);
                    (mask == 2 ? r_quality : mask == 1 ? r_inverted : r_other) += 1;
                    for (size_t b = 0; b < 5; ++b) r_bit[b] += mask >= 0 && (mask >> b) & 1;
                    r_none += mask < 0;
                    r_inv_q += mask == 3;
                    continue;
                }
                const bool hit = (P(v) - tg).norm() <= 0.25 * (tg - was[v]).norm();
                (hit ? at_t : shorter) += 1;
                t_moved += tracked(v);
                slid_end[v] = {0., hit};
                double q = 0;
                for (const size_t tid : tids_at(v))
                    q = std::max(q, std::cbrt(get_quality(oriented_tet_vids(tid))));
                qs.push_back(q);
                over += q > m_params.stop_energy;
            }
            // Log only: of the moves to the target, those farther than l_k from the forbidden
            // set where R3d ends, and of them those within l_k by the tree where it started (the
            // forbidden set moved by the pass's later moves).
            size_t far_end = 0, far_moved = 0, forb_end = 0;
            {
                const auto tree_end = forbidden_trees(all_faces(), all_edges(), forb_end);
                for (auto& [v, de] : slid_end) {
                    const size_t k = size_t(std::max(0, band_v(v)));
                    const double inf = std::numeric_limits<double>::infinity();
                    de.first = tree_end[k] ? std::sqrt(tree_end[k]->squared_dist(P(v))) : inf;
                    if (!de.second || de.first <= l_term) continue;
                    ++far_end;
                    far_moved += ftree[k] && std::sqrt(ftree[k]->squared_dist(P(v))) <= l_term;
                }
            }
            std::sort(qs.begin(), qs.end());
            logger().info(
                "\t[grow] round {} (R3d) contact slide: failing front vertices {} (removed by R3 "
                "{}, off the front {}, "
                "frozen {}), given the "
                "slide {}; taken at t {}, at a shorter try {}, refused at every try {} (for "
                "quality alone {}, inversion alone {}, "
                "otherwise {}; a reason at some try: inverted {}, quality {}, position {}, front "
                "rule {}, (C) {}; none reported {}; inversion and quality alone {}); the first "
                "try "
                "refused: inverted {}, quality {}, position {}, front rule {}, (C) {}; the worst "
                "AMIPS of a moved vertex's tets: median {:.4g}, max {:.4g}, above stop_energy {}; "
                "the front rule's F zone decided {}, accepted {}; tracked vertices given the slide "
                "{}, moved {}, refused at every try (halved) {}; moves to the target farther than "
                "l_k from the forbidden set where R3d ends {}, of them within l_k where it "
                "started {}",
                round,
                contact_to.size(),
                gone,
                off,
                frozen,
                at_t + shorter + refused,
                at_t,
                shorter,
                refused,
                r_quality,
                r_inverted,
                r_other,
                r_bit[0],
                r_bit[1],
                r_bit[2],
                r_bit[3],
                r_bit[4],
                r_none,
                r_inv_q,
                m_grow_contact_why[0],
                m_grow_contact_why[1],
                m_grow_contact_why[2],
                m_grow_contact_why[3],
                m_grow_contact_why[4],
                qs.empty() ? 0. : qs[qs.size() / 2],
                qs.empty() ? 0. : qs.back(),
                over,
                fz_n,
                fz_ok,
                t_given,
                t_moved,
                t_refused,
                far_end,
                far_moved);
        }
        // The engine's rounding sweep (round_all_vertices()), as TetWild's local_operations()
        // follows every smoothing pass with it (TetOptimizerMesh::mesh_improvement()). Without it
        // a vertex rounds only where smooth_before() visits it, before its move, so one whose
        // rounding inverted a tet there stays exact although the moves after it may have made its
        // rounding possible. A rounding moves no double position (it sets the exact position to
        // it) and is refused if a tet at the vertex inverts; it asks no invariants(), so it is not
        // checked against (C), as smooth_before()'s rounding is not; the end of R3 reads every
        // vertex's (C) again (c_stale). MEASURED (s41 against s40, the 8 cases, 30 rounds): the
        // sweep rounded 0 vertices in every round, the outputs byte-identical to the loop without
        // it; every vertex was rounded where R3b starts and after R3d's smoothing (s40).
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
        double be_dmax = 0.; // largest |f - delta| / tol over the moved front vertices, after
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (v < nv && band_refused[v] && P(v) == was[v]) {
                ++rs.d_band_v;
                rs.d_band_v_pre += pre_out[v];
            }
            if (v >= nv || P(v) == was[v]) continue;
            ++rs.d_moved;
            rs.d_moved_front += role[v] == 2;
            if (role[v] == 5 || role[v] == 6) {
                be_dmax = std::max(be_dmax, std::abs(dist(v) - fdelta) / ftol);
            }
            const int fd = feature_dim_v(v);
            rs.d_moved_feature += fd == 1 || fd == 2;
            rs.d_moved_point += fd == 0;
        }
        rs.d_off_after = front_off();
        rs.t_smooth = elapsed() - t0;
        logger().info(
            "\t[grow] round {} (R3d): one smoothing pass, vertices moved {}, of "
            "them on the front {}, on a tracked curve or surface {}, tracked points {}; frozen: "
            "the domain wall {}, tracked points {}, front vertices on a curve or a surface {}; "
            "refused: the side of the level set {}, a front vertex newly breaking (C) {}, a front "
            "face further outside delta +- tol than before the slide (change G') {} positions (of "
            "them AMIPS moves of front vertices off the level set {}), the sliding vertices it "
            "left in place {} (of them with a front face outside delta +- tol "
            "where the pass started {}; such sliding vertices {}); the engine (its counts include "
            "the level-set slide's inner solves): accepted {}, pre-inverted {}, envelope {}, "
            "inverted {}, quality {}; front vertices off the level set by more than tol {} -> {}; "
            "R3d {:.3f} s",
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
            rs.t_smooth);
        logger().info(
            "\t[grow] round {} (R3d): the rounding sweep rounded {} vertices, un-rounded left {}; "
            "side-face refusals (run total) {}; faces refined (WMTK_GROW_R3_EXACT, run total) {}; "
            "refusals the bounds alone would accept (WMTK_GROW_R3X_TRACE, run total) {}; "
            "branch-and-bound reads (WMTK_GROW_R3_BB, run total) {}",
            round,
            rs.d_rounded,
            rs.ur_left,
            size_t(0),
            size_t(0),
            size_t(0),
            size_t(0));
        if (face_cache_mode != 0)
            logger().info(
                "\t[grow] round {} face cache (WMTK_GROW_FACE_CACHE={}, run totals): queries {}, "
                "hits {}, entries {} / {} / {}",
                round,
                face_cache_mode,
                fc_queries,
                fc_hits,
                fc_max.size(),
                fc_lo.size(),
                fc_ref.size());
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
    // Front vertices breaking (C) with size >= l_k (the take's own test, TAKE_CHECK).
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
    // Task X1 (12-20 night), log only (env WMTK_GROW_X1=1). After Growth (just before the exit
    // check) and after each R3 phase: (A1) fold edges of count_folds(), those whose two faces are
    // both level-set faces (a face of an unclaimed tet with an outside corner, as Task G2's line)
    // and the others; (A2) tets above stop_energy; (A3) front vertices with |f - delta| > vtols[0]
    // and the largest |f - delta| over the config's tol; (A4) the label debt: unclaimed tets with
    // no outside corner (ks_cls()), and of them those with four on corners. (B) at the Growth
    // line from round 2 on: the tets of O now that were not tets of O at the end of the previous
    // R3, split into those in that R3's label debt, those that did not exist then (made by this
    // round's cuts), and the others; fold edges on an edge of a tet claimed from the debt. (C) for
    // each debt tet at the end of an R3, the phase where it entered the debt: a tet that did not
    // exist at the previous line (made by that phase), or an existing tet, with the class changes
    // of its corners since the previous line. Tets are compared by their sorted vertex ids.
    const auto x1_scan = [&](const std::string& tag, const int rnd) { return; };
    // Task X2 (12-20 night), log only (env WMTK_GROW_X2=1). Follows the edges listed in
    // WMTK_GROW_X2_EDGES ("a-b,c-d", by end vertices) and, with WMTK_GROW_X2_ALL1=1, every fold
    // edge after round 1's Growth, while both ends exist (a vertex is gone once a collapse removed
    // it). Per phase: each collapse attempt of the edge itself or of another edge of a claimed tet
    // around it, each swap whose old cells hold both tets of one of its front faces, each move of
    // an end vertex, by outcome (the event that ended it and the refusal counters it moved, as Task
    // T1). At each Growth line and after R3d: what the edge is (X2 DESC); at each Growth line: the
    // tip tests on it and whether its star changed since the last R3 (X2 GROWTH). For each
    // followed fold edge gone in a phase: the first collapse done that touched it (X2 GONE).
    const auto x2_scan = [&](const std::string& tag, const int rnd) {
        return;
        // the phase that just ended: attempts by edge, what and outcome
        // fold edges gone in the phase that just ended
    };
    // Task G, log only (WMTK_GROW_GLOG=1 or any of the three switches): the fold edges
    // (count_folds()) by how many of their two front faces are level-set faces (the unclaimed tet
    // across has a corner with f - delta > tau).
    const auto g_folds = [&](const int rnd, const char* when) { return; };
    // Task G, log only (WMTK_GROW_GSTEP=1): after each R3 step, the fold edges of count_folds()
    // (stored labels, by level-set faces, g_folds()) and the fold edges of fold_count_on_faces()
    // over every tet with every tet read by the label rule (g2_count(), the labels
    // WMTK_GROW_NOFOLD_R3 tests with).
    const auto g_step = [&](const int rnd, const char* when) { return; };
    // Task G', log only (WMTK_GROW_GSTEP=2): after Growth and after each R3 step, the fold edges of
    // count_folds() with the stored labels, those added since the last read (by vertex ids), and
    // the fold edges with every tet read by C3's label rule (g3_label()); after Growth and after R3
    // the list with each edge's kind and the read at which it was last added.
    const auto gp_step = [&](const int rnd, const char* when, const bool list) { return; };
    // Task G', log only (WMTK_GROW_STUCK=N): from round N, the tets above stop_energy at the start
    // of R3 (st_set), each with its corners; every try of R3 whose cavity holds one, with the first
    // test that refused it (st_why; "engine": refused before the after-check was reached), and
    // after R3 whether each tet is still there.
    std::set<T4> st_set;
    std::string st_cur;
    T4 st_tet{};
    int st_step = 0;
    bool st_active = false;
    const auto st_finish = [&](const int rnd) {
        if (!st_track) return;
        logger().info(
            "\t[grow] round {} STUCK try at tet ({}, {}, {}, {}): {} (R3 step {}): {}{}",
            rnd,
            st_tet[0],
            st_tet[1],
            st_tet[2],
            st_tet[3],
            st_cur,
            st_step,
            st_reached ? st_why
                       : std::string(
                             "engine (refused before the after-check: link condition, the engine's "
                             "quality rule or inversion)"),
            st_also.empty() ? std::string() : "; " + st_also);
        st_track = false;
    };
    const auto st_tetline = [&](const T4& q) {
        std::string s;
        for (const size_t v : q)
            s += fmt::format(
                " v{} class {} f-delta {:.3g} tol{}",
                v,
                ks_cls(v),
                (f_band(0, v) - deltas[0]) / tols0[0],
                "");
        return s;
    };
    st_begin_fn = [&](const int kind,
                      const size_t a,
                      const size_t b,
                      const std::vector<size_t>& tids) {
        st_finish(round);
        if (!st_active) return;
        for (const size_t tid : tids) {
            const T4 q = sorted_tet(tid);
            if (st_set.count(q) || std::cbrt(get_quality(oriented_tet_vids(tid))) >
                                       m_params.stop_energy) { // also a tet made poor during R3
                st_track = true;
                st_tet = q;
                break;
            }
        }
        if (!st_track) return;
        st_reached = false;
        st_why.clear();
        st_also.clear();
        st_step = fd_phase == 0 ? (10) : r3_step;
        if (kind == 0)
            st_cur = fmt::format("collapse {} -> {}", a, b);
        else if (kind == 2)
            st_cur = fmt::format("move of {}", a);
        else if (kind == 3)
            st_cur = fmt::format("split of {}-{}", a, b);
        else {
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
            st_cur =
                common.size() == 2
                    ? fmt::format("swap of edge {}-{} ({} tets)", common[0], common[1], tids.size())
                    : fmt::format(
                          "swap of a face ({} tets, {} common vertices)",
                          tids.size(),
                          common.size());
        }
    };
    const auto st_start = [&](const int rnd) {
        st_active = st_round > 0 && rnd >= st_round;
        st_set.clear();
        if (!st_active) return;
        for (const size_t tid : all_tids()) {
            const double q = std::cbrt(get_quality(oriented_tet_vids(tid)));
            if (!(q > m_params.stop_energy)) continue;
            const T4 t = sorted_tet(tid);
            st_set.insert(t);
            logger().info(
                "\t[grow] round {} STUCK tet ({}, {}, {}, {}) label {} energy {:.4g}:{}",
                rnd,
                t[0],
                t[1],
                t[2],
                t[3],
                m_tet_attribute[tid].label,
                q,
                st_tetline(t));
        }
    };
    const auto st_end = [&](const int rnd) {
        st_finish(rnd);
        if (!st_active) return;
        for (const T4& t : st_set) {
            const auto tid = alive_tet(t);
            logger().info(
                "\t[grow] round {} STUCK after R3: tet ({}, {}, {}, {}) {}",
                rnd,
                t[0],
                t[1],
                t[2],
                t[3],
                tid ? fmt::format(
                          "still there, energy {:.4g}",
                          std::cbrt(get_quality(oriented_tet_vids(*tid))))
                    : std::string("gone"));
        }
        for (const size_t tid : all_tids()) { // the tets above stop_energy R3 leaves
            const double q = std::cbrt(get_quality(oriented_tet_vids(tid)));
            if (!(q > m_params.stop_energy)) continue;
            const T4 t = sorted_tet(tid);
            logger().info(
                "\t[grow] round {} STUCK left by R3: tet ({}, {}, {}, {}) label {} energy "
                "{:.4g}{}:{}",
                rnd,
                t[0],
                t[1],
                t[2],
                t[3],
                m_tet_attribute[tid].label,
                q,
                st_set.count(t) ? " (there at the start of R3)" : " (made during R3)",
                st_tetline(t));
        }
        st_active = false;
    };
    const auto remesh_r3 = [&](RemeshStats& rs) {
        r3_begin();
        in_r3 = true; // Task G'
        st_start(round); // Task G', log only
        rs.q_start = worst_amips();
        flat_scan("after growth");
        keep_scan("after growth"); // Task B1
        r1_io_count(true); // Task K-3, log only
        double t0 = elapsed();
        rs.splits = r3a_split(rs);
        // WMTK_GROW_CUT=refine: of the round's tip edges, those R3a split, and their midpoints
        // (a new neighbour of both ends at the edge's midpoint), read again after R3.
        rs.t_a = elapsed() - t0;
        if (frames) write_debug_frame(fmt::format("r{}S1_split", round));
        rs.q_a = worst_amips();
        flat_scan("after R3a");
        g_step(round, "after R3a"); // Task G, log only
        p1_free(round, "R3a (length splits)"); // Task RC1, measure only
        gp_step(round, "after R3a", false); // Task G', log only
        x1_scan("after R3a", round); // Task X1, log only
        x2_scan("after R3a", round); // Task X2, log only
        keep_scan("after R3a"); // Task B1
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
        r3_step = 0; // Task K: the step, for the per-step counts
        // Task T1, log only (WMTK_GROW_T1=1, round 1's R3b only): each collapse attempt by the
        // event that ended it (op_event) and the refusal counters it moved, with its wall time from
        // the attempt event to the outcome event; attempts per edge; and attempts of an operation
        // (directed edge) refused before whose neighbourhood -- the vertices of the tets around
        // either end -- no collapse done since then has touched.
        r3b_collapse(rs);
        fd_phase = 0;
        if (frames) write_debug_frame(fmt::format("r{}S2_collapse", round));
        rs.t_b = elapsed() - t0;
        rs.q_b = worst_amips();
        flat_scan("after R3b");
        g_step(round, "after R3b"); // Task G, log only
        p1_free(round, "R3b (length collapses)"); // Task RC1, measure only
        gp_step(round, "after R3b", false); // Task G', log only
        x1_scan("after R3b", round); // Task X1, log only
        x2_scan("after R3b", round); // Task X2, log only
        keep_scan("after R3b"); // Task B1
        // The quality step runs only under the switches built on it (comment at r3q_ops()).
        flat_scan("after the quality step");
        g_step(round, "after the quality step"); // Task G, log only
        p1_free(round, "the quality step"); // Task RC1, measure only
        gp_step(round, "after the quality step", false); // Task G', log only
        x1_scan("after the quality step", round); // Task X1, log only
        x2_scan("after the quality step", round); // Task X2, log only
        keep_scan("after the quality step"); // Task B1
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
        r3_step = 3; // Task K: the step, for the per-step counts
        r3c_swap(rs);
        fd_phase = 0;
        if (frames) write_debug_frame(fmt::format("r{}S3_swap", round));
        rs.t_c = elapsed() - t0;
        rs.q_c = worst_amips();
        flat_scan("after R3c");
        g_step(round, "after R3c"); // Task G, log only
        p1_free(round, "R3c (swaps)"); // Task RC1, measure only
        gp_step(round, "after R3c", false); // Task G', log only
        x1_scan("after R3c", round); // Task X1, log only
        x2_scan("after R3c", round); // Task X2, log only
        keep_scan("after R3c"); // Task B1
        fd_phase = 3;
        r3_step = 4; // Task K: the step, for the per-step counts
        if (r3d_mode != 1) r3d_smooth(rs); // Task F: WMTK_GROW_R3D=off skips R3d
        fd_phase = 0;
        if (r3d_mode != 0) {
            logger().info(
                "\t[grow] round {} R3d (WMTK_GROW_R3D={}): vertices settled by the bounds "
                "where R3d starts {} of {}; moves refused as not settled {}",
                round,
                r3d_mode == 1 ? "off" : "far",
                far_start,
                far_all,
                far_refused);
            far_start = far_all = far_refused = 0;
        }
        if (frames) write_debug_frame(fmt::format("r{}S4_smooth", round));
        flat_scan("after R3d");
        { // Task RC1, measure only: after remeshing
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
        g_folds(round, "after R3"); // Task G, log only
        if (g_any) g_scan(round, "after R3"); // Task G1 (G5)
        in_r3 = false; // Task G'
        st_end(round); // Task G', log only
        gp_step(round, "after R3", true); // Task G', log only
        x1_scan("after R3d", round); // Task X1, log only
        x2_scan("after R3d", round); // Task X2, log only
        keep_scan("after R3d"); // Task B1
        r1_io_count(false); // Task K-3, log only
        r3_end(rs);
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
    // settle_mark above "vertex" (see the level's parse): the exit check's test of the front
    // edges and faces, and the splits of those that fail. The front vertices get the vertices'
    // test, counted only (a vertex is not split).
    struct ExitFront
    {
        size_t edges = 0, faces = 0, verts = 0; // front simplices tested
        size_t e_fail = 0, f_fail = 0, v_fail = 0; // failing (edges and faces: not exempt)
        size_t e_small = 0, f_small = 0; // failing, exempt by the size floor
        size_t v_small = 0; // vertices failing, exempt by the size floor (every edge < l_k)
        size_t v_self = 0; // vertices failing, skipped: no forbidden simplex in Cl St(v)
        size_t v_kept = 0; // failing after R3, not halved: not in the fallback's set
        // Log only: failing vertices the last R3d's contact slide moved; of them those that
        // took the target, and those within l_k of the forbidden set where that R3d ended.
        size_t v_again = 0, v_again_t = 0, v_again_near = 0;
        // Log only: failing vertices made by the last R3 (its splits), and made after it.
        size_t v_new_r3 = 0, v_new_after = 0;
        std::array<size_t, 4> tr_op{}, tr_par{}; // log only: the trace's counts (above)
        size_t tr_shown = 0;
        size_t e_split = 0, f_split = 0, n_split = 0; // splits: edges, faces, the faces' new edges
        // Log only: the failing vertices past the level set, and by distance to the forbidden set
        // in l_k: no forbidden set, [1, 2), [2, 4), [4, 8), [8, 16), >= 16; the forbidden
        // simplices.
        size_t halved = 0; // vertices whose sizing scalar was halved
        size_t v_past = 0, forb = 0, e_past = 0; // e_past: failing edges, midpoint past
        size_t v_star = 0, e_star = 0, f_star = 0; // failing, a forbidden simplex in a tet at it
        std::array<size_t, 6> v_bin{};
        std::vector<Vector3d> pts; // log only: the failing midpoints and centroids
        double dev = 0; // log only: their largest |f - delta| / tol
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
    // "edge" tests the midpoints of the front edges, "face" the centroids of the front faces. No
    // excuse, no split, no change of the sizing. tols[0] is max_tol and vtols[0] is tau.
    const auto exit_front = [&](const bool split) {
        ExitFront x;
        contact_to.clear();
        if (split) return x;
        const auto front_at = [&](const std::vector<size_t>& ts) {
            for (const size_t t : ts)
                if (band_t(t) < 0) return true;
            return false;
        };
        std::vector<E2> fail_e;
        for (const E2& e : (settle_level == 1 ? all_edges() : std::vector<E2>{})) {
            if (band_e(e[0], e[1]) < 0 || !front_at(tids_at_edge(e[0], e[1]))) continue;
            ++x.edges;
            if (dist_k(0, 0.5 * (P(e[0]) + P(e[1]))) > deltas[0] + tols[0]) fail_e.push_back(e);
        }
        std::vector<F3> fail_f;
        for (const F3& f : (settle_level == 2 ? all_faces() : std::vector<F3>{})) {
            if (band_f(f) < 0 || !front_at(tids_at_face(f))) continue;
            ++x.faces;
            if (dist_k(0, (P(f[0]) + P(f[1]) + P(f[2])) / 3.) > deltas[0] + tols[0])
                fail_f.push_back(f);
        }
        std::vector<size_t> fail_v;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!on_front(v)) continue;
            ++x.verts;
            const bool beyond = dist_k(0, P(v)) > deltas[0] + vtols[0];
            x.v_past += beyond;
            if (beyond || breaks_c(v)) fail_v.push_back(v);
        }
        x.e_fail = fail_e.size();
        x.e_past = fail_e.size();
        x.f_fail = fail_f.size();
        x.v_fail = fail_v.size();
        for (const E2& e : fail_e) x.pts.push_back(0.5 * (P(e[0]) + P(e[1])));
        for (const F3& f : fail_f) x.pts.push_back((P(f[0]) + P(f[1]) + P(f[2])) / 3.);
        for (const Vector3d& q : x.pts)
            x.dev = std::max(x.dev, std::abs(dist_k(0, q) - deltas[0]) / tols[0]);
        return x;
    };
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
    // SCRATCH 12-19 night, measurement only (WMTK_GROW_SHEET_TRACE=1): per fold edge
    // (count_folds()), its two offset faces, the tets at each (label, smallest altitude; an
    // unclaimed one's smallest f over a barycentric grid of 165 points and the dimension of the
    // input feature nearest there; a claimed one's corners within tau of delta), and every corner
    // of those tets: f - delta, its class under tau, the step that made it. Flags per fold, the
    // coordinator's classes, read mechanically: b, an unclaimed tet at a fold face reads f below
    // delta - tol at a point whose nearest feature is an edge or vertex of the input (a curved
    // sheet; b-plane if a face); c, a claimed tet at a fold face with 4 corners within tau of
    // delta and its centroid nearest an edge or vertex of the input; g, a corner of the two faces
    // with f in (delta + tau, delta + tol] made by a step other than R1, R2, S, M.
    // WMTK_GROW_TIP_MEAS (measurement only, one offset): the band's volume past delta + tol. A
    // band tet can hold such a point only if some face's exact max of f exceeds delta + tol (the
    // faces read only where min over corners of f + the longest edge at the corner exceeds it, f
    // being 1-Lipschitz); each such tet's past part by 256 fixed uniform samples. Why: a uniform
    // sample of the whole band (gen_mm2.py, 3e5 points) cannot see a tip of tol width at a few
    // edges; this reads every tet that can hold one.
    {
        uint64_t x = 88172645463325252ull;
        const auto u = [&]() {
            x ^= x << 13, x ^= x >> 7, x ^= x << 17;
            return double(x >> 11) / double(1ull << 53);
        };
        for (int i = 0; i < 256; ++i) {
            std::array<double, 3> a{{u(), u(), u()}};
            std::sort(a.begin(), a.end());
        }
    }
    const auto tip_vol = [&](const char* when) { return; };
    // WMTK_GROW_TIP_MEAS: the round's growth splits (cut_rec) by kind, and of them those within
    // tol of a vertex that existed at the split (a lower id: growth removes none and a split's
    // vertex takes the next slot) and is not one it may lie near by construction (CutRec::ex).
    const auto near_cuts = [&]() { return; };
    init_vertex_order();
    // Task G', log only (WMTK_GROW_STUCK): the collapse and swap hooks' refusals of a tracked try.
    if (st_round > 0) {
        auto ic = m_t_ops_grow_collapse_vertex;
        m_t_ops_grow_collapse_vertex = [&, ic](const size_t a, const size_t b) {
            if (in_r3 && st_begin_fn) st_begin_fn(0, a, b, tids_at(a));
            const size_t cf0 = hook_rs ? hook_rs->c_flat : 0;
            const bool r = ic(a, b);
            if (!r && st_track) {
                st_reached = true;
                st_why = hook_rs && hook_rs->c_flat > cf0
                             ? "the collapse hook: a ring tet at MAX_ENERGY (c_flat)"
                             : "the collapse hook: crease, band energy, front_ok or substructure "
                               "(o_rules_front / o_rules_sub)";
            }
            return r;
        };
        auto is = m_t_ops_grow_swap_hook;
        m_t_ops_grow_swap_hook = [&, is](const std::vector<size_t>& tids, const bool surface) {
            if (in_r3 && st_begin_fn) st_begin_fn(1, 0, 0, tids);
            const size_t so0 = swap_hook_rs ? swap_hook_rs->s_o : 0,
                         st0 = swap_hook_rs ? swap_hook_rs->s_tracked : 0;
            const bool r = is(tids, surface);
            if (!r && st_track) {
                st_reached = true;
                st_why = swap_hook_rs && swap_hook_rs->s_o > so0
                             ? "the swap hook: substructure order (s_o)"
                         : swap_hook_rs && swap_hook_rs->s_tracked > st0
                             ? "the swap hook: tracked edge (s_tracked)"
                             : "the swap hook: another of its tests";
            }
            return r;
        };
    }
    // Task L0 (12-21), log only (env WMTK_GROW_X12=1): at each fold edge e (count_folds()) with two
    // level-set faces, its sector (the claimed tets at e) and two label-only tries, each rolled
    // back: R releases every tet of the sector (only if all are four on), R1 only the sector's tet
    // with the most front faces (only if the sector has more than one tet). A try sets the tets'
    // labels to 0, then the faces, edges and vertices of the released tets by closure (in no
    // claimed tet: label 0 and no band entry; as X7's after-check), and reads: (C) at the released
    // tets' vertices (take(), TAKE_CHECK: the breaking tets with their size in l_k, and the
    // simplices of O not in Cl St_O(s)); the fold edges (fold_edge_test(), any kind) over the edges
    // of the released tets and of the tets sharing a face with them, before -> after; edges there
    // with more than two front faces after that had fewer before; released tets with no front face;
    // the exact min of f - delta over the released tets (DIPQ). Everything is restored. Fold edges
    // with one or no level-set face are counted only.
    const auto x12_moment = [&](const std::string& when) {
        return;
        // one try: release tids, read, restore
    };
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
    // Change A2 (U12), log only: the tracked complexes as the faces give them now, each tracked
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
    for (round = 1; round <= max_rounds; ++round) {
        const double t_round = elapsed();
        if (!lk_low_state().same_topology(lk_low0)) ++lk_low_bad;
        n3_made.clear(); // Task N-3, log only
        n3_hold.clear();
        x10_def.clear(); // Task X10
        x11_depth.assign(
            vert_capacity(),
            0); // Task X11: every vertex Growth begins with has depth 0
        x11_left.clear();
        x11_left_near.clear();
        n3_in_growth = true;
        // The round's R3 counts.
        RemeshStats rs;
        bool r12_exit = false; // the exit check before R3 passed
        double t_r3 = 0;
        // SCRATCH 12-19 night, measurement only: the per-round time line's starting values and
        // the growth and exit-check times.
        const std::array<double, 5> tl0{
            {certx.time_s[0] + off_search_s[0],
             certx.time_s[1] + off_search_s[1],
             csx.time_s,
             c7x.time_s,
             fhx.time_s}};
        double tl_grow = 0, tl_exit = 0;
        egx = EStats{}; // WMTK_GROW_ROOT_SEARCH=e: the round's gate counts
        cut_round = round; // WMTK_GROW_CUTLOG
        flat_scan("at the round start");
        wsx = WStats{}; // c4w / c7w: the round's counts
        crx = CRStats{}; // WMTK_GROW_CLAIM_REFUSED: the round's counts
        e12x = E12Stats{};
        shx = SheetStats{}; // WMTK_GROW_CUT=sheet: the round's counts
        // Task E (12-20): sheet_tip_memo, sheet_tipf_memo and d_edge_memo are kept across rounds
        // (they were cleared here). Their keys are the exact positions (with k, fixed) and their
        // values depend on nothing else (f, the input's pieces, delta, tol and thr are fixed for
        // the run), so a kept entry is the answer the function would give again; a vertex R3
        // moved has a new key. MEASURED 12-20 (runs/in1_e1, macOS sample of round 3's Growth,
        // sheet20): sheet_tip()'s e12_edge_max() 69% of the take's time, in a round that cut 16
        // edges. Their sizes are logged (memory).
        logger().info(
            "\t[grow] round {} memo sizes (kept across rounds, Task E): sheet_tip {}, "
            "sheet_tip_face {}, D edge {}, D face {}",
            round,
            sheet_tip_memo.size(),
            sheet_tipf_memo.size(),
            d_edge_memo.size(),
            d_face_memo.size());
        struct FrontV
        {
            double q, f;
            int k;
            size_t v;
        };
        std::vector<FrontV> F;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!on_front(v)) continue;
            const int k = band_v(v);
            const double f = dist_k(k, P(v));
            F.push_back({f / deltas[size_t(k)], f, k, v});
        }
        std::sort(F.begin(), F.end(), [&](const FrontV& p, const FrontV& q) {
            if (p.q != q.q) return p.q < q.q;
            if (p.k != q.k) return p.k < q.k;
            if (p.f != q.f) return p.f < q.f;
            return p.v < q.v;
        });
        size_t batches = 0;
        TakeStats st;
        std::vector<size_t> claimed_vs;
        size_t q1_takes = 0, q1_after_q2 = 0, q2_takes = 0;
        std::set<size_t> q2_pushed, q2_no_restore;
        {
            using Key = std::tuple<double, int, double, size_t>;
            const auto key = [&](const size_t v) {
                const int k = band_v(v);
                const double f = dist_k(k, P(v));
                return Key{f / deltas[size_t(k)], k, f, v};
            };
            std::set<Key> queue1, queue2;
            std::set<size_t> restored;
            for (const FrontV& x : F) queue1.insert(key(x.v));
            std::vector<size_t> pre_ring;
            size_t pre_vcap = 0;
            const auto note_pre = [&](const size_t s) {
                pre_ring = link(s);
                pre_ring.push_back(s);
                pre_vcap = vert_capacity();
            };
            // SCRATCH 12-19 evening, measurement only (WMTK_GROW_FOLD_TRACE=1): the folds
            // (count_folds()) after each take that changed the mesh, diffed with those before
            // it; the first WMTK_GROW_FOLD_TRACE_DETAIL (default 3) takes that raise the count,
            // and every take at WMTK_GROW_FOLD_TRACE_S, logged in full.
            const size_t ft_detail_max = [] {
                const char* e = static_cast<const char*>(nullptr);
                return e != nullptr ? size_t(std::stoull(e)) : size_t(3);
            }();
            // SCRATCH FOLD_TRACE, log only: fold edge e, its two faces, their vertices, and
            // the tets at e (an unclaimed one with its edges' searches and faces' max of f).
            const auto ft_check = [&](const size_t s, const char* where, const size_t vcap0) {
                return;
            };
            sg_valid = false; // c4s / c7s: R3 moved and removed vertices; built again at need
            os_done_tip_e.clear();
            os_done_d_e.clear();
            os_done_rdip.clear();
            os_done_tip_f.clear();
            os_done_d_f.clear();
            const auto after_take = [&](const size_t s, const size_t splits0) {
                if (depth_defer >= 0) { // Task X11: the new vertices' depth
                    const uint32_t d = x11_dep(s);
                    if (x11_depth.size() < vert_capacity()) x11_depth.resize(vert_capacity(), 0);
                    for (size_t m = pre_vcap; m < vert_capacity(); ++m) x11_depth[m] = d + 1;
                }
                ++batches;
                stopped = !positively_oriented(round, batches);
                // After an operation (or a gap cut and an operation) at s that changed the mesh or
                // O: "insert in queue Q1 the front vertices in the closed stars of s, of the
                // vertices of Lk(s) before the operation, and of the vertices that the operation
                // made"; after a vertex of Q2, Lk(s) is read before the gap cut (main.tex,
                // Implementation). pre_ring holds s and Lk(s) as note_pre() read them; the
                // vertices made have indices from pre_vcap on. Q2 is left as it is. Nothing is
                // inserted after an operation that changed nothing.
                if (claimed_vs.empty() && st.splits() == splits0) return;
                std::vector<size_t> w = pre_ring;
                w.push_back(s);
                for (size_t v = pre_vcap; v < vert_capacity(); ++v)
                    if (tuple_from_vertex(v).is_valid(*this)) w.push_back(v);
                for (const size_t x : w) {
                    if (on_front(x)) queue1.insert(key(x));
                    for (const size_t y : get_one_ring_vids_for_vertex(x))
                        if (on_front(y)) queue1.insert(key(y));
                }
            };
            // Change A2, Rule F: after a drain of the list outside a take, the vertices from vc0 on
            // and their one-rings are decided again, as after_take() does for a take's splits
            // under WMTK_GROW_CUT=sheet.
            const auto take_no_split = [&](const size_t s) {
                claimed_vs.clear();
                const size_t splits0 = st.splits();
                note_pre(s);
                const bool ft_took = take(s, st, TAKE_NO_SPLIT, claimed_vs);
                ft_check(s, ft_took ? "take" : "take refused by (C)", pre_vcap);
                if (!ft_took) return false;
                if (q2_pushed.count(s)) q2_no_restore.insert(s);
                after_take(s, splits0);
                return true;
            };
            // "For each s in Q1 ... check if the pre-condition is satisfied. If yes, perform the
            // local growth operation and, if it changed the mesh or O, insert in queue Q1 [the
            // three sets]. If not, insert the vertex s in queue Q2. Keep repeating until Q1 is
            // empty" (main.tex, Implementation). Q1 is taken by the queue key, a vertex off the
            // front dropped. thm:round-ends proves that a round ends (d <= 3); more than 100 x the
            // vertex slots taken from Q1 in one round contradicts it and throws.
            size_t q1_pops = 0;
            const auto drain_q1 = [&]() {
                while (!queue1.empty() && !stopped) {
                    if (++q1_pops > 100 * vert_capacity())
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: round {}: queue1 popped {} times, more than "
                            "100 x the {} vertices (thm:round-ends says a round ends)",
                            round,
                            q1_pops,
                            vert_capacity());
                    const size_t s = std::get<3>(*queue1.begin());
                    queue1.erase(queue1.begin());
                    if (!on_front(s)) continue;
                    // A beyond front vertex is taken as every other: the offset step at it cuts,
                    // then gives up (take()).
                    if (take_no_split(s)) {
                        ++q1_takes;
                        q1_after_q2 += q2_takes > 0;
                        continue;
                    }
                    queue2.insert(key(s));
                    q2_pushed.insert(s);
                }
            };
            // Change A2, Rule F: when queue1 is empty the list is emptied once more; if that split,
            // the new vertices' one-rings are requeued and queue1 is drained again, until the list
            // empties with no split. Without Rule F, drain_q1() alone.
            const auto drain = [&]() { drain_q1(); };
            // Task C8: whole passes to the fixed point (comment at c8_fix_on)
            const auto drain_e = [&]() {
                drain();
                return;
            };
            drain_e();
            // The round order (Uday 12-16, both dimensions): the drain above is the round's first
            // R1, over the whole front. While a vertex of queue2 is restorable (on the front, not
            // restored this round, and not skipped: a restore that changed nothing is not repeated
            // until Cl St(s) changes), R2 restores each restorable vertex of queue2 once and R1
            // runs again over the whole front. Then the exit check: every tet has AMIPS <=
            // stop_energy, and settle_mark's tests pass; if it passes, the run
            // ends without R3, else R3 runs and the next round checks again. The check does not
            // ask that the round's growth was quiet (claimed, cut and released nothing; Uday
            // 12-17): after the drain no front vertex can claim or cut, so a quiet round says only
            // that the last R3 gave growth nothing to do. MEASURED (side by side, quiet growth
            // asked and not): SUBSET9 9 of 9 converge, rounds 26 -> 22, wall 124 -> 105 s; the
            // 65 2D cases 65 of 65, rounds 151 -> 75, wall 32 -> 19 s, 56 of them ending in round
            // 1 with no R3; worst AMIPS up in 3 of 9 (point 19.1 -> 88.0) and 47 of 65, all
            // within stop_energy (largest 88.6 and 94.7). Why the check before R3 (Uday 12-17): R3
            // in a run's last round changes nothing growth reads, and it cost 331 s of the 3D
            // suite's +576 s from checkpoint 1 to 2 (runs p -> u, phase sums). MEASURED after the
            // move (side by side, the 9 cases of SUBSET9 and the 65 2D cases): wall 139 -> 118 s
            // and 31.5 -> 28.5 s, R3 in the last round 25.2 -> 0 s and 3.3 -> 0 s; all still
            // converge, rounds +1 in r2_sphere_convex_a_in only; the exit mesh misses the last R3's
            // polish, worst AMIPS up in 7 of 9 (r10_prism 18.1 -> 30.4) and 21 of 65
            // (dd_regions_in 46.8 -> 76.9), all still within stop_energy. Why R2 and R1 alternate
            // until nothing is restorable, whether or not the last R1 claimed: MEASURED (r1a, R2
            // only after an R1 that claimed nothing), the R1 after R2 usually claims (the restored
            // vertex takes), so R3 runs and the vertices the gap cut made wait a round: one halving
            // per round (wall 3
            // -> 26 rounds; r10_sphere_convex_d_in and r2_sphere_convex_c capped at 30).
            // "When Q1 is empty, take, in any order, every vertex s of Q2 that is on the front and
            // was not taken before in this round, and check each again. If it still breaks the
            // pre-condition, enforce it (one gap cut). If the pre-condition now holds, perform the
            // local growth operation at s. If the gap cut or the operation changed the mesh or O,
            // insert in Q1 [the three sets] ... When every such vertex of Q2 has been taken once,
            // return to the first item. The round ends when Q1 is empty and no vertex of Q2 can be
            // taken" (main.tex, Implementation). restored: the vertices taken from Q2 this round,
            // each recorded at its take. take(TAKE_RESTORED) checks again, makes the gap cut if
            // the pre-condition still breaks, and the operation if it then holds.
            const auto restorable = [&](const size_t s) {
                return on_front(s) && !restored.count(s);
            };
            const auto any_restorable = [&]() {
                for (const Key& q : queue2)
                    if (restorable(std::get<3>(q))) return true;
                return false;
            };
            // the take's split_at() and face_split_w() without what they read from the take (its
            // vertex s, its band k, its (C) check at s, its log-only counters): the same split code
            // (split_mid() at an exact rational fraction; split_face_c() then the exact position)
            // one sweep: G'2, then G'3's return to the fixed point (the caller runs the R2/R1 alternation);
            // false when the sweeps stop
            size_t r1_passes = 1, r2_passes = 0, n_restored = 0, n_nothing = 0;
            std::string per_r1 = fmt::format("{}/{}", st.n_claimed, st.cuts);
            logger().info(
                "\t[grow] round {} R1 pass 1 over the whole front: "
                "claims {}, metric cuts {}; queue2 {}",
                round,
                st.n_claimed,
                st.cuts,
                queue2.size());
            for (;;) { // T6: once, unless WMTK_GROW_EXIT_CUTS=1 (the sweeps after the alternation)
                while (!stopped && any_restorable()) {
                    // R2: each restorable vertex of queue2 once.
                    ++r2_passes;
                    const size_t q2_size = queue2.size(), restored0 = n_restored,
                                 nothing0 = n_nothing, claimed0 = st.n_claimed,
                                 splits00 = st.splits();
                    const std::vector<Key> q2(queue2.begin(), queue2.end());
                    for (const Key& q : q2) {
                        if (stopped) break;
                        const size_t s = std::get<3>(q);
                        if (!queue2.count(q) || !restorable(s)) continue;
                        queue2.erase(q);
                        restored.insert(s);
                        ++q2_takes;
                        ++n_restored;
                        claimed_vs.clear();
                        const size_t splits0 = st.splits();
                        note_pre(s);
                        take(s, st, TAKE_RESTORED, claimed_vs);
                        ft_check(s, "restored take (R2)", pre_vcap);
                        n_nothing += claimed_vs.empty() && st.splits() == splits0;
                        after_take(s, splits0);
                    }
                    logger().info(
                        "\t[grow] round {} R2 pass {}: queue2 {}, taken {} (changed nothing {}), "
                        "splits {}, claims {}",
                        round,
                        r2_passes,
                        q2_size,
                        n_restored - restored0,
                        n_nothing - nothing0,
                        st.splits() - splits00,
                        st.n_claimed - claimed0);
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
                }
                break;
            }
            // Task G', log only: the vertices G1's block made
            if (take_defer > 0 && !stopped) { // Task X10, log only: what each deferred take leaves
                                              // at the end of Growth
                const double dk0 = deltas[0], tk0 = tols0[0], v0 = tols[0];
                double tip_all = 0., dip_all = 0.;
                size_t uns_all = 0;
                for (const size_t s : x10_def) {
                    if (!tuple_from_vertex(s).is_valid(*this)) continue;
                    std::set<size_t> rv{s};
                    for (const size_t y : get_one_ring_vids_for_vertex(s)) rv.insert(y);
                    std::set<size_t> rt;
                    for (const size_t v : rv)
                        for (const size_t tid : get_one_ring_tids_for_vertex(v)) rt.insert(tid);
                    std::set<E2> fe;
                    for (const size_t tid : rt) {
                        if (inO_t(tid)) continue;
                        for (const F3& f : faces_of(sorted_tet(tid))) {
                            if (!inO_f(f)) continue;
                            fe.insert(ekey(f[0], f[1]));
                            fe.insert(ekey(f[1], f[2]));
                            fe.insert(ekey(f[0], f[2]));
                        }
                    }
                    double tip = 0., dip = 0.;
                    std::set<size_t> fv;
                    for (const E2& e : fe) {
                        fv.insert(e[0]);
                        fv.insert(e[1]);
                        const SheetTip st0 = sheet_tip(0, e[0], e[1]);
                        if (st0.tip) tip = std::max(tip, (st0.best - dk0) / tk0);
                        const double fa = dist_k(0, P(e[0])), fb = dist_k(0, P(e[1]));
                        const double bm = edge_min(0, P(e[0]), P(e[1]), fa, fb, dk0 - v0).best;
                        if (bm < dk0 - v0) dip = std::max(dip, (dk0 - bm) / tk0);
                    }
                    size_t uns = 0;
                    for (const size_t v : fv) uns += on_front(v) && !on_level_set(v);
                    tip_all = std::max(tip_all, tip);
                    dip_all = std::max(dip_all, dip);
                    uns_all += uns;
                }
                std::string vs;
                for (const size_t s : x10_def) vs += fmt::format(" {}", s);
                logger().info(
                    "\t[grow] X10 round {} TAKE_DEFER {}: deferred takes {}, vertices:{}; at the "
                    "end of Growth over them: "
                    "largest tip {:.4g} tol, deepest dip {:.4g} tol, front vertices off the level "
                    "set {}",
                    round,
                    take_defer,
                    x10_def.size(),
                    vs.empty() ? " none" : vs,
                    tip_all,
                    dip_all,
                    uns_all);
            }
            if (depth_defer >= 0 &&
                !stopped) { // Task X11, log only: what the vertices left leave at the end of Growth
                const double dk0 = deltas[0], tk0 = tols0[0], v0 = tols[0], tau0 = vtols[0];
                size_t n_ut = 0, n_uns = 0, n_gone = 0, n_tip = 0, n_dip = 0, near1 = 0, near10 = 0;
                double tip_all = 0., dip_all = 0.,
                       near_min = std::numeric_limits<double>::infinity();
                for (size_t i = 0; i < x11_left.size(); ++i) {
                    const size_t v = x11_left[i];
                    near_min = std::min(near_min, x11_left_near[i]);
                    near1 += x11_left_near[i] <= 1.;
                    near10 += x11_left_near[i] <= 10.;
                    if (!tuple_from_vertex(v).is_valid(*this)) {
                        ++n_gone;
                        continue;
                    }
                    size_t ut = 0;
                    std::set<E2> oe, fe;
                    std::set<size_t> sv;
                    for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
                        const T4 q = sorted_tet(tid);
                        bool outside = false;
                        for (const size_t w : q) {
                            sv.insert(w);
                            outside = outside || f_band(0, w) - dk0 > tau0;
                        }
                        if (!inO_t(tid) && !outside) ++ut;
                        for (const E2& e : edges_of_tet(q))
                            if (inO_e(e[0], e[1])) oe.insert(e);
                        if (inO_t(tid)) continue;
                        for (const F3& f : faces_of(q)) {
                            if (!inO_f(f)) continue;
                            fe.insert(ekey(f[0], f[1]));
                            fe.insert(ekey(f[1], f[2]));
                            fe.insert(ekey(f[0], f[2]));
                        }
                    }
                    double tip = 0., dip = 0.;
                    for (const E2& e : oe) {
                        const SheetTip st0 = sheet_tip(0, e[0], e[1]);
                        if (st0.tip) tip = std::max(tip, (st0.best - dk0) / tk0);
                    }
                    for (const E2& e : fe) {
                        const double fa = dist_k(0, P(e[0])), fb = dist_k(0, P(e[1]));
                        const double bm = edge_min(0, P(e[0]), P(e[1]), fa, fb, dk0 - v0).best;
                        if (bm < dk0 - v0) dip = std::max(dip, (dk0 - bm) / tk0);
                    }
                    size_t uns = 0;
                    for (const size_t w : sv) uns += on_front(w) && !on_level_set(w);
                    n_ut += ut;
                    n_uns += uns;
                    n_tip += tip > 0.;
                    n_dip += dip > 0.;
                    tip_all = std::max(tip_all, tip);
                    dip_all = std::max(dip_all, dip);
                    if (i < 40)
                        logger().info(
                            "\t[grow] X11 LEFTEND round {} vertex {} depth {} (f - delta {:.4g} "
                            "tol): unclaimed tets with no outside "
                            "corner {}; largest tip {:.4g} tol; deepest dip {:.4g} tol; front "
                            "vertices off the level set {}",
                            round,
                            v,
                            x11_dep(v),
                            (f_band(0, v) - dk0) / tk0,
                            ut,
                            tip,
                            dip,
                            uns);
                }
                logger().info(
                    "\t[grow] X11 round {} DEPTH_DEFER {}: vertices left {} (no longer existing "
                    "{}); in their stars at the end of "
                    "Growth: unclaimed tets with no outside corner {}, stars with a tip above "
                    "delta + v {} (largest {:.4g} tol), "
                    "with a dip below delta - v {} (deepest {:.4g} tol), front vertices off the "
                    "level set {}; nearest position "
                    "left in an earlier round: least {:.4g} tau, within 1 tau {}, within 10 tau {}",
                    round,
                    depth_defer,
                    x11_left.size(),
                    n_gone,
                    n_ut,
                    n_tip,
                    tip_all,
                    n_dip,
                    dip_all,
                    n_uns,
                    near_min,
                    near1,
                    near10);
            }
            // Task V (WMTK_GROW_SHEET_V3=1): G3, the plane cuts (PLAN.md 4k addendum 3, B6, B9),
            // then R1 over the whole front again and the label (the takes), then W for the split
            // step. Scope: unclaimed tets with no outside corner and an inside corner (read again
            // on the current mesh at each pass). Planes: for each inside corner v of a scope tet,
            // the plane of v's nearest input feature (cx_feat_p()): a face gives its plane; an edge
            // or a vertex gives the plane through the nearest point normal to v - foot; v on the
            // input at an edge or a vertex gives the plane through v normal to the gradient of the
            // first nearest triangle (nearest_pieces()) at the tet's highest corner. A plane cuts
            // only the scope tets at the inside corners that gave it (B6), and the tets its cuts
            // make there.
            // Why: MEASURED (runs/YH3_t33), cutting every scope tet a plane crosses made 621765
            // plane cuts in round 1 before the 4 GB stop (Task W counted 2238 at the corners).
            // NEAREST THING to "the
            // plane of v's foot triangle": the triangle corners are private to ExactBandIntegral.
            // n points to the tet's highest corner. g_P = n . (x - foot). Planes are grouped by n
            // and n . foot rounded to 1e-9 and taken in that key's order. For one plane at a time,
            // every edge of a scope tet with g_P < delta - tau at one end and > delta + tau at the
            // other is cut at g_P = delta, as a rational fraction of the edge (the root's fraction
            // in doubles, made rational, as R1's). Repeated until no such edge is left, then the
            // next plane; planes never interleave (B9). Cut log kind 27.
            // Task X (WMTK_GROW_SHEET_V4=1): rule T* (PLAN.md 4k addendum 5), ONE sweep, no loop.
            // Tip edges: every edge with no outside end (class with tau) whose highest point m is
            // above delta + tol (sheet_tip(), rule M's and KEEP's exact tip test), read at the
            // sweep's start; each treated once, in key order. For each: the nearest input points
            // (c_foot()) at m - eps and m + eps along e (eps = min(0.1 tol, t/2, (L - t)/2); the ends
            // are at most delta + tau, so m is more than tol/2 from both), n1, n2 the unit vectors
            // from them to m (doubles: they only choose a direction). For every inside vertex v
            // in the link of e (f(v) < delta - tau), face (v, p1, p2): t in the face's plane,
            // perpendicular to n1 - n2 (t = n_face x (n1 - n2)), turned to v's side of e; the
            // segment from m to where the ray leaves the triangle; on it the first root of f =
            // delta from m: a march stepping max(|g|, 1e-3 tol) (f is 1-Lipschitz, so no root is
            // passed; rdip_root()'s march, mirrored), then R1's e12_root() on the bracket. The
            // face is split there (engine face split, then the vertex placed at its exact
            // rational point, as face_split_w()) unless: |n1 - n2| < 1e-6; t is undefined (n1 - n2
            // normal to the face); the ray does not enter the face or f stays above delta to the
            // face's boundary; the root is within tau of a corner of the face; a weight of the
            // root is 1e-9 or less (on the face's boundary); the face is tracked or on the box; the
            // face is gone (split before in this sweep). Then e is split at m (rule M's split).
            // Cut log: 28 face root, 29 M under V4.
            // st starts the round at 0: its claims and cuts are the round's.
            if (rs_h) log_h(fmt::format("round {}", round));
            if (rs_c) log_c(fmt::format("round {}", round));
            if (!rs_h && root_search) log_root_search(fmt::format("round {}", round));
            logger().info(
                "\t[grow] round {}: R1 passes {} (claims/metric cuts "
                "per pass: {}), R2 passes {}, vertices restored {} (changed nothing {}), (C) "
                "held on re-check {}",
                round,
                r1_passes,
                per_r1,
                r2_passes,
                n_restored,
                n_nothing,
                size_t(0));
            logger().info(
                "\t[grow] round {}: R1 takes skipped, closed star unchanged {}",
                round,
                size_t(0));
            queue1.clear();
            queue2.clear();
            bool exit_split_after = false; // settle_mark above "vertex": failed at the check
            // Task C2 (part B), log only: would giving up tet t alone keep both sides a manifold,
            // read from the open side W (open tets, with the box boundary as C1's give-up side
            // reads it): the faces of t that W holds through another tet or the box are 1, 2 or 3
            // (any two faces of a tet share an edge), and W holds no other edge or vertex of t
            // (rule R's case list, Task R3's condition 3, with the two sides exchanged)
            const auto exit_check = [&](const char* when) {
                if (stopped) return;
                size_t n_bad = 0;
                double worst = 0;
                for (const size_t tid : all_tids()) {
                    const double q = std::cbrt(get_quality(oriented_tet_vids(tid)));
                    worst = std::max(worst, q);
                    n_bad += q > m_params.stop_energy;
                }
                r12_exit = n_bad == 0;
                // Task G1b, log only: was this exit check held back only by the guard? A failing
                // part counts as the guard's when it is a front vertex not on and not held that is
                // a refused release this round, or dip edges and faces of the KEEP scan no more
                // than those of the tets the guard refused (R); any other failing part (tets above
                // stop_energy, deferred or left vertices, (C), tips, other dips, in-scope
                // inside-outside edges, a settle failure, folds under EXIT_NOFOLD) makes it not the
                // guard's alone.
                bool g_ex_other = n_bad > 0 || (depth_defer >= 0 && !x11_left.empty());
                // Task M (WMTK_GROW_DEPTH_DEFER): no exit in a round whose Growth left a vertex;
                // the exit check reads tets alone, and a vertex left holds an unfinished take.
                if (depth_defer >= 0 && !x11_left.empty()) r12_exit = false;
                std::string ef_what; // WMTK_GROW_EXIT_FULL, its counts for the exit line
                // SCRATCH 12-19 morning, diagnosis only (env WMTK_GROW_EXITLIST=1): the tets the
                // check counts (at most 30): label, AMIPS, edges / l_k, each corner's (f - delta) /
                // tol, tracked dimension, and whether this round made it (id >= the round's
                // starting vertex slots).
                vtr.clear();
                std::string sr_what = "not read";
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
                if (settle_level > 0 && !xw.empty()) { // log only
                    size_t alive = 0, front = 0, below = 0, on = 0, past = 0;
                    for (const size_t v : xw) {
                        if (!tuple_from_vertex(v).is_valid(*this)) continue;
                        ++alive;
                        front += on_front(v);
                        const double d = dist_k(0, P(v)) - deltas[0];
                        (d < -tols[0] ? below : d > tols[0] ? past : on) += 1;
                    }
                    logger().info(
                        "\t[grow] round {} check: of the {} vertices the last after-R3 splits "
                        "made, after R1 alive {}, on the front {}, below the level set {}, on it "
                        "{}, past it {}",
                        round,
                        xw.size(),
                        alive,
                        front,
                        below,
                        on,
                        past);
                }
                {
                    const double t0 = elapsed();
                    const ExitFront x = exit_front(false);
                    exit_split_after = false; // no split, no halving after R3 (B2, B3)
                    r12_exit = r12_exit && x.e_fail == 0 && x.f_fail == 0 && x.v_fail == 0;
                    g_ex_other = g_ex_other || x.e_fail != 0 || x.f_fail != 0 ||
                                 x.v_fail != 0; // Task G1b, log only
                    logger().info(
                        "\t[grow] round {} exit check, front edges and faces "
                        "(settle_mark \"{}\"): edges {} failing {} (shorter than l_k {}), faces "
                        "{} failing {} (longest edge shorter than l_k {}), vertices {} failing {} "
                        "(every edge shorter than l_k {}, skipped: no forbidden simplex in Cl "
                        "St(v) {}; moved by the last contact slide {}, of them to the target {}, "
                        "within l_k where that R3d ended {}; made by the last R3 {}, after it {}); "
                        "splits: edges {}, faces {}, their new edges {}, sizing halved at {}; "
                        "{:.3f} s; "
                        "failing "
                        "vertices past "
                        "the level set {}, by distance to the forbidden set / l_k (none, [1, 2), "
                        "[2, 4), [4, 8), [8, 16), >= 16) {}; forbidden simplices {}; failing with "
                        "a "
                        "forbidden simplex in a tet at them: vertices {}, edges {}, faces {}",
                        round,
                        mark,
                        x.edges,
                        x.e_fail,
                        x.e_small,
                        x.faces,
                        x.f_fail,
                        x.f_small,
                        x.verts,
                        x.v_fail,
                        x.v_small,
                        x.v_self,
                        x.v_again,
                        x.v_again_t,
                        x.v_again_near,
                        x.v_new_r3,
                        x.v_new_after,
                        x.e_split,
                        x.f_split,
                        x.n_split,
                        x.halved,
                        elapsed() - t0,
                        x.v_past,
                        fmt::format(
                            "{} {} {} {} {} {}",
                            x.v_bin[0],
                            x.v_bin[1],
                            x.v_bin[2],
                            x.v_bin[3],
                            x.v_bin[4],
                            x.v_bin[5]),
                        x.forb,
                        x.v_star,
                        x.e_star,
                        x.f_star);
                }
                logger().info(
                    "\t[grow] round {} exit check {} R3: tets above stop_energy {} {} (worst "
                    "{:.4g}); stall refinement: {}{}{}; exit {}",
                    round,
                    when,
                    m_params.stop_energy,
                    n_bad,
                    worst,
                    sr_what,
                    depth_defer >= 0 ? fmt::format(
                                           "; vertices left by WMTK_GROW_DEPTH_DEFER {}",
                                           x11_left.size())
                                     : std::string(),
                    ef_what,
                    r12_exit ? "yes" : "no");
            };
            // c6x: growth, R3, then the exit check (main's order); else the check before R3.
            tl_grow = elapsed() - t_round;
            n3_in_growth = false; // Task N-3: the positions Growth left its vertices at
            std::unordered_map<size_t, Vector3d> n3_pos;
            {
                std::unordered_set<size_t> live;
                for (const Tuple& t : get_vertices()) live.insert(t.vid(*this));
                for (const size_t v : n3_made)
                    if (live.count(v)) n3_pos[v] = P(v);
            }
            x1_scan("after growth", round); // Task X1, log only
            x2_scan("after growth", round); // Task X2, log only
            g_folds(round, "after Growth"); // Task G, log only
            if (g_any) { // Task G1 (G5)
                g_scan(round, "after Growth");
                logger().info(
                    "\t[grow] round {} LC_GUARD Growth: {}; splits restoring (C) so far this round "
                    "{}",
                    round,
                    g_fmt(g_round),
                    st.split_e);
                g_add(g_total, g_round);
                g_round = GRound{};
            }
            { // Change A2, log only: this round's cut rules (comment at CuStats)
                const size_t ue = cus.undec_e, uf = cus.undec_f;
                std::array<size_t, 4> cu_left{}; // after Growth: edges, triangles a clause applies
                                                 // to; edges, triangles undecided
                for (const E2& e : all_edges()) {
                    const int c = cu_eclause(e);
                    cu_left[c > 0 ? 0 : 2] += c != 0;
                }
                for (const F3& f : all_faces()) {
                    const int c = cu_fclause(f);
                    cu_left[c > 0 ? 1 : 3] += c != 0;
                }
                const auto tc = cu_tc_state();
                size_t tc_bad = 0;
                for (const auto& [name, v] : tc) {
                    const auto it = cu_tc0.find(name);
                    tc_bad += it == cu_tc0.end() || it->second != v;
                }
                for (const auto& [name, v] : cu_tc0) tc_bad += tc.count(name) == 0;
                logger().info(
                    "\t[grow] CUTS1 round {} (WMTK_GROW_CUTS=rules{}): splits R1 {}, X {}, D {}, "
                    "TF {}, DF {}, of the triangle splits tracked {}, on the bounding box {}; a "
                    "clause applies and no point passes its bound (must be 0): R1 (|f - delta| <= "
                    "tau / 2) {}, X {}, D {}, TF {}, DF {}; undecided, the extreme value within "
                    "the "
                    "search window (U11, must be 0): edges {}, triangles {}; new vertices whose f "
                    "misses their clause's bound (must be 0) {}; cuts of a simplex with the "
                    "positions of one cut in an earlier round (U18, must be 0) {}; takes deferred "
                    "(TAKE_DEFER, must be 0) {}; vertices left (DEPTH_DEFER, must be 0) {}; "
                    "tracked complexes whose components or V - E + F changed since the start (must "
                    "be 0) {} of {}; give-ups' root cuts with |f - delta| > tau / 2 (must be 0) "
                    "{}; "
                    "after Growth, simplices a clause applies to: edges {}, triangles {}, "
                    "undecided edges {}, triangles {}; noted: give-ups (no cut phase on St(s)) {}, "
                    "takes ended by (C) after a split {}, remeshing operations KEEP refused by the "
                    "rules since the last CUTS1 line {} (KEEP {}); Rule F: list {}, pops {}, "
                    "splits when queue1 was empty {}",
                    round,
                    "",
                    cus.split[1],
                    cus.split[2],
                    cus.split[3],
                    cus.split[4],
                    cus.split[5],
                    cus.tracked,
                    cus.box,
                    cus.nopoint[1],
                    cus.nopoint[2],
                    cus.nopoint[3],
                    cus.nopoint[4],
                    cus.nopoint[5],
                    ue,
                    uf,
                    cus.off,
                    cus.again,
                    x10_def.size(),
                    x11_left.size(),
                    tc_bad,
                    std::max(tc.size(), cu_tc0.size()),
                    cus.rel_tau,
                    cu_left[0],
                    cu_left[1],
                    cu_left[2],
                    cu_left[3],
                    cus.rel,
                    cus.ended,
                    cus.keep,
                    "off",
                    cu_q.size(),
                    cus.pops,
                    cus.end_splits);
                cus = CuStats{};
                cu_seen.clear();
            }
            gp_step(round, "after Growth", true); // Task G', log only
            x12_moment(fmt::format("m1 round {}", round)); // Task L0, log only
            if (!rs_c6x) exit_check("before");
            tl_exit = elapsed() - t_round - tl_grow;
            // EXPERIMENTAL env WMTK_GROW_NO_EXIT=1 (12-18, scratch only): the exit check above is
            // logged but never ends the run, so R3 runs every round until max_rounds.
            tip_vol("after growth"); // WMTK_GROW_TIP_MEAS, measurement only
            near_cuts();
            {
                // WMTK_GROW_CUT=sheet, log only: the round's cuts, and what growth left: the tip
                // edges and tip faces of O (sheet_tip(), sheet_tip_face(): a witness with f read
                // above delta + tol), and the fold count. Tip tets are not counted (no tet
                // maximum exists).
                const size_t fs0 = shx.face_search, fu0 = shx.face_unverified;
                size_t tip_faces = 0, tip_edges = 0;
                double tip_face_max = 0., tip_edge_max = 0.;
                std::set<F3> seen;
                std::set<E2> seen_e;
                for (const size_t tid : all_tids()) {
                    if (m_tet_attribute[tid].label != 2) continue;
                    const T4 t4 = sorted_tet(tid);
                    for (const E2& e : edges_of_tet(t4)) {
                        if (!seen_e.insert(e).second) continue;
                        const SheetTip r = sheet_tip(0, e[0], e[1]);
                        if (!r.tip) continue;
                        ++tip_edges;
                        tip_edge_max = std::max(tip_edge_max, (r.best - fdelta) / ftol);
                    }
                }
                for (const size_t tid : all_tids()) {
                    if (m_tet_attribute[tid].label != 2) continue;
                    for (const F3& f : faces_of(sorted_tet(tid))) {
                        if (!seen.insert(f).second) continue;
                        bool te = false;
                        for (const E2& e : edges_of_face(f))
                            te = te || sheet_tip(0, e[0], e[1]).tip;
                        if (te) continue;
                        const SheetTipFace r = sheet_tip_face(0, f);
                        if (!r.tip) continue;
                        ++tip_faces;
                        tip_face_max = std::max(tip_face_max, (dist_k(0, r.at) - fdelta) / ftol);
                    }
                }
                logger().info(
                    "\t[grow] round {} sheet (WMTK_GROW_CUT=sheet, stage {}, tau {:.4g}): R1 {} R2 "
                    "{} "
                    "S {} (inside {} on {} outside {}; sphere {} cylinder {} plane {}; S cuts of "
                    "edges of I {}, repeated sheets {}, bisected roots {}) M edges {} "
                    "M_link_inside {} M "
                    "faces {} (opposite inside {}, tracked not split {}, witness clamped {}, "
                    "children "
                    "inverted in doubles {}) M_not_outside {} root_not_on {}; tip edges found {}, "
                    "tip "
                    "faces found {}; tip searches {} (reads {}), face searches {} (witness not "
                    "verified {}), dip searches {} (reads {}); take passes max {}, S sweeps max "
                    "{}, "
                    "S sweep cap hit {}; L' all-on tets declined {}, taken out of O {}; D edges {} "
                    "D faces {} (minimum "
                    "on the face's boundary {}, not verified {}, tracked not split {}; edge "
                    "searches {} reads {}, "
                    "face searches {} reads {}); tets that would need a D-tet {} "
                    "(WMTK_GROW_SHEET_TRACE=1 only); takes "
                    "ended by a D split {}",
                    round,
                    3,
                    fvtol,
                    shx.r1,
                    shx.r2,
                    shx.s_cut,
                    shx.s_cls[0],
                    shx.s_cls[1],
                    shx.s_cls[2],
                    shx.s_kind[0],
                    shx.s_kind[1],
                    shx.s_kind[2],
                    shx.s_I,
                    shx.s_same,
                    shx.s_bisect,
                    shx.m,
                    shx.m_link_inside,
                    shx.mf,
                    shx.mf_opp_inside,
                    shx.mf_tracked,
                    shx.mf_clamped,
                    shx.mf_inv_double,
                    shx.m_not_out,
                    shx.r_not_on,
                    shx.tips_found,
                    shx.tipf_found,
                    shx.tip_search,
                    shx.tip_evals,
                    fs0,
                    fu0,
                    shx.dip_search,
                    shx.dip_evals,
                    shx.pass_max,
                    shx.sweep_max,
                    shx.sweep_cap,
                    shx.lc_declined,
                    shx.lc_released,
                    shx.d_edge,
                    shx.d_face,
                    shx.d_fbound,
                    shx.d_funver,
                    shx.d_ftracked,
                    shx.d_esearch,
                    shx.d_eevals,
                    shx.d_fsearch,
                    shx.d_fevals,
                    shx.d_tet,
                    shx.d_ended);
                logger().info(
                    "\t[grow] round {} cuts by holder (Task I-1, log only; O / claimable / "
                    "neither): "
                    "R1 {} {} {}, S {} {} {}, M-edge {} {} {}; WMTK_GROW_SHEET_SCOPE={}: out of "
                    "scope, "
                    "not read: R edges {}, tip simplices {}, S edges {}, D candidates {} (reads, "
                    "not distinct)",
                    round,
                    shx.cut_scope[0][0],
                    shx.cut_scope[0][1],
                    shx.cut_scope[0][2],
                    shx.cut_scope[1][0],
                    shx.cut_scope[1][1],
                    shx.cut_scope[1][2],
                    shx.cut_scope[2][0],
                    shx.cut_scope[2][1],
                    shx.cut_scope[2][2],
                    0,
                    shx.sc_skip_r,
                    shx.sc_skip_tip,
                    shx.sc_skip_s,
                    shx.sc_skip_d);
                if (sheet_r1rounds > 0) // Task P, log only
                    logger().info(
                        "\t[grow] round {} staging (WMTK_GROW_SHEET_R1ROUNDS={}, ONESWEEP={}): R1 "
                        "only {}; "
                        "treated once this round: tip edges {} tip faces {} D edges {} D faces {} "
                        "R-dip edges {}",
                        round,
                        sheet_r1rounds,
                        int(false),
                        int(round <= sheet_r1rounds),
                        os_done_tip_e.size(),
                        os_done_tip_f.size(),
                        os_done_d_e.size(),
                        os_done_d_f.size(),
                        os_done_rdip.size());
                logger().info(
                    "\t[grow] round {} sheet, after growth: tip edges of O {} (largest {:.3g} "
                    "tol), "
                    "tip faces of O {} (largest witness {:.3g} tol; face searches {}, witnesses "
                    "not verified {}), folds {}",
                    round,
                    tip_edges,
                    tip_edge_max,
                    tip_faces,
                    tip_face_max,
                    shx.face_search - fs0,
                    shx.face_unverified - fu0,
                    count_folds().folds);
            }
            if (frames) write_debug_frame(fmt::format("r{}G_growth", round));
            if (!stopped && !r12_exit) {
                const double t0 = elapsed();
                remesh_r3(rs);
                t_r3 = elapsed() - t0;
                { // Task N-3, log only
                    std::unordered_set<size_t> live;
                    for (const Tuple& t : get_vertices()) live.insert(t.vid(*this));
                    size_t same = 0, moved = 0;
                    for (const auto& [v, p] : n3_pos)
                        if (live.count(v)) (P(v) == p ? same : moved)++;
                    std::string hs;
                    for (const auto& [kd, h] : n3_hold)
                        hs += fmt::format(" kind {}: {} {} {};", kd, h[0], h[1], h[2]);
                    logger().info(
                        "\t[grow] round {} Growth's vertices and cuts (Task N-3, log only): "
                        "vertices made "
                        "{}, there at Growth's end {}, after R3 there at the same position {}, "
                        "there at "
                        "another position (moved, or the id reused) {}, gone {}; cuts of "
                        "split_at() and "
                        "face_split_w() by kind and holder (O / claimable / neither):{}",
                        round,
                        n3_made.size(),
                        n3_pos.size(),
                        same,
                        moved,
                        n3_pos.size() - same - moved,
                        hs);
                }
                // WMTK_GROW_CUT=refine: after R3, the split tip edges back (both ends live and
                // adjacent again: a collapse or swap undid the split) and their midpoints removed.
                if (settle_level > 0 && xw_n > 0) {
                    logger().info(
                        "\t[grow] round {} R3: of the {} vertices the last after-R3 splits made, "
                        "R3's collapses removed {}",
                        round,
                        xw_n,
                        xw_gone);
                    xw.clear();
                    xw_n = xw_gone = 0;
                }
                if (exit_split_after) {
                    const size_t cap0 = vert_capacity();
                    const ExitFront y = exit_front(true);
                    size_t again = 0; // log only: failing where a failing point was last round
                    for (const Vector3d& q : y.pts) {
                        for (const Vector3d& p : xf_prev) {
                            if ((p - q).norm() < 0.1 * l_term) {
                                ++again;
                                break;
                            }
                        }
                    }
                    logger().info(
                        "\t[grow] round {} after R3: failing points {}, of them within l_k / 10 of "
                        "one failing after the last round's R3 {}; largest |f - delta| / tol "
                        "{:.3g}",
                        round,
                        y.pts.size(),
                        again,
                        y.dev);
                    xf_prev = y.pts;
                    for (size_t v = cap0; v < vert_capacity(); ++v) xw.insert(v);
                    xw_n = xw.size();
                    logger().info(
                        "\t[grow] round {} after R3, front edges and faces (settle_mark \"{}\"): "
                        "failing edges {} (midpoint past the level set {}), faces {}, vertices {} "
                        "(every edge shorter than l_k {}, skipped {}, moved by this R3's contact "
                        "slide {} "
                        "(to the target {}, within l_k where R3d ended {}; made by this R3 {}), "
                        "not in the fallback's "
                        "set, "
                        "not "
                        "halved {}); after-R3 splits: edges {}, faces {}, their new edges {}, "
                        "sizing halved at {}",
                        round,
                        mark,
                        y.e_fail,
                        y.e_past,
                        y.f_fail,
                        y.v_fail,
                        y.v_small,
                        y.v_self,
                        y.v_again,
                        y.v_again_t,
                        y.v_again_near,
                        y.v_new_r3,
                        y.v_kept,
                        y.e_split,
                        y.f_split,
                        y.n_split,
                        y.halved);
                }
            }
            if (rs_c6x) exit_check("after");
            // WMTK_GROW_NO_EXIT=1 (scratch): also the check after R3 (12-19: it ended runs there).
        }
        run_st.add(st);
        left_last = st.left;
        const size_t forbidden_now = forbidden_in_O();
        forbidden_max = std::max(forbidden_max, forbidden_now);
        logger().info(
            "\t[grow] round {}: {} front vertices in {} batches; takes: {} claimed ({} simplices), "
            "{} nothing to take; restoring (C): {} gap cuts, splits of edges {}; "
            "simplices breaking (C) with size >= l_k left when the take runs {} "
            "(summed over the takes; the largest size {:.4g} l_k); metric cuts {}; claimed "
            "simplices outside D(s) {} (must be 0); claimed tets with a face their band forbids "
            "{} (must be 0); "
            "topology (components, Euler characteristic; b1, b2) {}; {}; tets not positively "
            "oriented after the batches: {}; round {:.3f} s, total {:.3f} s",
            round,
            F.size(),
            batches,
            st.n_claimed,
            st.simplices,
            st.n_nothing,
            st.passes,
            st.split_e,
            st.left,
            st.left_diam,
            st.cuts,
            st.outside_D,
            forbidden_now,
            topo_str(),
            counts_str(),
            stopped ? "SOME (see above)" : "none",
            elapsed() - t_round,
            elapsed());
        {
            // SCRATCH 12-19 night, measurement only: where the round's time goes.
            const double r1 = certx.time_s[0] + off_search_s[0] - tl0[0],
                         r2 = certx.time_s[1] + off_search_s[1] - tl0[1], cr = csx.time_s - tl0[2],
                         ci = c7x.time_s - tl0[3], fh = fhx.time_s - tl0[4];
            const double r3_steps = rs.t_a + rs.t_b + rs.t_q + rs.t_c + rs.t_smooth;
            logger().info(
                "\t[grow] round {} time (s): growth {:.3f} (R1 search {:.3f}, R2 search {:.3f}, "
                "crease {:.3f}, c(t) integrals {:.3f}, face hold {:.3f}, rest {:.3f}); exit check "
                "{:.3f}; R3 {:.3f} (split {:.3f}, collapse {:.3f}, quality step {:.3f}, swap "
                "{:.3f}, smooth {:.3f}, rest {:.3f}); round {:.3f}; tets at the end {}",
                round,
                tl_grow,
                r1,
                r2,
                cr,
                ci,
                fh,
                tl_grow - r1 - r2 - cr - ci - fh,
                tl_exit,
                t_r3,
                rs.t_a,
                rs.t_b,
                rs.t_q,
                rs.t_c,
                rs.t_smooth,
                t_r3 - r3_steps,
                elapsed() - t_round,
                get_tets().size());
        }
        if (rs_e)
            logger().info(
                "\t[grow] round {} gate (e): decided {}, claimed {}, refused {} ({} distinct); "
                "c(t) / (vol(t) tol) in [{:.4g}, {:.4g}]",
                round,
                egx.decided,
                egx.claimed,
                egx.refused,
                egx.refused_t.size(),
                egx.c_min,
                egx.c_max);
        if (rs_w) {
            logger().info(
                "\t[grow] round {} warp (c4w / c7w): R1 root cuts tried {}, moves {}, cuts {}; R2 "
                "root cuts tried {}, moves {}, cuts {}; crease vertices tried {}, moves {}, kept "
                "per tet {}; a vertex could not move: not free {}, in the zone {}, target off the "
                "zone {}, spacing {}, inverted {}; moves undone for (C) {}",
                round,
                wsx.tried[0],
                wsx.warps[0],
                wsx.cuts[0],
                wsx.tried[1],
                wsx.warps[1],
                wsx.cuts[1],
                wsx.tried[2],
                wsx.warps[2],
                wsx.cuts[2],
                wsx.not_free,
                wsx.in_zone,
                wsx.off_zone,
                wsx.spacing,
                wsx.inverted,
                wsx.c_undone);
            wsx_run.add(wsx);
        }
        // SCRATCH 12-19 night, diagnosis only (env WMTK_GROW_R3PROBE=1; the run stops after it):
        // after this round's R3, the tets above stop_energy, by shortest edge: (z) an edge shorter
        // than 0.1 x the tet's longest between two vertices on the level set (|f - delta| <=
        // tol), (n) another short edge, (s) none. Each short edge of (z) and (n) tried a -> b and
        // b -> a by the quality step's collapse (try_collapse(): the engine's collapse under
        // R3b's rules and hooks); each (s) tet's edges (ring 3 to 5, longest first) and faces by
        // its swaps (try_swap()). The first check that refuses each try, from the counters the
        // checks keep (the engine's m_collapse_reject / m_swap_reject, the hooks' RemeshStats);
        // "would succeed" when it does, and the mesh then changes (later tries read it).
        // The value is the round probed (1 = after round 1's R3, as before); each tet above
        // stop_energy is also listed (at most 30): label, AMIPS, its corners' (f - delta) / tol and
        // tracked feature dimension, shortest and longest edge / l_k.
        const char* r3probe_env = static_cast<const char*>(nullptr);
        if (r3probe_env != nullptr && std::atoi(r3probe_env) == int(round)) {
            const double se = m_params.stop_energy;
            std::map<std::string, size_t> tab;
            std::map<E2, char> sedge; // short edge -> class z / n
            std::vector<T4> stets;
            size_t nz = 0, nn = 0, ns = 0, n_queued = 0, n_listed = 0;
            for (const size_t tid : all_tids()) {
                const T4 o = oriented_tet_vids(tid);
                if (!(std::cbrt(get_quality(o)) > se)) continue;
                double lmax = 0., lmin = std::numeric_limits<double>::max();
                for (const E2& e : edges_of_tet(sorted_tet(tid))) {
                    lmax = std::max(lmax, (P(e[0]) - P(e[1])).norm());
                    lmin = std::min(lmin, (P(e[0]) - P(e[1])).norm());
                }
                if (n_listed++ < 30) {
                    std::string cs;
                    for (const size_t v : o)
                        cs += fmt::format(
                            " v{} ({:.3g}, dim {})",
                            v,
                            (dist(v) - fdelta) / ftol,
                            feature_dim[size_t(feature_v(v))]);
                    logger().info(
                        "\t[grow] R3PROBE tet {}: label {}, AMIPS {:.4g}, edges / l_k {:.3g} to "
                        "{:.3g};{}",
                        tid,
                        m_tet_attribute[tid].label,
                        std::cbrt(get_quality(o)),
                        lmin / l_term,
                        lmax / l_term,
                        cs);
                }
                char cls = 's';
                std::vector<E2> sh;
                for (const E2& e : edges_of_tet(sorted_tet(tid))) {
                    if (!((P(e[0]) - P(e[1])).norm() < 0.1 * lmax)) continue;
                    sh.push_back(e);
                    if (on_level_set(e[0]) && on_level_set(e[1]))
                        cls = 'z';
                    else if (cls == 's')
                        cls = 'n';
                }
                ++(cls == 'z' ? nz : cls == 'n' ? nn : ns);
                if (cls == 's') stets.push_back(sorted_tet(tid));
                for (const E2& e : sh) {
                    const char c = (on_level_set(e[0]) && on_level_set(e[1])) ? 'z' : 'n';
                    auto it = sedge.find(e);
                    if (it == sedge.end()) sedge[e] = c;
                }
            }
            // the stored quality the engine's AMIPS rule reads, fresh (as R3b and the quality step)
            for (const Tuple& t : get_tets())
                m_tet_attribute[t.tid(*this)].m_quality = get_quality(t);
            const auto c_snap = [&]() {
                std::vector<long> v;
                for (const auto& x : m_collapse_reject) v.push_back(x.load());
                return v;
            };
            const auto s_snap = [&]() {
                std::vector<long> v;
                for (const auto& x : m_swap_reject) v.push_back(x.load());
                return v;
            };
            const auto rs_fields = [](const RemeshStats& r) {
                return std::vector<size_t>{
                    r.c_o_alone,
                    r.c_off_o,
                    r.c_o_branch,
                    r.c_o_bend,
                    r.c_band,
                    r.c_o_link,
                    r.c_join,
                    r.c_rule_v,
                    r.c_flat,
                    r.c_C,
                    r.s_tracked,
                    r.s_o,
                    r.s_C};
            };
            const char* rs_names[] = {
                "O: vertex alone",
                "O: off O's substructure",
                "O: order 3",
                "front hold: O face bend",
                "front hold: face off the tol band",
                "O link condition",
                "level set: b joins front off it",
                "level set: Rule V",
                "new tet flat",
                "(C)",
                "swap: tracked edge",
                "swap: O substructure",
                "swap: (C)"};
            const auto valid_v = [&](const size_t v) {
                return tuple_from_vertex(v).is_valid(*this);
            };
            const auto reason = [&](const std::vector<long>& c0,
                                    const std::vector<long>& c1,
                                    const std::vector<size_t>& r0,
                                    const std::vector<size_t>& r1,
                                    const bool swap) {
                for (size_t i = 0; i < r0.size(); ++i)
                    if (r1[i] > r0[i]) return std::string(rs_names[i]);
                for (size_t i = 0; i < c0.size(); ++i)
                    if (c1[i] > c0[i])
                        return std::string(
                            swap ? swap_reject_name(SwapReject(int(i)))
                                 : collapse_reject_name(CollapseReject(int(i))));
                return std::string("engine, below the hooks (link condition or duplicate)");
            };
            for (const auto& [e, cls] : sedge) {
                const double sr = sizing(e[0], e[1]);
                const bool queued =
                    (P(e[0]) - P(e[1])).squaredNorm() < m_params.collapsing_l2 * sr * sr;
                n_queued += queued;
                for (int dir = 0; dir < 2; ++dir) {
                    const size_t a = e[size_t(dir)], b = e[size_t(1 - dir)];
                    std::string why;
                    if (!valid_v(a) || !valid_v(b) || get_incident_tids_for_edge(a, b).empty())
                        why = "gone (an earlier try changed the mesh)";
                    else {
                        RemeshStats prs;
                        Kept2 kept;
                        const auto c0 = c_snap();
                        const auto r0 = rs_fields(prs);
                        const bool done = try_collapse(a, b, prs, kept);
                        why = done ? std::string("would succeed")
                                   : reason(c0, c_snap(), r0, rs_fields(prs), false);
                    }
                    ++tab[fmt::format(
                        "collapse ({}) {}: {}",
                        cls,
                        queued ? "in R3b's queue" : "longer than R3b's queue",
                        why)];
                    if (why == "would succeed") break;
                }
            }
            for (const T4& t4 : stets) {
                if (!alive_tet(t4).has_value()) {
                    ++tab["swap (s): gone"];
                    continue;
                }
                std::vector<std::pair<double, E2>> es;
                for (const E2& e : edges_of_tet(t4))
                    es.push_back({(P(e[0]) - P(e[1])).squaredNorm(), e});
                std::sort(es.begin(), es.end());
                std::string first;
                bool done = false;
                for (auto it = es.rbegin(); it != es.rend() && !done; ++it) {
                    const size_t a = it->second[0], b = it->second[1];
                    if (!valid_v(a) || !valid_v(b)) continue;
                    const std::vector<size_t> ring = tids_at_edge(a, b);
                    if (ring.size() < 3 || ring.size() > 5) {
                        if (first.empty())
                            first = fmt::format("edge ring {} (not 3-5)", ring.size());
                        continue;
                    }
                    RemeshStats prs;
                    const auto c0 = s_snap();
                    const auto r0 = rs_fields(prs);
                    done = try_swap(ring, tuple_from_edge({{a, b}}), int(ring.size()), prs);
                    if (!done && first.empty())
                        first = reason(c0, s_snap(), r0, rs_fields(prs), true);
                }
                if (!done && alive_tet(t4).has_value()) {
                    for (const F3& f : faces_of(t4)) {
                        if (!try_tuple_from_face(f).has_value()) continue;
                        const std::vector<size_t> ring = tids_at_face(f);
                        if (ring.size() != 2) continue;
                        RemeshStats prs;
                        const auto c0 = s_snap();
                        const auto r0 = rs_fields(prs);
                        done = try_swap(ring, std::get<0>(tuple_from_face(f)), 2, prs);
                        if (!done && first.empty())
                            first = reason(c0, s_snap(), r0, rs_fields(prs), true);
                        if (done) break;
                    }
                }
                ++tab[fmt::format("swap (s): {}", done ? std::string("would succeed") : first)];
            }
            logger().info(
                "\t[grow] R3PROBE round {}: tets above stop_energy {}: (z) {}, (n) {}, (s) {}; "
                "short "
                "edges {} ({} in R3b's queue)",
                round,
                nz + nn + ns,
                nz,
                nn,
                ns,
                sedge.size(),
                n_queued);
            for (const auto& [k2, n] : tab) logger().info("\t[grow] R3PROBE {}: {}", k2, n);
            stopped = true;
            break;
        }
        logger().info(
            "\t[grow] round {}: third-edge splits {}, edges split at one root found from both "
            "ends {}, by distance to the nearer end / l_k in "
            "[0,1e-3,1e-2,.1,.5,1,inf): {} {} {} {} {} {}",
            round,
            third_n,
            third_same,
            third_bin[0],
            third_bin[1],
            third_bin[2],
            third_bin[3],
            third_bin[4],
            third_bin[5]);
        third_n = third_same = 0;
        third_bin = {};
        {
            logger().info(
                "\t[grow] round {} ({}): takes from queue1 {}, of them after a "
                "take from queue2 {}; vertices pushed to queue2 {}, of them later took without "
                "restoring {}; restoring takes {}, restoring passes {}, takes not run because a "
                "simplex still broke (C) with size >= l_k after the pass {}; vertices breaking "
                "(C) again after their own restoring take (wait for the next round) {}",
                round,
                "R1 and R2",
                q1_takes,
                q1_after_q2,
                q2_pushed.size(),
                q2_no_restore.size(),
                q2_takes,
                st.passes,
                st.no_take,
                size_t(0));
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
                "refused for a front vertex newly breaking (C) {}; R3b length collapses {}, edges "
                "still shorter than 4/5 l s {}, refused by the loop's rules (over the pass, per "
                "try): vertex of O on no edge of O {}, vertex of O's substructure off it {}, at a "
                "point of it {}, where it would not be kept {}, a new front face off the tolerance "
                "band {}, link condition of O {}, b newly on the front off the level set {}, Rule "
                "V {}, a new tet flat {}, a front vertex newly breaking (C) {}; R3c swaps of edges "
                "{}, of faces {}, refused: the removed edge off a tracked surface of stored order "
                "other than 0 or on the box {}, in O's substructure {}, a front vertex newly "
                "breaking (C) {}; front vertices "
                "breaking (C) with size >= l_k after R3 {}; vertices whose (C) state as R3 kept it "
                "disagrees with a fresh reading {} (must be 0); tracked curve edges, the wall left "
                "out, {}, tracked surface faces, the wall left out, {}, not tested by the held "
                "collapse {}{}; worst AMIPS where R3 starts {:.4g}, after R3a {:.4g}, after R3b "
                "{:.4g}, after R3c {:.4g}; {}; R3 {:.3f} s, R3a {:.3f} s, R3b {:.3f} s, R3c {:.3f} "
                "s",
                round,
                rs.splits,
                rs.a_C,
                rs.collapses,
                rs.short_left,
                rs.c_o_alone,
                rs.c_off_o,
                rs.c_o_branch,
                rs.c_o_bend,
                rs.c_band,
                rs.c_o_link,
                rs.c_join,
                rs.c_rule_v,
                rs.c_flat,
                rs.c_C,
                rs.swaps,
                rs.face_swaps,
                rs.s_tracked,
                rs.s_o,
                rs.s_C,
                rs.c_after,
                rs.c_stale,
                rs.env_edges,
                rs.env_faces,
                untested,
                per,
                rs.q_start,
                rs.q_a,
                rs.q_b,
                rs.q_c,
                remesh_state(),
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
        tip_vol("at the round's end"); // WMTK_GROW_TIP_MEAS, measurement only
        fold_phase_scan("at the round's end"); // Task F1, log only
        if (depth_defer >= 0) // Task X11, log only
            logger().info(
                "\t[grow] X11 round {} at the round's end: vertices left {}, exit check passed {}",
                round,
                x11_left.size(),
                r12_exit ? "yes" : "no");
        logger().info(
            "\t[grow] round {} sheet: at the round's end folds {}, R3d slides refused at tau "
            "{}",
            round,
            count_folds().folds,
            shx.slide_off);
        if (frames) write_debug_frame(fmt::format("r{}S_end", round));
        if (stopped) break;
        // Stop when the exit check before R3 passed.
        if (r12_exit && round > sheet_r1rounds &&
            !(depth_defer >= 0 && !x11_left.empty())) { // Task P; Task M: not with a vertex left
            // WMTK_GROW_BAND_ENERGY=after: growth's exit starts the energy rounds.
            converged = true;
            break;
        }
    }
    if (depth_defer >= 0) // Task M
        logger().info(
            "\t[grow] WMTK_GROW_DEPTH_DEFER {}: vertices left by the last round's Growth {}{}",
            depth_defer,
            x11_left.size(),
            !converged && !x11_left.empty() ? " (not converged with vertices left)" : "");
    logger().info(
        "\t[grow] {} after {} rounds; total {:.3f} s",
        converged ? "converged"
        : stopped ? "STOPPED (a tet not positively oriented)"
                  : "NOT CONVERGED (round cap max_rounds)",
        converged || stopped ? round : max_rounds,
        elapsed());
    // Rule R (12-21; env WMTK_GROW_FOLD_RELEASE=tau|v, OFF BY DEFAULT: it changes labels, so
    // adoption is Uday's decision). After the final exit of a converged run, where no later take
    // reads (C): a claimed tet whose four vertices are on and that holds a fold edge
    // (count_folds(), two level-set faces) is unclaimed, iff
    //  (1) it rises above the level set more than it dips below it (max f - delta > delta - min f,
    //      both over its faces, the max by a certified lower bound): of its two labels, unclaimed
    //      has the smaller error; and it has a point above delta + tau;
    //  (2) its lowest point is at least delta - limit (limit: tau, or the volume tolerance under
    //  "v"); (3) it meets the other claimed tets in a contractible set: one front face; or two
    //  front faces
    //      whose common edge no other claimed tet holds; or three front faces, where at most one of
    //      the three edges at their common vertex is held by another claimed tet and, if none is,
    //      no other claimed tet holds that vertex; and at each of its vertices the front faces form
    //      no more groups (faces joined across the edges at the vertex) than before, or one;
    //  (4) over the edges of the tet and of the tets sharing a face with it, the fold edges (any
    //  kind,
    //      fold_edge_test()) are strictly fewer after and the fold edge it started from is gone,
    //      and no edge gets more than two front faces that had fewer.
    // Where one tet does not reach (4) because unclaiming it exposes the next such tet (several lie
    // side by side across one notch), the search goes on from a fold edge that step made, in the
    // state with that tet unclaimed, each tet under (1) to (3)'s contact test; the group is kept
    // only if (4) and (3)'s vertex test hold in the state reached, else all of it is undone. A tet
    // is tried once per group search. At the end the faces, edges and vertices of the unclaimed
    // tets that are in no claimed tet leave O. The label rule claims such a tet because none of its
    // vertices is outside, without
    // reading its inside. MEASURED before coding (Task L0, 10 runs, port_runs_i/L0): every fold edge
    // left at the end (28) is an edge of such a tet (17 tets, max f - delta 1.4 to 11.5 tol, AMIPS
    // 7 to 53). The fold status of an edge reads only the tet labels at it, so a kept group
    // strictly
    // lowers the number of fold edges and the pass ends. Reviewed 12-21 03:50 (agents/rule_R.txt).
    // Task R2 (12-21), EXPERIMENTAL env WMTK_GROW_FOLD_RELEASE_BAND=1 (off by default; needs
    // WMTK_GROW_FOLD_RELEASE): a tet that fails (1) or (2) is also unclaimed when its lowest point
    // (the exact minimum over its faces, tet_fmin()) is at least delta - tau, whatever its highest
    // point; (1) and (2) are then not read, and (3), (4), the group search and its undo, and the
    // run conditions are as above. Invariant: every point that leaves the band has f >= delta -
    // tau, so the lowest unclaimed point stays within the vertex tolerance, which is within every
    // volume tolerance v >= tau; claimed points only shrink, and no vertex moves. No argument of
    // rule R uses
    // the point above delta + tau (review of agents/rule_R.txt, item 6). MEASURED 12-21 (batch Z17k,
    // 40 runs, vol_1219_port3/runs, binary m4): 5 runs keep fold edges after the release; the 7 of
    // Z17k_v025_input1_in_v5 are left with "no point above delta + tau".
    // Task R3 (12-21), EXPERIMENTAL env WMTK_GROW_FOLD_RELEASE_FREE=1 (off by default; needs
    // WMTK_GROW_FOLD_RELEASE=v): rule R' (agents/rule_R2.txt, its stated form). From a fold edge of any
    // kind, the claimed tet at it with the most front faces is unclaimed (or the group the search
    // finds) iff (1) its four vertices are on; (2) once unclaimed it holds no dip simplex by the
    // exit's own test (ks_edge_dip(), ks_face_dip(): the query at delta - max_tol), so the state
    // after the pass passes the test the exit has just passed, in the same arithmetic, with no new
    // comparison; (3) K, the simplices of the tet (faces, edges, vertices) that another tet of
    // label 1 or 2 also holds, is connected with V - E + F = 1 (computed once, generally; on one to
    // three front faces the case list above is read too and a disagreement stops the run); (4) as
    // (4) above, with the B1 condition. One front face throughout (3), (4) and the fold count:
    // count_folds()'s (a live offset face with a normal out of the band). Not read: "a point above
    // delta + tau", "rises more than it dips", "start only from fold edges with two level-set
    // faces"; WMTK_GROW_FOLD_RELEASE_BAND is ignored. The group search also goes on from an edge a
    // step pushed above two front faces. Invariant: every unclaimed point has f >= delta - max_tol
    // (2: no dip at max_tol), claimed points only shrink, no vertex moves; the tet retracts onto K
    // when K is contractible (a proper subcomplex of the tet's boundary, connected with Euler
    // characteristic 1), so the claimed region keeps its homotopy type; each kept group strictly
    // lowers
    // the fold edges, so the pass ends. MEASURED 12-21 (Task R2, port_runs/R2/R2c_sum.txt): the 14 fold
    // edges left on 5 of the 40 Z17k runs are refused by "no point above delta + tau" (6), "dips
    // more than it rises" (1), the contact test (2), "more than two front faces" (2), or never
    // tried (3).
    x12_moment("m2"); // Task L0, log only
    if (g_any) { // Task G1 (G5): at the end
        g_add(g_total, g_round);
        g_scan(-1, "at the end");
        logger().info(
            "\t[grow] LC_GUARD at the end (WMTK_GROW_LC_GUARD=1): {}; fold release: tets refused "
            "by G1 {}, of them with "
            "conditions 1 to 4 holding {}; scans {}, largest edges with more than two front faces "
            "{}, largest vertices with "
            "more than one group {}, scans with a count not 0 {}, scan time {:.3f} s; "
            "offset_is_manifold() {}; rounds whose "
            "exit check was held back only by the guard {}",
            g_fmt(g_total),
            size_t(0),
            size_t(0),
            g_scan_n,
            g_scan_max_e,
            g_scan_max_v,
            g_scan_bad,
            g_scan_s,
            offset_is_manifold() ? "yes" : "no",
            g_exit_guard_rounds.size());
    }
    // The count at the end (WMTK_GROW_CARRY's check, logged always): vertices un-rounded, and
    // tets inverted in double positions (what the output holds). Both 0 when the exit check
    // passed, by the argument at positively_oriented().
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
    // empty and neither a 2-ball nor a 2-sphere; by Rule 2 only at vertices of I_{<k}. A forbidden
    // simplex in the star of x: x, an edge, a face or a tet at x that a tag forbids to x's band.
    // And whether each vertex of I_{<k} has its whole star in O.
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
            count_folds().folds);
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
            lk_low_bad);
        logger().info(
            "\t[grow] LINKS run: whole sets refused by Rule 2 (links) at a vertex of I_{{<k}}: "
            "claims {}, give-ups {}; at an edge with both ends in I_{{<k}}: claims {}, give-ups "
            "{}; gap cut: breaking edges at s {}, breaking faces at s {}, edges split by no "
            "breaking tet's cut {}; the pre-condition before a give-up: looked at {}, broken with "
            "size >= l_k {}, of them by a simplex through s {}, where the gap cut splits an edge "
            "of O at s {}, gap cuts made {}",
            lk_low_n[0],
            lk_low_n[1],
            lk_edge_n[0],
            lk_edge_n[1],
            gap_lo_e,
            gap_lo_f,
            gap_lo_cuts,
            gap_gu[0],
            gap_gu[1],
            gap_gu[2],
            gap_gu[3],
            gap_gu[4]);
    }
    const auto [short_o, short_at_o] = shortest_edges();
    logger().info(
        "\t[grow] run summary: {} after {} rounds; claimed simplices {}; restoring (C): {} "
        "gap cuts, splits of edges {}; simplices breaking (C) with "
        "size >= l_k left when the take runs: in the last round {}, the largest size over the "
        "run {:.4g} l_k; metric cuts {}; claimed simplices outside D(s) {} (must be 0); claimed "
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
        run_st.left_diam,
        run_st.cuts,
        run_st.outside_D,
        forbidden_start,
        forbidden_max,
        short_o,
        short_at_o,
        elapsed());
    logger().info(
        "\t[grow] restoring (C) over the run (the gap cut; log only): breaking tets "
        "restored {}, with a face the config forbids {}, with a face only the band's "
        "no-self-contact rule forbids {}, with a forbidden edge or face at s {}; by size [1, 2) "
        "l_k {}, [2, 4) {}, [4, 8) {}, [8, 16) {}, >= 16 l_k {}; gap cut: edges off s with a "
        "forbidden end bisected {}; R3d's tries: moves taken at a shorter try {}, refused at "
        "every try {}; R3d: front vertices off the level set given a move, summed over the R3d "
        "passes {}, their tries refused by the front rule {}; R3b: faces off the level set "
        "passed {}",
        pass_why.by_config + pass_why.self_only,
        pass_why.by_config,
        pass_why.self_only,
        pass_why.at_s,
        pass_why.by_size[0],
        pass_why.by_size[1],
        pass_why.by_size[2],
        pass_why.by_size[3],
        pass_why.by_size[4],
        gap_opp_cuts,
        m_grow_smooth_tries_taken,
        m_grow_smooth_tries_none,
        size_t(0),
        smooth_contact_band_n,
        size_t(0));
    if (rs_h) log_h("end");
    if (rs_c) log_c("end");
    if (rs_h)
        logger().info(
            "\t[grow] edge search (end): certificate {}; R1 edges {}, skipped {}, search {:.3f} "
            "s; R2 edges {}, skipped {}, search {:.3f} s; crease attempts {:.3f} s",
            "off",
            hsx.r1_edges,
            certx.skipped[0],
            certx.time_s[0],
            hsx.r2_edges,
            certx.skipped[1],
            certx.time_s[1],
            csx.time_s);
    if (rs_cv) {
        const char* site[6] =
            {"R1 root cut", "R2 root cut", "crease p", "crease q", "h's step p", "h's step q"};
        std::string w;
        for (size_t i = 0; i < 6; ++i)
            w += fmt::format(
                "{}{} checked {} refused {} mismatch {}",
                i ? "; " : "",
                site[i],
                vsx.checks[i],
                vsx.refused[i],
                vsx.mismatch[i]);
        logger().info(
            "\t[grow] double-validity rule (c4v / c7v, end): {} (mismatch: a made cut whose new "
            "vertex's double or rounding differs from the simulation's, must be 0)",
            w);
    }
    if (rs_c4) {
        const char* names[7] = {
            "in O",
            "root cut refused by c3's rule",
            "shorter than l_k",
            "crease refused by c3's rule at p or q",
            "crease corner not below the zone",
            "other",
            "cut refused by the double-validity rule (c4v / c7v)"};
        size_t n = 0;
        for (const auto& [mask, c] : nocut.by_mask) {
            n += c;
            std::string w;
            for (int b = 0; b < 7; ++b)
                if (mask & (1 << b)) w += (w.empty() ? "" : " + ") + std::string(names[b]);
            logger().info("\t[grow] no cut possible at the end of R2, reason {}: {}", w, c);
        }
        logger().info(
            "\t[grow] no cut possible at the end of R2: candidate tets {} ({} distinct); crease "
            "cuts by a corner other than the deepest: c2 {}, h's step {}",
            n,
            nocut.distinct.size(),
            csx.ct_c2,
            csx.ct_fb);
    }
    if (rs_c7) {
        const char* names[7] = {
            "in O",
            "root cut refused by c3's rule",
            "shorter than l_k",
            "crease refused by c3's rule at p or q",
            "crease corner not below the zone",
            "other",
            "cut refused by the double-validity rule (c4v / c7v)"};
        size_t n[2] = {0, 0};
        for (const auto& [mask, cr] : c7x.by_mask) {
            n[0] += cr[0];
            n[1] += cr[1];
            std::string w;
            for (int b = 0; b < 7; ++b)
                if (mask & (1 << b)) w += (w.empty() ? "" : " + ") + std::string(names[b]);
            logger()
                .info("\t[grow] c7 decided, reason {}: claimed {}, refused {}", w, cr[0], cr[1]);
        }
        logger().info(
            "\t[grow] c7 decided: claimed {} ({} distinct), refused {} ({} distinct); claimed "
            "c(t) / (vol(t) tol) in [{:.4g}, {:.4g}], largest bulge {:.4g} tol; refused c(t) / "
            "(vol(t) tol) in [{:.4g}, {:.4g}]; with rule-(a) volume {} (refused {}); faces and "
            "edges with a past edge refused {}; value() calls {}, {:.3f} s",
            n[0],
            c7x.distinct[0].size(),
            n[1],
            c7x.distinct[1].size(),
            c7x.c_min[0],
            c7x.c_max[0],
            c7x.bulge_claimed,
            c7x.c_min[1],
            c7x.c_max[1],
            c7x.rule_a,
            c7x.rule_a_refused,
            c7x.low_dim_refused,
            c7x.calls,
            c7x.time_s);
    }
    if (rs_e)
        logger().info(
            "\t[grow] gate (e, end): decided {}, claimed {}, refused {} ({} distinct); c(t) / "
            "(vol(t) tol) in [{:.4g}, {:.4g}]",
            egx_run.decided,
            egx_run.claimed,
            egx_run.refused,
            egx_run.refused_t.size(),
            egx_run.c_min,
            egx_run.c_max);
    if (rs_w)
        logger().info(
            "\t[grow] warp (end): R1 root cuts tried {}, moves {}, cuts {}; R2 root cuts tried {}, "
            "moves {}, cuts {}; crease vertices tried {}, moves {}, kept per tet {}; not free {}, "
            "in the zone {}, target off the zone {}, spacing {}, inverted {}; undone for (C) {}; "
            "undone by the warp hold {}",
            wsx_run.tried[0],
            wsx_run.warps[0],
            wsx_run.cuts[0],
            wsx_run.tried[1],
            wsx_run.warps[1],
            wsx_run.cuts[1],
            wsx_run.tried[2],
            wsx_run.warps[2],
            wsx_run.cuts[2],
            wsx_run.not_free,
            wsx_run.in_zone,
            wsx_run.off_zone,
            wsx_run.spacing,
            wsx_run.inverted,
            wsx_run.c_undone,
            size_t(0));
    if (rs_c6 || rs_c7 || rs_e || rs_sgrid) {
        // The band's overshoot on the final mesh (log only): every edge of a band tet marched as
        // growth's refusal marches it (h_search(), samples at least tol from both ends); the
        // largest f - delta over those samples, the edges with one past delta + tol; and the
        // band vertices' largest f - delta. One band (k = 0). Band tets: the claimed ones (label
        // 2), not I's.
        const double dk0 = deltas[0], tk0 = tols[0];
        std::set<E2> be;
        double vmax = -std::numeric_limits<double>::infinity();
        for (const size_t tid : all_tids()) {
            if (m_tet_attribute[tid].label != 2) continue;
            const T4 t = sorted_tet(tid);
            for (const E2& e : edges_of_tet(t)) be.insert(ekey(e[0], e[1]));
            for (const size_t v : t) vmax = std::max(vmax, dist_k(0, P(v)) - dk0);
        }
        double gmax = -std::numeric_limits<double>::infinity();
        size_t npast = 0;
        for (const E2& e : be) {
            const HSearch r = h_search(0, P(e[0]), P(e[1]), true);
            gmax = std::max(gmax, r.g_max);
            npast += r.past;
        }
        // SCRATCH 12-19 morning, log only: the band tets' faces' true max of f (face_max_ub(),
        // within tol / 20), a face read only where its max_distance() bound tops the best so far.
        double fface = -std::numeric_limits<double>::infinity();
        {
            std::set<F3> bf;
            for (const size_t tid : all_tids())
                if (m_tet_attribute[tid].label == 2)
                    for (const F3& f : faces_of(sorted_tet(tid))) bf.insert(fkey(f));
            F3 fw{};
            for (const F3& f : bf) {
                const std::array<Vector3d, 3> pf{{P(f[0]), P(f[1]), P(f[2])}};
                if (bx->max_distance(pf) <= fface) continue;
                const double u = face_max_ub(pf, tk0);
                if (u > fface) fw = f;
                fface = std::max(fface, u);
            }
            size_t nb = 0, nt = 0;
            std::string labs;
            for (const size_t t : tids_at_face(fw)) {
                ++nt;
                nb += m_tet_attribute[t].label == 2;
                labs += fmt::format(" {}", m_tet_attribute[t].label);
            }
            double smax = -std::numeric_limits<double>::infinity(); // f on a 64 x 64 grid
            for (int i = 0; i <= 64; ++i)
                for (int j = 0; i + j <= 64; ++j)
                    smax = std::max(
                        smax,
                        bx->distance(
                            (double(i) * P(fw[0]) + double(j) * P(fw[1]) +
                             double(64 - i - j) * P(fw[2])) /
                            64.));
            logger().info(
                "\t[grow] band faces (final mesh): that face's tet labels{}; f sampled on a 64 x "
                "64 grid, largest {:.4g} tol",
                labs,
                (smax - dk0) / tk0);
            ExactBandIntegral::MaxInfo wi;
            const double wmx = bx->max_distance({{P(fw[0]), P(fw[1]), P(fw[2])}}, &wi);
            logger().info(
                "\t[grow] band faces (final mesh): largest true f - delta {:.4g} tol (within tol / "
                "20); that face ({}, {}, {}): corners {:.3g} {:.3g} {:.3g} tol, longest edge "
                "{:.3g} "
                "tol, tets {} (band {}), max_distance() {:.4g} tol (rule (a) {}), f at its point "
                "{:.4g} tol",
                (fface - dk0) / tk0,
                fw[0],
                fw[1],
                fw[2],
                (dist_k(0, P(fw[0])) - dk0) / tk0,
                (dist_k(0, P(fw[1])) - dk0) / tk0,
                (dist_k(0, P(fw[2])) - dk0) / tk0,
                std::max(
                    {(P(fw[0]) - P(fw[1])).norm(),
                     (P(fw[1]) - P(fw[2])).norm(),
                     (P(fw[2]) - P(fw[0])).norm()}) /
                    tk0,
                nt,
                nb,
                (wmx - dk0) / tk0,
                wi.rule_a,
                (bx->distance(wi.at) - dk0) / tk0);
        }
        logger().info(
            "\t[grow] band overshoot (final mesh): band edges {}, largest f - delta over their "
            "samples {:.4g} tol, edges with a sample past delta + tol {}; band vertices' largest "
            "f - delta {:.4g} tol",
            be.size(),
            gmax / tk0,
            npast,
            vmax / tk0);
        {
            // Live vertex pairs closer than tol (any two vertices, from a grid of cell size tol),
            // and the closest pair's distance.
            sg_valid = false;
            sg_sync();
            size_t close = 0;
            double dmin = std::numeric_limits<double>::infinity();
            for (const auto& [c, us] : sg) {
                for (int64_t i = -1; i <= 1; ++i) {
                    for (int64_t j = -1; j <= 1; ++j) {
                        for (int64_t m = -1; m <= 1; ++m) {
                            const auto it = sg.find({{c[0] + i, c[1] + j, c[2] + m}});
                            if (it == sg.end()) continue;
                            for (const size_t a : us) {
                                for (const size_t b : it->second) {
                                    if (!(a < b)) continue;
                                    const double d = (P(a) - P(b)).norm();
                                    dmin = std::min(dmin, d);
                                    close += d < tk0;
                                }
                            }
                        }
                    }
                }
            }
            logger().info(
                "\t[grow] vertex spacing (final mesh): live vertex pairs closer than tol {}, "
                "closest pair {:.4g} tol",
                close,
                dmin / tk0);
        }
        if (rs_sgrid) {
            const char* site[5] =
                {"R1 root cut", "R2 root cut", "crease p", "crease q", "R2 root cut at the split"};
            for (size_t i = 0; i < 5; ++i)
                logger().info(
                    "\t[grow] spacing test (grid), {}: checks {}, refused {}, of them with no "
                    "vertex within tol among the cells around the edge {}",
                    site[i],
                    sgx.checks[i],
                    sgx.refused[i],
                    sgx.outside[i]);
        }
        if (rs_c6) {
            const std::array<double, 7> bins{{1.25, 1.5, 2., 3., 5., 10., 1e300}};
            for (size_t kind = 0; kind < 2; ++kind) {
                std::array<size_t, 7> h{};
                double mx = 0.;
                for (const auto& [e, g] : c6_ign[kind]) {
                    mx = std::max(mx, g);
                    size_t b = 0;
                    while (g > bins[b]) ++b;
                    ++h[b];
                }
                logger().info(
                    "\t[grow] c6 ignored past edges, {}: {} edges, largest bulge {:.4g} tol; "
                    "histogram (bulge in tol: <= 1.25, 1.5, 2, 3, 5, 10, more) {} {} {} {} {} {} "
                    "{}; candidates let in by (i) or (ii) {}",
                    kind == 0 ? "(i) in O" : "(ii) spacing-refused crease",
                    c6_ign[kind].size(),
                    mx,
                    h[0],
                    h[1],
                    h[2],
                    h[3],
                    h[4],
                    h[5],
                    h[6],
                    c6_let_in);
            }
        }
    }
    if (!rs_h && root_search) log_root_search("end");
    if (end_frames) frame(out + "_grow_mesh_end.vtu", true);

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
