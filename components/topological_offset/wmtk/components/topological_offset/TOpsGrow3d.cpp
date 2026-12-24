#include "TopoOffsetTetMesh.h"

#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/predicates.hpp>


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
    const auto x5_c = [&](const size_t v) {
        const double g = dist(v) - deltas[0];
        return g < -vtols[0] ? -1 : (g > vtols[0] ? 1 : 0);
    };
    const auto cut_note = [&](const size_t m) {
        if (n3_in_growth) n3_made.insert(m);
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
    const auto split_cells = [&](const Tuple& t, const std::vector<size_t>& tids) {
        std::map<std::array<size_t, 2>, FeatureEdgeAttributes> cache;
        if (m_track_feature_edges) feature_edges_cache(tids, cache);
        const size_t m = vert_capacity();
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
    // The cuts are made in passes per offset step (cu_star()), and lem:steps-fair proves that order
    // fair.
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
        // Only an exact inversion stops the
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
            left_diam = std::max(left_diam, o.left_diam);
            cuts += o.cuts;
            outside_D += o.outside_D;
            no_take += o.no_take;
            releases += o.releases;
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
    // s, closed on the box by a cone over its boundary edges from one extra point (its triangles
    // are not solid). The disc test of a set X of triangles of L: X = L passes; else X must be
    // non-empty, connected through shared edges, one fan at each of its vertices, and the rest of L
    // connected through shared edges (REVIEW 4, point 4). Take: D u P must pass (D the link
    // triangles of the solid tets at s, P those of the tets to be claimed); else each piece Q of P
    // (pieces joined through a vertex) is claimed iff D u Q passes, the others are left out.
    // Release: the mirror, with U (the link triangles of the open tets at s, plus the cone) and the
    // mirrored forbidden rule. MEASURED (Task A2, 26 runs): every place where the band touches
    // itself at the end was made by a change that fails this test.
    // Rules 1 and 2 as the manuscript states them (Uday 12-23): Rule A above (purity, Rule 1), rule
    // B (disc), Rule 2 (links, Task LK1 below, which replaces the disc test wherever it decides),
    // Rule 2 at the lower-dimensional part of I and the gap cut on simplices of every dimension.
    struct B1Link
    {
        std::map<size_t, F3> tri; // per tet at s, its link triangle (sorted)
    };
    const auto b1_link = [&](const size_t s) {
        B1Link r;
        for (const size_t t : tids_at(s)) {
            F3 f{{0, 0, 0}};
            size_t i = 0;
            for (const size_t v : sorted_tet(t))
                if (v != s && i < 3) f[i++] = v;
            r.tri[t] = f;
        }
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
    // Task PO1 (12-22), the manuscript's "Partial operations (option)", env WMTK_GROW_DISC_PARTS=1
    // (off by default). Unset: when the tets an operation would change at s fail Rule 2 together,
    // the operation is not made and no part is tried (the claim at the take's commit, the give-up
    // in lk_giveup()). =1: the set is split into the pieces of b1_pieces() and each piece that
    // passes Rule 2 alone is made (the behaviour before PO1). Why an option: the result of the
    // parts depends on the order in which they are made, and the manuscript states the rule without
    // it. A refused set is recorded as before (g_R for the claim, the tets left at s for the
    // give-up).
    const bool po_parts_on = [] {
        const char* e = std::getenv("WMTK_GROW_DISC_PARTS");
        return e != nullptr && std::string(e) == "1";
    }();
    // per round, [0] claims at the take's commit, [1] give-ups at the release: whole sets refused
    // by Rule 2; of them made in parts (at least one part made, WMTK_GROW_DISC_PARTS=1); of them
    // not made (no part made, or the switch unset)
    std::array<size_t, 2> po_parts{}, po_none{};
    // Task LK1 (12-22): claims and give-ups decided by main.tex's Rule 1 (purity), Rule 2 (links)
    // and the meeting set (the comment at LkOver below), for any input I (the comment at lk_low_f()
    // below); the gap cut on simplices of every dimension (the comment at breaking_raw() in the
    // take).
    logger().info(
        "\t[grow] WMTK_GROW_RULES 1 (LINKS_ILOW 1, GAP_ALLDIM 1), WMTK_GROW_GAP_GIVEUP 0");
    // over the run, [0] claims, [1] give-ups: whole sets refused by Rule 2 whose refusing vertex
    // lies in I_{<k} (0: no such vertex is tested); whole sets refused
    // by Rule 2 at an edge with both ends in I_{<k}
    std::array<size_t, 2> lk_low_n{}, lk_edge_n{};
    // over the run: breaking edges and faces at s in the gap cuts, and the
    // edges split that no breaking tet's cut splits
    size_t gap_lo_e = 0, gap_lo_f = 0, gap_lo_cuts = 0;
    // per round, [0] claims, [1] give-ups, applied operations only (a whole set; a part is not
    // counted): refused by Rule 2 at s; by Rule 2 at another vertex of C only; by the meeting set;
    // whole sets made
    std::array<size_t, 2> lk_r2s{}, lk_r2o{}, lk_meet{};
    size_t lk_lines = 0; // refusal lines printed this round (first 40)
    const auto lk_cur_t = [&](const size_t t) { return m_tet_attribute[t].label; };
    const auto lk_cur_f = [&](const F3& f) { return m_face_extra[fid_of(f)].label; };
    const auto lk_cur_e = [&](const E2& e) { return m_edge_attribute[eid_of(e[0], e[1])].label; };
    const auto lk_cur_v = [&](const size_t v) { return m_vertex_extra[v].label; };
    // Task LK1 (12-22): the local growth operation of main.tex section 4.1 (growth in one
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
    // faces; a point of I on no edge of I is not in it. Rules 1 and 2 for any input I: Rule 1,
    // every simplex of O is a face of a tet of O or a simplex of I, and a give-up never removes a
    // simplex of I (label 1; lk_after_giveup()). Rule 2 (thm:manifold), in S and in L, at every
    // vertex and edge tau of C: tau not in I_{<k}, Lk_{O_k}(tau), read from the tets of O alone, is
    // a ball, a sphere, or empty; tau in I_{<k}, no test, because for k = d the condition there
    // (the link embeds in the sphere) always holds. An edge is tested only when both its ends are
    // in I_{<k}: at any other edge the test at an end decides. Failure that motivated it: the rule
    // without it reads the edges and triangles of a curve or surface of I as part of Lk_O(v), so it
    // refused every claim there, already in S. MEASURED (12-22, the 9-case subset): the 6 cases
    // whose I is a curve or a surface claimed nothing in 30 rounds. I_{<k} is not stored. It is
    // read from label 1, which is set once from the input and which every operation keeps on the
    // image of I: a split gives each new simplex the label of the open simplex it lies in; a claim
    // and a give-up write no label 1 and change none; a swap keeps the labels of the old faces and
    // edges it keeps, and a flip of two faces of I gives the new two label 1; a collapse gives
    // merged simplices label 1 if either had it (closed_label()), and moves I only along itself.
    // lk_low_state() checks its topology each round (log only).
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
    // neither. lk_links_ok() reads X alone and passes at I_{<k}.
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
    // Rule 2 (links) at an edge e in the state ov: Lk_{O_k}(e), the edges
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
    // meeting set. low: the refusing vertex
    // is in I_{<k}; edge: Rule 2 refused at an edge with both ends in I_{<k} (why 2).
    struct LkRes
    {
        int why = 0;
        bool low = false, edge = false;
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
    // faces, and points), counted on the labels at the start of Growth (O = I here): faces and
    // edges of label 1 in no tet of label 1; vertices of label 1 in no tet of label 1 (points of I,
    // or vertices of such faces and edges); vertices of label 1 where Rule 2 (links) fails. No
    // special case follows from them: the rule decides as written.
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
                "\t[grow] LINKS {} at {} of {} tets refused by {}; Betti of the meeting set {} "
                "{} "
                "{}; made in parts {} tets",
                side == 0 ? "claim" : "give-up",
                s,
                n,
                w.why == 1 ? "Rule 2 (links) at s"
                           : (w.why == 2 ? "Rule 2 (links) at another vertex" : "the meeting set"),
                w.betti[0],
                w.betti[1],
                w.betti[2],
                r.made.size());
    };
    // Task LK1: the give-up at s. relb: the band tets at s that may be given up, read from the
    // labels (label 2; a tet of I is never given up); no take() on W, whose clause "W outside its
    // closed star at s is forbidden" is the front clause removed from main.tex. Rule 1, Rule 2
    // (links) and the meeting set decide (lk_run()).
    const auto lk_giveup = [&](const size_t s, const std::vector<size_t>& relb) {
        LkRun r;
        if (relb.empty()) return r;
        const int k = band_v(s);
        const bool self = k >= 0 && self_touch[size_t(k)] != 0;
        std::vector<std::vector<size_t>> pcs;
        if (po_parts_on) pcs = b1_pieces(relb, b1_link(s));
        r = lk_run(s, relb, false, self, po_parts_on ? &pcs : nullptr);
        lk_note(1, s, r, relb.size());
        if (r.whole.why != 0) {
            ++(r.made.empty() ? po_none[1] : po_parts[1]);
        }
        return r;
    };
    size_t b1_take_lines = 0; // the cut-down lines printed this run (first 40)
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
    if ((nb != 1))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUT=sheet runs without "
            "WMTK_GROW_ROOT_SEARCH and WMTK_GROW_CLEAVE, one band");
    // The max of f on segment [A, B] (end values fa, fb) by branch and bound
    // on f's 1-Lipschitz bound: on [t0, t1] with end values f0, f1, f <= (f0 + f1 + t1 - t0) / 2.
    // The interval of largest bound is halved (f read exactly at its midpoint) until no interval
    // can hold a value above max(thr, best + eps); an interval shorter than eps is dropped.
    // best > thr is a witness (exact f at a point, its t returned); otherwise the max is at most
    // thr + eps. Capped at 20000 reads (counted).
    struct EMax
    {
        double best = 0., t = 0.;
        size_t evals = 0;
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
    // A root of f = lv on [A, B] with f(A) - lv = ga < 0 < gb = f(B) - lv, by
    // the Illinois method with a bisection step where its point leaves the bracket, until the
    // bracket stops shrinking in doubles. The t from A.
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
    // The face hold's max (12-19 morning), decided where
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
    std::function<FX(const std::array<Vector3d, 3>&, double, double)> fh_refine;
    fh_refine = [&](const std::array<Vector3d, 3>& pf, const double thr, const double tk) -> FX {
        ExactBandIntegral::MaxInfo info;
        const double mx = bx->max_distance(pf, &info);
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
    // R3's running operation, for the refusal counts by kind (r3_forb_refused): 1 collapses,
    // 2 swaps, 3 moves, 0 splits.
    int fd_phase = 0;
    // The round's counts: tip searches (e12_edge_max()) and their reads; the largest pass count of
    // a take; the tip face searches and those whose witness did not verify; the dip edge and dip
    // face searches and their reads.
    struct SheetStats
    {
        size_t tip_search = 0, tip_evals = 0, pass_max = 0;
        size_t face_unverified = 0, face_search = 0, d_fsearch = 0, d_fevals = 0;
    } shx;
    // The two-line bound, an upper bound of f on [A, B]: Aa the nearest input piece of A at A0 =
    // d_Aa(A), Ab B's at B1 = d_Ab(B).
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
    // vertex; cleared at each round's start).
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
    const auto no_dip_4f =
        [](const double fmin, const double c, const double kappa, const double thr) {
            const double fl = fmin * (1. - 1e-12), cu = c * (1. + 1e-12);
            if (!(fl > thr)) return false;
            return (fl - thr) * (fl + thr) * (1. - 1e-12) >= kappa * cu * cu * (1. + 1e-12);
        };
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
    const auto dip_lb = [](const double f0, const double f1, const double h) {
        const double h2 = h * h;
        const double u =
            h2 > 0. ? std::min(1., std::max(0., (h2 + f0 * f0 - f1 * f1) / (2. * h2))) : 0.;
        const double q = h2 * u * u + (f1 * f1 - f0 * f0 - h2) * u + f0 * f0;
        return std::max(0.5 * (f0 + f1 - h), std::sqrt(std::max(0., q)));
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
    // Change A2 (12-23, code_A/plan_A.txt section 3): the cut rules' tests and splits, read by the take's cut phase and by the round's CUTS1 line. One band: delta = deltas[0], tau
    // = vtols[0] (x5_c()'s class), max_tol = tols[0], the search window eps = 1e-3 tols0[0] as
    // e12_edge_max()'s and edge_min()'s. Every test reads the simplex's vertices and f alone,
    // nothing of the labels.
    // CUTS1's counters, per round. Those that must read 0 mark where the code differs from
    // main.tex: nopoint (a clause applies, no point found passes its test: the rule says "cut at
    // such a point", the code cannot), undec (U11), off (the new vertex, at the position the split
    // gave it, misses the clause's bound), again (U18: KEEP lets a cut come back).
    struct CuStats
    {
        std::array<size_t, 6> split{}, nopoint{}; // by clause: 1 R1, 2 X, 3 D, 4 TF, 5 DF
        size_t undec_e = 0, undec_f = 0, off = 0, again = 0;
        size_t tracked = 0, box = 0; // triangle splits of tracked, bounding-box triangles (U12)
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
    // cu_seg_search() on a triangle: max_distance() is exact unless rule (a) gives it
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
            const double mx = bx->max_distance(pf, &info);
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
    // The take at front vertex s of band k; modes as 2D's (TAKE_CHECK: nothing happens; whether a
    // simplex of St(s) breaks (C) with size >= l_k).
    enum TakeMode { TAKE_NO_SPLIT, TAKE_RESTORED, TAKE_CHECK };
    const auto take = [&](const size_t s,
                          TakeStats& st,
                          const TakeMode mode,
                          std::vector<size_t>& claimed_vs) -> bool {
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
            // The x of the breaking edges (s, x), their far ends;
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
            // B holds the allowed simplices of St(s) of every dimension with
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
            if (mode == TAKE_CHECK) return br.size() > 0;
            if (br.size() > 0 && mode == TAKE_NO_SPLIT) {
                return false;
            }
            if (br.size() > 0) {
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
                // The breaking edges and faces at s, cut by the same rule, the edges at s first
                // (thm:enforcement).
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
                    const Rational from_s = Rational(0.5); // Task C1: =w, the give-up side
                    split_mid(s, w, &from_s);
                    ++cuts_made;
                }
                for (const auto& [a, b] : opp) {
                    const auto ring = get_one_ring_vids_for_vertex(a);
                    if (std::find(ring.begin(), ring.end(), b) == ring.end()) continue;
                    split_mid(a, b);
                    ++cuts_made;
                    ++gap_opp_cuts;
                }
                ++st.passes;
                st.split_e += cuts_made;
            }
        }
        const Breaking left = breaking();
        st.left += left.size();
        st.left_diam = std::max(st.left_diam, left.diam / l);
        if (mode == TAKE_RESTORED && left.size() > 0) {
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
        // The offset step "at a vertex s where the pre-condition holds" cuts first, also at a
        // beyond s; it claims only "if s is not beyond" (main.tex, sec:offset): cand is empty at a
        // beyond s, and the give-up below follows the cuts.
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
                    };
                    bool ended = false;
                    size_t made = 0;
                    made = cu_star(s, after, ended);
                    if (ended) return true;
                    if (made > 0) continue;
                }
                for (const auto& sigma : cand) {
                    claim(sigma);
                }
                break;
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
            // Task LK1: Rule 2 (links) at every vertex of C in S and L, and the meeting set unless
            // the band may touch itself; the parts (WMTK_GROW_DISC_PARTS=1) are made in sequence
            // (lk_run()).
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
                // Task RC1, Rule 1 (purity): C keeps only the accepted tets and their faces.
                std::set<std::vector<size_t>> top, C2;
                for (const auto& t : C) {
                    if (t.size() == 4 && acc.count(tid_of({{t[0], t[1], t[2], t[3]}})))
                        top.insert(t);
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
            const LkRun gr = lk_giveup(s, gv);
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
    // v was 8% of the pass, nearly all of it at vertices inside O.
    const auto on_front = [&](const size_t v) {
        if (band_v(v) < 0) return false;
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
    const double fvtol = vtols[0]; // its vertex tolerance (tau)
    // Whether triangle pqr lies in the trace's tolerance band, delta - tol <= f <= delta + tol on
    // all of it: its least f by min_triangle_distance() on the input's envelope (the settle
    // test's), its greatest by the band integral's max_distance(). 2D's min_distance() and
    // max_distance() over an edge, one dimension up.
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
        size_t c_o_alone = 0, c_off_o = 0, c_o_branch = 0, c_o_bend = 0, c_o_link = 0, c_join = 0,
               c_flat = 0;
        // R3c's and the quality step's swap refusals by the swap hook: the removed edge, off a
        // tracked surface, of stored order other than 0 or on the box; in O's substructure. The
        // quality step's swaps also count the engine's refusals (its rules, its AMIPS rule, an
        // inverted tet, the new simplex already there).
        size_t s_tracked = 0, s_o = 0;
        size_t c_after = 0; // front vertices breaking (C) with size >= l_k after R3
        // Tracked curve edges and tracked surface faces, the wall left out, after R3: all of
        // them, and those the held collapse does not test (a curve edge with no engine tags, so
        // no tube; a surface face without the stored tracking or an envelope), per feature.
        size_t env_edges = 0, env_faces = 0;
        std::map<int, size_t> env_untested;
        // The worst AMIPS of the mesh (get_quality()) where R3 starts and after R3a, R3b and R3c
        // (after R3d: remesh_state()), and the time of each of the three.
        double q_start = 0, q_a = 0, q_b = 0, q_c = 0, t_a = 0, t_b = 0, t_c = 0;
        // R3d, the smoothing pass, as 2D's: vertices moved, of them on the front, on a tracked
        // curve or surface, tracked points; frozen (the domain wall, tracked points); refused by
        // the side rule; the engine's counts; front vertices off the level set by more than tol
        // before and after.
        size_t d_moved = 0, d_moved_feature = 0, d_moved_point = 0, d_wall = 0, d_point = 0,
               d_side = 0, d_accepted = 0, d_pre_inverted = 0, d_envelope = 0, d_inverted = 0,
               d_quality = 0, d_off_before = 0, d_off_after = 0;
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
    RemeshStats* swap_hook_rs = nullptr;
    bool flip_pending = false;
    size_t n_flips = 0;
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
    const auto ks_cls = [&](const size_t v) { // the take's cls(): -1 inside, 0 on, 1 outside
        const double g = f_band(0, v) - deltas[0];
        return g < -vtols[0] ? -1 : (g > vtols[0] ? 1 : 0);
    };
    if (settle_level != 0)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_CUTS=rules replaces the cut rule settle_mark other "
            "than vertex names");
    std::vector<const Envelope*> dipq_env;
    if (nb == 1) {
        dipq_env.push_back(envelope_for(-1).get());
    } else {
        for (const int r : pieces[0]) dipq_env.push_back(envelope_for(r).get());
    }
    // the lowest distance found below thr; +inf when no primitive is listed
    const auto dipq_min = [&](const std::array<Vector3d, 3>& tri, const double thr) {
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
                if (m < thr) {
                    return m;
                }
            }
        }
        return m;
    };
    cu_dipq = [&](const std::array<Vector3d, 3>& tri, const double thr) {
        return dipq_min(tri, thr); // Change A2: DF's test (cu_tri_eval())
    };
    // Task K-3 (12-20), log only: the in-scope (sc_e())
    // inside-outside edges after Growth and after R3d, and after R3d those not there after
    // Growth (by vertex ids): the edges the next Growth phase's R1 cuts. About 0.1 s a call.
    std::set<E2> r1io_growth;
    const auto r1_io_count = [&](const bool after_growth) -> size_t {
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
    const auto r3_begin = [&]() {
        assign_bands();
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
            // The collapse is accepted (no check runs after this one), so the kept answers it
            // changes go.
            if (hook_pending) {
                hook_pending = false;
                kept_drop(*hook_kept, r3_removed, hook_a, hook_b);
                if (xw.erase(hook_a) > 0) ++xw_gone; // log only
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
    // Log only (EXPERIMENTAL step 8, seventh try): each vertex the last R3a made, with the two
    // neighbours whose midpoint it is closest to (its split edge; a split keeps positions).
    const auto r3a_split = [&]() {
        m_edge_split_mode = EdgeSplitMode::Optimization;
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
    const auto o_rules_sub = [&](const size_t a, const size_t b, RemeshStats& rs) {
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
        hook_refused = !(o_rules_front(a, b, *hook_rs) && o_rules_sub(a, b, *hook_rs));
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
    //  - the domain wall frozen, and a tracked point with no anchor (below); a
    //    vertex of a tracked curve or surface moves by the engine's held move, inside its tube or
    //    envelope, as in the old loop;
    //  - a vertex of O off the front, or a front vertex off the level set, may not end with f
    //    above max(delta + tol, f where it started) (side[v] 1). A vertex off O has no such rule
    //    (Uday 12-17): its rule (f not below min(delta - tol, f where it started)) existed only
    //    to keep the next round's growth quiet, which the exit no longer asks. MEASURED (side by
    //    side, the exit without quiet growth, no claim test, no quality step; with the rule and
    //    without): rounds the same in all 9 of SUBSET9 and the 65 2D cases, outputs different in 4
    //    and 5, worst AMIPS the same in SUBSET9 and lower in 3 2D cases (dd_d_in 60.3 -> 54.9);
    //    R3d's side refusals over SUBSET9 2888 -> 1674 (the rest by the rule for O);
    //  - every move refused if a tet inverts, by the engine's quality veto, or by the after-check
    //    (invariants(), m_t_ops_grow_check: the forbidden-face rule); a move off the tracked
    //    surfaces and curves whose full step is refused tries shorter steps.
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
        std::vector<double> f0(nv, 0.);
        std::vector<Vector3d> was(nv);
        // The front faces at v, each by its two other vertices.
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
        m_t_ops_grow_smooth_role = [&](const size_t v) { return v < nv ? int(role[v]) : 0; };
        m_t_ops_grow_side_ok = [&](const size_t v, const Vector3d& p) {
            if (v >= nv || side[v] == 0) return true;
            const double f = bx->distance(p);
            const bool up_ok = f <= std::max(fdelta + fvtol, f0[v]);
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
            const int fd = feature_dim_v(v);
            rs.d_moved_feature += fd == 1 || fd == 2;
            rs.d_moved_point += fd == 0;
        }
        rs.d_off_after = front_off();
        rs.t_smooth = elapsed() - t0;
        logger().info(
            "\t[grow] round {} (R3d): one smoothing pass, vertices moved {}, of "
            "them on the front 0, on a tracked curve or surface {}, tracked points {}; frozen: "
            "the domain wall {}, tracked points {}, front vertices on a curve or a surface 0; "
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
            rs.d_moved_feature,
            rs.d_moved_point,
            rs.d_wall,
            rs.d_point,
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
    const auto remesh_r3 = [&](RemeshStats& rs) {
        r3_begin();
        rs.q_start = worst_amips();
        r1_io_count(true); // Task K-3, log only
        double t0 = elapsed();
        rs.splits = r3a_split();
        rs.t_a = elapsed() - t0;
        if (frames) write_debug_frame(fmt::format("r{}S1_split", round));
        rs.q_a = worst_amips();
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
        rs.q_b = worst_amips();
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
        rs.q_c = worst_amips();
        p1_free(round, "R3c (swaps)"); // Task RC1, measure only
        fd_phase = 3;
        r3d_smooth(rs);
        fd_phase = 0;
        if (frames) write_debug_frame(fmt::format("r{}S4_smooth", round));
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
        r1_io_count(false); // Task K-3, log only
        r3_end();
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
        // Log only: failing vertices made by the last R3 (its splits), and made after it.
        // Log only: the failing vertices past the level set, and by distance to the forbidden set
        // in l_k: no forbidden set, [1, 2), [2, 4), [4, 8), [8, 16), >= 16; the forbidden
        // simplices.
        size_t v_past = 0, e_past = 0; // e_past: failing edges, midpoint past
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
        n3_in_growth = true;
        // The round's R3 counts.
        RemeshStats rs;
        bool r12_exit = false; // the exit check before R3 passed
        double t_r3 = 0;
        // SCRATCH 12-19 night, measurement only: the growth and exit-check times.
        double tl_grow = 0, tl_exit = 0;
        shx = SheetStats{}; // the round's counts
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
            const auto after_take = [&](const size_t s, const size_t splits0) {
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
            const auto take_no_split = [&](const size_t s) {
                claimed_vs.clear();
                const size_t splits0 = st.splits();
                note_pre(s);
                const bool ft_took = take(s, st, TAKE_NO_SPLIT, claimed_vs);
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
            const auto drain = [&]() { drain_q1(); };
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
            size_t r1_passes = 1, r2_passes = 0, n_restored = 0, n_nothing = 0;
            std::string per_r1 = fmt::format("{}/{}", st.n_claimed, st.cuts);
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
                const size_t q2_size = queue2.size(), restored0 = n_restored, nothing0 = n_nothing,
                             claimed0 = st.n_claimed, splits00 = st.splits();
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
            bool exit_split_after = false; // settle_mark above "vertex": failed at the check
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
                    logger().info(
                        "\t[grow] round {} exit check, front edges and faces "
                        "(settle_mark \"{}\"): edges {} failing {} (shorter than l_k 0), faces "
                        "{} failing {} (longest edge shorter than l_k 0), vertices {} failing {} "
                        "(every edge shorter than l_k 0, skipped: no forbidden simplex in Cl "
                        "St(v) 0; moved by the last contact slide 0, of them to the target 0, "
                        "within l_k where that R3d ended 0; made by the last R3 0, after it 0); "
                        "splits: edges 0, faces 0, their new edges 0, sizing halved at 0; "
                        "{:.3f} s; "
                        "failing "
                        "vertices past "
                        "the level set {}, by distance to the forbidden set / l_k (none, [1, 2), "
                        "[2, 4), [4, 8), [8, 16), >= 16) 0 0 0 0 0 0; forbidden simplices 0; "
                        "failing with "
                        "a "
                        "forbidden simplex in a tet at them: vertices 0, edges 0, faces 0",
                        round,
                        mark,
                        x.edges,
                        x.e_fail,
                        x.faces,
                        x.f_fail,
                        x.verts,
                        x.v_fail,
                        elapsed() - t0,
                        x.v_past);
                }
                logger().info(
                    "\t[grow] round {} exit check {} R3: tets above stop_energy {} {} (worst "
                    "{:.4g}); stall refinement: {}; exit {}",
                    round,
                    when,
                    m_params.stop_energy,
                    n_bad,
                    worst,
                    sr_what,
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
                    "\t[grow] CUTS1 round {} (WMTK_GROW_CUTS=rules): splits R1 {}, X {}, D {}, "
                    "TF {}, DF {}, of the triangle splits tracked {}, on the bounding box {}; a "
                    "clause applies and no point passes its bound (must be 0): R1 (|f - delta| <= "
                    "tau / 2) {}, X {}, D {}, TF {}, DF {}; undecided, the extreme value within "
                    "the "
                    "search window (U11, must be 0): edges {}, triangles {}; new vertices whose f "
                    "misses their clause's bound (must be 0) {}; cuts of a simplex with the "
                    "positions of one cut in an earlier round (U18, must be 0) {}; takes deferred "
                    "(TAKE_DEFER, must be 0) 0; vertices left (DEPTH_DEFER, must be 0) 0; "
                    "tracked complexes whose components or V - E + F changed since the start (must "
                    "be 0) {} of {}; give-ups' root cuts with |f - delta| > tau / 2 (must be 0) "
                    "0; "
                    "after Growth, simplices a clause applies to: edges {}, triangles {}, "
                    "undecided edges {}, triangles {}; noted: give-ups (no cut phase on St(s)) 0, "
                    "takes ended by (C) after a split 0, remeshing operations KEEP refused by the "
                    "rules since the last CUTS1 line 0 (KEEP off); Rule F: list 0, pops 0, "
                    "splits when queue1 was empty 0",
                    round,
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
                    tc_bad,
                    std::max(tc.size(), cu_tc0.size()),
                    cu_left[0],
                    cu_left[1],
                    cu_left[2],
                    cu_left[3]);
                cus = CuStats{};
                cu_seen.clear();
            }
            exit_check("before");
            tl_exit = elapsed() - t_round - tl_grow;
            {
                // Log only: what growth left: the tip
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
                    "\t[grow] round {} sheet (WMTK_GROW_CUT=sheet, stage {}, tau {:.4g}): R1 0 R2 "
                    "0 "
                    "S 0 (inside 0 on 0 outside 0; sphere 0 cylinder 0 plane 0; S cuts of "
                    "edges of I 0, repeated sheets 0, bisected roots 0) M edges 0 "
                    "M_link_inside 0 M "
                    "faces 0 (opposite inside 0, tracked not split 0, witness clamped 0, "
                    "children "
                    "inverted in doubles 0) M_not_outside 0 root_not_on 0; tip edges found 0, "
                    "tip "
                    "faces found 0; tip searches {} (reads {}), face searches {} (witness not "
                    "verified {}), dip searches 0 (reads 0); take passes max {}, S sweeps max "
                    "0, "
                    "S sweep cap hit 0; L' all-on tets declined 0, taken out of O 0; D edges 0 "
                    "D faces 0 (minimum "
                    "on the face's boundary 0, not verified 0, tracked not split 0; edge "
                    "searches 0 reads 0, "
                    "face searches {} reads {}); tets that would need a D-tet 0 "
                    "(WMTK_GROW_SHEET_TRACE=1 only); takes "
                    "ended by a D split 0",
                    round,
                    3,
                    fvtol,
                    shx.tip_search,
                    shx.tip_evals,
                    fs0,
                    fu0,
                    shx.pass_max,
                    shx.d_fsearch,
                    shx.d_fevals);
                logger().info(
                    "\t[grow] round {} cuts by holder (Task I-1, log only; O / claimable / "
                    "neither): "
                    "R1 0 0 0, S 0 0 0, M-edge 0 0 0; WMTK_GROW_SHEET_SCOPE=0: out of "
                    "scope, "
                    "not read: R edges 0, tip simplices 0, S edges 0, D candidates 0 (reads, "
                    "not distinct)",
                    round);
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
                        "(every edge shorter than l_k 0, skipped 0, moved by this R3's contact "
                        "slide 0 "
                        "(to the target 0, within l_k where R3d ended 0; made by this R3 0), "
                        "not in the fallback's "
                        "set, "
                        "not "
                        "halved 0); after-R3 splits: edges 0, faces 0, their new edges 0, "
                        "sizing halved at 0",
                        round,
                        mark,
                        y.e_fail,
                        y.e_past,
                        y.f_fail,
                        y.v_fail);
                }
            }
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
                "band 0, link condition of O {}, b newly on the front off the level set {}, Rule "
                "V 0, a new tet flat {}, a front vertex newly breaking (C) 0; R3c swaps of edges "
                "{}, of faces {}, refused: the removed edge off a tracked surface of stored order "
                "other than 0 or on the box {}, in O's substructure {}, a front vertex newly "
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
                rs.c_o_link,
                rs.c_join,
                rs.c_flat,
                rs.swaps,
                rs.face_swaps,
                rs.s_tracked,
                rs.s_o,
                rs.c_after,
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
        logger().info(
            "\t[grow] round {} sheet: at the round's end folds {}, R3d slides refused at tau "
            "0",
            round,
            count_folds().folds);
        if (frames) write_debug_frame(fmt::format("r{}S_end", round));
        if (stopped) break;
        // Stop when the exit check before R3 passed.
        if (r12_exit && round > 0) { // Task P; Task M: not with a vertex left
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
            "breaking tet's cut {}; the pre-condition before a give-up: looked at 0, broken with "
            "size >= l_k 0, of them by a simplex through s 0, where the gap cut splits an edge "
            "of O at s 0, gap cuts made 0",
            lk_low_n[0],
            lk_low_n[1],
            lk_edge_n[0],
            lk_edge_n[1],
            gap_lo_e,
            gap_lo_f,
            gap_lo_cuts);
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
        "passes 0, their tries refused by the front rule 0; R3b: faces off the level set "
        "passed 0",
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
