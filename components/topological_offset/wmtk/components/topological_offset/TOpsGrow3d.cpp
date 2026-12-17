#include "TopoOffsetTetMesh.h"

#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <set>
#include <tuple>
#include <unordered_map>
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
// SCRATCH 12-16 night, exact: a hash of a simplex's sorted vertices, for the feature memo and the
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
// Log only (WMTK_GROW_ENV_PROBE): the engine's exact envelope, built and asked as it is, that hands
// every triangle it finds outside to on_outside. Envelope::any_outside() asks an exact envelope's
// triangles through is_outside() alone (first_sample_outside() answers false for it), so every
// refusal of a triangle reaches on_outside.
class ProbeEnvelope : public Envelope
{
public:
    using Envelope::is_outside;
    std::function<void(const std::array<Eigen::Vector3d, 3>&)> on_outside;
    bool is_outside(const std::array<Eigen::Vector3d, 3>& tri) const override
    {
        const bool out = Envelope::is_outside(tri);
        if (out && on_outside) on_outside(tri);
        return out;
    }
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
// and tets (s, x, y, z), and a derived pass also splits tets.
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
    // Contract, the metric: f = the exact distance to I, read with the trace's tolerance. As 2D's.
    const double tol = sphere_trace_tol(delta);
    const auto P = [&](const size_t v) -> const Vector3d& { return m_vertex_attribute[v].m_posf; };
    // SCRATCH 12-16 night, exact: bx->distance(P(v)) kept per vertex with the position it was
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
    // EXPERIMENTAL 12-15 (env WMTK_GROW_SPACING=1, with WMTK_GROW_REMESH): 2D's spacing rules
    // (TOpsGrow2d.cpp, the switch, which gives the argument and the measurements), one dimension
    // up. A take vertex (a metric cut, a gap cut, a derived pass's centroid or edge midpoint) is
    // inserted only >= h from every alive take vertex, R3b never removes one, R3d never moves one
    // to < h from another; a remesh vertex (R3a, the quality step) only >= h from every point
    // where a remesh insertion ever happened (m_grow_spacing). Both sets are packed in the
    // bounded domain, so the loop reaches a quiet exit check, as 2D argues. h = c l_k with c =
    // min(1/4, tol_k / l_k) (2D: 1/3). Why 1/4: a derived pass's tet centroid must always pass the
    // test. A tet of inside-ball diameter d (6 V / A, A the sum of its face areas: the size the
    // take reads) has its centroid at a quarter of each height from the face, 3 V / (4 A_i) =
    // (d / 8)(A / A_i) from face i; each face's area is below the sum of the other three, so A_i <
    // A / 2 and the centroid lies > d / 4 >= l_k / 4 from every face, and from every vertex of the
    // mesh, none of which is inside the tet. (2D: an edge is below half the perimeter, so a
    // triangle's centroid lies > d / 3 from its boundary.) h <= tol_k keeps "no metric cut within
    // h of s" leaving s within tol of the level set, as in 2D. Off, the loop is as before.
    const bool spacing = [] {
        const char* e = std::getenv("WMTK_GROW_SPACING");
        return e != nullptr && std::string(e) == "1";
    }();
    // SCRATCH 12-15 night, the 2D night's switches one dimension up (2D: TOpsGrow2d.cpp, where
    // each switch's comment gives Uday's words and the measurements).
    // WMTK_GROW_QUALITY_EXIT=1: a check is quiet only if no tet has AMIPS above stop_energy as
    // well, and the quality step runs with the spacing rules off (Uday: "We need this guarantee
    // on the result that the amips < stop energy").
    const bool quality_exit = [] {
        const char* e = std::getenv("WMTK_GROW_QUALITY_EXIT");
        return e != nullptr && std::string(e) == "1";
    }();
    // SCRATCH 12-16 evening (WMTK_GROW_STUCK_REFINE=1, with WMTK_GROW_QUALITY_EXIT): the engine's
    // stall refinement, as the old loop ran it (TOpsLoop3d, "quality refinement, the engine's"):
    // at a quality-exit check that finds tets above stop_energy, if the worst AMIPS stalled since
    // the last such check (optimization_stalled()) and the cooldown is over,
    // refine_sizing_around_worst() lowers the sizing scalars at the worst tets' vertices
    // (stuck_refine_* parameters) and queues each one's longest edge for R3a's split_all_edges().
    // The sizing only falls, so R3b no longer collapses what the refinement splits. Why: MEASURED
    // (n65-n68), no order of the quality step's own operations converges on the whole suite:
    // QUALITY_OPS=3 and 4 cap r10_sphere_convex_a_in (a 2-round split/swap cycle, AMIPS 143.3 /
    // 149.7), 1 and the no-rise split cap double_sphere_through and r10_sphere_convex_c_in.
    const bool stuck_refine = [] {
        const char* e = std::getenv("WMTK_GROW_STUCK_REFINE");
        return e != nullptr && std::string(e) == "1";
    }();
    double sr_prev = 0.;
    int sr_cooldown = 0;
    size_t sr_calls = 0, sr_refined = 0;
    // WMTK_GROW_SMOOTH_CONTACT=1 (SCRATCH 12-16 night): R3d moves a front vertex more than tol off
    // the level set (a front stopped by contact or by l_k) as it moves a vertex of O: the side rule
    // (f may not rise above max(delta + tol, f where it started)), no inverted tet, the engine's
    // quality veto, and (C) for every front vertex whose star the move changes. Without it such a
    // vertex is frozen. Why: Uday 12-15, "Give remeshing freedom ... envelopes and the tolerance
    // band are the only holds". A move changes no simplex and no label, so the tets at the vertex
    // keep their forbidden faces, and (C) keeps them small: no take can claim them after it.
    // MEASURED (n25): the tets above stop_energy that no collapse or swap removes have 3-4
    // vertices on such a front.
    const bool smooth_contact = [] {
        const char* e = std::getenv("WMTK_GROW_SMOOTH_CONTACT");
        return e != nullptr && std::string(e) == "1";
    }();
    size_t smooth_contact_n = 0; // log: front vertices off the level set given a move, summed
    // WMTK_GROW_SMOOTH_NO_SIDE_OFF_O=1 (SCRATCH 12-16 night): R3d's side rule for a vertex off O
    // (f may not fall below min(delta - tol, f where it started)) is dropped; the rule for a
    // vertex of O (f may not rise above max(delta + tol, f where it started)) stays. Why: Uday
    // 12-16, run (c), to measure the rounds it costs with today's exit check.
    const bool smooth_no_side_off_o = [] {
        const char* e = std::getenv("WMTK_GROW_SMOOTH_NO_SIDE_OFF_O");
        return e != nullptr && std::string(e) == "1";
    }();
    // WMTK_GROW_SLIDE_TRIES=1 (SCRATCH 12-16 night): R3d's level-set slides ask (C) and the
    // claim test on each try (m_t_ops_grow_slide_tries, TOpsLoop3d.cpp).
    const bool slide_tries = [] {
        const char* e = std::getenv("WMTK_GROW_SLIDE_TRIES");
        return e != nullptr && std::string(e) == "1";
    }();
    // WMTK_GROW_SMOOTH_TRIES=1 (SCRATCH 12-16 night): R3d's moves of vertices off the input take
    // 2D's tries (m_t_ops_grow_smooth_tries, Optimize3d.cpp smooth_after()).
    const bool smooth_tries = [] {
        const char* e = std::getenv("WMTK_GROW_SMOOTH_TRIES");
        return e != nullptr && std::string(e) == "1";
    }();
    // WMTK_GROW_COLLAPSE_CONTACT=1 (SCRATCH 12-16 night): R3b's band test (2a) holds a face of
    // O's boundary with a vertex off the level set only to f <= delta + tol (see the test). Why:
    // MEASURED (q1m two_segments, the midpoint gap cut): front vertices 3284 -> 12281 in round 3,
    // and no collapse can thin them: no face off the level set lies in the band.
    const bool collapse_contact = [] {
        const char* e = std::getenv("WMTK_GROW_COLLAPSE_CONTACT");
        return e != nullptr && std::string(e) == "1";
    }();
    size_t collapse_contact_n = 0; // log: such faces that passed the one-sided test
    // WMTK_GROW_STALL_EVERY_ROUND=1 (SCRATCH 12-16 night, with WMTK_GROW_STUCK_REFINE): the stall
    // refinement is checked as the engine checks it (TetOptimizerMesh::mesh_improvement()): at the
    // exit check of every round where some tet has AMIPS above stop_energy, quiet growth or not;
    // the cooldown starts at stuck_refine_cooldown and the previous worst AMIPS advances at every
    // such check. Without it, only a check where growth was quiet (WMTK_GROW_STUCK_REFINE's
    // gating).
    const bool stall_every_round = [] {
        const char* e = std::getenv("WMTK_GROW_STALL_EVERY_ROUND");
        return e != nullptr && std::string(e) == "1";
    }();
    if (stall_every_round && !stuck_refine)
        log_and_throw_error("WMTK_GROW_STALL_EVERY_ROUND=1 runs with WMTK_GROW_STUCK_REFINE=1");
    if (stall_every_round) sr_cooldown = m_params.stuck_refine_cooldown;
    // WMTK_GROW_QUALITY_OPS=3 (SCRATCH 12-16): the quality step removes each tet with AMIPS above
    // stop_energy by R3b's collapse of one of its edges (shortest first, both directions), else
    // by R3c's swap of one of its edges or faces, else by the split of its longest edge; first
    // under the claim test, then in a pass with claims allowed (WMTK_GROW_R3_NO_CLAIM=qclaim)
    // that tries the same three operations. Why the collapse and the swap first: 2D's quality
    // step splits the longest edge, which in 3D keeps the bad shape (a tet with a short edge keeps
    // it in a child; a flat tet's edge midpoint lies in its plane). MEASURED (n23, q1
    // two_segments, q1 wall, q4 point): of the splits made, 99% left a new tet above stop_energy,
    // and the bad tets doubled in each step (point round 12: 127 -> 270; two_segments round 4:
    // 2165 -> 5008). Why the split at all: MEASURED (s55, double_sphere_through), with collapses
    // and swaps alone the case never converged (worst AMIPS 210.5 after 90.5 s); with the split
    // step alone (n49) 5 rounds, 18.5 s. Why the pass with claims allowed tries all three:
    // MEASURED (kirby n55, r10_sphere_convex_d_in, rounds 5-27): one tet of I with two front
    // vertices and two forbidden vertices (AMIPS 104.6) that no collapse or swap removes in either
    // pass, and its split is not made. The other orders (no split; the split last; a split refused
    // if it raises the worst AMIPS) each capped a suite case (n65-n68; see
    // WMTK_GROW_STUCK_REFINE above).
    const bool quality_ops = [] {
        const char* e = std::getenv("WMTK_GROW_QUALITY_OPS");
        return e != nullptr && std::string(e) == "3";
    }();
    // WMTK_GROW_COLLAPSE_LIMIT_LEN=1: R3b's and the quality step's collapses run with TetWild's
    // limit_collapse_length: the engine refuses a collapse that leaves an edge longer than 4/3 of
    // its target (TetOptimizerMesh::collapse_leaves_long_edge()). 2D: with TriWild's AMIPS rule
    // alone, 110-185 such edges per round, split again by the next round's R3a.
    const bool collapse_limit_len = [] {
        const char* e = std::getenv("WMTK_GROW_COLLAPSE_LIMIT_LEN");
        return e != nullptr && std::string(e) == "1";
    }();
    // Step 5, O's front as a tracked surface of the engine during R3, held by the engine's exact
    // envelope of radius tol around the front where R3 starts, built again every round (Uday,
    // 12-17: "Yes, as proposed"; "engine's! ... exact!"). Each switch needs the one before it.
    // WMTK_GROW_STEP5_LOG=1, log only (the output is the same with it on or off): where each R3
    // starts, O's front by kind, the front envelope built and timed, the faces outside it; over
    // R3b and the quality step, the collapses made that the engine's rules for a tracked vertex
    // would refuse once the front is tracked (see the log).
    const bool step5_log = [] {
        const char* e = std::getenv("WMTK_GROW_STEP5_LOG");
        return e != nullptr && std::string(e) == "1";
    }();
    // WMTK_GROW_FRONT_TRACK=1: every untracked front face is tracked of OFFSET_SURFACE_CLASS
    // where R3 starts and untracked where it ends, so R1, R2 and the exit check read the mesh as
    // without it (PROVISIONAL, step 5 question Q5: the front tracked during R3 only, or through
    // R1 and R2 too); the operations hold those faces to the front envelope by the engine's rules
    // for tracked faces (m_t_ops_grow_front_tracked). The loop's own rules are unchanged, O's
    // contract in today's forms among them (PROVISIONAL, step 5 question Q3: the contract's form).
    // MEASURED (the 8 cases, max_rounds 10, against checkpoint 4's runs): every R3 end with no
    // face of the front's class outside the front envelope or off the front, no front face
    // untracked, no surface flag or stored order out of step; the worst AMIPS higher in all 8
    // (point 13.52 -> 45.07); r10_sphere_convex_d_in at the round cap, one tet at AMIPS 125.2
    // above stop_energy 100 for its last 6 rounds (checkpoint 4: converged after 4), the
    // smoother's moves refused by an envelope 481 -> 4758 in its round 1.
    const bool front_track = [] {
        const char* e = std::getenv("WMTK_GROW_FRONT_TRACK");
        return e != nullptr && std::string(e) == "1";
    }();
    if (front_track && !step5_log)
        log_and_throw_error("WMTK_GROW_FRONT_TRACK=1 runs with WMTK_GROW_STEP5_LOG=1");
    // WMTK_GROW_ENV_PROBE=1, log only, with WMTK_GROW_FRONT_TRACK: the front envelope's refusals
    // of a triangle during R3 (ProbeEnvelope), by the operation that asked (a collapse's
    // after-check in R3b and the quality step; in R3d the smoother's containment, the level-set
    // slide's engine solve, whose checks do not decide, and the slide's containment test), by the
    // kind of the face before the operation (its three vertices within tol of the level set; else
    // one below delta - tol; else one above delta + tol), whether a vertex of it was within l_k of
    // a forbidden vertex (at its position where R3 starts), and whether after the operation its
    // three vertices lie in the band delta - tol <= f <= delta + tol, and whether the loop's band
    // rule (change G', m_t_ops_grow_front_ok) accepts the face. A collapse and the smoother stop at
    // the first face outside (one per refused try); the slide's test asks every face. MEASURED
    // (the 8 cases, round 1): faces of kind (i), all in the band after: collapses 4808 (G' accepts
    // all), the slide's test 247353 (G' 95%); of kind (ii) below: collapses 36588 (G' 99%), the
    // smoother 10663 (G' 76%), the slide's test 7198 (G' 99%); within l_k of F 2199, 501, 420.
    const bool env_probe = [] {
        const char* e = std::getenv("WMTK_GROW_ENV_PROBE");
        return e != nullptr && std::string(e) == "1";
    }();
    if (env_probe && !front_track)
        log_and_throw_error("WMTK_GROW_ENV_PROBE=1 runs with WMTK_GROW_FRONT_TRACK=1");
    // WMTK_GROW_WATCH=x,y,z,r, log only, with WMTK_GROW_STEP5_LOG: after each R3 step, the worst
    // tet and the worst of the tets with a vertex or the centroid within r of (x, y, z) (the ball);
    // every operation the loop's check accepts with a tet in the ball (in R3d, those that change
    // the ball's worst AMIPS); R3d's tries at the ball's vertices; where R3c starts, the engine's
    // swap of each edge of the ball's worst tet as a dry run (watch_swaps()); with
    // WMTK_GROW_ENV_PROBE, every refusal of a face with a vertex in the ball, with its distance
    // from the front envelope's faces in tol.
    const std::array<double, 4> watch = [] {
        std::array<double, 4> w{{0., 0., 0., -1.}};
        const char* e = std::getenv("WMTK_GROW_WATCH");
        if (e != nullptr && std::sscanf(e, "%lf,%lf,%lf,%lf", &w[0], &w[1], &w[2], &w[3]) != 4)
            w[3] = -1.;
        return w;
    }();
    const bool watch_on = watch[3] > 0.;
    const Vector3d watch_c(watch[0], watch[1], watch[2]);
    if (watch_on && !step5_log)
        log_and_throw_error("WMTK_GROW_WATCH runs with WMTK_GROW_STEP5_LOG=1");
    // WMTK_GROW_WATCH_COLLAPSE=a,b, log only, with WMTK_GROW_WATCH: where R3b starts and ends, the
    // engine's collapse of va onto vb as a dry run under R3b's rules and hooks
    // (watch_collapse_try()).
    const std::array<long, 2> watch_collapse = [] {
        std::array<long, 2> w{{-1, -1}};
        const char* e = std::getenv("WMTK_GROW_WATCH_COLLAPSE");
        if (e != nullptr && std::sscanf(e, "%ld,%ld", &w[0], &w[1]) != 2) w = {{-1, -1}};
        return w;
    }();
    double sp_h = 0; // h, set with the bands' tolerances (below)
    size_t gap_opp_cuts = 0; // the gap cut's bisections of edges off s with a forbidden end
    std::vector<size_t> sp_take; // the take vertices, in insertion order (none is ever removed)
    // The take marks dropped once, at the first quiet exit check (see it): ids below
    // sp_free_below are no take vertices.
    bool sp_released = false;
    size_t sp_free_below = 0;
    // Log only, since the last exit check: live insertions, collapses, claims. As 2D's.
    std::array<size_t, 3> sp_since{}, sp_at_check{};
    // WMTK_GROW_SPACING's bookkeeping. An inserted vertex is one a step adds after the round loop
    // starts: its id is >= sep_n0 (no slot is reused before consolidate_mesh()). Its kind, the
    // step that made it: 0 a metric cut, 1 a derived pass's tet or face centroid, 2 its edge
    // midpoint, 3 a gap cut, 4 an R3a split, 5 a quality split.
    size_t sep_n0 = size_t(-1);
    std::vector<signed char> sep_kind; // per id - sep_n0: its kind; -1 retired, -2 unseen
    // A take vertex: kinds 0-3.
    const auto sp_is_take = [&](const size_t v) {
        if (sep_n0 == size_t(-1) || v < sep_n0 || v < sp_free_below ||
            v - sep_n0 >= sep_kind.size())
            return false;
        return sep_kind[v - sep_n0] >= 0 && sep_kind[v - sep_n0] <= 3;
    };
    // p at least h from every alive take vertex but skip.
    const auto sp_take_far = [&](const Vector3d& p, const size_t skip) {
        for (const size_t u : sp_take) {
            if (u != skip && sp_is_take(u) && (P(u) - p).squaredNorm() < sp_h * sp_h) return false;
        }
        return true;
    };
    // A round's counts (logged, then reset), as 2D's, with the derived pass's face centroids
    // skipped as its edge midpoints are (face_refused).
    struct SpacingStats
    {
        size_t cut_refused = 0, mid_refused = 0, face_refused = 0, gap_refused = 0, cut_near_s = 0,
               centroid_close = 0, fallback = 0, fallback_clean = 0, a_refused = 0,
               q_bad_before = 0, q_bad_after = 0, q_split = 0, q_refused = 0, q_C = 0, q_engine = 0,
               d_undone = 0;
    };
    SpacingStats sp;
    size_t sp_q_last = 0; // the last quality step's splits (it runs in R3, after the exit check)
    const auto sep_note = [&](const size_t v, const int kind) {
        if (!spacing || sep_n0 == size_t(-1) || v < sep_n0) return;
        if (sep_kind.size() <= v - sep_n0) sep_kind.resize(v - sep_n0 + 1, -2);
        sep_kind[v - sep_n0] = static_cast<signed char>(kind);
        ++sp_since[0];
        if (kind <= 3) sp_take.push_back(v);
    };
    const auto sep_retire = [&](const size_t v) {
        if (!spacing || sep_n0 == size_t(-1) || v < sep_n0 || v - sep_n0 >= sep_kind.size()) return;
        if (sep_kind[v - sep_n0] < 0) return;
        sep_kind[v - sep_n0] = -1;
    };
    // Per band: delta_k, its tolerance and f_k. As 2D's.
    std::vector<double> deltas(nb), tols(nb);
    std::vector<std::vector<int>> pieces(nb);
    for (size_t k = 0; k < nb; ++k) {
        deltas[k] = nb == 1 ? delta : m_offset_params.offsets[k].target_distance;
        tols[k] = sphere_trace_tol(deltas[k]);
    }
    if (spacing) {
        double c = 1. / 4.;
        for (size_t k = 0; k < nb; ++k) c = std::min(c, tols[k] / l_term);
        sp_h = c * l_term;
        m_grow_spacing = {};
        m_grow_spacing.h = sp_h;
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
        if (nb == 1) return bx->distance(q);
        double d = std::numeric_limits<double>::infinity();
        for (const int r : pieces[size_t(k)]) d = std::min(d, band_exact_for(r)->distance(q));
        return d;
    };
    const auto within_k = [&](const int k, const size_t v) {
        return (nb == 1 ? dist(v) : dist_k(k, P(v))) <= deltas[size_t(k)] + tols[size_t(k)];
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
    // SCRATCH 12-16 night, exact: the engine's edge id, the lowest tet at both ends times 6 plus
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
    // SCRATCH 12-16 night, exact: sorted and unique as the std::set it replaces gave them.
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
            // SCRATCH 12-15 (Uday: "self-contact should never be allowed, unless explicitly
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
    // WMTK_GROW_REMESH's collapses and swaps drop the entries they make untrue (memo_forget(),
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
    struct HookGuard
    {
        ~HookGuard()
        {
            g_feature_e_hook = nullptr;
            g_feature_f_hook = nullptr;
            g_feature_tf = nullptr;
        }
    } hook_guard;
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
        sep_note(m_t_split.local().new_vertex, 0);
        keep_order(m_t_split.local().new_vertex);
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
        return m;
    };
    const auto split_tet_c = [&](const T4& t4) {
        const size_t tid = tid_of(t4);
        const int bt = band_t(tid);
        const size_t m = split_cells(tuple_from_tet(tid), {tid}, true);
        if (m == size_t(-1)) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: the split of tet ({}, {}, {}, {}) failed",
                t4[0],
                t4[1],
                t4[2],
                t4[3]);
        }
        // WMTK_GROW_SPACING: never closer than h (proven at the switch; counted, not refused).
        if (spacing && !sp_take_far(P(m), m)) ++sp.centroid_close;
        sep_note(m, 1);
        keep_order(m);
        if (bt < 0) return;
        set_vband(m, bt);
        for (int i = 0; i < 4; ++i) {
            eband[ekey(t4[size_t(i)], m)] = bt;
            for (int j = i + 1; j < 4; ++j) {
                fband[fkey({{t4[size_t(i)], t4[size_t(j)], m}})] = bt;
            }
        }
        for (const F3& f : faces_of(t4)) tband[tkey({{f[0], f[1], f[2], m}})] = bt;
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
        sep_note(m, 1);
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
        sep_note(m, from_a != nullptr ? 3 : 2);
        keep_order(m);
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

    // Check: the band never holds a simplex its tags forbid. As 2D's, with tets.
    const auto forbidden_in_O = [&]() {
        size_t n = 0;
        for (const Tuple& t : get_vertices()) {
            if (inO_v(t.vid(*this)) && !allowed_vertex(t.vid(*this))) ++n;
        }
        for (const auto& [a, b] : all_edges()) {
            if (inO_e(a, b) && !allowed_edge(a, b)) ++n;
        }
        for (const F3& f : all_faces()) {
            if (inO_f(f) && !allowed_face(f)) ++n;
        }
        for (const size_t tid : all_tids()) {
            if (inO_t(tid) && !allowed_tet(tid)) ++n;
        }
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
    // SCRATCH 12-16 afternoon, output only (WMTK_GROW_END_FRAMES=1): the features file and the
    // start and end frames with the frames off, for the viewer of timing runs.
    const bool end_frames = frames || [] {
        const char* e = std::getenv("WMTK_GROW_END_FRAMES");
        return e != nullptr && std::string(e) == "1";
    }();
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
        if (end_frames) std::ofstream(out + "_grow_features.json") << features_json(c);
    }
    const size_t forbidden_start = forbidden_in_O();
    size_t forbidden_max = 0;
    logger().info(
        "\t[grow] start (3D): delta {:.6g}, tol {:.3g}, l {:.3g}{}, max_rounds {}, the band may "
        "touch itself: {}; {}; topology {}; forbidden simplices in O {} (must be 0)",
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
    bool cycled = false;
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
        // SCRATCH 12-15 night, log only: the first inverted tets, their vertices (rounded or not,
        // double position, vertex kind of sep_note when known), 6V in doubles and exact, the
        // longest edge and 6V / longest^3.
        {
            size_t shown = 0;
            for (const size_t tid : tids) {
                const Tuple t = tuple_from_tet(tid);
                if (!(is_inverted_f(t) || is_inverted(t)) || shown >= 6) continue;
                ++shown;
                const T4 q = oriented_tet_vids(tid);
                const Vector3d e1 = P(q[1]) - P(q[0]), e2 = P(q[2]) - P(q[0]),
                               e3 = P(q[3]) - P(q[0]);
                const double v6f = e1.dot(e2.cross(e3));
                const Vector3r r0 = m_vertex_attribute[q[0]].pos();
                const Vector3r r1 = m_vertex_attribute[q[1]].pos() - r0,
                               r2 = m_vertex_attribute[q[2]].pos() - r0,
                               r3 = m_vertex_attribute[q[3]].pos() - r0;
                const Rational v6r = r1[0] * (r2[1] * r3[2] - r2[2] * r3[1]) -
                                     r1[1] * (r2[0] * r3[2] - r2[2] * r3[0]) +
                                     r1[2] * (r2[0] * r3[1] - r2[1] * r3[0]);
                double le = 0.;
                for (int i = 0; i < 4; ++i)
                    for (int j = i + 1; j < 4; ++j) le = std::max(le, (P(q[i]) - P(q[j])).norm());
                std::string vtxt;
                for (const size_t v : q) {
                    vtxt += fmt::format(
                        " [{} rounded {} ({:.17g}, {:.17g}, {:.17g}) tets at it {}]",
                        v,
                        m_vertex_attribute[v].m_is_rounded ? 1 : 0,
                        P(v)[0],
                        P(v)[1],
                        P(v)[2],
                        get_one_ring_tids_for_vertex(v).size());
                }
                logger().error(
                    "\t[grow] SCRATCH inverted tet {}: 6V double {:.6g}, exact {:.6g}, longest "
                    "edge {:.6g} "
                    "({:.4g} l_k), 6V / longest^3 {:.3g};{}",
                    tid,
                    v6f,
                    v6r.to_double(),
                    le,
                    le / l_term,
                    v6r.to_double() / (le * le * le),
                    vtxt);
            }
        }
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
    // SCRATCH 12-15 night, log only: a round's claiming takes of the drains by the take vertex's
    // f / delta: at the level set (>= 1 - 2 tol / delta) or below it.
    size_t r_claim_ls = 0, r_claim_below = 0;
    double r_cfmin = 1e30, r_cfmax = -1e30;
    // A take's counts. As 2D's, with tet splits.
    struct TakeStats
    {
        size_t n_claimed = 0, n_nothing = 0, simplices = 0;
        size_t passes = 0, split_t = 0, split_f = 0, split_e = 0;
        size_t left = 0;
        double left_diam = 0;
        size_t cuts = 0, outside_D = 0;
        size_t no_take = 0;
        size_t third = 0; // step 6 S3's third-edge splits
        // Step 6 S4: releases, their edges split at a root, their edges leaving whole (no root).
        size_t releases = 0, release_splits = 0, release_whole = 0;
        size_t splits() const
        {
            return split_t + split_f + split_e + cuts + third + release_splits;
        }
        void add(const TakeStats& o)
        {
            n_claimed += o.n_claimed;
            n_nothing += o.n_nothing;
            simplices += o.simplices;
            passes += o.passes;
            split_t += o.split_t;
            split_f += o.split_f;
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
    // EXPERIMENTAL 12-14 (log only, Uday 12-14): why the derived passes split. A tet breaks (C)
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
    // SCRATCH 12-16 afternoon, log only: the cut points' distance to the nearer end of the cut
    // edge,
    // / l_k, in [0, 1e-3, 1e-2, 0.1, 0.5, 1, inf): metric cuts, gap cuts.
    std::array<size_t, 6> near_mc{}, near_gc{};
    const auto near_bin = [](const double r) {
        return size_t(r < 1e-3 ? 0 : r < 1e-2 ? 1 : r < 0.1 ? 2 : r < 0.5 ? 3 : r < 1 ? 4 : 5);
    };
    // Step 6, the root rule (STEP6_PLAN.md; 2D's the same). A vertex is inside if f_k < delta_k -
    // tol_k, on the level set if |f_k - delta_k| <= tol_k, past if f_k > delta_k + tol_k.
    // WMTK_GROW_ROOT_LOG=1 (S0, log only), per round: (a) front vertices past the level set R1
    // skipped; at the takes, read before the metric cuts: (b) edges (s, x), s and x inside, not
    // in O, in D(s), with an interior root from s, and of them those the claim takes whole; (c)
    // the third edges of the joining cells (edges not at s), not in O, both ends inside, with an
    // interior root from either end; (d) edges (s, x), s inside, x on the level set, with a root
    // from s before x, by its distance to x (what PROVISIONAL (Q1) leaves unsplit); (e) at takes by
    // s on the level set, the claimed edges (s, x) to an inside x with an interior root from x, by
    // its distance to s (what PROVISIONAL (Q2) leaves). Takes the R1 memo answers are not run, so
    // not read.
    const bool root_log = [] {
        const char* e = std::getenv("WMTK_GROW_ROOT_LOG");
        return e != nullptr && std::string(e) == "1";
    }();
    // WMTK_GROW_ROOT_EDGES=1 (S2): the metric cut traces the edges (s, x) to an inside x too, not
    // only to an x past the level set; an x on the level set is not traced, the edge joins
    // unsplit (PROVISIONAL (Q1), the 12-10 rule and label growth's). The claim test's probes run
    // the same loop, so they ask what the take does (PROVISIONAL (Q10)). MEASURED 12-17 (checkpoint
    // 4 settings, max_rounds 10, 8 cases): outputs change only where S0's (b) > 0
    // (r10_sphere_convex_d_in, two_segments; point and one_edge identical), and (b)'s edges the
    // claim took whole go 3 -> 0 and 2 -> 0. Rounds and worst AMIPS unchanged; metric cuts +3 and
    // +2, all at >= 0.5 l_k from the nearer end; R3 time +0.7% and +1.0%.
    const bool root_edges = [] {
        const char* e = std::getenv("WMTK_GROW_ROOT_EDGES");
        return e != nullptr && std::string(e) == "1";
    }();
    // WMTK_GROW_ROOT_THIRD=1 (S3, measured with S2 on): third-edge splits at roots (the take says
    // which edges). Per round: the splits, the edges split at one root found from both ends,
    // and the splits' distance to the nearer end of the edge in l_k bins (as near_mc).
    const bool root_third = [] {
        const char* e = std::getenv("WMTK_GROW_ROOT_THIRD");
        return e != nullptr && std::string(e) == "1";
    }();
    size_t third_n = 0, third_same = 0;
    std::array<size_t, 6> third_bin{};
    // WMTK_GROW_RELEASE=1 (S4, measured with S2 and S3 on): in R1, a front vertex past the level
    // set releases (the grow loop says how) instead of being skipped. WMTK_GROW_RELEASE_PROBE=1
    // (S4p, with S4 and WMTK_GROW_R3_NO_CLAIM=qclaim): the claim test also refuses an R3
    // operation that newly makes a front vertex past the level set (PROVISIONAL (Q7): both
    // measured). Per round: releases, their splits, the edges leaving whole, the front vertices
    // still past after R1 and R2, and (S4p) the R3 refusals so far. MEASURED 12-17 (S2 and S3
    // on, the 8 cases): S4 changes only the cases with S0's (a) > 0 under S3: two_segments
    // (releases 1, 1, 1 in rounds 1-3; 4 rounds instead of 3; worst AMIPS 79.45 -> 40.3) and
    // r10_sphere_convex_d_in (1 release, rounds and worst AMIPS unchanged); no front vertex past
    // after R1 and R2 in any round, O's topology as before. S4p on top: two_segments 1 release,
    // 4 R3 refusals, 3 rounds, worst AMIPS 93.87; r10_sphere_convex_d_in none, 2 refusals.
    const bool release = [] {
        const char* e = std::getenv("WMTK_GROW_RELEASE");
        return e != nullptr && std::string(e) == "1";
    }();
    const bool release_probe = [] {
        const char* e = std::getenv("WMTK_GROW_RELEASE_PROBE");
        return e != nullptr && std::string(e) == "1";
    }();
    size_t rel_refused = 0;
    struct RootLog
    {
        std::set<size_t> past;
        size_t b_root = 0, b_whole = 0, c_root = 0, d_stop = 0, e_root = 0, d_join = 0;
        std::array<size_t, 6> d_bin{}, e_bin{};
        std::array<size_t, 3> d_fbin{}, e_fbin{};
    } rlog;
    const auto f_band = [&](const int k, const size_t v) {
        return nb == 1 ? dist(v) : dist_k(k, P(v));
    };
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
    // (d) and (e) in f (log only): the largest |f_k - delta_k| on the segment from a root to the
    // level-set end that Q1 / Q2 leave unsplit, in tol_k, binned [0, 1], (1, 2], (2, inf). 3D has
    // no exact min of f on a segment, and the trace cannot measure it (it stops at the root, and
    // a trace from the level-set end stops at once), so f is sampled at spacing <= tol_k / 10:
    // f_k is 1-Lipschitz, so the true largest is at most tol_k / 20 above the sampled one.
    // MEASURED 12-17 (S2 on, the 8 cases): of the roots joined unsplit, (d) 733 and (e) 221, all
    // but 2 lie within 1 tol (1 above 2 tol in two_segments, 1 at 1-2 tol in
    // r10_sphere_convex_d_in), though 28% and 40% of them lie more than l_k from the end.
    const auto f_off_bin = [&](const int k, const Vector3d& a, const Vector3d& b) {
        const double dk = deltas[size_t(k)], tk = tols[size_t(k)];
        const size_t n = std::max<size_t>(1, size_t(std::ceil((b - a).norm() / (0.1 * tk))));
        double m = 0.;
        for (size_t i = 0; i <= n; ++i)
            m = std::max(m, std::abs(dist_k(k, a + (double(i) / double(n)) * (b - a)) - dk));
        return size_t(m <= tk ? 0 : m <= 2. * tk ? 1 : 2);
    };
    // EXPERIMENTAL 12-14 (Uday 12-14, "we can try"), env WMTK_GROW_GAP_CUT=1: restoring (C) by
    // the gap cut in place of the derived pass (the take, below, says what it does and why).
    const bool gap_cut = [] {
        const char* e = std::getenv("WMTK_GROW_GAP_CUT");
        return e != nullptr && std::string(e) == "1";
    }();
    // R3's running operation, for the claim test's refusal counts by kind (ncl_ref): 1 collapses,
    // 2 swaps, 3 moves, 0 splits.
    int fd_phase = 0;
    // The distance from a point to a simplex, kept for the vertex-distance test experiment
    // (12-16): fd_seg() to a segment, fd_tri() to a triangle, fd_dist() to an FdCand.
    const auto fd_seg = [](const Vector3d& q, const Vector3d& a, const Vector3d& b) {
        const Vector3d ab = b - a;
        const double n2 = ab.squaredNorm();
        const double t = n2 > 0. ? std::clamp((q - a).dot(ab) / n2, 0., 1.) : 0.;
        return (q - (a + t * ab)).norm();
    };
    // The distance from q to triangle abc: to its plane if q's projection lies in it, else to its
    // edges (a flat triangle: its edges).
    const auto fd_tri =
        [&](const Vector3d& q, const Vector3d& a, const Vector3d& b, const Vector3d& c) {
            const Vector3d n = (b - a).cross(c - a);
            const double n2 = n.squaredNorm();
            if (n2 > 0.) {
                const double t = (q - a).dot(n) / n2;
                const Vector3d p = q - t * n;
                if ((b - a).cross(p - a).dot(n) >= 0. && (c - b).cross(p - b).dot(n) >= 0. &&
                    (a - c).cross(p - c).dot(n) >= 0.)
                    return std::abs(t) * std::sqrt(n2);
            }
            return std::min({fd_seg(q, a, b), fd_seg(q, b, c), fd_seg(q, c, a)});
        };
    // A simplex as a closed point set: n = 1 a point, 2 a segment, 3 a triangle, 4 a tet (0
    // inside, else the distance to its faces). 2D's, one dimension up; the unused corners repeat
    // the last one.
    struct FdCand
    {
        int n;
        std::array<Vector3d, 4> x;
    };
    [[maybe_unused]] const auto fd_dist = [&](const FdCand& c, const Vector3d& q) {
        if (c.n == 1) return (q - c.x[0]).norm();
        if (c.n == 2) return fd_seg(q, c.x[0], c.x[1]);
        if (c.n == 3) return fd_tri(q, c.x[0], c.x[1], c.x[2]);
        const auto vol =
            [](const Vector3d& a, const Vector3d& b, const Vector3d& c3, const Vector3d& d) {
                return (b - a).dot((c3 - a).cross(d - a));
            };
        const std::array<Vector3d, 4>& x = c.x;
        const double o0 = vol(q, x[1], x[2], x[3]), o1 = vol(x[0], q, x[2], x[3]),
                     o2 = vol(x[0], x[1], q, x[3]), o3 = vol(x[0], x[1], x[2], q);
        const bool neg = o0 < 0. || o1 < 0. || o2 < 0. || o3 < 0.,
                   pos = o0 > 0. || o1 > 0. || o2 > 0. || o3 > 0.;
        if (vol(x[0], x[1], x[2], x[3]) != 0. && !(neg && pos)) return 0.;
        return std::min(
            {fd_tri(q, x[1], x[2], x[3]),
             fd_tri(q, x[0], x[2], x[3]),
             fd_tri(q, x[0], x[1], x[3]),
             fd_tri(q, x[0], x[1], x[2])});
    };
    // The take at front vertex s of band k; modes as 2D's (TAKE_CHECK: nothing happens; whether a
    // simplex of St(s) breaks (C) with size >= l_k, for WMTK_GROW_REMESH).
    // TAKE_PROBE_NB (SCRATCH 12-16 night, WMTK_GROW_R3_NO_CLAIM=qclaim): nothing happens; whether
    // the take would claim or make a metric cut, where the caller has just read that no simplex
    // breaks (C) (TAKE_CHECK false on the same mesh): breaking() is not read again.
    // TAKE_PROBE_CUT (the same switch): TAKE_PROBE_NB asking only whether the take would make a
    // metric cut.
    enum TakeMode {
        TAKE_ALL,
        TAKE_NO_SPLIT,
        TAKE_RESTORED,
        TAKE_CHECK,
        TAKE_PROBE_NB,
        TAKE_PROBE_CUT
    };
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
        const auto clst_o_v = [&](const size_t v) { return v == s || inO_e(s, v); };
        const auto clst_o_e = [&](const size_t a, const size_t b) {
            if (a == s || b == s) return inO_e(a, b);
            return inO_f({{s, a, b}});
        };
        const auto clst_o_f = [&](const F3& f) {
            if (has_s(f)) return inO_f(f);
            return inO_t(tid_of({{s, f[0], f[1], f[2]}}));
        };
        const auto forb_v = [&](const size_t v) {
            return !allowed_vertex_k(k, v) || (!self && inO_v(v) && !clst_o_v(v));
        };
        const auto forb_e = [&](const size_t a, const size_t b) {
            return !allowed_edge_k(k, a, b) || (!self && inO_e(a, b) && !clst_o_e(a, b));
        };
        const auto forb_f = [&](const F3& f) {
            return !allowed_face_k(k, f) || (!self && inO_f(f) && !clst_o_f(f));
        };
        const auto forb_t = [&](const size_t tid) {
            return !allowed_tet_k(k, tid) || (!self && inO_t(tid) && !has_s_t(tid));
        };
        // SCRATCH 12-15 night, exact: inside breaking() (no mesh change there) the link of s is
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
            double diam = 0; // the largest size among them
            size_t size() const { return tets.size(); }
        };
        const auto breaking_raw = [&]() {
            Breaking br;
            // SCRATCH 12-16 night, exact: forb_v, forb_e and forb_f answered once per simplex of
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
            for (const size_t tid : tids_at(s)) {
                if (forb_t(tid)) continue;
                const T4 vs = sorted_tet(tid);
                bool forb_face = false;
                for (const size_t v : vs) forb_face = forb_face || (v != s && d_v(v));
                for (const auto& [a, b] : edges_of_tet(vs)) forb_face = forb_face || d_e(a, b);
                for (const F3& f : faces_of(vs)) forb_face = forb_face || d_f(f);
                if (!forb_face) continue;
                // The inside ball's diameter: 6 V / A = |det(u, w, z)| / A, A the sum of the four
                // face areas.
                const Vector3d u = P(vs[1]) - P(vs[0]), w = P(vs[2]) - P(vs[0]),
                               z = P(vs[3]) - P(vs[0]);
                double area = 0;
                for (const F3& f : faces_of(vs))
                    area += 0.5 * (P(f[1]) - P(f[0])).cross(P(f[2]) - P(f[0])).norm();
                const double d = area > 0 ? std::abs(u.dot(w.cross(z))) / area : 0.0;
                if (d < l) continue;
                br.tets.push_back(vs);
                br.sizes.push_back(d);
                br.diam = std::max(br.diam, d);
            }
            return br;
        };
        const auto breaking = [&]() {
            lk_built = false;
            return breaking_raw();
        };
        // Framework, restoring (C), as 2D's: if a tet breaks (C) with size >= l_k, those tets get
        // ONE derived pass: each split at its centroid, then every face of them at its centroid,
        // then every edge of them at its midpoint, each face and edge once (the derived
        // subdivision in 3D; DESIGN.md: "3D also faces"; PORT_3D_CHECK_12-13.md: "tets split at
        // their centroid"). Not repeated. A split of a link edge splits every tet around it, and
        // a split of a link face the tet beyond it, which is why a batch's closed stars are
        // disjoint.
        {
            const Breaking br =
                mode == TAKE_PROBE_NB || mode == TAKE_PROBE_CUT ? Breaking{} : breaking();
            if (mode == TAKE_CHECK) return br.size() > 0;
            if (br.size() > 0 && mode == TAKE_NO_SPLIT) return false;
            if (br.size() > 0) {
                std::set<F3> fs;
                std::set<E2> es;
                for (const T4& t4 : br.tets) {
                    for (const F3& f : faces_of(t4)) fs.insert(f);
                    for (const E2& e : edges_of_tet(t4)) es.insert(e);
                }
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
                if (gap_cut) {
                    // The gap cut (WMTK_GROW_GAP_CUT; Uday 12-15: "edit the gap-cut step to just
                    // bisect, instead of use l explicitly"): edges of the breaking tets split once
                    // each, at their midpoints, collected before the cuts:
                    //  - of a breaking tet with a forbidden edge or face at s, every edge (s, w);
                    //  - of one without, (s, w) only for w a vertex of a forbidden simplex of the
                    //    tet. Its pieces at s then hold no forbidden simplex, as with every edge
                    //    cut (each forbidden simplex off s has all its vertices cut away from s).
                    //    Why not every edge: the cut of every edge also bisects the edges from s
                    //    to its fellow front vertices, refining the front itself at each halving.
                    //    MEASURED (n60, r2_c): round 1's gap cut 63,434 edge splits, the contact
                    //    surface refined to about l_k;
                    //  - every edge not at s, not forbidden, with a forbidden end (Uday: "Gap cut
                    //    also bisects x-y"). Why: without it the cuts at s halve only toward the
                    //    forbidden vertex x and never cut (x, y) (2D, MEASURED there).
                    // A tet with a forbidden edge or face at s keeps it in every piece at s, so no
                    // piece of it at s is ever in D(s); each take halves its piece at s. Each edge
                    // is cut at a point of its own, so the tets sharing it agree. Why the gap cut
                    // and not the derived pass: MEASURED (r2_sphere_convex c_in, no remeshing),
                    // the derived pass split 11234 tets, 79% of them in their last halving (1-2
                    // l_k), each halving 4-5 times as many as the one before: it refines the whole
                    // contact to l_k, where only the distance to it matters. Why the midpoint and
                    // not the cut at min(l_k / 2, |s w| / 2) from w (from s at a tet with a
                    // forbidden simplex at s), the first form: MEASURED (the 28 cases,
                    // runs3d_grow_12-14, s9all_off and s9all_on), all converge, but with
                    // remeshing the worst AMIPS of the last remesh rises from 35-95 to 5117-19350
                    // in every case that restores (C): the cut at l_k / 2 from w leaves pieces
                    // next to w as thin as l_k / 2 and as wide as the tet (TOpsGrow2d.cpp traces
                    // the same in 2D).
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
                    // WMTK_GROW_SPACING (EXPERIMENTAL 12-15, 2D's rule): a cut closer than h to an
                    // alive take vertex is not made; the tets still breaking (C) after the cuts
                    // that were made get a centroid split, the derived pass's first step, which
                    // always passes (see the switch). Still one pass, as 2D's.
                    size_t cuts_made = 0, cuts_refused = 0, fallback = 0;
                    // The edges of the breaking tets not at s, not forbidden, with a forbidden end.
                    std::set<E2> opp;
                    for (const T4& t4 : br.tets) {
                        for (const auto& [a, b] : edges_of_tet(t4)) {
                            if (a == s || b == s || forb_e(a, b)) continue;
                            if (forb_v(a) || forb_v(b)) opp.insert(ekey(a, b));
                        }
                    }
                    for (const size_t w : ws) {
                        const double len = (P(w) - P(s)).norm();
                        const Rational from_s(0.5);
                        if (spacing &&
                            !sp_take_far(P(s) + from_s.to_double() * (P(w) - P(s)), size_t(-1))) {
                            ++cuts_refused;
                            continue;
                        }
                        {
                            const double fr = from_s.to_double();
                            ++near_gc[near_bin(std::min(fr, 1.0 - fr) * len / l)];
                        }
                        split_mid(s, w, &from_s);
                        ++cuts_made;
                    }
                    for (const auto& [a, b] : opp) {
                        const auto ring = get_one_ring_vids_for_vertex(a);
                        if (std::find(ring.begin(), ring.end(), b) == ring.end()) continue;
                        if (spacing && !sp_take_far((P(a) + P(b)) / 2.0, size_t(-1))) {
                            ++cuts_refused;
                            continue;
                        }
                        split_mid(a, b);
                        ++cuts_made;
                        ++gap_opp_cuts;
                    }
                    if (spacing) {
                        for (const T4& t4 : breaking().tets) {
                            split_tet_c(t4);
                            ++fallback;
                        }
                        sp.gap_refused += cuts_refused;
                        sp.fallback += fallback;
                        if (cuts_refused == 0) sp.fallback_clean += fallback;
                    }
                    ++st.passes;
                    st.split_e += cuts_made;
                    st.split_t += fallback;
                } else {
                    for (const T4& t4 : br.tets) split_tet_c(t4);
                    // WMTK_GROW_SPACING (EXPERIMENTAL 12-15, 2D's rule for its edge midpoints): a
                    // face centroid or an edge midpoint closer than h to an alive take vertex is
                    // skipped. (C) is still restored by repeated passes: the tet centroids alone
                    // cut each breaking tet into four of a quarter of its volume (2D: three of a
                    // third of the area; argued, not checked). PROVISIONAL: 2D's derived pass has
                    // no face centroids; they are treated as its edge midpoints, which the
                    // argument does not need either.
                    size_t faces_made = 0, mids_made = 0;
                    for (const F3& f : fs) {
                        if (spacing &&
                            !sp_take_far((P(f[0]) + P(f[1]) + P(f[2])) / 3.0, size_t(-1))) {
                            ++sp.face_refused;
                            continue;
                        }
                        split_face_c(f);
                        ++faces_made;
                    }
                    for (const auto& [a, b] : es) {
                        if (spacing && !sp_take_far((P(a) + P(b)) / 2.0, size_t(-1))) {
                            ++sp.mid_refused;
                            continue;
                        }
                        split_mid(a, b);
                        ++mids_made;
                    }
                    ++st.passes;
                    st.split_t += br.tets.size();
                    st.split_f += faces_made;
                    st.split_e += mids_made;
                }
            }
        }
        const Breaking left =
            mode == TAKE_PROBE_NB || mode == TAKE_PROBE_CUT ? Breaking{} : breaking();
        st.left += left.size();
        st.left_diam = std::max(st.left_diam, left.diam / l);
        if (mode == TAKE_RESTORED && left.size() > 0) {
            ++st.no_take;
            return true;
        }
        // Contract, the metric cut. As 2D's: each edge of D(s) from s, not in O, whose far end is
        // past the level set, split where f_k crosses delta_k; after each cut, (C) checked (the
        // cut keeps it, PROVEN; a breaking simplex with size >= l_k throws).
        const bool rl_on = root_log && mode != TAKE_PROBE_NB && mode != TAKE_PROBE_CUT;
        std::vector<std::pair<size_t, double>> rl_b; // WMTK_GROW_ROOT_LOG (b)
        std::vector<std::pair<size_t, size_t>> rl_d; // (d): x, the bin in f
        std::vector<std::tuple<size_t, double, size_t>> rl_e; // (e): x, distance, the bin in f
        const double dk = deltas[size_t(k)], tk = tols[size_t(k)];
        if (within(s)) {
            if (rl_on) {
                const bool s_in = f_band(k, s) < dk - tk; // else on the level set
                for (const size_t x : link(s)) {
                    if (inO_e(s, x) || !ds_e(s, x)) continue;
                    const double fx = f_band(k, x), len = (P(x) - P(s)).norm();
                    Rational fr;
                    if (s_in && fx < dk - tk && root_from(k, s, x, fr)) rl_b.push_back({x, 0.});
                    if (s_in && std::abs(fx - dk) <= tk && root_from(k, s, x, fr)) {
                        ++rlog.d_stop;
                        ++rlog.d_bin[near_bin((1. - fr.to_double()) * len / l)];
                        const Vector3d r = P(s) + fr.to_double() * (P(x) - P(s));
                        rl_d.push_back({x, f_off_bin(k, r, P(x))});
                    }
                    if (!s_in && fx < dk - tk && root_from(k, x, s, fr)) {
                        const Vector3d r = P(x) + fr.to_double() * (P(s) - P(x));
                        rl_e.push_back({x, (1. - fr.to_double()) * len / l, f_off_bin(k, r, P(s))});
                    }
                }
            }
            // PROVISIONAL (Q2): s on the level set traces nothing; its trace stops at t = 0, so
            // the fraction test below cuts no edge, and its cells join by the vertex test.
            for (const size_t x : link(s)) {
                // SCRATCH 12-16 night, exact: within(x), a distance, read first (the three are
                // reads; their order changes no answer).
                if ((root_edges ? std::abs(f_band(k, x) - dk) <= tk : within(x)) || inO_e(s, x) ||
                    !ds_e(s, x))
                    continue;
                Vector3d p;
                size_t steps = 0;
                Rational fraction;
                if (!sphere_trace_on_edge(
                        [&](const Vector3d& q) { return dist_k(k, q); },
                        deltas[size_t(k)],
                        P(s),
                        P(x),
                        p,
                        steps,
                        fraction))
                    continue;
                if (!(fraction > Rational(0)) || !(fraction < Rational(1))) continue;
                if (mode == TAKE_PROBE_NB || mode == TAKE_PROBE_CUT) return true;
                // WMTK_GROW_SPACING (EXPERIMENTAL 12-15, 2D's rule): no cut where the crossing q
                // lies within h of s (f_k is 1-Lipschitz, so f_k(s) >= f_k(q) - h with h <= tol_k:
                // s stands for the crossing), nor where q lies closer than h to an alive take
                // vertex.
                if (spacing) {
                    const Vector3d q = P(s) + fraction.to_double() * (P(x) - P(s));
                    if ((q - P(s)).squaredNorm() < sp_h * sp_h) {
                        ++sp.cut_near_s;
                        continue;
                    }
                    if (!sp_take_far(q, size_t(-1))) {
                        ++sp.cut_refused;
                        continue;
                    }
                }
                {
                    const double fr = fraction.to_double(), len = (P(x) - P(s)).norm();
                    ++near_mc[near_bin(std::min(fr, 1.0 - fr) * len / l)];
                }
                split_from(s, x, fraction);
                ++st.cuts;
                if (left.size() > 0) continue;
                const Breaking after = breaking();
                if (after.size() > 0) {
                    log_and_throw_error(
                        "EXPERIMENTAL_t_ops_grow: the contract broke (C): the metric cut of edge "
                        "({}, {}) of D(s) left {} simplices breaking (C) with size >= l_k (the "
                        "largest {:.4g} l_k) in the star of {}, where (C) held up to l_k before "
                        "the cut",
                        s,
                        x,
                        after.size(),
                        after.diam / l,
                        s);
                }
            }
            // Step 6 S3 (STEP6_PLAN.md section 4), WMTK_GROW_ROOT_THIRD=1: the third edges of the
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
            // the third edges).
            if (root_third) {
                std::set<std::array<size_t, 2>> third;
                const auto add_third = [&](const std::vector<size_t>& c) {
                    for (size_t i = 0; i < c.size(); ++i) {
                        for (size_t j = i + 1; j < c.size(); ++j) {
                            if (c[i] != s && c[j] != s)
                                third.insert({{std::min(c[i], c[j]), std::max(c[i], c[j])}});
                        }
                    }
                };
                for (const F3& f : faces_at(s)) {
                    if (inO_f(f) || !ds_f(f) || feature_dim[size_t(feature_f(f))] != 2) continue;
                    if (within(f[0]) && within(f[1]) && within(f[2])) add_third({f[0], f[1], f[2]});
                }
                for (const size_t tid : tids_at(s)) {
                    if (inO_t(tid) || !ds_t(tid)) continue;
                    const T4 t = sorted_tet(tid);
                    if (within(t[0]) && within(t[1]) && within(t[2]) && within(t[3]))
                        add_third({t[0], t[1], t[2], t[3]});
                }
                for (const auto& e : third) {
                    const size_t x = e[0], y = e[1];
                    if (inO_e(x, y) || !(f_band(k, x) < dk - tk) || !(f_band(k, y) < dk - tk))
                        continue;
                    Rational a, b;
                    const bool ra = root_from(k, x, y, a), rb = root_from(k, y, x, b);
                    if (!ra && !rb) continue;
                    if (mode == TAKE_PROBE_NB || mode == TAKE_PROBE_CUT) return true;
                    const double len = (P(y) - P(x)).norm();
                    const auto bin = [&](const Rational& fr) {
                        const double r = fr.to_double();
                        ++third_bin[near_bin(std::min(r, 1. - r) * len / l)];
                    };
                    if (ra) {
                        const size_t m1 = vert_capacity();
                        split_mid(x, y, &a);
                        bin(a);
                        ++st.third;
                        ++third_n;
                        if (rb && b < Rational(1) - a) {
                            const Rational g = b / (Rational(1) - a);
                            split_mid(y, m1, &g);
                            bin(b);
                            ++st.third;
                            ++third_n;
                        } else if (rb)
                            ++third_same;
                    } else {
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
        // SCRATCH 12-16 night, exact: a probe asks only whether C below would be nonempty, which
        // is whether one candidate exists (claim() puts each candidate in C): the same tests,
        // the distances first, and the first candidate answers. MEASURED (macOS sample, n37
        // wall, round 1 R3b): the probe 12% of the pass, nearly always answering no.
        if (mode == TAKE_PROBE_CUT) return false;
        if (mode == TAKE_PROBE_NB) {
            if (!within(s)) return false;
            for (const size_t x : link(s)) {
                if (within(x) && !inO_e(s, x) && ds_e(s, x) &&
                    feature_dim[size_t(feature_e(s, x))] == 1)
                    return true;
            }
            for (const F3& f : faces_at(s)) {
                if (within(f[0]) && within(f[1]) && within(f[2]) && !inO_f(f) && ds_f(f) &&
                    feature_dim[size_t(feature_f(f))] == 2)
                    return true;
            }
            for (const size_t tid : tids_at(s)) {
                if (inO_t(tid)) continue;
                const T4 t = sorted_tet(tid);
                if (within(t[0]) && within(t[1]) && within(t[2]) && within(t[3]) && ds_t(tid))
                    return true;
            }
            return false;
        }
        // Contract, which simplices of D(s) the star claims, as 2D's: a simplex is claimed on its
        // own only where its tracked feature has its dimension, a tet (always in a region), a face
        // of a surface, an edge of a curve; every other simplex joins only as a face of a claimed
        // one, and a vertex is never claimed alone.
        if (within(s)) {
            std::vector<std::vector<size_t>> cand;
            for (const size_t x : link(s)) {
                if (!inO_e(s, x) && ds_e(s, x) && within(x) &&
                    feature_dim[size_t(feature_e(s, x))] == 1)
                    cand.push_back({std::min(s, x), std::max(s, x)});
            }
            std::vector<std::vector<size_t>> faces, tets;
            for (const F3& f : faces_at(s)) {
                if (inO_f(f) || !ds_f(f) || feature_dim[size_t(feature_f(f))] != 2) continue;
                if (!(within(f[0]) && within(f[1]) && within(f[2]))) continue;
                faces.push_back({f[0], f[1], f[2]});
            }
            for (const size_t tid : tids_at(s)) {
                if (inO_t(tid) || !ds_t(tid)) continue;
                const T4 t = sorted_tet(tid);
                if (!(within(t[0]) && within(t[1]) && within(t[2]) && within(t[3]))) continue;
                tets.push_back({t[0], t[1], t[2], t[3]});
            }
            std::sort(tets.begin(), tets.end());
            cand.insert(cand.end(), faces.begin(), faces.end());
            cand.insert(cand.end(), tets.begin(), tets.end());
            if (rl_on) { // WMTK_GROW_ROOT_LOG (c); third edges in O skipped (PROVISIONAL (Q3))
                std::set<std::array<size_t, 2>> third;
                for (const auto& sigma : cand) {
                    for (size_t a = 0; a < sigma.size() && sigma.size() > 2; ++a) {
                        for (size_t b = a + 1; b < sigma.size(); ++b) {
                            if (sigma[a] == s || sigma[b] == s) continue;
                            third.insert(
                                {{std::min(sigma[a], sigma[b]), std::max(sigma[a], sigma[b])}});
                        }
                    }
                }
                for (const auto& e : third) {
                    if (inO_e(e[0], e[1]) || !(f_band(k, e[0]) < dk - tk) ||
                        !(f_band(k, e[1]) < dk - tk))
                        continue;
                    Rational fr;
                    if (root_from(k, e[0], e[1], fr) || root_from(k, e[1], e[0], fr)) ++rlog.c_root;
                }
            }
            for (const auto& sigma : cand) claim(sigma);
        }
        for (const auto& t : C) {
            if (!in_D(t)) ++st.outside_D;
        }
        for (const auto& [x, r] : rl_b) { // WMTK_GROW_ROOT_LOG (b), (e): after the claim
            ++rlog.b_root;
            if (C.count({std::min(s, x), std::max(s, x)})) ++rlog.b_whole;
        }
        for (const auto& [x, fb] : rl_d) {
            if (!C.count({std::min(s, x), std::max(s, x)})) continue;
            ++rlog.d_join;
            ++rlog.d_fbin[fb];
        }
        for (const auto& [x, r, fb] : rl_e) {
            if (!C.count({std::min(s, x), std::max(s, x)})) continue;
            ++rlog.e_root;
            ++rlog.e_bin[near_bin(r)];
            ++rlog.e_fbin[fb];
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
        ++sp_since[2];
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
    // EXPERIMENTAL 12-13 (env WMTK_GROW_REMESH=1), remeshing between rounds, as 2D's
    // (TOpsGrow2d.cpp at 135b33f27b, which says what each rule keeps and what measured it): a
    // round of R1 (queue1 = the front, drained as the claim-first order drains it, a vertex past
    // the level set skipped) and R2 (each restorable vertex of queue2 once) in the round order
    // (Uday 12-16; see it, after the first drain), then R3, then the exit check. R3 is a remesh
    // of the whole mesh at the old loop's target length l s (TOpsLoop3d.cpp, t_ops_loop()): length
    // splits (R3a), length collapses (R3b), swaps (R3c) and one smoothing pass (R3d). One entry
    // only.
    const auto env_on = [](const char* name) {
        const char* e = std::getenv(name);
        return e != nullptr && std::string(e) == "1";
    };
    const bool remesh = env_on("WMTK_GROW_REMESH");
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
    struct HoldReset
    {
        bool& on;
        ~HoldReset() { on = false; }
    } hold_reset{m_t_ops_grow_hold_tracked};
    m_t_ops_grow_hold_tracked = true;
    HoldReset front_reset{m_t_ops_grow_front_tracked}; // WMTK_GROW_FRONT_TRACK, set in R3 only
    // WMTK_GROW_SPACING ran with the earlier round orders only (removed 12-16 night); the round
    // order below has no port of it.
    if (spacing && remesh)
        log_and_throw_error("WMTK_GROW_SPACING runs only without WMTK_GROW_REMESH");
    if (remesh && nb != 1)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: WMTK_GROW_REMESH takes one entry only");
    if (spacing && !remesh)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_SPACING needs WMTK_GROW_REMESH (its exit check)");
    if (remesh && !envelope_for(-1))
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: WMTK_GROW_REMESH needs the input's envelope");
    // s of an edge: the mean of its ends' sizing scalars, as the engine's gates read it.
    const auto sizing = [&](const size_t a, const size_t b) {
        return 0.5 *
               (m_vertex_attribute[a].m_sizing_scalar + m_vertex_attribute[b].m_sizing_scalar);
    };
    const double fdelta = deltas[0], ftol = tols[0]; // the one entry's
    const auto on_level_set = [&](const size_t v) { return std::abs(dist(v) - fdelta) <= ftol; };
    // Whether triangle pqr lies in the trace's tolerance band, delta - tol <= f <= delta + tol on
    // all of it: its least f by min_triangle_distance() on the input's envelope (the settle
    // test's), its greatest by the band integral's max_distance(). 2D's min_distance() and
    // max_distance() over an edge, one dimension up.
    const auto tri_lo = [&](const Vector3d& p, const Vector3d& q, const Vector3d& r) {
        return min_triangle_distance(*envelope_for(-1), m_input_complex_pad, p, q, r);
    };
    const auto tri_hi = [&](const Vector3d& p, const Vector3d& q, const Vector3d& r) {
        return bx->max_distance({{p, q, r}});
    };
    const auto in_band = [&](const Vector3d& p, const Vector3d& q, const Vector3d& r) {
        return tri_lo(p, q, r) >= fdelta - ftol && tri_hi(p, q, r) <= fdelta + ftol;
    };
    // Exact tests, at the exact positions: whether x lies in the plane of face f (orient3d 0:
    // is_inverted() both ways round, a flat tet being inverted), and whether c, a, b lie on one
    // line (the cross product of the exact differences 0). 2D's collinear test (is_inverted() of
    // a triangle both ways round) for the faces and the edges of 3D.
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
    // Membership in O by the labels alone (R3 changes simplices; the band maps are written again
    // as it goes, below): a vertex of O whose star holds a simplex off O, as on_front().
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
    // Whether vertex w (b, or a vertex of Lk(a, b)) has a simplex off O in its star after the
    // collapse a -> b, read from the labels before it: the simplices at w (and, for w = b, at a)
    // that do not hold both a and b, with a renamed b; two that meet in one simplex (a face or an
    // edge) are merged, in O if either was (closed_label(), as the collapse's hooks write it). As
    // 2D's b_front_after and front_after_c(), with tets and merged faces.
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
        size_t c_take = 0; // WMTK_GROW_SPACING: a would be a take vertex removed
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
        // R3d, the smoothing pass, as 2D's: vertices moved, of them on the front, on a tracked
        // curve or surface, tracked points; frozen (the domain wall, tracked points, front
        // vertices on a curve or a surface, front vertices off the level set by more than tol);
        // refused by the side rule and by (C); slide positions refused by the front faces' band
        // (change G'), the sliding vertices it left in place, the sliding vertices with a front
        // face outside the band where the pass starts and those of them it left in place; the
        // engine's counts; front vertices off the level set by more than tol before and after.
        size_t d_moved = 0, d_moved_front = 0, d_moved_feature = 0, d_moved_point = 0, d_wall = 0,
               d_point = 0, d_front_feature = 0, d_front_off = 0, d_side = 0, d_C = 0, d_band = 0,
               d_band_v = 0, d_band_pre = 0, d_band_v_pre = 0, d_accepted = 0, d_pre_inverted = 0,
               d_envelope = 0, d_inverted = 0, d_quality = 0, d_off_before = 0, d_off_after = 0;
        double t_smooth = 0;
        // The vertices R3d's rounding sweep rounded, and the un-rounded left after it; anchored
        // tracked points R3d gave a move.
        size_t d_rounded = 0, ur_left = 0, d_ball = 0;
    };
    // (C) kept by every R3 operation, as 2D's: a front vertex whose star a split, a collapse, a
    // swap or a move changes may break (C) with size >= l_k after it only if it did before (a
    // vertex the operation makes did not). Read by the take's own test (TAKE_CHECK) on the mesh
    // as the operation left it, in the engine's after-check (m_t_ops_grow_check, from
    // invariants()), which rolls a refusal back. brk_c holds each vertex's state as R3 has left
    // it so far; an operation changes the closed stars of the vertices of the tets it made alone
    // (the labels included, which 3D's operation hooks carry and close before invariants() runs:
    // collapse_after_vertex(), swap_after_cells(), split_after_cells(); 2D writes them in the
    // check, r3_fixup), so only those are read again; the end of R3 checks every vertex against
    // it. The band maps after the operation are written on those tets, as 2D's.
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
    bool swap_hook_refused = false, flip_pending = false;
    size_t n_flips = 0;
    // WMTK_GROW_STEP5_LOG, per R3: the collapses made (R3b, the quality step) that the engine's
    // rules would refuse with each vertex of a front face on the tracked surface: a vertex onto
    // one off it and outside m_envelope (CollapseReject::surface_leaves_envelope, which runs before
    // the loop's rules); and, were those vertices flagged m_is_on_offset (the route step 5 does
    // not take), app_both_surfaces, app_front_unlimited, app_leaves_offset. s5_try: the try the
    // vertex hook let through, added at its accept. MEASURED (the 8 cases, every R3): the first 0,
    // so a collapse that surface_leaves_envelope refuses with the front tracked is one the loop's
    // rules refuse too; app_front_unlimited and app_leaves_offset 0; app_both_surfaces up to 707
    // (r2_sphere_convex_c round 1), collapses the m_is_on_offset route would have lost.
    struct Step5Would
    {
        size_t e1 = 0, both = 0, unlimited = 0, leaves = 0;
    } s5_would, s5_try;
    // WMTK_GROW_ENV_PROBE and WMTK_GROW_WATCH (log only, see the switches). probe_phase: 1 R3a, 2
    // R3b, 3 the quality step, 4 R3c, 5 R3d, 0 outside R3. The collapse the vertex hook let through
    // (its survivor, where its removed vertex was); the vertex R3d moves and where it was. The
    // refusals by [asker][kind][within l_k of F][in the band after].
    int probe_phase = 0;
    size_t probe_a = 0, probe_b = 0, probe_v = size_t(-1);
    Vector3d probe_pa = Vector3d::Zero(), probe_x0 = Vector3d::Zero();
    std::array<size_t, 5 * 3 * 2 * 2> probe_n{};
    std::array<size_t, 5 * 3 * 2> probe_g{}; // of them, those the band rule G' accepts
    size_t probe_unmatched = 0, probe_lines = 0, watch_lines = 0;
    double watch_last = -1.;
    std::function<void(const std::vector<Tuple>&, bool)> watch_op;
    std::vector<char> brk_c;
    size_t* r3_c_refused = nullptr; // the refusal count of the running operation's kind
    std::vector<T4> r3_removed, r3_made; // the running operation's tets, sorted vertices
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
    // SCRATCH 12-16 night (WMTK_GROW_R3_NO_CLAIM=qclaim): an R3 operation is refused if a vertex
    // of its new tets newly would claim or cut (TAKE_PROBE_NB at a front vertex within the level
    // set), as (C) is kept: remeshing hands growth no new work, so a round whose growth made none
    // is followed by a quiet one. The quality step's operations are exempt from the claim and are
    // refused only for a new metric cut (below). Why: MEASURED (q3rp, n34), front vertices that
    // would claim, two_segments round 1: R3 start 0, after R3b 27, the quality step 56, R3c 1757;
    // one_edge 0, 0, 0, 39: R3c's swaps make tets of I with every vertex within the level set,
    // and the next round claims them. Why the quality step is exempt from the claim: MEASURED
    // (offline on r2_sphere_convex_c's end mesh), the 4-4 swap of a tet's longest edge takes it
    // 251.7 -> 45.2, (C) holding, and leaves two tets of I with all four vertices in O within the
    // level set. The other forms (every operation refused for a claim; R3b, R3c and R3d alone;
    // all but the quality step's splits; all but the quality step; every operation for a cut
    // alone) are dropped: qclaim superseded each (n52 below; the cut-only form, two_segments 18
    // rounds).
    const bool r3_no_claim = [] {
        const char* e = std::getenv("WMTK_GROW_R3_NO_CLAIM");
        return e != nullptr && std::string(e) == "qclaim";
    }();
    std::vector<char> clm_c;
    std::vector<char> pst_c; // S4p: v is a front vertex past the level set
    bool in_qstep = false; // the quality step is running (its operations refused for a cut only)
    std::array<size_t, 4> ncl_ref{}; // refusals by fd_phase: splits, R3b, R3c, R3d (over the run)
    // SCRATCH 12-16 night, exact: breaks_c(v), and whether v would claim (TAKE_PROBE_NB) for a
    // vertex whose breaks_c(v) was just read false on this mesh, with on_front(v) read once and
    // given (fr). MEASURED (macOS sample, n37 wall, round 1 R3b): on_front() 14% of the pass, about
    // half of it read a second time for the claim.
    const auto breaks_c_fr = [&](const size_t v, const bool fr) {
        TakeStats none;
        std::vector<size_t> none_vs;
        return fr && take(v, none, TAKE_CHECK, none_vs);
    };
    const auto claims_nb_fr = [&](const size_t v, const bool fr) {
        TakeStats none;
        std::vector<size_t> none_vs;
        return fr && within_k(band_v(v), v) && take(v, none, TAKE_PROBE_NB, none_vs);
    };
    const auto cuts_nb_fr = [&](const size_t v, const bool fr) {
        TakeStats none;
        std::vector<size_t> none_vs;
        return fr && within_k(band_v(v), v) && take(v, none, TAKE_PROBE_CUT, none_vs);
    };
    const auto r3_begin = [&]() {
        assign_bands();
        brk_c.assign(vert_capacity(), 0);
        std::vector<char> fr0(vert_capacity(), 0);
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            fr0[v] = on_front(v) ? 1 : 0;
            brk_c[v] = breaks_c_fr(v, fr0[v]) ? 1 : 0;
        }
        if (r3_no_claim) {
            clm_c.assign(vert_capacity(), 0);
            for (const Tuple& t : get_vertices()) {
                const size_t v = t.vid(*this);
                clm_c[v] = !brk_c[v] && claims_nb_fr(v, fr0[v]) ? 1 : 0;
            }
        }
        if (release_probe) {
            pst_c.assign(vert_capacity(), 0);
            for (const Tuple& t : get_vertices()) {
                const size_t v = t.vid(*this);
                pst_c[v] = fr0[v] && !within_k(band_v(v), v) ? 1 : 0;
            }
        }
        m_t_ops_grow_check = [&](const std::vector<Tuple>& tets) {
            r3_made.clear();
            for (const Tuple& t : tets) r3_made.push_back(sorted_tet(t.tid(*this)));
            memo_forget(r3_removed);
            memo_forget(r3_made);
            std::set<size_t> vs;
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
                    vs.insert(v);
                }
            }
            std::vector<std::pair<size_t, char>> now;
            std::vector<char> now_fr;
            for (const size_t v : vs) {
                const bool fr = on_front(v);
                const char b = breaks_c_fr(v, fr) ? 1 : 0;
                if (b && (v >= brk_c.size() || !brk_c[v])) {
                    ++*r3_c_refused;
                    memo_forget(r3_removed);
                    memo_forget(r3_made);
                    return false;
                }
                now.push_back({v, b});
                now_fr.push_back(fr ? 1 : 0);
            }
            std::vector<std::pair<size_t, char>> now_c;
            // The quality step's operations may leave claims, never a metric cut. Why: a claim
            // only labels existing simplices and O only grows, so claims handed to growth cannot
            // repeat without end; a cut makes a vertex. MEASURED (n52, the quality step exempt
            // from every refusal, r10_sphere_convex_c and _d, rounds 5-30): each round one take
            // cuts once and claims the tets the last quality swap left, the cut makes the same
            // tet (AMIPS 107.8 each round), the swap removes it, and so on.
            if (r3_no_claim) {
                for (size_t i = 0; i < now.size(); ++i) {
                    const auto& [v, b] = now[i];
                    const char c = !b && claims_nb_fr(v, now_fr[i] != 0) ? 1 : 0;
                    const char refuse_c =
                        in_qstep ? (c && cuts_nb_fr(v, now_fr[i] != 0) ? 1 : 0) : c;
                    if (refuse_c && (v >= clm_c.size() || !clm_c[v])) {
                        ++ncl_ref[size_t(fd_phase)];
                        memo_forget(r3_removed);
                        memo_forget(r3_made);
                        return false;
                    }
                    now_c.push_back({v, c});
                }
            }
            // S4p: no operation newly makes a front vertex past the level set (every operation,
            // the quality step's too).
            std::vector<std::pair<size_t, char>> now_p;
            if (release_probe) {
                for (size_t i = 0; i < now.size(); ++i) {
                    const size_t v = now[i].first;
                    const char pv = now_fr[i] && !within_k(band_v(v), v) ? 1 : 0;
                    if (pv && (v >= pst_c.size() || !pst_c[v])) {
                        ++rel_refused;
                        memo_forget(r3_removed);
                        memo_forget(r3_made);
                        return false;
                    }
                    now_p.push_back({v, pv});
                }
            }
            for (const auto& [v, pv] : now_p) {
                if (v >= pst_c.size()) pst_c.resize(v + 1, 0);
                pst_c[v] = pv;
            }
            for (const auto& [v, b] : now) {
                if (v >= brk_c.size()) brk_c.resize(v + 1, 0);
                brk_c[v] = b;
            }
            for (const auto& [v, c] : now_c) {
                if (v >= clm_c.size()) clm_c.resize(v + 1, 0);
                clm_c[v] = c;
            }
            // The collapse is accepted (no check runs after this one), so the kept answers it
            // changes go.
            const bool accepted_collapse = hook_pending; // log only (WMTK_GROW_WATCH)
            if (hook_pending) {
                hook_pending = false;
                kept_drop(*hook_kept, r3_removed, hook_a, hook_b);
                sep_retire(hook_a); // log only
                ++sp_since[1];
                s5_would.e1 += s5_try.e1;
                s5_would.both += s5_try.both;
                s5_would.unlimited += s5_try.unlimited;
                s5_would.leaves += s5_try.leaves;
            }
            if (flip_pending) {
                flip_pending = false;
                ++n_flips;
            }
            if (watch_op) watch_op(tets, accepted_collapse);
            return true;
        };
    };
    // The end of R3: the hook off; the band maps from the labels; brk_c against a fresh reading at
    // every vertex. As 2D's.
    const auto r3_end = [&](RemeshStats& rs) {
        m_t_ops_grow_check = nullptr;
        assign_bands();
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            rs.c_stale += (breaks_c(v) ? 1 : 0) != (v < brk_c.size() ? brk_c[v] : 0);
        }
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
    const auto r3a_split = [&](RemeshStats& rs) {
        m_edge_split_mode = EdgeSplitMode::Optimization;
        r3_c_refused = &rs.a_C;
        r3_removed.clear();
        const size_t before = get_vertices().size();
        // WMTK_GROW_SPACING: every split here passes m_grow_spacing's test (see its declaration).
        m_grow_spacing.on = spacing;
        const size_t sp_refused0 = m_grow_spacing.refused, sep_m0 = vert_capacity();
        const long waits0 = m_split_order_waits.load();
        split_all_edges();
        logger().info(
            "\t[grow] R3a: {} splits refused by the longest-edge order",
            m_split_order_waits.load() - waits0);
        for (size_t v = sep_m0; v < vert_capacity(); ++v) {
            if (tuple_from_vertex(v).is_valid(*this)) sep_note(v, 4);
        }
        m_grow_spacing.on = false;
        sp.a_refused += m_grow_spacing.refused - sp_refused0;
        return get_vertices().size() - before;
    };
    // The loop's rules for a collapse a -> b on O and the level set (2a, 3, 2 below), which the
    // collapse hooks ask inside the engine's collapse. Each returns false and counts the rule that
    // refused.
    const auto o_rules_front = [&](const size_t a, const size_t b, RemeshStats& rs) {
        // 2a. O's faces at a, held (from 2, below): each either keeps its plane with a renamed b,
        // or is a face of O's boundary whose new face lies in the band. A vertex on no face of O's
        // substructure (off O, on no edge of O, or of order 0 in it) has no such face, so the test
        // runs on every a as 2 ran it on a of order 1 or more.
        if (inO_v(a)) {
            for (const F3& f : faces_at(a)) {
                if (std::find(f.begin(), f.end(), b) != f.end() || !o_face(f)) continue;
                if (coplanar(f, b)) continue;
                // A face of O's two-dimensional part (in no tet of O) keeps its plane, with the
                // front tracked too (PROVISIONAL, step 5 question Q4: such faces kept to their
                // plane, or tracked with the front in its envelope). MEASURED (WMTK_GROW_STEP5_LOG,
                // the 8 cases, every R3 start): such faces 174 in r10_sphere_convex_a_in, 108 to
                // 112 in r10_sphere_convex_d_in, none in the other six; O's one-dimensional part
                // has no edge in any.
                if (o_tets_at(f) != 1) {
                    ++rs.c_o_bend;
                    return false;
                }
                std::array<Vector3d, 3> g;
                for (size_t j = 0; j < 3; ++j) g[j] = P(f[j] == a ? b : f[j]);
                // SCRATCH 12-16 night (WMTK_GROW_COLLAPSE_CONTACT=1): a face of O's boundary
                // with a vertex off the level set (where O stops before the forbidden set) needs
                // its new face only inside f <= delta + tol, R3d's side rule for a vertex of O;
                // no such face lies in the band, so the band froze every collapse there.
                const bool contact_f =
                    collapse_contact &&
                    (!on_level_set(f[0]) || !on_level_set(f[1]) || !on_level_set(f[2]));
                if (contact_f ? tri_hi(g[0], g[1], g[2]) > fdelta + ftol
                              : !in_band(g[0], g[1], g[2])) {
                    ++rs.c_band;
                    return false;
                }
                if (contact_f) ++collapse_contact_n;
            }
        }
        // 3. The level set, the old loop's two rules read on O's labels, as 2D's: a collapse that
        // puts b on the front needs b on the level set; with b off it, no front vertex nearer the
        // level set than b (on it, or less far off it) leaves the front for b (Rule V): a, or a
        // vertex c of Lk(a, b) whose star loses its last simplex off O.
        std::set<size_t> opp; // the vertices of Lk(a, b)
        for (const size_t t : tids_at_edge(a, b)) {
            for (const size_t u : oriented_tet_vids(t)) {
                if (u != a && u != b) opp.insert(u);
            }
        }
        const bool b_front_after = (inO_v(a) || inO_v(b)) && off_o_after(a, b, b);
        if (b_front_after && !front_lbl(b) && !on_level_set(b)) {
            ++rs.c_join;
            return false;
        }
        if (!on_level_set(b)) {
            const double gap_b = std::abs(dist(b) - fdelta);
            const auto nearer = [&](const size_t v) {
                return on_level_set(v) || std::abs(dist(v) - fdelta) < gap_b;
            };
            bool sinks = front_lbl(a) && nearer(a);
            for (const size_t c : opp) {
                sinks = sinks || (front_lbl(c) && nearer(c) && !(inO_v(c) && off_o_after(a, b, c)));
            }
            if (sinks) {
                ++rs.c_rule_v;
                return false;
            }
        }
        return true;
    };
    const auto o_rules_sub = [&](const size_t a, const size_t b, RemeshStats& rs, Kept2& kept) {
        // 2. O, as 2D's: a vertex of O on no edge of O has nothing to collapse along; a vertex of
        // O's substructure collapses only along it (on a surface of it along an edge of its faces,
        // on a curve of it along that curve), and not at a point of it (order 3: 2D's "other than
        // two of their edges"); the link condition with O's substructure. Held (2D: removed only
        // where they are exactly collinear, or, on O's boundary, if the new front edge stays in
        // the tolerance band): a curve of it only where its two edges at a are exactly collinear;
        // each face of it at a either keeps its plane with a renamed b (exactly), or is a face of
        // O's boundary (in one tet of O) whose new face (b, x, y) lies in the band delta +- tol on
        // all of it. With the features' rules these keep O, and I, complexes of the same topology.
        if (inO_v(a)) {
            bool on_edge = false;
            for (const size_t y : link(a)) on_edge = on_edge || inO_e(a, y);
            if (!on_edge) {
                ++rs.c_o_alone;
                return false;
            }
            sub_install(o_sub, kept.o); // o_order_v() reads the engine's order from O's faces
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
    const auto o_rules_link = [&](const size_t a, const size_t b, RemeshStats& rs, Kept2& kept) {
        if (inO_v(a) && !link_ok_with(a, b, o_sub, kept.o)) {
            ++rs.c_o_link;
            return false;
        }
        return true;
    };
    // The rules above run inside the engine's collapse, through its application hooks
    // (m_t_ops_grow_collapse_vertex: first in collapse_before_vertex(), after the test for a new
    // tet flat, get_quality() >= MAX_ENERGY, which the engine's AMIPS rule admits where a is
    // un-rounded or its star holds one; m_t_ops_grow_collapse_last: O's link condition, last in
    // collapse_edge_before()), counting into hook_rs (declared with the (C) check). The vertex
    // hook also records the try (r3_removed, a, b) for the (C) check, whose accept path drops the
    // kept answers the collapse changes. The hooks keep state (brk_c, the memo, the kept answers)
    // and the engine screens with dry runs only in its parallel passes: the loop runs at
    // num_threads 0 only (thrown where it starts). Each rule only reads the mesh, so where it runs
    // decides only which guard counts a refusal. MEASURED (u7 against u6, the same rules ahead of
    // the engine's call, the 8 cases): out.msh md5 identical in all 8, rounds and worst AMIPS the
    // same, wall within 5%.
    // Step 5's front face: a face of O in two tets, one in O (the domain wall left out); and a
    // vertex of one.
    const auto front_face = [&](const F3& f) {
        const std::vector<size_t> ts = tids_at_face(f);
        return ts.size() == 2 && inO_f(f) && inO_t(ts[0]) != inO_t(ts[1]);
    };
    const auto on_front_face = [&](const size_t v) {
        if (!on_front(v)) return false;
        for (const F3& f : faces_at(v)) {
            if (front_face(f)) return true;
        }
        return false;
    };
    struct HookReset
    {
        TopoOffsetTetMesh& m;
        ~HookReset()
        {
            m.m_t_ops_grow_collapse_vertex = nullptr;
            m.m_t_ops_grow_collapse_last = nullptr;
            m.m_t_ops_grow_swap_hook = nullptr;
        }
    } hook_reset{*this};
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
        hook_refused = !(o_rules_front(a, b, *hook_rs) && o_rules_sub(a, b, *hook_rs, *hook_kept));
        // The try, for the (C) check (r3_removed: the engine's hook forgets their entries,
        // memo_forget()) and its accept path (the kept answers).
        if (!hook_refused) {
            r3_removed.clear();
            for (const size_t t : tids_at(a)) r3_removed.push_back(tkey(oriented_tet_vids(t)));
            r3_made.clear();
            hook_a = a;
            hook_b = b;
            hook_pending = true;
            probe_a = a;
            probe_b = b;
            probe_pa = P(a);
        }
        s5_try = {};
        if (step5_log && !hook_refused && !m_t_ops_grow_front_tracked) {
            const auto& VA = m_vertex_attribute;
            const auto& VE = m_vertex_extra;
            const bool fa = on_front_face(a), fb = on_front_face(b);
            s5_try.e1 = !VA[a].m_is_on_surface && fa && !VA[b].m_is_on_surface && !fb &&
                        (!m_envelope || m_envelope->is_outside(P(b)));
            s5_try.both = (VE[a].m_is_on_input || VE[b].m_is_on_input) && (fa || fb);
            s5_try.unlimited = !m_collapse_limit_length && fa;
            s5_try.leaves = fa && !fb;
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
        // WMTK_GROW_SPACING (EXPERIMENTAL 12-15, 2D's R-del): a take vertex is never removed (b
        // -> a may still pass).
        if (spacing && sp_is_take(a)) {
            ++rs.c_take;
            return false;
        }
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
        m_params.limit_collapse_length = collapse_limit_len;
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
    // the bookkeeping alone), TetWild's rules (m_op_rules), limit_collapse_length as
    // WMTK_GROW_COLLAPSE_LIMIT_LEN, the engine's after-check on the tracked faces; the loop's own
    // rules run as the collapse hooks (above).
    //
    // The AMIPS rule is TetWild's (TetOptimizerMesh::collapse_quality_allowed()): each new tet no
    // worse than the worst tet at a before, on the stored quality, refreshed where R3b and the
    // quality step start (the operations keep it after that), and no test where a is un-rounded.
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
        m_params.limit_collapse_length = collapse_limit_len;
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
    // WMTK_GROW_SPACING, the quality step (EXPERIMENTAL 12-15, 2D's, which says why), once per
    // round after R3b: each tet with AMIPS above stop_energy (AMIPS itself, the cube root of
    // get_quality(), 3 on a regular tet; stop_energy's default is 100, the spec's, as in 2D, where
    // AMIPS is 2 on an equilateral triangle), worst first, if it still exists, gets its longest
    // edge (the first of the longest in edges_of_tet()'s order) split at the midpoint through R3a's
    // split path (EdgeSplitMode::Midpoint, the split hooks, the (C) after-check) and
    // m_grow_spacing's test. When every split is refused nothing is counted and the loop can
    // stop. No quality bound follows.
    const auto r3q_quality = [&]() {
        const auto bad_tets = [&]() {
            std::vector<std::pair<double, T4>> bad;
            for (const size_t tid : all_tids()) {
                const double q = std::cbrt(get_quality(oriented_tet_vids(tid)));
                if (q > m_params.stop_energy) bad.push_back({q, sorted_tet(tid)});
            }
            return bad;
        };
        auto bad = bad_tets();
        sp.q_bad_before += bad.size();
        std::sort(bad.begin(), bad.end(), [](const auto& x, const auto& y) {
            return x.first != y.first ? x.first > y.first : x.second < y.second;
        });
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        r3_c_refused = &sp.q_C;
        r3_removed.clear();
        m_grow_spacing.on = spacing; // WMTK_GROW_QUALITY_EXIT without spacing: splits unrefused
        // SCRATCH 12-16 night, log only: the bad tets by shape (sliver: shortest edge >= longest
        // / 4), and the splits whose new tets (the tets at the new vertex) still hold a bad one.
        size_t ql_sliver = 0, ql_split_bad_child = 0, ql_split_tries = 0, ql_q0 = sp.q_split;
        std::map<std::string, size_t>
            ql_where; // key: tet in O/I, sliver s/not n, vertices in O, forbidden vertices
        for (const auto& [q, t4] : bad) {
            double lo = 1e300, hi = 0;
            for (const E2& x : edges_of_tet(t4)) {
                const double d = (P(x[0]) - P(x[1])).norm();
                lo = std::min(lo, d);
                hi = std::max(hi, d);
            }
            ql_sliver += lo >= 0.25 * hi ? 1 : 0;
            int nO = 0, nF = 0;
            for (const size_t v : t4) {
                nO += inO_v(v) ? 1 : 0;
                nF += allowed_vertex_k(0, v) ? 0 : 1;
            }
            const auto at = alive_tet(t4);
            const int tO = at.has_value() && inO_t(*at) ? 1 : 0;
            ++ql_where
                [fmt::format("{}{}v{}f{}", tO ? "O" : "I", lo >= 0.25 * hi ? "s" : "n", nO, nF)];
        }
        for (const auto& [q, t4] : bad) {
            if (!alive_tet(t4).has_value()) continue;
            ++ql_split_tries;
            E2 e = edges_of_tet(t4)[0];
            for (const E2& x : edges_of_tet(t4)) {
                if ((P(x[0]) - P(x[1])).squaredNorm() > (P(e[0]) - P(e[1])).squaredNorm()) e = x;
            }
            const Tuple t = tuple_from_edge({{e[0], e[1]}});
            reserve_free_slots(cell_slot_bound(t), 1);
            const size_t m0 = vert_capacity(), refused0 = m_grow_spacing.refused, c0 = sp.q_C;
            std::vector<Tuple> made;
            if (split_edge(t, made)) {
                ++sp.q_split;
                bool child_bad = false;
                for (size_t v = m0; v < vert_capacity(); ++v) {
                    if (tuple_from_vertex(v).is_valid(*this)) sep_note(v, 5);
                    if (!tuple_from_vertex(v).is_valid(*this)) continue;
                    keep_order(v);
                    for (const size_t h : tids_at(v)) {
                        child_bad = child_bad || std::cbrt(get_quality(oriented_tet_vids(h))) >
                                                     m_params.stop_energy;
                    }
                }
                ql_split_bad_child += child_bad ? 1 : 0;
            } else if (m_grow_spacing.refused > refused0) {
                ++sp.q_refused;
            } else if (sp.q_C == c0) {
                ++sp.q_engine;
            }
        }
        m_grow_spacing.on = false;
        const size_t ql_after = bad_tets().size();
        sp.q_bad_after += ql_after;
        logger().info(
            "\t[grow] SCRATCH quality step: tets with AMIPS > {} before {} (slivers, shortest edge "
            ">= longest / 4: {}), splits tried {}, made {}, of the splits made in this step "
            "with a new tet still above: {}; after {}; by class (O/I tet, s sliver / n not, v "
            "vertices in O, f forbidden vertices): {}",
            m_params.stop_energy,
            bad.size(),
            ql_sliver,
            ql_split_tries,
            sp.q_split - ql_q0,
            ql_split_bad_child,
            ql_after,
            [&] {
                std::string r;
                for (const auto& [k, n] : ql_where) r += fmt::format("{} {}, ", k, n);
                return r;
            }());
        sp_q_last = sp.q_split;
    };
    // The swap hook's order-0 rule reads the engine's stored state: an interior edge may be
    // removed if of stored order 0 (no tracked face, no feature tag) and off the box
    // (is_edge_on_bbox()).
    const auto edge_free = [&](const size_t a, const size_t b) {
        return substructure_order_of_edge({{a, b}}) == 0 &&
               !is_edge_on_bbox(tuple_from_edge({{a, b}}));
    };
    // R3c's and the quality step's rule for O (nothing the swap removes in O's substructure: the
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
    // WMTK_GROW_QUALITY_OPS (see the switch): the quality step by collapses, swaps and splits.
    const auto r3q_ops = [&]() {
        std::vector<std::pair<double, T4>> bad;
        for (const size_t tid : all_tids()) {
            const double q = std::cbrt(get_quality(oriented_tet_vids(tid)));
            if (q > m_params.stop_energy) bad.push_back({q, sorted_tet(tid)});
        }
        std::sort(bad.begin(), bad.end(), [](const auto& x, const auto& y) {
            return x.first != y.first ? x.first > y.first : x.second < y.second;
        });
        RemeshStats qrs;
        size_t n_col = 0, n_swap = 0, n_split = 0, n_none = 0, n_exempt = 0, n_split_C = 0,
               n_split_claim = 0, n_split_other = 0;
        const size_t flips0 = n_flips;
        std::map<std::string, size_t> where_none;
        const auto valid_v = [&](const size_t v) { return tuple_from_vertex(v).is_valid(*this); };
        for (const auto& [q, t4] : bad) {
            if (!alive_tet(t4).has_value()) continue;
            std::vector<std::pair<double, E2>> es;
            for (const E2& e : edges_of_tet(t4))
                es.push_back({(P(e[0]) - P(e[1])).squaredNorm(), e});
            std::sort(es.begin(), es.end());
            // SCRATCH 12-16 night (WMTK_GROW_R3_NO_CLAIM=qclaim): each tet gets the operations
            // under the claim test first; only if none removes it, the same again with claims
            // allowed. MEASURED (n51, r10_sphere_convex_c and _d, rounds 5-24): with the exemption
            // tried first, every round's growth claims the tets the last round's quality swap
            // left, R3's length splits and collapses (about 80 each) make one new tet above
            // stop_energy, and the loop never has a quiet round.
            int kind = 0;
            const auto attempt = [&]() -> bool {
                bool done = false;
                fd_phase = 1;
                for (const auto& [l2, e] : es) {
                    for (int dir = 0; dir < 2 && !done; ++dir) {
                        const size_t a = e[size_t(dir)], b = e[size_t(1 - dir)];
                        if (!valid_v(a) || !valid_v(b) || get_incident_tids_for_edge(a, b).empty())
                            break;
                        Kept2 kept;
                        done = try_collapse(a, b, qrs, kept);
                    }
                    if (done) break;
                }
                fd_phase = 0;
                if (done) {
                    kind = 1;
                    return true;
                }
                fd_phase = 2;
                for (auto it = es.rbegin(); it != es.rend() && !done; ++it) {
                    const size_t a = it->second[0], b = it->second[1];
                    if (!valid_v(a) || !valid_v(b)) continue;
                    const std::vector<size_t> ring = tids_at_edge(a, b);
                    if (ring.size() < 3 || ring.size() > 5) continue;
                    done = try_swap(ring, tuple_from_edge({{a, b}}), int(ring.size()), qrs);
                }
                if (!done && alive_tet(t4).has_value()) {
                    for (const F3& f : faces_of(t4)) {
                        if (!try_tuple_from_face(f).has_value()) continue;
                        const std::vector<size_t> ring = tids_at_face(f);
                        if (ring.size() != 2) continue;
                        done = try_swap(ring, std::get<0>(tuple_from_face(f)), 2, qrs);
                        if (done) break;
                    }
                }
                fd_phase = 0;
                if (done) kind = 2;
                return done;
            };
            in_qstep = false;
            bool done = attempt();
            // The split of the longest edge, as the split quality step chooses it. SCRATCH log:
            // its refusals by (C), by the claim test, other.
            const auto try_split = [&]() -> bool {
                const E2 e = es.back().second;
                if (!valid_v(e[0]) || !valid_v(e[1]) ||
                    get_incident_tids_for_edge(e[0], e[1]).empty())
                    return false;
                m_edge_split_mode = EdgeSplitMode::Midpoint;
                r3_c_refused = &sp.q_C;
                r3_removed.clear();
                m_grow_spacing.on = spacing;
                const Tuple t = tuple_from_edge({{e[0], e[1]}});
                reserve_free_slots(cell_slot_bound(t), 1);
                const size_t m0 = vert_capacity(), c0 = sp.q_C, n0 = ncl_ref[0];
                std::vector<Tuple> made;
                const bool ok = split_edge(t, made);
                m_grow_spacing.on = false;
                if (ok) {
                    ++sp.q_split;
                    ++n_split;
                    for (size_t v = m0; v < vert_capacity(); ++v) {
                        if (tuple_from_vertex(v).is_valid(*this)) {
                            sep_note(v, 5);
                            keep_order(v);
                        }
                    }
                    kind = 3;
                } else if (sp.q_C > c0) {
                    ++n_split_C;
                } else if (ncl_ref[0] > n0) {
                    ++n_split_claim;
                } else {
                    ++n_split_other;
                }
                return ok;
            };
            if (!done && alive_tet(t4).has_value()) done = try_split();
            if (!done && r3_no_claim && alive_tet(t4).has_value()) {
                in_qstep = true;
                done = attempt();
                if (!done && alive_tet(t4).has_value()) done = try_split();
                in_qstep = false;
                n_exempt += done ? 1 : 0;
            }
            if (done) {
                if (kind != 3) ++(kind == 1 ? n_col : n_swap);
                continue;
            }
            ++n_none;
            int nO = 0, nF = 0;
            double lo = 1e300, hi = 0;
            for (const size_t v : t4) {
                nO += inO_v(v) ? 1 : 0;
                nF += allowed_vertex_k(0, v) ? 0 : 1;
            }
            for (const auto& [l2, e] : es) {
                lo = std::min(lo, l2);
                hi = std::max(hi, l2);
            }
            const auto at = alive_tet(t4);
            const bool tO = at.has_value() && inO_t(*at);
            const std::string key =
                fmt::format("{}{}v{}f{}", tO ? "O" : "I", lo >= hi / 16. ? "s" : "n", nO, nF);
            if (++where_none[key] <= 3) {
                // SCRATCH log only: the tet's geometry, each vertex's height over the plane of the
                // other three, in l_k.
                const T4 o = oriented_tet_vids(*at);
                const Vector3d u = P(o[1]) - P(o[0]), w = P(o[2]) - P(o[0]), z = P(o[3]) - P(o[0]);
                const double v6 = std::abs(u.dot(w.cross(z)));
                std::string vs;
                for (int i = 0; i < 4; ++i) {
                    std::array<size_t, 3> f{};
                    int j = 0;
                    for (int k2 = 0; k2 < 4; ++k2)
                        if (k2 != i) f[size_t(j++)] = o[size_t(k2)];
                    const double a2 = (P(f[1]) - P(f[0])).cross(P(f[2]) - P(f[0])).norm();
                    const size_t v = o[size_t(i)];
                    vs += fmt::format(
                        " [v{} {}{}{} f/delta {:.4f} height {:.4g}]",
                        v,
                        inO_v(v) ? "O" : "-",
                        on_front(v) ? "front" : "",
                        allowed_vertex_k(0, v) ? "" : "F",
                        dist(v) / fdelta,
                        a2 > 0 ? v6 / a2 / l_term : -1.);
                }
                logger().info(
                    "\t[grow] SCRATCH quality step, a tet neither removed, {}: AMIPS {:.4g}, edges "
                    "{:.4g} to {:.4g} l_k;{}",
                    key,
                    q,
                    std::sqrt(lo) / l_term,
                    std::sqrt(hi) / l_term,
                    vs);
            }
        }
        size_t after = 0;
        for (const size_t tid : all_tids())
            after += std::cbrt(get_quality(oriented_tet_vids(tid))) > m_params.stop_energy;
        logger().info(
            "\t[grow] SCRATCH quality step (WMTK_GROW_QUALITY_OPS): tets with AMIPS > {} before "
            "{}, "
            "removed by a collapse {}, by a swap {} (of them with the claim test off {}), split "
            "{} (refused: (C) {}, claim test {}, other {}), neither "
            "{}; after {}; the tets neither removed, "
            "by class (O/I tet, s sliver / n not, v vertices in O, f forbidden vertices): {}; "
            "refusals, collapses: O-alone {} off-O {} O-branch {} O-bend {} band {} O-link {} "
            "join {} rule-V {} flat {} engine {} (C) {}; swaps: tracked {} O {} (C) {} engine {}, "
            "surface flips {}",
            m_params.stop_energy,
            bad.size(),
            n_col,
            n_swap,
            n_exempt,
            n_split,
            n_split_C,
            n_split_claim,
            n_split_other,
            n_none,
            after,
            [&] {
                std::string r;
                for (const auto& [k, n] : where_none) r += fmt::format("{} {}, ", k, n);
                return r;
            }(),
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
    //  - the domain wall frozen, and a tracked point with no anchor or on the front (below); a
    //    vertex of a tracked curve or surface moves by the engine's held move, inside its tube or
    //    envelope, as in the old loop;
    //  - a front vertex frozen on a curve or a surface (PROVISIONAL: 2D freezes a front vertex
    //    on a curve, its one tracked dimension below the regions; in 3D the level set and a
    //    tracked surface leave a front vertex a curve to slide on, which the old loop's
    //    "level_set" smoothing does not slide on either), or off the level set by more than tol;
    //    else it slides on the level set (smooth_front_on_level_set()). Invariant (change G',
    //    2D's): a slide takes no front face at the vertex (O's faces at it in at most one tet of
    //    O) further outside [delta - tol, delta + tol] than it was before the slide, on either
    //    side: with g_min and g_max the least and greatest f on all of the face (tri_lo(),
    //    tri_hi()), a position is accepted iff after the move g_min >= min(delta - tol, g_min
    //    before) and g_max <= max(delta + tol, g_max before) (m_t_ops_grow_front_ok);
    //  - a vertex of O off the front may not end with f above max(delta + tol, f where it
    //    started), a vertex off O not below min(delta - tol, f where it started);
    //  - every move refused if a tet inverts, by the engine's quality veto, or if a front vertex
    //    whose star it changed newly breaks (C) (invariants(), m_t_ops_grow_check).
    // Its moves are not changes for convergence (a round with R1 quiet ends the run).
    // R3 reads the engine's stored state: a vertex's feature dimension is 3 minus its stored
    // order (TetOptimizerMesh::substructure_order_of_vertex()), and the wall is the box rule's
    // planes alone (on_bbox_faces; the engine's smooth_before() refuses those vertices too).
    // With the front tracked (WMTK_GROW_FRONT_TRACK), a vertex of a front face reads the order
    // without the front: TetMesh::compute_vertex_order() on the region faces alone (through
    // m_t_ops_grow_sub), raised by the tracked curves and the anchors as
    // TetOptimizerMesh::substructure_order_of_vertex() raises the stored order, so the roles below
    // freeze the same front vertices as without the switch, and slide the same ones on the level
    // set (PROVISIONAL, step 5 question Q2: the slide, or the engine's held move toward the old
    // front, for a front vertex on the level set).
    const SubFn region_sub = [&](const int dim, const std::array<size_t, 3>& x) -> size_t {
        return dim == 2 && face_is_region(fid_of({{x[0], x[1], x[2]}})) ? 1 : 0;
    };
    const auto on_front_class = [&](const size_t v) {
        for (const F3& f : faces_at(v)) {
            if (face_is_offset(fid_of(f))) return true;
        }
        return false;
    };
    const auto feature_dim_v = [&](const size_t v) {
        if (!m_t_ops_grow_front_tracked || !on_front_class(v))
            return 3 - int(substructure_order_of_vertex(v));
        SubKept k;
        sub_install(region_sub, k);
        size_t o = compute_vertex_order(v);
        sub_clear();
        if (o < 3 && m_track_feature_points &&
            m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT)
            o = 3;
        if (o < 3 && m_track_feature_edges) {
            std::vector<size_t> nb;
            TetOptimizerMesh::substructure_feature_neighbors(v, nb);
            if (nb.size() == 2) o = std::max<size_t>(o, 2);
            if (nb.size() == 1 || nb.size() >= 3) o = 3;
        }
        return 3 - int(o);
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
    const auto r3d_smooth = [&](RemeshStats& rs) {
        const double t0 = elapsed();
        const auto front_off = [&]() {
            size_t n = 0;
            for (const Tuple& t : get_vertices()) {
                const size_t v = t.vid(*this);
                n += on_front(v) && std::abs(dist(v) - fdelta) > ftol;
            }
            return n;
        };
        rs.d_off_before = front_off();
        const size_t nv = vert_capacity();
        std::vector<char> role(nv, 0), side(nv, 0);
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
            if (wall) {
                ++rs.d_wall;
            } else if (fd == 0 && !(anchored_v(v) && !on_front(v))) {
                ++rs.d_point;
            } else if (on_front(v)) {
                if (fd <= 2) {
                    ++rs.d_front_feature;
                } else if (!on_level_set(v)) {
                    // SCRATCH 12-16 night (WMTK_GROW_SMOOTH_CONTACT=1, see the switch): a front
                    // vertex off the level set moves as a vertex of O does.
                    if (smooth_contact) {
                        role[v] = 1;
                        side[v] = 1;
                        ++smooth_contact_n;
                    } else {
                        ++rs.d_front_off;
                    }
                } else {
                    role[v] = 2;
                    if (!front_in_band(v, P(v))) {
                        pre_out[v] = 1;
                        ++rs.d_band_pre;
                    }
                }
            } else {
                role[v] = 1;
                side[v] = inO_v(v) ? 1 : smooth_no_side_off_o ? 0 : 2;
                rs.d_ball += fd == 0; // an anchored tracked point
            }
        }
        // WMTK_GROW_SPACING (EXPERIMENTAL 12-15, 2D's R-move): a move that ends a take vertex
        // closer than h to another alive take vertex is undone. The engine's pass is serial and
        // each vertex's move ends in invariants(), whose last check is m_t_ops_grow_check: a
        // refusal there rolls back that one move. The vertex is the one the role was last read for:
        // smooth_before() and smooth_after() read it in every move before the move. Tested before
        // (C), whose check records the state it reads.
        size_t sp_cur = size_t(-1);
        const auto check_was = m_t_ops_grow_check;
        if (spacing) {
            m_t_ops_grow_check = [&, check_was](const std::vector<Tuple>& tets) {
                if (sp_is_take(sp_cur) && !sp_take_far(P(sp_cur), sp_cur)) {
                    ++sp.d_undone;
                    return false;
                }
                return check_was(tets);
            };
        }
        // SCRATCH 12-16 night, log only: why R3d leaves the vertices of the tets above
        // stop_energy where they are. The pass is serial (num_threads 0), so the refusal counters'
        // change between one vertex's first role read and the next vertex's is that vertex's.
        std::vector<char> qwatch(nv, 0);
        for (const size_t tid : all_tids()) {
            if (std::cbrt(get_quality(oriented_tet_vids(tid))) > m_params.stop_energy) {
                for (const size_t v : oriented_tet_vids(tid)) qwatch[v] = 1;
            }
        }
        // WMTK_GROW_WATCH (log only): the ball's vertices, read the same way.
        std::vector<char> wwatch(nv, 0);
        if (watch_on) {
            for (const Tuple& t : get_vertices()) {
                const size_t v = t.vid(*this);
                wwatch[v] = (P(v) - watch_c).norm() <= watch[3] ? 1 : 0;
            }
        }
        size_t qw_cur = size_t(-1);
        std::array<size_t, 7> qw_at{};
        std::map<size_t, std::array<size_t, 7>> qw_delta;
        const auto qw_snap = [&]() {
            return std::array<size_t, 7>{
                {rs.d_side,
                 rs.d_C,
                 m_smooth_rejects.already_inverted.load(),
                 m_smooth_rejects.envelope.load(),
                 m_smooth_rejects.inverted.load(),
                 m_smooth_rejects.quality.load(),
                 m_smooth_rejects.accepted.load()}};
        };
        const auto qw_flush = [&]() {
            if (qw_cur < nv && (qwatch[qw_cur] || wwatch[qw_cur])) {
                const auto s = qw_snap();
                auto& d = qw_delta[qw_cur];
                for (size_t k = 0; k < 7; ++k) d[k] += s[k] - qw_at[k];
            }
        };
        m_t_ops_grow_smooth_role = [&](const size_t v) {
            sp_cur = v;
            if (v != probe_v) {
                probe_v = v;
                probe_x0 = P(v);
            }
            if (v != qw_cur) {
                qw_flush();
                qw_cur = v;
                qw_at = qw_snap();
            }
            return v < nv ? int(role[v]) : 0;
        };
        m_t_ops_grow_side_ok = [&](const size_t v, const Vector3d& p) {
            if (v >= nv || side[v] == 0) return true;
            const double f = bx->distance(p);
            const bool ok = side[v] == 1 ? f <= std::max(fdelta + ftol, f0[v])
                                         : f >= std::min(fdelta - ftol, f0[v]);
            rs.d_side += ok ? 0 : 1;
            return ok;
        };
        std::vector<char> band_refused(nv, 0);
        m_t_ops_grow_front_ok = [&](const size_t v, const Vector3d& x, const Vector3d& q) {
            for (const E2& uw : front_faces(v)) {
                const Vector3d &pu = P(uw[0]), &pw = P(uw[1]);
                const double lo = std::min(fdelta - ftol, tri_lo(x, pu, pw));
                const double hi = std::max(fdelta + ftol, tri_hi(x, pu, pw));
                if (tri_lo(q, pu, pw) >= lo && tri_hi(q, pu, pw) <= hi) continue;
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
        m_t_ops_grow_smooth_tries = smooth_tries;
        m_t_ops_grow_slide_tries = slide_tries;
        smooth_all_vertices(1);
        m_t_ops_grow_smooth_tries = false;
        m_t_ops_grow_slide_tries = false;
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
        qw_flush();
        {
            size_t shown = 0;
            for (size_t v = 0; v < nv; ++v) {
                if (!qwatch[v] || !tuple_from_vertex(v).is_valid(*this) || shown >= 16) continue;
                ++shown;
                const auto it = qw_delta.find(v);
                const std::array<size_t, 7> d =
                    it == qw_delta.end() ? std::array<size_t, 7>{} : it->second;
                logger().info(
                    "\t[grow] SCRATCH R3d, a vertex of a tet above stop_energy: v{} {}{}{} fd {} "
                    "f/delta {:.4f} role {} moved {:.3g} l_k; refused: side {} (C) {} pre-inverted "
                    "{} envelope {} inverted {} quality {}; accepted {}",
                    v,
                    inO_v(v) ? "O" : "-",
                    on_front(v) ? "front" : "",
                    allowed_vertex_k(0, v) ? "" : "F",
                    feature_dim_v(v),
                    dist(v) / fdelta,
                    int(role[v]),
                    (P(v) - was[v]).norm() / l_term,
                    d[0],
                    d[1],
                    d[2],
                    d[3],
                    d[4],
                    d[5],
                    d[6]);
            }
        }
        for (size_t v = 0; watch_on && v < nv; ++v) {
            if (!wwatch[v] || !tuple_from_vertex(v).is_valid(*this)) continue;
            const auto it = qw_delta.find(v);
            const std::array<size_t, 7> d =
                it == qw_delta.end() ? std::array<size_t, 7>{} : it->second;
            logger().info(
                "\t[grow] round {} WATCH R3d vertex v{} {}{}{} fd {} f/delta {:.4f} role {} moved "
                "{:.3g} l_k (to f/delta {:.4f}); refused: side {} (C) {} pre-inverted {} envelope "
                "{} inverted {} quality {}; accepted {}",
                round,
                v,
                inO_v(v) ? "O" : "-",
                on_front(v) ? "front" : "",
                allowed_vertex_k(0, v) ? "" : "F",
                feature_dim_v(v),
                f0[v] / fdelta,
                int(role[v]),
                (P(v) - was[v]).norm() / l_term,
                dist(v) / fdelta,
                d[0],
                d[1],
                d[2],
                d[3],
                d[4],
                d[5],
                d[6]);
        }
        m_params.debug_output = frames_on;
        m_t_ops = t_ops_was;
        m_op_rules = saved_rules;
        m_t_ops_grow_smooth_role = nullptr;
        m_t_ops_grow_side_ok = nullptr;
        m_t_ops_grow_front_ok = nullptr;
        m_t_ops_grow_check = check_was;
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
            "\t[grow] round {} (WMTK_GROW_REMESH, R3d): one smoothing pass, vertices moved {}, of "
            "them on the front {}, on a tracked curve or surface {}, tracked points {}; frozen: "
            "the domain wall {}, tracked points {}, front vertices on a curve or a surface {}, "
            "front vertices off the level set by more than tol {}; "
            "refused: the side of the level set {}, a front vertex newly breaking (C) {}, a front "
            "face further outside delta +- tol than before the slide (change G') {} positions, the "
            "sliding vertices it left in place {} (of them with a front face outside delta +- tol "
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
            rs.d_front_off,
            rs.d_side,
            rs.d_C,
            rs.d_band,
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
            "\t[grow] round {} (R3d): the rounding sweep rounded {} vertices, un-rounded left {}",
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
    // R3: R3a, R3b, R3c, R3d, each operation keeping (C) (r3_begin(), r3_end(): the band maps from
    // the labels after); then every tet's orientation (a collapse, a swap or a move changes tets
    // without a new vertex, which the per-batch check reads), and the (C) count. As 2D's.
    // SCRATCH 12-15 night, measurement only (2D's): the edges R3a would split and the volume of
    // O and I (doubles) after each R3 step. 2D: R3b and R3d shrank O a little each round and the
    // next round's takes claimed part of it back.
    const auto n_long = [&]() {
        size_t n = 0;
        for (const auto& e : get_edges()) n += split_edge_is_due(e);
        return n;
    };
    const auto vol_O = [&]() {
        double sum = 0.;
        for (const size_t tid : all_tids()) {
            if (!inO_t(tid)) continue;
            const T4 vs = oriented_tet_vids(tid);
            const Vector3d u = P(vs[1]) - P(vs[0]), w = P(vs[2]) - P(vs[0]),
                           z = P(vs[3]) - P(vs[0]);
            sum += std::abs(u.dot(w.cross(z))) / 6.0;
        }
        return sum;
    };
    // Step 5 (see the switches). The vertices whose surface flag says a tracked face and has none,
    // the other way round, and whose stored order is not compute_vertex_order()'s (keep_order()).
    const auto surface_state = [&]() {
        std::array<size_t, 3> n{};
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            const bool has = vertex_has_tracked_face(v);
            const bool flag = m_vertex_attribute[v].m_is_on_surface;
            n[0] += flag && !has;
            n[1] += has && !flag;
            n[2] += m_vertex_attribute[v].m_order != (has ? compute_vertex_order(v) : 0);
        }
        return n;
    };
    // Where R3 starts, with WMTK_GROW_STEP5_LOG: O's faces by kind (the front faces untracked, of
    // a region, of the front's class; O's faces on the domain wall in a tet of O; O's
    // two-dimensional part, its faces in no tet of O), the edges of O's one-dimensional part, the
    // front vertices on a region feature (order 1 or more), else on the level set or off it, the
    // front faces reaching above delta + tol (tri_hi()) and f / delta over the front faces
    // (tri_lo(), tri_hi()), surface_state(); the front envelope built from the untracked front
    // faces, the engine's, exact, of radius tol (PROVISIONAL, step 5 question Q1: whether "width
    // tol" means radius tol), its build time, the faces outside it and the time to ask them. With
    // WMTK_GROW_FRONT_TRACK the envelope is kept (m_offset_envelope) and those faces are tracked:
    // the front's class, no labels (an untracked face carries none,
    // SurfaceTagAttributes::reset()), the surface flag at their vertices, and those vertices'
    // order from the faces (keep_order()); a face outside its own envelope throws. MEASURED
    // (WMTK_GROW_STEP5_LOG, the 8 cases, every R3 start): the build at most 0.0092 s and asking
    // every face at most 0.51 s (r2_sphere_convex_c round 1, 44362 faces, against its R3 of
    // 127 s); no face outside; surface_state() 0, 0, 0 at every start, so the untagging's
    // recomputation of every vertex changes only the front's vertices.
    // WMTK_GROW_ENV_PROBE and WMTK_GROW_WATCH (log only, see the switches). The forbidden vertices
    // where R3 starts, by cell of side l_k: a face is within l_k of F when a vertex of it (before
    // the operation) is within l_k of one (the 3D loop has no distance to F of its own; (C) reads
    // F by the tets that hold it).
    std::unordered_map<std::array<size_t, 3>, std::vector<Vector3d>, SimplexHash> probe_F;
    const auto probe_cell = [&](const Vector3d& p, const int dx, const int dy, const int dz) {
        return std::array<size_t, 3>{
            {size_t(int64_t(std::floor(p[0] / l_term)) + dx),
             size_t(int64_t(std::floor(p[1] / l_term)) + dy),
             size_t(int64_t(std::floor(p[2] / l_term)) + dz)}};
    };
    const auto probe_near_F = [&](const Vector3d& p) {
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dz = -1; dz <= 1; ++dz) {
                    const auto it = probe_F.find(probe_cell(p, dx, dy, dz));
                    if (it == probe_F.end()) continue;
                    for (const Vector3d& q : it->second)
                        if ((q - p).norm() <= l_term) return true;
                }
        return false;
    };
    const auto in_ball = [&](const Vector3d& p) { return (p - watch_c).norm() <= watch[3]; };
    const auto tet_amips = [&](const size_t tid) {
        return std::cbrt(get_quality(oriented_tet_vids(tid)));
    };
    // A tet is in the ball when a vertex of it or its centroid is.
    const auto tet_in_ball = [&](const size_t tid) {
        const auto vs = oriented_tet_vids(tid);
        return in_ball(P(vs[0])) || in_ball(P(vs[1])) || in_ball(P(vs[2])) || in_ball(P(vs[3])) ||
               in_ball((P(vs[0]) + P(vs[1]) + P(vs[2]) + P(vs[3])) / 4.);
    };
    const std::array<const char*, 6> phase_name{
        {"outside R3", "R3a", "R3b", "the quality step", "R3c", "R3d"}};
    const std::array<const char*, 5> asker_name{
        {"a collapse's after-check",
         "the smoother's containment",
         "the slide's engine solve",
         "the slide's containment test",
         "another operation"}};
    const std::array<const char*, 3> kind_name{{"(i)", "(ii) below", "(ii) above"}};
    // A refusal: the asker, the face before the operation (the moved vertex where it was), its
    // kind, F nearby, the band after; in the ball, a line with the face and its distance (the
    // largest over samples ftol / 4 apart) from the front envelope's faces.
    const auto probe_hit = [&](const std::array<Vector3d, 3>& tri) {
        if (probe_phase == 0) return;
        const size_t asker = probe_phase == 2 || probe_phase == 3 ? 0
                             : probe_phase != 5                   ? 4
                             : m_t_ops_grow_probe_ctx == 1        ? 2
                             : m_t_ops_grow_probe_ctx == 2        ? 3
                                                                  : 1;
        const size_t mv = asker == 0 ? probe_b : probe_v;
        const Vector3d was = asker == 0 ? probe_pa : probe_x0;
        std::array<Vector3d, 3> pre = tri;
        int at = -1;
        for (int i = 0; i < 3 && mv < vert_capacity(); ++i) {
            if (tri[size_t(i)] == P(mv)) at = i;
        }
        if (at < 0) {
            ++probe_unmatched;
        } else {
            pre[size_t(at)] = was;
        }
        std::array<double, 3> f0{}, f1{};
        for (size_t i = 0; i < 3; ++i) {
            f0[i] = bx->distance(pre[i]);
            f1[i] = bx->distance(tri[i]);
        }
        size_t kind = 0;
        for (size_t i = 0; i < 3; ++i) kind = f0[i] < fdelta - ftol ? 1 : kind;
        for (size_t i = 0; i < 3 && kind == 0; ++i) kind = f0[i] > fdelta + ftol ? 2 : kind;
        bool band = true, near_f = false;
        for (size_t i = 0; i < 3; ++i) {
            band = band && std::abs(f1[i] - fdelta) <= ftol;
            near_f = near_f || probe_near_F(pre[i]);
        }
        ++probe_n[((asker * 3 + kind) * 2 + (near_f ? 1 : 0)) * 2 + (band ? 1 : 0)];
        // The loop's band rule on the face (change G', m_t_ops_grow_front_ok): no further outside
        // [delta - tol, delta + tol] on all of it than before.
        const bool g_ok = tri_lo(tri[0], tri[1], tri[2]) >=
                              std::min(fdelta - ftol, tri_lo(pre[0], pre[1], pre[2])) &&
                          tri_hi(tri[0], tri[1], tri[2]) <=
                              std::max(fdelta + ftol, tri_hi(pre[0], pre[1], pre[2]));
        probe_g[(asker * 3 + kind) * 2 + (near_f ? 1 : 0)] += g_ok ? 1 : 0;
        if (!watch_on || probe_lines >= 600 ||
            !(in_ball(tri[0]) || in_ball(tri[1]) || in_ball(tri[2])))
            return;
        ++probe_lines;
        std::string ids = "?";
        for (const F3& f : faces_at(mv)) {
            bool all = true;
            for (const size_t x : f)
                all = all && (P(x) == tri[0] || P(x) == tri[1] || P(x) == tri[2]);
            if (all) {
                ids = fmt::format("[{}, {}, {}]", f[0], f[1], f[2]);
                break;
            }
        }
        std::vector<Vector3d> ps;
        sampleTriangle(tri, ps, ftol / 4.);
        double dmax = 0.;
        for (const Vector3d& p : ps) dmax = std::max(dmax, m_offset_envelope->squared_distance(p));
        const std::string op =
            asker == 0
                ? fmt::format("the collapse of v{} onto v{}", probe_a, probe_b)
                : fmt::format("the move of v{} by {:.3g} l_k", mv, (P(mv) - was).norm() / l_term);
        logger().info(
            "\t[grow] round {} WATCH {}, refused by the front envelope in {}: {}; face {}, f / "
            "delta before {:.4f} {:.4f} {:.4f}, after {:.4f} {:.4f} {:.4f}; kind {}, within l_k of "
            "F {}, in the band after {}, accepted by G' {}; its distance from the front envelope's "
            "faces {:.3g} tol",
            round,
            phase_name[size_t(probe_phase)],
            asker_name[asker],
            op,
            ids,
            f0[0] / fdelta,
            f0[1] / fdelta,
            f0[2] / fdelta,
            f1[0] / fdelta,
            f1[1] / fdelta,
            f1[2] / fdelta,
            kind_name[kind],
            near_f ? "yes" : "no",
            band ? "yes" : "no",
            g_ok ? "yes" : "no",
            std::sqrt(dmax) / ftol);
    };
    const auto probe_report = [&]() {
        std::string by;
        for (size_t c = 0; c < 5; ++c) {
            size_t tot = 0;
            std::string ks;
            for (size_t k = 0; k < 3; ++k) {
                const auto n = [&](const size_t nf, const size_t b) {
                    return probe_n[((c * 3 + k) * 2 + nf) * 2 + b];
                };
                tot += n(0, 0) + n(0, 1) + n(1, 0) + n(1, 1);
                ks += fmt::format(
                    "{}{} {}+{} band {}+{} G' {}+{}",
                    k == 0 ? "" : ", ",
                    kind_name[k],
                    n(0, 0) + n(0, 1),
                    n(1, 0) + n(1, 1),
                    n(0, 1),
                    n(1, 1),
                    probe_g[(c * 3 + k) * 2],
                    probe_g[(c * 3 + k) * 2 + 1]);
            }
            by += fmt::format("{}{} {}: {}", c == 0 ? "" : "; ", asker_name[c], tot, ks);
        }
        logger().info(
            "\t[grow] round {} (WMTK_GROW_ENV_PROBE): the front envelope's refusals of a face, by "
            "asker, total, then per kind of the face before the operation ((i) its vertices "
            "within tol of the level set, (ii) below: one below delta - tol, (ii) above: one above "
            "delta + tol) the count not within l_k of F + within, of them with the face's "
            "vertices in the band after, and those the band rule G' accepts: {}; moved vertex not "
            "found in the face {}",
            round,
            by,
            probe_unmatched);
    };
    const auto vdesc = [&](const size_t v) {
        return fmt::format(
            "v{} {}{}{} f/delta {:.4f}",
            v,
            inO_v(v) ? "O" : "-",
            on_front(v) ? "front" : "",
            allowed_vertex_k(0, v) ? "" : "F",
            dist(v) / fdelta);
    };
    const auto watch_state = [&](const char* name) {
        if (!watch_on) return;
        size_t worst = size_t(-1), wworst = size_t(-1), n_ball = 0, n_above = 0;
        double q = 0., qw = 0.;
        for (const size_t tid : all_tids()) {
            const double a = tet_amips(tid);
            if (a > q) {
                q = a;
                worst = tid;
            }
            if (!tet_in_ball(tid)) continue;
            ++n_ball;
            n_above += a > m_params.stop_energy ? 1 : 0;
            if (a > qw) {
                qw = a;
                wworst = tid;
            }
        }
        const auto tdesc = [&](const size_t tid) {
            if (tid == size_t(-1)) return std::string("none");
            const auto vs = oriented_tet_vids(tid);
            Vector3d c = Vector3d::Zero();
            std::string t;
            for (const size_t v : vs) {
                t += (t.empty() ? "" : "; ") + vdesc(v);
                c += P(v) / 4.;
            }
            return fmt::format(
                "{} at ({:.6g}, {:.6g}, {:.6g}): {}",
                inO_t(tid) ? "in O" : "off O",
                c[0],
                c[1],
                c[2],
                t);
        };
        watch_last = qw;
        logger().info(
            "\t[grow] round {} WATCH after {}: worst AMIPS {:.4g}, tet {}; the ball: tets {}, "
            "above stop_energy {}, worst {:.4g}, tet {}",
            round,
            name,
            q,
            tdesc(worst),
            n_ball,
            n_above,
            qw,
            tdesc(wworst));
    };
    watch_op = [&](const std::vector<Tuple>& tets, const bool collapse) {
        if (!watch_on || probe_phase == 0) return;
        bool touch = false;
        double qn = 0.;
        for (const Tuple& t : tets) {
            const size_t tid = t.tid(*this);
            touch = touch || tet_in_ball(tid);
            qn = std::max(qn, tet_amips(tid));
        }
        if (!touch) return;
        double qw = 0.;
        for (const size_t tid : all_tids()) {
            if (tet_in_ball(tid)) qw = std::max(qw, tet_amips(tid));
        }
        if (qw == watch_last && probe_phase == 5) return; // R3a-R3c: every operation in the ball
        std::string op;
        if (probe_phase == 5) {
            op = fmt::format(
                "the move of v{} by {:.3g} l_k (f/delta {:.4f} -> {:.4f})",
                probe_v,
                (P(probe_v) - probe_x0).norm() / l_term,
                bx->distance(probe_x0) / fdelta,
                bx->distance(P(probe_v)) / fdelta);
        } else if ((probe_phase == 2 || probe_phase == 3) && collapse) {
            op = fmt::format(
                "the collapse of v{} onto v{} (length {:.3g} l_k)",
                probe_a,
                probe_b,
                (probe_pa - P(probe_b)).norm() / l_term);
        } else if (!r3_removed.empty()) {
            // A swap (R3c, the quality step; a split clears r3_removed): the swap hook set
            // r3_removed to the tets it removes, whose common vertices are the removed edge (two)
            // or face (three).
            std::vector<size_t> common(r3_removed[0].begin(), r3_removed[0].end());
            for (const T4& t : r3_removed) {
                common.erase(
                    std::remove_if(
                        common.begin(),
                        common.end(),
                        [&](const size_t v) {
                            return std::find(t.begin(), t.end(), v) == t.end();
                        }),
                    common.end());
            }
            std::string cv;
            for (const size_t v : common) cv += fmt::format("{}v{}", cv.empty() ? "" : " ", v);
            op = fmt::format(
                "the swap of {} tets around [{}] into {} tets",
                r3_removed.size(),
                cv,
                tets.size());
        } else {
            std::vector<size_t> common; // the new vertex: the one all of a split's tets hold
            for (const size_t v : oriented_tet_vids(tets[0].tid(*this))) {
                bool all = true;
                for (const Tuple& t : tets) {
                    const auto vs = oriented_tet_vids(t.tid(*this));
                    all = all && std::find(vs.begin(), vs.end(), v) != vs.end();
                }
                if (all) common.push_back(v);
            }
            op = fmt::format(
                "a split making {} tets at v{}",
                tets.size(),
                common.size() == 1 ? common[0] : size_t(-1));
        }
        if (watch_lines++ < 600)
            logger().info(
                "\t[grow] round {} WATCH {}: {} accepted, its tets' worst AMIPS {:.4g}; the ball's "
                "worst {:.4g} -> {:.4g}",
                round,
                phase_name[size_t(probe_phase)],
                op,
                qn,
                watch_last,
                qw);
        watch_last = qw;
    };
    // WMTK_GROW_WATCH, log only: where R3c starts, each edge of the ball's worst tet (its tets
    // around it, its tracked faces, its order in O's substructure) and the engine's swap of it by
    // its ring (3-2, 4-4, 5-6) as a dry run under R3c's rules and swap hook, with the refusal
    // reasons the dry run counted (the engine's and the hook's). The counters it moved and the
    // hook's state are put back.
    const auto watch_swaps = [&]() {
        if (!watch_on) return;
        size_t w = size_t(-1);
        double qw = 0.;
        for (const size_t tid : all_tids()) {
            if (tet_in_ball(tid) && tet_amips(tid) > qw) {
                qw = tet_amips(tid);
                w = tid;
            }
        }
        if (w == size_t(-1)) return;
        static const std::array<const char*, size_t(OpEvent::COUNT)> ev_name = {
            {"attempt",
             "before_hook",
             "link_condition",
             "no_return_tet",
             "duplicate_tet",
             "topology",
             "valence",
             "boundary",
             "exists",
             "no_case_allowed",
             "no_better_case",
             "out_of_slots",
             "after_hook",
             "invariants",
             "committed",
             "screened"}};
        const auto each = [&](auto&& f) {
            for (auto& x : m_swap_reject) f(x);
            for (auto& x : m_swap_stage) f(x);
            for (auto& r : m_op_events)
                for (auto& x : r) f(x);
            for (auto& r : m_swap_reject_by_kind)
                for (auto& x : r) f(x);
        };
        const auto vs = oriented_tet_vids(w);
        for (int i = 0; i < 4; ++i) {
            for (int j = i + 1; j < 4; ++j) {
                const size_t a = vs[i], b = vs[j];
                const Tuple e = tuple_from_edge({{a, b}});
                const size_t ring = get_incident_tids_for_edge(e).size();
                std::set<size_t> ring_v; // the ring's vertices other than a and b
                for (const size_t t : get_incident_tids_for_edge(e)) {
                    for (const size_t v : oriented_tet_vids(t))
                        if (v != a && v != b) ring_v.insert(v);
                }
                std::string rvs;
                for (const size_t v : ring_v)
                    rvs += fmt::format("{}v{}", rvs.empty() ? "" : " ", v);
                const int n_surf = edge_incident_surface_face_count(e);
                std::vector<long> keep;
                each([&](std::atomic<long>& x) { keep.push_back(x.load()); });
                RemeshStats dummy;
                const OpRules rules = m_op_rules;
                RemeshStats* const hrs = swap_hook_rs;
                size_t* const crf = r3_c_refused;
                const std::vector<T4> rem = r3_removed, made = r3_made;
                const bool fp = flip_pending, shr = swap_hook_refused;
                m_op_rules = OpRules::TetWild;
                swap_hook_rs = &dummy;
                r3_c_refused = &dummy.s_C;
                bool pass = false;
                {
                    OperationDryRunScope dry;
                    std::vector<Tuple> nt;
                    if (ring == 3) pass = swap_edge(e, nt);
                    if (ring == 4) pass = swap_edge_44(e, nt);
                    if (ring == 5) pass = swap_edge_56(e, nt);
                }
                std::string why;
                for (size_t k = 0; k < m_swap_reject.size(); ++k) {
                    if (m_swap_reject[k].load() != keep[k])
                        why += fmt::format(
                            "{}{}",
                            why.empty() ? "" : ", ",
                            swap_reject_name(SwapReject(k)));
                }
                const size_t off = m_swap_reject.size() + m_swap_stage.size();
                for (size_t k = 0; k < m_op_events.size(); ++k) {
                    for (size_t ev = 1; ev < m_op_events[k].size(); ++ev) {
                        if (m_op_events[k][ev].load() != keep[off + k * m_op_events[k].size() + ev])
                            why += fmt::format("{}{}", why.empty() ? "" : ", ", ev_name[ev]);
                    }
                }
                if (dummy.s_tracked != 0) why += ", the hook: edge not free";
                if (dummy.s_o != 0) why += ", the hook: in O's substructure";
                size_t idx = 0;
                each([&](std::atomic<long>& x) { x.store(keep[idx++]); });
                m_op_rules = rules;
                swap_hook_rs = hrs;
                r3_c_refused = crf;
                r3_removed = rem;
                r3_made = made;
                flip_pending = fp;
                swap_hook_refused = shr;
                logger().info(
                    "\t[grow] round {} WATCH R3c starts, the ball's worst tet ({:.4g}), its edge "
                    "v{} v{}: length {:.3g} l_k, tets around it {} (their other vertices {}), "
                    "tracked faces on it {}, order in O's substructure {}; the engine's swap as a "
                    "dry run {} ({})",
                    round,
                    qw,
                    a,
                    b,
                    (P(a) - P(b)).norm() / l_term,
                    ring,
                    rvs,
                    n_surf,
                    o_order_e(a, b),
                    ring < 3 || ring > 5 ? "not tried"
                    : pass               ? "passes"
                                         : "refused",
                    why.empty() ? "-" : why);
            }
        }
    };
    // WMTK_GROW_WATCH_COLLAPSE (see the switch), log only: whether va and vb are on the tracked
    // surface, the tracked faces on their edge, and the collapse as a dry run with the refusal
    // reasons it counted (the engine's, the loop's hooks'). A dry run stops before the change, so
    // an after-check refusal (the envelope, quality, (C)) shows as "passes". The counters, the
    // hooks' state and the memo are put back.
    const auto watch_collapse_try = [&](const char* when) {
        if (!watch_on || watch_collapse[0] < 0 || watch_collapse[1] < 0) return;
        const size_t a = size_t(watch_collapse[0]), b = size_t(watch_collapse[1]);
        if (!tuple_from_vertex(a).is_valid(*this) || !tuple_from_vertex(b).is_valid(*this) ||
            get_incident_tids_for_edge(a, b).empty()) {
            logger().info(
                "\t[grow] round {} WATCH {}, the collapse of v{} onto v{}: no such edge",
                round,
                when,
                a,
                b);
            return;
        }
        Tuple e = tuple_from_edge({{a, b}});
        if (e.vid(*this) != a) e = e.switch_vertex(*this);
        const int n_surf = edge_incident_surface_face_count(e);
        // va's tets' worst AMIPS, and the worst of the tets the collapse would make (va -> vb)
        double q_old = 0., q_new = 0.;
        T4 w_new{};
        for (const size_t t : tids_at(a)) {
            q_old = std::max(q_old, tet_amips(t));
            T4 ws = oriented_tet_vids(t);
            if (std::find(ws.begin(), ws.end(), b) != ws.end()) continue;
            for (size_t& w : ws) {
                if (w == a) w = b;
            }
            const double q = std::cbrt(get_quality(ws));
            if (q > q_new) {
                q_new = q;
                w_new = ws;
            }
        }
        std::string wn;
        for (const size_t v : w_new) wn += (wn.empty() ? "" : "; ") + vdesc(v);
        std::vector<long> keep;
        const auto each = [&](auto&& f) {
            for (auto& x : m_collapse_reject) f(x);
            for (auto& r : m_op_events)
                for (auto& x : r) f(x);
        };
        each([&](std::atomic<long>& x) { keep.push_back(x.load()); });
        const auto memo_t0 = memo_t;
        const auto memo_f0 = memo_f;
        const std::vector<T4> rem = r3_removed, made = r3_made;
        const size_t ha = hook_a, hb = hook_b, pa = probe_a, pb = probe_b;
        const bool hp = hook_pending, hr = hook_refused;
        const Vector3d ppa = probe_pa;
        const Step5Would s5t = s5_try;
        const bool t_ops_was = m_t_ops;
        const OpRules rules_was = m_op_rules;
        const bool limit_was = m_params.limit_collapse_length;
        size_t* const crf = r3_c_refused;
        RemeshStats* const hrs = hook_rs;
        Kept2* const hk = hook_kept;
        RemeshStats dummy;
        Kept2 dummy_kept;
        m_t_ops = false;
        m_op_rules = OpRules::TetWild;
        m_params.limit_collapse_length = collapse_limit_len;
        hook_rs = &dummy;
        hook_kept = &dummy_kept;
        r3_c_refused = &dummy.c_C;
        bool pass = false;
        {
            OperationDryRunScope dry;
            std::vector<Tuple> nt;
            pass = collapse_edge(e, nt);
        }
        std::string why;
        for (size_t k = 0; k < m_collapse_reject.size(); ++k) {
            if (m_collapse_reject[k].load() != keep[k])
                why += fmt::format(
                    "{}{}",
                    why.empty() ? "" : ", ",
                    collapse_reject_name(CollapseReject(k)));
        }
        const std::array<std::pair<const char*, size_t>, 10> hooks = {
            {{"c_o_alone", dummy.c_o_alone},
             {"c_off_o", dummy.c_off_o},
             {"c_o_branch", dummy.c_o_branch},
             {"c_o_bend", dummy.c_o_bend},
             {"c_band", dummy.c_band},
             {"c_o_link", dummy.c_o_link},
             {"c_join", dummy.c_join},
             {"c_rule_v", dummy.c_rule_v},
             {"c_flat", dummy.c_flat},
             {"c_C", dummy.c_C}}};
        for (const auto& [name, n] : hooks) {
            if (n != 0) why += fmt::format("{}the loop's {}", why.empty() ? "" : ", ", name);
        }
        size_t idx = 0;
        each([&](std::atomic<long>& x) { x.store(keep[idx++]); });
        memo_t = memo_t0;
        memo_f = memo_f0;
        r3_removed = rem;
        r3_made = made;
        hook_a = ha;
        hook_b = hb;
        probe_a = pa;
        probe_b = pb;
        hook_pending = hp;
        hook_refused = hr;
        probe_pa = ppa;
        s5_try = s5t;
        m_t_ops = t_ops_was;
        m_op_rules = rules_was;
        m_params.limit_collapse_length = limit_was;
        hook_rs = hrs;
        hook_kept = hk;
        r3_c_refused = crf;
        logger().info(
            "\t[grow] round {} WATCH {}, the collapse of v{} onto v{} (length {:.3g} l_k): "
            "on the tracked surface {} {}, tracked faces on the edge {}; as a dry run {} ({}); "
            "worst AMIPS of va's tets {:.4g}, of the tets it would make {:.4g}: {}",
            round,
            when,
            a,
            b,
            (P(a) - P(b)).norm() / l_term,
            m_vertex_attribute[a].m_is_on_surface ? "yes" : "no",
            m_vertex_attribute[b].m_is_on_surface ? "yes" : "no",
            n_surf,
            pass ? "passes" : "refused",
            why.empty() ? "-" : why,
            q_old,
            q_new,
            wn);
    };
    std::shared_ptr<Envelope> s5_env_was; // m_offset_envelope outside R3
    const auto step5_start = [&]() {
        const double t0 = elapsed();
        s5_would = {};
        s5_env_was = m_offset_envelope;
        size_t f_untracked = 0, f_region = 0, f_class1 = 0, f_wall = 0, f_2d = 0, f_above = 0;
        double hi_max = 0., lo_min = std::numeric_limits<double>::infinity();
        std::vector<Eigen::Vector3i> tris;
        std::vector<size_t> fids;
        for (const F3& f : all_faces()) {
            if (!inO_f(f)) continue;
            const std::vector<size_t> ts = tids_at_face(f);
            size_t n_o = 0;
            for (const size_t t : ts) n_o += inO_t(t);
            if (n_o == 0) {
                ++f_2d;
                continue;
            }
            if (n_o != 1) continue;
            if (ts.size() == 1) {
                ++f_wall;
                continue;
            }
            const size_t fid = fid_of(f);
            const auto& at = m_face_attribute[fid];
            if (!at.m_is_surface_fs) {
                ++f_untracked;
                tris.emplace_back(int(f[0]), int(f[1]), int(f[2]));
                fids.push_back(fid);
            } else if (at.m_surface_class == OFFSET_SURFACE_CLASS) {
                ++f_class1;
            } else {
                ++f_region;
            }
            const double hi = tri_hi(P(f[0]), P(f[1]), P(f[2]));
            f_above += hi > fdelta + ftol;
            hi_max = std::max(hi_max, hi);
            lo_min = std::min(lo_min, tri_lo(P(f[0]), P(f[1]), P(f[2])));
        }
        size_t e_1d = 0;
        for (const E2& e : all_edges()) e_1d += o_edge1(e[0], e[1]);
        size_t v_feature = 0, v_on = 0, v_off = 0;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!on_front(v)) continue;
            if (feature_dim_v(v) < 3) {
                ++v_feature;
            } else if (on_level_set(v)) {
                ++v_on;
            } else {
                ++v_off;
            }
        }
        const std::array<size_t, 3> ss = surface_state();
        const double t_counts = elapsed() - t0;
        double t_build = 0., t_ask = 0.;
        size_t outside = 0;
        if (!tris.empty()) {
            const double tb = elapsed();
            build_offset_envelope(tris, ftol);
            t_build = elapsed() - tb;
            const double tq = elapsed();
            for (const Eigen::Vector3i& t : tris) {
                outside += m_offset_envelope->is_outside(
                    std::array<Vector3d, 3>{{P(size_t(t[0])), P(size_t(t[1])), P(size_t(t[2]))}});
            }
            t_ask = elapsed() - tq;
        }
        logger().info(
            "\t[grow] round {} (WMTK_GROW_STEP5_LOG, R3 start): front faces untracked {}, of a "
            "region {}, of the front's class {}; O's faces on the domain wall {}, in O's "
            "two-dimensional part {}; edges of O's one-dimensional part {}; front vertices on a "
            "region feature {}, on the level set {}, off it {}; front faces above delta + tol {}, "
            "f / delta over the front faces {:.6g} to {:.6g}; vertices with the surface flag and "
            "no tracked face {}, a tracked face and no flag {}, the stored order not "
            "compute_vertex_order()'s {}; the front envelope ({} faces, radius tol): built in "
            "{:.4f} s, faces outside it {}, asked in {:.4f} s; the counts {:.3f} s",
            round,
            f_untracked,
            f_region,
            f_class1,
            f_wall,
            f_2d,
            e_1d,
            v_feature,
            v_on,
            v_off,
            f_above,
            lo_min / fdelta,
            hi_max / fdelta,
            ss[0],
            ss[1],
            ss[2],
            tris.size(),
            t_build,
            outside,
            t_ask,
            t_counts);
        if (!front_track) {
            m_offset_envelope = s5_env_was;
            return;
        }
        if (outside != 0)
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: {} front faces outside their own envelope where R3 "
                "starts",
                outside);
        for (const size_t fid : fids) {
            auto& at = m_face_attribute[fid];
            at.m_is_surface_fs = true;
            at.m_surface_class = OFFSET_SURFACE_CLASS;
            at.labels_mut().clear();
        }
        std::vector<size_t> vs;
        for (const Eigen::Vector3i& t : tris) {
            for (int k = 0; k < 3; ++k) {
                vs.push_back(size_t(t[k]));
                m_vertex_attribute[size_t(t[k])].m_is_on_surface = true;
            }
        }
        m_t_ops_grow_front_tracked = true;
        wmtk::vector_unique(vs);
        for (const size_t v : vs) keep_order(v);
        if (env_probe && !tris.empty()) {
            auto pe = std::make_shared<ProbeEnvelope>();
            std::vector<Eigen::Vector3d> verts(vert_capacity());
            for (size_t i = 0; i < vert_capacity(); ++i) verts[i] = m_vertex_attribute[i].m_posf;
            pe->init(verts, tris, ftol);
            pe->on_outside = probe_hit;
            m_offset_envelope = pe;
            probe_n = {};
            probe_g = {};
            probe_unmatched = 0;
            probe_F.clear();
            for (const Tuple& t : get_vertices()) {
                const size_t v = t.vid(*this);
                bool forb = false;
                for (size_t k = 0; k < nb; ++k) forb = forb || !allowed_vertex_k(int(k), v);
                if (forb) probe_F[probe_cell(P(v), 0, 0, 0)].push_back(P(v));
            }
        }
    };
    // Where R3 ends, with WMTK_GROW_FRONT_TRACK, before the exit check: the faces of the front's
    // class outside the front envelope (exact), not front faces; the front faces untracked; f /
    // delta over the front faces; surface_state() while tracked. Then every face of the front's
    // class untracked (class 0, as an untracked face is left), the envelope dropped, and every
    // vertex's surface flag and order from the faces (vertex_has_tracked_face(),
    // compute_vertex_order()), so R1, R2 and the exit check read the mesh as without the switch;
    // the vertices that changed, and surface_state() after.
    const auto step5_end = [&]() {
        const double t0 = elapsed();
        size_t n_class1 = 0, n_out = 0, n_not_front = 0, n_untracked = 0;
        double hi_max = 0., lo_min = std::numeric_limits<double>::infinity();
        std::vector<size_t> c1;
        for (const F3& f : all_faces()) {
            const size_t fid = fid_of(f);
            const auto& at = m_face_attribute[fid];
            const bool fr = front_face(f);
            if (at.m_is_surface_fs && at.m_surface_class == OFFSET_SURFACE_CLASS) {
                c1.push_back(fid);
                ++n_class1;
                n_out +=
                    m_offset_envelope && m_offset_envelope->is_outside(
                                             std::array<Vector3d, 3>{{P(f[0]), P(f[1]), P(f[2])}});
                n_not_front += !fr;
            }
            if (fr) {
                n_untracked += !at.m_is_surface_fs;
                hi_max = std::max(hi_max, tri_hi(P(f[0]), P(f[1]), P(f[2])));
                lo_min = std::min(lo_min, tri_lo(P(f[0]), P(f[1]), P(f[2])));
            }
        }
        const std::array<size_t, 3> ss = surface_state();
        for (const size_t fid : c1) {
            m_face_attribute[fid].m_is_surface_fs = false;
            m_face_attribute[fid].m_surface_class = 0;
        }
        m_t_ops_grow_front_tracked = false;
        m_offset_envelope = s5_env_was;
        size_t changed = 0;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            const bool has = vertex_has_tracked_face(v);
            const size_t o = has ? compute_vertex_order(v) : 0;
            auto& va = m_vertex_attribute[v];
            changed += va.m_is_on_surface != has || va.m_order != o;
            va.m_is_on_surface = has;
            va.m_order = o;
        }
        const std::array<size_t, 3> after = surface_state();
        logger().info(
            "\t[grow] round {} (WMTK_GROW_FRONT_TRACK, R3 end): faces of the front's class {}, "
            "outside the front envelope {} (must be 0), not front faces {} (must be 0); front "
            "faces untracked {} (must be 0); f / delta over the front faces {:.6g} to {:.6g}; "
            "vertices with the surface flag and no tracked face {}, a tracked face and no flag "
            "{}, the stored order not compute_vertex_order()'s {}; after untracking, vertices "
            "whose flag or order changed {}, and the three counts {}, {}, {} (must be 0); {:.3f} "
            "s",
            round,
            n_class1,
            n_out,
            n_not_front,
            n_untracked,
            lo_min / fdelta,
            hi_max / fdelta,
            ss[0],
            ss[1],
            ss[2],
            changed,
            after[0],
            after[1],
            after[2],
            elapsed() - t0);
    };
    const auto remesh_r3 = [&](RemeshStats& rs) {
        r3_begin();
        std::array<long, size_t(SwapReject::COUNT)> srej0{};
        for (size_t i = 0; i < srej0.size(); ++i) srej0[i] = m_swap_reject[i].load();
        if (step5_log) step5_start();
        watch_state("R3 starts");
        rs.q_start = worst_amips();
        const size_t lg0 = n_long();
        const double v0 = vol_O();
        double t0 = elapsed();
        probe_phase = 1;
        rs.splits = r3a_split(rs);
        watch_state("R3a");
        watch_collapse_try("R3b starts");
        rs.t_a = elapsed() - t0;
        rs.q_a = worst_amips();
        const size_t lg_a = n_long();
        const double v_a = vol_O();
        // The stored quality the engine's AMIPS rule reads, fresh (r3b_collapse()); the engine's
        // collapse refusals over R3b and the quality step, by reason.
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
        probe_phase = 2;
        r3b_collapse(rs);
        watch_state("R3b");
        watch_collapse_try("R3b ends");
        probe_phase = 3;
        fd_phase = 0;
        rs.t_b = elapsed() - t0;
        rs.q_b = worst_amips();
        const size_t lg_b = n_long();
        const double v_b = vol_O();
        refresh_quality();
        if (quality_ops) {
            r3q_ops();
        } else if ((spacing || quality_exit) && !stuck_refine) { // WMTK_GROW_STUCK_REFINE alone:
                                                                 // the engine's passes only
            in_qstep = true;
            r3q_quality();
            in_qstep = false;
        }
        watch_state("the quality step");
        watch_swaps();
        const size_t lg_q = n_long();
        const double v_q = vol_O();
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
                "\t[grow] round {} (R3b): the engine's collapse refusals in R3b and the quality "
                "step, by reason: {}",
                round,
                by.empty() ? "none" : by);
        }
        t0 = elapsed();
        fd_phase = 2;
        probe_phase = 4;
        r3c_swap(rs);
        watch_state("R3c");
        fd_phase = 0;
        rs.t_c = elapsed() - t0;
        rs.q_c = worst_amips();
        const size_t lg_c = n_long();
        const double v_c = vol_O();
        fd_phase = 3;
        probe_phase = 5;
        r3d_smooth(rs);
        watch_state("R3d");
        probe_phase = 0;
        fd_phase = 0;
        wmtk::logger().info(
            "\t[grow] round {} (R3 long edges, >= 4/3 l s): before R3 {}, after R3a {}, R3b {}, "
            "the quality step {}, R3c {}, R3d {}",
            round,
            lg0,
            lg_a,
            lg_b,
            lg_q,
            lg_c,
            n_long());
        wmtk::logger().info(
            "\t[grow] round {} (R3 volume of O and I): before R3 {:.9g}, after R3a {:.9g}, R3b "
            "{:.9g}, the quality step {:.9g}, R3c {:.9g}, R3d {:.9g}",
            round,
            v0,
            v_a,
            v_b,
            v_q,
            v_c,
            vol_O());
        if (step5_log) {
            std::string by;
            for (size_t i = 0; i < srej0.size(); ++i) {
                const long d = m_swap_reject[i].load() - srej0[i];
                if (d != 0)
                    by += fmt::format(
                        "{}{} {}",
                        by.empty() ? "" : ", ",
                        swap_reject_name(SwapReject(i)),
                        d);
            }
            logger().info(
                "\t[grow] round {} (WMTK_GROW_STEP5_LOG): the engine's swap refusals in the "
                "quality step and R3c, by reason: {}",
                round,
                by.empty() ? "none" : by);
        }
        if (step5_log && !front_track) {
            logger().info(
                "\t[grow] round {} (WMTK_GROW_STEP5_LOG): collapses made in R3b and the quality "
                "step that the engine's rules would refuse with each vertex of a front face on "
                "the tracked surface: onto a vertex off it outside m_envelope {}; with those "
                "vertices flagged m_is_on_offset, app_both_surfaces {}, app_front_unlimited {}, "
                "app_leaves_offset {}",
                round,
                s5_would.e1,
                s5_would.both,
                s5_would.unlimited,
                s5_would.leaves);
        }
        if (env_probe) probe_report();
        if (front_track) step5_end();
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
    if (remesh) {
        double smin = std::numeric_limits<double>::infinity(), smax = 0;
        for (const Tuple& t : get_vertices()) {
            smin = std::min(smin, m_vertex_attribute[t.vid(*this)].m_sizing_scalar);
            smax = std::max(smax, m_vertex_attribute[t.vid(*this)].m_sizing_scalar);
        }
        logger().info(
            "\t[grow] WMTK_GROW_REMESH: target length l {:.6g} ({:.4g} delta, {:.4g} l_k), sizing "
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
    // Cl St(s) by its tets (sorted vertex ids) and the labels of its tets, faces, edges and
    // vertices; el_skip: the vertices where a restore changed nothing, with it (R2's skip rule,
    // restorable()). As 2D's with tets for triangles.
    const auto star_sig = [&](const size_t s) {
        std::vector<std::array<int64_t, 19>> rows;
        for (const size_t tid : tids_at(s)) {
            const T4 vs = sorted_tet(tid);
            std::array<int64_t, 19> r{};
            size_t i = 0;
            for (const size_t v : vs) r[i++] = int64_t(v);
            r[i++] = m_tet_attribute[tid].label;
            for (const F3& f : faces_of(vs)) r[i++] = m_face_extra[fid_of(f)].label;
            for (const auto& [a, b] : edges_of_tet(vs))
                r[i++] = m_edge_attribute[eid_of(a, b)].label;
            for (const size_t v : vs) r[i++] = m_vertex_extra[v].label;
            rows.push_back(r);
        }
        std::sort(rows.begin(), rows.end());
        return rows;
    };
    std::map<size_t, std::vector<std::array<int64_t, 19>>> el_skip;
    // R3 reads the stored vertex order, which nothing on the grow path set before
    // (init_vertex_order() runs in the repulsion and the optimization only; MEASURED 12-16 night,
    // m_order 0 on every vertex of every case for the whole run), set once from the stored faces,
    // m_t_ops off and no hook installed; the splits and collapses keep it (keep_order(), above).
    init_vertex_order();
    for (round = 1; round <= max_rounds; ++round) {
        if (spacing && round == 1) sep_n0 = vert_capacity();
        const double t_round = elapsed();
        // WMTK_GROW_REMESH: the round's R3 counts; R1 claimed and cut nothing with queue2 empty.
        RemeshStats rs;
        sp = {};
        bool r12_exit = false; // WMTK_GROW_REMESH: the exit check after R3 passed
        double t_r3 = 0;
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
        std::vector<size_t> remaining;
        if (!remesh)
            for (const FrontV& x : F) remaining.push_back(x.v);
        std::vector<size_t> claimed_vs;
        size_t q1_takes = 0, q1_after_q2 = 0, q2_takes = 0, cf_again = 0;
        std::set<size_t> q2_pushed, q2_no_restore;
        if (remesh) {
            using Key = std::tuple<double, int, double, size_t>;
            const auto key = [&](const size_t v) {
                const int k = band_v(v);
                const double f = dist_k(k, P(v));
                return Key{f / deltas[size_t(k)], k, f, v};
            };
            std::set<Key> queue1, queue2;
            std::set<size_t> restored;
            for (const FrontV& x : F) queue1.insert(key(x.v));
            // r1_known[v], the outcome of the last take_no_split(v) of R1 that
            // changed nothing (1 held, 0 refused by (C)), -1 if none since Cl St(v) last changed.
            // Exact: a take reads Cl St(s) only (its positions, labels, tags and bands); every
            // simplex a take or restore at s changes lies in a tet with a vertex in W = {s},
            // link(s) as before it, and its new vertices; a vertex whose closed star holds such a
            // simplex is in W or next to one (after_take() clears them). pre_ring, pre_vcap: W's
            // old part. Why: MEASURED (2D, 65 cases, one binary, same load), R1 over the whole
            // front after each R2 cost 44.6 s summed; with the skip 38.8 s, every out.msh
            // byte-identical.
            std::vector<signed char> r1_known(vert_capacity(), -1);
            std::vector<size_t> pre_ring;
            size_t pre_vcap = 0, r1_skipped = 0;
            const auto note_pre = [&](const size_t s) {
                pre_ring = link(s);
                pre_ring.push_back(s);
                pre_vcap = vert_capacity();
            };
            {
                size_t n_ot = 0, n_t = 0;
                for (const size_t tid : all_tids()) {
                    ++n_t;
                    n_ot += inO_t(tid);
                }
                logger().info(
                    "\t[grow] round {} start (SCRATCH log): tets {}, of O {}, vertex slots {}, "
                    "volume of O {:.8f}, queue1 {}",
                    round,
                    n_t,
                    n_ot,
                    vert_capacity(),
                    vol_O(),
                    queue1.size());
                r_claim_ls = r_claim_below = 0;
                r_cfmin = 1e30;
                r_cfmax = -1e30;
            }
            const auto after_take = [&](const size_t s, const size_t splits0) {
                ++batches;
                stopped = !positively_oriented(round, batches);
                if (claimed_vs.empty() && st.splits() == splits0) return;
                {
                    std::vector<size_t> w = pre_ring;
                    for (size_t v = pre_vcap; v < vert_capacity(); ++v) {
                        if (tuple_from_vertex(v).is_valid(*this)) w.push_back(v);
                    }
                    if (r1_known.size() < vert_capacity()) r1_known.resize(vert_capacity(), -1);
                    for (const size_t x : w) {
                        r1_known[x] = -1;
                        for (const size_t y : get_one_ring_vids_for_vertex(x)) r1_known[y] = -1;
                    }
                }
                for (const size_t v : link(s)) {
                    if (band_v(v) < 0) continue;
                    queue2.erase(key(v));
                    queue1.insert(key(v));
                }
            };
            const auto take_no_split = [&](const size_t s) {
                claimed_vs.clear();
                const size_t splits0 = st.splits();
                note_pre(s);
                if (!take(s, st, TAKE_NO_SPLIT, claimed_vs)) return false;
                if (q2_pushed.count(s)) q2_no_restore.insert(s);
                after_take(s, splits0);
                return true;
            };
            // Step 6 S4 (STEP6_PLAN.md section 3), WMTK_GROW_RELEASE=1: the release at a front
            // vertex s past the level set, the inverse of a claim. Each edge (s, y) of O with y off
            // the level set (PROVISIONAL (Q1)) is traced from s and split at an interior root (the
            // pieces stay in O with their band), or leaves whole if it has none; then s and every
            // simplex of St(s) in O leave O, so O minus the open star of s remains, closed. No (C)
            // is asked of s (PROVISIONAL (Q5)), no third edge is split (PROVISIONAL (Q4)), no
            // topology guard (PROVISIONAL (Q9); the round's line shows O's topology). A simplex of
            // I in St(s) throws (s is past, so f(s) > 0 and s is not in I).
            const auto release_at = [&](const size_t s) {
                claimed_vs.clear();
                const size_t splits0 = st.splits();
                note_pre(s);
                const int k = band_v(s);
                const double dk = deltas[size_t(k)], tk = tols[size_t(k)];
                for (const size_t y : link(s)) {
                    if (!inO_e(s, y) || std::abs(f_band(k, y) - dk) <= tk) continue;
                    Rational fr;
                    if (root_from(k, s, y, fr)) {
                        split_mid(s, y, &fr);
                        ++st.release_splits;
                    } else
                        ++st.release_whole;
                }
                const auto not_I = [&](const int label) {
                    if (label == 1)
                        log_and_throw_error(
                            "EXPERIMENTAL_t_ops_grow: the release at {} found a simplex of I",
                            s);
                };
                for (const size_t tid : tids_at(s)) {
                    if (!inO_t(tid)) continue;
                    not_I(m_tet_attribute[tid].label);
                    m_tet_attribute[tid].label = 0;
                    tband.erase(sorted_tet(tid));
                }
                for (const F3& f : faces_at(s)) {
                    if (!inO_f(f)) continue;
                    not_I(m_face_extra[fid_of(f)].label);
                    m_face_extra[fid_of(f)].label = 0;
                    fband.erase(fkey(f));
                }
                for (const size_t y : link(s)) {
                    if (!inO_e(s, y)) continue;
                    not_I(m_edge_attribute[eid_of(s, y)].label);
                    m_edge_attribute[eid_of(s, y)].label = 0;
                    eband.erase(ekey(s, y));
                }
                not_I(m_vertex_extra[s].label);
                m_vertex_extra[s].label = 0;
                set_vband(s, -1);
                ++st.releases;
                claimed_vs = link(s);
                claimed_vs.push_back(s);
                after_take(s, splits0);
            };
            size_t q1_pops = 0;
            std::set<size_t> dbg_popped; // SCRATCH, log only
            size_t dbg_claiming = 0, dbg_split_logs = 0;
            double dbg_fmin = 1e30, dbg_fmax = -1e30;
            const auto drain = [&]() {
                while (!queue1.empty() && !stopped) {
                    if (++q1_pops > 100 * vert_capacity()) {
                        logger().error(
                            "\t[grow] round {} (R1): queue1 popped {} times, more than 100 x the "
                            "{} vertices: stopping the run (queue1 cycles)",
                            round,
                            q1_pops,
                            vert_capacity());
                        stopped = cycled = true;
                        break;
                    }
                    // SCRATCH 12-15 night, log only: progress of a long drain.
                    if (q1_pops % 20000 == 0 && frames && std::getenv("WMTK_GROW_DRAIN_FRAMES"))
                        frame(
                            fmt::format("{}_drain_r{:03d}_{:07d}.vtu", out, round, q1_pops),
                            false);
                    if (q1_pops % 20000 == 0 || q1_pops == 2000 || q1_pops == 5000) {
                        size_t n_ot = 0, n_t = 0;
                        for (const size_t tid : all_tids()) {
                            n_ot += inO_t(tid);
                            ++n_t;
                        }
                        logger().info(
                            "\t[grow] round {} drain: volume of O {:.8f}, tets of O {}, tets {}, "
                            "vertices {}, slots {}; claiming "
                            "takes since the last line {}, their f/delta {:.4f} to {:.4f}",
                            round,
                            vol_O(),
                            n_ot,
                            n_t,
                            get_vertices().size(),
                            vert_capacity(),
                            dbg_claiming,
                            dbg_fmin,
                            dbg_fmax);
                        dbg_claiming = 0;
                        dbg_fmin = 1e30;
                        dbg_fmax = -1e30;
                    }
                    if (q1_pops % 20000 == 0)
                        logger().info(
                            "\t[grow] round {} drain: popped {}, queue1 {}, queue2 {}, takes {}, "
                            "claimed simplices {}, metric cuts {}, distinct vertices popped {}, "
                            "{:.1f} s",
                            round,
                            q1_pops,
                            queue1.size(),
                            queue2.size(),
                            q1_takes,
                            st.n_claimed,
                            st.cuts,
                            dbg_popped.size(),
                            elapsed() - t_round);
                    const size_t s = std::get<3>(*queue1.begin());
                    queue1.erase(queue1.begin());
                    dbg_popped.insert(s);
                    if (!on_front(s)) continue;
                    if (remesh && !within_k(band_v(s), s)) { // R1: past the level set
                        if (root_log) rlog.past.insert(s);
                        if (release) release_at(s);
                        continue;
                    }
                    const size_t dbg_vc0 = vert_capacity(), dbg_cuts0 = st.cuts;
                    size_t dbg_nt0 = 0;
                    if (dbg_split_logs < 8)
                        for (const size_t tid : tids_at(s)) dbg_nt0 += 1;
                    bool dbg_took;
                    if (s < r1_known.size() && r1_known[s] >= 0) {
                        // As take_no_split(s) with this outcome: nothing changes.
                        ++r1_skipped;
                        dbg_took = r1_known[s] == 1;
                        claimed_vs.clear();
                        if (dbg_took) {
                            if (q2_pushed.count(s)) q2_no_restore.insert(s);
                            ++batches;
                            stopped = !positively_oriented(round, batches);
                        }
                    } else {
                        const size_t sp0 = st.splits();
                        dbg_took = take_no_split(s);
                        if (claimed_vs.empty() && st.splits() == sp0) {
                            if (r1_known.size() < vert_capacity())
                                r1_known.resize(vert_capacity(), -1);
                            r1_known[s] = dbg_took ? 1 : 0;
                        }
                    }
                    if (vert_capacity() - dbg_vc0 > st.cuts - dbg_cuts0 && dbg_split_logs < 8) {
                        ++dbg_split_logs;
                        logger().info(
                            "\t[grow] SCRATCH round {}: take_no_split at {} returned {} and made "
                            "{} "
                            "vertex slots with {} metric cuts; tets at s before {}",
                            round,
                            s,
                            dbg_took,
                            vert_capacity() - dbg_vc0,
                            st.cuts - dbg_cuts0,
                            dbg_nt0);
                    }
                    if (dbg_took) {
                        if (!claimed_vs.empty()) {
                            ++dbg_claiming;
                            const int kq = std::max(band_v(s), 0);
                            const double fq = dist_k(kq, P(s)) / deltas[size_t(kq)];
                            dbg_fmin = std::min(dbg_fmin, fq);
                            dbg_fmax = std::max(dbg_fmax, fq);
                            const double tq = tols[size_t(kq)] / deltas[size_t(kq)];
                            (fq >= 1. - 2. * tq ? r_claim_ls : r_claim_below) += 1;
                            r_cfmin = std::min(r_cfmin, fq);
                            r_cfmax = std::max(r_cfmax, fq);
                        }
                        ++q1_takes;
                        q1_after_q2 += q2_takes > 0;
                        continue;
                    }
                    if (restored.count(s)) {
                        ++cf_again;
                        continue;
                    }
                    queue2.insert(key(s));
                    q2_pushed.insert(s);
                }
            };
            drain();
            // The round order (Uday 12-16, both dimensions): the drain above is the round's first
            // R1, over the whole front. While a vertex of queue2 is restorable (on the front, not
            // restored this round, and not skipped: a restore that changed nothing is not repeated
            // until Cl St(s) changes), R2 restores each restorable vertex of queue2 once and R1
            // runs again over the whole front. Then R3, always; then the exit check: the round
            // claimed and cut nothing, nothing is restorable, and (WMTK_GROW_QUALITY_EXIT) every
            // tet has AMIPS <= stop_energy. Why R2 and R1 alternate until nothing is restorable,
            // whether or not the last R1 claimed: MEASURED (r1a, R2 only after an R1 that claimed
            // nothing), the R1 after R2 usually claims (the restored vertex takes), so R3 runs and
            // the vertices the gap cut made wait a round: one halving per round (wall 3 -> 26
            // rounds; r10_sphere_convex_d_in and r2_sphere_convex_c capped at 30).
            const auto restorable = [&](const size_t s) {
                if (!on_front(s) || restored.count(s)) return false;
                const auto it = el_skip.find(s);
                return it == el_skip.end() || it->second != star_sig(s);
            };
            const auto any_restorable = [&]() {
                for (const Key& q : queue2)
                    if (restorable(std::get<3>(q))) return true;
                return false;
            };
            size_t r1_passes = 1, r2_passes = 0, n_restored = 0, n_held = 0, n_nothing = 0;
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
                const size_t q2_size = queue2.size(), restored0 = n_restored, held0 = n_held,
                             nothing0 = n_nothing, claimed0 = st.n_claimed, splits00 = st.splits();
                const std::vector<Key> q2(queue2.begin(), queue2.end());
                for (const Key& q : q2) {
                    if (stopped) break;
                    const size_t s = std::get<3>(q);
                    if (!queue2.count(q) || !restorable(s)) continue;
                    queue2.erase(q);
                    if (take_no_split(s)) {
                        ++n_held;
                        continue;
                    }
                    claimed_vs.clear();
                    const size_t splits0 = st.splits();
                    note_pre(s);
                    take(s, st, TAKE_RESTORED, claimed_vs);
                    restored.insert(s);
                    ++q2_takes;
                    ++n_restored;
                    const bool changed = !claimed_vs.empty() || st.splits() != splits0;
                    if (changed)
                        el_skip.erase(s);
                    else
                        el_skip[s] = star_sig(s);
                    n_nothing += !changed;
                    after_take(s, splits0);
                }
                logger().info(
                    "\t[grow] round {} R2 pass {}: queue2 {}, "
                    "restored {} (changed nothing {}), (C) held on re-check {}, splits {}, "
                    "claims {}",
                    round,
                    r2_passes,
                    q2_size,
                    n_restored - restored0,
                    n_nothing - nothing0,
                    n_held - held0,
                    st.splits() - splits00,
                    st.n_claimed - claimed0);
                // R1 again, over the whole front.
                queue1.clear();
                for (const Tuple& t : get_vertices()) {
                    const size_t v = t.vid(*this);
                    if (on_front(v)) queue1.insert(key(v));
                }
                const size_t c0 = st.n_claimed, k0 = st.cuts;
                drain();
                ++r1_passes;
                per_r1 += fmt::format(", {}/{}", st.n_claimed - c0, st.cuts - k0);
                logger().info(
                    "\t[grow] round {} R1 pass {} over the whole "
                    "front: claims {}, metric cuts {}; queue2 {}",
                    round,
                    r1_passes,
                    st.n_claimed - c0,
                    st.cuts - k0,
                    queue2.size());
            }
            // st starts the round at 0: its claims and cuts are the round's.
            // A release makes the round not quiet (PROVISIONAL (Q6)).
            const bool growth_quiet = !stopped && !any_restorable() && st.n_claimed == 0 &&
                                      st.cuts == 0 && st.releases == 0;
            if (release) {
                size_t past_left = 0;
                for (const Tuple& t : get_vertices()) {
                    const size_t v = t.vid(*this);
                    if (inO_v(v) && band_v(v) >= 0 && on_front(v) && !within_k(band_v(v), v))
                        ++past_left;
                }
                logger().info(
                    "\t[grow] round {} (WMTK_GROW_RELEASE): releases {}, their edges split at a "
                    "root {}, leaving whole {}; front vertices past the level set after R1 and R2 "
                    "{}; R3 operations refused for a new one (WMTK_GROW_RELEASE_PROBE) so far {}",
                    round,
                    st.releases,
                    st.release_splits,
                    st.release_whole,
                    past_left,
                    rel_refused);
            }
            logger().info(
                "\t[grow] round {}: R1 passes {} (claims/metric cuts "
                "per pass: {}), R2 passes {}, vertices restored {} (changed nothing {}), (C) "
                "held on re-check {}; growth quiet: {}; R3 runs",
                round,
                r1_passes,
                per_r1,
                r2_passes,
                n_restored,
                n_nothing,
                n_held,
                growth_quiet ? "yes" : "no");
            logger().info(
                "\t[grow] round {}: R1 takes skipped, closed star unchanged {}",
                round,
                r1_skipped);
            queue1.clear();
            queue2.clear();
            if (!stopped) {
                if (round <= 3 && std::getenv("WMTK_GROW_FRAME_BEFORE_R3"))
                    frame(fmt::format("{}_grow_before_r3_r{}.vtu", out, round), true);
                const double t0 = elapsed();
                remesh_r3(rs);
                t_r3 = elapsed() - t0;
            }
            // The exit check, after R3. WMTK_GROW_STUCK_REFINE's stall refinement is read
            // here too: at a check whose growth was quiet, or (WMTK_GROW_STALL_EVERY_ROUND)
            // at every check; either way only with tets above stop_energy.
            if (!stopped) {
                size_t n_bad = 0;
                double worst = 0;
                for (const size_t tid : all_tids()) {
                    const double q = std::cbrt(get_quality(oriented_tet_vids(tid)));
                    worst = std::max(worst, q);
                    n_bad += q > m_params.stop_energy;
                }
                r12_exit = growth_quiet && (!quality_exit || n_bad == 0);
                std::string sr_what = "not read";
                if (stuck_refine && quality_exit && n_bad > 0 &&
                    (stall_every_round || growth_quiet)) {
                    sr_what = "cooldown";
                    if (sr_cooldown > 0) {
                        --sr_cooldown;
                    } else if (sr_prev > 0. && optimization_stalled(sr_prev, worst)) {
                        for (const size_t tid : all_tids())
                            m_tet_attribute[tid].m_quality = get_quality(oriented_tet_vids(tid));
                        const size_t r = refine_sizing_around_worst(worst);
                        ++sr_calls;
                        sr_refined += r;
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
                logger().info(
                    "\t[grow] round {} exit check after R3: growth "
                    "quiet {}, tets above stop_energy {} {} (worst {:.4g}); stall "
                    "refinement: {}; exit {}",
                    round,
                    growth_quiet ? "yes" : "no",
                    m_params.stop_energy,
                    n_bad,
                    worst,
                    sr_what,
                    r12_exit ? "yes" : "no");
            }
        }
        while (!remaining.empty()) {
            // A batch, as 2D's: the takes in order while each one's closed star (s and its link)
            // meets no closed star already in the batch.
            std::vector<size_t> batch, next;
            std::set<size_t> used;
            bool closed = false;
            for (const size_t s : remaining) {
                std::vector<size_t> star = link(s);
                star.push_back(s);
                bool free = !closed;
                for (const size_t u : star) free = free && !used.count(u);
                if (!free) {
                    closed = true;
                    next.push_back(s);
                    continue;
                }
                used.insert(star.begin(), star.end());
                batch.push_back(s);
            }
            ++batches;
            for (const size_t s : batch) {
                claimed_vs.clear();
                take(s, st, TAKE_ALL, claimed_vs);
            }
            remaining = next;
            if (!positively_oriented(round, batches)) {
                stopped = true;
                break;
            }
        }
        run_st.add(st);
        left_last = st.left;
        const size_t forbidden_now = forbidden_in_O();
        forbidden_max = std::max(forbidden_max, forbidden_now);
        logger().info(
            "\t[grow] round {}: {} front vertices in {} batches; takes: {} claimed ({} simplices), "
            "{} nothing to take; restoring (C): {} derived passes, splits of tets {}, of faces {}, "
            "of edges {}; simplices breaking (C) with size >= l_k left when the take runs {} "
            "(summed over the takes; the largest size {:.4g} l_k); metric cuts {}; claimed "
            "simplices outside D(s) {} (must be 0); forbidden simplices in O {} (must be 0); "
            "topology (components, Euler characteristic; b1, b2) {}; {}; tets not positively "
            "oriented after the batches: {}; round {:.3f} s, total {:.3f} s",
            round,
            F.size(),
            batches,
            st.n_claimed,
            st.simplices,
            st.n_nothing,
            st.passes,
            st.split_t,
            st.split_f,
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
        if (root_log) {
            const auto bins = [](const std::array<size_t, 6>& b) {
                return fmt::format("{} {} {} {} {} {}", b[0], b[1], b[2], b[3], b[4], b[5]);
            };
            logger().info(
                "\t[grow] round {} (WMTK_GROW_ROOT_LOG): (a) front vertices past the level set R1 "
                "skipped {}; (b) edges (s, x), s and x inside, with an interior root from s {}, "
                "claimed whole {}; (c) third edges, both ends inside, with an interior root {}; "
                "(d) edges from an inside s to x on the level set with a root before x {}, by its "
                "distance to x / l_k in [0,1e-3,1e-2,.1,.5,1,inf): {}; (e) at s on the level set, "
                "claimed edges to an inside x with an interior root from x {}, by its distance to "
                "s / l_k: {}",
                round,
                rlog.past.size(),
                rlog.b_root,
                rlog.b_whole,
                rlog.c_root,
                rlog.d_stop,
                bins(rlog.d_bin),
                rlog.e_root,
                bins(rlog.e_bin));
            logger().info(
                "\t[grow] round {} (WMTK_GROW_ROOT_LOG f): joined unsplit, by the largest |f - "
                "delta| from the root to the level-set end / tol in [0,1], (1,2], (2,inf) (sampled "
                "at <= tol/10, at most tol/20 low): (d) {} claimed: {} {} {}; (e) {}: {} {} {}",
                round,
                rlog.d_join,
                rlog.d_fbin[0],
                rlog.d_fbin[1],
                rlog.d_fbin[2],
                rlog.e_root,
                rlog.e_fbin[0],
                rlog.e_fbin[1],
                rlog.e_fbin[2]);
            rlog = RootLog{};
        }
        if (root_third) {
            logger().info(
                "\t[grow] round {} (WMTK_GROW_ROOT_THIRD): third-edge splits {}, edges split at "
                "one "
                "root found from both ends {}, by distance to the nearer end / l_k in "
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
        }
        logger().info(
            "\t[grow] SCRATCH round {}: claiming takes of the drains, take vertex at the level set "
            "(f/delta >= 1 - 2 tol/delta) {}, below it {}; f/delta {:.4f} to {:.4f}",
            round,
            r_claim_ls,
            r_claim_below,
            r_cfmin,
            r_cfmax);
        if (remesh) {
            logger().info(
                "\t[grow] round {} ({}): takes from queue1 {}, of them after a "
                "take from queue2 {}; vertices pushed to queue2 {}, of them later took without "
                "restoring {}; restoring takes {}, restoring passes {}, takes not run because a "
                "simplex still broke (C) with size >= l_k after the pass {}; vertices breaking "
                "(C) again after their own restoring take (wait for the next round) {}",
                round,
                "WMTK_GROW_REMESH, R1 and R2",
                q1_takes,
                q1_after_q2,
                q2_pushed.size(),
                q2_no_restore.size(),
                q2_takes,
                st.passes,
                st.no_take,
                cf_again);
        }
        if (remesh) {
            size_t untested = 0;
            std::string per;
            for (const auto& [f, k] : rs.env_untested) {
                untested += k;
                per +=
                    fmt::format("{} {}: {}", per.empty() ? " (" : ",", feature_names[size_t(f)], k);
            }
            if (!per.empty()) per += ")";
            logger().info(
                "\t[grow] round {} (WMTK_GROW_REMESH, R3): R3a length splits {}, split attempts "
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
            if (spacing) {
                logger().info(
                    "\t[grow] round {} (WMTK_GROW_SPACING, h {:.4g} l_k): at the exit check, since "
                    "the previous one: insertions {}, collapses {}, claims {}; take insertions "
                    "refused (closer than h to an alive take vertex): metric cuts {}, derived-pass "
                    "face centroids {}, edge midpoints {}, gap cuts {}; metric cuts not made, the "
                    "crossing within h of s {}; derived-pass tet centroids closer than h to a take "
                    "vertex {} (must be 0); gap cut fallback, tets still breaking (C) split at the "
                    "centroid {} (of them in takes with no cut refused {}); R3b collapses refused, "
                    "a take vertex removed {} (last pass, per direction); R3a split attempts "
                    "refused by the remesh separation test {}; quality step: tets with AMIPS > {} "
                    "before {}, after {}, splits {}, refused by the remesh separation test {}, for "
                    "(C) {}, by the engine {}; R3d moves undone {}; remesh positions recorded {}; "
                    "take vertices {}",
                    round,
                    sp_h / l_term,
                    sp_at_check[0],
                    sp_at_check[1],
                    sp_at_check[2],
                    sp.cut_refused,
                    sp.face_refused,
                    sp.mid_refused,
                    sp.gap_refused,
                    sp.cut_near_s,
                    sp.centroid_close,
                    sp.fallback,
                    sp.fallback_clean,
                    rs.c_take,
                    sp.a_refused,
                    m_params.stop_energy,
                    sp.q_bad_before,
                    sp.q_bad_after,
                    sp.q_split,
                    sp.q_refused,
                    sp.q_C,
                    sp.q_engine,
                    sp.d_undone,
                    m_grow_spacing.recorded,
                    sp_take.size());
            }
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
        if (stopped) break;
        // Stop at a round with no claim and no split. As 2D's. WMTK_GROW_REMESH: its exit check,
        // after R3.
        if (remesh ? r12_exit : st.n_claimed == 0 && st.splits() == 0) {
            converged = true;
            break;
        }
    }
    logger().info(
        "\t[grow] {} after {} rounds; total {:.3f} s",
        converged ? "converged"
        : cycled  ? "STOPPED (queue1 cycles)"
        : stopped ? "STOPPED (a tet not positively oriented)"
                  : "NOT CONVERGED (round cap max_rounds)",
        converged || stopped ? round : max_rounds,
        elapsed());
    const auto [short_o, short_at_o] = shortest_edges();
    logger().info(
        "\t[grow] run summary: {} after {} rounds; claimed simplices {}; restoring (C): {} "
        "derived passes, splits of tets {}, of faces {}, of edges {}; simplices breaking (C) with "
        "size >= l_k left when the take runs: in the last round {}, the largest size over the "
        "run {:.4g} l_k; metric cuts {}; claimed simplices outside D(s) {} (must be 0); forbidden "
        "simplices in O at the start {}, the most after a round {} (must be 0); shortest edge of "
        "O {:.4g} l_k, with an end in O {:.4g} l_k; total {:.3f} s",
        converged ? "converged"
        : stopped ? "stopped"
                  : "round cap",
        converged || stopped ? round : max_rounds,
        run_st.simplices,
        run_st.passes,
        run_st.split_t,
        run_st.split_f,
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
        "\t[grow] SCRATCH cut points by distance to the nearer end of the edge / l_k in "
        "[0,1e-3,1e-2,.1,.5,1,inf): metric cuts {} {} {} {} {} {}; gap cuts {} {} {} {} {} {}",
        near_mc[0],
        near_mc[1],
        near_mc[2],
        near_mc[3],
        near_mc[4],
        near_mc[5],
        near_gc[0],
        near_gc[1],
        near_gc[2],
        near_gc[3],
        near_gc[4],
        near_gc[5]);
    logger().info(
        "\t[grow] restoring (C) over the run (EXPERIMENTAL 12-14, log only; {}): breaking tets "
        "restored {}, with a face the config forbids {}, with a face only the band's "
        "no-self-contact rule forbids {}, with a forbidden edge or face at s {}; by size [1, 2) "
        "l_k {}, [2, 4) {}, [4, 8) {}, [8, 16) {}, >= 16 l_k {}; gap cut: edges off s with a "
        "forbidden end bisected {}; WMTK_GROW_SMOOTH_TRIES: moves taken at a shorter try {}, "
        "refused at every try {}; WMTK_GROW_SMOOTH_CONTACT: front vertices off the level set given "
        "a move, summed over the R3d passes {}; WMTK_GROW_COLLAPSE_CONTACT: faces off the level "
        "set passed {}; WMTK_GROW_R3_NO_CLAIM: operations refused, splits {}, collapses {}, swaps "
        "{}, moves {}",
        gap_cut ? "the gap cut, WMTK_GROW_GAP_CUT=1" : "the derived pass",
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
        smooth_contact_n,
        collapse_contact_n,
        ncl_ref[0],
        ncl_ref[1],
        ncl_ref[2],
        ncl_ref[3]);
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
