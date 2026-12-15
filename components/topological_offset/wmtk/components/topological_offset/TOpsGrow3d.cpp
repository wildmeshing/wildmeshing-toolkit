#include "TopoOffsetTetMesh.h"

#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <tuple>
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

int TopoOffsetTetMesh::tracked_feature_e(TrackedFeatures& tf, const size_t a, const size_t b)
{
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
               (ft.empty() ? std::string() : "; surfaces " + tf_set_name(m_tag_id_to_name, ft)) +
               (n == 1 ? " (rim)" : "");
    });
}

int TopoOffsetTetMesh::tracked_feature_v(TrackedFeatures& tf, const size_t v)
{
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
        if (tf.dims[size_t(tracked_feature_f(tf, f))] != 2) continue;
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
        return "point " + (pts.empty() ? std::string() : tf_set_name(m_tag_id_to_name, pts) + " ") +
               "at " + tf_names_of(m_tag_id_to_name, around, ", ") +
               (et.empty() ? std::string() : "; curves " + tf_set_name(m_tag_id_to_name, et)) +
               (ft.empty() ? std::string() : "; surfaces " + tf_set_name(m_tag_id_to_name, ft)) +
               (n == 1 ? " (end)" : "");
    });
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
    const auto dist = [&](const size_t v) { return bx->distance(P(v)); };
    // l_k: EXPERIMENTAL_t_ops_growth_termination_len, explicit and separate from the trace's
    // tolerance. As 2D's.
    const double l_term = m_offset_params.t_ops_growth_termination_len;
    if (!(l_term > 0.))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: EXPERIMENTAL_t_ops_growth_termination_len must be set (> 0)");
    // Log only (env WMTK_GROW_SEP_LOG=1), as 2D's (TOpsGrow2d.cpp says what each count reads): an
    // inserted vertex is one a step adds after the round loop starts, its id >= sep_n0 (no slot
    // is reused before consolidate_mesh()); per insertion, the distance to the nearest inserted
    // vertex already there; per R3b collapse, whether it retires an inserted vertex; per R3d pass,
    // each moved inserted vertex's distance to the nearest other one. Brute force (log only).
    const bool sep_log = std::getenv("WMTK_GROW_SEP_LOG") != nullptr;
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
    // EXPERIMENTAL 12-15 (env WMTK_GROW_FDIST=1, with WMTK_GROW_REMESH, WMTK_GROW_SPACING and
    // WMTK_GROW_FDIST_LEB): 2D's "smaller than l_k" read as the distance to the forbidden set
    // (TOpsGrow2d.cpp, the switch, which gives the argument and the measurements), one dimension
    // up. F_s, for the take at s: the union, as closed point sets, of the vertices, edges, faces
    // and tets forbidden for that take; an F-point is a vertex lying in F_s. An allowed tet T with
    // a forbidden face is small iff every point p of T with f_k(p) <= delta_k lies within l_k of
    // F_s (fd_small()); it breaks (C) iff it is not small. Restoring (C): 2D's F-distance cut
    // (centroid, edge and spoke cuts, 3087edd0b2) is not ported; the bisection
    // (WMTK_GROW_FDIST_LEB, 1960a7510a) superseded it in 2D's target configuration, so in 3D this
    // switch needs that one and throws without it. Ported: the measure, B with its closure, the log
    // counts that apply, and the remeshing refusal rule (R3, m_t_ops_grow_check).
    const bool fdist = [] {
        const char* e = std::getenv("WMTK_GROW_FDIST");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-15 (env WMTK_GROW_FDIST_LEB=1, with WMTK_GROW_FDIST): 2D's longest-edge
    // bisection of the tets breaking (C) (see the take).
    const bool fd_leb = [] {
        const char* e = std::getenv("WMTK_GROW_FDIST_LEB");
        return e != nullptr && std::string(e) == "1";
    }();
    const bool sep_on = sep_log || spacing;
    double sp_h = 0; // h, set with the bands' tolerances (below)
    std::vector<size_t> sp_take; // the take vertices, in insertion order (none is ever removed)
    // The take marks dropped once, at the first quiet exit check (see it): ids below
    // sp_free_below are no take vertices.
    bool sp_released = false;
    size_t sp_free_below = 0;
    // Log only, since the last exit check: live insertions, collapses, claims. As 2D's.
    std::array<size_t, 3> sp_since{}, sp_at_check{};
    size_t sep_n0 = size_t(-1);
    std::vector<signed char> sep_kind; // per id - sep_n0: its step; -1 retired, -2 unseen
    // The kinds, as 2D's; "centroid" counts a derived pass's tet and face centroids.
    constexpr int sep_nk = 7;
    const std::array<const char*, sep_nk> sep_name{
        {"metric cut",
         "centroid",
         "edge midpoint",
         "gap cut",
         "R3a split",
         "quality split",
         "F-distance cut"}};
    // A take vertex: kinds 0-3 and 6 (WMTK_GROW_FDIST's bisections).
    const auto sp_is_take = [&](const size_t v) {
        if (sep_n0 == size_t(-1) || v < sep_n0 || v < sp_free_below ||
            v - sep_n0 >= sep_kind.size())
            return false;
        return (sep_kind[v - sep_n0] >= 0 && sep_kind[v - sep_n0] <= 3) ||
               sep_kind[v - sep_n0] == 6;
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
    struct SepTally
    {
        size_t n = 0, lt3 = 0, lt4 = 0, retired = 0;
        double dmin = std::numeric_limits<double>::infinity();
    };
    std::array<SepTally, sep_nk> sep_round, sep_total;
    SepTally sep_moved_round, sep_moved_total; // n: moved; lt3, lt4, dmin: after the move
    const auto sep_nearest = [&](const size_t v, const size_t upto) {
        double d = std::numeric_limits<double>::infinity();
        for (size_t u = sep_n0; u < upto; ++u) {
            if (u != v && sep_kind[u - sep_n0] >= 0) d = std::min(d, (P(u) - P(v)).norm());
        }
        return d / l_term;
    };
    const auto sep_add = [](SepTally& t, const double d) {
        ++t.n;
        t.lt3 += d < 1. / 3.;
        t.lt4 += d < 0.25;
        t.dmin = std::min(t.dmin, d);
    };
    const auto sep_note = [&](const size_t v, const int kind) {
        if (!sep_on || sep_n0 == size_t(-1) || v < sep_n0) return;
        if (sep_kind.size() <= v - sep_n0) sep_kind.resize(v - sep_n0 + 1, -2);
        const double d = sep_log ? sep_nearest(v, v) : 0.;
        sep_kind[v - sep_n0] = static_cast<signed char>(kind);
        ++sp_since[0];
        if (kind <= 3 || kind == 6) sp_take.push_back(v);
        if (!sep_log) return;
        sep_add(sep_round[size_t(kind)], d);
        sep_add(sep_total[size_t(kind)], d);
    };
    const auto sep_retire = [&](const size_t v) {
        if (!sep_on || sep_n0 == size_t(-1) || v < sep_n0 || v - sep_n0 >= sep_kind.size()) return;
        const int kind = sep_kind[v - sep_n0];
        if (kind < 0) return;
        ++sep_round[size_t(kind)].retired;
        ++sep_total[size_t(kind)].retired;
        sep_kind[v - sep_n0] = -1;
    };
    const auto sep_report = [&](const int r, const bool total) {
        const auto& T = total ? sep_total : sep_round;
        const SepTally& M = total ? sep_moved_total : sep_moved_round;
        std::string s;
        for (int k = 0; k < sep_nk; ++k) {
            const SepTally& t = T[size_t(k)];
            if (t.n == 0 && t.retired == 0) continue;
            s += fmt::format(
                "; {}: inserted {}, nearest inserted < l_k/3 {}, < l_k/4 {}, smallest {:.3g} l_k, "
                "retired by R3b {}",
                sep_name[size_t(k)],
                t.n,
                t.lt3,
                t.lt4,
                t.dmin,
                t.retired);
        }
        size_t unseen = 0;
        for (size_t v = sep_n0; v < vert_capacity(); ++v) {
            // a refused engine split (R3a) leaves its slot used and the vertex removed
            if (!tuple_from_vertex(v).is_valid(*this)) continue;
            unseen += v - sep_n0 >= sep_kind.size() || sep_kind[v - sep_n0] == -2;
        }
        logger().info(
            "\t[grow] WMTK_GROW_SEP_LOG {}: inserted vertices alive {}, unseen {} (must be 0){}; "
            "R3d moved inserted {}, then nearest inserted < l_k/3 {}, < l_k/4 {}, smallest {:.3g} "
            "l_k",
            total ? std::string("all rounds") : fmt::format("round {}", r),
            std::count_if(sep_kind.begin(), sep_kind.end(), [](signed char c) { return c >= 0; }),
            unseen,
            s,
            M.n,
            M.lt3,
            M.lt4,
            M.dmin);
        if (!total) {
            sep_round = {};
            sep_moved_round = {};
        }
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
        return dist_k(k, P(v)) <= deltas[size_t(k)] + tols[size_t(k)];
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
    const auto eid_of = [&](const size_t a, const size_t b) {
        return tuple_from_edge({{a, b}}).eid(*this);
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
    const auto faces_at = [&](const size_t v) {
        std::set<F3> fs;
        for (const size_t t : tids_at(v)) {
            for (const F3& f : faces_of(sorted_tet(t))) {
                if (std::find(f.begin(), f.end(), v) != f.end()) fs.insert(f);
            }
        }
        return std::vector<F3>(fs.begin(), fs.end());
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
    std::map<size_t, int> memo_v;
    std::map<E2, int> memo_e;
    std::map<F3, int> memo_f;
    std::map<T4, int> memo_t;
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
    std::map<E2, int> eband;
    std::map<F3, int> fband;
    std::map<T4, int> tband;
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
    // At the midpoint, or with `from_a` at a + *from_a (b - a), exact (the gap cut, below). kind:
    // the new vertex's kind for sep_note() if >= 0 (WMTK_GROW_FDIST's bisections, 6).
    const auto split_mid = [&](const size_t a,
                               const size_t b,
                               const Rational* from_a = nullptr,
                               const int kind = -1) {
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
        sep_note(m, kind >= 0 ? kind : from_a != nullptr ? 3 : 2);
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
    if (frames) frame(out + "_grow_mesh_start.vtu", true);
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
    // A take's counts. As 2D's, with tet splits.
    struct TakeStats
    {
        size_t n_claimed = 0, n_nothing = 0, simplices = 0;
        size_t passes = 0, split_t = 0, split_f = 0, split_e = 0;
        size_t left = 0;
        double left_diam = 0;
        size_t cuts = 0, outside_D = 0;
        size_t no_take = 0;
        size_t splits() const { return split_t + split_f + split_e + cuts; }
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
    // EXPERIMENTAL 12-14 (Uday 12-14, "we can try"), env WMTK_GROW_GAP_CUT=1: restoring (C) by
    // the gap cut in place of the derived pass (the take, below, says what it does and why).
    const bool gap_cut = [] {
        const char* e = std::getenv("WMTK_GROW_GAP_CUT");
        return e != nullptr && std::string(e) == "1";
    }();
    // WMTK_GROW_FDIST (see the switch), a round's counts, logged, then reset, as 2D's without its
    // cut's centroid, edge and spoke counts: the tets the passes restore, from St(s) (breaking())
    // and added by the closure; after a pass, tets not forbidden, with a forbidden face and not
    // small, among the pieces (at a vertex the pass made) and St(s) (must be 0 but for those with
    // a face forbidden by the self clause alone, counted apart), and among the other tets at the
    // vertices of B (log only); fd_small() calls, and of them those that found the tet not small
    // for a region at the resolution limit; R3's operations refused for making a tet not small
    // with a forbidden face (collapses, swaps, moves).
    struct FdistStats
    {
        size_t b_st = 0, b_closure = 0, left = 0, left_self = 0, left_other = 0, certs = 0,
               res_limited = 0, ref_collapse = 0, ref_swap = 0, ref_move = 0, leb = 0, leb_forb = 0;
        // WMTK_GROW_FDIST_LEB, log only: over the tets at the vertices each pass made, as the pass
        // left them, the worst AMIPS and the smallest dihedral angle (degrees).
        double leb_amips = 0., leb_dihedral = 180.;
    };
    FdistStats fd;
    int fd_phase = 0; // R3's running operation for its test: 1 collapses, 2 swaps, 3 moves, 0 none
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
    // A forbidden simplex as a closed point set: n = 1 a point, 2 a segment, 3 a triangle, 4 a tet
    // (0 inside, else the distance to its faces). 2D's, one dimension up; the unused corners repeat
    // the last one (for the bounding box).
    struct FdCand
    {
        int n;
        std::array<Vector3d, 4> x;
    };
    const auto fd_dist = [&](const FdCand& c, const Vector3d& q) {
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
    // WMTK_GROW_FDIST: whether tet tid of band k is small for the forbidden set given by fv, fe,
    // ff, ft (a vertex, an edge, a face, a tet by id; the take's, relative to s, or in R3 the tag
    // permissions): every point p of it with f_k(p) <= delta_k within l_k of the set. As 2D's
    // fd_small(), one dimension up (a guard in doubles, as the inside ball is). The candidates:
    // the forbidden simplices of the tets a walk through shared vertices meets from tid, entering
    // a tet only if its bounding box lies within l_k of tid's (2D's argument holds in 3D: the tets
    // that the shortest segment to a forbidden simplex crosses share a vertex in turn). Then a
    // certificate on a region R, tid first, f_k exact at its corners (dist_k):
    //  a. a corner q with f_k(q) - (q's farthest corner) > delta_k: small (f_k is 1-Lipschitz);
    //  b. all four corners within l_k of one candidate: small (the distance to a convex set is
    //     convex);
    //  c. a corner q with f_k(q) <= delta_k farther than l_k from every candidate: not small;
    //  d. R's diameter below l_k / 64: not small (not certified), counted (2D says why);
    //  e. else R split into 8 at its edge midpoints, small iff all 8 are: the 4 corner tets and
    //     the inner octahedron cut into 4 around its shortest diagonal. EXPERIMENTAL 12-15, why
    //     the shortest: the three diagonals join the midpoints of opposite edges, and their
    //     squares sum to a quarter of the sum of the six edges' squares, so the shortest is at
    //     most diam / sqrt(2); the octahedron's edges are half edges of R. Every piece then has
    //     diameter <= diam / sqrt(2), so d ends the recursion.
    const auto fd_small = [&](const size_t tid,
                              const int k,
                              const auto& fv,
                              const auto& fe,
                              const auto& ff,
                              const auto& ft) {
        const double reach = l_term * (1. + 1e-6);
        using Box = std::array<Vector3d, 2>;
        const auto box = [](const std::array<Vector3d, 4>& x) {
            return Box{
                {x[0].cwiseMin(x[1]).cwiseMin(x[2]).cwiseMin(x[3]),
                 x[0].cwiseMax(x[1]).cwiseMax(x[2]).cwiseMax(x[3])}};
        };
        const auto corners = [&](const size_t t) {
            const T4 vs = oriented_tet_vids(t);
            return std::array<Vector3d, 4>{{P(vs[0]), P(vs[1]), P(vs[2]), P(vs[3])}};
        };
        const std::array<Vector3d, 4> X = corners(tid);
        const Box bx_t = box(X);
        const auto near = [&](const Box& b) {
            const Vector3d gap =
                (bx_t[0] - b[1]).cwiseMax(b[0] - bx_t[1]).cwiseMax(Vector3d::Zero());
            return gap.norm() <= reach;
        };
        std::set<size_t> seen{tid};
        std::vector<size_t> todo{tid}, met;
        while (!todo.empty()) {
            const size_t g = todo.back();
            todo.pop_back();
            met.push_back(g);
            for (const size_t w : oriented_tet_vids(g)) {
                for (const size_t h : get_one_ring_tids_for_vertex(w)) {
                    if (seen.insert(h).second && near(box(corners(h)))) todo.push_back(h);
                }
            }
        }
        std::set<size_t> mv;
        std::set<E2> me;
        std::set<F3> mf;
        std::vector<FdCand> cand;
        for (const size_t g : met) {
            const T4 gs = sorted_tet(g);
            for (const size_t v : gs) mv.insert(v);
            for (const E2& e : edges_of_tet(gs)) me.insert(e);
            for (const F3& f : faces_of(gs)) mf.insert(f);
            if (ft(g)) cand.push_back({4, corners(g)});
        }
        for (const size_t v : mv) {
            if (fv(v)) cand.push_back({1, {{P(v), P(v), P(v), P(v)}}});
        }
        for (const E2& e : me) {
            if (fe(e[0], e[1])) cand.push_back({2, {{P(e[0]), P(e[1]), P(e[1]), P(e[1])}}});
        }
        for (const F3& f : mf) {
            if (ff(f)) cand.push_back({3, {{P(f[0]), P(f[1]), P(f[2]), P(f[2])}}});
        }
        cand.erase(
            std::remove_if(
                cand.begin(),
                cand.end(),
                [&](const FdCand& c) { return !near(box(c.x)); }),
            cand.end());
        const double dk = deltas[size_t(k)];
        struct Corner
        {
            Vector3d p;
            double f;
            std::vector<char> near; // per candidate: within l_k
            bool none_near;
        };
        const auto corner = [&](const Vector3d& p) {
            Corner c{p, dist_k(k, p), std::vector<char>(cand.size(), 0), true};
            for (size_t i = 0; i < cand.size(); ++i) {
                c.near[i] = fd_dist(cand[i], p) <= l_term ? 1 : 0;
                c.none_near = c.none_near && !c.near[i];
            }
            return c;
        };
        bool limited = false;
        std::function<bool(const Corner&, const Corner&, const Corner&, const Corner&)> rec =
            [&](const Corner& a, const Corner& b, const Corner& c, const Corner& d) {
                const std::array<const Corner*, 4> R{{&a, &b, &c, &d}};
                double diam = 0.;
                for (const Corner* q : R) {
                    double r = 0.;
                    for (const Corner* u : R) r = std::max(r, (q->p - u->p).norm());
                    if (q->f - r > dk) return true;
                    diam = std::max(diam, r);
                }
                for (size_t i = 0; i < cand.size(); ++i) {
                    if (a.near[i] && b.near[i] && c.near[i] && d.near[i]) return true;
                }
                for (const Corner* q : R) {
                    if (q->f <= dk && q->none_near) return false;
                }
                if (diam < l_term / 64.) {
                    limited = true;
                    return false;
                }
                const Corner ab = corner(0.5 * (a.p + b.p)), ac = corner(0.5 * (a.p + c.p)),
                             ad = corner(0.5 * (a.p + d.p)), bc = corner(0.5 * (b.p + c.p)),
                             bd = corner(0.5 * (b.p + d.p)), cd = corner(0.5 * (c.p + d.p));
                if (!(rec(a, ab, ac, ad) && rec(ab, b, bc, bd) && rec(ac, bc, c, cd) &&
                      rec(ad, bd, cd, d)))
                    return false;
                // The octahedron around its shortest diagonal (x, y), its other four midpoints
                // in their cycle around it.
                const double l0 = (ab.p - cd.p).squaredNorm(), l1 = (ac.p - bd.p).squaredNorm(),
                             l2 = (ad.p - bc.p).squaredNorm();
                const std::array<const Corner*, 6> o =
                    l0 <= l1 && l0 <= l2
                        ? std::array<const Corner*, 6>{{&ab, &cd, &ac, &bc, &bd, &ad}}
                    : l1 <= l2 ? std::array<const Corner*, 6>{{&ac, &bd, &ab, &bc, &cd, &ad}}
                               : std::array<const Corner*, 6>{{&ad, &bc, &ab, &ac, &cd, &bd}};
                for (int i = 0; i < 4; ++i) {
                    if (!rec(*o[0], *o[1], *o[size_t(2 + i)], *o[size_t(2 + (i + 1) % 4)]))
                        return false;
                }
                return true;
            };
        ++fd.certs;
        const bool is_small = rec(corner(X[0]), corner(X[1]), corner(X[2]), corner(X[3]));
        if (limited) ++fd.res_limited;
        return is_small;
    };
    // WMTK_GROW_FDIST in R3 and for N: the tag permissions of band 0 (R3 takes one entry); there
    // is no take vertex, so no self clause. Whether tet tid is allowed, has a forbidden face and
    // is not small. As 2D's.
    const auto fd_tag_v = [&](const size_t v) { return !allowed_vertex_k(0, v); };
    const auto fd_tag_e = [&](const size_t a, const size_t b) { return !allowed_edge_k(0, a, b); };
    const auto fd_tag_f = [&](const F3& f) { return !allowed_face_k(0, f); };
    const auto fd_tag_t = [&](const size_t t) { return !allowed_tet_k(0, t); };
    const auto fd_tag_breaks = [&](const size_t tid) {
        if (fd_tag_t(tid)) return false;
        const T4 vs = sorted_tet(tid);
        bool face = false;
        for (const size_t v : vs) face = face || fd_tag_v(v);
        for (const E2& e : edges_of_tet(vs)) face = face || fd_tag_e(e[0], e[1]);
        for (const F3& f : faces_of(vs)) face = face || fd_tag_f(f);
        return face && !fd_small(tid, 0, fd_tag_v, fd_tag_e, fd_tag_f, fd_tag_t);
    };
    // The take at front vertex s of band k; modes as 2D's (TAKE_CHECK: nothing happens; whether a
    // simplex of St(s) breaks (C) with size >= l_k, for WMTK_GROW_REMESH).
    enum TakeMode { TAKE_ALL, TAKE_NO_SPLIT, TAKE_RESTORED, TAKE_CHECK };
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
        // WMTK_GROW_FDIST (see the switch). forb_e and forb_f read Cl St(s) only (clst_o_e() and
        // clst_o_f() name the face (s, a, b) and the tet (s, f)); 2D's are read anywhere, as its
        // F-distance cut reads them (the F-points, the closure, off St(s)). So: whether edge (a, b)
        // or face f is in Cl St(s) (a tet at it holds s), and forb_e, forb_f read anywhere, the
        // self clause true off Cl St(s) for a simplex of O.
        const auto cl_e = [&](const size_t a, const size_t b) {
            if (a == s || b == s) return true;
            for (const size_t t : tids_at_edge(a, b)) {
                if (has_s_t(t)) return true;
            }
            return false;
        };
        const auto cl_f = [&](const F3& f) {
            if (has_s(f)) return true;
            for (const size_t t : tids_at_face(f)) {
                if (has_s_t(t)) return true;
            }
            return false;
        };
        const auto forb_e_any = [&](const size_t a, const size_t b) {
            return !allowed_edge_k(k, a, b) ||
                   (!self && inO_e(a, b) && !(cl_e(a, b) && clst_o_e(a, b)));
        };
        const auto forb_f_any = [&](const F3& f) {
            return !allowed_face_k(k, f) || (!self && inO_f(f) && !(cl_f(f) && clst_o_f(f)));
        };
        // WMTK_GROW_FDIST: whether tet t has a forbidden face, s not read (as in breaking());
        // whether t is small for this take. EXPERIMENTAL 12-15, 2D's (ec518cee6c, which gives the
        // measurements): the self clause is read only in Cl St(s), where the take acts (in St(s)
        // the same as forb_v, forb_e, forb_f, forb_t); beyond it only the tag part. A vertex is
        // in Cl St(s) if it is s or joined to s by an edge, an edge or a face if it holds s or a
        // tet at it holds s (cl_e(), cl_f()); a tet of Cl St(s) holds s, where the self clause
        // never forbids it (2D: its triangles), so tets read the tag part alone.
        const auto fd_forb_v = [&](const size_t v) {
            if (!allowed_vertex_k(k, v)) return true;
            if (self || v == s || !inO_v(v)) return false;
            return !tids_at_edge(s, v).empty() && !inO_e(s, v);
        };
        const auto fd_forb_e = [&](const size_t a, const size_t b) {
            if (!allowed_edge_k(k, a, b)) return true;
            return cl_e(a, b) && forb_e(a, b);
        };
        const auto fd_forb_f = [&](const F3& f) {
            if (!allowed_face_k(k, f)) return true;
            return cl_f(f) && forb_f(f);
        };
        const auto fd_forb_t = [&](const size_t t) { return !allowed_tet_k(k, t); };
        const auto fd_forb_face = [&](const size_t tid) {
            const T4 vs = sorted_tet(tid);
            for (const size_t v : vs) {
                if (v != s && fd_forb_v(v)) return true;
            }
            for (const E2& e : edges_of_tet(vs)) {
                if (fd_forb_e(e[0], e[1])) return true;
            }
            for (const F3& f : faces_of(vs)) {
                if (fd_forb_f(f)) return true;
            }
            return false;
        };
        const auto fd_small_s = [&](const size_t tid) {
            return fd_small(tid, k, fd_forb_v, fd_forb_e, fd_forb_f, fd_forb_t);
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
        const auto breaking = [&]() {
            Breaking br;
            for (const size_t tid : tids_at(s)) {
                if (forb_t(tid)) continue;
                const T4 vs = sorted_tet(tid);
                bool forb_face = false;
                for (const size_t v : vs) forb_face = forb_face || (v != s && forb_v(v));
                for (const auto& [a, b] : edges_of_tet(vs)) forb_face = forb_face || forb_e(a, b);
                for (const F3& f : faces_of(vs)) forb_face = forb_face || forb_f(f);
                if (!forb_face) continue;
                // The inside ball's diameter: 6 V / A = |det(u, w, z)| / A, A the sum of the four
                // face areas.
                const Vector3d u = P(vs[1]) - P(vs[0]), w = P(vs[2]) - P(vs[0]),
                               z = P(vs[3]) - P(vs[0]);
                double area = 0;
                for (const F3& f : faces_of(vs))
                    area += 0.5 * (P(f[1]) - P(f[0])).cross(P(f[2]) - P(f[0])).norm();
                const double d = area > 0 ? std::abs(u.dot(w.cross(z))) / area : 0.0;
                // WMTK_GROW_FDIST (see the switch): small = every point with f_k <= delta_k within
                // l_k of F_s; d stays the logged size.
                if (fdist ? fd_small_s(tid) : d < l) continue;
                br.tets.push_back(vs);
                br.sizes.push_back(d);
                br.diam = std::max(br.diam, d);
            }
            return br;
        };
        // Framework, restoring (C), as 2D's: if a tet breaks (C) with size >= l_k, those tets get
        // ONE derived pass: each split at its centroid, then every face of them at its centroid,
        // then every edge of them at its midpoint, each face and edge once (the derived
        // subdivision in 3D; DESIGN.md: "3D also faces"; PORT_3D_CHECK_12-13.md: "tets split at
        // their centroid"). Not repeated. A split of a link edge splits every tet around it, and
        // a split of a link face the tet beyond it, which is why a batch's closed stars are
        // disjoint.
        {
            const Breaking br = breaking();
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
                if (fdist) {
                    // Restoring (C) under WMTK_GROW_FDIST (see the switch), as 2D's (3087edd0b2,
                    // 1960a7510a). B = the tets of St(s) breaking (C). The cut edges of a tet of
                    // B: its edges not forbidden, longer than l_k, with an F-point end. The
                    // closure: every other tet at a cut edge joins B if it is allowed, has a
                    // forbidden face and is not small (relative to s, also off St(s)), and its cut
                    // edges count, until none joins. PROVISIONAL (3D): 2D's one triangle beyond a
                    // cut edge is here every tet at it, as a split of the edge splits them all.
                    // Then B is restored by the bisection (WMTK_GROW_FDIST_LEB, below). Checked
                    // after the pass (fd.left: must be 0 but for the pieces with a face forbidden
                    // by the self clause alone).
                    const size_t v0 = vert_capacity();
                    std::map<size_t, bool> fpt; // F-points, read on the mesh before the pass
                    const auto fpoint = [&](const size_t v) {
                        const auto it = fpt.find(v);
                        if (it != fpt.end()) return it->second;
                        bool r = fd_forb_v(v);
                        for (const size_t u : link(v)) r = r || forb_e_any(v, u);
                        for (const F3& f : faces_at(v)) r = r || forb_f_any(f);
                        for (const size_t t : tids_at(v)) r = r || forb_t(t);
                        fpt[v] = r;
                        return r;
                    };
                    std::vector<T4> B = br.tets;
                    std::set<T4> in_B(B.begin(), B.end());
                    for (size_t i = 0; i < B.size(); ++i) {
                        const T4 t4 = B[i];
                        for (const E2& e : edges_of_tet(t4)) {
                            const size_t a = e[0], b = e[1];
                            if (forb_e_any(a, b) || !((P(a) - P(b)).norm() > l) ||
                                !(fpoint(a) || fpoint(b)))
                                continue;
                            for (const size_t g : tids_at_edge(a, b)) {
                                const T4 w4 = sorted_tet(g);
                                if (in_B.count(w4) || forb_t(g) || !fd_forb_face(g) ||
                                    fd_small_s(g))
                                    continue;
                                in_B.insert(w4);
                                B.push_back(w4);
                                ++fd.b_closure;
                            }
                        }
                    }
                    fd.b_st += br.tets.size();
                    if (fd_leb) {
                        // EXPERIMENTAL 12-15 (WMTK_GROW_FDIST_LEB): 2D's longest-edge bisection
                        // (Rivara's LEPP), for tets. While a tet of B, or a tet at a vertex made
                        // since, is allowed, has a forbidden face and is not small: take its
                        // longest edge e (ties by the vertex ids, so all tets at e agree); if e is
                        // the longest edge of every tet at it, split e at its midpoint (forbidden
                        // edges too; the new vertex is a take vertex, kind 6), else step to the
                        // tet at e whose longest edge is the longest and repeat, until the tet
                        // itself is split. Why it ends (argued, not checked): a tet with a
                        // forbidden face and diameter <= l_k is small, so every tet bisected has
                        // its longest edge longer than l_k, and the path only moves to longer
                        // edges, so every edge split is longer than l_k; the split edge is the
                        // longest of every tet at it, so every tet the pass makes descends from
                        // the tets before it by longest-edge bisection, whose descendants'
                        // diameters go to 0 in any dimension (Kearfott 1978): finitely many of
                        // them have an edge longer than l_k. 2D's angle bound (Rosenberg-Stenger
                        // 1975) is 2D only: in 3D the shapes are not bounded by this argument, so
                        // the pass logs the worst AMIPS and the smallest dihedral angle of the
                        // tets it makes (fd.leb_amips, fd.leb_dihedral).
                        const auto longer = [&](const E2& x, const E2& y) {
                            const double lx = (P(x[0]) - P(x[1])).squaredNorm(),
                                         ly = (P(y[0]) - P(y[1])).squaredNorm();
                            return lx > ly || (lx == ly && x < y);
                        };
                        const auto longest = [&](const size_t t) {
                            const T4 vs = sorted_tet(t);
                            E2 best = edges_of_tet(vs)[0];
                            for (const E2& e : edges_of_tet(vs)) {
                                if (longer(e, best)) best = e;
                            }
                            return best;
                        };
                        const auto need = [&](const size_t t) {
                            return !forb_t(t) && fd_forb_face(t) && !fd_small_s(t);
                        };
                        std::vector<T4> work = B;
                        while (!work.empty()) {
                            const T4 t4 = work.back();
                            work.pop_back();
                            const std::optional<size_t> f0 = alive_tet(t4);
                            if (!f0.has_value() || !need(*f0)) continue;
                            const size_t m0 = vert_capacity();
                            for (auto f = f0; f.has_value(); f = alive_tet(t4)) {
                                size_t g = *f;
                                for (;;) {
                                    const E2 e = longest(g);
                                    std::optional<size_t> h;
                                    E2 eh = e;
                                    for (const size_t x : tids_at_edge(e[0], e[1])) {
                                        const E2 ex = longest(x);
                                        if (ex != e && (!h.has_value() || longer(ex, eh))) {
                                            h = x;
                                            eh = ex;
                                        }
                                    }
                                    if (!h.has_value()) {
                                        fd.leb_forb += forb_e_any(e[0], e[1]) ? 1 : 0;
                                        split_mid(e[0], e[1], nullptr, 6);
                                        ++fd.leb;
                                        break;
                                    }
                                    g = *h;
                                }
                            }
                            for (size_t v = m0; v < vert_capacity(); ++v) {
                                for (const size_t x : tids_at(v)) work.push_back(sorted_tet(x));
                            }
                        }
                        // Log only: the shapes of the tets at the vertices the pass made.
                        std::set<size_t> made;
                        for (size_t v = v0; v < vert_capacity(); ++v) {
                            for (const size_t x : tids_at(v)) made.insert(x);
                        }
                        for (const size_t x : made) {
                            const T4 vs = oriented_tet_vids(x);
                            fd.leb_amips = std::max(fd.leb_amips, std::cbrt(get_quality(vs)));
                            for (int i = 0; i < 4; ++i) {
                                for (int j = i + 1; j < 4; ++j) {
                                    int o[2], n = 0;
                                    for (int c = 0; c < 4; ++c) {
                                        if (c != i && c != j) o[n++] = c;
                                    }
                                    const Vector3d a = P(vs[size_t(i)]), ev = P(vs[size_t(j)]) - a;
                                    const Vector3d n1 = ev.cross(P(vs[size_t(o[0])]) - a),
                                                   n2 = ev.cross(P(vs[size_t(o[1])]) - a);
                                    const double c = n1.dot(n2) / (n1.norm() * n2.norm());
                                    fd.leb_dihedral = std::min(
                                        fd.leb_dihedral,
                                        std::acos(std::clamp(c, -1., 1.)) * 180. / M_PI);
                                }
                            }
                        }
                    }
                    // The check: the pieces (the tets at a vertex the pass made) and St(s), then
                    // the other tets at the vertices of B.
                    std::set<size_t> pieces, others;
                    for (size_t v = v0; v < vert_capacity(); ++v) {
                        for (const size_t t : tids_at(v)) pieces.insert(t);
                    }
                    for (const size_t t : tids_at(s)) pieces.insert(t);
                    for (const T4& t4 : B) {
                        for (const size_t v : t4) {
                            for (const size_t t : tids_at(v)) {
                                if (!pieces.count(t)) others.insert(t);
                            }
                        }
                    }
                    const auto still = [&](const size_t t) {
                        return !forb_t(t) && fd_forb_face(t) && !fd_small_s(t);
                    };
                    // A face forbidden by the self clause alone (in O, not in Cl St_O(s)); 2D says
                    // why the argument does not cover it.
                    const auto self_only = [&](const size_t t) {
                        const T4 vs = sorted_tet(t);
                        for (const size_t v : vs) {
                            if (v != s && fd_forb_v(v) && allowed_vertex_k(k, v)) return true;
                        }
                        for (const E2& e : edges_of_tet(vs)) {
                            if (forb_e_any(e[0], e[1]) && allowed_edge_k(k, e[0], e[1]))
                                return true;
                        }
                        for (const F3& f : faces_of(vs)) {
                            if (forb_f_any(f) && allowed_face_k(k, f)) return true;
                        }
                        return false;
                    };
                    for (const size_t t : pieces) {
                        if (!still(t)) continue;
                        ++fd.left;
                        fd.left_self += self_only(t) ? 1 : 0;
                    }
                    for (const size_t t : others) fd.left_other += still(t) ? 1 : 0;
                    ++st.passes;
                } else if (gap_cut) {
                    // The gap cut (WMTK_GROW_GAP_CUT): each edge (s, w) of the breaking tets split
                    // at distance min(l_k / 2, |s w| / 2) from w. A breaking tet (s, x, y, z)
                    // whose forbidden faces lie in (x, y, z) leaves the piece (s, m_x, m_y, m_z):
                    // its faces off s lie in (s, w, w') or inside the tet, so it breaks (C) no
                    // more. The rest of the tet has its vertices within l_k / 2 of the plane of
                    // (x, y, z), so its tets' inside balls, inside that slab, are smaller than
                    // l_k and no take splits them again. A breaking tet with a forbidden edge or
                    // face at s keeps it in every piece at s, wherever its edges are cut, so no
                    // piece of it at s is ever in D(s); its edges at s are cut at
                    // min(l_k / 2, |s w| / 2) from s instead: its piece at s then lies in the
                    // ball of radius l_k / 2 about s, so its inside ball is smaller than l_k and
                    // (C) holds after one take. An edge of such a tet and of a tet whose forbidden
                    // faces lie in (x, y, z) takes the cut at s; the second tet's piece at s still
                    // has no forbidden face. Each edge is cut at a point of its own, so the tets
                    // sharing it agree. MEASURED, the derived pass (r2_sphere_convex c_in, no
                    // remeshing): 11234 tets split, 79% of them in their last halving (1-2 l_k),
                    // each halving 4-5 times as many as the one before: the pass refines the
                    // whole contact to l_k, where only the distance to it matters. MEASURED, the
                    // cut from w alone (same run): 1854 tets, 17 s against 142 s, but the round
                    // cap: 3 tets with a forbidden simplex at s lost 0.21 l_k a round (4.82 to
                    // 3.75 l_k in rounds 5-10), one restoring take per vertex a round. MEASURED,
                    // the 28 cases (runs3d_grow_12-14, s9all_off and s9all_on): all converge, but
                    // with remeshing the worst AMIPS of the last remesh rises from 35-95 to
                    // 5117-19350 in every case that restores (C): the cut at l_k / 2 from w
                    // leaves pieces next to w as thin as l_k / 2 and as wide as the tet
                    // (TOpsGrow2d.cpp traces the same in 2D).
                    std::set<size_t> ws, near_s;
                    for (size_t i = 0; i < br.tets.size(); ++i) {
                        for (const size_t w : br.tets[i]) {
                            if (w == s) continue;
                            ws.insert(w);
                            if (at_s[i]) near_s.insert(w);
                        }
                    }
                    // WMTK_GROW_SPACING (EXPERIMENTAL 12-15, 2D's rule): a cut closer than h to an
                    // alive take vertex is not made; the tets still breaking (C) after the cuts
                    // that were made get a centroid split, the derived pass's first step, which
                    // always passes (see the switch). Still one pass, as 2D's.
                    size_t cuts_made = 0, cuts_refused = 0, fallback = 0;
                    for (const size_t w : ws) {
                        const double len = (P(w) - P(s)).norm();
                        const double d = std::min(0.5 * l, 0.5 * len) / len;
                        const Rational from_s(near_s.count(w) ? d : 1.0 - d);
                        if (spacing &&
                            !sp_take_far(P(s) + from_s.to_double() * (P(w) - P(s)), size_t(-1))) {
                            ++cuts_refused;
                            continue;
                        }
                        split_mid(s, w, &from_s);
                        ++cuts_made;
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
        const Breaking left = breaking();
        st.left += left.size();
        st.left_diam = std::max(st.left_diam, left.diam / l);
        if (mode == TAKE_RESTORED && left.size() > 0) {
            ++st.no_take;
            return true;
        }
        // Contract, the metric cut. As 2D's: each edge of D(s) from s, not in O, whose far end is
        // past the level set, split where f_k crosses delta_k; after each cut, (C) checked (the
        // cut keeps it, PROVEN; a breaking simplex with size >= l_k throws).
        if (within(s)) {
            for (const size_t x : link(s)) {
                if (inO_e(s, x) || !ds_e(s, x) || within(x)) continue;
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
            for (const auto& sigma : cand) claim(sigma);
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
    // A front vertex: a vertex of O whose star holds a simplex in no band. As 2D's, with tets.
    const auto on_front = [&](const size_t v) {
        if (band_v(v) < 0) return false;
        for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
            if (band_t(tid) < 0) return true;
        }
        for (const F3& f : faces_at(v)) {
            if (band_f(f) < 0) return true;
        }
        for (const size_t u : link(v)) {
            if (band_e(v, u) < 0) return true;
        }
        return false;
    };
    // EXPERIMENTAL (env WMTK_GROW_CLAIM_FIRST=1), the claim-first round order. As 2D's.
    const bool claim_first = [] {
        const char* e = std::getenv("WMTK_GROW_CLAIM_FIRST");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-13 (env WMTK_GROW_REMESH=1), remeshing between rounds, as 2D's
    // (TOpsGrow2d.cpp at 135b33f27b, which says what each rule keeps and what measured it): a
    // round of R0 (queue1 = the front, queue2 empty), R1 (queue1 drained as the claim-first order
    // drains it, a vertex past the level set skipped), the exit check (R1 claimed and cut nothing
    // and queue2 is empty), R2 (each vertex of queue2 once, its pushes dropped) and R3, a remesh
    // of the whole mesh at the old loop's target length l s (TOpsLoop3d.cpp, t_ops_loop()): length
    // splits (R3a), length collapses (R3b), swaps (R3c) and one smoothing pass (R3d). One entry
    // only. 2D's options WMTK_GROW_SPLIT_FIRST and WMTK_GROW_REMESH_LOCAL are not ported.
    const auto env_on = [](const char* name) {
        const char* e = std::getenv(name);
        return e != nullptr && std::string(e) == "1";
    };
    const bool remesh = env_on("WMTK_GROW_REMESH");
    // EXPERIMENTAL 12-14, R3b's skip of tries that cannot change (r3b_collapse(), below): env
    // WMTK_GROW_R3B_SKIP=1 skips them; =check runs them all and counts the skips a try contradicts.
    const std::string r3b_skip_env = [] {
        const char* e = std::getenv("WMTK_GROW_R3B_SKIP");
        return e != nullptr ? std::string(e) : std::string();
    }();
    const bool r3b_skip = r3b_skip_env == "1", r3b_check = r3b_skip_env == "check";
    if (remesh && nb != 1)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: WMTK_GROW_REMESH takes one entry only");
    if (spacing && !remesh)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_SPACING needs WMTK_GROW_REMESH (its exit check)");
    if (fdist && !(remesh && spacing))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_FDIST needs WMTK_GROW_REMESH=1 and "
            "WMTK_GROW_SPACING=1 (its termination argument)");
    // 3D has no F-distance cut of its own (see the switch): the bisection restores (C).
    if (fdist && !fd_leb)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_FDIST needs WMTK_GROW_FDIST_LEB=1 in 3D (2D's "
            "F-distance cut is not ported; the bisection restores (C))");
    if (fd_leb && !fdist)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: WMTK_GROW_FDIST_LEB needs WMTK_GROW_FDIST=1");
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
    // R3's substructures. The domain wall: the faces with one tet (a tracked surface here,
    // untracked in the engine, as 2D's wall edges). O's: its faces in at most one tet of O (its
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
    // engine's link condition reads (m_t_ops_grow_sub). The tracked features: the order of a
    // simplex is 3 minus its feature's dimension, and a face is in it iff on a tracked surface.
    // O: an edge is of order 2 on O's one-dimensional part, else by how many faces of O's
    // substructure it is in (0: 0, 2: 1, else 2, TetMesh::get_order_of_edge()); a vertex of order
    // 3 on no edge of O (O's zero-dimensional part), else the engine's order from O's
    // substructure faces (TetMesh::compute_vertex_order(), through the hook), raised by the edges
    // of the one-dimensional part at it as the engine raises it by its feature edges (two: at
    // least 2; one or three and more: 3; TetOptimizerMesh::substructure_order_of_vertex()).
    using SubFn = std::function<size_t(int, const std::array<size_t, 3>&)>;
    const SubFn feature_sub = [&](const int dim, const std::array<size_t, 3>& x) -> size_t {
        if (dim == 2) return feature_dim[size_t(feature_f({{x[0], x[1], x[2]}}))] == 2 ? 1 : 0;
        const int d = dim == 1 ? feature_dim[size_t(feature_e(x[0], x[1]))]
                               : feature_dim[size_t(feature_v(x[0]))];
        return size_t(3 - d);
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
    struct Kept2 // the tracked features' answers and O's (R3b's tries)
    {
        SubKept f, o;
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
        size_t splits = 0, collapses = 0, passes = 0, short_left = 0, swaps = 0, face_swaps = 0;
        // R3b's refusals in its last pass (the edges still shorter than 4/5 l s, and why), per
        // direction tried, by the first guard that refuses in try_collapse()'s order: tracked
        // features (a tracked point; a vertex of a curve or a surface off it; the domain wall not
        // kept in its planes; a tracked curve edge outside its tube; the link condition of the
        // tracked features), O (a vertex of O on no edge of O; a vertex of O's substructure off it,
        // of order 3 in it, or where it is not kept (not straight, or a face neither kept in its
        // plane nor of O's boundary); a new front face off the tolerance band; the link condition
        // of O), the level set (b newly on the front off the level set; Rule V), geometry (a tet
        // flat or inverted; the worst AMIPS rising), and the engine's collapse itself (a stored
        // tracked face outside its envelope).
        size_t c_point = 0, c_off_feature = 0, c_bend = 0, c_tube = 0, c_feature_link = 0,
               c_o_alone = 0, c_off_o = 0, c_o_branch = 0, c_o_bend = 0, c_band = 0, c_o_link = 0,
               c_join = 0, c_rule_v = 0, c_flat = 0, c_amips = 0, c_engine = 0;
        size_t c_take = 0; // WMTK_GROW_SPACING: a would be a take vertex removed
        // R3c's refusals: the removed edge or face on a tracked surface or curve; tets of two
        // tracked features; in O's substructure; tets of two labels; the engine (its AMIPS rule,
        // an inverted tet, the new simplex already there).
        size_t s_tracked = 0, s_feature = 0, s_o = 0, s_label = 0, s_engine = 0;
        size_t c_after = 0; // front vertices breaking (C) with size >= l_k after R3
        // (C) kept: operations refused because a front vertex whose star they changed broke (C)
        // after them and not before: R3a split attempts, R3b collapses (last pass; c_C_all over
        // every pass), R3c swaps. c_stale: vertices whose (C) state as R3 kept it (brk_c)
        // disagrees with a fresh reading after R3 (must be 0).
        size_t c_C = 0, c_C_all = 0, s_C = 0, a_C = 0, c_stale = 0;
        // R3b's tries under WMTK_GROW_R3B_SKIP (r3b_collapse()): run, skipped, and the skips that
        // a try contradicted (check mode: the try collapsed, or another guard refused it).
        size_t b_tried = 0, b_skipped = 0, b_mismatch = 0;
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
        void take_refusals(const RemeshStats& o)
        {
            c_point = o.c_point;
            c_off_feature = o.c_off_feature;
            c_bend = o.c_bend;
            c_tube = o.c_tube;
            c_feature_link = o.c_feature_link;
            c_o_alone = o.c_o_alone;
            c_off_o = o.c_off_o;
            c_o_branch = o.c_o_branch;
            c_o_bend = o.c_o_bend;
            c_band = o.c_band;
            c_o_link = o.c_o_link;
            c_join = o.c_join;
            c_rule_v = o.c_rule_v;
            c_flat = o.c_flat;
            c_amips = o.c_amips;
            c_C = o.c_C;
            c_engine = o.c_engine;
            c_take = o.c_take;
        }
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
    const auto r3_begin = [&]() {
        assign_bands();
        brk_c.assign(vert_capacity(), 0);
        for (const Tuple& t : get_vertices()) brk_c[t.vid(*this)] = breaks_c(t.vid(*this)) ? 1 : 0;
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
            // WMTK_GROW_FDIST (EXPERIMENTAL 12-15, 2D's rule, the termination argument at its
            // switch): an R3b collapse, an R3c swap or an R3d move (fd_phase; not R3a's splits nor
            // the quality step's, which the spacing rules pack) is refused if a tet it makes is
            // allowed, has a forbidden face and is not small, by the tag permissions
            // (fd_tag_breaks()).
            if (fdist && fd_phase != 0) {
                for (const T4& t4 : r3_made) {
                    if (!fd_tag_breaks(tid_of(t4))) continue;
                    ++(fd_phase == 1 ? fd.ref_collapse : fd_phase == 2 ? fd.ref_swap : fd.ref_move);
                    memo_forget(r3_removed);
                    memo_forget(r3_made);
                    return false;
                }
            }
            std::vector<std::pair<size_t, char>> now;
            for (const size_t v : vs) {
                const char b = breaks_c(v) ? 1 : 0;
                if (b && (v >= brk_c.size() || !brk_c[v])) {
                    ++*r3_c_refused;
                    memo_forget(r3_removed);
                    memo_forget(r3_made);
                    return false;
                }
                now.push_back({v, b});
            }
            for (const auto& [v, b] : now) {
                if (v >= brk_c.size()) brk_c.resize(v + 1, 0);
                brk_c[v] = b;
            }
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
    // (split_edge_is_due()), at the exact midpoint (EdgeSplitMode::Midpoint: the split hooks carry
    // labels and tags). Returns the splits. As 2D's.
    const auto r3a_split = [&](RemeshStats& rs) {
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        r3_c_refused = &rs.a_C;
        r3_removed.clear();
        const size_t before = get_vertices().size();
        // WMTK_GROW_SPACING: every split here passes m_grow_spacing's test (see its declaration).
        m_grow_spacing.on = spacing;
        const size_t sp_refused0 = m_grow_spacing.refused, sep_m0 = vert_capacity();
        split_all_edges();
        for (size_t v = sep_m0; v < vert_capacity(); ++v) {
            if (tuple_from_vertex(v).is_valid(*this)) sep_note(v, 4);
        }
        m_grow_spacing.on = false;
        sp.a_refused += m_grow_spacing.refused - sp_refused0;
        return get_vertices().size() - before;
    };
    // R3b's collapse a -> b (b keeps its place), if every guard passes; rs counts the refusals.
    // As 2D's try_collapse(), one dimension up; each guard below names its 2D rule.
    const auto try_collapse = [&](const size_t a, const size_t b, RemeshStats& rs, Kept2& kept) {
        // 0. WMTK_GROW_SPACING (EXPERIMENTAL 12-15, 2D's R-del): a take vertex is never removed (b
        // -> a may still pass). Not one of WMTK_GROW_R3B_SKIP's guards (c_guard): a try it refuses
        // is always tried again.
        if (spacing && sp_is_take(a)) {
            ++rs.c_take;
            return false;
        }
        // 1. Tracked features held (2D: "that region cannot shrink, it has to be held"): a
        // tracked point is never removed; a vertex of a curve or of a surface only by a collapse
        // along it ((a, b) in a's feature; 2D: a curve vertex onto its neighbour on that curve).
        const int fa = feature_v(a);
        const int da = feature_dim[size_t(fa)];
        if (da == 0) {
            ++rs.c_point;
            return false;
        }
        if (da <= 2 && feature_e(a, b) != fa) {
            ++rs.c_off_feature;
            return false;
        }
        // The domain wall is in no envelope and stays exact: every wall face at a keeps its plane
        // with a renamed b (b in that plane, exactly). 2D: a wall vertex only where its two wall
        // edges are exactly collinear. A wall vertex on one plane of the box moves in it, one on
        // an edge of the box along it, a box vertex never.
        for (const F3& f : faces_at(a)) {
            if (std::find(f.begin(), f.end(), b) != f.end() || !wall_f(f)) continue;
            if (!coplanar(f, b)) {
                ++rs.c_bend;
                return false;
            }
        }
        // Each curve held to its tube (2D: the engine's after-check under m_t_ops_hold holds every
        // tracked edge the collapse leaves at b in the tubes of its curves): the engine's test,
        // tagged_edge_leaves_tube(), on every tagged edge (a, y) as the collapse leaves it, (b,
        // y). 3D's held collapse (m_t_ops_hold, below) holds the tracked faces alone: the old
        // loop's collapse keeps the curves' tags as bookkeeping (collapse_cache_features(),
        // rules off). An edge (b, y) that was there keeps its place and its tube.
        if (m_track_feature_edges) {
            for (const size_t y : link(a)) {
                if (y == b) continue;
                const FeatureEdgeAttributes& tags = m_feature_edge_attribute[eid_of(a, y)];
                if (tags.is_tagged() && tagged_edge_leaves_tube(tags, P(b), P(y)) != 0) {
                    ++rs.c_tube;
                    return false;
                }
            }
        }
        // EXPERIMENTAL 12-14 order (Uday 12-14): every guard reads the mesh and changes nothing, so
        // their order decides only which guard counts a refusal, never whether the collapse runs.
        // The cheap ones run first (1 without its link condition, 4, 2a, 3), the two link
        // conditions last (1, then 2). 2D keeps its order. MEASURED (r2_sphere_convex_c_in with
        // remeshing, round 1, R3b's last pass in the old order, per direction): 386k of 434k tries
        // passed 1's cheap guards and paid for the link condition of the tracked features; the
        // band then refused 135438, a flat tet 70780, the worst AMIPS 49026.
        // 4. Geometry, the old loop's: no tet the collapse makes inverted or flat (exact
        // orientation, is_inverted(); and get_quality() below MAX_ENERGY), and their worst AMIPS
        // no higher than the worst of the tets at a it replaces or removes.
        double worst_before = 0., worst_after = 0.;
        bool flat = false;
        for (const size_t t : tids_at(a)) {
            const T4 vs = oriented_tet_vids(t);
            worst_before = std::max(worst_before, get_quality(vs));
            if (std::find(vs.begin(), vs.end(), b) != vs.end()) continue;
            T4 ws = vs;
            for (size_t& w : ws) {
                if (w == a) w = b;
            }
            flat = flat || is_inverted(ws);
            worst_after = std::max(worst_after, get_quality(ws));
        }
        if (flat || worst_after >= MAX_ENERGY) {
            ++rs.c_flat;
            return false;
        }
        if (worst_after > worst_before) {
            ++rs.c_amips;
            return false;
        }
        // 2a. O's faces at a, held (from 2, below): each either keeps its plane with a renamed b,
        // or is a face of O's boundary whose new face lies in the band. A vertex on no face of O's
        // substructure (off O, on no edge of O, or of order 0 in it) has no such face, so the test
        // runs on every a as 2 ran it on a of order 1 or more.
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
                if (!in_band(g[0], g[1], g[2])) {
                    ++rs.c_band;
                    return false;
                }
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
        if (!link_ok_with(a, b, feature_sub, kept.f)) {
            ++rs.c_feature_link;
            return false;
        }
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
            if (!link_ok_with(a, b, o_sub, kept.o)) {
                ++rs.c_o_link;
                return false;
            }
        }
        r3_removed.clear(); // the engine's hook forgets their entries (memo_forget())
        for (const size_t t : tids_at(a)) r3_removed.push_back(tkey(oriented_tet_vids(t)));
        // The engine's collapse_edge() with the old loop's hooks (m_t_ops: the engine's
        // bookkeeping of the stored state, none of its rules, the labels carried and closed;
        // m_t_ops_hold: each stored tracked face it leaves at b inside its envelope); invariants()
        // refuses an inverted tet, then reads (C) (m_t_ops_grow_check).
        Tuple e = tuple_from_edge({{a, b}});
        if (e.vid(*this) != a) e = e.switch_vertex(*this); // the engine retires the tuple's vertex
        r3_made.clear();
        r3_c_refused = &rs.c_C;
        const size_t c_C0 = rs.c_C, fd0 = fd.ref_collapse;
        const bool t_ops_was = m_t_ops;
        m_t_ops = true;
        m_t_ops_hold.local() = 1;
        std::vector<Tuple> made;
        const bool done = collapse_edge(e, made);
        m_t_ops_hold.local() = 0;
        m_t_ops = t_ops_was;
        kept = Kept2(); // the mesh changed, or was rolled back
        if (!done) {
            memo_forget(r3_removed);
            memo_forget(r3_made);
        }
        r3_removed.clear();
        if (!done && rs.c_C == c_C0 && fd.ref_collapse == fd0) ++rs.c_engine;
        if (done) {
            sep_retire(a); // log only
            ++sp_since[1];
        }
        return done;
    };
    // R3b, length collapses, the old loop's gate and order: the edges shorter than 4/5 l s
    // (collapsing_l2), shortest first, each tried a -> b, then b -> a; passes until a pass
    // collapses none. As 2D's.
    //
    // EXPERIMENTAL 12-14 (WMTK_GROW_R3B_SKIP, above): an edge whose two tries an earlier pass
    // refused is tried again only if a collapse since then lies within 3 edges of one of its
    // ends; else each try counts the guard that refused it then. A try (a, b) reads simplices
    // within 3 edges of a or b:
    // - the features read a vertex's closed star (tracked_feature_v/e/f);
    // - the engine's substructure link condition reads the orders in Lk(a) and Lk(b);
    // - O's order of a vertex x (TetMesh::compute_vertex_order()) asks each neighbour w of x
    //   whether it is on O's substructure, which reads the tets at the faces at w;
    // - the level set and geometry guards read the stars of a, b and Lk(a, b);
    // - (C) reads the closed stars of the new tets' vertices, and brk_c at them.
    // A collapse x -> y changes only simplices at y (those at x go), brk_c only at the vertices
    // of the tets at y, and it shortens no distance except through y. So, by induction over the
    // collapses since the refusal, a try with both ends more than 3 edges from each y (in the
    // mesh after that collapse) reads what it read then and is refused by the same guard. The
    // collapses, their order and every count are then those of a run without the skip. Tet ids
    // differ: the engine never reuses the slots of a collapse it rolled back, so a skip changes
    // later ids, not their order. 2D does not skip (its R3b is not the cost).
    const std::array<size_t RemeshStats::*, 17> c_guard{
        {&RemeshStats::c_point,
         &RemeshStats::c_off_feature,
         &RemeshStats::c_bend,
         &RemeshStats::c_tube,
         &RemeshStats::c_feature_link,
         &RemeshStats::c_o_alone,
         &RemeshStats::c_off_o,
         &RemeshStats::c_o_branch,
         &RemeshStats::c_o_bend,
         &RemeshStats::c_band,
         &RemeshStats::c_o_link,
         &RemeshStats::c_join,
         &RemeshStats::c_rule_v,
         &RemeshStats::c_flat,
         &RemeshStats::c_amips,
         &RemeshStats::c_C,
         &RemeshStats::c_engine}};
    const auto guard_counts = [&](const RemeshStats& s) {
        std::array<size_t, 17> c;
        for (size_t i = 0; i < c.size(); ++i) c[i] = s.*c_guard[i];
        return c;
    };
    // The guard a refused try counted: the one count that rose, by 1 (else -1, not skipped).
    const auto guard_of = [&](const std::array<size_t, 17>& before, const RemeshStats& after) {
        int g = -1;
        for (size_t i = 0; i < c_guard.size(); ++i) {
            const size_t d = after.*c_guard[i] - before[i];
            if (d == 0) continue;
            if (d != 1 || g >= 0) return -1;
            g = int(i);
        }
        return g;
    };
    const auto r3b_collapse = [&](RemeshStats& rs) {
        struct Refused
        {
            size_t at; // the collapses done when both tries were refused
            std::array<int, 2> guard; // the guard of each, a -> b and b -> a
        };
        std::map<E2, Refused> refused;
        std::vector<size_t> touched(vert_capacity(), 0); // the last collapse within 3 edges
        size_t collapses = 0;
        const auto touch = [&](const size_t y) {
            std::vector<size_t> ring{y};
            touched[y] = collapses;
            for (int d = 0; d < 3; ++d) {
                std::vector<size_t> next;
                for (const size_t v : ring) {
                    for (const size_t u : get_one_ring_vids_for_vertex(v)) {
                        if (touched[u] == collapses) continue;
                        touched[u] = collapses;
                        next.push_back(u);
                    }
                }
                ring.swap(next);
            }
        };
        while (true) {
            RemeshStats pass;
            std::vector<std::pair<double, E2>> short_edges;
            for (const E2& ab : all_edges()) {
                const double sr = sizing(ab[0], ab[1]), l2 = (P(ab[0]) - P(ab[1])).squaredNorm();
                if (l2 < m_params.collapsing_l2 * sr * sr) short_edges.push_back({l2, ab});
            }
            std::sort(short_edges.begin(), short_edges.end());
            size_t done = 0;
            Kept2 kept;
            for (const auto& [l2, ab] : short_edges) {
                const auto old = refused.find(ab);
                const bool same = (r3b_skip || r3b_check) && old != refused.end() &&
                                  touched[ab[0]] <= old->second.at &&
                                  touched[ab[1]] <= old->second.at;
                if (same && r3b_skip) {
                    for (const int g : old->second.guard) ++(pass.*c_guard[size_t(g)]);
                    pass.b_skipped += 2;
                    continue;
                }
                std::array<int, 2> guard{{-1, -1}};
                bool collapsed = false;
                for (int dir = 0; dir < 2; ++dir) {
                    const size_t a = ab[size_t(dir)], b = ab[size_t(1 - dir)];
                    if (!tuple_from_vertex(a).is_valid(*this) ||
                        !tuple_from_vertex(b).is_valid(*this) ||
                        get_incident_tids_for_edge(a, b).empty())
                        break;
                    const auto before = guard_counts(pass);
                    ++pass.b_tried;
                    if (try_collapse(a, b, pass, kept)) {
                        ++done;
                        collapsed = true;
                        if (r3b_skip || r3b_check) {
                            ++collapses;
                            touch(b);
                        }
                        break;
                    }
                    guard[size_t(dir)] = guard_of(before, pass);
                }
                if (same && (collapsed || guard != old->second.guard)) ++pass.b_mismatch;
                if ((r3b_skip || r3b_check) && !collapsed && guard[0] >= 0 && guard[1] >= 0)
                    refused[ab] = {collapses, guard};
            }
            ++rs.passes;
            rs.collapses += done;
            rs.c_C_all += pass.c_C;
            rs.b_tried += pass.b_tried;
            rs.b_skipped += pass.b_skipped;
            rs.b_mismatch += pass.b_mismatch;
            if (done == 0) {
                rs.take_refusals(pass);
                rs.short_left = short_edges.size();
                return;
            }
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
        m_grow_spacing.on = true;
        for (const auto& [q, t4] : bad) {
            if (!alive_tet(t4).has_value()) continue;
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
                for (size_t v = m0; v < vert_capacity(); ++v) {
                    if (tuple_from_vertex(v).is_valid(*this)) sep_note(v, 5);
                }
            } else if (m_grow_spacing.refused > refused0) {
                ++sp.q_refused;
            } else if (sp.q_C == c0) {
                ++sp.q_engine;
            }
        }
        m_grow_spacing.on = false;
        sp.q_bad_after += bad_tets().size();
        sp_q_last = sp.q_split;
    };
    // R3c's swap removing the edge (a, b) (3-2, 4-4 or 5-6 by its ring of tets) or the face f
    // (2-3), if every guard passes: the removed simplices on no tracked surface or curve (the
    // domain wall included) and the tets of one tracked feature (2D: never an edge of a tracked
    // curve, both triangles in one feature); none of them in O's substructure (2D: never an edge
    // of O's boundary or one-dimensional part); the tets of one label, so the new simplices,
    // which close_labels() labels from the tets, keep O and I. Through the engine's swaps
    // (TetMesh::swap_edge(), swap_edge_44(), swap_edge_56(), swap_face()) under TetWild's rules
    // (its AMIPS rule: the worst AMIPS of the new tets strictly below the old ones'; an inverted
    // new tet or an existing new simplex refused), the stored quality refreshed first, as the old
    // loop runs them. 2D tests its AMIPS rule itself on the two new triangles; 3D's 4-4 and 5-6
    // choose among several, which the engine's rule does.
    const auto try_swap = [&](const std::vector<size_t>& ring,
                              const bool removed_ok,
                              const Tuple& t,
                              const int kind,
                              RemeshStats& rs) {
        if (!removed_ok) {
            ++rs.s_tracked;
            return false;
        }
        for (const size_t r : ring) {
            if (feature_t(r) != feature_t(ring[0])) {
                ++rs.s_feature;
                return false;
            }
        }
        for (const size_t r : ring) {
            if (m_tet_attribute[r].label != m_tet_attribute[ring[0]].label) {
                ++rs.s_label;
                return false;
            }
        }
        r3_removed.clear();
        for (const size_t r : ring) {
            r3_removed.push_back(sorted_tet(r));
            m_tet_attribute[r].m_quality = get_quality(tuple_from_tet(r));
        }
        r3_made.clear();
        r3_c_refused = &rs.s_C;
        const size_t s_C0 = rs.s_C, fd0 = fd.ref_swap;
        const OpRules saved_rules = m_op_rules;
        m_op_rules = OpRules::TetWild;
        std::vector<Tuple> made;
        const bool done = kind == 3   ? swap_edge(t, made)
                          : kind == 4 ? swap_edge_44(t, made)
                          : kind == 5 ? swap_edge_56(t, made)
                                      : swap_face(t, made);
        m_op_rules = saved_rules;
        if (!done) {
            memo_forget(r3_removed);
            memo_forget(r3_made);
        }
        r3_removed.clear();
        if (!done && rs.s_C == s_C0 && fd.ref_swap == fd0) ++rs.s_engine;
        return done;
    };
    // R3c, swaps: one pass over the edges, longest first (2D's), then one pass over the faces,
    // each by its longest edge, longest first (the old loop's swap_all_edges_all() and
    // swap_all_faces(); a face swap has no 2D counterpart).
    const auto r3c_swap = [&](RemeshStats& rs) {
        std::vector<std::pair<double, E2>> es;
        for (const E2& ab : all_edges()) es.push_back({(P(ab[0]) - P(ab[1])).squaredNorm(), ab});
        std::sort(es.begin(), es.end(), [](const auto& x, const auto& y) {
            return x.first != y.first ? x.first > y.first : x.second < y.second;
        });
        for (const auto& [l2, ab] : es) {
            const size_t a = ab[0], b = ab[1];
            if (!tuple_from_vertex(a).is_valid(*this) || !tuple_from_vertex(b).is_valid(*this))
                continue;
            const std::vector<size_t> ring = tids_at_edge(a, b);
            if (ring.size() < 3 || ring.size() > 5) continue;
            const bool removed_ok = feature_dim[size_t(feature_e(a, b))] == 3;
            if (removed_ok && o_order_e(a, b) != 0) {
                ++rs.s_o;
                continue;
            }
            rs.swaps +=
                try_swap(ring, removed_ok, tuple_from_edge({{a, b}}), int(ring.size()), rs) ? 1 : 0;
        }
        std::vector<std::pair<double, F3>> fs;
        for (const F3& f : all_faces()) {
            double l2 = 0;
            for (const auto& [x, y] : edges_of_face(f))
                l2 = std::max(l2, (P(x) - P(y)).squaredNorm());
            fs.push_back({l2, f});
        }
        std::sort(fs.begin(), fs.end(), [](const auto& x, const auto& y) {
            return x.first != y.first ? x.first > y.first : x.second < y.second;
        });
        for (const auto& [l2, f] : fs) {
            if (!try_tuple_from_face(f).has_value()) continue;
            const std::vector<size_t> ring = tids_at_face(f);
            if (ring.size() != 2) continue;
            const bool removed_ok = feature_dim[size_t(feature_f(f))] == 3;
            if (removed_ok && o_face(f)) {
                ++rs.s_o;
                continue;
            }
            rs.face_swaps +=
                try_swap(ring, removed_ok, std::get<0>(tuple_from_face(f)), 2, rs) ? 1 : 0;
        }
    };
    // R3d, one smoothing pass, the old loop's (t_ops_loop(), smoothing): the engine's pass
    // (smooth_all_vertices(1)) under TetWild's rules, AMIPS, the stored quality refreshed first,
    // the frames off, m_t_ops on as around the collapses. The vertex rules read the grow loop's O
    // (on_front(), the labels) through m_t_ops_grow_smooth_role and m_t_ops_grow_side_ok, not the
    // loop's cell-label sides, as 2D's (which says what measured each):
    //  - the domain wall and the tracked points frozen; a vertex of a tracked curve or surface
    //    moves by the engine's held move, inside its tube or envelope, as in the old loop;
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
    const auto r3d_smooth = [&](RemeshStats& rs) {
        const double t0 = elapsed();
        std::vector<Vector3d> sep_was; // log only: the inserted vertices' places before the pass
        if (sep_log && sep_n0 != size_t(-1)) {
            sep_was.resize(sep_kind.size());
            for (size_t i = 0; i < sep_kind.size(); ++i) {
                if (sep_kind[i] >= 0) sep_was[i] = P(sep_n0 + i);
            }
        }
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
            bool wall = !m_vertex_attribute[v].on_bbox_faces.empty();
            for (const F3& f : faces_at(v)) wall = wall || wall_f(f);
            const int fd = feature_dim[size_t(feature_v(v))];
            if (wall) {
                ++rs.d_wall;
            } else if (fd == 0) {
                ++rs.d_point;
            } else if (on_front(v)) {
                if (fd <= 2) {
                    ++rs.d_front_feature;
                } else if (!on_level_set(v)) {
                    ++rs.d_front_off;
                } else {
                    role[v] = 2;
                    if (!front_in_band(v, P(v))) {
                        pre_out[v] = 1;
                        ++rs.d_band_pre;
                    }
                }
            } else {
                role[v] = 1;
                side[v] = inO_v(v) ? 1 : 2;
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
        m_t_ops_grow_smooth_role = [&](const size_t v) {
            sp_cur = v;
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
        smooth_all_vertices(1);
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
            const int fd = feature_dim[size_t(feature_v(v))];
            rs.d_moved_feature += fd == 1 || fd == 2;
            rs.d_moved_point += fd == 0;
        }
        rs.d_off_after = front_off();
        for (size_t i = 0; i < sep_was.size(); ++i) { // log only
            if (sep_kind[i] < 0 || P(sep_n0 + i) == sep_was[i]) continue;
            const double d = sep_nearest(sep_n0 + i, sep_n0 + sep_kind.size());
            sep_add(sep_moved_round, d);
            sep_add(sep_moved_total, d);
        }
        rs.t_smooth = elapsed() - t0;
        logger().info(
            "\t[grow] round {} (WMTK_GROW_REMESH, R3d): one smoothing pass, vertices moved {}, of "
            "them on the front {}, on a tracked curve or surface {}, tracked points {} (must be "
            "0); frozen: the domain wall {}, tracked points {}, front vertices on a curve or a "
            "surface {}, front vertices off the level set by more than tol {}; refused: the side "
            "of the level set {}, a front vertex newly breaking (C) {}, a front face further "
            "outside delta +- tol than before the slide (change G') {} positions, the sliding "
            "vertices it left in place {} (of them with a front face outside delta +- tol where "
            "the pass started {}; such sliding vertices {}); the engine (its counts include the "
            "level-set slide's inner solves): accepted {}, pre-inverted {}, envelope {}, inverted "
            "{}, quality {}; front vertices off the level set by more than tol {} -> {}; R3d "
            "{:.3f} s",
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
    const auto remesh_r3 = [&](RemeshStats& rs) {
        r3_begin();
        rs.q_start = worst_amips();
        double t0 = elapsed();
        rs.splits = r3a_split(rs);
        rs.t_a = elapsed() - t0;
        rs.q_a = worst_amips();
        t0 = elapsed();
        // fd_phase: which operations WMTK_GROW_FDIST's test in m_t_ops_grow_check reads.
        fd_phase = 1;
        r3b_collapse(rs);
        fd_phase = 0;
        rs.t_b = elapsed() - t0;
        rs.q_b = worst_amips();
        if (spacing) r3q_quality();
        t0 = elapsed();
        fd_phase = 2;
        r3c_swap(rs);
        fd_phase = 0;
        rs.t_c = elapsed() - t0;
        rs.q_c = worst_amips();
        fd_phase = 3;
        r3d_smooth(rs);
        fd_phase = 0;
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
    int sep_r = 0; // log only: the round whose counts are not yet printed
    for (round = 1; round <= max_rounds; ++round) {
        if (sep_on) {
            if (sep_log && sep_r > 0) sep_report(sep_r, false);
            if (round == 1) sep_n0 = vert_capacity();
            sep_r = round;
        }
        const double t_round = elapsed();
        // WMTK_GROW_REMESH: the round's R3 counts; R1 claimed and cut nothing with queue2 empty.
        RemeshStats rs;
        sp = {};
        fd = {};
        bool r1_quiet = false;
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
        if (!claim_first && !remesh)
            for (const FrontV& x : F) remaining.push_back(x.v);
        std::vector<size_t> claimed_vs;
        size_t q1_takes = 0, q1_after_q2 = 0, q2_takes = 0, cf_again = 0;
        std::set<size_t> q2_pushed, q2_no_restore;
        if (claim_first || remesh) {
            using Key = std::tuple<double, int, double, size_t>;
            const auto key = [&](const size_t v) {
                const int k = band_v(v);
                const double f = dist_k(k, P(v));
                return Key{f / deltas[size_t(k)], k, f, v};
            };
            std::set<Key> queue1, queue2;
            std::set<size_t> restored;
            for (const FrontV& x : F) queue1.insert(key(x.v));
            const auto after_take = [&](const size_t s, const size_t splits0) {
                ++batches;
                stopped = !positively_oriented(round, batches);
                if (claimed_vs.empty() && st.splits() == splits0) return;
                for (const size_t v : link(s)) {
                    if (band_v(v) < 0) continue;
                    queue2.erase(key(v));
                    queue1.insert(key(v));
                }
            };
            const auto take_no_split = [&](const size_t s) {
                claimed_vs.clear();
                const size_t splits0 = st.splits();
                if (!take(s, st, TAKE_NO_SPLIT, claimed_vs)) return false;
                if (q2_pushed.count(s)) q2_no_restore.insert(s);
                after_take(s, splits0);
                return true;
            };
            size_t q1_pops = 0;
            const auto drain = [&]() {
                while (!queue1.empty() && !stopped) {
                    if (++q1_pops > 100 * vert_capacity()) {
                        logger().error(
                            "\t[grow] round {} (WMTK_GROW_CLAIM_FIRST): queue1 popped {} times, "
                            "more than 100 x the {} vertices: stopping the run (queue1 cycles)",
                            round,
                            q1_pops,
                            vert_capacity());
                        stopped = cycled = true;
                        break;
                    }
                    const size_t s = std::get<3>(*queue1.begin());
                    queue1.erase(queue1.begin());
                    if (!on_front(s)) continue;
                    if (remesh && !within_k(band_v(s), s)) continue; // R1: past the level set
                    if (take_no_split(s)) {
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
            // WMTK_GROW_REMESH: the exit check, then R2 (each vertex of queue2 once, as below,
            // without draining queue1 between them; its pushes dropped) and R3. As 2D's.
            // WMTK_GROW_SPACING (EXPERIMENTAL 12-15, 2D's rule, which gives the argument): quiet
            // also needs the last quality step (R3 of the round before) to have split nothing.
            if (remesh) {
                r1_quiet = st.n_claimed == 0 && st.cuts == 0 && queue2.empty() &&
                           (!spacing || sp_q_last == 0);
                // WMTK_GROW_SPACING, EXPERIMENTAL 12-15 (2D's, ec518cee6c, which gives the
                // measurement): at the first quiet check every take mark is dropped and the round
                // goes on with R2 and R3, so R3b may collapse the vertices the takes inserted; the
                // loop then ends at its next quiet check. Once only: from here the loop is the
                // same loop on the mesh as it is, so the termination argument holds again.
                if (spacing && r1_quiet && !sp_released && !stopped) {
                    sp_released = true;
                    sp_free_below = vert_capacity();
                    logger().info(
                        "\t[grow] round {} (WMTK_GROW_SPACING): first quiet check, take marks "
                        "dropped {}; R2 and R3 run",
                        round,
                        sp_take.size());
                    sp_take.clear();
                    r1_quiet = false;
                }
                if (spacing) {
                    sp_at_check = sp_since;
                    sp_since = {};
                }
                if (!r1_quiet && !stopped) {
                    const std::vector<Key> q2(queue2.begin(), queue2.end());
                    for (const Key& q : q2) {
                        if (stopped) break;
                        const size_t s = std::get<3>(q);
                        if (!on_front(s)) continue;
                        if (!take_no_split(s)) {
                            claimed_vs.clear();
                            const size_t splits0 = st.splits();
                            take(s, st, TAKE_RESTORED, claimed_vs);
                            restored.insert(s);
                            ++q2_takes;
                            after_take(s, splits0);
                        }
                    }
                    queue1.clear();
                    queue2.clear();
                }
                if (!r1_quiet && !stopped) {
                    const double t0 = elapsed();
                    remesh_r3(rs);
                    t_r3 = elapsed() - t0;
                }
            }
            while (!remesh && !queue2.empty() && !stopped) {
                const size_t s = std::get<3>(*queue2.begin());
                queue2.erase(queue2.begin());
                if (!on_front(s)) continue;
                if (!take_no_split(s)) {
                    claimed_vs.clear();
                    const size_t splits0 = st.splits();
                    take(s, st, TAKE_RESTORED, claimed_vs);
                    restored.insert(s);
                    ++q2_takes;
                    after_take(s, splits0);
                }
                drain();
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
        if (claim_first || remesh) {
            logger().info(
                "\t[grow] round {} ({}): takes from queue1 {}, of them after a "
                "take from queue2 {}; vertices pushed to queue2 {}, of them later took without "
                "restoring {}; restoring takes {}, restoring passes {}, takes not run because a "
                "simplex still broke (C) with size >= l_k after the pass {}; vertices breaking "
                "(C) again after their own restoring take (wait for the next round) {}",
                round,
                remesh ? "WMTK_GROW_REMESH, R1 and R2" : "WMTK_GROW_CLAIM_FIRST",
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
                "\t[grow] round {} (WMTK_GROW_REMESH, R3): {}R3a length splits {}, split attempts "
                "refused for a front vertex newly breaking (C) {}; R3b length collapses {} in {} "
                "passes, edges still shorter than 4/5 l s {}, refused in the last pass (per "
                "direction): tracked point {}, vertex of a curve or a surface off it {}, wall "
                "vertex whose wall faces would leave their planes {}, tracked curve edge outside "
                "its tube {}, link condition of the tracked features {}, vertex of O on no edge of "
                "O {}, vertex of O's substructure off it {}, at a point of it {}, where it would "
                "not be kept {}, a new front face off the tolerance band {}, link condition of O "
                "{}, b newly on the front off the level set {}, Rule V {}, a tet flat or inverted "
                "{}, the worst AMIPS rising {}, a front vertex newly breaking (C) {} (over all "
                "passes {}), the engine (a stored tracked face outside its envelope) {}; R3c swaps "
                "of edges {}, of faces {}, refused: the removed simplex on a tracked surface or "
                "curve {}, two tracked features {}, in O's substructure {}, two labels {}, a front "
                "vertex newly breaking (C) {}, the engine {}; front vertices breaking (C) with "
                "size >= l_k after R3 {}; vertices whose (C) state as R3 kept it disagrees with a "
                "fresh reading {} (must be 0); tracked curve edges, the wall left out, {}, tracked "
                "surface faces, the wall left out, {}, not tested by the held collapse {}{}; worst "
                "AMIPS where R3 starts {:.4g}, after R3a {:.4g}, after R3b {:.4g}, after R3c "
                "{:.4g}; {}; R3 {:.3f} s, R3a {:.3f} s, R3b {:.3f} s, R3c {:.3f} s",
                round,
                r1_quiet
                    ? "R1 claimed and cut nothing, queue2 empty: converged, R2 and R3 not run; "
                    : "",
                rs.splits,
                rs.a_C,
                rs.collapses,
                rs.passes,
                rs.short_left,
                rs.c_point,
                rs.c_off_feature,
                rs.c_bend,
                rs.c_tube,
                rs.c_feature_link,
                rs.c_o_alone,
                rs.c_off_o,
                rs.c_o_branch,
                rs.c_o_bend,
                rs.c_band,
                rs.c_o_link,
                rs.c_join,
                rs.c_rule_v,
                rs.c_flat,
                rs.c_amips,
                rs.c_C,
                rs.c_C_all,
                rs.c_engine,
                rs.swaps,
                rs.face_swaps,
                rs.s_tracked,
                rs.s_feature,
                rs.s_o,
                rs.s_label,
                rs.s_C,
                rs.s_engine,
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
            if (fdist) {
                // N: over the whole mesh, by the tag permissions (fd_tag_breaks()); the round's
                // counts read before it.
                const FdistStats f0 = fd;
                size_t n_breaking = 0;
                for (const size_t tid : all_tids()) n_breaking += fd_tag_breaks(tid) ? 1 : 0;
                logger().info(
                    "\t[grow] round {} (WMTK_GROW_FDIST): F-distance passes {}; tets they restore "
                    "{} (breaking (C) in St(s) {}, added by the closure {}); left after a pass, "
                    "not small with a forbidden face: pieces and St(s) {}, of them with a face "
                    "forbidden by the self clause alone {} (the rest must be 0), other tets at the "
                    "vertices of B {} (log only); smallness certificates {}, of them not small for "
                    "a region at the resolution limit (l_k / 64) {}; R3 operations refused for a "
                    "tet not small with a forbidden face: collapses {}, swaps {}, moves {}; N "
                    "(tets allowed, with a forbidden face, not small; tag permissions) at the end "
                    "of the round {}",
                    round,
                    st.passes,
                    f0.b_st + f0.b_closure,
                    f0.b_st,
                    f0.b_closure,
                    f0.left,
                    f0.left_self,
                    f0.left_other,
                    f0.certs,
                    f0.res_limited,
                    f0.ref_collapse,
                    f0.ref_swap,
                    f0.ref_move,
                    n_breaking);
                if (fd_leb) {
                    logger().info(
                        "\t[grow] round {} (WMTK_GROW_FDIST_LEB): bisections {}, of them of "
                        "forbidden edges {}; the tets at the vertices the passes made, as each "
                        "pass left them (log only): worst AMIPS {:.4g}, smallest dihedral angle "
                        "{:.3g} degrees",
                        round,
                        f0.leb,
                        f0.leb_forb,
                        f0.leb_amips,
                        f0.leb_dihedral);
                }
            }
            if (r3b_skip || r3b_check)
                logger().info(
                    "\t[grow] round {} (WMTK_GROW_R3B_SKIP={}): R3b tries run {}, skipped {}; "
                    "skips a try contradicted {} (must be 0)",
                    round,
                    r3b_skip_env,
                    rs.b_tried,
                    rs.b_skipped,
                    rs.b_mismatch);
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
        // after R1 (WMTK_GROW_SPACING: with the last quality step's splits, see it).
        if (remesh ? r1_quiet : st.n_claimed == 0 && st.splits() == 0) {
            converged = true;
            break;
        }
    }
    if (sep_log && sep_r > 0) {
        sep_report(sep_r, false);
        sep_report(0, true);
    }
    logger().info(
        "\t[grow] {} after {} rounds; total {:.3f} s",
        converged ? "converged"
        : cycled  ? "STOPPED (claim-first: queue1 cycles)"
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
        "\t[grow] restoring (C) over the run (EXPERIMENTAL 12-14, log only; {}): breaking tets "
        "restored {}, with a face the config forbids {}, with a face only the band's "
        "no-self-contact rule forbids {}, with a forbidden edge or face at s {}; by size [1, 2) "
        "l_k {}, [2, 4) {}, [4, 8) {}, [8, 16) {}, >= 16 l_k {}",
        gap_cut ? "the gap cut, WMTK_GROW_GAP_CUT=1" : "the derived pass",
        pass_why.by_config + pass_why.self_only,
        pass_why.by_config,
        pass_why.self_only,
        pass_why.at_s,
        pass_why.by_size[0],
        pass_why.by_size[1],
        pass_why.by_size[2],
        pass_why.by_size[3],
        pass_why.by_size[4]);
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
