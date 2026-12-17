#include "TopoOffsetTriMesh.h"

#include <wmtk/utils/AMIPS2D.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <set>
#include <tuple>
#include <vector>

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

// EXPERIMENTAL_t_ops_grow: the growth loop of offset-runs/loop_v01_cpp_2026-12-06/vertex_take/
// DESIGN.md (D relative to the take at s, agreed with Uday 12-12; precondition (C), agreed 12-13,
// PRECONDITION_C.md; termination open). Remeshing is out of this loop. Each rule below is
// labelled framework (topology, fullness, tags) or contract (f, delta, distances).
//
// Terms (DESIGN.md's table): O = the band's simplices, I = where it starts (the input complex).
// St(s) = the simplices that contain s; Cl St(s) = St(s) and their faces; Cl St_O(s) = the
// simplices of O containing s, and their faces. Forbidden / allowed: per simplex, for the take at
// s. D(s), D'(s) = the largest subcomplexes of allowed and of forbidden simplices in Cl St(s).
// Breaks (C) = an allowed simplex of St(s) with a forbidden face, so not in D(s). Gray = a simplex
// with allowed and forbidden vertices. f_k, delta_k = the contract's metric and its target; l_k =
// the guard of (C), EXPERIMENTAL_t_ops_growth_termination_len (one absolute length for every band):
// a simplex smaller than l_k (diameter, its longest edge, < l_k) need not satisfy (C).
//
// Membership in O is per simplex: the vertex, edge and face labels, 1 on I, 2 on the rest of O,
// 0 off O. Every split carries a simplex's label to its pieces (the marching split hooks,
// EdgeSplittingTri.cpp) and its tags (a face's region tags go to its pieces, an edge's curve tags
// to its halves, a split's new interior edge has none, a new vertex is no input point), so a new
// simplex takes the membership in O and the permission of the simplex it splits.
void TopoOffsetTriMesh::t_ops_grow()
{
    // No direction (Uday 12-13: "inward, outward don't mean much too, it should all be decided by
    // contact conditions"): I is what the selection names, a tag expression or tracked features
    // (label_input_complex()), and the side the band grows into is the forbidden features' alone.
    // A region's boundary as I: select its curves, e.g. "curve ambient | tag_0".
    using Direction = Parameters::Offset::Direction;
    const size_t nb = m_offset_params.offsets.size();
    for (size_t k = 0; k < nb; ++k) {
        if (m_offset_params.direction(k) != Direction::Out) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: no direction; select a region's boundary curves as "
                "tracked features and forbid the side not to grow into");
        }
    }
    // Keys of the 12-12 rules, which no loop runs now; 3D refuses them too (TOpsGrow3d.cpp).
    if (m_offset_params.t_ops_grow_subcomplex || m_offset_params.t_ops_grow_no_refusals ||
        m_offset_params.t_ops_grow_claim_joinable || m_offset_params.t_ops_grow_ids_descending ||
        m_offset_params.t_ops_grow_split_unjoinable_notches) {
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow in 2D: _subcomplex, _no_refusals, _claim_joinable, "
            "_ids_descending and _split_unjoinable_notches are 3D only");
    }
    if (!m_band_exact)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the band integral is not built");
    // Batches are built and run serially, so the result does not depend on the thread count.
    if (NUM_THREADS != 0) log_and_throw_error("EXPERIMENTAL_t_ops_grow: num_threads 0 only");
    const auto t_start = std::chrono::steady_clock::now();
    const auto elapsed = [&]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    };
    const double delta = region_delta(-1);
    const std::shared_ptr<const ExactBandIntegral2D>& bx = band_exact_for(-1);
    // Contract, the metric: f = the exact distance to I, read at vertices and traced along an
    // edge. "f <= delta" is read with the trace's own tolerance (sphere_trace_tol(), the loop's
    // inside_or_on()): a cut vertex lies within tol of the level set, in doubles either side.
    const double tol = sphere_trace_tol(delta);
    const auto P = [&](const size_t v) -> const Vector2d& { return m_vertex_attribute[v].m_posf; };
    const auto dist = [&](const size_t v) { return bx->distance(P(v)); };
    // l_k: EXPERIMENTAL_t_ops_growth_termination_len, explicit and separate from the trace's
    // tolerance (Uday 12-13; before, l_k was the tolerance: at sphere_trace_target_rel_tol 0.1
    // every front vertex facing allowed space ended in [0.90, 1.10] delta, 64/64 page cases).
    const double l_term = m_offset_params.t_ops_growth_termination_len;
    if (!(l_term > 0.))
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: EXPERIMENTAL_t_ops_growth_termination_len must be set (> 0)");
    // EXPERIMENTAL 12-14 (env WMTK_GROW_SPACING=1, with WMTK_GROW_REMESH; Uday 12-14, vertex_take/
    // TERMINATION_QUALITY_PROPOSAL_12-14.md, sections 3 and 4): rules under which the loop
    // provably ends. A take vertex (inserted by a take: a metric cut, a gap cut, a derived pass's
    // centroid or edge midpoint) is inserted only >= h from every alive take vertex, R3b never
    // removes one, and R3d never moves one to < h from another: they stay pairwise >= h apart in
    // the bounded domain (a packing bound), so there are finitely many. A remesh vertex (R3a, the
    // quality step) is inserted only >= h from every point where a remesh insertion ever happened
    // (m_grow_spacing): finitely many too. Collapses are bounded by the insertions plus the input
    // vertices; between two changes of the vertex set the claims are bounded by the simplices
    // (no step takes a simplex out of O). So the loop reaches an exit check with no insertion, no
    // collapse and no claim since the previous one, and the exit check (below) holds there.
    // h = c l_k, c = min(1/3, tol_k / l_k): a centroid of a triangle of size >= l_k lies >= l_k / 3
    // from its boundary, so the derived pass's centroids always pass; h <= tol_k makes "no metric
    // cut within h of s" leave s within tol of the level set. Off, the loop is as before.
    // EXPERIMENTAL 12-15 night (Uday: "We need this guarantee on the result that the amips < stop
    // energy"): WMTK_GROW_QUALITY_EXIT=1, a check is quiet only if no triangle has AMIPS above
    // stop_energy as well; the take marks are still dropped at the first check that is quiet
    // otherwise. A run that cannot get every triangle under stop_energy ends at max_rounds, not
    // converged. MEASURED (runs_12-15/elast64/qgap, before): 7 of 64 converged with a triangle
    // above stop_energy, every quality split there refused by the remesh separation test, all 21
    // such triangles caps (an angle of 147 to 180 degrees) outside O.
    const bool quality_exit = [] {
        const char* e = std::getenv("WMTK_GROW_QUALITY_EXIT");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-15 night (Uday: "Use TriWild's rule"): WMTK_GROW_COLLAPSE_TRIWILD=1, R3b
    // accepts a collapse whose new triangles have worst AMIPS <= max(stop_energy, the worst of
    // a's star before), TriWild's and TetWild's rule (TriOptimizerMesh::collapse_quality_allowed),
    // in place of "no higher than the worst before". MEASURED (runs_12-15/nfbis64/dd_d, round 3,
    // last pass): 3711 edges shorter than 4/5 l s left, almost all in the F-bisection strip along
    // the forbidden curve; 3633 of the 7418 directions passed every other guard and were refused
    // only by the worst AMIPS rising. stop_energy still bounds every triangle a collapse makes.
    const bool collapse_triwild = [] {
        const char* e = std::getenv("WMTK_GROW_COLLAPSE_TRIWILD");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-15 night (Uday: "Add TriWild's length limit"):
    // WMTK_GROW_COLLAPSE_LIMIT_LEN=1,
    // R3b refuses a collapse that leaves an edge longer than 4/3 of its target, TriWild's
    // limit_collapse_length (TriOptimizerMesh::collapse_leaves_long_edge(), the R3a split test's
    // bound). MEASURED (runs_12-15/lgm/dd_d, TriWild's AMIPS rule): edges >= 4/3 l s after R3a 0
    // every round, after R3b 110-185 (15-43 under the old AMIPS rule), split again by the next
    // round's R3a: about 120 splits and 120 collapses a round from round 3, each such round
    // claiming 1-4 simplices, 4 -> 7 rounds.
    const bool collapse_limit_len = [] {
        const char* e = std::getenv("WMTK_GROW_COLLAPSE_LIMIT_LEN");
        return e != nullptr && std::string(e) == "1";
    }();
    const bool spacing = [] {
        const char* e = std::getenv("WMTK_GROW_SPACING");
        return e != nullptr && std::string(e) == "1";
    }();
    double sp_h = 0; // h, set with the bands' tolerances (below)
    std::vector<size_t> sp_take; // the take vertices, in insertion order (none is ever removed)
    // The take marks dropped once, at the first quiet exit check (see it): ids below
    // sp_free_below are no take vertices.
    bool sp_released = false;
    size_t sp_free_below = 0;
    // Log only, since the last exit check: live insertions (every kind, from the hooks;
    // vert_capacity() also grows on a refused engine split), collapses, claims. At_check: the
    // counts at the check. The exit check does not read them (see it).
    std::array<size_t, 3> sp_since{}, sp_at_check{};
    // An inserted vertex is one a step adds after the round loop starts: its id is >= sep_n0 (the
    // engine hands vertex slots out by a counter and reuses none before consolidate_mesh(),
    // SlotPool.hpp). Its kind: 0 a metric cut, 1 a centroid, 2 an edge midpoint, 3 a gap cut, 4
    // an R3a split, 5 a quality split.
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
    const auto sp_take_far = [&](const Vector2d& p, const size_t skip) {
        for (const size_t u : sp_take) {
            if (u != skip && sp_is_take(u) && (P(u) - p).squaredNorm() < sp_h * sp_h) return false;
        }
        return true;
    };
    // A round's counts (logged, then reset): take insertions refused, metric cuts not made with
    // the crossing within h of s, derived-pass centroids closer than h to a take vertex (must be
    // 0), the gap cut's fallback centroid splits (and of them those in takes with no cut refused),
    // R3a split attempts refused, the quality step's triangles above stop_energy before and after
    // it, its splits and refusals (the separation test, (C), the engine), R3d moves undone.
    struct SpacingStats
    {
        size_t cut_refused = 0, mid_refused = 0, gap_refused = 0, cut_near_s = 0,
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
    // A vertex R3b removed: no take vertex from now on (sp_take keeps its id).
    const auto sep_retire = [&](const size_t v) {
        if (!spacing || sep_n0 == size_t(-1) || v < sep_n0 || v - sep_n0 >= sep_kind.size()) return;
        if (sep_kind[v - sep_n0] >= 0) sep_kind[v - sep_n0] = -1;
    };
    // Per band: delta_k, its tolerance (sphere_trace_target_rel_tol x delta_k), and f_k,
    // the minimum over the pieces of I that entry k owns (m_region_offset) of their exact
    // distances. One entry: f_0 is f.
    std::vector<double> deltas(nb), tols(nb);
    std::vector<std::vector<int>> pieces(nb);
    for (size_t k = 0; k < nb; ++k) {
        deltas[k] = nb == 1 ? delta : m_offset_params.offsets[k].target_distance;
        tols[k] = sphere_trace_tol(deltas[k]);
    }
    if (spacing) {
        double c = 1. / 3.;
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
    const auto dist_k = [&](const int k, const Vector2d& q) {
        if (nb == 1) return bx->distance(q);
        double d = std::numeric_limits<double>::infinity();
        for (const int r : pieces[size_t(k)]) d = std::min(d, band_exact_for(r)->distance(q));
        return d;
    };
    const auto within_k = [&](const int k, const size_t v) {
        return dist_k(k, P(v)) <= deltas[size_t(k)] + tols[size_t(k)];
    };

    std::vector<CellTag> out_ids_k(nb);
    CellTag out_ids; // every band's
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
    // Several entries: for the take at s of entry k, O is the set of simplices carrying k's output
    // tags, so entries with the same output tags are one O (two inputs of one tag merge or stay
    // apart by the self-touch rule), each entry keeping its own input, f_k and delta_k. Entries
    // with different output tags need another band's output tag read as a tag value, which this
    // loop does not do: the tag part of the permission skips every output tag, and the output tags
    // reach the mesh only at the end.
    for (size_t k = 1; k < nb; ++k) {
        if (out_ids_k[k] != out_ids_k[0]) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: entry {} has other output tags than entry 1; entries "
                "with different output tags are not read yet (entries with the same output tags "
                "are one band)",
                k + 1);
        }
    }
    // Framework, the permission (Uday 12-13: "the contact rules should just be a way to set allows
    // and forbidden ... per tracked feature ... an opt-out way, where everything is allowed, and
    // the user specifies the forbidden ones"). The tracked features are the ones simwild tracks
    // (SimWildMeshTri.cpp, TriOptimizerMesh.cpp): a region = the faces of one tag set; an edge is
    // tracked if it carries an edge tag or its two sides differ (faces of unlike tag sets, or one
    // face and the outside of the mesh), and a curve = the tracked edges with the same sides and
    // edge tags; a point = a vertex with a point tag, or with 1 or 3+ tracked edges (simwild's
    // anchors), or with two tracked edges of different curves. Every simplex lies in exactly one
    // feature: a face in its region; an edge in its curve if tracked, else in its faces' region; a
    // vertex in its point, else in the curve of its two tracked edges, else in its faces' region.
    // A simplex's permission is its feature's, with no union of objects: a tagged curve inside a
    // forbidden region stays allowed (the hair, 12-11), and a region's interior, its boundary
    // curves and their points are set apart (the double disk, 12-13: ∂B forbidden with B's
    // interior allowed, the points where A, B and the ambient meet allowed). Features are read from
    // the tags, which the loop never changes (O is kept in labels; split pieces keep their face's
    // tags), with the bands' output tags left out. An entry [t, name, "forbid"] of
    // EXPERIMENTAL_t_ops_allow_contact, t an output tag of the band, forbids the feature with that
    // name; the start log lists every feature by name. Two parts of O are told apart by the
    // self-contact rule, which is not a feature of the input.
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
        // Band k may touch itself iff an entry pairs its output tags (the loop reads a pair (x, x),
        // TOpsLoop2d.cpp, link_ok(): x's boundary may touch itself): two parts of the band merge.
        const auto i2 = m_tag_name_to_id.find(n2);
        bool read = false;
        for (size_t k = 0; i2 != m_tag_name_to_id.end() && k < nb; ++k) {
            // The weld pair (output tag, selection) that EXPERIMENTAL_t_ops_no_march adds
            // (Parameters.h) says only that I is in O from the start, also when the output tag is
            // the selection itself. Read as a pair of two output tags it let the band touch
            // itself unasked (Uday 12-15: "self-contact should never be allowed, unless
            // explicitly asked"; MEASURED 12-15, m6 with output tag = selection "balls": the
            // log's "may touch itself: yes" with no contact entry, and the 40 balls' bands
            // merged). A self pair written in the config ("through" unless typed) still counts.
            if (type == "weld" && out_ids_k[k].count(i1->second) &&
                n2 == m_offset_params.offsets[k].selection) {
                read = true;
                continue;
            }
            if (out_ids_k[k].count(i1->second) && out_ids_k[k].count(i2->second)) {
                self_touch[k] = 1;
                read = true;
            }
            // The pair (output tag, selection) that EXPERIMENTAL_t_ops_no_march adds itself
            // (Parameters.h): I is in O from the start, nothing to read.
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
    const auto edge_tuple = [&](const size_t a, const size_t b) {
        return get_tuple_from_edge(simplex::Edge(a, b));
    };
    // The features (TopoOffsetTriMesh::tracked_feature_*), with the bands' output tags left out,
    // and per band and feature whether it is forbidden, kept in step as features are met.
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
    const auto feature_f = [&](const size_t fid) {
        const int id = tracked_feature_f(tfs, fid);
        sync();
        return id;
    };
    const auto feature_e = [&](const size_t a, const size_t b) {
        const int id = tracked_feature_e(tfs, a, b);
        sync();
        return id;
    };
    const auto feature_v = [&](const size_t v) {
        const int id = tracked_feature_v(tfs, v);
        sync();
        return id;
    };
    const auto allowed_face_k = [&](const int k, const size_t fid) {
        const int id = feature_f(fid);
        return forbidden_k[size_t(k)][size_t(id)] == 0;
    };
    const auto allowed_edge_k = [&](const int k, const size_t a, const size_t b) {
        const int id = feature_e(a, b);
        return forbidden_k[size_t(k)][size_t(id)] == 0;
    };
    const auto allowed_vertex_k = [&](const int k, const size_t v) {
        const int id = feature_v(v);
        return forbidden_k[size_t(k)][size_t(id)] == 0;
    };

    // Membership in O (labels, see the top).
    const auto eid_of = [&](const size_t a, const size_t b) {
        return edge_id_from_simplex(simplex::Edge(a, b));
    };
    const auto fid_of = [&](const size_t a, const size_t b, const size_t c) {
        return tuple_from_simplex(simplex::Face(a, b, c)).fid(*this);
    };
    const auto inO_v = [&](const size_t v) { return m_vertex_extra[v].label != 0; };
    const auto inO_e = [&](const size_t a, const size_t b) {
        return m_edge_extra[eid_of(a, b)].label != 0;
    };
    const auto inO_f = [&](const size_t fid) { return m_face_extra[fid].label != 0; };
    // The band of a simplex of O, kept here by vertex ids (the labels say "in a band", these say
    // which): set from the entries at the start, by each claim and for the pieces of O that
    // restoring (C) makes. -1 off O; -2 in O with no band recorded (counted each round, must stay
    // 0).
    std::vector<int> vband;
    std::map<std::array<size_t, 2>, int> eband;
    std::map<std::array<size_t, 3>, int> fband;
    const auto ekey = [](const size_t a, const size_t b) {
        return std::array<size_t, 2>{{std::min(a, b), std::max(a, b)}};
    };
    const auto fkey = [&](const size_t fid) {
        const auto vs = oriented_tri_vids(fid);
        std::array<size_t, 3> k{{vs[0], vs[1], vs[2]}};
        std::sort(k.begin(), k.end());
        return k;
    };
    const auto band_v = [&](const size_t v) {
        if (m_vertex_extra[v].label == 0) return -1;
        return v < vband.size() && vband[v] >= 0 ? vband[v] : -2;
    };
    const auto band_e = [&](const size_t a, const size_t b) {
        if (!inO_e(a, b)) return -1;
        const auto it = eband.find(ekey(a, b));
        return it == eband.end() ? -2 : it->second;
    };
    const auto band_f = [&](const size_t fid) {
        if (!inO_f(fid)) return -1;
        const auto it = fband.find(fkey(fid));
        return it == fband.end() ? -2 : it->second;
    };
    // The tag part of the permission as the frames show it: for its band if in one, else
    // forbidden to every band.
    const auto allowed_vertex = [&](const size_t v) {
        const int k = band_v(v);
        if (k >= 0) return allowed_vertex_k(k, v);
        for (size_t j = 0; j < nb; ++j) {
            if (allowed_vertex_k(int(j), v)) return true;
        }
        return false;
    };
    const auto allowed_edge = [&](const size_t a, const size_t b) {
        const int k = band_e(a, b);
        if (k >= 0) return allowed_edge_k(k, a, b);
        for (size_t j = 0; j < nb; ++j) {
            if (allowed_edge_k(int(j), a, b)) return true;
        }
        return false;
    };
    const auto allowed_face = [&](const size_t fid) {
        const int k = band_f(fid);
        if (k >= 0) return allowed_face_k(k, fid);
        for (size_t j = 0; j < nb; ++j) {
            if (allowed_face_k(int(j), fid)) return true;
        }
        return false;
    };

    // A set of simplices by membership tests (D(s)).
    struct SetDef
    {
        std::string name;
        std::function<bool(size_t)> v;
        std::function<bool(size_t, size_t)> e;
        std::function<bool(size_t)> f; // by face id
    };
    const auto all_edges = [&]() {
        std::vector<std::array<size_t, 2>> es;
        for (const Tuple& e : get_edges())
            es.push_back({{e.vid(*this), e.switch_vertex(*this).vid(*this)}});
        return es;
    };
    const auto all_fids = [&]() {
        std::vector<size_t> fs;
        for (const Tuple& f : get_faces()) fs.push_back(f.fid(*this));
        return fs;
    };
    const auto link = [&](const size_t s) {
        std::set<size_t> ring;
        for (const size_t fid : get_one_ring_fids_for_vertex(s)) {
            for (const size_t u : oriented_tri_vids(fid)) {
                if (u != s) ring.insert(u);
            }
        }
        return std::vector<size_t>(ring.begin(), ring.end());
    };

    // The split of edge (s, x) at s + fraction (x - s), exact (the loop's split_at(), with the
    // trace's rational fraction rather than its double). Returns the new vertex.
    const auto split_from = [&](const size_t s, const size_t x, const Rational& fraction) {
        const Tuple e = edge_tuple(s, x);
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

    // Framework, restoring (C)'s splits, with the operations of the shared simplicial_embedding()
    // (split_face, split_edge at EdgeSplitMode::Midpoint): a triangle at its centroid, an edge at
    // its midpoint, at the exact point (the hooks place it), never refused. The split hooks carry
    // labels and tags (see the top), so each new simplex takes the membership in O and the
    // permission of the old open simplex it lies in: the new vertex is in no band unless that
    // simplex is, and the pieces of a simplex of O stay in O. Here each such piece also takes that
    // simplex's band.
    const auto set_vband = [&](const size_t v, const int b) {
        if (v >= vband.size()) vband.resize(vert_capacity(), -1);
        vband[v] = b;
    };
    const auto split_centroid = [&](const std::array<size_t, 3>& t3) {
        const Tuple t = tuple_from_simplex(simplex::Face(t3[0], t3[1], t3[2]));
        const int bf = band_f(t.fid(*this));
        const size_t m = vert_capacity();
        reserve_free_slots(cell_slot_bound(t), 1);
        std::vector<Tuple> made;
        if (!split_face(t, made) || vert_capacity() != m + 1) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: the split of triangle ({}, {}, {}) failed",
                t3[0],
                t3[1],
                t3[2]);
        }
        // WMTK_GROW_SPACING: never closer than h (proven at the switch; counted, not refused).
        if (spacing && !sp_take_far(P(m), m)) ++sp.centroid_close;
        sep_note(m, 1);
        if (bf < 0) return;
        set_vband(m, bf);
        for (int j = 0; j < 3; ++j) {
            eband[ekey(t3[j], m)] = bf;
            fband[fkey(fid_of(t3[j], t3[(j + 1) % 3], m))] = bf;
        }
    };
    // At the midpoint, or with `from_a` at a + *from_a (b - a), exact (the gap cut, below).
    const auto split_mid = [&](const size_t a, const size_t b, const Rational* from_a = nullptr) {
        const int be = band_e(a, b);
        std::vector<std::pair<size_t, int>> beyond; // each face at (a, b): its third vertex, band
        for (const size_t f : get_incident_fids_for_edge(a, b)) {
            for (const size_t c : oriented_tri_vids(f)) {
                if (c != a && c != b) beyond.push_back({c, band_f(f)});
            }
        }
        const Tuple t = edge_tuple(a, b);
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
        if (be >= 0) {
            set_vband(m, be);
            eband[ekey(a, m)] = be;
            eband[ekey(m, b)] = be;
        }
        for (const auto& [c, bc] : beyond) {
            if (bc < 0) continue;
            eband[ekey(m, c)] = bc;
            fband[fkey(fid_of(a, m, c))] = bc;
            fband[fkey(fid_of(m, b, c))] = bc;
        }
    };

    // Check: the band never holds a simplex its tags forbid (O's simplices that are forbidden to
    // their band, and those with no band recorded, see vband).
    const auto forbidden_in_O = [&]() {
        size_t n = 0;
        for (const Tuple& t : get_vertices()) {
            if (inO_v(t.vid(*this)) && !allowed_vertex(t.vid(*this))) ++n;
        }
        for (const auto& [a, b] : all_edges()) {
            if (inO_e(a, b) && !allowed_edge(a, b)) ++n;
        }
        for (const size_t fid : all_fids()) {
            if (inO_f(fid) && !allowed_face(fid)) ++n;
        }
        return n;
    };
    // The shortest edge in units of l_k: of O, and of the edges
    // with an end in O (O and the gaps at it).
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
    // O with no band recorded (see vband).
    const auto no_band = [&]() {
        size_t n = 0;
        for (const Tuple& t : get_vertices()) n += band_v(t.vid(*this)) == -2;
        for (const auto& [a, b] : all_edges()) n += band_e(a, b) == -2;
        for (const size_t fid : all_fids()) n += band_f(fid) == -2;
        return n;
    };
    // Each simplex of I to its entry's band: a vertex's entry (VertexExtra2d::offset), an edge's
    // or a face's from its first vertex (the complexes of entries out share no vertex). A vertex
    // of I with no entry recorded goes to the nearest input (counted).
    size_t band_fallbacks = 0;
    const auto assign_bands = [&]() {
        vband.assign(vert_capacity(), -1);
        eband.clear();
        fband.clear();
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
        // An edge or a face of I with no vertex in O (its vertices forbidden): the nearest input
        // to its centroid (counted).
        const auto first_band = [&](const std::vector<size_t>& vs) {
            Vector2d c = Vector2d::Zero();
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
            if (inO_e(a, b)) eband[ekey(a, b)] = first_band({a, b});
        }
        for (const size_t fid : all_fids()) {
            const auto vs = oriented_tri_vids(fid);
            if (inO_f(fid)) fband[fkey(fid)] = first_band({vs[0], vs[1], vs[2]});
        }
    };
    // Topology of a set of simplices that need not be closed: its order complex (the chains of
    // its face poset), which has the homotopy type of the set's open cells when the rest is
    // closed and is the subdivided complex when the set is closed. (components, Euler
    // characteristic), O against I each round. Without self-touch every claim keeps O's topology
    // (DESIGN.md, the cone condition, PROVEN), so the two agree; with it, a merge changes it.
    // member(band, label) of each simplex.
    const auto topology = [&](const std::function<bool(int, int)>& member) {
        std::map<std::vector<size_t>, size_t> node;
        const auto key = [](std::vector<size_t> s) {
            std::sort(s.begin(), s.end());
            return s;
        };
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (member(band_v(v), m_vertex_extra[v].label)) node.emplace(key({v}), node.size());
        }
        for (const auto& [a, b] : all_edges()) {
            if (member(band_e(a, b), m_edge_extra[eid_of(a, b)].label))
                node.emplace(key({a, b}), node.size());
        }
        for (const size_t fid : all_fids()) {
            const auto vs = oriented_tri_vids(fid);
            if (member(band_f(fid), m_face_extra[fid].label))
                node.emplace(key({vs[0], vs[1], vs[2]}), node.size());
        }
        std::vector<size_t> parent(node.size());
        std::iota(parent.begin(), parent.end(), 0);
        const std::function<size_t(size_t)> find = [&](size_t i) {
            while (parent[i] != i) i = parent[i] = parent[parent[i]];
            return i;
        };
        int64_t arcs = 0, chains = 0;
        const auto has = [&](const std::vector<size_t>& s) {
            const auto it = node.find(s);
            return it == node.end() ? size_t(-1) : it->second;
        };
        for (const auto& [s, i] : node) {
            if (s.size() == 1) continue;
            // the faces of s in the set
            std::vector<std::vector<size_t>> sub;
            for (size_t a = 0; a < s.size(); ++a) sub.push_back({s[a]});
            if (s.size() == 3) {
                for (size_t a = 0; a < 3; ++a) {
                    for (size_t b = a + 1; b < 3; ++b) sub.push_back({s[a], s[b]});
                }
            }
            for (const auto& u : sub) {
                const size_t j = has(u);
                if (j == size_t(-1)) continue;
                ++arcs;
                parent[find(i)] = find(j);
                if (u.size() == 2) {
                    for (const size_t w : u) {
                        if (has({w}) != size_t(-1)) ++chains;
                    }
                }
            }
        }
        std::set<size_t> roots;
        for (size_t i = 0; i < node.size(); ++i) roots.insert(find(i));
        const int64_t chi = int64_t(node.size()) - arcs + chains;
        return std::make_pair(roots.size(), chi);
    };
    // O against I, every entry's simplices together (one O, see the entries above).
    const auto topo_str = [&]() {
        const auto o = topology([](const int b, const int l) { return b >= 0 && l != 0; });
        const auto i = topology([](const int b, const int l) { return b >= 0 && l == 1; });
        return fmt::format(
            "O ({}, {}), I ({}, {}){}",
            o.first,
            o.second,
            i.first,
            i.second,
            o == i ? "" : " DIFFERENT");
    };
    const auto counts_str = [&]() {
        size_t nv = 0, ne = 0, nf = 0;
        for (const Tuple& t : get_vertices()) nv += inO_v(t.vid(*this));
        for (const auto& [a, b] : all_edges()) ne += inO_e(a, b);
        for (const size_t fid : all_fids()) nf += inO_f(fid);
        return fmt::format("O holds {} vertices, {} edges, {} faces", nv, ne, nf);
    };

    // DEBUG_output: frames as small .vtu files of our own (the loop's write_debug_frame() writes
    // the whole mesh each time): O per round (label 1 on I, 2 on the rest; dim), and at the start
    // and end the whole mesh with each simplex's membership in O and its tag permission. Point
    // data: f.
    std::vector<std::string> band_frames;
    // Debug only (WMTK_GROW_TAKE_FRAMES, below): the take frame's label and its CellData at_s;
    // empty for every other frame, which stays as it was.
    std::string tf_label;
    std::function<int(const std::vector<size_t>&)> tf_at_s;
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
        if (!tf_label.empty()) {
            // VTK's string encoding, as inject_frame_label() in Optimize2d.cpp writes it: the
            // character codes, space separated, null terminated.
            o << "<FieldData><Array type=\"String\" Name=\"frame_label\" NumberOfTuples=\"1\" "
                 "format=\"ascii\">\n";
            for (const char c : tf_label) o << unsigned(static_cast<unsigned char>(c)) << " ";
            o << "0\n</Array></FieldData>\n";
        }
        o << fmt::format(
            "<Piece NumberOfPoints=\"{}\" NumberOfCells=\"{}\">\n",
            vids.size(),
            cells.size());
        o << "<PointData Scalars=\"f\"><DataArray type=\"Float64\" Name=\"f\" format=\"ascii\">\n";
        for (const size_t v : vids) o << fmt::format("{:.17g}\n", dist(v));
        // Several bands: f_k per band, f1, f2, ...
        for (size_t k = 0; nb > 1 && k < nb; ++k) {
            o << fmt::format(
                "</DataArray><DataArray type=\"Float64\" Name=\"f{}\" format=\"ascii\">\n",
                k + 1);
            for (const size_t v : vids) o << fmt::format("{:.17g}\n", dist_k(int(k), P(v)));
        }
        o << "</DataArray></PointData>\n<Points><DataArray type=\"Float64\" "
             "NumberOfComponents=\"3\" "
             "format=\"ascii\">\n";
        for (const size_t v : vids) o << fmt::format("{:.17g} {:.17g} 0\n", P(v)[0], P(v)[1]);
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
        for (const auto& [vs, d] : cells)
            o << (vs.size() == 1 ? 1 : vs.size() == 2 ? 3 : 5) << "\n";
        o << "</DataArray>\n</Cells>\n<CellData Scalars=\"band\">\n";
        const std::array<const char*, 4> names = {{"band", "forbidden", "dim", "band_id"}};
        for (int k = 0; k < 4; ++k) {
            o << fmt::format("<DataArray type=\"Int32\" Name=\"{}\" format=\"ascii\">\n", names[k]);
            for (const auto& [vs, d] : cells) o << d[k] << "\n";
            o << "</DataArray>\n";
        }
        o << "<DataArray type=\"Int32\" Name=\"feature\" format=\"ascii\">\n";
        for (const auto& [vs, d] : cells) {
            o << (vs.size() == 1   ? feature_v(vs[0])
                  : vs.size() == 2 ? feature_e(vs[0], vs[1])
                                   : feature_f(fid_of(vs[0], vs[1], vs[2])))
              << "\n";
        }
        o << "</DataArray>\n";
        if (tf_at_s) {
            o << "<DataArray type=\"Int32\" Name=\"at_s\" format=\"ascii\">\n";
            for (const auto& [vs, d] : cells) o << tf_at_s(vs) << "\n";
            o << "</DataArray>\n";
        }
        o << "</CellData>\n</Piece>\n</UnstructuredGrid>\n</VTKFile>\n";
    };
    // whole: every simplex; else O's alone. band_id: the band + 1, 0 off O.
    const auto frame = [&](const std::string& path, const bool whole) {
        std::vector<std::pair<std::vector<size_t>, std::array<int, 4>>> cells;
        for (const size_t fid : all_fids()) {
            const auto vs = oriented_tri_vids(fid);
            const int l = m_face_extra[fid].label;
            if (whole || l != 0)
                cells.push_back(
                    {{vs[0], vs[1], vs[2]}, {{l, allowed_face(fid) ? 0 : 1, 2, band_f(fid) + 1}}});
        }
        for (const auto& [a, b] : all_edges()) {
            const int l = m_edge_extra[eid_of(a, b)].label;
            if (whole || l != 0)
                cells.push_back({{a, b}, {{l, allowed_edge(a, b) ? 0 : 1, 1, band_e(a, b) + 1}}});
        }
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            const int l = m_vertex_extra[v].label;
            if (whole || l != 0)
                cells.push_back({{v}, {{l, allowed_vertex(v) ? 0 : 1, 0, band_v(v) + 1}}});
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

    // Log only, for figures (Uday 12-12: the per-round band frames are unreadable): with
    // WMTK_GROW_STEP_DUMP=<dir>, each take that changes something writes one JSON per step that
    // did something, start (the classes before anything), restoring_C, metric_cut and claim, as
    // r<RR>_t<TTTT>_<SS>_<step>.json (SS: the step's place in the take). Each holds the
    // triangles within 3 rings of s and those meeting the zoom box (Cl St(s)'s box times 3), every
    // simplex's class relative to s, and the step's split edges, new vertices and claimed
    // simplices. Once per round, r<RR>_overview.json holds the whole mesh's O and I.
    // WMTK_GROW_STEP_ROUNDS=a-b and WMTK_GROW_STEP_BOX=xmin,ymin,xmax,ymax select the rounds and
    // the vertices s. It only reads the mesh: the output is the same with it on or off.
    // Rendered by offset-runs/view_grow_steps.py.
    const char* const sd_env = std::getenv("WMTK_GROW_STEP_DUMP");
    const std::string sd_dir = sd_env ? sd_env : "";
    int sd_r0 = 0, sd_r1 = std::numeric_limits<int>::max();
    if (const char* e = std::getenv("WMTK_GROW_STEP_ROUNDS")) {
        if (std::sscanf(e, "%d-%d", &sd_r0, &sd_r1) == 1) sd_r1 = sd_r0;
    }
    std::array<double, 4> sd_box{
        {-std::numeric_limits<double>::infinity(),
         -std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity(),
         std::numeric_limits<double>::infinity()}};
    if (const char* e = std::getenv("WMTK_GROW_STEP_BOX")) {
        std::sscanf(e, "%lf,%lf,%lf,%lf", &sd_box[0], &sd_box[1], &sd_box[2], &sd_box[3]);
    }
    if (!sd_dir.empty()) std::filesystem::create_directories(sd_dir);
    const auto sd_round = [&](const int r) { return !sd_dir.empty() && r >= sd_r0 && r <= sd_r1; };
    // Debug only (Uday 12-13: step through the takes in ParaView): with
    // WMTK_GROW_TAKE_FRAMES=a-b, each take of rounds a..b whose s lies in WMTK_GROW_STEP_BOX (if
    // set) writes the whole mesh after restoring (C), if it split something, and after the take,
    // if it cut or claimed something, as <out>_grow_takes/r<RR>_t<TTTT>_<step>.vtu, listed in
    // order in <out>_grow_takes.pvd; a take that restores (C) also writes the mesh just before
    // (the pass removes the forbidden faces from Cl St(s), so only that frame shows why). Each
    // frame holds frame_label (FieldData: round, take, s, what the step did) and CellData at_s:
    // 1 in Cl St(s), 2 in Cl St(s) and forbidden for the take (the self clause included), 3
    // breaking (C) (frame before restoring only), 0 elsewhere. Once per such round it
    // logs how many triangles breaking (C) at restoring (C) lie in D(v) for another vertex v of O
    // of the triangle: the per-simplex reading of (C) Uday raised 12-13 would leave those to the
    // take at v (first order: the count is taken on the mesh this run refines). It only reads
    // the mesh: the output is the same with it on or off.
    int tf_r0 = 0, tf_r1 = -1;
    if (const char* e = std::getenv("WMTK_GROW_TAKE_FRAMES")) {
        if (std::sscanf(e, "%d-%d", &tf_r0, &tf_r1) == 1) tf_r1 = tf_r0;
    }
    const std::string tf_dir = m_offset_params.output_path + "_grow_takes";
    const std::string tf_sub = tf_dir.substr(tf_dir.find_last_of("/\\") + 1);
    if (tf_r0 <= tf_r1) std::filesystem::create_directories(tf_dir);
    const auto tf_round = [&](const int r) { return r >= tf_r0 && r <= tf_r1; };
    std::vector<std::string> tf_frames;
    size_t tf_breaking = 0, tf_other = 0; // the round's counts, logged
    size_t sd_take = 0; // the take's index in its round
    // o: the band + 1; 0 in O with no band; -1 off O.
    const auto sd_o = [](const int band) { return band >= 0 ? band + 1 : band == -2 ? 0 : -1; };
    const auto sd_xy = [&](const size_t v) {
        return fmt::format("{:.17g}, {:.17g}", P(v)[0], P(v)[1]);
    };
    const auto sd_overview = [&](const int r) {
        std::ofstream o(fmt::format("{}/r{:02d}_overview.json", sd_dir, r));
        o << fmt::format("{{\"round\": {}, \"deltas\": [{}]", r, fmt::join(deltas, ", "));
        std::string fs, es, is, ws;
        for (const size_t fid : all_fids()) {
            if (!inO_f(fid)) continue;
            const auto vs = oriented_tri_vids(fid);
            fs += fmt::format(
                "{}[{}, {}, {}, {}, {}]",
                fs.empty() ? "" : ", ",
                sd_xy(vs[0]),
                sd_xy(vs[1]),
                sd_xy(vs[2]),
                sd_o(band_f(fid)),
                m_face_extra[fid].label == 1 ? 1 : 0);
        }
        for (const auto& [a, b] : all_edges()) {
            if (inO_e(a, b)) {
                es += fmt::format(
                    "{}[{}, {}, {}, {}]",
                    es.empty() ? "" : ", ",
                    sd_xy(a),
                    sd_xy(b),
                    sd_o(band_e(a, b)),
                    m_edge_extra[eid_of(a, b)].label == 1 ? 1 : 0);
            }
            if (!allowed_edge(a, b))
                ws += fmt::format("{}[{}, {}]", ws.empty() ? "" : ", ", sd_xy(a), sd_xy(b));
        }
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (m_vertex_extra[v].label == 1)
                is += fmt::format("{}[{}, {}]", is.empty() ? "" : ", ", sd_xy(v), sd_o(band_v(v)));
        }
        // faces / edges of O: corners, o, input; inputs: vertices of I, o; forbidden: edges
        // whose tag no band may touch.
        o << ", \"faces\": [" << fs << "], \"edges\": [" << es << "], \"inputs\": [" << is
          << "], \"forbidden_edges\": [" << ws << "]}\n";
    };
    // A step's highlights: split edges (ends, kind, length / l_k, fraction), new vertices,
    // claimed simplices.
    struct StepSplit
    {
        size_t a, b;
        Vector2d pa, pb;
        std::string kind;
        double len_l, frac;
    };
    struct StepMarks
    {
        std::vector<StepSplit> split;
        std::vector<size_t> fresh;
        std::vector<std::vector<size_t>> claimed;
    };
    // The view of a take: Cl St(s)'s box times 3, square ([xmin, xmax, ymin, ymax]), read at the
    // take's start and kept for all its steps.
    const auto sd_view_of = [&](const size_t s) {
        double x0 = P(s)[0], x1 = x0, y0 = P(s)[1], y1 = y0;
        for (const size_t u : link(s)) {
            x0 = std::min(x0, P(u)[0]);
            x1 = std::max(x1, P(u)[0]);
            y0 = std::min(y0, P(u)[1]);
            y1 = std::max(y1, P(u)[1]);
        }
        const double cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1);
        const double h = 1.5 * std::max(x1 - x0, y1 - y0);
        return std::array<double, 4>{{cx - h, cx + h, cy - h, cy + h}};
    };
    // The step's JSON for the take at s of band k, with its classes relative to s: forb
    // (vertex), ecls / fcls (0 D(s), 1 D'(s), 2 the rest, 3 outside D(s) with every vertex
    // allowed, 4 breaks (C): an allowed simplex of St(s) with a forbidden face other than s).
    const auto sd_json = [&](const int r,
                             const char* step,
                             const int k,
                             const size_t s,
                             const size_t take_i,
                             const std::function<bool(size_t)>& forb,
                             const std::function<int(size_t, size_t)>& ecls,
                             const std::function<int(size_t)>& fcls,
                             const std::array<double, 4>& view,
                             const StepMarks& mk) {
        std::set<size_t> near{s};
        for (int ring = 0; ring < 2; ++ring) {
            const std::set<size_t> cur = near;
            for (const size_t v : cur) {
                for (const size_t u : link(v)) near.insert(u);
            }
        }
        std::set<size_t> fids;
        for (const size_t v : near) {
            for (const size_t fid : get_one_ring_fids_for_vertex(v)) fids.insert(fid);
        }
        for (const size_t fid : all_fids()) {
            const auto vs = oriented_tri_vids(fid);
            double a0 = P(vs[0])[0], a1 = a0, b0 = P(vs[0])[1], b1 = b0;
            for (int j = 1; j < 3; ++j) {
                a0 = std::min(a0, P(vs[j])[0]);
                a1 = std::max(a1, P(vs[j])[0]);
                b0 = std::min(b0, P(vs[j])[1]);
                b1 = std::max(b1, P(vs[j])[1]);
            }
            if (a1 >= view[0] && a0 <= view[1] && b1 >= view[2] && b0 <= view[3]) fids.insert(fid);
        }
        std::set<size_t> vs_all;
        std::set<std::array<size_t, 2>> es_all;
        std::string fs;
        for (const size_t fid : fids) {
            const auto vs = oriented_tri_vids(fid);
            const bool in_cl = vs[0] == s || vs[1] == s || vs[2] == s;
            fs += fmt::format(
                "{}[{}, {}, {}, {}, {}, {}, {}]",
                fs.empty() ? "" : ", ",
                vs[0],
                vs[1],
                vs[2],
                fcls(fid),
                sd_o(band_f(fid)),
                in_cl ? 1 : 0,
                allowed_face_k(k, fid) ? 0 : 1);
            for (int j = 0; j < 3; ++j) {
                vs_all.insert(vs[j]);
                es_all.insert(ekey(vs[j], vs[(j + 1) % 3]));
            }
        }
        std::string vstr, estr, sstr, cstr;
        for (const size_t v : vs_all) {
            vstr += fmt::format(
                "{}[{}, {}, {}, {}, {}, {}]",
                vstr.empty() ? "" : ", ",
                v,
                sd_xy(v),
                forb(v) ? 1 : 0,
                sd_o(band_v(v)),
                m_vertex_extra[v].label == 1 ? 1 : 0,
                allowed_vertex_k(k, v) ? 0 : 1);
        }
        for (const auto& [a, b] : es_all) {
            estr += fmt::format(
                "{}[{}, {}, {}, {}, {}]",
                estr.empty() ? "" : ", ",
                a,
                b,
                ecls(a, b),
                sd_o(band_e(a, b)),
                allowed_edge_k(k, a, b) ? 0 : 1);
        }
        for (const StepSplit& x : mk.split) {
            sstr += fmt::format(
                "{}[{}, {}, {:.17g}, {:.17g}, {:.17g}, {:.17g}, \"{}\", {:.6g}, {:.6g}]",
                sstr.empty() ? "" : ", ",
                x.a,
                x.b,
                x.pa[0],
                x.pa[1],
                x.pb[0],
                x.pb[1],
                x.kind,
                x.len_l,
                x.frac);
        }
        for (const auto& c : mk.claimed)
            cstr += fmt::format("{}[{}]", cstr.empty() ? "" : ", ", fmt::join(c, ", "));
        // v: id, x, y, forbidden for the take, o, input, tag-forbidden; e: a, b, class, o,
        // tag-forbidden; f: a, b, c, class, o, in Cl St(s), tag-forbidden; split: a, b, their
        // positions, kind, length / l_k, fraction.
        return fmt::format(
            "{{\"round\": {}, \"take\": {}, \"step\": \"{}\", \"entry\": {}, \"s\": {}, \"f_s\": "
            "{:.17g}, \"delta\": {:.17g}, \"l\": {:.17g}, \"self_touch\": {}, \"view\": [{:.17g}], "
            "\"v\": [{}], \"e\": [{}], \"f\": [{}], \"split\": [{}], \"new\": [{}], \"claimed\": "
            "[{}]}}\n",
            r,
            take_i,
            step,
            k + 1,
            s,
            dist_k(k, P(s)),
            deltas[size_t(k)],
            l_term,
            self_touch[size_t(k)] ? 1 : 0,
            fmt::join(view, ", "),
            vstr,
            estr,
            fs,
            sstr,
            fmt::join(mk.fresh, ", "),
            cstr);
    };
    const auto sd_save = [&](const int r,
                             const size_t take_i,
                             const int seq,
                             const char* step,
                             const std::string& json) {
        std::ofstream(
            fmt::format("{}/r{:02d}_t{:04d}_{:02d}_{}.json", sd_dir, r, take_i, seq, step))
            << json;
    };

    // ---- Setup: O = I (labels 1 from label_input_complex(), as the construction left them).
    for (const Tuple& t : get_vertices()) {
        int& l = m_vertex_extra[t.vid(*this)].label;
        if (l != 0) l = 1;
    }
    for (const auto& [a, b] : all_edges()) {
        int& l = m_edge_extra[eid_of(a, b)].label;
        if (l != 0) l = 1;
    }
    for (const size_t fid : all_fids()) {
        if (m_face_extra[fid].label != 0) m_face_extra[fid].label = 1;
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
    // an error, so a misspelt name cannot leave everything allowed.
    const auto feature_counts = [&]() {
        std::vector<std::array<size_t, 3>> c;
        const auto add = [&](const int id, const int d) {
            if (c.size() <= size_t(id)) c.resize(size_t(id) + 1, {{0, 0, 0}});
            ++c[size_t(id)][size_t(d)];
        };
        for (const size_t fid : all_fids()) add(feature_f(fid), 2);
        for (const auto& [a, b] : all_edges()) add(feature_e(a, b), 1);
        for (const Tuple& t : get_vertices()) add(feature_v(t.vid(*this)), 0);
        c.resize(feature_names.size(), {{0, 0, 0}});
        return c;
    };
    const auto features_json = [&](const std::vector<std::array<size_t, 3>>& c) {
        std::string s;
        for (size_t i = 0; i < feature_names.size(); ++i) {
            std::vector<int> fb;
            for (size_t k = 0; k < nb; ++k) fb.push_back(forbidden_k[k][i]);
            s += fmt::format(
                "{}{{\"id\": {}, \"name\": \"{}\", \"dim\": {}, \"vertices\": {}, \"edges\": {}, "
                "\"faces\": {}, \"forbidden\": [{}]}}",
                i == 0 ? "" : ",\n",
                i,
                feature_names[i],
                feature_dim[i],
                c[i][0],
                c[i][1],
                c[i][2],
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
                "\t[grow] feature {}: {} ({} vertices, {} edges, {} faces):{}",
                i,
                feature_names[i],
                c[i][0],
                c[i][1],
                c[i][2],
                by);
        }
        if (frames) std::ofstream(out + "_grow_features.json") << features_json(c);
    }
    const size_t forbidden_start = forbidden_in_O();
    size_t forbidden_max = 0; // the most forbidden simplices in O after a round
    logger().info(
        "\t[grow] start: delta {:.6g}, tol {:.3g}, l {:.3g}{}, max_rounds {}, the band may touch "
        "itself: {}; {}; topology {}; forbidden simplices in O {} (must be 0)",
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
    // Check: every triangle positively oriented, in its double positions (orient2d on m_posf,
    // what the output holds) and in its exact ones (is_inverted()); zero counts as not positive
    // (a degenerate triangle). No vertex moves in this loop, so a triangle changes only by a
    // split, and every child of a split holds the new vertex: the triangles at the vertices made
    // since the last check are the ones to check (every triangle at the first). Checked after
    // every batch; a failure stops the run (logged with an example).
    bool stopped = false;
    bool cycled = false; // WMTK_GROW_REMESH only: R1's queue1 safety count fired
    size_t oriented_from = 0;
    const auto positively_oriented = [&](const int r, const size_t b) {
        std::set<size_t> fids;
        for (size_t v = oriented_from; v < vert_capacity(); ++v) {
            if (!tuple_from_vertex(v).is_valid(*this)) continue; // a removed slot
            for (const size_t fid : get_one_ring_fids_for_vertex(v)) fids.insert(fid);
        }
        oriented_from = vert_capacity();
        size_t nf = 0, nx = 0, ex = size_t(-1);
        for (const size_t fid : fids) {
            const bool f = is_inverted_f(fid), x = is_inverted(fid);
            nf += f;
            nx += x;
            if ((f || x) && ex == size_t(-1)) ex = fid;
        }
        if (nf + nx == 0) return true;
        const auto vs = oriented_tri_vids(ex);
        logger().error(
            "\t[grow] round {} batch {}: triangles not positively oriented: {} in double "
            "positions, {} in exact positions (e.g. face {}: ({:.17g}, {:.17g}), ({:.17g}, "
            "{:.17g}), ({:.17g}, {:.17g})); the run stops",
            r,
            b,
            nf,
            nx,
            ex,
            P(vs[0]).x(),
            P(vs[0]).y(),
            P(vs[1]).x(),
            P(vs[1]).y(),
            P(vs[2]).x(),
            P(vs[2]).y());
        return false;
    };
    int round = 0;
    size_t in_two_bands = 0; // claims of a simplex already in a band (must stay 0)
    // A take's counts, summed over a round's takes, and over the run.
    struct TakeStats
    {
        size_t n_claimed = 0, n_nothing = 0, simplices = 0;
        // Restoring (C): derived passes, and their splits of triangles (at the centroid) and of
        // edges (at the midpoint).
        size_t passes = 0, split_f = 0, split_e = 0;
        // Simplices breaking (C) with diameter >= l_k left when the take runs (after the pass),
        // summed over the takes, and the largest diameter among them in units of l_k.
        size_t left = 0;
        double left_diam = 0;
        // Metric cuts, claimed simplices outside D(s) (must be 0).
        size_t cuts = 0, outside_D = 0;
        // WMTK_GROW_REMESH only: takes not run because a simplex still broke (C) with diameter
        // >= l_k after the restoring pass.
        size_t no_take = 0;
        size_t splits() const { return split_f + split_e + cuts; }
        void add(const TakeStats& o)
        {
            n_claimed += o.n_claimed;
            n_nothing += o.n_nothing;
            simplices += o.simplices;
            passes += o.passes;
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
    size_t left_last = 0; // simplices breaking (C) with diameter >= l_k in the last round
    // EXPERIMENTAL 12-14 (Uday 12-14, the 2D form of 3D's), env WMTK_GROW_GAP_CUT=1: restoring
    // (C) by the gap cut in place of the derived pass (the take, below, says what it does and
    // why). Log only: the breaking triangles it restored, of them those with a forbidden edge at
    // s, and the edges off s it bisected.
    const bool gap_cut = [] {
        const char* e = std::getenv("WMTK_GROW_GAP_CUT");
        return e != nullptr && std::string(e) == "1";
    }();
    size_t gap_tris = 0, gap_at_s = 0, gap_opp_cuts = 0;
    // Kept for the vertex-distance test experiment (12-16): the distance from a point to a
    // vertex, an edge or a triangle (the removed F-distance test's). Unused for now.
    const auto fd_seg = [](const Vector2d& q, const Vector2d& a, const Vector2d& b) {
        const Vector2d ab = b - a;
        const double n2 = ab.squaredNorm();
        const double t = n2 > 0. ? std::clamp((q - a).dot(ab) / n2, 0., 1.) : 0.;
        return (q - (a + t * ab)).norm();
    };
    // A forbidden simplex as a closed point set: n = 1 a point, 2 a segment, 3 a triangle (0
    // inside, else the distance to its edges).
    struct FdCand
    {
        int n;
        std::array<Vector2d, 3> x;
    };
    [[maybe_unused]] const auto fd_dist = [&](const FdCand& c, const Vector2d& q) {
        if (c.n == 1) return (q - c.x[0]).norm();
        if (c.n == 2) return fd_seg(q, c.x[0], c.x[1]);
        const auto cr = [](const Vector2d& u, const Vector2d& w) {
            return u.x() * w.y() - u.y() * w.x();
        };
        const double o0 = cr(c.x[1] - c.x[0], q - c.x[0]), o1 = cr(c.x[2] - c.x[1], q - c.x[1]),
                     o2 = cr(c.x[0] - c.x[2], q - c.x[2]);
        const bool neg = o0 < 0. || o1 < 0. || o2 < 0., pos = o0 > 0. || o1 > 0. || o2 > 0.;
        if (cr(c.x[1] - c.x[0], c.x[2] - c.x[0]) != 0. && !(neg && pos)) return 0.;
        return std::min(
            {fd_seg(q, c.x[0], c.x[1]), fd_seg(q, c.x[1], c.x[2]), fd_seg(q, c.x[2], c.x[0])});
    };
    // The take at front vertex s of band k. It reads and changes only Cl St(s). mode: TAKE_ALL as
    // the rounds without WMTK_GROW_REMESH run it; TAKE_NO_SPLIT (WMTK_GROW_REMESH's R1, takes
    // without restoring): if a simplex of St(s) breaks (C) with diameter >= l_k, nothing happens
    // and it returns false; TAKE_RESTORED (its R2, after them): restoring (C), then no take if a
    // simplex still breaks (C) with diameter >= l_k. claimed_vs gets the vertices of the claimed
    // simplices. TAKE_CHECK (WMTK_GROW_REMESH's log, below): nothing happens; it returns whether
    // a simplex of St(s) breaks (C) with diameter >= l_k.
    enum TakeMode { TAKE_ALL, TAKE_NO_SPLIT, TAKE_RESTORED, TAKE_CHECK };
    const auto take = [&](const size_t s,
                          TakeStats& st,
                          const TakeMode mode,
                          std::vector<size_t>& claimed_vs) -> bool {
        const int k = band_v(s);
        const size_t take_i = sd_take++;
        const bool in_box = P(s)[0] >= sd_box[0] && P(s)[1] >= sd_box[1] && P(s)[0] <= sd_box[2] &&
                            P(s)[1] <= sd_box[3];
        const bool sd_on = sd_round(round) && in_box;
        const bool tf_on = tf_round(round) && in_box;
        const auto within = [&](const size_t v) { return within_k(k, v); };
        const auto ok_edge = [&](const size_t a, const size_t b) {
            return allowed_edge_k(k, a, b);
        };
        const auto ok_face = [&](const size_t f) { return allowed_face_k(k, f); };
        // Framework, the permission for this take: a simplex is forbidden if a tagged object
        // forbids it to the band (the tag part above), or if the band has no contact with itself
        // and the simplex is in O but not in Cl St_O(s); everything else is allowed. Cl St_O(s)
        // holds its faces: without them the far ends of s's own edges of O would be forbidden, and
        // s could not grow beside its own band.
        const bool self = self_touch[size_t(k)] != 0;
        const auto has_s = [&](const size_t f) {
            const auto vs = oriented_tri_vids(f);
            return vs[0] == s || vs[1] == s || vs[2] == s;
        };
        const auto clst_o_v = [&](const size_t v) { return v == s || inO_e(s, v); };
        const auto clst_o_e = [&](const size_t a, const size_t b) {
            if (a == s || b == s) return inO_e(a, b);
            for (const size_t f : get_incident_fids_for_edge(a, b)) {
                if (has_s(f) && inO_f(f)) return true;
            }
            return false;
        };
        const auto forb_v = [&](const size_t v) {
            return !allowed_vertex_k(k, v) || (!self && inO_v(v) && !clst_o_v(v));
        };
        const auto forb_e = [&](const size_t a, const size_t b) {
            return !allowed_edge_k(k, a, b) || (!self && inO_e(a, b) && !clst_o_e(a, b));
        };
        const auto forb_f = [&](const size_t f) {
            return !allowed_face_k(k, f) || (!self && inO_f(f) && !has_s(f));
        };
        // D(s): the largest subcomplex of allowed simplices (D'(s), with s counted as forbidden,
        // below).
        const auto ds_e = [&](const size_t a, const size_t b) {
            return !forb_e(a, b) && !forb_v(a) && !forb_v(b);
        };
        const SetDef Ds{
            "D(s)",
            [&](const size_t v) { return !forb_v(v); },
            ds_e,
            [&](const size_t f) {
                const auto vs = oriented_tri_vids(f);
                return !forb_f(f) && ds_e(vs[0], vs[1]) && ds_e(vs[1], vs[2]) && ds_e(vs[0], vs[2]);
            }};
        // Log only (WMTK_GROW_STEP_DUMP): the classes relative to s, also beyond Cl St(s) (where
        // clst_o_v() may not be read: (s, v) is no edge), the start's JSON (written only once a
        // step changes something) and the step writer.
        const auto sd_forb_v = [&](const size_t v) {
            const std::vector<size_t> L = link(s);
            if (v == s || std::find(L.begin(), L.end(), v) != L.end()) return forb_v(v);
            return !allowed_vertex_k(k, v) || (!self && inO_v(v));
        };
        const auto sd_ecls = [&](const size_t a, const size_t b) {
            const bool fa = sd_forb_v(a), fb = sd_forb_v(b), fe = forb_e(a, b);
            if (!fe && !fa && !fb) return 0;
            if (fe && fa && fb) return 1;
            if (!fe && (a == s ? fb : b == s && fa)) return 4;
            return !fa && !fb ? 3 : 2;
        };
        const auto sd_fcls = [&](const size_t f) {
            const auto vs = oriented_tri_vids(f);
            const int e0 = sd_ecls(vs[0], vs[1]), e1 = sd_ecls(vs[1], vs[2]),
                      e2 = sd_ecls(vs[0], vs[2]);
            if (!forb_f(f) && e0 == 0 && e1 == 0 && e2 == 0) return 0;
            if (forb_f(f) && e0 == 1 && e1 == 1 && e2 == 1) return 1;
            bool forb_face = false, all_allowed = true; // a forbidden face other than s
            for (int j = 0; j < 3; ++j) {
                all_allowed = all_allowed && !sd_forb_v(vs[j]);
                forb_face =
                    forb_face || (vs[j] != s && sd_forb_v(vs[j])) || forb_e(vs[j], vs[(j + 1) % 3]);
            }
            if (has_s(f) && !forb_f(f) && forb_face) return 4;
            return all_allowed ? 3 : 2;
        };
        const std::array<double, 4> sd_view = sd_on ? sd_view_of(s) : std::array<double, 4>{};
        std::string sd_start =
            sd_on ? sd_json(round, "start", k, s, take_i, sd_forb_v, sd_ecls, sd_fcls, sd_view, {})
                  : "";
        int sd_seq = 0;
        const auto sd_step = [&](const char* step, const StepMarks& mk) {
            if (!sd_on) return;
            if (!sd_start.empty()) {
                sd_save(round, take_i, sd_seq++, "start", sd_start);
                sd_start.clear();
            }
            sd_save(
                round,
                take_i,
                sd_seq++,
                step,
                sd_json(round, step, k, s, take_i, sd_forb_v, sd_ecls, sd_fcls, sd_view, mk));
        };
        // Debug only (WMTK_GROW_TAKE_FRAMES): the whole mesh after a step, with at_s and the label;
        // brk: simplices breaking (C) (at_s 3), given for the frame before restoring (C).
        const auto tf_frame = [&](const char* step,
                                  const std::string& what,
                                  const std::set<std::vector<size_t>>& brk) {
            if (!tf_on) return;
            std::set<std::vector<size_t>> cl; // Cl St(s), each simplex's vertices sorted
            for (const size_t f : get_one_ring_fids_for_vertex(s)) {
                const auto vs = oriented_tri_vids(f);
                std::vector<size_t> t{vs[0], vs[1], vs[2]};
                std::sort(t.begin(), t.end());
                cl.insert(t);
                for (int j = 0; j < 3; ++j) {
                    cl.insert({t[j]});
                    cl.insert({std::min(t[j], t[(j + 1) % 3]), std::max(t[j], t[(j + 1) % 3])});
                }
            }
            tf_at_s = [&](const std::vector<size_t>& vs) {
                std::vector<size_t> t = vs;
                std::sort(t.begin(), t.end());
                if (brk.count(t)) return 3;
                if (!cl.count(t)) return 0;
                const bool forb = t.size() == 1   ? forb_v(t[0])
                                  : t.size() == 2 ? forb_e(t[0], t[1])
                                                  : forb_f(fid_of(t[0], t[1], t[2]));
                return forb ? 2 : 1;
            };
            tf_label = fmt::format(
                "round {}, take {} (s = {} at ({:.6g}, {:.6g})): {}",
                round,
                take_i,
                s,
                P(s)[0],
                P(s)[1],
                what);
            const std::string name = fmt::format("r{:02d}_t{:04d}_{}.vtu", round, take_i, step);
            frame(tf_dir + "/" + name, true);
            tf_label.clear();
            tf_at_s = nullptr;
            tf_frames.push_back(tf_sub + "/" + name);
            std::ofstream p(tf_dir + ".pvd");
            p << "<?xml version=\"1.0\"?>\n<VTKFile type=\"Collection\" version=\"0.1\" "
                 "byte_order=\"LittleEndian\">\n  <Collection>\n";
            for (size_t i = 0; i < tf_frames.size(); ++i) {
                p << fmt::format(
                    "    <DataSet timestep=\"{}\" group=\"\" part=\"0\" file=\"{}\"/>\n",
                    i,
                    tf_frames[i]);
            }
            p << "  </Collection>\n</VTKFile>\n";
        };
        // Debug only (WMTK_GROW_TAKE_FRAMES): t3 in D(v) for the take at v, a vertex of O of t3:
        // every face of t3 allowed for v's band, the self clause read at v (forbidden: in O, not
        // in Cl St_O(v)).
        const auto tf_in_D_at = [&](const size_t v, const std::array<size_t, 3>& t3) {
            const int kv = band_v(v);
            const bool self_v = self_touch[size_t(kv)] != 0;
            const auto fv = [&](const size_t x) {
                return !allowed_vertex_k(kv, x) || (!self_v && inO_v(x) && x != v && !inO_e(v, x));
            };
            const auto fe = [&](const size_t a, const size_t b) {
                if (!allowed_edge_k(kv, a, b)) return true;
                if (self_v || !inO_e(a, b) || a == v || b == v) return false;
                for (const size_t f : get_incident_fids_for_edge(a, b)) {
                    const auto ws = oriented_tri_vids(f);
                    if ((ws[0] == v || ws[1] == v || ws[2] == v) && inO_f(f)) return false;
                }
                return true;
            };
            if (!allowed_face_k(kv, fid_of(t3[0], t3[1], t3[2]))) return false;
            for (int j = 0; j < 3; ++j) {
                if (fv(t3[j]) || fe(t3[j], t3[(j + 1) % 3])) return false;
            }
            return true;
        };
        // Framework, precondition (C) whenever the contract is called (PRECONDITION_C.md): every
        // allowed simplex of St(s) is in D(s), except simplices smaller than l_k. Necessary and
        // sufficient for every contract to reach all allowed space of St(s) up to l_k; safety and
        // topology need no precondition. By Lemma 0 the simplices that break it are the allowed
        // simplices of St(s) with a forbidden face: an allowed edge (s, x) with x forbidden, and
        // an allowed triangle (s, x, y) with x, y, (s, x), (s, y) or (x, y) forbidden. s itself is
        // not read as a forbidden face: a band vertex is forbidden only where O holds a forbidden
        // simplex (an input inside a touch region's interior, which DESIGN.md does not cover), and
        // there no subdivision puts a simplex at s in D(s). "Smaller": the size, the diameter of
        // the largest disk inside a triangle, below l_k (see breaking()). Returns the breaking
        // triangles with size >= l_k.
        const double l = l_term;
        const auto len = [&](const size_t a, const size_t b) { return (P(a) - P(b)).norm(); };
        struct Breaking
        {
            std::vector<std::array<size_t, 3>> tris;
            double diam = 0; // the largest size among them
            size_t size() const { return tris.size(); }
        };
        const auto breaking = [&]() {
            Breaking br;
            // Size is read on triangles only, and an edge (s, x) is smaller than l_k when every
            // triangle that holds it is. An edge carries no area; a triangle at it with a large
            // inside disk holds the forbidden x too, so it breaks (C) itself and its pass splits
            // (s, x). Why: with the edge's own length as its size, the edges from a band vertex
            // just above a forbidden segment to the segment's ends stay longer than l_k while the
            // vertex's height halves each pass (MEASURED 12-13, runs_12-13/claim_first3 first
            // try: 7 of 14 configs stopped in round 1 on a flat triangle; in gap2d_squares_none
            // 175 of 208 passes split edges only). So no edge gets a pass on its own.
            for (const size_t f : get_one_ring_fids_for_vertex(s)) {
                if (forb_f(f)) continue;
                const auto vs = oriented_tri_vids(f);
                bool forb_face = false;
                double perim = 0;
                for (int j = 0; j < 3; ++j) {
                    forb_face = forb_face || (vs[j] != s && forb_v(vs[j])) ||
                                forb_e(vs[j], vs[(j + 1) % 3]);
                    perim += len(vs[j], vs[(j + 1) % 3]);
                }
                // The size (Uday 12-13: "we can try"; the only measure since 12-13): "smaller than
                // l_k" read as the diameter of the largest disk inside the triangle,
                // 4 area / perimeter, instead of its longest edge. Why: the longest edge stays
                // >= l_k on a triangle that is long along a
                // forbidden segment while its height goes to 0, so the diameter guard never stops
                // the band's approach (TERMINATION_CHECK_12-13 T1a, termination_cycle_dstates.png:
                // the gap shrinks by 4 every two rounds, forever). A triangle whose largest disk
                // has diameter >= l_k has area >= pi l_k^2 / 16, and every split (centroid,
                // midpoint, the triangle beyond a split edge, a metric cut) at least halves the
                // area of each piece, so a passed triangle has a bounded number of splits in its
                // ancestry: finitely many passes (argument, not yet checked). MEASURED 12-13
                // (runs_12-13/page_inball against page_tol, WMTK_GROW_CLAIM_FIRST=1, the 64 cases,
                // no remeshing, the longest edge -> the inside disk): 64/64 converge both; O's
                // topology (components, Euler characteristic) the same in all 64; the same rounds
                // but dd_regions 5 -> 2, scene_d0.6_in 3 -> 2; the smallest gap from O to a
                // forbidden simplex 1.6e-5 delta -> >= 3.8e-2 delta (worst before: scene_d1.2
                // 1.6e-5, dd_c_in 4.8e-5, region 1.1e-4); vertices 96362 -> 77784; total time
                // 40.4 s -> 14.8 s; the front facing allowed space at most 1.0428 delta -> 1.0097.
                const Vector2d u = P(vs[1]) - P(vs[0]), w = P(vs[2]) - P(vs[0]);
                const double d =
                    perim > 0 ? 2.0 * std::abs(u.x() * w.y() - u.y() * w.x()) / perim : 0.0;
                if (!forb_face || d < l) continue;
                br.tris.push_back({{vs[0], vs[1], vs[2]}});
                br.diam = std::max(br.diam, d);
            }
            return br;
        };
        // Framework, restoring (C) (DESIGN.md, decisions; one pass per take and l_k as a guard:
        // Uday 12-13): if a triangle breaks (C) with size >= l_k (breaking()), those triangles get
        // ONE derived pass: each split at its centroid, then every edge of them at its midpoint,
        // each edge once. Not repeated: s stays on the front while breaking simplices remain, and
        // later takes refine again. One pass makes (C) exact unless a forbidden face goes through
        // s (PROOF_CHECK_C C8a; only at an end of a touch curve), where each pass halves the
        // diameter at s (C8b). A split of a link edge also splits the triangle beyond it, which
        // is why a batch's closed stars are disjoint.
        // MEASURED 12-13 (runs_12-13/C, FINDINGS.md): one pass always left no simplex breaking (C)
        // with diameter >= l_k. With self contact = no contact the passes cascade where O meets
        // itself: in the scene at delta 1.0, 95 of the 98 passes of rounds 1-3 came from the self
        // clause alone, and the claimed simplices grew from 802 (12-12) to 63742 in 30 rounds.
        {
            const Breaking br = breaking();
            if (mode == TAKE_CHECK) {
                --sd_take;
                return br.size() > 0;
            }
            if (br.size() > 0 && mode == TAKE_NO_SPLIT) {
                --sd_take; // no take: the frames number the takes that ran
                return false;
            }
            if (br.size() > 0) {
                if (tf_on) {
                    std::set<std::vector<size_t>> brk;
                    for (const auto& t3 : br.tris) {
                        std::vector<size_t> t(t3.begin(), t3.end());
                        std::sort(t.begin(), t.end());
                        brk.insert(t);
                    }
                    tf_frame(
                        "0_before",
                        fmt::format(
                            "before restoring (C): {} triangles break (C) (orange: allowed, "
                            "with a forbidden face; dark grey: forbidden for the take at s)",
                            br.tris.size()),
                        brk);
                }
                if (tf_round(round)) {
                    for (const auto& t3 : br.tris) {
                        bool other = false;
                        for (const size_t v : t3) {
                            other = other || (v != s && band_v(v) >= 0 && tf_in_D_at(v, t3));
                        }
                        ++tf_breaking;
                        tf_other += other;
                    }
                }
                if (gap_cut) {
                    // The gap cut (WMTK_GROW_GAP_CUT; 3D's, and PRECONDITION_C.md, G1 and G2):
                    // edges (s, w) of the breaking triangles split at their midpoints, each edge
                    // once. Which w: for a triangle with a forbidden edge at s, its two vertices
                    // but s; for any other, the vertices of its forbidden simplices off s. Then
                    // every edge of a breaking triangle that is not at s, not forbidden and has a
                    // forbidden end is split at its midpoint too. A breaking triangle whose
                    // forbidden faces lie off s has all their vertices cut away from s, so its
                    // pieces at s have no forbidden face and break (C) no more. A breaking
                    // triangle with a forbidden edge at s keeps it in every piece at s, wherever
                    // its edges are cut; the cut halves that piece, and later takes at s halve it
                    // again until its inside disk is below l_k. Each edge is cut at a point of its
                    // own, so the triangles sharing it agree.
                    // Why the midpoint: the first form cut each edge at min(l_k / 2, |s w| / 2)
                    // from w (from s at a forbidden edge at s), which leaves the piece (m, w, x)
                    // next to w of a triangle (s, w, x)
                    // with AMIPS of order |w x| / (l_k sin(angle at w)), and remeshing leaves it.
                    // MEASURED (runs_12-13/gap2d_64_lk0.02, the 64 at l_k 0.02 delta with
                    // remeshing, that form): all 64 converge, but the worst AMIPS rose from 19-40
                    // to 145-2367 in the double-disk cases, 25 triangles above AMIPS 100 (0 with
                    // the derived pass). 3D: AMIPS 5117-19350.
                    // Why only toward the forbidden simplices (Uday 12-16, 3D's rule): the cut of
                    // every edge also bisects the edges from s to its fellow front vertices,
                    // refining the front itself at each halving. MEASURED (3D, mac-mini 12-16):
                    // r2_c gap-cut splits 63,434 -> 29,397, 292 s -> 205 s; r10_d_in 44,845 ->
                    // 20,792, 249 s -> 121 s.
                    // Why the edges off s (Uday 12-15: "Gap cut also bisects x-y"): with the cuts
                    // at s alone a breaking triangle (s, x, y) with x forbidden never has (x, y)
                    // cut, so its piece (m, x, y) never changes while each take halves (m, x)
                    // again. MEASURED (12-15, runs_12-15/fdt/gap, with the then F-distance test):
                    // dd_c and dd_c_in stopped in round 2 with two vertices at one double
                    // position.
                    std::set<size_t> ws;
                    for (const auto& t3 : br.tris) {
                        bool at_s = false;
                        for (const size_t w : t3) at_s = at_s || (w != s && forb_e(s, w));
                        ++gap_tris;
                        gap_at_s += at_s;
                        // The vertices of the triangle's forbidden simplices off s.
                        std::set<size_t> wf;
                        if (!at_s) {
                            for (const size_t w : t3) {
                                if (w != s && forb_v(w)) wf.insert(w);
                            }
                            for (int j = 0; j < 3; ++j) {
                                const size_t a = t3[j], b = t3[(j + 1) % 3];
                                if (a != s && b != s && forb_e(a, b)) wf.insert({a, b});
                            }
                        }
                        for (const size_t w : t3) {
                            if (w == s) continue;
                            if (!at_s && !wf.empty() && !wf.count(w)) continue;
                            ws.insert(w);
                        }
                    }
                    // WMTK_GROW_SPACING (Uday 12-14): a cut closer than h to an alive take vertex
                    // is not made (two cuts on edges at w with angle theta lie l_k sin(theta / 2)
                    // apart). The triangles still breaking (C) after the cuts that were made get a
                    // centroid split, the derived pass's first step, which always passes (see the
                    // switch). Still one pass: s stays on the front while breaking simplices
                    // remain, and a later take restores again. MEASURED (WMTK_GROW_SEP_LOG,
                    // TERMINATION_QUALITY_PROPOSAL_12-14.md section 8): 3 of 37 to 53 gap cuts a
                    // run closer than l_k / 3 to an inserted vertex in dd_c, dd_d, dd_regions.
                    size_t cuts_made = 0, cuts_refused = 0, fallback = 0;
                    std::set<std::array<size_t, 2>> opp; // the edges off s with a forbidden end
                    for (const auto& t3 : br.tris) {
                        for (int j = 0; j < 3; ++j) {
                            const size_t a = t3[j], b = t3[(j + 1) % 3];
                            if (a == s || b == s || forb_e(a, b)) continue;
                            if (forb_v(a) || forb_v(b)) opp.insert(ekey(a, b));
                        }
                    }
                    const Rational half(0.5);
                    for (const size_t w : ws) {
                        if (spacing && !sp_take_far(P(s) + 0.5 * (P(w) - P(s)), size_t(-1))) {
                            ++cuts_refused;
                            continue;
                        }
                        split_mid(s, w, &half);
                        ++cuts_made;
                    }
                    for (const auto& [a, b] : opp) {
                        if (!try_tuple_from_edge({{a, b}}).has_value()) continue;
                        if (spacing && !sp_take_far((P(a) + P(b)) / 2.0, size_t(-1))) {
                            ++cuts_refused;
                            continue;
                        }
                        split_mid(a, b);
                        ++cuts_made;
                        ++gap_opp_cuts;
                    }
                    if (spacing) {
                        for (const auto& t3 : breaking().tris) {
                            split_centroid(t3);
                            ++fallback;
                        }
                        sp.gap_refused += cuts_refused;
                        sp.fallback += fallback;
                        if (cuts_refused == 0) sp.fallback_clean += fallback;
                    }
                    ++st.passes;
                    st.split_e += cuts_made;
                    st.split_f += fallback;
                    tf_frame(
                        "1_restoring",
                        fmt::format(
                            "restoring (C), the gap cut on {} triangles breaking (C): {} edge "
                            "splits",
                            br.tris.size(),
                            ws.size()),
                        {});
                } else {
                    const size_t v0 = vert_capacity();
                    std::set<std::array<size_t, 2>> es;
                    for (const auto& t3 : br.tris) {
                        for (int j = 0; j < 3; ++j) es.insert(ekey(t3[j], t3[(j + 1) % 3]));
                    }
                    StepMarks mk; // log only
                    for (const auto& [a, b] : es) {
                        if (sd_on)
                            mk.split.push_back(
                                {a, b, P(a), P(b), "restoring (C), an edge", len(a, b) / l, 0.5});
                    }
                    for (const auto& t3 : br.tris) split_centroid(t3);
                    // WMTK_GROW_SPACING (Uday 12-14): a midpoint closer than h to an alive take
                    // vertex is skipped. (C) is still restored by repeated passes: the centroids
                    // alone cut each breaking triangle into three of a third of its area
                    // (argued, not checked: TERMINATION_QUALITY_PROPOSAL_12-14.md, section 4).
                    size_t mids_made = 0;
                    for (const auto& [a, b] : es) {
                        if (spacing && !sp_take_far((P(a) + P(b)) / 2.0, size_t(-1))) {
                            ++sp.mid_refused;
                            continue;
                        }
                        split_mid(a, b);
                        ++mids_made;
                    }
                    ++st.passes;
                    st.split_f += br.tris.size();
                    st.split_e += mids_made;
                    if (sd_on) {
                        for (size_t v = v0; v < vert_capacity(); ++v) mk.fresh.push_back(v);
                        sd_step("restoring_C", mk);
                    }
                    tf_frame(
                        "1_restoring",
                        fmt::format(
                            "restoring (C), a derived pass on {} triangles breaking (C): {} "
                            "centroid splits, {} edge midpoint splits",
                            br.tris.size(),
                            br.tris.size(),
                            es.size()),
                        {});
                }
            }
        }
        const Breaking left = breaking();
        st.left += left.size();
        st.left_diam = std::max(st.left_diam, left.diam / l);
        // Claim-first (Uday 12-13): a take never runs where (C) does not hold up to l_k. After the
        // one pass that happens only where a forbidden face goes through s (PROOF_CHECK_C C8);
        // s stays on the front, and a later round refines again.
        if (mode == TAKE_RESTORED && left.size() > 0) {
            ++st.no_take;
            return true;
        }
        // Contract, the metric cut: each edge of D(s) from s, not in O, whose far end is past the
        // level set, is split where f_k crosses delta_k (the exact sphere trace from s, the
        // march's; strictly inside the edge, none if s is on the level set). It cuts only edges of
        // D(s), so it sees only allowed space. Framework, after each cut: the cut keeps (C)
        // (PROOF_CHECK_C C6, PROVEN: a new simplex at s lies in an old one at s; in D(s) gives in
        // D(s), small gives small, forbidden gives forbidden), so where (C) held at s up to l_k
        // before the cuts, a simplex breaking it with diameter >= l_k after a cut throws.
        size_t cuts_here = 0; // log only (WMTK_GROW_TAKE_FRAMES)
        if (within(s)) {
            for (const size_t x : link(s)) {
                if (inO_e(s, x) || !ds_e(s, x) || within(x)) continue;
                Vector2d p;
                size_t steps = 0;
                Rational fraction;
                if (!sphere_trace_on_edge(
                        [&](const Vector2d& q) { return dist_k(k, q); },
                        deltas[size_t(k)],
                        P(s),
                        P(x),
                        p,
                        steps,
                        fraction))
                    continue;
                if (!(fraction > Rational(0)) || !(fraction < Rational(1))) continue;
                // WMTK_GROW_SPACING (Uday 12-14): no cut where the crossing q lies within h of s
                // (f_k is 1-Lipschitz, so f_k(s) >= f_k(q) - h with h <= tol_k: s stands for the
                // crossing), nor where q lies closer than h to an alive take vertex. MEASURED
                // (WMTK_GROW_SEP_LOG, TERMINATION_QUALITY_PROPOSAL_12-14.md section 8): 0 to 4
                // metric cuts a run closer than l_k / 3 to an inserted vertex, the nearest at
                // 0.036 l_k, in dd_c, dd_d, dd_regions.
                if (spacing) {
                    const Vector2d q = P(s) + fraction.to_double() * (P(x) - P(s));
                    if ((q - P(s)).squaredNorm() < sp_h * sp_h) {
                        ++sp.cut_near_s;
                        continue;
                    }
                    if (!sp_take_far(q, size_t(-1))) {
                        ++sp.cut_refused;
                        continue;
                    }
                }
                const StepSplit sd_x{
                    s,
                    x,
                    P(s),
                    P(x),
                    "metric cut of an edge of D(s)",
                    (P(s) - P(x)).norm() / l,
                    fraction.to_double()};
                const size_t sd_m = split_from(s, x, fraction);
                sd_step("metric_cut", {{sd_x}, {sd_m}, {}});
                ++st.cuts;
                ++cuts_here;
                if (left.size() > 0) continue;
                const Breaking after = breaking();
                if (after.size() > 0) {
                    log_and_throw_error(
                        "EXPERIMENTAL_t_ops_grow: the contract broke (C): the metric cut of edge "
                        "({}, {}) of D(s) left {} simplices breaking (C) with diameter >= l_k "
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
        // The claim: every simplex of St(s) in D(s) (framework) and in no band, with every vertex
        // at f_k <= delta_k (contract), with its faces not in O; no join test. Without self-touch
        // every such claim meets O only in Cl St_O(s) and satisfies the cone condition, so O's
        // topology cannot change (DESIGN.md, PROVEN); with self-touch the old join test refused
        // every merge (12-12: 5 of 5 merge claims in the two-point run).
        std::set<std::vector<size_t>> C;
        const auto in_OC = [&](const std::vector<size_t>& t) {
            if (C.count(t)) return true;
            if (t.size() == 1) return band_v(t[0]) >= 0;
            if (t.size() == 2) return band_e(t[0], t[1]) >= 0;
            return band_f(fid_of(t[0], t[1], t[2])) >= 0;
        };
        const auto in_any = [&](const std::vector<size_t>& t) {
            if (t.size() == 1) return inO_v(t[0]);
            if (t.size() == 2) return inO_e(t[0], t[1]);
            return inO_f(fid_of(t[0], t[1], t[2]));
        };
        const auto allowed_s = [&](const std::vector<size_t>& t) {
            if (t.size() == 1) return allowed_vertex_k(k, t[0]);
            if (t.size() == 2) return ok_edge(t[0], t[1]);
            return ok_face(fid_of(t[0], t[1], t[2]));
        };
        const auto claim = [&](const std::vector<size_t>& sigma) {
            C.insert(sigma);
            std::vector<std::vector<size_t>> faces;
            for (const size_t v : sigma) faces.push_back({v});
            if (sigma.size() == 3) {
                faces.push_back({sigma[0], sigma[1]});
                faces.push_back({sigma[1], sigma[2]});
                faces.push_back({sigma[0], sigma[2]});
            }
            for (const auto& f : faces) {
                if (!in_OC(f) && allowed_s(f) && !in_any(f)) C.insert(f);
            }
        };
        // Contract, which simplices of D(s) the star claims (Uday 12-13, "for volume tags, it
        // selects faces, for edge tags ... edge simplices, and for points, points"): a simplex is
        // claimed on its own only where its tracked feature has its dimension, a triangle (always
        // in a region), an edge of a curve; every other simplex joins only as a face of a claimed
        // one. A vertex is never claimed alone (a point joins with the edge or triangle reaching
        // it, so each claim stays a cone from s). MEASURED before (runs_12-13/page, l_k = 0.1
        // delta): edges inside region ambient claimed alone beside small triangles left out of
        // D(s) by the l_k guard or the self clause, 1 in point, 1 in two_points, 2 in two_segments;
        // the hair's and the wall's edges (curves) are claimed alone as before.
        if (within(s)) {
            std::vector<std::vector<size_t>> cand;
            for (const size_t x : link(s)) {
                if (!inO_e(s, x) && ds_e(s, x) && within(x) &&
                    feature_dim[size_t(feature_e(s, x))] == 1)
                    cand.push_back({std::min(s, x), std::max(s, x)});
            }
            std::vector<std::vector<size_t>> tris;
            for (const size_t fid : std::vector<size_t>(get_one_ring_fids_for_vertex(s))) {
                if (inO_f(fid) || !Ds.f(fid)) continue;
                const auto vs = oriented_tri_vids(fid);
                if (!(within(vs[0]) && within(vs[1]) && within(vs[2]))) continue;
                std::vector<size_t> t{vs[0], vs[1], vs[2]};
                std::sort(t.begin(), t.end());
                tris.push_back(t);
            }
            std::sort(tris.begin(), tris.end());
            cand.insert(cand.end(), tris.begin(), tris.end());
            for (const auto& sigma : cand) claim(sigma);
        }
        for (const auto& t : C) {
            const bool inD = t.size() == 1   ? Ds.v(t[0])
                             : t.size() == 2 ? ds_e(t[0], t[1])
                                             : Ds.f(fid_of(t[0], t[1], t[2]));
            if (!inD) ++st.outside_D;
        }
        if (C.empty()) {
            ++st.n_nothing;
            if (cuts_here > 0)
                tf_frame(
                    "2_take",
                    fmt::format("take, {} metric cuts, nothing claimed", cuts_here),
                    {});
            return true;
        }
        for (const auto& t : C) {
            if (t.size() == 1) {
                if (inO_v(t[0])) ++in_two_bands;
                m_vertex_extra[t[0]].label = 2;
                if (t[0] >= vband.size()) vband.resize(vert_capacity(), -1);
                vband[t[0]] = k;
            } else if (t.size() == 2) {
                if (inO_e(t[0], t[1])) ++in_two_bands;
                m_edge_extra[eid_of(t[0], t[1])].label = 2;
                eband[ekey(t[0], t[1])] = k;
            } else {
                const size_t fid = fid_of(t[0], t[1], t[2]);
                if (inO_f(fid)) ++in_two_bands;
                m_face_extra[fid].label = 2;
                fband[fkey(fid)] = k;
            }
        }
        ++st.n_claimed;
        ++sp_since[2];
        st.simplices += C.size();
        sd_step("claim", {{}, {}, std::vector<std::vector<size_t>>(C.begin(), C.end())});
        tf_frame(
            "2_take",
            fmt::format("take, {} metric cuts, {} simplices claimed", cuts_here, C.size()),
            {});
        for (const auto& t : C) claimed_vs.insert(claimed_vs.end(), t.begin(), t.end());
        return true;
    };
    // A front vertex: a vertex of O whose star holds a simplex in no band.
    const auto on_front = [&](const size_t v) {
        if (band_v(v) < 0) return false;
        for (const size_t fid : get_one_ring_fids_for_vertex(v)) {
            if (band_f(fid) < 0) return true;
        }
        for (const size_t u : link(v)) {
            if (band_e(v, u) < 0) return true;
        }
        return false;
    };
    // The claim-first round order (Uday 12-13, "we can try this"; WMTK_GROW_REMESH's R1 and R2
    // run it): every take that can run without restoring (C) runs before any restoring. queue1
    // holds takes without restoring, queue2 vertices that need restoring, each lowest (f_k /
    // delta_k, k, f_k, id) first. A round starts with queue1 = its front. Pop v from queue1: off
    // the front, drop it; a simplex of St(v) breaks (C) with diameter >= l_k, push v to queue2
    // (once per round); else its take (metric cut and claim, unchanged). After every take that
    // changed the mesh, the vertices of O in Cl St(s) go to queue1 (and leave queue2). Only when
    // queue1 is empty, the first vertex of queue2, re-checked: its take without restoring if (C)
    // now holds, else restoring (C) and the take (none if (C) still breaks after the pass); then
    // queue1 is drained again. The round ends when both queues are empty; the takes run one at a
    // time. Why: in the scene at delta 1.0, round 1, take 6
    // (runs_12-13/C_frames/takes5_6_red_green.png), (x, s, w) broke (C) at s = 90 but lay in D(w)
    // for w = 256, which had joined O at take 3 of the same round and so waited for round 2; the
    // restoring pass at s left pieces no take could claim, and the slit grew from them. Claimed
    // first by w, (x, s, w) puts x in Cl St_O(s), and s claims (x, s, y) with no split. Draining
    // queue1 ends: a take queues vertices only after a claim or a split, framework splits come
    // only from queue2 (each vertex once per round), and the metric cut (the contract) is assumed
    // to split finitely; a safety count stops the run if queue1 pops exceed 100 x the vertices in
    // a round.
    // EXPERIMENTAL 12-13 (env WMTK_GROW_REMESH=1), a round of R1 and R2 in the round order (Uday
    // 12-16; see it, after the first drain), then R3, then the exit check. R1: queue1 = the
    // front, drained as the claim-first order drains it (above), a vertex past the level set
    // (f_k > delta_k + tol_k) skipped. R2: each restorable vertex of queue2 once (re-checked;
    // restoring (C) if it still breaks; the take). R3: remeshing of the whole mesh at the old
    // loop's target length l s (TOpsLoop2d.cpp, t_ops_loop()): length splits (R3a), length
    // collapses (R3b), swaps (R3c) and one smoothing pass (R3d), below. Every R3 operation keeps
    // (C) at the front vertices it touches (brk_c, below); the round logs how many front vertices
    // break (C) with a simplex not smaller than l_k after R3. One entry only: R3 changes O's
    // simplices through the engine's operations, which carry the labels (membership in O) but not
    // the band maps.
    const auto env_on = [](const char* name) {
        const char* e = std::getenv(name);
        return e != nullptr && std::string(e) == "1";
    };
    const bool remesh = env_on("WMTK_GROW_REMESH");
    // WMTK_GROW_SPACING ran with the earlier round orders only (removed 12-16 night); the round
    // order below has no port of it. As 3D's.
    if (spacing && remesh)
        log_and_throw_error("WMTK_GROW_SPACING runs only without WMTK_GROW_REMESH");
    if (spacing && !remesh)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_SPACING needs WMTK_GROW_REMESH (its exit check)");
    if (remesh && nb != 1)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: WMTK_GROW_REMESH takes one entry only");
    // Step 4 (12-17), 3D's (TOpsGrow3d.cpp, whose switches say why each exists) in 2D: R3 on the
    // engine's passes and the engine's tracked-feature rules, one switch per sub-step under 3D's
    // names, so one run environment drives both dimensions; each off = the loop as before. 2D
    // has no counterpart of WMTK_GROW_COLLAPSE_ENGINE_AMIPS (with WMTK_GROW_COLLAPSE_TRIWILD R3b's
    // AMIPS rule already is TriWild's bound, max(worst before, stop_energy),
    // TriOptimizerMesh::collapse_quality_allowed()), of WMTK_GROW_SURFACE_FLIP (2D swaps no
    // tracked edge) or of the claim test, and its quality step splits only (no collapse or swap
    // there to move onto the hooks).
    // WMTK_GROW_STEP4_LOG=1, log only: what the later sub-steps depend on, read where R3 starts
    // (step4_log_r3_start()), after each R3 phase (step4_after(), step4_stale()), around R3b and
    // R3d (un-rounded vertices), and the engine's refusals of R3b's tries.
    // MEASURED (12-17, the 65 2D cases at max_rounds 100, here and below each sub-step on the ones
    // before it; outputs byte-identical to the loop without it): at no phase a tracked edge with
    // no envelope in the loop or outside its labels' envelopes (up to 1111 tracked edges a case),
    // so 2D has no counterpart of 3D's WMTK_GROW_HOLD_TRACKED: a region edge the front lies along
    // keeps its class and its tubes (surface_envelope_for_edge()); no un-rounded vertex where R3b
    // starts or after R3d; every vertex of stored order 2 anchored (up to 2 on the wall, 6 on the
    // front, 103 neither, a case). Before the split hooks kept the state (EdgeSplittingTri.cpp):
    // vertices of I with m_is_on_input unset in dd_c, dd_c_in, dd_regions, dd_regions_in, dd_d and
    // dd_d_in; triangles with a stale stored quality where R3 starts, 158616 summed over round 1's
    // starts, 145 over the later rounds'.
    const bool step4_log = env_on("WMTK_GROW_STEP4_LOG");
    // WMTK_GROW_ROUND_AFTER=1: R3d ends with the engine's rounding sweep (round_all_vertices()), as
    // TriWild's local_operations() follows every smoothing pass with it. As 3D's. MEASURED: it
    // rounded no vertex in any round, outputs byte-identical; in 2D R3d's smoothing pass leaves
    // none un-rounded (WMTK_GROW_STEP4_LOG).
    const bool round_after = env_on("WMTK_GROW_ROUND_AFTER");
    // WMTK_GROW_SMOOTH_BALL=1: R3d moves an anchored tracked point (stored order 2, a feature point
    // id) off the wall and off the front as any vertex of its side: the engine's smoother holds it
    // inside its anchor's ball (smoothing_position_is_allowed(), feature_point_ball_contains()). A
    // tracked point with no anchor has no ball and stays frozen. As 3D's. MEASURED: 475 anchored
    // tracked points given a move (summed over the rounds), 11 moved, every anchor keeping a vertex
    // within its radius (feature_retention()); 6 outputs changed (dd_regions_contact, m6,
    // plain_point, point, region, two_points), none in its rounds or its final worst AMIPS.
    const bool smooth_ball = env_on("WMTK_GROW_SMOOTH_BALL");
    // WMTK_GROW_COLLAPSE_ENGINE_RULES=1: R3b's collapse runs under the engine's rules, as
    // TriWild's: m_t_ops off (the component's collapse hooks run their rules, not the
    // bookkeeping alone), TriWild's rules (m_op_rules), limit_collapse_length set as
    // WMTK_GROW_COLLAPSE_LIMIT_LEN, the engine's after-check on the tracked edges in place of
    // m_t_ops_hold. The stored quality the engine's AMIPS rule reads is refreshed where R3b starts
    // (the operations keep it after that). try_collapse()'s guards stay ahead of the engine's
    // call, less those the engine asks itself: the box rule, an inverted triangle, an edge left
    // long, the link condition of the curves; its AMIPS rule becomes the engine's
    // (TriOptimizerMesh::collapse_quality_allowed() on the fresh AMIPS), the same bound but for the
    // engine's exemption of an un-rounded a, which 3D's WMTK_GROW_COLLAPSE_ENGINE_AMIPS brought.
    // MEASURED: outputs byte-identical in all 65; no collapse admitted by the exemption (no vertex
    // is un-rounded); the engine's refusals of R3b's tries, summed over the passes and rounds, by
    // RemeshStats::e_why: an edge left long 106295, the box 4242, any other rule 21834.
    const bool collapse_engine_rules = env_on("WMTK_GROW_COLLAPSE_ENGINE_RULES");
    // WMTK_GROW_FEATURE_ENGINE=1 (with WMTK_GROW_COLLAPSE_ENGINE_RULES): try_collapse() no longer
    // holds the tracked features by their orders (a tracked point never removed; a curve vertex
    // only along a tracked edge); the engine's rules for them decide: the point ball
    // (collapse_breaks_feature_point()), every tracked edge left at b in its tubes, the collapsing
    // edge in them, a rounded vertex on a tracked edge never onto one off them, the component's
    // class rules (collapse_before_vertex()) and the link condition of the curves. As 3D's.
    // MEASURED: outputs byte-identical in all 65, the engine's rules refusing what the order rules
    // did: the point ball 7442, a on the input complex 8893, a on a region boundary 11757 (the
    // first failing rule, RemeshStats::e_why), in place of try_collapse()'s refusals.
    const bool feature_engine = env_on("WMTK_GROW_FEATURE_ENGINE");
    if (feature_engine && !collapse_engine_rules)
        log_and_throw_error(
            "WMTK_GROW_FEATURE_ENGINE runs only with WMTK_GROW_COLLAPSE_ENGINE_RULES");
    // WMTK_GROW_COLLAPSE_HOOKS=1 (with WMTK_GROW_COLLAPSE_ENGINE_RULES): try_collapse()'s rules
    // for O and the level set (o_rules_sub(), o_rules_front(), o_rules_link()) run inside the
    // engine's collapse, through its application hooks (m_t_ops_grow_collapse_vertex: first in
    // collapse_before_vertex(); m_t_ops_grow_collapse_last: O's link condition, last in
    // collapse_edge_before()), instead of before its call; try_collapse() keeps its queue and its
    // other guards. Each rule only reads the mesh, so where it runs decides only which guard
    // counts a refusal (2D's R3b has no skip rule). As 3D's. MEASURED: outputs byte-identical to
    // WMTK_GROW_FEATURE_ENGINE's in all 65.
    const bool collapse_hooks = env_on("WMTK_GROW_COLLAPSE_HOOKS");
    if (collapse_hooks && !collapse_engine_rules)
        log_and_throw_error(
            "WMTK_GROW_COLLAPSE_HOOKS runs only with WMTK_GROW_COLLAPSE_ENGINE_RULES");
    // WMTK_GROW_COLLAPSE_PASS=1 (with WMTK_GROW_COLLAPSE_HOOKS and WMTK_GROW_FEATURE_ENGINE): R3b
    // is the engine's collapse pass (collapse_all_edges(true)) on the refreshed stored quality,
    // with the hooks: its queue (both directions, shortest first, the new triangles' edges queued
    // again, a refused try retried where the mesh changed) in place of R3b's passes.
    // try_collapse()'s own guards then run nowhere: under the switches it needs they are the
    // engine's, but for the flat half of 4 (a new triangle at amips_q() >= MAX_ENERGY, which the
    // engine's AMIPS rule admits where a is un-rounded), which runs first in the hook. The hook
    // also sets the collapse's label writes (r3_fixup, collapse_fixup()), which 2D's operations
    // do not carry, from a and b. Where 2D differs from 3D: it needs WMTK_GROW_FEATURE_ENGINE,
    // since without it the order rules, which only try_collapse() asks, would run nowhere; there
    // is no quality step's collapse and no kept answers. The loop runs at num_threads 0 only
    // (thrown where it starts): the hooks keep state and the engine screens with dry runs only in
    // its parallel passes. MEASURED: all 65 converge; rounds summed 153 -> 162, the largest final
    // worst AMIPS 83.96 -> 96.8, wall summed 33.9 -> 41.7 s, 60 outputs changed; collapses 60055
    // -> 60023, in one pass a round (359 passes before). The rounds and the wall are m6's (3 -> 12
    // rounds, 5.8 -> 13.7 s): R1 and R2 of round 1 leave 40 triangles above stop_energy (worst
    // 1235); R3 leaves 3 (worst 630.3; without the switch 1, worst 139.2); after rounds 2 to 10,
    // 2 to 5 (worst 314.2, 210.1, 314.2, 210.1, ... after the quality step, which R3b leaves);
    // none after round 11 (worst 96.8). dd_d_in ends at worst 94.71 (66.8).
    const bool collapse_pass = env_on("WMTK_GROW_COLLAPSE_PASS");
    if (collapse_pass && !(collapse_hooks && feature_engine))
        log_and_throw_error(
            "WMTK_GROW_COLLAPSE_PASS runs only with WMTK_GROW_COLLAPSE_HOOKS and "
            "WMTK_GROW_FEATURE_ENGINE");
    // WMTK_GROW_COLLAPSE_PASS_REPEAT=1 (with WMTK_GROW_COLLAPSE_PASS; a measured variant): the
    // engine's collapse pass is called again while the last call collapsed an edge. Why: the
    // pass retries a refused try only where an end of it changed, and some of our rules read
    // further (the link conditions, O's order, (C)). As 3D's. MEASURED (the 65 2D cases, with
    // WMTK_GROW_COLLAPSE_PASS): all converge; rounds summed 162 and the largest final worst AMIPS
    // 96.8 (m6), as without it; 41 outputs changed; collapses 60023 -> 60101 in 377 calls (162);
    // wall summed 41.6 -> 45.8 s. m6, round 1: 861 -> 921 collapses in 4 calls, and R3 leaves the
    // same three triangles above stop_energy; 12 rounds, as without it.
    const bool collapse_pass_repeat = env_on("WMTK_GROW_COLLAPSE_PASS_REPEAT");
    if (collapse_pass_repeat && !collapse_pass)
        log_and_throw_error(
            "WMTK_GROW_COLLAPSE_PASS_REPEAT runs only with WMTK_GROW_COLLAPSE_PASS");
    // WMTK_GROW_QUALITY_TRACE=1, log only: the triangles above stop_energy where R3 starts,
    // followed through R3's operations (qt_begin(), qt_end()): for each, the operation that
    // removes it or brings it to stop_energy or below, the triangles above stop_energy the
    // operations at it make (followed too), and every try at it by kind, edge and outcome.
    // MEASURED (outputs byte-identical with it, the 65 cases with the switches through
    // WMTK_GROW_COLLAPSE_HOOKS, and with WMTK_GROW_COLLAPSE_PASS too): m6, round 1, 40 triangles
    // above stop_energy where R3 starts, in both runs. 30 end by the same operation; 8 by
    // another collapse in R3b (the engine's queue, which tries each direction as its own entry
    // and the edges the collapses make at once, took b -> a or another edge first), 2 survive
    // R3b and go to the quality step; none of these 10 is left after R3. The 3 left after R3 with
    // the pass (630.3, 210.1, 139.2) are the children of the quality step's split of edge
    // 2961-2956, made alike in both runs. Without the pass R3d's move of vertex 2991 takes the
    // first two below stop_energy (to 90.27 and 30.15); with it (C) refuses that move: near 2991
    // the pass collapsed 2817 -> 2220, 2818 -> 2220 and 2821 -> 2991, where R3b's own passes
    // collapsed 2818 -> 2817 and 2821 -> 2223 and kept 2817. In rounds 2 to 10 the quality step
    // splits the triangles above stop_energy, and R3d moves no corner of those it leaves: (C) at
    // 2961 and 2991, the side of the level set at the new vertices, front vertices off the level
    // set frozen.
    // WMTK_GROW_SWAP_HOOK=1: R3c's rules for O and the labels (never an edge of O's boundary or
    // one-dimensional part; both triangles of one tag set and one label) run in the engine's swap
    // through m_t_ops_grow_swap_hook (first in swap_edge_before()), instead of before its call;
    // R3c keeps its loop. Where 2D differs from 3D: the tag-and-label rule is the loop's, not the
    // engine's: the component asks it only under m_t_ops (swap_edge_before()), which also brings
    // t_ops_cannot_advance_kept(); the tracked and box edges are the engine's
    // (TriOptimizerMesh::swap_edge_before()), so the hook has no order-0 rule. MEASURED: outputs
    // byte-identical to WMTK_GROW_COLLAPSE_PASS's in all 65.
    const bool swap_hook = env_on("WMTK_GROW_SWAP_HOOK");
    // WMTK_GROW_SWAP_PASS=1 (with WMTK_GROW_SWAP_HOOK and WMTK_GROW_COLLAPSE_PASS): R3c is the
    // engine's swap pass (swap_all_edges()) on the refreshed stored quality, under TriWild's rules,
    // to convergence, longest first, in place of one pass over the edges. The hook also asks the
    // flat half of try_swap()'s geometry rule (a new triangle at amips_q() >= MAX_ENERGY) and sets
    // the swap's label writes (r3_fixup); the new edge already there, an inverted triangle and the
    // worst AMIPS not dropping are the engine's (swap_edge_before(), swap_quality_allowed()).
    // MEASURED: all 65 converge; rounds summed 162 -> 160 (dd_c_in and two_points one fewer), the
    // largest final worst AMIPS 96.8 (m6, unchanged), wall summed 41.5 -> 42.9 s, 62 outputs
    // changed; swaps 8279 -> 9163. The hook runs before the engine's refusal of a tracked edge, so
    // it counts those edges as two tracked features (21155) or as O's.
    const bool swap_pass = env_on("WMTK_GROW_SWAP_PASS");
    if (swap_pass && !(swap_hook && collapse_pass))
        log_and_throw_error(
            "WMTK_GROW_SWAP_PASS runs only with WMTK_GROW_SWAP_HOOK and WMTK_GROW_COLLAPSE_PASS");
    // A triangle's AMIPS (2 when equilateral), MAX_ENERGY when flat or inverted in doubles, as the
    // old loop reads it (t_ops_loop(), amips_q()).
    const auto amips_q = [&](const std::array<size_t, 3>& vs) {
        const std::array<double, 6> T = {
            {P(vs[0]).x(), P(vs[0]).y(), P(vs[1]).x(), P(vs[1]).y(), P(vs[2]).x(), P(vs[2]).y()}};
        const double q = wmtk::AMIPS2D_energy(T);
        if (std::isinf(q) || std::isnan(q) || q < 2 - 1e-3) return MAX_ENERGY;
        return q;
    };
    // s of an edge: the mean of its ends' sizing scalars, as the engine's gates read it.
    const auto sizing = [&](const size_t a, const size_t b) {
        return 0.5 *
               (m_vertex_attribute[a].m_sizing_scalar + m_vertex_attribute[b].m_sizing_scalar);
    };
    const double fdelta = deltas[0], ftol = tols[0]; // the one entry's
    const auto on_level_set = [&](const size_t v) { return std::abs(dist(v) - fdelta) <= ftol; };
    // The edges of the tracked curves (the envelope check, below), and R3's substructure for O:
    // O's edges in at most one triangle of O (its boundary, the domain wall included, and its
    // one-dimensional parts).
    const auto curve_e = [&](const size_t a, const size_t b) {
        return feature_dim[size_t(feature_e(a, b))] == 1;
    };
    const auto o_edge_e = [&](const size_t a, const size_t b) {
        if (!inO_e(a, b)) return false;
        size_t n = 0;
        for (const size_t f : get_incident_fids_for_edge(a, b)) n += inO_f(f);
        return n <= 1;
    };
    // The engine's substructure link condition (TriMesh::substructure_link_condition(), after
    // Vivodtzev et al.) with the substructure given by in_sub(x, y) on edges. The engine's own
    // reads its tracked edges (edge_is_on_surface(): outside t_ops_loop() the stored tracking of
    // the input partition), which are neither the tracked curves (the domain wall, an edge with
    // one triangle, is a curve here and is untracked there) nor O. For the collapse of (u, v):
    // refused if the edge is in the substructure less than both ends are (order: 0 on no edge of
    // it, 1 on two, 2 otherwise); else it needs Lk(u) ∩ Lk(v) = Lk(u, v) in the mesh coned at a
    // dummy vertex w over the substructure, and Lk(u) ∩ Lk(v) empty in the substructure.
    const auto sub_link_ok = [&](const size_t u, const size_t v, const auto& in_sub) {
        const auto sub_of = [&](const size_t x) {
            std::vector<size_t> n;
            for (const size_t y : link(x)) {
                if (in_sub(x, y)) n.push_back(y);
            }
            return n; // sorted, as link() is
        };
        const auto order = [](const size_t n) { return n == 0 ? 0 : n == 2 ? 1 : 2; };
        const std::vector<size_t> nu = sub_of(u), nv = sub_of(v);
        const int eo = in_sub(u, v) ? 1 : 0;
        if (eo < order(nu.size()) && eo < order(nv.size())) return false;
        // The substructure's links, also the coned mesh's edges (w, x).
        for (const size_t x : nu) {
            if (std::binary_search(nv.begin(), nv.end(), x)) return false;
        }
        // The mesh's link edges.
        const auto opposite = [&](const size_t f, const size_t x) {
            std::array<size_t, 2> e{{0, 0}};
            int j = 0;
            for (const size_t y : oriented_tri_vids(f)) {
                if (y != x) e[size_t(j++)] = y;
            }
            return ekey(e[0], e[1]);
        };
        std::set<std::array<size_t, 2>> lk_u;
        for (const size_t f : get_one_ring_fids_for_vertex(u)) lk_u.insert(opposite(f, u));
        for (const size_t f : get_one_ring_fids_for_vertex(v)) {
            if (lk_u.count(opposite(f, v))) return false;
        }
        // The link vertices: w is in both links iff both ends are on the substructure, and in
        // Lk(u, v) iff the edge is in it.
        if (!nu.empty() && !nv.empty() && eo == 0) return false;
        const std::vector<size_t> lu = link(u), lv = link(v);
        std::vector<size_t> common, lk_e;
        std::set_intersection(
            lu.begin(),
            lu.end(),
            lv.begin(),
            lv.end(),
            std::back_inserter(common));
        for (const size_t f : get_incident_fids_for_edge(u, v)) {
            for (const size_t x : oriented_tri_vids(f)) {
                if (x != u && x != v) lk_e.push_back(x);
            }
        }
        std::sort(lk_e.begin(), lk_e.end());
        return common == lk_e;
    };
    // Membership in O by the labels alone (R3 changes simplices; the band maps are read again
    // after it, assign_bands()): a vertex of O whose star holds a simplex off O, as on_front().
    const auto front_lbl = [&](const size_t v) {
        if (!inO_v(v)) return false;
        for (const size_t f : get_one_ring_fids_for_vertex(v)) {
            if (!inO_f(f)) return true;
        }
        for (const size_t u : link(v)) {
            if (!inO_e(v, u)) return true;
        }
        return false;
    };
    // A simplex made of two (a collapse's merged vertex or edge) is in I if either was, else in O
    // if either was: the collapse's image of I and of O, each a complex again.
    const auto merge_label = [](const int x, const int y) {
        return x == 1 || y == 1 ? 1 : x != 0 || y != 0 ? 2 : 0;
    };
    struct RemeshStats
    {
        size_t splits = 0, collapses = 0, passes = 0, short_left = 0, swaps = 0;
        // R3b's refusals in its last pass (the edges still shorter than 4/5 l s, and why), per
        // direction tried, by the first guard that refuses: tracked features (a tracked point; a
        // curve vertex off its curve; the curves' link condition), O (a vertex of O on no edge of
        // O; a vertex of O's boundary or one-dimensional part off them; their link condition),
        // the level set (b newly on the front off the level set; Rule V), geometry (a triangle
        // flat or inverted; the worst AMIPS rising), and the engine's collapse itself.
        size_t c_point = 0, c_off_curve = 0, c_curve_link = 0, c_o_alone = 0, c_off_o = 0,
               c_o_link = 0, c_join = 0, c_rule_v = 0, c_flat = 0, c_amips = 0, c_engine = 0;
        size_t c_take = 0; // WMTK_GROW_SPACING: a would be a take vertex removed
        size_t c_long = 0; // WMTK_GROW_COLLAPSE_LIMIT_LEN: an edge left longer than 4/3 l s
        // R3c's refusals: an edge of a tracked curve; of O's boundary or one-dimensional part;
        // two triangles of different tracked features; of different labels; the new edge already
        // an edge; a new triangle flat or inverted; the worst AMIPS not dropping; the engine.
        size_t s_curve = 0, s_o = 0, s_feature = 0, s_label = 0, s_exists = 0, s_flat = 0,
               s_amips = 0, s_engine = 0;
        size_t c_after = 0; // front vertices breaking (C) with diameter >= l_k after R3
        // The tracked features and O's boundary held (R3b, last pass): a wall vertex whose two
        // wall edges are not exactly collinear; a vertex of O's boundary or one-dimensional part
        // with other than two of their edges; with two not exactly collinear and not both on O's
        // boundary; on O's boundary with the new front edge off the tolerance band. (C) kept:
        // operations refused because a front vertex whose star they changed broke (C) after them
        // and not before: R3a split attempts (the engine's pass tries a refused split again where
        // the mesh changed since), R3b collapses (last pass; c_C_all over every pass), R3c swaps.
        // c_stale: vertices whose (C) state as R3 kept it (brk_c) disagrees with a fresh reading
        // after R3 (must be 0).
        size_t c_bend = 0, c_o_branch = 0, c_o_bend = 0, c_band = 0, c_C = 0, c_C_all = 0, s_C = 0,
               a_C = 0, c_stale = 0;
        // Tracked curve edges, the wall left out, after R3: all of them, and those the held
        // collapse's after-check does not test (no stored tracking, an end off the stored surface,
        // or no tube), per curve.
        size_t env_edges = 0;
        std::map<int, size_t> env_untested;
        // Seconds: R3a, R3b and R3c alone (the (C) readings, the orientation check and the
        // counts after them left out).
        double t_passes = 0;
        // R3d, the smoothing pass: vertices moved, of them on the front, on a tracked curve, a
        // tracked point; frozen (the domain wall, tracked points, front vertices on a curve,
        // front vertices off the level set by more than tol); refused by the side rule and by
        // (C); slide positions refused by the front edges' band (change G'), the sliding
        // vertices it left in place, the sliding vertices with a front edge outside the band
        // where the pass starts and those of them it left in place; the engine's counts
        // (smooth_vertex_2d()); front vertices off the level set by more than tol before and after;
        // seconds.
        size_t d_moved = 0, d_moved_front = 0, d_moved_curve = 0, d_moved_point = 0, d_wall = 0,
               d_point = 0, d_front_curve = 0, d_front_off = 0, d_side = 0, d_C = 0, d_band = 0,
               d_band_v = 0, d_band_pre = 0, d_band_v_pre = 0, d_accepted = 0, d_pre_inverted = 0,
               d_envelope = 0, d_inverted = 0, d_quality = 0, d_off_before = 0, d_off_after = 0;
        double t_smooth = 0;
        // Step 4: un-rounded vertices where R3b starts and after R3d's smoothing pass
        // (WMTK_GROW_STEP4_LOG); the vertices R3d's rounding sweep rounded, and the un-rounded
        // left after it (WMTK_GROW_ROUND_AFTER); anchored tracked points R3d gave a move
        // (WMTK_GROW_SMOOTH_BALL).
        size_t ur_b = 0, ur_d = 0, d_rounded = 0, ur_left = 0, d_ball = 0;
        // WMTK_GROW_STEP4_LOG with WMTK_GROW_COLLAPSE_ENGINE_RULES, over every R3b pass: the
        // engine's refusals of try_collapse()'s tries, by the first engine rule whose test, read
        // again after the refusal, fails (2D's engine counts none per reason; engine_why()): the
        // point ball, the class rules of collapse_before_vertex() (a on the input complex, on a
        // region boundary, on the offset), the edge left long, the box, a rounded vertex on a
        // tracked edge onto one off them, any other (the AMIPS rule on the stored quality, the
        // envelopes, the link conditions); and the collapses its AMIPS rule admitted only by its
        // exemption of an un-rounded a.
        std::array<size_t, 8> e_why{};
        size_t c_unround = 0;
        void take_refusals(const RemeshStats& o)
        {
            c_point = o.c_point;
            c_bend = o.c_bend;
            c_o_branch = o.c_o_branch;
            c_o_bend = o.c_o_bend;
            c_band = o.c_band;
            c_C = o.c_C;
            c_off_curve = o.c_off_curve;
            c_curve_link = o.c_curve_link;
            c_o_alone = o.c_o_alone;
            c_off_o = o.c_off_o;
            c_o_link = o.c_o_link;
            c_join = o.c_join;
            c_rule_v = o.c_rule_v;
            c_flat = o.c_flat;
            c_amips = o.c_amips;
            c_engine = o.c_engine;
            c_take = o.c_take;
            c_long = o.c_long;
        }
    };
    // (C) kept by every R3 operation (Uday 12-13): a front vertex whose star a split, a collapse
    // or a swap changes may break (C) with diameter >= l_k after it only if it did before (a
    // vertex the operation makes did not). Read by the take's own test (TAKE_CHECK, the
    // self-contact clause included) on the mesh as the operation left it, in the engine's
    // after-check (m_t_ops_grow_check, from invariants()), which rolls a refusal back. brk_c holds
    // each vertex's state as R3 has left it so far: an operation changes the closed stars of the
    // vertices of the triangles it made alone (labels included: a collapse merges b's and its
    // edges', the vertices of Lk(a, b) keep theirs), so only those are read again; the end of R3
    // checks every vertex against it. Why: R3 broke (C) where R2 had just restored it, a fixed
    // cycle (runs_12-13/remesh, scene_d0.6_r3, rounds 4-10: R2 restores one vertex, R3b
    // collapses the pieces, the same O every round).
    std::vector<char> brk_c;
    std::function<void()> r3_fixup; // the operation's label writes, before (C) is read
    size_t* r3_c_refused = nullptr; // the refusal count of the running operation's kind
    const auto breaks_c = [&](const size_t v) {
        TakeStats none;
        std::vector<size_t> none_vs;
        return on_front(v) && take(v, none, TAKE_CHECK, none_vs);
    };
    const auto r3_begin = [&]() {
        assign_bands();
        brk_c.assign(vert_capacity(), 0);
        for (const Tuple& t : get_vertices()) brk_c[t.vid(*this)] = breaks_c(t.vid(*this)) ? 1 : 0;
        // The band maps after the operation, written on the triangles it made alone. R3 takes
        // one entry (nb == 1, checked at the start), so a simplex of O is in band 0 wherever it
        // lies; an operation changes the labels or the existence of the simplices of the
        // triangles it made alone (above), so after it every simplex of O has an entry: from
        // r3_begin()'s assign_bands(), or from the operation that made it or put it in O. A
        // refused operation's entries stay for the simplices its rollback removes; no one reads
        // them (band_v(), band_e() and band_f() read the labels first, and a simplex of O made
        // again with the same vertices is in band 0 again). So every read between r3_begin()
        // and r3_end() gives what assign_bands() would: (C) here, and R3d's roles, which read
        // on_front() between operations. MEASURED (runs_12-13/remesh4, 16 scene runs, and
        // remesh4_64, the 64 cases in both placements: out_grow_mesh_end.vtu byte for byte the
        // same in all 144): with assign_bands() over the whole mesh here, each attempted
        // operation read every simplex; R3 summed over remesh4_64's 128 runs 3284 -> 206 s,
        // c_shape 548 -> 24 s (R3d, each move of which comes here, 457 -> 0.8 s), disks 366 ->
        // 25 s, the scene at delta 1.0 0.65 -> 0.27 s.
        m_t_ops_grow_check = [&](const std::vector<Tuple>& tris) {
            if (r3_fixup) r3_fixup();
            for (const Tuple& t : tris) {
                const auto t3 = oriented_tri_vids(t);
                for (size_t j = 0; j < 3; ++j) {
                    if (inO_v(t3[j])) set_vband(t3[j], 0);
                    if (inO_e(t3[j], t3[(j + 1) % 3])) eband[ekey(t3[j], t3[(j + 1) % 3])] = 0;
                }
                if (inO_f(t.fid(*this))) fband[fkey(t.fid(*this))] = 0;
            }
            std::set<size_t> vs;
            for (const Tuple& t : tris) {
                for (const size_t v : oriented_tri_vids(t)) vs.insert(v);
            }
            std::vector<std::pair<size_t, char>> now;
            for (const size_t v : vs) {
                const char b = breaks_c(v) ? 1 : 0;
                if (b && (v >= brk_c.size() || !brk_c[v])) {
                    ++*r3_c_refused;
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
    // The end of R3: the hook off; the band maps from the labels (the hook's entries for the
    // simplices a refused operation's rollback removed go); brk_c against a fresh reading at
    // every vertex.
    const auto r3_end = [&](RemeshStats& rs) {
        m_t_ops_grow_check = nullptr;
        assign_bands();
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            rs.c_stale += (breaks_c(v) ? 1 : 0) != (v < brk_c.size() ? brk_c[v] : 0);
        }
    };
    // R3a, length splits, the old loop's (t_ops_loop(), _2_length_split): the engine's pass
    // (split_all_edges()), longest first until no edge has length >= 4/3 l s (split_edge_is_due()),
    // through the engine's split (EdgeSplitMode::Optimization,
    // TriOptimizerMesh::split_edge_before() / _after()), which keeps the stored state R3 reads:
    // the surface flag, the box sides, the tags; the labels and EdgeExtra2d as the marching split
    // leaves them (split_adjust_position()). It brings the engine's containment check on a
    // tracked edge's halves, which throws. Returns the splits. Where 2D differs from 3D: 2D's
    // Optimization branch has no longest-edge wait (TopoOffsetTriMesh::split_edge_before(); the
    // engine's waits in a parallel pass only), so the serial pass's order is the marching one's.
    const auto r3a_split = [&](RemeshStats& rs) {
        m_edge_split_mode = EdgeSplitMode::Optimization;
        r3_c_refused = &rs.a_C;
        const size_t before = get_vertices().size();
        // WMTK_GROW_SPACING: every split here passes m_grow_spacing's test (see its declaration).
        m_grow_spacing.on = spacing;
        const size_t sp_refused0 = m_grow_spacing.refused;
        const auto sp_off = [&]() {
            m_grow_spacing.on = false;
            sp.a_refused += m_grow_spacing.refused - sp_refused0;
        };
        const size_t sep_m0 = vert_capacity();
        split_all_edges();
        for (size_t v = sep_m0; v < vert_capacity(); ++v) {
            if (tuple_from_vertex(v).is_valid(*this)) sep_note(v, 4);
        }
        sp_off();
        return get_vertices().size() - before;
    };
    // try_collapse()'s rules for O (2, o_rules_sub(), o_rules_link()) and for the level set (3,
    // o_rules_front()), each refusal counted in rs; lambdas so the engine's hooks can ask them too
    // (WMTK_GROW_COLLAPSE_HOOKS).
    const auto o_rules_sub = [&](const size_t a, const size_t b, RemeshStats& rs) {
        // 2. O: a vertex of O's boundary or one-dimensional part collapses only along them, and
        // a vertex of O on no edge of O (O's zero-dimensional part) has nothing to collapse
        // along; the link condition with them as the substructure. With the curves' rules these
        // keep O, and I (a union of tracked features), as complexes of the same topology. Held
        // (Uday 12-13): a vertex of them is removed only if it has two of their edges, exactly
        // collinear (a length split's midpoint is, and can go again), or, on O's boundary (edges
        // in one triangle of O), if the new front edge (b, c) stays in the trace's tolerance
        // band, its envelope: delta - tol <= f <= delta + tol on all of it (min_distance() and
        // max_distance(), f as the contract reads it, 0 where it meets I). A front vertex facing
        // forbidden space alone lies below delta - tol and stays. MEASURED (runs_12-13/remesh3,
        // the upper bound read at b and c only): where the front is concave seen from O, (b, c)
        // bowed outward, a later R3a split put its midpoint on the front at up to 1.429 delta
        // (scene_d0.2_sf; 10 front vertices facing allowed space above 1.01 delta in 7 of the 16
        // scene runs, none in remesh2), and no take removes it; with the bound on all of (b, c),
        // none above 1.0096 delta in the 16, with the same status, rounds, claims and worst
        // AMIPS in each. Why the band at all: a two-round cycle
        // (runs_12-13/remesh, scene_d0.8_r3's front vertex at 0.939 delta and scene_d1.2_r3's at
        // 0.965 delta: in the frames after the even rounds, gone after the odd ones; inferred,
        // not traced: R3a splits a long front edge inside the level set, the next take cuts the
        // outward edge at delta, R3b collapses the cut vertex along O's boundary onto a front
        // neighbour, and the front edge is long again).
        if (inO_v(a)) {
            bool on_edge = false;
            std::vector<size_t> sub; // a's neighbours along O's boundary and one-dimensional part
            for (const size_t y : link(a)) {
                if (!inO_e(a, y)) continue;
                on_edge = true;
                if (o_edge_e(a, y)) sub.push_back(y);
            }
            if (!on_edge) {
                ++rs.c_o_alone;
                return false;
            }
            if (!sub.empty() && !o_edge_e(a, b)) {
                ++rs.c_off_o;
                return false;
            }
            if (!sub.empty() && sub.size() != 2) {
                ++rs.c_o_branch;
                return false;
            }
            if (sub.size() == 2) {
                const size_t c = sub[0] == b ? sub[1] : sub[0];
                if (!is_inverted(std::array<size_t, 3>{{c, a, b}}) ||
                    !is_inverted(std::array<size_t, 3>{{b, a, c}})) {
                    const auto o_faces = [&](const size_t x, const size_t y) {
                        size_t n = 0;
                        for (const size_t f : get_incident_fids_for_edge(x, y)) n += inO_f(f);
                        return n;
                    };
                    if (o_faces(a, b) != 1 || o_faces(a, c) != 1) {
                        ++rs.c_o_bend;
                        return false;
                    }
                    if (!(bx->min_distance({{P(b), P(c)}}) >= fdelta - ftol &&
                          bx->max_distance({{P(b), P(c)}}) <= fdelta + ftol)) {
                        ++rs.c_band;
                        return false;
                    }
                }
            }
        }
        return true;
    };
    const auto o_rules_link = [&](const size_t a, const size_t b, RemeshStats& rs) {
        if (!sub_link_ok(a, b, o_edge_e)) {
            ++rs.c_o_link;
            return false;
        }
        return true;
    };
    const auto o_rules_front = [&](const size_t a, const size_t b, RemeshStats& rs) {
        // 3. The level set, the old loop's two rules (t_ops_loop(), _4_length_collapse) read on
        // O's labels and on_front()'s front: a collapse that puts b on the front needs b on the
        // level set; with b off it, no front vertex nearer the level set than b (on it, or less
        // far off it) leaves the front for b (Rule V): a, or a vertex c of Lk(a, b) whose star
        // loses its last simplex off O. The front after the collapse is read from the labels
        // merge_label() gives.
        const std::vector<size_t> la = link(a), lb = link(b);
        const auto in_link = [](const std::vector<size_t>& L, const size_t y) {
            return std::binary_search(L.begin(), L.end(), y);
        };
        const auto at_ab = [&](const size_t f) {
            const auto vs = oriented_tri_vids(f);
            return std::find(vs.begin(), vs.end(), a) != vs.end() &&
                   std::find(vs.begin(), vs.end(), b) != vs.end();
        };
        std::vector<size_t> opp; // Lk(a, b)
        for (const size_t f : get_incident_fids_for_edge(a, b)) {
            for (const size_t u : oriented_tri_vids(f)) {
                if (u != a && u != b) opp.push_back(u);
            }
        }
        bool b_front_after = false;
        if (inO_v(a) || inO_v(b)) {
            std::set<size_t> fs;
            for (const size_t f : get_one_ring_fids_for_vertex(a)) fs.insert(f);
            for (const size_t f : get_one_ring_fids_for_vertex(b)) fs.insert(f);
            for (const size_t f : fs) b_front_after = b_front_after || (!at_ab(f) && !inO_f(f));
            std::set<size_t> ys(la.begin(), la.end());
            ys.insert(lb.begin(), lb.end());
            for (const size_t y : ys) {
                if (y == a || y == b) continue;
                const bool in = (in_link(la, y) && inO_e(a, y)) || (in_link(lb, y) && inO_e(b, y));
                b_front_after = b_front_after || !in;
            }
        }
        if (b_front_after && !front_lbl(b) && !on_level_set(b)) {
            ++rs.c_join;
            return false;
        }
        if (!on_level_set(b)) {
            const auto front_after_c = [&](const size_t c) {
                if (!inO_v(c)) return false;
                for (const size_t f : get_one_ring_fids_for_vertex(c)) {
                    if (!at_ab(f) && !inO_f(f)) return true;
                }
                for (const size_t y : link(c)) {
                    if (y != a && y != b && !inO_e(c, y)) return true;
                }
                return !(inO_e(a, c) || inO_e(b, c));
            };
            const double gap_b = std::abs(dist(b) - fdelta);
            const auto nearer = [&](const size_t v) {
                return on_level_set(v) || std::abs(dist(v) - fdelta) < gap_b;
            };
            bool sinks = front_lbl(a) && nearer(a);
            for (const size_t c : opp) {
                sinks = sinks || (front_lbl(c) && nearer(c) && !front_after_c(c));
            }
            if (sinks) {
                ++rs.c_rule_v;
                return false;
            }
        }
        return true;
    };
    // The labels after a collapse a -> b, which 2D's hooks do not carry or rewrite from the
    // triangles (collapse_after_vertex()): b's, and the edges (b, y), merged; the vertices of
    // Lk(a, b) keep theirs. Read before it, written in its after-check (r3_fixup) before (C).
    std::map<size_t, EdgeExtra2d> fx_ex;
    std::vector<std::pair<size_t, int>> fx_opp;
    size_t fx_b = 0;
    int fx_label_b = 0;
    const auto collapse_fixup = [&](const size_t a, const size_t b) {
        const std::vector<size_t> la = link(a), lb = link(b);
        fx_ex.clear();
        for (const size_t y : la) {
            if (y != b) fx_ex[y] = m_edge_extra[eid_of(a, y)];
        }
        for (const size_t y : lb) {
            if (y == a) continue;
            const EdgeExtra2d& e = m_edge_extra[eid_of(b, y)];
            const auto it = fx_ex.find(y);
            if (it == fx_ex.end()) {
                fx_ex[y] = e;
            } else {
                it->second.label = merge_label(it->second.label, e.label);
                it->second.on_curve = it->second.on_curve || e.on_curve;
            }
        }
        fx_b = b;
        fx_label_b = merge_label(m_vertex_extra[a].label, m_vertex_extra[b].label);
        fx_opp.clear();
        for (const size_t f : get_incident_fids_for_edge(a, b)) {
            for (const size_t u : oriented_tri_vids(f)) {
                if (u != a && u != b) fx_opp.push_back({u, m_vertex_extra[u].label});
            }
        }
        r3_fixup = [&]() {
            m_vertex_extra[fx_b].label = fx_label_b;
            for (const auto& [c, l] : fx_opp) m_vertex_extra[c].label = l;
            for (const auto& [y, x] : fx_ex) m_edge_extra[eid_of(fx_b, y)] = x;
        };
    };
    // WMTK_GROW_STEP4_LOG with WMTK_GROW_COLLAPSE_ENGINE_RULES (RemeshStats::e_why): the first
    // engine rule, in TriOptimizerMesh::collapse_edge_before()'s order, whose test fails on the
    // state after the engine refused a -> b and rolled it back (feat0: m_feature_rejects before).
    const auto engine_why = [&](const size_t a, const size_t b, const size_t feat0) -> size_t {
        if (m_feature_rejects.load() > feat0) return 0;
        const VertexExtra2d &A = m_vertex_extra[a], &B = m_vertex_extra[b];
        if (((A.m_is_on_input || B.m_is_on_input) && (A.m_is_on_offset || B.m_is_on_offset)) ||
            (!m_collapse_limit_length && A.m_is_on_offset))
            return 3;
        if (A.m_is_on_input && !B.m_is_on_input) return 1;
        if (A.m_is_on_offset && !B.m_is_on_offset) return 3;
        if (A.m_is_on_region && !B.m_is_on_region) return 2;
        if (collapse_limit_len && collapse_leaves_long_edge(a, b)) return 4;
        const auto& pb = m_vertex_attribute[b].on_bbox_faces;
        for (const int k : m_vertex_attribute[a].on_bbox_faces) {
            if (std::find(pb.begin(), pb.end(), k) == pb.end()) return 5;
        }
        if (m_vertex_attribute[a].m_is_on_surface && m_vertex_attribute[a].m_is_rounded &&
            !m_vertex_attribute[b].m_is_on_surface)
            return 6;
        return 7;
    };
    // WMTK_GROW_COLLAPSE_HOOKS (see the switch): the rules above inside the engine's collapse,
    // for the try or pass under way (hook_rs: try_collapse() and R3b's engine pass set it around
    // their engine call; null elsewhere). hook_refused: one of them refused it (counted there,
    // not as the engine's).
    RemeshStats* hook_rs = nullptr;
    bool hook_refused = false;
    // WMTK_GROW_SWAP_HOOK (see the switch): as hook_rs, for the swaps.
    RemeshStats* swap_hook_rs = nullptr;
    bool swap_hook_refused = false;
    struct HookReset
    {
        TopoOffsetTriMesh& m;
        ~HookReset()
        {
            m.m_t_ops_grow_collapse_vertex = nullptr;
            m.m_t_ops_grow_collapse_last = nullptr;
            m.m_t_ops_grow_swap_hook = nullptr;
            m.m_t_ops_grow_collapse_offered = nullptr;
        }
    } hook_reset{*this};
    // WMTK_GROW_QUALITY_TRACE (see the switch), log only. qt: the triangles followed this round
    // (corners sorted; AMIPS where first seen and now; the triangle whose operation made it, -1
    // for one above stop_energy where R3 starts; the operation that made it and the one that
    // ended it; the tries at it). qtt: the try under way (kind 0 collapse a -> b, 1 swap of (a,
    // b), 2 move of a, 3 split of (a, b); the counters it counts into, as before it; the
    // engine's point-ball refusals before it; how far into the engine's collapse it came: 1 the
    // vertex hook, 2 the last hook; the followed triangles it can change).
    const bool qtrace = env_on("WMTK_GROW_QUALITY_TRACE");
    struct QtTri
    {
        std::array<size_t, 3> vs{};
        double q0 = 0., q = 0.;
        int parent = -1;
        std::string born, end;
        std::map<std::string, size_t> tries;
    };
    std::vector<QtTri> qt;
    std::string qt_phase;
    bool qt_in_pass = false;
    struct QtTry
    {
        bool open = false;
        int kind = 0, stage = 0;
        size_t a = 0, b = 0, feat = 0;
        RemeshStats* rs = nullptr;
        RemeshStats snap;
        std::array<long, 5> sm{};
        Vector2d pa = Vector2d::Zero();
        std::string note;
        std::vector<size_t> hit;
    } qtt;
    const auto qt_face_q = [&](const std::array<size_t, 3>& vs) -> double {
        for (const size_t v : vs) {
            if (!tuple_from_vertex(v).is_valid(*this)) return -1.;
        }
        if (!try_tuple_from_edge({{vs[0], vs[1]}}).has_value()) return -1.;
        for (const size_t f : get_incident_fids_for_edge(vs[0], vs[1])) {
            const auto w = oriented_tri_vids(f);
            if (std::find(w.begin(), w.end(), vs[2]) != w.end()) return amips_q(w);
        }
        return -1.;
    };
    // The triangles above stop_energy at the centers' rings not followed yet, followed from now.
    const auto qt_scan =
        [&](const std::vector<size_t>& centers, const int parent, const std::string& op) {
            for (const size_t c : centers) {
                if (!tuple_from_vertex(c).is_valid(*this)) continue;
                for (const size_t f : get_one_ring_fids_for_vertex(c)) {
                    const auto w = oriented_tri_vids(f);
                    const double q = amips_q(w);
                    if (!(q > m_params.stop_energy)) continue;
                    std::array<size_t, 3> k = w;
                    std::sort(k.begin(), k.end());
                    bool known = false;
                    for (const QtTri& t : qt) known = known || (t.end.empty() && t.vs == k);
                    if (!known) qt.push_back({k, q, q, parent, op, "", {}});
                }
            }
        };
    const auto qt_eval = [&](const std::string& op, const std::vector<size_t>& centers) {
        int first = -1;
        for (size_t i = 0; i < qt.size(); ++i) {
            if (!qt[i].end.empty()) continue;
            const double q = qt_face_q(qt[i].vs);
            if (q >= 0. && q > m_params.stop_energy) {
                qt[i].q = q;
                continue;
            }
            qt[i].end = q < 0. ? op + " removed it" : fmt::format("{} took it to {:.4g}", op, q);
            if (first < 0) first = int(i);
        }
        qt_scan(centers, first, op);
    };
    const auto qt_full_scan = [&](const std::string& op) {
        std::vector<size_t> all;
        for (const Tuple& t : get_vertices()) all.push_back(t.vid(*this));
        qt_eval(op, all);
    };
    // The engine's collapse rules between the vertex hook and the last hook, in its order
    // (TriOptimizerMesh::collapse_edge_before(), TopoOffsetTriMesh::collapse_edge_before()), on
    // the state after the refusal, which a refusal there leaves unchanged.
    const auto qt_before_why = [&](const size_t a, const size_t b) -> std::string {
        const VertexExtra2d &A = m_vertex_extra[a], &B = m_vertex_extra[b];
        const auto& VA = m_vertex_attribute;
        if (((A.m_is_on_input || B.m_is_on_input) && (A.m_is_on_offset || B.m_is_on_offset)) ||
            (!m_collapse_limit_length && A.m_is_on_offset) ||
            (A.m_is_on_offset && !B.m_is_on_offset))
            return "engine: class rule, offset";
        if (A.m_is_on_input && !B.m_is_on_input) return "engine: class rule, input";
        if (A.m_is_on_region && !B.m_is_on_region) return "engine: class rule, region";
        if (m_params.limit_collapse_length && collapse_leaves_long_edge(a, b))
            return "engine: an edge left long";
        for (const int k : VA[a].on_bbox_faces) {
            const auto& pb = VA[b].on_bbox_faces;
            if (std::find(pb.begin(), pb.end(), k) == pb.end()) return "engine: the box";
        }
        if (VA[a].m_is_on_surface && VA[a].m_is_rounded && !VA[b].m_is_on_surface)
            return "engine: the surface rule";
        double ring = 0.;
        for (const size_t f : get_one_ring_fids_for_vertex(a)) {
            ring = std::max(ring, m_face_attribute[f].m_quality);
        }
        for (const size_t f : get_one_ring_fids_for_vertex(a)) {
            std::array<size_t, 3> w = oriented_tri_vids(f);
            if (std::find(w.begin(), w.end(), b) != w.end()) continue;
            for (size_t& x : w) {
                if (x == a) x = b;
            }
            if (is_inverted(w)) return "engine: inverted";
            if (!TriOptimizerMesh::collapse_quality_allowed(a, f, get_quality(w), ring))
                return "engine: AMIPS on the stored quality";
        }
        if (VA[a].m_is_on_surface && VA[b].m_is_on_surface) {
            const EdgeAttributes& at = m_edge_attribute[eid_of(a, b)];
            if (!at.m_is_surface_fs && surface_segment_is_outside(a, b, at))
                return "engine: the collapsing edge outside its envelope";
        }
        if (!substructure_link_condition(edge_tuple(a, b)))
            return "engine: the link condition of the curves";
        return "engine: before the last hook, unclassified";
    };
    using QtCnt = size_t RemeshStats::*;
    const std::vector<std::pair<const char*, QtCnt>> qt_cnts = {
        {"tracked point", &RemeshStats::c_point},
        {"curve vertex off its curve", &RemeshStats::c_off_curve},
        {"wall not straight", &RemeshStats::c_bend},
        {"link condition of the curves", &RemeshStats::c_curve_link},
        {"O: no edge of O", &RemeshStats::c_o_alone},
        {"O: boundary vertex off it", &RemeshStats::c_off_o},
        {"O: other than two edges", &RemeshStats::c_o_branch},
        {"O: not straight", &RemeshStats::c_o_bend},
        {"O: new front edge off the band", &RemeshStats::c_band},
        {"O: link condition", &RemeshStats::c_o_link},
        {"b newly on the front off the level set", &RemeshStats::c_join},
        {"Rule V", &RemeshStats::c_rule_v},
        {"flat or inverted", &RemeshStats::c_flat},
        {"worst AMIPS rising", &RemeshStats::c_amips},
        {"edge left long", &RemeshStats::c_long},
        {"(C)", &RemeshStats::c_C},
        {"swap: tracked curve", &RemeshStats::s_curve},
        {"swap: O", &RemeshStats::s_o},
        {"swap: two tracked features", &RemeshStats::s_feature},
        {"swap: two labels", &RemeshStats::s_label},
        {"swap: new edge an edge", &RemeshStats::s_exists},
        {"swap: flat or inverted", &RemeshStats::s_flat},
        {"swap: worst AMIPS not dropping", &RemeshStats::s_amips},
        {"swap: (C)", &RemeshStats::s_C},
        {"swap: the engine", &RemeshStats::s_engine},
        {"move: side of the level set", &RemeshStats::d_side},
        {"move: (C)", &RemeshStats::d_C},
        {"move: front edge off the band", &RemeshStats::d_band}};
    const auto qt_sm = [&]() {
        const auto& r = m_smooth_rejects;
        return std::array<long, 5>{
            {long(r.accepted.load()),
             long(r.already_inverted.load()),
             long(r.envelope.load()),
             long(r.inverted.load()),
             long(r.quality.load())}};
    };
    const char* qt_kind[] = {"collapse", "swap", "move", "split"};
    const auto qt_end = [&](const int done_in = -1) {
        if (!qtt.open) return;
        qtt.open = false;
        const size_t a = qtt.a, b = qtt.b;
        bool done = done_in == 1;
        if (done_in < 0) {
            done = qtt.kind == 0   ? !tuple_from_vertex(a).is_valid(*this)
                   : qtt.kind == 2 ? P(a) != qtt.pa
                                   : false;
        }
        std::string why;
        if (done) {
            why = "done";
        } else if (!qtt.note.empty()) {
            why = qtt.note;
        } else {
            if (qtt.rs) {
                for (const auto& [name, m] : qt_cnts) {
                    if ((*qtt.rs).*m != qtt.snap.*m) {
                        why = name;
                        break;
                    }
                }
            }
            if (why.empty() && qtt.kind == 0) {
                if (m_feature_rejects.load() > qtt.feat) {
                    why = "engine: the point ball";
                } else if (qtt.stage == 1) {
                    why = qt_before_why(a, b);
                } else if (qtt.stage == 2) {
                    why = "engine: its after-check, not (C)";
                } else {
                    why = "engine: before the vertex hook";
                }
            }
            if (why.empty() && qtt.kind == 2) {
                const auto sm = qt_sm();
                const char* names[] = {
                    "move: the engine accepted, not moved",
                    "move: the engine, pre-inverted",
                    "move: the engine, envelope",
                    "move: the engine, inverted",
                    "move: the engine, quality"};
                for (int k = 4; k >= 0 && why.empty(); --k) {
                    if (sm[size_t(k)] != qtt.sm[size_t(k)]) why = names[k];
                }
                if (why.empty()) why = "move: no try";
            }
            if (why.empty()) why = "refused";
        }
        const std::string op = qtt.kind == 2 ? fmt::format("{}: move {}", qt_phase, a)
                                             : fmt::format(
                                                   "{}: {} {}{}{}",
                                                   qt_phase,
                                                   qt_kind[qtt.kind],
                                                   a,
                                                   qtt.kind == 0 ? "->" : "-",
                                                   b);
        for (const size_t i : qtt.hit) {
            if (qt[i].end.empty()) ++qt[i].tries[op + " " + why];
        }
        if (done) {
            qt_eval(op, qtt.kind == 0 ? std::vector<size_t>{b} : std::vector<size_t>{a, b});
        }
    };
    const auto qt_begin = [&](const int kind,
                              const size_t a,
                              const size_t b,
                              RemeshStats* rs,
                              const std::string& note) {
        if (!qtrace) return;
        qt_end();
        qtt.hit.clear();
        for (size_t i = 0; i < qt.size(); ++i) {
            if (!qt[i].end.empty()) continue;
            const auto& k = qt[i].vs;
            const bool ha = std::find(k.begin(), k.end(), a) != k.end();
            const bool hb = std::find(k.begin(), k.end(), b) != k.end();
            if ((kind == 0 || kind == 2) ? ha : (ha && hb)) qtt.hit.push_back(i);
        }
        if (qtt.hit.empty()) return;
        qtt.open = true;
        qtt.kind = kind;
        qtt.a = a;
        qtt.b = b;
        qtt.rs = rs;
        if (rs) qtt.snap = *rs;
        qtt.feat = m_feature_rejects.load();
        qtt.stage = 0;
        qtt.sm = qt_sm();
        qtt.pa = P(a);
        qtt.note = note;
    };
    // Where R3 starts: the triangles above stop_energy, followed from now.
    const auto qt_start = [&]() {
        qt.clear();
        qtt.open = false;
        for (const size_t f : all_fids()) {
            const auto w = oriented_tri_vids(f);
            const double q = amips_q(w);
            if (!(q > m_params.stop_energy)) continue;
            std::array<size_t, 3> k = w;
            std::sort(k.begin(), k.end());
            qt.push_back({k, q, q, -1, "R1 and R2", "", {}});
        }
    };
    // The followed triangles still above stop_energy, each edge's squared length over R3b's
    // threshold (collapsing_l2 s^2, s the ends' mean sizing scalar).
    const auto qt_lengths = [&](const char* where) {
        for (size_t i = 0; i < qt.size(); ++i) {
            if (!qt[i].end.empty()) continue;
            const auto& k = qt[i].vs;
            std::string r;
            for (int j = 0; j < 3; ++j) {
                const size_t x = k[size_t(j)], y = k[size_t((j + 1) % 3)];
                const double sr = sizing(x, y);
                r += fmt::format(
                    "{}{}-{} {:.3g}",
                    j ? ", " : "",
                    x,
                    y,
                    (P(x) - P(y)).squaredNorm() / (m_params.collapsing_l2 * sr * sr));
            }
            logger().info(
                "\t[grow] round {} (WMTK_GROW_QUALITY_TRACE) after {}: #{} ({}, {}, {}) AMIPS "
                "{:.4g}, "
                "edges l^2 / (collapsing_l2 s^2): {}",
                round,
                where,
                i,
                k[0],
                k[1],
                k[2],
                qt[i].q,
                r);
        }
    };
    const auto qt_log = [&]() {
        for (size_t i = 0; i < qt.size(); ++i) {
            const QtTri& t = qt[i];
            std::string tr;
            for (const auto& [k, n] : t.tries)
                tr += fmt::format("{}{} x{}", tr.empty() ? "" : "; ", k, n);
            logger().info(
                "\t[grow] round {} (WMTK_GROW_QUALITY_TRACE): #{} ({}, {}, {}) AMIPS {:.4g} made "
                "by "
                "{} (from #{}); {}; tries: {}",
                round,
                i,
                t.vs[0],
                t.vs[1],
                t.vs[2],
                t.q0,
                t.born,
                t.parent,
                t.end.empty() ? fmt::format("still above stop_energy after R3 ({:.4g})", t.q)
                              : t.end,
                tr.empty() ? "none" : tr);
        }
    };
    if (qtrace) {
        m_t_ops_grow_collapse_offered = [&](const size_t v1, const size_t v2) {
            if (qt_in_pass) qt_begin(0, v1, v2, hook_rs, "");
        };
    }
    if (collapse_hooks) {
        m_t_ops_grow_collapse_vertex = [&](const size_t a, const size_t b) {
            if (qtt.open && qtt.kind == 0 && qtt.a == a && qtt.b == b)
                qtt.stage = std::max(qtt.stage, 1);
            if (hook_rs == nullptr) return true;
            // WMTK_GROW_COLLAPSE_PASS: try_collapse()'s 4, its flat half (see the switch).
            if (collapse_pass) {
                for (const size_t f : get_one_ring_fids_for_vertex(a)) {
                    std::array<size_t, 3> ws = oriented_tri_vids(f);
                    if (std::find(ws.begin(), ws.end(), b) != ws.end()) continue;
                    for (size_t& w : ws) {
                        if (w == a) w = b;
                    }
                    if (amips_q(ws) >= MAX_ENERGY) {
                        ++hook_rs->c_flat;
                        hook_refused = true;
                        return false;
                    }
                }
            }
            hook_refused = !(o_rules_sub(a, b, *hook_rs) && o_rules_front(a, b, *hook_rs));
            // WMTK_GROW_COLLAPSE_PASS: the collapse's label writes, for the (C) check.
            if (!hook_refused && collapse_pass) collapse_fixup(a, b);
            return !hook_refused;
        };
        m_t_ops_grow_collapse_last = [&](const size_t a, const size_t b) {
            if (qtt.open && qtt.kind == 0 && qtt.a == a && qtt.b == b) qtt.stage = 2;
            if (hook_rs == nullptr) return true;
            hook_refused = !o_rules_link(a, b, *hook_rs);
            return !hook_refused;
        };
    }
    // R3b's collapse a -> b (b keeps its place), if every guard passes; rs counts the refusals.
    // The collapse runs through the engine's collapse_edge() with the old loop's hooks
    // (m_t_ops: the engine's bookkeeping of the stored state, none of its rules; invariants()
    // refuses an inverted triangle, exactly). Face labels and tags keep their slots; the edge
    // labels (EdgeExtra2d, with on_curve, which edge_own_tags_held() reads) and the vertex labels
    // the hooks do not carry or rewrite from the faces (collapse_after_vertex()) are written in
    // its after-check (r3_fixup) from merge_label(), read before it, and (C) is read after them.
    const auto try_collapse = [&](const size_t a, const size_t b, RemeshStats& rs) {
        // 0. WMTK_GROW_SPACING (Uday 12-14, R-del): a take vertex is never removed (b -> a may
        // still pass). MEASURED (WMTK_GROW_SEP_LOG, TERMINATION_QUALITY_PROPOSAL_12-14.md section
        // 8): R3b removed 54% to 70% of the inserted vertices, the cycle this rule ends (the cut
        // vertex collapsed onto a front neighbour, the front edge long again; see 2 below).
        if (spacing && sp_is_take(a)) {
            ++rs.c_take;
            return false;
        }
        // 1. Tracked features held (Uday 12-13: "that region cannot shrink, it has to be held"):
        // a tracked point is never removed; a vertex of a curve only by a collapse onto its
        // neighbour on that curve; the link condition with the curves as the substructure. R3
        // reads the engine's orders (TriOptimizerMesh::substructure_order_of_vertex(),
        // TriMesh::get_order_of_edge(): the stored tracked edges, the anchors), which leave the
        // wall out: a point (order 2; 3D's order 3) is never removed, a curve vertex (order 1)
        // only along a tracked edge. Each curve held to its envelope, the old loop's
        // (TOpsLoop2d.cpp, _4_length_collapse): the engine's after-check under m_t_ops_hold holds
        // every tracked edge the collapse leaves at b inside the tubes of the boundaries it lies on
        // (collapse_edge_after(); the per-tag tubes of build_boundary_envelopes() at load, eps =
        // envelope_size_rel x the bbox diagonal). The domain wall is in no tube: the engine's box
        // rule (TriOptimizerMesh::collapse_edge_before()), every side of a a side of b
        // (on_bbox_faces, the sides of a vertex's wall edges), the wall being the box. MEASURED
        // (runs_12-13/remesh, a curve vertex collapsing along its curve at any angle): the
        // forbidden region R3, a closed curve with no point, lost 4.8% to 61% of its area, and O
        // grew over part of where it had been; with every curve held exactly
        // (runs_12-13/remesh2) the curve vertices that could not go left worse triangles. As
        // 3D's.
        // WMTK_GROW_FEATURE_ENGINE: the engine's rules in their place (see the switch).
        if (!feature_engine) {
            const size_t oa = substructure_order_of_vertex(a);
            if (oa == 2) {
                ++rs.c_point;
                return false;
            }
            if (oa == 1 && get_order_of_edge({{a, b}}) != 1) {
                ++rs.c_off_curve;
                return false;
            }
        }
        // WMTK_GROW_COLLAPSE_ENGINE_RULES: the engine's (TriOptimizerMesh::collapse_edge_before()),
        // the same test.
        const auto& pb = m_vertex_attribute[b].on_bbox_faces;
        for (const int k : m_vertex_attribute[a].on_bbox_faces) {
            if (collapse_engine_rules) break;
            if (std::find(pb.begin(), pb.end(), k) == pb.end()) {
                ++rs.c_bend;
                return false;
            }
        }
        // The link condition with the curves: the engine's condition on its stored substructure
        // (TriMesh::substructure_link_condition(), no hook: the stored tracked edges, the
        // anchors), the wall left out. Where 2D differs from 3D: 2D's collapse runs no classical
        // link condition (TriMesh::collapse_edge()); with the box rule above the wall's cone has
        // nothing to refuse (a wall vertex goes only onto a vertex on its sides, along its wall
        // edge). WMTK_GROW_COLLAPSE_ENGINE_RULES: the engine's (the component's unconditional call,
        // TopoOffsetTriMesh::collapse_edge_before()), the same test.
        if (!collapse_engine_rules && !substructure_link_condition(edge_tuple(a, b))) {
            ++rs.c_curve_link;
            return false;
        }
        // 2 and 3 (o_rules_sub(), o_rules_link(), o_rules_front(), above).
        // WMTK_GROW_COLLAPSE_HOOKS: inside the engine's collapse instead (see the switch).
        if (!collapse_hooks &&
            !(o_rules_sub(a, b, rs) && o_rules_link(a, b, rs) && o_rules_front(a, b, rs)))
            return false;
        const auto at_ab = [&](const size_t f) {
            const auto vs = oriented_tri_vids(f);
            return std::find(vs.begin(), vs.end(), a) != vs.end() &&
                   std::find(vs.begin(), vs.end(), b) != vs.end();
        };
        // 4. Geometry, the old loop's: no triangle the collapse makes inverted or flat (exact
        // orientation, is_inverted(); and in doubles, amips_q()), and their worst AMIPS no
        // higher than the worst of the triangles at a it replaces or removes.
        double worst_before = 0., worst_after = 0.;
        bool flat = false;
        for (const size_t f : get_one_ring_fids_for_vertex(a)) {
            const auto vs = oriented_tri_vids(f);
            worst_before = std::max(worst_before, amips_q(vs));
            if (at_ab(f)) continue;
            std::array<size_t, 3> ws = vs;
            for (size_t& w : ws) {
                if (w == a) w = b;
            }
            // WMTK_GROW_COLLAPSE_ENGINE_RULES: the engine's (collapse_cache_faces()), the same
            // test. The flat half (amips_q() at MAX_ENERGY) stays: the engine's AMIPS rule admits
            // such a triangle where a is un-rounded.
            flat = flat || (!collapse_engine_rules && is_inverted(ws));
            worst_after = std::max(worst_after, amips_q(ws));
        }
        if (flat || worst_after >= MAX_ENERGY) {
            ++rs.c_flat;
            return false;
        }
        // WMTK_GROW_COLLAPSE_ENGINE_RULES: the engine's rule in its place (see the switch).
        const bool amips_old =
            worst_after >
            (collapse_triwild ? std::max(worst_before, m_params.stop_energy) : worst_before);
        if (collapse_engine_rules
                ? !TriOptimizerMesh::collapse_quality_allowed(a, b, worst_after, worst_before)
                : amips_old) {
            ++rs.c_amips;
            return false;
        }
        // WMTK_GROW_COLLAPSE_ENGINE_RULES: the engine's (limit_collapse_length), the same test.
        if (collapse_limit_len && !collapse_engine_rules && collapse_leaves_long_edge(a, b)) {
            ++rs.c_long;
            return false;
        }
        collapse_fixup(a, b);
        Tuple e = edge_tuple(a, b);
        if (e.vid(*this) != a) e = e.switch_vertex(*this); // the engine retires the tuple's vertex
        r3_c_refused = &rs.c_C;
        const size_t c_C0 = rs.c_C;
        const bool t_ops_was = m_t_ops;
        const OpRules rules_was = m_op_rules;
        const bool limit_was = m_params.limit_collapse_length;
        if (collapse_engine_rules) { // see the switch
            m_t_ops = false;
            m_op_rules = OpRules::TriWild;
            m_params.limit_collapse_length = collapse_limit_len;
        } else {
            m_t_ops = true;
            m_t_ops_hold.local() = 1;
        }
        hook_rs = collapse_hooks ? &rs : nullptr;
        hook_refused = false;
        const size_t feat0 = m_feature_rejects.load();
        std::vector<Tuple> made;
        const bool done = collapse_edge(e, made);
        hook_rs = nullptr;
        m_t_ops_hold.local() = 0;
        m_t_ops = t_ops_was;
        m_op_rules = rules_was;
        m_params.limit_collapse_length = limit_was;
        r3_fixup = nullptr;
        if (!done && rs.c_C == c_C0 && !hook_refused) {
            ++rs.c_engine;
            if (step4_log && collapse_engine_rules) ++rs.e_why[engine_why(a, b, feat0)];
        }
        if (done) {
            rs.c_unround += collapse_engine_rules && amips_old ? 1 : 0;
            sep_retire(a);
            ++sp_since[1];
        }
        return done;
    };
    // R3b, length collapses, the old loop's gate and order (t_ops_loop(), _4_length_collapse):
    // the edges shorter than 4/5 l s (collapsing_l2), shortest first, each tried a -> b, then
    // b -> a; passes until a pass collapses none (each collapse removes a vertex, so it ends).
    const auto r3b_collapse = [&](RemeshStats& rs) {
        // WMTK_GROW_COLLAPSE_PASS (see the switch): the engine's pass, its stored quality
        // refreshed where R3b starts (WMTK_GROW_COLLAPSE_ENGINE_RULES), the hooks counting into rs.
        if (collapse_pass) {
            hook_rs = &rs;
            r3_c_refused = &rs.c_C;
            const bool t_ops_was = m_t_ops;
            const OpRules rules_was = m_op_rules;
            const bool limit_was = m_params.limit_collapse_length;
            m_t_ops = false;
            m_op_rules = OpRules::TriWild;
            m_params.limit_collapse_length = collapse_limit_len;
            while (true) {
                const size_t nv0 = get_vertices().size();
                if (qtrace) qt_phase = fmt::format("R3b engine pass {}", rs.passes + 1);
                qt_in_pass = qtrace;
                collapse_all_edges(true);
                qt_end();
                qt_in_pass = false;
                ++rs.passes;
                const size_t n = nv0 - get_vertices().size();
                rs.collapses += n;
                if (!collapse_pass_repeat || n == 0) break;
            }
            m_t_ops = t_ops_was;
            m_op_rules = rules_was;
            m_params.limit_collapse_length = limit_was;
            hook_rs = nullptr;
            r3_fixup = nullptr;
            rs.c_C_all = rs.c_C;
            for (const auto& [a, b] : all_edges()) {
                const double sr = sizing(a, b), l2 = (P(a) - P(b)).squaredNorm();
                if (l2 < m_params.collapsing_l2 * sr * sr) ++rs.short_left;
            }
            return;
        }
        while (true) {
            RemeshStats pass;
            std::vector<std::pair<double, std::array<size_t, 2>>> short_edges;
            for (const auto& [a, b] : all_edges()) {
                const double sr = sizing(a, b), l2 = (P(a) - P(b)).squaredNorm();
                if (l2 < m_params.collapsing_l2 * sr * sr) short_edges.push_back({l2, {{a, b}}});
            }
            std::sort(short_edges.begin(), short_edges.end());
            size_t done = 0;
            if (qtrace) qt_phase = fmt::format("R3b pass {}", rs.passes + 1);
            for (const auto& [l2, ab] : short_edges) {
                for (int dir = 0; dir < 2; ++dir) {
                    const size_t a = ab[size_t(dir)], b = ab[size_t(1 - dir)];
                    if (!tuple_from_vertex(a).is_valid(*this) ||
                        !tuple_from_vertex(b).is_valid(*this) ||
                        !try_tuple_from_edge({{a, b}}).has_value())
                        break;
                    qt_begin(0, a, b, &pass, "");
                    const bool ok = try_collapse(a, b, pass);
                    qt_end(ok ? 1 : 0);
                    if (ok) {
                        ++done;
                        break;
                    }
                }
            }
            ++rs.passes;
            rs.collapses += done;
            rs.c_C_all += pass.c_C;
            for (size_t i = 0; i < rs.e_why.size(); ++i) rs.e_why[i] += pass.e_why[i];
            rs.c_unround += pass.c_unround;
            if (done == 0) {
                rs.take_refusals(pass);
                rs.short_left = short_edges.size();
                return;
            }
        }
    };
    // WMTK_GROW_SPACING, the quality step (Uday 12-14; TERMINATION_QUALITY_PROPOSAL_12-14.md,
    // section 5, option (a)), once per round after R3b: each triangle with AMIPS above
    // stop_energy, worst first, if it still exists, gets its longest edge split at the midpoint
    // through R3a's split path (EdgeSplitMode::Midpoint, the split hooks, the (C) after-check)
    // and m_grow_spacing's test. A split is an insertion, so the loop goes on; when every one is
    // refused nothing is counted and the loop can stop. No quality bound follows: a refused
    // midpoint says nothing about the triangle's shape or size.
    const auto r3q_quality = [&]() {
        const auto bad_tris = [&]() {
            std::vector<std::pair<double, std::array<size_t, 3>>> bad;
            for (const size_t fid : all_fids()) {
                const auto vs = oriented_tri_vids(fid);
                const double q = amips_q(vs);
                if (q > m_params.stop_energy) bad.push_back({q, vs});
            }
            return bad;
        };
        auto bad = bad_tris();
        sp.q_bad_before += bad.size();
        std::sort(bad.begin(), bad.end(), [](const auto& x, const auto& y) {
            return x.first != y.first ? x.first > y.first : x.second < y.second;
        });
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        r3_c_refused = &sp.q_C;
        // EXPERIMENTAL 12-15: with WMTK_GROW_QUALITY_EXIT and the spacing off, the splits run
        // unrefused.
        m_grow_spacing.on = spacing;
        for (const auto& [q, t3] : bad) {
            if (!try_tuple_from_edge({{t3[0], t3[1]}}).has_value()) continue;
            bool exists = false;
            for (const size_t f : get_incident_fids_for_edge(t3[0], t3[1])) {
                const auto vs = oriented_tri_vids(f);
                exists = exists || std::find(vs.begin(), vs.end(), t3[2]) != vs.end();
            }
            if (!exists) continue;
            size_t a = t3[0], b = t3[1];
            for (int j = 1; j < 3; ++j) {
                const size_t x = t3[size_t(j)], y = t3[size_t((j + 1) % 3)];
                if ((P(x) - P(y)).squaredNorm() > (P(a) - P(b)).squaredNorm()) {
                    a = x;
                    b = y;
                }
            }
            const Tuple e = edge_tuple(a, b);
            reserve_free_slots(cell_slot_bound(e), 1);
            const size_t m0 = vert_capacity(), refused0 = m_grow_spacing.refused, c0 = sp.q_C;
            std::vector<Tuple> made;
            qt_begin(3, a, b, nullptr, "");
            const bool ok = split_edge(e, made);
            qt_end(ok ? 1 : 0);
            if (ok) {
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
        sp.q_bad_after += bad_tris().size();
        sp_q_last = sp.q_split;
    };
    // R3c's swap of edge (a, b), if every guard passes: never an edge of a curve (the domain wall
    // included), of O's boundary or of a one-dimensional part of O; both triangles in one region
    // and with one label (so one membership in O, and the new triangles, which take the old ones'
    // slots, keep I); no new triangle inverted or flat; the worst AMIPS of the two strictly
    // lower. Through the engine's swap_edge() (the base's swap hooks, under
    // TriWild's rules: its AMIPS rule, no energy rule); edge labels written in its after-check,
    // as above.
    //
    // R3 reads the engine's stored state: the edge neither tracked (edge_is_on_surface()) nor on
    // the box (is_edge_on_bbox()), and the two triangles of one tag set (one region). As 3D's.
    // WMTK_GROW_SWAP_HOOK (see the switch): try_swap()'s rules for O and the labels inside the
    // engine's swap; with WMTK_GROW_SWAP_PASS also its flat half and the swap's label writes
    // (r3_fixup: the four rim edges keep their records, the new edge takes the triangles' label),
    // which try_swap() otherwise sets itself.
    std::vector<std::pair<std::array<size_t, 2>, EdgeExtra2d>> fx_rim;
    EdgeExtra2d fx_made;
    std::array<size_t, 2> fx_cd{{0, 0}};
    if (swap_hook) {
        m_t_ops_grow_swap_hook = [&](const Tuple& t) {
            if (swap_hook_rs == nullptr) return true;
            const auto opps = t.switch_faces(*this);
            if (opps.size() != 1) return true; // the engine's (TriMesh::swap_edge())
            const size_t v1 = t.vid(*this), v2 = t.switch_vertex(*this).vid(*this);
            swap_hook_refused = true;
            if (o_edge_e(v1, v2)) {
                ++swap_hook_rs->s_o;
                return false;
            }
            const size_t g1 = t.fid(*this), g2 = opps[0].fid(*this);
            if (m_face_attribute[g1].tags != m_face_attribute[g2].tags) {
                ++swap_hook_rs->s_feature;
                return false;
            }
            if (m_face_extra[g1].label != m_face_extra[g2].label) {
                ++swap_hook_rs->s_label;
                return false;
            }
            if (swap_pass) {
                // try_swap()'s new triangles: g1 swaps v2 for v3, g2 swaps v1 for v4.
                const size_t v3 = opps[0].switch_edge(*this).switch_vertex(*this).vid(*this);
                const size_t v4 = t.switch_edge(*this).switch_vertex(*this).vid(*this);
                std::array<size_t, 3> n1 = oriented_tri_vids(g1), n2 = oriented_tri_vids(g2);
                for (size_t& w : n1) {
                    if (w == v2) w = v3;
                }
                for (size_t& w : n2) {
                    if (w == v1) w = v4;
                }
                if (amips_q(n1) >= MAX_ENERGY || amips_q(n2) >= MAX_ENERGY) {
                    ++swap_hook_rs->s_flat;
                    return false;
                }
                fx_rim.clear();
                for (const auto& [x, y] : std::array<std::array<size_t, 2>, 4>{
                         {{{v1, v3}}, {{v2, v3}}, {{v1, v4}}, {{v2, v4}}}})
                    fx_rim.push_back({{{x, y}}, m_edge_extra[eid_of(x, y)]});
                fx_made = EdgeExtra2d();
                fx_made.label = m_face_extra[g1].label;
                fx_cd = {{v3, v4}};
                r3_fixup = [&]() {
                    for (const auto& [xy, x] : fx_rim) m_edge_extra[eid_of(xy[0], xy[1])] = x;
                    m_edge_extra[eid_of(fx_cd[0], fx_cd[1])] = fx_made;
                };
            }
            swap_hook_refused = false;
            return true;
        };
    }
    const auto try_swap = [&](const size_t a, const size_t b, RemeshStats& rs) {
        if (edge_is_on_surface({{a, b}}) || is_edge_on_bbox({{a, b}})) {
            ++rs.s_curve;
            return false;
        }
        const Tuple t = edge_tuple(a, b);
        const auto opps = t.switch_faces(*this);
        if (opps.size() != 1) return false;
        // WMTK_GROW_SWAP_HOOK: these three in the hook instead (see the switch).
        if (!swap_hook && o_edge_e(a, b)) {
            ++rs.s_o;
            return false;
        }
        const size_t g1 = t.fid(*this), g2 = opps[0].fid(*this);
        if (!swap_hook && m_face_attribute[g1].tags != m_face_attribute[g2].tags) {
            ++rs.s_feature;
            return false;
        }
        if (!swap_hook && m_face_extra[g1].label != m_face_extra[g2].label) {
            ++rs.s_label;
            return false;
        }
        // The engine's swap (TriMesh::swap_edge()): face g1 swaps v2 for v3, g2 swaps v1 for v4.
        const size_t v1 = t.vid(*this), v2 = t.switch_vertex(*this).vid(*this);
        const size_t v3 = opps[0].switch_edge(*this).switch_vertex(*this).vid(*this);
        const size_t v4 = t.switch_edge(*this).switch_vertex(*this).vid(*this);
        const std::vector<size_t> l3 = link(v3);
        if (std::binary_search(l3.begin(), l3.end(), v4)) {
            ++rs.s_exists;
            return false;
        }
        std::array<size_t, 3> n1 = oriented_tri_vids(g1), n2 = oriented_tri_vids(g2);
        const double worst_before = std::max(amips_q(n1), amips_q(n2));
        for (size_t& w : n1) {
            if (w == v2) w = v3;
        }
        for (size_t& w : n2) {
            if (w == v1) w = v4;
        }
        const double worst_after = std::max(amips_q(n1), amips_q(n2));
        if (is_inverted(n1) || is_inverted(n2) || worst_after >= MAX_ENERGY) {
            ++rs.s_flat;
            return false;
        }
        if (!(worst_after < worst_before)) {
            ++rs.s_amips;
            return false;
        }
        std::vector<std::pair<std::array<size_t, 2>, EdgeExtra2d>> rim;
        for (const auto& [x, y] :
             std::array<std::array<size_t, 2>, 4>{{{{v1, v3}}, {{v2, v3}}, {{v1, v4}}, {{v2, v4}}}})
            rim.push_back({{{x, y}}, m_edge_extra[eid_of(x, y)]});
        EdgeExtra2d made_e;
        made_e.label = m_face_extra[g1].label;
        // The engine's AMIPS rule reads the stored quality, which the loop does not keep.
        m_face_attribute[g1].m_quality = get_quality(g1);
        m_face_attribute[g2].m_quality = get_quality(g2);
        r3_fixup = [&]() {
            for (const auto& [xy, x] : rim) m_edge_extra[eid_of(xy[0], xy[1])] = x;
            m_edge_extra[eid_of(v3, v4)] = made_e;
        };
        r3_c_refused = &rs.s_C;
        const size_t s_C0 = rs.s_C;
        const OpRules saved_rules = m_op_rules;
        m_op_rules = OpRules::TriWild;
        swap_hook_rs = swap_hook ? &rs : nullptr;
        swap_hook_refused = false;
        std::vector<Tuple> made;
        const bool done = swap_edge(t, made);
        swap_hook_rs = nullptr;
        m_op_rules = saved_rules;
        r3_fixup = nullptr;
        if (!done && rs.s_C == s_C0 && !swap_hook_refused) ++rs.s_engine;
        return done;
    };
    // R3c, swaps: one pass over the edges, longest first.
    const auto r3c_swap = [&](RemeshStats& rs) {
        // WMTK_GROW_SWAP_PASS (see the switch): the engine's pass, the hook counting into rs.
        if (swap_pass) {
            for (const Tuple& f : get_faces()) {
                m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
            }
            swap_hook_rs = &rs;
            r3_c_refused = &rs.s_C;
            const OpRules saved_rules = m_op_rules;
            m_op_rules = OpRules::TriWild;
            rs.swaps = swap_all_edges();
            m_op_rules = saved_rules;
            swap_hook_rs = nullptr;
            r3_fixup = nullptr;
            return;
        }
        std::vector<std::pair<double, std::array<size_t, 2>>> es;
        for (const auto& [a, b] : all_edges()) {
            es.push_back({(P(a) - P(b)).squaredNorm(), {{a, b}}});
        }
        std::sort(es.begin(), es.end(), [](const auto& x, const auto& y) {
            return x.first != y.first ? x.first > y.first : x.second < y.second;
        });
        for (const auto& [l2, ab] : es) {
            if (!try_tuple_from_edge({{ab[0], ab[1]}}).has_value()) continue;
            qt_begin(1, ab[0], ab[1], &rs, "");
            const bool ok = try_swap(ab[0], ab[1], rs);
            qt_end(ok ? 1 : 0);
            rs.swaps += ok ? 1 : 0;
        }
    };
    // R3d, one smoothing pass, the old loop's (TOpsLoop2d.cpp, t_ops_loop(), smoothing; Uday
    // 12-13): the engine's pass (smooth_all_vertices(1)) under TriWild's rules, AMIPS, the stored
    // quality refreshed first (its veto reads it), the frames off, m_t_ops on as around the
    // collapses (the tubes read the tags as stored). The vertex rules read the grow loop's O
    // (on_front(), the labels) through m_t_ops_grow_smooth_role and m_t_ops_grow_side_ok, not
    // the loop's face-label sides, which miss O's one- and zero-dimensional parts:
    //  - the domain wall and the tracked points frozen; a vertex of a tracked curve moves by the
    //    engine's held move, inside its tube (the per-tag tubes, eps), as in the old loop;
    //  - a front vertex frozen on a curve, or off the level set by more than tol (stopped by a
    //    forbidden region or by l_k: a jump to delta is a take's job); else it slides on the
    //    level set (smooth_front_on_level_set()). Invariant (change G', Uday 12-13): a slide
    //    takes no front edge at the vertex further outside the trace's tolerance band
    //    [delta - tol, delta + tol] than it was before the slide, on either side. For each
    //    front edge at the vertex (O's edges at it in at most one triangle of O, o_edge_e()),
    //    g_min and g_max the least and greatest f on all of the edge (min_distance() and
    //    max_distance(), the test R3b reads for the front edge a collapse makes), a position
    //    is accepted iff after the move g_min >= min(delta - tol, g_min before) and g_max <=
    //    max(delta + tol, g_max before) (m_t_ops_grow_front_ok). A front edge inside the band
    //    stays inside; one outside it (a take's) gets no further out. The side rule's form
    //    below, no new constant. Smoothing changes no topology, so the front edges at the
    //    vertex are the same before and after the move. MEASURED (runs_12-13/remesh4_64, with
    //    no rule): square_small_in's front vertex v268 slid 35 delta along the level set, past
    //    where the level set turns, and its front edge (v268, v278) became a chord whose
    //    middle lay at 23 delta; the largest f / delta along a front edge rose from at most
    //    1.06 to 4.6-23 in the small shapes (square_small_in, plus_small, triangle_small_in,
    //    circle_small_in). With the band test alone, every front edge at the vertex inside
    //    the band after the move (change G, runs_12-13/remesh5_64): square_small_in 1.010, but
    //    a sliding vertex with a front edge a take had left outside the band could not move
    //    (1256 of the 1324 sliding vertices it left in place), and the scene's worst AMIPS,
    //    median over its 16 runs, rose 6.52 -> 11.7 (runs_12-13/remesh5). With G'
    //    (runs_12-13/remesh6): that median is 6.52 again, 173 sliding vertices left in place
    //    (G 499); on the 64 at l_k 0.02 delta (runs_12-13/remesh6_64_lk0.02) the median is 7.66
    //    (G 9.51), cases above 10 26 (G 31), the largest f / delta along a front edge 1.370 (G
    //    1.388), 729 sliding vertices left in place (G 1767);
    //  - a vertex of O off the front may not end with f above max(delta + tol, f where it
    //    started), a vertex off O not below min(delta - tol, f where it started) (the old loop's
    //    t_ops_side_excess() rule);
    //  - every move refused if a triangle inverts, by the engine's quality veto, or if a front
    //    vertex whose star it changed newly breaks (C) (invariants(), m_t_ops_grow_check, as for
    //    the splits, collapses and swaps).
    // Its moves are not changes for convergence (a round with R1 quiet ends the run).
    // R3 reads the engine's stored state: a vertex's feature dimension is 2 minus its stored
    // order (TriOptimizerMesh::substructure_order_of_vertex(); 3D's 3 minus), and the wall is the
    // box rule's sides (on_bbox_faces; smooth_before() refuses those vertices too). As 3D's.
    const auto feature_dim_v = [&](const size_t v) {
        return 2 - int(substructure_order_of_vertex(v));
    };
    // Whether v has a feature point anchor, the engine's ball (feature_point_ball_contains()).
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
        // Per vertex at the pass's start (labels and connectivity do not change in it, and a
        // vertex's own f only by its own move): its role, its side (1 O off the front, 2 off O),
        // f and position.
        const size_t nv = vert_capacity();
        std::vector<char> role(nv, 0), side(nv, 0);
        std::vector<double> f0(nv, 0.);
        std::vector<Vector2d> was(nv);
        // Whether each front edge at v (o_edge_e()), v at position q, lies inside delta +- tol on
        // all of it. pre_out: a sliding vertex with a front edge outside it where the pass starts
        // (a take's front edge).
        const auto front_in_band = [&](const size_t v, const Vector2d& q) {
            for (const size_t u : link(v)) {
                if (!o_edge_e(v, u)) continue;
                if (!(bx->min_distance({{q, P(u)}}) >= fdelta - ftol &&
                      bx->max_distance({{q, P(u)}}) <= fdelta + ftol))
                    return false;
            }
            return true;
        };
        std::vector<char> pre_out(nv, 0);
        std::vector<char> qt_why(nv, 0); // WMTK_GROW_QUALITY_TRACE: why frozen, as counted
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            was[v] = P(v);
            f0[v] = dist(v);
            const bool wall = !m_vertex_attribute[v].on_bbox_faces.empty();
            const int fd = feature_dim_v(v);
            if (wall) {
                ++rs.d_wall;
                qt_why[v] = 1;
            } else if (fd == 0 && !(smooth_ball && anchored_v(v) && !on_front(v))) {
                ++rs.d_point;
                qt_why[v] = 2;
            } else if (on_front(v)) {
                if (fd == 1) {
                    ++rs.d_front_curve;
                    qt_why[v] = 3;
                } else if (!on_level_set(v)) {
                    ++rs.d_front_off;
                    qt_why[v] = 4;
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
                rs.d_ball += fd == 0; // WMTK_GROW_SMOOTH_BALL: an anchored tracked point
            }
        }
        // WMTK_GROW_SPACING (Uday 12-14, R-move): a move that ends a take vertex closer than h to
        // another alive take vertex is undone. The engine's pass is serial and each vertex's move
        // ends in invariants(), whose last check is m_t_ops_grow_check: a refusal there rolls back
        // that one move, nothing having moved since it began. The vertex is the one the role was
        // last read for: the engine reads it in every move before the move. Tested before (C),
        // whose check records the state it reads.
        // MEASURED (WMTK_GROW_SEP_LOG, TERMINATION_QUALITY_PROPOSAL_12-14.md section 8): no move
        // of an inserted vertex ended closer than l_k / 3 to another, in 6 runs.
        size_t sp_cur = size_t(-1);
        const auto check_was = m_t_ops_grow_check;
        if (spacing) {
            m_t_ops_grow_check = [&, check_was](const std::vector<Tuple>& tris) {
                if (sp_is_take(sp_cur) && !sp_take_far(P(sp_cur), sp_cur)) {
                    ++sp.d_undone;
                    return false;
                }
                return check_was(tris);
            };
        }
        m_t_ops_grow_smooth_role = [&](const size_t v) {
            sp_cur = v;
            if (qtrace && (!qtt.open || qtt.a != v)) {
                const char* frozen[] = {
                    "",
                    "move: frozen, the wall",
                    "move: frozen, a tracked point",
                    "move: frozen, a front vertex on a curve",
                    "move: frozen, a front vertex off the level set"};
                qt_begin(2, v, v, &rs, v < nv ? frozen[int(qt_why[v])] : "");
            }
            return v < nv ? int(role[v]) : 0;
        };
        m_t_ops_grow_side_ok = [&](const size_t v, const Vector2d& p) {
            if (v >= nv || side[v] == 0) return true;
            const double f = bx->distance(p);
            const bool ok = side[v] == 1 ? f <= std::max(fdelta + ftol, f0[v])
                                         : f >= std::min(fdelta - ftol, f0[v]);
            rs.d_side += ok ? 0 : 1;
            return ok;
        };
        std::vector<char> band_refused(nv, 0);
        m_t_ops_grow_front_ok = [&](const size_t v, const Vector2d& x, const Vector2d& q) {
            for (const size_t u : link(v)) {
                if (!o_edge_e(v, u)) continue;
                const double lo = std::min(fdelta - ftol, bx->min_distance({{x, P(u)}}));
                const double hi = std::max(fdelta + ftol, bx->max_distance({{x, P(u)}}));
                if (bx->min_distance({{q, P(u)}}) >= lo && bx->max_distance({{q, P(u)}}) <= hi)
                    continue;
                ++rs.d_band;
                if (v < nv) band_refused[v] = 1;
                return false;
            }
            return true;
        };
        r3_c_refused = &rs.d_C;
        for (const Tuple& f : get_faces()) {
            m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
        }
        const OpRules saved_rules = m_op_rules;
        const bool t_ops_was = m_t_ops, frames = m_params.debug_output;
        m_op_rules = OpRules::TriWild;
        m_t_ops = true;
        m_params.debug_output = false;
        smooth_all_vertices(1);
        qt_end();
        if (step4_log) rs.ur_d = count_unrounded();
        // WMTK_GROW_ROUND_AFTER: the engine's rounding sweep. A rounding moves no double position
        // (it sets the exact position to it) and is refused if a triangle at the vertex inverts;
        // it asks no invariants(), so it is not checked against (C), as smooth_before()'s rounding
        // is not; the end of R3 reads every vertex's (C) again (c_stale). As 3D's.
        if (round_after) {
            rs.d_rounded = round_all_vertices();
            rs.ur_left = count_unrounded();
        }
        m_params.debug_output = frames;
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
            rs.d_moved_curve += fd == 1;
            rs.d_moved_point += fd == 0;
        }
        rs.d_off_after = front_off();
        rs.t_smooth = elapsed() - t0;
        logger().info(
            "\t[grow] round {} (WMTK_GROW_REMESH, R3d): one smoothing pass, vertices moved {}, of "
            "them on the front {}, on a tracked curve {}, tracked points {} (0 unless "
            "WMTK_GROW_SMOOTH_BALL); frozen: "
            "the domain wall {}, tracked points {}, front vertices on a curve {}, front vertices "
            "off the level set by more than tol {}; refused: the side of the level set {}, a "
            "front vertex newly breaking (C) {}, a front edge further outside delta +- tol than "
            "before the slide (change G') {} positions, the sliding vertices it left in place {} "
            "(of them with a front edge "
            "outside delta +- tol where the pass started {}; such sliding vertices {}); the engine "
            "(its counts include "
            "the level-set "
            "slide's inner solves): accepted {}, pre-inverted {}, envelope {}, inverted {}, "
            "quality {}; front vertices off the level set by more than tol {} -> {}; R3d {:.3f} s",
            round,
            rs.d_moved,
            rs.d_moved_front,
            rs.d_moved_curve,
            rs.d_moved_point,
            rs.d_wall,
            rs.d_point,
            rs.d_front_curve,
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
        if (round_after) {
            logger().info(
                "\t[grow] round {} (WMTK_GROW_ROUND_AFTER, R3d): the rounding sweep rounded {} "
                "vertices, un-rounded left {}",
                round,
                rs.d_rounded,
                rs.ur_left);
        }
        if (smooth_ball) {
            double worst = 0.;
            const auto [kept, total] = feature_retention(&worst);
            logger().info(
                "\t[grow] round {} (WMTK_GROW_SMOOTH_BALL, R3d): anchored tracked points given a "
                "move {}, moved {}; anchors with a vertex within their radius {} of {} "
                "(feature_retention(); the others' worst distance / radius {:.4g})",
                round,
                rs.d_ball,
                rs.d_moved_point,
                kept,
                total,
                worst);
        }
    };
    // Front vertices breaking (C) with diameter >= l_k (the take's own test, TAKE_CHECK).
    const auto front_breaking_C = [&]() {
        size_t n = 0;
        TakeStats none;
        std::vector<size_t> none_vs;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (on_front(v) && take(v, none, TAKE_CHECK, none_vs)) ++n;
        }
        return n;
    };
    // R3: R3a, R3b, R3c, R3d, each operation keeping (C) (r3_begin(), r3_end(): the band maps
    // from the labels after); then every triangle's orientation (a collapse, a swap or a move
    // changes triangles without a new vertex, which the per-batch check reads), and the (C) count.
    // The envelope's reach after R3: each tracked curve edge, the wall left out, and whether the
    // held collapse's after-check would test it (TriOptimizerMesh::collapse_cache_edges() collects
    // an edge at the removed vertex with stored tracking and both ends on the stored surface;
    // surface_envelope_for_edge() must give it a tube). The stored tracking is the engine's, set
    // at load from the tags and carried by the operations, not the tracked curves read here.
    const auto envelope_reach = [&](RemeshStats& rs) {
        for (const auto& [a, b] : all_edges()) {
            if (!curve_e(a, b) || get_incident_fids_for_edge(a, b).size() < 2) continue;
            ++rs.env_edges;
            const EdgeAttributes& at = m_edge_attribute[eid_of(a, b)];
            if (!at.m_is_surface_fs || !m_vertex_attribute[a].m_is_on_surface ||
                !m_vertex_attribute[b].m_is_on_surface || !surface_envelope_for_edge({{a, b}}, at))
                ++rs.env_untested[feature_e(a, b)];
        }
    };
    // EXPERIMENTAL 12-15 night, measurement only: the edges R3a would split (split_edge_is_due())
    // after each R3 step, to see which step leaves the edges the next round splits again.
    const auto n_long = [&]() {
        size_t n = 0;
        for (const auto& [a, b] : all_edges()) n += split_edge_is_due(edge_tuple(a, b));
        return n;
    };
    // EXPERIMENTAL 12-15 night, measurement only: the area of O (labels I and O, in doubles) after
    // each
    // R3 step, to see which step moves the front. MEASURED (runs_12-15/ctl/dd_d, end-of-round
    // meshes): the area of O falls every round from round 2 (2.530994 -> 2.530712 by round 6)
    // while each round's takes claim 1 to 26 simplices, none outside the last round's O.
    const auto area_O = [&]() {
        double sum = 0.;
        for (const Tuple& t : get_faces()) {
            const size_t f = t.fid(*this);
            if (!inO_f(f)) continue;
            const auto vs = oriented_tri_vids(f);
            const Vector2d u = P(vs[1]) - P(vs[0]), w = P(vs[2]) - P(vs[0]);
            sum += 0.5 * std::abs(u[0] * w[1] - u[1] * w[0]);
        }
        return sum;
    };
    // WMTK_GROW_STEP4_LOG (see the switch), log only: the tracked edges (stored tracking,
    // m_is_surface_fs), those with no envelope in the loop (surface_envelope_for_edge()), those
    // outside their labels' envelopes (the engine's, TriOptimizerMesh::surface_envelope_for_edge(),
    // which the engine's rules hold them to under WMTK_GROW_FEATURE_ENGINE) and of them with no
    // envelope in the loop, and those with no label envelope (no labels, or a label past the
    // inputs).
    struct Step4Edges
    {
        size_t ne = 0, e_null = 0, e_out = 0, e_out_null = 0, e_nolab = 0;
    };
    const auto step4_edges = [&]() {
        Step4Edges c;
        for (const auto& [a, b] : all_edges()) {
            const EdgeAttributes& at = m_edge_attribute[eid_of(a, b)];
            if (!at.m_is_surface_fs) continue;
            ++c.ne;
            const bool null_env = !surface_envelope_for_edge({{a, b}}, at);
            c.e_null += null_env ? 1 : 0;
            std::shared_ptr<Envelope> env;
            if (m_input_envelopes.empty()) {
                env = m_envelope;
            } else {
                bool ok = !at.labels().none();
                for (const LabelId l : at.labels()) ok = ok && size_t(l) < m_input_envelopes.size();
                if (ok) env = TriOptimizerMesh::surface_envelope_for_edge({{a, b}}, at);
            }
            if (!env) {
                ++c.e_nolab;
                continue;
            }
            if (!env->is_outside(std::array<Vector2d, 2>{{P(a), P(b)}})) continue;
            ++c.e_out;
            c.e_out_null += null_env ? 1 : 0;
        }
        return c;
    };
    // After phase: the tracked edges outside their labels' envelopes (of them with no envelope in
    // the loop), and the triangles above stop_energy and the worst AMIPS (amips_q(), as the exit
    // check reads them; 3D logs its worst after each phase always, rs.q_a to rs.q_c).
    const auto step4_after = [&](const char* phase) {
        const Step4Edges c = step4_edges();
        size_t above = 0;
        double qmax = 0.;
        for (const size_t fid : all_fids()) {
            const double q = amips_q(oriented_tri_vids(fid));
            above += q > m_params.stop_energy ? 1 : 0;
            qmax = std::max(qmax, q);
        }
        logger().info(
            "\t[grow] round {} (WMTK_GROW_STEP4_LOG): tracked edges outside their labels' "
            "envelopes after {}: {} (of them with no envelope in the loop {}; tracked edges {}, "
            "with no envelope in the loop {}); triangles above stop_energy {}, worst AMIPS {:.4g}",
            round,
            phase,
            c.e_out,
            c.e_out_null,
            c.ne,
            c.e_null,
            above,
            qmax);
    };
    // Where R3 starts: the counts above, and the vertices of stored order 2, with an anchor (the
    // engine's ball) or not, each on the domain wall, on the front, or neither.
    const auto step4_log_r3_start = [&]() {
        const Step4Edges c = step4_edges();
        std::array<size_t, 3> p_anch{}, p_free{}; // on the wall, on the front, neither
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (substructure_order_of_vertex(v) != 2) continue;
            const size_t k = !m_vertex_attribute[v].on_bbox_faces.empty() ? 0 : on_front(v) ? 1 : 2;
            ++(anchored_v(v) ? p_anch : p_free)[k];
        }
        logger().info(
            "\t[grow] round {} (WMTK_GROW_STEP4_LOG, R3 start): tracked edges {}, with no envelope "
            "in the loop {}; outside their labels' envelopes {} (of them with no envelope in the "
            "loop {}), with no label envelope {}; tracked points (stored order 2) with an anchor: "
            "on the wall {}, on the front {}, neither {}; with no anchor: on the wall {}, on the "
            "front {}, neither {}",
            round,
            c.ne,
            c.e_null,
            c.e_out,
            c.e_out_null,
            c.e_nolab,
            p_anch[0],
            p_anch[1],
            p_anch[2],
            p_free[0],
            p_free[1],
            p_free[2]);
    };
    // The state the engine's collapse rules read, against a fresh read: the triangles whose stored
    // quality is not get_quality()'s, the vertices whose m_is_on_input is not "label 1". As 3D's.
    const auto step4_stale = [&](const char* where) {
        size_t nq = 0, ni = 0;
        for (const Tuple& t : get_faces()) {
            nq += m_face_attribute[t.fid(*this)].m_quality != get_quality(t) ? 1 : 0;
        }
        for (const Tuple& t : get_vertices()) {
            const VertexExtra2d& ve = m_vertex_extra[t.vid(*this)];
            ni += ve.m_is_on_input != (ve.label == 1) ? 1 : 0;
        }
        logger().info(
            "\t[grow] round {} (WMTK_GROW_STEP4_LOG): {}: triangles with a stale stored quality "
            "{}, vertices with a stale m_is_on_input {}",
            round,
            where,
            nq,
            ni);
    };
    const auto remesh_r3 = [&](RemeshStats& rs) {
        if (step4_log) step4_log_r3_start();
        if (step4_log) step4_after("R1 and R2");
        if (step4_log) step4_stale("R3 start");
        if (qtrace) qt_start();
        r3_begin();
        const double t0 = elapsed();
        const size_t lg0 = n_long();
        const double ar0 = area_O();
        rs.splits = r3a_split(rs);
        const size_t lg_a = n_long();
        const double ar_a = area_O();
        if (qtrace) qt_full_scan("R3a");
        if (step4_log) rs.ur_b = count_unrounded();
        if (step4_log) step4_after("R3a");
        if (step4_log) step4_stale("R3b start");
        // WMTK_GROW_COLLAPSE_ENGINE_RULES: the stored quality the engine's AMIPS rule reads, fresh
        // (see the switch).
        if (collapse_engine_rules) {
            for (const Tuple& f : get_faces()) {
                m_face_attribute[f.fid(*this)].m_quality = get_quality(f);
            }
        }
        r3b_collapse(rs);
        const size_t lg_b = n_long();
        const double ar_b = area_O();
        if (qtrace) qt_full_scan("R3b, not traced");
        if (qtrace) qt_lengths("R3b");
        if (step4_log) step4_after("R3b");
        if (step4_log && collapse_engine_rules) {
            const auto& w = rs.e_why;
            logger().info(
                "\t[grow] round {} (WMTK_GROW_COLLAPSE_ENGINE_RULES): R3b's tries the engine "
                "refused, by the first engine rule failing after it: the point ball {}, a on the "
                "input complex {}, on a region boundary {}, on the offset {}, an edge left long "
                "{}, the box {}, a rounded vertex on a tracked edge onto one off them {}, other "
                "{}; collapses admitted only by the AMIPS rule's exemption of an un-rounded a {}; "
                "the engine's point-ball refusals in its pass (WMTK_GROW_COLLAPSE_PASS) {}",
                round,
                w[0],
                w[1],
                w[2],
                w[3],
                w[4],
                w[5],
                w[6],
                w[7],
                rs.c_unround,
                collapse_pass ? m_feature_rejects.load() : 0);
        }
        if (step4_log) step4_stale("the quality step's start");
        if (qtrace) qt_phase = "the quality step";
        if (spacing || quality_exit) r3q_quality();
        if (qtrace) qt_full_scan("the quality step, not traced");
        const size_t lg_q = n_long();
        const double ar_q = area_O();
        if (step4_log) step4_after("the quality step");
        if (step4_log) step4_stale("after the quality step");
        if (qtrace) qt_phase = "R3c";
        r3c_swap(rs);
        if (qtrace) qt_full_scan("R3c, not traced");
        const size_t lg_c = n_long();
        const double ar_c = area_O();
        if (step4_log) step4_after("R3c");
        rs.t_passes += elapsed() - t0;
        if (qtrace) qt_phase = "R3d";
        r3d_smooth(rs);
        if (qtrace) qt_full_scan("R3d, not traced");
        if (qtrace) qt_log();
        if (step4_log) {
            step4_after("R3d");
            wmtk::logger().info(
                "\t[grow] round {} (WMTK_GROW_STEP4_LOG): un-rounded vertices where R3b starts {}, "
                "after R3d's smoothing pass {}",
                round,
                rs.ur_b,
                rs.ur_d);
        }
        wmtk::logger().info(
            "\t[grow] round {} (R3 long edges, >= 4/3 l s): before R3 {}, after R3a {}, R3b {}, "
            "the quality step {}, R3c {}, R3d {}; R3b collapses refused for an edge left longer "
            "(WMTK_GROW_COLLAPSE_LIMIT_LEN, last pass, per direction) {}",
            round,
            lg0,
            lg_a,
            lg_b,
            lg_q,
            lg_c,
            n_long(),
            rs.c_long);
        wmtk::logger().info(
            "\t[grow] round {} (R3 area of O and I): before R3 {:.9f}, after R3a {:.9f}, R3b "
            "{:.9f}, "
            "the quality step {:.9f}, R3c {:.9f}, R3d {:.9f}",
            round,
            ar0,
            ar_a,
            ar_b,
            ar_q,
            ar_c,
            area_O());
        r3_end(rs);
        envelope_reach(rs);
        oriented_from = 0;
        if (!positively_oriented(round, 0)) stopped = true;
        rs.c_after = front_breaking_C();
    };
    // The round's log after R3: the front's f_k / delta_k, edge length / (l s), the worst AMIPS,
    // and the simplices of O (of I) with a face outside O (outside I), which must be none.
    const auto remesh_state = [&]() {
        double fmin = std::numeric_limits<double>::infinity(), fmax = -fmin, lmin = fmin,
               lmax = -fmin, qmax = 0.;
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            if (!on_front(v)) continue;
            const double r = dist_k(band_v(v), P(v)) / deltas[size_t(band_v(v))];
            fmin = std::min(fmin, r);
            fmax = std::max(fmax, r);
        }
        size_t open = 0;
        const auto lab_v = [&](const size_t v) { return m_vertex_extra[v].label; };
        const auto lab_e = [&](const size_t a, const size_t b) {
            return m_edge_extra[eid_of(a, b)].label;
        };
        // a face of a simplex with label l: in O if l != 0, in I if l == 1
        const auto under = [](const int l, const int lf) {
            return l == 0 || (lf != 0 && (l != 1 || lf == 1));
        };
        for (const auto& [a, b] : all_edges()) {
            const double r = (P(a) - P(b)).norm() / (m_params.l * sizing(a, b));
            lmin = std::min(lmin, r);
            lmax = std::max(lmax, r);
            const int l = lab_e(a, b);
            open += !under(l, lab_v(a)) || !under(l, lab_v(b));
        }
        for (const size_t fid : all_fids()) {
            const auto vs = oriented_tri_vids(fid);
            qmax = std::max(qmax, amips_q(vs));
            const int l = m_face_extra[fid].label;
            for (int j = 0; j < 3; ++j) {
                open += !under(l, lab_v(vs[j])) || !under(l, lab_e(vs[j], vs[(j + 1) % 3]));
            }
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
            "scalars s {:.4g} to {:.4g}; split at >= {:.4g} l s, collapse below {:.4g} l s",
            m_params.l,
            m_params.l / fdelta,
            m_params.l / l_term,
            smin,
            smax,
            std::sqrt(m_params.splitting_l2) / m_params.l,
            std::sqrt(m_params.collapsing_l2) / m_params.l);
    }
    // Cl St(s) by its triangles (sorted vertex ids) and the labels of its triangles, edges and
    // vertices; el_skip: the vertices where a restore changed nothing, with it (R2's skip rule,
    // restorable()).
    const auto star_sig = [&](const size_t s) {
        std::vector<std::array<int64_t, 10>> rows;
        for (const size_t fid : get_one_ring_fids_for_vertex(s)) {
            auto vs = oriented_tri_vids(fid);
            std::sort(vs.begin(), vs.end());
            rows.push_back(
                {{int64_t(vs[0]),
                  int64_t(vs[1]),
                  int64_t(vs[2]),
                  m_face_extra[fid].label,
                  m_edge_extra[eid_of(vs[0], vs[1])].label,
                  m_edge_extra[eid_of(vs[1], vs[2])].label,
                  m_edge_extra[eid_of(vs[0], vs[2])].label,
                  m_vertex_extra[vs[0]].label,
                  m_vertex_extra[vs[1]].label,
                  m_vertex_extra[vs[2]].label}});
        }
        std::sort(rows.begin(), rows.end());
        return rows;
    };
    std::map<size_t, std::vector<std::array<int64_t, 10>>> el_skip;
    // R3 reads the stored state. Where 2D differs from 3D: no stored vertex order to set here
    // (3D's init_vertex_order()), 2D's orders being read live from the stored edges
    // (TriMesh::get_order_of_vertex()).
    for (round = 1; round <= max_rounds; ++round) {
        if (spacing && round == 1) sep_n0 = vert_capacity();
        const double t_round = elapsed();
        // WMTK_GROW_REMESH: the round's R3 counts; R1 claimed and cut nothing with queue2 empty.
        RemeshStats rs;
        sp = {};
        bool r12_exit = false; // WMTK_GROW_REMESH: the exit check after R3 passed
        double t_r3 = 0;
        // F_i: the front at the round's start (the vertices of O whose star holds a simplex in no
        // entry's band), in the order (f_k / delta_k, k, f_k, vertex id). A vertex that joins a
        // front during the round waits for the next round.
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
        sd_take = 0;
        tf_breaking = tf_other = 0;
        const size_t tf_frames0 = tf_frames.size();
        if (sd_round(round)) sd_overview(round);
        std::vector<size_t> remaining;
        if (!remesh)
            for (const FrontV& x : F) remaining.push_back(x.v);
        std::vector<size_t> claimed_vs;
        // Claim-first counts: takes from queue1; of them after the round's first take from
        // queue2; vertices pushed to queue2; of them, vertices that later took without restoring
        // (from queue1, or at their turn in queue2); restoring takes; vertices breaking (C) again
        // after their own restoring take (they wait for the next round).
        size_t q1_takes = 0, q1_after_q2 = 0, q2_takes = 0, cf_again = 0;
        std::set<size_t> q2_pushed, q2_no_restore;
        if (remesh) {
            using Key = std::tuple<double, int, double, size_t>;
            const auto key = [&](const size_t v) {
                const int k = band_v(v);
                const double f = dist_k(k, P(v));
                return Key{f / deltas[size_t(k)], k, f, v};
            };
            std::set<Key> queue1, queue2; // each vertex at most once while queued
            std::set<size_t> restored;
            for (const FrontV& x : F) queue1.insert(key(x.v));
            // r1_known[v], the outcome of the last take_no_split(v) of R1 that
            // changed nothing (1 held, 0 refused by (C)), -1 if none since Cl St(v) last changed.
            // As 3D's, which says why it is exact, with triangles for tets.
            std::vector<signed char> r1_known(vert_capacity(), -1);
            std::vector<size_t> pre_ring;
            size_t pre_vcap = 0, r1_skipped = 0;
            const auto note_pre = [&](const size_t s) {
                pre_ring = link(s);
                pre_ring.push_back(s);
                pre_vcap = vert_capacity();
            };
            // After a take at s that changed the mesh (a claim or a split), every vertex of O in
            // Cl St(s) but s is queued in queue1 and leaves queue2: the claimed vertices and those
            // the pass made included. s itself: its take claimed every simplex of D(s) with its
            // vertices at f_k <= delta_k, so a second take finds nothing. Only after a change:
            // otherwise two neighbours that claim nothing would queue each other forever.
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
                        for (const size_t y : link(x)) r1_known[y] = -1;
                    }
                }
                for (const size_t v : link(s)) {
                    if (band_v(v) < 0) continue;
                    queue2.erase(key(v));
                    queue1.insert(key(v));
                }
            };
            // A take without restoring at s; false (nothing happens) if a simplex of St(s) breaks
            // (C) with diameter >= l_k.
            const auto take_no_split = [&](const size_t s) {
                claimed_vs.clear();
                const size_t splits0 = st.splits();
                note_pre(s);
                if (!take(s, st, TAKE_NO_SPLIT, claimed_vs)) return false;
                if (q2_pushed.count(s)) q2_no_restore.insert(s);
                after_take(s, splits0);
                return true;
            };
            // queue1, until it is empty: a vertex where (C) breaks goes to queue2, at most once per
            // round (one pass per take; a later round refines again).
            size_t q1_pops = 0;
            const auto drain = [&]() {
                while (!queue1.empty() && !stopped) {
                    if (++q1_pops > 100 * vert_capacity()) {
                        logger().error(
                            "\t[grow] round {} (R1): queue1 popped {} times, more than 100 x "
                            "the {} vertices: stopping the run (queue1 cycles)",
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
                    bool took;
                    if (s < r1_known.size() && r1_known[s] >= 0) {
                        // As take_no_split(s) with this outcome: nothing changes.
                        ++r1_skipped;
                        took = r1_known[s] == 1;
                        claimed_vs.clear();
                        if (took) {
                            if (q2_pushed.count(s)) q2_no_restore.insert(s);
                            ++batches;
                            stopped = !positively_oriented(round, batches);
                        }
                    } else {
                        const size_t sp0 = st.splits();
                        took = take_no_split(s);
                        if (claimed_vs.empty() && st.splits() == sp0) {
                            if (r1_known.size() < vert_capacity())
                                r1_known.resize(vert_capacity(), -1);
                            r1_known[s] = took ? 1 : 0;
                        }
                    }
                    if (took) {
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
            // R2 (below) re-checks a vertex of queue2 without restoring first (the take, if (C) now
            // holds), else restores (C) and takes (none if (C) still breaks after the pass). Every
            // take that can be done goes before any restoring (Uday 12-13; measured: round 1,
            // takes 137 and 138 left vertices that could take without restoring while the
            // restoring takes went on).
            drain();
            // The round order (Uday 12-16, both dimensions): the drain above is the round's first
            // R1, over the whole front. While a vertex of queue2 is restorable, R2 restores each
            // restorable vertex of queue2 once and R1 runs again over the whole front. Then R3,
            // always; then the exit check. As 3D's, which says what each step reads and why.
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
            const bool growth_quiet =
                !stopped && !any_restorable() && st.n_claimed == 0 && st.cuts == 0;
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
                const double t0 = elapsed();
                remesh_r3(rs);
                t_r3 = elapsed() - t0;
            }
            // The exit check, after R3. 2D's growth loop has no stall refinement (3D's
            // WMTK_GROW_STUCK_REFINE and WMTK_GROW_STALL_EVERY_ROUND), so it reads growth and
            // quality only; quality by amips_q, as WMTK_GROW_QUALITY_EXIT's check reads it.
            if (!stopped) {
                size_t n_bad = 0;
                double worst = 0;
                for (const size_t fid : all_fids()) {
                    const double q = amips_q(oriented_tri_vids(fid));
                    worst = std::max(worst, q);
                    n_bad += q > m_params.stop_energy;
                }
                r12_exit = growth_quiet && (!quality_exit || n_bad == 0);
                logger().info(
                    "\t[grow] round {} exit check after R3: growth "
                    "quiet {}, triangles above stop_energy {} {} (worst {:.4g}); exit {}",
                    round,
                    growth_quiet ? "yes" : "no",
                    m_params.stop_energy,
                    n_bad,
                    worst,
                    r12_exit ? "yes" : "no");
            }
        }
        while (!remaining.empty()) {
            // A batch: the takes in order while each one's closed star (its vertices: s and s's
            // link) meets no closed star already in the batch; the first take whose closed star
            // meets one closes the batch, and it and the rest wait for the next batch. So the
            // takes run in order, lowest f first. Packing every take whose closed star is free
            // into the batch instead lets a take farther from I run before a nearer one (12-11,
            // I a segment, nothing forbidden: band splits per round 2, 8, 16, ..., 1517, not
            // converged in 8 rounds; with these batches 0 and converged in 7;
            // archive_before_12-13, FINDINGS_12-11.md).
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
            "{} nothing to take; restoring (C): {} derived passes, splits of triangles {}, of "
            "edges {}; simplices breaking (C) with diameter >= l_k left when the take runs {} "
            "(summed over the takes; the largest diameter {:.4g} l_k); metric cuts {}; claimed "
            "simplices outside D(s) {} (must be 0); forbidden simplices in O {} (must be 0); "
            "topology (components, Euler characteristic) {}; {}; triangles not positively "
            "oriented after the batches: {}; round {:.3f} s, total {:.3f} s",
            round,
            F.size(),
            batches,
            st.n_claimed,
            st.simplices,
            st.n_nothing,
            st.passes,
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
        if (remesh) {
            logger().info(
                "\t[grow] round {} ({}): takes from queue1 {}, of them after a "
                "take from queue2 {}; vertices pushed to queue2 {}, of them later took without "
                "restoring {}; restoring takes {}, restoring passes {}, takes not run because a "
                "simplex still broke (C) with diameter >= l_k after the pass {}; vertices breaking "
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
            logger().info(
                "\t[grow] round {} (WMTK_GROW_REMESH, R3): R3a length splits {}, split "
                "attempts refused for a front vertex newly breaking (C) {}; R3b length "
                "collapses {} in {} passes, edges still shorter than 4/5 l s {}, refused in the "
                "last pass (per direction): tracked point {}, curve vertex off its curve {}, "
                "wall vertex where the wall is not straight {}, link "
                "condition of the curves {}, vertex of O on no edge of O {}, vertex of O's "
                "boundary or one-dimensional part off them {}, vertex of them with other than two "
                "of "
                "their edges {}, vertex of them where they are not straight {}, vertex of O's "
                "boundary whose new front edge leaves the tolerance band {}, link condition of "
                "O {}, b newly on "
                "the front off the level set {}, Rule V {}, a triangle flat or inverted {}, the "
                "worst AMIPS rising {}, a front vertex newly breaking (C) {} (over all passes "
                "{}), the engine (a tracked edge outside its envelope) {}; R3c swaps {}, refused: "
                "tracked curve {}, "
                "O's boundary or one-dimensional part {}, two tracked features {}, two labels {}, "
                "the new edge an edge {}, a triangle flat or inverted {}, the worst AMIPS not "
                "dropping {}, a front vertex newly breaking (C) {}, the engine {}; front vertices "
                "breaking (C) with diameter >= l_k after R3 {}; vertices whose (C) state as R3 "
                "kept it disagrees with a fresh reading {} (must be 0); tracked curve edges, the "
                "wall left out, {}, not tested by the envelope {}{}; {}; R3 {:.3f} s, R3a, R3b and "
                "R3c alone {:.3f} s",
                round,
                rs.splits,
                rs.a_C,
                rs.collapses,
                rs.passes,
                rs.short_left,
                rs.c_point,
                rs.c_off_curve,
                rs.c_bend,
                rs.c_curve_link,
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
                rs.s_curve,
                rs.s_o,
                rs.s_feature,
                rs.s_label,
                rs.s_exists,
                rs.s_flat,
                rs.s_amips,
                rs.s_C,
                rs.s_engine,
                rs.c_after,
                rs.c_stale,
                rs.env_edges,
                [&] {
                    size_t n = 0;
                    for (const auto& [f, k] : rs.env_untested) n += k;
                    return n;
                }(),
                [&] {
                    std::string t;
                    for (const auto& [f, k] : rs.env_untested)
                        t += fmt::format(
                            "{} {}: {}",
                            t.empty() ? " (" : ",",
                            feature_names[size_t(f)],
                            k);
                    return t.empty() ? t : t + ")";
                }(),
                remesh_state(),
                t_r3,
                rs.t_passes);
        }
        if (spacing) {
            logger().info(
                "\t[grow] round {} (WMTK_GROW_SPACING, h {:.4g} l_k): at the exit check, since the "
                "previous one: insertions {}, collapses {}, claims {}; take insertions refused "
                "(closer than h to an alive take vertex): metric cuts {}, derived-pass edge "
                "midpoints {}, gap cuts {}; metric cuts not made, the crossing within h of s {}; "
                "derived-pass centroids closer than h to a take vertex {} (must be 0); gap cut "
                "fallback, triangles still breaking (C) split at the centroid {} (of them in takes "
                "with no cut refused {}); R3b collapses refused, a take vertex removed {} (last "
                "pass, per direction); R3a split attempts refused by the remesh separation test "
                "{}; quality step: triangles with AMIPS > {} before {}, after {}, splits {}, "
                "refused by the remesh separation test {}, for (C) {}, by the engine {}; R3d moves "
                "undone {}; remesh positions recorded {}; take vertices {}",
                round,
                sp_h / l_term,
                sp_at_check[0],
                sp_at_check[1],
                sp_at_check[2],
                sp.cut_refused,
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
        if (tf_round(round)) {
            logger().info(
                "\t[grow] round {} (WMTK_GROW_TAKE_FRAMES, log only): triangles breaking (C) "
                "with diameter >= l_k at restoring (C) {}, of them in D(v) for another vertex v "
                "of O of the triangle {}; take frames written {}",
                round,
                tf_breaking,
                tf_other,
                tf_frames.size() - tf_frames0);
        }
        {
            const size_t nob = no_band();
            if (nb > 1 || nob > 0 || in_two_bands > 0) {
                std::vector<std::array<size_t, 3>> n(nb, {{0, 0, 0}});
                for (const Tuple& t : get_vertices()) {
                    const int b = band_v(t.vid(*this));
                    if (b >= 0) ++n[size_t(b)][0];
                }
                for (const auto& [a, b] : all_edges()) {
                    const int c = band_e(a, b);
                    if (c >= 0) ++n[size_t(c)][1];
                }
                for (const size_t fid : all_fids()) {
                    const int c = band_f(fid);
                    if (c >= 0) ++n[size_t(c)][2];
                }
                std::string per;
                for (size_t k = 0; k < nb; ++k) {
                    per += fmt::format(
                        "{}band {} holds {} vertices, {} edges, {} faces",
                        k == 0 ? "" : ", ",
                        k + 1,
                        n[k][0],
                        n[k][1],
                        n[k][2]);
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
        // Stop at a round with no claim and no split (restoring (C)'s or the metric cut's):
        // stopping at "no claim" alone can end right after a pass that left a simplex breaking (C)
        // with diameter >= l_k (PROOF_CHECK_C C12a). At such a round the mesh did not change, so
        // every front vertex's take saw (C) hold up to l_k on the mesh as it ends. Termination is
        // open; max_rounds is the safety net. WMTK_GROW_REMESH: its exit check, after R3.
        if (remesh ? r12_exit : st.n_claimed == 0 && st.splits() == 0) {
            converged = true;
            break;
        }
    }
    logger().info(
        "\t[grow] {} after {} rounds; total {:.3f} s",
        converged ? "converged"
        : cycled  ? "STOPPED (claim-first: queue1 cycles)"
        : stopped ? "STOPPED (a triangle not positively oriented)"
                  : "NOT CONVERGED (round cap max_rounds)",
        converged || stopped ? round : max_rounds,
        elapsed());
    const auto [short_o, short_at_o] = shortest_edges();
    logger().info(
        "\t[grow] run summary: {} after {} rounds; claimed simplices {}; restoring (C): {} "
        "derived passes, splits of triangles {}, of edges {}; simplices breaking (C) with "
        "diameter >= l_k left when the take runs: in the last round {}, the largest diameter "
        "over the run {:.4g} l_k; metric cuts {}; claimed simplices outside D(s) {} (must be 0); "
        "forbidden simplices in O at the start {}, the most after a round {} (must be 0); "
        "shortest edge of O {:.4g} l_k, with an end in O {:.4g} l_k; total {:.3f} s",
        converged ? "converged"
        : stopped ? "stopped"
                  : "round cap",
        converged || stopped ? round : max_rounds,
        run_st.simplices,
        run_st.passes,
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
    if (gap_cut) {
        logger().info(
            "\t[grow] restoring (C) over the run (EXPERIMENTAL 12-14, the gap cut, "
            "WMTK_GROW_GAP_CUT=1): breaking triangles restored {}, with a forbidden edge at s {}; "
            "edges off s with a forbidden end bisected {}",
            gap_tris,
            gap_at_s,
            gap_opp_cuts);
    }
    if (frames) frame(out + "_grow_mesh_end.vtu", true);

    // The output: band k's faces carry entry k's output tags (the loop's add_band()); O's edges
    // and vertices without a face are in the frames only.
    for (const size_t fid : all_fids()) {
        if (!inO_f(fid) || m_face_extra[fid].label == 1 || band_f(fid) < 0) continue;
        CellTag t = m_face_attribute[fid].tags;
        t.insert(out_ids_k[size_t(band_f(fid))].begin(), out_ids_k[size_t(band_f(fid))].end());
        if (has_body(t)) {
            t.erase(0);
        } else {
            t.insert(0);
        }
        m_face_attribute[fid].tags = t;
    }
    m_edge_split_mode = EdgeSplitMode::Midpoint;
    consolidate_mesh();
}

} // namespace wmtk::components::topological_offset
