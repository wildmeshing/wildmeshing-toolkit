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

// The tracked features (TopoOffsetTriMesh.h, TrackedFeatures), by a key of tag ids (a set of tag
// ids is written as its size, then the ids; the outside of the mesh is the set {-1}).
namespace {
using FKey = std::vector<int64_t>;
void put_set(FKey& key, const std::vector<int64_t>& s)
{
    key.push_back(int64_t(s.size()));
    key.insert(key.end(), s.begin(), s.end());
}
} // namespace

static std::string tf_set_name(
    const std::map<int64_t, std::string>& id_to_name,
    const std::vector<int64_t>& s)
{
    if (s.size() == 1 && s[0] == -1) return "outside";
    if (s.empty()) return "untagged";
    std::vector<std::string> ns;
    for (const int64_t id : s) {
        const auto it = id_to_name.find(id);
        ns.push_back(it == id_to_name.end() ? std::to_string(id) : it->second);
    }
    std::sort(ns.begin(), ns.end());
    return fmt::format("{}", fmt::join(ns, "+"));
}

static std::string tf_names_of(
    const std::map<int64_t, std::string>& id_to_name,
    const std::set<std::vector<int64_t>>& sets,
    const char* sep)
{
    std::vector<std::string> ns;
    for (const auto& s : sets) ns.push_back(tf_set_name(id_to_name, s));
    std::sort(ns.begin(), ns.end());
    return fmt::format("{}", fmt::join(ns, sep));
}

static int tf_id(
    TopoOffsetTriMesh::TrackedFeatures& tf,
    const FKey& key,
    const int dim,
    const std::function<std::string()>& name)
{
    const auto it = tf.ids.find(key);
    if (it != tf.ids.end()) return it->second;
    const int id = int(tf.names.size());
    tf.ids.emplace(key, id);
    tf.names.push_back(name());
    tf.dims.push_back(dim);
    return id;
}

static std::vector<int64_t> tf_face_set(
    const TopoOffsetTriMesh::TrackedFeatures& tf,
    const CellTag& tags)
{
    std::vector<int64_t> s;
    for (const int64_t id : tags) {
        if (!tf.skip.count(id)) s.push_back(id);
    }
    return s; // sorted: CellTag is a std::set
}

int TopoOffsetTriMesh::tracked_feature_f(TrackedFeatures& tf, const size_t fid)
{
    const auto s = tf_face_set(tf, m_face_attribute[fid].tags);
    FKey key{0};
    put_set(key, s);
    return tf_id(tf, key, 2, [&] { return "region " + tf_set_name(m_tag_id_to_name, s); });
}

int TopoOffsetTriMesh::tracked_feature_e(TrackedFeatures& tf, const size_t a, const size_t b)
{
    std::set<std::vector<int64_t>> sides;
    const auto fids = get_incident_fids_for_edge(a, b);
    for (const size_t fid : fids) sides.insert(tf_face_set(tf, m_face_attribute[fid].tags));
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
        for (const size_t fid : fids) around.insert(tf_face_set(tf, m_face_attribute[fid].tags));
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
    // Keys of the earlier designs that only 3D still reads (TOpsGrow3d.cpp).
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
    // Log only (env WMTK_GROW_SEP_LOG=1, 12-14; vertex_take/TERMINATION_QUALITY_PROPOSAL_12-14.md,
    // section 8): the proposal's three rules read on the loop as it runs; nothing changes. An
    // inserted vertex is one a step adds after the round loop starts: its id is >= sep_n0 (the
    // engine hands vertex slots out by a counter and reuses none before consolidate_mesh(),
    // SlotPool.hpp). Per insertion, the distance to the nearest inserted vertex already there
    // (R-ins asks >= h = l_k / 3 in 2D); per R3b collapse, whether it retires an inserted vertex
    // (R-del forbids it); per R3d pass, each moved inserted vertex's distance to the nearest other
    // one (R-move). Brute force over the inserted vertices (quadratic; log only). A live inserted
    // vertex no hook saw is counted as unseen (must be 0, or the counts miss a step).
    const bool sep_log = std::getenv("WMTK_GROW_SEP_LOG") != nullptr;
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
    // cut within h of s" leave s within tol of the level set. The bookkeeping below is shared with
    // WMTK_GROW_SEP_LOG; off, the loop is as before.
    // EXPERIMENTAL 12-15 (Uday: "we can try"): WMTK_GROW_R2_DRAIN=1, the enforcement phase in the
    // manuscript's order: each vertex of queue2, then queue1 drained before the next (its pushes
    // kept), as the loop without remeshing; WMTK_GROW_TAKE_COLLAPSIBLE=1, R3b may remove a take
    // vertex (the spacing rule's protection off; insertion tests unchanged).
    const bool r2_drain = [] {
        const char* e = std::getenv("WMTK_GROW_R2_DRAIN");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-15 (Uday: "only do growth when the precondition holds, then remeshing"):
    // WMTK_GROW_NO_ENFORCE=1, no enforcement at all: R2 does nothing (queue2 is dropped), and the
    // exit check does not ask for queue2 empty.
    const bool no_enforce = [] {
        const char* e = std::getenv("WMTK_GROW_NO_ENFORCE");
        return e != nullptr && std::string(e) == "1";
    }();
    const bool take_collapsible = [] {
        const char* e = std::getenv("WMTK_GROW_TAKE_COLLAPSIBLE");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-15 (Uday: "growth when we can, then remesh, then check growth again ... only
    // if Q1 is empty, then we try enforcement ... just one vertex first"):
    // WMTK_GROW_ENFORCE_LAST=1. A round whose R1 claimed or cut something skips enforcement (R3
    // only). A round whose R1 claimed and cut nothing enforces at one vertex of queue2, the lowest
    // f first, then drains queue1 (the take's re-queued neighbours), then R3. A vertex where
    // enforcement changed nothing is not picked again until its closed star changes (vertices,
    // triangles or labels; Uday: "skip until its star changes"). Quiet: R1 claimed and cut nothing
    // and no vertex of queue2 can be picked. WMTK_GROW_ENFORCE_LAST=all (Uday 12-15 night, after
    // one vertex: "all of queue 2 at a stall"): the same, but a stall enforces every vertex of
    // queue2 that can be picked, lowest f first, queue1 drained after each, then R3.
    const bool enforce_last_all = [] {
        const char* e = std::getenv("WMTK_GROW_ENFORCE_LAST");
        return e != nullptr && std::string(e) == "all";
    }();
    // EXPERIMENTAL 12-15 night (Uday: "fix the exit condition, and edit the gap-cut step to just
    // bisect, instead of use l explicitly"; "We need this guarantee on the result that the amips
    // < stop energy"): WMTK_GROW_GAP_MID=1, the gap cut splits each edge (s, w) of the breaking
    // triangles at its midpoint, for both kinds of triangle (l_k stays in the small test only).
    // WMTK_GROW_QUALITY_EXIT=1, a check is quiet only if no triangle has AMIPS above stop_energy
    // as well; the take marks are still dropped at the first check that is quiet otherwise. A
    // run that cannot get every triangle under stop_energy ends at max_rounds, not converged.
    // MEASURED (runs_12-15/elast64/qgap, before): 7 of 64 converged with a triangle above
    // stop_energy, every quality split there refused by the remesh separation test, all 21
    // such triangles caps (an angle of 147 to 180 degrees) outside O.
    const bool gap_mid = [] {
        const char* e = std::getenv("WMTK_GROW_GAP_MID");
        return e != nullptr && std::string(e) == "1";
    }();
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
    const bool enforce_last = [&] {
        const char* e = std::getenv("WMTK_GROW_ENFORCE_LAST");
        return enforce_last_all || (e != nullptr && std::string(e) == "1");
    }();
    const bool spacing = [] {
        const char* e = std::getenv("WMTK_GROW_SPACING");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-14 (env WMTK_GROW_FDIST=1, with WMTK_GROW_REMESH and WMTK_GROW_SPACING;
    // Uday 12-14): "smaller than l_k" read as the distance to the forbidden set, and a restoring
    // rule, the F-distance cut (in the take), in place of the gap cut and the derived pass
    // (WMTK_GROW_GAP_CUT is not read). F_s, for the take at s: the union, as closed point sets, of
    // the vertices, edges and triangles forbidden for that take (forb_v, forb_e, forb_f); an
    // F-point is a vertex lying in F_s. An allowed triangle T with a forbidden face is small iff
    // every point p of T with f_k(p) <= delta_k lies within l_k of F_s (fd_small()); it breaks
    // (C) iff it is not small. Why: with the inside disk a thin triangle with one forbidden vertex
    // counts as small however long it is (MEASURED in dd_c_in: 35.6 l_k long, inside disk 0.6
    // l_k), and hides allowed triangles behind it that no take sees (inside disk up to 16 l_k).
    // F_s is the whole forbidden set, not T's own faces: with T's own faces the strip along a
    // forbidden edge splits into pieces that touch one end only, each long, and the approach
    // goes on forever. The argument (argued, not checked; and not for a band without self
    // contact, where the self clause makes F_s depend on s):
    //  - one pass makes (C) exact at s: after it every piece of each triangle it cuts is small or
    //    has no forbidden face (the take says why), and later splits keep both;
    //  - completeness, global: a path from I that stays farther than l_k from F and leaves O
    //    enters a triangle in no band with a vertex s in O; if that triangle has a forbidden face,
    //    (C) at s puts it within l_k of F, a contradiction; otherwise the take at s claims or cuts
    //    it;
    //  - termination: every other insertion is packed by the spacing rules; N, the triangles not
    //    forbidden, with a forbidden face and not small (tag permissions), drops by at least one
    //    at each pass, and a pass makes none; N rises only at the packed splits (finitely many),
    //    since no collapse, swap or move may make such a triangle (R3, m_t_ops_grow_check).
    const bool fdist = [] {
        const char* e = std::getenv("WMTK_GROW_FDIST");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-15 (env WMTK_GROW_FD_TEST=1; Uday: "can we use gap-cut/derived sub-div, but
    // use something like distance to forbidden set?"): the gap cut and the derived pass keep
    // their cuts, but a triangle breaking (C) is left only if WMTK_GROW_FDIST's small test holds
    // (every point with f_k <= delta_k within l_k of F_s), not if its inside disk is below l_k.
    const bool fd_test = [] {
        const char* e = std::getenv("WMTK_GROW_FD_TEST");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-15 (env WMTK_GROW_GAP_OPP=1, with WMTK_GROW_GAP_CUT; Uday: "Gap cut also
    // bisects x-y"): the gap cut also splits at its midpoint every edge of a breaking triangle that
    // is not at s, not forbidden, and has a forbidden end. Why: with WMTK_GROW_FD_TEST the cuts at
    // s alone never end in a breaking triangle (s, x, y) with x forbidden: (x, y) is never cut,
    // so the piece (m, x, y) keeps points within delta farther than l_k from F, and each take
    // halves (m, x) again (MEASURED 12-15, runs_12-15/fdt/gap: dd_c and dd_c_in stopped in round
    // 2 with two vertices at one double position).
    const bool gap_opp = [] {
        const char* e = std::getenv("WMTK_GROW_GAP_OPP");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-16 (env WMTK_GROW_GAP_FORB=1, with WMTK_GROW_GAP_CUT; Uday 12-16: keep it,
    // port to 2D; 3D's rule): the gap cut splits the edge (s, w) of a breaking triangle without a
    // forbidden edge at s only for w a vertex of a forbidden simplex of the triangle. The piece at
    // s then holds no forbidden simplex, as with every edge cut (each forbidden simplex off s has
    // all its vertices cut away from s). It differs from every edge cut only for a triangle
    // (s, x, y) whose one forbidden simplex is the vertex x: (s, y) is no longer split. Why: the
    // cut of every edge also bisects the edges from s to its fellow front vertices, refining the
    // front itself at each halving. MEASURED (3D, mac-mini 12-16, the midpoint cut): r2_c gap-cut
    // splits 63,434 -> 29,397, 292 s -> 205 s; r10_d_in 44,845 -> 20,792, 249 s -> 121 s.
    const bool gap_forb = [] {
        const char* e = std::getenv("WMTK_GROW_GAP_FORB");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-15 (env WMTK_GROW_FDIST_LEB=1, with WMTK_GROW_FDIST; not agreed): the
    // F-distance cut by longest-edge bisection (see the take).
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
    // Log only, since the last exit check: live insertions (every kind, from the hooks;
    // vert_capacity() also grows on a refused engine split), collapses, claims. At_check: the
    // counts at the check. The exit check does not read them (see it).
    std::array<size_t, 3> sp_since{}, sp_at_check{};
    size_t sep_n0 = size_t(-1);
    std::vector<signed char> sep_kind; // per id - sep_n0: its step; -1 retired, -2 unseen
    constexpr int sep_nk = 7;
    const std::array<const char*, sep_nk> sep_name{
        {"metric cut",
         "centroid",
         "edge midpoint",
         "gap cut",
         "R3a split",
         "quality split",
         "F-distance cut"}};
    // A take vertex: kinds 0-3 and 6 (WMTK_GROW_FDIST's cuts).
    const auto sp_is_take = [&](const size_t v) {
        if (sep_n0 == size_t(-1) || v < sep_n0 || v < sp_free_below ||
            v - sep_n0 >= sep_kind.size())
            return false;
        return (sep_kind[v - sep_n0] >= 0 && sep_kind[v - sep_n0] <= 3) ||
               sep_kind[v - sep_n0] == 6;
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
        // WMTK_GROW_FDIST's centroids are exempt (its triangles need no inside disk >= l_k).
        if (spacing && !fdist && !sp_take_far(P(m), m)) ++sp.centroid_close;
        sep_note(m, 1);
        if (bf < 0) return;
        set_vband(m, bf);
        for (int j = 0; j < 3; ++j) {
            eband[ekey(t3[j], m)] = bf;
            fband[fkey(fid_of(t3[j], t3[(j + 1) % 3], m))] = bf;
        }
    };
    // At the midpoint, or with `from_a` at a + *from_a (b - a), exact (the gap cut, below). kind:
    // the new vertex's kind for sep_note() if >= 0 (WMTK_GROW_FDIST's cuts, 6).
    const auto split_mid = [&](const size_t a,
                               const size_t b,
                               const Rational* from_a = nullptr,
                               const int kind = -1) {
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
        sep_note(m, kind >= 0 ? kind : from_a != nullptr ? 3 : 2);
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
    bool cycled = false; // WMTK_GROW_CLAIM_FIRST only: queue1's safety count fired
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
        // WMTK_GROW_CLAIM_FIRST only: takes not run because a simplex still broke (C) with
        // diameter >= l_k after the restoring pass.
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
    // why). Log only: the breaking triangles it restored, and of them those with a forbidden edge
    // at s.
    const bool gap_cut = [] {
        const char* e = std::getenv("WMTK_GROW_GAP_CUT");
        return e != nullptr && std::string(e) == "1";
    }();
    size_t gap_tris = 0, gap_at_s = 0, gap_opp_cuts = 0;
    // WMTK_GROW_FDIST (see the switch), a round's counts, logged, then reset: the triangles the
    // passes cut, from St(s) (breaking()) and added by the closure; centroid stars, edge cuts,
    // spoke cuts; after a pass, triangles not forbidden, with a forbidden face and not small,
    // among the pieces (at a vertex the pass made) and St(s) (must be 0 but for those with a face
    // forbidden by the self clause alone, counted apart: not covered), and among the other
    // triangles at the vertices of the cut triangles (log only: the pass did not change them);
    // fd_small() calls, and of them those that found the triangle not small for a region at the
    // resolution limit (d below); R3's operations refused for making a triangle not small with a
    // forbidden face (collapses, swaps, moves).
    struct FdistStats
    {
        size_t b_st = 0, b_closure = 0, stars = 0, edge_cuts = 0, spoke_cuts = 0, left = 0,
               left_self = 0, left_other = 0, certs = 0, res_limited = 0, ref_collapse = 0,
               ref_swap = 0, ref_move = 0, leb = 0, leb_forb = 0;
    };
    FdistStats fd;
    int fd_phase = 0; // R3's running operation for its test: 1 collapses, 2 swaps, 3 moves, 0 none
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
    const auto fd_dist = [&](const FdCand& c, const Vector2d& q) {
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
    // WMTK_GROW_FDIST: whether triangle fid of band k is small for the forbidden set given by fv,
    // fe, ff (a vertex, an edge, a triangle by face id; the take's, relative to s, or in R3 the tag
    // permissions): every point p of it with f_k(p) <= delta_k within l_k of the set. A guard in
    // doubles, as the inside disk is. The candidates: the forbidden simplices of the triangles a
    // walk through shared vertices meets from fid, entering a triangle only if its bounding box
    // lies within l_k of fid's (a forbidden simplex within l_k of fid is a face of a triangle that
    // crosses the shortest segment between them, and those triangles are such a walk). Then a
    // certificate on a region R, fid first, f_k exact at its corners (dist_k):
    //  a. a corner q with f_k(q) - (q's farthest corner) > delta_k: f_k > delta_k on all of R
    //     (f_k is 1-Lipschitz), small;
    //  b. all three corners within l_k of one candidate: so is all of R (the distance to a convex
    //     set is convex), small;
    //  c. a corner q with f_k(q) <= delta_k farther than l_k from every candidate: not small;
    //  d. R's diameter below l_k / 64: not small (not certified), counted;
    //  e. else R split at its edge midpoints into 4, small iff all 4 are.
    // Why d says not small (Uday 12-14): small there was accepted without proof (54 of 236,837
    // certificates in fdist64), so the bound l_k did not hold. Not small costs only cuts: a
    // triangle not small with a forbidden face has an edge longer than l_k at an F-point (else
    // all of it lies within l_k of that point, b), so a pass cuts it, and every piece of a pass
    // that keeps a forbidden face has its three corners within l_k of one forbidden simplex (the
    // take says why), which b certifies at once. The floor bounds the work, not the guarantee.
    const auto fd_small =
        [&](const size_t fid, const int k, const auto& fv, const auto& fe, const auto& ff) {
            const double reach = l_term * (1. + 1e-6);
            const auto box = [&](const std::array<Vector2d, 3>& x) {
                return std::array<Vector2d, 2>{
                    {x[0].cwiseMin(x[1]).cwiseMin(x[2]), x[0].cwiseMax(x[1]).cwiseMax(x[2])}};
            };
            const auto corners = [&](const size_t f) {
                const auto vs = oriented_tri_vids(f);
                return std::array<Vector2d, 3>{{P(vs[0]), P(vs[1]), P(vs[2])}};
            };
            const std::array<Vector2d, 3> X = corners(fid);
            const std::array<Vector2d, 2> bx_t = box(X);
            const auto near = [&](const std::array<Vector2d, 2>& b) {
                const Vector2d gap =
                    (bx_t[0] - b[1]).cwiseMax(b[0] - bx_t[1]).cwiseMax(Vector2d::Zero());
                return gap.norm() <= reach;
            };
            std::set<size_t> seen{fid};
            std::vector<size_t> todo{fid}, met;
            while (!todo.empty()) {
                const size_t g = todo.back();
                todo.pop_back();
                met.push_back(g);
                for (const size_t w : oriented_tri_vids(g)) {
                    for (const size_t h : get_one_ring_fids_for_vertex(w)) {
                        if (seen.insert(h).second && near(box(corners(h)))) todo.push_back(h);
                    }
                }
            }
            std::set<size_t> mv;
            std::set<std::array<size_t, 2>> me;
            std::vector<FdCand> cand;
            for (const size_t g : met) {
                const auto gs = oriented_tri_vids(g);
                for (int j = 0; j < 3; ++j) {
                    mv.insert(gs[size_t(j)]);
                    me.insert(ekey(gs[size_t(j)], gs[size_t((j + 1) % 3)]));
                }
                if (ff(g)) cand.push_back({3, corners(g)});
            }
            for (const size_t v : mv) {
                if (fv(v)) cand.push_back({1, {{P(v), P(v), P(v)}}});
            }
            for (const auto& [a, b] : me) {
                if (fe(a, b)) cand.push_back({2, {{P(a), P(b), P(b)}}});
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
                Vector2d p;
                double f;
                std::vector<char> near; // per candidate: within l_k
                bool none_near;
            };
            const auto corner = [&](const Vector2d& p) {
                Corner c{p, dist_k(k, p), std::vector<char>(cand.size(), 0), true};
                for (size_t i = 0; i < cand.size(); ++i) {
                    c.near[i] = fd_dist(cand[i], p) <= l_term ? 1 : 0;
                    c.none_near = c.none_near && !c.near[i];
                }
                return c;
            };
            bool limited = false;
            std::function<bool(const Corner&, const Corner&, const Corner&)> rec =
                [&](const Corner& a, const Corner& b, const Corner& c) {
                    const std::array<const Corner*, 3> R{{&a, &b, &c}};
                    double diam = 0.;
                    for (const Corner* q : R) {
                        double r = 0.;
                        for (const Corner* u : R) r = std::max(r, (q->p - u->p).norm());
                        if (q->f - r > dk) return true;
                        diam = std::max(diam, r);
                    }
                    for (size_t i = 0; i < cand.size(); ++i) {
                        if (a.near[i] && b.near[i] && c.near[i]) return true;
                    }
                    for (const Corner* q : R) {
                        if (q->f <= dk && q->none_near) return false;
                    }
                    if (diam < l_term / 64.) {
                        limited = true;
                        return false;
                    }
                    const Corner ab = corner(0.5 * (a.p + b.p)), bc = corner(0.5 * (b.p + c.p)),
                                 ca = corner(0.5 * (c.p + a.p));
                    return rec(a, ab, ca) && rec(ab, b, bc) && rec(ca, bc, c) && rec(ab, bc, ca);
                };
            ++fd.certs;
            const bool is_small = rec(corner(X[0]), corner(X[1]), corner(X[2]));
            if (limited) ++fd.res_limited;
            return is_small;
        };
    // WMTK_GROW_FDIST in R3 and for N: the tag permissions of band 0 (R3 takes one entry); there
    // is no take vertex, so no self clause. Whether triangle fid is allowed, has a forbidden face
    // and is not small.
    const auto fd_tag_v = [&](const size_t v) { return !allowed_vertex_k(0, v); };
    const auto fd_tag_e = [&](const size_t a, const size_t b) { return !allowed_edge_k(0, a, b); };
    const auto fd_tag_f = [&](const size_t f) { return !allowed_face_k(0, f); };
    const auto fd_tag_breaks = [&](const size_t fid) {
        if (fd_tag_f(fid)) return false;
        const auto vs = oriented_tri_vids(fid);
        bool face = false;
        for (int j = 0; j < 3; ++j)
            face =
                face || fd_tag_v(vs[size_t(j)]) || fd_tag_e(vs[size_t(j)], vs[size_t((j + 1) % 3)]);
        return face && !fd_small(fid, 0, fd_tag_v, fd_tag_e, fd_tag_f);
    };
    // The take at front vertex s of band k. It reads and changes only Cl St(s). mode: TAKE_ALL as
    // the rounds without WMTK_GROW_CLAIM_FIRST run it; TAKE_NO_SPLIT (claim-first, takes without
    // restoring): if a simplex of St(s) breaks (C) with diameter >= l_k, nothing happens and it
    // returns false; TAKE_RESTORED (claim-first, after them): restoring (C), then no take if a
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
        // WMTK_GROW_FDIST (see the switch): whether triangle f has a forbidden face, s not read
        // (as in breaking()); whether f is small for this take. EXPERIMENTAL 12-15 (Uday: "yes
        // try"): the self clause is read only in Cl St(s), where the take acts (in St(s) the
        // same as forb_v, forb_e, forb_f); beyond it only the tag part. MEASURED (the 64 cases):
        // with the self clause read anywhere (runs_12-15/rel64), every vertex of O's front not
        // joined to s by an edge of O was an F-point, so the bisection's spread refined along
        // the whole front (dd_c: the strip lies on the front after round 1) and the strip stayed
        // inside O to the end; with the tag part alone (runs_12-15/tag64), a triangle whose
        // vertices are in O but whose far edge is in no Cl St_O of its vertices stayed unclaimed
        // (scene_d0.6_in: an unclaimed point 1.61 l_k from F and O); read in Cl St(s) only
        // (runs_12-15/st64): 64/64 converged, triangles 181339 -> 151527 (dd_c 8324 -> 3056),
        // the farthest unclaimed point 0.12 l_k.
        const auto fd_forb_v = [&](const size_t v) {
            if (!allowed_vertex_k(k, v)) return true;
            if (self || v == s || !inO_v(v)) return false;
            return try_tuple_from_edge({{s, v}}).has_value() && !inO_e(s, v);
        };
        const auto fd_forb_e = [&](const size_t a, const size_t b) {
            if (!allowed_edge_k(k, a, b)) return true;
            bool in_cl = a == s || b == s;
            for (const size_t f : get_incident_fids_for_edge(a, b)) in_cl = in_cl || has_s(f);
            return in_cl && forb_e(a, b);
        };
        const auto fd_forb_f = [&](const size_t f) { return !allowed_face_k(k, f); };
        const auto fd_forb_face = [&](const size_t f) {
            const auto vs = oriented_tri_vids(f);
            for (int j = 0; j < 3; ++j) {
                const size_t a = vs[size_t(j)], b = vs[size_t((j + 1) % 3)];
                if ((a != s && fd_forb_v(a)) || fd_forb_e(a, b)) return true;
            }
            return false;
        };
        const auto fd_small_s = [&](const size_t f) {
            return fd_small(f, k, fd_forb_v, fd_forb_e, fd_forb_f);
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
                // WMTK_GROW_FDIST (Uday 12-14, see the switch): small = every point with f_k <=
                // delta_k within l_k of F_s; d stays the logged size.
                if (!forb_face || (fdist || fd_test ? fd_small_s(f) : d < l)) continue;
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
                if (fdist) {
                    // The F-distance cut (WMTK_GROW_FDIST, Uday 12-14; see the switch). B = the
                    // triangles of St(s) breaking (C). The cut edges of a triangle of B: its edges
                    // not forbidden, longer than l_k, with an F-point end. The closure: the other
                    // triangle at a cut edge joins B if it is allowed, has a forbidden face and is
                    // not small (relative to s, also off St(s)), and its cut edges count, until
                    // none joins. Then, in this order: each triangle of B with two or more
                    // F-points is split at its centroid g (its spokes: (g, a), a an F-point of
                    // it); each cut edge is cut at l_k / 2 from each F-point end (|ab| > l_k keeps
                    // two cuts apart; the second lies on the sub-edge the first left); each spoke
                    // longer than l_k is cut at l_k / 2 from a. Why the order: a split joins the
                    // new point to the opposite vertex of each triangle at the edge; in a triangle
                    // with two F-points that vertex can be an F-point, which leaves a long edge at
                    // it whose pieces break (C) again; split at the centroid first, the opposite
                    // vertex is g. After the pass every piece of a triangle of B is small or has
                    // no forbidden face: a piece at an F-point lies within l_k / 2 of it, a piece
                    // along a forbidden edge within l_k / 2 of that edge, the piece in the middle
                    // has only allowed faces; a triangle beyond a cut edge is small, has no
                    // forbidden face, is forbidden or is in B, and its pieces keep that. So (C)
                    // holds at s after one pass, and splits keep it. The cut points and centroids
                    // are take vertices (sp_take: R3b never removes them, later take insertions
                    // keep h from them), but no spacing test refuses them, and there is no
                    // centroid fallback. Checked after the pass (fd.left: must be 0 but for the
                    // pieces with a face forbidden by the self clause alone, below).
                    const size_t v0 = vert_capacity();
                    std::map<size_t, bool> fpt; // F-points, read on the mesh before the pass
                    const auto fpoint = [&](const size_t v) {
                        const auto it = fpt.find(v);
                        if (it != fpt.end()) return it->second;
                        bool r = fd_forb_v(v);
                        for (const size_t u : link(v)) r = r || forb_e(v, u);
                        for (const size_t f : get_one_ring_fids_for_vertex(v)) r = r || forb_f(f);
                        fpt[v] = r;
                        return r;
                    };
                    const auto key3 = [](std::array<size_t, 3> t) {
                        std::sort(t.begin(), t.end());
                        return t;
                    };
                    std::vector<std::array<size_t, 3>> B = br.tris;
                    std::set<std::array<size_t, 3>> in_B;
                    for (const auto& t3 : B) in_B.insert(key3(t3));
                    std::set<std::array<size_t, 2>> cut_es;
                    for (size_t i = 0; i < B.size(); ++i) {
                        const std::array<size_t, 3> t3 = B[i];
                        for (int j = 0; j < 3; ++j) {
                            const size_t a = t3[size_t(j)], b = t3[size_t((j + 1) % 3)];
                            if (forb_e(a, b) || !(len(a, b) > l) || !(fpoint(a) || fpoint(b)))
                                continue;
                            cut_es.insert(ekey(a, b));
                            for (const size_t g : get_incident_fids_for_edge(a, b)) {
                                const auto ws = oriented_tri_vids(g);
                                const std::array<size_t, 3> w3{{ws[0], ws[1], ws[2]}};
                                if (in_B.count(key3(w3)) || forb_f(g) || !fd_forb_face(g) ||
                                    fd_small_s(g))
                                    continue;
                                in_B.insert(key3(w3));
                                B.push_back(w3);
                                ++fd.b_closure;
                            }
                        }
                    }
                    fd.b_st += br.tris.size();
                    for (const auto& t3 : B) {
                        for (const size_t v : t3) fpoint(v);
                    }
                    std::vector<std::array<size_t, 2>> spokes; // (g, a)
                    size_t stars = 0, edge_cuts = 0, spoke_cuts = 0;
                    if (fd_leb) {
                        // EXPERIMENTAL 12-15 (WMTK_GROW_FDIST_LEB, not agreed): in place of the
                        // centroid, edge and spoke cuts, longest-edge bisection (Rivara's LEPP).
                        // While a triangle of B, or a triangle at a vertex made since, is allowed,
                        // has a forbidden face and is not small: from it, step to the triangle
                        // across its longest edge until that edge is the longest edge of both
                        // its triangles (or has one), split that edge at its midpoint (forbidden
                        // edges too; the new vertex is a take vertex), and repeat until the
                        // triangle itself is split. Why: the cut above leaves one piece along a
                        // whole forbidden edge (a, b), within l_k / 2 of it, its apex l_k / 2
                        // from a: AMIPS about 1.15 |ab| / h (MEASURED dd_c, fdist64b: |ab| 24.5
                        // l_k, h 0.26 l_k, 107; a later midpoint split of its long side made the
                        // apex of the AMIPS-138 triangle there, and the spacing test then refuses
                        // the split of (a, b), its midpoint 0.15 l_k from that apex). Bisection
                        // keeps the triangles in finitely many shapes (the smallest angle at
                        // least half the first one's), and a triangle with a forbidden face and
                        // diameter <= l_k is small, so the pass ends (argued; the self clause,
                        // whose F_s grows when an edge at s is split, not covered).
                        const auto alive3 =
                            [&](const std::array<size_t, 3>& t3) -> std::optional<size_t> {
                            if (!try_tuple_from_edge({{t3[0], t3[1]}}).has_value())
                                return std::nullopt;
                            for (const size_t f : get_incident_fids_for_edge(t3[0], t3[1])) {
                                for (const size_t c : oriented_tri_vids(f)) {
                                    if (c == t3[2]) return f;
                                }
                            }
                            return std::nullopt;
                        };
                        // The longest edge; ties by the vertex ids, so both triangles at an edge
                        // agree.
                        const auto longest = [&](const size_t f) {
                            const auto vs = oriented_tri_vids(f);
                            std::array<size_t, 2> best{};
                            double bl = -1.;
                            for (int j = 0; j < 3; ++j) {
                                const auto e = ekey(vs[size_t(j)], vs[size_t((j + 1) % 3)]);
                                const double le = len(e[0], e[1]);
                                if (le > bl || (le == bl && e < best)) {
                                    bl = le;
                                    best = e;
                                }
                            }
                            return best;
                        };
                        const auto need = [&](const size_t f) {
                            return !forb_f(f) && fd_forb_face(f) && !fd_small_s(f);
                        };
                        std::vector<std::array<size_t, 3>> work = B;
                        while (!work.empty()) {
                            const std::array<size_t, 3> t3 = work.back();
                            work.pop_back();
                            const auto f0 = alive3(t3);
                            if (!f0.has_value() || !need(*f0)) continue;
                            const size_t m0 = vert_capacity();
                            for (auto f = f0; f.has_value(); f = alive3(t3)) {
                                size_t g = *f;
                                for (;;) {
                                    const auto e = longest(g);
                                    std::optional<size_t> h;
                                    for (const size_t x : get_incident_fids_for_edge(e[0], e[1])) {
                                        if (x != g) h = x;
                                    }
                                    if (!h.has_value() || longest(*h) == e) {
                                        fd.leb_forb += forb_e(e[0], e[1]) ? 1 : 0;
                                        split_mid(e[0], e[1], nullptr, 6);
                                        ++fd.leb;
                                        break;
                                    }
                                    g = *h;
                                }
                            }
                            for (size_t v = m0; v < vert_capacity(); ++v) {
                                for (const size_t x : get_one_ring_fids_for_vertex(v)) {
                                    const auto ws = oriented_tri_vids(x);
                                    work.push_back({{ws[0], ws[1], ws[2]}});
                                }
                            }
                        }
                        cut_es.clear();
                    }
                    for (const auto& t3 : B) {
                        if (fd_leb ||
                            int(fpoint(t3[0])) + int(fpoint(t3[1])) + int(fpoint(t3[2])) < 2)
                            continue;
                        const size_t g = vert_capacity();
                        split_centroid(t3);
                        ++stars;
                        for (const size_t a : t3) {
                            if (fpoint(a)) spokes.push_back({{g, a}});
                        }
                    }
                    for (const auto& [a, b] : cut_es) {
                        const bool fa = fpoint(a), fb = fpoint(b);
                        const size_t x = fa ? a : b, y = fa ? b : a, m = vert_capacity();
                        const Rational t0(0.5 * l / len(x, y));
                        split_mid(x, y, &t0, 6);
                        ++edge_cuts;
                        if (fa && fb) {
                            const Rational t1(0.5 * l / len(b, m));
                            split_mid(b, m, &t1, 6);
                            ++edge_cuts;
                        }
                    }
                    for (const auto& [g, a] : spokes) {
                        if (!(len(g, a) > l)) continue;
                        const Rational t(0.5 * l / len(a, g));
                        split_mid(a, g, &t, 6);
                        ++spoke_cuts;
                    }
                    // The check: the pieces (the triangles at a vertex the pass made) and St(s),
                    // then the other triangles at the vertices of B.
                    std::set<size_t> pieces, others;
                    for (size_t v = v0; v < vert_capacity(); ++v) {
                        for (const size_t f : get_one_ring_fids_for_vertex(v)) pieces.insert(f);
                    }
                    for (const size_t f : get_one_ring_fids_for_vertex(s)) pieces.insert(f);
                    for (const auto& t3 : B) {
                        for (const size_t v : t3) {
                            for (const size_t f : get_one_ring_fids_for_vertex(v)) {
                                if (!pieces.count(f)) others.insert(f);
                            }
                        }
                    }
                    const auto still = [&](const size_t f) {
                        return !forb_f(f) && fd_forb_face(f) && !fd_small_s(f);
                    };
                    // A face forbidden by the self clause alone (in O, not in Cl St_O(s)): the
                    // pass can move a vertex of O out of Cl St_O(s), cutting an edge of O at s
                    // (its ends are F-points where O borders a forbidden region), so F_s grows
                    // in the pass; the argument does not cover it (see the switch).
                    const auto self_only = [&](const size_t f) {
                        const auto vs = oriented_tri_vids(f);
                        for (int j = 0; j < 3; ++j) {
                            const size_t a = vs[size_t(j)], b = vs[size_t((j + 1) % 3)];
                            if ((a != s && fd_forb_v(a) && allowed_vertex_k(k, a)) ||
                                (forb_e(a, b) && allowed_edge_k(k, a, b)))
                                return true;
                        }
                        return false;
                    };
                    for (const size_t f : pieces) {
                        if (!still(f)) continue;
                        ++fd.left;
                        fd.left_self += self_only(f) ? 1 : 0;
                    }
                    for (const size_t f : others) fd.left_other += still(f) ? 1 : 0;
                    fd.stars += stars;
                    fd.edge_cuts += edge_cuts;
                    fd.spoke_cuts += spoke_cuts;
                    ++st.passes;
                    st.split_e += edge_cuts + spoke_cuts;
                    st.split_f += stars;
                    tf_frame(
                        "1_restoring",
                        fmt::format(
                            "restoring (C), the F-distance cut on {} triangles ({} breaking (C) "
                            "in St(s)): {} centroid splits, {} edge cuts, {} spoke cuts",
                            B.size(),
                            br.tris.size(),
                            stars,
                            edge_cuts,
                            spoke_cuts),
                        {});
                } else if (gap_cut) {
                    // The gap cut (WMTK_GROW_GAP_CUT; 3D's, which gives the measurements, and
                    // PRECONDITION_C.md, G1 and G2): each edge (s, w) of the breaking triangles
                    // split once, at distance min(l_k / 2, |s w| / 2) from w. A breaking triangle
                    // (s, x, y) whose forbidden faces lie in (x, y) leaves the piece (s, m_x, m_y):
                    // its faces off s lie in (s, x), (s, y) or inside the triangle, so it breaks
                    // (C) no more. The rest of the triangle has its vertices within l_k / 2 of the
                    // line of (x, y), so its triangles' inside disks, inside that strip, are
                    // smaller than l_k and no take splits them again. A breaking triangle with a
                    // forbidden edge at s keeps it in every piece at s, wherever its edges are
                    // cut, so no piece of it at s is ever in D(s); its edges at s are cut at
                    // min(l_k / 2, |s w| / 2) from s instead: its piece at s then lies in the disk
                    // of radius l_k / 2 about s, so its inside disk is smaller than l_k and (C)
                    // holds after one take. An edge of both kinds of triangle takes the cut at s;
                    // the first kind's piece at s still has no forbidden face. Each edge is cut at
                    // a point of its own, so the triangles sharing it agree. MEASURED
                    // (runs_12-13/gap2d_64_lk0.02, the 64 at l_k 0.02 delta with remeshing): all
                    // 64 converge (the derived pass stops 3 at the round cap), but the end
                    // states' worst AMIPS rises from 19-40 to 145-2367 in the double-disk cases,
                    // and 25 triangles end above AMIPS 100 (0 with the derived pass). The piece
                    // (m, w, x) next to w of a triangle (s, w, x) cut at l_k / 2 from w has
                    // AMIPS of order |w x| / (l_k sin(angle at w)); remeshing leaves it.
                    std::set<size_t> ws, near_s;
                    for (const auto& t3 : br.tris) {
                        bool at_s = false;
                        for (const size_t w : t3) at_s = at_s || (w != s && forb_e(s, w));
                        ++gap_tris;
                        gap_at_s += at_s;
                        // WMTK_GROW_GAP_FORB (see the switch): the vertices of the triangle's
                        // forbidden simplices off s.
                        std::set<size_t> wf;
                        if (gap_forb && !at_s) {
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
                            if (gap_forb && !at_s && !wf.empty() && !wf.count(w)) continue;
                            ws.insert(w);
                            if (at_s) near_s.insert(w);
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
                    std::set<std::array<size_t, 2>> opp; // WMTK_GROW_GAP_OPP
                    if (gap_opp) {
                        for (const auto& t3 : br.tris) {
                            for (int j = 0; j < 3; ++j) {
                                const size_t a = t3[j], b = t3[(j + 1) % 3];
                                if (a == s || b == s || forb_e(a, b)) continue;
                                if (forb_v(a) || forb_v(b)) opp.insert(ekey(a, b));
                            }
                        }
                    }
                    for (const size_t w : ws) {
                        const double lw = len(s, w);
                        const double d = gap_mid ? 0.5 : std::min(0.5 * l, 0.5 * lw) / lw;
                        const Rational from_s(near_s.count(w) ? d : 1.0 - d);
                        if (spacing &&
                            !sp_take_far(P(s) + from_s.to_double() * (P(w) - P(s)), size_t(-1))) {
                            ++cuts_refused;
                            continue;
                        }
                        split_mid(s, w, &from_s);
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
    // EXPERIMENTAL (Uday 12-13, "we can try this"), WMTK_GROW_CLAIM_FIRST=1, the claim-first round
    // order: every take that can run without restoring (C) runs before any restoring. queue1 holds
    // takes without restoring, queue2 vertices that need restoring, each lowest (f_k / delta_k, k,
    // f_k, id) first. A round starts with queue1 = its front. Pop v from queue1: off the front,
    // drop it; a simplex of St(v) breaks (C) with diameter >= l_k, push v to queue2 (once per
    // round); else its take (metric cut and claim, unchanged). After every take that changed the
    // mesh, the vertices of O in Cl St(s) go to queue1 (and leave queue2). Only when queue1 is
    // empty, the first vertex of queue2, re-checked: its take without restoring if (C) now holds,
    // else restoring (C) and the take (none if (C) still breaks after the pass); then queue1 is
    // drained again. The round ends when both queues are empty; the takes run one at a time. Why:
    // in the scene at delta 1.0, round 1, take 6 (runs_12-13/C_frames/takes5_6_red_green.png),
    // (x, s, w) broke (C) at s = 90 but lay in D(w) for w = 256, which had joined O at take 3 of
    // the same round and so waited for round 2; the restoring pass at s left pieces no take could
    // claim, and the slit grew from them. Claimed first by w, (x, s, w) puts x in Cl St_O(s), and
    // s claims (x, s, y) with no split. Draining queue1 ends: a take queues vertices only after a
    // claim or a split, framework splits come only from queue2 (each vertex once per round), and
    // the metric cut (the contract) is assumed to split finitely; a safety count stops the run if
    // queue1 pops exceed 100 x the vertices in a round.
    const bool claim_first = [] {
        const char* e = std::getenv("WMTK_GROW_CLAIM_FIRST");
        return e != nullptr && std::string(e) == "1";
    }();
    // EXPERIMENTAL 12-13 (env WMTK_GROW_REMESH=1; the loop Uday agreed 12-13), a round of R0, R1,
    // the exit check, R2 and R3. R0: queue1 = the front, queue2 empty. R1: queue1 drained as the
    // claim-first order drains it (above), a vertex past the level set (f_k > delta_k + tol_k)
    // skipped. Exit: R1 claimed nothing and cut nothing and queue2 is empty, so the mesh is the
    // previous round's R3 output, unchanged since (WMTK_GROW_SPACING: no insertion, collapse or
    // claim since the previous exit check, and queue2 empty).
    // R2: each vertex of queue2 once, as claim-first
    // takes it from queue2 (re-checked; restoring (C) if it still breaks; the take), its pushes
    // dropped (R0 refills queue1 next round). R3: remeshing of the whole mesh at the old loop's
    // target length l s (TOpsLoop2d.cpp, t_ops_loop()): length splits (R3a), length collapses
    // (R3b), swaps (R3c) and one smoothing pass (R3d), below. Every R3 operation keeps (C) at the
    // front vertices it touches (brk_c, below); the round logs how many front vertices break (C)
    // with a simplex not smaller than l_k after R3. WMTK_GROW_SPLIT_FIRST=1
    // runs R3a first in the round instead, before R0 reads the front, so queue1 holds the front
    // as the splits leave it (read before them, a front vertex a split makes would wait for a
    // take next to it to queue it). One entry only: R3 changes O's simplices through the
    // engine's operations, which carry the labels (membership in O) but not the band maps.
    const auto env_on = [](const char* name) {
        const char* e = std::getenv(name);
        return e != nullptr && std::string(e) == "1";
    };
    const bool remesh = env_on("WMTK_GROW_REMESH");
    if (spacing && !remesh)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: WMTK_GROW_SPACING needs WMTK_GROW_REMESH (its exit check)");
    // EXPERIMENTAL 12-15 (Uday: "can we also run F-bisection now?", with the spacing rules off):
    // the spacing is no longer required; without it no termination argument holds, the round cap
    // bounds the run.
    if (fdist && !remesh)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: WMTK_GROW_FDIST needs WMTK_GROW_REMESH=1");
    if (fd_leb && !fdist)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: WMTK_GROW_FDIST_LEB needs WMTK_GROW_FDIST=1");
    const bool split_first = remesh && env_on("WMTK_GROW_SPLIT_FIRST");
    // WMTK_GROW_REMESH_LOCAL=1 (Uday 12-13, an option, off by default): from round 2 on, R3a,
    // R3b and R3c act only on the edges with an end in the round's region (r3_region, below);
    // round 1 remeshes the whole mesh. MEASURED (runs_12-13/remesh3_local against remesh3, the
    // 16 scene runs): the same status, rounds and claims in every run; R3's time 1.03 -> 0.52 s
    // at delta 1.0, 2.99 -> 1.63 s at delta 1.5; the worst AMIPS up to 43 where it was 11
    // (delta 1.0), edges up to 1.9 l s left outside the region where R3a first left 1.33.
    const bool remesh_local = remesh && env_on("WMTK_GROW_REMESH_LOCAL");
    // EXPERIMENTAL 12-14 (env WMTK_GROW_SMOOTH=chart, with WMTK_GROW_REMESH; the rule Uday agreed
    // 12-14, vertex_take/SMOOTHING_PROPOSAL_12-14.md): R3d moves every vertex inside its slide
    // domain by one rule (smooth_vertex_in_slide_domain()) in place of its roles. Unset, R3d is
    // as before; one binary runs both for the A/B.
    const bool smooth_chart = remesh && [] {
        const char* e = std::getenv("WMTK_GROW_SMOOTH");
        return e != nullptr && std::string(e) == "chart";
    }();
    // What holds a vertex under WMTK_GROW_SMOOTH=chart, from this one function so that simwild's
    // tracked set can replace it after the junction PR (Uday 12-14, decision 5: until then the
    // loop's own tracked features, a placeholder): the tracked feature F(v) (feature_v()), its
    // dimension d_F, and for a curve its input geometry G(F), F's edges where round 1 starts at
    // their positions then (curve_input, filled before round 1): the input's segments, which the
    // construction's midpoint splits subdivide; and v's star restricted to F, the other ends of
    // its two edges of F (exactly two: tracked_feature_v() names a vertex a curve's only then).
    std::vector<ChartSource> curve_input; // per feature id; segments for a curve alone
    const auto tracked_hold = [&](const size_t v) {
        SlideHold h;
        const int id = feature_v(v);
        h.feature_dim = feature_dim[size_t(id)];
        if (h.feature_dim == 1) {
            if (size_t(id) < curve_input.size()) h.input = &curve_input[size_t(id)];
            size_t n = 0;
            for (const size_t u : link(v))
                if (n < 2 && feature_e(v, u) == id) h.curve_nbr[n++] = u;
        }
        return h;
    };
    if (remesh && nb != 1)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: WMTK_GROW_REMESH takes one entry only");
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
    // R3's substructures: the edges of the tracked curves, and O's edges in at most one triangle
    // of O (its boundary, the domain wall included, and its one-dimensional parts).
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
        // counts after them left out), R3a included where WMTK_GROW_SPLIT_FIRST runs it first;
        // that R3a with its (C) readings.
        double t_passes = 0, t_split_first = 0;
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
        // WMTK_GROW_SMOOTH=chart: per kind the old roles told apart (the domain wall, tracked
        // points, front vertices on a curve, front vertices off the level set by more than tol,
        // front vertices on it, the rest), and per dimension of the slide domain where the pass
        // starts (0, 1, 2), the vertices and those of them that moved; wall vertices moved;
        // smooth_vertex_in_slide_domain()'s counts.
        std::array<size_t, 6> d_kind{}, d_kind_moved{};
        std::array<size_t, 3> d_dim{}, d_dim_moved{};
        size_t d_moved_wall = 0, d_band_v_on = 0; // of d_band_v, front vertices on the level set
        SlideStats d_slide;
        double t_smooth = 0;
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
            // WMTK_GROW_FDIST (Uday 12-14, the termination argument at the switch): an R3b
            // collapse, an R3c swap or an R3d move (fd_phase; not R3a's splits nor the quality
            // step's, which the spacing rules pack) is refused if a triangle it makes is allowed,
            // has a forbidden face and is not small, by the tag permissions (fd_tag_breaks()), so
            // N rises only at splits.
            if (fdist && fd_phase != 0) {
                for (const Tuple& t : tris) {
                    if (!fd_tag_breaks(t.fid(*this))) continue;
                    ++(fd_phase == 1 ? fd.ref_collapse : fd_phase == 2 ? fd.ref_swap : fd.ref_move);
                    return false;
                }
            }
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
    // The region of WMTK_GROW_REMESH_LOCAL: the closed star of the vertices the round's takes,
    // metric cuts and restores made or whose star they changed (a triangle, an edge or the
    // vertex made, removed or relabelled; a take only relabels), read against r3_snap(), taken
    // when R1 starts; with the vertices R3a makes in it. Under WMTK_GROW_SPLIT_FIRST the round's
    // R3a runs before its takes, and acts on the previous round's region. r3_local off: the
    // whole mesh.
    struct MeshSnap
    {
        std::vector<std::array<size_t, 4>> f; // sorted vertices and label + 1; all 0 if removed
        std::map<size_t, int> v; // vertex labels
        std::map<std::array<size_t, 2>, int> e; // edge labels
    };
    bool r3_local = false;
    std::vector<char> r3_region;
    const auto in_region = [&](const size_t v) { return v < r3_region.size() && r3_region[v]; };
    const auto r3_edge_on = [&](const size_t a, const size_t b) {
        return !r3_local || in_region(a) || in_region(b);
    };
    const auto r3_snap = [&]() {
        MeshSnap m;
        for (const Tuple& t : get_faces()) {
            const size_t fid = t.fid(*this);
            std::array<size_t, 3> vs = oriented_tri_vids(fid);
            std::sort(vs.begin(), vs.end());
            if (fid >= m.f.size()) m.f.resize(fid + 1, {{0, 0, 0, 0}});
            m.f[fid] = {{vs[0], vs[1], vs[2], size_t(m_face_extra[fid].label + 1)}};
        }
        for (const Tuple& t : get_vertices())
            m.v[t.vid(*this)] = m_vertex_extra[t.vid(*this)].label;
        for (const auto& [a, b] : all_edges())
            m.e[{{std::min(a, b), std::max(a, b)}}] = m_edge_extra[eid_of(a, b)].label;
        return m;
    };
    // Sets r3_region from the snapshot; returns how many vertices changed.
    const auto set_region = [&](const MeshSnap& s0) {
        const MeshSnap s1 = r3_snap();
        std::vector<char> changed(vert_capacity(), 0);
        const auto mark = [&](const size_t v) {
            if (s1.v.count(v)) changed[v] = 1;
        };
        for (const auto& [v, l] : s1.v) {
            const auto it = s0.v.find(v);
            if (it == s0.v.end() || it->second != l) mark(v);
        }
        const std::array<size_t, 4> none{{0, 0, 0, 0}};
        for (size_t fid = 0; fid < std::max(s0.f.size(), s1.f.size()); ++fid) {
            const auto& f0 = fid < s0.f.size() ? s0.f[fid] : none;
            const auto& f1 = fid < s1.f.size() ? s1.f[fid] : none;
            if (f0 == f1) continue;
            for (const auto& g : {f0, f1}) {
                if (g == none) continue;
                for (int j = 0; j < 3; ++j) mark(g[size_t(j)]);
            }
        }
        for (const auto& [e, l] : s1.e) {
            const auto it = s0.e.find(e);
            if (it != s0.e.end() && it->second == l) continue;
            mark(e[0]);
            mark(e[1]);
        }
        r3_region = changed;
        size_t n = 0;
        for (size_t v = 0; v < changed.size(); ++v) {
            if (!changed[v]) continue;
            ++n;
            for (const size_t y : link(v)) r3_region[y] = 1;
        }
        return n;
    };
    // R3a, length splits, the old loop's (t_ops_loop(), _2_length_split): the engine's pass
    // (split_all_edges()), longest first until no edge has length >= 4/3 l s (split_edge_is_due()),
    // at the exact midpoint (EdgeSplitMode::Midpoint: the split hooks carry labels and tags, see
    // the top). Returns the splits.
    // In the region (r3_local), the same pass edge by edge: longest first, a split's new
    // triangles' edges queued again, the vertex it makes joined to the region, until a sweep
    // splits none.
    const auto r3a_split = [&](RemeshStats& rs) {
        m_edge_split_mode = EdgeSplitMode::Midpoint;
        r3_c_refused = &rs.a_C;
        const size_t before = get_vertices().size();
        // WMTK_GROW_SPACING: every split here passes m_grow_spacing's test (see its declaration).
        m_grow_spacing.on = spacing;
        const size_t sp_refused0 = m_grow_spacing.refused;
        const auto sp_off = [&]() {
            m_grow_spacing.on = false;
            sp.a_refused += m_grow_spacing.refused - sp_refused0;
        };
        if (!r3_local) {
            const size_t sep_m0 = vert_capacity();
            split_all_edges();
            for (size_t v = sep_m0; v < vert_capacity(); ++v) {
                if (tuple_from_vertex(v).is_valid(*this)) sep_note(v, 4);
            }
            sp_off();
            return get_vertices().size() - before;
        }
        using Item = std::pair<double, std::array<size_t, 2>>;
        const auto due = [&](const size_t a, const size_t b) {
            return try_tuple_from_edge({{a, b}}).has_value() && r3_edge_on(a, b) &&
                   split_edge_is_due(edge_tuple(a, b));
        };
        for (bool any = true; any;) {
            any = false;
            std::priority_queue<Item> q;
            for (const auto& [a, b] : all_edges()) {
                if (due(a, b)) q.push({(P(a) - P(b)).squaredNorm(), {{a, b}}});
            }
            while (!q.empty()) {
                const auto [l2, ab] = q.top();
                q.pop();
                const size_t a = ab[0], b = ab[1];
                if (!due(a, b) || (P(a) - P(b)).squaredNorm() != l2) continue;
                const std::vector<size_t> la = link(a);
                std::vector<Tuple> made;
                const size_t sep_m0 = vert_capacity();
                if (!split_edge(edge_tuple(a, b), made)) continue;
                for (size_t v = sep_m0; v < vert_capacity(); ++v) sep_note(v, 4);
                any = true;
                for (const size_t m : link(a)) {
                    if (std::binary_search(la.begin(), la.end(), m)) continue;
                    if (m >= r3_region.size()) r3_region.resize(m + 1, 0);
                    r3_region[m] = 1;
                }
                for (const Tuple& t : made) {
                    const auto vs = oriented_tri_vids(t);
                    for (int j = 0; j < 3; ++j) {
                        const size_t x = vs[size_t(j)], y = vs[size_t((j + 1) % 3)];
                        if (due(x, y)) q.push({(P(x) - P(y)).squaredNorm(), {{x, y}}});
                    }
                }
            }
        }
        sp_off();
        return get_vertices().size() - before;
    };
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
        if (spacing && !take_collapsible && sp_is_take(a)) {
            ++rs.c_take;
            return false;
        }
        // 1. Tracked features held (Uday 12-13: "that region cannot shrink, it has to be held"):
        // a tracked point is never removed; a vertex of a curve only by a collapse onto its
        // neighbour on that curve; the link condition with the curves as the substructure. Each
        // curve held to its envelope, the old loop's (TOpsLoop2d.cpp, _4_length_collapse): the
        // engine's after-check under m_t_ops_hold holds every tracked edge the collapse leaves
        // at b inside the tubes of the boundaries it lies on (collapse_edge_after(); the per-tag
        // tubes of build_boundary_envelopes() at load, eps = envelope_size_rel x the bbox
        // diagonal). The domain wall is in no tube: a vertex of it only where its two wall edges
        // are exactly collinear (orient2d 0 at the exact positions: is_inverted() both ways
        // round), the wall being straight. MEASURED (runs_12-13/remesh, a curve vertex
        // collapsing along its curve at any angle): the forbidden region R3, a closed curve with
        // no point, lost 4.8% to 61% of its area, and O grew over part of where it had been; with
        // every curve held exactly (runs_12-13/remesh2) the curve vertices that could not go
        // left worse triangles.
        const int fa = feature_v(a);
        if (feature_dim[size_t(fa)] == 0) {
            ++rs.c_point;
            return false;
        }
        if (feature_dim[size_t(fa)] == 1) {
            if (feature_e(a, b) != fa) {
                ++rs.c_off_curve;
                return false;
            }
            size_t c = a; // the other end of a's other edge of its curve
            for (const size_t y : link(a)) {
                if (y != b && feature_e(a, y) == fa) c = y;
            }
            if (get_incident_fids_for_edge(a, b).size() == 1 &&
                (c == a || !is_inverted(std::array<size_t, 3>{{c, a, b}}) ||
                 !is_inverted(std::array<size_t, 3>{{b, a, c}}))) {
                ++rs.c_bend;
                return false;
            }
        }
        if (!sub_link_ok(a, b, curve_e)) {
            ++rs.c_curve_link;
            return false;
        }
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
        if (!sub_link_ok(a, b, o_edge_e)) {
            ++rs.c_o_link;
            return false;
        }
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
            flat = flat || is_inverted(ws);
            worst_after = std::max(worst_after, amips_q(ws));
        }
        if (flat || worst_after >= MAX_ENERGY) {
            ++rs.c_flat;
            return false;
        }
        if (worst_after >
            (collapse_triwild ? std::max(worst_before, m_params.stop_energy) : worst_before)) {
            ++rs.c_amips;
            return false;
        }
        if (collapse_limit_len && collapse_leaves_long_edge(a, b)) {
            ++rs.c_long;
            return false;
        }
        // The labels after the collapse: b's, and the edges (b, y), merged; the vertices of
        // Lk(a, b) keep theirs.
        std::map<size_t, EdgeExtra2d> ex;
        for (const size_t y : la) {
            if (y != b) ex[y] = m_edge_extra[eid_of(a, y)];
        }
        for (const size_t y : lb) {
            if (y == a) continue;
            const EdgeExtra2d& e = m_edge_extra[eid_of(b, y)];
            const auto it = ex.find(y);
            if (it == ex.end()) {
                ex[y] = e;
            } else {
                it->second.label = merge_label(it->second.label, e.label);
                it->second.on_curve = it->second.on_curve || e.on_curve;
            }
        }
        const int label_b = merge_label(m_vertex_extra[a].label, m_vertex_extra[b].label);
        std::vector<std::pair<size_t, int>> label_opp;
        for (const size_t c : opp) label_opp.push_back({c, m_vertex_extra[c].label});
        Tuple e = edge_tuple(a, b);
        if (e.vid(*this) != a) e = e.switch_vertex(*this); // the engine retires the tuple's vertex
        r3_fixup = [&]() {
            m_vertex_extra[b].label = label_b;
            for (const auto& [c, l] : label_opp) m_vertex_extra[c].label = l;
            for (const auto& [y, x] : ex) m_edge_extra[eid_of(b, y)] = x;
        };
        r3_c_refused = &rs.c_C;
        const size_t c_C0 = rs.c_C, fd0 = fd.ref_collapse;
        const bool t_ops_was = m_t_ops;
        m_t_ops = true;
        m_t_ops_hold.local() = 1;
        std::vector<Tuple> made;
        const bool done = collapse_edge(e, made);
        m_t_ops_hold.local() = 0;
        m_t_ops = t_ops_was;
        r3_fixup = nullptr;
        if (!done && rs.c_C == c_C0 && fd.ref_collapse == fd0) ++rs.c_engine;
        if (done) {
            sep_retire(a); // log only
            ++sp_since[1];
        }
        return done;
    };
    // R3b, length collapses, the old loop's gate and order (t_ops_loop(), _4_length_collapse):
    // the edges shorter than 4/5 l s (collapsing_l2), shortest first, each tried a -> b, then
    // b -> a; passes until a pass collapses none (each collapse removes a vertex, so it ends).
    const auto r3b_collapse = [&](RemeshStats& rs) {
        while (true) {
            RemeshStats pass;
            std::vector<std::pair<double, std::array<size_t, 2>>> short_edges;
            for (const auto& [a, b] : all_edges()) {
                if (!r3_edge_on(a, b)) continue;
                const double sr = sizing(a, b), l2 = (P(a) - P(b)).squaredNorm();
                if (l2 < m_params.collapsing_l2 * sr * sr) short_edges.push_back({l2, {{a, b}}});
            }
            std::sort(short_edges.begin(), short_edges.end());
            size_t done = 0;
            for (const auto& [l2, ab] : short_edges) {
                for (int dir = 0; dir < 2; ++dir) {
                    const size_t a = ab[size_t(dir)], b = ab[size_t(1 - dir)];
                    if (!tuple_from_vertex(a).is_valid(*this) ||
                        !tuple_from_vertex(b).is_valid(*this) ||
                        !try_tuple_from_edge({{a, b}}).has_value())
                        break;
                    if (try_collapse(a, b, pass)) {
                        ++done;
                        break;
                    }
                }
            }
            ++rs.passes;
            rs.collapses += done;
            rs.c_C_all += pass.c_C;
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
            if (split_edge(e, made)) {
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
    // R3c's swap of edge (a, b), if every guard passes: never an edge of a tracked curve (the
    // domain wall included), of O's boundary or of a one-dimensional part of O; both triangles in
    // one tracked feature and with one label (so one membership in O, and the new triangles,
    // which take the old ones' slots, keep I); no new triangle inverted or flat; the worst AMIPS
    // of the two strictly lower. Through the engine's swap_edge() (the base's swap hooks, under
    // TriWild's rules: its AMIPS rule, no energy rule); edge labels written in its after-check,
    // as above.
    const auto try_swap = [&](const size_t a, const size_t b, RemeshStats& rs) {
        if (curve_e(a, b)) {
            ++rs.s_curve;
            return false;
        }
        const Tuple t = edge_tuple(a, b);
        const auto opps = t.switch_faces(*this);
        if (opps.size() != 1) return false;
        if (o_edge_e(a, b)) {
            ++rs.s_o;
            return false;
        }
        const size_t g1 = t.fid(*this), g2 = opps[0].fid(*this);
        if (feature_f(g1) != feature_f(g2)) {
            ++rs.s_feature;
            return false;
        }
        if (m_face_extra[g1].label != m_face_extra[g2].label) {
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
        const size_t s_C0 = rs.s_C, fd0 = fd.ref_swap;
        const OpRules saved_rules = m_op_rules;
        m_op_rules = OpRules::TriWild;
        std::vector<Tuple> made;
        const bool done = swap_edge(t, made);
        m_op_rules = saved_rules;
        r3_fixup = nullptr;
        if (!done && rs.s_C == s_C0 && fd.ref_swap == fd0) ++rs.s_engine;
        return done;
    };
    // R3c, swaps: one pass over the edges, longest first.
    const auto r3c_swap = [&](RemeshStats& rs) {
        std::vector<std::pair<double, std::array<size_t, 2>>> es;
        for (const auto& [a, b] : all_edges()) {
            if (r3_edge_on(a, b)) es.push_back({(P(a) - P(b)).squaredNorm(), {{a, b}}});
        }
        std::sort(es.begin(), es.end(), [](const auto& x, const auto& y) {
            return x.first != y.first ? x.first > y.first : x.second < y.second;
        });
        for (const auto& [l2, ab] : es) {
            if (!try_tuple_from_edge({{ab[0], ab[1]}}).has_value()) continue;
            rs.swaps += try_swap(ab[0], ab[1], rs) ? 1 : 0;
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
    // WMTK_GROW_SMOOTH=chart (Uday 12-14, SMOOTHING_PROPOSAL_12-14.md section 10): no roles. Every
    // vertex moves inside its slide domain by smooth_vertex_in_slide_domain(), whose comment
    // states the rule, from what holds it where the pass starts (m_t_ops_grow_hold:
    // tracked_hold(), and the level set for a front vertex within tol of it). The accept tests run
    // for every vertex: the side rule (both sides, by membership in O), G' and (C) too. Decision 1:
    // a front vertex more than tol off the level set slides inside its feature; G' keeps each front
    // edge at it from going further outside the band, so no freeze is needed. Decision 2: a wall
    // vertex slides in its box planes, the coordinates exact (smooth_before() lets it pass). So G'
    // reads only the front edges that border a triangle of no band (the proposal's 3.5): with
    // sliding wall vertices it would otherwise hold O's wall edges (one triangle, in O) to the
    // band, which has nothing to do with them. Decision 6: no held-segment split.
    const auto r3d_smooth = [&](RemeshStats& rs) {
        const double t0 = elapsed();
        std::vector<Vector2d> sep_was; // log only: the inserted vertices' places before the pass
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
        // Per vertex at the pass's start (labels and connectivity do not change in it, and a
        // vertex's own f only by its own move): its role, its side (1 O off the front, 2 off O),
        // f and position.
        const size_t nv = vert_capacity();
        std::vector<char> role(nv, 0), side(nv, 0);
        std::vector<double> f0(nv, 0.);
        std::vector<Vector2d> was(nv);
        // The front edges G' reads: o_edge_e(); under WMTK_GROW_SMOOTH=chart those of them that
        // border a triangle of no band (above).
        const auto front_edge = [&](const size_t v, const size_t u) {
            if (!o_edge_e(v, u)) return false;
            if (!smooth_chart) return true;
            for (const size_t f : get_incident_fids_for_edge(v, u))
                if (!inO_f(f)) return true;
            return false;
        };
        // Whether each front edge at v, v at position q, lies inside delta +- tol on all of it.
        // pre_out: a sliding vertex with a front edge outside it where the pass starts (a take's
        // front edge); under WMTK_GROW_SMOOTH=chart every vertex is a sliding one.
        const auto front_in_band = [&](const size_t v, const Vector2d& q) {
            for (const size_t u : link(v)) {
                if (!front_edge(v, u)) continue;
                if (!(bx->min_distance({{q, P(u)}}) >= fdelta - ftol &&
                      bx->max_distance({{q, P(u)}}) <= fdelta + ftol))
                    return false;
            }
            return true;
        };
        std::vector<char> pre_out(nv, 0);
        // WMTK_GROW_SMOOTH=chart: per vertex what holds it, and for the log its kind (d_kind's
        // order), the dimension of its slide domain, whether it is a front vertex.
        std::vector<SlideHold> hold(smooth_chart ? nv : 0);
        std::vector<char> kind(smooth_chart ? nv : 0), dim(smooth_chart ? nv : 0),
            front0(smooth_chart ? nv : 0);
        for (const Tuple& t : get_vertices()) {
            const size_t v = t.vid(*this);
            was[v] = P(v);
            f0[v] = dist(v);
            bool wall = false;
            for (const size_t y : link(v))
                wall = wall || get_incident_fids_for_edge(v, y).size() == 1;
            const int fd = feature_dim[size_t(feature_v(v))];
            if (smooth_chart) {
                hold[v] = tracked_hold(v);
                front0[v] = on_front(v) ? 1 : 0;
                hold[v].on_level_set = front0[v] && on_level_set(v);
                side[v] = inO_v(v) ? 1 : 2;
                kind[v] = wall               ? 0
                          : fd == 0          ? 1
                          : !front0[v]       ? 5
                          : fd == 1          ? 2
                          : !on_level_set(v) ? 3
                                             : 4;
                const size_t np = m_vertex_attribute[v].on_bbox_faces.size();
                const int dE = fd == 0 || np >= 2 ? 0 : fd == 1 || np == 1 ? 1 : 2;
                dim[v] = char(dE > 0 && hold[v].on_level_set ? dE - 1 : dE);
                ++rs.d_kind[size_t(kind[v])];
                ++rs.d_dim[size_t(dim[v])];
                if (!front_in_band(v, P(v))) {
                    pre_out[v] = 1;
                    ++rs.d_band_pre;
                }
                continue;
            }
            if (wall) {
                ++rs.d_wall;
            } else if (fd == 0) {
                ++rs.d_point;
            } else if (on_front(v)) {
                if (fd == 1) {
                    ++rs.d_front_curve;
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
        // WMTK_GROW_SPACING (Uday 12-14, R-move): a move that ends a take vertex closer than h to
        // another alive take vertex is undone. The engine's pass is serial and each vertex's move
        // ends in invariants(), whose last check is m_t_ops_grow_check: a refusal there rolls back
        // that one move, nothing having moved since it began. The vertex is the one the role (under
        // WMTK_GROW_SMOOTH=chart, the hold) was last read for: the engine reads it in every move
        // before the move. Tested before (C), whose check records the state it reads. Under chart
        // the accept tests also run the check per try, so there a refused try goes on to the next.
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
        if (smooth_chart) {
            m_slide_stats = {};
            m_t_ops_grow_hold = [&](const size_t v) {
                sp_cur = v;
                return v < nv ? hold[v] : SlideHold{};
            };
        } else {
            m_t_ops_grow_smooth_role = [&](const size_t v) {
                sp_cur = v;
                return v < nv ? int(role[v]) : 0;
            };
        }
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
                if (!front_edge(v, u)) continue;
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
        m_params.debug_output = frames;
        m_t_ops = t_ops_was;
        m_op_rules = saved_rules;
        m_t_ops_grow_smooth_role = nullptr;
        m_t_ops_grow_hold = nullptr;
        m_t_ops_grow_side_ok = nullptr;
        m_t_ops_grow_front_ok = nullptr;
        m_t_ops_grow_check = check_was;
        rs.d_slide = m_slide_stats;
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
                if (smooth_chart) rs.d_band_v_on += kind[v] == 4;
            }
            if (v >= nv || P(v) == was[v]) continue;
            ++rs.d_moved;
            rs.d_moved_front += smooth_chart ? front0[v] : role[v] == 2;
            const int fd = feature_dim[size_t(feature_v(v))];
            rs.d_moved_curve += fd == 1;
            rs.d_moved_point += fd == 0;
            if (smooth_chart) {
                ++rs.d_kind_moved[size_t(kind[v])];
                ++rs.d_dim_moved[size_t(dim[v])];
                rs.d_moved_wall += !m_vertex_attribute[v].on_bbox_faces.empty();
            }
        }
        rs.d_off_after = front_off();
        for (size_t i = 0; i < sep_was.size(); ++i) { // log only
            if (sep_kind[i] < 0 || P(sep_n0 + i) == sep_was[i]) continue;
            const double d = sep_nearest(sep_n0 + i, sep_n0 + sep_kind.size());
            sep_add(sep_moved_round, d);
            sep_add(sep_moved_total, d);
        }
        rs.t_smooth = elapsed() - t0;
        if (smooth_chart) {
            const SlideStats& sl = rs.d_slide;
            logger().info(
                "\t[grow] round {} (WMTK_GROW_REMESH, R3d, WMTK_GROW_SMOOTH=chart): one smoothing "
                "pass, every vertex in its slide domain, vertices moved {}, of them on the front "
                "{}, "
                "on a tracked curve {}, tracked points {} (must be 0), on a box plane {}; by the "
                "slide domain's dimension where the pass starts, vertices (moved): 0 {} ({}), 1 {} "
                "({}), 2 {} ({}); by the old roles, vertices (moved): the domain wall {} ({}), "
                "tracked points {} ({}), front vertices on a curve {} ({}), front vertices off the "
                "level set by more than tol {} ({}), front vertices on the level set {} ({}), the "
                "rest {} ({}); no chart, left in place: on a curve no piece of the input "
                "between the feet of the vertex's two neighbours along it, as a walk met an end "
                "or a branch of the input first {}, came back to the vertex's foot {}, or both "
                "walks met the same neighbour's foot first {} (each must be 0); a box line's "
                "patch not a simple path {}, "
                "no segment of the domain under the vertex {}, a degenerate segment {}; the level "
                "set dropped at an exact tangential meet {}; vertices with no try off the start "
                "{}, "
                "with a ring inverted in doubles {}; tries refused, by the first test: inverted "
                "{}, "
                "the worst AMIPS not strictly lower {}, a tracked edge out of its tube {}, off a "
                "box "
                "plane {} (must be 0), off the level set by more than tol {}, "
                "smoothing_position_is_allowed() {} (the side of the level set {}), a front edge "
                "further outside delta +- tol than before the slide (change G') {} positions, the "
                "sliding vertices it left in place {} (of them with a front edge outside delta +- "
                "tol where the pass started {}; such sliding vertices {}; front vertices on the "
                "level set among those left in place {}), a front vertex newly breaking (C) {}; "
                "vertices left in place "
                "with a try refused for a tracked edge out of its tube {}; front vertices off the "
                "level set by more than tol {} -> {}; R3d {:.3f} s",
                round,
                rs.d_moved,
                rs.d_moved_front,
                rs.d_moved_curve,
                rs.d_moved_point,
                rs.d_moved_wall,
                rs.d_dim[0],
                rs.d_dim_moved[0],
                rs.d_dim[1],
                rs.d_dim_moved[1],
                rs.d_dim[2],
                rs.d_dim_moved[2],
                rs.d_kind[0],
                rs.d_kind_moved[0],
                rs.d_kind[1],
                rs.d_kind_moved[1],
                rs.d_kind[2],
                rs.d_kind_moved[2],
                rs.d_kind[3],
                rs.d_kind_moved[3],
                rs.d_kind[4],
                rs.d_kind_moved[4],
                rs.d_kind[5],
                rs.d_kind_moved[5],
                sl.piece_end,
                sl.piece_back,
                sl.piece_same,
                sl.not_path,
                sl.no_segment,
                sl.degenerate,
                sl.tangential,
                sl.no_try,
                sl.pre_inverted,
                sl.inverted,
                sl.quality,
                sl.tube,
                sl.box,
                sl.off_level_set,
                sl.not_allowed,
                rs.d_side,
                rs.d_band,
                rs.d_band_v,
                rs.d_band_v_pre,
                rs.d_band_pre,
                rs.d_band_v_on,
                rs.d_C,
                sl.tube_left,
                rs.d_off_before,
                rs.d_off_after,
                rs.t_smooth);
            return;
        }
        logger().info(
            "\t[grow] round {} (WMTK_GROW_REMESH, R3d): one smoothing pass, vertices moved {}, of "
            "them on the front {}, on a tracked curve {}, tracked points {} (must be 0); frozen: "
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
    // R3: R3a (unless WMTK_GROW_SPLIT_FIRST ran it first in the round), R3b, R3c, R3d, each
    // operation keeping (C) (r3_begin(), r3_end(): the band maps from the labels after); then
    // every triangle's orientation (a collapse, a swap or a move changes triangles without a new
    // vertex, which the per-batch check reads), and the (C) count.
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
    const auto remesh_r3 = [&](RemeshStats& rs) {
        r3_begin();
        const double t0 = elapsed();
        const size_t lg0 = n_long();
        const double ar0 = area_O();
        if (!split_first) rs.splits = r3a_split(rs);
        const size_t lg_a = n_long();
        const double ar_a = area_O();
        // fd_phase: which operations WMTK_GROW_FDIST's test in m_t_ops_grow_check reads.
        fd_phase = 1;
        r3b_collapse(rs);
        fd_phase = 0;
        const size_t lg_b = n_long();
        const double ar_b = area_O();
        if (spacing || quality_exit) r3q_quality();
        const size_t lg_q = n_long();
        const double ar_q = area_O();
        fd_phase = 2;
        r3c_swap(rs);
        fd_phase = 0;
        const size_t lg_c = n_long();
        const double ar_c = area_O();
        rs.t_passes += elapsed() - t0;
        fd_phase = 3;
        r3d_smooth(rs);
        fd_phase = 0;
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
            "scalars s {:.4g} to {:.4g}; split at >= {:.4g} l s, collapse below {:.4g} l s{}",
            m_params.l,
            m_params.l / fdelta,
            m_params.l / l_term,
            smin,
            smax,
            std::sqrt(m_params.splitting_l2) / m_params.l,
            std::sqrt(m_params.collapsing_l2) / m_params.l,
            split_first ? "; R3a first in the round (WMTK_GROW_SPLIT_FIRST)" : "");
    }
    // G(F) for WMTK_GROW_SMOOTH=chart (tracked_hold()): each tracked curve's edges as round 1
    // starts, the corners at their positions then.
    if (smooth_chart) {
        std::vector<std::map<size_t, int>> corner;
        size_t n_segs = 0;
        for (const auto& [a, b] : all_edges()) {
            const size_t id = size_t(feature_e(a, b));
            if (feature_dim[id] != 1) continue;
            if (curve_input.size() <= id) curve_input.resize(id + 1);
            if (corner.size() <= id) corner.resize(id + 1);
            Eigen::Vector2i seg;
            for (int k = 0; k < 2; ++k) {
                const size_t x = k == 0 ? a : b;
                const auto [it, fresh] = corner[id].emplace(x, int(curve_input[id].V.size()));
                if (fresh) curve_input[id].V.push_back(P(x));
                seg[k] = it->second;
            }
            curve_input[id].E.push_back(seg);
            ++n_segs;
        }
        logger().info(
            "\t[grow] WMTK_GROW_SMOOTH=chart: R3d moves every vertex inside its slide domain "
            "(smooth_vertex_in_slide_domain()); the tracked curves' input geometry: {} segments",
            n_segs);
    }
    int sep_r = 0; // log only: the round whose counts are not yet printed
    // WMTK_GROW_ENFORCE_LAST: Cl St(s) by its triangles (sorted vertex ids) and the labels of its
    // triangles, edges and vertices; the vertices where enforcement changed nothing, with it.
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
        if (split_first) {
            const double t0 = elapsed();
            r3_local = remesh_local && round >= 2;
            r3_begin();
            const double t1 = elapsed();
            rs.splits = r3a_split(rs);
            rs.t_passes += elapsed() - t1;
            r3_end(rs);
            rs.t_split_first = elapsed() - t0;
        }
        MeshSnap snap0;
        double t_local = 0; // the snapshot and the region, WMTK_GROW_REMESH_LOCAL
        if (remesh_local) {
            const double t0 = elapsed();
            snap0 = r3_snap();
            t_local += elapsed() - t0;
        }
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
        if (!claim_first && !remesh)
            for (const FrontV& x : F) remaining.push_back(x.v);
        std::vector<size_t> claimed_vs;
        // Claim-first counts: takes from queue1; of them after the round's first take from
        // queue2; vertices pushed to queue2; of them, vertices that later took without restoring
        // (from queue1, or at their turn in queue2); restoring takes; vertices breaking (C) again
        // after their own restoring take (they wait for the next round).
        size_t q1_takes = 0, q1_after_q2 = 0, q2_takes = 0, cf_again = 0;
        std::set<size_t> q2_pushed, q2_no_restore;
        if (claim_first || remesh) {
            using Key = std::tuple<double, int, double, size_t>;
            const auto key = [&](const size_t v) {
                const int k = band_v(v);
                const double f = dist_k(k, P(v));
                return Key{f / deltas[size_t(k)], k, f, v};
            };
            std::set<Key> queue1, queue2; // each vertex at most once while queued
            std::set<size_t> restored;
            for (const FrontV& x : F) queue1.insert(key(x.v));
            // After a take at s that changed the mesh (a claim or a split), every vertex of O in
            // Cl St(s) but s is queued in queue1 and leaves queue2: the claimed vertices and those
            // the pass made included. s itself: its take claimed every simplex of D(s) with its
            // vertices at f_k <= delta_k, so a second take finds nothing. Only after a change:
            // otherwise two neighbours that claim nothing would queue each other forever.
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
            // A take without restoring at s; false (nothing happens) if a simplex of St(s) breaks
            // (C) with diameter >= l_k.
            const auto take_no_split = [&](const size_t s) {
                claimed_vs.clear();
                const size_t splits0 = st.splits();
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
                            "\t[grow] round {} (WMTK_GROW_CLAIM_FIRST): queue1 popped {} times, "
                            "more "
                            "than 100 x the {} vertices: stopping the run (queue1 cycles)",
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
            // Only when queue1 is empty, the first vertex of queue2, re-checked: without restoring
            // if (C) now holds, else restoring (C) and the take (none if (C) still breaks after
            // the pass); then queue1 is drained before the next one (Uday 12-13: every take that
            // can be done goes before any restoring; measured: round 1, takes 137 and 138 left
            // vertices that could take without restoring while the restoring takes went on).
            drain();
            // WMTK_GROW_REMESH: the exit check, then R2 (each vertex of queue2 once, as below,
            // without draining queue1 between them; its pushes dropped) and R3.
            // WMTK_GROW_SPACING (Uday 12-14): quiet also needs the last quality step (R3 of the
            // round before) to have split nothing, so the loop goes on while it can split a
            // triangle above stop_energy. The loop provably reaches a quiet check: a check is not
            // quiet only after a claim, a cut, a quality split, or with queue2 not empty, and
            // each happens finitely often. Cuts are take insertions and quality splits remesh
            // insertions, both finitely many under the switch; so are the R3a splits and the
            // collapses, hence the vertex sets, hence the claims; and a vertex v that R1 pushes
            // to queue2 at a check with no claim and no cut still breaks (C) at R2 (R1's takes
            // only cut and claim), so its restoring pass inserts a take vertex (a derived pass
            // always splits a centroid; a gap cut cuts, or its fallback splits the centroids of
            // the triangles still breaking). R3a splits and R3b collapses do not keep the loop
            // going. MEASURED (runs_12-13/spacing64, counting every insertion, collapse and claim
            // since the previous check instead): 11 of the 64 gap-cut cases that converged hit
            // the round cap, held by R3a splits and R3b collapses alone, about equal each round
            // (square_small rounds 6 to 10: 12/12, 8/8, 8/8, 4/4, 4/4), after the claims ended.
            if (remesh) {
                const bool grew = st.n_claimed > 0 || st.cuts > 0;
                size_t el_skipped = 0;
                // The first vertex of queue2 that can be picked: on the front, and not one where
                // enforcement changed nothing while its closed star is still the same.
                const auto el_next = [&]() {
                    el_skipped = 0;
                    for (const Key& q : queue2) {
                        const size_t s = std::get<3>(q);
                        if (!on_front(s)) continue;
                        const auto it = el_skip.find(s);
                        if (it != el_skip.end() && it->second == star_sig(s)) {
                            ++el_skipped;
                            continue;
                        }
                        return s;
                    }
                    return size_t(-1);
                };
                const size_t el_pick = enforce_last && !grew ? el_next() : size_t(-1);
                r1_quiet =
                    !grew &&
                    (no_enforce || (enforce_last ? el_pick == size_t(-1) : queue2.empty())) &&
                    (!spacing || sp_q_last == 0);
                // WMTK_GROW_SPACING, EXPERIMENTAL 12-15 (Uday: "why not just remove the mark
                // later?"): at the first quiet check every take mark is dropped and the round goes
                // on with R2 and R3, so R3b may collapse the vertices the takes and their cuts
                // inserted; the loop then ends at its next quiet check. Once only: from here the
                // loop is the same loop on the mesh as it is, so the argument above holds again.
                // MEASURED (runs_12-15/leb64, dd_c): with every mark kept to the end, the last R3b
                // refused 23011 collapses that would remove a take vertex and left 12058 edges
                // shorter than its collapse length, deep inside O.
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
                if (quality_exit && r1_quiet && !stopped) {
                    size_t n_bad = 0;
                    double worst = 0;
                    for (const size_t fid : all_fids()) {
                        const double q = amips_q(oriented_tri_vids(fid));
                        worst = std::max(worst, q);
                        n_bad += q > m_params.stop_energy;
                    }
                    if (n_bad > 0) {
                        r1_quiet = false;
                        logger().info(
                            "\t[grow] round {} (WMTK_GROW_QUALITY_EXIT): quiet otherwise, but {} "
                            "triangles above stop_energy {} (worst {:.4g}): R2 and R3 run",
                            round,
                            n_bad,
                            m_params.stop_energy,
                            worst);
                    }
                }
                if (!r1_quiet && !stopped && enforce_last) {
                    std::string what = grew ? "R1 claimed or cut: no enforcement" : "";
                    if (!grew && el_pick == size_t(-1)) what = "no vertex of queue2 can be picked";
                    const size_t q2_size = queue2.size(), skipped0 = el_skipped;
                    size_t n_enf = 0, n_nothing = 0, n_held = 0;
                    const size_t claimed0 = st.n_claimed, splits00 = st.splits();
                    for (size_t s = el_pick; s != size_t(-1) && !stopped;
                         s = enforce_last_all ? el_next() : size_t(-1)) {
                        queue2.erase(key(s));
                        const double q = std::get<0>(key(s));
                        ++n_enf;
                        if (take_no_split(s)) {
                            ++n_held;
                            if (!enforce_last_all)
                                what = fmt::format(
                                    "vertex {} (f/delta {:.4f}): (C) holds now, took",
                                    s,
                                    q);
                        } else {
                            claimed_vs.clear();
                            const size_t splits0 = st.splits();
                            take(s, st, TAKE_RESTORED, claimed_vs);
                            restored.insert(s);
                            ++q2_takes;
                            const bool changed = !claimed_vs.empty() || st.splits() != splits0;
                            if (changed)
                                el_skip.erase(s);
                            else
                                el_skip[s] = star_sig(s);
                            n_nothing += !changed;
                            if (!enforce_last_all)
                                what = fmt::format(
                                    "vertex {} (f/delta {:.4f}): enforcement splits {}, claimed "
                                    "vertices {}{}",
                                    s,
                                    q,
                                    st.splits() - splits0,
                                    claimed_vs.size(),
                                    changed ? ""
                                            : "; changed nothing, skipped until its star changes");
                            after_take(s, splits0);
                        }
                        const size_t n0 = st.n_claimed;
                        drain();
                        if (!enforce_last_all)
                            what += fmt::format(
                                "; then queue1 drained, claimed simplices {}",
                                st.n_claimed - n0);
                    }
                    if (enforce_last_all && n_enf > 0)
                        what = fmt::format(
                            "every vertex of queue2: enforced {} (of them (C) held on re-check {}, "
                            "changed nothing {}), splits {}, claimed simplices with the drains {}; "
                            "skipped at the end {}",
                            n_enf,
                            n_held,
                            n_nothing,
                            st.splits() - splits00,
                            st.n_claimed - claimed0,
                            el_skipped);
                    logger().info(
                        "\t[grow] round {} (WMTK_GROW_ENFORCE_LAST{}): queue2 {}, skipped (star "
                        "unchanged since an enforcement that changed nothing) {}; {}",
                        round,
                        enforce_last_all ? "=all" : "",
                        q2_size,
                        skipped0,
                        what);
                    queue1.clear();
                    queue2.clear();
                }
                if (!r1_quiet && !stopped && no_enforce && !enforce_last) {
                    queue1.clear();
                    queue2.clear();
                }
                if (!r1_quiet && !stopped && r2_drain && !no_enforce && !enforce_last) {
                    while (!queue2.empty() && !stopped) {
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
                    queue1.clear();
                    queue2.clear();
                }
                if (!r1_quiet && !stopped && !r2_drain && !no_enforce && !enforce_last) {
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
                    if (remesh_local) {
                        const double t0 = elapsed();
                        const size_t n_changed = set_region(snap0);
                        r3_local = round >= 2;
                        t_local += elapsed() - t0;
                        size_t n_region = 0, n_all = 0;
                        for (const Tuple& t : get_vertices()) {
                            ++n_all;
                            n_region += in_region(t.vid(*this));
                        }
                        logger().info(
                            "\t[grow] round {} (WMTK_GROW_REMESH_LOCAL): {}; vertices the takes, "
                            "metric cuts and restores made or changed the star of {}, their "
                            "closed star {} of {}; snapshot and region {:.3f} s",
                            round,
                            r3_local ? "R3 on the edges with an end in the region"
                                     : "round 1, R3 on the whole mesh",
                            n_changed,
                            n_region,
                            n_all,
                            t_local);
                    }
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
        if (claim_first || remesh) {
            logger().info(
                "\t[grow] round {} ({}): takes from queue1 {}, of them after a "
                "take from queue2 {}; vertices pushed to queue2 {}, of them later took without "
                "restoring {}; restoring takes {}, restoring passes {}, takes not run because a "
                "simplex still broke (C) with diameter >= l_k after the pass {}; vertices breaking "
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
            logger().info(
                "\t[grow] round {} (WMTK_GROW_REMESH, R3): {}R3a length splits {}{}, split "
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
                "wall left out, {}, not tested by the envelope {}{}; {}; R3 {:.3f} s, R3a first in "
                "the round {:.3f} s, R3a, R3b and R3c alone {:.3f} s",
                round,
                r1_quiet ? "R1 claimed and cut nothing, queue2 empty: converged, R2 and R3 not "
                           "run; "
                         : "",
                rs.splits,
                split_first ? " (first in the round, WMTK_GROW_SPLIT_FIRST)" : "",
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
                rs.t_split_first,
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
        if (fdist) {
            // N: over the whole mesh, by the tag permissions (fd_tag_breaks()); the round's
            // counts read before it.
            const FdistStats f0 = fd;
            size_t n_breaking = 0;
            for (const size_t fid : all_fids()) n_breaking += fd_tag_breaks(fid) ? 1 : 0;
            logger().info(
                "\t[grow] round {} (WMTK_GROW_FDIST): F-distance passes {}; triangles they cut "
                "{} (breaking (C) in St(s) {}, added by the closure {}); centroid stars {}, edge "
                "cuts {}, spoke cuts {}; left after a pass, not small with a forbidden face: "
                "pieces and St(s) {}, of them with a face forbidden by the self clause alone {} "
                "(the rest must be 0), other triangles at the cut triangles' vertices {} (log "
                "only); smallness certificates {}, of them not small for a region at the "
                "resolution limit (l_k / 64) {}; R3 operations refused for a triangle not small "
                "with a forbidden face: collapses {}, swaps {}, moves {}; N (triangles allowed, "
                "with a forbidden face, not small; tag permissions) at the end of the round {}",
                round,
                st.passes,
                f0.b_st + f0.b_closure,
                f0.b_st,
                f0.b_closure,
                f0.stars,
                f0.edge_cuts,
                f0.spoke_cuts,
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
                    "\t[grow] round {} (WMTK_GROW_FDIST_LEB): bisections {}, of them of forbidden "
                    "edges {}",
                    round,
                    f0.leb,
                    f0.leb_forb);
            }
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
        // open; max_rounds is the safety net. WMTK_GROW_REMESH: its exit check, after R1.
        // WMTK_GROW_SPACING (Uday 12-14): that exit check also needs the last quality step to
        // have split nothing; the loop provably reaches a quiet check (see it, and
        // TERMINATION_QUALITY_PROPOSAL_12-14.md section 3). max_rounds stays.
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
            "edges with a forbidden end bisected (WMTK_GROW_GAP_OPP) {}",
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
