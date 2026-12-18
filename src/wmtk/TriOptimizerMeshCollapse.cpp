#include "TriOptimizerMesh.h"

#include <cstdlib>
#include "wmtk/TriMesh.h"

#include <igl/Timer.h>
#include <algorithm>
#include <atomic>
#include <unordered_set>
#include <wmtk/utils/ExecutorUtils.hpp>
#include <wmtk/utils/LocalizedRetry.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ParallelCollect.hpp>
#include <wmtk/utils/RunPass.hpp>

namespace wmtk {

void TriOptimizerMesh::collapse_all_edges(bool is_limit_length)
{
    collapse_all_edges_impl(is_limit_length, wmtk::default_ring(wmtk::PassLock::EdgeRing));
}

size_t
TriOptimizerMesh::collapse_all_edges_impl(bool is_limit_length, int lock_ring, size_t max_passes)
{
    m_collapse_limit_length = is_limit_length;
    m_feature_rejects = 0;
    m_off_curve_rejects = 0;
    collapse_pass_begin();
    igl::Timer timer;
    timer.start();

    // Build the collapse op list in parallel (both edge directions). Filtering of
    // too-long edges still happens in is_weight_up_to_date.
    auto all_ops = wmtk::parallel_collect_edge_ops(
        *this,
        NUM_THREADS,
        [](TriOptimizerMesh& m, const Tuple& e, auto& out) {
            out.emplace_back("edge_collapse", e);
            out.emplace_back("edge_collapse", e.switch_vertex(m));
        });
    logger().info("#E = {}", all_ops.size() / 2);
    logger().info("edge collapse prepare time: {:.4}s", timer.getElapsedTimeInSec());

    size_t accepted = 0;
    wmtk::run_pass(
        *this,
        wmtk::PassLock::EdgeRing,
        lock_ring,
        "edge collapse",
        [&](auto& executor, auto& mesh) {
            // The one pass that is not screened (ExecutePass::screen_before_commit). In 2D a
            // collapse's time goes into the attempts that pass their pre-checks -- the queue
            // already turns the refusals away cheaply, with no 3D-sized ring to lock -- so
            // screening only added the dry runs, and the attempts that a stale snapshot
            // multiplies: triwild 191265 collapsed in 8.8-9.7s screened, 5.8-6.2s not (main
            // 6.2-6.4s), 190586 in 11.8-13.6s against 9.8-11.1s.
            executor.screen_before_commit = false;
            executor.renew_neighbor_tuples =
                [](const wmtk::TriOptimizerMesh& m, Op op, const auto& newts) {
                    std::vector<std::pair<std::string, TriMesh::Tuple>> op_tups;
                    op_tups.reserve(2 * newts.size());
                    for (const Tuple& t : newts) {
                        op_tups.emplace_back(op, t);
                        op_tups.emplace_back(op, t.switch_vertex(m));
                    }
                    return op_tups;
                };
            executor.priority = [](const wmtk::TriOptimizerMesh& m, Op op, const Tuple& t) {
                return -m.get_length2(t);
            };
            executor.is_weight_up_to_date = [&](const wmtk::TriOptimizerMesh& m,
                                                const std::tuple<double, Op, Tuple>& ele) {
                const auto& VA = m_vertex_attribute;
                auto& [weight, op, tup] = ele;
                const double length = m.get_length2(tup);
                if (length != -weight) {
                    return false;
                }
                // Length gate, applied to the CANDIDATE LIST -- TriWild's placement. An edge
                // at or above the collapse target is not offered to this pass at all.
                if (m_collapse_limit_length) {
                    const size_t v1_id = tup.vid(m);
                    const size_t v2_id = tup.switch_vertex(m).vid(m);
                    const double sizing_ratio =
                        (VA[v1_id].m_sizing_scalar + VA[v2_id].m_sizing_scalar) / 2;
                    if (length > m_params.collapsing_l2 * sizing_ratio * sizing_ratio) {
                        return false;
                    }
                }
                return true;
            };

            // Retry a failed collapse only where the mesh actually changed this round
            // (dirty-epoch localized retry). This replaces the loop that rebuilt the whole op
            // list from get_edges() after every pass and re-ran the expensive geometric
            // pre-checks on every failure, even where nothing could have changed.
            const size_t total_success =
                wmtk::run_localized_to_convergence(mesh, executor, std::move(all_ops), max_passes);
            logger().info("collapse success: {}", total_success);
            if (const size_t n = m_off_curve_rejects.load(); n > 0) {
                logger().info(
                    "preserve_topology: {} collapses refused to keep a curve vertex on its curve",
                    n);
            }
            if (const size_t n = m_feature_rejects.load(); n > 0) {
                logger().info(
                    "[feature] {} collapses refused to keep a feature point (polyline endpoint, "
                    "junction, or input free point) within its radius of its input position",
                    n);
            }
            collapse_pass_end(total_success);
            accepted = total_success;
        });
    return accepted;
}

void TriOptimizerMesh::collapse_cache_begin(const Tuple& loc)
{
    const auto& VA = m_vertex_attribute;
    auto& cache = collapse_cache.local();

    cache.changed_edges.clear();
    cache.changed_fids.clear();
    cache.changed_energies.clear();
    cache.surface_edges.clear();
    cache.renamed_orientations.clear();

    cache.v1_id = loc.vid(*this);
    cache.v2_id = switch_vertex(loc).vid(*this);

    cache.edge_length = (VA[cache.v1_id].m_posf - VA[cache.v2_id].m_posf).norm();
}

bool TriOptimizerMesh::collapse_cache_faces(const Tuple& loc, const bool rules)
{
    auto& cache = collapse_cache.local();
    const size_t v1_id = cache.v1_id, v2_id = cache.v2_id;

    const auto& n1_locs = get_one_ring_fids_for_vertex(loc);

    cache.changed_fids.reserve(n1_locs.size());
    cache.max_energy = 0;
    for (const size_t& tid : n1_locs) {
        const double q = m_face_attribute.at(tid).m_quality;
        cache.max_energy = std::max(cache.max_energy, q);
        const auto vs = oriented_tri_vids(tid);
        if (vs[0] != v2_id && vs[1] != v2_id && vs[2] != v2_id) {
            cache.changed_fids.emplace_back(tid);
        }
    }

    // pre-compute after-collapse energies
    cache.changed_energies.reserve(cache.changed_fids.size());
    for (const size_t tid : cache.changed_fids) {
        std::array<size_t, 3> vs = oriented_tri_vids(tid);
        for (size_t i = 0; i < 3; ++i) {
            if (vs[i] == v1_id) {
                vs[i] = v2_id;
                break;
            }
        }

        if (rules && is_inverted(vs)) {
            return false;
        }
        double q = get_quality(vs);
        // The coarsening pass deliberately skips the quality gate and decides on the region
        // AFTER re-smoothing instead -- that is the whole point of it. The inversion check
        // above still applies: an inverted face is not something smoothing can repair, since
        // smooth_vertex_2d refuses to start from one.
        if (rules && !m_coarsen_mode &&
            !collapse_quality_allowed(v1_id, tid, q, cache.max_energy)) {
            return false;
        }
        cache.changed_energies.emplace_back(q);
    }
    assert(cache.changed_energies.size() == cache.changed_fids.size());

    return true;
}

void TriOptimizerMesh::collapse_cache_edges(const Tuple& loc)
{
    const auto& VA = m_vertex_attribute;
    auto& cache = collapse_cache.local();
    const size_t v1_id = cache.v1_id, v2_id = cache.v2_id;
    const auto& n1_locs = get_one_ring_fids_for_vertex(loc);

    const auto& n12_locs = get_incident_fids_for_edge(loc);
    for (const size_t& tid : n12_locs) {
        auto vs = oriented_tri_vids(tid);
        std::array<size_t, 2> e_vids = {{v1_id, 0}};
        int cnt = 1;
        // get the vertex that is not v1/v2, i.e., the edge-link vertices.
        for (int j = 0; j < 3; j++) {
            if (vs[j] != v1_id && vs[j] != v2_id) {
                e_vids[cnt] = vs[j];
                cnt++;
            }
        }
        auto [_1, global_eid1] = tuple_from_edge(e_vids);
        auto [_2, global_eid2] = tuple_from_edge({{v2_id, e_vids[1]}});
        auto e_attr = m_edge_attribute.at(global_eid1);
        e_attr.merge(m_edge_attribute.at(global_eid2));
        // (v1,x) and (v2,x) become one edge (v2,x); their directions add up along it.
        const std::array<size_t, 2> merged{{v2_id, e_vids[1]}};
        e_attr.set_orientation_from(m_edge_attribute.at(global_eid1), e_vids, merged);
        e_attr.add_orientation_from(m_edge_attribute.at(global_eid2), merged, merged);
        cache.changed_edges.push_back(std::make_pair(e_attr, e_vids));
    }

    if (VA[v1_id].m_is_on_surface) {
        // this code must check if a face is tagged as surface face
        // only checking the vertices is not enough
        std::vector<std::pair<std::array<size_t, 2>, EdgeAttributes>> fs;
        for (const size_t& tid : n1_locs) {
            const auto vs = oriented_tri_vids(tid);

            int j_v1 = -1;
            auto skip = [&]() {
                for (int j = 0; j < 3; j++) {
                    const size_t vid = vs[j];
                    if (vid == v2_id) {
                        // ignore tets incident to the edge (v1,v2)
                        return true; // v1-v2 definitely not on surface.
                    }
                    if (vid == v1_id) j_v1 = j;
                }
                return false;
            };
            if (skip()) continue;

            for (int k = 0; k < 2; k++) {
                auto va = vs[(j_v1 + 1 + k) % 3];
                if (VA[va].m_is_on_surface) {
                    std::array<size_t, 2> f = {{v1_id, va}};
                    const auto [f_tuple, fid] = tuple_from_edge(f);
                    if (!m_edge_attribute.at(fid).m_is_surface_fs) {
                        // check if this face is actually on the surface
                        continue;
                    }
                    if (m_edge_attribute.at(fid).oriented()) {
                        const std::array<size_t, 2> renamed{{v2_id, va}};
                        EdgeAttributes o;
                        o.set_orientation_from(m_edge_attribute.at(fid), f, renamed);
                        cache.renamed_orientations.emplace_back(renamed, o);
                    }
                    std::sort(f.begin(), f.end());
                    fs.emplace_back(f, m_edge_attribute.at(fid));
                }
            }
        }
        wmtk::vector_unique(
            fs,
            [](const auto& a, const auto& b) { return a.first < b.first; },
            [](const auto& a, const auto& b) { return a.first == b.first; });

        cache.surface_edges.reserve(fs.size());
        for (auto& [f, attr] : fs) {
            // An edge (v1,x) of the collapsing edge's link becomes one with (v2,x), and carries
            // the merged attributes changed_edges holds for it (the union of the two input
            // sets): it must then stay within the envelopes of both edges' inputs.
            for (const auto& [merged, old_vids] : cache.changed_edges) {
                if (std::is_permutation(old_vids.begin(), old_vids.end(), f.begin())) {
                    attr = merged;
                    break;
                }
            }
            std::replace(f.begin(), f.end(), v1_id, v2_id);
            cache.surface_edges.emplace_back(f, attr);
        }
    }
}

bool TriOptimizerMesh::collapse_edge_before(const Tuple& loc) // input is an edge
{
    const auto& VA = m_vertex_attribute;
    auto& cache = collapse_cache.local();
    collapse_cache_begin(loc);
    const size_t v1_id = cache.v1_id, v2_id = cache.v2_id;

    // The coarsening pass stops at the target edge length unless told otherwise. Collapsing
    // an edge that is already at target only makes its neighbours longer, so this is where
    // "as few elements as hold the max energy" has to be traded against "elements the size
    // the user asked for". Deliberately NOT scaled by the sizing field: see
    // OptimizerParameters::coarsen_unbounded. Cheap, so it goes before any ring work. With a
    // sizing mesh the target is the length it asks for at the edge's ends.
    if (m_coarsen_mode && !m_params.coarsen_unbounded) {
        if (m_sizing_mesh) {
            const double t =
                0.8 * 0.5 * (coarsen_target_length(v1_id) + coarsen_target_length(v2_id));
            if (cache.edge_length > t) {
                return false;
            }
        } else if (cache.edge_length * cache.edge_length > m_params.collapsing_l2) {
            return false;
        }
    }

    // Feature-point anchors (see TriOptimizerMesh). Immediately before the application's
    // hook, which is where triwild asked it.
    if (collapse_breaks_feature_point(v1_id, v2_id)) {
        m_feature_rejects.fetch_add(1, std::memory_order_relaxed);
        return false;
    }

    ///check if on bbox/surface/boundary
    if (!collapse_before_vertex(v1_id, v2_id)) {
        return false;
    }

    if (m_params.limit_collapse_length && collapse_leaves_long_edge(v1_id, v2_id)) {
        return false;
    }

    // bbox
    if (!VA[v1_id].on_bbox_faces.empty()) {
        if (VA[v2_id].on_bbox_faces.size() < VA[v1_id].on_bbox_faces.size()) {
            return false;
        }
        for (int on_bbox : VA[v1_id].on_bbox_faces)
            if (std::find(
                    VA[v2_id].on_bbox_faces.begin(),
                    VA[v2_id].on_bbox_faces.end(),
                    on_bbox) == VA[v2_id].on_bbox_faces.end()) {
                return false;
            }
    }

    // surface
    if (cache.edge_length > 0 && VA[v1_id].m_is_on_surface) {
        if (VA[v1_id].m_is_rounded && !VA[v2_id].m_is_on_surface) {
            return false; // do not collapse away from surface
        }

        // No order rule for the order-2 vertices (a curve's end, where three or more curves
        // meet): one may collapse into a vertex of a curve, as an order-2 vertex may into a sheet
        // in 3D. The anchor ball holds the ends (and simwild's junctions), and every segment the
        // collapse makes is checked against its envelope below. Until 2026-10 a rounded order-2
        // vertex could collapse only onto order >= 2.
    }

    // The faces the collapse changes, their qualities after it, and two of its rules: no face
    // inverted, the quality gate (collapse_cache_faces()).
    if (!collapse_cache_faces(loc, /*rules=*/true)) {
        return false;
    }

    // If both vertices are on the surface, the collapsing edge itself must be inside the
    // envelope. The check of every segment the collapse makes (collapse_edge_after()) does not
    // cover it: the envelope is one-sided, and the union of a whole input's curves, so a curve
    // vertex moved across a region onto another curve of its input leaves every new segment on
    // a curve, inside, while the region between folds away. Removed for one commit (2026-11) on
    // the argument that the edge disappears; orientation-2d-square-resting-on-a-strip then lost
    // the square (tracked area 1.0 for 4) and orientation-2d-square-and-clockwise-square 4.8%
    // of its area. After the energies, as 3D tests its tubes after quality: the exact segment
    // test is the expensive one, and a collapse the quality gate refuses never pays for it.
    //
    // The edge is not tracked, so it covers no input: its own (empty) attributes go to the
    // hook, which answers an untracked segment with the union.
    if (cache.edge_length > 0 && VA[v1_id].m_is_on_surface && VA[v2_id].m_is_on_surface) {
        const size_t eid = loc.eid(*this);
        if (!m_edge_attribute.at(eid).m_is_surface_fs &&
            surface_segment_is_outside(v1_id, v2_id, m_edge_attribute.at(eid))) {
            return false;
        }
    }


    collapse_cache_edges(loc);

    if (m_params.preserve_topology) {
        // A vertex of a tracked curve moves along a curve only: into a neighbour across a
        // tracked edge, as 3D asks of its curves (see TetOptimizerMesh::collapse_leaves_curve()).
        // Onto another curve, or across a shortcut of its own, the link condition below refuses
        // it already; what this adds is a vertex not yet rounded collapsing into one off every
        // curve (a rounded one never does, see above), which reroutes the curve through v2 and
        // was allowed until 2026-12. Asked of the curve edges, not of m_is_on_surface alone: a
        // vertex keeps that after its curve edges are gone.
        if (VA[v1_id].m_is_on_surface && !m_edge_attribute.at(loc.eid(*this)).m_is_surface_fs) {
            for (const Tuple& e : get_one_ring_edges_for_vertex(loc)) {
                if (m_edge_attribute.at(e.eid(*this)).m_is_surface_fs) {
                    m_off_curve_rejects.fetch_add(1, std::memory_order_relaxed);
                    return false;
                }
            }
        }

        const bool v1_surf = VA[v1_id].m_is_on_surface;
        const bool v2_surf = VA[v2_id].m_is_on_surface;
        const bool v1_bbox = !VA[v1_id].on_bbox_faces.empty();
        const bool v2_bbox = !VA[v2_id].on_bbox_faces.empty();
        // An anchor is a point of the substructure (substructure_order_of_vertex()), a free point
        // too, which no curve marks.
        const auto is_anchor = [&](const size_t v) {
            return m_track_feature_points &&
                   m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT;
        };

        if ((v1_surf || v1_bbox || is_anchor(v1_id)) && (v2_surf || v2_bbox || is_anchor(v2_id))) {
            if (!substructure_link_condition(loc)) {
                return false;
            }
        }
    }

    // Last, so a candidate rejected above never pays for the ball walk.
    if (m_coarsen_mode) {
        const size_t seeds[2] = {v1_id, v2_id};
        auto& scr = coarsen_scratch.local();
        cache.region_max_rel_before = region_max_quality_rel(
            collect_vertex_ball(seeds, 2, m_params.coarsen_smooth_ring, scr));
    }

    return true;
}

bool TriOptimizerMesh::collapse_apply_cache()
{
    auto& VA = m_vertex_attribute;
    auto& cache = collapse_cache.local();
    const size_t v1_id = cache.v1_id, v2_id = cache.v2_id;

    //// update attrs
    // tet attr
    for (int i = 0; i < cache.changed_fids.size(); i++) {
        m_face_attribute[cache.changed_fids[i]].m_quality = cache.changed_energies[i];
    }
    // vertex attr
    VA[v2_id].m_is_on_surface = VA.at(v1_id).m_is_on_surface || VA.at(v2_id).m_is_on_surface;
    // v2 keeps its own sizing scalar, as in 3D (TetOptimizerMesh::collapse_edge_after()).
    // no need to update on_bbox_faces
    // Edges renamed in place keep their slot but not their vertex pair; re-express their
    // direction against the new one, before the merged link edges below overwrite theirs.
    for (const auto& [e, o] : cache.renamed_orientations) {
        if (const auto found = try_tuple_from_edge(e); found.has_value()) {
            m_edge_attribute[std::get<1>(found.value())].set_orientation_from(o, e, e);
        }
    }
    // face attr
    for (auto& info : cache.changed_edges) {
        auto& f_attr = info.first;
        auto& old_vids = info.second;
        //
        const auto found = try_tuple_from_edge({{v2_id, old_vids[1]}});
        if (!found.has_value()) {
            return false; // the collapse removed the edge this attribute was to land on
        }
        m_edge_attribute[std::get<1>(found.value())] = f_attr;
    }

    // The survivor takes over the anchor the collapsed vertex carried, if it carries none.
    if (m_track_feature_points &&
        m_feature_point_attribute[v2_id].m_feature_point_id == NO_FEATURE_POINT) {
        m_feature_point_attribute[v2_id].m_feature_point_id =
            m_feature_point_attribute[v1_id].m_feature_point_id;
    }

    collapse_after_vertex(v1_id, v2_id);
    return true;
}

bool TriOptimizerMesh::collapse_edge_bookkeeping_before(const Tuple& loc)
{
    collapse_cache_begin(loc);
    auto& cache = collapse_cache.local();
    collapse_bookkeeping_before_vertex(cache.v1_id, cache.v2_id);
    collapse_cache_faces(loc, /*rules=*/false);
    collapse_cache_edges(loc);
    return true;
}

bool TriOptimizerMesh::collapse_edge_bookkeeping_after(const Tuple& loc)
{
    if (!TriMesh::collapse_edge_after(loc)) {
        return false;
    }
    return collapse_apply_cache();
}

bool TriOptimizerMesh::collapse_edge_after(const Tuple& loc)
{
    auto& VA = m_vertex_attribute;
    auto& cache = collapse_cache.local();
    size_t v1_id = cache.v1_id;
    size_t v2_id = cache.v2_id;

    if (!TriMesh::collapse_edge_after(loc)) {
        return false;
    }

    // surface
    if (cache.edge_length > 0) {
        for (const auto& [vids, attr] : cache.surface_edges) {
            // surface envelope
            if (surface_segment_is_outside(vids[0], vids[1], attr)) {
                return false;
            }
        }
    }

    if (!collapse_apply_cache()) {
        return false;
    }

    if (!m_coarsen_mode) {
        return true;
    }

    // ---- The coarsening composite ---------------------------------------------------
    //
    // Everything from here on happens inside TriMesh::collapse_edge's protected region, so a
    // `false` return undoes the smoothing below AND the collapse above in one shot:
    // collapse_edge_rollback restores the connectivity and the old face/vertex hashes, and
    // rollback_protected_attributes replays the attribute journal. The journal records each
    // index on FIRST write, so however many times the loop below rewrites a position, the
    // recorded value is still the pre-collapse one.
    auto& scr = coarsen_scratch.local();
    const size_t seed = v2_id; // v1 was merged into v2
    collect_vertex_ball(&seed, 1, m_params.coarsen_smooth_ring, scr);

    // smooth_vertex_reversible touches only scr's saved_* members, so iterating scr.ring
    // while handing it the same scratch is safe.
    for (int pass = 0; pass < m_params.coarsen_local_smoothing_passes; ++pass) {
        for (size_t i = 0; i < scr.ring.size(); ++i) {
            smooth_vertex_reversible(scr.ring[i], scr);
        }
    }

    // Keep it only if the worst element in the region this operation could have disturbed is
    // no worse than before. Nothing outside that region was touched, so this local test is
    // exactly the global one: max energy cannot have risen. Measured relative to each face's
    // own target -- see quality_rel for why a raw comparison would not hold when an
    // application gives different regions different targets.
    return region_max_quality_rel(scr.ring) <= cache.region_max_rel_before;
}

const std::vector<size_t>& TriOptimizerMesh::collect_vertex_ball(
    const size_t* seeds,
    size_t n_seeds,
    int n,
    CoarsenScratch& scr) const
{
    const size_t cap = vert_capacity();
    if (scr.stamp.size() < cap) {
        scr.stamp.resize(cap, 0);
    }
    if (++scr.epoch == 0) { // wrapped: every stale stamp would read as current
        std::fill(scr.stamp.begin(), scr.stamp.end(), 0);
        scr.epoch = 1;
    }
    const uint32_t epoch = scr.epoch;

    // BFS order, nearest first, which is also the order the smoothing wants: relax the merged
    // vertex before the ring around it. Deterministic because m_conn_tris is kept sorted.
    scr.ring.clear();
    scr.frontier.clear();
    // An empty one-ring is how a removed or isolated vertex presents itself; such a vertex has
    // no quality to measure and nothing to smooth, so it never enters the ball. v1 lands here
    // on every call from collapse_edge_after, having just been merged away.
    const auto skip = [this](size_t v) { return get_one_ring_fids_for_vertex(v).empty(); };

    for (size_t i = 0; i < n_seeds; ++i) {
        const size_t v = seeds[i];
        if (scr.stamp[v] == epoch || skip(v)) {
            continue;
        }
        scr.stamp[v] = epoch;
        scr.ring.push_back(v);
        scr.frontier.push_back(v);
    }

    for (int depth = 0; depth < n; ++depth) {
        scr.next.clear();
        for (const size_t v : scr.frontier) {
            get_one_ring_vids_for_vertex_duplicate(v, scr.one_ring);
            for (const size_t w : scr.one_ring) {
                if (scr.stamp[w] == epoch || skip(w)) {
                    continue;
                }
                scr.stamp[w] = epoch;
                scr.ring.push_back(w);
                scr.next.push_back(w);
            }
        }
        if (scr.next.empty()) {
            break;
        }
        scr.frontier.swap(scr.next);
    }
    return scr.ring;
}

double TriOptimizerMesh::region_max_quality_rel(const std::vector<size_t>& vids) const
{
    double worst = 0.;
    for (const size_t vid : vids) {
        for (const size_t fid : get_one_ring_fids_for_vertex(vid)) {
            worst = std::max(worst, quality_rel(fid));
        }
    }
    return worst;
}

bool TriOptimizerMesh::smooth_vertex_reversible(const size_t vid, CoarsenScratch& scr)
{
    const Tuple t = tuple_from_vertex(vid);
    if (!t.is_valid(*this)) {
        return false;
    }

    // smooth_vertex_2d writes the position and the one-ring qualities and only THEN decides
    // whether to keep them -- its contract puts the undo on the caller, because its usual
    // caller (TriMesh::smooth_vertex) has a protected region of its own. Here the protected
    // region belongs to the collapse and is all-or-nothing, so one rejected vertex would
    // poison the whole composite; hence this narrower save/restore.
    scr.saved_vertex = m_vertex_attribute.at(vid);
    scr.saved_qualities.clear();
    for (const size_t fid : get_one_ring_fids_for_vertex(vid)) {
        scr.saved_qualities.emplace_back(fid, m_face_attribute.at(fid).m_quality);
    }

    if (smooth_before(t) && smooth_after(t)) {
        return true;
    }

    m_vertex_attribute[vid] = scr.saved_vertex;
    for (const auto& [fid, quality] : scr.saved_qualities) {
        m_face_attribute[fid].m_quality = quality;
    }
    return false;
}

bool TriOptimizerMesh::coarsen_collapse_edge(const Tuple& e, std::vector<Tuple>& new_tris)
{
    const bool saved = m_coarsen_mode;
    const bool saved_limit = m_collapse_limit_length;
    m_coarsen_mode = true;
    m_collapse_limit_length = false;
    const bool accepted = collapse_edge(e, new_tris);
    m_coarsen_mode = saved;
    m_collapse_limit_length = saved_limit;
    return accepted;
}

size_t TriOptimizerMesh::coarsen_mesh()
{
    if (!m_params.coarsen_pass) {
        return 0;
    }

    logger().info("========coarsening========");
    igl::Timer timer;
    timer.start();

    const size_t faces_before = get_faces().size();
    const double max_before = std::get<0>(optimization_quality_stats());

    size_t total = 0;
    for (int round = 0; round < m_params.coarsen_max_rounds; ++round) {
        m_coarsen_mode = true;
        // The lock claims one ring more than coarsen_smooth_ring. With smoothing on that is
        // what the writes reach (smoothing a vertex at distance r reads its one-ring and
        // writes the quality of its incident faces); with coarsen_local_smoothing_passes at 0
        // it is what the accept test READS, since a face incident to a distance-r vertex has
        // vertices at r+1. Either way the +1 is required.
        m_debug_pass_name = "coarsen-collapse";
        const size_t accepted = collapse_all_edges_impl(
            false,
            m_params.coarsen_smooth_ring + 1,
            size_t(m_params.coarsen_max_inner_passes));
        m_coarsen_mode = false;
        total += accepted;

        // What the collapses left stale, cleared as after every pass of the main loop
        // (local_operations()), before the smoothing below reads it. As in 3D, where
        // TetOptimizerMesh::coarsen_mesh() says why; until 2026-12-02 neither pass did.
        if (accepted > 0) {
            update_attributes();
            apply_sizing_mesh(false);
        }

        m_debug_pass_name = "coarsen-smooth";
        smooth_all_vertices(size_t(m_params.coarsen_global_smoothing_passes));
        if (m_params.coarsen_global_smoothing_passes > 0) {
            round_all_vertices();
        }

        const auto [max_metric, avg_metric] = optimization_quality_stats();
        logger().info(
            "coarsen round {}: accepted {} | #V = {}, #F = {} | max energy = {:.6} avg = {:.6}",
            round,
            accepted,
            get_vertices().size(),
            get_faces().size(),
            max_metric,
            avg_metric);

        if (accepted == 0) {
            break;
        }
    }

    m_coarsen_stats.cells_before = faces_before;
    m_coarsen_stats.cells_after = get_faces().size();
    m_coarsen_stats.accepted = total;
    m_coarsen_stats.max_energy_before = max_before;
    m_coarsen_stats.max_energy_after = std::get<0>(optimization_quality_stats());
    logger().info(
        "coarsening: accepted {} | #F {} -> {} | max energy {:.6} -> {:.6} | time = {:.4}s",
        total,
        m_coarsen_stats.cells_before,
        m_coarsen_stats.cells_after,
        m_coarsen_stats.max_energy_before,
        m_coarsen_stats.max_energy_after,
        timer.getElapsedTimeInSec());
    return total;
}

} // namespace wmtk
