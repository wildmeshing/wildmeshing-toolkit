#include <wmtk/threading/enumerable_thread_specific.hpp>
#include "TetOptimizerMesh.h"
#include "wmtk/TetMesh.h"

#include <igl/Timer.h>
#include <algorithm>
#include <atomic>
#include <mutex>
#include <unordered_set>
#include <wmtk/threading/collector.hpp>
#include <wmtk/utils/ExecutorUtils.hpp>
#include <wmtk/utils/LocalizedRetry.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ParallelCollect.hpp>
#include <wmtk/utils/RunPass.hpp>

namespace wmtk {

void TetOptimizerMesh::collapse_all_edges(bool is_limit_length)
{
    collapse_all_edges_impl(is_limit_length, wmtk::default_ring(wmtk::PassLock::EdgeRing));
}

size_t TetOptimizerMesh::collapse_all_edges_impl(
    bool is_limit_length,
    int lock_ring,
    size_t max_passes,
    bool exact_ball_lock)
{
    m_collapse_limit_length = is_limit_length;
    igl::Timer timer;
    double time;
    timer.start();

    // Build the collapse op list in parallel (both edge directions). Filtering of
    // too-long edges still happens in is_weight_up_to_date.
    auto collect_all_ops = wmtk::parallel_collect_edge_ops(
        *this,
        NUM_THREADS,
        [](TetOptimizerMesh& m, const Tuple& e, auto& out) {
            out.emplace_back("edge_collapse", e);
            out.emplace_back("edge_collapse", e.switch_vertex(m));
        });
    logger().info("#edges = {}", collect_all_ops.size() / 2);
    time = timer.getElapsedTime();
    logger().info("edge collapse prepare time: {:.4}s", time);
    size_t accepted = 0;
    wmtk::run_pass(
        *this,
        wmtk::PassLock::EdgeRing,
        lock_ring,
        "edge collapse operation",
        [&](auto& executor, auto& mesh) {
            if (exact_ball_lock && NUM_THREADS > 0) {
                // The pass's write set exceeds the seed's one-ring, so the partial two-ring
                // locker run_pass installed is not enough; claim the honest ball. Parallel
                // only, mirroring run_pass: serial has nothing to lock against.
                executor.lock_vertices = [lock_ring](auto& m, const Tuple& e, int task_id) {
                    return m.try_set_edge_mutex_n_ring(e, task_id, lock_ring);
                };
            }
            executor.renew_neighbor_tuples = [](const auto& m, auto op, const auto& newts) {
                std::vector<std::pair<std::string, wmtk::TetMesh::Tuple>> op_tups;
                for (const Tuple& t : newts) {
                    op_tups.emplace_back(op, t);
                    op_tups.emplace_back(op, t.switch_vertex(m));
                }
                return op_tups;
            };
            executor.priority = [&](auto& m, auto op, auto& t) { return -m.get_length2(t); };
            executor.is_weight_up_to_date = [&](const auto& m, const auto& ele) {
                auto& [weight, op, tup] = ele;
                auto length = m.get_length2(tup);
                if (length != -weight) return false;
                // Length gate, applied to the CANDIDATE LIST -- TetWild's placement. An edge
                // at or above the collapse target is not offered to this pass at all.
                if (m_collapse_limit_length) {
                    const size_t v1_id = tup.vid(*this);
                    const size_t v2_id = tup.switch_vertex(*this).vid(*this);
                    const double sizing_ratio = (m_vertex_attribute[v1_id].m_sizing_scalar +
                                                 m_vertex_attribute[v2_id].m_sizing_scalar) /
                                                2;
                    if (length > m_params.collapsing_l2 * sizing_ratio * sizing_ratio) {
                        return false;
                    }
                }
                return true;
            };
            // Retry a failed collapse only where the mesh actually changed this round
            // (dirty-epoch localized retry), instead of re-testing every failure every pass.
            accepted = wmtk::run_localized_to_convergence(
                mesh,
                executor,
                std::move(collect_all_ops),
                max_passes);
        });
    return accepted;
}

bool TetOptimizerMesh::collapse_edge_before(const Tuple& loc) // input is an edge
{
    const auto& VA = m_vertex_attribute;
    auto& cache = collapse_cache.local();

    cache.changed_faces.clear();
    cache.changed_tids.clear();
    cache.changed_energies.clear();
    cache.surface_faces.clear();
    cache.renamed_orientations.clear();
    cache.boundary_edges.clear();

    size_t v1_id = loc.vid(*this);
    auto loc1 = switch_vertex(loc);
    size_t v2_id = loc1.vid(*this);

    cache.v1_id = v1_id;
    cache.v2_id = v2_id;

    cache.edge_length =
        (VA[v1_id].m_posf - VA[v2_id].m_posf).norm(); // todo: duplicated computation
    cache.moves = cache.edge_length > 0 ||
                  (m_params.zero_width_envelope && VA[v1_id].pos() != VA[v2_id].pos());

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
                return collapse_reject(CollapseReject::coarsen_length);
            }
        } else if (cache.edge_length * cache.edge_length > m_params.collapsing_l2) {
            return collapse_reject(CollapseReject::coarsen_length);
        }
    }

    ///check if on bbox/surface/boundary
    // bbox
    if (!VA[v1_id].on_bbox_faces.empty()) {
        if (VA[v2_id].on_bbox_faces.size() < VA[v1_id].on_bbox_faces.size()) {
            return collapse_reject(CollapseReject::bbox);
        }
        for (int on_bbox : VA[v1_id].on_bbox_faces)
            if (std::find(
                    VA[v2_id].on_bbox_faces.begin(),
                    VA[v2_id].on_bbox_faces.end(),
                    on_bbox) == VA[v2_id].on_bbox_faces.end()) {
                return collapse_reject(CollapseReject::bbox);
            }
    }

    // surface
    if (cache.moves && VA[v1_id].m_is_on_surface) {
        // Moving a surface vertex onto a non-surface one is only safe if the destination is
        // inside the envelope. With no envelope to ask, that cannot be certified, so refuse --
        // which is also what keeps this from dereferencing a null envelope. Both applications
        // that reach here always have one, so the guard never fires for them.
        //
        // m_envelope is the union of every input's envelope, so this is only a NECESSARY
        // condition where faces are held to their own inputs (surface_envelope_for_face()): a
        // point outside the union is outside every face's envelope. It stays a cheap prefilter;
        // the faces the survivor keeps are checked against their own sets after the collapse.
        if (!VA[v2_id].m_is_on_surface && (!m_envelope || vertices_outside(*m_envelope, v2_id))) {
            return collapse_reject(CollapseReject::surface_leaves_envelope);
        }
    }

    // Feature-point anchors (see TetOptimizerMesh). Immediately before the application's
    // hook, which is where tetwild asked it first.
    if (collapse_breaks_feature_point(v1_id, v2_id)) {
        return collapse_reject(CollapseReject::feature_point);
    }

    // The application counts its own reasons (CollapseReject::app_*).
    if (!collapse_before_vertex(v1_id, v2_id, cache.edge_length)) {
        return false;
    }

    if (m_params.limit_collapse_length && collapse_leaves_long_edge(v1_id, v2_id)) {
        return collapse_reject(CollapseReject::limit_length);
    }


    const auto n1_locs = get_one_ring_tids_for_vertex(loc);

    cache.changed_tids.reserve(n1_locs.size());
    cache.max_energy = 0;
    for (const size_t& tid : n1_locs) {
        const double q = cell_quality(tid);
        cache.max_energy = std::max(cache.max_energy, q);
        const auto vs = oriented_tet_vids(tid);
        if (vs[0] != v2_id && vs[1] != v2_id && vs[2] != v2_id && vs[3] != v2_id) {
            cache.changed_tids.emplace_back(tid);
        }
    }

    // pre-compute after-collapse energies
    cache.changed_energies.reserve(cache.changed_tids.size());
    for (const size_t tid : cache.changed_tids) {
        std::array<size_t, 4> vs = oriented_tet_vids(tid);
        for (size_t i = 0; i < 4; ++i) {
            if (vs[i] == v1_id) {
                vs[i] = v2_id;
                break;
            }
        }

        if (is_inverted(vs)) {
            return collapse_reject(CollapseReject::inverted);
        }
        double q = get_quality(vs);
        // The coarsening pass deliberately skips the quality gate and decides on the region
        // AFTER re-smoothing instead -- that is the whole point of it. The inversion check
        // above still applies: an inverted cell is not something smoothing can repair, since
        // smooth_vertex_3d refuses to start from one.
        if (!m_coarsen_mode && !collapse_quality_allowed(v1_id, q, cache.max_energy)) {
            return collapse_reject(CollapseReject::quality);
        }
        cache.changed_energies.emplace_back(q);
    }
    assert(cache.changed_energies.size() == cache.changed_tids.size());

    // If both vertices are on the surface and the edge is on no tracked face, the collapsing
    // edge itself must be inside the envelope (collapsing_edge_envelope()), as in 2D
    // (TriOptimizerMesh::collapse_edge_before()). The check of every face the collapse keeps
    // does not cover it: the envelope is one-sided and the union of a whole input's faces, so
    // a surface vertex moved through a solid onto another surface of its input keeps every
    // face on a surface while the solid between folds away. Until 2026-11 3D had no such rule;
    // measured on orientation-configurations (a box resting on a plate and the rest), 1956
    // such collapses were tried, refused by the quality gate (976), which the coarsening pass
    // skips, by the inversion test (967) and by the faces' own check (13), none by a rule of
    // their own. After the energies, as in 2D: the exact segment test is the expensive one.
    if (cache.moves && VA[v1_id].m_is_on_surface && VA[v2_id].m_is_on_surface &&
        get_num_surface_faces_for_edge({{v1_id, v2_id}}) == 0) {
        const std::shared_ptr<Envelope> env = collapsing_edge_envelope(v1_id, v2_id);
        if (env && vertices_outside(*env, std::array<size_t, 2>{{v1_id, v2_id}})) {
            return collapse_reject(CollapseReject::edge_leaves_envelope);
        }
    }

    //
    const auto n12_locs = get_incident_tids_for_edge(loc); // todo: duplicated computation
    for (const size_t& tid : n12_locs) {
        auto vs = oriented_tet_vids(tid);
        std::array<size_t, 3> f_vids = {{v1_id, 0, 0}};
        int cnt = 1;
        // get the two vertices that are not v1/v2, i.e., the edge-link vertices.
        for (int j = 0; j < 4; j++) {
            if (vs[j] != v1_id && vs[j] != v2_id) {
                f_vids[cnt] = vs[j];
                cnt++;
            }
        }
        auto [_1, global_fid1] = tuple_from_face(f_vids);
        auto [_2, global_fid2] = tuple_from_face({{v2_id, f_vids[1], f_vids[2]}});
        const FaceAttributes& a1 = m_face_attribute.at(global_fid1);
        const FaceAttributes& a2 = m_face_attribute.at(global_fid2);
        auto f_attr = a1;
        f_attr.merge(a2);
        // (v1,l1,l2) and (v2,l1,l2) become one face (v2,l1,l2): renaming v1 to v2 keeps the
        // first one's orientation along that order, and the two sheets add up. Where they cancel
        // the face keeps the direction of the first added (add_orientation_from()): a tracked
        // one's, not that of a face off the surface, whose tie-break was never set.
        const std::array<size_t, 3> merged{{v2_id, f_vids[1], f_vids[2]}};
        if (a1.m_is_surface_fs || !a2.m_is_surface_fs) {
            f_attr.set_orientation_from(a1, f_vids, merged);
            f_attr.add_orientation_from(a2, merged, merged);
        } else {
            f_attr.set_orientation_from(a2, merged, merged);
            f_attr.add_orientation_from(a1, f_vids, merged);
        }
        cache.changed_faces.push_back(std::make_pair(f_attr, f_vids));
    }

    // Feature-edge tags: cache every edge of every tet incident to v1 -- the tets that get
    // rewired or deleted. This includes the deleted tets' link edges (la,lb), which contain
    // neither endpoint and can live on in tets outside any region enumerable after the
    // collapse; that is why the restore walks the cache, not a region.
    if (m_track_feature_edges) {
        feature_edges_cache(n1_locs, cache.changed_edges);

        // The geometric guard: every tagged edge, as the collapse would leave it (v1 renamed
        // to v2, which does not move), must stay inside the tube of each kind it carries. This
        // is what lets a curve coarsen -- a collapse ALONG the curve keeps the merged edge in
        // the tube and passes -- while a collapse that would drag the curve sideways, or weld
        // two curves farther apart than the tube width, is refused. The exact counterpart of
        // the surface-split's surface_triangle_is_outside check, and of the open-boundary
        // collapse guard. Each kind refuses under its own reason, so the accounting can tell
        // the kinds apart.
        if (m_feature_envelope || m_order2_edge_envelope) {
            // The edges as they will be: renamed, and two the collapse welds into one merged, so
            // the merged edge is held to the tubes of both its input sets.
            for (const auto& [p, tags] : remap_edge_tags(cache.changed_edges, v1_id, v2_id)) {
                if (!tags.is_tagged()) {
                    continue;
                }
                const uint8_t left = tagged_edge_leaves_tube(tags, p);
                if (left == FeatureEdgeAttributes::feature) {
                    return collapse_reject(CollapseReject::feature_leaves_tube);
                }
                if (left == FeatureEdgeAttributes::order2) {
                    return collapse_reject(CollapseReject::order2_leaves_tube);
                }
            }
        }
    }

    if (VA[v1_id].m_is_on_surface) {
        // this code must check if a face is tagged as surface face
        // only checking the vertices is not enough
        std::vector<std::pair<std::array<size_t, 3>, FaceAttributes>> fs;
        for (const size_t& tid : n1_locs) {
            const auto vs = oriented_tet_vids(tid);

            int j_v1 = -1;
            auto skip = [&]() {
                for (int j = 0; j < 4; j++) {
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

            for (int k = 0; k < 3; k++) {
                auto va = vs[(j_v1 + 1 + k) % 4];
                auto vb = vs[(j_v1 + 1 + (k + 1) % 3) % 4];
                if ((VA[va].m_is_on_surface && VA[vb].m_is_on_surface)) {
                    std::array<size_t, 3> f = {{v1_id, va, vb}};
                    const auto [f_tuple, fid] = tuple_from_face(f);
                    if (!m_face_attribute.at(fid).m_is_surface_fs) {
                        // check if this face is actually on the surface
                        continue;
                    }
                    // Or of count 0, where the tie-break is read (orient_tied_faces()).
                    if (m_face_attribute.at(fid).oriented() || m_orients_tied_faces) {
                        const std::array<size_t, 3> renamed{{v2_id, va, vb}};
                        FaceAttributes o;
                        o.set_orientation_from(m_face_attribute.at(fid), f, renamed);
                        cache.renamed_orientations.emplace_back(renamed, o);
                    }
                    std::sort(f.begin(), f.end());
                    fs.emplace_back(f, m_face_attribute.at(fid));
                }
            }
        }
        wmtk::vector_unique(
            fs,
            [](const auto& a, const auto& b) { return a.first < b.first; },
            [](const auto& a, const auto& b) { return a.first == b.first; });

        cache.surface_faces.reserve(fs.size());
        for (auto& [f, attr] : fs) {
            // A face (v1,l1,l2) on the collapsing edge's link becomes one with (v2,l1,l2), and
            // carries the merged attributes changed_faces holds for it (the union of the two
            // input sets): it must then stay within the envelopes of both faces' inputs.
            for (const auto& [merged, old_vids] : cache.changed_faces) {
                if (std::is_permutation(old_vids.begin(), old_vids.end(), f.begin())) {
                    attr = merged;
                    break;
                }
            }
            std::replace(f.begin(), f.end(), v1_id, v2_id);
            cache.surface_faces.emplace_back(f, attr);
        }

        std::vector<std::array<size_t, 2>> bs;
        // iterate through all faces inicdent to v1
        for (const size_t& tid : n1_locs) {
            const auto vs = oriented_tet_vids(tid);

            int j_v1 = -1;
            for (int j = 0; j < 4; j++) {
                const size_t vid = vs[j];
                if (vid == v1_id) {
                    j_v1 = j;
                }
            }

            for (int k = 0; k < 3; k++) {
                auto va = vs[(j_v1 + 1 + k) % 4];
                auto vb = vs[(j_v1 + 1 + (k + 1) % 3) % 4];
                if ((VA[va].m_is_on_surface && VA[vb].m_is_on_surface)) {
                    std::array<size_t, 3> f = {{v1_id, va, vb}};
                    const auto [f_tuple, fid] = tuple_from_face(f);
                    if (!m_face_attribute.at(fid).m_is_surface_fs) {
                        // check if this face is actually on the surface
                        continue;
                    }
                    if (va != v2_id) { // ignore collapsing edge (v1,v2)
                        std::array<size_t, 2> ba = {{v1_id, va}};
                        if (collapse_is_order_2_edge(ba)) {
                            ba[0] = v2_id; // replace v1 with v2 for check in `after` function
                            std::sort(ba.begin(), ba.end());
                            bs.push_back(ba);
                        }
                    }
                    if (vb != v2_id) { // ignore collapsing edge (v1,v2)
                        std::array<size_t, 2> bb = {{v1_id, vb}};
                        if (collapse_is_order_2_edge(bb)) {
                            bb[0] = v2_id; // replace v1 with v2 for check in `after` function
                            std::sort(bb.begin(), bb.end());
                            bs.push_back(bb);
                        }
                    }
                }
            }
        }
        wmtk::vector_unique(bs);
        cache.boundary_edges = bs;
    }

    // A collapse can change the substructure's topology only when both ends are on it: the
    // tracked surface, a tagged curve, which the link condition counts wherever it lies, or an
    // anchor, a point of it (substructure_order_of_vertex()). One end off it only moves the
    // substructure, as in 2D, which asks this of the curve vertices and the anchors. Until 2026-11
    // the condition was asked of surface vertices only, which no vertex of a curve off the surface
    // is: two interior curves in each other's tubes welded into one
    // (feature-curves-keep-their-topology-under-preserve-topology).
    const auto on_substructure = [&](const size_t v) {
        return VA[v].m_is_on_surface || (m_track_feature_edges && vertex_has_tagged_edge(v)) ||
               (m_track_feature_points &&
                m_feature_point_attribute[v].m_feature_point_id != NO_FEATURE_POINT);
    };
    // A vertex of a curve moves along it only (collapse_leaves_curve()). Before the link
    // condition, which walks more.
    if (m_params.preserve_topology && collapse_leaves_curve(v1_id, v2_id, loc.eid(*this))) {
        return collapse_reject(CollapseReject::off_curve);
    }
    if (m_params.preserve_topology && on_substructure(v1_id) && on_substructure(v2_id)) {
        if (!substructure_link_condition(loc)) {
            return collapse_reject(CollapseReject::substructure_link);
        }
    }

    if (m_cover_input) cache_covers(n1_locs, cache.changed_covers);

    // Last, so a candidate rejected above never pays for the ball walk.
    if (m_coarsen_mode) {
        const size_t seeds[2] = {v1_id, v2_id};
        auto& scr = coarsen_scratch.local();
        cache.region_max_rel_before = region_max_quality_rel(
            collect_vertex_ball(seeds, 2, m_params.coarsen_smooth_ring, scr));
    }

    return true;
}

bool TetOptimizerMesh::collapse_edge_after(const Tuple& loc)
{
    auto& VA = m_vertex_attribute;
    auto& cache = collapse_cache.local();
    size_t v1_id = cache.v1_id;
    size_t v2_id = cache.v2_id;

    if (!TetMesh::collapse_edge_after(loc)) {
        // debug code
        // wmtk::logger().info("edge {} not pass connectivity after check", loc.fid(*this));
        // if (debug_flag) std::cout << "connectivity reject" << std::endl;

        return collapse_reject(CollapseReject::after_base);
    }

    if (!collapse_after_connectivity(v1_id, v2_id, cache.boundary_edges)) {
        return collapse_reject(CollapseReject::after_connectivity);
    }
    // auto& VA = m_vertex_attribute;
    // auto& cache = collapse_cache.local();
    // size_t v1_id = cache.v1_id;
    // size_t v2_id = cache.v2_id;
    // size_t v3_id = loc.switch_vertex(*this).vid(*this);
    // if (m_vertex_attribute[v2_id].is_freezed && m_vertex_attribute[v3_id].is_freezed) return
    // false;

    // surface
    // and open boundary
    if (cache.moves) {
        // surface envelope: every new surface face inside its containment envelope
        // (surface_triangle_is_outside, asked in Envelope::any_outside's order)
        if (m_params.zero_width_envelope) {
            // One face at a time, at its vertices' exact positions (surface_triangle_is_outside()):
            // any_outside's queries are doubles.
            for (const auto& [vids, attr] : cache.surface_faces) {
                if (surface_triangle_is_outside(vids[0], vids[1], vids[2], attr)) {
                    return collapse_reject(CollapseReject::after_envelope);
                }
            }
        } else {
            thread_local std::vector<Envelope::TriangleQuery> queries;
            thread_local std::vector<std::shared_ptr<Envelope>> envelopes; // keeps them alive
            queries.clear();
            envelopes.clear();
            const auto& VA = m_vertex_attribute;
            for (const auto& [vids, attr] : cache.surface_faces) {
                std::shared_ptr<Envelope> env = surface_envelope_for_face(vids, attr);
                if (!env) continue;
                queries.emplace_back(
                    env.get(),
                    std::array<Eigen::Vector3d, 3>{
                        {VA[vids[0]].m_posf, VA[vids[1]].m_posf, VA[vids[2]].m_posf}});
                envelopes.push_back(std::move(env));
            }
            const bool outside = Envelope::any_outside(queries);
            envelopes.clear();
            if (outside) return collapse_reject(CollapseReject::after_envelope);
        }
        // The order-2 chord gate: every cached order-2 edge (v1,x), remapped to (v2,x) at
        // caching time, must still BE order-2 substructure -- flags and containment in the
        // order-2 envelope included. Without it a sheet erodes IN-PLANE from its open
        // boundary: boundary-to-boundary collapses cut corners with triangles lying exactly
        // on the sheet's plane, invisible to the one-sided surface envelope (measured:
        // 14% of a flat sheet's area gone, a corner receded 150x the order-2 tube). The
        // check was live from the 2025-10-10 open-boundary fixes until the collapse
        // refactoring (cb9b81a66c) parked it -- the shared base could not call tetwild's
        // is_open_boundary_edge -- while giving its caching half the virtual below. This is
        // that predicate, restored through the same virtual. Since 2026-10 only
        // topological_offset overrides it: tetwild and simwild hold their order-2 edges by the
        // order2 tags (the tube test above), and for them the default caches no edge.
        for (const auto& vids : cache.boundary_edges) {
            if (!collapse_is_order_2_edge(vids)) {
                // The edge was order-2 before the collapse (that is why it was cached) but
                // is not anymore -- the collapse moved it off its curve.
                return collapse_reject(CollapseReject::after_order2_chord);
            }
        }
    }

    // (Whatever counts the surface faces around v2's edges -- drop_stale_order2_tags(),
    // collapse_after_vertex -- runs below, after the attribute write-back, which is what gives
    // the faces that came from v1 their tags. Asked before it, the count reads a half-updated
    // state: tetwild's open-boundary flags, cleared here once, came off genuine sheet corners
    // -- measured on feature_demo4: three corners lost their flags, every boundary guard went
    // blind to them, and the coarsening pass collapsed them away, 0.5 deep.)

    //// update attrs
    // tet attr
    for (int i = 0; i < cache.changed_tids.size(); i++) {
        set_cell_quality(cache.changed_tids[i], cache.changed_energies[i]);
    }
    // vertex attr
    round(loc);
    VA[v2_id].m_is_on_surface = VA.at(v1_id).m_is_on_surface || VA.at(v2_id).m_is_on_surface;
    // v2 keeps its own sizing scalar. The scalars sample a field over space, and v2 stays where
    // it is, so the field there is still v2's value. The min of the two, the rule until
    // 2026-12, wrote v1's value at v2's position: each split/collapse cycle moved a small value
    // one edge outward and nothing raised it again, so the refined region grew to the domain
    // walls.
    VA[v2_id].m_order = std::max(VA.at(v1_id).m_order, VA.at(v2_id).m_order);

    // no need to update on_bbox_faces
    // face attr
    // Faces renamed in place keep their slot but not their vertex set; re-express their
    // orientation against the new one. First, so the merged faces below -- which are among them
    // when the face (v1,l1,l2) also bounds a tet of v1's ring -- overwrite with the sum.
    for (const auto& [f, o] : cache.renamed_orientations) {
        if (const auto found = try_tuple_from_face(f); found.has_value()) {
            m_face_attribute[std::get<1>(found.value())].set_orientation_from(o, f, f);
        }
    }
    for (auto& info : cache.changed_faces) {
        auto& f_attr = info.first;
        auto& old_vids = info.second;
        //
        const auto found = try_tuple_from_face({{v2_id, old_vids[1], old_vids[2]}});
        if (!found.has_value()) {
            // the collapse removed the face this attribute was to land on
            return collapse_reject(CollapseReject::after_face_attribute);
        }
        m_face_attribute[std::get<1>(found.value())] = f_attr;
    }

    // Feature-edge tags: cache-driven restore with v1 renamed to v2 (see the cache comment
    // in collapse_edge_before). False means a tagged edge no longer exists -- abort, the
    // rollback undoes everything.
    if (m_track_feature_edges) {
        if (!feature_edges_restore_remap(cache.changed_edges, v1_id, v2_id)) {
            return collapse_reject(CollapseReject::after_feature_edge);
        }
        // With the face tags written back above, the face counts are the post-collapse truth.
        drop_stale_order2_tags(cache.changed_edges, v1_id, v2_id);
        // After the restore, not in collapse_after_vertex: what the survivor's feature state
        // is depends on the edge tags around it, and those are the post-collapse truth only
        // from here on.
        collapse_after_features(v1_id, v2_id);
    }

    // The survivor takes over the anchor the collapsed vertex carried, if it carries none.
    if (m_track_feature_points &&
        m_feature_point_attribute[v2_id].m_feature_point_id == NO_FEATURE_POINT) {
        m_feature_point_attribute[v2_id].m_feature_point_id =
            m_feature_point_attribute[v1_id].m_feature_point_id;
    }

    // Now that the vertex flag OR (above) and the face tags (the loop above) are the
    // post-collapse truth, decide whether the survivor keeps its open-boundary flag.
    collapse_after_vertex(v1_id, v2_id);

    // The other side of the envelope: what v1's faces held of the input goes to the faces v2 has
    // now (cover_input()).
    if (m_cover_input) {
        for (const size_t tid : cache.changed_tids) {
            for (int j = 0; j < 4; ++j) {
                const Tuple f = tuple_from_face(tid, j);
                const auto vids = get_face_vids(f);
                if (std::find(vids.begin(), vids.end(), v2_id) != vids.end())
                    set_face_cover(f.fid(*this), {});
            }
        }
        CoverList pieces;
        for (const auto& [f, held] : cache.changed_covers) {
            if (std::find(f.begin(), f.end(), v1_id) != f.end()) {
                pieces.insert(pieces.end(), held.begin(), held.end());
            } else if (std::find(f.begin(), f.end(), v2_id) != f.end()) {
                // One a removed tet had: it stays where it is, in another slot perhaps -- or, for
                // simwild, bounds no region any more.
                const auto found = try_tuple_from_face(f);
                CoverList keeps;
                for (const auto& p : held) {
                    const bool holds =
                        found && face_holds(std::get<0>(*found), m_cover_labels[p.segment]);
                    (holds ? keeps : pieces).push_back(p);
                }
                if (found) set_face_cover(std::get<1>(*found), keeps);
            }
        }
        if (!pieces.empty() && !hand_over_cover(tracked_faces_at(v2_id), pieces)) {
            return collapse_reject(CollapseReject::after_envelope);
        }
    }

    if (!m_coarsen_mode) {
        return true;
    }

    // ---- The coarsening composite ---------------------------------------------------
    //
    // Everything from here on happens inside TetMesh::collapse_edge's protected region, so a
    // `false` return undoes the smoothing below AND the collapse above in one shot:
    // collapse_edge_rollback restores the connectivity and the old tet hashes, and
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
    // exactly the global one: max energy cannot have risen. Measured relative to each cell's
    // own target -- see quality_rel for why a raw comparison would not hold when an
    // application gives different regions different targets.
    if (region_max_quality_rel(scr.ring) <= cache.region_max_rel_before) return true;
    return collapse_reject(CollapseReject::after_coarsen_region);
}

const char* TetOptimizerMesh::collapse_reject_name(const CollapseReject r)
{
    switch (r) {
    case CollapseReject::coarsen_length: return "coarsen_length";
    case CollapseReject::bbox: return "bbox";
    case CollapseReject::surface_leaves_envelope: return "surface_leaves_envelope";
    case CollapseReject::inverted: return "inverted";
    case CollapseReject::quality: return "quality";
    case CollapseReject::edge_leaves_envelope: return "edge_leaves_envelope";
    case CollapseReject::substructure_link: return "substructure_link";
    case CollapseReject::off_curve: return "off_curve";
    case CollapseReject::feature_leaves_tube: return "feature_leaves_tube";
    case CollapseReject::order2_leaves_tube: return "order2_leaves_tube";
    case CollapseReject::feature_point: return "feature_point";
    case CollapseReject::limit_length: return "limit_length";
    case CollapseReject::app_both_surfaces: return "app_both_surfaces";
    case CollapseReject::app_front_unlimited: return "app_front_unlimited";
    case CollapseReject::app_leaves_input: return "app_leaves_input";
    case CollapseReject::app_leaves_offset: return "app_leaves_offset";
    case CollapseReject::app_leaves_region: return "app_leaves_region";
    case CollapseReject::app_order2: return "app_order2";
    case CollapseReject::app_substructure_link: return "app_substructure_link";
    case CollapseReject::app_ops_guard: return "app_ops_guard";
    case CollapseReject::after_base: return "after_base";
    case CollapseReject::after_connectivity: return "after_connectivity";
    case CollapseReject::after_envelope: return "after_envelope";
    case CollapseReject::after_face_attribute: return "after_face_attribute";
    case CollapseReject::after_order2_chord: return "after_order2_chord";
    case CollapseReject::after_feature_edge: return "after_feature_edge";
    case CollapseReject::after_coarsen_region: return "after_coarsen_region";
    default: return "?";
    }
}

const std::vector<size_t>& TetOptimizerMesh::collect_vertex_ball(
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
    // vertex before the ring around it. Deterministic because m_conn_tets is kept sorted.
    scr.ring.clear();
    scr.frontier.clear();
    // An empty one-ring is how a removed or isolated vertex presents itself; such a vertex has
    // no quality to measure and nothing to smooth, so it never enters the ball. v1 lands here
    // on every call from collapse_edge_after, having just been merged away.
    const auto skip = [this](size_t v) { return get_one_ring_tids_for_vertex(v).empty(); };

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
            scr.one_ring.clear();
            for (const size_t tid : get_one_ring_tids_for_vertex(v)) {
                for (const size_t w : oriented_tet_vids(tid)) {
                    scr.one_ring.push_back(w);
                }
            }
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

double TetOptimizerMesh::region_max_quality_rel(const std::vector<size_t>& vids) const
{
    double worst = 0.;
    for (const size_t vid : vids) {
        for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
            worst = std::max(worst, quality_rel(tid));
        }
    }
    return worst;
}

bool TetOptimizerMesh::smooth_vertex_reversible(const size_t vid, CoarsenScratch& scr)
{
    const Tuple t = tuple_from_vertex(vid);
    if (!t.is_valid(*this)) {
        return false;
    }

    // smooth_vertex_3d writes the position and the one-ring qualities and only THEN decides
    // whether to keep them -- its contract puts the undo on the caller, because its usual
    // caller (TetMesh::smooth_vertex) has a protected region of its own. Here the protected
    // region belongs to the collapse and is all-or-nothing, so one rejected vertex would
    // poison the whole composite; hence this narrower save/restore.
    scr.saved_vertex = m_vertex_attribute.at(vid);
    scr.saved_qualities.clear();
    for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
        scr.saved_qualities.emplace_back(tid, cell_quality(tid));
    }

    // check_extrusion_directions: the collapse's own check (tracked_surface_after()) reads the
    // merged vertex's star alone, and this composite moves a ball of vertices; so every move of a
    // surface vertex here keeps the extrusion directions of the vertices around it, as a smoothing
    // of its own would (TetMesh::smooth_vertex()).
    const bool check_extrusion =
        m_params.check_extrusion_directions && m_vertex_attribute.at(vid).m_is_on_surface;
    std::vector<size_t> around, infeasible;
    std::vector<std::pair<size_t, CoverList>> covers; // what an accepted move hands around
    if (check_extrusion) {
        around = face_corners(tracked_faces_around({vid}, false));
        infeasible = extrusion_infeasible_among(around);
        if (m_cover_input) {
            for (const auto& f : tracked_faces_at(vid)) {
                const size_t fid = std::get<1>(tuple_from_face(f));
                covers.emplace_back(fid, m_face_cover.at(fid));
            }
        }
    }

    if (smooth_before(t) && smooth_after(t)) {
        if (!check_extrusion || extrusion_kept(around, infeasible)) return true;
        ++m_extrusion_refusals;
    }

    m_vertex_attribute[vid] = scr.saved_vertex;
    for (const auto& [fid, held] : covers) set_face_cover(fid, held);
    for (const auto& [tid, quality] : scr.saved_qualities) {
        set_cell_quality(tid, quality);
    }
    return false;
}

bool TetOptimizerMesh::coarsen_collapse_edge(const Tuple& e, std::vector<Tuple>& new_tets)
{
    const bool saved = m_coarsen_mode;
    const bool saved_limit = m_collapse_limit_length;
    m_coarsen_mode = true;
    m_collapse_limit_length = false;
    const bool accepted = collapse_edge(e, new_tets);
    m_coarsen_mode = saved;
    m_collapse_limit_length = saved_limit;
    return accepted;
}

size_t TetOptimizerMesh::coarsen_mesh()
{
    if (!m_params.coarsen_pass) {
        return 0;
    }

    logger().info("========coarsening========");
    igl::Timer timer;
    timer.start();

    const size_t cells_before = get_tets().size();
    const double max_before = std::get<0>(optimization_quality_stats());

    size_t total = 0;
    for (int round = 0; round < m_params.coarsen_max_rounds; ++round) {
        m_coarsen_mode = true;
        // The lock claims one ring more than coarsen_smooth_ring. With smoothing on that is
        // what the writes reach (smoothing a vertex at distance r reads its one-ring and
        // writes the quality of its incident cells); with coarsen_local_smoothing_passes at 0
        // it is what the accept test READS, since a cell incident to a distance-r vertex has
        // vertices at r+1. Either way the +1 is required -- and it must be the HONEST ball:
        // at radius exactly 2 make_locker substitutes the partial two-ring helper, which in
        // 3D leaves the survivor's distance-2 vertices unclaimed, precisely where the
        // composite's smoothing writes cell qualities. Measured as a segfault (concurrent
        // TetAttributes write during the rollback journal's copy) on prism at 10 threads.
        m_debug_pass_name = "coarsen-collapse";
        const size_t accepted = collapse_all_edges_impl(
            false,
            m_params.coarsen_smooth_ring + 1,
            size_t(m_params.coarsen_max_inner_passes),
            /*exact_ball_lock=*/true);
        m_coarsen_mode = false;
        total += accepted;

        // What the collapses left stale, cleared as after every pass of the main loop
        // (local_operations()): the application re-derives its tracked faces from its own
        // state, the sizing mesh is re-applied and the surface history resynced. A collapse
        // merges the faces (v1,l1,l2) and (v2,l1,l2) of each tet it deletes, the surface flag
        // OR-ed (SurfaceTagAttributes::merge()); where both bound a part one tet thick, the
        // merged face can lie between two tets of the same tags, which simwild's
        // update_attributes() unflags. Until 2026-12-02 this pass, the last of
        // mesh_improvement(), never called it: simwild's end-of-run check reported such faces
        // (30 to 47 per run on image-simulation's gaussian model, with coarsen_pass only), its
        // surface history recorded them as tracked, and the later rounds held them as surface.
        // Before the smoothing below, which reads the flags.
        if (accepted > 0) {
            update_attributes_and_history();
        }

        const double e_after_collapse = std::get<0>(optimization_quality_stats());

        // THE PASS'S CONTRACT APPLIES TO ITS OWN SMOOTHING TOO.
        //
        // Every collapse above is kept only if the region it disturbed came out no worse
        // (collapse_edge_after, coarsen branch). This smoothing has no such test, and with
        // smooth_quality_veto off -- topological_offset's default when this was written; on
        // today -- smooth_vertex_3d
        // accepts any move that neither inverts a cell nor leaves the envelope, however much it
        // degrades one. So the pass could hand back a mesh worse than it was given, which is the
        // one thing it promises not to do.
        //
        // Measured on specific_models/prism, per round, before this:
        //   round 0  start 9.92987 -> collapses 9.86786 (-0.062) -> smooth_all 10.9986 (+1.131)
        //   round 1  start 10.9986 -> collapses 9.89344 (-1.105) -> smooth_all 11.5366 (+1.643)
        // The collapses IMPROVE the mesh on both rounds; this smoothing is the entire regression,
        // and it crossed stop_energy 10, which made Phase A report a failure it had not had.
        // round_all_vertices contributes exactly 0 -- round() sets the RATIONAL from the float,
        // and quality is computed from the float, so rounding cannot move it.
        //
        // This matters MORE since coarsen_local_smoothing_passes defaulted to 0: the local
        // composite that was covered by the accept test is off, so this global pass is now the
        // only relaxation the coarsening does, and it was the only one with no test on it.
        //
        // The veto is off for a real reason and that reason is Phase B's: the offset boundary is
        // placed by minimising a term whose minimum can be most of target_distance away, so
        // nearly every solved position worsens some incident face and vetoing freezes the
        // boundary. Coarsening is not placing anything -- it is banking element count against a
        // result the loop already reached -- so the reason does not reach here. Forced on for
        // this call only; smooth_after() rebuilds its options per vertex from this field, and no
        // other pass is running.
        const bool saved_veto = m_params.smooth_quality_veto;
        m_params.smooth_quality_veto = true;
        smooth_all_vertices(size_t(m_params.coarsen_global_smoothing_passes));
        m_params.smooth_quality_veto = saved_veto;
        const double e_after_smooth = std::get<0>(optimization_quality_stats());

        double e_after_round = e_after_smooth;
        if (m_params.coarsen_global_smoothing_passes > 0) {
            round_all_vertices();
            e_after_round = std::get<0>(optimization_quality_stats());
        }

        // DIAGNOSTIC: the round's own line below reports only the total, and three different
        // things move it. This says which, so the contract above is observable rather than
        // asserted -- it is what localised the regression to smooth_all in the first place.
        logger().warn(
            "[coarsen substeps round {}] collapses {:.6g} -> smooth_all {:.6g} ({:+.6g}) -> "
            "round_all {:.6g} ({:+.6g})",
            round,
            e_after_collapse,
            e_after_smooth,
            e_after_smooth - e_after_collapse,
            e_after_round,
            e_after_round - e_after_smooth);

        const auto [max_metric, avg_metric] = optimization_quality_stats();
        logger().info(
            "coarsen round {}: accepted {} | #V = {}, #T = {} | max energy = {:.6} avg = {:.6}",
            round,
            accepted,
            get_vertices().size(),
            get_tets().size(),
            max_metric,
            avg_metric);

        if (accepted == 0) {
            break;
        }
    }

    m_coarsen_stats.cells_before = cells_before;
    m_coarsen_stats.cells_after = get_tets().size();
    m_coarsen_stats.accepted = total;
    m_coarsen_stats.max_energy_before = max_before;
    m_coarsen_stats.max_energy_after = std::get<0>(optimization_quality_stats());
    logger().info(
        "coarsening: accepted {} | #T {} -> {} | max energy {:.6} -> {:.6} | time = {:.4}s",
        total,
        m_coarsen_stats.cells_before,
        m_coarsen_stats.cells_after,
        m_coarsen_stats.max_energy_before,
        m_coarsen_stats.max_energy_after,
        timer.getElapsedTimeInSec());
    return total;
}

} // namespace wmtk
