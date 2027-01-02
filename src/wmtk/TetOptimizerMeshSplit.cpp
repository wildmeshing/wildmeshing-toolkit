#include <wmtk/TetOptimizerMesh.h>
#include <algorithm>
#include <limits>

#include <igl/Timer.h>
#include <wmtk/utils/ExecutorUtils.hpp>
#include <wmtk/utils/LocalizedRetry.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ParallelCollect.hpp>
#include <wmtk/utils/RunPass.hpp>

namespace wmtk {

void TetOptimizerMesh::split_all_edges()
{
    igl::Timer timer;
    double time;
    m_force_split_count = 0;
    m_split_pass_first_vid = vert_capacity();

    // Reset the high-valence claims for this pass. Sized at vert_capacity() now: storage
    // is preallocated per phase, so any vertex a split creates during this pass already
    // has an id below it (same invariant run_localized_to_convergence relies on for
    // vertex_epoch). make_unique value-initialises, so every slot starts at 0.
    if (m_params.split_high_valence_threshold > 0) {
        // Size to the preallocated capacity, not vert_capacity(). vert_capacity() returns
        // current_vert_size -- the live vertex count -- so every vertex a split creates during
        // this pass gets an id at or above it, trips the `vid >= m_high_valence_claim_size`
        // guard below, and is exempted from the gate entirely. Those exempt vertices are
        // exactly the ones that run away: on Thingi10K 509315 v15601 absorbed 1792
        // valence-increasing splits in a single pass, where the gate allows one, reaching
        // valence ~700 while the max energy climbed with it. The attribute collections are
        // resized to the reservation, so their size is the capacity to use.
        // UPDATE (dzint): This seems to be no longer necessary. At least model 509315 passes
        // without this.
        m_high_valence_claim_size = std::max(vert_capacity(), m_vertex_attribute.size());
        m_high_valence_claim = std::make_unique<std::atomic<int>[]>(m_high_valence_claim_size);
    }
    m_high_valence_rejects = 0;

    timer.start();
    auto collect_all_ops = wmtk::parallel_collect_edge_ops(
        *this,
        NUM_THREADS,
        [](TetOptimizerMesh&, const Tuple& e, auto& out) { out.emplace_back("edge_split", e); });
    time = timer.getElapsedTime();
    wmtk::logger().info("edge split prepare time: {:.4}s", time);
    wmtk::run_pass(
        *this,
        wmtk::PassLock::EdgeRing,
        "edge split operation",
        [&](auto& executor, auto& mesh) {
            executor.renew_neighbor_tuples = wmtk::renewal_simple;

            executor.priority = [&](auto& m, auto op, auto& t) { return m.get_length2(t); };
            executor.is_weight_up_to_date = [&](const auto& m, const auto& ele) {
                auto [weight, op, tup] = ele;
                auto length = m.get_length2(tup);
                if (length != weight) return false;
                return split_edge_is_due(tup);
            };
            // Longest-edge order. The serial pass pops the longest edge first, so by the time it
            // reaches an edge, every longer due edge of the same tets has been tried: split, or
            // refused. The parallel pass loses that order: an edge that cannot lock its ring is
            // set aside, and the thread goes on to shorter edges, among them edges of the same
            // tets, which are then bisected off their longest edge. So a split waits while a
            // longer due edge of one of its tets is still queued -- not yet tried, and not
            // dropped. A refused edge is no longer queued, so nothing waits on it, exactly as in
            // the serial pass; a serial run never waits at all (see ExecutePass::must_wait).
            //
            // Measured on the 14 TetWild challenging models at 10 threads, one run each: without
            // the wait, 1,061 to 6,935 splits per model were committed while a longer due edge of
            // the same tets was still queued (0 in every serial pass), and one split pass raised
            // the max energy up to 23x (101955; serially at most 1.8x). With it: no such split,
            // at most 1.8x. Serial output is byte-identical with and without the wait on all 30
            // challenging models.
            const auto edge_key = [&](const Tuple& e) {
                return wmtk::edge_queue_key(e.vid(*this), e.switch_vertex(*this).vid(*this));
            };
            executor.queue_key = [&](const auto&, const auto&, const Tuple& e) -> uint64_t {
                return split_edge_is_due(e) ? edge_key(e) : 0;
            };
            executor.must_wait = [&](const auto&, const auto&, const Tuple& e) {
                const double l2 = get_length2(e);
                for (const Tuple& t : get_incident_tets_for_edge(e)) {
                    const size_t tid = t.tid(*this);
                    for (int j = 0; j < 6; ++j) {
                        const Tuple f = tuple_from_edge(tid, j);
                        if (get_length2(f) > l2 && split_edge_is_due(f) &&
                            executor.is_queued(edge_key(f))) {
                            return true;
                        }
                    }
                }
                return false;
            };
            wmtk::run_localized_to_convergence(mesh, executor, std::move(collect_all_ops));
            m_split_order_waits = executor.waits();
            m_split_order_wait_defects = executor.wait_defects();
        });
    if (m_force_split_count > 0) {
        wmtk::logger().info(
            "[force-split] {} worst-tet longest edges force-split",
            m_force_split_count);
    }
    if (const size_t n = m_high_valence_rejects.load(); n > 0) {
        wmtk::logger().info(
            "[high-valence] {} splits refused to avoid growing a vertex past {} incident tets",
            n,
            m_params.split_high_valence_threshold);
    }
    if (m_split_order_waits > 0) {
        wmtk::logger().info(
            "[longest-edge order] {} splits set aside to wait for a longer queued edge",
            m_split_order_waits);
    }
    if (m_split_order_wait_defects > 0) {
        wmtk::logger().warn(
            "[longest-edge order] {} splits still had a longer queued edge in a serial run, and "
            "were refused",
            m_split_order_wait_defects);
    }
    // Consumed: the queued force-split edges no longer exist after this pass.
    m_force_split_edges.clear();
}

bool TetOptimizerMesh::split_edge_is_due(const Tuple& e) const
{
    const size_t v1_id = e.vid(*this);
    const size_t v2_id = e.switch_vertex(*this).vid(*this);
    // Force-split: a worst tet's longest edge (queued by refine_sizing_around_worst when the max
    // energy stalls) is split once regardless of the length gate, to unstick a sliver without
    // changing the sizing field. The new midpoint is not in m_force_split_edges, so the two
    // halves are NOT force-split again -- exactly one split per edge.
    if (is_force_split_edge(v1_id, v2_id)) {
        return true;
    }
    const double sizing_ratio =
        (m_vertex_attribute[v1_id].m_sizing_scalar + m_vertex_attribute[v2_id].m_sizing_scalar) / 2;
    return !(get_length2(e) < m_params.splitting_l2 * sizing_ratio * sizing_ratio);
}

bool TetOptimizerMesh::split_edge_before(const Tuple& loc0)
{
    auto& cache = split_cache.local();

    cache.changed_faces.clear();
    cache.extrusion_vertices.clear();
    cache.extrusion_infeasible.clear();

    cache.v1_id = loc0.vid(*this);
    auto loc1 = loc0.switch_vertex(*this);
    cache.v2_id = loc1.vid(*this);
    //
    size_t v1_id = cache.v1_id;
    size_t v2_id = cache.v2_id;

    cache.is_edge_on_surface = is_edge_on_surface(loc0);

    if (cache.is_edge_on_surface) {
        cache.edge_order = get_order_of_edge({{cache.v1_id, cache.v2_id}});
    } else {
        cache.edge_order = 0;
    }

    // todo: can be optimized
    cache.is_edge_open_boundary = cache.is_edge_on_surface && is_open_boundary_edge(loc0);

    /// save face track info
    auto comp = [](const std::pair<FaceAttributes, std::array<size_t, 3>>& v1,
                   const std::pair<FaceAttributes, std::array<size_t, 3>>& v2) {
        return v1.second < v2.second;
    };
    auto is_equal = [](const std::pair<FaceAttributes, std::array<size_t, 3>>& v1,
                       const std::pair<FaceAttributes, std::array<size_t, 3>>& v2) {
        return v1.second == v2.second;
    };

    auto tets = get_incident_tets_for_edge(loc0);

    // High-valence gate. Splitting (v1,v2) leaves the endpoints' own incident-tet counts
    // unchanged -- each keeps one child of every tet it was in -- and adds one to every
    // vertex in the edge's link, since those sit in both children. So the gate applies to
    // the link.
    //
    // A vertex past the threshold accepts one such split per pass and refuses the rest,
    // which spreads the refinement instead of letting it pile onto the same vertex. Done
    // here, before the face caching below, so a refusal is cheap.
    if (m_params.split_high_valence_threshold > 0 && m_high_valence_claim) {
        const size_t threshold = static_cast<size_t>(m_params.split_high_valence_threshold);
        std::vector<size_t> to_claim;
        for (const Tuple& t : tets) {
            const auto vs = oriented_tet_vertices(t);
            for (int j = 0; j < 4; j++) {
                const size_t vid = vs[j].vid(*this);
                if (vid == v1_id || vid == v2_id) continue;
                if (vid >= m_high_valence_claim_size) continue;
                if (vertex_valence(vid) <= threshold) continue;
                if (m_high_valence_claim[vid].load(std::memory_order_relaxed) != 0) {
                    // Already spent this pass. Refuse rather than grow it further.
                    m_high_valence_rejects.fetch_add(1, std::memory_order_relaxed);
                    return false;
                }
                to_claim.push_back(vid);
            }
        }
        // Claim only once the whole link is known to be free, so a refusal late in the
        // loop does not burn the budget of a vertex found earlier.
        // A dry run only checks: claiming here would make the real attempt refuse itself.
        if (!dry_run()) {
            for (const size_t vid : to_claim) {
                m_high_valence_claim[vid].store(1, std::memory_order_relaxed);
            }
        }
    }

    for (auto& t : tets) {
        auto vs = oriented_tet_vertices(t);
        for (int j = 0; j < 4; j++) {
            std::array<size_t, 3> f_vids = {{
                vs[(j + 1) % 4].vid(*this),
                vs[(j + 2) % 4].vid(*this),
                vs[(j + 3) % 4].vid(*this),
            }}; // todo: speedup
            std::sort(f_vids.begin(), f_vids.end());
            auto [_, global_fid] = tuple_from_face(f_vids);
            split_cache.local().changed_faces.push_back(
                std::make_pair(m_face_attribute[global_fid], f_vids));
        }
    }
    wmtk::vector_unique(cache.changed_faces, comp, is_equal);

    if (m_cover_input) {
        std::vector<size_t> tids;
        for (const Tuple& t : tets) tids.push_back(t.tid(*this));
        cache_covers(tids, cache.changed_covers);
    }

    // check_extrusion_directions: the stars the split changes are those of the edge's ends and of
    // the third corners of its tracked faces. Each of those faces is halved in place, so in exact
    // arithmetic no vertex's normals change, and the new vertex's are some of either end's; the
    // double midpoint moves them by rounding, which split_edge_after() checks.
    if (m_params.check_extrusion_directions && cache.is_edge_on_surface) {
        cache.extrusion_vertices = {v1_id, v2_id};
        const auto is_end = [&](size_t v) { return v == v1_id || v == v2_id; };
        for (const auto& [attr, f] : cache.changed_faces) {
            if (!attr.m_is_surface_fs || std::count_if(f.begin(), f.end(), is_end) != 2) continue;
            for (const size_t v : f) {
                if (!is_end(v)) cache.extrusion_vertices.push_back(v);
            }
        }
        wmtk::vector_unique(cache.extrusion_vertices);
        cache.extrusion_infeasible = extrusion_infeasible_among(cache.extrusion_vertices);
    }

    if (m_track_feature_edges) {
        std::vector<size_t> tids;
        tids.reserve(tets.size());
        for (const Tuple& t : tets) {
            tids.push_back(t.tid(*this));
        }
        feature_edges_cache(tids, cache.changed_edges);
        cache.edge_tags = m_feature_edge_attribute[loc0.eid(*this)];
    }

    return split_before_cells(loc0, tets);
}

bool TetOptimizerMesh::split_edge_after(const Tuple& loc)
{ // input: locs pointing to a list of tets and v_id
    if (!TetMesh::split_edge_after(
            loc)) // note: call from super class, cannot be done with pure virtual classes
        return false;

    auto& cache = split_cache.local();

    std::vector<Tuple> locs = get_one_ring_tets_for_vertex(loc);
    size_t v_id = loc.vid(*this);

    size_t v1_id = cache.v1_id;
    size_t v2_id = cache.v2_id;

    if (is_force_split_edge(v1_id, v2_id)) {
        std::atomic_ref<size_t>(m_force_split_count).fetch_add(1, std::memory_order_relaxed);
    }

    /// check inversion & rounding
    // A caller's EdgeSplitAt, on this thread, in place of the midpoint.
    if (const auto& split_at = m_edge_split_at.local()) {
        if (split_at->from != v1_id && split_at->from != v2_id) {
            log_and_throw_error(
                "split_edge_after: EdgeSplitAt's vertex {} is no end of the edge ({}, {})",
                split_at->from,
                v1_id,
                v2_id);
        }
        const size_t to = split_at->from == v1_id ? v2_id : v1_id;
        place_split_vertex_at(v_id, split_at->from, to, split_at->fraction, locs);
    } else {
        m_vertex_attribute[v_id].m_posf =
            (m_vertex_attribute[v1_id].m_posf + m_vertex_attribute[v2_id].m_posf) / 2;
        m_vertex_attribute[v_id].m_is_rounded = true;

        // this has to be done before the inversion check
        m_vertex_attribute[v_id].set_pos_to_posf();

        for (const Tuple& loc : locs) {
            if (is_inverted(loc)) {
                m_vertex_attribute[v_id].m_is_rounded = false;
                break;
            }
        }
        // Width zero, on an edge the input holds: the double midpoint is kept only if it IS the
        // midpoint. Any other may be off the input (the halves of a face on a slanted plane leave
        // it by the rounding); the exact one cannot, being a point of the edge, and the end of
        // this split rounds it wherever its double is on the input after all (round(), below).
        if (m_vertex_attribute[v_id].m_is_rounded && m_params.zero_width_envelope &&
            (cache.is_edge_on_surface || cache.edge_tags.is_tagged()) &&
            to_rational(m_vertex_attribute[v_id].m_posf) !=
                Vector3r(
                    (m_vertex_attribute[v1_id].pos() + m_vertex_attribute[v2_id].pos()) /
                    Rational(2))) {
            m_vertex_attribute[v_id].m_is_rounded = false;
        }
        if (!m_vertex_attribute[v_id].m_is_rounded) {
            // The rounded (double) midpoint inverts an incident tet (or, at width zero, may be off
            // the input: above), so place the new vertex at the EXACT rational midpoint of the two
            // endpoints instead. That midpoint lies on the shared edge, so it can never invert a
            // previously-valid incident tet: the split always succeeds and a stuck region can keep
            // being refined. The vertex stays un-rounded (exact position stored, m_is_rounded =
            // false) until a later round() reclaims it.
            //
            // This used to apply only when an endpoint was already rational, to stop a split
            // between two rounded endpoints from reintroducing exact coordinates into a
            // fully-rounded mesh. That restriction is what stalled the optimizer: it rejected the
            // split outright exactly where the mesh is degenerate, which is where refinement is
            // needed, and the stuck-refine machinery then hammered the region from outside,
            // driving the max energy up by orders of magnitude per pass. On Thingi10K 509315 the
            // restriction cost 5 of 8 runs, which diverged to 1e16..1e20 and hit the sweep's
            // one-hour timeout; without it 8 of 8 converge, in 2-5 iterations, and healthy models
            // are unchanged in both time and quality.
            //
            // Exact coordinates reaching the output is prevented by the iteration, not here: a
            // split is the only operation that can un-round a vertex (collapse, all four swaps
            // and smoothing never do), the post-optimization pass is collapse-only, and the loop
            // does not stop until every vertex is rounded as well as the energy target being met.
            // At width zero (zero_width_envelope) a vertex whose double is off the input stays
            // exact on purpose and does not hold the loop up (vertex_kept_exact()), and smoothing
            // may write one too.
            m_vertex_attribute[v_id].set_pos(
                (m_vertex_attribute[v1_id].pos() + m_vertex_attribute[v2_id].pos()) / 2);
            // Keep m_posf in step with the exact position. It was left holding the double
            // midpoint, which is a different point -- and specifically the one just found to
            // invert an incident tet. Every un-guarded m_posf read (edge length, the envelope
            // tests, the smoothing seed) then works from a position the vertex does not have.
            // When an endpoint is itself un-rounded the gap is not a rounding step but the whole
            // distance between that endpoint's exact and approximate positions.
            m_vertex_attribute[v_id].m_posf = to_double(m_vertex_attribute[v_id].pos());
            // Guard against a pre-existing inverted incident tet: re-check in exact
            // arithmetic (un-rounded v_id => is_inverted uses the rational path).
            for (const Tuple& t : locs) {
                if (is_inverted(t)) {
                    log_and_throw_error(
                        "split_edge_after: split of ({},{}) produced inverted triangle {}",
                        v1_id,
                        v2_id,
                        t.fid(*this));
                    return false;
                }
            }
            // This split keeps an un-rounded vertex, so the sweep must not skip the next
            // pass. Set after the rollback checks above, which leave the mesh unchanged.
            m_all_rounded.store(false, std::memory_order_relaxed);
        }
    }

    if (!split_adjust_position(v_id, locs)) return false;
    if (!split_after_cells(v1_id, v2_id, v_id, locs)) return false;

    /// update quality
    //
    // A split is never refused on quality. It checks orientation, rounding and (above) the
    // envelope, and that is all: subdividing is the operation the optimizer reaches for when a
    // region is stuck, so it has to be allowed to run even where the result scores badly.
    for (const Tuple& t : locs) {
        set_cell_quality(t.tid(*this), get_quality(t));
    }

    /// containment: the new surface triangles must stay inside the envelope
    //
    // The face split is (v1,v2,other) -> (v1,v_id,other) + (v2,v_id,other), which is the same
    // pair of new triangles the attribute update below writes -- with the parent's attributes,
    // which are therefore what the halves are checked with (their own slots are not written yet).
    //
    // A split never refuses here: it throws. The halves are parts of the parent face and are held
    // to its envelope, so if the parent is inside it so are they, and a failure means containment
    // was broken before this split. A refusal hid that, and need not end (the 2D twin,
    // TriOptimizerMeshSplit.cpp, has the measurement). The one failure with the parent inside is
    // rounding: the double midpoint of a parent lying within rounding of the envelope's boundary.
    // It throws too, and says so.
    //
    // Until 2026-12 this was a refusal. The check came in after Thingi10K 243014 (exact envelope,
    // serial) measured 19 of 24702 surface vertices outside the envelope by iteration 12, a
    // violation invisible in the sweep because DEBUG_hausdorff is off by default.
    if (cache.is_edge_on_surface) {
        for (const auto& info : cache.changed_faces) {
            if (!info.first.m_is_surface_fs) continue;
            const auto& old_vids = info.second;
            size_t other = std::numeric_limits<size_t>::max();
            int n_shared = 0;
            for (int j = 0; j < 3; j++) {
                if (old_vids[j] == v1_id || old_vids[j] == v2_id) {
                    ++n_shared;
                } else {
                    other = old_vids[j];
                }
            }
            if (n_shared != 2) continue; // face does not contain the split edge
            if (surface_triangle_is_outside(v1_id, v_id, other, info.first) ||
                surface_triangle_is_outside(v2_id, v_id, other, info.first)) {
                log_and_throw_error(
                    "split of ({},{}) produced a surface triangle outside the envelope, a half of "
                    "({},{},{}): {}",
                    v1_id,
                    v2_id,
                    v1_id,
                    v2_id,
                    other,
                    surface_triangle_is_outside(v1_id, v2_id, other, info.first)
                        ? "the face is itself outside it, so containment was broken before this "
                          "split"
                        : "the face is inside it, so the rounded midpoint is off by rounding");
            }
        }
    }

    /// update vertex attribute
    // bbox
    m_vertex_attribute[v_id].on_bbox_faces = wmtk::set_intersection(
        m_vertex_attribute[v1_id].on_bbox_faces,
        m_vertex_attribute[v2_id].on_bbox_faces);
    // surface
    m_vertex_attribute[v_id].m_is_on_surface = cache.is_edge_on_surface;
    m_vertex_attribute[v_id].m_order = cache.edge_order;

    split_after_vertex(v_id, cache.is_edge_open_boundary);
    // A fresh split vertex stands for no anchor; its slot may be reused and stale.
    if (m_track_feature_points) {
        m_feature_point_attribute[v_id].m_feature_point_id = NO_FEATURE_POINT;
    }

    /// update face attribute
    // add new and erase old
    for (auto& info : cache.changed_faces) {
        auto& f_attr = info.first;
        auto& old_vids = info.second;
        std::vector<int> j_vn;
        for (int j = 0; j < 3; j++) {
            if (old_vids[j] != v1_id && old_vids[j] != v2_id) {
                j_vn.push_back(j);
            }
        }
        if (j_vn.size() == 1) {
            // (v1,v2,c) -> (v1,v,c) + (v,v2,c): each half replaces one endpoint by v in place,
            // so measured along those orders it carries the parent's orientation unchanged.
            const size_t c = old_vids[j_vn[0]];
            const std::array<size_t, 3> parent{{v1_id, v2_id, c}};
            auto [_1, global_fid1] = tuple_from_face({{v1_id, v_id, c}});
            m_face_attribute[global_fid1] = f_attr;
            m_face_attribute[global_fid1].set_orientation_from(
                f_attr,
                parent,
                std::array<size_t, 3>{{v1_id, v_id, c}});
            auto [_2, global_fid2] = tuple_from_face({{v2_id, v_id, c}});
            m_face_attribute[global_fid2] = f_attr;
            m_face_attribute[global_fid2].set_orientation_from(
                f_attr,
                parent,
                std::array<size_t, 3>{{v_id, v2_id, c}});
        } else { // j_vn.size() == 2
            auto [_, global_fid] = tuple_from_face(old_vids);
            m_face_attribute[global_fid] = f_attr;
            //
            auto [_2, global_fid2] = tuple_from_face(
                {{old_vids[j_vn[0]], old_vids[j_vn[1]], v_id}}); // todo: avoid dup comp
            m_face_attribute[global_fid2].reset();
        }
    }

    // What the split faces hold goes to their halves, the same triangles. A split is not refused
    // for it: what a rounded midpoint leaves out by a hair is held no more.
    if (m_cover_input) {
        std::vector<size_t> tids;
        for (const Tuple& t : locs) tids.push_back(t.tid(*this));
        restore_covers(tids, cache.changed_covers, nullptr);
        for (const auto& [f, held] : cache.changed_covers) {
            size_t c = 0;
            int n_ends = 0;
            for (const size_t v : f) {
                if (v == v1_id || v == v2_id)
                    ++n_ends;
                else
                    c = v;
            }
            if (n_ends != 2) continue;
            CoverList pieces = held;
            hand_over_cover({{{v1_id, v_id, c}}, {{v2_id, v_id, c}}}, pieces, nullptr, false);
        }
    }

    // Feature-edge tags: rewrite every edge of the children (locs is exactly the one-ring of
    // the new vertex, i.e. the created tets), then the split edge's two halves inherit its
    // kind bits -- they are new pairs, so the region restore defaulted them.
    if (m_track_feature_edges) {
        feature_edges_restore_region(locs, cache.changed_edges);
        if (cache.edge_tags.is_tagged()) {
            const Tuple e1 = tuple_from_edge({{v1_id, v_id}});
            const Tuple e2 = tuple_from_edge({{v2_id, v_id}});
            m_feature_edge_attribute[e1.eid(*this)] = cache.edge_tags;
            m_feature_edge_attribute[e2.eid(*this)] = cache.edge_tags;
        }
        split_after_vertex_feature(v_id, cache.edge_tags.has(FeatureEdgeAttributes::feature));
    }

    m_vertex_attribute[v_id].partition_id = m_vertex_attribute[v1_id].partition_id;
    m_vertex_attribute[v_id].m_sizing_scalar =
        (m_vertex_attribute[v1_id].m_sizing_scalar + m_vertex_attribute[v2_id].m_sizing_scalar) / 2;

    // Width zero: the new vertex is rounded here, once its face and curve tags above are in place,
    // by the rounding sweep's own test (round(): no incident tet inverted, held_at_vertex() at the
    // double), so it stays exact only where its double is off the input. Left exact until the
    // sweep, a vertex whose double was on the input (an axis-aligned face, the offset surface held
    // at its own width) made every later quality and inversion test of its cells rational:
    // cube_small_offset_conv0.5 took 9.6 s against 7.3 s at eps, rational arithmetic 14% of the
    // samples, and its collapses left at least 12 tets of AMIPS >= 1e6 (none at eps). With this,
    // 7.4 s and none.
    if (m_params.zero_width_envelope && !m_vertex_attribute[v_id].m_is_rounded && round(loc)) {
        for (const Tuple& t : locs) {
            set_cell_quality(t.tid(*this), get_quality(t));
        }
    }

    // check_extrusion_directions (see split_edge_before()): every vertex that had a feasible
    // extrusion direction keeps one, and the new vertex has one unless neither end had.
    if (m_params.check_extrusion_directions && cache.is_edge_on_surface) {
        const auto& before = cache.extrusion_infeasible;
        const bool ends_infeasible = std::binary_search(before.begin(), before.end(), v1_id) &&
                                     std::binary_search(before.begin(), before.end(), v2_id);
        if (!extrusion_kept(cache.extrusion_vertices, before) ||
            (!ends_infeasible && !extrusion_feasible_at(v_id))) {
            ++m_extrusion_refusals;
            return false;
        }
    }

    // if (m_vertex_attribute[v_id].m_is_on_surface) {
    //     if (!check_vertex_param_type()) {
    //         std::cout << v1_id << " " << v2_id << std::endl;
    //         for (auto vp : m_vertex_attribute[v1_id].face_nearly_param_type_with_ineffective)
    //             std::cout << vp << " ";
    //         std::cout << std::endl;
    //         for (auto vp : m_vertex_attribute[v2_id].face_nearly_param_type_with_ineffective)
    //             std::cout << vp << " ";
    //         std::cout << std::endl;
    //         output_faces("bug_surface_miss_param_after_split.obj", [](auto& f) {
    //             return f.m_is_surface_fs;
    //         });
    //         // exit(0);
    //     }
    // }

    return true;
}

void TetOptimizerMesh::place_split_vertex_at(
    const size_t v_id,
    const size_t from,
    const size_t to,
    const Rational& fraction,
    const std::vector<Tuple>& children,
    const Vector3d* posf)
{
    const Vector3r a = m_vertex_attribute[from].pos();
    const Vector3r b = m_vertex_attribute[to].pos();
    Vector3r exact;
    for (int k = 0; k < exact.size(); ++k) {
        exact[k] = a[k] + (b[k] - a[k]) * fraction;
    }
    const auto on_held = [&](const size_t v) {
        return m_vertex_attribute[v].m_is_on_surface ||
               (m_track_feature_edges && vertex_has_tagged_edge(v));
    };
    place_split_vertex(v_id, exact, children, posf, on_held(from) && on_held(to));
}

void TetOptimizerMesh::place_split_vertex(
    const size_t v_id,
    const Vector3r& exact,
    const std::vector<Tuple>& children,
    const Vector3d* posf,
    const bool held)
{
    VertexAttributes& va = m_vertex_attribute[v_id];
    const auto inverts = [&] {
        return std::any_of(children.begin(), children.end(), [&](const Tuple& t) {
            return is_inverted(t);
        });
    };
    // The double position, if it inverts no child (is_inverted(): exact whenever a corner is
    // un-rounded) ...
    va.m_posf = posf ? *posf : to_double(exact);
    va.m_is_rounded = true;
    va.set_pos_to_posf();
    const bool off_input = held && m_params.zero_width_envelope && to_rational(va.m_posf) != exact;
    if (!off_input && !inverts()) return;
    // ... else the exact point itself, m_posf its rounding.
    va.set_pos(exact);
    va.m_posf = to_double(exact);
    va.m_is_rounded = false;
    if (inverts()) {
        log_and_throw_error(
            "place_split_vertex: the exact point of split vertex {} inverts a tet",
            v_id);
    }
    // An un-rounded vertex is left: the sweep must not skip the next pass. After the check above.
    m_all_rounded.store(false, std::memory_order_relaxed);
}

} // namespace wmtk
