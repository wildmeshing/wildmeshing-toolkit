#include <wmtk/TriOptimizerMesh.h>
#include <algorithm>

#include <igl/Timer.h>
#include <atomic>
#include <wmtk/utils/ExecutorUtils.hpp>
#include <wmtk/utils/LocalizedRetry.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ParallelCollect.hpp>
#include <wmtk/utils/RunPass.hpp>

namespace wmtk {

void TriOptimizerMesh::split_all_edges()
{
    igl::Timer timer;
    double time;
    m_force_split_count = 0;

    // Reset the high-valence claims for this pass. Sized to the preallocated capacity, not
    // vert_capacity(): vert_capacity() returns the live vertex count, so every vertex a split
    // creates during this pass would get an id at or above it, trip the guard in
    // split_edge_before, and be exempted from the gate entirely -- and those are exactly the
    // ones that run away. The attribute collections are resized to the reservation, so their
    // size is the capacity to use. make_unique value-initialises, so every slot starts at 0.
    if (m_params.split_high_valence_threshold > 0) {
        m_high_valence_claim_size = std::max(vert_capacity(), m_vertex_attribute.size());
        m_high_valence_claim = std::make_unique<std::atomic<int>[]>(m_high_valence_claim_size);
    }
    m_high_valence_rejects = 0;

    timer.start();
    auto collect_all_ops = wmtk::parallel_collect_edge_ops(
        *this,
        NUM_THREADS,
        [](TriOptimizerMesh&, const Tuple& e, auto& out) { out.emplace_back("edge_split", e); });
    time = timer.getElapsedTime();
    logger().info("edge split prepare time: {:.4}s", time);
    wmtk::run_pass(
        *this,
        wmtk::PassLock::EdgeRing,
        "edge split operation",
        [&](auto& executor, auto& mesh) {
            executor.renew_neighbor_tuples =
                [](const wmtk::TriOptimizerMesh& m, std::string op, const auto& newts) {
                    std::vector<std::pair<std::string, TriMesh::Tuple>> op_tups;
                    for (const auto& t : newts) {
                        op_tups.emplace_back(op, t);
                        op_tups.emplace_back(op, t.switch_edge(m));
                        op_tups.emplace_back(op, t.switch_vertex(m).switch_edge(m));
                    }
                    return op_tups;
                };

            executor.priority = [&](const wmtk::TriOptimizerMesh& m,
                                    std::string op,
                                    const Tuple& t) { return m.get_length2(t); };
            executor.is_weight_up_to_date = [&](const wmtk::TriOptimizerMesh& m, const auto& ele) {
                auto [weight, op, tup] = ele;
                auto length = m.get_length2(tup);
                if (length != weight) {
                    return false;
                }
                return split_edge_is_due(tup);
            };
            // Longest-edge order. The serial pass pops the longest edge first, so by the time it
            // reaches an edge, every longer due edge of the same triangles has been tried: split,
            // or refused. The parallel pass loses that order: an edge that cannot lock its ring is
            // set aside, and the thread goes on to shorter edges, among them edges of the same
            // triangles, which are then bisected off their longest edge. So a split waits while a
            // longer due edge of one of its triangles is still queued -- not yet tried, and not
            // dropped. A refused edge is no longer queued, so nothing waits on it, exactly as in
            // the serial pass; a serial run never waits at all (see ExecutePass::must_wait).
            //
            // Measured on the 16 TriWild challenging models at 10 threads, one run each: without
            // the wait, 283 to 2,946 splits per model were committed while a longer due edge of
            // the same triangles was still queued (0 in every serial pass). Over five runs of
            // 162463, 191265, 194286 and 196407, one split pass raised the max energy more than
            // 10x in 15 of 20 runs, and in 3 of them made faces too small to score (MAX_ENERGY,
            // 1e+50); serially the largest rise on these models is 1.3x. With the wait: never, at
            // most 1.6x. Serial output is byte-identical with and without it on all 30
            // challenging models.
            const auto edge_key = [&](const Tuple& e) {
                return wmtk::edge_queue_key(e.vid(*this), e.switch_vertex(*this).vid(*this));
            };
            executor.queue_key = [&](const auto&, const auto&, const Tuple& e) -> uint64_t {
                return split_edge_is_due(e) ? edge_key(e) : 0;
            };
            executor.must_wait = [&](const auto&, const auto&, const Tuple& e) {
                const double l2 = get_length2(e);
                for (const size_t fid : get_incident_fids_for_edge(e)) {
                    for (int j = 0; j < 3; ++j) {
                        const Tuple f = tuple_from_edge(fid, j);
                        if (get_length2(f) > l2 && split_edge_is_due(f) &&
                            executor.is_queued(edge_key(f))) {
                            return true;
                        }
                    }
                }
                return false;
            };
            // Retry a failed split only where the mesh actually changed this round
            // (dirty-epoch localized retry), instead of re-testing every failure every pass.
            wmtk::run_localized_to_convergence(mesh, executor, std::move(collect_all_ops));
            m_split_order_waits = executor.waits();
            m_split_order_wait_defects = executor.wait_defects();
        });
    if (m_force_split_count > 0) {
        wmtk::logger().info(
            "[force-split] {} worst-triangle longest edges force-split",
            m_force_split_count);
    }
    if (const size_t n = m_high_valence_rejects.load(); n > 0) {
        wmtk::logger().info(
            "[high-valence] {} splits refused to avoid growing a vertex past {} incident "
            "triangles",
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

bool TriOptimizerMesh::split_edge_is_due(const Tuple& e) const
{
    const size_t v1_id = e.vid(*this);
    const size_t v2_id = e.switch_vertex(*this).vid(*this);
    // Force-split: a worst triangle's longest edge (queued by refine_sizing_around_worst when the
    // max energy stalls) is split once regardless of the length gate, to unstick a sliver without
    // changing the sizing field. The new midpoint is not in m_force_split_edges, so the two halves
    // are NOT force-split again -- exactly one split per edge.
    if (is_force_split_edge(v1_id, v2_id)) {
        return true;
    }
    const auto& VA = m_vertex_attribute;
    const double sizing_ratio = 0.5 * (VA[v1_id].m_sizing_scalar + VA[v2_id].m_sizing_scalar);
    return !(get_length2(e) < m_params.splitting_l2 * sizing_ratio * sizing_ratio);
}

bool TriOptimizerMesh::split_edge_before(const Tuple& loc0)
{
    auto& cache = split_cache.local();

    cache.changed_edges.clear();
    cache.faces.clear();

    cache.v1_id = loc0.vid(*this);
    cache.v2_id = loc0.switch_vertex(*this).vid(*this);

    cache.old_e_attrs = m_edge_attribute[loc0.eid(*this)];
    cache.changed_covers.clear();
    if (m_cover_input) cache.cover = m_edge_cover.at(loc0.eid(*this));

    const simplex::Edge edge(cache.v1_id, cache.v2_id);

    const auto faces = get_incident_fids_for_edge(loc0);

    // High-valence gate. Splitting (v1,v2) leaves the endpoints' own incident-triangle counts
    // unchanged -- each keeps one child of every triangle it was in -- and adds one to every
    // vertex in the edge's link, since those sit in both children. In 2D the link is the
    // vertex opposite the edge in each incident face: one on a boundary edge, two inside.
    //
    // A vertex past the threshold accepts one such split per pass and refuses the rest, which
    // spreads the refinement instead of letting it pile onto the same vertex. Done here,
    // before the edge caching below, so a refusal is cheap.
    if (m_params.split_high_valence_threshold > 0 && m_high_valence_claim) {
        const size_t threshold = static_cast<size_t>(m_params.split_high_valence_threshold);
        std::vector<size_t> to_claim;
        for (const size_t fid : faces) {
            const size_t vid = simplex_from_face(fid).opposite_vertex(edge).id();
            if (vid >= m_high_valence_claim_size) continue;
            if (vertex_valence(vid) <= threshold) continue;
            if (m_high_valence_claim[vid].load(std::memory_order_relaxed) != 0) {
                // Already spent this pass. Refuse rather than grow it further.
                m_high_valence_rejects.fetch_add(1, std::memory_order_relaxed);
                return false;
            }
            to_claim.push_back(vid);
        }
        // Claim only once the whole link is known to be free, so a refusal late in the loop
        // does not burn the budget of a vertex found earlier.
        // A dry run only checks: claiming here would make the real attempt refuse itself.
        if (!dry_run()) {
            for (const size_t vid : to_claim) {
                m_high_valence_claim[vid].store(1, std::memory_order_relaxed);
            }
        }
    }

    for (const size_t fid : faces) {
        auto vs = oriented_tri_vids(fid);
        for (int j = 0; j < 3; j++) {
            const simplex::Edge e(vs[j], vs[(j + 1) % 3]);
            if (e == edge) {
                continue;
            }
            if (cache.changed_edges.count(e) != 0) {
                continue;
            }
            auto [_, eid] = tuple_from_edge(e.vertices());
            cache.changed_edges[e] = m_edge_attribute[eid];
            if (m_cover_input) cache.changed_covers.emplace_back(e, m_edge_cover.at(eid));
        }
    }

    // store tet attributes
    for (const size_t fid : faces) {
        const simplex::Face face = simplex_from_face(fid);
        const size_t opp = face.opposite_vertex(edge).id();
        cache.faces[opp] = m_face_attribute.at(fid);
    }

    return true;
}

bool TriOptimizerMesh::split_edge_after(const Tuple& loc)
{
    if (!TriMesh::split_edge_after(
            loc)) // note: call from super class, cannot be done with pure virtual classes
        return false;

    const std::vector<Tuple> locs = get_one_ring_tris_for_vertex(loc.switch_vertex(*this));
    const size_t v_id = loc.switch_vertex(*this).vid(*this);

    auto& cache = split_cache.local();

    const size_t v1_id = cache.v1_id;
    const size_t v2_id = cache.v2_id;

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
        auto& p = m_vertex_attribute[v_id].m_posf;
        p = (m_vertex_attribute[v1_id].m_posf + m_vertex_attribute[v2_id].m_posf) / 2;
        m_vertex_attribute[v_id].m_is_rounded = true;

        // this has to be done before the inversion check
        m_vertex_attribute[v_id].set_pos_to_posf();

        for (const Tuple& t : locs) {
            if (is_inverted(t)) {
                m_vertex_attribute[v_id].m_is_rounded = false;
                break;
            }
        }
        // Width zero, on a tracked segment: the double midpoint is kept only if it IS the
        // midpoint. Any other may be off the input (the halves of a segment on a slanted line
        // leave it by the rounding); the exact one cannot, being a point of the segment, and the
        // end of this split rounds it wherever its double is on the input after all (round(),
        // below). As 3D.
        if (m_vertex_attribute[v_id].m_is_rounded && m_params.zero_width_envelope &&
            cache.old_e_attrs.m_is_surface_fs &&
            to_rational(m_vertex_attribute[v_id].m_posf) !=
                Vector2r(
                    (m_vertex_attribute[v1_id].pos() + m_vertex_attribute[v2_id].pos()) /
                    Rational(2))) {
            m_vertex_attribute[v_id].m_is_rounded = false;
        }
        if (!m_vertex_attribute[v_id].m_is_rounded) {
            // The rounded (double) midpoint inverts an incident triangle (or, at width zero, may
            // be off the input: above), so place the new vertex at the EXACT rational midpoint of
            // the two endpoints instead. That midpoint lies on the shared edge, so it can never
            // invert a previously-valid incident triangle: the split always succeeds and a stuck
            // region can keep being refined. The vertex stays un-rounded (exact position stored,
            // m_is_rounded = false) until a later round() reclaims it.
            //
            // This used to apply only when an endpoint was already rational, to stop a split
            // between two rounded endpoints from reintroducing exact coordinates into a
            // fully-rounded mesh. That restriction is what stalled the optimizer: it rejected the
            // split outright exactly where the mesh is degenerate, which is where refinement is
            // needed, and the stuck-refine machinery then hammered the region from outside,
            // driving the max energy up by orders of magnitude per pass. On Thingi10K 509315 the
            // restriction cost 5 of 8 runs, which diverged to 1e16..1e20 and hit the sweep's
            // one-hour timeout; without it 8 of 8 converge, in 2-5 iterations.
            //
            // Exact coordinates reaching the output is prevented by the iteration, not here: a
            // split is the only operation that can un-round a vertex (collapse, swap and
            // smoothing never do), the post-optimization pass is collapse-only, and
            // mesh_improvement does not stop until every vertex is rounded as well as the energy
            // target being met. At width zero (zero_width_envelope) a vertex whose double is off
            // the input stays exact on purpose and does not hold the loop up (vertex_kept_exact()),
            // and smoothing may write one too.
            m_vertex_attribute[v_id].set_pos(
                (m_vertex_attribute[v1_id].pos() + m_vertex_attribute[v2_id].pos()) / 2);
            // Unlike tetwild, keep m_posf in step with the exact position: when an endpoint is
            // itself un-rounded, the rounded midpoint of the two *approximations* is a worse
            // approximation of the exact midpoint than rounding the exact midpoint once.
            p = to_double(m_vertex_attribute[v_id].pos());
            // Guard against a pre-existing inverted incident triangle: re-check in exact
            // arithmetic (un-rounded v_id => is_inverted uses the rational path). This check
            // was missing, so a split could leave an inverted triangle behind.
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
            // This split keeps an un-rounded vertex, so the sweep must not skip the next pass.
            // Set after the rollback checks above, which leave the mesh unchanged.
            m_all_rounded.store(false, std::memory_order_relaxed);
        }
    }

    if (!split_adjust_position(v_id, locs)) return false;

    // update face attributes
    {
        // v1 - v_new
        const auto faces1 = get_incident_fids_for_edge(v1_id, v_id);
        const simplex::Edge edge1(v1_id, v_id);
        for (const size_t fid : faces1) {
            const simplex::Face face = simplex_from_face(fid);
            const size_t opp = face.opposite_vertex(edge1).id();
            m_face_attribute[fid] = cache.faces[opp];
        }
        // v2 - v_new
        const auto faces2 = get_incident_fids_for_edge(v2_id, v_id);
        const simplex::Edge edge2(v2_id, v_id);
        for (const size_t fid : faces2) {
            const simplex::Face face = simplex_from_face(fid);
            const size_t opp = face.opposite_vertex(edge2).id();
            m_face_attribute[fid] = cache.faces[opp];
        }
        assert(faces1.size() + faces2.size() == locs.size());

        const auto [_1, eid1] = tuple_from_edge(edge1.vertices());
        const auto [_2, eid2] = tuple_from_edge(edge2.vertices());

        // Containment: the two new constrained segments must stay inside the envelope. Checked
        // with the parent's attributes, which the halves get below: their own slots are not
        // written yet.
        //
        // A split never refuses here: it throws. The halves are parts of the parent and are held
        // to the parent's envelope, so if the parent is inside it so are they, and a failure means
        // containment was broken before this split -- by an operation that let a segment out, or
        // by a dispatch holding a segment to a tube it does not lie in. A refusal hid that, and
        // need not end: the pass retries the edge after every change around it, and beside a
        // flat face each split of the face's other edges makes another long edge to the far
        // corner. MEASURED (topological_offset 2D, the dragon, 2026-11-30): a segment held to a
        // tube it did not lie in, refused 600k times over 3.5 h. The one failure with the parent
        // inside is rounding: the double midpoint of a parent lying within rounding of the
        // envelope's boundary. It throws too, and says so.
        //
        // Until 2026-12 this was a refusal. The check came in after the 3D counterpart measured
        // 19 of 24702 surface vertices outside the exact envelope on Thingi10K 243014, while the
        // end-of-run Hausdorff check still reported "inside the envelope (as expected)" -- that
        // check samples by AREA and cannot see violations that live on vanishingly small
        // elements.
        if (cache.old_e_attrs.m_is_surface_fs &&
            (surface_segment_is_outside(v1_id, v_id, cache.old_e_attrs) ||
             surface_segment_is_outside(v_id, v2_id, cache.old_e_attrs))) {
            log_and_throw_error(
                "split of ({},{}) produced a surface segment outside the envelope: {}",
                v1_id,
                v2_id,
                surface_segment_is_outside(v1_id, v2_id, cache.old_e_attrs)
                    ? "the edge is itself outside it, so containment was broken before this split"
                    : "the edge is inside it, so its rounded midpoint is off by rounding");
        }

        m_edge_attribute[eid1] = cache.old_e_attrs;
        m_edge_attribute[eid2] = cache.old_e_attrs;
        // (v1,v2) -> (v1,v) + (v,v2), each carrying the parent's direction.
        const std::array<size_t, 2> parent{{v1_id, v2_id}};
        m_edge_attribute[eid1].set_orientation_from(
            cache.old_e_attrs,
            parent,
            std::array<size_t, 2>{{v1_id, v_id}});
        m_edge_attribute[eid2].set_orientation_from(
            cache.old_e_attrs,
            parent,
            std::array<size_t, 2>{{v_id, v2_id}});
        for (const auto& [vid, _] : cache.faces) {
            const auto [_tup, eid] = tuple_from_edge({{v_id, vid}});
            m_edge_attribute[eid].reset();
        }
    }

    /// update quality
    //
    // A split is never refused on quality. It checks orientation, rounding and (above) the
    // envelope, and that is all: subdividing is the operation the optimizer reaches for when a
    // region is stuck, so it has to be allowed to run even where the result scores badly.
    for (const Tuple& t : locs) {
        m_face_attribute[t.fid(*this)].m_quality = get_quality(t);
    }

    /// update vertex attribute
    // bbox
    m_vertex_attribute[v_id].on_bbox_faces = wmtk::set_intersection(
        m_vertex_attribute[v1_id].on_bbox_faces,
        m_vertex_attribute[v2_id].on_bbox_faces);
    // surface
    m_vertex_attribute[v_id].m_is_on_surface = cache.old_e_attrs.m_is_surface_fs;

    /// update edge attribute
    for (const auto& [e, e_attr] : cache.changed_edges) {
        auto [_, eid] = tuple_from_edge(e.vertices());
        m_edge_attribute[eid] = e_attr;
    }
    if (m_cover_input) {
        for (const auto& [e, pieces] : cache.changed_covers)
            set_edge_cover(std::get<1>(tuple_from_edge(e.vertices())), pieces);
        for (const auto& [vid, _] : cache.faces)
            set_edge_cover(std::get<1>(tuple_from_edge({{v_id, vid}})), {});
        for (const size_t v : {v1_id, v2_id})
            set_edge_cover(std::get<1>(tuple_from_edge({{v_id, v}})), {});
        // The halves are the edge, up to the rounding of the midpoint: never refused.
        if (cache.old_e_attrs.m_is_surface_fs) hand_over_cover(v_id, cache.cover, nullptr, false);
    }

    // A split midpoint stands for no input feature: the endpoints keep theirs, and the new
    // vertex is interior to the curve by construction. Set explicitly because attribute slots
    // are recycled and could carry a stale id.
    if (m_track_feature_points) {
        m_feature_point_attribute[v_id].m_feature_point_id = NO_FEATURE_POINT;
    }
    split_after_vertex(v_id);

    m_vertex_attribute[v_id].partition_id = m_vertex_attribute[v1_id].partition_id;
    m_vertex_attribute[v_id].m_sizing_scalar =
        (m_vertex_attribute[v1_id].m_sizing_scalar + m_vertex_attribute[v2_id].m_sizing_scalar) / 2;

    // Width zero: the new vertex is rounded here, once its segment tags above are in place, by
    // the rounding sweep's own test (round()), so it stays exact only where its double is off the
    // input. As 3D, where leaving such vertices exact until the sweep cost 31% more time and left
    // needle tets (TetOptimizerMeshSplit.cpp).
    if (m_params.zero_width_envelope && !m_vertex_attribute[v_id].m_is_rounded &&
        round(loc.switch_vertex(*this))) {
        for (const Tuple& t : locs) {
            m_face_attribute[t.fid(*this)].m_quality = get_quality(t);
        }
    }

    return true;
}

void TriOptimizerMesh::place_split_vertex_at(
    const size_t v_id,
    const size_t from,
    const size_t to,
    const Rational& fraction,
    const std::vector<Tuple>& children,
    const Vector2d* posf)
{
    const Vector2r a = m_vertex_attribute[from].pos();
    const Vector2r b = m_vertex_attribute[to].pos();
    Vector2r exact;
    for (int k = 0; k < exact.size(); ++k) {
        exact[k] = a[k] + (b[k] - a[k]) * fraction;
    }
    const bool held =
        m_vertex_attribute[from].m_is_on_surface && m_vertex_attribute[to].m_is_on_surface;
    place_split_vertex(v_id, exact, children, posf, held);
}

void TriOptimizerMesh::place_split_vertex(
    const size_t v_id,
    const Vector2r& exact,
    const std::vector<Tuple>& children,
    const Vector2d* posf,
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
            "place_split_vertex: the exact point of split vertex {} inverts a triangle",
            v_id);
    }
    // An un-rounded vertex is left: the sweep must not skip the next pass. After the check above.
    m_all_rounded.store(false, std::memory_order_relaxed);
}

} // namespace wmtk
