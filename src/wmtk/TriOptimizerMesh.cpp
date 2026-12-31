#include <wmtk/TriOptimizerMesh.h>

#include <wmtk/utils/AMIPS2D.h>
#include <wmtk/utils/PartitionMesh.h>
#include <wmtk/utils/VectorUtils.h>
#include <wmtk/envelope/KNN.hpp>
#include <wmtk/history/History.hpp>
#include <wmtk/history/TrackedRecorder.hpp>
#include <wmtk/threading/parallel_for.hpp>
#include <wmtk/utils/ExecutorUtils.hpp>
#include <wmtk/utils/LocalizedRetry.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/ParallelCollect.hpp>
#include <wmtk/utils/RunPass.hpp>
#include <wmtk/utils/SizingField.hpp>
#include <wmtk/utils/TupleUtils.hpp>
#include <wmtk/utils/partition_utils.hpp>

#include <igl/Timer.h>

// clang-format off
#include <wmtk/utils/DisableWarnings.hpp>
#include <wmtk/utils/predicates.hpp>
#include <wmtk/utils/EnableWarnings.hpp>
// clang-format on

#include <limits>
#include <queue>
#include <tuple>
#include <utility>

namespace wmtk {

std::tuple<double, double> TriOptimizerMesh::optimization_quality_stats()
{
    return get_max_avg_energy();
}

void TriOptimizerMesh::mesh_improvement(int max_its)
{
    m_iterations_used = 0;
    if (optimization_stop_at_float() && round_and_check_all_rounded()) {
        logger().info("===== All vertices are rounded. Stop. =====");
        return;
    }

    partition_mesh_morton();

    if (m_params.debug_output) {
        m_debug_pass_name = "improve-entry";
        write_smoothing_debug_output(fmt::format("debug_{}", m_debug_print_counter++));
    }

    if (optimization_bare_coarsen_passes()) {
        logger().info("========it pre========");
        local_operations({{0, 1, 1, 0}}, false);
    }

    double pre_max_metric = std::get<0>(optimization_quality_stats());
    logger().info("max energy {:.6} | stop {:.6}", pre_max_metric, optimization_stop_metric());
    int refine_cooldown = m_params.stuck_refine_cooldown;
    if (m_params.stuck_refine_min_scalar <= 0 && m_params.stuck_refine_floor() < 1e-3) {
        logger().info(
            "stuck refinement may lower the sizing scalar to {:.3g}, following l_min: target "
            "lengths down to {:.3g} (the fixed floor 1e-3 stops at {:.3g})",
            m_params.stuck_refine_floor(),
            m_params.stuck_refine_floor() * m_params.l,
            1e-3 * m_params.l);
    }

    // The first check of the sizing mesh's stop rule never stops on its progress test.
    m_prev_long_edge_fraction = std::numeric_limits<double>::infinity();
    for (int it = 0; it < max_its; ++it) {
        m_iterations_used = it + 1;
        logger().info("\n========it {}========", it);

        double max_metric = 0.;
        double avg_metric = 0.;
        if (!m_params.interleaved_smoothing) {
            std::tie(max_metric, avg_metric) =
                local_operations({{1, 1, 1, m_params.num_smoothing_passes}});
        } else {
            const int k = m_params.interleaved_smoothing_passes;
            const std::array<std::array<int, 4>, 3> passes = {
                {{{1, 0, 0, k}}, {{0, 1, 0, k}}, {{0, 0, 1, k}}}};
            for (const auto& ops : passes) {
                std::tie(max_metric, avg_metric) = local_operations(ops);
                if (max_metric < optimization_stop_metric()) break;
            }
        }

        logger().info("max energy {:.6} | stop {:.6}", max_metric, optimization_stop_metric());

        std::atomic<int> n_round = 0;
        std::atomic<int> n_verts = 0;
        TriMesh::for_each_vertex([&](auto& v) {
            if (m_vertex_attribute[v.vid(*this)].m_is_rounded) {
                n_round.fetch_add(1, std::memory_order_relaxed);
            }
            n_verts.fetch_add(1, std::memory_order_relaxed);
        });
        const int cnt_round = n_round.load(std::memory_order_relaxed);
        const int cnt_verts = n_verts.load(std::memory_order_relaxed);
        if (cnt_round < cnt_verts) {
            logger().info("rounded {}/{}", cnt_round, cnt_verts);
        } else {
            logger().info("All rounded!");
        }

        if (max_metric < optimization_stop_metric()) {
            if (cnt_round < cnt_verts) {
                logger().info(
                    "energy target reached, but {} of {} vertices are still un-rounded; continuing",
                    cnt_verts - cnt_round,
                    cnt_verts);
            } else if (sizing_mesh_allows_stop()) {
                break;
            }
        }

        consolidate_mesh();
        logger().info("#V = {}, #F = {}", vert_capacity(), tri_capacity());

        if (optimization_stop_at_float() && round_and_check_all_rounded()) {
            logger().info("All vertices are rounded. Stop.");
            break;
        }

        if (refine_cooldown > 0) {
            --refine_cooldown;
        } else if (
            it > 0 && max_metric > optimization_stop_metric() &&
            optimization_stalled(pre_max_metric, max_metric)) {
            logger().info(">>>>stuck-refine (maxE {:.6} stalled)...", max_metric);
            refine_sizing_around_worst(max_metric);
            logger().info(">>>>stuck-refine finished...");
            refine_cooldown = m_params.stuck_refine_cooldown;
        }
        pre_max_metric = max_metric;
    }

    if (optimization_bare_coarsen_passes()) {
        logger().info("========it post========");
        local_operations({{0, 1, 1, 0}});
    }

    // Removing what the mesh does not need is the last thing to do, not something to
    // interleave: it trades vertices for nothing but the guarantee that the max energy does not
    // rise, which is only worth taking once the energy is where it is going to end up.
    //
    // NOT gated with the bare passes above. Those are unguarded collapse sweeps; this one runs
    // in m_coarsen_mode, which an application can use to demand more of an operation than the
    // main loop does -- topological_offset requires BOTH criteria to be inside tolerance
    // afterwards, so coarsening can only ever trade elements for a result that is still good.
    coarsen_mesh();
}

std::tuple<double, double> TriOptimizerMesh::local_operations(
    const std::array<int, 4>& ops,
    bool collapse_limit_length)
{
    igl::Timer timer;

    static constexpr std::array<const char*, 4> names = {{"split", "collapse", "swap", "smooth"}};

    auto sanity_checks = [this]() {
        if (!m_params.perform_sanity_checks) return;
        logger().info("Perform sanity checks...");
        for (const Tuple& e : get_edges()) {
            const EdgeAttributes& attr = m_edge_attribute[e.eid(*this)];
            if (!attr.m_is_surface_fs) continue;
            const std::array<size_t, 2> verts{{e.vid(*this), e.switch_vertex(*this).vid(*this)}};
            if (surface_segment_is_outside(verts[0], verts[1], attr)) {
                logger().error("Edge {} is outside!", verts);
            }
        }
        for (const Tuple& t : get_faces()) {
            if (is_inverted(t)) {
                logger().error(
                    "Face {} is inverted! Vertices = {}",
                    t.fid(*this),
                    oriented_tri_vids(t));
            }
        }
        logger().info("Sanity checks done.");
    };

    sanity_checks();
    update_attributes();
    apply_sizing_mesh(false);
    size_t retry_count = 0;
    for (int i = 0; i < ops.size(); ++i) {
        if (retry_count > 0) {
            logger().info(
                "Retrying {} pass after consolidating. Retry count: {}",
                names[i],
                retry_count);
        }
        timer.start();
        m_debug_pass_name = ops[i] > 0 ? std::string(names[i]) : std::string(names[i]) + "-skipped";
        if (i == 0) {
            for (int n = 0; n < ops[i]; ++n) {
                logger().info("==splitting {}==", n);
                ++m_op_epoch; // see m_op_epoch: one epoch per split pass
                split_all_edges();
                logger().info(
                    "#V = {}, #F = {} after split",
                    get_vertices().size(),
                    get_faces().size());
            }
        } else if (i == 1) {
            for (int n = 0; n < ops[i]; ++n) {
                logger().info("==collapsing {}==", n);
                collapse_all_edges(collapse_limit_length);
                logger().info(
                    "#V = {}, #F = {} after collapse",
                    get_vertices().size(),
                    get_faces().size());
            }
        } else if (i == 2) {
            for (int n = 0; n < ops[i]; ++n) {
                logger().info("==swapping {}==", n);
                if (swap_all_edges() == 0) break;
            }
        } else if (i == 3) {
            smooth_all_vertices(size_t(ops[i]));
            if (ops[i] > 0) round_all_vertices();
        }

        // No checkpoint frame here. For split/collapse/swap the group writes its own frame just
        // below, and smooth_all_vertices() writes one per sweep, so a checkpoint after the group
        // duplicated the frame before it -- and a group with ops[i] == 0 wrote a frame of a mesh
        // nothing had touched. Measured on the 2D offset: 18 frames per phase-A iteration where
        // 6 passes ran.
        if (ops[i] > 0) {
            if (m_params.debug_output && i < 3) {
                // no need to print debug output for smoothing, since it prints already internally
                write_smoothing_debug_output(fmt::format("debug_{}", m_debug_print_counter++));
            }
            const auto [max_metric, avg_metric] = optimization_quality_stats();
            logger().info("{} max energy = {:.6} avg = {:.6}", names[i], max_metric, avg_metric);
            sanity_checks();
            update_attributes();
            apply_sizing_mesh(false);
        }

        // A pass that ran out of preallocated slots abandoned operations for want of storage.
        // Consolidating both reclaims the slots removed elements still hold -- the counter only
        // advances during a pass, so churn alone can exhaust it -- and re-derives the storage
        // from the real element count, which grows it by m_preallocation_factor when there is
        // no churn left to reclaim.
        //
        // Consolidate renumbers, so the abandoned operations' tuples are gone; the group is
        // re-run instead, which re-collects them against the enlarged storage. Every retry
        // grows the storage by the factor, so the chain makes progress and terminates.
        if (slots_exhausted()) {
            const size_t live_before = tri_capacity();
            const size_t store_before = tri_storage_capacity();
            consolidate_mesh();
            clear_slots_exhausted();
            logger().info(
                "{} pass exhausted its preallocated slots: {} of {} faces reclaimed as "
                "churn, storage {} -> {}",
                names[i],
                live_before - tri_capacity(),
                live_before,
                store_before,
                tri_storage_capacity());
            --i; // retry the same operation after consolidating
            ++retry_count;
        } else {
            retry_count = 0;
        }
    }

    const auto stats = optimization_quality_stats();
    logger().info("max energy = {:.6}", std::get<0>(stats));
    logger().info("avg energy = {:.6}", std::get<1>(stats));
    logger().info("time = {:.4}s", timer.getElapsedTimeInSec());
    return stats;
}

namespace {

auto renew_swap_neighbors = [](const TriOptimizerMesh& m, auto op, auto& tris) {
    using Tuple = TriMesh::Tuple;
    std::vector<Tuple> edges;
    for (const auto& t : tris) {
        for (auto j = 0; j < 3; j++) {
            edges.push_back(m.tuple_from_edge(t.fid(m), j));
        }
    }
    unique_edge_tuples(m, edges);

    std::vector<std::pair<std::string, Tuple>> optup;
    optup.reserve(edges.size());
    for (const Tuple& e : edges) {
        optup.emplace_back(op, e);
    }
    return optup;
};

} // namespace

size_t TriOptimizerMesh::swap_all_edges()
{
    igl::Timer timer;
    timer.start();
    auto collect_all_ops = parallel_collect_edge_ops(
        *this,
        NUM_THREADS,
        [](TriOptimizerMesh&, const Tuple& e, auto& out) { out.emplace_back("edge_swap", e); });
    logger().info("#E = {}", collect_all_ops.size());
    logger().info("edge swap prepare time: {:.4}s", timer.getElapsedTimeInSec());

    size_t total_success = 0;
    // As 3D's (TetOptimizerMesh::swap_all_edges_32()): every edge is tried, longest first, and
    // the acceptance rule alone decides (swap_edge_after(): swap_quality_allowed(), strictly
    // lower). Until 2026-11-12 the pass ordered the edges by their flip's gain in max AMIPS and
    // dropped any flip whose gain was not above 1e-5, a threshold with no recorded reason (it came
    // with the 2D image simulation, 2026-02). The gain order also kept a flip that a derived
    // class's own rule accepts but max AMIPS does not (topological_offset's energy) from ever
    // reaching that rule.
    run_pass(*this, PassLock::EdgeRing, "", [&](auto& executor, auto& mesh) {
        executor.renew_neighbor_tuples = renew_swap_neighbors;
        executor.priority = [](const TriOptimizerMesh& m, std::string, const Tuple& e) {
            return m.get_length2(e);
        };
        total_success = run_localized_to_convergence(mesh, executor, std::move(collect_all_ops));
    });

    return total_success;
}

bool TriOptimizerMesh::swap_edge_before(const Tuple& t)
{
    if (is_edge_on_surface(t)) {
        return false;
    }

    auto& cache = swap_cache.local();
    cache.changed_edges.clear();
    cache.changed_covers.clear();
    const auto incident_faces = get_incident_fids_for_edge(t);
    cache.face_tags = m_face_attribute[incident_faces[0]].tags;

    cache.max_energy = -1.;
    for (const size_t fid : incident_faces) {
        cache.max_energy = std::max(m_face_attribute[fid].m_quality, cache.max_energy);
    }

    const simplex::Edge edge = simplex_from_edge(t);
    for (const size_t fid : incident_faces) {
        for (int j = 0; j < 3; j++) {
            const Tuple tup = tuple_from_edge(fid, j);
            const simplex::Edge e = simplex_from_edge(tup);
            if (e != edge) {
                cache.changed_edges.try_emplace(e, m_edge_attribute[tup.eid(*this)]);
                if (m_cover_input)
                    cache.changed_covers.emplace_back(e, m_edge_cover.at(tup.eid(*this)));
            }
        }
    }
    return true;
}

bool TriOptimizerMesh::swap_edge_after(const Tuple& t)
{
    auto& cache = swap_cache.local();
    const auto incident_faces = get_incident_fids_for_edge(t);

    double max_energy = -1.;
    for (const size_t fid : incident_faces) {
        if (is_inverted(fid)) {
            return false;
        }
        const double q = get_quality(fid);
        m_face_attribute[fid].m_quality = q;
        m_face_attribute[fid].tags = cache.face_tags;
        max_energy = std::max(q, max_energy);
    }
    // 2D has no surface flip: swap_edge_before() refuses a surface edge outright, so the flag
    // is always false here. See the hook's declaration.
    if (!swap_quality_allowed(max_energy, cache.max_energy, /*is_surface_flip=*/false)) {
        return false;
    }

    for (const auto& [e, e_attrs] : cache.changed_edges) {
        const auto [_, eid] = tuple_from_edge(e.vertices());
        m_edge_attribute[eid] = e_attrs;
    }
    m_edge_attribute[t.eid(*this)].reset();
    if (m_cover_input) {
        for (const auto& [e, points] : cache.changed_covers)
            set_edge_cover(std::get<1>(tuple_from_edge(e.vertices())), points);
        set_edge_cover(t.eid(*this), {});
    }
    return true;
}

void TriOptimizerMesh::gradation_smooth_sizing(double grade, const std::vector<size_t>& seeds)
{
    utils::gradation_smooth_sizing(
        grade,
        seeds,
        [this](size_t v) -> double& { return m_vertex_attribute[v].m_sizing_scalar; },
        [this](size_t v) { return get_one_ring_vids_for_vertex_duplicate(v); });
}

void TriOptimizerMesh::partition_mesh()
{
    auto m_vertex_partition_id = partition_TriMesh(*this, NUM_THREADS);
    for (size_t i = 0; i < m_vertex_partition_id.size(); i++) {
        m_vertex_attribute[i].partition_id = m_vertex_partition_id[i];
    }
}

void TriOptimizerMesh::partition_mesh_morton()
{
    if (NUM_THREADS == 0) {
        return;
    }
    logger().info("Number of parts: {} by morton", NUM_THREADS);

    // The shared partitioner is 3D; a zero z leaves the bounding box, the scale and the
    // Morton code exactly where a 2D-specific version would put them.
    std::vector<size_t> partition_id;
    wmtk::partition_vertex_morton(
        vert_capacity(),
        [this](size_t i) {
            const Vector2d& p = m_vertex_attribute[i].m_posf;
            return Eigen::Vector3d(p[0], p[1], 0);
        },
        NUM_THREADS,
        partition_id);

    for (size_t i = 0; i < partition_id.size(); i++) {
        m_vertex_attribute[i].partition_id = partition_id[i];
    }
}

double TriOptimizerMesh::get_length2(const Tuple& l) const
{
    auto& m = *this;
    auto& v1 = l;
    auto v2 = l.switch_vertex(m);
    double length =
        (m.m_vertex_attribute[v1.vid(m)].m_posf - m.m_vertex_attribute[v2.vid(m)].m_posf)
            .squaredNorm();
    return length;
}

std::tuple<double, double> TriOptimizerMesh::get_max_avg_energy()
{
    double max_energy = -1.;
    double avg_energy = 0.;
    auto cnt = 0;

    for (int i = 0; i < tri_capacity(); i++) {
        const Tuple tup = tuple_from_tri(i);
        if (!tup.is_valid(*this)) {
            continue;
        }
        const double q = m_face_attribute[tup.fid(*this)].m_quality;
        max_energy = std::max(max_energy, q);
        avg_energy += q;
        cnt++;
    }

    avg_energy /= cnt;

    return std::make_tuple(max_energy, avg_energy);
}

bool TriOptimizerMesh::is_inverted_f(const Tuple& loc) const
{
    return is_inverted_f(loc.fid(*this));
}

bool TriOptimizerMesh::is_inverted_f(const size_t fid) const
{
    auto vs = oriented_tri_vids(fid);

    wmtk::utils::predicates::exactinit();
    auto res = wmtk::utils::predicates::orient2d(
        m_vertex_attribute[vs[0]].m_posf,
        m_vertex_attribute[vs[1]].m_posf,
        m_vertex_attribute[vs[2]].m_posf);
    if (res == wmtk::utils::predicates::Orientation::POSITIVE) {
        return false;
    }
    return true;
}

bool TriOptimizerMesh::is_inverted(const std::array<size_t, 3>& vs) const
{
    if (m_vertex_attribute[vs[0]].m_is_rounded && m_vertex_attribute[vs[1]].m_is_rounded &&
        m_vertex_attribute[vs[2]].m_is_rounded) {
        wmtk::utils::predicates::exactinit();
        auto res = wmtk::utils::predicates::orient2d(
            m_vertex_attribute[vs[0]].m_posf,
            m_vertex_attribute[vs[1]].m_posf,
            m_vertex_attribute[vs[2]].m_posf);
        if (res == wmtk::utils::predicates::Orientation::POSITIVE) {
            return false;
        }
        return true;
    } else {
        const Vector2r v0 = m_vertex_attribute[vs[0]].pos();
        const Vector2r v1 = m_vertex_attribute[vs[1]].pos();
        const Vector2r v2 = m_vertex_attribute[vs[2]].pos();
        const Vector2r a = v1 - v0;
        const Vector2r b = v2 - v0;
        Rational res = a.x() * b.y() - a.y() * b.x();
        if (res > 0) {
            return false;
        } else {
            return true;
        }
    }
}

bool TriOptimizerMesh::is_inverted(const Tuple& loc) const
{
    auto vs = oriented_tri_vids(loc);
    return is_inverted(vs);
}

bool TriOptimizerMesh::is_inverted(const size_t fid) const
{
    auto vs = oriented_tri_vids(fid);
    return is_inverted(vs);
}

std::vector<size_t> TriOptimizerMesh::all_vertex_ids() const
{
    const std::vector<Tuple> vs = get_vertices();
    std::vector<size_t> ids;
    ids.reserve(vs.size());
    for (const Tuple& v : vs) {
        ids.push_back(v.vid(*this));
    }
    return ids;
}

bool TriOptimizerMesh::round(const Tuple& v)
{
    size_t i = v.vid(*this);
    if (m_vertex_attribute[i].m_is_rounded) {
        return true;
    }
    // Rounding writes the vertex, which a dry run must not do (other threads are reading it).
    // Answer optimistically: a dry run that passes only means "worth attempting", and the real
    // attempt rounds, or finds it cannot, for itself.
    if (dry_run()) return true;

    const auto old_exact = m_vertex_attribute[i].m_exact;
    m_vertex_attribute[i].set_pos_to_posf();
    auto conn_tets = get_one_ring_tris_for_vertex(v);
    // Set before the loop so is_inverted takes the float path: the question being asked is
    // exactly whether the ROUNDED position keeps every incident face valid.
    m_vertex_attribute[i].m_is_rounded = true;
    for (const Tuple& tet : conn_tets) {
        if (is_inverted(tet)) {
            m_vertex_attribute[i].m_is_rounded = false;
            m_vertex_attribute[i].m_exact = old_exact;
            return false;
        }
    }
    // Width zero: rounding moves the vertex, and its double may be off the input it is held to
    // (vertex_kept_exact()). An eps envelope absorbs the rounding step.
    if (m_params.zero_width_envelope && !held_at_vertex(i)) {
        m_vertex_attribute[i].m_is_rounded = false;
        m_vertex_attribute[i].m_exact = old_exact;
        return false;
    }

    return true;
}

double TriOptimizerMesh::get_quality(const std::array<size_t, 3>& vs) const
{
    std::array<Vector2d, 3> ps;
    for (size_t k = 0; k < 3; k++) {
        ps[k] = m_vertex_attribute[vs[k]].m_posf;
    }
    double energy = -1.;
    {
        std::array<double, 6> T;
        for (size_t k = 0; k < 3; k++)
            for (size_t j = 0; j < 2; j++) {
                T[k * 2 + j] = ps[k][j];
            }
        energy = AMIPS2D_energy(T);
    }
    if (std::isinf(energy) || std::isnan(energy) || energy < 2 - 1e-3) {
        return MAX_ENERGY;
    }
    return energy;
}

double TriOptimizerMesh::get_quality(const Tuple& loc) const
{
    auto its = oriented_tri_vids(loc);
    return get_quality(its);
}

double TriOptimizerMesh::get_quality(const size_t fid) const
{
    auto its = oriented_tri_vids(fid);
    return get_quality(its);
}

std::vector<std::array<size_t, 2>> TriOptimizerMesh::oriented_tracked_edges() const
{
    std::vector<std::array<size_t, 2>> res;
    for (const Tuple& e : get_edges()) {
        const auto& attr = m_edge_attribute[e.eid(*this)];
        const int o = attr.orientation();
        if (!attr.m_is_surface_fs || o == 0) continue;
        size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
        if (a > b) std::swap(a, b);
        if (o < 0) std::swap(a, b);
        for (int k = 0; k < std::abs(o); ++k) res.push_back({{a, b}});
    }
    return res;
}

std::vector<std::pair<size_t, int>> TriOptimizerMesh::tracked_curve_boundary() const
{
    std::map<size_t, int> sum;
    for (const auto& e : oriented_tracked_edges()) {
        sum[e[1]] += 1;
        sum[e[0]] -= 1;
    }
    std::vector<std::pair<size_t, int>> res;
    for (const auto& [v, s] : sum) {
        if (s != 0) res.emplace_back(v, s);
    }
    return res;
}

std::vector<std::array<size_t, 2>> TriOptimizerMesh::get_edges_by_condition(
    std::function<bool(const EdgeAttributes&)> cond) const
{
    std::vector<std::array<size_t, 2>> res;
    for (const Tuple& e : get_edges()) {
        size_t eid = e.eid(*this);
        if (cond(m_edge_attribute[eid])) {
            res.push_back({{e.vid(*this), e.switch_vertex(*this).vid(*this)}});
        }
    }
    return res;
}

bool TriOptimizerMesh::is_edge_on_surface(const Tuple& loc) const
{
    const auto vs = get_edge_vids(loc);
    if (!m_vertex_attribute.at(vs[0]).m_is_on_surface ||
        !m_vertex_attribute.at(vs[1]).m_is_on_surface) {
        return false;
    }

    const size_t eid = loc.eid(*this);
    return m_edge_attribute[eid].m_is_surface_fs;
}
void TriOptimizerMesh::record_curve_history(
    const std::string& metadata,
    const CurveSources& sources)
{
    m_recorded_curves = start_curve_history([this](size_t v) {
        const Vector2d& p = m_vertex_attribute.at(v).m_posf;
        return Eigen::Vector3d(p[0], p[1], 0);
    });
    // The low part of a vertex not rounded yet: its exact position minus m_posf, rounded.
    m_recorded_curves->set_low([this](size_t v) {
        const auto& a = m_vertex_attribute.at(v);
        Eigen::Vector3d lo = Eigen::Vector3d::Zero();
        if (!a.m_exact.stored()) return lo;
        const Vector2r p = a.pos();
        for (int k = 0; k < 2; ++k) lo[k] = (p[k] - Rational(a.m_posf[k])).to_double();
        return lo;
    });
    m_recorded_curves->history().metadata = metadata;
    m_recorded_curve_sources.clear();
    if (sources.empty()) return;
    const auto& h = m_recorded_curves->history();
    const std::vector<uint64_t> mesh_of = m_recorded_curves->mesh_vertex_ids();
    m_recorded_curve_sources.resize(h.faces.size());
    size_t missing = 0;
    for (size_t f = 0; f < h.faces.size(); ++f) {
        const size_t a = size_t(std::min(mesh_of[h.faces[f][0]], mesh_of[h.faces[f][1]]));
        const size_t b = size_t(std::max(mesh_of[h.faces[f][0]], mesh_of[h.faces[f][1]]));
        const auto it = sources.find({{a, b}});
        if (it == sources.end()) {
            ++missing;
            continue;
        }
        m_recorded_curve_sources[f] = it->second;
    }
    if (missing > 0) {
        logger().warn("curve history: {} tracked edges lie on no input segment known", missing);
    }
}

std::optional<history::CurveHistory> TriOptimizerMesh::finish_curve_history(
    const history::CurveHistory* input)
{
    if (!m_recorded_curves) return std::nullopt;
    // output_vertex_ids are the mesh's vertex ids, which are the output's rows only once the mesh
    // is consolidated: with a slot left by a removed vertex, they would name the wrong vertices.
    if (get_vertices().size() != vert_capacity()) {
        log_and_throw_error(
            "curve history: the mesh has {} vertex slots for {} vertices; consolidate it before "
            "finishing the history, whose output ids are its vertex rows",
            vert_capacity(),
            get_vertices().size());
    }
    if (const size_t drift = resync_curve_history(tracked_edges())) {
        logger().warn("curve history: {} tracked edges changed outside the operations", drift);
    }
    std::vector<std::array<size_t, 1>> points;
    for (const size_t v : tracked_feature_points()) points.push_back({{v}});
    if (m_recorded_curves->features() != points) {
        logger().warn(
            "curve history: the feature points the history carried ({}) are not the mesh's ({})",
            m_recorded_curves->features().size(),
            points.size());
    }
    stop_curve_history();
    m_recorded_curves->history().output_vertex_ids = m_recorded_curves->mesh_vertex_ids();
    const auto st = m_recorded_curves->stats();
    logger().info(
        "curve history: {} edits -- {} splits, {} collapses ({} welding two curve vertices), {} "
        "moves; {} changes recorded as they are",
        m_recorded_curves->history().edits.size(),
        st.split,
        st.collapse,
        st.weld,
        st.move,
        st.replaced);
    if (st.unknown > 0) logger().error("curve history: lost track of {} segments", st.unknown);
    history::CurveHistory h;
    if (input != nullptr) {
        h = *input;
        history::append_embedded(h, m_recorded_curves->history(), m_recorded_curve_sources);
        h.metadata = m_recorded_curves->history().metadata;
        h.output_vertex_ids = m_recorded_curves->history().output_vertex_ids;
    } else {
        h = std::move(m_recorded_curves->history());
    }
    m_recorded_curves.reset();
    m_recorded_curve_sources.clear();
    return h;
}

std::vector<size_t> TriOptimizerMesh::tracked_feature_points() const
{
    std::vector<size_t> out;
    if (!m_track_feature_points) return out;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        if (m_feature_point_attribute.at(vid).m_feature_point_id != NO_FEATURE_POINT) {
            out.push_back(vid);
        }
    }
    return out;
}

size_t TriOptimizerMesh::substructure_order_of_vertex(const size_t vid) const
{
    // Two anchors, or an anchor and a curve, never merge under the condition. Until 2026-11 a
    // free point was order 0, and a collapse merged it into another free point or a curve's end
    // in its ball (free-points-stay-apart-under-preserve-topology).
    if (m_track_feature_points &&
        m_feature_point_attribute[vid].m_feature_point_id != NO_FEATURE_POINT) {
        return 2;
    }
    return get_order_of_vertex(vid);
}

bool TriOptimizerMesh::is_edge_on_surface(const std::array<size_t, 2>& vids) const
{
    if (!m_vertex_attribute.at(vids[0]).m_is_on_surface ||
        !m_vertex_attribute.at(vids[1]).m_is_on_surface) {
        return false;
    }

    const auto [_, eid] = tuple_from_edge(vids);
    return m_edge_attribute[eid].m_is_surface_fs;
}
bool TriOptimizerMesh::is_edge_on_bbox(const Tuple& loc) const
{
    const auto vs = get_edge_vids(loc);
    if (m_vertex_attribute.at(vs[0]).on_bbox_faces.empty() ||
        m_vertex_attribute.at(vs[1]).on_bbox_faces.empty()) {
        return false;
    }

    const size_t eid = loc.eid(*this);
    return m_edge_attribute[eid].m_is_bbox_fs >= 0;
}

bool TriOptimizerMesh::is_edge_on_bbox(const std::array<size_t, 2>& vids) const
{
    if (m_vertex_attribute.at(vids[0]).on_bbox_faces.empty() ||
        m_vertex_attribute.at(vids[1]).on_bbox_faces.empty()) {
        return false;
    }
    const auto [_, eid] = tuple_from_edge(vids);
    return m_edge_attribute[eid].m_is_bbox_fs >= 0;
}

void TriOptimizerMesh::set_input_curve_points(
    const MatrixXd& V,
    const MatrixXi& E,
    const std::vector<LabelIds>& E_labels)
{
    if (!E_labels.empty() && E_labels.size() != size_t(E.rows())) {
        log_and_throw_error("{} input curve segments and {} label sets", E.rows(), E_labels.size());
    }
    // Vertices merged by exact position, so curves of different inputs meet, and each segment
    // counted once, with the labels of every copy.
    std::map<std::array<double, 2>, size_t> id_of;
    std::vector<Vector2d> P;
    const auto id = [&](const Eigen::Index v) {
        const Vector2d p = V.row(v).head<2>().transpose();
        const auto [it, added] = id_of.emplace(std::array<double, 2>{{p[0], p[1]}}, P.size());
        if (added) P.push_back(p);
        return it->second;
    };
    std::map<std::array<size_t, 2>, LabelIds> segments;
    for (Eigen::Index i = 0; i < E.rows(); ++i) {
        const size_t a = id(E(i, 0)), b = id(E(i, 1));
        if (a == b) continue;
        LabelIds& labels = segments[{{std::min(a, b), std::max(a, b)}}];
        if (!E_labels.empty()) labels.merge(E_labels[i]);
    }
    std::vector<std::vector<LabelIds>> at(P.size());
    for (const auto& [s, labels] : segments) {
        at[s[0]].push_back(labels);
        at[s[1]].push_back(labels);
    }
    // As anchor_feature_points() reads the tracked curves: where one input's curve ends, or the
    // application's count rule holds.
    std::vector<Vector2d> points;
    for (size_t i = 0; i < P.size(); ++i) {
        const size_t valence = at[i].size();
        if (valence == 0) continue;
        if (some_label_on_one(at[i]) || (valence != 2 && holds_order2_vertex(valence))) {
            points.push_back(P[i]);
        }
    }
    logger().info("input's own curves: {} curve ends and junctions", points.size());
    m_input_curve_points = std::move(points);
}

void TriOptimizerMesh::set_reference_points(const MatrixXd& P, const std::vector<LabelIds>& labels)
{
    assert(labels.size() == size_t(P.rows()));
    ReferencePoints ref;
    for (Eigen::Index i = 0; i < P.rows(); ++i) ref.V.emplace_back(P(i, 0), P(i, 1));
    ref.labels = labels;
    logger().info("reference: {} input points", ref.V.size());
    m_reference_points = std::move(ref);
}

bool TriOptimizerMesh::edge_holds(const Tuple& e, const int label) const
{
    return label < 0 || m_edge_attribute.at(e.eid(*this)).labels().contains(LabelId(label));
}

std::pair<double, double> TriOptimizerMesh::cover_input(
    const std::vector<Vector2d>& V,
    const std::vector<Vector2i>& E,
    const std::vector<LabelIds>& E_labels,
    const double eps)
{
    throw_if_in_operation_pass("cover_input");
    if (!m_cover_input) {
        m_edge_attr_group.add(&m_edge_cover);
        m_edge_cover.resize(m_edge_attribute.size());
    }
    m_cover_input = true;
    for (size_t e = 0; e < m_edge_cover.size(); ++e) set_edge_cover(e, {});
    std::vector<utils::InputCover<2>::Segment> input;
    m_cover_labels.clear();
    const auto add = [&](const Vector2i& e, const int label) {
        input.push_back({{V[e[0]], V[e[1]]}});
        m_cover_labels.push_back(label);
    };
    for (size_t i = 0; i < E.size(); ++i) {
        if (E_labels.size() != E.size() || E_labels[i].none())
            add(E[i], -1);
        else
            for (const LabelId l : E_labels[i]) add(E[i], int(l));
    }
    m_input_cover = utils::InputCover<2>(std::move(input), eps);

    std::vector<Vector2d> P(vert_capacity());
    for (size_t v = 0; v < P.size(); ++v) P[v] = m_vertex_attribute[v].m_posf;
    std::vector<Tuple> edges;
    std::vector<Vector2i> S;
    for (const Tuple& e : get_edges()) {
        if (!m_edge_attribute[e.eid(*this)].m_is_surface_fs) continue;
        edges.push_back(e);
        S.emplace_back(int(e.vid(*this)), int(e.switch_vertex(*this).vid(*this)));
    }
    double held = 0, not_held = 0;
    if (S.empty()) {
        for (const auto& [a, b] : m_input_cover.input()) not_held += (b - a).norm();
    } else {
        Envelope tracked(false);
        tracked.init(P, S, eps);
        std::vector<int64_t> nearby;
        std::vector<utils::InputCover<2>::Holder> at;
        std::vector<std::pair<size_t, utils::InputCover<2>::Piece>> out;
        const Vector2d reach = Vector2d::Constant(1.0001 * eps);
        for (uint32_t i = 0; i < m_input_cover.input().size(); ++i) {
            const auto& [a, b] = m_input_cover.input()[i];
            tracked.primitives_in_box(
                Vector2d(a.cwiseMin(b) - reach),
                Vector2d(a.cwiseMax(b) + reach),
                nearby);
            at.clear();
            for (const int64_t s : nearby) at.push_back({{P[S[s][0]], P[S[s][1]]}});
            const auto own_input = [&](const uint32_t, const size_t k) {
                return edge_holds(edges[nearby[k]], m_cover_labels[i]);
            };
            CoverList whole{{i, 0, 1}};
            const double lost = m_input_cover.hand_over(whole, at, own_input, out, false);
            const double l = (b - a).norm();
            held += (1 - lost) * l;
            not_held += lost * l;
            for (const auto& [k, p] : out) m_edge_cover[edges[nearby[k]].eid(*this)].push_back(p);
        }
    }
    logger().info(
        "input held near the output: {:.6} of its length within {:.6}; {:.6} farther already, not "
        "held",
        held,
        eps,
        not_held);
    m_cover_length = held;
    return {held, not_held};
}

void TriOptimizerMesh::report_covered_input() const
{
    if (!m_cover_input) return;
    const auto [length, worst] = covered_input();
    // The slack hand_over() takes as rounding, once per time a stretch is handed on.
    const bool kept = length >= (1 - 1e-3) * m_cover_length && worst < 1.01;
    logger().log(
        kept ? spdlog::level::info : spdlog::level::warn,
        "input held near the output: {:.6} of {:.6}, the farthest {:.4} eps from it",
        length,
        m_cover_length,
        worst);
}

bool TriOptimizerMesh::hand_over_cover(
    const size_t vid,
    CoverList& pieces,
    std::vector<std::pair<size_t, CoverList>>* kept,
    const bool refuse)
{
    if (pieces.empty()) return true;
    std::vector<Tuple> edges; // the tracked segments at vid
    std::vector<utils::InputCover<2>::Holder> at;
    const simplex::SimplexCollection surf =
        get_surface_edges_for_vertex(vid); // named: edges() is a reference
    for (const simplex::Edge& e : surf.edges()) {
        const auto& vs = e.vertices();
        edges.push_back(std::get<0>(tuple_from_edge(vs)));
        at.push_back({{m_vertex_attribute.at(vs[0]).m_posf, m_vertex_attribute.at(vs[1]).m_posf}});
    }
    const auto own_input = [&](const uint32_t s, const size_t k) {
        // A split, which refuses nothing, hands to the halves of the edge that held.
        return !refuse || edge_holds(edges[k], m_cover_labels[s]);
    };
    thread_local std::vector<std::pair<size_t, utils::InputCover<2>::Piece>> out;
    if (m_input_cover.hand_over(pieces, at, own_input, out, refuse) > 0 && refuse) return false;
    if (kept) {
        for (auto& [eid, pieces_kept] : *kept) m_edge_cover[eid] = std::move(pieces_kept);
    }
    for (const auto& [k, p] : out) m_edge_cover[edges[k].eid(*this)].push_back(p);
    return true;
}

std::pair<double, double> TriOptimizerMesh::covered_input() const
{
    double length = 0, worst = 0;
    if (!m_cover_input) return {0, 0};
    for (const Tuple& e : get_edges()) {
        const size_t eid = e.eid(*this);
        if (!m_edge_attribute.at(eid).m_is_surface_fs) continue;
        const utils::InputCover<2>::Holder s = {
            {m_vertex_attribute.at(e.vid(*this)).m_posf,
             m_vertex_attribute.at(e.switch_vertex(*this).vid(*this)).m_posf}};
        for (const auto& p : m_edge_cover.at(eid)) {
            if (!edge_holds(e, m_cover_labels[p.segment])) continue;
            const auto& [a, b] = m_input_cover.input()[p.segment];
            length += (p.t1 - p.t0) * (b - a).norm();
            for (const double t : {p.t0, p.t1})
                worst = std::max(worst, utils::InputCover<2>::distance2(a + t * (b - a), s));
        }
    }
    return {length, std::sqrt(worst) / m_input_cover.eps()};
}

bool TriOptimizerMesh::smoothing_covers_input(const size_t vid)
{
    if (!m_cover_input || !m_vertex_attribute.at(vid).m_is_on_surface) return true;
    CoverList pieces;
    std::vector<std::pair<size_t, CoverList>> kept; // those that lose some
    const simplex::SimplexCollection surf =
        get_surface_edges_for_vertex(vid); // named: edges() is a reference
    for (const simplex::Edge& e : surf.edges()) {
        const auto& vs = e.vertices();
        const size_t eid = std::get<1>(tuple_from_edge(vs));
        const utils::InputCover<2>::Holder s = {
            {m_vertex_attribute.at(vs[0]).m_posf, m_vertex_attribute.at(vs[1]).m_posf}};
        CoverList keeps;
        for (const auto& p : m_edge_cover.at(eid)) {
            (m_input_cover.holds(s, p) ? keeps : pieces).push_back(p);
        }
        if (keeps.size() < m_edge_cover.at(eid).size()) kept.emplace_back(eid, std::move(keeps));
    }
    return hand_over_cover(vid, pieces, &kept);
}

bool TriOptimizerMesh::anchor_feature_point(const size_t vid, const double radius)
{
    return anchor_feature_point(vid, radius, m_vertex_attribute[vid].m_posf);
}

bool TriOptimizerMesh::anchor_feature_point(
    const size_t vid,
    const double radius_given,
    const Vector2d& centre)
{
    assert(m_track_feature_points);
    // Width zero holds a point exactly: the ball is its centre (feature_point_ball_contains()).
    const double radius = m_params.zero_width_envelope ? 0. : radius_given;
    size_t& f = m_feature_point_attribute[vid].m_feature_point_id;
    if (f != NO_FEATURE_POINT) {
        m_feature_point_radius[f] = std::min(m_feature_point_radius[f], radius);
        return false;
    }
    f = m_feature_points.size();
    m_feature_points.push_back(centre);
    m_feature_point_radius.push_back(radius);
    return true;
}

size_t TriOptimizerMesh::anchor_feature_points(
    const std::vector<size_t>& input_point_vids,
    const double order2_radius,
    const double feature_radius)
{
    // {vertex, radius, centre}: the order-2 vertices first, then the input points.
    std::vector<std::tuple<size_t, double, Vector2d>> anchors;
    size_t n_ends = 0, n_junctions = 0, n_input_ends = 0, n_free = 0;
    // With the input's own curve points (m_input_curve_points), an order-2 vertex is the
    // input's only where one of them is in its ball, which is then centred there, as in 3D; any
    // other the simplification made, and its ball is centred where it is. An input point keeps
    // its own position. The kd-tree is 3D: the points lifted to z = 0.
    std::unique_ptr<KNN> input_curve_points;
    std::vector<bool> is_input_point;
    size_t n_not_input = 0;
    if (m_input_curve_points) {
        if (!m_input_curve_points->empty()) {
            std::vector<Vector3d> lifted;
            for (const Vector2d& p : *m_input_curve_points) lifted.emplace_back(p[0], p[1], 0);
            input_curve_points = std::make_unique<KNN>(lifted);
        }
        is_input_point.assign(vert_capacity(), false);
        for (const size_t vid : input_point_vids) {
            if (vid < vert_capacity()) is_input_point[vid] = true;
        }
    }
    for (const Tuple& t : get_vertices()) {
        const size_t vid = t.vid(*this);
        // Each tracked segment's labels: one input's curve ends where a label is on exactly one
        // of them (some_label_on_one()), anchored whatever the application's count rule.
        std::vector<LabelIds> sets;
        for (const Tuple& e : get_one_ring_edges_for_vertex(vid)) {
            if (is_edge_on_surface(e)) sets.push_back(m_edge_attribute[e.eid(*this)].labels());
        }
        const size_t n_segments = sets.size();
        if (n_segments == 0) continue;
        const bool input_ends = some_label_on_one(sets);
        if (n_segments == 2 && !input_ends) continue;
        if (!input_ends && !holds_order2_vertex(n_segments)) {
            ++n_free;
            continue;
        }
        ++(n_segments == 1 ? n_ends : n_segments == 2 ? n_input_ends : n_junctions);
        const Vector2d& p = m_vertex_attribute[vid].m_posf;
        if (m_input_curve_points && !is_input_point[vid]) {
            // The nearest curve point, tested as the anchor will hold it
            // (feature_point_ball_contains()).
            uint32_t nearest = 0;
            double sq = 0;
            if (input_curve_points) {
                input_curve_points->nearest_neighbor(Vector3d(p[0], p[1], 0), nearest, sq);
            }
            const double r = order2_radius;
            if (!input_curve_points ||
                (p - (*m_input_curve_points)[nearest]).squaredNorm() > r * r) {
                // A curve end the simplification made: anchored where it is, as in 3D.
                ++n_not_input;
                anchors.emplace_back(vid, order2_radius, p);
                continue;
            }
            anchors.emplace_back(vid, order2_radius, (*m_input_curve_points)[nearest]);
            continue;
        }
        anchors.emplace_back(vid, order2_radius, p);
    }
    // With the reference's points (ReferencePoints), an input point's ball is centred on the
    // nearest of them of its label in it; one with none is counted by label and refused, as in
    // 3D.
    std::map<int, size_t> n_unmatched;
    for (size_t k = 0; k < input_point_vids.size(); ++k) {
        const size_t vid = input_point_vids[k];
        if (vid >= vert_capacity()) {
            log_and_throw_error("Input point vertex id {} out of range", vid);
        }
        const Vector2d& p = m_vertex_attribute[vid].m_posf;
        if (!m_reference_points) {
            anchors.emplace_back(vid, feature_radius, p);
            continue;
        }
        const int label = k < m_input_point_labels.size() ? m_input_point_labels[k] : -1;
        const Vector2d* centre = nullptr;
        double best = feature_radius * feature_radius;
        for (size_t q = 0; q < m_reference_points->V.size(); ++q) {
            if (label < 0 || label > 0xFFFF ||
                !m_reference_points->labels[q].contains(LabelId(label))) {
                continue;
            }
            const double sq = (p - m_reference_points->V[q]).squaredNorm();
            if (sq <= best) {
                best = sq;
                centre = &m_reference_points->V[q];
            }
        }
        if (centre == nullptr) {
            ++n_unmatched[label];
            continue;
        }
        anchors.emplace_back(vid, feature_radius, *centre);
    }
    if (!n_unmatched.empty()) {
        std::vector<std::string> counts;
        for (const auto& [label, n] : n_unmatched) {
            counts.push_back(
                fmt::format(
                    "{} labelled {}",
                    n,
                    label >= 0 && size_t(label) < m_point_names.size()
                        ? m_point_names[label]
                        : "tag_" + std::to_string(label)));
        }
        log_and_throw_error(
            "envelope: received input points with no point of the reference of their label in "
            "their anchor's radius: {}. A component makes no input points, so these are not the "
            "reference's",
            fmt::join(counts, ", "));
    }
    if (m_input_curve_points) {
        logger().info(
            "feature points: {} curve ends and junctions with no curve point of the input in "
            "reach, anchored where they are",
            n_not_input);
    }
    if (anchors.empty()) return 0;

    enable_feature_point_tracking();
    size_t n_anchored = 0;
    for (const auto& [vid, r, centre] : anchors) {
        n_anchored += anchor_feature_point(vid, r, centre);
    }
    label_feature_points(input_point_vids);
    logger().info(
        "feature points: {} curve ends, {} junctions ({} more left free by the application's "
        "rule), {} where one input's curve ends, {} input points; {} anchored",
        n_ends,
        n_junctions,
        n_free,
        n_input_ends,
        input_point_vids.size(),
        n_anchored);
    return n_anchored;
}

void TriOptimizerMesh::label_feature_points(const std::vector<size_t>& input_point_vids)
{
    m_feature_point_inputs.assign(m_feature_points.size(), LabelIds{});
    if (m_input_point_labels.empty()) return;
    if (m_input_point_labels.size() != input_point_vids.size()) {
        log_and_throw_error(
            "{} input point labels for {} input points",
            m_input_point_labels.size(),
            input_point_vids.size());
    }
    for (size_t k = 0; k < input_point_vids.size(); ++k) {
        const int label = m_input_point_labels[k];
        if (label < 0 || label > 0xFFFF) continue;
        const size_t f = m_feature_point_attribute[input_point_vids[k]].m_feature_point_id;
        if (f < m_feature_point_inputs.size()) m_feature_point_inputs[f].insert(LabelId(label));
    }
}

bool TriOptimizerMesh::collapse_breaks_feature_point(const size_t v1_id, const size_t v2_id) const
{
    if (!m_track_feature_points) {
        return false;
    }
    // v1 disappears into v2, and v2 does not move. So the question is only whether the
    // feature v1 stood for is still represented afterwards, by v2.
    const size_t f1 = m_feature_point_attribute[v1_id].m_feature_point_id;
    if (f1 == NO_FEATURE_POINT) {
        return false;
    }
    // Distance is the whole test. An earlier version also refused outright when v2 already
    // stood for a DIFFERENT feature, on the theory that one of the two would be lost. That
    // is wrong, and expensively so: when two anchors sit within eps of each other the
    // survivor covers both, and forbidding the merge deadlocks the mesh. On the puzzle
    // integration model it left a degenerate triangle that the collapse pass exists to
    // remove, and the max energy sat at 1e50 -- MAX_ENERGY -- for all 82 iterations instead
    // of converging to 4.99 in 3.
    //
    // Two anchors further apart than the radius are still protected, because then v2 --
    // sitting on one of them -- is more than the radius from the other and fails this test.
    // Radius zero holds the centre alone, compared exactly, which a vertex off the doubles is not.
    if (m_params.zero_width_envelope) {
        return !m_vertex_attribute[v2_id].m_is_rounded ||
               m_vertex_attribute[v2_id].m_posf != m_feature_points[f1];
    }
    const double r = m_feature_point_radius[f1];
    return (m_vertex_attribute[v2_id].m_posf - m_feature_points[f1]).squaredNorm() > r * r;
}

bool TriOptimizerMesh::feature_point_ball_contains(const size_t vid, const Vector2d& p) const
{
    if (!m_track_feature_points) {
        return true;
    }
    const size_t f = m_feature_point_attribute[vid].m_feature_point_id;
    if (f == NO_FEATURE_POINT) {
        return true;
    }
    // Radius zero (zero_width_envelope, anchor_feature_point()) holds the centre alone, compared
    // exactly: a squared distance underflows to zero short of it. Every caller asks about the
    // vertex where it now is, and one off the doubles is not at a double centre.
    if (m_params.zero_width_envelope) {
        return m_vertex_attribute[vid].m_is_rounded && p == m_feature_points[f];
    }
    // A ball, not a pin. The vertex may move anywhere within the radius of the feature it
    // stands for, which is exactly the guarantee the envelope gives everywhere else.
    const double r = m_feature_point_radius[f];
    return (p - m_feature_points[f]).squaredNorm() <= r * r;
}

std::pair<size_t, size_t> TriOptimizerMesh::feature_retention(double* worst_ratio) const
{
    if (worst_ratio) {
        *worst_ratio = 0;
    }
    if (m_feature_points.empty()) {
        return {0, 0};
    }

    // One nearest-neighbour query per feature against a kd-tree of the live vertices.
    //
    // The first version of this walked every vertex for every feature, and called
    // get_vertices() -- which BUILDS AND RETURNS A FRESH VECTOR each time -- from inside that
    // loop. On 2D model 177574 (573k triangles, thousands of features) it was 100% of the
    // process's samples and burned the entire 1800 s sweep timeout on a mesh that had already
    // converged to 19.91 and finished rounding. It turned four converged models into
    // "failures". Diagnostics do not get to cost more than the thing they measure.
    std::vector<Vector3d> pts;
    pts.reserve(vert_capacity());
    for (const Tuple& v : get_vertices()) {
        const Vector2d& p = m_vertex_attribute[v.vid(*this)].m_posf;
        pts.emplace_back(p[0], p[1], 0);
    }
    if (pts.empty()) {
        return {0, m_feature_points.size()};
    }
    const KNN knn(pts);

    size_t kept = 0;
    for (size_t f = 0; f < m_feature_points.size(); ++f) {
        const Vector2d& anchor = m_feature_points[f];
        const double r = m_feature_point_radius[f];
        uint32_t idx = 0;
        double sq = 0;
        knn.nearest_neighbor(Vector3d(anchor[0], anchor[1], 0), idx, sq);
        // Retention is geometric on purpose: the invariant is "some vertex is still within
        // the radius of this anchor", true whether or not that vertex carries the id. Ids drive the
        // per-collapse policy because they are local and cheap; counting them here would
        // under-report the legitimate merge the policy allows.
        if (sq <= r * r) {
            ++kept;
        } else if (worst_ratio) {
            // How far the nearest vertex actually is, in units of the radius -- what separates
            // an anchor that drifted just past the ball from a curve that was deleted.
            *worst_ratio = std::max(*worst_ratio, std::sqrt(sq) / r);
        }
    }
    return {kept, m_feature_points.size()};
}

std::shared_ptr<Envelope> TriOptimizerMesh::smoothing_energy_envelope(const size_t vid) const
{
    if (!m_vertex_attribute.at(vid).m_is_on_surface) return nullptr;
    if (m_input_envelopes.empty()) return m_envelope;
    // A vertex flagged on the surface with no tracked segment left (a stale flag) has no
    // inputs, and keeps the union's pull.
    LabelIds set;
    const auto& EA = std::as_const(m_edge_attribute);
    // Named, not iterated as a temporary: edges() returns a reference into the collection, which
    // a range-for over get_surface_edges_for_vertex(vid).edges() destroys before the first
    // iteration (a segfault on Linux CI, GCC 13; macOS, Apple Clang, happened to survive it).
    const simplex::SimplexCollection surf = get_surface_edges_for_vertex(vid);
    for (const simplex::Edge& e : surf.edges()) {
        set.merge(EA[std::get<1>(tuple_from_edge(e.vertices()))].labels());
    }
    if (set.none()) return m_envelope;
    return m_input_envelopes.pull(set, m_vertex_attribute[vid].m_posf);
}

void TriOptimizerMesh::init_input_envelopes(
    const std::vector<Vector2d>& V,
    const std::vector<Vector2i>& E,
    const std::vector<LabelIds>& E_sets,
    const double eps,
    const bool exact)
{
    if (!m_params.per_input_envelopes) {
        m_input_envelopes.set({}); // shared: every segment held to the union, m_envelope
        return;
    }
    // Each input from one source: its rows of (V, E) when E_sets says which and it has any,
    // else the tracked segments carrying it.
    LabelIds from_rows;
    if (E_sets.size() == E.size()) {
        for (const LabelIds& s : E_sets) from_rows.merge(s);
    }
    // The tracked segments carrying an input no row carries. Visited in place, each edge once
    // at its own slot, as init does, rather than through a list of every edge.
    std::vector<Vector2i> E_mesh;
    std::vector<LabelIds> E_mesh_sets;
    for (size_t fid = 0; fid < tri_capacity(); ++fid) {
        if (!tuple_from_tri(fid).is_valid(*this)) continue;
        for (size_t j = 0; j < 3; ++j) {
            const Tuple e = tuple_from_edge(fid, j);
            if (e.eid(*this) != 3 * fid + j) continue;
            const EdgeAttributes& attr = m_edge_attribute[3 * fid + j];
            LabelIds set = attr.labels();
            set.erase_if([&](const LabelId l) { return from_rows.contains(l); });
            if (!attr.m_is_surface_fs || set.none()) continue;
            const auto vids = get_edge_vids(e);
            E_mesh.emplace_back(int(vids[0]), int(vids[1]));
            E_mesh_sets.push_back(set);
        }
    }
    LabelIds from_mesh;
    for (const LabelIds& s : E_mesh_sets) from_mesh.merge(s);
    size_t n = 0;
    if (!from_rows.none()) n = std::max(n, size_t(*(from_rows.end() - 1)) + 1);
    if (!from_mesh.none()) n = std::max(n, size_t(*(from_mesh.end() - 1)) + 1);

    // One input's segments over its own vertices only: an envelope keeps a copy of the
    // vertices it is given.
    const auto build = [&](const LabelId bit,
                           const std::vector<Vector2i>& edges,
                           const std::vector<LabelIds>& sets,
                           const auto& position,
                           const size_t n_vertices) {
        std::vector<int> local(n_vertices, -1);
        std::vector<Vector2d> V_b;
        std::vector<Vector2i> E_b;
        for (size_t i = 0; i < edges.size(); ++i) {
            if (!sets[i].contains(bit)) continue;
            Vector2i e;
            for (int j = 0; j < 2; ++j) {
                int& l = local[edges[i][j]];
                if (l < 0) {
                    l = int(V_b.size());
                    V_b.push_back(position(edges[i][j]));
                }
                e[j] = l;
            }
            E_b.push_back(e);
        }
        auto env = make_input_envelope(exact);
        env->init(V_b, E_b, eps);
        return env;
    };
    std::vector<std::shared_ptr<Envelope>> members;
    for (size_t b = 0; b < n; ++b) {
        const LabelId bit = LabelId(b);
        if (from_rows.contains(bit)) {
            members.push_back(
                build(bit, E, E_sets, [&](int v) -> const Vector2d& { return V[v]; }, V.size()));
        } else if (from_mesh.contains(bit)) {
            members.push_back(build(
                bit,
                E_mesh,
                E_mesh_sets,
                [&](int v) -> const Vector2d& { return m_vertex_attribute[v].m_posf; },
                vert_capacity()));
        } else {
            members.push_back(nullptr); // no segment, so no tracked segment to hold
        }
    }
    m_input_envelopes.set(std::move(members));
}

std::shared_ptr<Envelope> TriOptimizerMesh::make_input_envelope(const bool exact) const
{
    if (m_params.zero_width_envelope && m_params.smoothing_mode == "penalty") {
        log_and_throw_error(
            "zero_width_envelope needs smoothing_mode \"projected\": the "
            "penalty is in units of eps, which is 0");
    }
    auto env = std::make_shared<Envelope>(exact || m_params.zero_width_envelope);
    env->zero_width = m_params.zero_width_envelope;
    return env;
}

bool TriOptimizerMesh::vertices_outside(const Envelope& env, const std::array<size_t, 2>& vids)
    const
{
    const auto& VA = m_vertex_attribute;
    if (env.zero_width && !(VA[vids[0]].m_is_rounded && VA[vids[1]].m_is_rounded)) {
        return env.is_outside_exact(
            std::array<Vector2r, 2>{{VA[vids[0]].pos(), VA[vids[1]].pos()}});
    }
    return env.is_outside(std::array<Vector2d, 2>{{VA[vids[0]].m_posf, VA[vids[1]].m_posf}});
}

bool TriOptimizerMesh::vertices_outside(const Envelope& env, const size_t vid) const
{
    const auto& v = m_vertex_attribute[vid];
    if (env.zero_width && !v.m_is_rounded) return env.is_outside_exact(v.pos());
    return env.is_outside(v.m_posf);
}

bool TriOptimizerMesh::held_at_vertex(const size_t vid) const
{
    // The tracked segments themselves, not m_is_on_surface first as 3D does: topological_offset's
    // march split leaves the flag unset on a vertex of a tracked segment, and the rounding sweep
    // then rounded it off the segment (zero-width-split-keeps-the-exact-midpoint-on-a-slanted-
    // segment-2d).
    const simplex::SimplexCollection surf = get_surface_edges_for_vertex(vid);
    for (const simplex::Edge& e : surf.edges()) {
        const auto& ev = e.vertices();
        const size_t eid = std::get<1>(tuple_from_edge(ev));
        if (surface_segment_is_outside(ev[0], ev[1], m_edge_attribute[eid])) return false;
    }
    return feature_point_ball_contains(vid, m_vertex_attribute[vid].m_posf);
}

bool TriOptimizerMesh::vertex_kept_exact(const size_t vid)
{
    auto& v = m_vertex_attribute[vid];
    if (!m_params.zero_width_envelope || v.m_is_rounded) return false;
    // Ask held_at_vertex() with the vertex at its double position, as round() would leave it.
    const auto exact = v.m_exact;
    v.set_pos_to_posf();
    v.m_is_rounded = true;
    const bool held = held_at_vertex(vid);
    v.m_is_rounded = false;
    v.m_exact = exact;
    return !held;
}

void TriOptimizerMesh::require_box_boundary(const std::string& who) const
{
    // See the declaration.
    size_t n_tracked = 0, n_free = 0;
    for (const Tuple& e : get_edges()) {
        if (e.switch_face(*this)) continue;
        const EdgeAttributes& attr = m_edge_attribute[e.eid(*this)];
        if (attr.m_is_surface_fs) {
            ++n_tracked;
        } else if (attr.m_is_bbox_fs < 0) {
            ++n_free;
        }
    }
    if (n_tracked == 0 && n_free == 0) return;
    log_and_throw_error(
        "{} tracked edges of the tagged mesh lie on its boundary, as a filtered mesh's do, and {} "
        "untracked boundary edges on no line of its bounding box: {} takes a mesh that fills its "
        "box (an output with filter \"none\"), its tracked edges inside, and holds the domain's "
        "wall by the box rule, a box's edges only; give a filtered mesh's curves to triwild as "
        "inputs",
        n_tracked,
        n_free,
        who);
}

std::string TriOptimizerMesh::label_name(const size_t bit) const
{
    return fmt::format("label bit {}", bit);
}

void TriOptimizerMesh::require_reference_edge_labels(
    const std::vector<LabelIds>& reference_labels) const
{
    LabelIds held, given;
    for (const Tuple& e : get_edges()) {
        const EdgeAttributes& attr = m_edge_attribute[e.eid(*this)];
        if (attr.m_is_surface_fs) held.merge(attr.labels());
    }
    for (const LabelIds& s : reference_labels) given.merge(s);
    LabelIds missing = held;
    missing.erase_if([&](const LabelId l) { return given.contains(l); });
    if (missing.none()) return;
    std::string names;
    for (const LabelId b : missing) names += (names.empty() ? "" : ", ") + label_name(b);
    log_and_throw_error(
        "envelope: no segment of it is labelled {}, which this mesh's edges carry; an envelope "
        "must carry every label of the mesh it comes with",
        names);
}

void TriOptimizerMesh::check_reference_containment() const
{
    // Per label bit, the held edges outside its envelope; an edge outside any of its labels' is
    // one edge outside. Each member asked on its own: inside their intersection is inside each.
    std::vector<size_t> outside; // per label id, grown to the highest counted
    size_t n = 0;
    for (const Tuple& e : get_edges()) {
        const EdgeAttributes& attr = m_edge_attribute[e.eid(*this)];
        if (!attr.m_is_surface_fs) continue;
        const auto vids = get_edge_vids(e);
        const std::array<Vector2d, 2> segment = {
            {m_vertex_attribute[vids[0]].m_posf, m_vertex_attribute[vids[1]].m_posf}};
        bool out = false;
        for (const LabelId b : attr.labels()) {
            const Envelope* env = m_input_envelopes.empty()      ? m_envelope.get()
                                  : b < m_input_envelopes.size() ? m_input_envelopes.member(b).get()
                                                                 : nullptr;
            if (env && !env->is_outside(segment)) continue;
            if (outside.size() <= b) outside.resize(size_t(b) + 1, 0);
            ++outside[b];
            out = true;
        }
        n += out;
    }
    if (n == 0) {
        logger().info(
            "envelope: every held edge received lies in the reference's envelopes of its labels "
            "(eps {:.6})",
            m_envelope_eps);
        return;
    }
    std::string counts;
    for (size_t b = 0; b < outside.size(); ++b) {
        if (outside[b] == 0) continue;
        counts += fmt::format("{}{} ({})", counts.empty() ? "" : ", ", label_name(b), outside[b]);
    }
    log_and_throw_error(
        "envelope: the mesh received does not lie in the reference at this run's eps {:.6g}: {} "
        "held edges outside the envelopes of their labels: {}. The sender held them to a wider "
        "envelope; give this run an eps at least the sender's, or no envelope",
        m_envelope_eps,
        n,
        counts);
}


double TriOptimizerMesh::long_edge_fraction() const
{
    const auto& VA = m_vertex_attribute;
    size_t total = 0, long_edges = 0;
    for (const Tuple& e : get_edges()) {
        const size_t v1 = e.vid(*this), v2 = e.switch_vertex(*this).vid(*this);
        const double s = 0.5 * (VA[v1].m_sizing_scalar + VA[v2].m_sizing_scalar);
        ++total;
        if ((VA[v1].m_posf - VA[v2].m_posf).squaredNorm() > m_params.splitting_l2 * s * s) {
            ++long_edges;
        }
    }
    return total > 0 ? double(long_edges) / total : 0;
}

bool TriOptimizerMesh::sizing_mesh_allows_stop()
{
    if (!m_sizing_mesh) return true;
    const double fraction = long_edge_fraction();
    const double prev = std::exchange(m_prev_long_edge_fraction, fraction);
    if (fraction <= m_params.sizing_mesh_long_edge_tolerance || fraction > 0.9 * prev) {
        return true;
    }
    logger().info(
        "energy target reached, but {:.1f}% of the edges are longer than 4/3 of their target "
        "(sizing mesh); continuing",
        100 * fraction);
    return false;
}

void TriOptimizerMesh::set_sizing_mesh(std::shared_ptr<const SizingMesh> sizing)
{
    m_sizing_mesh = std::move(sizing);
    apply_sizing_mesh(true);
}

void TriOptimizerMesh::apply_sizing_mesh(bool overwrite)
{
    if (!m_sizing_mesh) return;
    const auto apply = [&](size_t v) {
        if (!tuple_from_vertex(v).is_valid(*this)) return;
        auto& va = m_vertex_attribute[v];
        const double length = (*m_sizing_mesh)(va.m_posf);
        if (!(length > 0)) return; // not covered: the global length
        const double s = length / m_params.l;
        va.m_sizing_scalar = overwrite ? s : std::min(va.m_sizing_scalar, s);
    };
    if (NUM_THREADS == 0) {
        for (size_t v = 0; v < vert_capacity(); ++v) apply(v);
    } else {
        threading::parallel_for(
            threading::range(0, vert_capacity()),
            [&](const threading::range& r) {
                for (size_t v = r.begin(); v < r.end(); ++v) apply(v);
            },
            NUM_THREADS);
    }
}

double TriOptimizerMesh::coarsen_target_length(size_t v) const
{
    const double t = sizing_mesh_length(m_vertex_attribute[v].m_posf);
    return t > 0 ? t : m_params.l;
}

bool TriOptimizerMesh::collapse_leaves_long_edge(size_t v1_id, size_t v2_id) const
{
    const auto& VA = m_vertex_attribute;
    // The target length at a vertex: in the coarsening pass the one asked for, elsewhere the
    // sizing the split pass works to.
    const auto target = [&](size_t v) {
        return m_coarsen_mode ? coarsen_target_length(v) : m_params.l * VA[v].m_sizing_scalar;
    };
    // v1 goes; v2 stays where it is, with its own sizing (collapse_edge_after).
    const double t2 = target(v2_id);
    const Vector2d& p2 = VA[v2_id].m_posf;
    for (const size_t u : get_one_ring_vids_for_vertex_duplicate(v1_id)) {
        if (u == v1_id || u == v2_id) continue;
        const double t = 4. / 3. * 0.5 * (t2 + target(u));
        if ((VA[u].m_posf - p2).squaredNorm() > t * t) return true;
    }
    return false;
}

} // namespace wmtk
