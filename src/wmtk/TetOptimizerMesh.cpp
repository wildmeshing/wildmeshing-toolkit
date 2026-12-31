#include <wmtk/TetOptimizerMesh.h>
#include <wmtk/history/TrackedRecorder.hpp>
#include <wmtk/history/VolumeHistory.hpp>

#include <wmtk/utils/AMIPS.h>
#include <wmtk/utils/GeoUtils.h>
#include <wmtk/utils/PartitionMesh.h>
#include <wmtk/envelope/KNN.hpp>
#include <wmtk/optimization/SmoothVertex.hpp>
#include <wmtk/threading/dynamic_parallel_for.hpp>
#include <wmtk/threading/parallel_for.hpp>
#include <wmtk/utils/EmbedTriangles.hpp>
#include <wmtk/utils/FeatureInputs.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/RunPass.hpp>
#include <wmtk/utils/SizingField.hpp>
#include <wmtk/utils/TetraQualityUtils.hpp>
#include <wmtk/utils/VertexColoring.hpp>
#include <wmtk/utils/io.hpp>
#include <wmtk/utils/partition_utils.hpp>

// clang-format off
#include <wmtk/utils/DisableWarnings.hpp>
#include <wmtk/utils/predicates.hpp>
#include <igl/write_triangle_mesh.h>
#include <wmtk/utils/EnableWarnings.hpp>
// clang-format on

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <queue>
#include <tuple>
#include <utility>

namespace wmtk {

std::tuple<double, double> TetOptimizerMesh::optimization_quality_stats()
{
    return get_max_avg_energy();
}

std::pair<size_t, size_t> TetOptimizerMesh::refine_sizing_near_vertices(
    const std::vector<size_t>& seeds,
    int n_rings)
{
    const auto region = utils::grow_vertex_region(seeds, n_rings, [this](size_t v) {
        return get_one_ring_vids_for_vertex_adj(v);
    });
    const auto refined = utils::apply_sizing_refinement(
        region,
        m_params.stuck_refine_factor,
        m_params.stuck_refine_floor(),
        [this](size_t v) -> double& { return m_vertex_attribute[v].m_sizing_scalar; });
    gradation_smooth_sizing(m_params.stuck_refine_gradation, refined);
    return {refined.size(), region.size()};
}

bool TetOptimizerMesh::refine_extrusion_failures()
{
    const auto surface = extrusion_directions();
    if (surface.manifold_failures.empty()) return false;

    const auto [refined, region_size] = refine_sizing_near_vertices(surface.manifold_failures, 1);
    if (refined == 0) {
        logger().warn("Extrusion recovery reached the sizing floor.");
        return false;
    }
    ++m_extrusion_recovery_passes;
    logger().info(
        "Extrusion recovery pass {}: {} manifold failures, minimum margin {:.6g}, "
        "refined {} of {} vertices, {} tets",
        m_extrusion_recovery_passes,
        surface.manifold_failures.size(),
        *std::min_element(surface.margins.begin(), surface.margins.end()),
        refined,
        region_size,
        tet_size());
    return true;
}

void TetOptimizerMesh::mesh_improvement(int max_its)
{
    m_iterations_used = 0;
    m_extrusion_recovery_passes = 0;
    if (optimization_stop_at_float() && round_and_check_all_rounded()) {
        logger().info("===== All vertices are rounded. Stop. =====");
        return;
    }

    compute_vertex_partition_morton();

    if (optimization_bare_coarsen_passes()) {
        // Performing swaps after the initial collapse improves quality and convergence.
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
        TetMesh::for_each_vertex([&](auto& v) {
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
                // TetWild only. Spend a recovery pass only when the next iteration
                // can use the new sizing. The final output is checked independently.
                if (!m_params.force_extrusion_directions || it + 1 == max_its ||
                    m_extrusion_recovery_passes >= m_params.extrusion_max_refinement_passes ||
                    !refine_extrusion_failures()) {
                    break;
                }
            }
        }

        consolidate_mesh();
        logger().info("#V = {}, #T = {}", vert_capacity(), tet_capacity());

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
    // interleave: it trades cells for nothing but the guarantee that the max energy does not
    // rise, which is only worth taking once the energy is where it is going to end up.
    //
    // NOT gated with the bare passes above. Those are unguarded collapse sweeps; this one runs
    // in m_coarsen_mode, which an application can use to demand more of an operation than the
    // main loop does -- topological_offset requires BOTH criteria to be inside tolerance
    // afterwards, so coarsening can only ever trade elements for a result that is still good.
    coarsen_mesh();
    if (m_params.check_surface_folds) {
        logger().info(
            "refused {} operations that would fold the tracked surface",
            m_surface_fold_refusals.load());
    }
}

std::tuple<double, double> TetOptimizerMesh::local_operations(
    const std::array<int, 4>& ops,
    bool collapse_limit_length)
{
    igl::Timer timer;

    static constexpr std::array<const char*, 4> names = {{"split", "collapse", "swap", "smooth"}};

    auto sanity_checks = [this]() {
        if (!m_params.perform_sanity_checks) return;

        logger().info("Perform sanity checks...");
        for (const Tuple& f : get_faces()) {
            const FaceAttributes& attr = m_face_attribute[f.fid(*this)];
            if (!attr.m_is_surface_fs) continue;
            const auto verts = get_face_vids(f);
            if (surface_triangle_is_outside(verts[0], verts[1], verts[2], attr)) {
                logger().error("Face {} is outside!", verts);
            }
        }
        for (const Tuple& t : get_tets()) {
            if (is_inverted(t)) {
                logger().error(
                    "Tet {} is inverted! Vertices = {}",
                    t.tid(*this),
                    oriented_tet_vids(t));
            }
        }
        optimization_sanity_checks_extra();
        logger().info("Sanity checks done.");
    };

    sanity_checks();
    update_attributes_and_history();
    size_t retry_count = 0;
    for (int i = 0; i < int(ops.size()); ++i) {
        if (retry_count > 0) {
            logger().info(
                "Retrying {} pass after consolidating. Retry count: {}",
                names[size_t(i)],
                retry_count);
        }
        timer.start();
        m_debug_pass_name = ops[i] > 0 ? std::string(names[i]) : std::string(names[i]) + "-skipped";
        if (i == 0) {
            for (int n = 0; n < ops[i]; ++n) {
                ++m_op_epoch; // see m_op_epoch: one epoch per split pass
                logger().info("==splitting {}==", n);
                split_all_edges();
                logger().info(
                    "#V = {}, #T = {} after split",
                    get_vertices().size(),
                    get_tets().size());
            }
        } else if (i == 1) {
            for (int n = 0; n < ops[i]; ++n) {
                logger().info("==collapsing {}==", n);
                collapse_all_edges(collapse_limit_length);
                logger().info(
                    "#V = {}, #T = {} after collapse",
                    get_vertices().size(),
                    get_tets().size());
            }
        } else if (i == 2) {
            for (int n = 0; n < ops[i]; ++n) {
                logger().info("==swapping {}==", n);
                const size_t cnt_success = swap_all_edges_all() + swap_all_faces();
                if (cnt_success == 0) break;
            }
        } else {
            smooth_all_vertices(size_t(ops[i]));
            if (ops[i] > 0) round_all_vertices();
        }

        if (ops[i] > 0) {
            if (m_params.debug_output && i < 3) {
                // no need to print debug output for smoothing, since it prints already internally
                write_optimization_debug_output(fmt::format("debug_{}", m_debug_print_counter++));
            }
            const auto [max_metric, avg_metric] = optimization_quality_stats();
            logger().info(
                "{} max energy = {:.6} avg = {:.6}",
                names[size_t(i)],
                max_metric,
                avg_metric);
            if (i == 2) {
                logger().info(
                    "cnt_surface_swap (cumulative) = {} [3-2: {}, 4-4: {}, 5-6: {}]",
                    cnt_surface_swap.load(),
                    cnt_surface_swap_32.load(),
                    cnt_surface_swap_44.load(),
                    cnt_surface_swap_56.load());
            }
            sanity_checks();
            update_attributes_and_history();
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
            const size_t live_before = tet_capacity();
            const size_t store_before = tet_storage_capacity();
            consolidate_mesh();
            clear_slots_exhausted();
            logger().info(
                "{} pass exhausted its preallocated slots: {} of {} tets reclaimed as "
                "churn, storage {} -> {}",
                names[size_t(i)],
                live_before - tet_capacity(),
                live_before,
                store_before,
                tet_storage_capacity());
            --i; // retry the same operation after consolidating
            ++retry_count;
        } else {
            retry_count = 0;
        }
    }

    const auto stats = optimization_quality_stats();
    logger().info("max energy = {:.6}", std::get<0>(stats));
    logger().info("avg energy = {:.6}", std::get<1>(stats));
    logger().info("time = {:.4}s", timer.getElapsedTime());
    return stats;
}

TetOptimizerMesh::VertexAttributes::VertexAttributes(const Vector3r& p)
{
    set_pos(p);
    m_posf = to_double(p);
}

void TetOptimizerMesh::compute_vertex_partition()
{
    auto partition_id = partition_TetMesh(*this, NUM_THREADS);
    for (auto i = 0; i < vert_capacity(); i++) m_vertex_attribute[i].partition_id = partition_id[i];
}

void TetOptimizerMesh::compute_vertex_partition_morton()
{
    if (NUM_THREADS == 0) {
        return;
    }

    logger().info("Number of parts: {} by morton", NUM_THREADS);

    std::vector<size_t> partition_id;
    wmtk::partition_vertex_morton(
        vert_capacity(),
        [this](size_t i) { return m_vertex_attribute[i].m_posf; },
        NUM_THREADS,
        partition_id);

    for (size_t i = 0; i < partition_id.size(); i++) {
        m_vertex_attribute[i].partition_id = partition_id[i];
    }
}

double TetOptimizerMesh::swap_edge_44_energy(
    const std::vector<std::array<size_t, 4>>& tets,
    const int op_case)
{
    double max_energy = -1;
    for (const auto& vids : tets) {
        if (is_inverted(vids)) {
            return std::numeric_limits<double>::max();
        }
        const double e = get_quality(vids);
        max_energy = std::max(max_energy, e);
    }
    return max_energy;
}

double TetOptimizerMesh::swap_edge_56_energy(
    const std::vector<std::array<size_t, 4>>& tets,
    const int op_case)
{
    double max_energy = -1;
    for (const auto& vids : tets) {
        if (is_inverted(vids)) {
            return std::numeric_limits<double>::max();
        }
        const double e = get_quality(vids);
        max_energy = std::max(max_energy, e);
    }
    return max_energy;
}

bool TetOptimizerMesh::smooth_before(const Tuple& t)
{
    const bool r = round(t);

    const size_t vid = t.vid(*this);

    if (!m_vertex_attribute[vid].on_bbox_faces.empty()) return false;

    if (m_vertex_attribute[vid].m_is_rounded) return true;
    // try to round.
    // Note: no need to roll back.
    // A vertex kept exact on the input (zero_width_envelope) is smoothed exact: its candidate is
    // projected exactly onto the input (smooth_vertex_3d()). r is true in a dry run, before this
    // writes the vertex.
    return r || vertex_kept_exact(vid);
}

bool TetOptimizerMesh::smooth_after(const Tuple& t)
{
    optimization::SmoothVertexOptions opts;
    opts.w_amips = m_params.w_amips;
    opts.w_envelope = m_params.w_envelope;
    opts.s_amips = m_s_amips;
    opts.s_envelope = m_s_envelope;
    // Off: the balanced warm-up's line search accepts tangential slides at any configured
    // w_amips (its objective contains no small weight), producing a weight-independent
    // surface-deviation floor (~4e-5 on triwild20k_202090, flat from w=1e-3 to 1e-12) that
    // vanishes with the warm-up off, at max energy unchanged to four digits and +1.8%
    // iterations on the 53 registered configs. Tangential mobility never needed the warm-up:
    // both the tangential gradient and Hessian scale with w_amips, so Newton cancels the
    // weight and vertices slide identically at any fitting strength.
    opts.two_stage = false;
    opts.smoothing_mode = m_params.smoothing_mode == "penalty"
                              ? optimization::SmoothVertexOptions::SmoothingMode::Penalty
                              : optimization::SmoothVertexOptions::SmoothingMode::Projected;
    opts.project_line_search_steps = m_params.project_line_search_steps;
    opts.project_line_search_nested_steps = m_params.project_line_search_nested_steps;
    opts.quality_veto = m_params.smooth_quality_veto;

    return optimization::smooth_vertex_3d(
        *this,
        t,
        opts,
        m_solver.local(),
        &m_smooth_rejects,
        &m_newton);
}

void TetOptimizerMesh::smooth_all_vertices(const size_t n_iters)
{
    for (size_t i = 0; i < n_iters; ++i) {
        logger().info("==smoothing {}==", i);
        // Preserve TetWild's deterministic serial random-seed progression. The current
        // collector does not consume rand(), but keeping the state transition makes the move
        // behavior-neutral if its ordering is randomized again.
        static int rnd_seed = 0;
        srand(rnd_seed++);

        igl::Timer timer;
        timer.start();
        m_smooth_rejects.reset();
        m_newton.reset();
        std::vector<std::pair<std::string, Tuple>> collect_all_ops;
        if (m_params.skip_good_regions) {
            for (const size_t v : active_vertices()) {
                collect_all_ops.emplace_back("vertex_smooth", tuple_from_vertex(v));
            }
        } else {
            for (const Tuple& loc : get_vertices()) {
                collect_all_ops.emplace_back("vertex_smooth", loc);
            }
        }
        logger().info("vertex smoothing prepare time: {:.4}s", timer.getElapsedTime());
        logger().debug("#V = {}", collect_all_ops.size());
        if (use_colored_smoothing()) {
            smooth_vertices_colored(collect_all_ops);
        } else {
            run_pass(
                *this,
                PassLock::VertexRing,
                "vertex smoothing operation",
                [&](auto& executor, auto& mesh) { executor(mesh, std::move(collect_all_ops)); });
        }
        logger().info("\tsmooth: {}", m_smooth_rejects.to_string());
        logger().info("\tnewton, smooth_after: {}", m_newton.to_string());
        log_smoothing_pass_accounting();
        smoothing_pass_done();

        if (m_params.debug_output) {
            write_optimization_debug_output(fmt::format("debug_{}", m_debug_print_counter++));
        }
    }
}


bool TetOptimizerMesh::use_colored_smoothing() const
{
    return NUM_THREADS > 0 && m_params.colored_smoothing && !m_params.check_surface_folds &&
           !m_params.check_extrusion_directions;
}

void TetOptimizerMesh::smooth_vertices_colored(
    const std::vector<std::pair<std::string, Tuple>>& ops)
{
    igl::Timer timer;
    timer.start();

    std::vector<size_t> vids;
    vids.reserve(ops.size());
    for (const auto& op : ops) {
        vids.push_back(op.second.vid(*this));
    }
    auto classes = utils::greedy_vertex_coloring(
        vids,
        vert_capacity(),
        NUM_THREADS,
        [this](size_t vid, std::vector<size_t>& out) {
            const std::vector<size_t> ring = get_one_ring_vids_for_vertex(vid);
            out.insert(out.end(), ring.begin(), ring.end());
        });
    const double coloring_time = timer.getElapsedTime();

    // Each class runs fully in parallel: its vertices share no edge and no cell, so smoothing one
    // neither moves a vertex another reads nor writes a cell attribute another writes -- as long
    // as the hooks read everything outside the vertex's star through const access (see
    // smooth_after()), which every smooth checks (m_check_smoothing_stays_in_star). Nothing is
    // locked, and the result does not depend on which thread smooths which vertex.
    // Surface vertices first: they are the expensive ones (envelope), and starting them early
    // keeps a thread from picking one up just before a class's barrier. The order within a class
    // does not change the result -- its vertices do not interact.
    size_t n_total = 0;
    for (std::vector<size_t>& cls : classes) {
        std::stable_partition(cls.begin(), cls.end(), [this](size_t v) {
            return m_vertex_attribute.at(v).m_is_on_surface;
        });
        n_total += cls.size();
    }
    const size_t successes = utils::smooth_classes_checked(*this, classes, 16);
    const size_t failures = n_total - successes;

    logger().info("executed: {} | success / fail: {} / {}", n_total, successes, failures);
    logger().info(
        "vertex smoothing colored: {} classes, coloring {:.4}s",
        classes.size(),
        coloring_time);
    // Same wording as run_pass's line, so pass timings read the same either way.
    logger().info("vertex smoothing operation time parallel: {:.4}s", timer.getElapsedTime());
}

std::vector<size_t> TetOptimizerMesh::all_vertex_ids() const
{
    const std::vector<Tuple> vs = get_vertices();
    std::vector<size_t> ids;
    ids.reserve(vs.size());
    for (const Tuple& v : vs) {
        ids.push_back(v.vid(*this));
    }
    return ids;
}

void TetOptimizerMesh::gradation_smooth_sizing(double grade, const std::vector<size_t>& seeds)
{
    utils::gradation_smooth_sizing(
        grade,
        seeds,
        [this](size_t v) -> double& { return m_vertex_attribute[v].m_sizing_scalar; },
        [this](size_t v) { return get_one_ring_vids_for_vertex_adj(v); });
}

/////////////////////////////////////////////////////////////////////
void TetOptimizerMesh::output_faces(
    std::string file,
    std::function<bool(const FaceAttributes&)> cond)
{
    if (!m_params.output_enabled) return;
    auto outface = get_faces_by_condition(cond);
    Eigen::MatrixXd matV = Eigen::MatrixXd::Zero(vert_capacity(), 3);
    for (const auto& v : get_vertices()) {
        auto vid = v.vid(*this);
        matV.row(vid) = m_vertex_attribute[vid].m_posf;
    }
    Eigen::MatrixXi matF(outface.size(), 3);
    for (auto i = 0; i < outface.size(); i++) {
        matF.row(i) << (int)outface[i][0], (int)outface[i][1], (int)outface[i][2];
    }
    logger().info("Output face size {}", outface.size());
    igl::write_triangle_mesh(file, matV, matF);
}

std::tuple<double, double> TetOptimizerMesh::get_max_avg_energy()
{
    double max_energy = -1.;
    double avg_energy = 0.;
    auto cnt = 0;
    // TetMesh::for_each_tetra([&](auto& t) {
    //     auto q = m_tet_attribute[t.tid(*this)].m_quality;
    //     max_energy = std::max(max_energy, q);
    //     avg_energy += std::cbrt(q);
    //     cnt++;
    // });
    // std::ofstream large_tet("large_energy_tet.obj");

    if (NUM_THREADS <= 1) {
        for (int i = 0; i < tet_capacity(); i++) {
            auto tup = tuple_from_tet(i);
            if (!tup.is_valid(*this)) continue;
            auto q = cell_quality(tup.tid(*this));
            max_energy = std::max(max_energy, q);
            avg_energy += std::cbrt(q);
            cnt++;
        }
    } else {
        // Threaded runs: once per iteration over every tet, it was a serial step of the loop.
        // Per-chunk maxima and sums, combined in chunk order, so the result does not depend on
        // the thread count -- though the sum is grouped differently from the serial loop's.
        constexpr size_t chunk = 16384;
        const size_t n = size_t(tet_capacity());
        struct Part
        {
            double max = -1., sum = 0.;
            int cnt = 0;
        };
        std::vector<Part> parts((n + chunk - 1) / chunk);
        threading::dynamic_parallel_for(n, NUM_THREADS, chunk, [&](size_t b, size_t e) {
            Part& p = parts[b / chunk];
            for (size_t i = b; i < e; ++i) {
                if (!tuple_from_tet(i).is_valid(*this)) continue;
                const double q = cell_quality(i);
                p.max = std::max(p.max, q);
                p.sum += std::cbrt(q);
                p.cnt++;
            }
        });
        for (const Part& p : parts) {
            max_energy = std::max(max_energy, p.max);
            avg_energy += p.sum;
            cnt += p.cnt;
        }
    }

    avg_energy /= cnt;

    return std::make_tuple(std::cbrt(max_energy), avg_energy);
}

std::vector<size_t> TetOptimizerMesh::active_vertices() const
{
    return utils::active_vertices(
        vert_capacity(),
        tet_capacity(),
        [this](size_t tid) { return tuple_from_tet(tid).is_valid(*this); },
        [this](size_t tid) { return cell_quality(tid); },
        [this](size_t tid) { return oriented_tet_vids(tid); },
        active_quality_threshold(),
        [this](size_t vid) { return m_vertex_attribute[vid].m_is_on_surface; });
}

bool TetOptimizerMesh::is_inverted_f(const Tuple& loc) const
{
    auto vs = oriented_tet_vertices(loc);

    wmtk::utils::predicates::exactinit();
    auto res = wmtk::utils::predicates::orient3d(
        m_vertex_attribute[vs[0].vid(*this)].m_posf,
        m_vertex_attribute[vs[1].vid(*this)].m_posf,
        m_vertex_attribute[vs[2].vid(*this)].m_posf,
        m_vertex_attribute[vs[3].vid(*this)].m_posf);
    int result;
    if (res == wmtk::utils::predicates::Orientation::POSITIVE)
        result = 1;
    else if (res == wmtk::utils::predicates::Orientation::NEGATIVE)
        result = -1;
    else
        result = 0;

    if (result < 0) // neg result == pos tet (tet origin from geogram delaunay)
        return false;
    return true;
}

bool TetOptimizerMesh::is_inverted(const std::array<size_t, 4>& vs) const
{
    // Return a positive value if the point pd lies below the
    // plane passing through pa, pb, and pc; "below" is defined so
    // that pa, pb, and pc appear in counterclockwise order when
    // viewed from above the plane.

    if (m_vertex_attribute[vs[0]].m_is_rounded && m_vertex_attribute[vs[1]].m_is_rounded &&
        m_vertex_attribute[vs[2]].m_is_rounded && m_vertex_attribute[vs[3]].m_is_rounded) {
        wmtk::utils::predicates::exactinit();
        auto res = wmtk::utils::predicates::orient3d(
            m_vertex_attribute[vs[0]].m_posf,
            m_vertex_attribute[vs[1]].m_posf,
            m_vertex_attribute[vs[2]].m_posf,
            m_vertex_attribute[vs[3]].m_posf);
        int result;
        if (res == wmtk::utils::predicates::Orientation::POSITIVE)
            result = 1;
        else if (res == wmtk::utils::predicates::Orientation::NEGATIVE)
            result = -1;
        else
            result = 0;

        if (result < 0) // neg result == pos tet (tet origin from geogram delaunay)
            return false;
        return true;
    } else {
        const Vector3r p0 = m_vertex_attribute[vs[0]].pos();
        Vector3r n =
            (m_vertex_attribute[vs[1]].pos() - p0).cross(m_vertex_attribute[vs[2]].pos() - p0);
        Vector3r d = m_vertex_attribute[vs[3]].pos() - p0;
        auto res = n.dot(d);
        if (res > 0) // predicates returns pos value: non-inverted
            return false;
        else
            return true;
    }
}

bool TetOptimizerMesh::is_inverted(const Tuple& loc) const
{
    auto vs = oriented_tet_vids(loc);
    return is_inverted(vs);
}

bool TetOptimizerMesh::round(const Tuple& v)
{
    size_t i = v.vid(*this);
    if (m_vertex_attribute[i].m_is_rounded) return true;
    // Rounding writes the vertex, which a dry run must not do (other threads are reading it).
    // Answer optimistically: a dry run that passes only means "worth attempting", and the real
    // attempt rounds, or finds it cannot, for itself.
    if (dry_run()) return true;

    const auto old_exact = m_vertex_attribute[i].m_exact;
    m_vertex_attribute[i].set_pos_to_posf();
    auto conn_tets = get_one_ring_tets_for_vertex(v);
    m_vertex_attribute[i].m_is_rounded = true;
    for (auto& tet : conn_tets) {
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

double TetOptimizerMesh::get_quality(const std::array<size_t, 4>& its) const
{
    std::array<Vector3d, 4> ps;
    auto use_rational = false;
    for (auto k = 0; k < 4; k++) {
        ps[k] = m_vertex_attribute[its[k]].m_posf;
        if (!m_vertex_attribute[its[k]].m_is_rounded) {
            use_rational = true;
            break;
        }
    }
    auto energy = -1.;
    if (!use_rational) {
        std::array<double, 12> T;
        for (auto k = 0; k < 4; k++)
            for (auto j = 0; j < 3; j++) T[k * 3 + j] = ps[k][j];

        energy = wmtk::AMIPS_energy_stable_p3<wmtk::Rational>(T);
    } else {
        std::array<wmtk::Rational, 12> T;
        for (auto k = 0; k < 4; k++) {
            const Vector3r p = m_vertex_attribute[its[k]].pos();
            for (auto j = 0; j < 3; j++) T[k * 3 + j] = p[j];
        }
        energy = wmtk::AMIPS_energy_rational_p3<wmtk::Rational>(T);
    }
    if (std::isinf(energy) || std::isnan(energy) || energy < 27 - 1e-3) return MAX_ENERGY;
    return energy;
}

double TetOptimizerMesh::get_quality(const Tuple& loc) const
{
    auto its = oriented_tet_vids(loc);
    return get_quality(its);
}

bool TetOptimizerMesh::invariants(const std::vector<Tuple>& tets)
{
    return true;
}

std::vector<std::array<size_t, 3>> TetOptimizerMesh::oriented_tracked_faces() const
{
    std::vector<std::array<size_t, 3>> res;
    for (const auto& f : get_faces()) {
        const auto& attr = m_face_attribute[f.fid(*this)];
        const int o = attr.orientation();
        if (!attr.m_is_surface_fs || o == 0) continue;
        const auto vs = get_face_vertices(f);
        std::array<size_t, 3> v{{vs[0].vid(*this), vs[1].vid(*this), vs[2].vid(*this)}};
        std::sort(v.begin(), v.end());
        if (o < 0) std::swap(v[1], v[2]);
        for (int k = 0; k < std::abs(o); ++k) res.push_back(v);
    }
    return res;
}

size_t TetOptimizerMesh::orient_tied_faces()
{
    // The tracked faces, each with its slots (one per tet), sorted by vertex triple.
    using Triple = std::array<size_t, 3>;
    std::vector<std::pair<Triple, size_t>> slots;
    for (const auto& t : get_faces()) {
        if (!m_face_attribute.at(t.fid(*this)).m_is_surface_fs) continue;
        Triple f = get_face_vids(t);
        std::sort(f.begin(), f.end());
        for (const size_t tid : tets_of_face(f)) slots.emplace_back(f, face_id_in(f, tid));
    }
    std::sort(slots.begin(), slots.end());
    std::vector<Triple> faces;
    std::vector<size_t> first; // faces[i]'s slots are slots[first[i], first[i + 1])
    for (size_t k = 0; k < slots.size(); ++k) {
        if (k == 0 || slots[k].first != slots[k - 1].first) {
            faces.push_back(slots[k].first);
            first.push_back(k);
        }
    }
    first.push_back(slots.size());
    const size_t n = faces.size();
    std::vector<int> count(n);
    for (size_t i = 0; i < n; ++i)
        count[i] = m_face_attribute.at(slots[first[i]].second).orientation();

    // Each face's edges (sorted pair) with the face, sorted: a run is an edge's tracked faces.
    std::vector<std::pair<std::array<size_t, 2>, size_t>> edges;
    edges.reserve(3 * n);
    for (size_t i = 0; i < n; ++i) {
        const Triple& f = faces[i];
        edges.push_back({{{f[0], f[1]}}, i});
        edges.push_back({{{f[1], f[2]}}, i});
        edges.push_back({{{f[0], f[2]}}, i});
    }
    std::sort(edges.begin(), edges.end());
    // +1 if face f, read as `dir` (+1 ascending, -1 reversed), runs a -> b along its edge (a,b).
    const auto runs = [&](const size_t i, const int dir, const size_t a, const size_t b) {
        const Triple& f = faces[i];
        const int ia = int(std::find(f.begin(), f.end(), a) - f.begin());
        const int ib = int(std::find(f.begin(), f.end(), b) - f.begin());
        const int ascending = (ib - ia + 3) % 3 == 1 ? 1 : -1;
        return ascending * dir;
    };

    // The patches of count-0 faces, each grown from its least face (faces are sorted, so the
    // first one reached), oriented consistently across the edges of two faces of count 0.
    std::vector<int> dir(n, 0);
    std::vector<std::vector<std::pair<size_t, size_t>>> runs_of(n); // a face's edge runs
    for (size_t k = 0; k < edges.size();) {
        size_t e = k;
        while (e < edges.size() && edges[e].first == edges[k].first) ++e;
        for (size_t m = k; m < e; ++m) runs_of[edges[m].second].push_back({k, e});
        k = e;
    }
    size_t n_turned = 0;
    std::vector<size_t> patch;
    for (size_t seed = 0; seed < n; ++seed) {
        if (count[seed] != 0 || dir[seed] != 0) continue;
        patch.assign(1, seed);
        dir[seed] = 1;
        for (size_t q = 0; q < patch.size(); ++q) {
            const size_t i = patch[q];
            for (const auto& [k, e] : runs_of[i]) {
                if (e - k != 2) continue;
                const size_t o = edges[k].second == i ? edges[k + 1].second : edges[k].second;
                if (count[o] != 0 || dir[o] != 0) continue;
                const auto [a, b] = edges[k].first;
                // Consistent: the two run the shared edge opposite ways.
                dir[o] = runs(i, dir[i], a, b) == runs(o, 1, a, b) ? -1 : 1;
                patch.push_back(o);
            }
        }
        // The vote of the oriented faces at the patch's edges.
        long vote = 0;
        for (const size_t i : patch) {
            for (const auto& [k, e] : runs_of[i]) {
                const auto [a, b] = edges[k].first;
                for (size_t m = k; m < e; ++m) {
                    const size_t o = edges[m].second;
                    if (count[o] == 0) continue;
                    vote += runs(i, dir[i], a, b) != runs(o, count[o] > 0 ? 1 : -1, a, b) ? 1 : -1;
                }
            }
        }
        const int turn = vote < 0 ? -1 : 1;
        for (const size_t i : patch) {
            const int d = turn * dir[i];
            if (d > 0) continue;
            ++n_turned;
            for (size_t k = first[i]; k < first[i + 1]; ++k)
                m_face_attribute[slots[k].second].set_tie(-1);
        }
    }
    m_orients_tied_faces = true;
    return n_turned;
}

std::vector<std::pair<std::array<size_t, 2>, int>> TetOptimizerMesh::tracked_surface_boundary()
    const
{
    std::map<std::array<size_t, 2>, int> sum;
    for (const auto& f : oriented_tracked_faces()) {
        for (int j = 0; j < 3; ++j) {
            const size_t a = f[j], b = f[(j + 1) % 3];
            sum[{{std::min(a, b), std::max(a, b)}}] += a < b ? 1 : -1;
        }
    }
    std::vector<std::pair<std::array<size_t, 2>, int>> res;
    for (const auto& [e, s] : sum) {
        if (s != 0) res.emplace_back(e, s);
    }
    return res;
}

std::vector<std::array<size_t, 3>> TetOptimizerMesh::get_faces_by_condition(
    std::function<bool(const FaceAttributes&)> cond) const
{
    auto res = std::vector<std::array<size_t, 3>>();
    for (auto f : get_faces()) {
        auto fid = f.fid(*this);
        if (cond(m_face_attribute[fid])) {
            auto tid = fid / 4, lid = fid % 4;
            auto verts = get_face_vertices(f);
            res.emplace_back( //
                std::array<size_t, 3>{
                    {verts[0].vid(*this), verts[1].vid(*this), verts[2].vid(*this)}});
        }
    }

    return res;
}

std::vector<std::array<size_t, 2>> TetOptimizerMesh::tracked_feature_edges() const
{
    std::vector<std::array<size_t, 2>> out;
    if (!m_track_feature_edges) return out;
    for (const Tuple& e : get_edges()) {
        if (!m_feature_edge_attribute.at(e.eid(*this)).has(FeatureEdgeAttributes::feature)) {
            continue;
        }
        const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
        // An edge of a tracked face: a tet at it with a tracked face holding both ends.
        bool on_surface = false;
        for (const size_t tid : get_one_ring_tids_for_vertex(a)) {
            const auto vs = oriented_tet_vids(tid);
            if (std::find(vs.begin(), vs.end(), b) == vs.end()) continue;
            for (int j = 0; j < 4 && !on_surface; ++j) {
                if (!is_tracked_face(tid, j)) continue;
                int held = 0;
                for (const auto& v : get_face_vertices(tuple_from_face(tid, j))) {
                    held += v.vid(*this) == a || v.vid(*this) == b;
                }
                on_surface = held == 2;
            }
            if (on_surface) break;
        }
        if (on_surface) out.push_back({{std::min(a, b), std::max(a, b)}});
    }
    std::sort(out.begin(), out.end());
    return out;
}

Eigen::Vector3d TetOptimizerMesh::tracked_area_normal(
    const std::vector<std::array<size_t, 3>>& faces) const
{
    Eigen::Vector3d n = Eigen::Vector3d::Zero();
    for (const auto& f : faces) {
        const auto t = orient_tracked_face(f);
        const auto& p = m_vertex_attribute;
        n += (p.at(t[1]).m_posf - p.at(t[0]).m_posf).cross(p.at(t[2]).m_posf - p.at(t[0]).m_posf);
    }
    return n;
}

size_t TetOptimizerMesh::tracked_not_facing(
    const std::vector<std::array<size_t, 3>>& faces,
    const Eigen::Vector3d& n) const
{
    size_t count = 0;
    for (const auto& f : faces) {
        const auto t = orient_tracked_face(f);
        const auto& p = m_vertex_attribute;
        if (!utils::predicates::faces_along(
                p.at(t[0]).m_posf,
                p.at(t[1]).m_posf,
                p.at(t[2]).m_posf,
                n)) {
            ++count;
        }
    }
    return count;
}

size_t TetOptimizerMesh::tracked_star_folds(const std::vector<std::array<size_t, 3>>& faces) const
{
    std::vector<size_t> vs;
    for (const auto& f : faces) vs.insert(vs.end(), f.begin(), f.end());
    std::sort(vs.begin(), vs.end());
    vs.erase(std::unique(vs.begin(), vs.end()), vs.end());
    size_t count = 0;
    const auto& p = m_vertex_attribute;
    std::vector<std::array<size_t, 3>> star;
    for (const size_t v : vs) {
        // The star from v's tets alone (faces_at_vertex): the operation holds v, not the
        // corners across its star. Their positions are safe to read -- moving one would need v.
        star.clear();
        Eigen::Vector3d n = Eigen::Vector3d::Zero();
        for (const VertexFace& vf : faces_at_vertex(v)) {
            if (!m_face_attribute.at(vf.fid).m_is_surface_fs) continue;
            const auto f = orient_tracked_face(vf.face, vf.tets);
            n += (p.at(f[1]).m_posf - p.at(f[0]).m_posf)
                     .cross(p.at(f[2]).m_posf - p.at(f[0]).m_posf);
            star.push_back(f);
        }
        for (const auto& f : star) {
            count += !utils::predicates::faces_along(
                p.at(f[0]).m_posf,
                p.at(f[1]).m_posf,
                p.at(f[2]).m_posf,
                n);
        }
    }
    return count;
}

void TetOptimizerMesh::tracked_surface_before(const std::vector<size_t>& vs, const bool all)
{
    auto& before = m_surface_folds_before.local();
    before.skip = std::none_of(vs.begin(), vs.end(), [this](size_t v) {
        return m_vertex_attribute.at(v).m_is_on_surface;
    });
    if (before.skip) return;
    const auto faces = tracked_faces_around(vs, all);
    if (m_params.check_surface_folds) {
        before.normal = tracked_area_normal(faces);
        before.against = tracked_not_facing(faces, before.normal);
        before.star_folds = tracked_star_folds(faces);
    }
    if (m_params.check_extrusion_directions) {
        m_extrusion_infeasible_before.local() = extrusion_infeasible_among(face_corners(faces));
    }
}

bool TetOptimizerMesh::tracked_surface_after(const std::vector<size_t>& vs, const bool all)
{
    const auto& before = m_surface_folds_before.local();
    if (before.skip) return true;
    const auto faces = tracked_faces_around(vs, all);
    if (m_params.check_surface_folds) {
        const size_t against = std::max(
            tracked_not_facing(faces, before.normal),
            tracked_not_facing(faces, tracked_area_normal(faces)));
        if (against > before.against || tracked_star_folds(faces) > before.star_folds) {
            ++m_surface_fold_refusals;
            return false;
        }
    }
    if (m_params.check_extrusion_directions &&
        !extrusion_kept(face_corners(faces), m_extrusion_infeasible_before.local())) {
        ++m_extrusion_refusals;
        return false;
    }
    return true;
}

TetOptimizerMesh::PositionKey
TetOptimizerMesh::position_key(const Vector3d& a, const Vector3d& b, const Vector3d& c)
{
    PositionKey k = {{{{a[0], a[1], a[2]}}, {{b[0], b[1], b[2]}}, {{c[0], c[1], c[2]}}}};
    std::sort(k.begin(), k.end());
    return k;
}

Vector3d TetOptimizerMesh::position_low(const size_t v) const
{
    const VertexAttributes& a = m_vertex_attribute.at(v);
    if (!a.m_exact.stored()) return Vector3d::Zero();
    const Vector3r p = a.pos();
    // The exact position minus the double one, rounded (toward zero): a double-double hi + lo
    // within 2^-106 of it relatively, hi being the position the mesh and its output hold.
    Vector3d lo;
    for (int k = 0; k < 3; ++k) lo[k] = (p[k] - Rational(a.m_posf[k])).to_double();
    return lo;
}

void TetOptimizerMesh::record_surface_history(const std::string& metadata)
{
    m_recorded_surface =
        start_surface_history([this](size_t v) { return m_vertex_attribute.at(v).m_posf; });
    m_recorded_surface->set_low([this](size_t v) { return position_low(v); });
    m_recorded_surface->history().metadata = metadata;
    m_recorded_sources.clear();
    if (m_insertion_sources.empty()) return;
    // The insertion gave each facet the input triangles it lies in, by the positions its
    // corners have here too: m_posf is the rounding of the same exact coordinates.
    std::sort(m_insertion_sources.begin(), m_insertion_sources.end());
    const auto& h = m_recorded_surface->history();
    m_recorded_sources.resize(h.faces.size());
    size_t missing = 0;
    for (size_t f = 0; f < h.faces.size(); ++f) {
        const auto& t = h.faces[f];
        const PositionKey key = position_key(h.vertices[t[0]], h.vertices[t[1]], h.vertices[t[2]]);
        const auto it = std::lower_bound(
            m_insertion_sources.begin(),
            m_insertion_sources.end(),
            key,
            [](const auto& entry, const PositionKey& k) { return entry.first < k; });
        if (it == m_insertion_sources.end() || it->first != key) {
            ++missing;
            continue;
        }
        m_recorded_sources[f].assign(it->second.begin(), it->second.end());
    }
    if (missing > 0) {
        logger().warn("surface history: {} tracked faces lie on no input triangle known", missing);
    }
    m_insertion_sources.clear();
    m_insertion_sources.shrink_to_fit();
}

void TetOptimizerMesh::record_volume_history()
{
    m_recorded_volume = start_volume_history(
        [this](size_t v) { return m_vertex_attribute.at(v).m_posf; },
        // a vertex not rounded yet: its exact position, which its tets are positive at
        [this](size_t v) -> std::optional<history::ExactPoint> {
            const auto& a = m_vertex_attribute.at(v);
            if (!a.m_exact.stored()) return std::nullopt;
            const Vector3r p = a.pos();
            if (p[0] == Rational(a.m_posf[0]) && p[1] == Rational(a.m_posf[1]) &&
                p[2] == Rational(a.m_posf[2])) {
                return std::nullopt; // stored, but a double after all
            }
            return history::ExactPoint{{p[0], p[1], p[2]}};
        });
}

std::optional<std::vector<uint8_t>> TetOptimizerMesh::finish_volume_history(
    const std::map<int64_t, std::string>& tag_names)
{
    if (!m_recorded_volume) return std::nullopt;
    if (!m_finished_surface) {
        log_and_throw_error(
            "finish_volume_history: the surface history it indexes into is not finished yet");
    }
    stop_volume_history();
    std::vector<uint8_t> bytes =
        m_recorded_volume->to_bytes(m_surface_edit_offset, *m_finished_surface, tag_names);
    // vertices not rounded yet stored to 106 bits (a low part) wherever that keeps every tet
    // they are in turned as it is; the rest as rationals
    size_t kept_exact = 0;
    {
        history::VolumeHistory h = history::VolumeHistory::from_bytes(bytes);
        kept_exact = history::round_exact_to_dd(h);
        bytes = h.to_bytes();
    }
    logger().info(
        "volume history: {} operations that changed the tracked surface; {} positions kept exact "
        "past 106 bits",
        m_recorded_volume->size(),
        kept_exact);
    m_recorded_volume.reset();
    return bytes;
}

std::optional<history::SurfaceHistory> TetOptimizerMesh::finish_surface_history(
    const history::SurfaceHistory* input)
{
    if (!m_recorded_surface) return std::nullopt;
    if (const size_t drift = resync_surface_history()) {
        logger().warn("surface history: {} tracked faces changed outside the operations", drift);
    }
    if (m_recorded_surface->features() != tracked_feature_edges()) {
        logger().warn(
            "surface history: the feature edges the history carried ({}) are not the mesh's ({})",
            m_recorded_surface->features().size(),
            tracked_feature_edges().size());
    }
    stop_surface_history();
    // The output names a point on the tracked surface by the tet mesh's vertices, numbered as
    // they are now: the applications write the mesh as it is here.
    m_recorded_surface->history().output_vertex_ids = m_recorded_surface->mesh_vertex_ids();
    const auto st = m_recorded_surface->stats();
    logger().info(
        "surface history: {} edits -- {} splits, {} collapses ({} welding two surface vertices), "
        "{} swaps, {} moves; {} changes recorded as they are",
        m_recorded_surface->history().edits.size(),
        st.split,
        st.collapse,
        st.weld,
        st.swap,
        st.move,
        st.replaced);
    if (st.unknown > 0) {
        logger().error("surface history: lost track of {} faces", st.unknown);
    }
    history::SurfaceHistory h;
    if (input != nullptr) {
        h = *input;
        history::append_embedded(h, m_recorded_surface->history(), m_recorded_sources);
        h.metadata = m_recorded_surface->history().metadata;
        h.output_vertex_ids = m_recorded_surface->history().output_vertex_ids;
        m_surface_edit_offset = h.edits.size() - m_recorded_surface->history().edits.size();
    } else {
        m_surface_edit_offset = 0;
        h = std::move(m_recorded_surface->history());
    }
    m_finished_surface = history::surface_key(h);
    m_recorded_surface.reset();
    m_recorded_sources.clear();
    return h;
}

bool TetOptimizerMesh::is_tracked_edge(const size_t tid, const int j) const
{
    return m_track_feature_edges &&
           m_feature_edge_attribute.at(tid * 6 + size_t(j)).has(FeatureEdgeAttributes::feature);
}

std::vector<size_t> TetOptimizerMesh::tracked_feature_points() const
{
    std::vector<size_t> out;
    if (!m_track_feature_points) return out;
    for (const Tuple& v : get_vertices()) {
        const size_t vid = v.vid(*this);
        const size_t f = m_feature_point_attribute.at(vid).m_feature_point_id;
        if (f != NO_FEATURE_POINT && m_curve_feature_point[f]) out.push_back(vid);
    }
    return out;
}

TetOptimizerMesh::SegmentKey TetOptimizerMesh::segment_key(const Vector3d& a, const Vector3d& b)
{
    SegmentKey k = {{{{a[0], a[1], a[2]}}, {{b[0], b[1], b[2]}}}};
    std::sort(k.begin(), k.end());
    return k;
}

void TetOptimizerMesh::set_insertion_curve_sources(
    const utils::EmbedFeaturesResult& placed,
    const std::function<Vector3d(size_t)>& position)
{
    std::map<SegmentKey, std::vector<uint32_t>> sources;
    for (size_t e = 0; e < placed.edge_tiling.size(); ++e) {
        for (const auto& s : placed.edge_tiling[e]) {
            sources[segment_key(position(s[0]), position(s[1]))].push_back(uint32_t(e));
        }
    }
    m_insertion_curve_sources.assign(sources.begin(), sources.end());
}

void TetOptimizerMesh::record_curve_history(const std::string& metadata)
{
    m_recorded_curves =
        start_curve_history([this](size_t v) { return m_vertex_attribute.at(v).m_posf; });
    m_recorded_curves->set_low([this](size_t v) { return position_low(v); });
    m_recorded_curves->history().metadata = metadata;
    m_recorded_curve_sources.clear();
    if (m_insertion_curve_sources.empty()) return;
    // The insertion gave each tet edge tiling an input segment the segments it lies on, by the
    // positions its ends have here too: m_posf is the rounding of the same exact coordinates.
    std::sort(m_insertion_curve_sources.begin(), m_insertion_curve_sources.end());
    const auto& h = m_recorded_curves->history();
    m_recorded_curve_sources.resize(h.faces.size());
    size_t missing = 0;
    for (size_t f = 0; f < h.faces.size(); ++f) {
        const auto& s = h.faces[f];
        const SegmentKey key = segment_key(h.vertices[s[0]], h.vertices[s[1]]);
        const auto it = std::lower_bound(
            m_insertion_curve_sources.begin(),
            m_insertion_curve_sources.end(),
            key,
            [](const auto& entry, const SegmentKey& k) { return entry.first < k; });
        if (it == m_insertion_curve_sources.end() || it->first != key) {
            ++missing;
            continue;
        }
        m_recorded_curve_sources[f].assign(it->second.begin(), it->second.end());
    }
    if (missing > 0) {
        logger().warn("curve history: {} tracked edges lie on no input segment known", missing);
    }
    m_insertion_curve_sources.clear();
    m_insertion_curve_sources.shrink_to_fit();
}

std::optional<history::CurveHistory> TetOptimizerMesh::finish_curve_history(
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

void TetOptimizerMesh::update_attributes_and_history()
{
    update_attributes();
    apply_sizing_mesh(false);
    if (const size_t changed = resync_surface_history()) {
        logger().warn(
            "surface history: update_attributes changed {} tracked faces outside the operations",
            changed);
    }
}

bool TetOptimizerMesh::is_tracked_face(const size_t tid, const int j) const
{
    return m_face_attribute.at(tuple_from_face(tid, j).fid(*this)).m_is_surface_fs;
}

std::array<size_t, 3> TetOptimizerMesh::orient_tracked_face(
    const std::array<size_t, 3>& f,
    const std::vector<size_t>& tets) const
{
    std::array<size_t, 3> a = f;
    std::sort(a.begin(), a.end());
    if (tets.empty()) return a;
    // The face's id from its lowest tet, with nothing read of its corners' tets.
    const auto& attr = m_face_attribute.at(face_id_in(a, tets.front()));
    if ((m_orients_tied_faces ? attr.direction_along(a) : attr.orientation_along(a)) < 0) {
        std::swap(a[1], a[2]);
    }
    return a;
}

bool TetOptimizerMesh::is_edge_on_surface(const Tuple& loc)
{
    size_t v1_id = loc.vid(*this);
    auto loc1 = loc.switch_vertex(*this);
    size_t v2_id = loc1.vid(*this);
    if (!m_vertex_attribute[v1_id].m_is_on_surface || !m_vertex_attribute[v2_id].m_is_on_surface)
        return false;

    auto tets = get_incident_tets_for_edge(loc);
    std::vector<size_t> n_vids;
    for (auto& t : tets) {
        auto vs = oriented_tet_vertices(t);
        for (int j = 0; j < 4; j++) {
            if (vs[j].vid(*this) != v1_id && vs[j].vid(*this) != v2_id)
                n_vids.push_back(vs[j].vid(*this));
        }
    }
    wmtk::vector_unique(n_vids);

    for (size_t vid : n_vids) {
        auto [_, fid] = tuple_from_face({{v1_id, v2_id, vid}});
        if (m_face_attribute[fid].m_is_surface_fs) return true;
    }

    return false;
}

int TetOptimizerMesh::edge_incident_surface_face_count(const Tuple& e)
{
    const size_t v1_id = e.vid(*this);
    const size_t v2_id = e.switch_vertex(*this).vid(*this);

    const auto tets = get_incident_tets_for_edge(e);
    std::vector<size_t> n_vids;
    for (const auto& t : tets) {
        const auto vs = oriented_tet_vertices(t);
        for (int j = 0; j < 4; ++j) {
            const size_t v = vs[j].vid(*this);
            if (v != v1_id && v != v2_id) n_vids.push_back(v);
        }
    }
    wmtk::vector_unique(n_vids);

    int count = 0;
    for (const size_t vid : n_vids) {
        auto [ftup, fid] = tuple_from_face({{v1_id, v2_id, vid}});
        (void)ftup;
        if (fid != static_cast<size_t>(-1) && m_face_attribute[fid].m_is_surface_fs) ++count;
    }
    return count;
}

bool TetOptimizerMesh::is_edge_on_bbox(const Tuple& loc)
{
    size_t v1_id = loc.vid(*this);
    auto loc1 = loc.switch_vertex(*this);
    size_t v2_id = loc1.vid(*this);
    if (m_vertex_attribute[v1_id].on_bbox_faces.empty() ||
        m_vertex_attribute[v2_id].on_bbox_faces.empty())
        return false;

    auto tets = get_incident_tets_for_edge(loc);
    std::vector<size_t> n_vids;
    for (auto& t : tets) {
        auto vs = oriented_tet_vertices(t);
        for (int j = 0; j < 4; j++) {
            if (vs[j].vid(*this) != v1_id && vs[j].vid(*this) != v2_id)
                n_vids.push_back(vs[j].vid(*this));
        }
    }
    wmtk::vector_unique(n_vids);

    for (size_t vid : n_vids) {
        auto [_, fid] = tuple_from_face({{v1_id, v2_id, vid}});
        if (m_face_attribute[fid].m_is_bbox_fs >= 0) return true;
    }

    return false;
}

bool TetOptimizerMesh::vertex_is_on_surface(const size_t vid) const
{
    return m_vertex_attribute.at(vid).m_is_on_surface;
}

bool TetOptimizerMesh::face_is_on_surface(const size_t fid) const
{
    return m_face_attribute.at(fid).m_is_surface_fs;
}

size_t TetOptimizerMesh::get_order_of_vertex(const size_t vid) const
{
    return m_vertex_attribute.at(vid).m_order;
}

double TetOptimizerMesh::get_length2(const Tuple& l) const
{
    auto& m = *this;
    auto& v1 = l;
    auto v2 = l.switch_vertex(m);
    double length =
        (m.m_vertex_attribute[v1.vid(m)].m_posf - m.m_vertex_attribute[v2.vid(m)].m_posf)
            .squaredNorm();
    return length;
}

// ---- Feature-edge tag propagation helpers (see the header banner) ------------------------

bool TetOptimizerMesh::vertex_has_feature_edge(const size_t vid) const
{
    for (const size_t u : get_one_ring_vids_for_vertex(vid)) {
        const Tuple e = tuple_from_edge({{vid, u}});
        if (e.is_valid(*this) &&
            m_feature_edge_attribute[e.eid(*this)].has(FeatureEdgeAttributes::feature)) {
            return true;
        }
    }
    return false;
}

bool TetOptimizerMesh::vertex_has_tagged_edge(const size_t vid) const
{
    const auto& FE = m_feature_edge_attribute;
    return for_each_incident_edge_eid(vid, [&](size_t eid) { return FE[eid].is_tagged(); });
}

bool TetOptimizerMesh::collapse_leaves_curve(const size_t v1, const size_t v2, const size_t eid)
    const
{
    const bool tagged = m_track_feature_edges && vertex_has_tagged_edge(v1);
    if (tagged && m_feature_edge_attribute[eid].is_tagged()) return false;
    if (!m_vertex_attribute[v1].m_is_on_surface) return tagged;
    // The tracked faces at v1, per edge (v1,x): an edge of a count other than 0 and 2 is
    // order-2. From v1's tets alone (faces_at_vertex()), as the collapse holds v1's ring.
    std::vector<size_t> ends;
    for (const auto& vf : faces_at_vertex(v1)) {
        if (!m_face_attribute.at(vf.fid).m_is_surface_fs) continue;
        for (const size_t x : vf.face)
            if (x != v1) ends.push_back(x);
    }
    std::sort(ends.begin(), ends.end());
    bool order2 = false, along = false;
    for (size_t i = 0; i < ends.size();) {
        size_t j = i;
        while (j < ends.size() && ends[j] == ends[i]) ++j;
        if (j - i != 2) {
            order2 = true;
            if (ends[i] == v2) along = true;
        }
        i = j;
    }
    return (tagged || order2) && !along;
}

bool TetOptimizerMesh::vertex_has_edge_of_kind(
    const size_t vid,
    const FeatureEdgeAttributes::Kind k) const
{
    if (!m_track_feature_edges) return false;
    const auto& FE = m_feature_edge_attribute;
    return for_each_incident_edge_eid(vid, [&](size_t eid) { return FE[eid].has(k); });
}

std::shared_ptr<Envelope> TetOptimizerMesh::smoothing_energy_envelope(const size_t vid) const
{
    // See the declaration.
    if (auto tube = tagged_edge_pull_envelope(vid)) {
        return tube;
    }
    if (m_input_envelopes.empty()) return m_envelope;
    LabelIds set;
    const auto& FA = std::as_const(m_face_attribute);
    // Named, not iterated as a temporary: faces() returns a reference into the collection, which
    // a range-for over get_surface_faces_for_vertex(vid).faces() destroys before the first
    // iteration (a segfault on Linux CI, GCC 13; macOS, Apple Clang, happened to survive it).
    const simplex::SimplexCollection surf = get_surface_faces_for_vertex(vid);
    for (const simplex::Face& f : surf.faces()) {
        set.merge(FA[std::get<1>(tuple_from_face(f.vertices()))].labels());
    }
    if (set.none()) return m_envelope;
    return m_input_envelopes.pull(set, m_vertex_attribute[vid].m_posf);
}

std::shared_ptr<Envelope> TetOptimizerMesh::tagged_edge_pull_envelope(const size_t vid) const
{
    if (!m_track_feature_edges) return nullptr;
    // One walk of the one-ring for both kinds: this runs for every vertex every smoothing pass.
    FeatureEdgeAttributes around; // the kinds and input sets of the vertex's edges, merged
    const auto& FE = m_feature_edge_attribute;
    for_each_incident_edge_eid(vid, [&](size_t eid) {
        around.merge(FE[eid]);
        return false;
    });
    // Toward the inputs of the vertex's own edges of the kind, one real tube at a time -- the
    // member of their union the vertex is farthest from, as a surface vertex is pulled toward
    // its faces' inputs; the union tube without per-input tubes or without a set.
    const auto pull = [&](const FeatureEdgeAttributes::Kind k,
                          const std::shared_ptr<Envelope>& tube) -> std::shared_ptr<Envelope> {
        const InputEnvelopes& per_input = tagged_edge_input_envelopes(k);
        if (per_input.empty() || around.labels(k).none()) return tube;
        return per_input.pull(around.labels(k), m_vertex_attribute[vid].m_posf);
    };
    if (around.has(FeatureEdgeAttributes::feature) && m_feature_envelope) {
        return pull(FeatureEdgeAttributes::feature, m_feature_envelope);
    }
    if (around.has(FeatureEdgeAttributes::order2) && m_order2_edge_envelope &&
        m_order2_edge_envelope->initialized()) {
        return pull(FeatureEdgeAttributes::order2, m_order2_edge_envelope);
    }
    return nullptr;
}

size_t TetOptimizerMesh::tag_feature_edges(
    const utils::EmbedFeaturesResult& placed,
    const utils::FeatureInputs* input,
    const double eps,
    const bool exact)
{
    if (placed.edge_tiling.empty()) return 0;
    if (input != nullptr) {
        assert(input->edges.size() == placed.edge_tiling.size());
        assert(input->edge_input.size() == input->edges.size());
        std::vector<Eigen::Vector2i> fe_env(input->edges.size());
        for (size_t i = 0; i < input->edges.size(); ++i) {
            fe_env[i] = Eigen::Vector2i(int(input->edges[i][0]), int(input->edges[i][1]));
        }
        m_feature_envelope = make_input_envelope(exact);
        m_feature_envelope->init(input->edge_vertices, fe_env, eps);
    }
    enable_feature_edge_tracking();
    size_t n_tagged = 0;
    std::vector<size_t> eids;
    for (size_t e = 0; e < placed.edge_tiling.size(); ++e) {
        // The curve the input edge came from: its input, as an input surface is a face's.
        const size_t file = input != nullptr ? size_t(input->edge_input[e]) : 0;
        if (file > size_t(0xFFFF)) {
            log_and_throw_error("input curve {}: a label id (LabelId) holds at most 65535", file);
        }
        for (const auto& seg : placed.edge_tiling[e]) {
            const Tuple t = tuple_from_edge({{seg[0], seg[1]}});
            if (!t.is_valid(*this)) {
                log_and_throw_error(
                    "Feature tiling edge ({}, {}) is not an edge of the initial mesh",
                    seg[0],
                    seg[1]);
            }
            auto& attr = m_feature_edge_attribute[t.eid(*this)];
            attr.add(FeatureEdgeAttributes::feature);
            attr.labels(FeatureEdgeAttributes::feature).insert(LabelId(file));
            eids.push_back(t.eid(*this));
            ++n_tagged;
        }
    }
    if (input != nullptr) {
        init_tagged_edge_input_envelopes(FeatureEdgeAttributes::feature, eids, eps, exact);
    }
    logger().info(
        "feature tags: {} tet edges tagged across {} input edges",
        n_tagged,
        placed.edge_tiling.size());
    return n_tagged;
}

void TetOptimizerMesh::set_input_curves(
    const std::vector<Eigen::Vector3d>& V,
    const std::vector<std::array<size_t, 3>>& F,
    const std::vector<LabelIds>& F_inputs,
    const utils::FeatureInputs* features)
{
    assert(F_inputs.size() == F.size());
    InputCurves in;
    in.V = V;
    // {a, b, input} for every edge of every face and every input of the face, sorted: a run is
    // one input's faces at one edge, and an edge's runs are adjacent.
    std::vector<std::array<size_t, 3>> sides;
    sides.reserve(3 * F.size());
    for (size_t f = 0; f < F.size(); ++f) {
        for (int j = 0; j < 3; ++j) {
            const size_t a = F[f][j], b = F[f][(j + 1) % 3];
            if (a == b) continue;
            for (const LabelId i : F_inputs[f])
                sides.push_back({{std::min(a, b), std::max(a, b), i}});
        }
    }
    std::sort(sides.begin(), sides.end());
    // Per segment, every input of the faces at it, as the mesh's order-2 edge carries them
    // (m_order2_inputs): what the points below compare.
    std::vector<LabelIds> order2_around;
    for (size_t s = 0; s < sides.size();) {
        LabelIds set, around;
        size_t t = s;
        while (t < sides.size() && sides[t][0] == sides[s][0] && sides[t][1] == sides[s][1]) {
            size_t u = t;
            while (u < sides.size() && sides[u] == sides[t]) ++u;
            // The count, or one face: the input ends here (holds_order2_edge_at()).
            if (holds_order2_edge(u - t) || u - t == 1) set.insert(LabelId(sides[t][2]));
            around.insert(LabelId(sides[t][2]));
            t = u;
        }
        if (!set.none()) {
            in.order2.emplace_back(int(sides[s][0]), int(sides[s][1]));
            in.order2_inputs.push_back(set);
            order2_around.push_back(around);
        }
        s = t;
    }

    // The curve points, read off those segments and the feature curves together as
    // anchor_feature_points() reads them off the tags: every vertex where one ends or three or
    // more meet, and where one input's curve ends -- per kind, a label on exactly one of its
    // segments (some_label_on_one()). Vertices are merged by exact position, so curves of
    // different inputs meet. Per segment, its labels of each kind: [0] feature, [1] order2.
    std::map<std::array<double, 3>, size_t> id_of;
    std::vector<Eigen::Vector3d> P;
    const auto id = [&](const Eigen::Vector3d& p) {
        const auto [it, added] = id_of.emplace(std::array<double, 3>{{p[0], p[1], p[2]}}, P.size());
        if (added) P.push_back(p);
        return it->second;
    };
    std::map<std::array<size_t, 2>, std::array<LabelIds, 2>> segments;
    const auto add = [&](const Eigen::Vector3d& p,
                         const Eigen::Vector3d& q,
                         const int kind,
                         const LabelIds& labels) {
        const size_t a = id(p), b = id(q);
        if (a != b) segments[{{std::min(a, b), std::max(a, b)}}][kind].merge(labels);
    };
    for (size_t i = 0; i < in.order2.size(); ++i) {
        add(V[in.order2[i][0]], V[in.order2[i][1]], 1, order2_around[i]);
    }
    if (features != nullptr) {
        for (size_t i = 0; i < features->edges.size(); ++i) {
            const auto& e = features->edges[i];
            const int file = i < features->edge_input.size() ? features->edge_input[i] : 0;
            add(features->edge_vertices[e[0]],
                features->edge_vertices[e[1]],
                0,
                LabelIds{LabelId(file)});
        }
    }
    std::vector<std::array<std::vector<LabelIds>, 2>> at(P.size());
    for (const auto& [s, labels] : segments) {
        for (const size_t v : s) {
            for (int k = 0; k < 2; ++k) at[v][k].push_back(labels[k]);
        }
    }
    for (size_t i = 0; i < P.size(); ++i) {
        const size_t valence = at[i][0].size();
        if (valence == 1 || valence >= 3 || some_label_on_one(at[i][0]) ||
            some_label_on_one(at[i][1])) {
            in.points.push_back(P[i]);
        }
    }
    // Where sheets of the input touch with no curve there, if the application holds those
    // (holds_touching_sheets()): its faces at the point not edge-connected, as
    // TetMesh::compute_vertex_order() asks of the mesh. Per point, each face's other two.
    if (holds_touching_sheets()) {
        std::map<size_t, std::vector<std::array<size_t, 2>>> fans;
        for (const auto& f : F) {
            const std::array<size_t, 3> q = {{id(V[f[0]]), id(V[f[1]]), id(V[f[2]])}};
            if (q[0] == q[1] || q[1] == q[2] || q[0] == q[2]) continue;
            for (int k = 0; k < 3; ++k) fans[q[k]].push_back({{q[(k + 1) % 3], q[(k + 2) % 3]}});
        }
        for (const auto& [v, fan] : fans) {
            if (v < at.size() && !at[v][0].empty()) continue; // on a curve: the rules above
            // The fan's components, two faces joined where they share an edge at v.
            std::vector<int> comp(fan.size(), -1);
            int n_comp = 0;
            for (size_t f0 = 0; f0 < fan.size(); ++f0) {
                if (comp[f0] >= 0) continue;
                comp[f0] = n_comp;
                std::vector<size_t> stack = {f0};
                while (!stack.empty()) {
                    const auto& x = fan[stack.back()];
                    stack.pop_back();
                    for (size_t g = 0; g < fan.size(); ++g) {
                        const auto& y = fan[g];
                        if (comp[g] >= 0 ||
                            (x[0] != y[0] && x[0] != y[1] && x[1] != y[0] && x[1] != y[1])) {
                            continue;
                        }
                        comp[g] = n_comp;
                        stack.push_back(g);
                    }
                }
                ++n_comp;
            }
            if (n_comp > 1) in.points.push_back(P[v]);
        }
    }
    logger().info(
        "input's own curves: {} order-2 segments, {} curve ends and junctions",
        in.order2.size(),
        in.points.size());
    m_input_curves = std::move(in);
}

size_t TetOptimizerMesh::tag_order2_edges(const double eps, const bool exact)
{
    // Tracked faces per edge, each face visited once, at the tet that owns it, and each edge
    // counted under its own id: the mesh is at its largest here, so nothing is materialised.
    std::vector<int> n_faces(6 * tet_capacity(), 0);
    for (size_t t = 0; t < tet_capacity(); ++t) {
        if (!tuple_from_tet(t).is_valid(*this)) continue;
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(t, j);
            if (f.fid(*this) != 4 * t + j) continue; // a lower tet owns this face
            if (!m_face_attribute[f.fid(*this)].m_is_surface_fs) continue;
            ++n_faces[f.eid(*this)];
            ++n_faces[f.switch_edge(*this).eid(*this)];
            ++n_faces[f.switch_vertex(*this).switch_edge(*this).eid(*this)];
        }
    }
    std::vector<size_t> eids;
    std::vector<Eigen::Vector2i> edges;
    for (size_t t = 0; t < tet_capacity(); ++t) {
        if (!tuple_from_tet(t).is_valid(*this)) continue;
        for (int j = 0; j < 6; ++j) {
            const Tuple e = tuple_from_edge(t, j);
            const size_t eid = e.eid(*this);
            if (eid != 6 * t + j) continue; // a lower tet owns this edge
            if (n_faces[eid] == 0) continue;
            // The count first, from the pass above; the labels only where it does not hold.
            if (!holds_order2_edge(n_faces[eid]) &&
                !holds_order2_edge_at({{e.vid(*this), e.switch_vertex(*this).vid(*this)}})) {
                continue;
            }
            eids.push_back(eid);
            edges.emplace_back(e.vid(*this), e.switch_vertex(*this).vid(*this));
        }
    }
    if (eids.empty()) return 0;

    // Each held edge's input set: the inputs of its tracked faces, as a face carries the inputs
    // it lies on. Looked up for the held edges only, the mesh being at its largest here.
    std::map<size_t, LabelIds> set_of;
    for (const size_t eid : eids) set_of.emplace(eid, LabelIds{});
    for (size_t t = 0; t < tet_capacity(); ++t) {
        if (!tuple_from_tet(t).is_valid(*this)) continue;
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(t, j);
            if (f.fid(*this) != 4 * t + j) continue; // a lower tet owns this face
            const auto& fa = m_face_attribute[f.fid(*this)];
            if (!fa.m_is_surface_fs) continue;
            for (const Tuple& e :
                 {f, f.switch_edge(*this), f.switch_vertex(*this).switch_edge(*this)}) {
                const auto it = set_of.find(e.eid(*this));
                if (it != set_of.end()) it->second.merge(fa.labels());
            }
        }
    }

    // Held to the input's own curves (InputCurves). An edge in the tubes around them -- every
    // input of its set with a curve of its own here, and the edge in each one's tube
    // (tagged_edge_leaves_tube()) -- is held there. That is the guarantee's own question, asked
    // with the predicate that then enforces it: an edge is held within eps of an order-2 curve
    // of its own inputs, not of the curve it came from, so no correspondence is needed.
    //
    // Any other edge is on a curve the input does not have: one the simplification made on one
    // input, or one where two or more inputs meet, whose curve in the input is the intersection
    // of the inputs, which only an arrangement of the original would give. It is held in a tube
    // around itself as it lies now, as every order-2 edge is with no simplification before the
    // insertion: the one-sided surface envelope cannot hold a curve against eroding, whoever
    // made it. Until 2026-11 an edge where inputs meet was left to the surface envelopes alone.
    // Both kinds share one tube per input of their set, so an edge stays within eps of an
    // order-2 curve of each of its inputs, the input's or the inserted one. The smoothing pull
    // asks each tube of the set, so an input without one cannot be in it.
    if (m_input_curves) {
        const InputCurves& in = *m_input_curves;
        // The tubes around `segments` into `V`, one per input of `sets` when there are several.
        const auto build_tubes = [&](const std::vector<Eigen::Vector3d>& V,
                                     const std::vector<Eigen::Vector2i>& segments,
                                     const std::vector<LabelIds>& sets) {
            LabelIds all;
            for (const LabelIds& s : sets) all.merge(s);
            m_order2_edge_envelope = make_input_envelope(exact);
            m_order2_edge_envelope->init(V, segments, eps);
            std::vector<std::shared_ptr<Envelope>> members;
            // One input: the union tube is that input's. Shared without per_input_envelopes.
            if (m_params.per_input_envelopes && all.count() > 1) {
                // members indexed by label id, up to the highest label of `all`
                for (size_t i = 0; i <= size_t(*(all.end() - 1)); ++i) {
                    std::vector<Eigen::Vector2i> own;
                    for (size_t s = 0; s < segments.size(); ++s) {
                        if (sets[s].contains(LabelId(i))) own.push_back(segments[s]);
                    }
                    if (own.empty()) {
                        members.push_back(nullptr); // no curve of its own, so no edge to hold
                        continue;
                    }
                    auto env = make_input_envelope(exact);
                    env->init(V, own, eps);
                    members.push_back(std::move(env));
                }
            }
            m_order2_input_envelopes.set(std::move(members));
        };
        LabelIds input_all;
        for (const LabelIds& s : in.order2_inputs) input_all.merge(s);
        if (!in.order2.empty()) build_tubes(in.V, in.order2, in.order2_inputs);

        std::vector<size_t> held, made;
        std::vector<Eigen::Vector2i> made_edges;
        size_t n_meet = 0;
        for (size_t k = 0; k < eids.size(); ++k) {
            const LabelIds& set = set_of.at(eids[k]);
            bool in_tubes = false;
            if (!in.order2.empty() && set.subset_of(input_all)) {
                FeatureEdgeAttributes only;
                only.add(FeatureEdgeAttributes::order2);
                only.labels(FeatureEdgeAttributes::order2) = set;
                in_tubes =
                    tagged_edge_leaves_tube(only, {{size_t(edges[k][0]), size_t(edges[k][1])}}) ==
                    0;
            }
            if (in_tubes) {
                held.push_back(eids[k]);
            } else {
                made.push_back(eids[k]);
                made_edges.push_back(edges[k]);
                n_meet += set.count() > 1;
            }
        }
        if (!made.empty()) {
            // The input's curves and the made ones, the latter at the mesh's positions.
            std::vector<Eigen::Vector3d> V = in.V;
            std::vector<Eigen::Vector2i> segments = in.order2;
            std::vector<LabelIds> sets = in.order2_inputs;
            std::map<int, int> index_of;
            const auto index = [&](const int v) {
                const auto [it, added] = index_of.emplace(v, int(V.size()));
                if (added) V.push_back(m_vertex_attribute[v].m_posf);
                return it->second;
            };
            for (size_t k = 0; k < made.size(); ++k) {
                const int a = index(made_edges[k][0]);
                const int b = index(made_edges[k][1]);
                segments.emplace_back(a, b);
                sets.push_back(set_of.at(made[k]));
            }
            build_tubes(V, segments, sets);
        }
        logger().info(
            "order-2 edges in the tubes around the input's own curves: {} of {}; {} on no curve "
            "of the input, held in tubes around themselves, {} of them where inputs meet",
            held.size(),
            eids.size(),
            made.size(),
            n_meet);
        if (held.empty() && made.empty()) {
            m_order2_edge_envelope = nullptr;
            m_order2_input_envelopes.set({});
            return 0;
        }
        enable_feature_edge_tracking();
        for (const std::vector<size_t>* tagged : {&held, &made}) {
            for (const size_t eid : *tagged) {
                auto& attr = m_feature_edge_attribute[eid];
                attr.add(FeatureEdgeAttributes::order2);
                attr.labels(FeatureEdgeAttributes::order2) = set_of.at(eid);
            }
        }
        return held.size() + made.size();
    }

    enable_feature_edge_tracking();
    for (const size_t eid : eids) {
        auto& attr = m_feature_edge_attribute[eid];
        attr.add(FeatureEdgeAttributes::order2);
        attr.labels(FeatureEdgeAttributes::order2) = set_of.at(eid);
    }

    std::vector<Eigen::Vector3d> v_posf(vert_capacity());
    for (size_t i = 0; i < vert_capacity(); ++i) v_posf[i] = m_vertex_attribute[i].m_posf;
    m_order2_edge_envelope = make_input_envelope(exact);
    m_order2_edge_envelope->init(v_posf, edges, eps);
    init_tagged_edge_input_envelopes(FeatureEdgeAttributes::order2, eids, eps, exact);
    return eids.size();
}

size_t TetOptimizerMesh::init_input_envelopes(
    const std::vector<Eigen::Vector3d>& V,
    const std::vector<Eigen::Vector3i>& F,
    const std::vector<LabelIds>& F_sets,
    const double eps,
    const bool exact)
{
    if (!m_params.per_input_envelopes) {
        m_input_envelopes.set({}); // shared: every face held to the union, m_envelope
        return 0;
    }
    // Each input from one source: its triangles among (V, F) when F_sets says which and it has
    // any, else the mesh's faces carrying it. Indexed by label id, grown to the highest seen.
    std::vector<std::vector<std::array<Eigen::Vector3d, 3>>> buckets;
    const auto bucket = [&](const LabelId b) -> std::vector<std::array<Eigen::Vector3d, 3>>& {
        if (buckets.size() <= b) buckets.resize(size_t(b) + 1);
        return buckets[b];
    };
    if (F_sets.size() == F.size()) {
        for (size_t r = 0; r < F.size(); ++r) {
            const auto& f = F[r];
            for (const LabelId b : F_sets[r]) bucket(b).push_back({{V[f[0]], V[f[1]], V[f[2]]}});
        }
    }
    std::vector<bool> from_rows(buckets.size());
    for (size_t b = 0; b < buckets.size(); ++b) from_rows[b] = !buckets[b].empty();
    for (const Tuple& f : get_faces()) {
        const LabelIds& set = m_face_attribute[f.fid(*this)].labels();
        if (set.none()) continue;
        const auto vs = get_face_vids(f);
        for (const LabelId b : set) {
            if (b < from_rows.size() && from_rows[b]) continue;
            bucket(b).push_back(
                {{m_vertex_attribute[vs[0]].m_posf,
                  m_vertex_attribute[vs[1]].m_posf,
                  m_vertex_attribute[vs[2]].m_posf}});
        }
    }
    size_t n = 0;
    for (size_t b = 0; b < buckets.size(); ++b) {
        if (!buckets[b].empty()) n = b + 1;
    }
    std::vector<std::shared_ptr<Envelope>> members;
    for (size_t b = 0; b < n; ++b) {
        if (buckets[b].empty()) {
            members.push_back(nullptr); // no face, so nothing to hold
            continue;
        }
        std::vector<Eigen::Vector3d> V_b;
        std::vector<Eigen::Vector3i> F_b;
        V_b.reserve(3 * buckets[b].size());
        F_b.reserve(buckets[b].size());
        for (const auto& t : buckets[b]) {
            const int k = int(V_b.size());
            V_b.insert(V_b.end(), t.begin(), t.end());
            F_b.emplace_back(k, k + 1, k + 2);
        }
        auto env = make_input_envelope(exact);
        env->init(V_b, F_b, eps);
        members.push_back(std::move(env));
    }
    m_input_envelopes.set(std::move(members));
    return n;
}

std::string TetOptimizerMesh::label_name(const size_t bit) const
{
    return fmt::format("label bit {}", bit);
}

namespace {
/// The names of the bits of `set`, ", "-separated, by `name`.
template <typename Name>
std::string label_names(const LabelIds& set, Name name)
{
    std::string out;
    for (const LabelId b : set) out += (out.empty() ? "" : ", ") + name(b);
    return out;
}
/// "name (count)" for each bit with simplices outside, ", "-separated.
template <typename Name>
std::string counts_by_name(const std::vector<size_t>& outside, Name name)
{
    std::string out;
    for (size_t b = 0; b < outside.size(); ++b) {
        if (outside[b] == 0) continue;
        out += fmt::format("{}{} ({})", out.empty() ? "" : ", ", name(b), outside[b]);
    }
    return out;
}
} // namespace

std::vector<char> TetOptimizerMesh::set_exact_positions(const ExactCoordinate& exact)
{
    std::vector<char> is_direct_point(vert_capacity(), 0);
    // Per-vertex, independent: each i writes only its own m_pos/m_posf/m_is_rounded/
    // is_direct_point; the rational->double conversion and the exact comparison read only local
    // data.
    threading::parallel_for(
        threading::range(0, vert_capacity()),
        [&](const threading::range& range) {
            for (size_t i = range.begin(); i < range.end(); ++i) {
                auto& va = m_vertex_attribute[i];
                for (int k = 0; k < 3; ++k) va.m_posf[k] = exact(i, k).to_double();
                const Vector3d& d = va.m_posf;
                const bool direct = (wmtk::Rational(d[0]) == exact(i, 0)) &&
                                    (wmtk::Rational(d[1]) == exact(i, 1)) &&
                                    (wmtk::Rational(d[2]) == exact(i, 2));
                is_direct_point[i] = direct ? 1 : 0;
                va.m_is_rounded = direct;
                // A direct point's exact position is its double one: store nothing.
                if (direct) {
                    va.set_pos_to_posf();
                } else {
                    va.set_pos(Vector3r(exact(i, 0), exact(i, 1), exact(i, 2)));
                }
            }
        },
        NUM_THREADS);
    return is_direct_point;
}

void TetOptimizerMesh::round_indirect_vertices(
    const std::vector<char>& is_direct_point,
    const ExactCoordinate& exact)
{
    auto& VA = m_vertex_attribute;

    // Round the indirect vertices in parallel. Rounding snaps m_pos to its double
    // and may not invert any incident tet, so it is not independent across adjacent
    // vertices and the old code did it serially (round() per vertex, an exact-
    // rational inversion check over each vertex's incident tets). Instead, snap all
    // indirect vertices at once and then revalidate/revert the few conflicts:
    //   1. snap every not-yet-rounded (indirect) vertex to its double (parallel);
    //   2. scan all tets (parallel) -- any inverted tet must contain an indirect
    //      vertex (a direct vertex never moves, so cannot cause an inversion), so
    //      revert those indirect vertices to their exact rational coordinate;
    //   3. repeat until no tet is inverted.
    // This terminates: every non-empty pass un-rounds at least one vertex, and the
    // all-rational mesh is valid. Direct points are skipped throughout.
    for_each_vertex([&](const Tuple& v) {
        const size_t i = v.vid(*this);
        if (!VA[i].m_is_rounded) {
            VA[i].set_pos_to_posf();
            VA[i].m_is_rounded = true;
        }
    });

    while (true) {
        // A flag per vertex rather than a shared appended list: a vertex is reachable
        // from several tets, so the old version took a lock per push and then pushed the
        // same vid repeatedly. Every write here stores the same value to a slot indexed
        // by vid, so the threads cannot disagree -- relaxed is enough, and the duplicates
        // collapse for free.
        std::vector<std::atomic<uint8_t>> to_revert(vert_capacity());
        for (auto& f : to_revert) {
            f.store(0, std::memory_order_relaxed);
        }

        std::atomic<bool> any{false};
        for_each_tetra([&](const Tuple& t) {
            if (is_inverted(t)) {
                for (const size_t vid : oriented_tet_vids(t)) {
                    if (!is_direct_point[vid] && m_vertex_attribute[vid].m_is_rounded) {
                        to_revert[vid].store(1, std::memory_order_relaxed);
                        any.store(true, std::memory_order_relaxed);
                    }
                }
            }
        });
        if (!any.load(std::memory_order_relaxed)) {
            break;
        }
        for (size_t vid = 0; vid < to_revert.size(); ++vid) {
            if (!to_revert[vid].load(std::memory_order_relaxed)) {
                continue;
            }
            if (m_vertex_attribute[vid].m_is_rounded) {
                m_vertex_attribute[vid].set_pos(
                    Vector3r(exact(vid, 0), exact(vid, 1), exact(vid, 2)));
                m_vertex_attribute[vid].m_is_rounded = false;
                m_all_rounded.store(false, std::memory_order_relaxed);
            }
        }
    }

    const auto vertices = get_vertices();
    size_t cnt_round_parallel = 0;
    for (const Tuple& v : vertices) {
        if (VA[v.vid(*this)].m_is_rounded) {
            ++cnt_round_parallel;
        }
    }

    // Final serial sweep: the parallel batch reverts a vertex whenever it lies in
    // any inverted tet, which can over-revert (a vertex may round fine once its
    // neighbours are committed). Retry the leftovers one at a time -- round() is a
    // no-op for the already-rounded majority, so this only pays for the few that
    // remain, and recovers vertices the batch conservatively reverted.
    for (const Tuple& v : vertices) {
        round(v);
    }

    size_t cnt_round = 0;
    for (const Tuple& v : vertices) {
        if (VA[v.vid(*this)].m_is_rounded) {
            ++cnt_round;
        }
    }

    logger().info(
        "Rounded vertices {}/{} (parallel {}, serial recovered {})",
        cnt_round,
        vertices.size(),
        cnt_round_parallel,
        cnt_round - cnt_round_parallel);
}

void TetOptimizerMesh::tag_bbox_faces(const Vector3d& box_min, const Vector3d& box_max)
{
    // In parallel. The per-face exact-rational corner test is the cost; on-bbox faces are rare,
    // so each chunk collects (vertex, bbox-side) pairs locally and merges once, and the
    // per-vertex vectors are appended serially. Each face is visited once, at the tet that owns
    // it, and nothing is materialised: the mesh is at its largest here.
    std::vector<std::pair<size_t, int>> bbox_vert_faces;
    std::mutex bbox_mutex;
    threading::parallel_for(
        threading::range(0, tet_capacity()),
        [&](const threading::range& r) {
            std::vector<std::pair<size_t, int>> local;
            for (size_t t = r.begin(); t < r.end(); ++t) {
                if (!tuple_from_tet(t).is_valid(*this)) continue;
                for (int j = 0; j < 4; ++j) {
                    const Tuple f = tuple_from_face(t, j);
                    if (f.fid(*this) != 4 * t + j) continue; // a lower tet owns this face
                    const auto vs = get_face_vertices(f);
                    const std::array<size_t, 3> vids = {
                        {vs[0].vid(*this), vs[1].vid(*this), vs[2].vid(*this)}};
                    int on_bbox = -1;
                    for (int k = 0; k < 3; k++) {
                        if (m_vertex_attribute[vids[0]].pos_coord_equals(k, box_min[k]) &&
                            m_vertex_attribute[vids[1]].pos_coord_equals(k, box_min[k]) &&
                            m_vertex_attribute[vids[2]].pos_coord_equals(k, box_min[k])) {
                            on_bbox = k * 2;
                            break;
                        }
                        if (m_vertex_attribute[vids[0]].pos_coord_equals(k, box_max[k]) &&
                            m_vertex_attribute[vids[1]].pos_coord_equals(k, box_max[k]) &&
                            m_vertex_attribute[vids[2]].pos_coord_equals(k, box_max[k])) {
                            on_bbox = k * 2 + 1;
                            break;
                        }
                    }
                    if (on_bbox < 0) continue;
                    assert(!f.switch_tetrahedron(*this)); // face must be on boundary
                    m_face_attribute[f.fid(*this)].m_is_bbox_fs = on_bbox;
                    for (const size_t vid : vids) local.emplace_back(vid, on_bbox);
                }
            }
            if (local.empty()) return;
            std::lock_guard<std::mutex> lk(bbox_mutex);
            bbox_vert_faces.insert(bbox_vert_faces.end(), local.begin(), local.end());
        },
        NUM_THREADS);
    for (const auto& [vid, on_bbox] : bbox_vert_faces) {
        m_vertex_attribute[vid].on_bbox_faces.push_back(on_bbox);
    }

    for_each_vertex([&](const Tuple& v) {
        wmtk::vector_unique(m_vertex_attribute[v.vid(*this)].on_bbox_faces);
    });
}

void TetOptimizerMesh::require_box_boundary(const std::string& who) const
{
    // See the declaration.
    size_t n_tracked = 0, n_free = 0;
    for (const Tuple& f : get_faces()) {
        if (f.switch_tetrahedron(*this)) continue;
        const auto& attr = m_face_attribute[f.fid(*this)];
        if (attr.m_is_surface_fs) {
            ++n_tracked;
        } else if (attr.m_is_bbox_fs < 0) {
            ++n_free;
        }
    }
    if (n_tracked == 0 && n_free == 0) return;
    log_and_throw_error(
        "{} tracked faces of the tagged mesh lie on its boundary, as a filtered mesh's do, and {} "
        "untracked boundary faces in no plane of its bounding box: {} takes a mesh that fills its "
        "box (an output with filter \"none\"), its tracked faces inside, and holds the domain's "
        "wall by the box rule, a box's faces only; give a filtered mesh's surfaces to tetwild as "
        "inputs",
        n_tracked,
        n_free,
        who);
}

void TetOptimizerMesh::require_reference_face_labels(
    const std::vector<LabelIds>& reference_labels) const
{
    LabelIds held, given;
    for (const Tuple& f : get_faces()) {
        const auto& attr = m_face_attribute[f.fid(*this)];
        if (attr.m_is_surface_fs) held.merge(attr.labels());
    }
    for (const LabelIds& s : reference_labels) given.merge(s);
    LabelIds missing = held;
    missing.erase_if([&](const LabelId l) { return given.contains(l); });
    if (!missing.none()) {
        log_and_throw_error(
            "envelope: no triangle of it is labelled {}, which this mesh's faces carry; an "
            "envelope must carry every label of the mesh it comes with",
            label_names(missing, [&](size_t b) { return label_name(b); }));
    }
}

void TetOptimizerMesh::init_reference_feature_tubes(const double eps, const bool exact)
{
    using EdgeTags = FeatureEdgeAttributes;
    LabelIds held, given;
    if (m_track_feature_edges) {
        for (const Tuple& e : get_edges()) {
            const auto& attr = m_feature_edge_attribute[e.eid(*this)];
            if (attr.has(EdgeTags::feature)) held.merge(attr.labels(EdgeTags::feature));
        }
    }
    const utils::FeatureInputs& c = m_reference_curves;
    for (const int k : c.edge_input) {
        if (k >= 0 && k <= 0xFFFF) given.insert(LabelId(k));
    }
    const auto name = [&](size_t b) {
        return b < m_feature_edge_names.size() ? m_feature_edge_names[b]
                                               : fmt::format("feature input {}", b);
    };
    LabelIds missing = held;
    missing.erase_if([&](const LabelId l) { return given.contains(l); });
    if (!missing.none()) {
        log_and_throw_error(
            "envelope: no edge of it is labelled {}, which this mesh's feature curves carry; an "
            "envelope must carry every label of the mesh it comes with",
            label_names(missing, name));
    }
    if (held.none()) return;
    std::vector<Eigen::Vector2i> all;
    for (const auto& e : c.edges) all.emplace_back(int(e[0]), int(e[1]));
    m_feature_envelope = make_input_envelope(exact);
    m_feature_envelope->init(c.edge_vertices, all, eps);
    // Per input where tag_feature_edges() built them, over the same inputs.
    if (!m_feature_input_envelopes.empty()) {
        std::vector<std::shared_ptr<Envelope>> members;
        for (size_t i = 0; i < m_feature_input_envelopes.size(); ++i) {
            std::vector<Eigen::Vector2i> own;
            for (size_t s = 0; s < c.edges.size(); ++s) {
                if (size_t(c.edge_input[s]) == i) own.push_back(all[s]);
            }
            if (own.empty()) {
                members.push_back(nullptr); // no curve of the label, so no edge carries it
                continue;
            }
            auto env = make_input_envelope(exact);
            env->init(c.edge_vertices, own, eps);
            members.push_back(std::move(env));
        }
        m_feature_input_envelopes.set(std::move(members));
    }
    logger().info(
        "envelope: feature tubes around the reference's {} curve segments (eps {:.6})",
        c.edges.size(),
        eps);
}

void TetOptimizerMesh::check_reference_containment(const double eps) const
{
    // Per label, the held faces outside its envelope; a face outside any of its labels' is
    // one face outside. Each member asked on its own: inside their intersection is inside each.
    // Indexed by label id, grown to the highest counted.
    const auto bump = [](std::vector<size_t>& v, const LabelId b) {
        if (v.size() <= b) v.resize(size_t(b) + 1, 0);
        ++v[b];
    };
    std::vector<size_t> faces_outside;
    size_t n_faces = 0;
    for (const Tuple& f : get_faces()) {
        const auto& attr = m_face_attribute[f.fid(*this)];
        if (!attr.m_is_surface_fs) continue;
        const auto vs = get_face_vids(f);
        const std::array<Vector3d, 3> tri = {
            {m_vertex_attribute[vs[0]].m_posf,
             m_vertex_attribute[vs[1]].m_posf,
             m_vertex_attribute[vs[2]].m_posf}};
        bool outside = false;
        for (const LabelId b : attr.labels()) {
            const Envelope* env = m_input_envelopes.empty()      ? m_envelope.get()
                                  : b < m_input_envelopes.size() ? m_input_envelopes.member(b).get()
                                                                 : nullptr;
            if (env && !env->is_outside(tri)) continue;
            bump(faces_outside, b);
            outside = true;
        }
        n_faces += outside;
    }
    // The feature edges, in the tubes of their feature inputs, as tagged_edge_leaves_tube()
    // holds them.
    using EdgeTags = FeatureEdgeAttributes;
    std::vector<size_t> edges_outside;
    size_t n_edges = 0;
    if (m_track_feature_edges) {
        for (const Tuple& e : get_edges()) {
            const auto& attr = m_feature_edge_attribute[e.eid(*this)];
            if (!attr.has(EdgeTags::feature)) continue;
            const std::array<Vector3d, 2> segment = {
                {m_vertex_attribute[e.vid(*this)].m_posf,
                 m_vertex_attribute[e.switch_vertex(*this).vid(*this)].m_posf}};
            bool outside = false;
            for (const LabelId b : attr.labels(EdgeTags::feature)) {
                const Envelope* env = m_feature_input_envelopes.empty() ? m_feature_envelope.get()
                                      : b < m_feature_input_envelopes.size()
                                          ? m_feature_input_envelopes.member(b).get()
                                          : nullptr;
                if (env && !env->is_outside(segment)) continue;
                bump(edges_outside, b);
                outside = true;
            }
            n_edges += outside;
        }
    }
    if (n_faces == 0 && n_edges == 0) {
        logger().info(
            "envelope: every held face and feature edge received lies in the reference's "
            "envelopes of its labels (eps {:.6})",
            eps);
        return;
    }
    const auto feature_name = [&](size_t b) {
        return b < m_feature_edge_names.size() ? m_feature_edge_names[b]
                                               : fmt::format("feature input {}", b);
    };
    std::string what;
    if (n_faces > 0) {
        what = fmt::format(
            "{} held faces outside the envelopes of their labels: {}",
            n_faces,
            counts_by_name(faces_outside, [&](size_t b) { return label_name(b); }));
    }
    if (n_edges > 0) {
        what += fmt::format(
            "{}{} feature edges outside the tubes of their labels: {}",
            what.empty() ? "" : "; ",
            n_edges,
            counts_by_name(edges_outside, feature_name));
    }
    log_and_throw_error(
        "envelope: the mesh received does not lie in the reference at this run's eps {:.6g} "
        "(feature tubes {:.6g}): {}. The sender held them to a wider envelope; give this run an "
        "eps at least the sender's, or no envelope",
        eps,
        m_feature_envelope ? m_feature_envelope->eps() : eps,
        what);
}

void TetOptimizerMesh::init_tagged_edge_input_envelopes(
    const FeatureEdgeAttributes::Kind k,
    const std::vector<size_t>& eids,
    const double eps,
    const bool exact)
{
    InputEnvelopes& tubes =
        k == FeatureEdgeAttributes::feature ? m_feature_input_envelopes : m_order2_input_envelopes;
    LabelIds all;
    for (const size_t eid : eids) all.merge(m_feature_edge_attribute[eid].labels(k));
    if (!m_params.per_input_envelopes || all.count() <= 1) {
        // One input (or none): the union tube is that input's. Shared without
        // per_input_envelopes.
        tubes.set({});
        return;
    }
    std::vector<Eigen::Vector3d> v_posf(vert_capacity());
    for (size_t i = 0; i < vert_capacity(); ++i) v_posf[i] = m_vertex_attribute[i].m_posf;
    std::vector<std::shared_ptr<Envelope>> members;
    // members indexed by label id, up to the highest label of `all`
    for (size_t i = 0; i <= size_t(*(all.end() - 1)); ++i) {
        std::vector<Eigen::Vector2i> edges;
        for (const size_t eid : eids) {
            if (!m_feature_edge_attribute[eid].labels(k).contains(LabelId(i))) continue;
            const Tuple e = tuple_from_edge(eid / 6, int(eid % 6));
            edges.emplace_back(int(e.vid(*this)), int(e.switch_vertex(*this).vid(*this)));
        }
        if (edges.empty()) {
            members.push_back(nullptr); // no edge of the kind to hold
            continue;
        }
        auto env = make_input_envelope(exact);
        env->init(v_posf, edges, eps);
        members.push_back(std::move(env));
    }
    logger().info(
        "{} tubes: one per input, {} inputs",
        k == FeatureEdgeAttributes::feature ? "feature" : "order-2",
        members.size());
    tubes.set(std::move(members));
}

bool TetOptimizerMesh::holds_order2_edge_at(const std::array<size_t, 2>& vids) const
{
    // The tracked faces at the edge, found as get_num_surface_faces_for_edge() counts them.
    if (!vertex_is_on_surface(vids[0]) || !vertex_is_on_surface(vids[1])) return false;
    std::vector<size_t> link_vs;
    for (const size_t tid : get_incident_tids_for_edge(vids[0], vids[1])) {
        for (const size_t v : oriented_tet_vids(tid)) {
            if (v != vids[0] && v != vids[1]) link_vs.push_back(v);
        }
    }
    wmtk::vector_unique(link_vs);
    std::vector<LabelIds> labels;
    for (const size_t v : link_vs) {
        const size_t fid = std::get<1>(tuple_from_face({{vids[0], vids[1], v}}));
        if (face_is_on_surface(fid)) labels.push_back(m_face_attribute[fid].labels());
    }
    if (labels.empty()) return false;
    return holds_order2_edge(labels.size()) || some_label_on_one(labels);
}

std::vector<std::array<size_t, 3>> TetOptimizerMesh::tracked_faces_at(const size_t vid) const
{
    std::vector<std::array<size_t, 3>> faces;
    if (!m_vertex_attribute.at(vid).m_is_on_surface) return faces;
    const simplex::SimplexCollection surf = get_surface_faces_for_vertex(vid); // named: see faces()
    for (const simplex::Face& f : surf.faces()) faces.push_back(f.vertices());
    return faces;
}

utils::InputCover<3>::Holder TetOptimizerMesh::cover_holder(const std::array<size_t, 3>& f) const
{
    const auto& VA = m_vertex_attribute;
    return {{VA.at(f[0]).m_posf, VA.at(f[1]).m_posf, VA.at(f[2]).m_posf}};
}

bool TetOptimizerMesh::face_holds(const Tuple& f, const int label) const
{
    return label < 0 || m_face_attribute.at(f.fid(*this)).labels().contains(LabelId(label));
}

std::pair<double, double> TetOptimizerMesh::cover_input(
    const std::vector<Eigen::Vector3d>& V,
    const std::vector<Eigen::Vector3i>& F,
    const std::vector<LabelIds>& F_labels,
    const double eps)
{
    if (!m_cover_input) {
        m_face_attr_group.add(&m_face_cover);
        m_face_cover.resize(m_face_attribute.size());
    }
    m_cover_input = true;
    for (size_t f = 0; f < m_face_cover.size(); ++f) set_face_cover(f, {});
    std::vector<std::array<int, 3>> edges; // {label, a, b}
    for (size_t f = 0; f < F.size(); ++f) {
        for (int j = 0; j < 3; ++j) {
            const int v = F[f][j], w = F[f][(j + 1) % 3];
            const int a = std::min(v, w), b = std::max(v, w);
            if (F_labels.size() != F.size() || F_labels[f].none())
                edges.push_back({{-1, a, b}});
            else
                for (const LabelId l : F_labels[f]) edges.push_back({{int(l), a, b}});
        }
    }
    wmtk::vector_unique(edges);
    std::vector<utils::InputCover<3>::Segment> input;
    m_cover_labels.clear();
    for (const auto& [label, a, b] : edges) {
        input.push_back({{V[a], V[b]}});
        m_cover_labels.push_back(label);
    }
    m_input_cover = utils::InputCover<3>(std::move(input), eps);

    std::vector<Eigen::Vector3d> P(vert_capacity());
    for (size_t v = 0; v < P.size(); ++v) P[v] = m_vertex_attribute[v].m_posf;
    std::vector<Tuple> faces;
    std::vector<Eigen::Vector3i> S;
    double size = 0;
    for (const Tuple& f : get_faces()) {
        if (!m_face_attribute[f.fid(*this)].m_is_surface_fs) continue;
        faces.push_back(f);
        const auto vs = get_face_vids(f);
        S.emplace_back(int(vs[0]), int(vs[1]), int(vs[2]));
        size += (P[vs[1]] - P[vs[0]]).norm();
    }
    double held = 0, not_held = 0;
    if (S.empty()) {
        for (const auto& [a, b] : m_input_cover.input()) not_held += (b - a).norm();
    } else {
        size = std::max(4 * size / double(S.size()), eps);
        Envelope tracked(false);
        tracked.init(P, S, eps);
        std::vector<int64_t> nearby;
        std::vector<utils::InputCover<3>::Holder> at;
        std::vector<std::pair<size_t, utils::InputCover<3>::Piece>> out;
        const Eigen::Vector3d reach = Eigen::Vector3d::Constant(1.0001 * eps);
        for (uint32_t i = 0; i < m_input_cover.input().size(); ++i) {
            const auto& [a, b] = m_input_cover.input()[i];
            const double l = (b - a).norm();
            // A long edge part by part: its box holds a whole side of a cube.
            const int n = std::max(1, int(std::ceil(l / size)));
            for (int k = 0; k < n; ++k) {
                const double t0 = double(k) / n, t1 = double(k + 1) / n;
                const Eigen::Vector3d p = a + t0 * (b - a), q = a + t1 * (b - a);
                tracked.primitives_in_box(
                    Eigen::Vector3d(p.cwiseMin(q) - reach),
                    Eigen::Vector3d(p.cwiseMax(q) + reach),
                    nearby);
                at.clear();
                for (const int64_t s : nearby) at.push_back({{P[S[s][0]], P[S[s][1]], P[S[s][2]]}});
                const auto own_input = [&](const uint32_t, const size_t j) {
                    return face_holds(faces[nearby[j]], m_cover_labels[i]);
                };
                CoverList part{{i, t0, t1}};
                const double lost = m_input_cover.hand_over(part, at, own_input, out, false);
                held += (t1 - t0 - lost) * l;
                not_held += lost * l;
                for (const auto& [j, piece] : out)
                    m_face_cover[faces[nearby[j]].fid(*this)].push_back(piece);
            }
        }
    }
    logger().info(
        "input edges held near the output: {:.6} of their length within {:.6}; {:.6} farther "
        "already, not held",
        held,
        eps,
        not_held);
    m_cover_length = held;
    return {held, not_held};
}

void TetOptimizerMesh::report_covered_input() const
{
    if (!m_cover_input) return;
    const auto [length, worst] = covered_input();
    // The slack hand_over() takes as rounding, once per time a stretch is handed on.
    const bool kept = length >= (1 - 1e-3) * m_cover_length && worst < 1.01;
    logger().log(
        kept ? spdlog::level::info : spdlog::level::warn,
        "input edges held near the output: {:.6} of {:.6}, the farthest {:.4} eps from it",
        length,
        m_cover_length,
        worst);
}

std::pair<double, double> TetOptimizerMesh::covered_input() const
{
    double length = 0, worst = 0;
    if (!m_cover_input) return {0, 0};
    for (const Tuple& f : get_faces()) {
        const size_t fid = f.fid(*this);
        if (!m_face_attribute.at(fid).m_is_surface_fs) continue;
        const auto s = cover_holder(get_face_vids(f));
        for (const auto& p : m_face_cover.at(fid)) {
            if (!face_holds(f, m_cover_labels[p.segment])) continue;
            const auto& [a, b] = m_input_cover.input()[p.segment];
            length += (p.t1 - p.t0) * (b - a).norm();
            for (const double t : {p.t0, p.t1})
                worst = std::max(worst, utils::InputCover<3>::distance2(a + t * (b - a), s));
        }
    }
    return {length, std::sqrt(worst) / m_input_cover.eps()};
}

bool TetOptimizerMesh::hand_over_cover(
    const std::vector<std::array<size_t, 3>>& faces,
    CoverList& pieces,
    std::vector<std::pair<size_t, CoverList>>* kept,
    const bool refuse)
{
    if (pieces.empty()) return true;
    std::vector<Tuple> tuples;
    std::vector<utils::InputCover<3>::Holder> at;
    for (const auto& f : faces) {
        tuples.push_back(std::get<0>(tuple_from_face(f)));
        at.push_back(cover_holder(f));
    }
    const auto own_input = [&](const uint32_t s, const size_t k) {
        // A split, which refuses nothing, hands to the halves of the face that held.
        return !refuse || face_holds(tuples[k], m_cover_labels[s]);
    };
    thread_local std::vector<std::pair<size_t, utils::InputCover<3>::Piece>> out;
    if (m_input_cover.hand_over(pieces, at, own_input, out, refuse) > 0 && refuse) return false;
    if (kept) {
        for (auto& [fid, pieces_kept] : *kept) m_face_cover[fid] = std::move(pieces_kept);
    }
    for (const auto& [k, p] : out) m_face_cover[tuples[k].fid(*this)].push_back(p);
    return true;
}

bool TetOptimizerMesh::smoothing_covers_input(const size_t vid)
{
    if (!m_cover_input) return true;
    const auto faces = tracked_faces_at(vid);
    CoverList pieces;
    std::vector<std::pair<size_t, CoverList>> kept; // those that lose some
    for (const auto& f : faces) {
        const size_t fid = std::get<1>(tuple_from_face(f));
        const CoverList& list = m_face_cover.at(fid);
        if (list.empty()) continue;
        const auto s = cover_holder(f);
        CoverList keeps;
        for (const auto& p : list) (m_input_cover.holds(s, p) ? keeps : pieces).push_back(p);
        if (keeps.size() < list.size()) kept.emplace_back(fid, std::move(keeps));
    }
    return hand_over_cover(faces, pieces, &kept);
}

void TetOptimizerMesh::cache_covers(const std::vector<size_t>& tids, FaceCovers& covers) const
{
    covers.clear();
    for (const size_t t : tids) {
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(t, j);
            const CoverList& list = m_face_cover.at(f.fid(*this));
            if (list.empty() || !m_face_attribute.at(f.fid(*this)).m_is_surface_fs) continue;
            auto vids = get_face_vids(f);
            std::sort(vids.begin(), vids.end());
            covers.try_emplace(vids, list);
        }
    }
}

bool TetOptimizerMesh::restore_covers(
    const std::vector<size_t>& tids,
    const FaceCovers& covers,
    const std::array<size_t, 4>* flip)
{
    for (const size_t t : tids) {
        for (int j = 0; j < 4; ++j) {
            const Tuple f = tuple_from_face(t, j);
            auto vids = get_face_vids(f);
            std::sort(vids.begin(), vids.end());
            const auto it = covers.find(vids);
            set_face_cover(f.fid(*this), it == covers.end() ? CoverList{} : it->second);
        }
    }
    if (!flip) return true;
    const auto& [a, b, c, d] = *flip;
    CoverList pieces;
    for (const size_t x : {c, d}) {
        std::array<size_t, 3> old{{a, b, x}};
        std::sort(old.begin(), old.end());
        if (const auto it = covers.find(old); it != covers.end())
            pieces.insert(pieces.end(), it->second.begin(), it->second.end());
    }
    return hand_over_cover({{{a, c, d}}, {{b, c, d}}}, pieces);
}

void TetOptimizerMesh::drop_stale_order2_tags(
    const std::map<std::array<size_t, 2>, FeatureEdgeAttributes>& cache,
    const size_t v_old,
    const size_t v_new)
{
    for (const auto& [pair, tags] : cache) {
        if (!tags.has(FeatureEdgeAttributes::order2)) continue;
        std::array<size_t, 2> p = pair;
        for (size_t& v : p) {
            if (v == v_old) v = v_new;
        }
        if (p[0] == p[1]) continue; // the collapsed edge itself
        const Tuple e = tuple_from_edge(p);
        if (!e.is_valid(*this)) continue;
        auto& attr = m_feature_edge_attribute[e.eid(*this)];
        if (attr.has(FeatureEdgeAttributes::order2) && !holds_order2_edge_at(p)) {
            attr.remove(FeatureEdgeAttributes::order2);
        }
    }
}

size_t TetOptimizerMesh::tagged_edges_outside(const FeatureEdgeAttributes::Kind k) const
{
    const Envelope* env = tagged_edge_envelope(k);
    if (!m_track_feature_edges || !env) return 0;
    size_t n = 0;
    for (const Tuple& e : get_edges()) {
        FeatureEdgeAttributes only = m_feature_edge_attribute[e.eid(*this)];
        if (!only.has(k)) continue;
        only.m_kinds = k; // in the tubes of its input set, as the operations hold it
        const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
        n += tagged_edge_leaves_tube(only, {{a, b}}) != 0;
    }
    return n;
}

size_t TetOptimizerMesh::substructure_order_of_edge(const std::array<size_t, 2>& vids) const
{
    size_t order = TetMesh::substructure_order_of_edge(vids);
    if (order < 2 && m_track_feature_edges) {
        const Tuple e = tuple_from_edge(vids);
        if (e.is_valid(*this) && m_feature_edge_attribute[e.eid(*this)].is_tagged()) {
            order = 2;
        }
    }
    return order;
}

size_t TetOptimizerMesh::substructure_order_of_vertex(const size_t vid) const
{
    size_t order = TetMesh::substructure_order_of_vertex(vid);
    // An anchor is a point of the substructure, on a curve or not: two anchors, or an anchor and
    // a curve, never merge under the condition. vid's own attribute, so fan-local as below.
    // Until 2026-11 an input point off the curves was order 0 or 1, and a collapse merged it
    // into another input point or a curve's end in its ball
    // (input-points-stay-apart-under-preserve-topology).
    if (order < 3 && m_track_feature_points &&
        m_feature_point_attribute[vid].m_feature_point_id != NO_FEATURE_POINT) {
        return 3;
    }
    if (order < 3 && m_track_feature_edges) {
        // The tagged edges at vid, read from vid's own fan alone. The link condition asks this
        // of the link vertices of the collapsing edge, whose neighbours u lie two steps from it,
        // outside the collapse's lock: tuple_from_edge({vid, u}) and eid() read fan(u), which
        // another collapse, or its rollback, may be rewriting. Measured 2026-11-05, double_sphere
        // at 8 threads: ThreadSanitizer flagged this read, and on the mac-mini (libc++'s move
        // assignment empties the fan first) 6 runs in 25 threw "empty tet vector"; read from
        // vid's fan, 0 in 25. Same answer: an edge's slot is its lowest tet's tid * 6 + local
        // index, and the fan is sorted ascending (eid() relies on it too), so the first tet of
        // vid's fan holding u is that tet.
        size_t n_tagged = 0;
        std::vector<size_t> seen;
        for (const size_t tid : get_one_ring_tids_for_vertex(vid)) {
            for (int j = 0; j < 6; ++j) {
                const Tuple e = tuple_from_edge(tid, j);
                const size_t a = e.vid(*this);
                const size_t b = e.switch_vertex(*this).vid(*this);
                if (a != vid && b != vid) continue;
                const size_t u = a == vid ? b : a;
                if (std::find(seen.begin(), seen.end(), u) != seen.end()) continue;
                seen.push_back(u);
                if (m_feature_edge_attribute[tid * 6 + j].is_tagged()) ++n_tagged;
            }
        }
        if (n_tagged == 2) {
            order = std::max<size_t>(order, 2);
        } else if (n_tagged == 1 || n_tagged >= 3) {
            order = 3; // curve endpoint or junction
        }
    }
    return order;
}

void TetOptimizerMesh::substructure_feature_neighbors(const size_t vid, std::vector<size_t>& out)
    const
{
    if (!m_track_feature_edges) {
        return;
    }
    for (const size_t u : get_one_ring_vids_for_vertex(vid)) {
        const Tuple e = tuple_from_edge({{vid, u}});
        if (e.is_valid(*this) && m_feature_edge_attribute[e.eid(*this)].is_tagged()) {
            out.push_back(u);
        }
    }
}

namespace {
/// tagged_edge_leaves_tube()'s walk over the kinds and their tubes, asking `outside` of each.
template <class Outside>
uint8_t leaves_tube(
    const TetOptimizerMesh& m,
    const TetOptimizerMesh::FeatureEdgeAttributes& tags,
    Outside&& outside)
{
    using FeatureEdgeAttributes = TetOptimizerMesh::FeatureEdgeAttributes;
    for (const auto k : {FeatureEdgeAttributes::feature, FeatureEdgeAttributes::order2}) {
        if (!tags.has(k)) {
            continue;
        }
        // Every tube of its input set, as a face is held to every envelope of its set. Member
        // by member: the faces' IntersectionEnvelope has no segment test.
        const InputEnvelopes& per_input = m.tagged_edge_input_envelopes(k);
        const LabelIds& set = tags.labels(k);
        if (!per_input.empty() && !set.none()) {
            for (const LabelId i : set) {
                if (i >= per_input.size()) continue;
                const auto& env = per_input.member(i);
                if (env && outside(*env)) return k;
            }
            continue;
        }
        const Envelope* env = m.tagged_edge_envelope(k);
        if (env && outside(*env)) {
            return k;
        }
    }
    return 0;
}
} // namespace

uint8_t TetOptimizerMesh::tagged_edge_leaves_tube(
    const FeatureEdgeAttributes& tags,
    const Eigen::Vector3d& a,
    const Eigen::Vector3d& b) const
{
    const std::array<Eigen::Vector3d, 2> segment = {{a, b}};
    return leaves_tube(*this, tags, [&](const Envelope& env) { return env.is_outside(segment); });
}

uint8_t TetOptimizerMesh::tagged_edge_leaves_tube(
    const FeatureEdgeAttributes& tags,
    const std::array<size_t, 2>& vids) const
{
    return leaves_tube(*this, tags, [&](const Envelope& env) {
        return vertices_outside(env, vids);
    });
}

std::shared_ptr<Envelope> TetOptimizerMesh::make_input_envelope(const bool exact) const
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

bool TetOptimizerMesh::vertices_outside(const Envelope& env, const std::array<size_t, 3>& vids)
    const
{
    const auto& VA = m_vertex_attribute;
    if (env.zero_width &&
        !(VA[vids[0]].m_is_rounded && VA[vids[1]].m_is_rounded && VA[vids[2]].m_is_rounded)) {
        return env.is_outside_exact(
            std::array<Vector3r, 3>{{VA[vids[0]].pos(), VA[vids[1]].pos(), VA[vids[2]].pos()}});
    }
    return env.is_outside(
        std::array<Eigen::Vector3d, 3>{
            {VA[vids[0]].m_posf, VA[vids[1]].m_posf, VA[vids[2]].m_posf}});
}

bool TetOptimizerMesh::vertices_outside(const Envelope& env, const std::array<size_t, 2>& vids)
    const
{
    const auto& VA = m_vertex_attribute;
    if (env.zero_width && !(VA[vids[0]].m_is_rounded && VA[vids[1]].m_is_rounded)) {
        return env.is_outside_exact(
            std::array<Vector3r, 2>{{VA[vids[0]].pos(), VA[vids[1]].pos()}});
    }
    return env.is_outside(std::array<Eigen::Vector3d, 2>{{VA[vids[0]].m_posf, VA[vids[1]].m_posf}});
}

bool TetOptimizerMesh::vertices_outside(const Envelope& env, const size_t vid) const
{
    const auto& v = m_vertex_attribute[vid];
    if (env.zero_width && !v.m_is_rounded) return env.is_outside_exact(v.pos());
    return env.is_outside(v.m_posf);
}

bool TetOptimizerMesh::held_at_vertex(const size_t vid) const
{
    if (vertex_is_on_surface(vid)) {
        const simplex::SimplexCollection surf = get_surface_faces_for_vertex(vid);
        for (const simplex::Face& f : surf.faces()) {
            const auto& fv = f.vertices();
            const size_t fid = std::get<1>(tuple_from_face(fv));
            if (surface_triangle_is_outside(fv[0], fv[1], fv[2], m_face_attribute[fid])) {
                return false;
            }
        }
    }
    if (!feature_edges_at_vertex_inside(vid)) return false;
    return feature_point_ball_contains(vid, m_vertex_attribute[vid].m_posf);
}

bool TetOptimizerMesh::vertex_kept_exact(const size_t vid)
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

bool TetOptimizerMesh::feature_edges_at_vertex_inside(const size_t vid) const
{
    if (!m_track_feature_edges || (!m_feature_envelope && !m_order2_edge_envelope)) {
        return true;
    }
    for (const size_t u : get_one_ring_vids_for_vertex(vid)) {
        const Tuple e = tuple_from_edge({{vid, u}});
        if (!e.is_valid(*this)) {
            continue;
        }
        const FeatureEdgeAttributes& tags = m_feature_edge_attribute[e.eid(*this)];
        if (tags.is_tagged() && tagged_edge_leaves_tube(tags, {{vid, u}}) != 0) {
            return false;
        }
    }
    return true;
}

bool TetOptimizerMesh::anchor_feature_point(const size_t vid, const double radius)
{
    return anchor_feature_point(vid, radius, m_vertex_attribute[vid].m_posf);
}

bool TetOptimizerMesh::anchor_feature_point(
    const size_t vid,
    const double radius_given,
    const Vector3d& centre)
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
    m_curve_feature_point.push_back(0);
    return true;
}

void TetOptimizerMesh::set_reference_points(const MatrixXd& P, const std::vector<LabelIds>& labels)
{
    assert(labels.size() == size_t(P.rows()));
    ReferencePoints ref;
    for (Eigen::Index i = 0; i < P.rows(); ++i) ref.V.emplace_back(P(i, 0), P(i, 1), P(i, 2));
    ref.labels = labels;
    logger().info("reference: {} input points", ref.V.size());
    m_reference_points = std::move(ref);
}

size_t TetOptimizerMesh::anchor_feature_points(
    const std::vector<size_t>& input_point_vids,
    const double order2_radius,
    const double feature_radius)
{
    // {vertex, radius, centre, a feature point of the curve history}: the curve endpoints and
    // junctions first, then the input points.
    std::vector<std::tuple<size_t, double, Vector3d, bool>> anchors;
    size_t n_ends = 0, n_junctions = 0, n_input_ends = 0, n_touching = 0;
    // With the input's own curves (InputCurves), a curve end or junction is the input's only
    // where one of its curve points is in the ball, and the ball is centred there; any other
    // the simplification made, and its ball is centred where it is. An input point is the
    // input's whatever its curves, and keeps its own position.
    std::unique_ptr<KNN> input_curve_points;
    std::vector<bool> is_input_point;
    size_t n_not_input = 0;
    if (m_input_curves) {
        if (!m_input_curves->points.empty()) {
            input_curve_points = std::make_unique<KNN>(m_input_curves->points);
        }
        is_input_point.assign(vert_capacity(), false);
        for (const size_t vid : input_point_vids) {
            if (vid < vert_capacity()) is_input_point[vid] = true;
        }
    }
    for (const Tuple& t : get_vertices()) {
        const size_t vid = t.vid(*this);
        size_t n_tagged = 0, n_feature = 0;
        uint8_t kinds = 0;
        // Per kind, each tagged edge's labels: one input's curve ends where a label of a kind is
        // on exactly one of them (some_label_on_one()).
        std::vector<LabelIds> feature_sets, order2_sets;
        if (m_track_feature_edges) {
            for (const size_t u : get_one_ring_vids_for_vertex(vid)) {
                const Tuple e = tuple_from_edge({{vid, u}});
                if (!e.is_valid(*this)) continue;
                const FeatureEdgeAttributes& a = m_feature_edge_attribute[e.eid(*this)];
                if (!a.is_tagged()) continue;
                ++n_tagged;
                n_feature += a.has(FeatureEdgeAttributes::feature);
                kinds |= a.m_kinds;
                feature_sets.push_back(a.m_feature_inputs);
                order2_sets.push_back(a.m_order2_inputs);
            }
        }
        double r = std::numeric_limits<double>::infinity();
        bool curve_point = false;
        if (n_tagged == 0) {
            // Sheets touching, no tagged edge: held at the surfaces' radius, if the application
            // holds them (holds_touching_sheets()).
            if (!holds_touching_sheets() || !vertex_is_on_surface(vid) ||
                compute_vertex_order(vid) != 3) {
                continue;
            }
            ++n_touching;
            r = order2_radius;
        } else {
            const bool feature_ends = some_label_on_one(feature_sets);
            const bool input_ends = feature_ends || some_label_on_one(order2_sets);
            if (n_tagged == 2 && !input_ends) continue;
            // An end or a junction of the feature curves themselves (curves_from_input()'s rule
            // on the input), or where one of them ends against another, not one where a feature
            // curve only passes an order-2 curve.
            curve_point = n_feature == 1 || n_feature >= 3 || feature_ends;
            ++(n_tagged == 1 ? n_ends : n_tagged == 2 ? n_input_ends : n_junctions);
            if (kinds & FeatureEdgeAttributes::order2) r = std::min(r, order2_radius);
            if (kinds & FeatureEdgeAttributes::feature) r = std::min(r, feature_radius);
        }
        const Vector3d& p = m_vertex_attribute[vid].m_posf;
        if (m_input_curves && !is_input_point[vid]) {
            // The nearest curve point, tested as the anchor will hold it
            // (feature_point_ball_contains()).
            uint32_t nearest = 0;
            double sq = 0;
            if (input_curve_points) input_curve_points->nearest_neighbor(p, nearest, sq);
            if (!input_curve_points ||
                (p - m_input_curves->points[nearest]).squaredNorm() > r * r) {
                // A curve end or junction the simplification made: anchored where it is,
                // since the tube along a curve cannot stop it eroding from its end.
                ++n_not_input;
                anchors.emplace_back(vid, r, p, curve_point);
                continue;
            }
            anchors.emplace_back(vid, r, m_input_curves->points[nearest], curve_point);
            continue;
        }
        anchors.emplace_back(vid, r, p, curve_point);
    }
    // With the reference's points (ReferencePoints), an input point's ball is centred on the
    // nearest of them of its label in it, tested as the anchor will hold it; one with none is
    // counted by label, and refused below.
    std::map<int, size_t> n_unmatched;
    for (size_t k = 0; k < input_point_vids.size(); ++k) {
        const size_t vid = input_point_vids[k];
        if (vid >= vert_capacity()) {
            log_and_throw_error("Input point vertex id {} out of range", vid);
        }
        double r = feature_radius;
        if (vertex_has_edge_of_kind(vid, FeatureEdgeAttributes::order2)) {
            r = std::min(r, order2_radius);
        }
        const Vector3d& p = m_vertex_attribute[vid].m_posf;
        if (!m_reference_points) {
            anchors.emplace_back(vid, r, p, true);
            continue;
        }
        const int label = k < m_input_point_labels.size() ? m_input_point_labels[k] : -1;
        const Vector3d* centre = nullptr;
        double best = r * r;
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
        anchors.emplace_back(vid, r, *centre, true);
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
    if (m_input_curves) {
        logger().info(
            "feature anchors: {} curve endpoints and junctions with no curve point of the input "
            "in reach, anchored where they are",
            n_not_input);
    }
    if (anchors.empty()) return 0;

    enable_feature_point_tracking();
    size_t n_anchored = 0;
    for (const auto& [vid, r, centre, curve_point] : anchors) {
        n_anchored += anchor_feature_point(vid, r, centre);
        if (curve_point) {
            m_curve_feature_point[m_feature_point_attribute[vid].m_feature_point_id] = 1;
        }
    }
    label_feature_points(input_point_vids);
    logger().info(
        "feature anchors: {} curve endpoints, {} junctions, {} where one input's curve ends, {} "
        "where sheets touch, {} input points; {} anchored",
        n_ends,
        n_junctions,
        n_input_ends,
        n_touching,
        input_point_vids.size(),
        n_anchored);
    return n_anchored;
}

void TetOptimizerMesh::label_feature_points(const std::vector<size_t>& input_point_vids)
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

bool TetOptimizerMesh::collapse_breaks_feature_point(const size_t v1_id, const size_t v2_id) const
{
    if (!m_track_feature_points) return false;
    // v1 disappears into v2, and v2 does not move: the only question is whether v2 still
    // covers the feature v1 stood for. See the 2D twin for why distance is the whole test.
    const size_t f1 = m_feature_point_attribute[v1_id].m_feature_point_id;
    if (f1 == NO_FEATURE_POINT) return false;
    const double r = m_feature_point_radius[f1];
    // Radius zero holds the centre alone, compared exactly, which a vertex off the doubles is not.
    if (m_params.zero_width_envelope) {
        return !m_vertex_attribute[v2_id].m_is_rounded ||
               m_vertex_attribute[v2_id].m_posf != m_feature_points[f1];
    }
    return (m_vertex_attribute[v2_id].m_posf - m_feature_points[f1]).squaredNorm() > r * r;
}

bool TetOptimizerMesh::feature_point_ball_contains(const size_t vid, const Vector3d& p) const
{
    if (!m_track_feature_points) return true;
    const size_t f = m_feature_point_attribute[vid].m_feature_point_id;
    if (f == NO_FEATURE_POINT) return true;
    // A ball, not a pin -- the vertex may move anywhere within the anchor's radius of it,
    // exactly the freedom the envelope gives everywhere else.
    const double r = m_feature_point_radius[f];
    // Radius zero (zero_width_envelope, anchor_feature_point()) holds the centre alone, compared
    // exactly: a squared distance underflows to zero short of it. Every caller asks about the
    // vertex where it now is, and one off the doubles is not at a double centre.
    if (m_params.zero_width_envelope) {
        return m_vertex_attribute[vid].m_is_rounded && p == m_feature_points[f];
    }
    return (p - m_feature_points[f]).squaredNorm() <= r * r;
}

std::pair<size_t, size_t> TetOptimizerMesh::feature_retention(double* worst_ratio) const
{
    if (worst_ratio) {
        *worst_ratio = 0;
    }
    if (m_feature_points.empty()) {
        return {0, 0};
    }

    // One nearest-neighbour query per anchor against a kd-tree of the live vertices; the
    // 2D version learned the hard way not to scan every vertex per feature.
    std::vector<Vector3d> pts;
    pts.reserve(vert_capacity());
    for (const Tuple& v : get_vertices()) {
        pts.push_back(m_vertex_attribute[v.vid(*this)].m_posf);
    }
    if (pts.empty()) {
        return {0, m_feature_points.size()};
    }
    const KNN knn(pts);

    size_t kept = 0;
    for (size_t f = 0; f < m_feature_points.size(); ++f) {
        uint32_t idx = 0;
        double sq = 0;
        knn.nearest_neighbor(m_feature_points[f], idx, sq);
        const double r = m_feature_point_radius[f];
        if (sq <= r * r) {
            ++kept;
        } else if (worst_ratio) {
            *worst_ratio = std::max(*worst_ratio, std::sqrt(sq) / r);
        }
    }
    return {kept, m_feature_points.size()};
}


void TetOptimizerMesh::feature_edges_cache(
    const std::vector<size_t>& tids,
    std::map<std::array<size_t, 2>, FeatureEdgeAttributes>& cache)
{
    cache.clear();
    for (const size_t tid : tids) {
        const auto vs = oriented_tet_vids(tid);
        for (int local_eid = 0; local_eid < 6; ++local_eid) {
            const auto [l0, l1] = m_local_edges[local_eid];
            std::array<size_t, 2> pair = {{vs[l0], vs[l1]}};
            if (pair[0] > pair[1]) {
                std::swap(pair[0], pair[1]);
            }
            const auto [it, inserted] = cache.try_emplace(pair);
            if (inserted) {
                it->second = m_feature_edge_attribute[tuple_from_edge(tid, local_eid).eid(*this)];
            }
        }
    }
}

void TetOptimizerMesh::feature_edges_restore_region(
    const std::vector<size_t>& tids,
    const std::map<std::array<size_t, 2>, FeatureEdgeAttributes>& cache)
{
    std::vector<Tuple> tets;
    tets.reserve(tids.size());
    for (const size_t tid : tids) {
        tets.push_back(tuple_from_tet(tid));
    }
    feature_edges_restore_region(tets, cache);
}

void TetOptimizerMesh::feature_edges_restore_region(
    const std::vector<Tuple>& tets,
    const std::map<std::array<size_t, 2>, FeatureEdgeAttributes>& cache)
{
    for (const Tuple& t : tets) {
        const size_t tid = t.tid(*this);
        const auto vs = oriented_tet_vids(tid);
        for (int local_eid = 0; local_eid < 6; ++local_eid) {
            const auto [l0, l1] = m_local_edges[local_eid];
            std::array<size_t, 2> pair = {{vs[l0], vs[l1]}};
            if (pair[0] > pair[1]) {
                std::swap(pair[0], pair[1]);
            }
            const auto it = cache.find(pair);
            // A pair not in the cache is a genuinely new edge: default, never inherit --
            // the slot may be reused and hold a stale value.
            const size_t eid = tuple_from_edge(tid, local_eid).eid(*this);
            m_feature_edge_attribute[eid] =
                it != cache.end() ? it->second : FeatureEdgeAttributes{};
        }
    }
}

std::map<std::array<size_t, 2>, TetOptimizerMesh::FeatureEdgeAttributes>
TetOptimizerMesh::remap_edge_tags(
    const std::map<std::array<size_t, 2>, FeatureEdgeAttributes>& cache,
    const size_t v_old,
    const size_t v_new)
{
    // (v_old,x) and (v_new,x) become the same pair: their kinds and input sets are OR-merged,
    // as two faces a collapse welds carry the union of their input sets.
    std::map<std::array<size_t, 2>, FeatureEdgeAttributes> merged;
    for (const auto& [pair, tags] : cache) {
        std::array<size_t, 2> p = pair;
        for (size_t& v : p) {
            if (v == v_old) {
                v = v_new;
            }
        }
        if (p[0] == p[1]) {
            continue; // the collapsed edge itself; its tag dies with it (the chain shortens)
        }
        if (p[0] > p[1]) {
            std::swap(p[0], p[1]);
        }
        merged[p].merge(tags);
    }
    return merged;
}

bool TetOptimizerMesh::feature_edges_restore_remap(
    const std::map<std::array<size_t, 2>, FeatureEdgeAttributes>& cache,
    const size_t v_old,
    const size_t v_new)
{
    for (const auto& [pair, tags] : remap_edge_tags(cache, v_old, v_new)) {
        const Tuple t = tuple_from_edge(pair);
        if (!t.is_valid(*this)) {
            if (tags.is_tagged()) {
                return false; // a tagged edge vanished; abort, as the face path does
            }
            continue;
        }
        m_feature_edge_attribute[t.eid(*this)] = tags;
    }
    return true;
}

// ---- OPERATION ACCOUNTING ----

TetOptimizerMesh::SwapRejectRole TetOptimizerMesh::swap_reject_role(const SwapReject r)
{
    switch (r) {
    case SwapReject::prepare_flip:
    case SwapReject::interior_hook:
    case SwapReject::flip_app_refused:
    case SwapReject::after_cells: return SwapRejectRole::wrapper;
    case SwapReject::flip_wrong_case: return SwapRejectRole::per_case;
    case SwapReject::base_after:
    case SwapReject::after_inverted:
    case SwapReject::after_quality:
    case SwapReject::app_sag_raised:
    case SwapReject::app_after_side_conflict:
    case SwapReject::app_after_no_side:
    case SwapReject::after_envelope: return SwapRejectRole::after_leaf;
    default: return SwapRejectRole::before_leaf;
    }
}

TetOptimizerMesh::OpHookReasons TetOptimizerMesh::op_hook_reasons(const OpKind k) const
{
    OpHookReasons h;
    const auto add = [](std::string& out, long& sum, const char* name, const long v) {
        sum += v;
        if (v != 0) out += fmt::format(" {}={}", name, v);
    };
    if (k == OpKind::collapse) {
        for (int i = 0; i < int(CollapseReject::COUNT); ++i) {
            const long v = m_collapse_reject[size_t(i)].load(std::memory_order_relaxed);
            const char* name = collapse_reject_name(CollapseReject(i));
            if (i < int(CollapseReject::after_base)) {
                add(h.before, h.before_sum, name, v);
            } else {
                add(h.after, h.after_sum, name, v);
            }
        }
    } else if (k == OpKind::split) {
        h.counted = false;
    } else {
        for (int i = 0; i < int(SwapReject::COUNT); ++i) {
            const long v =
                m_swap_reject_by_kind[size_t(k)][size_t(i)].load(std::memory_order_relaxed);
            const char* name = swap_reject_name(SwapReject(i));
            switch (swap_reject_role(SwapReject(i))) {
            case SwapRejectRole::before_leaf: add(h.before, h.before_sum, name, v); break;
            case SwapRejectRole::after_leaf: add(h.after, h.after_sum, name, v); break;
            default: break;
            }
        }
    }
    return h;
}

long TetOptimizerMesh::op_unaccounted(const OpKind k) const
{
    long r = op_event_count(k, OpEvent::attempt);
    for (int e = int(OpEvent::attempt) + 1; e < int(OpEvent::COUNT); ++e) {
        r -= op_event_count(k, OpEvent(e));
    }
    return r;
}

const char* TetOptimizerMesh::op_kind_name(const OpKind k)
{
    switch (k) {
    case OpKind::split: return "split";
    case OpKind::collapse: return "collapse";
    case OpKind::swap_32: return "swap_32";
    case OpKind::swap_44: return "swap_44";
    case OpKind::swap_56: return "swap_56";
    case OpKind::swap_face: return "swap_face";
    default: return "?";
    }
}

const char* TetOptimizerMesh::op_event_name(const OpEvent e)
{
    switch (e) {
    case OpEvent::attempt: return "attempt";
    case OpEvent::before_hook: return "before_hook";
    case OpEvent::link_condition: return "link_condition";
    case OpEvent::no_return_tet: return "no_return_tet";
    case OpEvent::duplicate_tet: return "duplicate_tet";
    case OpEvent::topology: return "topology";
    case OpEvent::valence: return "valence";
    case OpEvent::boundary: return "boundary";
    case OpEvent::exists: return "exists";
    case OpEvent::no_case_allowed: return "no_case_allowed";
    case OpEvent::no_better_case: return "no_better_case";
    case OpEvent::out_of_slots: return "out_of_slots";
    case OpEvent::after_hook: return "after_hook";
    case OpEvent::invariants: return "invariants";
    case OpEvent::committed: return "committed";
    case OpEvent::screened: return "screened";
    default: return "?";
    }
}

bool TetOptimizerMesh::op_accounting_unexplained(const OpKind k) const
{
    if (op_unaccounted(k) != 0) return true;
    const OpHookReasons h = op_hook_reasons(k);
    if (!h.counted) return false;
    return op_event_count(k, OpEvent::before_hook) != h.before_sum ||
           op_event_count(k, OpEvent::after_hook) != h.after_sum;
}

std::string TetOptimizerMesh::op_accounting_report(const OpKind k) const
{
    // attempts = committed + every refusal, each counted once where it was decided:
    //   before_hook {the hooks' own reasons | unattributed}, TetMesh's refusals between the
    //   hooks, after_hook {reasons | unattributed}, invariants.
    // unattributed = hook refusals minus the reasons the hooks counted; unaccounted = attempts
    // minus every outcome. Both must be 0. Nonzero TetMesh refusals only; the rest always.
    const OpHookReasons h = op_hook_reasons(k);
    const long before = op_event_count(k, OpEvent::before_hook);
    const long after = op_event_count(k, OpEvent::after_hook);
    std::string between;
    for (const OpEvent e :
         {OpEvent::link_condition,
          OpEvent::no_return_tet,
          OpEvent::duplicate_tet,
          OpEvent::topology,
          OpEvent::valence,
          OpEvent::boundary,
          OpEvent::exists,
          OpEvent::no_case_allowed,
          OpEvent::no_better_case,
          OpEvent::out_of_slots}) {
        const long v = op_event_count(k, e);
        if (v != 0) between += fmt::format(" {}={}", op_event_name(e), v);
    }
    const auto hook = [&h](const long total, const std::string& leaves, const long sum) {
        if (!h.counted) return fmt::format("{} {{reasons not counted}}", total);
        return fmt::format("{} {{{} unattributed={} }}", total, leaves, total - sum);
    };
    std::string out = fmt::format(
        "{}: attempts={} committed={} screened={} | before_hook={} |{} | after_hook={} | "
        "invariants={} | unaccounted={}",
        op_kind_name(k),
        op_event_count(k, OpEvent::attempt),
        op_event_count(k, OpEvent::committed),
        op_event_count(k, OpEvent::screened),
        hook(before, h.before, h.before_sum),
        between.empty() ? std::string(" none") : between,
        hook(after, h.after, h.after_sum),
        op_event_count(k, OpEvent::invariants),
        op_unaccounted(k));
    if (k == OpKind::swap_44 || k == OpKind::swap_56) {
        const long w = m_swap_reject_by_kind[size_t(k)][size_t(SwapReject::flip_wrong_case)].load(
            std::memory_order_relaxed);
        if (w != 0) out += fmt::format(" | per case: flip_wrong_case={}", w);
    }
    return out;
}

void TetOptimizerMesh::op_accounting_reset()
{
    for (auto& row : m_op_events)
        for (auto& c : row) c.store(0, std::memory_order_relaxed);
    for (auto& row : m_swap_reject_by_kind)
        for (auto& c : row) c.store(0, std::memory_order_relaxed);
    for (auto& c : m_collapse_reject) c.store(0, std::memory_order_relaxed);
}

double TetOptimizerMesh::long_edge_fraction() const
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

bool TetOptimizerMesh::sizing_mesh_allows_stop()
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

void TetOptimizerMesh::set_sizing_mesh(std::shared_ptr<const SizingMesh> sizing)
{
    m_sizing_mesh = std::move(sizing);
    apply_sizing_mesh(true);
}

void TetOptimizerMesh::apply_sizing_mesh(bool overwrite)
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

double TetOptimizerMesh::coarsen_target_length(size_t v) const
{
    const double t = sizing_mesh_length(m_vertex_attribute[v].m_posf);
    return t > 0 ? t : m_params.l;
}

bool TetOptimizerMesh::collapse_leaves_long_edge(size_t v1_id, size_t v2_id) const
{
    const auto& VA = m_vertex_attribute;
    // The target length at a vertex: in the coarsening pass the one asked for, elsewhere the
    // sizing the split pass works to.
    const auto target = [&](size_t v) {
        return m_coarsen_mode ? coarsen_target_length(v) : m_params.l * VA[v].m_sizing_scalar;
    };
    // v1 goes; v2 stays where it is, with its own sizing (collapse_edge_after).
    const double t2 = target(v2_id);
    const Vector3d& p2 = VA[v2_id].m_posf;
    for (const size_t u : get_one_ring_vids_for_vertex(v1_id)) {
        if (u == v1_id || u == v2_id) continue;
        const double t = 4. / 3. * 0.5 * (t2 + target(u));
        if ((VA[u].m_posf - p2).squaredNorm() > t * t) return true;
    }
    return false;
}

} // namespace wmtk
