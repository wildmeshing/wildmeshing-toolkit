#pragma once

#include <wmtk/optimization/AMIPSEnergy.hpp>
#include <wmtk/optimization/EnergySum.hpp>
#include <wmtk/optimization/EnvelopeEnergy.hpp>
#include <wmtk/optimization/solver.hpp>

#include <wmtk/Types.hpp>
#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/simplex/SimplexCollection.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/TetraQualityUtils.hpp>

#include <array>
#include <atomic>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

namespace wmtk::optimization {

/**
 * @brief Why a smoothing attempt was refused, counted per pass.
 *
 * A smoothing pass that rejects most of what it tries looks identical from outside to one
 * that is converging, and the difference between "the envelope will not let this vertex
 * move" and "moving it inverts a tet" points at completely different fixes. Counting is
 * cheap and turns that question into a log line.
 */
struct SmoothRejectCounters
{
    std::atomic<size_t> already_inverted{0}; ///< incident tet inverted in floats on entry
    std::atomic<size_t> envelope{0}; ///< a surface triangle left the envelope
    std::atomic<size_t> inverted{0}; ///< the move inverted a tet (exact predicate)
    std::atomic<size_t> quality{0}; ///< the move made the worst incident tet worse
    std::atomic<size_t> accepted{0};

    void reset()
    {
        already_inverted = 0;
        envelope = 0;
        inverted = 0;
        quality = 0;
        accepted = 0;
    }

    std::string to_string() const
    {
        return fmt::format(
            "accepted {} | rejected: pre-inverted {}, envelope {}, inverted {}, quality {}",
            accepted.load(),
            already_inverted.load(),
            envelope.load(),
            inverted.load(),
            quality.load());
    }
};

/**
 * @brief How the vertex solves of a smoothing pass ended: Newton iterations taken and the status
 * polysolve stopped on, counted per pass.
 *
 * The solver runs basic_nonlinear_solver_params (solver.hpp): DenseNewton, at most 10
 * iterations, allow_out_of_iterations, rel_grad_norm_tol 0. So a solve stops on an absolute
 * tolerance, on the iteration cap without complaint, or on a failure polysolve reports by
 * throwing (a failed line search on the last strategy, a NaN). The accepted / rejected line
 * cannot tell a pass whose solves all hit the cap from one whose solves converge in two
 * iterations; this does.
 *
 * Read from the solver object, not from info(): status() and current_criteria().iterations are
 * set before polysolve throws, while info() is not updated on that path, so a thrown solve is
 * still classified by the status it stopped on.
 */
struct NewtonCounters
{
    /// 0 .. 10 iterations, and one bucket for more than 10.
    static constexpr size_t kIterBuckets = 12;
    /// polysolve::nonlinear::Status, NotStarted (-1) .. UpdateDirectionFailed (12), shifted by 1.
    static constexpr size_t kStatuses = 14;
    static_assert(
        int(polysolve::nonlinear::Status::UpdateDirectionFailed) == int(kStatuses) - 2,
        "polysolve's Status enum changed; update kStatuses and status_name()");

    std::array<std::atomic<size_t>, kIterBuckets> iterations{};
    std::array<std::atomic<size_t>, kStatuses> status{};
    std::atomic<size_t> iterations_total{0};
    std::atomic<size_t> threw{0};

    /// One solve that just returned from minimize(), or threw out of it (@p did_throw).
    void record(const polysolve::nonlinear::Solver& s, const bool did_throw)
    {
        const size_t it = s.current_criteria().iterations;
        iterations[std::min(it, kIterBuckets - 1)].fetch_add(1, std::memory_order_relaxed);
        iterations_total.fetch_add(it, std::memory_order_relaxed);
        const int st = int(s.status()) + 1;
        if (st >= 0 && size_t(st) < kStatuses) {
            status[size_t(st)].fetch_add(1, std::memory_order_relaxed);
        }
        if (did_throw) threw.fetch_add(1, std::memory_order_relaxed);
    }

    size_t solves() const
    {
        size_t n = 0;
        for (const auto& c : iterations) n += c.load();
        return n;
    }

    void reset()
    {
        for (auto& c : iterations) c = 0;
        for (auto& c : status) c = 0;
        iterations_total = 0;
        threw = 0;
    }

    static const char* status_name(const size_t i)
    {
        static constexpr std::array<const char*, kStatuses> names = {
            {"NotStarted",
             "Continue",
             "IterationLimit",
             "XDeltaTolerance",
             "RelXDeltaTolerance",
             "FDeltaTolerance",
             "GradNormTolerance",
             "RelGradNormTolerance",
             "NewtonDecrementTolerance",
             "ObjectiveCustomStop",
             "NanEncountered",
             "NotDescentDirection",
             "LineSearchFailed",
             "UpdateDirectionFailed"}};
        return i < kStatuses ? names[i] : "?";
    }

    /// `solves=N mean_iterations=m | iterations 0=a 1=b ... 10=k >10=l | stop <nonzero statuses> |
    /// threw=t`. Every iteration bucket is printed, zeros included, so the histogram's shape reads
    /// at a glance.
    std::string to_string() const
    {
        const size_t n = solves();
        std::string out = fmt::format(
            "solves={} mean_iterations={:.3g} | iterations",
            n,
            n > 0 ? double(iterations_total.load()) / double(n) : 0.);
        for (size_t i = 0; i < kIterBuckets; ++i) {
            out += i + 1 < kIterBuckets ? fmt::format(" {}={}", i, iterations[i].load())
                                        : fmt::format(" >{}={}", i - 1, iterations[i].load());
        }
        out += " | stop";
        for (size_t i = 0; i < kStatuses; ++i) {
            if (status[i].load() != 0)
                out += fmt::format(" {}={}", status_name(i), status[i].load());
        }
        out += fmt::format(" | threw={}", threw.load());
        return out;
    }
};

/**
 * @brief Weights and policy for smooth_vertex_3d.
 *
 * The weights follow simwild's convention: `w_envelope = 1 - w_amips`, with w_amips small
 * (1e-4), so the envelope term dominates and the AMIPS term acts as a light quality
 * preference. The scale factors put the two on a comparable footing --- AMIPS is
 * dimensionless while the envelope energy is a squared distance, so s_envelope is
 * 1 / eps^2 and the term reads (d/eps)^2: distance in envelope widths, dimensionless
 * like AMIPS in both 2D and 3D.
 */
struct SmoothVertexOptions
{
    double w_amips = 1e-4;
    double w_envelope = 1.0 - 1e-4;
    double s_amips = 1.0;
    double s_envelope = 1.0;

    /// Solve once with reciprocal weights before the weighted solve. Cheap warm-up that
    /// gets the vertex into the right basin before the envelope term dominates.
    bool two_stage = true;

    /**
     * Refuse a move that makes the worst incident element worse. Applied to every vertex.
     *
     * This used to be false for SURFACE vertices, on the grounds that vetoing them deadlocks
     * a mesh whose surface vertices have drifted: the envelope pulls such a vertex back, the
     * pull worsens some incident element, the move is refused, and the vertex never returns.
     *
     * That reasoning was sound but conditional -- it described a mesh built against an
     * envelope of eps/2, where surface vertices had drifted most of the way to the wall (a
     * population of ~100 sitting at 0.5-0.8 eps on Thingi10K 101954, never returning). With
     * the whole eps the drift is gone, the vertices start near the input, and the veto costs
     * them nothing.
     *
     * What it buys is large. Without it, smoothing raised the max energy in 38% of passes,
     * and a mesh that had descended to ~10.5 would then oscillate in a 10-13 band for tens
     * of iterations until a reading happened to fall below the target -- convergence by
     * random walk. Over 31 models (14 Thingi10K + 17 triwild20k, stop_energy 10) turning it
     * on cut total iterations from 691 to 350 with no model regressing by more than one
     * iteration and none left above target: triwild20k 166331 78 -> 13, 191265 58 -> 8,
     * 191874 58 -> 15, 202302 47 -> 12.
     *
     * A narrower form was tried and does not work: refusing only moves that create a new
     * GLOBAL worst element still lets a pass fill the mesh with elements just under the
     * current worst, which a later topology pass tips over. Bounding the maximum does not
     * bound the degradation (191265: 42 iterations against 58 baseline and 8 with the full
     * veto).
     */
    bool quality_veto_on_surface = true;

    /**
     * How a surface vertex is placed.
     *
     * Projected: smooth as if interior (AMIPS alone), then walk back toward the start along
     * t = 1, 1/2, 1/4, ..., projecting each candidate onto the input; take the first
     * projected candidate that does not invert and strictly lowers the worst incident
     * element, else do not move. The vertex lands exactly on the input; no weights exist.
     *
     * Penalty: no projection; minimize w_amips * AMIPS + w_envelope * (d/eps)^2, a quadratic
     * penalty on the distance d, with the TRUE Hessian of the distance to the piecewise-linear
     * input (ExactDistanceEnergy2D/3D): sliding is free exactly where the input is flat,
     * blocked isotropically at corners and vertices, constrained to the direction of a 3D edge
     * or curve segment. The vertex rests a w_amips-proportional distance off the input; the
     * accept checks below apply either way. Named "exact" until 2026-11, after the Hessian;
     * but what sets the two modes apart is the penalty term against the projection.
     */
    enum class SmoothingMode { Projected, Penalty };
    SmoothingMode smoothing_mode = SmoothingMode::Projected;

    /// Backtracking steps tried before the move is abandoned: t = 1, 1/2, ..., 2^-(n-1).
    /// Exhausting these without an acceptable candidate is what "the search failed" means.
    int project_line_search_steps = 12;

    /**
     * Whether a smoothing move that raises the worst incident element's quality is refused at
     * all. True is TriWild's and SimWild's behaviour and the reasoning above applies to it.
     *
     * It stops applying when the objective is not the one that reasoning was written for. The
     * veto's premise is that the solver only ever asks for a SMALL move, so refusing costs
     * almost nothing and the next pass retries from the same place: a TriWild surface vertex
     * starts on the input and the envelope term keeps it there. topological_offset's offset
     * boundary is placed by minimising a term (see smoothing_extra_energy) whose minimum can be
     * most of the offset distance away, so a solved position routinely worsens some incident
     * element and would be refused. There the mesh's shape is the topological passes' job and
     * the smoother's job is to place the boundary, so the veto is turned off and the two are
     * left to their own work.
     *
     * False disables the check for EVERY vertex; quality_veto_on_surface only ever narrowed it.
     * Read by both smooth_vertex_2d and smooth_vertex_3d.
     */
    bool quality_veto = true;


    /**
     * Second pass, run only when the first found nothing: partial projections.
     *
     * The first pass only ever tests points ON the input, so a vertex whose one-ring cannot
     * tolerate being pulled all the way there is refused at every step and does not move at
     * all -- and is refused again next pass, from the same place. This pass revisits each
     * candidate and bisects between the interpolated point and its projection, taking the
     * longest step toward the input that still does not invert and still lowers the worst
     * element. The vertex ends up off the input, but closer to it than it was, so the next
     * pass starts from somewhere better and it converges onto the surface over several
     * passes instead of being stuck forever.
     *
     * 0 disables the pass. Costs nothing when the first pass succeeds, which is the common
     * case.
     */
    int project_line_search_nested_steps = 0;

    /**
     * The longest move one call may make, as a distance from the vertex's position on entry.
     * Each solve's result is pulled back along its step onto the ball of this radius, before
     * any accept check, and the projected path refuses a candidate outside it. Infinity (the
     * default) bounds nothing, so every caller that does not set it is unchanged. Read by
     * smooth_vertex_3d only.
     */
    double max_step = std::numeric_limits<double>::infinity();
};

/**
 * @brief One Newton smoothing step for a single vertex, shared by the 3D applications.
 *
 * The envelope enters the objective as a squared-distance penalty rather than as a
 * projection applied afterwards, so a vertex is drawn back toward the surface gradually and
 * a vertex is drawn back toward the surface gradually. That is the difference from a hard
 * `nearest_point` snap, which moves the vertex the whole way in one jump and is therefore
 * rejected exactly when the vertex most needs moving.
 *
 * The line search never consults the envelope: AMIPS keeps its pole guard against stepping
 * over an inversion, and eps-containment is owned by the accept checks after the solve,
 * which test whole incident faces rather than the vertex point anyway.
 *
 * `Mesh` must provide, on top of what wmtk::TetMesh already gives:
 *   - m_vertex_attribute[vid].{m_posf, set_pos_to_posf(), m_is_on_surface}
 *   - cell_quality(tid) / set_cell_quality(tid, quality)
 *   - smoothing_cell_energy(tid, quality): what the quality veto compares per cell
 *     (TetOptimizerMesh: the quality itself unless an application overrides)
 *   - smoothing_ring_energy(ring, stored): what the projected step compares for the whole
 *     one-ring (TetOptimizerMesh: the max of smoothing_cell_energy() unless overridden)
 *   - is_inverted_f(Tuple), is_inverted(Tuple), get_quality(Tuple)
 *   - std::shared_ptr<Envelope> smoothing_energy_envelope(size_t vid) const
 *     (null is allowed and means "no envelope term for this vertex"; both dimensions)
 *   - smoothing_containment_envelope(vid, face, attr) const per incident tracked face, with
 *     m_face_attribute (null skips the face)
 *   - std::shared_ptr<polysolve::nonlinear::Problem> smoothing_extra_energy(size_t vid) const
 *     (null is allowed and means "AMIPS plus the envelope, as before")
 *
 * @return true if the new position was accepted; false leaves it to the caller's rollback.
 */
template <class Mesh>
bool smooth_vertex_3d(
    Mesh& m,
    const typename Mesh::Tuple& t,
    const SmoothVertexOptions& opts,
    std::unique_ptr<polysolve::nonlinear::Solver>& solver,
    SmoothRejectCounters* counters = nullptr,
    NewtonCounters* newton = nullptr)
{
    using Tuple = typename Mesh::Tuple;

    const size_t vid = t.vid(m);
    auto& VA = m.m_vertex_attribute;
    // Every OTHER vertex is read through this const view. A non-const AttributeCollection access
    // made while the operation is protected records the entry, and a rejected smooth writes every
    // recorded entry back -- so reading a neighbour through `VA` would also write it. Under the
    // one-ring lock that was only wasted copying; when non-adjacent vertices smooth concurrently
    // (colored smoothing), two of them can share a neighbour and would write it back at once.
    const auto& VA_read = std::as_const(m.m_vertex_attribute);
    const auto locs = m.get_one_ring_tets_for_vertex(t);
    assert(!locs.empty());

    // Here and below, every cell's inversion test runs before any cell's energy is read: an
    // application's smoothing_cell_energy() or smoothing_ring_energy() may read cells beyond the
    // one it scores, which must all be valid when it does. Measured: a field of the topological
    // offset (since removed) that walked from a front face through other cells, at a non-front
    // vertex's trial position, walked into a later cell of the same ring, inverted there, before
    // that cell's test (one-slot model, stage 1). A refused move rolls back the stored qualities
    // either way, so the order changes no result.
    for (const Tuple& tet : locs) {
        if (m.is_inverted_f(tet)) {
            // A neighbour that is not rounded can leave a tet inverted in floats even
            // though it is fine in exact arithmetic; there is nothing to optimize from.
            if (counters) ++counters->already_inverted;
            return false;
        }
    }
    double max_quality = 0.;
    for (const Tuple& tet : locs) {
        max_quality =
            std::max(max_quality, m.smoothing_cell_energy(tet.tid(m), m.cell_quality(tet.tid(m))));
    }

    // AMIPS wants each tet as 12 doubles with the moving vertex first, so that the solver
    // can overwrite the leading xyz.
    std::vector<std::array<double, 12>> assembles(locs.size());
    for (size_t i = 0; i < locs.size(); ++i) {
        std::array<size_t, 4> local_verts = m.oriented_tet_vids(locs[i].tid(m));
        local_verts = wmtk::orient_preserve_tet_reorder(local_verts, vid);
        for (int k = 0; k < 4; k++) {
            for (int j = 0; j < 3; j++) {
                assembles[i][k * 3 + j] = VA_read[local_verts[k]].m_posf[j];
            }
        }
    }

    if (!solver) {
        solver = create_basic_solver();
    }

    const double amips_w = opts.w_amips > 0 ? opts.s_amips * opts.w_amips : 1.0;
    auto amips_energy = std::make_shared<AMIPSEnergy3D>(assembles, amips_w);

    // An application-supplied term for this vertex. It carries its own weight, exactly as
    // ExactDistanceEnergy3D below does, so it is summed here at 1. Null for TetWild and SimWild,
    // which leaves `base_energy` as `amips_energy` and every expression below exactly what it
    // was.
    const std::shared_ptr<polysolve::nonlinear::Problem> extra_energy =
        m.smoothing_extra_energy(vid);
    std::shared_ptr<polysolve::nonlinear::Problem> base_energy = amips_energy;
    if (extra_energy) {
        auto sum = std::make_shared<EnergySum>();
        if (opts.w_amips > 0) sum->add_energy(amips_energy);
        sum->add_energy(extra_energy);
        base_energy = sum;
    }
    std::shared_ptr<polysolve::nonlinear::Problem> total_energy = base_energy;

    // opts.max_step is measured from here, the position before any solve of this call.
    const Vector3d x_entry = VA_read[vid].m_posf;
    auto solve = [&]() {
        VectorXd x = VA[vid].m_posf;
        bool threw = false;
        try {
            solver->minimize(*total_energy, x);
        } catch (const std::exception&) {
            // polysolve reports a failed line search by throwing; the position it reached
            // is still the best it found, and the checks below decide whether to keep it.
            threw = true;
        }
        if (newton) newton->record(*solver, threw);
        const Vector3d step = Vector3d(x) - x_entry;
        const double len = step.norm();
        if (len > opts.max_step) x = x_entry + step * (opts.max_step / len);
        VA[vid].m_posf = x;
    };

    // A vertex on a tagged curve (any kind) needs pulling and containment even when it is
    // INTERIOR: the surface flag alone would smooth it as free and let it walk off its curve.
    // Derived from the edge tags, so it cannot go stale. Which tube pulls it is
    // smoothing_energy_envelope()'s choice; containment tests each kind in its own tube.
    const bool on_tagged_curve = m.m_track_feature_edges && m.vertex_has_tagged_edge(vid);
    const std::shared_ptr<Envelope> pull_env =
        (VA[vid].m_is_on_surface || on_tagged_curve) ? m.smoothing_energy_envelope(vid) : nullptr;

    // At width zero the candidate is the exact foot on the input (Envelope::exact_foot()), kept
    // exact where no double is on the input, so the position written below is the rational one.
    const bool exact_candidate =
        pull_env && pull_env->zero_width &&
        opts.smoothing_mode == SmoothVertexOptions::SmoothingMode::Projected;
    if (pull_env && opts.smoothing_mode == SmoothVertexOptions::SmoothingMode::Projected) {
        // Smooth as if the vertex were interior, then walk back onto the input. The ring's value
        // before the move is read here, before the solve moves the vertex (see
        // smoothing_ring_energy()); by default it is max_quality.
        const Vector3d x_orig = VA[vid].m_posf;
        const auto exact_orig = VA[vid].m_exact;
        const bool rounded_orig = VA[vid].m_is_rounded;
        const double ring_before = m.smoothing_ring_energy(locs, true);
        total_energy = base_energy;
        solve();
        const Vector3d x_new = VA[vid].m_posf;

        // Place a candidate and report the ring's value there (smoothing_ring_energy()), or
        // infinity if it inverts. is_inverted is exact, so the rational position tracks every
        // candidate.
        const auto worst_at = [&](const Vector3d& p) {
            if ((p - x_orig).norm() > opts.max_step) return std::numeric_limits<double>::infinity();
            VA[vid].m_posf = p;
            VA[vid].set_pos_to_posf();
            for (const Tuple& loc : locs) {
                if (m.is_inverted(loc)) {
                    return std::numeric_limits<double>::infinity();
                }
            }
            return m.smoothing_ring_energy(locs, false);
        };
        // The same at an exact candidate: rounded when its double is the candidate itself.
        const auto worst_at_exact = [&](const Vector3r& q) {
            const Vector3d qd = to_double(q);
            if ((qd - x_orig).norm() > opts.max_step)
                return std::numeric_limits<double>::infinity();
            VA[vid].m_posf = qd;
            VA[vid].m_is_rounded = to_rational(qd) == q;
            if (VA[vid].m_is_rounded) {
                VA[vid].set_pos_to_posf();
            } else {
                VA[vid].set_pos(q);
            }
            for (const Tuple& loc : locs) {
                if (m.is_inverted(loc)) {
                    return std::numeric_limits<double>::infinity();
                }
            }
            return m.smoothing_ring_energy(locs, false);
        };

        bool accepted = false;
        std::vector<Vector3d> interp, proj; // kept for the nested pass below
        interp.reserve(opts.project_line_search_steps);
        proj.reserve(opts.project_line_search_steps);
        for (int k = 0; k < opts.project_line_search_steps; ++k) {
            const Vector3d p = x_orig + std::pow(0.5, k) * (x_new - x_orig);
            if (exact_candidate) {
                if (worst_at_exact(pull_env->exact_foot(p)) < ring_before) {
                    accepted = true;
                    break;
                }
                continue;
            }
            Vector3d q;
            pull_env->nearest_point(p, q);
            interp.push_back(p);
            proj.push_back(q);
            if (worst_at(q) < ring_before) {
                accepted = true;
                break;
            }
        }

        // Nothing ON the input was acceptable anywhere, so settle for getting as close to
        // it as the one-ring allows. For each candidate, bisect the segment from the
        // interpolated point (s = 0) to its projection (s = 1) for the LARGEST acceptable s.
        // s = 1 is already known to fail -- that is what the first pass just established --
        // so this brackets the boundary and converges up to it from below. Halving s down
        // from 1 instead would cap the result at the midpoint and leave the vertex needlessly
        // far from the input.
        // At width zero the nested pass's candidates, between the input and a point off it, are
        // off the input, and none would be accepted.
        if (!accepted && !exact_candidate && opts.project_line_search_nested_steps > 0) {
            for (size_t k = 0; k < proj.size() && !accepted; ++k) {
                double lo = 0.0, hi = 1.0; // lo: best acceptable so far, hi: known bad
                Vector3d best;
                bool found = false;
                for (int j = 0; j < opts.project_line_search_nested_steps; ++j) {
                    const double mid = 0.5 * (lo + hi);
                    const Vector3d cand = interp[k] + mid * (proj[k] - interp[k]);
                    if (worst_at(cand) < ring_before) {
                        lo = mid;
                        best = cand;
                        found = true;
                    } else {
                        hi = mid;
                    }
                }
                if (found) {
                    // worst_at left the vertex at the last candidate tried, which is not
                    // necessarily the best one.
                    worst_at(best);
                    accepted = true;
                }
            }
        }
        if (!accepted) {
            VA[vid].m_posf = x_orig;
            VA[vid].set_pos_to_posf();
            if (exact_candidate) {
                VA[vid].m_exact = exact_orig;
                VA[vid].m_is_rounded = rounded_orig;
            }
            if (counters) ++counters->quality;
            return false;
        }
    } else if (pull_env) {
        auto envelope_energy =
            std::make_shared<ExactDistanceEnergy3D>(pull_env, opts.s_envelope * opts.w_envelope);

        if (opts.two_stage) {
            auto warmup = std::make_shared<EnergySum>();
            if (opts.w_amips > 0) warmup->add_energy(amips_energy, 1. / opts.w_amips);
            if (opts.w_envelope > 0) warmup->add_energy(envelope_energy, 1. / opts.w_envelope);
            if (extra_energy) warmup->add_energy(extra_energy);
            total_energy = warmup;
            solve();
        }

        auto weighted = std::make_shared<EnergySum>();
        if (opts.w_amips > 0) weighted->add_energy(amips_energy);
        if (opts.w_envelope > 0) weighted->add_energy(envelope_energy);
        if (extra_energy) weighted->add_energy(extra_energy);
        total_energy = weighted;
        solve();
    } else {
        solve();
    }

    // Per-vertex positional constraint (a 0-dimensional feature anchor's ball). Same hook
    // and same placement as the 2D path.
    if (!m.smoothing_position_is_allowed(vid, VA[vid].m_posf)) {
        if (counters) ++counters->envelope;
        return false;
    }

    // Tagged-edge containment: every tagged edge at this vertex must stay inside the tube of
    // each kind it carries, at the candidate position (already written into the vertex
    // attribute here). The derived order-2 curves need it as much as the feature curves:
    // without it smoothing walks open-boundary vertices along the boundary -- each step legal
    // for the vertex, no check on the edges -- and the coarsening composite's mass smoothing
    // contracts an open sheet boundary far past its tube (measured: a corner walked 0.5, 14% of
    // the sheet gone).
    if (on_tagged_curve && !m.feature_edges_at_vertex_inside(vid)) {
        if (counters) ++counters->envelope;
        return false;
    }

    // The one-ring checks (inversion, the quality veto) run before containment, the costly test.
    // Each check only refuses, and a refused move rolls back the qualities stored below, so the
    // order decides what a refused move costs, never which moves are accepted. Containment used
    // to run first, and the veto then refused moves it had already paid for. Measured on the 14
    // TetWild [challenging] models, serial, smoothing_mode "penalty": 2.34M of 3.66M passed
    // containment tests were then vetoed; with the veto first, containment tests 5.78M -> 2.74M
    // and smoothing time 969 s -> 654 s, every output mesh byte-identical. A projected candidate
    // has already passed both checks -- its line search refuses an inverted candidate and, with
    // the default smoothing_ring_energy(), asks the ring's worst element to strictly improve --
    // so the projected step's counts do not change.

    // The rational position must be current before the exact inversion test. An exact candidate
    // wrote its own.
    if (!exact_candidate) {
        VA[vid].set_pos_to_posf();
    } else if (!VA[vid].m_is_rounded) {
        m.note_unrounded();
    }

    for (const Tuple& loc : locs) {
        if (m.is_inverted(loc)) {
            if (counters) ++counters->inverted;
            return false;
        }
    }
    double max_after_quality = 0.;
    for (const Tuple& loc : locs) {
        const size_t tid = loc.tid(m);
        const double quality = m.get_quality(loc);
        m.set_cell_quality(tid, quality);
        max_after_quality = std::max(max_after_quality, m.smoothing_cell_energy(tid, quality));
    }

    if (opts.quality_veto && (!VA[vid].m_is_on_surface || opts.quality_veto_on_surface)) {
        if (max_after_quality > max_quality) {
            if (counters) ++counters->quality;
            return false;
        }
    }

    // Containment: every surface triangle at this vertex must still be inside -- each in the
    // envelope smoothing_containment_envelope() gives that face, by default its own input set's,
    // which is not necessarily the one the vertex was pulled to.
    if (VA[vid].m_is_on_surface && m.m_params.zero_width_envelope) {
        // One face at a time, at its vertices' exact positions (vertices_outside()):
        // any_outside's queries are doubles.
        const auto& FA_read = std::as_const(m.m_face_attribute);
        const simplex::SimplexCollection surf = m.get_surface_faces_for_vertex(vid);
        for (const simplex::Face& f : surf.faces()) {
            const auto& fv = f.vertices();
            const size_t fid = std::get<1>(m.tuple_from_face(fv));
            const std::shared_ptr<Envelope> check_env =
                m.smoothing_containment_envelope(vid, fv, FA_read[fid]);
            if (check_env && m.vertices_outside(*check_env, fv)) {
                if (counters) ++counters->envelope;
                return false;
            }
        }
    } else if (VA[vid].m_is_on_surface) {
        const auto& FA_read = std::as_const(m.m_face_attribute);
        const simplex::SimplexCollection surf = m.get_surface_faces_for_vertex(vid);
        // Every face around the vertex inside its containment envelope, asked in
        // Envelope::any_outside's order.
        thread_local std::vector<Envelope::TriangleQuery> queries;
        thread_local std::vector<std::shared_ptr<Envelope>> envelopes; // keeps them alive
        queries.clear();
        envelopes.clear();
        for (const simplex::Face& f : surf.faces()) {
            const auto& fv = f.vertices();
            const size_t fid = std::get<1>(m.tuple_from_face(fv));
            std::shared_ptr<Envelope> check_env =
                m.smoothing_containment_envelope(vid, fv, FA_read[fid]);
            if (!check_env) continue;
            queries.emplace_back(
                check_env.get(),
                std::array<Eigen::Vector3d, 3>{
                    {VA_read[fv[0]].m_posf, VA_read[fv[1]].m_posf, VA_read[fv[2]].m_posf}});
            envelopes.push_back(std::move(check_env));
        }
        const bool outside = Envelope::any_outside(queries);
        envelopes.clear();
        if (outside) {
            if (counters) ++counters->envelope;
            return false;
        }
    }

    // The other side: the input near the faces (TetOptimizerMesh::cover_input()).
    if (!m.smoothing_covers_input(vid)) {
        if (counters) ++counters->envelope;
        return false;
    }

    if (counters) ++counters->accepted;
    return true;
}


/**
 * @brief One Newton smoothing step for a single vertex of a 2D mesh.
 *
 * The 3D sibling above, one dimension down: 3-vertex elements assembled as 6 doubles, and
 * containment tested on the surface *edges* incident to the vertex rather than on triangles.
 * Deliberately a separate function rather than a dimension-templated one -- the arity, the
 * containment test and the position handling all differ, so branching on a dimension
 * parameter throughout would read worse than two bodies that each say what they do.
 *
 * `Mesh` must provide, on top of what wmtk::TriMesh already gives:
 *   - m_vertex_attribute[vid].m_is_on_surface, m_face_attribute[fid].m_quality
 *   - is_inverted_f(size_t fid), is_inverted(size_t fid), get_quality(size_t fid)
 *   - smoothing_cell_energy(fid, quality): what the quality veto compares per face
 *     (TriOptimizerMesh: the quality itself unless an application overrides)
 *   - smoothing_ring_energy(ring, stored): what the projected step compares for the whole
 *     one-ring (TriOptimizerMesh: the max of smoothing_cell_energy() unless overridden)
 *   - Vector2d smoothing_position(size_t vid) const
 *   - void set_smoothing_position(size_t vid, const Vector2d& p)
 *       writes the working position and its exact/rational copy together
 *   - smoothing_energy_envelope(vid), the pull, and smoothing_containment_envelope(vid, edge,
 *     attr) per incident tracked segment, with m_edge_attribute (null skips the segment)
 */
template <class Mesh>
bool smooth_vertex_2d(
    Mesh& m,
    const typename Mesh::Tuple& t,
    const SmoothVertexOptions& opts,
    std::unique_ptr<polysolve::nonlinear::Solver>& solver,
    SmoothRejectCounters* counters = nullptr)
{
    const size_t vid = t.vid(m);
    auto& VA = m.m_vertex_attribute;
    auto& FA = m.m_face_attribute;

    const std::vector<size_t>& locs = m.get_one_ring_fids_for_vertex(t);
    assert(!locs.empty());

    // Every cell's inversion test before any cell's energy, as in smooth_vertex_3d().
    for (const size_t fid : locs) {
        if (m.is_inverted_f(fid)) {
            // Nothing to optimize from: a neighbour that is not rounded can leave a face
            // inverted in floats even when it is fine exactly.
            if (counters) ++counters->already_inverted;
            return false;
        }
    }
    double max_quality = 0.;
    for (const size_t fid : locs) {
        max_quality = std::max(max_quality, m.smoothing_cell_energy(fid, FA[fid].m_quality));
    }

    // AMIPS wants each face as 6 doubles with the moving vertex first, keeping the winding.
    std::vector<std::array<double, 6>> assembles;
    assembles.reserve(locs.size());
    for (const size_t fid : locs) {
        std::array<size_t, 3> vs = m.oriented_tri_vids(fid);
        size_t v_loc = 0;
        for (size_t i = 0; i < 3; ++i) {
            if (vs[i] == vid) {
                v_loc = i;
                break;
            }
        }
        const std::array<size_t, 3> buf = vs;
        vs[0] = buf[v_loc];
        vs[1] = buf[(v_loc + 1) % 3];
        vs[2] = buf[(v_loc + 2) % 3];

        std::array<double, 6> T;
        for (int i = 0; i < 3; i++) {
            const Vector2d p = m.smoothing_position(vs[i]);
            T[i * 2] = p[0];
            T[i * 2 + 1] = p[1];
        }
        assembles.push_back(T);
    }

    if (!solver) {
        solver = create_basic_solver();
    }

    const double amips_w = opts.w_amips > 0 ? opts.s_amips * opts.w_amips : 1.0;
    auto amips_energy = std::make_shared<AMIPSEnergy2D>(assembles, amips_w);

    // An application-supplied term for this vertex. It carries its own weight, exactly as
    // ExactDistanceEnergy2D below does, so it is summed here at 1. Null for TriWild and
    // SimWild, which leaves `base_energy` as `amips_energy` and every expression below exactly
    // what it was.
    const std::shared_ptr<polysolve::nonlinear::Problem> extra_energy =
        m.smoothing_extra_energy(vid);
    std::shared_ptr<polysolve::nonlinear::Problem> base_energy = amips_energy;
    if (extra_energy) {
        auto sum = std::make_shared<EnergySum>();
        if (opts.w_amips > 0) sum->add_energy(amips_energy);
        sum->add_energy(extra_energy);
        base_energy = sum;
    }
    std::shared_ptr<polysolve::nonlinear::Problem> total_energy = base_energy;

    auto solve = [&]() {
        VectorXd x = m.smoothing_position(vid);
        try {
            solver->minimize(*total_energy, x);
        } catch (const std::exception&) {
            // A failed line search is reported by throwing; the position reached is still
            // the best found, and the checks below decide whether to keep it.
        }
        m.set_smoothing_position(vid, Vector2d(x));
    };

    // Neighbours along the incident surface edges, captured before the solve. Only `vid`
    // moves, so their positions are the same either way, but taking them first matches what
    // both applications did and keeps the assert below meaningful.
    // The segments themselves are kept too, for the per-segment containment below.
    std::vector<Vector2d> surf_neighbors;
    std::vector<std::array<size_t, 2>> surf_edges;
    if (VA[vid].m_is_on_surface) {
        const simplex::SimplexCollection es = m.get_surface_edges_for_vertex(vid);
        surf_neighbors.reserve(es.edges().size());
        surf_edges.reserve(es.edges().size());
        for (const simplex::Edge& e : es.edges()) {
            const auto& evs = e.vertices();
            surf_neighbors.push_back(m.smoothing_position(evs[0] != vid ? evs[0] : evs[1]));
            surf_edges.push_back(evs);
        }
        assert(!surf_neighbors.empty());
    }

    // Per-vertex rather than the mesh's single m_envelope, and split into the PULL and the
    // CONTAINER exactly as the 3D path above: see TriOptimizerMesh::smoothing_energy_envelope.
    // The defaults return the old expression, so TriWild and SimWild are unaffected.
    const std::shared_ptr<Envelope> envelope = m.smoothing_energy_envelope(vid);

    // At width zero the candidate is the exact foot on the input (Envelope::exact_foot()), kept
    // exact where no double is on the input, so the position written below is the rational one.
    // As 3D.
    const bool exact_candidate =
        envelope && envelope->zero_width &&
        opts.smoothing_mode == SmoothVertexOptions::SmoothingMode::Projected;
    if (envelope && opts.smoothing_mode == SmoothVertexOptions::SmoothingMode::Projected) {
        // As the 3D path: the ring's value before the move is read here, before the solve moves
        // the vertex (see smoothing_ring_energy()); by default it is max_quality.
        const Vector2d x_orig = m.smoothing_position(vid);
        const auto exact_orig = VA[vid].m_exact;
        const bool rounded_orig = VA[vid].m_is_rounded;
        const double ring_before = m.smoothing_ring_energy(locs, true);
        total_energy = base_energy;
        solve();
        const Vector2d x_new = m.smoothing_position(vid);

        // Place a candidate and report the ring's value there (smoothing_ring_energy()), or
        // infinity if it inverts. set_smoothing_position keeps the rational position in step,
        // which the exact is_inverted below depends on.
        const auto worst_at = [&](const Vector2d& p) {
            m.set_smoothing_position(vid, p);
            for (const size_t fid : locs) {
                if (m.is_inverted(fid)) {
                    return std::numeric_limits<double>::infinity();
                }
            }
            return m.smoothing_ring_energy(locs, false);
        };
        // The same at an exact candidate: rounded when its double is the candidate itself.
        const auto worst_at_exact = [&](const Vector2r& q) {
            const Vector2d qd = to_double(q);
            VA[vid].m_posf = qd;
            VA[vid].m_is_rounded = to_rational(qd) == q;
            if (VA[vid].m_is_rounded) {
                VA[vid].set_pos_to_posf();
            } else {
                VA[vid].set_pos(q);
            }
            for (const size_t fid : locs) {
                if (m.is_inverted(fid)) {
                    return std::numeric_limits<double>::infinity();
                }
            }
            return m.smoothing_ring_energy(locs, false);
        };

        bool accepted = false;
        std::vector<Vector2d> interp, proj; // kept for the nested pass below
        interp.reserve(opts.project_line_search_steps);
        proj.reserve(opts.project_line_search_steps);
        for (int k = 0; k < opts.project_line_search_steps; ++k) {
            const Vector2d p = x_orig + std::pow(0.5, k) * (x_new - x_orig);
            if (exact_candidate) {
                if (worst_at_exact(envelope->exact_foot(p)) < ring_before) {
                    accepted = true;
                    break;
                }
                continue;
            }
            Vector2d q;
            envelope->nearest_point(p, q);
            interp.push_back(p);
            proj.push_back(q);
            if (worst_at(q) < ring_before) {
                accepted = true;
                break;
            }
        }

        // Nothing ON the input was acceptable anywhere, so settle for getting as close to
        // it as the one-ring allows. For each candidate, bisect the segment from the
        // interpolated point (s = 0) to its projection (s = 1) for the LARGEST acceptable s.
        // s = 1 is already known to fail -- that is what the first pass just established --
        // so this brackets the boundary and converges up to it from below. Halving s down
        // from 1 instead would cap the result at the midpoint and leave the vertex needlessly
        // far from the input.
        // At width zero the nested pass's candidates, between the input and a point off it, are
        // off the input, and none would be accepted.
        if (!accepted && !exact_candidate && opts.project_line_search_nested_steps > 0) {
            for (size_t k = 0; k < proj.size() && !accepted; ++k) {
                double lo = 0.0, hi = 1.0; // lo: best acceptable so far, hi: known bad
                Vector2d best;
                bool found = false;
                for (int j = 0; j < opts.project_line_search_nested_steps; ++j) {
                    const double mid = 0.5 * (lo + hi);
                    const Vector2d cand = interp[k] + mid * (proj[k] - interp[k]);
                    if (worst_at(cand) < ring_before) {
                        lo = mid;
                        best = cand;
                        found = true;
                    } else {
                        hi = mid;
                    }
                }
                if (found) {
                    // worst_at left the vertex at the last candidate tried, which is not
                    // necessarily the best one.
                    worst_at(best);
                    accepted = true;
                }
            }
        }
        if (!accepted) {
            m.set_smoothing_position(vid, x_orig);
            if (exact_candidate) {
                VA[vid].m_exact = exact_orig;
                VA[vid].m_is_rounded = rounded_orig;
            }
            if (counters) ++counters->quality;
            return false;
        }
    } else if (envelope) {
        auto envelope_energy =
            std::make_shared<ExactDistanceEnergy2D>(envelope, opts.s_envelope * opts.w_envelope);

        if (opts.two_stage) {
            auto warmup = std::make_shared<EnergySum>();
            if (opts.w_amips > 0) warmup->add_energy(amips_energy, 1. / opts.w_amips);
            if (opts.w_envelope > 0) warmup->add_energy(envelope_energy, 1. / opts.w_envelope);
            if (extra_energy) warmup->add_energy(extra_energy);
            total_energy = warmup;
            solve();
        }

        auto weighted = std::make_shared<EnergySum>();
        if (opts.w_amips > 0) weighted->add_energy(amips_energy);
        if (opts.w_envelope > 0) weighted->add_energy(envelope_energy);
        if (extra_energy) weighted->add_energy(extra_energy);
        total_energy = weighted;
        solve();
    } else {
        solve();
    }

    // Per-vertex positional constraint, on top of the envelope. A mesh uses this to pin a
    // vertex to a 0-dimensional feature it stands for -- within a ball, so the vertex is
    // still free to move and improve quality, it just cannot walk away from the feature.
    // Meshes with no such features answer true unconditionally.
    if (!m.smoothing_position_is_allowed(vid, m.smoothing_position(vid))) {
        if (counters) ++counters->envelope;
        return false;
    }

    // The one-ring checks (inversion, the quality veto) before containment, as in
    // smooth_vertex_3d() and for its reason: the order decides what a refused move costs, never
    // which moves are accepted. Measured on the 16 TriWild [challenging] models, serial,
    // smoothing_mode "penalty": smoothing time 272 s -> 162 s, every output mesh byte-identical.
    if (exact_candidate && !VA[vid].m_is_rounded) m.note_unrounded();
    for (const size_t fid : locs) {
        if (m.is_inverted(fid)) {
            if (counters) ++counters->inverted;
            return false;
        }
    }
    double max_after_quality = 0.;
    for (const size_t fid : locs) {
        const double q = m.get_quality(fid);
        FA[fid].m_quality = q;
        max_after_quality = std::max(max_after_quality, m.smoothing_cell_energy(fid, q));
    }

    if (opts.quality_veto && (!VA[vid].m_is_on_surface || opts.quality_veto_on_surface)) {
        if (max_after_quality > max_quality) {
            if (counters) ++counters->quality;
            return false;
        }
    }

    // Containment, edge by edge rather than face by face as in 3D -- each segment against its
    // own CONTAINMENT envelope, which is not necessarily the one the vertex was pulled to.
    {
        const auto& EA_read = std::as_const(m.m_edge_attribute);
        const Vector2d p = m.smoothing_position(vid);
        for (size_t i = 0; i < surf_neighbors.size(); ++i) {
            const size_t eid = std::get<1>(m.tuple_from_edge(surf_edges[i]));
            const std::shared_ptr<Envelope> hold_env =
                m.smoothing_containment_envelope(vid, surf_edges[i], EA_read[eid]);
            if (!hold_env) continue;
            const std::array<Eigen::Vector2d, 2> edge = {{p, surf_neighbors[i]}};
            // At width zero, at the segment's exact positions (vertices_outside()).
            if (m.m_params.zero_width_envelope ? m.vertices_outside(*hold_env, surf_edges[i])
                                               : hold_env->is_outside(edge)) {
                if (counters) ++counters->envelope;
                return false;
            }
        }
    }
    // The other side: the input near the segments (TriOptimizerMesh::cover_input()).
    if (!m.smoothing_covers_input(vid)) {
        if (counters) ++counters->envelope;
        return false;
    }

    if (counters) ++counters->accepted;
    return true;
}

} // namespace wmtk::optimization
