#pragma once

#include <algorithm>
#include <limits>
#include <string>
#include <wmtk/utils/Logger.hpp>

namespace wmtk {

/**
 * @brief The parameters tetwild, triwild and simwild all share.
 *
 * Moved here from tetwild's Parameters.h, which had the fullest field set and the
 * measurements written down. Each application derives its own Parameters from this and adds
 * what is genuinely its own.
 *
 * Two things deliberately stay in the applications:
 *
 *   * **The bounding box.** Its type differs by dimension (Vector3d / Vector2d / VectorXd) and,
 *     more importantly, so does its MEANING: tetwild's box_min/box_max are the *padded Delaunay
 *     box* while simwild's are the raw input bbox, and both are compared with `==` against
 *     vertex coordinates to tag bbox faces. Sharing one field would silently break the tagging
 *     in one of them. tetwild additionally keeps `min`/`max` for the input bbox.
 *   * **`l_min`.** tetwild and triwild set it to `eps`, simwild to `0.5 * eps`,
 *     topological_offset with EXPERIMENTAL_t_ops_grow to its smallest target length.
 *
 * Defaults here are tetwild's and triwild's shared defaults; simwild overrides the four it
 * deliberately differs on in its own struct, where the divergence is visible.
 */
struct OptimizerParameters
{
    bool output_enabled = true; // private execution policy, never a JSON algorithm option
    double epsr = 1e-3; // relative error bound (wrt diagonal)
    double eps = -1.; // absolute error bound
    double lr = 5e-2; // target edge length (relative)
    double l = -1.;
    double l_min = -1;
    double diag_l = -1.;

    bool preserve_topology = false;

    /**
     * envelope_reference "simplified" (true) or "input" (false, the default): which geometry
     * every envelope, tube and anchor is built around -- the surface or curve envelope, the
     * order-2 and feature tubes, the anchors -- one choice for all of them.
     *
     * "input": the original input, at eps times each one's ratio. What a simplification made
     * and the input does not have (rims, non-manifold edges, curve ends) is held around itself
     * as the insertion leaves it, since a free one erodes the input along its curve
     * (TetOptimizerMesh::InputCurves).
     *
     * "simplified": the SIMPLIFIED geometry, which replaces the input, at eps times each one's
     * ratio: the output is within eps of the simplification, so within simplify_eps + eps of the
     * input, and any simplify_eps is allowed -- a coarse simplification of a dense input
     * included. The geometry starts at the centre of the envelope it is held to, where around
     * the input it starts up to simplify_eps off it; the envelope is a hard veto, not a penalty,
     * so a surface handed to the optimizer close to the boundary has most of its moves refused.
     * Starving that headroom on tetwild (a simplification at 0.95 eps, simplify_envelope_ratio
     * 0.95 until 2026-11: the simplification free to use nearly the whole tolerance) turned a
     * converging run into a diverging one on Thingi10K 1368052.
     *
     * Refused without a simplification, and "input" with simplify_eps at or above eps
     * (utils::check_envelope_reference()). Until 2026-11 "simplified" built at eps -
     * simplify_eps, keeping the output within eps of the input, and fell back to the full eps
     * with a warning when nothing was left.
     */
    bool envelope_around_simplified = false;
    /**
     * per_input_envelopes (default true): with two or more inputs, each is held to its own --
     * one surface (2D: curve) envelope per input, one order-2 and one feature tube per input,
     * and the input simplification's envelope per input likewise -- rather than one shared
     * envelope of each kind for all inputs. false shares them: an input may then end up on
     * another within eps, for speed where inputs come within eps of each other (the
     * simplification measured 3% to 20% faster shared, 2026-11). Anchors are per point either
     * way. An input is an input file in tetwild and triwild, a label in simwild.
     */
    bool per_input_envelopes = true;
    /**
     * two_sided_envelope (default false): hold the input near the output too. The envelopes hold
     * the output near the input, and nothing then notices input that is lost where it comes back
     * within eps of itself: the tip of a stroke that runs out and back, or the crease of a sheet
     * folded onto itself, collapses back along the other part and stays inside. With it every
     * stretch of the input (in 3D, of its triangles' edges) is held by one tracked simplex of its
     * input within eps, and an operation that leaves one held by none is refused
     * (utils::InputCover, cover_input()). Read by tetwild, triwild and simwild's remeshing.
     */
    bool two_sided_envelope = false;
    /**
     * zero_width_envelope (default false): hold the input's tracked surfaces, curves and points
     * exactly, at width zero, instead of within eps (Envelope::zero_width). A surface vertex
     * moves or collapses only within the input surface, a curve vertex only along the input
     * curve, an anchored point not at all, each decided by exact predicates. Where no double
     * lies on the input -- a vertex a split or smoothing puts on a slanted plane -- the vertex
     * keeps its exact position: rounding it is refused while it would leave the input, and such
     * a vertex does not hold up the loop's "every vertex rounded" stop (vertex_kept_exact()).
     * Needs smoothing_mode "projected": the penalty is in units of eps. Only the envelopes
     * around the input: one an application builds around anything else (topological_offset's
     * front) keeps its width.
     */
    bool zero_width_envelope = false;
    /// The eps the order-2 tubes and the curve anchors are built at, before their ratio: the
    /// surface envelope's, eps, around whichever geometry envelope_around_simplified names.
    double order2_eps() const { return epsr * diag_l; }

    /**
     * Incident-cell count above which a link vertex accepts only one valence-increasing split
     * per pass, or 0 to disable the gate. Shared by the 2D and 3D Wild optimizers; SimWild uses
     * the same protection so tag-homogeneous runs follow the Wild path.
     */
    int split_high_valence_threshold = 0;

    // ---- Stuck-element sizing refinement --------------------------------
    // Trigger threshold: fire when the last iteration's improvement is small compared
    // with the distance the max energy still has to cover, i.e. refine when
    //     (prev_max - max) <= stall_eps * (max - target).
    // Equivalently: refine unless the mesh is on course to reach the target within
    // about 1/stall_eps more iterations. 0 => only when it does not improve at all.
    //
    // The denominator is the remaining distance, not prev_max, and that is the whole
    // point. Measured against prev_max, a mesh grinding down at a steady 1.3% per
    // iteration toward a target far below clears a 1% bar every single iteration and so
    // never looks stalled -- even though at that rate it needs on the order of a hundred
    // more iterations and the operations have in fact deadlocked. The escape hatch then
    // never fires, which is exactly the regime it exists for.
    double stuck_refine_stall_eps = 0.1;
    // Cooldown: after a refinement, skip this many improvement iterations before
    // refining again, so the operations get full passes to act on the new sizing
    // field before more refinement is added. 0 => may refine every iteration.
    //
    // 1, because refining every iteration can outrun the operations entirely. On
    // triwild20k 189017 at eps_rel 1e-4 the field ratchets down faster than split and
    // collapse can act on it: the mesh sits at ~31k faces for a dozen iterations, then
    // runs away 54k -> 96k -> 159k -> 5.8M and never converges, its max energy pinned at
    // the inverted sentinel. At cooldown 1 the same run climbs deliberately to 181k and
    // converges at 9.9994 in 35 iterations. Cooldown is the narrow instrument for this:
    // it slows the refinement rather than licensing collapse to undo refinement.
    //
    // Cost, measured over the 31 challenging models at stop_energy 10, cooldown 0 -> 1:
    //
    //     tetwild   iterations 185 -> 196 (+5.9%)  elements -1.8%  wall -5.3%
    //     triwild   iterations 166 -> 173 (+4.2%)  elements -0.1%  wall -6.2%
    //
    // A few percent more iterations, slightly fewer elements, and no wall-time cost -- the
    // extra iterations are cheaper ones. 1 is the knee: 2 and 3 buy a further 2-4% element
    // reduction in tetwild for +34% and +76% iterations.
    //
    // This supersedes an earlier reading of a 468-model triwild20k sweep, where cooldown 1
    // cost ~13% wall for identical mesh sizes and was taken as evidence that a cooldown
    // only delays the next escape. That holds where the escape hatch is not load-bearing;
    // it does not hold on the models where it is.
    int stuck_refine_cooldown = 1;
    // Number of worst cells (by energy) whose neighborhoods are refined.
    int stuck_refine_num_worst = 0;
    // Graph rings around each worst cell's vertices included in the refinement.
    int stuck_refine_rings = 0;
    // Multiplicative reduction of m_sizing_scalar per refinement (0.5 => /2).
    double stuck_refine_factor = 0.5;
    // Lower bound on m_sizing_scalar; read it through stuck_refine_floor(). Positive: the floor
    // as given (1e-3 here, kept by prismatic_mesh, which has its own refinement floor). Negative,
    // the JSON default of tetwild, triwild, simwild and topological_offset: follow l_min, see
    // stuck_refine_floor().
    double stuck_refine_min_scalar = 1e-3;

    /**
     * @brief The floor stuck-element refinement may lower m_sizing_scalar to.
     *
     * With stuck_refine_min_scalar negative: min(1e-3, l_min / l), so the target length can come
     * down to l_min (eps in tetwild and triwild, eps / 2 in simwild) but the floor is never above
     * 1e-3. At the default eps_rel 1e-3 and length_rel 0.05, l_min / l is 0.02 and the floor is
     * 1e-3, the fixed floor this replaced. It only binds for eps_rel below 1e-3 * length_rel.
     *
     * Why it follows eps: where the inserted surface leaves vertices closer together than eps
     * that the run may not merge (preserve_topology, coincident inputs), smoothing spreads them
     * by at most eps, and the cells around them need edges near eps. A model of offset pyramids
     * at eps = 1e-6 of a 4.3 m bounding box stalled for 30 minutes at max energy 3.8e16 with the
     * fixed floor (a target length of 213 eps), and also with a floor ten times lower; with
     * l_min / l it converged in 98 s. The floor was l_min / l before the fixed 1e-3, which was
     * meant to be lower than it.
     */
    double stuck_refine_floor() const
    {
        if (stuck_refine_min_scalar > 0) return stuck_refine_min_scalar;
        if (l_min > 0 && l > 0) return std::min(1e-3, l_min / l);
        return 1e-3;
    }
    // Gradation cap for the monotone sizing smoothing: neighboring sizings may
    // differ by at most this factor. The smoothing only ever *lowers* sizings
    // (spreads refinement outward), never raises the refined values, avoiding
    // sharp resolution jumps that make operations ill-conditioned.
    double stuck_refine_gradation = 2.0;
    // Force-split: when the max energy stalls, split each worst cell's longest edge
    // once, bypassing the split length gate. This unsticks a sliver whose edges are
    // too short to be split-eligible, WITHOUT touching the sizing field (which the
    // *factor ratchet above still drives). Adds at most one split per worst cell per
    // stall, so it does not bloat the element count.
    //
    // This deliberately applies to EVERY worst cell, including one already at its target
    // size. There used to be a stuck_refine_force_split_oversized_only gate that skipped
    // those, on the argument that AMIPS is scale invariant so subdividing a badly shaped
    // cell yields two badly shaped cells. The argument is sound about the cell itself and
    // wrong about the outcome: force-splitting it also refines its NEIGHBOURHOOD, and that
    // is what breaks a deadlocked configuration open. On Thingi10K 46024 -- the one model of
    // 10,000 in the sweep that finished above stop_energy -- the gate refused ~2000 tets on
    // every stall, the max energy froze at iteration 3 and stayed identical to 15 significant
    // figures for the remaining 77 iterations (4.6 h). Without the gate the same model
    // converges to 9.98 in 14 iterations and 11 minutes.
    bool stuck_refine_force_split = true;


    // ---- Skip good regions ----------------------------------------------
    // Only smooth vertices incident to a cell whose energy is >=
    // skip_good_regions_margin * stop_energy. Smoothing a vertex surrounded by
    // good cells does nothing, so skipping it is free (14-16x faster smooth
    // passes). Only smoothing is gated: gating the topology/sizing ops
    // (split/collapse/swap) starves the optimizer and blows up the element
    // count, so those always run over the whole mesh.
    bool skip_good_regions = false;
    // Safety margin on the "active" threshold: a cell is active when its energy is >= this
    // fraction of stop_energy, so vertices near cells sitting just below the target are
    // still smoothed.
    double skip_good_regions_margin = 0.9;

    double splitting_l2 = -1.; // the lower bound length (squared) for edge split
    double collapsing_l2 =
        std::numeric_limits<double>::max(); // the upper bound length (squared) for edge collapse

    double stop_energy = 100;

    /**
     * Relative weight of the AMIPS (quality) term against the envelope (stay-on-surface)
     * term during smoothing. w_envelope is derived as 1 - w_amips in each mesh's
     * constructor, so the small default means the envelope dominates and AMIPS acts as a
     * light quality preference.
     */
    double w_amips = 1e-4;
    /// "projected" or "penalty"; see SmoothVertexOptions::SmoothingMode.
    std::string smoothing_mode = "projected";
    /// Bisections tried before the projected search gives up. See SmoothVertexOptions.
    int project_line_search_steps = 12;
    /// Partial-projection bisections tried after it gives up; 0 disables that pass.
    int project_line_search_nested_steps = 0;

    /// Whether smoothing refuses a move that raises the worst incident element's quality. True
    /// is TriWild's and SimWild's behaviour; see optimization::SmoothVertexOptions::quality_veto
    /// for the objective it stops being the right rule for.
    /// This is used in topological_offset to allow the offset surface to move even if it reduces quality.
    bool smooth_quality_veto = true;
    double w_envelope = 1. - 1e-4; // derived; not read from json

    /// Number and placement of smoothing passes in the shared Wild optimization driver.
    int num_smoothing_passes = 2;
    /**
     * Parallel smoothing by color class instead of by locked partition.
     *
     * The vertices to smooth are split into classes of pairwise non-adjacent vertices, and the
     * classes run one after another, each fully in parallel and without any lock: two vertices
     * of a class share no edge and no cell, so neither writes what the other reads or writes.
     * They can share a neighbour, so the smoothing hooks of a derived mesh must read everything
     * outside the vertex's star through const access; every smooth of the pass checks it and
     * throws on the first offence (see TetOptimizerMesh::smooth_after). The result does not
     * depend on the number of threads. Serial runs (NUM_THREADS == 0) keep the original
     * single-queue order either way. Off: the locked partitioned pass.
     */
    bool colored_smoothing = true;
    /**
     * Refuse a collapse, swap or smoothing that folds the tracked surface over: one that leaves
     * more tracked faces not facing along -- facing against, or flat to -- the surface it
     * replaces (the tracked faces around it, their area vectors summed) or the surface it
     * leaves, than there were, or more such faces in the stars of the surface vertices it
     * touches, each against its own. Exact (orient3d); faces oriented as orient_tracked_face
     * does. A fold the input has can be undone, but none is made. Splits move nothing and are
     * not checked. Turns colored smoothing off: the check reads the stars of a vertex's
     * neighbours, which two vertices of one class may share.
     */
    bool check_surface_folds = false;
    /**
     * Refuse an operation that leaves a tracked surface vertex without a feasible extrusion
     * direction it had (section 3.3 of "Bijective Projection in a Shell"): a unit d with d . n >=
     * extrusion_direction_epsilon for the unit normal n of every tracked face around it, the faces
     * oriented as orient_tracked_face does. A vertex also has none on an edge with more than two
     * tracked faces, on an edge whose two faces are not oriented alike, where its faces form more
     * than one fan (pinched), or with a face of zero area. Every collapse, swap and smoothing is
     * checked as check_surface_folds checks them, on the surface vertices of the tracked faces it
     * changes; a split of a surface edge is checked too, and its new vertex may lack a direction
     * only where both ends of the edge do. A vertex without one (the insertion made it so) may stay
     * so, so no failure is ever made, and the check changes nothing else. Turns colored smoothing
     * off, for the reason check_surface_folds does. TetOptimizerMesh::extrusion_directions() checks
     * the whole surface.
     */
    bool check_extrusion_directions = false;
    /// TetWild only. At ordinary convergence refine around valid manifold stars
    /// without a direction, within both the pass budget and max_iterations.
    bool force_extrusion_directions = false;
    int extrusion_max_refinement_passes = 5;
    /// The smallest d . n check_extrusion_directions accepts, in (0, 1].
    double extrusion_direction_epsilon = 1e-3;
    bool interleaved_smoothing = true;
    int interleaved_smoothing_passes = 1;

    // ---- Coarsening pass -------------------------------------------------
    /**
     * A final pass that removes vertices without letting the max energy rise.
     *
     * The ordinary collapse refuses anything whose resulting cells are worse than the ring
     * they replace, and it judges that on the raw post-collapse geometry -- the worst moment
     * in the operation's life, before smoothing has had any chance to absorb the damage. So a
     * collapse that would be perfectly fine once its neighbourhood relaxes never happens, and
     * the converged mesh carries vertices it does not need.
     *
     * This pass takes the collapse optimistically instead: no quality pre-check, then
     * coarsen_local_smoothing_passes sweeps of smoothing over the coarsen_smooth_ring around
     * the merged vertex, and only then a decision -- keep it if the worst cell in the region
     * touched is no worse than before, undo the whole block otherwise. Because every cell
     * outside that region is untouched, "no worse locally" is exactly "no worse globally".
     *
     * Off by default. It is much cheaper than it used to be -- see
     * coarsen_local_smoothing_passes, whose default is now 0 -- but it still costs a full
     * collapse sweep over every edge, which on tetwild's models is several seconds on top of an
     * otherwise converged run. That is worth paying when element count is what matters, and not
     * worth paying silently for every caller, so it stays opt-in.
     */
    bool coarsen_pass = false;
    /**
     * Coarsen as far as the quality guarantee allows, instead of stopping at the target edge
     * length.
     *
     * The pass answers "how few elements can hold this max energy", and left unbounded that is
     * a much more aggressive question than it sounds -- the answer ignores how big the elements
     * become. Measured on tetwild's integration models it takes meshes from 40008 to 3563 cells
     * at unchanged max energy, because a converged mesh is sized by `l` and the adaptive sizing
     * field, not by what the quality target strictly requires, and all of that slack is
     * available once nothing bounds the element size.
     *
     * Turned off, the pass instead stops at the target edge length: an edge already at or past
     * `collapsing_l2` (0.8 * l, the same threshold the ordinary collapse uses) is left alone,
     * because collapsing it only makes its neighbours longer still. The sizing FIELD is
     * deliberately not applied -- that is a local refinement request driven by the optimizer's
     * own history, and honouring it here would leave the pass unable to undo refinement that
     * turned out to be unnecessary. The target length is the user's stated intent; the sizing
     * field is the optimizer's scratch work.
     *
     * On by default: the element count is the thing worth having, and a mesh that meets its
     * quality target with an eighth of the cells is the better answer even though its elements
     * are larger than length_rel nominally asked for. Turn it off to hold the target size.
     */
    bool coarsen_unbounded = true;
    /**
     * Refuse a collapse that leaves an edge the split pass would cut: one longer than 4/3 of the
     * target length, scaled by the sizing at its ends -- Botsch and Kobbelt's isotropic
     * remeshing, and isotropic_remeshing's option of the same name. Not to be confused with
     * collapse_all_edges()' `is_limit_length`, which decides which edges are offered for
     * collapse (those under 0.8 of the target); this one judges the edges a collapse leaves.
     *
     * Without it a collapse is judged by the edge it removes alone, so two collinear edges of a
     * curve merge into one up to 0.8 + 4/3 of the target; and since the optimization ends on
     * collapses (the last iteration's, then the bare pass after the loop), nothing cuts them
     * again. In coarsen_mesh() the target is the one asked for (the sizing mesh, else `l`), not
     * the sizing scalar, which that pass exists to undo. Off by default.
     */
    bool limit_collapse_length = false;
    /**
     * With a sizing mesh, mesh_improvement() does not stop on reaching the energy target while
     * more than this share of the edges is longer than 4/3 of its target (an edge the split pass
     * would cut), as long as the share keeps dropping by a tenth from one iteration to the next:
     * a weak enforcement of the field, which the energy target alone reaches after one iteration.
     * Without a sizing mesh, nothing changes.
     */
    double sizing_mesh_long_edge_tolerance = 0.01;
    /**
     * Smoothing sweeps over the ring, inside each candidate collapse, before judging it.
     *
     * 0 by default, which means the pass judges the collapse on its raw post-collapse geometry
     * and never smooths inside the operation. That sounds like it gives up the pass's whole
     * premise, and at the level of a single candidate it does: without the smoothing the
     * composite's reject rate rises from 25% to 39%. It does not cost coarsening, because the
     * pass runs to a fixed point -- a candidate the smoothing would have rescued is simply
     * replaced by another the pass finds instead, and the relaxation the mesh actually needs
     * comes from the ordinary global smoothing between rounds (coarsen_global_smoothing_passes).
     *
     * What it does cost is time, and enormously. The smoothed ball averaged 98 vertices on
     * tetwild's octocat, so at the old default of 2 sweeps a single candidate ran ~200 nonlinear
     * smoothing solves, and the pass ran 1.4 million of them to accept 5173 collapses. Measured
     * over seven tetwild models, dropping this to 0 (with coarsen_max_inner_passes 1) made the
     * pass 9.7x to 31.9x faster for about 1 percentage point of cell reduction.
     */
    int coarsen_local_smoothing_passes = 0;
    /**
     * Radius smoothed inside the collapse, and the radius the accept test measures over. The
     * lock claims one more ring than this, because smoothing a vertex reads its one-ring and
     * writes the quality of its incident cells.
     *
     * With coarsen_local_smoothing_passes at 0 nothing is smoothed, so this only sets how wide a
     * region the accept test compares. A wider region is a more permissive test -- it admits
     * untouched cells to both the before and after maxima, which is still sound, since an
     * untouched cell holds the global max up on both sides of the comparison -- so ring 2
     * coarsens slightly more. It also makes the pass lock 3 rings per operation where the
     * ordinary collapse locks 2, which is the single worst thing for its parallel scaling.
     *
     * 1 by default: on octocat that is 2.3x faster than ring 2 for 1.5 percentage points of
     * cell reduction, and it puts the pass's lock footprint back in line with every other pass.
     */
    int coarsen_smooth_ring = 1;
    /**
     * Ordinary whole-mesh smoothing passes between coarsening rounds.
     *
     * This is what makes a second round worth running at all -- see coarsen_max_rounds. Set
     * it to 0 and the rounds collapse to one.
     */
    int coarsen_global_smoothing_passes = 1;
    /**
     * Cap on the collapse/smooth alternation. It also stops as soon as a round accepts nothing.
     *
     * A round does NOT exist to finish what the previous one started: within a round the
     * collapse pass already runs to a fixed point (run_localized_to_convergence loops the
     * executor until nothing succeeds, re-offering failures whose neighbourhood changed), so
     * repeating the collapse alone finds nothing. What a round adds is the global smoothing
     * in between, which MOVES that fixed point.
     *
     * Two things stop the inner loop from absorbing it. The dirty-epoch retry re-offers a
     * failed collapse only if one of its endpoints was stamped by a SUCCESSFUL collapse's
     * renewal, so a whole-mesh smoothing pass -- which moves vertices no collapse touched --
     * is invisible to it. And a rejected composite is rolled back in full, its local smoothing
     * included, so rejections never accumulate progress within a round. The global pass is the
     * only geometry improvement that persists and unlocks further collapses.
     *
     * The returns decay fast, because each smoothing pass leaves the mesh closer to relaxed
     * than the last. Measured over the 16 challenging triwild models at five rounds, accepted
     * collapses by round were 68.8% / 21.7% / 7.2% / 1.8% / 0.5%. Every round costs a full
     * collapse_edge_before sweep over all edges plus a smoothing pass, so the default is two:
     * they carry 90.5% of the coarsening between them, and the three that would follow are
     * worth 9.5% for 60% of the pass's budget.
     */
    int coarsen_max_rounds = 2;
    /**
     * Cap on the collapse pass's own dirty-epoch retry loop inside one round; 0 is uncapped.
     *
     * Distinct from coarsen_max_rounds, which counts collapse+global-smoothing alternations.
     * This counts the passes run_localized_to_convergence makes within a single collapse pass,
     * re-offering failures whose neighbourhood a successful collapse disturbed. That filter
     * asks only whether the neighbourhood MOVED, not whether it moved helpfully, so a
     * productive first pass re-offers most of the mesh -- and here every re-offer that clears
     * the cheap checks pays the whole collapse pre-check chain before failing again.
     *
     * 1 by default, i.e. one pass per round and no retry within it. Measured on octocat, the
     * first pass found 5110 collapses in 135.8s and the three that followed found 27 in 38.4s;
     * the second round then found 36 more in 28s. Capping the inner loop keeps the first pass
     * and drops the rest, which is worth 1.2x on its own and more once the composite is cheap.
     * Rounds still repeat the pass (coarsen_max_rounds), and those DO pay off, because the
     * global smoothing between them moves the fixed point in a way this retry filter cannot see.
     */
    int coarsen_max_inner_passes = 1;

    bool debug_output = false;
    bool perform_sanity_checks = false;

    /// Move the background lattice's points inside its box off the regular lattice, so that its
    /// faces do not miss an axis-aligned input's edges by an ulp (utils::delaunay_box_mesh()).
    bool lattice_jitter = true;

    /**
     * @brief Derive the edge-length and envelope quantities from the bounding-box diagonal.
     *
     * The identical algebra in all three applications' init(). The caller computes diag_l from
     * its own bounding box (whose type and meaning differ -- see the class comment) and sets
     * its own l_min afterwards.
     */
    void init_lengths_from_diagonal(const double diag)
    {
        diag_l = diag;
        if (l > 0) {
            lr = l / diag_l;
        } else {
            l = lr * diag_l;
        }
        splitting_l2 = l * l * (16 / 9.);
        collapsing_l2 = l * l * (16 / 25.);

        if (eps > 0) {
            epsr = eps / diag_l;
        } else {
            eps = epsr * diag_l;
        }

        logger().info("PARAMS: eps = {}, l = {}", eps, l);
    }
};

} // namespace wmtk
