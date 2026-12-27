#pragma once
#include <wmtk/OptimizerParameters.h>
#include <nlohmann/json.hpp>
#include <wmtk/Types.hpp>
#include <wmtk/components/simwild/expression_parser/Expression.hpp>
#include <wmtk/components/simwild/expression_parser/Parser.hpp>
#include <wmtk/utils/Rational.hpp>

#include <algorithm>

using ExpressionPtr = wmtk::components::simwild::expression_parser::ExpressionPtr;

namespace wmtk::components::topological_offset {

/**
 * @brief What the offset needs on top of the parameters every wmtk optimizer shares.
 *
 * The optimization phase reuses wmtk::TriOptimizerMesh / wmtk::TetOptimizerMesh, so everything
 * that phase reads -- target edge length, the split/collapse thresholds derived from it,
 * smoothing weights and pass count, the sizing knobs, the debug switch -- comes from
 * wmtk::OptimizerParameters and is not restated here. The bounding box stays here because its
 * type and meaning differ per application.
 *
 * Every key below means the same thing in 2D and 3D; the two pipelines are the same algorithm one
 * dimension apart, and a key that only one of them read would be a difference in the algorithm.
 */
struct Parameters : public wmtk::OptimizerParameters
{
    /// One entry of `offsets`: an input complex and the band grown from it alone, constructed in
    /// the same march as the other entries' and independent of them (see the spec).
    struct Offset
    {
        /// The tag expression as the json gives it. The run parses it into `expression` against
        /// the mesh's tags (topological_offset.cpp), which exist only once the mesh is read.
        std::string selection;
        ExpressionPtr expression;
        /// EXPERIMENTAL_t_ops_grow, 2D (12-13): the selection names a tracked feature
        /// ("region ...", "curve ...", "point ...", as the grow log names them), not a tag
        /// expression; I is that feature and its faces (TopoOffsetTriMesh::label_input_complex()).
        bool feature_selection = false;
        /// The side of the selection's boundary the band grows on (the spec's `direction`): away
        /// from its cells, into them, or both.
        enum class Direction { Out, In, Both };
        Direction direction = Direction::Out;
        /// The tags its band's cells take; none: ambient.
        std::set<std::string> output_tags;
        /// Absolute; if <= 0, init() derives it from target_distance_rel, relative to the bounding
        /// box diagonal.
        double target_distance = -1.;
        double target_distance_rel = 0.01;
    };
    std::vector<Offset> offsets;
    /// Every entry's output_tags but ambient, the mesh's tag 0 already: the tags the run adds to
    /// the mesh (init_from_image()).
    std::set<std::string> offset_output_tag;
    /// The tag expression of what the offset does not overwrite, as the json gives it; empty:
    /// nothing. The run parses it into `protected_expression` against the mesh's tags, as each
    /// entry's selection (topological_offset.cpp); null: nothing is protected.
    std::string protected_tags;
    ExpressionPtr protected_expression;

    /// Parses protected_tags against the mesh's tags (`tag_name_to_id`, which exist only once the
    /// mesh is read). 'ambient' is refused: the band grows into ambient cells, so protecting them
    /// leaves no offset to make (until 2026-11, as a name in a list, it was skipped with a warning;
    /// a term of an expression cannot be skipped).
    void parse_protected_tags(const std::map<std::string, int64_t>& tag_name_to_id)
    {
        protected_expression = nullptr;
        if (protected_tags.empty()) return;
        protected_expression =
            wmtk::components::simwild::expression_parser::parse(protected_tags, tag_name_to_id);
        if (protected_expression->tag_names_involved().count("ambient"))
            log_and_throw_error("protected_tags: 'ambient' cannot be protected");
    }
    /// Whether a simplex whose own tags are `tags` is protected: they satisfy protected_tags.
    bool is_protected(const std::set<int64_t>& tags) const
    {
        return protected_expression && protected_expression->eval(tags);
    }
    /// The input's overlay tags (the mesh's m_overlay_tag_ids, copied by init_overlays()): laid
    /// over a cell, neither a band's nor a region's. Empty in a Parameters built by hand.
    std::set<int64_t> overlay_tag_ids;
    /// The tags of `tags` (a simplex's own) the offset keeps where it covers that simplex: its
    /// overlays, and, when the simplex is protected, those protected_tags names. With the names
    /// of a list joined by '|' this is a list's rule until 2026-11: each protected name it
    /// carries. An overlay is a protected tag wherever this is read (Uday 2026-12-01): a band
    /// cell keeps it, its surface stays held inside the band, and under keep_protected_crossings
    /// false the front's crossings with it may merge or split.
    std::set<int64_t> protected_kept(const std::set<int64_t>& tags) const
    {
        std::set<int64_t> kept;
        for (const int64_t t : tags)
            if (overlay_tag_ids.count(t)) kept.insert(t);
        if (!is_protected(tags)) return kept;
        const std::set<int64_t> named = protected_expression->tags_involved();
        for (const int64_t t : tags)
            if (named.count(t)) kept.insert(t);
        return kept;
    }
    /// Entry k's direction; Out with no entry, as a Parameters built by hand (the unit tests) is.
    /// Until 2026-11 the run-wide offset_in and offset_out, read for a single tet tag only.
    Offset::Direction direction(const size_t k) const
    {
        return k < offsets.size() ? offsets[k].direction : Offset::Direction::Out;
    }
    /// The smallest entry's target_distance, resolved by init(): the run-wide reader's (front_conv
    /// from front_conv_rel, min_edge_length, logs); each place of the optimization reads its own
    /// piece's (TopoOffsetTetMesh::place_piece()).
    double target_distance;
    double target_distance_rel;
    // Turn a non-converged run into a hard error instead of a warning. Off by default: a run that
    // misses the target is still a usable offset, and the warnings name the criterion that failed.
    // Integration tests set it true so a convergence regression fails rather than warns.
    bool throw_on_nonconvergence;
    /// 3D (2026-11-10), 2D (2026-11-11): throw when the level set is out of reach without the band
    /// touching a held object (TopoOffsetTetMesh / TopoOffsetTriMesh::check_level_set_reachable()),
    /// or, 2026-11-26, without changing the band's topology on a held surface's patch, once after
    /// the construction (check_held_patches_reachable()); false warns. See the spec.
    bool throw_on_unreachable_level_set = true;
    /// See the spec: false stops the run at the constructed offset, optimize_offset() is not
    /// called and the constructed band is written as the result.
    bool optimize_offset;
    /// See the spec (2026-11-20, 2D and 3D): after construction and before the optimization,
    /// grow the band toward the level set by topology-keeping label flips and level-set splits
    /// (TopoOffsetTriMesh / TopoOffsetTetMesh::label_growth()). With optimize_offset false the
    /// grown band is the result. On by default since 2026-11-25 (Uday).
    bool label_growth = true;
    /// EXPERIMENTAL_t_ops_loop (see the spec, 2026-12-06): the offset loop v0.1, t_split and
    /// t_collapse under the link condition on the band energy alone, in place of the march, label
    /// growth and the optimization (TopoOffsetTriMesh / TopoOffsetTetMesh::t_ops_loop()). One Out
    /// entry.
    bool t_ops_loop = false;
    /// EXPERIMENTAL_t_ops_allow_contact (see the spec, v0.2): tag-name pairs whose boundaries may
    /// touch under t_ops_loop (TopoOffsetTriMesh / TopoOffsetTetMesh::t_ops_loop()), each with its
    /// contact type (12-10), "through" or "weld", which the vertex take
    /// (EXPERIMENTAL_t_ops_vertex_take) and the 2D growth loop (EXPERIMENTAL_t_ops_grow) read;
    /// "through" where the entry names none.
    std::vector<std::array<std::string, 3>> t_ops_allow_contact;
    /// EXPERIMENTAL_t_ops_smooth (see the spec, 12-08): the loop's smoothing pass, "level_set",
    /// "free" or "off" (TopoOffsetTriMesh / TopoOffsetTetMesh::t_ops_loop()).
    std::string t_ops_smooth = "level_set";
    /// EXPERIMENTAL_t_ops_front_flips (see the spec, 12-09): 3D, the loop's swap pass flips front
    /// edges too, by main's surface swap under the pass's TetWild rules
    /// (TopoOffsetTetMesh::t_ops_loop()). On by default (Uday 12-09): main's 3D optimization flips
    /// the offset surface in its one swap step, and the loop does as main.
    bool t_ops_front_flips = true;
    /// EXPERIMENTAL_t_ops_direct_join (see the spec, 12-09): 3D, the contact-aware direct check
    /// decides the t = 1 where it can and x enters by relabelling (TopoOffsetTetMesh::t_ops_loop()).
    bool t_ops_direct_join = false;
    /// EXPERIMENTAL_t_ops_vertex_take (see the spec, 12-10): the growth step's takes are made
    /// per front vertex, each taking all or part of its star off S in one decision
    /// (TopoOffsetTriMesh::t_ops_loop(), and in 3D TopoOffsetTetMesh::t_ops_loop();
    /// offset-runs/loop_v01_cpp_2026-12-06/vertex_take/DESIGN.md).
    bool t_ops_vertex_take = false;
    /// EXPERIMENTAL_t_ops_no_march (see the spec, 12-10): no march; O starts empty on the input's
    /// boundary and the loop's takes grow it (construct_offset(); 3D not run yet, 12-10). It
    /// adds a weld pair (output tag, selection) to t_ops_allow_contact for every entry.
    bool t_ops_no_march = false;
    /// EXPERIMENTAL_t_ops_sigma_layer (see the spec, 12-10): the loop's repair also embeds Σ and
    /// cuts the edges from Σ at the level f = 1/2, and the take keeps O in f <= 1/2 (needs
    /// t_ops_no_march; 3D not run yet, 12-10).
    bool t_ops_sigma_layer = false;
    /// EXPERIMENTAL_t_ops_repair_each_pass (see the spec, 12-10): the take sub-loop repairs
    /// before its first pass and after every pass that advanced (needs t_ops_vertex_take; 3D not
    /// run yet, 12-10).
    bool t_ops_repair_each_pass = false;
    /// EXPERIMENTAL_t_ops_gap_no_split (see the spec, 12-10, Uday away; a NEW SPLIT REFUSAL to be
    /// agreed): with t_ops_vertex_take, the take splits no edge from S to a vertex of a tracked
    /// set the band may not touch.
    bool t_ops_gap_no_split = false;
    /// EXPERIMENTAL_t_ops_grow (see the spec): the growth loop of vertex_take/DESIGN.md (D and D'
    /// relative to the take at s, 12-12) in place of t_ops_loop()'s rounds
    /// (TopoOffsetTriMesh::t_ops_grow(); needs t_ops_no_march; entries with the same output tags
    /// are one band, other output tags not read yet). 3D (TopoOffsetTetMesh::t_ops_grow()) runs
    /// the same loop one dimension up.
    bool t_ops_grow = false;
    /// EXPERIMENTAL_t_ops_growth_termination_len (with t_ops_grow; Uday 12-13: "separate the
    /// termination l_k from that [the trace tolerance] ... keep explicit"): l_k, an absolute
    /// length, the same for every band; a simplex breaking (C) with diameter below it is left.
    /// Required (> 0) with t_ops_grow; before 12-13 l_k was sphere_trace_target_rel_tol x delta_k.
    double t_ops_growth_termination_len = 0;
    /// EXPERIMENTAL_t_ops_grow_tau, _max_tol, _tau_prime (with t_ops_grow): tau, max_tol and tau'
    /// of main.tex (sec:offset), absolute lengths fixed for the run, each the rational number its
    /// double stores. "let delta, tau, max_tol, the envelope width env, the guard l and the
    /// constant tau' of the cut rules be rational"; "max_tol > tau"; "0 < tau' < min(tau, max_tol
    /// - tau)"; "0 <= env < delta - tau". init() refuses the run otherwise, deciding exactly.
    double t_ops_grow_tau = 0;
    double t_ops_grow_max_tol = 0;
    double t_ops_grow_tau_prime = 0;
    /// EXPERIMENTAL_t_ops_grow_collapse_front_band (with t_ops_grow; see the spec): PR 1253's rule
    /// on the new front faces of a collapse. Off by default, for comparison only.
    bool t_ops_grow_collapse_front_band = false;
    /// The keys below belong to the earlier 12-12 rules, which no loop runs now; the 2D and 3D
    /// loops refuse them.
    /// EXPERIMENTAL_t_ops_grow_claim_joinable (see the spec): a take claims every candidate that
    /// passes the join test, in repeated passes.
    bool t_ops_grow_claim_joinable = false;
    /// EXPERIMENTAL_t_ops_grow_ids_descending (see the spec; an order check): fronts of equal
    /// distance take in descending vertex id.
    bool t_ops_grow_ids_descending = false;
    /// EXPERIMENTAL_t_ops_grow_subcomplex (see the spec): D and D' the full subcomplexes on the
    /// allowed and the forbidden vertices, repaired after every take; one offsets entry.
    bool t_ops_grow_subcomplex = false;
    /// EXPERIMENTAL_t_ops_grow_split_unjoinable_notches (see the spec): with
    /// t_ops_grow_subcomplex and t_ops_grow_claim_joinable, a notch edge is split only if no
    /// triangle on it, in D and in no band, passes the join test.
    bool t_ops_grow_split_unjoinable_notches = false;
    /// EXPERIMENTAL_t_ops_grow_no_refusals (see the spec): with t_ops_grow_subcomplex, no split is
    /// refused (no l / 2 spacing rule).
    bool t_ops_grow_no_refusals = false;
    /// EXPERIMENTAL_t_ops_keep_cannot_advance (see the spec, 12-10, Uday away; a refusal of
    /// collapses and swaps, to be agreed): the loop's length collapses and swaps keep every front
    /// vertex that cannot advance next to a region so.
    bool t_ops_keep_cannot_advance = false;
    // Half-width of the envelope that holds the held surfaces (3D: every region boundary, the
    // input complex's included, and the domain wall; see the spec doc).
    // Absolute; if <= 0, computed from envelope_size_rel (relative to the bbox diagonal) by
    // init(). The spec's defaults, so a Parameters built without init() (the unit tests) holds
    // defined values rather than uninitialized ones; its envelope_size is then -1, which the
    // envelope build refuses, so such a test sets envelope_size itself.
    double envelope_size = -1.0;
    double envelope_size_rel = 1e-3;
    /// Half-width of the tube that holds the order-2 edges of the held surfaces -- their rims and
    /// non-manifold edges -- as a fraction of envelope_size, and the radius of the anchors where
    /// those curves end or three or more meet. 1, as tetwild's and simwild's key of the same name.
    /// 2D: the radius of the anchors where the held curves end or three or more meet
    /// (TopoOffsetTriMesh::hold_curves_and_points()).
    double order2_envelope_ratio = 1.0;
    /// Half-width of the tube that holds the input complex's own curves -- a curve offset's
    /// segments (TopoOffsetTetMesh::hold_curves_and_points()) -- as a fraction of envelope_size,
    /// and the radius of the anchors where they end or three or more meet, and of its points. 1,
    /// as tetwild's and simwild's key of the same name. 2D: the radius of the input points'
    /// anchors and of a complex's isolated points (TopoOffsetTriMesh::hold_curves_and_points()).
    double feature_envelope_ratio = 1.0;

    // ---- the convergence epsilon ----
    // front_conv is an ABSOLUTE LENGTH, resolved in init(); if <= 0 it is computed from
    // front_conv_rel, which since 2026-10-21 is a fraction of TARGET_DISTANCE -- the config's,
    // fixed for the run (from 2026-09-23 to 2026-10-20 it was a fraction of the bounding box
    // diagonal). init() refuses a front_conv above target_distance: an epsilon coarser than the
    // offset it measures cannot decide anything.
    //
    // THE ONE BAR, in 2D and in 3D. One quantity is measured everywhere -- over a simplex's
    // stencil (a face's in 3D, a front chord's in 2D), the RMS of the distance to the level set
    // along the field (OffsetPotential::relative_residual(), which for the euclidean field is the
    // relative error (Phi - c)/c) -- and compared against this. A vertex is placed when that same
    // measure at the vertex alone is within it, which is the order-0 stencil, so the vertex
    // measure and the face (chord) measure are one measure at two sample counts. Replaces
    // vertex_conv / sag_conv, which split the two apart 2026-09-23. The loop exits on the settle
    // test; the vertex measure is a diagnostic since 2026-09-25.
    double front_conv;
    double front_conv_rel;

    /// The convergence epsilon as a FRACTION of target_distance, which is the form the
    /// dimensionless relative error OffsetPotential::relative_residual() is compared against. A
    /// mean of squared relative errors is below front_conv_frac()^2 exactly when the same mean
    /// taken in lengths is below front_conv^2 -- the two differ by target_distance^2 on both
    /// sides -- so which form the code uses is a matter of where the division sits, not of what
    /// is being asked.
    double front_conv_frac() const { return front_conv / std::max(target_distance, 1e-16); }
    /// The weight w of AMIPS in the per-cell energy: the energy's AMIPS term, in 3D
    /// (w / stop_energy^3) vol AMIPS^3 (TopoOffsetTetMesh::cell_energy()), in 2D
    /// (w / stop_energy^3) area AMIPS^3 (TopoOffsetTriMesh::cell_energy()). See the spec.
    double offset_amips_weight = 1.;
    /// Log-only: after every operation pass, the held objects' contact topology against the pass
    /// before (TopoOffsetTetMesh / TopoOffsetTriMesh::held_topology_check(); see the spec).
    bool debug_held_topology = false;
    /// DEBUG_take_frames (see the spec): a debug frame after every vertex take (2D).
    bool debug_take_frames = false;
    /// DEBUG_growth_round_log (see the spec): the Growth loop's per-round log-only diagnostics.
    bool debug_growth_round_log = true;
    /// EXPERIMENTAL_exit_no_folds (see the spec): the loop does not exit while a fold
    /// (TopoOffsetTetMesh::fold_test()) remains.
    bool exit_no_folds = true;
    /// EXPERIMENTAL_label_cleanup (see the spec), 3D: after each operation group's operation
    /// passes, cells on the wrong side of the level set flip between band and non-band where the
    /// flip keeps both labels' topology (TopoOffsetTetMesh::label_cleanup()). "off" (band rule
    /// "corner_bound" needs it) or "one_sided_at_target" (the default). 2D
    /// (TopoOffsetTriMesh::label_cleanup()): the same modes.
    std::string label_cleanup = "one_sided_at_target";
    /// The outer loop's budget in turns. The loop leaves on the front test; this is only the
    /// guard.
    int max_rounds = 30;
    // Sampling density of THE measure -- both the criterion's and the energy's, in 2D and 3D --
    // and of the residual diagnostics that share the lattice. Order k puts these points on a
    // face (3D):
    //   0 -> 3, the CORNERS alone, so the measure is exactly the three vertices' placement error;
    //   k >= 1 -> the vertices of the triangle subdivided k-1 times by 4-way midpoint refinement
    //   plus the centroid of each of its 4^(k-1) sub-triangles, i.e. 4, 10, 31, 109, ...
    // and on a front chord (2D), the same rule one dimension down:
    //   0 -> 2, the ENDS alone;
    //   k >= 1 -> the vertices of the chord cut into 2^(k-1) pieces plus the midpoint of each
    //   piece, i.e. 3, 5, 9, 17, ...
    // The corners are IN the stencil, unlike the strictly interior lattice this replaces, because
    // the quantity measured is a distance to the level set rather than an interpolation error and
    // so is not identically zero there. Raising it costs a Phi value per sample in
    // energy_criterion() and the frames, and in 2D also in every front solve (its stencil energy,
    // until the 2D smoother is ported); neither energy has a face or chord term.
    // See TopoOffsetTetMesh::for_each_face_sample, TopoOffsetTriMesh::for_each_edge_sample.
    // That is EXPERIMENTAL_stencil_type "subdivision", the default; the other types (3D) have
    // their own lattices, below.
    int stencil_order = 1; // the spec's default
    /// EXPERIMENTAL_stencil_type (3D, 2026-10-28): which points stencil_order's face stencil
    /// holds. "subdivision" (the default): the lattice above, subdivision_face_stencil().
    /// "interior": interior_face_stencil(), (i, j, l) / (k + 2), i, j, l >= 1. "fem":
    /// fem_face_stencil(), the degree-k Lagrange nodes (i, j, l) / k, i, j, l >= 0 (order 1 the
    /// corners, 2 + the edge midpoints, 3 + two per edge and the centroid), weighted by their
    /// lumped area weights (fem_face_stencil_weights()). "interior" and "fem" need stencil_order
    /// >= 1. See the spec doc. 2D does not read it.
    std::string stencil_type = "subdivision";
    /// Construction only (optimize_offset false), 2D and 3D: the output .msh carries the node
    /// field corr_input_vid, each offset vertex's input-complex vertex (see the spec).
    bool save_offset_correspondence = false;
    /// How the marching places the offset (see the spec). A target_distance below the maximum
    /// marchable distance is traced to; otherwise "max_marchable_fallback" traces to half the
    /// maximum marchable distance and "midpoint_fallback" splits every marched edge at its
    /// midpoint. See marching_tris() / marching_tets().
    std::string construction_mode = "max_marchable_fallback";
    /// Construction-only 3D mixed union: a separate radius for maximal curves/points.
    /// Zero retains the uniform target_distance. Positive values use a weighted union distance.
    double construction_curve_target_distance = 0;
    double sphere_trace_target_rel_tol; ///< |d - D| <= tol x D ends the trace (D: see above)
    /// Smoothing passes before the march that push the outer ends of the marched edges out to
    /// 2 x target_distance; they stop early once every outer end is beyond target_distance +
    /// front_conv. 0 (the default) = off. See the spec doc and
    /// TopoOffsetTetMesh::repulsion_smoothing() / TopoOffsetTriMesh::repulsion_smoothing().
    int repulsion_smoothing_passes = 0;
    /// 2D and 3D. After those passes, at most this many rounds of the loop's operations (split,
    /// collapse, swap, each with its smoothing) before the march, with no refinement and no split
    /// of a marched edge; same stop test. 0 (the default) = off. See the spec doc.
    int repulsion_rounds = 0;
    /// EXPERIMENTAL (2026-10-12), 3D; 2D (2026-11-11, TopoOffsetTriMesh::band_cell_term(), area
    /// for vol): "corner_bound", "exact", and "exact_swept" and "front_flux" as "exact"'s energy
    /// with "exact"'s decisions. The band term b(t) of a band cell in the energy
    /// (TopoOffsetTetMesh::band_cell_term()). "corner_bound": vol times the min over all input
    /// triangles P of the corner mean of (d_P - delta) / delta, an upper bound on the cell's part
    /// of int_B (d - delta) / delta dV that no split raises. "exact": J_t / delta,
    /// J_t = int_t (d - delta) dV in closed form (ExactBandIntegral); an upper bound only on its
    /// rule-(a) pieces. "front_flux": the operations as "exact", the front smoother's band term in
    /// the front form (flux of a field G with div G = d - delta through the band's boundary faces
    /// at the vertex, plus the bisector jumps D_t of its flagged cells). "exact_swept"
    /// (2026-10-22; the default since 2026-11-10): "exact"'s energy, but each operation's rule reads the band integral's exact
    /// change where the band changes -- value() on the tets a moving vertex's boundary faces of
    /// the band sweep, or on the cone over a flip's changed faces -- instead of integrating whole
    /// cells before and after; the smoother searches on that same exact change (its derivatives
    /// by Reynolds' transport theorem over the band's boundary faces, or the ring cells' where a
    /// curved bisector crosses one), and its move is accepted on it, halved up to 4 times.
    /// See the spec doc and TopoOffsetTetMesh, EXACT SWEPT CHANGE.
    std::string band_volume_rule = "exact_swept";
    /// remesh_pass_after_growth (see the spec), 2D and 3D, with optimize_offset: before the loop,
    /// TetWild's (TriWild's) pass on the mesh after label growth (after the march when label_growth
    /// is false), from the sizing field at 1 everywhere, the offset surface held as
    /// remesh_pass_after_growth_envelope says (optimize_construction_pass()).
    /// Ignored when optimize_offset is false. See the spec doc.
    bool remesh_pass_after_growth = true;
    /// remesh_pass_after_growth_envelope (see the spec), read with label_growth: what the
    /// remesh pass after label growth holds the offset surface to, "front_conv" (the default) or
    /// "envelope_size". Without label growth the pass after the march holds it to half the
    /// distance the march traced it to. Every remesh pass runs only when the max AMIPS is at or
    /// over stop_energy.
    std::string remesh_pass_after_growth_envelope = "front_conv";
    /// remesh_pass_before_growth (see the spec), read with label_growth: the remesh pass also
    /// runs on the march's front, before label growth; whatever remesh_pass_after_growth says.
    bool remesh_pass_before_growth = false;
    /// remesh_pass_before_growth_envelope (see the spec), read with label_growth and
    /// remesh_pass_before_growth: what that pass holds the offset surface to, "front_conv",
    /// "envelope_size" or "half_traced_distance" (the default: half the distance the march traced
    /// it to).
    std::string remesh_pass_before_growth_envelope = "half_traced_distance";
    /// keep_protected_crossings (see the spec), under label_growth. false (the default since
    /// 2026-12-01; Uday: "overlay surfaces held, but two crossings could merge into one"):
    /// protected surfaces stay held, and the front's crossings with them may merge or split.
    /// true: those crossings keep the topology the construction gave them.
    bool keep_protected_crossings = false;
    /// The tags the label-change test reads for a cell (or a held face's side) whose own tags are
    /// `tags`: `tags` itself under keep_protected_crossings, else those without the protected tags
    /// it keeps (protected_kept()), ambient (0) when nothing else is left -- a cell inside a
    /// protected region only is, for the test, the ambient around it. With no protected_tags and
    /// no overlay, `tags` itself: the key changes nothing there.
    std::set<int64_t> topology_tags(const std::set<int64_t>& tags) const
    {
        if (keep_protected_crossings || (!protected_expression && overlay_tag_ids.empty()))
            return tags;
        const std::set<int64_t> kept = protected_kept(tags);
        std::set<int64_t> rest;
        for (const int64_t t : tags)
            if (!kept.count(t)) rest.insert(t);
        if (rest.empty()) rest.insert(0);
        return rest;
    }
    /// Not a key (a caller's): whether an input block the band covers -- a face tag or the sheet
    /// (3D), an edge tag or the curve group (2D) -- gives way unless protected
    /// (release_covered_face_tags(), release_covered_edge_tags()). True for the offset, whose band
    /// replaces what it covers; manifold_extraction, which carves with the band and returns every
    /// tagged block of its input (split where the carving crosses it), sets it false. MEASURED
    /// (2026-11-25) with the 2D release on: the extraction's tagged curve through the carved
    /// vertex came back 0.0566 short (manifold_extraction_carries_tagged_edges_points_2d).
    bool release_covered_tags = true;
    /// 3D: the fold predicate's angle (TopoOffsetTetMesh::fold_test()). A fold is an edge with
    /// two offset faces whose normals out of the band are within this many degrees of opposite,
    /// one of them turned from the field: the angle between its normal and the field's normal
    /// (grad d at its centroid, TopoOffsetTetMesh::front_face_field_angle()) over this. The same
    /// face test alone gives the debug frames' per-face field_angle_turned and the end-of-run
    /// [turned faces] count. See the spec doc.
    double foldover_angle = 30.;
    /// DEBUG (2026-10-29), 3D, with DEBUG_output: every debug frame also writes <frame>_stencil.vtu,
    /// one point per stencil point of every offset face with its offset error. See the spec doc.
    bool debug_stencil = false;
    /// settle_mark (see the spec): the test that marks the front on a settled turn. "vertex": a front vertex's own |d - target_distance| exceeds
    /// front_conv; its sizing is halved. "vertex_edge" (the default): "vertex", and also both ends
    /// of a front edge whose ends are within front_conv and whose midpoint is not have their sizing
    /// halved (they do not hold the exit). "max": a face's max of
    /// |d - target_distance| exceeds front_conv (exact up to rounding; an upper bound on rule-(a)
    /// pieces, see ExactBandIntegral::max_distance()). "rms": a face's share of the offset excess
    /// exceeds its bar energy, X_f = (1/2 delta) int_f (d - delta)^2 cos(theta) dA >
    /// front_conv^2 area(f) / (2 delta), i.e. the mean over f of (d - delta)^2 cos(theta) exceeds
    /// front_conv^2 (theta between the face's normal, out of the band, and grad d; signed), by the
    /// 3-edge-midpoint rule. See the spec doc.
    /// The growth loop (t_ops_grow) reads "vertex", "edge" and "face" instead, the tested points of
    /// its exit test: the front vertices, and optionally the midpoints of the front edges or the
    /// centroids of the front faces (TopoOffsetTetMesh::t_ops_grow() and 2D's); "edge" and "face"
    /// are its values only, and a growth config must set the key.
    std::string settle_mark = "vertex_edge";
    /// What the exit test settle_mark applies holds within front_conv, for the log lines that name
    /// it. `element`: "face" (3D) or "chord" (2D). "vertex_edge"'s edge marks refine only.
    std::string settle_exit_test(const std::string& element) const
    {
        if (settle_mark == "max") {
            return "every point of every front " + element + " within front_conv of the level set";
        }
        if (settle_mark == "rms")
            return "every front " + element + "'s RMS error within front_conv";
        return "every front vertex within front_conv of the level set";
    }
    std::string output_path; // no extension
    bool save_vtu;

    int num_threads; // number of threads for parallel execution (smoothing, collapse). 0 = serial
    /// Cap of the shared TriWild/TetWild loop, which runs only in the remesh passes
    /// (remesh_pass_before_growth, remesh_pass_after_growth).
    int max_iterations;
    // NO KEY since 2026-10-20 (offset_envelope / offset_envelope_rel removed): the offset
    // surface's envelope in a TetWild pass has envelope_size's eps, like every other held surface
    // (the remesh pass alone widens it). init() sets these two to
    // envelope_size / envelope_size_rel; only the 2D code still reads them.
    double offset_envelope = -1.;
    double offset_envelope_rel = -1.;

    // l_min from the paper: the shortest edge the sizing field may ask for, given as a multiple of
    // target_distance rather than of the bounding box because that is the scale the offset has;
    // min_edge_length is derived from min_edge_length_rel in init() when negative. A floor on
    // refinement, so raising it makes the result coarser. When not given, it falls back to the
    // offset envelope eps, following TetWild: a surface pinned only to within eps cannot buy
    // fidelity from shorter edges, so this is a runaway rail, not a resolution setting.
    double min_edge_length;
    double min_edge_length_rel;

    // ---- sizing field ----
    // bounds for VertexAttributes::m_sizing_scalar
    double min_sizing_scalar;
    double max_sizing_scalar;
    // gradation cap: neighboring vertices' sizing scalars may differ by at most this factor,
    // enforced by propagating the refinement outward (monotone, only ever lowers a
    // neighbor's scalar). <= 1 disables gradation entirely.
    double sizing_gradation;

    VectorXd box_min;
    VectorXd box_max;

    Parameters() = default;

    Parameters(const nlohmann::json& json_params)
    {
        for (const nlohmann::json& o : json_params["offsets"]) {
            Offset& entry = offsets.emplace_back();
            entry.selection = o["selection"];
            // The band's tags, named in full: "ambient" for the background (the mesh's tag 0), or
            // the body tags it takes. An empty list names nothing and is refused (until 2026-11 it
            // meant ambient); init_from_image() checks the list against the mesh's overlays: the
            // background or bodies, never both, and no overlay (a band keeps those it covers).
            if (o["output_tags"].empty()) {
                log_and_throw_error(
                    "offsets[{}]: output_tags is empty; name the band's tags, [\"ambient\"] for "
                    "the background",
                    offsets.size() - 1);
            }
            for (const std::string& tag : o["output_tags"]) {
                entry.output_tags.insert(tag);
                if (tag != "ambient") offset_output_tag.insert(tag);
            }
            entry.target_distance = o["target_distance"];
            entry.target_distance_rel = o["target_distance_rel"];
            const std::string direction = o["direction"];
            if (direction == "out") {
                entry.direction = Offset::Direction::Out;
            } else if (direction == "in") {
                entry.direction = Offset::Direction::In;
            } else if (direction == "both") {
                entry.direction = Offset::Direction::Both;
            } else {
                log_and_throw_error(
                    "offsets[{}].direction: '{}' is none of out, in, both",
                    offsets.size() - 1,
                    direction);
            }
        }
        if (offsets.empty()) log_and_throw_error("offsets: at least one offset is needed");
        protected_tags = json_params["protected_tags"];
        throw_on_nonconvergence = json_params["throw_on_nonconvergence"];
        throw_on_unreachable_level_set = json_params["throw_on_unreachable_level_set"];
        optimize_offset = json_params["optimize_offset"];
        label_growth = json_params["label_growth"];
        t_ops_loop = json_params["EXPERIMENTAL_t_ops_loop"];
        t_ops_allow_contact.clear();
        for (const auto& pair : json_params["EXPERIMENTAL_t_ops_allow_contact"]) {
            if (pair.size() != 2 && pair.size() != 3) {
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_allow_contact: each entry is two tag names and, "
                    "optionally, a contact type");
            }
            const std::string type = pair.size() == 3 ? pair[2].get<std::string>() : "through";
            // "forbid" (12-13, EXPERIMENTAL_t_ops_grow): [output tag, tracked feature name,
            // "forbid"]; TOpsGrow2d.cpp reads it.
            if (type != "through" && type != "weld" && type != "forbid") {
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_allow_contact: contact type '{}' is not 'through', "
                    "'weld' or 'forbid'",
                    type);
            }
            t_ops_allow_contact.push_back(
                {{pair[0].get<std::string>(), pair[1].get<std::string>(), type}});
        }
        t_ops_smooth = json_params["EXPERIMENTAL_t_ops_smooth"];
        t_ops_front_flips = json_params["EXPERIMENTAL_t_ops_front_flips"];
        t_ops_direct_join = json_params["EXPERIMENTAL_t_ops_direct_join"];
        t_ops_vertex_take = json_params["EXPERIMENTAL_t_ops_vertex_take"];
        t_ops_no_march = json_params["EXPERIMENTAL_t_ops_no_march"];
        if (t_ops_no_march && !(t_ops_loop && t_ops_vertex_take)) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_no_march needs EXPERIMENTAL_t_ops_loop and "
                "EXPERIMENTAL_t_ops_vertex_take: without the march only the takes grow O");
        }
        // O and I (the selection, where O starts) are welded (Uday 12-10): every output tag of an
        // entry gets a weld pair with its selection unless the config pairs them itself. Without
        // it I's boundary is a no-contact set and no take can start (gap2d, 12-10: nothing grew).
        if (t_ops_no_march) {
            for (const Offset& entry : offsets) {
                for (const std::string& tag : entry.output_tags) {
                    bool listed = false;
                    for (const auto& [n1, n2, type] : t_ops_allow_contact) {
                        listed = listed || (n1 == tag && n2 == entry.selection) ||
                                 (n2 == tag && n1 == entry.selection);
                    }
                    if (!listed) t_ops_allow_contact.push_back({{tag, entry.selection, "weld"}});
                }
            }
        }
        t_ops_sigma_layer = json_params["EXPERIMENTAL_t_ops_sigma_layer"];
        if (t_ops_sigma_layer && !t_ops_no_march) {
            log_and_throw_error("EXPERIMENTAL_t_ops_sigma_layer needs EXPERIMENTAL_t_ops_no_march");
        }
        t_ops_repair_each_pass = json_params["EXPERIMENTAL_t_ops_repair_each_pass"];
        if (t_ops_repair_each_pass && !t_ops_vertex_take) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_repair_each_pass needs EXPERIMENTAL_t_ops_vertex_take");
        }
        t_ops_gap_no_split = json_params["EXPERIMENTAL_t_ops_gap_no_split"];
        t_ops_keep_cannot_advance = json_params["EXPERIMENTAL_t_ops_keep_cannot_advance"];
        t_ops_grow = json_params["EXPERIMENTAL_t_ops_grow"];
        t_ops_growth_termination_len = json_params["EXPERIMENTAL_t_ops_growth_termination_len"];
        t_ops_grow_tau = json_params["EXPERIMENTAL_t_ops_grow_tau"];
        t_ops_grow_max_tol = json_params["EXPERIMENTAL_t_ops_grow_max_tol"];
        t_ops_grow_tau_prime = json_params["EXPERIMENTAL_t_ops_grow_tau_prime"];
        t_ops_grow_collapse_front_band = json_params["EXPERIMENTAL_t_ops_grow_collapse_front_band"];
        if (t_ops_grow && !t_ops_no_march) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow needs EXPERIMENTAL_t_ops_no_march");
        }
        t_ops_grow_claim_joinable = json_params["EXPERIMENTAL_t_ops_grow_claim_joinable"];
        t_ops_grow_ids_descending = json_params["EXPERIMENTAL_t_ops_grow_ids_descending"];
        t_ops_grow_subcomplex = json_params["EXPERIMENTAL_t_ops_grow_subcomplex"];
        t_ops_grow_split_unjoinable_notches =
            json_params["EXPERIMENTAL_t_ops_grow_split_unjoinable_notches"];
        t_ops_grow_no_refusals = json_params["EXPERIMENTAL_t_ops_grow_no_refusals"];
        if (t_ops_grow_no_refusals && !t_ops_grow_subcomplex) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow_no_refusals needs EXPERIMENTAL_t_ops_grow_subcomplex");
        }
        if (t_ops_grow_split_unjoinable_notches &&
            !(t_ops_grow_subcomplex && t_ops_grow_claim_joinable)) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow_split_unjoinable_notches needs "
                "EXPERIMENTAL_t_ops_grow_subcomplex and EXPERIMENTAL_t_ops_grow_claim_joinable");
        }
        if ((t_ops_grow_claim_joinable || t_ops_grow_ids_descending || t_ops_grow_subcomplex) &&
            !t_ops_grow) {
            log_and_throw_error("EXPERIMENTAL_t_ops_grow_* needs EXPERIMENTAL_t_ops_grow");
        }
        if (t_ops_grow_subcomplex && offsets.size() != 1) {
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow_subcomplex: one offsets entry only ({} given); several "
                "bands wait for the contact rules",
                offsets.size());
        }
        envelope_size = json_params["envelope_size"];
        envelope_size_rel = json_params["envelope_size_rel"];
        per_input_envelopes = json_params["per_input_envelopes"];
        order2_envelope_ratio = json_params["order2_envelope_ratio"];
        feature_envelope_ratio = json_params["feature_envelope_ratio"];
        front_conv = json_params["front_conv"];
        front_conv_rel = json_params["front_conv_rel"];
        stencil_order = json_params["stencil_order"];
        stencil_type = json_params["EXPERIMENTAL_stencil_type"];
        if (stencil_type != "subdivision" && stencil_type != "interior" && stencil_type != "fem") {
            log_and_throw_error(
                "EXPERIMENTAL_stencil_type is \"subdivision\", \"interior\" or \"fem\", not "
                "\"{}\"",
                stencil_type);
        }
        if (stencil_type != "subdivision" && stencil_order < 1) {
            log_and_throw_error(
                "EXPERIMENTAL_stencil_type \"{}\" needs stencil_order >= 1, not {}",
                stencil_type,
                stencil_order);
        }
        save_offset_correspondence = json_params["save_offset_correspondence"];
        construction_mode = json_params["construction_mode"];
        construction_curve_target_distance = json_params["construction_curve_target_distance"];
        sphere_trace_target_rel_tol = json_params["sphere_trace_target_rel_tol"];
        repulsion_smoothing_passes = json_params["EXPERIMENTAL_repulsion_smoothing_passes"];
        repulsion_rounds = json_params["EXPERIMENTAL_repulsion_rounds"];
        band_volume_rule = json_params["EXPERIMENTAL_band_volume_rule"];
        if (band_volume_rule != "corner_bound" && band_volume_rule != "exact" &&
            band_volume_rule != "front_flux" && band_volume_rule != "exact_swept") {
            log_and_throw_error(
                "EXPERIMENTAL_band_volume_rule is \"corner_bound\", \"exact\", \"front_flux\" "
                "or \"exact_swept\", not \"{}\"",
                band_volume_rule);
        }
        remesh_pass_after_growth = json_params["remesh_pass_after_growth"];
        foldover_angle = json_params["foldover_angle"];
        settle_mark = json_params["settle_mark"];
        if (settle_mark != "max" && settle_mark != "rms" && settle_mark != "vertex" &&
            settle_mark != "vertex_edge" && settle_mark != "edge" && settle_mark != "face") {
            log_and_throw_error(
                "settle_mark is \"max\", \"rms\", \"vertex\", \"vertex_edge\", \"edge\" or "
                "\"face\", not \"{}\"",
                settle_mark);
        }
        // The offset loop reads neither (its tests would take them for "max").
        if ((settle_mark == "edge" || settle_mark == "face") && !t_ops_grow) {
            log_and_throw_error(
                "settle_mark \"{}\" is a growth-loop value (EXPERIMENTAL_t_ops_grow)",
                settle_mark);
        }
        output_path = json_params["output"];
        save_vtu = json_params["save_vtu"];

        num_threads = json_params["num_threads"];
        max_iterations = json_params["max_iterations"];

        min_edge_length = json_params["min_edge_length"];
        min_edge_length_rel = json_params["min_edge_length_rel"];

        min_sizing_scalar = json_params["min_sizing_scalar"];
        max_sizing_scalar = json_params["max_sizing_scalar"];
        sizing_gradation = json_params["sizing_gradation"];

        // ---- inherited from wmtk::OptimizerParameters ----
        debug_output = json_params["DEBUG_output"];
        debug_stencil = json_params["DEBUG_stencil"];
        if (debug_stencil && !debug_output) {
            log_and_throw_error(
                "DEBUG_stencil writes a file beside every debug frame: it needs DEBUG_output");
        }
        lr = json_params["length_rel"];
        l = json_params["length"];
        stop_energy = json_params["stop_energy"];
        num_smoothing_passes = json_params["num_smoothing_passes"];
        interleaved_smoothing = json_params["interleaved_smoothing"];
        interleaved_smoothing_passes = json_params["interleaved_smoothing_passes"];
        colored_smoothing = json_params["colored_smoothing"];
        split_high_valence_threshold = json_params["split_high_valence_threshold"];
        // skip_good_regions is deliberately not exposed: it would restrict a smoothing pass to
        // cells still far from stop_energy, but the smoother is what places the offset boundary,
        // so a well-shaped yet badly-placed patch is exactly what must not be skipped.
        // The coarsening group is not in the spec: the offset does not coarsen (coarsen_pass keeps
        // OptimizerParameters' false); a remesh after the offset does.
        stuck_refine_stall_eps = json_params["stuck_refine_stall_eps"];
        stuck_refine_cooldown = json_params["stuck_refine_cooldown"];
        stuck_refine_num_worst = json_params["stuck_refine_num_worst"];
        stuck_refine_rings = json_params["stuck_refine_rings"];
        stuck_refine_factor = json_params["stuck_refine_factor"];
        stuck_refine_min_scalar = json_params["stuck_refine_min_scalar"];
        stuck_refine_gradation = json_params["stuck_refine_gradation"];
        stuck_refine_force_split = json_params["stuck_refine_force_split"];
        offset_amips_weight = json_params["offset_amips_weight"];
        debug_held_topology = json_params["DEBUG_held_topology"];
        debug_take_frames = json_params["DEBUG_take_frames"];
        debug_growth_round_log = json_params["DEBUG_growth_round_log"];
        exit_no_folds = json_params["EXPERIMENTAL_exit_no_folds"];
        remesh_pass_after_growth_envelope = json_params["remesh_pass_after_growth_envelope"];
        if (remesh_pass_after_growth_envelope != "front_conv" &&
            remesh_pass_after_growth_envelope != "envelope_size") {
            log_and_throw_error(
                "remesh_pass_after_growth_envelope is \"front_conv\" or \"envelope_size\", not "
                "\"{}\"",
                remesh_pass_after_growth_envelope);
        }
        remesh_pass_before_growth = json_params["remesh_pass_before_growth"];
        remesh_pass_before_growth_envelope = json_params["remesh_pass_before_growth_envelope"];
        if (remesh_pass_before_growth_envelope != "front_conv" &&
            remesh_pass_before_growth_envelope != "envelope_size" &&
            remesh_pass_before_growth_envelope != "half_traced_distance") {
            log_and_throw_error(
                "remesh_pass_before_growth_envelope is \"front_conv\", \"envelope_size\" or "
                "\"half_traced_distance\", not \"{}\"",
                remesh_pass_before_growth_envelope);
        }
        keep_protected_crossings = json_params["keep_protected_crossings"];
        label_cleanup = json_params["EXPERIMENTAL_label_cleanup"];
        if (label_cleanup != "off" && label_cleanup != "one_sided_at_target") {
            log_and_throw_error(
                "EXPERIMENTAL_label_cleanup is \"off\" or \"one_sided_at_target\", not \"{}\"",
                label_cleanup);
        }
        // "one_sided_at_target" reads d through the exact band integral, which
        // init_band_exact() builds under the "exact", "exact_swept" and "front_flux" rules,
        // label_growth, settle_mark "max" or DEBUG_output: refused here rather than at the first
        // clean-up.
        if (label_cleanup != "off" && band_volume_rule == "corner_bound" && settle_mark != "max" &&
            !debug_output) {
            log_and_throw_error(
                "EXPERIMENTAL_label_cleanup \"{}\" reads the distance through the exact band "
                "integral, which EXPERIMENTAL_band_volume_rule \"corner_bound\" does not build: "
                "set "
                "the clean-up \"off\", or another rule",
                label_cleanup);
        }
        max_rounds = json_params["max_rounds"];
        w_amips = json_params["w_amips"];
        smoothing_mode = json_params["smoothing_mode"];
        project_line_search_steps = json_params["project_line_search_steps"];
        project_line_search_nested_steps = json_params["project_line_search_nested_steps"];
        w_envelope = 1. - w_amips;
        perform_sanity_checks = json_params["perform_sanity_checks"];
    }

    void init(const VectorXd& min_, const VectorXd& max_)
    {
        box_min = min_;
        box_max = max_;

        // Not a user knob: a topological offset preserves the topology of the region it wraps, so
        // the shared collapse must always apply the substructure link condition, or a collapse
        // across a thin band pinches the two sides together and the region stops being manifold.
        // Set here because tetwild and simwild leave the flag off.
        preserve_topology = true;

        // Fills diag_l, l/lr and splitting_l2 / collapsing_l2. It also derives eps from epsr,
        // which the offset never reads: its envelope tolerance is m_envelope_eps, set on the mesh.
        init_lengths_from_diagonal((max_ - min_).norm());

        // Each entry's own distance, absolute or relative; the run's is the smallest of them. A
        // Parameters built by hand (the unit tests) has no entry and sets the run's directly.
        for (size_t k = 0; k < offsets.size(); ++k) {
            Offset& o = offsets[k];
            if (o.target_distance > 0) {
                o.target_distance_rel = o.target_distance / diag_l;
            } else {
                o.target_distance = o.target_distance_rel * diag_l;
            }
            if (!(o.target_distance > 0)) {
                log_and_throw_error(
                    "offsets[{}]: target_distance {} (target_distance_rel {}) is not positive",
                    k,
                    o.target_distance,
                    o.target_distance_rel);
            }
            if (k == 0 || o.target_distance < target_distance) target_distance = o.target_distance;
        }
        if (target_distance > 0) {
            target_distance_rel = target_distance / diag_l;
        } else {
            target_distance = target_distance_rel * diag_l;
        }

        // An ordinary relative length: it bounds how far a region boundary may drift in space, so
        // the bounding box is the right reference.
        if (envelope_size > 0) {
            envelope_size_rel = envelope_size / diag_l;
        } else {
            envelope_size = envelope_size_rel * diag_l;
        }

        // The parameters of the growth loop, rational (main.tex, sec:offset): every double is the
        // rational number it stores, and the conditions are decided on those numbers exactly.
        // "max_tol > tau", "0 < tau' < min(tau, max_tol - tau)", "0 <= env < delta - tau" (env:
        // the largest half-width that holds a tracked complex, envelope_size, resolved above, or
        // its multiple for the curves and points; delta: each entry's target_distance) and the
        // guard l > 0.
        if (t_ops_grow) {
            const double held =
                envelope_size * std::max({1.0, order2_envelope_ratio, feature_envelope_ratio});
            const Rational tau(t_ops_grow_tau), max_tol(t_ops_grow_max_tol),
                tau_p(t_ops_grow_tau_prime), env(held), l(t_ops_growth_termination_len), zero(0);
            if (!(tau_p > zero && tau_p < tau && tau_p < max_tol - tau && max_tol > tau))
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: needs max_tol > tau and 0 < tau' < min(tau, max_tol "
                    "- tau) (EXPERIMENTAL_t_ops_grow_tau {}, _max_tol {}, _tau_prime {})",
                    t_ops_grow_tau,
                    t_ops_grow_max_tol,
                    t_ops_grow_tau_prime);
            if (!(l > zero))
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_grow: needs the guard l > 0 "
                    "(EXPERIMENTAL_t_ops_growth_termination_len {})",
                    t_ops_growth_termination_len);
            for (const Offset& o : offsets) {
                if (!(env >= zero && env < Rational(o.target_distance) - tau))
                    log_and_throw_error(
                        "EXPERIMENTAL_t_ops_grow: needs 0 <= env < delta - tau (env {}, "
                        "target_distance {}, EXPERIMENTAL_t_ops_grow_tau {})",
                        held,
                        o.target_distance,
                        t_ops_grow_tau);
            }
        }

        // The convergence epsilon, absolute or relative; relative to target_distance (resolved
        // above), the offset it measures.
        // Several entries of offsets: each piece's bar is front_conv_rel of its own distance. An
        // absolute front_conv is one length for every piece, which entries of different distances
        // would each need read in their own units; refused for those until it is (a global
        // tolerance key, Uday 2026-11-09: "once things are working").
        if (front_conv > 0) {
            for (const Offset& o : offsets) {
                if (o.target_distance != target_distance) {
                    log_and_throw_error(
                        "front_conv {} (absolute) with offsets of different target distances ({} "
                        "and {}): give front_conv_rel, each offset's bar that fraction of its own "
                        "distance",
                        front_conv,
                        target_distance,
                        o.target_distance);
                }
            }
            front_conv_rel = front_conv / target_distance;
        } else {
            front_conv = front_conv_rel * target_distance;
        }

        // An epsilon coarser than the offset it measures decides nothing: every front vertex is
        // "placed" and every face "resolved" from the first turn, whatever the offset looks like.
        // Checked on the resolved ABSOLUTE values, so it catches the mistake whichever of the two
        // forms the config used to state it.
        if (front_conv > target_distance) {
            log_and_throw_error(
                "front_conv {} must be <= target_distance {}: the convergence epsilon cannot be "
                "coarser than the offset distance it measures, or every front face reads as "
                "resolved from the first turn",
                front_conv,
                target_distance);
        }

        // The held surfaces -- the input complex, the region boundaries and the box -- may move
        // within envelope_size, and the offset is measured to front_conv: an envelope wider than
        // the bar lets the input the band is grown from drift farther than the offset's own
        // accuracy, so the bar cannot be met where the offset has detail at that scale. Refused
        // rather than narrowed (Uday 2026-11-12): the config states the envelope. front_conv is
        // the smallest bar (several entries: front_conv_rel of the smallest distance). MEASURED
        // before (triwild20k_172573 at 0.9 delta_1, delta 0.414, front_conv 0.041, envelope_size
        // 1.76 from the default envelope_size_rel 1e-3): the input curves, held to 4.3 delta,
        // became chords across a hairpin's bend inside a 0.09-wide gap of the offset, and the run
        // stuck there for 80 turns; at envelope_size 0.035 it converged in 18. The two are
        // compared up to the rounding of the products that resolve them (a config giving them
        // equal must not be refused by an ulp).
        if (envelope_size > front_conv * (1. + 1e-12)) {
            log_and_throw_error(
                "envelope_size {} ({} x the bounding box diagonal {}) is wider than the bar "
                "front_conv {} ({} x target_distance {}): the input complex and the other held "
                "surfaces could move farther than the offset is measured to. Set envelope_size_rel "
                "<= {} (or envelope_size <= {}), or a coarser front_conv_rel",
                envelope_size,
                envelope_size_rel,
                diag_l,
                front_conv,
                front_conv_rel,
                target_distance,
                front_conv / diag_l,
                front_conv);
        }

        // The offset surface's envelope is envelope_size's (no key of its own since 2026-10-20);
        // the two fields only for the 2D code, which still reads them.
        offset_envelope = envelope_size;
        offset_envelope_rel = envelope_size_rel;

        // l_min is relative to the offset distance rather than the bounding box: it is the offset
        // that has to be resolved. See the declaration.
        if (min_edge_length_rel < 0) {
            // The envelope eps expressed as a multiple of target_distance, which is what this
            // wants: envelope_size, the offset surface's envelope too since offset_envelope went
            // (2026-10-20), resolved to an absolute length above.
            min_edge_length_rel = std::max(envelope_size / std::max(target_distance, 1e-16), 1e-12);
        }
        if (min_edge_length < 0) {
            min_edge_length = min_edge_length_rel * target_distance;
        } else {
            min_edge_length_rel = min_edge_length / std::max(target_distance, 1e-16);
        }
    }
};
} // namespace wmtk::components::topological_offset
