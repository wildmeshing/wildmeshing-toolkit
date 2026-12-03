#pragma once
#include <wmtk/OptimizerParameters.h>
#include <nlohmann/json.hpp>
#include <wmtk/Types.hpp>
#include <wmtk/components/simwild/expression_parser/Expression.hpp>
#include <wmtk/components/simwild/expression_parser/Parser.hpp>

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

    // ---- the smooth offset potential ----
    // Support radius of the potential, as a multiple of target_distance. Must be > 1: the offset
    // level set has to lie strictly inside the support, or the vertices on it get no gradient. A
    // band vertex that travels past the support is a hard error, not a silently frozen vertex.
    double offset_dhat_factor;
    std::string offset_field; ///< "smooth" (Phi level set) or "euclidean" (exact distance)
    // ---- the convergence epsilon ----
    // front_conv is an ABSOLUTE LENGTH, resolved in init(); if <= 0 it is computed from
    // front_conv_rel, which since 2026-10-21 is a fraction of TARGET_DISTANCE -- the config's,
    // fixed for the run, every growth stage included (from 2026-09-23 to 2026-10-20 it was a
    // fraction of the bounding box diagonal). init() refuses a front_conv above target_distance:
    // an epsilon coarser than the offset it measures cannot decide anything.
    //
    // THE ONE BAR, in 2D and in 3D. One quantity is measured everywhere -- over a simplex's
    // stencil (a face's in 3D, a front chord's in 2D), the RMS of the distance to the level set
    // along the field (OffsetPotential::relative_residual(), which for the euclidean field is the
    // relative error (Phi - c)/c) -- and compared against this. A vertex is placed when that same
    // measure at the vertex alone is within it, which is the order-0 stencil, so the vertex
    // measure and the face (chord) measure are one measure at two sample counts. Replaces
    // vertex_conv / sag_conv, which split the two apart 2026-09-23. What the loop exits on is
    // front_measure's choice; the vertex measure is a diagnostic since 2026-09-25.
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
    /// Log-only: per pass, the front vertices whose ring measure crosses the bar (see the spec).
    bool debug_crossings = false;
    /// Log-only: after every operation pass, the held objects' contact topology against the pass
    /// before (TopoOffsetTetMesh / TopoOffsetTriMesh::held_topology_check(); see the spec).
    bool debug_held_topology = false;
    /// EXPERIMENTAL_front_pocket_split (see the spec): before every smoothing pass of the loop,
    /// split every pinned cell until none is left (TopoOffsetTetMesh /
    /// TopoOffsetTriMesh::front_pocket_split()).
    bool front_pocket_split = true;
    /// EXPERIMENTAL_front_spanned_split (see the spec): front_pocket_split() splits spanned edges
    /// and faces (2D: edges) too, not only pinned cells.
    bool front_spanned_split = true;
    /// EXPERIMENTAL_exit_no_folds (see the spec): the loop does not exit while a fold
    /// (TopoOffsetTetMesh::fold_test()) remains.
    bool exit_no_folds = true;
    /// EXPERIMENTAL_coarsen_guard (see the spec), 3D, read only with coarsen_pass: what judges a
    /// coarsening collapse. "bar" (the default): the survivor's offset faces must stay within the
    /// bar, face_criterion_rel() <= 1, and the front is collapsed only by length-limited passes.
    /// "no_rise" (2026-10-28): the max AMIPS of the cells a collapse changes may not rise, nor the
    /// offset error of the faces it changes (collapse_after_connectivity()); front vertices are
    /// collapsed too, only the final pass coarsens, and the coarsening runs after a loop that
    /// converges without a final pass.
    std::string coarsen_guard = "bar";
    /// EXPERIMENTAL_label_cleanup (see the spec), 3D: after each operation group's operation
    /// passes, cells on the wrong side of the level set flip between band and non-band where the
    /// flip keeps both labels' topology (TopoOffsetTetMesh::label_cleanup()). "off", "one_sided",
    /// "one_sided_tips", "one_sided_at_target" (the default) or "energy_decrease" (it needs
    /// band_volume_rule "surface"). 2D (TopoOffsetTriMesh::label_cleanup()): every mode but
    /// "energy_decrease", whose "surface" face term 2D has not.
    std::string label_cleanup = "one_sided_at_target";
    /// What a collapse's surviving vertex keeps as its sizing scalar. true (the default): the
    /// smaller of the two, written by the offset -- refinement then never relaxes behind a
    /// travelling front. false: the survivor's own, which is the shared engine's rule.
    bool sizing_collapse_min = true;
    /// 3D: the medium outside the band and the input complex is plastic during the loop -- its
    /// AMIPS term against a rest shape stamped before every operation group and smoothing block.
    /// false: equilateral AMIPS for every cell. See the spec doc.
    bool use_rest_pose = false;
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
    /// Which measure the loop exits on and refines by, in 3D and in 2D; see the
    /// spec. "vertex_ring" (the default): at each front vertex the RING MEASURE, the root mean
    /// square of the face measures (face_offset_term()) of its incident offset faces -- in 2D
    /// of the chord measures (edge_offset_term()) of its front chords -- every simplex weighted
    /// equally. The loop exits when every ring measure is within the
    /// bar and nothing is unmeasurable, and the halving takes each vertex over the bar alone.
    /// "face": every offset face (2D: chord) within the bar and the halving at the corners of
    /// every face over it -- the rule of 2026-09-25, kept for comparison.
    std::string front_measure;
    bool sorted_marching;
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
    /// Default false. Only when the target is not below the maximum marchable distance (marched
    /// as construction_mode says): the loop first converges under stencil_order without
    /// refinement, then under stencil_order with refinement. See the spec doc.
    bool init_optimize = false;
    // 2D only: read by the 2D pipeline. No JSON key; the default its key had. The stencil_order
    // of the 2D init_optimize loop alone; -1 uses stencil_order there too.
    int init_optimize_stencil_order = -1;
    /// Smoothing passes before the march that push the outer ends of the marched edges out to
    /// 2 x target_distance; they stop early once every outer end is beyond target_distance +
    /// front_conv. 0 (the default) = off. See the spec doc and
    /// TopoOffsetTetMesh::repulsion_smoothing() / TopoOffsetTriMesh::repulsion_smoothing().
    int repulsion_smoothing_passes = 0;
    /// 2D and 3D. After those passes, at most this many rounds of the loop's operations (split,
    /// collapse, swap, each with its smoothing) before the march, with no refinement and no split
    /// of a marched edge; same stop test. 0 (the default) = off. See the spec doc.
    int repulsion_rounds = 0;
    /// EXPERIMENTAL (2026-10-09). Every loop split is committed only if E, summed over the cells
    /// it changes, strictly falls -- judged right after the split, before any smoothing.
    bool split_energy_gate = false;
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
    /// "surface" (2026-10-27): no band term; the offset term is a surface integral over the
    /// front, L / front_conv^2 (L the bounding box diagonal) sum over the offset faces of
    /// (A_f / |S|) sum over the stencil of (d - target_distance)^2
    /// (TopoOffsetTetMesh::surface_face_term()). See the spec doc.
    std::string band_volume_rule = "exact_swept";
    /// EXPERIMENTAL_band_volume_rule "surface" only: the settle test's stall threshold. O* = the
    /// max over the front's stencil points of (d - target_distance)^2; a turn is settled when O*
    /// < front_conv^2 or O*_prev - O* <= settle_stall_eps (O* - front_conv^2) -- TetWild's stall
    /// test on the max offset error. See the spec doc.
    double settle_stall_eps = 0.1;
    /// EXPERIMENTAL_band_volume_rule "surface" only: which settle test. "stall" (the default):
    /// O* stall test above (settle_stall_eps). "bar": the volume rules' bar test on the surface
    /// integral -- settled when O_g = int over the front of (d - target_distance)^2 fell by less
    /// than front_conv^2 times the front's area, O_g of a front one front_conv off everywhere.
    std::string settle_test = "stall";
    /// EXPERIMENTAL (2026-10-09), 3D. Refinement and exit wait for the front to settle: a
    /// turn is settled when the offset energy (E without its AMIPS term) fell by less than the bar
    /// energy
    /// b = front_conv^2 A / (2 target_distance), A the front's area -- the
    /// offset term's excess for a front lying front_conv off the level set. On a settled turn
    /// every front face whose distance from the level set (the face's min of d, and its max of d,
    /// ExactBandIntegral::max_distance()) exceeds front_conv has its corners halved;
    /// exit = settled and no face over. The energy criterion's own refinement and exit are off.
    /// See the spec doc.
    bool settle_refinement = true;
    /// EXPERIMENTAL (2026-10-10), with EXPERIMENTAL_settle_refinement: on a settled turn a band
    /// cell with a front corner is also refined (its corners halved) when md - d(centroid) >
    /// front_conv, md the corner mean of the bounding triangle's distance (the corner bound's own
    /// min). Where d is convex on the cell, Vol (md - d(c)) / delta bounds the corner bound's gap
    /// (bound - true integral) from above (Jensen). Exit also needs no such cell. See the spec doc.
    bool gap_refinement = false;
    /// EXPERIMENTAL (2026-10-15), 3D: every smoothing solve of the loop may move its vertex at
    /// most damping_factor times the shortest edge at the vertex (to any vertex of its one-ring),
    /// measured from where the solve started (TopoOffsetTetMesh::damping_step(),
    /// SmoothVertexOptions::max_step). Never in a TetWild pass or the repulsion passes
    /// (TopoOffsetTetMesh::damping_active()). See the spec doc.
    bool damping = false;
    /// EXPERIMENTAL (2026-10-15), 3D, with damping: the bound as a factor of the shortest edge at
    /// the vertex. 0.5 (the default) = half, the bound damping had before the key existed.
    double damping_factor = 0.5;
    /// 3D, with optimize_offset (2026-10-21): before the loop, TetWild's own pass on the mesh as
    /// constructed, from the sizing field at 1 everywhere, the offset surface held in an envelope
    /// of half the distance the march traced it to (TopoOffsetTetMesh::optimize_construction_pass()).
    /// Ignored when optimize_offset is false. See the spec doc.
    bool optimize_construction = true;
    /// EXPERIMENTAL_post_growth_front_envelope (see the spec), 3D, read with label_growth: what
    /// optimize_construction's pass after label growth holds the offset surface to. "front_conv"
    /// (the default) or "envelope_size": that envelope, and the pass runs only when the max AMIPS
    /// is at or over stop_energy, as the final pass; "half_traced_distance": half the distance the
    /// march traced it to. Without label growth the pass after the march holds it to half the
    /// traced distance.
    std::string post_growth_front_envelope = "front_conv";
    /// EXPERIMENTAL_construction_pass_before_growth (see the spec), 3D: optimize_construction's
    /// pass also runs on the march's front, before label_growth, the front held to half the
    /// distance the march traced it to.
    bool construction_pass_before_growth = false;
    /// EXPERIMENTAL_resolve_crossing (see the spec), 3D, under label_growth: before growth, held
    /// surfaces resolve the level set to front_conv near it (vanilla midpoint splits).
    bool resolve_crossing = false;
    /// EXPERIMENTAL_star_retreat (see the spec). 2D and 3D, whatever label_growth says: the
    /// region sides (region_excess()) and with them the crossing step's chart. 3D only, under
    /// label_growth: after the loop's label clean-up, the march's retreat splits at held front
    /// vertices beyond the level set and the whole-star retreat; where the non-band across a star
    /// carries two tag sets, the surface cut. On by default since 2026-11-25 (Uday).
    bool star_retreat = true;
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
    /// 3D (2026-10-21; "linear" was EXPERIMENTAL_incremental_growth): how the loop grows the
    /// offset when the march traces the front below target_distance (construction_mode
    /// "max_marchable_fallback", the target not below the maximum marchable distance), from the
    /// traced distance d_0. "none": the ordinary loop at target_distance. "linear": loops at d_0
    /// and at d_0 + k (target_distance - d_0) / linear_growth_steps, each to convergence, the last
    /// the ordinary loop (TopoOffsetTetMesh::linear_growth()). "smart": a loop at d_0, then
    /// attempts toward target_distance, reverted and halved when they fail
    /// (TopoOffsetTetMesh::smart_growth()). "individual_op_reject": loops at d_0 and at
    /// target_distance (linear with one step), every collapse, offset-surface flip and smoothing
    /// move that raises the offset faces turned from the field refused
    /// (TopoOffsetTetMesh::turned_reject_active()).
    /// See the spec doc.
    std::string growth_mode = "none";
    /// growth_mode "linear": N, the steps from d_0 to target_distance, so N + 1 loops. At least 1
    /// (the spec's min).
    int linear_growth_steps = 4;
    /// growth_mode "smart": the turns an attempt gets to converge. At least 1 (the spec's min).
    int smart_growth_attempts = 2;
    /// growth_mode "smart": the failed attempts allowed from one converged distance before the run
    /// gives up (throws). At least 1 (the spec's min).
    int smart_growth_max_fails = 10;
    /// 3D: the fold predicate's angle (TopoOffsetTetMesh::fold_test()). A fold is an edge with
    /// two offset faces whose normals out of the band are within this many degrees of opposite,
    /// one of them turned from the field: the angle between its normal and the field's normal
    /// (grad d at its centroid, TopoOffsetTetMesh::front_face_field_angle()) over this. The same
    /// face test alone gives the debug frames' per-face field_angle_turned and the end-of-run
    /// [turned faces] count. See the spec doc.
    double foldover_angle = 30.;
    /// DEBUG (2026-10-20), 3D: debug frames for a remote machine short on space -- overrides
    /// DEBUG_output (sets it, so every debug computation runs) and writes only the constructed
    /// mesh, each TetWild pass's start and every iteration of it, the end of the construction
    /// TetWild pass, the end of every turn of the loop, and the final mesh. See the spec doc.
    bool debug_remote_output = false;
    /// DEBUG (2026-10-29), 3D, with DEBUG_output: every debug frame also writes <frame>_stencil.vtu,
    /// one point per stencil point of every offset face with its offset error. See the spec doc.
    bool debug_stencil = false;
    /// EXPERIMENTAL (2026-10-09), read only under settle_refinement: the test that marks the front
    /// on a settled turn. "vertex": a front vertex's own |d - target_distance| exceeds
    /// front_conv; its sizing is halved. "vertex_edge" (the default): "vertex", and also both ends
    /// of a front edge whose ends are within front_conv and whose midpoint is not have their sizing
    /// halved (they do not hold the exit). "vertex_split": "vertex", and also a front face whose
    /// corners are within front_conv but an edge midpoint or its centroid is not has its worst edge
    /// split before the next turn's first smoothing pass (needs EXPERIMENTAL_front_pocket_split).
    /// "max": a face's max of
    /// |d - target_distance| exceeds front_conv (exact up to rounding; an upper bound on rule-(a)
    /// pieces, see ExactBandIntegral::max_distance()). "rms": a face's share of the offset excess
    /// exceeds its bar energy, X_f = (1/2 delta) int_f (d - delta)^2 cos(theta) dA >
    /// front_conv^2 area(f) / (2 delta), i.e. the mean over f of (d - delta)^2 cos(theta) exceeds
    /// front_conv^2 (theta between the face's normal, out of the band, and grad d; signed), by the
    /// 3-edge-midpoint rule. "stencil" (2026-10-28): a face with a point of its offset stencil
    /// (stencil_order, EXPERIMENTAL_stencil_type) at or beyond front_conv, (d - target_distance)^2
    /// >= front_conv^2, or unmeasurable, has its corners' sizing halved; the exit needs none, i.e.
    /// every stencil point within front_conv. See the spec doc.
    std::string settle_mark = "vertex_edge";
    std::string output_path; // no extension
    bool save_vtu;

    // Samples per side of the grid the smooth offset potential is written on, beside the result,
    // for the viewer. 0 disables it. The whole domain in 2D, one plane through the box in 3D.
    int phi_grid_resolution;

    int num_threads; // number of threads for parallel execution (smoothing, collapse). 0 = serial
    /// Cap of the shared TriWild/TetWild loop, which runs only in the TetWild passes: the final
    /// pass, and in 3D the construction pass (optimize_construction).
    int max_iterations;
    // NO KEY since 2026-10-20 (offset_envelope / offset_envelope_rel removed): the offset
    // surface's envelope in a TetWild pass has envelope_size's eps, like every other held surface
    // (optimize_construction's pass alone widens it). init() sets these two to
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
    // neighbor's scalar). <= 1 disables gradation entirely. Only used by "ring" mode.
    double sizing_gradation;
    /// See the spec: how a lowered sizing scalar spreads to the vertices around it. "ring" =
    /// the base gradation_smooth_sizing, ring by ring at sizing_gradation x per ring;
    /// "distance" = TetWild's adjust_sizing_field ramp, a factor 0.5 at a seed rising linearly
    /// to 1 at distance 1.8 l, applied within that ball only.
    std::string sizing_gradation_mode;
    /// See the spec: true runs one smoothing block (the fixed interleaved count) before the first
    /// turn of the loop.
    bool pre_smooth;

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
        envelope_size = json_params["envelope_size"];
        envelope_size_rel = json_params["envelope_size_rel"];
        per_input_envelopes = json_params["per_input_envelopes"];
        order2_envelope_ratio = json_params["order2_envelope_ratio"];
        feature_envelope_ratio = json_params["feature_envelope_ratio"];
        offset_dhat_factor = json_params["offset_dhat_factor"];
        offset_field = json_params["offset_field"];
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
        front_measure = json_params["front_measure"];

        sorted_marching = json_params["sorted_marching"];
        save_offset_correspondence = json_params["save_offset_correspondence"];
        construction_mode = json_params["construction_mode"];
        construction_curve_target_distance = json_params["construction_curve_target_distance"];
        sphere_trace_target_rel_tol = json_params["sphere_trace_target_rel_tol"];
        init_optimize = json_params["init_optimize"];
        repulsion_smoothing_passes = json_params["repulsion_smoothing_passes"];
        repulsion_rounds = json_params["repulsion_rounds"];
        split_energy_gate = json_params["EXPERIMENTAL_split_energy_gate"];
        band_volume_rule = json_params["EXPERIMENTAL_band_volume_rule"];
        if (band_volume_rule != "corner_bound" && band_volume_rule != "exact" &&
            band_volume_rule != "front_flux" && band_volume_rule != "exact_swept" &&
            band_volume_rule != "surface") {
            log_and_throw_error(
                "EXPERIMENTAL_band_volume_rule is \"corner_bound\", \"exact\", \"front_flux\", "
                "\"exact_swept\" or \"surface\", not \"{}\"",
                band_volume_rule);
        }
        // The gate sums the cells' tet_energy(); under "surface" the offset term lives on the
        // front's faces, which it would not see.
        if (split_energy_gate && band_volume_rule == "surface") {
            log_and_throw_error(
                "EXPERIMENTAL_split_energy_gate compares the cells' energy, which under "
                "EXPERIMENTAL_band_volume_rule \"surface\" has no offset term: leave it out");
        }
        settle_stall_eps = json_params["settle_stall_eps"];
        settle_test = json_params["EXPERIMENTAL_settle_test"];
        if (settle_test != "stall" && settle_test != "bar") {
            log_and_throw_error(
                "EXPERIMENTAL_settle_test is \"stall\" or \"bar\", not \"{}\"",
                settle_test);
        }
        if (band_volume_rule != "surface" && settle_test != "stall") {
            log_and_throw_error(
                "EXPERIMENTAL_settle_test \"{}\" is read only under "
                "EXPERIMENTAL_band_volume_rule \"surface\" (this config has \"{}\"): leave it "
                "out",
                settle_test,
                band_volume_rule);
        }
        if (settle_test == "bar" && settle_stall_eps != 0.1) {
            log_and_throw_error(
                "settle_stall_eps ({}) is read only by EXPERIMENTAL_settle_test \"stall\": leave "
                "it out under \"bar\"",
                settle_stall_eps);
        }
        if (band_volume_rule != "surface" && settle_stall_eps != 0.1) {
            log_and_throw_error(
                "settle_stall_eps ({}) is read only under EXPERIMENTAL_band_volume_rule "
                "\"surface\" (this config has \"{}\"): leave it out",
                settle_stall_eps,
                band_volume_rule);
        }
        settle_refinement = json_params["EXPERIMENTAL_settle_refinement"];
        gap_refinement = json_params["EXPERIMENTAL_gap_refinement"];
        if (gap_refinement && !settle_refinement) {
            log_and_throw_error("EXPERIMENTAL_gap_refinement needs EXPERIMENTAL_settle_refinement");
        }
        damping = json_params["EXPERIMENTAL_damping"];
        damping_factor = json_params["EXPERIMENTAL_damping_factor"];
        if (!(damping_factor > 0.)) {
            log_and_throw_error("EXPERIMENTAL_damping_factor must be > 0, not {}", damping_factor);
        }
        // 0.5 is the spec's default: a factor set to anything else means damping was intended.
        if (!damping && damping_factor != 0.5) {
            log_and_throw_error(
                "EXPERIMENTAL_damping_factor {} needs EXPERIMENTAL_damping true",
                damping_factor);
        }
        optimize_construction = json_params["optimize_construction"];
        growth_mode = json_params["growth_mode"];
        linear_growth_steps = json_params["linear_growth_steps"];
        smart_growth_attempts = json_params["smart_growth_attempts"];
        smart_growth_max_fails = json_params["smart_growth_max_fails"];
        if (growth_mode != "none" && growth_mode != "linear" && growth_mode != "smart" &&
            growth_mode != "individual_op_reject") {
            log_and_throw_error(
                "growth_mode is \"none\", \"linear\", \"smart\" or \"individual_op_reject\", "
                "not \"{}\"",
                growth_mode);
        }
        // The spec's defaults: a value set to anything else means that mode was intended.
        if (growth_mode != "linear" && linear_growth_steps != 4) {
            log_and_throw_error(
                "linear_growth_steps {} needs growth_mode \"linear\", not \"{}\"",
                linear_growth_steps,
                growth_mode);
        }
        if (growth_mode != "smart" &&
            (smart_growth_attempts != 2 || smart_growth_max_fails != 10)) {
            log_and_throw_error(
                "smart_growth_attempts {} / smart_growth_max_fails {} need growth_mode \"smart\", "
                "not \"{}\"",
                smart_growth_attempts,
                smart_growth_max_fails,
                growth_mode);
        }
        // Only max_marchable_fallback traces the front below the target, where growth starts;
        // midpoint_fallback never does.
        if (growth_mode != "none" && construction_mode != "max_marchable_fallback") {
            log_and_throw_error(
                "growth_mode \"{}\" needs construction_mode \"max_marchable_fallback\", not "
                "\"{}\": growth starts at the distance the march traced the front to, and only "
                "that mode traces below target_distance",
                growth_mode,
                construction_mode);
        }
        if (growth_mode != "none" && init_optimize) {
            log_and_throw_error(
                "growth_mode \"{}\" and init_optimize both decide the loops that follow a march "
                "below target_distance: set only one of them",
                growth_mode);
        }
        foldover_angle = json_params["foldover_angle"];
        settle_mark = json_params["EXPERIMENTAL_settle_mark"];
        if (settle_mark != "max" && settle_mark != "rms" && settle_mark != "vertex" &&
            settle_mark != "vertex_edge" && settle_mark != "vertex_split" &&
            settle_mark != "stencil") {
            log_and_throw_error(
                "EXPERIMENTAL_settle_mark is \"max\", \"rms\", \"vertex\", \"vertex_edge\", "
                "\"vertex_split\" or \"stencil\", not \"{}\"",
                settle_mark);
        }
        output_path = json_params["output"];
        save_vtu = json_params["save_vtu"];
        phi_grid_resolution = json_params["phi_grid_resolution"];

        num_threads = json_params["num_threads"];
        max_iterations = json_params["max_iterations"];

        min_edge_length = json_params["min_edge_length"];
        min_edge_length_rel = json_params["min_edge_length_rel"];

        min_sizing_scalar = json_params["min_sizing_scalar"];
        max_sizing_scalar = json_params["max_sizing_scalar"];
        sizing_gradation = json_params["sizing_gradation"];
        sizing_gradation_mode = json_params["sizing_gradation_mode"];
        pre_smooth = json_params["pre_smooth"];

        // ---- inherited from wmtk::OptimizerParameters ----
        debug_output = json_params["DEBUG_output"];
        debug_remote_output = json_params["DEBUG_remote_output"];
        // DEBUG_remote_output overrides DEBUG_output: everything debug output computes is on, and
        // the frames follow the remote schedule (TopoOffsetTetMesh::remote_frames()).
        if (debug_remote_output) debug_output = true;
        debug_stencil = json_params["DEBUG_stencil"];
        if (debug_stencil && !debug_output) {
            log_and_throw_error(
                "DEBUG_stencil writes a file beside every debug frame: it needs DEBUG_output (or "
                "DEBUG_remote_output)");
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
        // Every key of the coarsening group is copied here, not just the on/off switch: declaring
        // a key in the spec only makes jse inject its default into the json, so a key nothing
        // copies into this struct silently keeps whatever OptimizerParameters holds.
        coarsen_pass = json_params["coarsen_pass"];
        coarsen_unbounded = json_params["coarsen_unbounded"];
        coarsen_local_smoothing_passes = json_params["coarsen_local_smoothing_passes"];
        coarsen_smooth_ring = json_params["coarsen_smooth_ring"];
        coarsen_global_smoothing_passes = json_params["coarsen_global_smoothing_passes"];
        coarsen_max_rounds = json_params["coarsen_max_rounds"];
        coarsen_guard = json_params["EXPERIMENTAL_coarsen_guard"];
        if (coarsen_guard != "bar" && coarsen_guard != "no_rise") {
            log_and_throw_error(
                "EXPERIMENTAL_coarsen_guard is \"bar\" or \"no_rise\", not \"{}\"",
                coarsen_guard);
        }
        if (coarsen_guard != "bar" && !coarsen_pass) {
            log_and_throw_error(
                "EXPERIMENTAL_coarsen_guard \"{}\" is read only with coarsen_pass true: set it, or "
                "leave the guard out",
                coarsen_guard);
        }
        stuck_refine_stall_eps = json_params["stuck_refine_stall_eps"];
        stuck_refine_cooldown = json_params["stuck_refine_cooldown"];
        stuck_refine_num_worst = json_params["stuck_refine_num_worst"];
        stuck_refine_rings = json_params["stuck_refine_rings"];
        stuck_refine_factor = json_params["stuck_refine_factor"];
        stuck_refine_min_scalar = json_params["stuck_refine_min_scalar"];
        stuck_refine_gradation = json_params["stuck_refine_gradation"];
        stuck_refine_force_split = json_params["stuck_refine_force_split"];
        offset_amips_weight = json_params["offset_amips_weight"];
        debug_crossings = json_params["DEBUG_crossings"];
        debug_held_topology = json_params["DEBUG_held_topology"];
        front_pocket_split = json_params["EXPERIMENTAL_front_pocket_split"];
        front_spanned_split = json_params["EXPERIMENTAL_front_spanned_split"];
        exit_no_folds = json_params["EXPERIMENTAL_exit_no_folds"];
        post_growth_front_envelope = json_params["EXPERIMENTAL_post_growth_front_envelope"];
        if (post_growth_front_envelope != "front_conv" &&
            post_growth_front_envelope != "envelope_size" &&
            post_growth_front_envelope != "half_traced_distance") {
            log_and_throw_error(
                "EXPERIMENTAL_post_growth_front_envelope is \"front_conv\", \"envelope_size\" or "
                "\"half_traced_distance\", not \"{}\"",
                post_growth_front_envelope);
        }
        construction_pass_before_growth =
            json_params["EXPERIMENTAL_construction_pass_before_growth"];
        resolve_crossing = json_params["EXPERIMENTAL_resolve_crossing"];
        star_retreat = json_params["EXPERIMENTAL_star_retreat"];
        keep_protected_crossings = json_params["keep_protected_crossings"];
        label_cleanup = json_params["EXPERIMENTAL_label_cleanup"];
        if (label_cleanup != "off" && label_cleanup != "one_sided" &&
            label_cleanup != "one_sided_tips" && label_cleanup != "one_sided_at_target" &&
            label_cleanup != "energy_decrease") {
            log_and_throw_error(
                "EXPERIMENTAL_label_cleanup is \"off\", \"one_sided\", \"one_sided_tips\", "
                "\"one_sided_at_target\" or \"energy_decrease\", not \"{}\"",
                label_cleanup);
        }
        // "energy_decrease" reads the face term of EXPERIMENTAL_band_volume_rule "surface".
        if (label_cleanup == "energy_decrease" && band_volume_rule != "surface") {
            log_and_throw_error(
                "EXPERIMENTAL_label_cleanup \"energy_decrease\" needs "
                "EXPERIMENTAL_band_volume_rule \"surface\" (this config has \"{}\")",
                band_volume_rule);
        }
        // The "one_sided" modes read d through the exact band integral, which
        // init_offset_potential() builds under the "exact", "front_flux" and "surface" rules,
        // EXPERIMENTAL_settle_mark "max" or DEBUG_output: refused here rather than at the first
        // clean-up.
        if (label_cleanup != "off" && label_cleanup != "energy_decrease" &&
            band_volume_rule == "corner_bound" && !(settle_refinement && settle_mark == "max") &&
            !debug_output) {
            log_and_throw_error(
                "EXPERIMENTAL_label_cleanup \"{}\" reads the distance through the exact band "
                "integral, which EXPERIMENTAL_band_volume_rule \"corner_bound\" does not build: "
                "set "
                "the clean-up \"off\", or another rule",
                label_cleanup);
        }
        // The clean-up runs in loop_group()'s EXPERIMENTAL_front_pocket_split path, between the
        // operation passes and the condition-1 splits before the first smoothing pass; the other
        // path has no such point.
        if (label_cleanup != "off" && !front_pocket_split) {
            log_and_throw_error(
                "EXPERIMENTAL_label_cleanup \"{}\" needs EXPERIMENTAL_front_pocket_split true: it "
                "runs right before the condition-1 splits that precede the first smoothing pass "
                "of each operation group",
                label_cleanup);
        }
        // "vertex_split" splits its edges in loop_group()'s EXPERIMENTAL_front_pocket_split path,
        // before the first smoothing pass of the next turn; the other path has no such point.
        if (settle_mark == "vertex_split" && !front_pocket_split) {
            log_and_throw_error(
                "EXPERIMENTAL_settle_mark \"vertex_split\" needs EXPERIMENTAL_front_pocket_split "
                "true: its splits are made right before the first smoothing pass of the next turn");
        }
        sizing_collapse_min = json_params["sizing_collapse_min"];
        use_rest_pose = json_params["use_rest_pose"];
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

        // The convergence epsilon, absolute or relative; relative to target_distance (resolved
        // above), the offset it measures. A growth stage changes target_distance later, never
        // this.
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
