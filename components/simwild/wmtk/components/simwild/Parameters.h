#pragma once

#include <wmtk/OptimizerParameters.h>
#include <nlohmann/json.hpp>
#include <wmtk/Types.hpp>

namespace wmtk::components::simwild {
/// The fields shared with tetwild and triwild live in wmtk::OptimizerParameters.
struct Parameters : public wmtk::OptimizerParameters
{
    /**
     * The four shared fields where simwild deliberately differs from tetwild/triwild. Set here
     * rather than in the base so the divergence is visible in one place; each matches the
     * default in simwild_spec.json.
     */
    Parameters()
    {
        epsr = 2e-3; // tetwild/triwild: 1e-3
        stop_energy = 10; // tetwild/triwild: 100
        preserve_topology = true; // tetwild/triwild: false
        w_envelope = 0; // derived as 1 - w_amips in the mesh constructor
    }

    std::string output_path;

    // Allow the 3->2 edge swap to operate on surface edges (a surface diagonal
    // flip) instead of forbidding them outright. Enabled by default; can be
    // turned off to reproduce the old surface-frozen behavior for A/B testing.
    bool allow_surface_swap = true;
    // Expensive debug check: verify the global surface topology signature
    // (connected components, Euler characteristic, boundary loops) is unchanged
    // across each swap pass. Off by default (used by tests / debugging).
    bool check_surface_topology = false;


    double epsr_simplify = 2e-4; // relative error bound (wrt diagonal) for simplification
    /// Order-2 (open boundary / non-manifold edge) tube thickness, as a fraction of the surface
    /// envelope's eps. 1: the tube's half-width is eps, as the surface envelope's; it is built
    /// around the simplified boundary, whose own share adds on top. See /order2_envelope_ratio in
    /// the spec for that bound and the sweep behind the default.
    double order2_envelope_ratio = 1.0;
    /// Feature-curve tube thickness, and the radius of the input points' anchors, as a fraction
    /// of eps. 1, as order2_envelope_ratio; tetwild's parameter of the same name.
    double feature_envelope_ratio = 1.0;
    double eps_simplify = -1.; // absolute error bound for simplification
    VectorXd box_min;
    VectorXd box_max;
    bool stop_at_float = false;

    std::string operation = "remeshing";

    /**
     * Log the per-tag quality breakdown after every optimization iteration, on top of the
     * mesh-wide max/avg. One extra line per quality-field entry per iteration; the figures
     * themselves are gathered in the sweep that computes the mesh-wide numbers anyway, so the
     * flag governs the logging rather than the work.
     */
    bool verbose_quality_stats = true;

    bool simplify = true;
    bool use_sample_envelope = false;
    /// Opt-in: the sampled envelope for the input simplification alone; see the spec.
    bool simplify_use_sample_envelope = false;
    int NUM_THREADS = 0;
    bool write_vtu = false;


    Parameters(const nlohmann::json& json_params)
    {
        output_path = json_params["output"];
        simplify = json_params["simplify"];
        use_sample_envelope = json_params["use_sample_envelope"];
        simplify_use_sample_envelope = json_params["simplify_use_sample_envelope"];
        NUM_THREADS = json_params["num_threads"];
        write_vtu = json_params["write_vtu"];

        epsr = json_params["eps_rel"];
        eps = json_params["eps"];
        lr = json_params["length_rel"];
        l = json_params["length"];
        // Set by the component (spec default "skip": on with a sizing mesh); off when absent.
        limit_collapse_length = json_params.value("limit_collapse_length", false);
        stop_energy = json_params["stop_energy"];
        stop_at_float = json_params["stop_at_float"];
        preserve_topology = json_params["preserve_topology"];
        envelope_around_simplified = json_params["envelope_reference"] == "simplified";
        per_input_envelopes = json_params["per_input_envelopes"];
        two_sided_envelope = json_params["two_sided_envelope"];

        epsr_simplify = json_params["eps_simplify_rel"];
        order2_envelope_ratio = json_params["order2_envelope_ratio"];
        feature_envelope_ratio = json_params["feature_envelope_ratio"];
        eps_simplify = json_params["eps_simplify"];

        w_amips = json_params["w_amips"];
        smoothing_mode = json_params["smoothing_mode"];
        project_line_search_steps = json_params["project_line_search_steps"];
        project_line_search_nested_steps = json_params["project_line_search_nested_steps"];
        num_smoothing_passes = json_params["num_smoothing_passes"];
        interleaved_smoothing = json_params["interleaved_smoothing"];
        interleaved_smoothing_passes = json_params["interleaved_smoothing_passes"];
        colored_smoothing = json_params["colored_smoothing"];
        check_surface_folds = json_params["check_surface_folds"];

        // Coarsening pass, on the shared optimizers: simwild's 2D and 3D meshes.
        coarsen_pass = json_params["coarsen_pass"];
        coarsen_unbounded = json_params["coarsen_unbounded"];
        coarsen_local_smoothing_passes = json_params["coarsen_local_smoothing_passes"];
        coarsen_smooth_ring = json_params["coarsen_smooth_ring"];
        coarsen_global_smoothing_passes = json_params["coarsen_global_smoothing_passes"];
        coarsen_max_rounds = json_params["coarsen_max_rounds"];
        coarsen_max_inner_passes = json_params["coarsen_max_inner_passes"];

        debug_output = json_params["DEBUG_output"];
        perform_sanity_checks = json_params["DEBUG_sanity_checks"];

        verbose_quality_stats = json_params["verbose_quality_stats"];

        allow_surface_swap = json_params["allow_surface_swap"];
        check_surface_topology = json_params["check_surface_topology"];

        // Stuck-element sizing refinement.
        stuck_refine_stall_eps = json_params["stuck_refine_stall_eps"];
        stuck_refine_cooldown = json_params["stuck_refine_cooldown"];
        stuck_refine_num_worst = json_params["stuck_refine_num_worst"];
        stuck_refine_rings = json_params["stuck_refine_rings"];
        stuck_refine_factor = json_params["stuck_refine_factor"];
        stuck_refine_force_split = json_params["stuck_refine_force_split"];
        stuck_refine_min_scalar = json_params["stuck_refine_min_scalar"];
        stuck_refine_gradation = json_params["stuck_refine_gradation"];

        // Skip good regions.
        skip_good_regions = json_params["skip_good_regions"];
        skip_good_regions_margin = json_params["skip_good_regions_margin"];

        operation = json_params["operation"];
    }

    /// `min_`, `max_`: the domain, the embedding's box with its padding. `diag`: the diagonal
    /// eps_rel, eps_simplify_rel and length_rel are relative to, the inputs' own
    /// (InputData::diag); -1, the domain's.
    void init(const VectorXd& min_, const VectorXd& max_, const double diag = -1)
    {
        box_min = min_;
        box_max = max_;
        init_lengths_from_diagonal(diag > 0 ? diag : (box_max - box_min).norm());

        if (eps_simplify > 0) {
            epsr_simplify = eps_simplify / diag_l;
        } else {
            eps_simplify = epsr_simplify * diag_l;
        }

        l_min = 0.5 * eps;
    }
    void init(
        const std::vector<Vector3d>& vertices,
        const std::vector<std::array<size_t, 3>>& faces)
    {
        Vector3d min_, max_;
        for (size_t i = 0; i < vertices.size(); i++) {
            if (i == 0) {
                min_ = vertices[i];
                max_ = vertices[i];
                continue;
            }
            for (int j = 0; j < 3; j++) {
                if (vertices[i][j] < min_[j]) min_[j] = vertices[i][j];
                if (vertices[i][j] > max_[j]) max_[j] = vertices[i][j];
            }
        }

        init(min_, max_);
    }
};
} // namespace wmtk::components::simwild
