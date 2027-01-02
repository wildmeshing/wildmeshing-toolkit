#pragma once

#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <vector>

#include <wmtk/components/simwild/Parameters.h>
#include <nlohmann/json.hpp>
#include <wmtk/components/simwild/expression_parser/Expression.hpp>
#include <wmtk/utils/Rational.hpp>

namespace wmtk::components::topological_growth {

/// The parameters of Growth on top of simwild's, whose mesh it grows on; 2D and 3D read the same
/// keys. The engine's `l_min` is l.
struct Parameters : public simwild::Parameters
{
    /// One entry of `offsets`: an input and the tags of its offset.
    struct Offset
    {
        /// A tag expression, or tracked feature names ("region ...", "curve ...") joined by " ; ".
        std::string selection;
        /// `selection` parsed against the mesh's tags once read; null for a feature selection.
        simwild::expression_parser::ExpressionPtr expression;
        bool feature_selection = false;
        /// The tags the cells of its offset take, "ambient" for the background.
        std::set<std::string> output_tags;
        /// Absolute; where it is not positive, init() takes target_distance_rel of the diagonal.
        double target_distance = -1.;
        double target_distance_rel = 0.01;
    };
    std::vector<Offset> offsets;
    /// The distance of every entry (init() refuses entries with different ones).
    double target_distance = -1.;

    /// The tracked features that no offset may take or touch.
    std::set<std::string> forbidden;
    /// Whether two parts of the offsets, of one entry or of two, may meet.
    bool self_contact = false;

    // Absolute lengths; where one is not positive, init() takes its fraction of target_distance.
    /// tau, the tolerance at the vertices of the front, 0 < front_conv < target_distance.
    double front_conv = -1.;
    double front_conv_rel = 0.01;
    /// Whether the front is held to max_tol between its vertices too.
    bool use_max_tol = false;
    /// The tolerance on the front between its vertices, > front_conv.
    double max_tol = -1.;
    double max_tol_rel = 0.1;
    /// l, the shortest target length, > 0: no edge below it is cut.
    double min_edge_length = -1.;
    double min_edge_length_rel = 0.02;

    int max_rounds = 30;
    /// Whether each round remeshes after its growth.
    bool remeshing_during_optim = true;
    /// The sizings of the two ends of an edge differ by at most this factor; <= 1: no bound.
    double sizing_gradation = 2.0;
    /// A fold: a front edge whose faces' normals are within this many degrees of opposite.
    double foldover_angle = 30.;
    bool throw_on_nonconvergence = false;

    Parameters() = default;

    Parameters(const nlohmann::json& json_params)
    {
        for (const nlohmann::json& o : json_params["offsets"]) {
            const size_t k = offsets.size();
            Offset& entry = offsets.emplace_back();
            entry.selection = o["selection"];
            if (o["output_tags"].empty())
                log_and_throw_error(
                    "offsets[{}]: output_tags is empty; name the offset's tags, [\"ambient\"] for "
                    "the background",
                    k);
            entry.output_tags = o["output_tags"].get<std::set<std::string>>();
            entry.target_distance = o["target_distance"];
            entry.target_distance_rel = o["target_distance_rel"];
        }
        if (offsets.empty()) log_and_throw_error("offsets: at least one offset is needed");
        forbidden = json_params["forbidden"].get<std::set<std::string>>();
        self_contact = json_params["self_contact"];
        front_conv = json_params["front_conv"];
        front_conv_rel = json_params["front_conv_rel"];
        use_max_tol = json_params["use_max_tol"];
        max_tol = json_params["max_tol"];
        max_tol_rel = json_params["max_tol_rel"];
        min_edge_length = json_params["min_edge_length"];
        min_edge_length_rel = json_params["min_edge_length_rel"];
        max_rounds = json_params["max_rounds"];
        remeshing_during_optim = json_params["remeshing_during_optim"];
        sizing_gradation = json_params["sizing_gradation"];
        foldover_angle = json_params["foldover_angle"];
        throw_on_nonconvergence = json_params["throw_on_nonconvergence"];

        // simwild's
        output_path = json_params["output"];
        write_vtu = json_params["save_vtu"];
        NUM_THREADS = json_params["num_threads"];
        eps = json_params["envelope_size"];
        epsr = json_params["envelope_size_rel"];
        order2_envelope_ratio = json_params["order2_envelope_ratio"];
        feature_envelope_ratio = json_params["feature_envelope_ratio"];
        check_surface_topology = json_params["perform_sanity_checks"];

        // the engine's
        perform_sanity_checks = json_params["perform_sanity_checks"];
        zero_width_envelope = json_params["zero_width_envelope"];
        debug_output = json_params["DEBUG_output"];
        lr = json_params["length_rel"];
        l = json_params["length"];
        stop_energy = json_params["stop_energy"];
        // 1e30: Growth asks no quality; it makes cells above 1e6 that the same round's remeshing
        // removes.
        if (stop_energy < 0) stop_energy = 1e30;
        split_high_valence_threshold = json_params["split_high_valence_threshold"];
        w_amips = json_params["w_amips"];
        smoothing_mode = json_params["smoothing_mode"];
        project_line_search_steps = json_params["project_line_search_steps"];
        project_line_search_nested_steps = json_params["project_line_search_nested_steps"];
        stuck_refine_stall_eps = json_params["stuck_refine_stall_eps"];
        stuck_refine_cooldown = json_params["stuck_refine_cooldown"];
        stuck_refine_num_worst = json_params["stuck_refine_num_worst"];
        stuck_refine_rings = json_params["stuck_refine_rings"];
        stuck_refine_factor = json_params["stuck_refine_factor"];
        stuck_refine_min_scalar = json_params["stuck_refine_min_scalar"];
        stuck_refine_gradation = json_params["stuck_refine_gradation"];
        stuck_refine_force_split = json_params["stuck_refine_force_split"];
    }

    /// Resolves the relative lengths on the box [min_, max_]; refuses parameters no run can meet.
    void init(const VectorXd& min_, const VectorXd& max_)
    {
        simwild::Parameters::init(min_, max_);

        for (size_t k = 0; k < offsets.size(); ++k) {
            Offset& o = offsets[k];
            if (!(o.target_distance > 0)) o.target_distance = o.target_distance_rel * diag_l;
            if (!(o.target_distance > 0))
                log_and_throw_error(
                    "offsets[{}]: target_distance {} (target_distance_rel {}) is not positive",
                    k,
                    o.target_distance,
                    o.target_distance_rel);
            if (o.target_distance != offsets[0].target_distance)
                log_and_throw_error(
                    "offsets[0] and offsets[{}] have different distances ({} and {}); the offsets "
                    "of a run need one",
                    k,
                    offsets[0].target_distance,
                    o.target_distance);
        }
        target_distance = offsets[0].target_distance;
        if (front_conv <= 0) front_conv = front_conv_rel * target_distance;
        if (min_edge_length <= 0) min_edge_length = min_edge_length_rel * target_distance;
        if (!use_max_tol) {
            if (max_tol > 0) logger().warn("max_tol is not used: use_max_tol is false");
            // No point of the mesh is that far off the level set.
            max_tol = target_distance + diag_l + min_edge_length;
        } else if (max_tol <= 0) {
            max_tol = max_tol_rel * target_distance;
        }
        // Also a length whose square is 0 in doubles: the first remeshing does not end with it.
        if (!(l > 0 && splitting_l2 > 0))
            log_and_throw_error(
                "the target length {} is not positive (length, or length_rel times the bounding "
                "box diagonal {})",
                l,
                diag_l);
        if (NUM_THREADS < 0) log_and_throw_error("num_threads {} is negative", NUM_THREADS);
        // With tau = 0 almost no vertex is on the level set, and runs do not end.
        if (!(front_conv > 0 && front_conv < target_distance))
            log_and_throw_error(
                "front_conv {} is not between 0 and target_distance {} (front_conv, or "
                "front_conv_rel times target_distance)",
                front_conv,
                target_distance);
        if (!(std::isfinite(max_tol) && max_tol > front_conv))
            log_and_throw_error(
                "max_tol {} is not finite and larger than front_conv {} (max_tol, or max_tol_rel "
                "times target_distance; front_conv, or front_conv_rel times target_distance)",
                max_tol,
                front_conv);
        if (!(std::isfinite(min_edge_length) && min_edge_length > 0))
            log_and_throw_error(
                "min_edge_length {} is not positive and finite (min_edge_length, or "
                "min_edge_length_rel times target_distance)",
                min_edge_length);
        // The refinement of a stalled remeshing goes down to it too (stuck_refine_floor()).
        l_min = min_edge_length;
        if (!(std::isfinite(eps) && eps > 0))
            log_and_throw_error(
                "envelope_size {} is not positive and finite (envelope_size, or envelope_size_rel "
                "times the diagonal of the domain)",
                eps);
        // The largest move of a tracked surface, curve or point must be below target_distance -
        // front_conv, compared exactly: a double is the rational it stores.
        const double widest = eps * std::max({1.0, order2_envelope_ratio, feature_envelope_ratio});
        if (!(Rational(widest) < Rational(target_distance) - Rational(front_conv)))
            log_and_throw_error(
                "the envelopes of the input, up to {} wide (envelope_size and its ratios), must be "
                "below target_distance - front_conv ({} - {})",
                widest,
                target_distance,
                front_conv);
    }
};
} // namespace wmtk::components::topological_growth
