#pragma once
#include <jse/jse.h>
#include <wmtk/components/topological_offset/Parameters.h>
#include <nlohmann/json.hpp>
#include <string>
#include <topological_offset_spec.hpp>
#include <wmtk/Types.hpp>
#include <wmtk/components/simwild/expression_parser/Expression.hpp>


using namespace wmtk::components;
using ExpressionPtr = wmtk::components::simwild::expression_parser::ExpressionPtr;


namespace wmtk::components::manifold_extraction {


struct Parameters
{
    // parameters set by user
    ExpressionPtr tag_selection;
    std::set<std::string> fill_tags;
    double radius_rel;
    double radius;
    std::string output_path;
    bool debug_output;
    bool save_vtu;
    bool write_surface;

    Parameters() = default;

    Parameters(const nlohmann::json& json_params)
    {
        // Named in full, as the offset's output_tags: "ambient" for the background (the offset's
        // tag 0), the default, or body tags. An empty list names nothing and is refused (until
        // 2026-11 it meant the background, and "ambient" was ignored with a warning).
        if (json_params["fill_tags"].empty())
            log_and_throw_error(
                "manifold_extraction: fill_tags is empty; name the fill, [\"ambient\"] for the "
                "background");
        for (const std::string& tag : json_params["fill_tags"]) fill_tags.insert(tag);
        radius_rel = json_params["radius_rel"];
        radius = json_params["radius"];
        output_path = json_params["output"];
        debug_output = json_params["DEBUG_output"];
        write_surface = json_params["write_surface"];
        save_vtu = json_params["save_vtu"];
    }

    void init(const VectorXd& mins, const VectorXd& maxes)
    {
        const double diag = (maxes - mins).norm();
        if (radius > 0) {
            radius_rel = radius / diag;
        } else {
            radius = radius_rel * diag;
        }
    }

    topological_offset::Parameters generate_offset_params()
    {
        nlohmann::json offset_params;
        offset_params["application"] = "topological_offset";
        offset_params["input"] = "this doesn't matter";
        // One offset, labelled by label_non_manifold() rather than by this selection.
        offset_params["offsets"] = {{{"selection", "this should never be used."}}};

        // inject defaults
        const auto spec = jse::embed::wmtk_topological_offset_spec::topological_offset_spec::spec();
        jse::JSE spec_engine;
        bool r = spec_engine.verify_json(offset_params, spec);
        if (!r) {
            log_and_throw_error(spec_engine.log2str());
        }
        offset_params = spec_engine.inject_defaults(offset_params, spec);

        auto ret_params = topological_offset::Parameters(offset_params);
        ret_params.target_distance = radius;
        ret_params.target_distance_rel = radius_rel;
        ret_params.offset_output_tag = fill_tags;
        ret_params.offset_output_tag.erase("ambient"); // the mesh's tag 0, no tag to add
        ret_params.offsets[0].output_tags = fill_tags;
        ret_params.offsets[0].target_distance = radius;
        ret_params.offsets[0].target_distance_rel = radius_rel;
        ret_params.debug_output = debug_output;
        ret_params.save_vtu = save_vtu;
        // Construction only: the extraction calls construct_offset(), never optimize_offset().
        ret_params.optimize_offset = false;
        // The carving returns every tagged block of the input: the band releases none it covers.
        ret_params.release_covered_tags = false;
        // The offset's debug frames (<output>_NNNNN.vtu) are named after this run's output, not
        // the offset spec's default ("out").
        ret_params.output_path = output_path;
        return ret_params;
    }
};


} // namespace wmtk::components::manifold_extraction
