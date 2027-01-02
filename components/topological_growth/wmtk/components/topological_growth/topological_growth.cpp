#include "topological_growth.hpp"
#include <igl/Timer.h>
#include <jse/jse.h>
#include <wmtk/TetMesh.h>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <optional>
#include <topological_growth_spec.hpp>
#include <type_traits>
#include <vector>
#include <wmtk/components/simwild/expression_parser/Parser.hpp>
#include <wmtk/components/simwild/read_image_msh.hpp>
#include <wmtk/components/topological_growth/output_conversion.hpp>
#include <wmtk/io/ComponentIO.hpp>
#include <wmtk/io/mesh_io.hpp>
#include <wmtk/io/tagged_mesh_data.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/resolve_path.hpp>
#include "GrowthMesh2d.hpp"
#include "GrowthMesh3d.hpp"
#include "GrowthShared.hpp"
#include "Parameters.h"

using namespace wmtk::components::simwild;

namespace wmtk::components::topological_growth {

/// Whether a selection names tracked features (read by label_input_complex()), not tags.
static bool names_features(const std::string& selection, const int dim)
{
    return selection.starts_with("region ") || selection.starts_with("curve ") ||
           selection.starts_with("point ") || (dim == 3 && selection.starts_with("surface "));
}

/// Throws on the keys of topological_offset that a config says in another way here.
static void refuse_old_keys(const nlohmann::json& json_params)
{
    if (json_params.contains("protected_tags"))
        log_and_throw_error(
            "protected_tags is not a key of topological_growth; list the features of those tags in "
            "forbidden, e.g. \"region A\"");
    for (const nlohmann::json& o : json_params.value("offsets", nlohmann::json::array()))
        if (o.contains("direction"))
            log_and_throw_error(
                "offsets: direction is not a key of topological_growth; select the features of the "
                "region's boundary (in 3D \"surface A | B\", in 2D \"curve A | B\") and list the "
                "regions not to grow into in forbidden");
}

/// The checks on the grown offset: errors in the log, no throw.
template <typename Mesh>
static void
check_grown_offset(Mesh& mesh, const bool check_manifoldness, const size_t initial_num_comps)
{
    if (check_manifoldness) {
        if (mesh.offset_is_manifold()) {
            logger().info("Offset region manifold check passed after Growth.");
        } else {
            logger().error("Offset region is NOT manifold after Growth!");
        }
    }
    if (mesh.m_offset_params.self_contact) return;
    const size_t final_num_comps = mesh.flood_fill();
    if (final_num_comps != initial_num_comps) {
        logger().error(
            "# CONNECTED COMPONENTS MISMATCH after Growth: {} before, {} after",
            initial_num_comps,
            final_num_comps);
    } else {
        logger().info(
            "connected components check passed after Growth. (# components={})",
            initial_num_comps);
    }
}

template <typename Mesh>
static void check_orientation(Mesh& mesh)
{
    std::vector<size_t> inverted;
    if constexpr (std::is_same_v<Mesh, GrowthMesh2d>) {
        for (const TriMesh::Tuple& t : mesh.get_faces())
            if (!mesh.invariants({t})) inverted.push_back(t.fid(mesh));
    } else {
        for (const TetMesh::Tuple& t : mesh.get_tets())
            if (!mesh.invariants({t})) inverted.push_back(t.tid(mesh));
    }
    if (!inverted.empty())
        log_and_throw_error("INVERSION DURING OFFSET! bad cell ids: {}", fmt::join(inverted, " "));
}

template <typename Mesh>
static void count_simplices(const Mesh& mesh, const std::string& when, nlohmann::json& report)
{
    report[when + " #v"] = mesh.get_vertices().size();
    report[when + " #e"] = mesh.get_edges().size();
    report[when + " #f"] = mesh.get_faces().size();
    if constexpr (std::is_same_v<Mesh, GrowthMesh3d>) report[when + " #t"] = mesh.tet_size();
}

/// Grows the offsets; writes to `output`, a path without extension, or into component_io.
template <typename Mesh>
static void grow_offsets(
    Parameters& params,
    const InputData& input_data,
    const nlohmann::json& json_params,
    const std::string& output,
    io::ComponentIO& component_io)
{
    constexpr int dim = std::is_same_v<Mesh, GrowthMesh2d> ? 2 : 3;
    Mesh mesh(params, params.NUM_THREADS);
    mesh.init_from_input(input_data);

    for (Parameters::Offset& o : mesh.m_offset_params.offsets) {
        o.feature_selection = names_features(o.selection, dim);
        if (!o.feature_selection)
            o.expression = expression_parser::parse(o.selection, mesh.m_tag_name_to_id);
    }
    mesh.label_input_complex();

    const bool empty = mesh.empty_input_complex();
    if (empty) {
        logger().warn("Empty input complex. Output mesh is same as the input.");
    } else {
        const size_t initial_num_comps = mesh.flood_fill();
        mesh.consolidate_mesh();
        nlohmann::json report;
        count_simplices(mesh, "before", report);

        igl::Timer timer;
        timer.start();
        const bool check_manifoldness = json_params["check_manifoldness"];
        mesh.construct_offset();
        if (check_manifoldness && !mesh.offset_is_manifold())
            log_and_throw_error("OFFSET REGION IS NOT MANIFOLD");
        mesh.grow();
        check_grown_offset(mesh, check_manifoldness, initial_num_comps);
        const double time = timer.getElapsedTime();
        logger().info("total time {}s", time);
        check_orientation(mesh);

        count_simplices(mesh, "after", report);
        report["threads"] = params.NUM_THREADS;
        report["time"] = time;
        report["converged"] = mesh.m_converged;
        report["loop_turns"] = mesh.m_loop_turns;
        component_io.result.second = report;
    }

    // Un-rounded output vertices are an error, but not those kept exact by zero_width_envelope.
    const size_t kept_exact = mesh.count_kept_exact();
    const size_t unrounded = mesh.count_unrounded() - kept_exact;
    if (!empty) {
        nlohmann::json& report = component_io.result.second;
        report["all_rounded"] = unrounded == 0;
        report["#unrounded"] = unrounded;
        if (kept_exact > 0) report["#kept_exact"] = kept_exact;
        const std::string report_file = json_params["report"];
        if (!component_io.memory() && !report_file.empty())
            std::ofstream(report_file) << std::setw(4) << report;
    }
    check_unrounded_output(
        "topological_growth",
        unrounded,
        component_io.memory(),
        json_params["throw_on_fail"]);

    collect_memory_output(mesh, input_data, component_io);
    auto& outputs = component_io.result.first;
    if (!component_io.memory()) io::write_mesh(output + ".msh", outputs.at("mesh"));
    // The envelope given goes on, so that a chain keeps passing the first component's input.
    if constexpr (dim == 3) {
        if (input_data.envelope_reference) {
            const OffsetRows rows = empty ? OffsetRows() : offset_rows(mesh);
            outputs["envelope"] = rows.F.rows() > 0
                                      ? with_offset_surface(*input_data.envelope_reference, rows)
                                      : *input_data.envelope_reference;
        }
    }
    if (!component_io.memory() && json_params["envelope"] != "" && outputs.count("envelope"))
        io::write_mesh(output + "_envelope.msh", outputs.at("envelope"));
    if (empty || !mesh.m_offset_params.write_vtu) return;
    if constexpr (dim == 2)
        mesh.write_vtu(output);
    else
        mesh.write_vtu(output, nullptr, {}, mesh.output_fields());
}

static void run(nlohmann::json json_params, io::ComponentIO& component_io)
{
    component_io.prepare(json_params, "topological_growth");
    refuse_old_keys(json_params);
    using wmtk::utils::resolve_path;

    const auto envelope_selector = json_params.value("envelope", nlohmann::json());
    if (component_io.memory()) json_params.erase("envelope");
    {
        const auto spec = jse::embed::wmtk_topological_growth_spec::topological_growth_spec::spec();
        jse::JSE spec_engine;
        spec_engine.strict = true;
        bool r = spec_engine.verify_json(json_params, spec);
        if (!r) {
            log_and_throw_error(spec_engine.log2str());
        }
        json_params = spec_engine.inject_defaults(json_params, spec);
    }

    const std::filesystem::path root = json_params["input_dir"];

    {
        std::string log_file_name = json_params["log_file"];
        if (!log_file_name.empty()) {
            log_file_name = resolve_path(root, log_file_name).string();
            wmtk::set_file_logger(log_file_name);
            logger().flush_on(spdlog::level::info);
        }
    }

    std::string input_path = component_io.path(root, json_params["input"]);

    Parameters params(json_params);
    params.output_enabled = !component_io.memory();

    std::filesystem::path output_filename = params.output_path;
    if (output_filename.has_extension() && output_filename.extension() != ".msh") {
        output_filename.replace_extension(".msh");
        logger().warn(
            "Extension of provided output filename is ignored. Output will be {}",
            output_filename.string());
    }
    output_filename.replace_extension(""); // extension is added back later

    if (!component_io.memory() && std::filesystem::path(input_path).extension() != ".msh") {
        log_and_throw_error("Input must be a .msh file.");
    }

    // A labelled reference is held to in 3D; an envelope without labels is the input's envelope.
    const std::string envelope_path =
        component_io.memory() ? "" : json_params["envelope"].get<std::string>();
    std::optional<MeshData> envelope_file;
    if (!envelope_path.empty()) envelope_file = io::read_mesh(resolve_path(root, envelope_path));
    const MeshData* envelope = envelope_file ? &*envelope_file
                               : !envelope_selector.is_null()
                                   ? &component_io.mesh(envelope_selector)
                                   : nullptr;
    // Exact positions are read on the tagged mesh alone: an envelope's are refused, not dropped.
    if (component_io.memory() && envelope) {
        io::refuse_exact_positions(
            *envelope,
            "topological_growth's envelope '" + envelope_selector.get<std::string>() + "'");
    }

    InputData input_data = component_io.memory()
                               ? read_mesh_data(component_io.mesh(input_path), envelope)
                               : read_image_msh(input_path, envelope);
    params.init(input_data.V_input.colwise().minCoeff(), input_data.V_input.colwise().maxCoeff());
    const bool is_2d = input_data.T_input.cols() == 3;
    logger().info("Input mesh ({}): {}", is_2d ? "2D trimesh" : "3D tetmesh", input_path);
    // simwild builds the 2D envelopes around the mesh's tracked edges only.
    if (is_2d && input_data.envelope_reference)
        log_and_throw_error(
            "2D: the envelope given is a labelled reference, which only 3D holds to; give no "
            "envelope, or one without labels");
    const std::string output = output_filename.string();
    if (is_2d)
        grow_offsets<GrowthMesh2d>(params, input_data, json_params, output, component_io);
    else
        grow_offsets<GrowthMesh3d>(params, input_data, json_params, output, component_io);
    logger().info("======= finish =========");
}

void topological_growth(nlohmann::json json_params)
{
    io::ComponentIO context;
    run(std::move(json_params), context);
}
ComponentResult topological_growth(nlohmann::json json_params, const MeshMap& meshes)
{
    io::ComponentIO context(&meshes);
    run(std::move(json_params), context);
    return std::move(context.result);
}

} // namespace wmtk::components::topological_growth
