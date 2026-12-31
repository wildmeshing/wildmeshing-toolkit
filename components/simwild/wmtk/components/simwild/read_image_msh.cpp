#include "read_image_msh.hpp"

#include <wmtk/SurfaceTagAttributes.h>
#include <algorithm>
#include <filesystem>
#include <map>
#include <set>
#include <wmtk/Types.hpp>
#include <wmtk/components/simwild/EmbedCurves.hpp>
#include <wmtk/components/simwild/EmbedSurface.hpp>
#include <wmtk/components/simwild/EnvelopeTags.hpp>
#include <wmtk/io/mesh_io.hpp>
#include <wmtk/io/tagged_mesh_data.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/predicates.hpp>

namespace wmtk::components::simwild {

/// The winding-number tags of the arrangement of inputs simplified before the insertion, kept in
/// the envelopes the optimizer will use (keep_tags_in_envelopes()).
static void keep_tags_in_envelopes(
    MatrixSi& tags,
    const MatrixXd& V,
    const MatrixXi& cells,
    const InputRows& simplified,
    const InputRows& reference,
    const std::vector<bool>& open,
    const nlohmann::json& json_params,
    const double diag)
{
    // As Parameters::init() derives it.
    double eps = json_params["eps"];
    if (eps <= 0) eps = double(json_params["eps_rel"]) * diag;
    keep_tags_in_envelopes(
        tags,
        V,
        cells,
        simplified,
        reference,
        eps,
        !json_params["use_sample_envelope"],
        json_params["per_input_envelopes"],
        open,
        json_params["num_threads"]);
}

Matrix3d get_input_transform_2d(const nlohmann::json& json_params, const size_t input_index)
{
    const nlohmann::json& its_j = json_params["input_transform"];

    if (input_index >= its_j.size() || its_j[input_index].size() == 0) {
        return Matrix3d::Identity();
    }
    if (its_j[input_index].size() != 3) {
        log_and_throw_error(
            "Input transform for input {} is invalid: a 2D input takes a 3x3 homogeneous "
            "matrix, not {}x{}.",
            input_index,
            its_j[input_index].size(),
            its_j[input_index].size());
    }

    const std::array<std::array<double, 3>, 3> it_arr = its_j[input_index];
    Matrix3d A;
    for (size_t i = 0; i < 3; ++i) {
        for (size_t j = 0; j < 3; ++j) {
            A(i, j) = it_arr[i][j];
        }
    }
    logger().info("Input transform for input {}:\n{}", input_index, A);

    return A;
}

Matrix4d get_input_transform(const nlohmann::json& json_params, const size_t input_index)
{
    const nlohmann::json& its_j = json_params["input_transform"];

    if (input_index >= its_j.size()) {
        return Matrix4d::Identity();
    }
    if (its_j[input_index].size() == 0) {
        return Matrix4d::Identity();
    }
    if (its_j[input_index].size() != 4) {
        log_and_throw_error("Input transform for input {} is invalid.", input_index);
    }

    const std::array<std::array<double, 4>, 4> it_arr = its_j[input_index];
    Matrix4d A;
    for (size_t i = 0; i < 4; ++i) {
        for (size_t j = 0; j < 4; ++j) {
            A(i, j) = it_arr[i][j];
        }
    }
    logger().info("Input transform for input {}:\n{}", input_index, A);

    return A;
}

void positive_orientation_3D(const MatrixXd& V, MatrixXi& T)
{
    const Vector3d p0 = V.row(T(0, 0));
    const Vector3d p1 = V.row(T(0, 1));
    const Vector3d p2 = V.row(T(0, 2));
    const Vector3d p3 = V.row(T(0, 3));

    wmtk::utils::predicates::exactinit();
    auto res = wmtk::utils::predicates::orient3d(p0, p1, p2, p3);
    int result;
    if (res == wmtk::utils::predicates::Orientation::POSITIVE)
        result = 1;
    else if (res == wmtk::utils::predicates::Orientation::NEGATIVE)
        result = -1;
    else {
        log_and_throw_error(
            "First tet is degenerate! Vertices: \n{},\n{},\n{},\n{}",
            p0,
            p1,
            p2,
            p3);
    }

    bool is_inverted = result >= 0;
    if (is_inverted) {
        logger().warn("First tet of input is inverted -> invert all tets.");
        T.col(2).swap(T.col(3));
    }
}

/// `V_r`, when not empty: the exact positions (InputData::V_input_r), of which V is the rounding,
/// which can make the first face degenerate or flip it.
void positive_orientation_2D(const MatrixXd& V, MatrixXi& F, const MatrixXr& V_r = MatrixXr())
{
    const Vector2d p0 = V.row(F(0, 0));
    const Vector2d p1 = V.row(F(0, 1));
    const Vector2d p2 = V.row(F(0, 2));

    int result = 0;
    if (V_r.size() != 0) {
        const Vector2r r0 = V_r.row(F(0, 0));
        const Vector2r e1 = Vector2r(V_r.row(F(0, 1))) - r0;
        const Vector2r e2 = Vector2r(V_r.row(F(0, 2))) - r0;
        result = (e1[0] * e2[1] - e1[1] * e2[0]).get_sign();
    } else {
        wmtk::utils::predicates::exactinit();
        auto res = wmtk::utils::predicates::orient2d(p0, p1, p2);
        if (res == wmtk::utils::predicates::Orientation::POSITIVE)
            result = 1;
        else if (res == wmtk::utils::predicates::Orientation::NEGATIVE)
            result = -1;
    }
    if (result == 0) {
        log_and_throw_error("First face is degenerate! Vertices: \n{},\n{},\n{}", p0, p1, p2);
    }

    bool is_inverted = result <= 0;
    if (is_inverted) {
        logger().warn("First face of input is inverted -> invert all faces.");
        F.col(1).swap(F.col(2));
    }
}

void tags_from_label_images(MeshData& mesh, const std::string& what)
{
    // A 2D mesh without regions may carry label images instead: integer cell fields tag_<k>
    // whose value v > 0 puts a cell in region v of image k (img_to_msh_2d.py writes these).
    // Regions are numbered across the images in k order and named tag_0, tag_1, ... A cell at 0
    // in every image is the background, labelled ambient as a tagged mesh labels it
    // (io::read_cell_tags()).
    const auto top =
        mesh.cells.count(CellType::Tetrahedron) ? CellType::Tetrahedron : CellType::Triangle;
    if (auto block = mesh.cells.find(top);
        block != mesh.cells.end() && !block->second.attributes.count("tags")) {
        std::map<int, DataMatrix<double>> images;
        for (const auto& [name, a] : block->second.attributes)
            if (name.rfind("tag_", 0) == 0) images[std::stoi(name.substr(4))] = a.doubles();
        if (!images.empty() && top == CellType::Tetrahedron)
            log_and_throw_error(
                "{}: 3D label images (tag_<k> cell fields) are not supported",
                what);
        std::vector<std::string> labels;
        std::vector<std::pair<int, int>> columns; // (image, value) per region
        for (const auto& [k, img] : images)
            for (int v = 1; v <= int(img.maxCoeff()); ++v) {
                columns.emplace_back(k, v);
                labels.push_back("tag_" + std::to_string(labels.size()));
            }
        if (!images.empty()) {
            const auto rows = block->second.connectivity.rows();
            DataMatrix<uint8_t> member = DataMatrix<uint8_t>::Zero(rows, columns.size() + 1);
            for (Eigen::Index i = 0; i < rows; ++i) {
                for (size_t j = 0; j < columns.size(); ++j)
                    member(i, j) = int(images.at(columns[j].first)(i, 0)) == columns[j].second;
                member(i, Eigen::Index(columns.size())) =
                    member.row(i).head(Eigen::Index(columns.size())).sum() == 0;
            }
            labels.push_back("ambient");
            block->second.attributes["tags"] = {std::move(member), std::move(labels)};
            for (const auto& [k, img] : images)
                block->second.attributes.erase("tag_" + std::to_string(k));
        }
    }
}

InputData read_image_msh(const std::string& path, const MeshData* envelope)
{
    if (!std::filesystem::exists(path)) {
        log_and_throw_error("File {} does not exist.", path);
    }
    // The .msh route reads through the shared reader, and then as the memory route reads, so a
    // file and the mesh it holds give the components the same input: the geometry, the tags, and
    // the correspondence an earlier offset hands on (corr_input_vid, with the vid it names
    // vertices by); every other field is dropped (read_mesh_data()). Until 2026-11 it dropped the
    // correspondence, which the memory route carried from one offset to the next.
    MeshData mesh = io::read_mesh(path);
    tags_from_label_images(mesh, path);
    return read_mesh_data(mesh, envelope);
}

InputData read_mesh(
    const std::vector<std::string>& input_paths,
    const std::string& output_filename,
    const nlohmann::json& json_params,
    const io::ComponentIO* component_io,
    const utils::FeatureInputs* features)
{
    InputData input_data;

    std::vector<Matrix4d> input_transforms(input_paths.size());
    for (size_t i = 0; i < input_transforms.size(); ++i) {
        input_transforms[i] = get_input_transform(json_params, i);
    }

    const int NUM_THREADS = json_params["num_threads"];
    const bool debug_output = !component_io && bool(json_params["DEBUG_output"]);
    const bool perform_sanity_checks = json_params["DEBUG_sanity_checks"];
    const bool preserve_topology = json_params["preserve_topology"];
    const bool simplify = json_params["simplify"];
    const bool lattice_jitter = json_params["lattice_jitter"];
    const bool tag_from_winding_number = json_params["tag_from_winding_number"];
    const bool split_connected_components = json_params["split_connected_components"];
    const double epsr_simplify = json_params["eps_simplify_rel"];
    double eps_simplify = json_params["eps_simplify"];
    const bool simplify_boundary_envelope = json_params["simplify_boundary_envelope"];
    const double order2_envelope_ratio = json_params["order2_envelope_ratio"];
    const std::vector<std::string> input_names = json_params["input_names"];
    // Which inputs enclose a volume (tet tags) and which stay surfaces (face tags).
    const std::vector<std::string> input_type = json_params["input_type"];
    std::vector<bool> is_volume(input_paths.size(), true);
    if (!input_type.empty()) {
        if (input_type.size() != input_paths.size())
            log_and_throw_error(
                "input_type needs one entry per input: {} entries for {} inputs",
                input_type.size(),
                input_paths.size());
        for (size_t i = 0; i < input_type.size(); ++i) is_volume[i] = input_type[i] == "volume";
    }
    const bool has_surface = std::count(is_volume.begin(), is_volume.end(), false) > 0;
    if (has_surface && split_connected_components)
        log_and_throw_error(
            "Surface inputs (input_type surface) need split_connected_components off");
    if (has_surface && !tag_from_winding_number)
        log_and_throw_error("Surface inputs (input_type surface) need tag_from_winding_number");
    // One surface whose triangles carry their two labels: split into one input per label
    // (EmbedSurface), each named by label_names. Tagged by the crossing walk: a triangle between
    // two labels faces one of them inward, which the winding number would count against it.
    const std::string face_labels = json_params["face_labels"];
    const std::vector<std::string> label_names = json_params["label_names"];
    if (!face_labels.empty()) {
        if (input_paths.size() != 1 || has_surface || split_connected_components ||
            tag_from_winding_number) {
            log_and_throw_error(
                "face_labels takes one surface input, without input_type surface or "
                "split_connected_components, and with tag_from_winding_number false");
        }
        if (std::find(label_names.begin(), label_names.end(), "ambient") != label_names.end()) {
            log_and_throw_error("label_names: ambient is the background's name, reserved");
        }
    } else if (!label_names.empty()) {
        log_and_throw_error("label_names names the labels of face_labels, which is not set");
    }

    const double remove_duplicate_eps = json_params["remove_duplicate_eps"];
    const double tol_rel = remove_duplicate_eps;
    const double tol_abs = -1;

    const bool record_history = !std::string(json_params["history_output"]).empty();

    // convert mesh into tet mesh
    EmbedSurface image_mesh(
        input_paths,
        input_transforms,
        tol_rel,
        tol_abs,
        split_connected_components,
        component_io,
        record_history,
        face_labels);
    image_mesh.m_num_threads = NUM_THREADS;
    image_mesh.m_perform_sanity_checks = perform_sanity_checks;

    if (debug_output) {
        image_mesh.write_surf_off(output_filename + "_input.off");
    }

    // The scale (InputData::diag), taken before any simplification moves the surface, and the
    // simplification's eps from it as Parameters::init() derives it -- the absolute eps_simplify
    // if given, else eps_simplify_rel of the diagonal -- so the simplifications before and after
    // the insertion run at the same eps.
    {
        auto [lo, hi] = image_mesh.bbox_surf_minmax();
        if (features != nullptr) features->extend_bbox(lo, hi);
        input_data.diag = (hi - lo).norm();
    }
    if (eps_simplify <= 0) eps_simplify = epsr_simplify * input_data.diag;

    // Around the input (envelope_reference "input") the envelope is the surface as read, and the
    // labels below follow it; around the simplified surface, what the simplification leaves.
    const bool envelope_around_input = json_params["envelope_reference"] == "input";
    MatrixXd V_read;
    MatrixXi F_read;
    std::vector<size_t> F_read_input;
    if (!preserve_topology && simplify) {
        /**
         * Simplify the input surface only if topology preservation is not required, since
         * simplification can change the topology. If topology preservation is required,
         * simplification is performed after insertion.
         */
        logger().info("Simplify before insertion with eps = {:.4}", eps_simplify);

        // The open boundary. Frozen, the simplification cannot touch anything enclosed by
        // boundary loops packed too tightly to leave a free vertex between them -- on Thingi10K
        // 55928 a crumpled knot holding every boundary edge of the model, which survives as a
        // non-manifold tangle and costs tetwild ~570 tiny tets (see tetwild.cpp). Within a tube
        // around the input's boundary edges instead, it coarsens like the rest of the surface.
        //
        // Scaled as tetwild scales it: the simplification counterpart of the optimizer's
        // order-2 envelope, i.e. order2_envelope_ratio of the simplification's surface eps.
        // Only reached with preserve_topology off; under it the surface is simplified after
        // insertion instead, by SimWildMesh::simplify against its own order-2 envelope.
        const double boundary_eps = simplify_boundary_envelope && eps_simplify > 0
                                        ? eps_simplify * order2_envelope_ratio
                                        : 0.0;
        if (boundary_eps > 0) {
            logger().info("simplification boundary envelope eps {:.4}", boundary_eps);
        } else {
            logger().info("simplification freezes the open boundary");
        }

        if (envelope_around_input) {
            V_read = image_mesh.V_surface();
            F_read = image_mesh.F_surface();
            F_read_input = image_mesh.F_input();
        }
        image_mesh.simplify_surface(
            eps_simplify,
            !json_params["simplify_use_sample_envelope"],
            NUM_THREADS,
            boundary_eps,
            json_params["per_input_envelopes"]);
        input_data.simplified_before_insertion = true;

        if (debug_output) {
            image_mesh.write_surf_off(output_filename + "_input_simplified.off");
        }
    }

    const bool envelope_is_read = F_read.size() != 0;
    input_data.V_envelope = envelope_is_read ? V_read : image_mesh.V_surface();
    input_data.F_envelope = envelope_is_read ? F_read : image_mesh.F_surface();

    const bool all_rounded = image_mesh.embed_surface(
        preserve_topology,
        tag_from_winding_number,
        has_surface,
        features,
        is_volume,
        lattice_jitter);
    image_mesh.consolidate();
    if (features != nullptr && !features->empty()) {
        input_data.features = *features;
        input_data.features_placed = image_mesh.features_placed();
    }

    if (debug_output) {
        image_mesh.write_emb_surf_off(output_filename + "_input_emb.off");
    }

    input_data.V_input = image_mesh.V_emb();
    if (!all_rounded) {
        input_data.V_input_r = image_mesh.V_emb_r();
    }
    input_data.T_input = image_mesh.T_emb();
    if (record_history) {
        input_data.has_input_history = true;
        input_data.input_history = image_mesh.input_history();
        input_data.facet_sources = std::move(image_mesh.facet_sources());
    }
    MatrixSi T_tags = image_mesh.T_tags();
    if (input_data.simplified_before_insertion && tag_from_winding_number) {
        std::vector<bool> is_surface = is_volume;
        is_surface.flip();
        keep_tags_in_envelopes(
            T_tags,
            input_data.V_input,
            input_data.T_input,
            {image_mesh.V_surface(), image_mesh.F_surface(), image_mesh.F_input()},
            {input_data.V_envelope,
             input_data.F_envelope,
             envelope_is_read ? F_read_input : image_mesh.F_input()},
            is_surface,
            json_params,
            input_data.diag);
    }
    // An input's name, or tag_<i> without one; with face_labels, label k's: label_names[k - 1],
    // or label_<k> without one.
    auto name = [&](size_t i) {
        if (!face_labels.empty()) {
            const int64_t k = image_mesh.input_labels()[i];
            return size_t(k) <= label_names.size() ? label_names[k - 1]
                                                   : "label_" + std::to_string(k);
        }
        return i < input_names.size() ? input_names[i] : "tag_" + std::to_string(i);
    };
    // Each input's label bit, as the mesh's faces will carry it: a surface input's face-tag
    // column, a volume input's tet tag after the face tags.
    std::vector<int64_t> input_bit(is_volume.size(), -1);
    if (!has_surface) {
        input_data.T_input_tag = T_tags;
        for (int i = 0; i < T_tags.cols(); ++i) input_data.tag_names.push_back(name(i));
        for (size_t i = 0; i < input_bit.size(); ++i) input_bit[i] = int64_t(i);
    } else {
        // A volume input keeps its column of tet tags; a surface input's column (its winding
        // number means nothing for an open surface) is dropped, and the embedded faces it tiles
        // get its name as a face tag instead.
        std::vector<int> volume_column(is_volume.size(), -1), surface_column(is_volume.size(), -1);
        for (size_t i = 0; i < is_volume.size(); ++i) {
            if (is_volume[i]) {
                volume_column[i] = int(input_data.tag_names.size());
                input_data.tag_names.push_back(name(i));
            } else {
                surface_column[i] = int(input_data.face_tag_names.size());
                input_data.face_tag_names.push_back(name(i));
            }
        }
        for (size_t i = 0; i < is_volume.size(); ++i) {
            if (surface_column[i] >= 0) {
                input_bit[i] = surface_column[i];
            } else {
                input_bit[i] = int64_t(input_data.face_tag_names.size()) + volume_column[i];
            }
        }
        input_data.T_input_tag.resize(T_tags.rows(), input_data.tag_names.size());
        for (int k = 0; k < T_tags.outerSize(); ++k)
            for (MatrixSi::InnerIterator it(T_tags, k); it; ++it)
                if (it.value() != 0 && volume_column[it.col()] >= 0)
                    input_data.T_input_tag.coeffRef(it.row(), volume_column[it.col()]) = 1;
        const auto& F = image_mesh.F_on_surface();
        const auto& tiles = image_mesh.F_tags_surface();
        std::vector<int> rows;
        for (int r = 0; r < F.rows(); ++r)
            for (const size_t in : tiles[r])
                if (surface_column[in] >= 0) {
                    rows.push_back(r);
                    break;
                }
        input_data.F_tagged.resize(rows.size(), 3);
        input_data.F_tags.resize(rows.size(), input_data.face_tag_names.size());
        // With WMTK_PER_INPUT_ORIENTATION each surface input's own direction too, along the row.
        if (SurfaceTagAttributes::per_input_orientation)
            input_data.F_orientation.resize(rows.size(), input_data.face_tag_names.size());
        // A face points as its surface inputs do: the sum of their directions on it, opposite
        // coincident sheets cancelling (SurfaceTagAttributes::m_orientation). The remesher's
        // vertex order carries none; a face whose sum is 0 keeps it, as the writer does.
        const auto& facing = image_mesh.F_tags_surface_orientation();
        for (size_t k = 0; k < rows.size(); ++k) {
            input_data.F_tagged.row(k) = F.row(rows[k]);
            int sum = 0;
            for (size_t j = 0; j < tiles[rows[k]].size(); ++j) {
                const size_t in = tiles[rows[k]][j];
                if (surface_column[in] < 0) continue;
                input_data.F_tags.coeffRef(k, surface_column[in]) = 1;
                sum += facing[rows[k]][j];
            }
            if (sum < 0) std::swap(input_data.F_tagged(k, 1), input_data.F_tagged(k, 2));
            if (!SurfaceTagAttributes::per_input_orientation) continue;
            for (size_t j = 0; j < tiles[rows[k]].size(); ++j) {
                const size_t in = tiles[rows[k]][j];
                if (surface_column[in] < 0 || facing[rows[k]][j] == 0) continue;
                input_data.F_orientation.coeffRef(k, surface_column[in]) =
                    sum < 0 ? -facing[rows[k]][j] : facing[rows[k]][j];
            }
        }
    }

    {
        const auto& F_input = envelope_is_read ? F_read_input : image_mesh.F_input();
        // Only where every envelope triangle's input is known; else the mesh's faces serve.
        if (F_input.size() == size_t(input_data.F_envelope.rows())) {
            input_data.F_envelope_labels.assign(input_data.F_envelope.rows(), LabelIds{});
            for (Eigen::Index r = 0; r < input_data.F_envelope.rows(); ++r) {
                const size_t in = F_input[r];
                if (in < input_bit.size() && input_bit[in] >= 0 && input_bit[in] < max_labels) {
                    input_data.F_envelope_labels[r] = LabelIds{LabelId(input_bit[in])};
                }
            }
        }
    }

    wmtk::logger().info("======= finish image-tet conversion =========");

    return input_data;
}

InputData read_curves(
    const std::vector<std::string>& input_paths,
    const std::string& output_filename,
    const nlohmann::json& json_params,
    const io::ComponentIO* component_io,
    const utils::FeatureInputs* features)
{
    // The 3D reader alone splits an input by its labels, as it alone splits one by its
    // connected components (split_connected_components).
    if (!std::string(json_params["face_labels"]).empty()) {
        log_and_throw_error("face_labels is 3D only: a 2D run's inputs are curves");
    }
    // Which inputs enclose a region (triangle tags) and which stay curves (edge tags).
    const std::vector<std::string> input_type = json_params["input_type"];
    std::vector<bool> is_curve(input_paths.size(), false);
    if (!input_type.empty()) {
        if (input_type.size() != input_paths.size())
            log_and_throw_error(
                "input_type needs one entry per input: {} entries for {} inputs",
                input_type.size(),
                input_paths.size());
        for (size_t i = 0; i < input_type.size(); ++i) is_curve[i] = input_type[i] == "curve";
    }
    const bool has_curve = std::count(is_curve.begin(), is_curve.end(), true) > 0;
    const bool tag_from_winding_number = json_params["tag_from_winding_number"];
    // An open curve encloses nothing, so the provenance tagging, which needs every input closed,
    // cannot run with one.
    if (has_curve && !tag_from_winding_number)
        log_and_throw_error("Curve inputs (input_type curve) need tag_from_winding_number");
    InputData input_data;

    std::vector<Matrix3d> input_transforms(input_paths.size());
    for (size_t i = 0; i < input_transforms.size(); ++i) {
        input_transforms[i] = get_input_transform_2d(json_params, i);
    }

    const int NUM_THREADS = json_params["num_threads"];
    const bool debug_output = !component_io && bool(json_params["DEBUG_output"]);
    const bool preserve_topology = json_params["preserve_topology"];
    const bool simplify = json_params["simplify"];
    const double epsr_simplify = json_params["eps_simplify_rel"];
    double eps_simplify = json_params["eps_simplify"];
    const std::vector<std::string> input_names = json_params["input_names"];
    // Each input's name, and its label bit as the mesh's edges will carry it: a curve input's
    // edge-tag column, a region input's triangle tag after the edge tags. Without curve inputs,
    // input i is triangle tag i, as before.
    const size_t n_inputs = input_paths.size();
    std::vector<size_t> region_column(n_inputs, SIZE_MAX), curve_column(n_inputs, SIZE_MAX);
    for (size_t i = 0; i < n_inputs; ++i) {
        const std::string name =
            i < input_names.size() ? input_names[i] : "tag_" + std::to_string(i);
        if (is_curve[i]) {
            curve_column[i] = input_data.face_tag_names.size();
            input_data.face_tag_names.push_back(name);
        } else {
            region_column[i] = input_data.tag_names.size();
            input_data.tag_names.push_back(name);
        }
    }
    std::vector<size_t> input_bit(n_inputs);
    for (size_t i = 0; i < n_inputs; ++i) {
        input_bit[i] =
            is_curve[i] ? curve_column[i] : input_data.face_tag_names.size() + region_column[i];
    }

    double tol_rel = -1;
    double tol_abs = -1;
    if (!preserve_topology) {
        tol_rel = 0.1 * epsr_simplify;
        tol_abs = 0.1 * eps_simplify;
    }

    EmbedCurves curves(input_paths, input_transforms, tol_rel, tol_abs, component_io);
    curves.m_num_threads = NUM_THREADS;

    if (debug_output) {
        curves.write_curves_obj(output_filename + "_input.obj");
    }

    // The scale and the simplification's eps, as in 3D: the curves' own box, the input points
    // included.
    {
        auto [lo, hi] = curves.bbox_curves_minmax();
        if (features) {
            for (const Vector3d& p : features->points) {
                lo = lo.cwiseMin(p.head<2>());
                hi = hi.cwiseMax(p.head<2>());
            }
        }
        input_data.diag = (hi - lo).norm();
    }
    if (eps_simplify <= 0) eps_simplify = epsr_simplify * input_data.diag;

    // As in 3D: around the input the envelope is the curves as read.
    const bool envelope_around_input = json_params["envelope_reference"] == "input";
    MatrixXd V_read;
    MatrixXi E_read;
    std::vector<size_t> E_read_input;
    if (!preserve_topology && simplify) {
        // Same condition the 3D route uses: simplification can change the topology of the
        // input, so it only runs when the caller has said that is acceptable.
        if (envelope_around_input) {
            V_read = curves.V_curves();
            E_read = curves.E_curves();
            E_read_input = curves.E_input();
        }
        curves.simplify_curves(
            eps_simplify,
            !json_params["simplify_use_sample_envelope"],
            NUM_THREADS,
            json_params["per_input_envelopes"]);
        input_data.simplified_before_insertion = true;

        if (debug_output) {
            curves.write_curves_obj(output_filename + "_input_simplified.obj");
        }
    }

    // The envelope is built from the input curves as read (envelope_reference "input"), or from
    // the SIMPLIFIED ones, taken here -- after simplification, before the arrangement -- exactly
    // as read_mesh does in 3D.
    const bool envelope_is_read = E_read.size() != 0;
    input_data.V_envelope = envelope_is_read ? V_read : curves.V_curves();
    input_data.F_envelope = envelope_is_read ? E_read : curves.E_curves();
    const std::vector<size_t>& E_input = envelope_is_read ? E_read_input : curves.E_input();
    // Each envelope row's label bit (input_bit). Only where every row's input is known; else
    // the mesh's edges serve.
    if (E_input.size() == size_t(input_data.F_envelope.rows())) {
        input_data.F_envelope_labels.assign(input_data.F_envelope.rows(), LabelIds{});
        for (Eigen::Index r = 0; r < input_data.F_envelope.rows(); ++r) {
            const size_t in = E_input[r];
            if (in < n_inputs && input_bit[in] < max_labels) {
                input_data.F_envelope_labels[r] = LabelIds{LabelId(input_bit[in])};
            }
        }
    }

    // A curve input's edges are read off the arrangement's segment provenance.
    // The input points in the plane: x and y, as the curves are read.
    std::vector<Vector2d> points;
    if (features) {
        for (const Vector3d& p : features->points) points.emplace_back(p[0], p[1]);
    }
    const bool all_rounded =
        curves.embed_curves(tag_from_winding_number, has_curve, points, is_curve);
    curves.consolidate();
    input_data.input_point_vids = curves.point_vids();

    input_data.V_input = curves.V_emb();
    if (!all_rounded) {
        input_data.V_input_r = curves.V_emb_r();
    }
    input_data.T_input = curves.F_emb();
    MatrixSi F_tags = curves.F_tags();
    if (input_data.simplified_before_insertion && tag_from_winding_number) {
        keep_tags_in_envelopes(
            F_tags,
            input_data.V_input,
            input_data.T_input,
            {curves.V_curves(), curves.E_curves(), curves.E_input()},
            {input_data.V_envelope, input_data.F_envelope, E_input},
            is_curve,
            json_params,
            input_data.diag);
    }
    if (!has_curve) {
        input_data.T_input_tag = F_tags;
    } else {
        // A region input keeps its column of triangle tags; a curve input's column (its winding
        // number means nothing for an open curve) is dropped, and the constrained edges it tiles
        // get its name as an edge tag instead.
        input_data.T_input_tag.resize(F_tags.rows(), input_data.tag_names.size());
        for (int k = 0; k < F_tags.outerSize(); ++k)
            for (MatrixSi::InnerIterator it(F_tags, k); it; ++it)
                if (it.value() != 0 && region_column[it.col()] != SIZE_MAX)
                    input_data.T_input_tag.coeffRef(it.row(), region_column[it.col()]) = 1;
        const MatrixXi& E = curves.E_constrained();
        const auto& tiles = curves.E_constrained_inputs();
        std::vector<int> rows;
        for (int r = 0; r < E.rows(); ++r)
            for (const size_t in : tiles[r])
                if (is_curve[in]) {
                    rows.push_back(r);
                    break;
                }
        input_data.F_tagged.resize(rows.size(), 2);
        input_data.F_tags.resize(rows.size(), input_data.face_tag_names.size());
        for (size_t k = 0; k < rows.size(); ++k) {
            input_data.F_tagged.row(k) = E.row(rows[k]);
            for (const size_t in : tiles[rows[k]])
                if (is_curve[in]) input_data.F_tags.coeffRef(k, curve_column[in]) = 1;
        }
    }

    wmtk::logger().info("======= finish curve-triangle conversion =========");

    return input_data;
}

int resolve_input_dimension(
    const std::vector<std::string>& input_paths,
    const nlohmann::json& json_params,
    const io::ComponentIO* component_io)
{
    if (component_io) {
        // A memory input states its topology, so a forced dimension is always checked: a
        // tagged tet mesh is 3D and a tagged triangle mesh 2D (both take the tagged-mesh route,
        // 0); an untagged triangle surface is 3D and a curve network 2D.
        const auto& data = component_io->mesh(input_paths.at(0));
        const bool tets = data.cells.count(CellType::Tetrahedron) != 0;
        const bool triangles = data.cells.count(CellType::Triangle) != 0;
        // Regions, or label images (tag_<k> cell fields) that tags_from_label_images turns into
        // regions.
        const auto has_regions = [](const MeshAttributes& attributes) {
            for (const auto& [name, field] : attributes)
                if (name == "tags" || name.rfind("tag_", 0) == 0) return true;
            return false;
        };
        const bool tagged =
            tets || (triangles && has_regions(data.cell(CellType::Triangle).attributes));
        // Untagged, a surface among the inputs makes the run 3D (io::ComponentIO::input_kind()).
        bool surface = false;
        for (const std::string& path : input_paths)
            surface =
                surface || component_io->input_kind(path) == io::ComponentIO::InputKind::surface;
        const int topology = tets || (surface && !tagged) ? 3 : 2;
        const std::string d = json_params.value("dimension", std::string("auto"));
        if (d != "auto") {
            const int forced = std::stoi(d);
            if (forced != 2 && forced != 3) {
                log_and_throw_error("dimension must be \"auto\", \"2\" or \"3\", not \"{}\"", d);
            }
            if (forced != topology) {
                log_and_throw_error(
                    "dimension is set to {} but input mesh {} is a {}D input ({}). Remove the "
                    "dimension key to accept the detected one.",
                    forced,
                    input_paths[0],
                    topology,
                    tets        ? "tagged tetrahedra"
                    : tagged    ? "tagged triangles"
                    : triangles ? "triangle surfaces"
                                : "curves");
            }
        }
        return tagged ? 0 : topology;
    }

    // 0 means "let the .msh reader decide from the file's content", which is what it has
    // always done: a msh with faces and no tets is 2D, one with tets is 3D.
    const std::string extension = std::filesystem::path(input_paths[0]).extension().string();

    int sniffed = 0;
    if (extension == ".msh") {
        sniffed = 0; // let the msh reader decide
    } else {
        // A curve network and a surface are both OBJ, so the extension cannot separate them: each
        // input's records do (io::ComponentIO::file_input_kind()). A surface among the inputs
        // makes the run 3D, else curves make it 2D; points alone go with either.
        bool surface = false, curve = false;
        for (const std::string& path : input_paths) {
            const auto kind = io::ComponentIO::file_input_kind(path);
            surface = surface || kind == io::ComponentIO::InputKind::surface;
            curve = curve || kind == io::ComponentIO::InputKind::curve;
        }
        sniffed = surface || !curve ? 3 : 2;
    }

    const std::string d = json_params.value("dimension", std::string("auto"));
    if (d == "auto") {
        logger().info(
            "dimension: auto -> {}",
            sniffed == 0 ? "from the msh content" : (sniffed == 2 ? "2D curves" : "3D surface"));
        return sniffed;
    }

    const int forced = std::stoi(d);
    if (forced != 2 && forced != 3) {
        log_and_throw_error("dimension must be \"auto\", \"2\" or \"3\", not \"{}\"", d);
    }
    if (sniffed != 0 && sniffed != forced) {
        // Disagree loudly rather than proceeding: without the sniff, a curve network read as
        // a surface surfaces much later as an empty-face assertion inside EmbedSurface.
        log_and_throw_error(
            "dimension is set to {} but the inputs look like a {}D input ({}). Remove the "
            "dimension key to accept the detected one.",
            forced,
            sniffed,
            sniffed == 2 ? "OBJ curves ('l' polylines) and no surface"
                         : "a surface (OBJ 'f' faces, or another format) among them");
    }
    logger().info("dimension: {} (forced)", forced);
    return forced;
}


InputData read_mesh_data(const MeshData& mesh, const MeshData* envelope)
{
    mesh.validate();
    const auto type =
        mesh.cells.count(CellType::Tetrahedron) ? CellType::Tetrahedron : CellType::Triangle;
    const auto& block = mesh.cell(type);
    if (!block.connectivity.rows()) throw std::runtime_error("Empty tagged mesh");
    // Fields: the tags, and an earlier offset's correspondence (corr_input_vid, with the vid it
    // names vertices by) are read; every other is dropped (io::ComponentIO::data_fields).
    std::set<std::string> dropped =
        io::ComponentIO::dropped_fields(mesh.vertex_attributes, {"vid", "corr_input_vid"});
    // The lower-dimensional blocks allowed next to the top cells: in a tet mesh, triangles,
    // which are tagged faces, and edges, which are tagged feature curves; in a triangle mesh,
    // edges, which are tagged curves; in both, points, which are input points. Rows labelled
    // EnvelopeSurface are the envelope instead (lower_tags below).
    const auto lower_type = type == CellType::Tetrahedron ? CellType::Triangle : CellType::Edge;
    for (const auto& [t, c] : mesh.cells) {
        if (t != type && t != lower_type && t != CellType::Point &&
            !(type == CellType::Tetrahedron && t == CellType::Edge))
            throw std::runtime_error("Incompatible tagged mesh topology");
        dropped.merge(io::ComponentIO::dropped_fields(c.attributes, io::tag_fields()));
    }
    io::ComponentIO::log_dropped("tagged mesh", dropped);
    const auto lower = mesh.cells.find(lower_type);
    const bool has_lower = lower != mesh.cells.end() && lower->second.connectivity.rows();
    const auto curves =
        type == CellType::Tetrahedron ? mesh.cells.find(CellType::Edge) : mesh.cells.end();
    const bool has_curves = curves != mesh.cells.end() && curves->second.connectivity.rows();
    // The cells' tags, the background apart (io::read_cell_tags(), which checks the contract): a
    // cell with no body tag is the background, which simwild keeps as no tag of its own; a mesh
    // without a tags field is all background.
    const io::CellTags cell_tags = io::read_cell_tags(block, "simwild's tagged mesh");
    const auto& tags = cell_tags.member;
    InputData out;
    const int dim = type == CellType::Tetrahedron ? 3 : 2;
    // The vertices of `cells` only, renumbered in order, so an embedded envelope's vertices do
    // not enter V_input (and its bbox).
    auto referenced = [&](const DataMatrix<int64_t>& cells, MatrixXd& V, MatrixXi& C) {
        std::vector<int> remap(mesh.V.rows(), -1);
        for (Eigen::Index i = 0; i < cells.size(); ++i) remap[cells.data()[i]] = 0;
        int n = 0;
        for (auto& r : remap)
            if (r == 0) r = n++;
        V.resize(n, dim);
        for (Eigen::Index v = 0; v < mesh.V.rows(); ++v)
            if (remap[v] >= 0) V.row(remap[v]) = mesh.V.row(v).head(dim);
        C = io::ComponentIO::indices(cells);
        for (Eigen::Index i = 0; i < C.size(); ++i) C.data()[i] = remap[C.data()[i]];
        return remap;
    };
    const auto remap = referenced(block.connectivity, out.V_input, out.T_input);
    // The vertices an earlier run could not round (V_exact, Python's V_rational): V_input holds
    // their rounding, V_input_r every exact position, so the run starts from where they are
    // (init_from_image(const MatrixXr&, ...)), not from a rounding whose cells can be degenerate
    // or inverted.
    if (!mesh.V_exact.empty()) {
        out.V_input_r.resize(out.V_input.rows(), dim);
        for (Eigen::Index i = 0; i < out.V_input.rows(); ++i)
            for (int k = 0; k < dim; ++k) out.V_input_r(i, k) = Rational(out.V_input(i, k));
        const size_t cols = size_t(mesh.V.cols());
        size_t carried = 0;
        for (size_t j = 0; j < mesh.V_exact.rows.size(); ++j) {
            const auto row = remap[mesh.V_exact.rows[j]];
            if (row < 0) continue; // not a vertex of the cells
            for (int k = 0; k < dim; ++k) {
                Rational& r = out.V_input_r(row, k);
                mpq_set_str(r.value, mesh.V_exact.values[j * cols + k].c_str(), 10);
                r.canonicalize();
            }
            ++carried;
        }
        logger().info("{} vertices with exact positions (V_exact) read", carried);
    }
    // An earlier offset's correspondence names the `vid` of each offset vertex's input vertex (a
    // mesh row when there is no `vid`, as prismatic_mesh reads it); translated to V_input rows.
    if (const auto c = mesh.vertex_attributes.find("corr_input_vid");
        c != mesh.vertex_attributes.end()) {
        const auto corr = c->second.integers();
        const auto v = mesh.vertex_attributes.find("vid");
        const bool has_vid = v != mesh.vertex_attributes.end();
        const auto vid = has_vid ? v->second.integers() : DataMatrix<int64_t>();
        if (corr.cols() != 1 || (has_vid && vid.cols() != 1))
            throw std::runtime_error("corr_input_vid and vid must be scalar");
        std::map<int64_t, Eigen::Index> row_of;
        for (Eigen::Index r = 0; r < mesh.V.rows(); ++r)
            if (!row_of.emplace(has_vid ? vid(r, 0) : r, r).second)
                throw std::runtime_error("vid must be unique");
        out.corr_input_vid.assign(out.V_input.rows(), -1);
        for (Eigen::Index r = 0; r < mesh.V.rows(); ++r) {
            if (remap[r] < 0 || corr(r, 0) < 0) continue;
            const auto it = row_of.find(corr(r, 0));
            if (it == row_of.end() || remap[it->second] < 0)
                throw std::runtime_error(
                    fmt::format("corr_input_vid {} names no vertex of the tets", corr(r, 0)));
            out.corr_input_vid[remap[r]] = remap[it->second];
        }
    }
    // A 2D input may come clockwise; it is turned around, as the .msh route always did for
    // images. A counter-clockwise input is unchanged.
    if (dim == 2) positive_orientation_2D(out.V_input, out.T_input, out.V_input_r);
    std::vector<int> columns;
    for (int j = 0; j < tags.cols(); ++j)
        if (cell_tags.labels[j] != "ImageVolume") {
            columns.push_back(j);
            out.tag_names.push_back(cell_tags.labels[j]);
        }
    out.overlay_names = cell_tags.overlays;
    // Built at once from its entries: the sparse matrix stores column by column, so inserting the
    // entries row by row put each into an earlier column and moved everything stored after it.
    // On a 5.1M-tet mesh with 7 tags (knee, 2026-12-01) that took 235-275 s, all in memmove;
    // built at once, 0.2 s.
    std::vector<Eigen::Triplet<int>> entries;
    for (int i = 0; i < tags.rows(); ++i)
        for (size_t j = 0; j < columns.size(); ++j)
            if (tags(i, columns[j])) entries.emplace_back(i, int(j), 1);
    out.T_input_tag.resize(tags.rows(), columns.size());
    out.T_input_tag.setFromTriplets(entries.begin(), entries.end());
    // A lower block's tags. The column labelled EnvelopeSurface, simwild's envelope group (a
    // reserved name, like ambient), marks the envelope's rows; every other label is a tag, one bit
    // of a row's labels, so at most max_labels. Every row needs a label. `what` names the rows.
    struct LowerTags
    {
        DataMatrix<uint8_t> member;
        std::vector<int> columns; // the tags' columns of member
        std::vector<std::string> names;
        std::vector<Eigen::Index> envelope_rows, tagged_rows;
    };
    const auto lower_tags = [](const CellData& cells, const std::string& what) {
        const auto it = cells.attributes.find("tags");
        if (it == cells.attributes.end())
            throw std::runtime_error("A block of " + what + "s in a tagged mesh needs tags");
        const auto& fa = it->second;
        if (!std::holds_alternative<DataMatrix<uint8_t>>(fa.values) ||
            fa.labels.size() != size_t(fa.cols()))
            throw std::runtime_error("tags must be a UInt8 membership matrix with column labels");
        LowerTags lt;
        lt.member = std::get<DataMatrix<uint8_t>>(fa.values);
        if ((lt.member.array() > 1).any()) throw std::runtime_error("tags must be binary");
        if ((lt.member.cast<int>().rowwise().sum().array() == 0).any())
            throw std::runtime_error("Every tagged " + what + " needs a tag");
        int envelope_column = -1;
        for (int j = 0; j < lt.member.cols(); ++j) {
            if (fa.labels[j] == "EnvelopeSurface") {
                envelope_column = j;
                continue;
            }
            lt.columns.push_back(j);
            lt.names.push_back(fa.labels[j]);
        }
        if (lt.columns.size() > max_labels)
            throw std::runtime_error(
                fmt::format("At most {} {} tags, not {}", max_labels, what, lt.columns.size()));
        for (Eigen::Index i = 0; i < lt.member.rows(); ++i) {
            if (envelope_column >= 0 && lt.member(i, envelope_column))
                lt.envelope_rows.push_back(i);
            for (const int j : lt.columns)
                if (lt.member(i, j)) {
                    lt.tagged_rows.push_back(i);
                    break;
                }
        }
        return lt;
    };
    // Rows of a lower block as the envelope, on vertices of their own.
    const auto envelope_from = [&](const CellData& cells, const std::vector<Eigen::Index>& rows) {
        if (envelope)
            throw std::runtime_error(
                "Tagged mesh has an embedded envelope and an `envelope` input");
        DataMatrix<int64_t> c(rows.size(), cells.connectivity.cols());
        for (size_t k = 0; k < rows.size(); ++k) c.row(k) = cells.connectivity.row(rows[k]);
        referenced(c, out.V_envelope, out.F_envelope);
        out.envelope_name = "EnvelopeSurface";
    };
    // The tagged rows of a lower block on V_input's rows, in the block's vertex order, which is
    // their orientation, each with its tags' columns -- and with WMTK_PER_INPUT_ORIENTATION, where
    // the block has an `orientation`, each tag's count along the row (io::read_orientation()).
    const auto place_tagged = [&](const CellData& cells,
                                  const LowerTags& lt,
                                  MatrixXi& C,
                                  MatrixSi& C_tags,
                                  const std::string& what,
                                  MatrixSi* C_orientation = nullptr) {
        const DataMatrix<int64_t> counts =
            C_orientation ? io::read_orientation(cells, "tagged mesh") : DataMatrix<int64_t>();
        if (C_orientation && counts.rows() > 0)
            C_orientation->resize(lt.tagged_rows.size(), lt.columns.size());
        C.resize(lt.tagged_rows.size(), cells.connectivity.cols());
        C_tags.resize(lt.tagged_rows.size(), lt.columns.size());
        for (size_t k = 0; k < lt.tagged_rows.size(); ++k) {
            for (Eigen::Index c = 0; c < C.cols(); ++c) {
                const int v = remap[cells.connectivity(lt.tagged_rows[k], c)];
                if (v < 0)
                    throw std::runtime_error(
                        "A tagged " + what + " has a vertex no " + (dim == 3 ? "tet" : "triangle") +
                        " has");
                C(k, c) = v;
            }
            for (size_t j = 0; j < lt.columns.size(); ++j)
                if (lt.member(lt.tagged_rows[k], lt.columns[j])) C_tags.coeffRef(k, j) = 1;
            if (counts.rows() == 0) continue;
            for (size_t j = 0; j < lt.columns.size(); ++j)
                if (const int64_t c = counts(lt.tagged_rows[k], lt.columns[j]); c != 0)
                    C_orientation->coeffRef(k, j) = int(c);
        }
    };
    if (has_lower && type == CellType::Tetrahedron) {
        // The triangle block: tagged faces. A label names a volume (tets) or a surface (faces),
        // never both.
        const auto& faces = lower->second;
        const LowerTags ft = lower_tags(faces, "face");
        for (const auto& name : ft.names) {
            if (name == "ambient")
                throw std::runtime_error(
                    "A face tag cannot be named ambient, the background's name");
            if (std::count(cell_tags.labels.begin(), cell_tags.labels.end(), name))
                throw std::runtime_error("Tag " + name + " names both tets and faces");
        }
        out.face_tag_names = ft.names;
        if (!ft.envelope_rows.empty()) envelope_from(faces, ft.envelope_rows);
        place_tagged(faces, ft, out.F_tagged, out.F_tags, "face", &out.F_orientation);
    }
    if (has_curves) {
        // The edge block of a tet mesh: the feature curves, each label one feature input, bit j
        // of an edge's set (FeatureEdgeAttributes::inputs(feature)). They are held as the curves
        // of the curve inputs are: an input edge per edge and label, placed on itself, the tubes
        // around the edges as read (TetOptimizerMesh::tag_feature_edges()). A tet mesh's
        // envelope is triangles. Until 2026-11 tetwild and simwild did not write their feature
        // curves, and an edge block in a tet mesh was refused.
        const auto& edges = curves->second;
        const LowerTags et = lower_tags(edges, "edge");
        if (!et.envelope_rows.empty())
            throw std::runtime_error("EnvelopeSurface labels triangles in a tet mesh, not edges");
        MatrixXi E;
        MatrixSi E_tags;
        place_tagged(edges, et, E, E_tags, "edge");
        out.feature_edge_names = et.names;
        std::map<int, size_t> vertex_of; // V_input row -> features.edge_vertices
        const auto vertex = [&](const int v) {
            const auto [it, added] = vertex_of.emplace(v, out.features.edge_vertices.size());
            if (added)
                out.features.edge_vertices.emplace_back(
                    out.V_input(v, 0),
                    out.V_input(v, 1),
                    out.V_input(v, 2));
            return it->second;
        };
        for (Eigen::Index k = 0; k < E.rows(); ++k) {
            for (Eigen::Index j = 0; j < E_tags.cols(); ++j) {
                if (E_tags.coeff(k, j) == 0) continue;
                out.features.edges.push_back({{vertex(E(k, 0)), vertex(E(k, 1))}});
                out.features.edge_input.push_back(int(j));
                out.features_placed.edge_tiling.push_back(
                    {std::array<size_t, 2>{{size_t(E(k, 0)), size_t(E(k, 1))}}});
            }
        }
    }
    if (has_lower && type == CellType::Triangle) {
        // The edge block of a triangle mesh: tagged curves, each label an edge tag, as the curve
        // inputs give them (read_curves()). Its rows labelled EnvelopeSurface are the envelope,
        // and so is a block without tags, as a lower physical group was on the .msh route. Unlike
        // a face label in 3D, a label may also name triangles: triwild names an input's region
        // (its winding number) and its curve alike, and the mesh keeps the edge tags' names apart
        // (SimWildMeshTri::m_edge_tag_names). Until 2026-11 every row was the envelope, so curves
        // came back from a round trip as one envelope, no longer tracked.
        const auto& edges = lower->second;
        if (!edges.attributes.count("tags")) {
            std::vector<Eigen::Index> rows(edges.connectivity.rows());
            for (size_t k = 0; k < rows.size(); ++k) rows[k] = Eigen::Index(k);
            envelope_from(edges, rows);
        } else {
            const LowerTags et = lower_tags(edges, "edge");
            out.face_tag_names = et.names;
            if (!et.envelope_rows.empty()) envelope_from(edges, et.envelope_rows);
            place_tagged(edges, et, out.F_tagged, out.F_tags, "edge", &out.F_orientation);
        }
    }
    // The point block (io::read_point_tags()): one input point per row and label, anchored where
    // it is and written back under its label (InputData::input_point_labels). Until 2026-11 a
    // tagged mesh had none, and a point block was refused.
    {
        const io::PointTags points = io::read_point_tags(mesh, "tagged mesh");
        out.point_names = points.names;
        for (size_t k = 0; k < points.rows.size(); ++k) {
            const int v = remap[size_t(points.rows[k])];
            if (v < 0)
                throw std::runtime_error(
                    std::string("A tagged point has a vertex no ") +
                    (dim == 3 ? "tet" : "triangle") + " has");
            out.input_point_labels.push_back(points.labels[k]);
            if (dim == 3) {
                out.features.points.emplace_back(
                    out.V_input(v, 0),
                    out.V_input(v, 1),
                    out.V_input(v, 2));
                out.features_placed.point_vertex.push_back(int64_t(v));
            } else {
                out.input_point_vids.push_back(size_t(v));
            }
        }
    }
    if (envelope && !io::is_labelled_envelope(*envelope, dim == 3)) {
        envelope->validate();
        std::set<std::string> dropped_envelope =
            io::ComponentIO::dropped_fields(envelope->vertex_attributes, {});
        const auto t = type == CellType::Tetrahedron ? CellType::Triangle : CellType::Edge;
        for (const auto& [ct, c] : envelope->cells) {
            if (ct != t) throw std::runtime_error("Incompatible envelope topology");
            dropped_envelope.merge(io::ComponentIO::dropped_fields(c.attributes, {}));
        }
        io::ComponentIO::log_dropped("envelope", dropped_envelope);
        out.V_envelope = envelope->V.leftCols(type == CellType::Tetrahedron ? 3 : 2);
        out.F_envelope = io::ComponentIO::indices(envelope->cell(t).connectivity);
        out.envelope_name = "EnvelopeSurface";
    } else if (envelope) {
        // A labelled reference (io::append_envelope_block()): its triangles (2D: segments) and,
        // in 3D, feature curves, each row with its labels, which name the mesh's tags, and its
        // points, each with its labels, which name the mesh's points. Matched to the mesh by name,
        // after the mesh's own labels are read above (io::read_labelled_envelope(), which
        // tetwild's and triwild's tagged routes read their `envelope` with too).
        // The mesh's bits named `name`: a face tag's (2D: an edge tag's), a region's after them.
        // In 2D a curve and a region may share a name, as triwild names them, and the segments
        // then hold both: the curve is the region's boundary.
        const auto labels_named = [&](const std::string& name) {
            LabelIds bits;
            const size_t F = out.face_tag_names.size();
            for (size_t i = 0; i < F && i < max_labels; ++i)
                if (out.face_tag_names[i] == name) bits.insert(LabelId(i));
            for (size_t j = 0; j < out.tag_names.size(); ++j)
                if (out.tag_names[j] == name && F + j < max_labels) bits.insert(LabelId(F + j));
            return bits;
        };
        io::LabelledReference reference = io::read_labelled_envelope(
            *envelope,
            dim,
            labels_named,
            out.feature_edge_names,
            out.point_names);
        out.V_envelope = std::move(reference.V);
        out.F_envelope = std::move(reference.F);
        out.F_envelope_labels = std::move(reference.F_labels);
        out.envelope_name = "EnvelopeSurface";
        // The feature curves of the labels the mesh's feature curves have (feature_edge_names),
        // one input edge per edge and label, as the mesh's own are read above.
        out.reference_curves = std::move(reference.curves);
        out.reference_points = std::move(reference.P);
        out.reference_point_labels = std::move(reference.P_labels);
        out.envelope_reference = *envelope;
    }
    return out;
}

} // namespace wmtk::components::simwild