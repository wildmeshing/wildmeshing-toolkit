#include "rod_tet_remeshing.hpp"
#include "common.hpp"
#include "rod_tet_backend.hpp"

#include <cmath>
#include <limits>
#include <queue>

namespace wmtk::components::prismatic_mesh {

RodTetRemeshingOptions RodTetRemeshingOptions::from_json(const nlohmann::json& j)
{
    if (!j.is_object()) throw std::invalid_argument("Rod tet remeshing options must be an object.");
    RodTetRemeshingOptions result;
#define ROD_TET_OPTION(name) \
    if (j.contains(#name)) j.at(#name).get_to(result.name)
    ROD_TET_OPTION(enabled);
    ROD_TET_OPTION(topology_enabled);
    ROD_TET_OPTION(preserve_offset_surface);
    ROD_TET_OPTION(radius_weight);
    ROD_TET_OPTION(face_fitting);
    ROD_TET_OPTION(face_distance_tolerance_ratio);
    ROD_TET_OPTION(bad_quality_threshold);
    ROD_TET_OPTION(target_length_ratio);
    ROD_TET_OPTION(background_rings);
    ROD_TET_OPTION(passes);
    ROD_TET_OPTION(smoothing_sweeps);
    ROD_TET_OPTION(surface_tolerance_ratio);
    ROD_TET_OPTION(time_limit);
#undef ROD_TET_OPTION
    if (j.contains("split_budget")) {
        const auto budget = j.at("split_budget").get<int64_t>();
        if (budget < 0) throw std::invalid_argument("Negative rod tet remeshing split budget.");
        result.split_budget = size_t(budget);
    }
    if (j.contains("split_batch_size")) {
        const auto batch = j.at("split_batch_size").get<int64_t>();
        if (batch <= 0) throw std::invalid_argument("Nonpositive rod tet split batch size.");
        result.split_batch_size = size_t(batch);
    }
    result.validate();
    return result;
}

nlohmann::json RodTetRemeshingOptions::json() const
{
    return {
        {"enabled", enabled},
        {"topology_enabled", topology_enabled},
        {"preserve_offset_surface", preserve_offset_surface},
        {"radius_weight", radius_weight},
        {"face_fitting", face_fitting},
        {"face_distance_tolerance_ratio", face_distance_tolerance_ratio},
        {"bad_quality_threshold", bad_quality_threshold},
        {"target_length_ratio", target_length_ratio},
        {"background_rings", background_rings},
        {"passes", passes},
        {"smoothing_sweeps", smoothing_sweeps},
        {"split_budget", split_budget},
        {"split_batch_size", split_batch_size},
        {"surface_tolerance_ratio", surface_tolerance_ratio},
        {"time_limit", time_limit}};
}

void RodTetRemeshingOptions::validate() const
{
    if (!std::isfinite(radius_weight) || radius_weight <= 0 ||
        !std::isfinite(face_distance_tolerance_ratio) || face_distance_tolerance_ratio <= 0 ||
        !std::isfinite(bad_quality_threshold) || bad_quality_threshold <= 3 ||
        !std::isfinite(target_length_ratio) || target_length_ratio <= 0 || background_rings < 1 ||
        background_rings > 10 || passes < 0 || passes > 100 || smoothing_sweeps < 0 ||
        smoothing_sweeps > 100 || split_batch_size == 0 ||
        !std::isfinite(surface_tolerance_ratio) || surface_tolerance_ratio <= 0 ||
        !std::isfinite(time_limit) || time_limit <= 0)
        throw std::invalid_argument("Invalid rod tet remeshing options.");
}

namespace quality {
namespace {

Mesh native_mesh(const ImprovedHybridMesh& source)
{
    Mesh result;
    for (Eigen::Index i = 0; i < source.vertices.rows(); ++i) {
        const V point = source.vertices.row(i);
        if (!point.allFinite()) throw std::runtime_error("rod_tet_nonfinite_vertex");
        result.p.push_back(point);
    }
    for (const auto& c : source.cells) {
        Cell cell{
            c.type == HybridCellType::Tetrahedron ? 4
            : c.type == HybridCellType::Prism     ? 6
                                                  : 7,
            c.region,
            c.vertices};
        if (cell.type == 6) {
            std::swap(cell.v[1], cell.v[2]);
            std::swap(cell.v[4], cell.v[5]);
        }
        if (!std::isfinite(native::quality(result.p, cell)))
            throw std::runtime_error("rod_tet_nonpositive_native_cell");
        result.cells.push_back(std::move(cell));
    }
    result.rebuild();
    return result;
}

struct RodSurface
{
    std::vector<Eigen::Vector3i> triangles;
    std::vector<uint8_t> joints;
};

RodSurface rod_surface(
    const Mesh& mesh,
    const Faces& faces,
    const std::vector<int>& rod_regions,
    const std::vector<int>& joint_regions,
    const std::vector<uint8_t>* changing_cells = nullptr)
{
    RodSurface result;
    for (const auto& [key, face] : faces) {
        if (changing_cells && face.b != size_t(-1) && (*changing_cells)[face.a] &&
            (*changing_cells)[face.b])
            continue;
        size_t owner = size_t(-1);
        if (mesh.cells[face.a].region == 2 && rod_regions[face.a] > 0 &&
            (face.b == size_t(-1) || mesh.cells[face.b].region != 2))
            owner = face.a;
        else if (
            face.b != size_t(-1) && mesh.cells[face.b].region == 2 && rod_regions[face.b] > 0 &&
            mesh.cells[face.a].region != 2)
            owner = face.b;
        if (owner == size_t(-1)) continue;
        for (size_t j = 1; j + 1 < face.v.size(); ++j) {
            result.triangles.emplace_back(int(face.v[0]), int(face.v[j]), int(face.v[j + 1]));
            result.joints.push_back(joint_regions[owner] != 0 || rod_regions[owner] == 3);
        }
    }
    return result;
}

std::vector<double> boundary_sizing(
    const std::vector<V>& points,
    const std::vector<Tet>& cells,
    const std::set<Edge>& protected_edges,
    double length)
{
    std::set<Edge> edges;
    for (const auto& cell : cells)
        for (int a = 0; a < 4; ++a)
            for (int b = a + 1; b < 4; ++b) edges.insert(native::edge(cell[a], cell[b]));
    std::vector<double> sizes(points.size(), length);
    std::vector<std::vector<std::pair<size_t, double>>> neighbors(points.size());
    for (const auto& e : edges) {
        const double distance = (points[e[0]] - points[e[1]]).norm();
        neighbors[e[0]].push_back({e[1], distance});
        neighbors[e[1]].push_back({e[0], distance});
        if (protected_edges.count(e))
            for (size_t v : e) sizes[v] = std::max(sizes[v], distance / 1.5);
    }
    // Match the split threshold of immutable edges and grade toward the requested
    // interior size, |h_i-h_j| <= edge length. No input coordinates are adjusted.
    std::priority_queue<std::pair<double, size_t>> queue;
    for (size_t v = 0; v < sizes.size(); ++v) queue.push({sizes[v], v});
    while (!queue.empty()) {
        const auto [size, v] = queue.top();
        queue.pop();
        if (size < sizes[v] - 1e-14) continue;
        for (const auto& [u, distance] : neighbors[v])
            if (sizes[v] - distance > sizes[u] + 1e-14) {
                sizes[u] = sizes[v] - distance;
                queue.push({sizes[u], u});
            }
    }
    for (double& size : sizes) size /= length;
    return sizes;
}

bool better(const TaggedTetPatch::Snapshot& a, const TaggedTetPatch::Snapshot& b)
{
    if (a.quality["over_target"].get<size_t>() > b.quality["over_target"].get<size_t>())
        return false;
    const double x = a.quality["maximum_AMIPS"], y = b.quality["maximum_AMIPS"];
    const double tolerance = 1e-10 * std::max(1., y);
    return x < y - tolerance ||
           (std::abs(x - y) <= tolerance && (a.cells.size() < b.cells.size() ||
                                             a.quality["average_AMIPS"].get<double>() <
                                                 b.quality["average_AMIPS"].get<double>() - 1e-10));
}

} // namespace

nlohmann::json remesh_rod_tet_regions(
    ImprovedHybridMesh& output,
    double radius,
    const RodTetRemeshingOptions& options,
    const std::set<size_t>& joint_vertices,
    const std::vector<std::array<Vector3d, 2>>& centerline)
{
    options.validate();
    Json report{{"configuration", options.json()}, {"applied", false}};
    if (!options.enabled || options.passes == 0) {
        report["status"] = "disabled";
        return report;
    }
    const size_t nc = output.cells.size(), nv = output.vertices.rows();
    if (!nc || !nv || output.construction_regions.size() != nc || output.rod_regions.size() != nc) {
        report["status"] = "no_rod_metadata";
        return report;
    }
    Deadline deadline(options.time_limit);
    try {
        auto source = native_mesh(output);
        std::vector<uint8_t> rod(nc), eligible(nc), selected(nc, false);
        std::queue<size_t> queue;
        size_t seeds = 0, background = 0;
        for (size_t i = 0; i < nc; ++i) {
            const auto& c = source.cells[i];
            rod[i] = c.type == 4 && c.region == 2 && output.construction_regions[i] == 2 &&
                     output.rod_regions[i] > 0;
            eligible[i] = rod[i] || (c.type == 4 && c.region == 3);
            background += c.type == 4 && c.region == 3;
            if (rod[i] && c.energy > options.bad_quality_threshold) {
                ++seeds;
            }
            if (rod[i] &&
                (!options.preserve_offset_surface || c.energy > options.bad_quality_threshold)) {
                selected[i] = true;
                queue.push(i);
            }
        }
        report["seed_tets"] = seeds;
        if (queue.empty() || !background) {
            report["status"] = !background                       ? "requires_background_tets"
                               : options.preserve_offset_surface ? "no_bad_rod_tets"
                                                                 : "no_rod_tets";
            return report;
        }
        if (!(radius > 0) || !std::isfinite(radius))
            throw std::runtime_error("rod_tet_invalid_radius");
        const auto faces = faces_of(source.cells);
        if (output.joint_one_ring.size() != nc)
            throw std::runtime_error("rod_tet_incomplete_metadata");
        const auto reference_front =
            rod_surface(source, faces, output.rod_regions, output.joint_one_ring);
        const auto geometry = std::make_shared<RodTetGeometry>(
            source.p,
            reference_front.triangles,
            reference_front.joints,
            radius,
            radius * options.surface_tolerance_ratio,
            centerline,
            !options.preserve_offset_surface,
            options.radius_weight,
            options.face_fitting,
            options.face_distance_tolerance_ratio);
        report["geometry_reference"] = {
            {"surface_tolerance", geometry->tolerance},
            {"surface_tolerance_ratio", options.surface_tolerance_ratio},
            {"reference_triangles", reference_front.triangles.size()},
            {"radius_constraint_available", !centerline.empty()},
            {"radius_policy",
             "ordinary faces: error may not exceed the reference error or tolerance"},
            {"joint_policy", "immutable original offset surface envelope"},
            {"reference_reused_across_batches", true}};
        if (geometry->radius_driven)
            report["geometry_reference"] = {
                {"mode", "radius"},
                {"radius", radius},
                {"radius_weight", options.radius_weight},
                {"face_fitting", geometry->face_fitting},
                {"face_distance_tolerance_ratio", options.face_distance_tolerance_ratio},
                {"radius_field", "distance_to_embedded_centerline_capsule_union"},
                {"hard_radius_limit", geometry->radius_limit},
                {"old_surface_projection", false},
                {"old_surface_envelope", false},
                {"reverse_surface_coverage_required", false}};
        const auto topology0 = topology(source, faces);
        const double volume0 = native::volume(source);
        std::vector<std::vector<size_t>> adjacency(nc);
        for (const auto& [key, f] : faces)
            if (f.b != size_t(-1) && rod[f.a] && rod[f.b]) {
                adjacency[f.a].push_back(f.b);
                adjacency[f.b].push_back(f.a);
            }
        while (!queue.empty()) {
            const size_t i = queue.front();
            queue.pop();
            for (size_t j : adjacency[i])
                if (!selected[j]) {
                    selected[j] = true;
                    queue.push(j);
                }
        }
        // Keep the fixed cut outside the requested fine BG neighborhood.
        const int transition_rings = geometry->radius_driven ? 2 : 0;
        for (int ring = 0; ring < options.background_rings + transition_rings; ++ring) {
            std::vector<uint8_t> vertices(nv, false);
            for (size_t i = 0; i < nc; ++i)
                if (selected[i])
                    for (size_t v : source.cells[i].v) vertices[v] = true;
            for (size_t i = 0; i < nc; ++i)
                if (eligible[i] &&
                    std::any_of(source.cells[i].v.begin(), source.cells[i].v.end(), [&](size_t v) {
                        return vertices[v];
                    }))
                    selected[i] = true;
        }
        std::vector<Cell> patch;
        size_t rod_tets = 0, background_tets = 0;
        std::vector<uint8_t> used(nv, false), pinned(nv, false);
        for (size_t i = 0; i < nc; ++i) {
            const auto& c = source.cells[i];
            if (selected[i]) {
                patch.push_back(c);
                rod_tets += c.region == 2;
                background_tets += c.region == 3;
                for (size_t v : c.v) used[v] = true;
            }
            // Completed shell cells and all native cells retain their geometry and connectivity.
            if (c.type != 4 || output.construction_regions[i] == 1)
                for (size_t v : c.v) pinned[v] = true;
        }
        if (output.vertex_tags.size() != nv || output.correspondence.size() != nv ||
            output.source_vertex_ids.size() != nv || output.target_heights.size() != nv ||
            output.reference_base.rows() != Eigen::Index(nv) ||
            output.reference_normals.rows() != Eigen::Index(nv) ||
            output.original_vertex_rows.size() != nv || output.target_edge_lengths.size() != nv ||
            output.joint_one_ring.size() != nc)
            throw std::runtime_error("rod_tet_incomplete_metadata");
        for (size_t v = 0; v < nv; ++v)
            pinned[v] |= output.vertex_tags[v] == 1 || (!output.open_boundary_side.empty() &&
                                                        output.open_boundary_side.at(v) != 0);
        const auto boundary0 = cell_boundary(patch);
        for (const auto& [key, face] : boundary0)
            for (size_t v : face) pinned[v] = true;
        std::vector<size_t> ids, local(nv, size_t(-1));
        std::vector<V> points;
        std::vector<uint8_t> fixed;
        for (size_t v = 0; v < nv; ++v)
            if (used[v]) {
                local[v] = ids.size();
                ids.push_back(v);
                points.push_back(source.p[v]);
                fixed.push_back(pinned[v]);
            }
        std::vector<Tet> tets;
        std::vector<int> regions;
        std::set<Edge> feature_edges, protected_edges;
        for (const auto& c : patch) {
            Tet cell;
            for (int j = 0; j < 4; ++j) cell[j] = local[c.v[j]];
            tets.push_back(cell);
            regions.push_back(c.region);
            for (int a = 0; a < 4; ++a)
                for (int b = a + 1; b < 4; ++b)
                    if (output.vertex_tags[c.v[a]] == 1 && output.vertex_tags[c.v[b]] == 1)
                        feature_edges.insert(native::edge(cell[a], cell[b]));
        }
        protected_edges = feature_edges;
        for (const auto& [key, face] : boundary0)
            for (int j = 0; j < 3; ++j)
                protected_edges.insert(native::edge(local[face[j]], local[face[(j + 1) % 3]]));
        const double length = radius * options.target_length_ratio;
        if (!(length > 0) || !std::isfinite(length))
            throw std::runtime_error("rod_tet_invalid_target_length");
        const auto sizing = boundary_sizing(points, tets, protected_edges, length);
        report["selected_rod_tets"] = rod_tets;
        report["selected_background_tets"] = background_tets;
        report["background_sizing_rings"] = options.background_rings;
        report["background_transition_rings"] = transition_rings;
        report["target_length"] = length;
        report["target_length_range"] = {
            length * *std::min_element(sizing.begin(), sizing.end()),
            length * *std::max_element(sizing.begin(), sizing.end())};
        report["boundary_size_transition"] = true;
        report["rod_background_interface_fixed"] = false;
        report["rod_background_neighborhood"] = {
            {"enabled", geometry->radius_driven},
            {"smoothing_order", "BG interiors, shared interface, rod interiors"},
            {"smoothing_energy", "all incident rod and BG tets plus interface radius penalty"},
            {"split_priority", "bad rod and adjacent BG cells before global length queue"},
            {"outer_patch_boundary_fixed", true}};
        const auto fixed_front =
            rod_surface(source, faces, output.rod_regions, output.joint_one_ring, &selected);
        const auto covers_reference = [&](const TaggedTetPatch::Snapshot& snapshot) {
            auto positions = source.p;
            std::vector<size_t> global(snapshot.points.size());
            for (size_t i = 0; i < snapshot.points.size(); ++i) {
                if (snapshot.original[i] >= 0) {
                    global[i] = ids.at(size_t(snapshot.original[i]));
                    positions[global[i]] = snapshot.points[i];
                } else {
                    global[i] = positions.size();
                    positions.push_back(snapshot.points[i]);
                }
            }
            auto triangles = fixed_front.triangles;
            for (const auto& t : snapshot.interface_triangles)
                triangles.emplace_back(int(global[t[0]]), int(global[t[1]]), int(global[t[2]]));
            if (!geometry->radius_driven) return geometry->covers_reference(positions, triangles);
            Mesh proposed;
            proposed.p = std::move(positions);
            for (size_t i = 0; i < nc; ++i)
                if (!selected[i]) proposed.cells.push_back(source.cells[i]);
            for (size_t i = 0; i < snapshot.cells.size(); ++i) {
                std::vector<size_t> vertices;
                for (size_t v : snapshot.cells[i]) vertices.push_back(global[v]);
                proposed.cells.push_back({4, snapshot.regions[i], vertices});
            }
            return topology(proposed, faces_of(proposed.cells)) == topology0;
        };
        logger().info(
            "Rod tet remeshing: {} bad seeds, {} rod + {} background tets, target length {}",
            seeds,
            rod_tets,
            background_tets,
            length);
        wmtk::OptimizerParameters params;
        params.l = length;
        params.l_min = length / 1000;
        V lo = points.front(), hi = lo;
        for (const auto& p : points) {
            lo = lo.cwiseMin(p);
            hi = hi.cwiseMax(p);
        }
        params.diag_l = (hi - lo).norm();
        params.splitting_l2 = std::pow(1.5 * length, 2);
        params.collapsing_l2 = std::pow(2 * length / 3, 2);
        params.stop_energy = 20;
        params.w_amips = 1;
        params.w_envelope = 0;
        params.skip_good_regions = false;
        params.preserve_topology = true;
        params.smoothing_mode = geometry->radius_driven ? "penalty" : "projected";
        const std::vector<Edge> features(feature_edges.begin(), feature_edges.end());
        auto backend = std::make_unique<TaggedTetPatch>(
            params,
            points,
            tets,
            fixed,
            features,
            regions,
            sizing,
            options.smoothing_sweeps > 0,
            std::vector<int64_t>{},
            geometry);
        backend->cancelled = [&] { return deadline.expired(); };
        backend->set_budget(0, [&] { return deadline.expired(); });
        if (geometry->radius_driven)
            report["initial_sizing_field"] = backend->prepare_quality_refinement(
                options.bad_quality_threshold,
                1,
                0,
                options.background_rings);
        auto best = backend->snapshot(options.bad_quality_threshold);
        report["target_length_range"] = {
            length * *std::min_element(best.sizing.begin(), best.sizing.end()),
            length * *std::max_element(best.sizing.begin(), best.sizing.end())};
        const auto initial = best.quality;
        std::string selected_phase = "initial";
        Json history = Json::array();
        Json attempts = Json::array();
        Json neighborhood_relaxations = Json::array();
        size_t spent_splits = 0;
        if (!covers_reference(best)) throw std::runtime_error("rod_tet_initial_surface_coverage");
        auto checkpoint = [&](const std::string& phase, bool relocation = false) {
            try {
                auto current = backend->snapshot(options.bad_quality_threshold);
                const bool valid_geometry = covers_reference(current);
                const bool improved =
                    geometry->radius_driven
                        ? current.quality["optimization_energy"].get<double>() <
                              best.quality["optimization_energy"].get<double>() -
                                  1e-12 * std::max(
                                              1.,
                                              best.quality["optimization_energy"].get<double>())
                    : relocation ? current.quality["average_AMIPS"].get<double>() <
                                           best.quality["average_AMIPS"].get<double>() &&
                                       current.quality["maximum_AMIPS"].get<double>() <=
                                           best.quality["maximum_AMIPS"].get<double>() * (1 + 1e-10)
                                 : better(current, best);
                const bool accepted = valid_geometry && improved;
                auto row = current.quality;
                row["phase"] = phase;
                row["accepted"] = accepted;
                row[geometry->radius_driven ? "material_topology_preserved"
                                            : "reverse_surface_coverage"] = valid_geometry;
                history.push_back(row);
                logger().info(
                    "Rod tet remeshing {}: max AMIPS {}, accepted {}",
                    phase,
                    row["maximum_AMIPS"].get<double>(),
                    accepted);
                if (accepted) {
                    best = std::move(current);
                    selected_phase = phase;
                }
                return accepted;
            } catch (const std::exception& e) {
                history.push_back({{"phase", phase}, {"accepted", false}, {"reason", e.what()}});
                return false;
            }
        };
        auto record_attempt = [&] {
            auto statistics = backend->operation_report();
            spent_splits += statistics["splits_committed"].get<size_t>();
            attempts.push_back(std::move(statistics));
        };
        for (int pass = 0;
             pass < options.passes && options.smoothing_sweeps > 0 && !deadline.expired() &&
             (geometry->radius_driven || best.quality["over_target"].get<size_t>() > 0);
             ++pass) {
            const size_t old_moves = backend->operation_report()["projected_gradient_accepted"];
            auto local = backend->relax_rod_background_neighborhoods(
                options.bad_quality_threshold,
                options.smoothing_sweeps);
            local["phase"] = "before_relocation_" + std::to_string(pass + 1);
            neighborhood_relaxations.push_back(std::move(local));
            backend->relocate_projected(options.bad_quality_threshold, options.smoothing_sweeps);
            const bool accepted = checkpoint(
                (geometry->radius_driven ? "radius_relocation_" : "projected_relocation_") +
                    std::to_string(pass + 1),
                true);
            if (!accepted ||
                backend->operation_report()["projected_gradient_accepted"].get<size_t>() ==
                    old_moves)
                break;
        }
        report[geometry->radius_driven ? "radius_relocation" : "projected_relocation"] = {
            {"quality", best.quality},
            {"attempts", backend->operation_report()["projected_gradient_attempts"]},
            {"accepted_moves", backend->operation_report()["projected_gradient_accepted"]},
            {"connectivity_unchanged", true}};
        report["rod_background_neighborhood"]["initial_relaxations"] =
            std::move(neighborhood_relaxations);
        record_attempt();
        const auto restore_best = [&] {
            backend = std::make_unique<TaggedTetPatch>(
                params,
                best.points,
                best.cells,
                best.fixed,
                best.features,
                best.regions,
                best.sizing,
                options.smoothing_sweeps > 0,
                best.original,
                geometry);
            backend->cancelled = [&] { return deadline.expired(); };
            backend->set_budget(0, [&] { return deadline.expired(); });
        };
        restore_best();
        if (options.topology_enabled && !deadline.expired()) {
            backend->local_operations({0, 1, 1, 0}, false);
            checkpoint("warmup");
            record_attempt();
        }
        if (options.topology_enabled && options.smoothing_sweeps > 0 && !deadline.expired()) {
            restore_best();
            backend->local_operations({0, 0, 0, options.smoothing_sweeps});
            checkpoint("warmup_smoothing");
            record_attempt();
        }
        Json trials = Json::array();
        for (int pass = 0;
             options.topology_enabled && pass < options.passes && !deadline.expired() &&
             (geometry->radius_driven || best.quality["over_target"].get<size_t>() > 0) &&
             spent_splits < options.split_budget;
             ++pass) {
            // Rebuild from the best complete state, composing source rows through
            // every restore. Rejected trials spend budget but never seed the next.
            backend = std::make_unique<TaggedTetPatch>(
                params,
                best.points,
                best.cells,
                best.fixed,
                best.features,
                best.regions,
                best.sizing,
                options.smoothing_sweeps > 0,
                best.original,
                geometry);
            backend->cancelled = [&] { return deadline.expired(); };
            const size_t batch =
                std::min(options.split_batch_size, options.split_budget - spent_splits);
            backend->set_budget(batch, [&] { return deadline.expired(); });
            auto trial = backend->prepare_quality_refinement(
                options.bad_quality_threshold,
                std::min(1 + pass / 2, 3),
                pass,
                options.background_rings);
            trial["phase"] = "pass_" + std::to_string(pass + 1);
            trial["split_budget"] = batch;
            trial["priority_neighborhood_splits"] = backend->split_bad_rod_background_neighborhoods(
                options.bad_quality_threshold,
                geometry->radius_driven ? (batch + 1) / 2 : batch);
            trial["sizing_neighborhood_splits"] =
                backend->split_sizing_neighborhood(backend->remaining_split_budget());
            trial["neighborhood_before_remeshing"] = backend->relax_rod_background_neighborhoods(
                options.bad_quality_threshold,
                options.smoothing_sweeps);
            backend->local_operations({1, 1, 1, options.smoothing_sweeps});
            trial["neighborhood_after_remeshing"] = backend->relax_rod_background_neighborhoods(
                options.bad_quality_threshold,
                options.smoothing_sweeps);
            const bool accepted = checkpoint(trial["phase"].get<std::string>());
            trial["accepted"] = accepted;
            trial["restored_best_after_rejection"] = !accepted;
            record_attempt();
            trial["splits_used"] = attempts.back()["splits_committed"];
            trials.push_back(std::move(trial));
        }
        report["initial"] = initial;
        report["history"] = std::move(history);
        Json counts = Json::object(), samples = Json::array();
        size_t surface_swaps = 0, region_rejects = 0;
        for (const auto& attempt : attempts) {
            for (const auto& [kind, count] : attempt["accepted_topology_operations"].items())
                counts[kind] = counts.value(kind, size_t(0)) + count.get<size_t>();
            for (const auto& sample : attempt["samples"]) samples.push_back(sample);
            surface_swaps += attempt["surface_swaps_accepted"].get<size_t>();
            region_rejects += attempt["rejected_region_tag_invariants"].get<size_t>();
        }
        report["backend"] = {
            {"backend", "TetOptimizerMesh::local_operations, checkpointed local refinement"},
            {"accepted_topology_operations", std::move(counts)},
            {"splits_committed", spent_splits},
            {"split_generation_budget", options.split_budget},
            {"surface_swaps_accepted", surface_swaps},
            {"rejected_region_tag_invariants", region_rejects},
            {"final", best.quality},
            {"samples", std::move(samples)},
            {"attempts", std::move(attempts)},
            {"counts_include_rejected_trials", true},
            {"boundary_vertices_and_faces_fixed_by_policy", true}};
        report["trials"] = std::move(trials);
        report["selected_checkpoint"] = selected_phase;
        report["final_patch_quality"] = best.quality;
        report["timed_out"] = deadline.expired();
        report["split_budget_exhausted"] = spent_splits >= options.split_budget;
        report["quality_target_reached"] = best.quality["over_target"].get<size_t>() == 0;
        report["face_distance_target_reached"] =
            !geometry->face_fitting || best.quality["face_over_tolerance"].get<size_t>() == 0;
        report["target_reached"] = report["quality_target_reached"].get<bool>() &&
                                   report["face_distance_target_reached"].get<bool>();
        report["remaining_bad_rod_tets"] = best.quality["rod_over_target"];
        report["stop_reason"] = report["target_reached"].get<bool>() ? "quality_target_reached"
                                : deadline.expired()                 ? "time_limit"
                                : !options.topology_enabled          ? "relocation_sweeps_exhausted"
                                : spent_splits >= options.split_budget ? "split_budget"
                                                                       : "passes_exhausted";
        if (selected_phase == "initial") {
            report["status"] = "no_improving_checkpoint";
            report["seconds"] = deadline.seconds();
            return report;
        }
        ImprovedHybridMesh candidate = output;
        std::vector<size_t> map(best.points.size());
        const size_t inserted = std::count(best.original.begin(), best.original.end(), int64_t(-1));
        const size_t final_nv = nv + inserted;
        candidate.vertices.conservativeResize(final_nv, 3);
        candidate.reference_base.conservativeResize(final_nv, 3);
        candidate.reference_normals.conservativeResize(final_nv, 3);
        candidate.open_boundary_target.conservativeResize(final_nv, 3);
        candidate.vertex_tags.resize(final_nv, 0);
        candidate.correspondence.resize(final_nv, -1);
        candidate.original_vertex_rows.resize(final_nv, -1);
        candidate.target_heights.resize(final_nv, 0);
        candidate.target_edge_lengths.resize(final_nv, length);
        candidate.open_boundary_side.resize(final_nv, 0);
        candidate.open_boundary_error.resize(final_nv, 0);
        candidate.source_vertex_ids.resize(final_nv);
        int64_t next_id = 0;
        for (int64_t id : output.source_vertex_ids) {
            if (id == std::numeric_limits<int64_t>::max())
                throw std::overflow_error("Rod tet vertex ID overflow.");
            next_id = std::max(next_id, id + 1);
        }
        size_t next_vertex = nv;
        for (size_t i = 0; i < best.points.size(); ++i) {
            if (best.original[i] >= 0) {
                map[i] = ids.at(size_t(best.original[i]));
                if (pinned[map[i]] && best.points[i] != source.p[map[i]])
                    throw std::runtime_error("rod_tet_fixed_vertex_moved");
            } else {
                if (next_id == std::numeric_limits<int64_t>::max())
                    throw std::overflow_error("Rod tet vertex ID overflow.");
                map[i] = next_vertex++;
                candidate.source_vertex_ids[map[i]] = next_id++;
                candidate.reference_base.row(map[i]) = best.points[i];
                candidate.reference_normals.row(map[i]).setZero();
                candidate.open_boundary_target.row(map[i]) = best.points[i];
            }
            candidate.vertices.row(map[i]) = best.points[i];
            candidate.target_edge_lengths[map[i]] = length * best.sizing[i];
        }
        std::vector<Cell> proposed;
        std::set<Edge> remaining_edges;
        std::vector<uint8_t> vertex_regions(final_nv, 0);
        for (size_t i = 0; i < best.cells.size(); ++i) {
            const auto& cell = best.cells[i];
            std::vector<size_t> vertices;
            for (size_t v : cell) vertices.push_back(map[v]);
            const int region = best.regions[i];
            proposed.push_back({4, region, vertices});
            for (size_t v : vertices) vertex_regions[v] |= region == 2 ? 1 : 2;
            for (int a = 0; a < 4; ++a)
                for (int b = a + 1; b < 4; ++b)
                    remaining_edges.insert(native::edge(vertices[a], vertices[b]));
        }
        if (cell_boundary(proposed) != boundary0)
            throw std::runtime_error("rod_tet_cut_boundary_changed");
        for (const auto& e : feature_edges)
            if (!remaining_edges.count(native::edge(ids[e[0]], ids[e[1]])))
                throw std::runtime_error("rod_tet_input_edge_removed");
        for (size_t v : map)
            if (v >= nv || !pinned[v]) candidate.vertex_tags[v] = vertex_regions[v] == 3 ? 2 : 0;
        std::map<Tet, size_t> originals;
        for (size_t i = 0; i < nc; ++i)
            if (selected[i]) {
                Tet key;
                std::copy_n(source.cells[i].v.begin(), 4, key.begin());
                std::sort(key.begin(), key.end());
                originals[key] = i;
            }
        candidate.cells.clear();
        candidate.construction_regions.clear();
        candidate.rod_regions.clear();
        candidate.joint_one_ring.clear();
        auto append = [&](ImprovedHybridCell cell, int construction, int rod_region, int joint) {
            candidate.cells.push_back(std::move(cell));
            candidate.construction_regions.push_back(construction);
            candidate.rod_regions.push_back(rod_region);
            candidate.joint_one_ring.push_back(joint);
        };
        for (size_t i = 0; i < nc; ++i)
            if (!selected[i])
                append(
                    output.cells[i],
                    output.construction_regions[i],
                    output.rod_regions[i],
                    output.joint_one_ring[i]);
        for (const auto& c : proposed) {
            Tet key;
            std::copy_n(c.v.begin(), 4, key.begin());
            std::sort(key.begin(), key.end());
            const auto original = originals.find(key);
            const bool joint = std::any_of(c.v.begin(), c.v.end(), [&](size_t v) {
                return joint_vertices.count(v);
            });
            if (original != originals.end()) {
                const size_t i = original->second;
                append(
                    {HybridCellType::Tetrahedron, c.v, c.region, 0},
                    output.construction_regions[i],
                    output.rod_regions[i],
                    output.joint_one_ring[i]);
            } else {
                append(
                    {HybridCellType::Tetrahedron, c.v, c.region, 0},
                    c.region == 2 ? 2 : 0,
                    c.region == 2 ? joint ? 3 : 2 : 0,
                    joint ? 1 : 0);
            }
        }
        auto final = native_mesh(candidate);
        const auto final_faces = faces_of(final.cells);
        if (topology(final, final_faces) != topology0)
            throw std::runtime_error("rod_tet_material_topology_changed");
        const auto final_front =
            rod_surface(final, final_faces, candidate.rod_regions, candidate.joint_one_ring);
        double maximum_surface_vertex_distance = 0;
        for (const auto& f : final_front.triangles) {
            const RodTetGeometry::Triangle tri{final.p[f[0]], final.p[f[1]], final.p[f[2]]};
            if (!geometry->triangle_allowed(tri))
                throw std::runtime_error("rod_tet_final_surface_outside_geometry_bound");
            if (!geometry->radius_driven)
                for (const auto& p : tri)
                    maximum_surface_vertex_distance = std::max(
                        maximum_surface_vertex_distance,
                        std::sqrt(geometry->surface->squared_distance(p)));
        }
        if (!geometry->radius_driven && !geometry->covers_reference(final.p, final_front.triangles))
            throw std::runtime_error("rod_tet_final_surface_lost_reference_coverage");
        report["geometry_preservation"] = {
            {"forward_triangle_envelope", true},
            {"reverse_triangle_envelope", true},
            {"radius_constraint", !centerline.empty()},
            {"surface_tolerance", geometry->tolerance},
            {"maximum_surface_vertex_distance", maximum_surface_vertex_distance}};
        if (geometry->radius_driven)
            report["geometry_preservation"] = {
                {"mode", "radius"},
                {"old_surface_projection", false},
                {"old_surface_envelope", false},
                {"reverse_surface_coverage_required", false},
                {"radius_bound_passed", true},
                {"hard_radius_limit", geometry->radius_limit},
                {"radius_rms_relative_error_movable", best.quality["radius_rms_relative_error"]},
                {"radius_max_relative_error_movable", best.quality["radius_max_relative_error"]}};
        if (geometry->face_fitting)
            report["geometry_preservation"]["face_fitting"] = {
                {"scope", "remeshable rod/background triangular interfaces, including joints"},
                {"samples", "three edge midpoints and centroid"},
                {"relative_tolerance", geometry->face_distance_tolerance_ratio},
                {"rms_relative_error", best.quality["face_radius_rms_relative_error"]},
                {"maximum_relative_error", best.quality["face_radius_max_relative_error"]},
                {"faces_over_tolerance", best.quality["face_over_tolerance"]}};
        const double volume1 = native::volume(final);
        if (std::abs(volume1 - volume0) > 1e-9 * std::abs(volume0))
            throw std::runtime_error("rod_tet_domain_volume_changed");
        for (size_t v = 0; v < nv; ++v)
            if (pinned[v] && candidate.vertices.row(v) != output.vertices.row(v))
                throw std::runtime_error("rod_tet_protected_geometry_changed");
        for (size_t i = 0; i < candidate.cells.size(); ++i)
            candidate.cells[i].amips = final.cells[i].energy;
        candidate.report["final_quality"] = quality(final);
        candidate.report["final_domain_volume"] = volume1;
        candidate.report["final_material_topology"] = topology0;
        report["applied"] = true;
        report["status"] = "complete";
        report["output_patch_tets"] = proposed.size();
        report["inserted_vertices"] = inserted;
        report["final_quality"] = quality(final);
        report["input_and_native_interfaces_preserved"] = true;
        report["completed_shell_preserved"] = true;
        report["material_topology_preserved"] = true;
        report["domain_volume_relative_change"] = std::abs(volume1 - volume0) / std::abs(volume0);
        report["seconds"] = deadline.seconds();
        logger().info(
            "Rod tet remeshing: max AMIPS {} -> {}, selected {}, {} inserted vertices",
            initial["maximum_AMIPS"].get<double>(),
            best.quality["maximum_AMIPS"].get<double>(),
            selected_phase,
            inserted);
        output = std::move(candidate);
    } catch (const std::exception& e) {
        report["status"] = "rolled_back";
        report["reason"] = e.what();
        report["seconds"] = deadline.seconds();
        logger().warn("Rod tet remeshing retained the original mesh: {}", e.what());
    }
    return report;
}

} // namespace quality
} // namespace wmtk::components::prismatic_mesh
