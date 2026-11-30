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
    ROD_TET_OPTION(bad_quality_threshold);
    ROD_TET_OPTION(target_length_ratio);
    ROD_TET_OPTION(background_rings);
    ROD_TET_OPTION(passes);
    ROD_TET_OPTION(smoothing_sweeps);
    ROD_TET_OPTION(time_limit);
#undef ROD_TET_OPTION
    if (j.contains("split_budget")) {
        const auto budget = j.at("split_budget").get<int64_t>();
        if (budget < 0) throw std::invalid_argument("Negative rod tet remeshing split budget.");
        result.split_budget = size_t(budget);
    }
    result.validate();
    return result;
}

nlohmann::json RodTetRemeshingOptions::json() const
{
    return {
        {"enabled", enabled},
        {"bad_quality_threshold", bad_quality_threshold},
        {"target_length_ratio", target_length_ratio},
        {"background_rings", background_rings},
        {"passes", passes},
        {"smoothing_sweeps", smoothing_sweeps},
        {"split_budget", split_budget},
        {"time_limit", time_limit}};
}

void RodTetRemeshingOptions::validate() const
{
    if (!std::isfinite(bad_quality_threshold) || bad_quality_threshold <= 3 ||
        !std::isfinite(target_length_ratio) || target_length_ratio <= 0 || background_rings < 1 ||
        background_rings > 10 || passes < 0 || passes > 100 || smoothing_sweeps < 0 ||
        smoothing_sweeps > 100 || !std::isfinite(time_limit) || time_limit <= 0)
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
    if (a.quality["over_100"].get<size_t>() > b.quality["over_100"].get<size_t>()) return false;
    const double x = a.quality["maximum_AMIPS"], y = b.quality["maximum_AMIPS"];
    const double tolerance = 1e-10 * std::max(1., y);
    return x < y - tolerance || (std::abs(x - y) <= tolerance && a.cells.size() < b.cells.size());
}

} // namespace

nlohmann::json remesh_rod_tet_regions(
    ImprovedHybridMesh& output,
    double radius,
    const RodTetRemeshingOptions& options,
    const std::set<size_t>& joint_vertices)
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
                selected[i] = true;
                queue.push(i);
                ++seeds;
            }
        }
        report["seed_tets"] = seeds;
        if (!seeds || !background) {
            report["status"] = seeds ? "requires_background_tets" : "no_bad_rod_tets";
            return report;
        }
        if (!(radius > 0) || !std::isfinite(radius))
            throw std::runtime_error("rod_tet_invalid_radius");
        const auto faces = faces_of(source.cells);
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
        for (int ring = 0; ring < options.background_rings; ++ring) {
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
        report["target_length"] = length;
        report["target_length_range"] = {
            length * *std::min_element(sizing.begin(), sizing.end()),
            length * *std::max_element(sizing.begin(), sizing.end())};
        report["boundary_size_transition"] = true;
        report["rod_background_interface_fixed"] = false;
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
        const std::vector<Edge> features(feature_edges.begin(), feature_edges.end());
        TaggedTetPatch backend(
            params,
            points,
            tets,
            fixed,
            features,
            regions,
            sizing,
            options.smoothing_sweeps > 0);
        backend.cancelled = [&] { return deadline.expired(); };
        backend.set_budget(options.split_budget, [&] { return deadline.expired(); });
        auto best = backend.snapshot();
        const auto initial = best.quality;
        std::string selected_phase = "initial";
        Json history = Json::array();
        auto checkpoint = [&](const std::string& phase) {
            auto current = backend.snapshot();
            auto row = current.quality;
            row["phase"] = phase;
            history.push_back(row);
            logger().info(
                "Rod tet remeshing {}: max AMIPS {}, {} tets",
                phase,
                row["maximum_AMIPS"].get<double>(),
                current.cells.size());
            if (better(current, best)) {
                best = std::move(current);
                selected_phase = phase;
            }
        };
        if (!deadline.expired()) {
            backend.local_operations({0, 1, 1, 0}, false);
            checkpoint("warmup");
        }
        for (int pass = 0; pass < options.passes && !deadline.expired(); ++pass) {
            backend.local_operations({1, 1, 1, options.smoothing_sweeps});
            checkpoint("pass_" + std::to_string(pass + 1));
        }
        report["initial"] = initial;
        report["history"] = std::move(history);
        report["backend"] = backend.operation_report();
        report["selected_checkpoint"] = selected_phase;
        report["final_patch_quality"] = best.quality;
        report["timed_out"] = deadline.expired();
        report["split_budget_exhausted"] =
            report["backend"]["splits_committed"].get<size_t>() >= options.split_budget;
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
