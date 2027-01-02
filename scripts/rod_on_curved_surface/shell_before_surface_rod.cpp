// Native shell and ordinary free rods only. Curved-surface rods are reoriented later.
#include <fstream>
#include <iostream>
#include <wmtk/components/prismatic_mesh/junction_protection.hpp>
#include <wmtk/components/prismatic_mesh/prism_jacobian.hpp>
#include <wmtk/components/prismatic_mesh/rod_mesh.hpp>
#include <wmtk/io/mesh_io.hpp>
using namespace wmtk;
using namespace wmtk::components::prismatic_mesh;
int main(int argc, char** argv)
{
    try {
        if (argc != 2) throw std::runtime_error("usage: shell_before_surface_rod config.json");
        nlohmann::json cfg;
        std::ifstream(argv[1]) >> cfg;
        auto source = io::read_mesh(cfg.at("input").get<std::string>());
        auto input = load_prismatic_data(source);
        input.target_thickness_override = cfg.at("half_thickness");
        std::map<int64_t, size_t> source_rows;
        for (size_t v = 0; v < input.source_vertex_ids.size(); ++v)
            source_rows[input.source_vertex_ids[v]] = v;
        std::set<size_t> explicit_joints, regular_boundary;
        for (const auto& id : cfg.value("structural_joint_vids", nlohmann::json::array()))
            explicit_joints.insert(source_rows.at(id.get<int64_t>()));
        for (const auto& id : cfg.value("deferred_boundary_rod_vids", nlohmann::json::array()))
            regular_boundary.insert(source_rows.at(id.get<int64_t>()));
        initialize_junction_protection(input, explicit_joints, regular_boundary);
        RodOptions rod;
        rod.edge_based = false;
        rod.radius = cfg.at("radius");
        rod.iterations = 5;
        rod.position_iterations = 0;
        rod.position_smoothing_iterations = 0;
        rod.joint_smoothing_iterations = 0;
        preprocess_rod_mesh(input, rod);
        // Boundary rods remain structural curves during native open-rim
        // classification, although their prism construction is deferred.
        std::set<int64_t> deferred;
        for (const auto& id : cfg.value("deferred_boundary_rod_vids", nlohmann::json::array()))
            deferred.insert(id.get<int64_t>());
        for (size_t v = 0; v < input.source_vertex_ids.size(); ++v)
            if (deferred.count(input.source_vertex_ids[v]))
                input.rod_state->input_vertices.insert(v);
        OptimizationOptions options;
        options.iterations = 5;
        options.keep_background_mesh = true;
        prism_main(input, rod.thicknessratio, options);
        nlohmann::json fiber_report = {
            {"method",
             "same-parent collapse within each boundary vertex's two normal shell patches"},
            {"collapses", 0},
            {"operations", nlohmann::json::array()},
            {"edge_frames_used", false}};
        if (cfg.contains("boundary_vertex_frames")) {
            std::map<int64_t, Vector3d> normals;
            for (const auto& [key, f] : cfg["boundary_vertex_frames"].items()) {
                const auto n = f["normal"].get<std::array<double, 3>>();
                normals[std::stoll(key)] = Vector3d(n[0], n[1], n[2]).normalized();
            }
            evaluate_target_positions(input, rod.thicknessratio);
            input.rod_state->collapsing_regions = true;
            for (size_t step = 0; step < size_t(input.vertices.rows()); ++step) {
                std::map<std::pair<size_t, int>, std::set<size_t>> patches;
                for (const auto& c : prism_candidates_for_smoothing(input))
                    for (int j = 0; j < 3; ++j) {
                        const size_t parent = c.vertices[j], v = c.vertices[j + 3];
                        const auto it = normals.find(input.source_vertex_ids[parent]);
                        if (it == normals.end()) continue;
                        const Vector3d q =
                            Vector3d(input.vertices.row(v)) - Vector3d(input.vertices.row(parent));
                        const double side = q.dot(it->second);
                        if (std::abs(side) > 1e-12) patches[{parent, side > 0 ? 1 : -1}].insert(v);
                    }
                bool changed = false;
                for (const auto& [key, vertices] : patches) {
                    if (vertices.size() < 2) continue;
                    std::vector<std::pair<size_t, size_t>> edges;
                    for (size_t a : vertices)
                        for (size_t tid : input.mesh->get_one_ring_tids_for_vertex(a))
                            for (size_t b : input.mesh->oriented_tet_vids(tid))
                                if (a < b && vertices.count(b)) edges.push_back({a, b});
                    std::sort(edges.begin(), edges.end());
                    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
                    for (auto [a, b] : edges) {
                        const Vector3d n = normals.at(input.source_vertex_ids[key.first]);
                        auto alignment = [&](size_t v) {
                            const Vector3d q = Vector3d(input.vertices.row(v)) -
                                               Vector3d(input.vertices.row(key.first));
                            return std::abs(q.dot(n)) / q.norm();
                        };
                        if (alignment(a) > alignment(b)) std::swap(a, b);
                        if (!try_collapse_offset_edge(input, a, b, 0)) {
                            std::swap(a, b);
                            if (!try_collapse_offset_edge(input, a, b, 0)) continue;
                        }
                        fiber_report["operations"].push_back(
                            {{"parent_vid", input.source_vertex_ids[key.first]},
                             {"removed_vid", input.source_vertex_ids[a]},
                             {"retained_vid", input.source_vertex_ids[b]},
                             {"normal_side", key.second}});
                        changed = true;
                        break;
                    }
                    if (changed) break;
                }
                if (!changed) break;
            }
            input.rod_state->collapsing_regions = false;
            fiber_report["collapses"] = fiber_report["operations"].size();
            label_offset_faces(input);
            verify_junction_one_rings(input);
        }
        if (cfg.contains("candidate_output")) {
            nlohmann::json candidates = nlohmann::json::array();
            std::set<size_t> protected_rows;
            nlohmann::json protected_source_tets = nlohmann::json::array();
            for (size_t tid = 0; tid < size_t(input.tetrahedra.rows()); ++tid) {
                std::array<size_t, 4> t;
                std::array<int64_t, 4> vids;
                for (int j = 0; j < 4; ++j) {
                    t[j] = input.tetrahedra(tid, j);
                    vids[j] = input.source_vertex_ids[t[j]];
                }
                if (junction_tet_protected(input, t)) {
                    protected_rows.insert(tid);
                    protected_source_tets.push_back(vids);
                }
            }
            for (const auto& c : prism_candidates_for_smoothing(input)) {
                std::vector<int64_t> vertices;
                nlohmann::json parents = nlohmann::json::array();
                for (size_t v : c.vertices) vertices.push_back(input.source_vertex_ids[v]);
                for (size_t tid : c.source_tets) {
                    std::array<int64_t, 4> t;
                    for (int j = 0; j < 4; ++j)
                        t[j] = input.source_vertex_ids[input.tetrahedra(tid, j)];
                    parents.push_back(t);
                }
                candidates.push_back(
                    {{"vertices", vertices},
                     {"source_tets", parents},
                     {"protected_joint",
                      std::any_of(
                          c.source_tets.begin(),
                          c.source_tets.end(),
                          [&](size_t i) { return protected_rows.count(i); })},
                     {"minimum_Jacobian", minimum_prism_jacobian(input.vertices, c).determinant}});
            }
            auto raw = source;
            raw.V = input.vertices;
            auto& block = raw.cells.at(CellType::Tetrahedron);
            block.connectivity = input.tetrahedra.cast<int64_t>();
            block.attributes.clear();
            DataMatrix<int64_t> regions(input.tetrahedra.rows(), 1);
            DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(input.tetrahedra.rows(), 3);
            for (int i = 0; i < regions.rows(); ++i) {
                regions(i, 0) = input.offset_tet_tags[i] == 1 ? 2
                                : input.input_cells[i] == 1   ? 1
                                                              : 3;
                tags(i, regions(i, 0) == 1 ? 0 : regions(i, 0) == 2 ? 1 : 2) = 1;
            }
            block.attributes["region"].values = regions;
            block.attributes["tags"] = {tags, {"tag_0", "offset", "ambient"}};
            DataMatrix<int64_t> ids(input.vertices.rows(), 1), labels(ids.rows(), 1),
                corr(ids.rows(), 1);
            for (int i = 0; i < ids.rows(); ++i) {
                ids(i, 0) = input.source_vertex_ids[i];
                labels(i, 0) = input.vertex_tags[i];
                corr(i, 0) = input.corr_input_vid[i];
            }
            raw.vertex_attributes["vid"].values = ids;
            raw.vertex_attributes["labels"].values = labels;
            raw.vertex_attributes["corr_input_vid"].values = corr;
            io::write_mesh(cfg.at("candidate_mesh").get<std::string>(), raw);
            std::ofstream(cfg.at("candidate_output").get<std::string>())
                << candidates.dump(2) << '\n';
            if (cfg.value("candidates_only", false)) {
                nlohmann::json report = {
                    {"method", "native matched six-corner shell columns before transition marking"},
                    {"candidate_count", candidates.size()},
                    {"open_boundary", input.open_boundary_report},
                    {"boundary_fiber_preparation", fiber_report},
                    {"protected_source_tets", protected_source_tets},
                    {"source_partitions_from_native_prism_code", true}};
                std::ofstream(cfg.at("report").get<std::string>()) << report.dump(2) << '\n';
                return 0;
            }
        }
        auto shell = build_shell_prism_mesh(input, 0);
        validate_prism_dominant_mesh(input, shell, 0);
        reserve_shell_cells(input, shell);
        auto result = build_rod_prism_mesh(input, 0);
        finalize_rod_ends(input, result);
        validate_prism_dominant_mesh(input, result, 0);
        result.report["shell_stage"] = shell.report;
        result.report["open_boundary"] = input.open_boundary_report;
        result.report["deferred_boundary_rod_vertices"] = deferred.size();
        result.report["surface_rod_prisms_deferred"] = true;
        result.report["AMIPS_and_radius_deferred"] = true;
        write_prismatic_mesh(input, cfg.at("output").get<std::string>(), &result, true);
        std::ofstream(cfg.at("report").get<std::string>()) << result.report.dump(2) << '\n';
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
