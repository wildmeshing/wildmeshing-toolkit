// AMIPS repair in tet chambers bounded by carrier, material and rod-cap faces.
#include <Eigen/Geometry>
#include <fstream>
#include <iostream>
#include <queue>
#include <wmtk/components/prismatic_mesh/quality/tet_backend.hpp>
#include <wmtk/io/mesh_io.hpp>

using namespace wmtk;
using namespace wmtk::components::prismatic_mesh;
using json = nlohmann::json;
using Tet = std::array<size_t, 4>;
using Face = std::array<size_t, 3>;
using Clock = std::chrono::steady_clock;

template <class T>
T sorted(T value)
{
    std::sort(value.begin(), value.end());
    return value;
}

static std::map<Face, std::vector<size_t>> faces_of(const std::vector<Tet>& cells)
{
    std::map<Face, std::vector<size_t>> result;
    for (size_t i = 0; i < cells.size(); ++i)
        for (size_t omit = 0; omit < 4; ++omit) {
            Face face;
            size_t k = 0;
            for (size_t j = 0; j < 4; ++j)
                if (j != omit) face[k++] = cells[i][j];
            result[sorted(face)].push_back(i);
        }
    return result;
}

class FixedFacesPatch : public quality::StockFixedBackground
{
public:
    FixedFacesPatch(
        OptimizerParameters& params,
        const std::vector<Vector3d>& points,
        const std::vector<Tet>& cells,
        const std::vector<uint8_t>& fixed,
        const std::set<::Face>& protected_faces)
        : StockFixedBackground(params, points, cells, fixed)
    {
        for (const auto& f : get_faces()) {
            const auto vertices = get_face_vids(f);
            if (!protected_faces.count(sorted(vertices))) continue;
            auto& attr = m_face_attribute[f.fid(*this)];
            attr.m_is_surface_fs = true;
            attr.labels_mut().insert(0);
            for (size_t v : vertices) m_vertex_attribute[v].m_is_on_surface = true;
        }
    }
};

int main(int argc, char** argv)
{
    try {
        if (argc != 2) throw std::runtime_error("usage: optimize_joint_amips config.json");
        json cfg, controls;
        std::ifstream(argv[1]) >> cfg;
        std::ifstream(cfg.at("frames").get<std::string>()) >> controls;
        auto data = io::read_mesh(cfg.at("input").get<std::string>());
        if (!data.V_exact.empty()) throw std::runtime_error("AMIPS helper requires rounded input");
        const MatrixXd reference_positions = data.V;
        const auto ids = data.vertex_attributes.at("vid").integers();
        std::map<int64_t, size_t> row;
        for (int i = 0; i < ids.rows(); ++i) row[ids(i, 0)] = i;
        const auto& block = data.cells.at(CellType::Tetrahedron);
        const auto& tags = block.attributes.at("tags");
        const auto tag_labels = tags.labels;
        const auto bits = tags.integers();
        const auto bit = [&](const std::string& name) {
            const auto it = std::find(tags.labels.begin(), tags.labels.end(), name);
            if (it == tags.labels.end()) throw std::runtime_error("missing material tag " + name);
            return size_t(it - tags.labels.begin());
        };
        const size_t band_bit = bit("offset"), ambient_bit = bit("ambient");
        const bool explicit_regions = block.attributes.count("region");
        DataMatrix<int64_t> material;
        if (explicit_regions) material = block.attributes.at("region").integers();
        std::vector<Tet> cells;
        std::vector<int> regions;
        for (int i = 0; i < block.connectivity.rows(); ++i) {
            Tet t;
            for (int j = 0; j < 4; ++j) t[j] = block.connectivity(i, j);
            cells.push_back(t);
            const int region = explicit_regions ? int(material(i, 0)) : (bits(i, band_bit) ? 2 : 3);
            if (region < 1 || region > 3) throw std::runtime_error("unsupported material region");
            regions.push_back(region);
        }
        const auto original_faces = faces_of(cells);
        std::set<Face> protected_faces, outer_faces;
        std::vector<uint8_t> pins(data.V.rows(), false);
        // In a mixed mesh, tetrahedral chambers meet completed native cells.
        // Those cells and all their corners are immutable in this tet pass.
        for (const auto& [type, cells] : data.cells)
            if (type == CellType::Prism || type == CellType::Pyramid)
                for (int i = 0; i < cells.connectivity.rows(); ++i)
                    for (int j = 0; j < cells.connectivity.cols(); ++j)
                        pins[cells.connectivity(i, j)] = true;
        if (controls.contains("fixed_vids"))
            for (auto v : controls["fixed_vids"]) pins[row.at(v.get<int64_t>())] = true;
        if (data.cells.count(CellType::Triangle)) {
            const auto& triangles = data.cells.at(CellType::Triangle).connectivity;
            for (int i = 0; i < triangles.rows(); ++i) {
                Face f;
                for (int j = 0; j < 3; ++j) {
                    f[j] = triangles(i, j);
                    pins[f[j]] = true;
                }
                protected_faces.insert(sorted(f));
            }
        }
        for (const auto& [f, adjacent] : original_faces) {
            if (adjacent.size() == 1) outer_faces.insert(f);
            if (adjacent.size() == 1 || regions[adjacent[0]] != regions[adjacent[1]]) {
                protected_faces.insert(f);
                for (size_t v : f) pins[v] = true;
            }
        }
        for (auto v : controls["centerline_vids"]) pins[row.at(v.get<int64_t>())] = true;
        if (controls.contains("source_rod_edges")) {
            std::set<std::array<size_t, 2>> edges;
            for (const auto& e : controls["source_rod_edges"])
                edges.insert(sorted(
                    std::array<size_t, 2>{
                        row.at(e[0].get<int64_t>()),
                        row.at(e[1].get<int64_t>())}));
            for (const auto& [f, adjacent] : original_faces)
                for (size_t i = 0; i < 3; ++i)
                    if (edges.count(sorted(std::array<size_t, 2>{f[i], f[(i + 1) % 3]}))) {
                        protected_faces.insert(f);
                        for (size_t v : f) pins[v] = true;
                    }
        }
        for (const auto& [id, frame] : controls["frames"].items()) {
            if (!frame.value("cycle", false)) continue;
            const size_t center = row.at(std::stoll(id));
            const auto ring = frame["ring_vids"].get<std::vector<int64_t>>();
            pins[center] = true;
            for (size_t k = 0; k < ring.size(); ++k) {
                const size_t a = row.at(ring[k]), b = row.at(ring[(k + 1) % ring.size()]);
                pins[a] = pins[b] = true;
                protected_faces.insert(sorted(Face{center, a, b}));
            }
        }
        for (const Face& f : protected_faces)
            if (!original_faces.count(f))
                throw std::runtime_error("protected carrier/cap face missing");

        // A tracked open sheet may not separate the global ambient domain.
        // Freeze its incident tets when both sides reach the same chamber.
        const auto chambers = [&](const std::vector<uint8_t>& blocked) {
            std::vector<std::vector<size_t>> neighbors(cells.size());
            for (const auto& [f, adjacent] : original_faces)
                if (adjacent.size() == 2 && !protected_faces.count(f) && !blocked[adjacent[0]] &&
                    !blocked[adjacent[1]]) {
                    neighbors[adjacent[0]].push_back(adjacent[1]);
                    neighbors[adjacent[1]].push_back(adjacent[0]);
                }
            std::vector<int64_t> part(cells.size(), -1);
            size_t next = 0;
            for (size_t i = 0; i < cells.size(); ++i) {
                if (blocked[i] || part[i] >= 0) continue;
                std::queue<size_t> queue;
                queue.push(i);
                part[i] = next;
                while (!queue.empty()) {
                    const size_t t = queue.front();
                    queue.pop();
                    for (size_t other : neighbors[t])
                        if (part[other] < 0) {
                            part[other] = next;
                            queue.push(other);
                        }
                }
                ++next;
            }
            return part;
        };
        std::vector<uint8_t> blocked(cells.size(), false);
        const auto first_parts = chambers(blocked);
        if (!cfg.value("track_internal_faces", true))
            for (const auto& [f, adjacent] : original_faces)
                if (adjacent.size() == 2 && protected_faces.count(f) &&
                    first_parts[adjacent[0]] == first_parts[adjacent[1]])
                    for (size_t t : adjacent) blocked[t] = true;
        const auto part = chambers(blocked);
        std::map<int64_t, std::vector<size_t>> patches;
        std::vector<Tet> result;
        std::vector<int> result_regions;
        for (size_t i = 0; i < cells.size(); ++i) {
            if (blocked[i]) {
                result.push_back(cells[i]);
                result_regions.push_back(regions[i]);
            } else
                patches[part[i]].push_back(i);
        }
        json report = {
            {"method", "native TetOptimizerMesh AMIPS smoothing/collapse/swaps in fixed chambers"},
            {"input_axis_and_port_geometry_fixed", true},
            {"carrier_and_material_interface_faces_fixed", true},
            {"split_budget", 0},
            {"internal_carrier_faces_tracked", cfg.value("track_internal_faces", true)},
            {"blocked_nonseparating_sheet_tets", std::count(blocked.begin(), blocked.end(), true)},
            {"chambers", json::array()}};
        const auto started = Clock::now();
        const double limit = cfg.value("time_limit", 60.);
        const double target = cfg.value("quality_target", 100.);
        const int passes = cfg.value("passes", 4);
        for (const auto& [id, patch] : patches) {
            std::vector<size_t> global;
            std::map<size_t, size_t> local;
            std::vector<Tet> source;
            for (size_t i : patch) {
                Tet t = cells[i];
                for (size_t& v : t) {
                    const auto [it, added] = local.emplace(v, local.size());
                    if (added) global.push_back(v);
                    v = it->second;
                }
                source.push_back(t);
            }
            std::vector<Vector3d> points;
            std::vector<uint8_t> fixed;
            for (size_t v : global) {
                points.push_back(data.V.row(v));
                fixed.push_back(pins[v]);
            }
            OptimizerParameters params;
            params.l = cfg.value("radius", .1);
            params.l_min = params.l / 1000;
            params.diag_l = (data.V.colwise().maxCoeff() - data.V.colwise().minCoeff()).norm();
            params.splitting_l2 = std::pow(1.5 * params.l, 2);
            params.collapsing_l2 = std::pow(2 * params.l / 3, 2);
            params.stop_energy = target;
            params.w_amips = 1;
            params.w_envelope = 0;
            params.skip_good_regions = false;
            std::set<Face> tracked;
            for (const Face& f : protected_faces)
                if (local.count(f[0]) && local.count(f[1]) && local.count(f[2]))
                    tracked.insert(sorted(Face{local.at(f[0]), local.at(f[1]), local.at(f[2])}));
            FixedFacesPatch backend(params, points, source, fixed, tracked);
            backend.set_budget(0, [&] {
                return std::chrono::duration<double>(Clock::now() - started).count() > limit;
            });
            json initial = backend.measure(), history = json::array();
            std::vector<Vector3d> best_points;
            std::vector<int64_t> best_origin;
            std::vector<Tet> best_cells;
            backend.export_data(best_points, best_origin, best_cells);
            json best = initial;
            for (int pass = 0; pass < passes; ++pass) {
                if (std::chrono::duration<double>(Clock::now() - started).count() > limit ||
                    best["maximum_AMIPS"].get<double>() <= target)
                    break;
                const bool topology =
                    cfg.value("topology", true) &&
                    (regions[patch.front()] != 2 || cfg.value("rod_topology", true));
                backend.local_operations(
                    topology ? std::array<int, 4>{0, 1, 1, 1} : std::array<int, 4>{0, 0, 0, 1},
                    false);
                backend.validate_fixed_boundary();
                const json now = backend.measure();
                const bool accept =
                    now["over_100"].get<size_t>() <= best["over_100"].get<size_t>() &&
                    now["maximum_AMIPS"].get<double>() <=
                        best["maximum_AMIPS"].get<double>() * (1 + 1e-9) &&
                    (now["average_AMIPS"].get<double>() < best["average_AMIPS"].get<double>() ||
                     now["over_100"].get<size_t>() < best["over_100"].get<size_t>());
                history.push_back({{"pass", pass}, {"quality", now}, {"accepted", accept}});
                if (accept) {
                    best = now;
                    best_points.clear();
                    best_origin.clear();
                    best_cells.clear();
                    backend.export_data(best_points, best_origin, best_cells);
                }
            }
            std::vector<size_t> numbering(best_origin.size());
            for (size_t i = 0; i < best_origin.size(); ++i) {
                if (best_origin[i] < 0)
                    throw std::runtime_error("unexpected AMIPS vertex insertion");
                numbering[i] = global.at(size_t(best_origin[i]));
                data.V.row(numbering[i]) = best_points[i].transpose();
            }
            for (auto t : best_cells) {
                for (size_t& v : t) v = numbering[v];
                result.push_back(t);
                result_regions.push_back(regions[patch.front()]);
            }
            report["chambers"].push_back(
                {{"id", id},
                 {"region", regions[patch.front()]},
                 {"before", initial},
                 {"after", best},
                 {"history", history},
                 {"backend", backend.report()}});
        }
        const auto final_faces = faces_of(result);
        if (!cfg.value("rod_topology", true)) {
            std::set<Tet> before, after;
            for (size_t i = 0; i < cells.size(); ++i)
                if (regions[i] == 2) before.insert(sorted(cells[i]));
            for (size_t i = 0; i < result.size(); ++i)
                if (result_regions[i] == 2) after.insert(sorted(result[i]));
            if (before != after) throw std::runtime_error("AMIPS changed reserved rod topology");
            report["rod_tet_topology_preserved"] = true;
        }
        for (const Face& f : protected_faces)
            if (!final_faces.count(f) || final_faces.at(f).size() != original_faces.at(f).size()) {
                report["protected_face_error"] = {
                    {"face", f},
                    {"original", original_faces.at(f)},
                    {"after", final_faces.count(f) ? final_faces.at(f) : std::vector<size_t>{}}};
                for (size_t t : original_faces.at(f))
                    report["protected_face_error"]["chambers"].push_back({part[t], blocked[t]});
                std::ofstream(cfg.at("report").get<std::string>()) << report.dump(2) << '\n';
                throw std::runtime_error("AMIPS optimization changed a protected face");
            }
        std::set<Face> final_outer;
        for (const auto& [f, adjacent] : final_faces)
            if (adjacent.size() == 1) final_outer.insert(f);
        if (final_outer != outer_faces)
            throw std::runtime_error("AMIPS optimization changed exterior");
        for (size_t v = 0; v < pins.size(); ++v)
            if (pins[v] && Vector3d(data.V.row(v)) != Vector3d(reference_positions.row(v)))
                throw std::runtime_error("AMIPS optimization moved a protected point");
        auto& output = data.cells.at(CellType::Tetrahedron);
        output.connectivity.resize(result.size(), 4);
        DataMatrix<uint8_t> final_bits = DataMatrix<uint8_t>::Zero(result.size(), bits.cols());
        for (size_t i = 0; i < result.size(); ++i) {
            for (int j = 0; j < 4; ++j) output.connectivity(i, j) = result[i][j];
            final_bits(i, result_regions[i] != 3 ? band_bit : ambient_bit) = 1;
        }
        output.attributes.clear();
        output.attributes["tags"].values = final_bits;
        output.attributes["tags"].labels = tag_labels;
        if (explicit_regions) {
            DataMatrix<int64_t> values(result.size(), 1);
            for (size_t i = 0; i < result.size(); ++i) values(i, 0) = result_regions[i];
            output.attributes["region"].values = values;
        }
        io::write_mesh(cfg.at("output").get<std::string>(), data);
        report["elapsed_seconds"] = std::chrono::duration<double>(Clock::now() - started).count();
        report["output_tets"] = result.size();
        std::ofstream(cfg.at("report").get<std::string>()) << report.dump(2) << '\n';
        std::cout << report.dump(2) << std::endl;
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
