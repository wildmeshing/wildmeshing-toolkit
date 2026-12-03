#pragma once
#include "mixed_optimizer.hpp"

namespace wmtk::components::prismatic_mesh::quality {

// The completed shell participates through its actual native cells. Connectivity is held;
// only a selected surface-junction neighbourhood is released for geometry optimization.
inline Json smooth_native_junctions(
    Mesh& m,
    const Rules& rules,
    MixedReference& reference,
    const std::set<size_t>& selected,
    int sweeps,
    double target,
    double thickness_weight,
    double laplace_weight,
    Deadline& deadline)
{
    struct Row
    {
        std::vector<size_t> vertices;
        std::vector<double> coefficients;
    };
    std::map<size_t, std::set<size_t>> neighbors;
    for (const auto& [key, f] : faces_of(m.cells)) {
        const int a = m.cells[f.a].region;
        const int b = f.b == size_t(-1) ? 0 : m.cells[f.b].region;
        if (!((a == 2 && (b == 0 || b == 3)) || (b == 2 && a == 3))) continue;
        for (size_t j = 0; j < f.v.size(); ++j) {
            const size_t u = f.v[j], v = f.v[(j + 1) % f.v.size()];
            neighbors[u].insert(v);
            neighbors[v].insert(u);
        }
    }
    std::vector<Row> rows;
    std::vector<std::vector<size_t>> incident(m.p.size());
    for (size_t v : selected) {
        if (!m.shell[v] || neighbors[v].empty()) continue;
        Row row{{v}, {1}};
        for (size_t u : neighbors.at(v)) {
            row.vertices.push_back(u);
            row.coefficients.push_back(-1. / neighbors.at(v).size());
        }
        for (size_t u : row.vertices) incident[u].push_back(rows.size());
        rows.push_back(std::move(row));
    }
    const double scale = std::max(reference.h, 1e-12);
    const auto residual = [&](const Mesh& mesh, const Row& row) {
        V r = V::Zero();
        for (size_t j = 0; j < row.vertices.size(); ++j)
            r += row.coefficients[j] * mesh.p[row.vertices[j]];
        return V(r / scale);
    };
    const auto extra = [&](const Mesh& mesh, const std::vector<size_t>& group, V* gradient) {
        std::set<size_t> affected;
        for (size_t v : group) affected.insert(incident[v].begin(), incident[v].end());
        double energy = 0;
        for (size_t i : affected) {
            const auto& row = rows[i];
            const V r = residual(mesh, row);
            energy += laplace_weight * r.squaredNorm();
            if (gradient) {
                double coefficient = 0;
                for (size_t j = 0; j < row.vertices.size(); ++j)
                    if (std::find(group.begin(), group.end(), row.vertices[j]) != group.end())
                        coefficient += row.coefficients[j];
                *gradient += 2 * laplace_weight * coefficient / scale * r;
            }
        }
        return energy;
    };
    const ThicknessEnergy thickness(m, reference, thickness_weight, 0, .05, 30);
    const auto score = [&]() {
        auto value = mixed_energy_score(m, reference, target, thickness_weight, 0, .05, 30).value;
        for (const auto& row : rows)
            value = value + energy_contribution(laplace_weight * residual(m, row).squaredNorm());
        return value;
    };
    InputFreedom freedom(m, rules);
    const auto before = score();
    Json history = Json::array();
    size_t total = 0;
    for (int pass = 0; pass < sweeps && !deadline.expired(); ++pass) {
        size_t accepted = 0;
        for (size_t v : selected) {
            if (deadline.expired()) break;
            accepted += mixed_vertex_step(
                m,
                rules,
                reference,
                freedom,
                v,
                target,
                thickness_weight,
                nullptr,
                &thickness,
                extra);
        }
        total += accepted;
        history.push_back({{"sweep", pass + 1}, {"accepted", accepted}});
        if (!accepted) break;
    }
    const auto after = score();
    if (before < after) throw std::runtime_error("native_junction_energy_increased");
    return {
        {"method", "native_AMIPS_thickness_and_surface_Laplace"},
        {"selected_vertices", selected.size()},
        {"laplace_rows", rows.size()},
        {"sweeps", history.size()},
        {"accepted", total},
        {"energy_before", before.to_double()},
        {"energy_after", after.to_double()},
        {"energy_nonincreasing", true},
        {"history", std::move(history)},
        {"boundary_features", boundary_feature_statistics(m, reference)}};
}
} // namespace wmtk::components::prismatic_mesh::quality
