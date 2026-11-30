#pragma once
#include "boundary_features.hpp"
#include "common.hpp"
namespace wmtk::components::prismatic_mesh::quality {
struct MixedReference
{
    double h = 0, base_length = 0;
    std::vector<V> normal;
    std::vector<double> height;
    std::shared_ptr<const BoundaryFeatures> boundary_features;
    std::vector<BoundaryFeatures::Binding> boundary_binding;
    std::vector<uint8_t> boundary_input;
    std::vector<uint8_t> boundary_skin;
    void set_boundary_features(
        const Mesh& m,
        std::shared_ptr<const BoundaryFeatures> features,
        const std::vector<uint8_t>& input,
        const std::vector<uint8_t>& known_skin = {})
    {
        boundary_features = std::move(features);
        boundary_input = input;
        boundary_skin = boundary_features ? boundary_features->skin_vertices(m)
                                          : std::vector<uint8_t>(m.p.size(), false);
        for (size_t v = 0; v < std::min(known_skin.size(), boundary_skin.size()); ++v)
            boundary_skin[v] |= known_skin[v];
        boundary_binding.clear();
        extend(m);
        unique_boundary_corners(m);
    }
    MixedReference() = default;
    MixedReference(
        const Mesh& m,
        double thickness,
        double length,
        const std::vector<V>& supplied_normals)
        : h(thickness)
        , base_length(length)
        , normal(m.p.size(), V::Zero())
        , height(m.p.size(), 0)
    {
        if (!supplied_normals.empty()) {
            if (supplied_normals.size() != m.p.size())
                throw std::runtime_error("invalid_offset_normals_size");
            normal = supplied_normals;
            for (auto& n : normal) {
                if (!n.allFinite()) throw std::invalid_argument("nonfinite_reference_normal");
                if (n.norm() > 1e-10) n.normalize();
            }
        }
        extend(m);
    }
    void extend(const Mesh& m)
    {
        normal.resize(m.p.size(), V::Zero());
        height.resize(m.p.size(), 0);
        for (size_t v = 0; v < m.p.size(); ++v)
            if (std::isfinite(m.thickness[v]) && m.thickness[v] > 0) {
                if (normal[v].norm() < .5) {
                    V n = m.initial[v] - m.base[v];
                    if (n.norm() > 1e-12) normal[v] = n.normalized();
                }
                if (height[v] == 0) height[v] = h;
            }
        const size_t old = boundary_binding.size();
        boundary_binding.resize(m.p.size());
        if (boundary_features)
            for (size_t v = old; v < m.p.size(); ++v) bind_boundary(m, v);
    }
    void bind_boundary(const Mesh& m, size_t v)
    {
        if (!boundary_features) return;
        const bool input = v < boundary_input.size() ? bool(boundary_input[v]) : bool(m.input[v]);
        if (!input &&
            !(v < boundary_skin.size() && boundary_skin[v] && std::isfinite(m.thickness[v]) &&
              m.thickness[v] > 0 && normal[v].norm() > .5 && height[v] > 0))
            return;
        // Intermediate cap/column refinement points are not on either full-height skin.
        if (!input && std::abs(height[v] - h) > 1e-8 * h) return;
        boundary_binding[v] =
            boundary_features->bind(input ? m.p[v] : anchor(m, v), normal[v], input);
    }
    void unique_boundary_corners(const Mesh& m)
    {
        // Several uncollapsed skin vertices can share an input corner. Pin one, while
        // the others retain the adjacent feature segments as their sliding domain.
        std::map<std::pair<int, std::vector<size_t>>, size_t> pinned;
        for (size_t v = 0; v < boundary_binding.size(); ++v) {
            auto& b = boundary_binding[v];
            if (!b.corner || b.side == 0) continue;
            const auto key = std::make_pair(b.side, b.segments);
            auto [it, inserted] = pinned.emplace(key, v);
            if (inserted) continue;
            const size_t other = it->second;
            if ((m.p[v] - b.point).squaredNorm() <
                (m.p[other] - boundary_binding[other].point).squaredNorm()) {
                boundary_binding[other].corner = false;
                it->second = v;
            } else {
                b.corner = false;
            }
        }
    }
    M tangent(const Mesh& m, size_t v) const
    {
        return boundary_features && v < boundary_binding.size()
                   ? boundary_features->tangent(boundary_binding[v], m.p[v])
                   : M::Identity();
    }
    bool offset(const Mesh& m, size_t v) const
    {
        return !m.input[v] && !m.outer[v] && std::isfinite(m.thickness[v]) && m.thickness[v] > 0 &&
               normal[v].norm() > .5 && height[v] > 0;
    }
    void midpoint(const Mesh& m, size_t v, Edge parents)
    {
        normal.resize(m.p.size(), V::Zero());
        height.resize(m.p.size(), 0);
        const double a = m.input[parents[0]] ? 0 : height[parents[0]],
                     b = m.input[parents[1]] ? 0 : height[parents[1]];
        height[v] = .5 * (a + b);
        V n = a * normal[parents[0]] + b * normal[parents[1]];
        if (n.norm() > 1e-12) normal[v] = n.normalized();
        boundary_binding.resize(m.p.size());
        boundary_skin.resize(m.p.size(), false);
        boundary_skin[v] = boundary_binding[parents[0]].active() &&
                           boundary_binding[parents[1]].active() &&
                           boundary_binding[parents[0]].side != 0 &&
                           boundary_binding[parents[0]].side == boundary_binding[parents[1]].side;
        bind_boundary(m, v);
        unique_boundary_corners(m);
    }
    V anchor(const Mesh& m, size_t v) const
    {
        return m.correspondence[v] >= 0 ? m.p.at(m.correspondence[v]) : m.base[v];
    }
    double height_error(const Mesh& m, size_t v) const
    {
        return normal[v].dot(m.p[v] - anchor(m, v)) / height[v] - 1;
    }
    V project(const Mesh& m, size_t v, const V& raw) const
    {
        if (boundary_features && v < boundary_binding.size() && boundary_binding[v].active()) {
            const auto& b = boundary_binding[v];
            const V residual = m.p[v] - boundary_features->project(b, m.p[v]);
            // An infeasible initial projection must not become a finite jump even as
            // a line search tends to zero. Fitting removes this residual separately.
            return boundary_features->project(b, raw) +
                   (residual.norm() > boundary_features->tolerance ? residual : V::Zero());
        }
        if (!offset(m, v)) return raw;
        const V n = normal[v], a = anchor(m, v);
        const double band = std::max(.25, std::abs(height_error(m, v))),
                     lo = height[v] * (1 - band), hi = height[v] * (1 + band), z = n.dot(raw - a);
        return raw + (std::clamp(z, lo, hi) - z) * n;
    }
};

inline Json boundary_feature_statistics(const Mesh& m, const MixedReference& reference)
{
    size_t count = 0, corners = 0, residual = 0;
    double maximum = 0;
    if (reference.boundary_features)
        for (size_t v = 0; v < reference.boundary_binding.size(); ++v) {
            const auto& binding = reference.boundary_binding[v];
            if (!binding.active() || m.star[v].empty()) continue;
            ++count;
            corners += binding.corner;
            const double error =
                (m.p[v] - reference.boundary_features->project(binding, m.p[v])).norm();
            maximum = std::max(maximum, error);
            residual += error > reference.boundary_features->tolerance;
        }
    return {
        {"constrained_vertices", count},
        {"fixed_feature_corners", corners},
        {"vertices_off_reference_curves", residual},
        {"maximum_curve_distance", maximum},
        {"reference_segments",
         reference.boundary_features ? reference.boundary_features->segments.size() : 0}};
}

// Establish the feature geometry before tangent-only smoothing. A failed full projection is
// shortened rather than forcing an inverted cell. Residuals remain explicit in the report.
inline Json fit_boundary_features(Mesh& m, const MixedReference& reference, int sweeps = 12)
{
    const auto before = boundary_feature_statistics(m, reference);
    std::vector<double> caps;
    for (const auto& c : m.cells) caps.push_back(std::max(100., c.energy));
    size_t moved = 0;
    if (reference.boundary_features)
        for (int pass = 0; pass < sweeps; ++pass) {
            size_t accepted = 0;
            for (size_t v = 0; v < reference.boundary_binding.size(); ++v) {
                const auto& binding = reference.boundary_binding[v];
                if (!binding.active() || m.star[v].empty() || m.fixed(v) || m.outer[v] ||
                    m.input[v])
                    continue;
                const V old = m.p[v], target = reference.boundary_features->project(binding, old);
                if ((target - old).norm() <= reference.boundary_features->tolerance) continue;
                for (int bt = 0; bt < 36; ++bt) {
                    m.p[v] = old + std::ldexp(1., -bt) * (target - old);
                    std::vector<Cell> cells;
                    bool valid = true;
                    for (size_t ci : m.star[v]) {
                        auto c = m.cells[ci];
                        if (!std::isfinite(native::quality(m.p, c)) || c.energy > caps[ci]) {
                            valid = false;
                            break;
                        }
                        cells.push_back(std::move(c));
                    }
                    if (valid) {
                        size_t j = 0;
                        for (size_t ci : m.star[v]) m.cells[ci] = std::move(cells[j++]);
                        ++accepted;
                        break;
                    }
                    m.p[v] = old;
                }
            }
            moved += accepted;
            if (!accepted) break;
        }
    return {
        {"before", before},
        {"after", boundary_feature_statistics(m, reference)},
        {"initialization_quality_limit", "max(100, initial per-cell native AMIPS)"},
        {"accepted", moved}};
}
} // namespace wmtk::components::prismatic_mesh::quality
