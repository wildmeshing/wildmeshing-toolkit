#pragma once
#include "common.hpp"

namespace wmtk::components::prismatic_mesh::quality {

// Immutable source curves. A reference is captured from the input sheet, never refitted to
// the evolving (possibly noisy) offset surface. Closed input volumes have no boundary edges.
struct BoundaryFeatures
{
    struct Segment
    {
        V a, b, da, db;
    };
    struct Binding
    {
        std::vector<size_t> segments;
        int side = 0;
        bool corner = false;
        V point = V::Zero();
        bool active() const { return !segments.empty(); }
    };
    std::vector<Segment> segments;
    std::set<Key> input_faces;
    double tolerance = 1e-10;

    BoundaryFeatures() = default;
    BoundaryFeatures(const Mesh& m, double h, const std::vector<uint8_t>& input)
    {
        std::map<Edge, size_t> counts;
        std::map<Edge, V> edge_normal;
        std::map<size_t, std::vector<V>> normals;
        const auto ff = faces_of(m.cells);
        for (const auto& [key, f] : ff) {
            if (key[0] != 3 ||
                !(m.cells[f.a].region == 2 || (f.b != size_t(-1) && m.cells[f.b].region == 2)))
                continue;
            if (!std::all_of(f.v.begin(), f.v.end(), [&](size_t v) {
                    return v < input.size() && input[v];
                }))
                continue;
            input_faces.insert(key);
            V n = (m.p[f.v[1]] - m.p[f.v[0]]).cross(m.p[f.v[2]] - m.p[f.v[0]]);
            if (!(n.norm() > 1e-14)) continue;
            n.normalize();
            for (int j = 0; j < 3; ++j) {
                const auto e = native::edge(f.v[j], f.v[(j + 1) % 3]);
                ++counts[e];
                edge_normal.emplace(e, n);
            }
        }
        std::map<size_t, V> direction;
        std::map<size_t, std::vector<size_t>> adjacent;
        for (const auto& [e, count] : counts)
            if (count == 1) {
                adjacent[e[0]].push_back(e[1]);
                adjacent[e[1]].push_back(e[0]);
                normals[e[0]].push_back(edge_normal.at(e));
                normals[e[1]].push_back(edge_normal.at(e));
            }
        for (const auto& [v, ns] : adjacent) {
            V n = V::Zero();
            const auto& list = normals.at(v);
            for (const V& p : list) n += p.dot(list.front()) < 0 ? -p : p;
            if (n.norm() > 1e-12) direction[v] = n.normalized();
        }
        std::set<size_t> visited;
        for (const auto& [start, ns] : adjacent) {
            if (!visited.insert(start).second || !direction.count(start)) continue;
            std::vector<size_t> queue{start};
            for (size_t j = 0; j < queue.size(); ++j)
                for (size_t v : adjacent.at(queue[j])) {
                    if (!direction.count(v) || !visited.insert(v).second) continue;
                    if (direction[v].dot(direction.at(queue[j])) < 0) direction[v] *= -1;
                    queue.push_back(v);
                }
        }
        for (const auto& [e, count] : counts)
            if (count == 1 && direction.count(e[0]) && direction.count(e[1]))
                segments.push_back(
                    {m.p[e[0]], m.p[e[1]], h * direction.at(e[0]), h * direction.at(e[1])});
        if (!m.p.empty()) {
            V lo = m.p[0], hi = lo;
            for (const V& p : m.p) {
                lo = lo.cwiseMin(p);
                hi = hi.cwiseMax(p);
            }
            tolerance = std::max(1e-10, 1e-9 * (hi - lo).norm());
        }
    }
    static V closest(const V& p, const V& a, const V& b)
    {
        const V d = b - a;
        return d.squaredNorm() > 0 ? V(a + std::clamp((p - a).dot(d) / d.squaredNorm(), 0., 1.) * d)
                                   : a;
    }
    std::vector<uint8_t> skin_vertices(const Mesh& m) const
    {
        std::vector<uint8_t> skin(m.p.size(), false);
        for (const auto& [key, f] : faces_of(m.cells)) {
            const int a = m.cells[f.a].region;
            const int b = f.b == size_t(-1) ? 0 : m.cells[f.b].region;
            if (key[0] != 3 || !((a == 2 && (b == 0 || b == 3)) || (a == 3 && b == 2))) continue;
            std::vector<size_t> parents;
            for (size_t v : f.v) {
                if (m.correspondence[v] < 0) break;
                parents.push_back(size_t(m.correspondence[v]));
            }
            if (parents.size() != 3 ||
                std::set<size_t>(parents.begin(), parents.end()).size() != 3 ||
                !input_faces.count(native::facekey(parents)))
                continue;
            for (size_t v : f.v) skin[v] = true;
        }
        return skin;
    }
    std::pair<V, V> ends(size_t i, int side) const
    {
        const auto& s = segments.at(i);
        return {s.a + side * s.da, s.b + side * s.db};
    }
    Binding bind(const V& anchor, const V& normal, bool input) const
    {
        Binding out;
        for (size_t i = 0; i < segments.size(); ++i) {
            const auto& s = segments[i];
            if ((closest(anchor, s.a, s.b) - anchor).norm() <= tolerance) out.segments.push_back(i);
        }
        if (out.segments.empty()) return out;
        const auto& s = segments[out.segments.front()];
        const double t =
            std::clamp((anchor - s.a).dot(s.b - s.a) / (s.b - s.a).squaredNorm(), 0., 1.);
        const V n = ((1 - t) * s.da + t * s.db).normalized();
        if (!input && (normal.norm() < .5 || std::abs(normal.normalized().dot(n)) < .5)) {
            out.segments.clear(); // End-cap interior points are not top/bottom skin vertices.
            return out;
        }
        out.side = input ? 0 : normal.dot(n) >= 0 ? 1 : -1;
        out.point = anchor + out.side * ((1 - t) * s.da + t * s.db);
        std::vector<V> directions;
        for (size_t i : out.segments) {
            const auto [a, b] = ends(i, out.side);
            const V d = b - a;
            if (d.norm() > tolerance) directions.push_back(d.normalized());
        }
        out.corner = out.segments.size() > 2;
        for (const V& d : directions)
            if (std::abs(d.dot(directions.front())) < std::cos(std::acos(-1.) / 6))
                out.corner = true;
        return out;
    }
    V project(const Binding& b, const V& p) const
    {
        if (!b.active()) return p;
        if (b.corner) return b.point;
        V best = p;
        double distance = std::numeric_limits<double>::infinity();
        for (size_t i : b.segments) {
            const auto [a, z] = ends(i, b.side);
            const V foot = closest(p, a, z);
            if ((foot - p).squaredNorm() < distance) {
                distance = (foot - p).squaredNorm();
                best = foot;
            }
        }
        return best;
    }
    M tangent(const Binding& b, const V& p) const
    {
        if (!b.active()) return M::Identity();
        if (b.corner) return M::Zero();
        double distance = std::numeric_limits<double>::infinity();
        V direction = V::Zero();
        for (size_t i : b.segments) {
            const auto [a, z] = ends(i, b.side);
            const double d = (closest(p, a, z) - p).squaredNorm();
            if (d < distance && (z - a).norm() > tolerance) {
                distance = d;
                direction = (z - a).normalized();
            }
        }
        return direction * direction.transpose();
    }
};
} // namespace wmtk::components::prismatic_mesh::quality
