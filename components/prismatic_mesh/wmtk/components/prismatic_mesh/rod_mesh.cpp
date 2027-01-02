#include "rod_mesh.hpp"
#include "collapse_pass.hpp"
#include "junction_protection.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <tuple>
#include <wmtk/utils/Logger.hpp>

namespace wmtk::components::prismatic_mesh {

namespace {
Eigen::Quaterniond mean_rotation(const std::vector<Eigen::Quaterniond>& rotations, bool edge_based)
{
    Eigen::Quaterniond q = rotations.front();
    if (rotations.size() == 2) {
        auto next = rotations[1];
        if (q.dot(next) < 0) next.coeffs() *= -1;
        q = q.slerp(.5, next).normalized();
        if (edge_based) {
            // The corner plane is geometric. A full quaternion midpoint
            // couples its normal to unrelated in-plane ring phases.
            const Vector3d normal =
                rotations[0] * Vector3d::UnitZ() + rotations[1] * Vector3d::UnitZ();
            if (normal.norm() > 1e-12)
                q = (Eigen::Quaterniond::FromTwoVectors(
                         q * Vector3d::UnitZ(),
                         normal.normalized()) *
                     q)
                        .normalized();
        }
    } else if (rotations.size() > 2) {
        Eigen::Matrix4d M = Eigen::Matrix4d::Zero();
        for (const auto& r : rotations) M += r.coeffs() * r.coeffs().transpose();
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(M);
        if (solver.info() != Eigen::Success)
            throw std::runtime_error("rod mesh: vertex quaternion mean failed");
        q.coeffs() = solver.eigenvectors().col(3);
        q.normalize();
        if (q.dot(rotations.front()) < 0) q.coeffs() *= -1;
    }
    return q;
}
} // namespace

void average_rod_vertex_frames(RodMeshState& state)
{
    if (state.edge_frames.size() != state.directed_input_edges.size())
        throw std::runtime_error("rod mesh: incomplete edge frame field");
    std::map<size_t, std::vector<Eigen::Quaterniond>> incident;
    for (size_t i = 0; i < state.edge_frames.size(); ++i)
        for (size_t v : state.directed_input_edges[i])
            incident[v].push_back(state.edge_frames[i].rotation.normalized());
    state.vertex_rotations.clear();
    for (const auto& [v, rotations] : incident) {
        state.vertex_rotations[v] = mean_rotation(rotations, state.options.edge_based);
    }
}

namespace {
using Edge = std::array<size_t, 2>;
using Tri = std::array<size_t, 3>;
using Tet = std::array<size_t, 4>;
constexpr double pi = 3.14159265358979323846;

template <class T>
T sorted(T x)
{
    std::sort(x.begin(), x.end());
    return x;
}

void require(bool ok, const std::string& why)
{
    if (!ok) throw std::runtime_error("rod mesh: " + why);
}

Tet tet_at(const PrismaticMeshInput& input, size_t i)
{
    Tet t;
    for (int j = 0; j < 4; ++j) t[j] = input.tetrahedra(i, j);
    return t;
}

Vector3d position(const PrismaticMeshInput& input, size_t v)
{
    return input.vertices.row(v).transpose();
}

std::vector<size_t> input_corners(const PrismaticMeshInput& input, const Tet& t)
{
    std::vector<size_t> r;
    for (size_t v : t)
        if (input.vertex_tags.at(v) == 1) r.push_back(v);
    return r;
}

bool protected_tet(const PrismaticMeshInput& input, const Tet& t)
{
    if (junction_tet_protected(input, t)) return true;
    for (size_t v : t)
        if (input.rod_state->protected_input.count(v)) return true;
    return false;
}

void rebuild(PrismaticMeshInput& input)
{
    std::vector<Tet> cells(input.tetrahedra.rows());
    for (size_t i = 0; i < cells.size(); ++i) cells[i] = tet_at(input, i);
    input.mesh = std::make_unique<TetMesh>();
    input.mesh->init_with_isolated_vertices(input.vertices.rows(), cells);
    input.offset_face_tags.clear();
}

size_t append_vertex(PrismaticMeshInput& input, const Vector3d& p, int label, int64_t parent = -1)
{
    const size_t v = input.vertices.rows();
    require(
        p.allFinite() && v < static_cast<size_t>(std::numeric_limits<int>::max()),
        "invalid new vertex");
    const auto maximum =
        *std::max_element(input.source_vertex_ids.begin(), input.source_vertex_ids.end());
    require(maximum < 9007199254740991LL, "source vertex IDs exhausted");
    input.vertices.conservativeResize(v + 1, 3);
    input.vertices.row(v) = p.transpose();
    input.vertex_tags.push_back(label);
    input.source_vertex_ids.push_back(maximum + 1);
    input.corr_input_vertex.push_back(parent);
    input.corr_input_vid.push_back(parent < 0 ? -1 : input.source_vertex_ids.at(parent));
    input.input_to_offset_vertices.resize(v + 1);
    if (!input.input_to_components.empty()) input.input_to_components.resize(v + 1);
    if (!input.vertex_component_ids.empty()) input.vertex_component_ids.resize(v + 1, -1);
    if (!input.singular_vertex_tags.empty()) input.singular_vertex_tags.resize(v + 1, -1);
    if (!input.fixed_background_vertices.empty())
        input.fixed_background_vertices.resize(v + 1, false);
    if (input.optimal_normals.rows()) {
        input.optimal_normals.conservativeResize(v + 1, 3);
        input.optimal_normals.row(v).setZero();
    }
    if (input.target_positions.rows()) {
        input.target_positions.conservativeResize(v + 1, 3);
        input.target_positions.row(v) = p.transpose();
    }
    if (label == 1) input.input_vertices.push_back(v);
    if (label == 2) {
        require(parent >= 0 && input.vertex_tags.at(parent) == 1, "new frame has invalid parent");
        input.offset_vertices.push_back(v);
        input.input_to_offset_vertices[parent].push_back(v);
    }
    return v;
}

// A split replaces each incident row by two consecutive children. Keep that
// order in both the vertex stars and a linked list of rows. Appending all
// second children at the end would change link traversal and frame fitting.
struct RingSplits
{
    PrismaticMeshInput& input;
    std::vector<size_t> next;
    std::vector<std::vector<size_t>> stars;
    std::set<size_t> affected;

    explicit RingSplits(PrismaticMeshInput& source)
        : input(source)
    {}

    const std::vector<size_t>& star(size_t v) const
    {
        return stars.empty() ? input.mesh->get_one_ring_tids_for_vertex(v) : stars[v];
    }

    bool split(Edge edge, double floor)
    {
        auto& state = *input.rod_state;
        const auto parent = input.corr_input_vertex[edge[0]];
        if (input.vertex_tags[edge[0]] != 2 || input.vertex_tags[edge[1]] != 2 ||
            parent != input.corr_input_vertex[edge[1]] ||
            (!state.options.edge_based &&
             (state.frozen_offset.count(edge[0]) || state.frozen_offset.count(edge[1]))))
            return false;

        // Validate both children of every incident tet before appending a vertex.
        const Vector3d point = (position(input, edge[0]) + position(input, edge[1])) / 2;
        std::vector<size_t> rows;
        MatrixXd child(4, 3);
        for (size_t i : star(edge[0])) {
            const Tet t = tet_at(input, i);
            if (std::find(t.begin(), t.end(), edge[1]) == t.end()) continue;
            if (!state.options.edge_based && protected_tet(input, t)) return false;
            for (size_t end : edge) {
                for (size_t k = 0; k < 4; ++k)
                    child.row(k) = (t[k] == end ? point : position(input, t[k])).transpose();
                if (!tet_volume_above_threshold(
                        child,
                        {0, 1, 2, 3},
                        input.offset_tet_tags[i] == 1 ? floor : 0))
                    return false;
            }
            rows.push_back(i);
        }
        if (rows.empty()) return false;

        if (stars.empty()) {
            stars.resize(input.vertices.rows());
            next.resize(input.tetrahedra.rows());
            for (size_t i = 0; i < next.size(); ++i) {
                for (size_t v : tet_at(input, i)) stars[v].push_back(i);
                next[i] = i + 1;
            }
            next.back() = size_t(-1);
        }
        const size_t m = append_vertex(input, point, 2, parent);
        stars.emplace_back();
        affected = {m};
        // The tags and next.size() count live rows until finish() trims storage.
        if (next.size() + rows.size() > size_t(input.tetrahedra.rows()))
            input.tetrahedra.conservativeResize(next.size() * 2, 4);
        for (size_t i : rows) {
            const Tet old = tet_at(input, i);
            const size_t j = next.size();
            next.push_back(next[i]);
            next[i] = j;
            input.input_cells.push_back(input.input_cells[i]);
            input.offset_tet_tags.push_back(input.offset_tet_tags[i]);
            stars[m].push_back(i);
            stars[m].push_back(j);
            for (size_t k = 0; k < 4; ++k) {
                const size_t v = old[k];
                affected.insert(v);
                input.tetrahedra(i, k) = int(v == edge[0] ? m : v);
                input.tetrahedra(j, k) = int(v == edge[1] ? m : v);
                if (v == edge[1]) continue;
                auto& ids = stars[v];
                auto it = std::find(ids.begin(), ids.end(), i);
                require(it != ids.end(), "inconsistent vertex star during ring split");
                if (v == edge[0])
                    *it = j;
                else
                    ids.insert(it + 1, j);
            }
            // Splitting an offset edge leaves the source graph intact. Every
            // child retains the same source centers as its parent, so only
            // the midpoint can acquire protection before the next snapshot.
            if (state.options.edge_based && input.offset_tet_tags[i] == 1 &&
                input.input_cells[i] != 1 && junction_tet_protected(input, old))
                state.frozen_offset.insert(m);
        }
        return true;
    }

    void finish()
    {
        if (stars.empty()) return;
        MatrixXi cells(next.size(), 4);
        std::vector<int> regions, bands;
        regions.reserve(next.size());
        bands.reserve(next.size());
        for (size_t i = 0; i != size_t(-1); i = next[i]) {
            cells.row(regions.size()) = input.tetrahedra.row(i);
            regions.push_back(input.input_cells[i]);
            bands.push_back(input.offset_tet_tags[i]);
        }
        input.tetrahedra = std::move(cells);
        input.input_cells = std::move(regions);
        input.offset_tet_tags = std::move(bands);
        stars.clear();
        next.clear();
        rebuild(input);
        if (input.rod_state->options.edge_based) {
            input.junction_protection.reset();
            initialize_junction_protection(input);
            input.rod_state->frozen_offset = input.junction_protection->offset_vertices;
        }
    }
};

void classify_graph(PrismaticMeshInput& input)
{
    auto& s = *input.rod_state;
    s.input_vertices.clear();
    s.interface_vertices.clear();
    s.joints.clear();
    s.endpoints.clear();
    s.free_endpoints.clear();
    s.frozen_offset.clear();
    s.rods.clear();
    std::set<Edge> edges, surface_edges;
    std::set<size_t> surface_vertices;
    std::set<Edge> explicit_surface_edges, volume_edges;
    for (const auto& f : input.source_faces) {
        surface_vertices.insert(f.begin(), f.end());
        for (int j = 0; j < 3; ++j)
            explicit_surface_edges.insert(sorted(Edge{f[j], f[(j + 1) % 3]}));
    }
    for (size_t tid = 0; tid < input.input_cells.size(); ++tid)
        if (input.input_cells[tid] == 1) {
            const auto t = tet_at(input, tid);
            surface_vertices.insert(t.begin(), t.end());
            for (int a = 0; a < 4; ++a)
                for (int b = a + 1; b < 4; ++b) volume_edges.insert(sorted(Edge{t[a], t[b]}));
        }
    // Input faces/solids own their boundary edges. Only maximal one-dimensional
    // simplices seed rod paths; a shared attachment vertex is an interface port.
    for (size_t i = 0; i < static_cast<size_t>(input.tetrahedra.rows()); ++i) {
        const auto in = input_corners(input, tet_at(input, i));
        if (in.size() < 3) continue;
        surface_vertices.insert(in.begin(), in.end());
        for (size_t a = 0; a < in.size(); ++a)
            for (size_t b = a + 1; b < in.size(); ++b)
                surface_edges.insert(sorted(Edge{in[a], in[b]}));
    }
    for (size_t i = 0; i < static_cast<size_t>(input.tetrahedra.rows()); ++i) {
        if (input.offset_tet_tags[i] != 1) continue;
        const auto in = input_corners(input, tet_at(input, i));
        if (in.size() == 2 && !surface_edges.count(sorted(Edge{in[0], in[1]})))
            edges.insert(sorted(Edge{in[0], in[1]}));
    }
    if (!input.source_edges.empty()) {
        edges.clear();
        for (auto e : input.source_edges) {
            e = sorted(e);
            if (input.vertex_tags[e[0]] == 1 && input.vertex_tags[e[1]] == 1 &&
                !explicit_surface_edges.count(e) && !surface_edges.count(e) &&
                !volume_edges.count(e))
                edges.insert(e);
        }
    }
    s.surface_edges = surface_edges;
    s.surface_edges.insert(explicit_surface_edges.begin(), explicit_surface_edges.end());
    s.input_edges.assign(edges.begin(), edges.end());
    std::map<size_t, std::vector<size_t>> incident;
    double sum = 0;
    for (size_t i = 0; i < s.input_edges.size(); ++i) {
        const auto& e = s.input_edges[i];
        const double length = (position(input, e[1]) - position(input, e[0])).norm();
        require(std::isfinite(length) && length > 0, "degenerate input edge");
        sum += length;
        for (size_t v : e) incident[v].push_back(i);
    }
    for (const auto& [v, ids] : incident) {
        s.input_vertices.insert(v);
        if (surface_vertices.count(v)) s.interface_vertices.insert(v);
        if (ids.size() == 1) s.endpoints.insert(v);
        if (ids.size() == 1 && !surface_vertices.count(v)) s.free_endpoints.insert(v);
        if (ids.size() > 2) s.joints.insert(v);
    }
    s.protected_input = s.joints;
    s.protected_input.insert(s.interface_vertices.begin(), s.interface_vertices.end());
    auto path_stops = s.protected_input;
    path_stops.insert(s.endpoints.begin(), s.endpoints.end());
    std::vector<bool> visited(s.input_edges.size(), false);
    s.directed_input_edges.resize(s.input_edges.size());
    const auto follow = [&](size_t start, size_t first) {
        std::vector<size_t> path;
        size_t v = start, edge = first;
        while (!visited[edge]) {
            visited[edge] = true;
            path.push_back(edge);
            const auto e = s.input_edges[edge];
            const size_t next_vertex = e[0] == v ? e[1] : e[0];
            s.directed_input_edges[edge] = {v, next_vertex};
            v = next_vertex;
            if (path_stops.count(v)) break;
            const auto& next = incident.at(v);
            edge = next[0] == edge ? next[1] : next[0];
        }
        s.rods.push_back(std::move(path));
    };
    for (size_t v : path_stops)
        for (size_t e : incident[v])
            if (!visited[e]) follow(v, e);
    for (size_t e = 0; e < s.input_edges.size(); ++e)
        if (!visited[e]) follow(s.input_edges[e][0], e);
    s.report["rod_paths"] = nlohmann::json::array();
    for (size_t r = 0; r < s.rods.size(); ++r) {
        const auto& path = s.rods[r];
        nlohmann::json path_edges = nlohmann::json::array();
        for (size_t order = 0; order < path.size(); ++order) {
            const auto& e = s.directed_input_edges[path[order]];
            if (order > 0)
                require(
                    s.directed_input_edges[path[order - 1]][1] == e[0],
                    "discontinuous directed rod path");
            path_edges.push_back(
                {{"edge_index", path[order]},
                 {"edge_order", order},
                 {"from_vid", input.source_vertex_ids[e[0]]},
                 {"to_vid", input.source_vertex_ids[e[1]]}});
        }
        s.report["rod_paths"].push_back(
            {{"rod", r},
             {"closed",
              s.directed_input_edges[path.front()][0] == s.directed_input_edges[path.back()][1]},
             {"edges", std::move(path_edges)}});
    }
    for (size_t i = 0; i < static_cast<size_t>(input.tetrahedra.rows()); ++i) {
        const auto t = tet_at(input, i);
        if (input.offset_tet_tags[i] == 1 &&
            std::any_of(t.begin(), t.end(), [&](size_t v) { return s.protected_input.count(v); }))
            for (size_t v : t)
                if (input.vertex_tags[v] == 2) s.frozen_offset.insert(v);
    }
    s.radius = s.options.radius > 0
                   ? s.options.radius
                   : s.options.thicknessratio * (edges.empty() ? 1. : sum / edges.size());
    require(std::isfinite(s.radius) && s.radius > 0, "radius must be finite and positive");
    s.report["input_edges"] = s.input_edges.size();
    s.report["joints"] = s.joints.size();
    s.report["endpoints"] = s.endpoints.size();
    s.report["free_endpoints"] = s.free_endpoints.size();
    s.report["endpoint_protection_rule"] = "non_rod_attachments_and_branch_joints_only";
    s.report["free_endpoint_source_vids"] = nlohmann::json::array();
    for (size_t v : s.free_endpoints)
        s.report["free_endpoint_source_vids"].push_back(input.source_vertex_ids[v]);
    s.report["rods"] = s.rods.size();
    s.report["joint_vertices"] = s.joints;
    s.report["joint_source_vertex_ids"] = nlohmann::json::array();
    for (size_t v : s.joints)
        s.report["joint_source_vertex_ids"].push_back(input.source_vertex_ids[v]);
    s.report["radius"] = s.radius;
    s.report["interface_vertices"] = s.interface_vertices.size();
    s.report["unified_optimization"] = true;
}

std::vector<size_t> ordered_ring(const std::vector<Edge>& edges)
{
    std::map<size_t, std::vector<size_t>> adj;
    for (const auto& e : edges) {
        adj[e[0]].push_back(e[1]);
        adj[e[1]].push_back(e[0]);
    }
    if (adj.size() < 3 || edges.size() != adj.size()) return {};
    for (const auto& [v, ns] : adj)
        if (ns.size() != 2 || ns[0] == ns[1]) return {};
    std::vector<size_t> ring{adj.begin()->first};
    size_t previous = ring[0], next = adj.begin()->second[0];
    while (next != ring[0]) {
        if (ring.size() >= adj.size()) return {};
        ring.push_back(next);
        const auto& ns = adj.at(next);
        const size_t after = ns[0] == previous ? ns[1] : ns[0];
        previous = next;
        next = after;
    }
    return ring.size() == adj.size() ? ring : std::vector<size_t>{};
}

std::vector<Tri> rod_offset_front(
    const PrismaticMeshInput& input,
    const std::set<size_t>* parents,
    const RingSplits* splits)
{
    std::map<Tri, size_t> counts;
    auto count_faces = [&](size_t tid) {
        if (input.offset_tet_tags[tid] != 1) return;
        const auto t = tet_at(input, tid);
        for (size_t omit = 0; omit < 4; ++omit) {
            Tri f;
            size_t j = 0;
            for (size_t k = 0; k < 4; ++k)
                if (k != omit) f[j++] = t[k];
            if (!std::all_of(f.begin(), f.end(), [&](size_t v) {
                    return input.vertex_tags[v] == 2;
                }))
                continue;
            if (parents && std::none_of(f.begin(), f.end(), [&](size_t v) {
                    return parents->count(input.corr_input_vertex[v]);
                }))
                continue;
            ++counts[sorted(f)];
        }
    };
    if (parents) {
        // Every coface of a requested face is in the star of its offset vertex.
        // Ignore faces across the cut, where the local count could be incomplete.
        std::set<size_t> visited;
        for (size_t parent : *parents)
            for (size_t v : input.input_to_offset_vertices.at(parent)) {
                const auto& star =
                    splits ? splits->star(v) : input.mesh->get_one_ring_tids_for_vertex(v);
                for (size_t tid : star)
                    if (visited.insert(tid).second) count_faces(tid);
            }
    } else {
        for (size_t tid = 0; tid < input.offset_tet_tags.size(); ++tid) count_faces(tid);
    }
    std::vector<Tri> result;
    for (const auto& [f, count] : counts)
        if (count == 1) result.push_back(f);
    return result;
}

// Stellar splits change the complete volume star, including background. They
// preserve the geometric domain and every existing point. Rebuild the mesh only
// once: intermediate connectivity is used exclusively by this preparation.
void prepare_edge_based_regions(PrismaticMeshInput& input)
{
    auto& state = *input.rod_state;
    const auto axes = state.input_edges;
    std::map<Edge, size_t> axis_index;
    for (size_t i = 0; i < axes.size(); ++i) axis_index[axes[i]] = i;
    std::vector<Tet> cells;
    for (size_t tid = 0; tid < size_t(input.tetrahedra.rows()); ++tid)
        cells.push_back(tet_at(input, tid));
    auto regions = input.input_cells, band = input.offset_tet_tags;
    std::vector<bool> rod_band(cells.size());
    std::set<size_t> shell_offsets;
    for (size_t tid = 0; tid < cells.size(); ++tid) {
        rod_band[tid] = is_rod_band_tet(input, tid);
        if (band[tid] == 1 && !rod_band[tid])
            for (size_t v : cells[tid])
                if (input.vertex_tags[v] == 2) shell_offsets.insert(v);
    }
    const auto links = [&]() {
        std::vector<std::vector<Edge>> result(axes.size());
        for (size_t tid = 0; tid < cells.size(); ++tid) {
            const auto in = input_corners(input, cells[tid]);
            if (in.size() != 2) continue;
            const auto found = axis_index.find(sorted(Edge{in[0], in[1]}));
            if (found == axis_index.end()) continue;
            Edge off;
            size_t n = 0;
            for (size_t v : cells[tid])
                if (input.vertex_tags[v] == 2) off[n++] = v;
            require(n == 2 && band[tid] == 1, "source edge has a non-rod coface");
            result[found->second].push_back(off);
        }
        return result;
    };
    const auto owners = [&](const std::vector<std::vector<Edge>>& edge_links) {
        std::map<size_t, std::set<size_t>> result;
        for (size_t i = 0; i < edge_links.size(); ++i) {
            require(!ordered_ring(edge_links[i]).empty(), "source edge link is not a cycle");
            for (const auto& e : edge_links[i])
                for (size_t v : e) result[v].insert(i);
        }
        return result;
    };
    const auto excess = [](const auto& ownership) {
        size_t count = 0;
        for (const auto& [v, ids] : ownership) count += ids.size() - 1;
        return count;
    };
    const auto split = [&](Edge edge, int label, int64_t parent) {
        const size_t m = append_vertex(
            input,
            (position(input, edge[0]) + position(input, edge[1])) / 2,
            label,
            parent);
        const size_t count = cells.size();
        size_t changed = 0;
        for (size_t tid = 0; tid < count; ++tid) {
            const auto old = cells[tid];
            if (std::find(old.begin(), old.end(), edge[0]) == old.end() ||
                std::find(old.begin(), old.end(), edge[1]) == old.end())
                continue;
            Tet a = old, b = old;
            *std::find(a.begin(), a.end(), edge[0]) = m;
            *std::find(b.begin(), b.end(), edge[1]) = m;
            require(
                tet_volume_above_threshold(input.vertices, a, 0) &&
                    tet_volume_above_threshold(input.vertices, b, 0),
                "nonpositive stellar split");
            cells[tid] = a;
            cells.push_back(b);
            regions.push_back(regions[tid]);
            band.push_back(band[tid]);
            rod_band.push_back(rod_band[tid]);
            ++changed;
        }
        require(changed > 0, "split edge is absent");
        return m;
    };
    auto ownership = owners(links());
    // A shell-owned offset must keep its correspondence. Move the rod link to
    // a new point on its radial edge, before native shell cells are constructed.
    size_t shell_port_splits = 0;
    for (size_t u : shell_offsets) {
        while (ownership.count(u)) {
            const auto edge = axes[*ownership.at(u).begin()];
            const size_t end = edge[0] == size_t(input.corr_input_vertex[u]) ? edge[1] : edge[0];
            split({end, u}, 2, end);
            ++shell_port_splits;
            ownership = owners(links());
        }
    }
    const size_t shared_before = excess(ownership);
    auto operations = nlohmann::json::array();
    while (excess(ownership)) {
        const auto found = std::find_if(ownership.begin(), ownership.end(), [](const auto& item) {
            return item.second.size() > 1;
        });
        const size_t u = found->first;
        const size_t a = *found->second.begin(), b = *std::next(found->second.begin());
        size_t endpoint = axes[a][0];
        if (endpoint == axes[b][0] || endpoint == axes[b][1]) endpoint = axes[a][1];
        require(endpoint != axes[b][0] && endpoint != axes[b][1], "duplicate source edges");
        const size_t previous = excess(ownership);
        const size_t m = split({endpoint, u}, 2, endpoint);
        operations.push_back(
            {{"split_edge_vids", {input.source_vertex_ids[endpoint], input.source_vertex_ids[u]}},
             {"new_vertex_vid", input.source_vertex_ids[m]}});
        ownership = owners(links());
        require(excess(ownership) < previous, "frame separation did not reduce overlap");
    }
    // An offset point belonging to an edge port must not remain attached to an
    // unrelated centerline vertex. Such an attachment is split outside the port
    // cofaces, without changing the complete port cycle.
    size_t attachment_splits = 0;
    while (true) {
        std::set<Edge> incompatible;
        for (const auto& tet : cells)
            for (size_t v : tet) {
                if (input.vertex_tags[v] != 1) continue;
                for (size_t u : tet) {
                    const auto found = ownership.find(u);
                    if (found == ownership.end()) continue;
                    const auto axis = axes[*found->second.begin()];
                    if (axis[0] != v && axis[1] != v) incompatible.insert({v, u});
                }
            }
        if (incompatible.empty()) break;
        const auto edge = *incompatible.begin();
        split(edge, 2, edge[0]);
        ++attachment_splits;
    }
    const auto separated_links = links();
    std::vector<size_t> centers;
    input.source_edges.erase(
        std::remove_if(
            input.source_edges.begin(),
            input.source_edges.end(),
            [&](Edge e) { return axis_index.count(sorted(e)); }),
        input.source_edges.end());
    for (size_t i = 0; i < axes.size(); ++i) {
        const auto axis = axes[i];
        const size_t center = split(axis, 1, -1);
        centers.push_back(center);
        input.source_edges.push_back({axis[0], center});
        input.source_edges.push_back({center, axis[1]});
        state.section_edges[center] = sorted(Edge{center, axis[1]});
        for (const auto& e : separated_links[i])
            for (size_t v : e) {
                input.corr_input_vertex[v] = center;
                input.corr_input_vid[v] = input.source_vertex_ids[center];
            }
    }
    // Non-port front points have one incident original centerline vertex. Keep
    // this None region between adjacent ports; do not invent a fitted circle.
    std::map<size_t, std::set<size_t>> incident;
    for (const auto& tet : cells)
        for (size_t v : tet) {
            if (input.vertex_tags[v] != 1 || !state.input_vertices.count(v)) continue;
            for (size_t u : tet)
                if (input.vertex_tags[u] == 2 && !ownership.count(u) && !shell_offsets.count(u) &&
                    input.corr_input_vertex[u] >= 0 &&
                    state.input_vertices.count(size_t(input.corr_input_vertex[u])))
                    incident[u].insert(v);
        }
    for (const auto& [u, parents] : incident) {
        require(parents.size() == 1, "ambiguous None-region input vertex");
        input.corr_input_vertex[u] = *parents.begin();
        input.corr_input_vid[u] = input.source_vertex_ids[*parents.begin()];
    }
    // Split direct L--R front edges. Their new None point is owned by the
    // common original input endpoint. The defining edge-link cycles are intact.
    std::map<size_t, Edge> original_axis;
    for (size_t i = 0; i < axes.size(); ++i) original_axis[centers[i]] = axes[i];
    std::set<Edge> cross_edges;
    for (const auto& tet : cells)
        for (size_t a : tet)
            for (size_t b : tet) {
                if (a >= b || !ownership.count(a) || !ownership.count(b)) continue;
                if (*ownership.at(a).begin() != *ownership.at(b).begin())
                    cross_edges.insert({a, b});
            }
    size_t cross_splits = 0;
    for (const auto& edge : cross_edges) {
        const auto a = original_axis.at(input.corr_input_vertex[edge[0]]);
        const auto b = original_axis.at(input.corr_input_vertex[edge[1]]);
        std::vector<size_t> common;
        std::set_intersection(a.begin(), a.end(), b.begin(), b.end(), std::back_inserter(common));
        if (common.size() != 1) continue; // Unrelated exterior/background adjacency.
        split(edge, 2, common[0]);
        ++cross_splits;
    }
    double old_volume = 0, new_volume = 0;
    size_t returned = 0;
    const auto volume = [&](const Tet& t) {
        const Vector3d a = position(input, t[1]) - position(input, t[0]);
        const Vector3d b = position(input, t[2]) - position(input, t[0]);
        const Vector3d c = position(input, t[3]) - position(input, t[0]);
        return a.dot(b.cross(c)) / 6;
    };
    for (size_t tid = 0; tid < cells.size(); ++tid) {
        if (band[tid] != 1 || !rod_band[tid]) continue;
        old_volume += volume(cells[tid]);
        if (input_corners(input, cells[tid]).empty()) {
            band[tid] = -1;
            ++returned;
        } else
            new_volume += volume(cells[tid]);
    }
    input.tetrahedra.resize(cells.size(), 4);
    for (size_t tid = 0; tid < cells.size(); ++tid)
        for (int j = 0; j < 4; ++j) input.tetrahedra(tid, j) = cells[tid][j];
    input.input_cells = std::move(regions);
    input.offset_tet_tags = std::move(band);
    input.input_to_offset_vertices.assign(input.vertices.rows(), {});
    for (size_t v : input.offset_vertices)
        input.input_to_offset_vertices.at(input.corr_input_vertex[v]).push_back(v);
    rebuild(input);
    // Structural refinement is allowed at junctions, but later collapse/swap
    // operations must preserve the refined joint stars and their coordinates.
    input.junction_protection.reset();
    initialize_junction_protection(input);
    state.report["edge_based_preparation"] = {
        {"original_source_edges", axes.size()},
        {"shared_frame_vertex_incidences_before", shared_before},
        {"shared_frame_vertex_incidences_after", 0},
        {"frame_separation_splits", operations.size()},
        {"operations", operations},
        {"incompatible_attachment_splits", attachment_splits},
        {"midpoint_sections", centers.size()},
        {"shell_port_separation_splits", shell_port_splits},
        {"direct_port_edge_splits", cross_splits},
        {"returned_outer_tets_to_background", returned},
        {"original_band_volume", old_volume},
        {"reselected_band_volume", new_volume},
        {"existing_coordinates_preserved", true}};
    logger().info(
        "Edge-based rod preparation: {} closed sections, {} separation splits, {} cross splits; "
        "band volume {} -> {}",
        centers.size(),
        operations.size(),
        cross_splits,
        old_volume,
        new_volume);
}

struct VertexRegion
{
    std::set<size_t> vertices;
    std::set<Edge> edges;
    std::set<Tri> triangles;
};
struct RegionSurface
{
    std::map<size_t, VertexRegion> regions;
    std::map<size_t, std::set<size_t>> adjacent;
    std::map<Edge, std::set<size_t>> opposite;
};
RegionSurface region_surface(
    const PrismaticMeshInput& input,
    const std::set<size_t>* parents = nullptr,
    const RingSplits* splits = nullptr)
{
    RegionSurface result;
    for (const auto& f : rod_offset_front(input, parents, splits)) {
        for (size_t v : f) {
            const auto parent = input.corr_input_vertex[v];
            if (parent >= 0 && input.rod_state->input_vertices.count(parent))
                result.regions[parent].vertices.insert(v);
        }
        for (size_t j = 0; j < 3; ++j) {
            const size_t a = f[j], b = f[(j + 1) % 3], c = f[(j + 2) % 3];
            result.adjacent[a].insert(b);
            result.adjacent[b].insert(a);
            result.opposite[sorted(Edge{a, b})].insert(c);
            const auto parent = input.corr_input_vertex[a];
            if (parent >= 0 && parent == input.corr_input_vertex[b] &&
                input.rod_state->input_vertices.count(parent))
                result.regions[parent].edges.insert(sorted(Edge{a, b}));
        }
        const auto parent = input.corr_input_vertex[f[0]];
        if (parent >= 0 && parent == input.corr_input_vertex[f[1]] &&
            parent == input.corr_input_vertex[f[2]] &&
            input.rod_state->input_vertices.count(parent))
            result.regions[parent].triangles.insert(sorted(f));
    }
    return result;
}
bool valid_region_complex(const VertexRegion& r)
{
    if (r.vertices.size() < 3 || r.vertices.size() + r.triangles.size() != r.edges.size())
        return false;
    std::map<size_t, std::set<size_t>> adj;
    for (const auto& e : r.edges) {
        adj[e[0]].insert(e[1]);
        adj[e[1]].insert(e[0]);
    }
    std::set<size_t> visited{*r.vertices.begin()};
    std::vector<size_t> queue{*r.vertices.begin()};
    for (size_t i = 0; i < queue.size(); ++i)
        for (size_t v : adj[queue[i]])
            if (visited.insert(v).second) queue.push_back(v);
    return visited == r.vertices;
}
std::vector<size_t> region_ring(const VertexRegion& r)
{
    if (!r.triangles.empty() || !valid_region_complex(r)) return {};
    const auto ring = ordered_ring(std::vector<Edge>(r.edges.begin(), r.edges.end()));
    return ring.size() == r.vertices.size() ? ring : std::vector<size_t>{};
}
bool collapse_preserves_region(const VertexRegion& r, size_t removed, size_t survivor)
{
    VertexRegion next;
    next.vertices = r.vertices;
    next.vertices.erase(removed);
    for (auto e : r.edges) {
        for (auto& v : e)
            if (v == removed) v = survivor;
        if (e[0] != e[1]) next.edges.insert(sorted(e));
    }
    for (auto f : r.triangles) {
        for (auto& v : f)
            if (v == removed) v = survivor;
        if (std::set<size_t>(f.begin(), f.end()).size() == 3) next.triangles.insert(sorted(f));
    }
    return next.triangles.size() <= r.triangles.size() && valid_region_complex(next);
}
nlohmann::json region_report(const PrismaticMeshInput& input, const RegionSurface& surface)
{
    auto result = nlohmann::json::array();
    for (const auto& [parent, r] : surface.regions) {
        const auto ring = region_ring(r);
        std::vector<int64_t> ids;
        for (size_t v : ring) ids.push_back(input.source_vertex_ids[v]);
        result.push_back(
            {{"center_vid", input.source_vertex_ids[parent]},
             {"vertices", r.vertices.size()},
             {"edges", r.edges.size()},
             {"faces", r.triangles.size()},
             {"euler",
              int64_t(r.vertices.size()) - int64_t(r.edges.size()) + int64_t(r.triangles.size())},
             {"protected", input.rod_state->protected_input.count(parent) != 0},
             {"cycle", !ring.empty()},
             {"ring_vids", ids}});
    }
    return result;
}
size_t collapse_vertex_regions(PrismaticMeshInput& input)
{
    auto& state = *input.rod_state;
    const auto initial = region_surface(input);
    evaluate_target_positions(input, state.options.thicknessratio);
    std::map<size_t, std::vector<size_t>> neighbors;
    for (const auto& e : state.input_edges) {
        neighbors[e[0]].push_back(e[1]);
        neighbors[e[1]].push_back(e[0]);
    }
    // Match the global sort, including all tie breakers. A failed direction
    // cannot become viable until the topology at one of its endpoints changes.
    using Candidate = std::tuple<double, size_t, size_t, size_t>;
    std::set<Candidate> pending;
    std::map<size_t, std::vector<Candidate>> by_parent;
    auto enqueue = [&](size_t parent, const VertexRegion& r, const RegionSurface& surface) {
        if (neighbors[parent].size() != 2 || state.protected_input.count(parent) ||
            !valid_region_complex(r) || !region_ring(r).empty())
            return;
        const Vector3d center = position(input, parent);
        const Vector3d axis =
            (position(input, neighbors[parent][1]) - position(input, neighbors[parent][0]))
                .normalized();
        for (const auto& e : r.edges) {
            if (state.frozen_offset.count(e[0]) || state.frozen_offset.count(e[1]) ||
                !junction_collapse_allowed(input, e[0]) || !junction_collapse_allowed(input, e[1]))
                continue;
            const auto& opposite = surface.opposite.at(e);
            if (opposite.size() != 2) continue;
            std::set<size_t> common;
            const auto& a = surface.adjacent.at(e[0]);
            const auto& b = surface.adjacent.at(e[1]);
            std::set_intersection(
                a.begin(),
                a.end(),
                b.begin(),
                b.end(),
                std::inserter(common, common.end()));
            if (common != opposite || !collapse_preserves_region(r, e[0], e[1])) continue;
            Vector3d x = position(input, e[0]) - center, y = position(input, e[1]) - center;
            x -= axis * x.dot(axis);
            y -= axis * y.dot(axis);
            if (!(x.norm() > 0 && y.norm() > 0)) continue;
            const double angle = std::acos(std::clamp(x.normalized().dot(y.normalized()), -1., 1.));
            const double length = (position(input, e[0]) - position(input, e[1])).norm();
            const Candidate candidate{
                angle * angle + .001 * length / state.radius,
                parent,
                e[0],
                e[1]};
            pending.insert(candidate);
            by_parent[parent].push_back(candidate);
        }
    };
    for (const auto& [parent, r] : initial.regions) enqueue(parent, r, initial);

    size_t accepted = 0, attempts = 0;
    auto operations = nlohmann::json::array();
    state.collapsing_regions = true;
    const size_t budget = input.offset_vertices.size();
    detail::CollapsePass pass;
    while (!pending.empty() && accepted < budget) {
        const auto [cost, parent, a, b] = *pending.begin();
        pending.erase(pending.begin());
        for (int side = 0; side < 2; ++side) {
            const size_t removed = side ? b : a, survivor = side ? a : b;
            ++attempts;
            if (!detail::collapse_in_pass(
                    input,
                    removed,
                    survivor,
                    state.options.min_tet_volume,
                    pass))
                continue;
            operations.push_back(
                {{"center_vid", input.source_vertex_ids[parent]},
                 {"removed_vid", input.source_vertex_ids[removed]},
                 {"survivor_vid", input.source_vertex_ids[survivor]}});
            ++accepted;

            // Include background neighbors: their volume/link tests can change
            // even if the triangles on the offset front are unchanged.
            std::set<size_t> dirty;
            for (size_t v : pass.affected_vertices) {
                const auto p = input.corr_input_vertex[v];
                if (p >= 0 && state.input_vertices.count(p)) dirty.insert(p);
            }
            const auto local = region_surface(input, &dirty);
            for (size_t p : dirty) {
                auto& previous = by_parent[p];
                for (const auto& c : previous) pending.erase(c);
                previous.clear();
                const auto it = local.regions.find(p);
                if (it != local.regions.end()) enqueue(p, it->second, local);
            }
            break;
        }
    }
    pass.finish(input);
    state.collapsing_regions = false;
    const auto final = region_surface(input);
    auto& report = state.report["vertex_regions"];
    if (!report.contains("initial_regions"))
        report["initial_regions"] = region_report(input, initial);
    report["regions"] = region_report(input, final);
    report["passes"].push_back(
        {{"collapses", accepted}, {"attempts", attempts}, {"operations", operations}});
    report["original_correspondence_preserved"] = true;
    size_t rings = 0, regular = 0;
    for (const auto& [parent, r] : final.regions)
        if (neighbors[parent].size() == 2) {
            ++regular;
            rings += !region_ring(r).empty();
        }
    report["regular_regions"] = regular;
    report["regular_cycles"] = rings;
    logger().info(
        "Rod regions: {} collapses, {} / {} regular regions are cycles",
        accepted,
        rings,
        regular);
    return accepted;
}

Vector3d normal_basis(const Vector3d& t);

// Centerline connectivity stays fixed throughout degree alignment. Keep the
// original edge order for both quaternion averaging and frame ownership.
struct FrameGraph
{
    std::map<size_t, std::vector<size_t>> incident;
    std::vector<size_t> rod, order;

    explicit FrameGraph(const RodMeshState& s)
        : rod(s.input_edges.size())
        , order(s.input_edges.size())
    {
        for (size_t i = 0; i < s.input_edges.size(); ++i)
            for (size_t v : s.input_edges[i]) incident[v].push_back(i);
        for (size_t r = 0; r < s.rods.size(); ++r)
            for (size_t k = 0; k < s.rods[r].size(); ++k) {
                const size_t e = s.rods[r][k];
                rod[e] = r;
                order[e] = k;
            }
    }
};

struct FrameUpdate
{
    std::set<size_t> paths, centers;

    FrameUpdate(
        const PrismaticMeshInput& input,
        const FrameGraph& graph,
        const std::set<size_t>& affected)
    {
        const auto& s = *input.rod_state;
        for (size_t v : affected) {
            const auto p = input.vertex_tags[v] == 1 ? int64_t(v) : input.corr_input_vertex[v];
            if (p < 0 || !graph.incident.count(p)) continue;
            for (size_t i : graph.incident.at(p)) paths.insert(graph.rod[i]);
        }
        // Phase transport couples the entire path. At a shared endpoint we
        // average all incident edges, including those on unchanged paths.
        for (size_t r : paths)
            for (size_t i : s.rods[r])
                centers.insert(s.input_edges[i].begin(), s.input_edges[i].end());
    }
};

void build_edge_and_vertex_frames(
    PrismaticMeshInput& input,
    const std::map<Edge, std::vector<Edge>>& links,
    const FrameGraph& graph,
    const FrameUpdate* update)
{
    auto& s = *input.rod_state;
    s.edge_frames.resize(s.input_edges.size());
    auto build_path = [&](const auto& path) {
        Eigen::Quaterniond previous = Eigen::Quaterniond::Identity();
        Vector3d previous_t = Vector3d::Zero();
        for (size_t index : path) {
            const auto& directed = s.directed_input_edges[index];
            const Vector3d t =
                (position(input, directed[1]) - position(input, directed[0])).normalized();
            Eigen::Matrix3d basis;
            basis.col(0) = normal_basis(t);
            basis.col(1) = t.cross(basis.col(0));
            basis.col(2) = t;
            const Eigen::Quaterniond transported =
                previous_t.isZero() ? Eigen::Quaterniond(basis)
                                    : Eigen::Quaterniond::FromTwoVectors(previous_t, t) * previous;
            auto& result = s.edge_frames[index];
            result.rotation = transported.normalized();
            const auto found = links.find(s.input_edges[index]);
            auto ring = found == links.end() ? std::vector<size_t>{} : ordered_ring(found->second);
            result.degree = ring.size();
            result.from_link = !ring.empty();
            if (!ring.empty()) {
                const Vector3d center =
                    (position(input, directed[0]) + position(input, directed[1])) / 2;
                Vector3d area = Vector3d::Zero();
                for (size_t k = 0; k < ring.size(); ++k)
                    area += (position(input, ring[k]) - center)
                                .cross(position(input, ring[(k + 1) % ring.size()]) - center);
                if (area.dot(t) < 0) std::reverse(ring.begin() + 1, ring.end());
                const Vector3d x = basis.col(0), y = basis.col(1);
                double real = 0, imag = 0;
                for (size_t k = 0; k < ring.size(); ++k) {
                    const Vector3d radial = position(input, ring[k]) - center;
                    const double angle =
                        std::atan2(radial.dot(y), radial.dot(x)) - 2 * pi * k / ring.size();
                    real += std::cos(angle);
                    imag += std::sin(angle);
                }
                const Eigen::Quaterniond fitted =
                    Eigen::Quaterniond(basis) *
                    Eigen::AngleAxisd(std::atan2(imag, real), Vector3d::UnitZ());
                double best = std::numeric_limits<double>::infinity();
                for (size_t shift = 0; shift < ring.size(); ++shift) {
                    const Eigen::Quaterniond candidate =
                        fitted * Eigen::AngleAxisd(2 * pi * shift / ring.size(), Vector3d::UnitZ());
                    const double cost = transported.angularDistance(candidate);
                    if (cost < best) {
                        best = cost;
                        result.rotation = candidate.normalized();
                    }
                }
            }
            if (!previous_t.isZero() && previous.dot(result.rotation) < 0)
                result.rotation.coeffs() *= -1;
            previous = result.rotation;
            previous_t = t;
        }
    };
    if (!update) {
        for (const auto& path : s.rods) build_path(path);
        average_rod_vertex_frames(s);
        return;
    }
    for (size_t r : update->paths) build_path(s.rods[r]);
    for (size_t v : update->centers) {
        std::vector<Eigen::Quaterniond> rotations;
        for (size_t i : graph.incident.at(v))
            rotations.push_back(s.edge_frames[i].rotation.normalized());
        s.vertex_rotations[v] = mean_rotation(rotations, s.options.edge_based);
    }
}

void index_valid_frames(RodMeshState& s)
{
    s.vertex_frame.clear();
    for (size_t i = 0; i < s.frames.size(); ++i)
        if (s.frames[i].valid) s.vertex_frame[s.frames[i].center] = i;
}

void extract_frames(
    PrismaticMeshInput& input,
    bool preserve_rotations,
    const FrameGraph& graph,
    const FrameUpdate* update,
    const RingSplits* splits = nullptr)
{
    auto& s = *input.rod_state;
    // Retain material labels when only geometry changes. Re-fitting the cyclic
    // origin after a partial relocation would change correspondence between
    // already aligned sections. An intentional pose update still reindexes.
    using CycleKey = std::pair<size_t, std::vector<size_t>>;
    std::map<CycleKey, std::pair<Eigen::Quaterniond, std::vector<size_t>>> material_cycles;
    const auto locate = [&](size_t v) {
        return std::lower_bound(
            s.frames.begin(),
            s.frames.end(),
            v,
            [](const RodFrame& f, size_t center) { return f.center < center; });
    };
    const auto remember = [&](const RodFrame& f) {
        if (f.valid)
            material_cycles.emplace(
                CycleKey{f.center, sorted(f.ring)},
                std::make_pair(f.rotation, f.ring));
    };
    if (preserve_rotations) {
        if (update) {
            for (size_t v : update->centers) {
                const auto it = locate(v);
                if (it != s.frames.end() && it->center == v) remember(*it);
            }
        } else {
            for (const auto& f : s.frames) remember(f);
        }
    }
    std::map<Edge, std::vector<Edge>> links;
    const auto collect = [&](size_t i) {
        if (input.offset_tet_tags[i] != 1) return;
        const auto t = tet_at(input, i);
        const auto in = input_corners(input, t);
        if (in.size() != 2) return;
        Edge off;
        size_t n = 0;
        for (size_t v : t)
            if (input.vertex_tags[v] == 2 && n < 2) off[n++] = v;
        if (n == 2) links[sorted(Edge{in[0], in[1]})].push_back(off);
    };
    if (update) {
        // Both input corners see each link in row order. Visit each tet
        // through just one of them, retaining that order even during splits.
        std::set<size_t> visited;
        for (size_t v : update->centers) {
            const auto& star =
                splits ? splits->star(v) : input.mesh->get_one_ring_tids_for_vertex(v);
            for (size_t i : star)
                if (visited.insert(i).second) collect(i);
        }
    } else {
        for (size_t i = 0; i < size_t(input.tetrahedra.rows()); ++i) collect(i);
    }
    const auto edge_frames = preserve_rotations ? s.edge_frames : std::vector<RodEdgeFrame>{};
    const auto rotations = preserve_rotations ? s.vertex_rotations : decltype(s.vertex_rotations){};
    build_edge_and_vertex_frames(input, links, graph, update);
    if (preserve_rotations) {
        for (size_t i = 0; i < edge_frames.size(); ++i)
            s.edge_frames[i].rotation = edge_frames[i].rotation;
        s.vertex_rotations = rotations;
    }
    if (!update) s.frames.clear();
    const auto orient_frame = [&](RodFrame& f) {
        f.rotation = s.vertex_rotations.at(f.center);
        f.tangent = f.rotation * Vector3d::UnitZ();
        Vector3d area = Vector3d::Zero();
        for (size_t k = 0; k < f.ring.size(); ++k)
            area += (position(input, f.ring[k]) - position(input, f.center))
                        .cross(
                            position(input, f.ring[(k + 1) % f.ring.size()]) -
                            position(input, f.center));
        if (area.dot(f.tangent) < 0) std::reverse(f.ring.begin() + 1, f.ring.end());
        // Existing cycles retain their transported material labels. A new
        // cycle (or intentional pose change) fits degree zero to that field,
        // rather than using the smallest vertex ID as its cyclic origin.
        size_t shift = 0;
        bool preserved_cycle = false;
        const auto previous = material_cycles.find({f.center, sorted(f.ring)});
        if (previous != material_cycles.end() &&
            (s.options.edge_based || previous->second.first.angularDistance(f.rotation) < 1e-12)) {
            const auto& expected = previous->second.second;
            const auto zero = std::find(f.ring.begin(), f.ring.end(), expected.front());
            if (zero != f.ring.end()) {
                auto cycle = f.ring;
                std::rotate(cycle.begin(), cycle.begin() + (zero - f.ring.begin()), cycle.end());
                if (cycle == expected) {
                    shift = zero - f.ring.begin();
                    preserved_cycle = true;
                }
            }
        }
        double best = std::numeric_limits<double>::infinity();
        for (size_t j = 0; !preserved_cycle && j < f.ring.size(); ++j) {
            double cost = 0;
            for (size_t k = 0; k < f.ring.size(); ++k) {
                const double angle = 2 * pi * k / f.ring.size();
                const Vector3d target =
                    position(input, f.center) +
                    s.radius * (f.rotation * Vector3d(std::cos(angle), std::sin(angle), 0));
                cost += (position(input, f.ring[(k + j) % f.ring.size()]) - target).squaredNorm();
            }
            if (cost < best) {
                best = cost;
                shift = j;
            }
        }
        std::rotate(f.ring.begin(), f.ring.begin() + shift, f.ring.end());
        if (s.protected_input.count(f.center))
            f.reason = "protected_rod_connection";
        else if (
            !s.section_edges.count(f.center) &&
            std::any_of(f.ring.begin(), f.ring.end(), [&](size_t v) {
                return s.frozen_offset.count(v) || !junction_collapse_allowed(input, v);
            }))
            f.reason = "protected_joint_one_ring";
        else
            f.valid = true;
    };
    auto surface = region_surface(input, update ? &update->centers : nullptr, splits);
    if (update) {
        for (size_t v : update->centers) {
            if (s.section_edges.count(v)) surface.regions[v];
            if (!surface.regions.count(v)) {
                const auto it = locate(v);
                if (it != s.frames.end() && it->center == v) s.frames.erase(it);
            }
        }
    } else {
        for (const auto& [center, edge] : s.section_edges) surface.regions[center];
    }
    // A free end's region is a disk, including its offset cone cap. Its material
    // ring is the boundary against the neighboring region, not the whole disk.
    std::map<size_t, std::set<Edge>> end_rims;
    for (const auto& [edge, opposite] : surface.opposite) {
        const auto parent = input.corr_input_vertex[edge[0]];
        if (parent < 0 || parent != input.corr_input_vertex[edge[1]] ||
            !s.free_endpoints.count(parent))
            continue;
        for (size_t v : opposite) {
            const auto other = input.corr_input_vertex[v];
            if (other >= 0 && other != parent &&
                std::binary_search(
                    s.input_edges.begin(),
                    s.input_edges.end(),
                    sorted(Edge{size_t(parent), size_t(other)})))
                end_rims[parent].insert(edge);
        }
    }
    for (const auto& [center, region] : surface.regions) {
        if (update && !update->centers.count(center)) continue;
        const auto found_edge = graph.incident.find(center);
        if (found_edge == graph.incident.end()) continue;
        const size_t e = found_edge->second.front();
        RodFrame frame;
        frame.edge = s.input_edges[e];
        frame.edge_index = e;
        frame.center = center;
        frame.rod = graph.rod[e];
        frame.order = graph.order[e];
        frame.ring = region_ring(region);
        if (s.section_edges.count(center)) {
            const auto found = links.find(s.section_edges.at(center));
            frame.ring = found == links.end() ? std::vector<size_t>{} : ordered_ring(found->second);
        }
        if (frame.ring.empty() && s.free_endpoints.count(center)) {
            const auto& rim = end_rims[center];
            frame.ring = ordered_ring(std::vector<Edge>(rim.begin(), rim.end()));
        }
        frame.initial_degree = frame.ring.size();
        if (frame.ring.empty())
            frame.reason = "region_not_single_cycle";
        else
            orient_frame(frame);
        if (!update) {
            s.frames.push_back(std::move(frame));
        } else {
            const auto it = locate(center);
            if (it != s.frames.end() && it->center == center)
                *it = std::move(frame);
            else
                s.frames.insert(it, std::move(frame));
        }
    }
    if (!update) index_valid_frames(s);
}

void extract_frames(PrismaticMeshInput& input, bool preserve_rotations = false)
{
    extract_frames(input, preserve_rotations, FrameGraph(*input.rod_state), nullptr);
}

size_t equalize_degrees(PrismaticMeshInput& input, bool preserve_rotations = false)
{
    auto& s = *input.rod_state;
    const FrameGraph graph(s);
    std::vector<size_t> target(s.rods.size(), 0);
    const auto eligible = [&](const RodFrame& f) { return f.valid; };
    for (const auto& f : s.frames)
        if (eligible(f)) target[f.rod] = std::max(target[f.rod], f.ring.size());
    if (s.options.edge_based && s.options.iterations > 0) {
        // Use the typical section degree, instead of refining an entire path
        // to the largest transitional ring. First try checked local collapses;
        // sections that cannot reach the target remain explicit tet fallbacks.
        std::vector<std::vector<size_t>> degrees(s.rods.size());
        for (const auto& f : s.frames)
            if (f.valid && s.section_edges.count(f.center)) degrees[f.rod].push_back(f.ring.size());
        for (size_t r = 0; r < degrees.size(); ++r) {
            auto& d = degrees[r];
            if (d.empty()) continue;
            std::sort(d.begin(), d.end());
            target[r] = std::max(size_t(3), d[d.size() / 2]);
        }
        evaluate_target_positions(input, s.options.thicknessratio);
        s.collapsing_regions = true;
        size_t collapsed = 0;
        detail::CollapsePass pass;
        for (size_t index = 0; index < s.frames.size(); ++index) {
            while (index < s.frames.size() && s.frames[index].valid &&
                   s.frames[index].ring.size() > target[s.frames[index].rod]) {
                const auto f = s.frames[index];
                std::vector<std::pair<double, Edge>> candidates;
                for (size_t k = 0; k < f.ring.size(); ++k) {
                    const Edge e{f.ring[k], f.ring[(k + 1) % f.ring.size()]};
                    candidates.push_back(
                        {(position(input, e[0]) - position(input, e[1])).squaredNorm(), e});
                }
                std::sort(candidates.begin(), candidates.end());
                bool accepted = false;
                for (const auto& [cost, edge] : candidates) {
                    for (int direction = 0; direction < 2; ++direction) {
                        if (!detail::collapse_in_pass(
                                input,
                                edge[direction],
                                edge[1 - direction],
                                s.options.min_tet_volume,
                                pass))
                            continue;
                        ++collapsed;
                        accepted = true;
                        const FrameUpdate update(input, graph, pass.affected_vertices);
                        extract_frames(input, preserve_rotations, graph, &update);
                        break;
                    }
                    if (accepted) break;
                }
                if (!accepted) break;
            }
        }
        pass.finish(input);
        index_valid_frames(s);
        s.collapsing_regions = false;
        s.report["ring_degree_collapses"] =
            s.report.value("ring_degree_collapses", size_t(0)) + collapsed;
        // A collapse target is only a coarsening preference. The surviving
        // largest ring defines the actual common degree, reached by full-star
        // refinement of smaller rings, including fixed-geometry joint ports.
        std::fill(target.begin(), target.end(), 0);
        for (const auto& f : s.frames)
            if (eligible(f)) target[f.rod] = std::max(target[f.rod], f.ring.size());
    }
    s.report["target_degrees"] = target;
    nlohmann::json operations = nlohmann::json::array();
    size_t splits = 0, blocked = 0;
    RingSplits refinement(input);
    for (size_t index = 0; index < s.frames.size(); ++index) {
        while (index < s.frames.size() && eligible(s.frames[index]) &&
               s.frames[index].ring.size() < target[s.frames[index].rod]) {
            const auto f = s.frames[index];
            std::vector<std::pair<double, Edge>> candidates;
            for (size_t k = 0; k < f.ring.size(); ++k) {
                const size_t a = f.ring[k], b = f.ring[(k + 1) % f.ring.size()];
                Vector3d x = position(input, a) - position(input, f.center);
                Vector3d y = position(input, b) - position(input, f.center);
                x -= f.tangent * x.dot(f.tangent);
                y -= f.tangent * y.dot(f.tangent);
                double angle = std::atan2(f.tangent.dot(x.cross(y)), x.dot(y));
                if (angle <= 0) angle += 2 * pi;
                candidates.push_back({-angle, {a, b}});
            }
            std::sort(candidates.begin(), candidates.end());
            bool accepted = false;
            for (const auto& [angle, edge] : candidates) {
                if (refinement.split(edge, s.options.min_tet_volume)) {
                    accepted = true;
                    ++splits;
                    operations.push_back(
                        {{"center_vid", input.source_vertex_ids[f.center]},
                         {"degree_before", f.ring.size()},
                         {"target_degree", target[f.rod]},
                         {"split_edge_vids",
                          {input.source_vertex_ids[edge[0]], input.source_vertex_ids[edge[1]]}},
                         {"new_vertex_vid", input.source_vertex_ids.back()}});
                    // Refresh the initial protection snapshot after coarsening.
                    // Layered centers can be offsets, so never defer their refresh.
                    if (splits == 1 || !input.layered_junction_vertices.empty()) {
                        refinement.finish();
                        extract_frames(input, preserve_rotations, graph, nullptr);
                    } else {
                        const FrameUpdate update(input, graph, refinement.affected);
                        extract_frames(input, preserve_rotations, graph, &update, &refinement);
                    }
                    break;
                }
            }
            if (!accepted) {
                ++blocked;
                break;
            }
        }
    }
    refinement.finish();
    index_valid_frames(s);
    s.report["ring_edge_splits"] = s.report.value("ring_edge_splits", size_t(0)) + splits;
    s.report["degree_alignment_blocked"] = blocked;
    nlohmann::json remaining = nlohmann::json::array();
    for (auto& f : s.frames)
        if (f.valid && f.ring.size() != target[f.rod]) {
            // A valid section can still match an adjacent section of the same
            // degree when the rod-wide target is blocked by a fixed junction.
            f.reason = "degree_alignment_limited";
            remaining.push_back(
                {{"center_vid", input.source_vertex_ids[f.center]},
                 {"degree", f.ring.size()},
                 {"target_degree", target[f.rod]}});
        }
    s.report["degree_alignment_passes"].push_back(
        {{"splits", splits}, {"operations", operations}, {"remaining_frames", remaining}});
    return splits;
}

Vector3d normal_basis(const Vector3d& t)
{
    int axis = 0;
    t.cwiseAbs().minCoeff(&axis);
    Vector3d d = Vector3d::Unit(axis);
    return (d - t * d.dot(t)).normalized();
}

void relocate_frames(PrismaticMeshInput& input)
{
    auto& s = *input.rod_state;
    const size_t count = s.frames.size();
    size_t fitted = 0, limited = 0;
    double worst_remaining = 0;
    // Use the material degree indices assigned during frame extraction. Neither
    // the poses nor the correspondence may be reselected during relocation.
    for (size_t i = 0; i < count; ++i) {
        auto& f = s.frames[i];
        if (!f.valid) continue;
        std::vector<Vector3d> old, target;
        for (size_t k = 0; k < f.ring.size(); ++k) {
            old.push_back(position(input, f.ring[k]));
            const double angle = 2 * pi * k / f.ring.size();
            target.push_back(
                position(input, f.center) +
                s.radius * (f.rotation * Vector3d(std::cos(angle), std::sin(angle), 0)));
        }
        std::set<size_t> incident;
        for (size_t v : f.ring)
            for (size_t t : input.mesh->get_one_ring_tids_for_vertex(v)) incident.insert(t);
        double alpha = 1;
        bool accepted = false;
        for (int backtrack = 0; backtrack <= 24; ++backtrack, alpha *= 0.5) {
            for (size_t k = 0; k < f.ring.size(); ++k)
                input.vertices.row(f.ring[k]) = (old[k] + alpha * (target[k] - old[k])).transpose();
            accepted = std::all_of(incident.begin(), incident.end(), [&](size_t t) {
                return tet_volume_above_threshold(
                    input.vertices,
                    tet_at(input, t),
                    input.offset_tet_tags[t] == 1 ? s.options.min_tet_volume : 0);
            });
            if (accepted) break;
        }
        if (!accepted) {
            alpha = 0;
            for (size_t k = 0; k < f.ring.size(); ++k)
                input.vertices.row(f.ring[k]) = old[k].transpose();
        }
        if (alpha == 1)
            ++fitted;
        else
            ++limited;
        for (size_t k = 0; k < f.ring.size(); ++k)
            worst_remaining =
                std::max(worst_remaining, (position(input, f.ring[k]) - target[k]).norm());
    }
    s.report["circular_frames"] = fitted;
    s.report["relocation_limited_frames"] = limited;
    s.report["maximum_target_displacement_remaining"] = worst_remaining;
}

void flatten_rod_frames(PrismaticMeshInput& input)
{
    auto& state = *input.rod_state;
    size_t flattened = 0, blocked = 0;
    for (const auto& frame : state.frames) {
        if (!frame.valid) continue;
        const Vector3d center = position(input, frame.center);
        std::vector<Vector3d> old;
        std::set<size_t> incident;
        for (size_t v : frame.ring) {
            old.push_back(position(input, v));
            const Vector3d radial = position(input, v) - center;
            input.vertices.row(v) =
                (position(input, v) - frame.tangent * radial.dot(frame.tangent)).transpose();
            for (size_t tid : input.mesh->get_one_ring_tids_for_vertex(v)) incident.insert(tid);
        }
        const bool positive = std::all_of(incident.begin(), incident.end(), [&](size_t tid) {
            return tet_volume_above_threshold(
                input.vertices,
                tet_at(input, tid),
                input.offset_tet_tags[tid] == 1 ? state.options.min_tet_volume : 0);
        });
        if (positive)
            ++flattened;
        else {
            ++blocked;
            for (size_t k = 0; k < frame.ring.size(); ++k)
                input.vertices.row(frame.ring[k]) = old[k].transpose();
        }
    }
    state.report["planar_frames"] = {{"completed", flattened}, {"blocked", blocked}};
}

void record_rod_frames(const PrismaticMeshInput& input)
{
    auto& s = *input.rod_state;
    s.report["vertex_frame_rule"] = s.mapping_locked ? "continuous_transported_material_direction"
                                                     : "equal_weight_incident_edge_quaternion_mean";
    s.report["edge_frame_field_role"] =
        "initial_geometry_reference; corrected section poses are stored in frames";
    s.report["edge_frames"] = nlohmann::json::array();
    std::map<size_t, std::vector<size_t>> incident;
    for (size_t i = 0; i < s.edge_frames.size(); ++i) {
        const auto& q = s.edge_frames[i].rotation;
        const auto& e = s.directed_input_edges[i];
        s.report["edge_frames"].push_back(
            {{"index", i},
             {"from_vid", input.source_vertex_ids[e[0]]},
             {"to_vid", input.source_vertex_ids[e[1]]},
             {"quaternion_wxyz", {q.w(), q.x(), q.y(), q.z()}},
             {"degree", s.edge_frames[i].degree},
             {"from_link", s.edge_frames[i].from_link}});
        for (size_t v : e) incident[v].push_back(i);
    }
    s.report["vertex_frames"] = nlohmann::json::array();
    for (const auto& [v, q] : s.vertex_rotations) {
        const Vector3d normal = q * Vector3d::UnitZ();
        s.report["vertex_frames"].push_back(
            {{"center_vid", input.source_vertex_ids[v]},
             {"incident_edges", incident.at(v)},
             {"quaternion_wxyz", {q.w(), q.x(), q.y(), q.z()}},
             {"normal", {normal.x(), normal.y(), normal.z()}}});
    }
    s.report["frames"] = nlohmann::json::array();
    for (size_t i = 0; i < s.frames.size(); ++i) {
        const auto& f = s.frames[i];
        const auto& directed = s.directed_input_edges[f.edge_index];
        s.report["frames"].push_back(
            {{"input_edge", f.edge},
             {"input_edge_vids",
              {input.source_vertex_ids[f.edge[0]], input.source_vertex_ids[f.edge[1]]}},
             {"center", f.center},
             {"center_vid", nlohmann::json(input.source_vertex_ids[f.center])},
             {"role",
              s.options.edge_based
                  ? (s.mapping_controls.count(f.center) ? "section_control" : "transition_ring")
                  : "vertex_frame"},
             {"degree", f.ring.size()},
             {"rod", f.rod},
             {"edge_order", f.order},
             {"edge_index", f.edge_index},
             {"from_vid", input.source_vertex_ids[directed[0]]},
             {"to_vid", input.source_vertex_ids[directed[1]]},
             {"tangent", {f.tangent.x(), f.tangent.y(), f.tangent.z()}},
             {"quaternion_wxyz", {f.rotation.w(), f.rotation.x(), f.rotation.y(), f.rotation.z()}},
             {"ring_vids",
              [&]() {
                  nlohmann::json ring = nlohmann::json::array();
                  for (size_t v : f.ring) ring.push_back(input.source_vertex_ids[v]);
                  return ring;
              }()},
             {"valid", f.valid},
             {"reason", f.reason}});
    }
}

void update_frame_targets(PrismaticMeshInput& input)
{
    auto& s = *input.rod_state;
    s.frame_targets.clear();
    s.retained_ring_vertices.clear();
    for (const auto& frame : s.frames)
        if (frame.valid)
            for (size_t k = 0; k < frame.ring.size(); ++k) {
                const double angle = 2 * pi * k / frame.ring.size();
                s.retained_ring_vertices.insert(frame.ring[k]);
                s.frame_targets[frame.ring[k]] =
                    s.options.edge_based
                        ? position(input, frame.ring[k])
                        : position(input, frame.center) +
                              s.radius *
                                  (frame.rotation * Vector3d(std::cos(angle), std::sin(angle), 0));
            }
    s.report["rod_target_vertices"] = s.frame_targets.size();
}
} // namespace

nlohmann::json analyze_rod_tau(const PrismaticMeshInput& input)
{
    std::map<std::string, size_t> counts;
    size_t invalid_parent = 0, wrong_edge_parent = 0, protected_parent = 0, ordinary_tau22 = 0;
    for (size_t i = 0; i < static_cast<size_t>(input.tetrahedra.rows()); ++i) {
        if (input.offset_tet_tags[i] != 1) continue;
        const auto t = tet_at(input, i);
        const auto in = input_corners(input, t);
        size_t offsets = 0;
        std::set<int64_t> parents;
        for (size_t v : t)
            if (input.vertex_tags[v] == 2) {
                ++offsets;
                const auto p = input.corr_input_vertex[v];
                if (p < 0 || p >= input.vertices.rows() || input.vertex_tags[p] != 1 ||
                    input.corr_input_vid[v] != input.source_vertex_ids[p])
                    ++invalid_parent;
                parents.insert(p);
            }
        const std::string name = offsets + in.size() == 4 ? "tau" + std::to_string(offsets) +
                                                                std::to_string(parents.size())
                                                          : "unclassified";
        ++counts[name];
        if (in.size() == 2 && (!input.rod_state || std::binary_search(
                                                       input.rod_state->input_edges.begin(),
                                                       input.rod_state->input_edges.end(),
                                                       sorted(Edge{in[0], in[1]})))) {
            for (auto p : parents)
                if (p != static_cast<int64_t>(in[0]) && p != static_cast<int64_t>(in[1])) {
                    if (protected_tet(input, t))
                        ++protected_parent;
                    else
                        ++wrong_edge_parent;
                }
            if (parents.size() == 2 && input.rod_state && !protected_tet(input, t))
                ++ordinary_tau22;
        }
    }
    return {
        {"counts", counts},
        {"invalid_correspondence", invalid_parent},
        {"edge_parent_mismatch", wrong_edge_parent},
        {"protected_junction_parent_mismatch", protected_parent},
        {"ordinary_tau22", ordinary_tau22}};
}

void preprocess_rod_mesh(PrismaticMeshInput& input, const RodOptions& options)
{
    require(std::isfinite(options.radius) && options.radius >= 0, "invalid radius");
    require(
        options.coupled_rounds >= 0 && options.coupled_rounds <= 3 &&
            options.coupled_iterations > 0 && options.coupled_iterations <= 200 &&
            std::isfinite(options.coupled_smoothing_weight) &&
            options.coupled_smoothing_weight >= 0 &&
            std::isfinite(options.coupled_geometry_weight) && options.coupled_geometry_weight >= 0,
        "invalid coupled rod/background optimization options");
    require(
        options.joint_smoothing_iterations >= 0 && options.joint_smoothing_iterations <= 200 &&
            std::isfinite(options.joint_smoothing_weight) && options.joint_smoothing_weight >= 0 &&
            std::isfinite(options.joint_geometry_weight) && options.joint_geometry_weight >= 0 &&
            std::isfinite(options.joint_blend_radius_ratio) &&
            options.joint_blend_radius_ratio >= 0 && options.joint_blend_radius_ratio <= 1,
        "invalid joint smoothing options");
    const auto& background = options.background_remeshing;
    require(
        std::isfinite(background.radius) && background.radius >= 0 &&
            std::isfinite(background.target_length) && background.target_length >= 0 &&
            background.passes > 0 && background.passes <= 20 &&
            std::isfinite(background.time_limit) && background.time_limit > 0,
        "invalid rod background remeshing options");
    initialize_junction_protection(input);
    require(
        std::isfinite(options.thicknessratio) && options.thicknessratio > 0,
        "invalid thicknessratio");
    require(
        options.iterations >= 0 && std::isfinite(options.min_tet_volume) &&
            options.min_tet_volume >= 0,
        "invalid iteration count or volume floor");
    require(
        options.position_iterations >= 0 && options.position_iterations <= 200 &&
            std::isfinite(options.position_weight) && options.position_weight >= 0 &&
            std::isfinite(options.laplace_weight) && options.laplace_weight >= 0,
        "invalid rod position optimization options");
    require(
        options.position_smoothing_iterations >= 0 &&
            options.position_smoothing_iterations <= 200 &&
            std::isfinite(options.position_smoothing_weight) &&
            options.position_smoothing_weight >= 0,
        "invalid rod position smoothing weight");
    require(
        std::isfinite(options.position_smoothing_geometry_weight) &&
            options.position_smoothing_geometry_weight >= 0,
        "invalid rod smoothing geometry weight");
    for (size_t v = 0; v < static_cast<size_t>(input.vertices.rows()); ++v) {
        if (input.vertex_tags[v] != 2) {
            require(
                input.corr_input_vid[v] == -1 && input.corr_input_vertex[v] == -1,
                "correspondence on a non-offset vertex");
            continue;
        }
        const auto p = input.corr_input_vertex[v];
        require(
            p >= 0 && p < input.vertices.rows() && input.vertex_tags[p] == 1 &&
                input.corr_input_vid[v] == input.source_vertex_ids[p],
            "invalid input correspondence");
    }
    for (size_t i = 0; i < static_cast<size_t>(input.tetrahedra.rows()); ++i)
        require(
            tet_volume_above_threshold(input.vertices, tet_at(input, i), 0),
            "nonpositive source tet");
    input.rod_state = std::make_shared<RodMeshState>();
    auto& s = *input.rod_state;
    s.options = options;
    s.report = nlohmann::json::object();
    classify_graph(input);
    if (options.edge_based) {
        prepare_edge_based_regions(input);
        classify_graph(input);
    }
    s.report["tau_before"] = analyze_rod_tau(input);
    require(
        s.report["tau_before"]["invalid_correspondence"] == 0 &&
            (options.edge_based || s.report["tau_before"]["edge_parent_mismatch"] == 0),
        "input edge cofaces have inconsistent correspondence");
    if (options.iterations > 0) collapse_vertex_regions(input);
    extract_frames(input);
    s.report["initial_frame_degrees"] = nlohmann::json::array();
    for (const auto& frame : s.frames)
        s.report["initial_frame_degrees"].push_back(frame.ring.size());
    equalize_degrees(input);
    if (!options.edge_based) {
        transport_rod_frame_mapping(input);
        extract_frames(input, true);
    }
    update_frame_targets(input);
    // These are surface-normal optimizer diagnostics, used temporarily to reuse
    // the same-parent collapse checks. Rod frames have their own targets/report.
    input.offset_components.clear();
    input.input_to_components.clear();
    input.vertex_component_ids.clear();
    input.singular_vertex_tags.clear();
    input.optimal_normals.resize(0, 3);
    input.target_positions.resize(0, 3);
    s.report["tau_after"] = analyze_rod_tau(input);
    s.report["interface_source_vertex_ids"] = nlohmann::json::array();
    for (size_t v : s.interface_vertices)
        s.report["interface_source_vertex_ids"].push_back(input.source_vertex_ids[v]);
    s.report["protected_offset_source_vertex_ids"] = nlohmann::json::array();
    for (size_t v : s.frozen_offset)
        s.report["protected_offset_source_vertex_ids"].push_back(input.source_vertex_ids[v]);
    record_rod_frames(input);
    label_offset_faces(input);
    logger().info(
        "Rod regions: {} rods, {} joints, {} valid rings; radius {}",
        s.rods.size(),
        s.joints.size(),
        s.vertex_frame.size(),
        s.radius);
}

bool is_rod_offset_vertex(const PrismaticMeshInput& input, size_t v)
{
    return input.rod_state && v < input.vertex_tags.size() && input.vertex_tags[v] == 2 &&
           input.corr_input_vertex[v] >= 0 &&
           input.rod_state->input_vertices.count(static_cast<size_t>(input.corr_input_vertex[v]));
}

bool is_rod_band_tet(const PrismaticMeshInput& input, size_t tid)
{
    if (!input.rod_state || input.offset_tet_tags.at(tid) != 1 || input.input_cells.at(tid) == 1)
        return false;
    std::array<size_t, 4> parents;
    size_t n = 0;
    for (size_t v : tet_at(input, tid)) {
        const int64_t parent = input.vertex_tags[v] == 1 ? int64_t(v) : input.corr_input_vertex[v];
        if (parent < 0 || !input.rod_state->input_vertices.count(size_t(parent))) return false;
        parents[n++] = size_t(parent);
    }
    // A shell face can have a rod attached at every corner. Parent membership alone then
    // mistakes its complete column for a rod region and steals its offset correspondences.
    for (const size_t a : parents)
        for (const size_t b : parents)
            if (a < b && input.rod_state->surface_edges.count({a, b})) return false;
    return true;
}

bool is_fixed_shell_tet(const PrismaticMeshInput& input, size_t tid)
{
    return input.rod_state && input.rod_state->fixed_shell_tets.count(sorted(tet_at(input, tid)));
}

bool has_shell_region(const PrismaticMeshInput& input)
{
    return !input.source_faces.empty() ||
           std::any_of(input.input_vertices.begin(), input.input_vertices.end(), [&](size_t v) {
               if (input.rod_state && input.rod_state->input_vertices.count(v)) return false;
               return std::any_of(
                   input.input_to_offset_vertices.at(v).begin(),
                   input.input_to_offset_vertices.at(v).end(),
                   [&](size_t u) { return input.vertex_tags[u] == 2; });
           });
}

void reserve_shell_cells(PrismaticMeshInput& input, const PrismDominantMesh& hybrid)
{
    auto& state = *input.rod_state;
    state.fixed_shell_vertices.clear();
    state.fixed_shell_tets.clear();
    state.fixed_shell_cells.clear();
    for (const auto& c : hybrid.cells) {
        const bool shell =
            input.offset_tet_tags.at(c.source_tets.front()) == 1 &&
            std::none_of(c.source_tets.begin(), c.source_tets.end(), [&](size_t tid) {
                return is_rod_band_tet(input, tid);
            });
        if (!shell && c.type == HybridCellType::Tetrahedron) continue;
        std::vector<Tet> partition;
        for (size_t tid : c.source_tets) {
            partition.push_back(sorted(tet_at(input, tid)));
            state.fixed_shell_tets.insert(partition.back());
        }
        state.fixed_shell_cells.push_back({c, std::move(partition)});
        state.fixed_shell_vertices.insert(c.vertices.begin(), c.vertices.end());
    }
    state.report["shell_stage_reserved_cells"] = state.fixed_shell_cells.size();
}

void restore_shell_cells(const PrismaticMeshInput& input, PrismDominantMesh& hybrid)
{
    if (!input.rod_state || input.rod_state->fixed_shell_cells.empty()) return;
    std::map<Tet, size_t> rows;
    for (size_t tid = 0; tid < size_t(input.tetrahedra.rows()); ++tid)
        rows.emplace(sorted(tet_at(input, tid)), tid);
    std::set<size_t> reserved;
    std::vector<HybridCell> restored;
    int64_t candidate = 0;
    for (const auto& c : hybrid.cells) candidate = std::max(candidate, c.prism_candidate + 1);
    for (const auto& [cell, partition] : input.rod_state->fixed_shell_cells) {
        auto c = cell;
        c.source_tets.clear();
        if (c.prism_candidate >= 0) c.prism_candidate = candidate++;
        for (const auto& key : partition) {
            require(rows.count(key), "rod stage changed a completed shell cell");
            const size_t tid = rows.at(key);
            require(reserved.insert(tid).second, "overlapping completed shell cells");
            c.source_tets.push_back(tid);
        }
        restored.push_back(std::move(c));
    }
    for (auto& c : hybrid.cells) {
        const bool overlaps =
            std::any_of(c.source_tets.begin(), c.source_tets.end(), [&](size_t tid) {
                return reserved.count(tid);
            });
        if (!overlaps)
            restored.push_back(std::move(c));
        else
            require(
                c.type == HybridCellType::Tetrahedron && c.source_tets.size() == 1,
                "rod reconstruction overlaps a completed shell cell");
    }
    hybrid.cells = std::move(restored);
    hybrid.source_tet_to_cell.assign(input.tetrahedra.rows(), size_t(-1));
    for (size_t ci = 0; ci < hybrid.cells.size(); ++ci)
        for (size_t tid : hybrid.cells[ci].source_tets) {
            require(
                hybrid.source_tet_to_cell[tid] == size_t(-1),
                "overlapping mixed source ownership");
            hybrid.source_tet_to_cell[tid] = ci;
        }
}

bool rod_collapse_allowed(const PrismaticMeshInput& input, size_t removed, size_t survivor)
{
    if (!input.rod_state) return true;
    const auto& s = *input.rod_state;
    if (!is_rod_offset_vertex(input, removed) && !is_rod_offset_vertex(input, survivor)) {
        if (s.frozen_offset.count(removed) || s.frozen_offset.count(survivor)) return false;
        // A shell-owned offset edge can still bound a rod section at an
        // attachment. Collapsing it must not erase a centerline-edge coface.
        for (size_t tid : input.mesh->get_one_ring_tids_for_vertex(removed)) {
            const auto tet = input.mesh->oriented_tet_vids(input.mesh->tuple_from_tet(tid));
            if (std::find(tet.begin(), tet.end(), survivor) == tet.end()) continue;
            const auto corners = input_corners(input, tet);
            for (size_t i = 0; i < corners.size(); ++i)
                for (size_t j = i + 1; j < corners.size(); ++j)
                    if (std::binary_search(
                            s.input_edges.begin(),
                            s.input_edges.end(),
                            sorted(Edge{corners[i], corners[j]})))
                        return false;
        }
        return true;
    }
    return s.collapsing_regions && is_rod_offset_vertex(input, removed) &&
           is_rod_offset_vertex(input, survivor) &&
           input.corr_input_vertex[removed] == input.corr_input_vertex[survivor] &&
           !s.frozen_offset.count(removed) && !s.frozen_offset.count(survivor);
}

void apply_rod_targets(PrismaticMeshInput& input)
{
    if (!input.rod_state) return;
    auto& s = *input.rod_state;
    size_t rod = 0, shell = 0, fixed = 0;
    for (size_t v : input.offset_vertices) {
        if (v >= input.vertex_component_ids.size() || input.vertex_component_ids[v] < 0) continue;
        if (s.frozen_offset.count(v)) {
            input.target_positions.row(v) = input.vertices.row(v);
            input.singular_vertex_tags[v] = 1;
            ++fixed;
        } else if (is_rod_offset_vertex(input, v)) {
            const auto found = s.frame_targets.find(v);
            input.target_positions.row(v) = input.vertices.row(v);
            if (found != s.frame_targets.end())
                input.target_positions.row(v) = found->second.transpose();
            input.singular_vertex_tags[v] = found == s.frame_targets.end() ? 1 : 0;
            if (found != s.frame_targets.end()) {
                const auto parent = input.corr_input_vertex[v];
                input.optimal_normals.row(v) =
                    (found->second - position(input, parent)).normalized().transpose();
                ++rod;
            }
        } else if (input.singular_vertex_tags[v] == 0)
            ++shell;
    }
    s.report["shared_targets"] = {
        {"rod_vertices", rod},
        {"shell_vertices", shell},
        {"protected_vertices", fixed}};
}

void finalize_rod_frame_mapping(PrismaticMeshInput& input)
{
    if (!input.rod_state || !input.rod_state->options.edge_based || input.rod_state->mapping_locked)
        return;
    transport_rod_section_mapping(input);
    record_rod_frames(input);
}

std::pair<std::vector<size_t>, std::vector<size_t>> rod_layer_rings(
    const PrismaticMeshInput& input,
    const std::array<size_t, 2>& axis)
{
    const auto& state = *input.rod_state;
    auto a = state.frames.at(state.vertex_frame.at(axis[0])).ring;
    auto b = state.frames.at(state.vertex_frame.at(axis[1])).ring;
    const auto found = state.layer_slot_shifts.find(sorted(axis));
    if (found != state.layer_slot_shifts.end() && a.size() == b.size() && !b.empty()) {
        const size_t shift =
            axis[0] < axis[1] ? found->second : (b.size() - found->second) % b.size();
        std::rotate(b.begin(), b.begin() + shift, b.end());
    }
    return {std::move(a), std::move(b)};
}

void construct_rod_frame_topology(PrismaticMeshInput& input)
{
    if (!input.rod_state || input.rod_state->options.iterations == 0) return;
    input.rod_state->mapping_locked = false;
    const size_t collapses = collapse_vertex_regions(input);
    extract_frames(input, true);
    const size_t splits = equalize_degrees(input, true);
    if (splits && !input.rod_state->options.edge_based) {
        transport_rod_frame_mapping(input);
        extract_frames(input, true);
    }
    update_frame_targets(input);
    if (!input.rod_state->options.edge_based) {
        relocate_frames(input);
        flatten_rod_frames(input);
    }
    extract_frames(input, true);
    verify_junction_one_rings(input);
    record_rod_frames(input);
    auto& state = *input.rod_state;
    size_t faces = 0;
    for (const auto& [center, region] : region_surface(input).regions)
        if (!state.protected_input.count(center)) faces += region.triangles.size();
    state.report["frame_topology_construction"] = {
        {"method", "vertex_region_to_ring"},
        {"fiber_tets_after", faces},
        {"collapses", collapses},
        {"degree_splits", splits}};
    state.report["frame_topology_rounds"].push_back(state.report["frame_topology_construction"]);
    state.report["tau_after_frame_construction"] = analyze_rod_tau(input);
}
} // namespace wmtk::components::prismatic_mesh
