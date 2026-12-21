// check_extrusion_directions (OptimizerParameters): the extrusion directions of the tracked
// surface, a vertex at a time for the operations' veto (tracked_surface_before() and _after(),
// and the split), and the whole surface at once (extrusion_directions()).

#include <wmtk/TetOptimizerMesh.h>

#include <wmtk/threading/parallel_for.hpp>
#include <wmtk/utils/ExtrusionDirection.hpp>
#include <wmtk/utils/orient_by_majority.hpp>

#include <algorithm>
#include <limits>
#include <optional>
#include <tuple>
#include <unordered_map>

namespace wmtk {

std::vector<size_t> TetOptimizerMesh::face_corners(const std::vector<std::array<size_t, 3>>& faces)
{
    std::vector<size_t> vs;
    vs.reserve(3 * faces.size());
    for (const auto& f : faces) vs.insert(vs.end(), f.begin(), f.end());
    std::sort(vs.begin(), vs.end());
    vs.erase(std::unique(vs.begin(), vs.end()), vs.end());
    return vs;
}

bool TetOptimizerMesh::extrusion_feasible_at(const size_t v) const
{
    // Per neighbour w across an edge of the star: how many of v's faces run v -> w, and how many
    // w -> v. Two faces oriented alike at a manifold edge run it once each way.
    struct Link
    {
        size_t w;
        int out = 0;
        int in = 0;
    };
    std::vector<Link> links;
    const auto link = [&](const size_t w) -> Link& {
        for (Link& l : links) {
            if (l.w == w) return l;
        }
        return links.emplace_back(Link{w});
    };
    std::vector<Vector3d> normals;
    const auto& p = m_vertex_attribute;
    // The star from v's tets alone (faces_at_vertex), as tracked_star_folds() reads it: the
    // operation holds v, and moving a corner across its star would need v.
    for (const VertexFace& vf : faces_at_vertex(v)) {
        if (!m_face_attribute.at(vf.fid).m_is_surface_fs) continue;
        const auto f = orient_tracked_face(vf.face, vf.tets);
        const int k = f[0] == v ? 0 : (f[1] == v ? 1 : 2);
        ++link(f[(k + 1) % 3]).out;
        ++link(f[(k + 2) % 3]).in;
        const auto n =
            utils::triangle_unit_normal(p.at(f[0]).m_posf, p.at(f[1]).m_posf, p.at(f[2]).m_posf);
        if (!n) return false;
        normals.push_back(*n);
    }
    for (const Link& l : links) {
        if (l.out > 1 || l.in > 1) return false;
    }
    return utils::has_extrusion_direction(
        normals,
        utils::extrusion_direction_bound(m_params.extrusion_direction_epsilon));
}

std::vector<size_t> TetOptimizerMesh::extrusion_infeasible_among(
    const std::vector<size_t>& vs) const
{
    std::vector<size_t> res;
    for (const size_t v : vs) {
        if (!extrusion_feasible_at(v)) res.push_back(v);
    }
    return res;
}

bool TetOptimizerMesh::extrusion_kept(
    const std::vector<size_t>& vs,
    const std::vector<size_t>& before) const
{
    for (const size_t v : vs) {
        if (std::binary_search(before.begin(), before.end(), v)) continue;
        if (!extrusion_feasible_at(v)) return false;
    }
    return true;
}

TetOptimizerMesh::ExtrusionDirections TetOptimizerMesh::extrusion_directions() const
{
    ExtrusionDirections res;

    // The tracked faces, each at its lowest tet's slot (Tuple::fid()), whose attributes are the
    // face's. The flag is read first: a tracked face's lowest slot has it, and the face id, which
    // reads the corners' tets, is only worked out for the slots that do.
    std::vector<std::pair<std::array<size_t, 3>, std::array<size_t, 3>>> keyed; // sorted, oriented
    for (size_t t = 0; t < tet_capacity(); ++t) {
        const Tuple tet = tuple_from_tet(t);
        if (!tet.is_valid(*this)) continue;
        for (int j = 0; j < 4; ++j) {
            const FaceAttributes& attr = m_face_attribute[4 * t + j];
            if (!attr.m_is_surface_fs) continue;
            const Tuple f = tuple_from_face(t, j);
            if (f.fid(*this) != 4 * t + j) continue;
            std::array<size_t, 3> a = get_face_vids(f);
            std::sort(a.begin(), a.end());
            std::array<size_t, 3> o = a;
            // As orient_tracked_face() orients it, from the same slot.
            if ((m_orients_tied_faces ? attr.direction_along(o) : attr.orientation_along(o)) < 0) {
                std::swap(o[1], o[2]);
            }
            if (attr.orientation() == 0) ++res.n_zero_orientation_faces;
            keyed.emplace_back(a, o);
        }
    }
    // In vertex order, so that nothing depends on how the tets are numbered.
    std::sort(keyed.begin(), keyed.end());
    const size_t n_faces = keyed.size();
    res.faces.reserve(n_faces);
    for (const auto& [a, o] : keyed) res.faces.push_back(o);
    keyed = {};

    res.vertices = face_corners(res.faces);
    const size_t n_vertices = res.vertices.size();
    const auto index = [&](const size_t v) {
        return size_t(
            std::lower_bound(res.vertices.begin(), res.vertices.end(), v) - res.vertices.begin());
    };
    enum Flag : uint8_t { non_manifold = 1, non_orientable = 2, degenerate = 4 };
    std::vector<uint8_t> flags(n_vertices, 0);

    // The edges: more than two faces make one non-manifold; two link their faces, consistently
    // when they run it in opposite directions.
    struct EdgeUse
    {
        size_t a, b; // a < b
        uint32_t face;
        bool forward; // the face runs a -> b
        bool operator<(const EdgeUse& o) const
        {
            return std::tie(a, b, face) < std::tie(o.a, o.b, o.face);
        }
    };
    std::vector<EdgeUse> uses;
    uses.reserve(3 * n_faces);
    for (size_t i = 0; i < n_faces; ++i) {
        const auto& f = res.faces[i];
        for (int k = 0; k < 3; ++k) {
            const size_t u = f[k], w = f[(k + 1) % 3];
            uses.push_back({std::min(u, w), std::max(u, w), uint32_t(i), u < w});
        }
    }
    std::sort(uses.begin(), uses.end());
    std::vector<utils::OrientationLink> links;
    for (size_t i = 0; i < uses.size();) {
        size_t j = i + 1;
        while (j < uses.size() && uses[j].a == uses[i].a && uses[j].b == uses[i].b) ++j;
        if (j - i == 2) {
            links.push_back(
                {uses[i].face, uses[i + 1].face, uses[i].forward != uses[i + 1].forward});
        } else if (j - i > 2) {
            ++res.n_non_manifold_edges;
            flags[index(uses[i].a)] |= non_manifold;
            flags[index(uses[i].b)] |= non_manifold;
        }
        i = j;
    }
    uses = {};

    // Each component consistently oriented, keeping the orientation of the larger area.
    std::vector<double> area(n_faces);
    const auto& p = m_vertex_attribute;
    for (size_t i = 0; i < n_faces; ++i) {
        const auto& f = res.faces[i];
        area[i] = (p[f[1]].m_posf - p[f[0]].m_posf).cross(p[f[2]].m_posf - p[f[0]].m_posf).norm();
    }
    const utils::OrientationRepair repair = utils::orient_by_majority(n_faces, links, area);
    res.n_turned_faces = repair.n_turned;
    res.n_non_orientable_components = repair.n_non_orientable;
    for (size_t i = 0; i < n_faces; ++i) {
        auto& f = res.faces[i];
        if (repair.turn[i]) std::swap(f[1], f[2]);
        if (repair.non_orientable[i]) {
            for (const size_t v : f) flags[index(v)] |= non_orientable;
        }
    }

    // The unit normals, gathered per vertex.
    std::vector<std::optional<Vector3d>> normal(n_faces);
    std::vector<size_t> offset(n_vertices + 1, 0);
    for (size_t i = 0; i < n_faces; ++i) {
        const auto& f = res.faces[i];
        normal[i] = utils::triangle_unit_normal(p[f[0]].m_posf, p[f[1]].m_posf, p[f[2]].m_posf);
        if (!normal[i]) ++res.n_degenerate_faces;
        for (const size_t v : f) {
            const size_t k = index(v);
            if (!normal[i]) flags[k] |= degenerate;
            ++offset[k + 1];
        }
    }
    for (size_t k = 0; k < n_vertices; ++k) offset[k + 1] += offset[k];
    std::vector<uint32_t> star(offset.back());
    {
        std::vector<size_t> next(offset.begin(), offset.end() - 1);
        for (size_t i = 0; i < n_faces; ++i) {
            for (const size_t v : res.faces[i]) star[next[index(v)]++] = uint32_t(i);
        }
    }

    // One solve per vertex.
    res.directions.assign(n_vertices, Vector3d::Zero());
    res.margins.assign(n_vertices, -std::numeric_limits<double>::infinity());
    res.feasible.assign(n_vertices, 0);
    const double bound = utils::extrusion_direction_bound(m_params.extrusion_direction_epsilon);
    threading::parallel_for(
        threading::range(0, n_vertices),
        [&](const threading::range& r) {
            std::vector<Vector3d> normals;
            for (size_t k = r.begin(); k < r.end(); ++k) {
                normals.clear();
                for (size_t s = offset[k]; s < offset[k + 1]; ++s) {
                    if (normal[star[s]]) normals.push_back(*normal[star[s]]);
                }
                const auto d = utils::max_margin_extrusion_direction(normals);
                res.directions[k] = d.direction;
                res.margins[k] = d.margin;
                res.feasible[k] = flags[k] == 0 && d.margin >= bound;
            }
        },
        NUM_THREADS);

    // Every edge at a candidate already has one or two incident triangles. Its link
    // therefore has degrees 1 or 2. Connectivity distinguishes a path/cycle from
    // several fans meeting only at the center (e.g. two spheres touching there).
    const auto connected_link = [&](size_t k) {
        std::unordered_map<size_t, std::vector<size_t>> adj;
        for (size_t s = offset[k]; s < offset[k + 1]; ++s) {
            const auto& f = res.faces[star[s]];
            const int j = int(std::find(f.begin(), f.end(), res.vertices[k]) - f.begin());
            const size_t a = f[(j + 1) % 3], b = f[(j + 2) % 3];
            adj[a].push_back(b);
            adj[b].push_back(a);
        }
        std::vector<size_t> stack{adj.begin()->first};
        while (!stack.empty()) {
            const auto it = adj.find(stack.back());
            stack.pop_back();
            if (it == adj.end()) continue;
            stack.insert(stack.end(), it->second.begin(), it->second.end());
            adj.erase(it);
        }
        return adj.empty();
    };

    for (size_t k = 0; k < n_vertices; ++k) {
        if (!res.feasible[k]) {
            if ((flags[k] & non_manifold) || !connected_link(k)) {
                ++res.n_non_manifold_failures;
            } else if (flags[k] == 0) {
                res.manifold_failures.push_back(res.vertices[k]);
            }
        }
        res.n_failures += !res.feasible[k];
        res.n_non_manifold_vertices += (flags[k] & non_manifold) != 0;
        res.n_non_orientable_vertices += (flags[k] & non_orientable) != 0;
        res.n_degenerate_vertices += (flags[k] & degenerate) != 0;
    }
    return res;
}

} // namespace wmtk
