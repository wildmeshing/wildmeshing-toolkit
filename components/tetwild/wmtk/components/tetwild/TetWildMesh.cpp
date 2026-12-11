#include <wmtk/io/DataWriter.hpp>

#include "TetWildMesh.h"

#include <tuple>

#include "wmtk/utils/Rational.hpp"

#include <wmtk/utils/AMIPS.h>
#include <wmtk/threading/parallel_for.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/SizingField.hpp>
#include <wmtk/utils/TetraQualityUtils.hpp>
#include <wmtk/utils/WindingNumber.hpp>
#include <wmtk/utils/io.hpp>

// clang-format off
#include <wmtk/utils/DisableWarnings.hpp>
#include <spdlog/fmt/ostr.h>
#include <spdlog/fmt/bundled/format.h>
#include <wmtk/utils/predicates.hpp>
#include <igl/winding_number.h>
#include <igl/write_triangle_mesh.h>
#include <igl/read_triangle_mesh.h>
#include <igl/Timer.h>
#include <igl/orientable_patches.h>
#include <wmtk/utils/EnableWarnings.hpp>
#include <wmtk/utils/GeoUtils.h>
// clang-format on

//#include <paraviewo/HDF5VTUWriter.hpp>
#include <bitset>
#include <limits>
#include <optional>
#include <paraviewo/VTUWriter.hpp>
#include <queue>
#include <unordered_map>
#include <unordered_set>

#include "orig/Args.h"
#include "orig/MeshRefinement.h"
#include "orig/State.h"

namespace wmtk::components::tetwild {

namespace {

std::optional<Vector3d> solve_extrusion_direction(
    const std::vector<Vector3d>& normals,
    double bound,
    bool maximize_margin)
{
    std::optional<Vector3d> best;
    double best_margin = 0;
    const auto consider = [&](const Vector3d& candidate) {
        const double length = candidate.stableNorm();
        if (!(length > 0)) return false;
        const Vector3d direction = candidate / length;
        double margin = 1;
        for (const auto& normal : normals) {
            margin = std::min(margin, normal.dot(direction));
            if (margin < bound || margin <= best_margin) return false;
        }
        best_margin = margin;
        best = direction;
        return !maximize_margin;
    };

    // A passing average is a cheap certificate on ordinary one-rings.
    Vector3d sum = Vector3d::Zero();
    for (const auto& normal : normals) sum += normal;
    if (consider(sum) || best_margin == 1) return best;

    // With a positive optimum, the closest point of the normals' convex hull
    // to the origin lies on a supporting plane spanned by at most three
    // normals. Its direction is a normal, a bisector, or a plane normal. The
    // best margin gives the paper's minimum-norm QP solution x = d / margin.
    for (size_t i = 0; i < normals.size(); ++i) {
        const auto& a = normals[i];
        if (consider(a)) return best;
        for (size_t j = i + 1; j < normals.size(); ++j) {
            const auto& b = normals[j];
            if (consider(a + b)) return best;
            for (size_t k = j + 1; k < normals.size(); ++k) {
                const Vector3d axis = (b - a).cross(normals[k] - a);
                if (consider(axis) || consider(-axis)) return best;
            }
        }
    }
    return best;
}

} // namespace

void TetWildMesh::optimization_sanity_checks_extra()
{
    // TetWild's open-boundary diagnostic, read from the tags: every edge still carrying the
    // order2 tag must lie in its tube (tag_order2_edges()). Edges the operations made open
    // carry no tag and are not checked.
    if (!m_track_feature_edges || !m_order2_edge_envelope) return;
    for (const Tuple& e : get_edges()) {
        FeatureEdgeAttributes order2 = m_feature_edge_attribute[e.eid(*this)];
        if (!order2.has(FeatureEdgeAttributes::order2)) continue;
        order2.m_kinds = FeatureEdgeAttributes::order2; // its order-2 tubes only
        const size_t v1 = e.vid(*this);
        const size_t v2 = e.switch_vertex(*this).vid(*this);
        if (tagged_edge_leaves_tube(
                order2,
                m_vertex_attribute[v1].m_posf,
                m_vertex_attribute[v2].m_posf) != 0) {
            logger().warn("Open-boundary edge ({},{}) is outside its tube.", v1, v2);
        }
    }
}

void TetWildMesh::mesh_improvement_legacy(int max_its)
{
    logger().set_level(spdlog::level::level_enum::debug);

    // m_envelope is an Envelope already; the dynamic_cast these lines used to do was
    // a no-op left over from when it was held as the abstract envelope base, since removed.
    Envelope* env = m_envelope.get();
    Envelope* env_b = m_envelope.get();
    if (env == nullptr) {
        log_and_throw_error("Legacy TetWild can only be used with sample envelope.");
    }

    orig::Args args;
    args.initial_edge_len_rel = m_params.lr;
    args.initial_edge_len_abs = m_params.l;
    args.eps_rel = m_params.epsr;
    args.filter_energy_thres = m_params.stop_energy;
    args.max_num_passes = max_its;
    orig::State state(args, m_params.diag_l); // TODO check if params are correct
    {
        // check if mesh is closed
        state.is_mesh_closed = true;
        for (const Tuple& v : get_vertices()) {
            const size_t vid = v.vid(*this);
            if (vertex_has_edge_of_kind(vid, FeatureEdgeAttributes::order2)) {
                state.is_mesh_closed = false;
                break;
            }
        }
    }

    orig::MeshRefinement legacy_tetwild(*env, *env_b, args, state);
    // add tets and vertices
    {
        // tets
        assert(legacy_tetwild.tets.empty());
        legacy_tetwild.tets.reserve(tet_capacity());
        for (size_t i = 0; i < tet_capacity(); ++i) {
            const auto vi = oriented_tet_vids(i);
            std::array<int, 4> v;
            for (size_t j = 0; j < 4; ++j) {
                v[j] = (int)vi[j];
            }
            legacy_tetwild.tets.emplace_back(v);
        }

        // is_surface faces
        legacy_tetwild.is_surface_fs.resize(tet_capacity());
        for (size_t i = 0; i < legacy_tetwild.is_surface_fs.size(); ++i) {
            for (size_t j = 0; j < 4; ++j) {
                legacy_tetwild.is_surface_fs[i][j] = state.NOT_SURFACE;
            }
        }

        for (size_t i = 0; i < legacy_tetwild.tets.size(); ++i) {
            const auto& v = oriented_tet_vids(i);
            const auto [f0, fid0] = tuple_from_face({{v[1], v[2], v[3]}});
            const auto [f1, fid1] = tuple_from_face({{v[0], v[2], v[3]}});
            const auto [f2, fid2] = tuple_from_face({{v[0], v[1], v[3]}});
            const auto [f3, fid3] = tuple_from_face({{v[0], v[1], v[2]}});

            if (m_face_attribute[fid0].m_is_surface_fs) {
                legacy_tetwild.is_surface_fs[i][0] = 1;
            }
            if (m_face_attribute[fid1].m_is_surface_fs) {
                legacy_tetwild.is_surface_fs[i][1] = 1;
            }
            if (m_face_attribute[fid2].m_is_surface_fs) {
                legacy_tetwild.is_surface_fs[i][2] = 1;
            }
            if (m_face_attribute[fid3].m_is_surface_fs) {
                legacy_tetwild.is_surface_fs[i][3] = 1;
            }
        }

        // faces
        std::map<int, int> bbx_fids;
        bbx_fids[0] = -1;
        bbx_fids[1] = -2;
        bbx_fids[2] = -3;
        bbx_fids[3] = -4;
        bbx_fids[4] = -5;
        bbx_fids[5] = -6;
        // edges
        std::map<std::set<int>, int> bbx_eids;
        // 5
        // 0, 2, 1, 3
        // 4
        bbx_eids[std::set<int>{5, 0}] = -1;
        bbx_eids[std::set<int>{5, 2}] = -2;
        bbx_eids[std::set<int>{5, 1}] = -3;
        bbx_eids[std::set<int>{5, 3}] = -4;
        bbx_eids[std::set<int>{0, 2}] = -5;
        bbx_eids[std::set<int>{0, 3}] = -6;
        bbx_eids[std::set<int>{2, 1}] = -7;
        bbx_eids[std::set<int>{1, 3}] = -8;
        bbx_eids[std::set<int>{4, 0}] = -9;
        bbx_eids[std::set<int>{4, 2}] = -10;
        bbx_eids[std::set<int>{4, 1}] = -11;
        bbx_eids[std::set<int>{4, 3}] = -12;

        // vertices
        legacy_tetwild.tet_vertices.resize(vert_capacity());
        for (size_t i = 0; i < vert_capacity(); ++i) {
            const auto& VA = m_vertex_attribute[i];
            orig::TetVertex& v = legacy_tetwild.tet_vertices[i];
            v.pos = VA.pos();
            v.posf = VA.m_posf;
            v.is_on_bbox = !VA.on_bbox_faces.empty();
            if (v.is_on_bbox) {
                /**
                 * This is a bit ugly but we need to assign all bbox faces and edges a unique ID
                 */
                for (const int fid : VA.on_bbox_faces) {
                    v.on_face.insert(bbx_fids[fid]);
                }

                if (VA.on_bbox_faces.size() == 2) {
                    std::set<int> bbx(VA.on_bbox_faces.begin(), VA.on_bbox_faces.end());
                    v.on_edge.insert(bbx_eids[bbx]);
                } else if (VA.on_bbox_faces.size() == 3) {
                    // bbox corner
                    for (size_t j = 0; j < 3; ++j) {
                        std::set<int> bbx{VA.on_bbox_faces[j], VA.on_bbox_faces[(j + 1) % 3]};
                        v.on_edge.insert(bbx_eids[bbx]);
                    }
                    v.on_fixed_vertex = true; // cannot move corner
                } else if (VA.on_bbox_faces.size() > 3) {
                    log_and_throw_error("Vertex should not be on more than 3 bbox faces");
                }
            }
            v.is_on_boundary = vertex_has_edge_of_kind(i, FeatureEdgeAttributes::order2);
            v.is_on_surface = VA.m_is_on_surface;
            v.is_rounded = VA.m_is_rounded;
            for (const size_t tid : get_one_ring_tids_for_vertex(i)) {
                v.conn_tets.insert((int)tid);
            }
        }
    }

    legacy_tetwild.prepareData();
    legacy_tetwild.refine(); // the actual tetwild

    // write back to our format
    logger().info("Write back to WMTK format");
    {
        const auto& tets = legacy_tetwild.tets;
        size_t tet_count = std::count(
            legacy_tetwild.t_is_removed.begin(),
            legacy_tetwild.t_is_removed.end(),
            false);

        MatrixXi T;
        T.resize(tet_count, 4);
        tet_count = 0;
        for (size_t i = 0; i < tets.size(); ++i) {
            if (legacy_tetwild.t_is_removed[i]) {
                continue;
            }
            for (size_t j = 0; j < 4; ++j) {
                T(tet_count, j) = tets[i][j];
            }
            ++tet_count;
        }

        init(T);
        // The legacy optimizer hands back surface flags only, not the input's orientation, so
        // a tracked-surface winding number has to go back to guessing it.
        m_tracks_orientation = false;

        const auto& verts = legacy_tetwild.tet_vertices;
        assert(verts.size() >= vert_capacity());
        for (size_t i = 0; i < vert_capacity(); ++i) {
            auto& VA = m_vertex_attribute[i];
            const orig::TetVertex& v = verts[i];
            VA.m_is_rounded = v.is_rounded;
            if (v.is_rounded) {
                VA.m_posf = v.posf;
                VA.set_pos_to_posf();
            } else {
                VA.set_pos(v.pos);
                VA.m_posf = to_double(v.pos);
            }
            VA.m_sizing_scalar = v.adaptive_scale;
            VA.m_is_on_surface = v.is_on_surface;
            // logger().info("DEBUG on_bbox");
            if (v.is_on_bbox) {
                VA.on_bbox_faces.clear();
                for (const int id : v.on_face) {
                    VA.on_bbox_faces.emplace_back(1 - id);
                }
                std::sort(VA.on_bbox_faces.begin(), VA.on_bbox_faces.end());
            }
        }
        for (size_t i = vert_capacity(); i < verts.size(); ++i) {
            if (!legacy_tetwild.v_is_removed[i]) {
                logger().error("Vertex {} is not removed", i);
            }
        }

        tet_count = 0;
        for (size_t i = 0; i < tets.size(); ++i) {
            if (legacy_tetwild.t_is_removed[i]) {
                continue;
            }
            const auto& v = oriented_tet_vids(tet_count);
            const auto [f0, fid0] = tuple_from_face({{v[1], v[2], v[3]}});
            const auto [f1, fid1] = tuple_from_face({{v[0], v[2], v[3]}});
            const auto [f2, fid2] = tuple_from_face({{v[0], v[1], v[3]}});
            const auto [f3, fid3] = tuple_from_face({{v[0], v[1], v[2]}});

            if (legacy_tetwild.is_surface_fs[i][0] == 1) {
                m_face_attribute[fid0].m_is_surface_fs = true;
            }
            if (legacy_tetwild.is_surface_fs[i][1] == 1) {
                m_face_attribute[fid1].m_is_surface_fs = true;
            }
            if (legacy_tetwild.is_surface_fs[i][2] == 1) {
                m_face_attribute[fid2].m_is_surface_fs = true;
            }
            if (legacy_tetwild.is_surface_fs[i][3] == 1) {
                m_face_attribute[fid3].m_is_surface_fs = true;
            }
            ++tet_count;
        }

        // init(T) left the edge slots holding the old mesh's tags, and the outputs read them
        // (on_open_boundary, the feature curves). The legacy optimizer carries no curve tags:
        // clear them, and tag the output's open boundaries again from its tracked faces. Until
        // 2026-10 a per-vertex flag was written back from the legacy optimizer instead.
        if (m_track_feature_edges) {
            for (size_t i = 0; i < m_feature_edge_attribute.size(); ++i) {
                m_feature_edge_attribute[i] = FeatureEdgeAttributes{};
            }
        }
        tag_order2_edges(
            m_tet_params.order2_eps() * m_tet_params.order2_envelope_ratio,
            m_envelope && m_envelope->use_exact);

        for (const Tuple& t : get_tets()) {
            // This could be also transferred from legacy_tetwild but I wanted to do that here to
            // ensure the energy is computed in the same way.
            const double e = get_quality(t);
            m_tet_attribute[t.tid(*this)].m_quality = e;
        }
    }
    logger().info("Finish legacy mesh refinement.");
}

size_t TetWildMesh::refine_sizing_around_worst(double max_energy)
{
    // Clamped above, as the original TetWild's updateScalarField target does by ratcheting
    // down from 1e6. Without the clamp a single
    // degenerate tet (quality MAX_ENERGY, reported as 4.6e16) sets filter_energy to 4.6e14,
    // and select_worst_cells then picks out only the degenerate tets -- refinement stops
    // seeing the merely-bad ones it exists to fix.
    const double filter_energy = std::min(std::max(max_energy / 100, m_params.stop_energy), 100.);

    // m_quality stores AMIPS^3, so the energy the "max energy" refers to is its cube root.
    const auto worst = utils::select_worst_cells(
        tet_capacity(),
        [this](size_t tid) { return tuple_from_tet(tid).is_valid(*this); },
        [this](size_t tid) { return std::cbrt(m_tet_attribute[tid].m_quality); },
        filter_energy,
        m_params.stuck_refine_num_worst);

    if (worst.empty()) {
        return 0;
    }

    // If force-split is on, record the LONGEST edge of each worst tet. split_all_edges
    // force-splits exactly those edges (bypasses the length gate), so a stuck sliver's
    // long edge is split immediately -- WITHOUT changing the sizing field.
    m_force_split_edges.clear();
    if (m_params.stuck_refine_force_split) {
        for (const auto& [_, tid] : worst) {
            const auto e = utils::longest_edge(
                oriented_tet_vids(tid),
                [this](size_t vid) -> const Vector3d& { return m_vertex_attribute[vid].m_posf; });
            m_force_split_edges.insert(e);
        }
    }

    // Seed the region with the worst tets' vertices, then BFS n_rings hops.
    std::vector<size_t> seeds;
    seeds.reserve(4 * worst.size());
    for (const auto& [_, tid] : worst) {
        for (const size_t v : oriented_tet_vids(tid)) {
            seeds.push_back(v);
        }
    }
    const auto [refined, region_size] = refine_sizing_near_vertices(
        seeds,
        std::max(0, m_params.stuck_refine_rings),
        m_params.stuck_refine_factor);

    logger().info(
        "[stuck-refine] worst {} tets (maxE {:.4}), refined {} of {} region vertices, "
        "filter_energy {:.4}",
        worst.size(),
        worst.back().first,
        refined,
        region_size,
        filter_energy);
    return refined;
}

std::pair<size_t, size_t> TetWildMesh::refine_sizing_near_vertices(
    const std::vector<size_t>& seeds,
    int rings,
    double factor)
{
    const auto one_ring = [this](size_t v) { return get_one_ring_vids_for_vertex_adj(v); };
    const auto region = utils::grow_vertex_region(seeds, rings, one_ring);
    const auto sizing = [this](size_t v) -> double& {
        return m_vertex_attribute[v].m_sizing_scalar;
    };
    const auto refined = utils::apply_sizing_refinement(
        region,
        factor,
        m_params.stuck_refine_min_scalar,
        sizing);
    gradation_smooth_sizing(m_params.stuck_refine_gradation, refined);
    return {refined.size(), region.size()};
}

std::vector<std::array<size_t, 3>> TetWildMesh::extrusion_faces() const
{
    auto faces = oriented_tracked_faces();
    // The oriented chain may emit a coincident face more than once.
    faces.erase(std::unique(faces.begin(), faces.end()), faces.end());
    struct EdgeUse
    {
        size_t face;
        bool ascending;
        bool paired = false;
    };
    std::map<std::array<size_t, 2>, EdgeUse> edges;
    std::vector<std::vector<std::pair<size_t, bool>>> neighbors(faces.size());
    for (size_t i = 0; i < faces.size(); ++i) {
        for (int j = 0; j < 3; ++j) {
            const size_t a = faces[i][j], b = faces[i][(j + 1) % 3];
            const auto key = std::array<size_t, 2>{std::min(a, b), std::max(a, b)};
            auto [it, inserted] = edges.try_emplace(key, EdgeUse{i, a < b});
            if (inserted) continue;
            auto& edge = it->second;
            if (edge.paired) {
                log_and_throw_error("Extrusion directions require manifold surface edges.");
            }
            const bool opposite_flip = edge.ascending == (a < b);
            neighbors[i].emplace_back(edge.face, opposite_flip);
            neighbors[edge.face].emplace_back(i, opposite_flip);
            edge.paired = true;
        }
    }

    std::vector<int> flip(faces.size(), -1);
    for (size_t first = 0; first < faces.size(); ++first) {
        if (flip[first] >= 0) continue;
        flip[first] = 0;
        std::vector<size_t> component{first};
        bool closed = true;
        long double six_volume = 0;
        long double signed_area = 0;
        const Vector3d origin = m_vertex_attribute[faces[first][0]].m_posf;
        for (size_t j = 0; j < component.size(); ++j) {
            const size_t i = component[j];
            closed &= neighbors[i].size() == 3;
            const auto& [a, b, c] = faces[i];
            const Vector3d p = (m_vertex_attribute[a].m_posf - origin) / m_params.diag_l;
            const Vector3d q = (m_vertex_attribute[b].m_posf - origin) / m_params.diag_l;
            const Vector3d r = (m_vertex_attribute[c].m_posf - origin) / m_params.diag_l;
            const Vector3d normal = (q - p).cross(r - p);
            const int sign = flip[i] ? -1 : 1;
            six_volume += sign * p.dot(normal);
            signed_area += sign * normal.stableNorm();
            for (const auto& [neighbor, opposite_flip] : neighbors[i]) {
                const int required_flip = flip[i] ^ opposite_flip;
                if (flip[neighbor] < 0) {
                    flip[neighbor] = required_flip;
                    component.push_back(neighbor);
                } else if (flip[neighbor] != required_flip) {
                    log_and_throw_error("The tracked surface is non-orientable.");
                }
            }
        }
        if (closed && six_volume == 0) {
            log_and_throw_error("Cannot determine outward orientation of a zero-volume surface.");
        }
        // An open patch keeps its prevailing input orientation. A closed
        // component has an unambiguous outward sign from its signed volume.
        const bool reverse_component = (closed ? six_volume : signed_area) < 0;
        for (const size_t i : component) {
            if (bool(flip[i]) != reverse_component) std::swap(faces[i][1], faces[i][2]);
        }
    }
    return faces;
}

TetWildMesh::ExtrusionResult TetWildMesh::solve_extrusion_directions(bool maximize_margin) const
{
    ExtrusionResult result;
    // Use the repaired winding for both the feasibility check and the final
    // directions. The export also uses these exact triangles.
    result.faces = extrusion_faces();
    std::unordered_map<size_t, std::vector<Vector3d>> incident_normals;
    for (const auto& [a, b, c] : result.faces) {
        const Vector3d& p = m_vertex_attribute[a].m_posf;
        const Vector3d u = (m_vertex_attribute[b].m_posf - p) / m_params.diag_l;
        const Vector3d v = (m_vertex_attribute[c].m_posf - p) / m_params.diag_l;
        const Vector3d normal = u.cross(v);
        const double length = normal.stableNorm();
        Vector3d unit = Vector3d::Zero();
        if (length > 0 && std::isfinite(length)) {
            unit = normal / length;
        }
        for (const size_t vid : {a, b, c}) incident_normals[vid].push_back(unit);
    }
    const double bound =
        m_tet_params.extrusion_direction_epsilon * (1 - 8 * std::numeric_limits<double>::epsilon());
    for (const auto& [vid, normals] : incident_normals) {
        const auto direction = solve_extrusion_direction(normals, bound, maximize_margin);
        if (!direction) {
            result.failures.push_back(vid);
        } else if (maximize_margin) {
            result.directions.emplace(vid, *direction);
        }
    }
    std::sort(result.failures.begin(), result.failures.end());
    return result;
}

std::vector<size_t> TetWildMesh::extrusion_direction_failures() const
{
    return solve_extrusion_directions(false).failures;
}

MeshData TetWildMesh::extrusion_direction_mesh() const
{
    const auto [faces, directions, failures] = solve_extrusion_directions(true);
    if (directions.empty() || !failures.empty()) return {};

    std::vector<int64_t> tet_ids(vert_capacity());
    int64_t tet_index = 0;
    // Same numbering as io::compact_slot_outputs.
    for (const auto& v : get_vertices()) tet_ids[v.vid(*this)] = tet_index++;

    MeshData mesh;
    mesh.V.resize(directions.size(), 3);
    DataMatrix<double> vectors(directions.size(), 3);
    DataMatrix<int64_t> vertex_ids(directions.size(), 1);
    std::unordered_map<size_t, int64_t> surface_ids;
    int64_t row = 0;
    for (const auto& [vid, direction] : directions) {
        surface_ids.emplace(vid, row);
        mesh.V.row(row) = m_vertex_attribute[vid].m_posf;
        vectors.row(row) = direction;
        vertex_ids(row, 0) = tet_ids[vid];
        ++row;
    }
    auto& triangles = mesh.cells[CellType::Triangle].connectivity;
    triangles.resize(faces.size(), 3);
    for (size_t i = 0; i < faces.size(); ++i) {
        for (int j = 0; j < 3; ++j) triangles(i, j) = surface_ids.at(faces[i][j]);
    }
    mesh.vertex_attributes["extrusion_direction"].values = std::move(vectors);
    mesh.vertex_attributes["tet_vertex_id"].values = std::move(vertex_ids);
    return mesh;
}

bool TetWildMesh::optimization_update_constraints(bool refine)
{
    if (!m_tet_params.check_extrusion_directions) return true;
    const auto failures = extrusion_direction_failures();
    if (failures.empty()) return true;
    if (!refine) {
        logger().info("[extrusion-refine] {} failing surface vertices", failures.size());
        return false;
    }
    const auto [refined, region_size] =
        refine_sizing_near_vertices(failures, std::max(1, m_params.stuck_refine_rings), 0.5);
    logger().info(
        "[extrusion-refine] {} failing surface vertices, refined {} of {} region vertices",
        failures.size(),
        refined,
        region_size);
    return false;
}

void bfs_orient(const Eigen::MatrixXi& F, Eigen::MatrixXi& FF, Eigen::VectorXi& C)
{
    Eigen::SparseMatrix<int> A;
    igl::orientable_patches(F, C, A);

    // number of faces
    const int m = F.rows();
    // number of patches
    const int num_cc = C.maxCoeff() + 1;
    Eigen::VectorXi seen = Eigen::VectorXi::Zero(m);

    // Edge sets
    const int ES[3][2] = {{1, 2}, {2, 0}, {0, 1}};

    if (((void*)&FF) != ((void*)&F)) FF = F;

    // loop over patches
    for (int c = 0; c < num_cc; c++) {
        std::queue<int> Q;
        // find first member of patch c
        int cnt = 0;
        for (int f = 0; f < FF.rows(); f++) {
            if (C(f) == c) {
                if (cnt == 0) Q.push(f);
                cnt++;
                //                break;
            }
        }
        if (cnt < 5) continue;

        int cnt_inverted = 0;
        assert(!Q.empty());
        while (!Q.empty()) {
            const int f = Q.front();
            Q.pop();
            if (seen(f) > 0) continue;

            seen(f)++;
            // loop over neighbors of f
            for (Eigen::SparseMatrix<int>::InnerIterator it(A, f); it; ++it) {
                // might be some lingering zeros, and skip self-adjacency
                if (it.value() != 0 && it.row() != f) {
                    const int n = it.row();
                    assert(n != f);
                    // loop over edges of f
                    for (int efi = 0; efi < 3; efi++) {
                        // efi'th edge of face f
                        Eigen::Vector2i ef(FF(f, ES[efi][0]), FF(f, ES[efi][1]));
                        // loop over edges of n
                        for (int eni = 0; eni < 3; eni++) {
                            // eni'th edge of face n
                            Eigen::Vector2i en(FF(n, ES[eni][0]), FF(n, ES[eni][1]));
                            // Match (half-edges go same direction)
                            if (ef(0) == en(0) && ef(1) == en(1)) {
                                // flip face n
                                FF.row(n) = FF.row(n).reverse().eval();
                                cnt_inverted++;
                            }
                        }
                    }
                    // add neighbor to queue
                    Q.push(n);
                }
            }
        }
        if (cnt_inverted < cnt / 2) continue;

        for (int f = 0; f < FF.rows(); f++) {
            if (C(f) == c) FF.row(f) = FF.row(f).reverse().eval();
        }
    }
}

Eigen::MatrixXd TetWildMesh::tet_barycenters(const std::vector<Tuple>& tets) const
{
    Eigen::MatrixXd C = Eigen::MatrixXd::Zero(tets.size(), 3);
    for (size_t i = 0; i < tets.size(); i++) {
        const auto vs = oriented_tet_vids(tets[i]);
        for (size_t v : vs) C.row(i) += m_vertex_attribute[v].m_posf;
        C.row(i) /= 4;
    }
    return C;
}

void TetWildMesh::compute_winding_number(
    const std::vector<Tuple>& tets,
    const Eigen::MatrixXd& barycenters,
    const std::vector<Vector3d>& vertices,
    const std::vector<std::array<size_t, 3>>& faces,
    const InputSet bounding)
{
    // With filter_inputs, the tracked faces of those inputs only; all of them otherwise, by the
    // code that ran before the key.
    const bool all_inputs = bounding == ~InputSet(0);
    const auto bounds = [&](const FaceAttributes& f) {
        return all_inputs || (f.input_set() & bounding) != 0;
    };
    Eigen::MatrixXd V;
    Eigen::MatrixXi F;
    if (!vertices.empty()) {
        V.resize(vertices.size(), 3);
        F.resize(faces.size(), 3);

        for (size_t i = 0; i < (size_t)V.rows(); i++) {
            V.row(i) = vertices[i];
        }
        for (size_t i = 0; i < (size_t)F.rows(); i++) {
            for (size_t j = 0; j < 3; j++) {
                F(i, j) = (int)faces[i][j];
            }
        }
    } else if (m_tracks_orientation) {
        // The tracked surface with the orientation the input gave it, carried through
        // insertion and every operation: no guessing, so this means what the input winding
        // number means, evaluated on the surface the mesh actually conforms to. Coincident
        // sheets appear as often as they cover a face, and opposite ones cancel.
        if (const size_t n = m_inconsistent_orientation_flips.load(); n > 0) {
            logger().warn(
                "tracked winding number: {} surface flips joined faces not oriented alike (the "
                "tracked surface is folded or inconsistently oriented there), so the orientation "
                "may be inconsistent and the winding number not an integer near them",
                n);
        }
        std::vector<std::array<size_t, 3>> outface;
        if (all_inputs) {
            outface = oriented_tracked_faces();
        } else {
            // oriented_tracked_faces(), of the faces bounds() keeps, each as often as the kept
            // inputs' count on it (SurfaceTagAttributes::orientation_of()). Without
            // WMTK_PER_INPUT_ORIENTATION a face's orientation is one count for all its inputs
            // (SurfaceTagAttributes::m_orientation), not one per input: on a face where a kept
            // input coincides with another the count is of both, and the kept inputs' own is not
            // known. Refused there rather than guessed; with the option each input has its own.
#ifndef WMTK_PER_INPUT_ORIENTATION
            size_t n_shared = 0;
            for (const auto& f : get_faces()) {
                const auto& attr = m_face_attribute[f.fid(*this)];
                const InputSet set = attr.input_set();
                if (attr.m_is_surface_fs && (set & bounding) != 0 && (set & (set - 1)) != 0) {
                    ++n_shared;
                }
            }
            if (n_shared > 0) {
                log_and_throw_error(
                    "filter \"tracked\" with filter_inputs: {} tracked faces carry a named input "
                    "and another input. The orientation is stored per face, not per input, so the "
                    "named inputs' winding number cannot be computed there; use filter \"flood\", "
                    "exact without orientation for inputs that do not overlap themselves",
                    n_shared);
            }
#endif
            for (const auto& f : get_faces()) {
                const auto& attr = m_face_attribute[f.fid(*this)];
                const int o = attr.orientation_of(bounding);
                if (!attr.m_is_surface_fs || o == 0 || !bounds(attr)) continue;
                std::array<size_t, 3> v = get_face_vids(f);
                std::sort(v.begin(), v.end());
                if (o < 0) std::swap(v[1], v[2]);
                for (int k = 0; k < std::abs(o); ++k) outface.push_back(v);
            }
        }
        V = Eigen::MatrixXd::Zero(vert_capacity(), 3);
        for (auto v : get_vertices()) {
            auto vid = v.vid(*this);
            V.row(vid) = m_vertex_attribute[vid].m_posf;
        }
        F.resize(outface.size(), 3);
        for (size_t i = 0; i < outface.size(); i++) {
            F.row(i) << (int)outface[i][0], (int)outface[i][1], (int)outface[i][2];
        }
    } else { // use track to filter, orientation unknown: guess it per patch
        auto outface =
            get_faces_by_condition([&](auto& f) { return f.m_is_surface_fs && bounds(f); });
        V = Eigen::MatrixXd::Zero(vert_capacity(), 3);
        for (auto v : get_vertices()) {
            auto vid = v.vid(*this);
            V.row(vid) = m_vertex_attribute[vid].m_posf;
        }
        F.resize(outface.size(), 3);
        for (auto i = 0; i < outface.size(); i++) {
            F.row(i) << (int)outface[i][0], (int)outface[i][1], (int)outface[i][2];
        }
        // logger().info("Output face size {}", outface.size());
        auto F0 = F;
        Eigen::VectorXi C;
        bfs_orient(F0, F, C);
        // logger().info("BFS orient {}", F.rows());
    }

    // `tets` and their `barycenters` are precomputed once by the caller and shared
    // across the winding-number passes (input / tracked).
    Eigen::VectorXd W;
    wmtk::utils::winding_number(V, F, barycenters, W, NUM_THREADS);
    if (wmtk::utils::orient_winding_number(W)) logger().info("Correcting winding number");
    if (!wmtk::utils::any_winding_number_inside(W)) {
        logger().critical("Still Inverting..., Empty Output");
        return;
    }

    // store winding number in mesh
    if (vertices.empty()) {
        // from tracked surface
        for (int i = 0; i < tets.size(); ++i) {
            const size_t tid = tets[i].tid(*this);
            tet_finalize(tid).m_winding_number_tracked = W(i);
        }
        m_has_tracked_winding_number = true;
    } else {
        // from input surface
        for (int i = 0; i < tets.size(); ++i) {
            const size_t tid = tets[i].tid(*this);
            tet_finalize(tid).m_winding_number_input = W(i);
        }
        m_has_input_winding_number = true;
    }
}

void TetWildMesh::compute_input_winding_numbers(
    const std::vector<Tuple>& tets,
    const Eigen::MatrixXd& barycenters,
    const std::vector<Vector3d>& vertices,
    const std::vector<std::array<size_t, 3>>& faces,
    const std::vector<int>& face_input,
    const int n_inputs,
    const InputSet bounding)
{
    assert(faces.size() == face_input.size());
    Eigen::MatrixXd V(vertices.size(), 3);
    for (size_t i = 0; i < vertices.size(); ++i) V.row(i) = vertices[i];
    Eigen::MatrixXi F(faces.size(), 3);
    for (size_t i = 0; i < faces.size(); ++i) {
        F.row(i) << int(faces[i][0]), int(faces[i][1]), int(faces[i][2]);
    }

    // Raw: as each input is oriented in its file.
    Eigen::MatrixXd W_per_input;
    wmtk::utils::winding_number_by_group(
        V,
        F,
        face_input,
        n_inputs,
        barycenters,
        W_per_input,
        NUM_THREADS);
    // With filter_inputs, the sum over those inputs only: the others do not bound the domain.
    Eigen::VectorXd W;
    if (bounding == ~InputSet(0)) {
        W = W_per_input.rowwise().sum();
    } else {
        W = Eigen::VectorXd::Zero(W_per_input.rows());
        for (int p = 0; p < n_inputs; ++p) {
            if (p < SurfaceTagAttributes::max_inputs && ((bounding >> p) & 1)) {
                W += W_per_input.col(p);
            }
        }
    }

    for (int p = 0; p < n_inputs; ++p) {
        Eigen::VectorXd w = W_per_input.col(p);
        if (wmtk::utils::orient_winding_number(w)) {
            logger().info("Correcting winding number for input {}", p);
        }
        if (!wmtk::utils::any_winding_number_inside(w)) {
            logger().warn("No winding number above 0.5 for input {}", p);
        }
        W_per_input.col(p) = w;
    }
    if (wmtk::utils::orient_winding_number(W)) logger().info("Correcting winding number");
    const bool whole_inside = wmtk::utils::any_winding_number_inside(W);
    if (!whole_inside) {
        logger().critical("Still Inverting..., Empty Output");
    }

    for (size_t i = 0; i < tets.size(); ++i) {
        auto& a = tet_finalize(tets[i].tid(*this));
        a.m_winding_number_per_input.resize(n_inputs);
        for (int p = 0; p < n_inputs; ++p) a.m_winding_number_per_input[p] = W_per_input(i, p);
        // Left at its default when no tet is inside, as compute_winding_number leaves it.
        if (whole_inside) a.m_winding_number_input = W(i);
    }
    m_has_input_winding_number = whole_inside;
}

void TetWildMesh::filter_with_input_surface_winding_number()
{
    std::vector<size_t> rm_tids;
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (!wmtk::utils::winding_number_inside(tet_finalize(tid).m_winding_number_input)) {
            rm_tids.emplace_back(tid);
        }
    }

    remove_tets_by_ids(rm_tids);
}

void TetWildMesh::filter_with_tracked_surface_winding_number()
{
    std::vector<size_t> rm_tids;
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (!wmtk::utils::winding_number_inside(tet_finalize(tid).m_winding_number_tracked)) {
            rm_tids.emplace_back(tid);
        }
    }

    remove_tets_by_ids(rm_tids);
}

void TetWildMesh::filter_with_flood_fill()
{
    std::map<int, size_t> id_counter;

    // find ID that appears the most on the boundary
    for (const Tuple& t : get_faces()) {
        if (t.switch_tetrahedron(*this)) {
            // face is interior
            continue;
        }
        // face is boundary
        const int id = tet_finalize(t.tid(*this)).part_id;

        if (id_counter.count(id) == 0) {
            id_counter[id] = 1;
        } else {
            id_counter[id]++;
        }
    }

    if (id_counter.size() != 1) {
        logger().warn(
            "There were {} flood fill IDs found at the boundary. Using the one with most "
            "occurances.",
            id_counter.size());
    }

    int best_id = id_counter.begin()->first;
    size_t best_count = id_counter.begin()->second;
    for (const auto& [id, count] : id_counter) {
        if (count > best_count) {
            best_id = id;
            best_count = count;
        }
    }

    logger().info("Filter with flood fill ID {}", best_id);

    std::vector<size_t> rm_tids;
    for (const Tuple& t : get_tets()) {
        const size_t tid = t.tid(*this);
        if (tet_finalize(tid).part_id == best_id) {
            rm_tids.emplace_back(tid);
        }
    }

    remove_tets_by_ids(rm_tids);
}


MeshData TetWildMesh::tet_mesh_data()
{
    consolidate_mesh();
    const auto& vtx = get_vertices();
    const auto& tets = get_tets();
    MeshData m;
    m.V.resize(Eigen::Index(vtx.size()), 3);
    for (size_t k = 0; k < vtx.size(); ++k) {
        m.V.row(Eigen::Index(k)) = m_vertex_attribute[vtx[k].vid(*this)].m_posf;
    }
    auto& T = m.cells[CellType::Tetrahedron].connectivity;
    T.resize(Eigen::Index(tets.size()), 4);
    for (size_t k = 0; k < tets.size(); ++k) {
        const auto vs = oriented_tet_vertices(tets[k]);
        for (int j = 0; j < 4; ++j) T(Eigen::Index(k), j) = int64_t(vs[j].vid(*this));
    }
    return m;
}


void TetWildMesh::init_vertex_order()
{
    // Per-vertex, independent: compute_vertex_order is const (reads connectivity
    // only) and each vid writes only its own m_order slot.
    const std::vector<Tuple> vs = get_vertices();
    threading::parallel_for(
        threading::range(0, vs.size()),
        [&](const threading::range& range) {
            for (size_t k = range.begin(); k < range.end(); ++k) {
                const size_t vid = vs[k].vid(*this);
                m_vertex_attribute[vid].m_order = compute_vertex_order(vid);
            }
        },
        NUM_THREADS);
}

int TetWildMesh::flood_fill(const InputSet bounding)
{
    // A face the fill crosses: not tracked, or, with filter_inputs, tracked for other inputs only.
    const bool all_inputs = bounding == ~InputSet(0);
    const auto crossed = [&](const Tuple& f) {
        const auto& attr = m_face_attribute[f.fid(*this)];
        return !attr.m_is_surface_fs || (!all_inputs && (attr.input_set() & bounding) == 0);
    };
    int current_id = 0;
    auto tets = get_tets();
    std::vector<char> visited(tet_capacity(), 0);

    for (const Tuple& t : tets) {
        size_t tid = t.tid(*this);
        if (visited[tid]) continue;

        // std::cout << "for loop current id: " << current_id << std::endl;

        visited[tid] = 1;

        tet_finalize(tid).part_id = current_id;

        auto f1 = t;
        auto f2 = t.switch_face(*this);
        auto f3 = t.switch_edge(*this).switch_face(*this);
        auto f4 = t.switch_vertex(*this).switch_edge(*this).switch_face(*this);

        std::queue<Tuple> bfs_queue;

        if (crossed(f1)) {
            // std::cout << "in 1" << std::endl;
            auto oppo_t = f1.switch_tetrahedron(*this);
            if (oppo_t.has_value()) {
                if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
            }
        }
        if (crossed(f2)) {
            // std::cout << "in 2" << std::endl;
            auto oppo_t = f2.switch_tetrahedron(*this);
            if (oppo_t.has_value()) {
                if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
            }
        }
        if (crossed(f3)) {
            // std::cout << "in 3" << std::endl;
            auto oppo_t = f3.switch_tetrahedron(*this);
            if (oppo_t.has_value()) {
                if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
            }
        }
        if (crossed(f4)) {
            // std::cout << "in 4" << std::endl;
            auto oppo_t = f4.switch_tetrahedron(*this);
            if (oppo_t.has_value()) {
                if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
            }
        }

        // std::cout << "while loop current id: ";

        while (!bfs_queue.empty()) {
            auto tmp = bfs_queue.front();
            bfs_queue.pop();
            size_t tmp_id = tmp.tid(*this);
            if (visited[tmp_id]) continue;

            visited[tmp_id] = 1;
            // std::cout << tmp_id << " ";

            tet_finalize(tmp_id).part_id = current_id;

            auto f_tmp1 = tmp;
            auto f_tmp2 = tmp.switch_face(*this);
            auto f_tmp3 = tmp.switch_edge(*this).switch_face(*this);
            auto f_tmp4 = tmp.switch_vertex(*this).switch_edge(*this).switch_face(*this);

            if (crossed(f_tmp1)) {
                auto oppo_t = f_tmp1.switch_tetrahedron(*this);
                if (oppo_t.has_value()) {
                    if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
                }
            }
            if (crossed(f_tmp2)) {
                auto oppo_t = f_tmp2.switch_tetrahedron(*this);
                if (oppo_t.has_value()) {
                    if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
                }
            }
            if (crossed(f_tmp3)) {
                auto oppo_t = f_tmp3.switch_tetrahedron(*this);
                if (oppo_t.has_value()) {
                    if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
                }
            }
            if (crossed(f_tmp4)) {
                auto oppo_t = f_tmp4.switch_tetrahedron(*this);
                if (oppo_t.has_value()) {
                    if (!visited[(*oppo_t).tid(*this)]) bfs_queue.push(*oppo_t);
                }
            }
        }

        // std::cout << std::endl;

        current_id++;
    }
    m_has_parts = true;
    return current_id;
}

void TetWildMesh::save_paraview(const std::string& path, const bool use_hdf5, MeshMap* output)
{
    if (!m_params.output_enabled && !output) return;
    // consolidate_mesh();

    // flood fill
    // int num_parts = flood_fill();
    // std::cout << "flood fill parts: " << num_parts << std::endl;
    const auto vs = get_vertices();
    const auto tets = get_tets();
    const auto faces = get_faces_by_condition([](auto& f) { return f.m_is_surface_fs; });

    MatrixXd V(vert_capacity(), 3);
    MatrixXi T(tet_capacity(), 4);
    MatrixXi F(faces.size(), 3);

    V.setZero();
    T.setZero();
    F.setZero();

    MatrixXd parts(tet_capacity(), 1);
    parts.setZero();
    MatrixXd wn_input(tet_capacity(), 1);
    wn_input.setZero();
    MatrixXd wn_tracked(tet_capacity(), 1);
    wn_tracked.setZero();
    MatrixXd t_energy(tet_capacity(), 1);
    t_energy.setZero();
    std::vector<VectorXd> wn_per_input;
    if (!tets.empty()) {
        wn_per_input.resize(tet_finalize(tets[0].tid(*this)).m_winding_number_per_input.size());
        for (VectorXd& wn : wn_per_input) {
            wn.setZero(tet_capacity());
        }
    }

    VectorXd v_sizing_field(vert_capacity());
    v_sizing_field.setZero();
    VectorXd v_is_rounded(vert_capacity());
    v_is_rounded.setZero();
    VectorXd v_is_on_surface(vert_capacity());
    v_is_on_surface.setZero();
    VectorXd v_is_on_open_boundary(vert_capacity());
    v_is_on_open_boundary.setZero();
    VectorXd v_order(vert_capacity());
    v_order.setZero();

    int index = 0;
    for (const Tuple& t : tets) {
        size_t tid = t.tid(*this);
        parts(index, 0) = tet_finalize(tid).part_id;
        wn_input(index, 0) = tet_finalize(tid).m_winding_number_input;
        wn_tracked(index, 0) = tet_finalize(tid).m_winding_number_tracked;
        t_energy(index, 0) = std::cbrt(m_tet_attribute[tid].m_quality);

        for (size_t i = 0; i < wn_per_input.size(); ++i) {
            wn_per_input[i][index] = tet_finalize(tid).m_winding_number_per_input[i];
        }

        const auto vs = oriented_tet_vertices(t);
        for (int j = 0; j < 4; j++) {
            T(index, j) = (int)vs[j].vid(*this);
        }
        ++index;
    }

    for (size_t i = 0; i < faces.size(); ++i) {
        for (size_t j = 0; j < 3; ++j) {
            F(i, j) = (int)faces[i][j];
        }
    }

    for (const auto& v : vs) {
        const auto vid = v.vid(*this);
        V.row(vid) = m_vertex_attribute[vid].m_posf;
        v_sizing_field[vid] = m_vertex_attribute[vid].m_sizing_scalar;
        v_is_rounded[vid] = m_vertex_attribute[vid].m_is_rounded ? 1 : 0;
        v_is_on_surface[vid] = m_vertex_attribute[vid].m_is_on_surface ? 1 : 0;
        v_is_on_open_boundary[vid] =
            vertex_has_edge_of_kind(vid, FeatureEdgeAttributes::order2) ? 1 : 0;
        v_order[vid] = m_vertex_attribute[vid].m_order;
    }

    if (output) T.conservativeResize(tets.size(), 4);
    std::shared_ptr<io::DataWriter> writer;
    if (use_hdf5) {
        log_and_throw_error("Cannot write HDF5");
        // writer = std::make_shared<paraviewo::HDF5VTUWriter>();
    } else {
        writer = std::make_shared<io::DataWriter>(output);
    }

    const auto out_path = path + (use_hdf5 ? ".hdf" : ".vtu");

    // Only the fields the finalization computed: the others would be their defaults.
    if (m_has_parts) writer->add_cell_field("part", parts);
    if (m_has_input_winding_number) writer->add_cell_field("winding_number_input", wn_input);
    if (m_has_tracked_winding_number) writer->add_cell_field("winding_number_tracked", wn_tracked);
    writer->add_cell_field("t_energy", t_energy);
    for (size_t i = 0; i < wn_per_input.size(); ++i) {
        // Named after the input when the caller supplied input_names, as in triwild's MSH
        // groups; otherwise numbered.
        const std::string wn_name = i < m_input_names.size()
                                        ? fmt::format("wn_{}", m_input_names[i])
                                        : fmt::format("wn_{}", i);
        writer->add_cell_field(wn_name, wn_per_input[i]);
    }
    writer->add_field("sizing_field", v_sizing_field);
    writer->add_field("is_rounded", v_is_rounded);
    writer->add_field("on_surface", v_is_on_surface);
    writer->add_field("on_open_boundary", v_is_on_open_boundary);
    writer->add_field("order", v_order);


    if (writer->write_mesh(out_path, V, T, paraviewo::CellType::Tetrahedron) && !output) {
        logger().info("Write {}", out_path);
    }

    // surface
    {
        const auto surf_out_path = path + "_surf.vtu";
        std::shared_ptr<io::DataWriter> surf_writer;
        surf_writer = std::make_shared<io::DataWriter>(output);
        surf_writer->add_field("sizing_field", v_sizing_field);
        surf_writer->add_field("is_rounded", v_is_rounded);
        surf_writer->add_field("on_surface", v_is_on_surface);
        surf_writer->add_field("on_open_boundary", v_is_on_open_boundary);
        surf_writer->add_field("order", v_order);

        if (surf_writer->write_mesh(surf_out_path, V, F, paraviewo::CellType::Triangle) &&
            !output) {
            logger().info("Write {}", surf_out_path);
        }
    }
}


TetWildMesh::ExportStruct TetWildMesh::export_mesh_data() const
{
    ExportStruct e;

    const auto vs = get_vertices();
    const auto tets = get_tets();
    const auto faces = get_faces_by_condition([](auto& f) { return f.m_is_surface_fs; });

    e.V.resize(vert_capacity(), 3);
    e.T.resize(tet_capacity(), 4);
    e.F.resize(faces.size(), 3);

    e.V.setZero();
    e.T.setZero();
    e.F.setZero();

    e.t_part.resize(tet_capacity(), 1);
    e.t_part.setZero();
    e.t_winding_number_input.resize(tet_capacity(), 1);
    e.t_winding_number_input.setZero();
    e.t_winding_number_tracked.resize(tet_capacity(), 1);
    e.t_winding_number_tracked.setZero();
    e.t_amips.resize(tet_capacity(), 1);
    e.t_amips.setZero();
    if (!tets.empty()) {
        e.t_winding_number_per_input.setZero(
            tet_capacity(),
            tet_finalize(tets[0].tid(*this)).m_winding_number_per_input.size());
    }

    int index = 0;
    for (const Tuple& t : tets) {
        size_t tid = t.tid(*this);
        e.t_part(index, 0) = tet_finalize(tid).part_id;
        e.t_winding_number_input(index, 0) = tet_finalize(tid).m_winding_number_input;
        e.t_winding_number_tracked(index, 0) = tet_finalize(tid).m_winding_number_tracked;
        e.t_amips(index, 0) = std::cbrt(m_tet_attribute[tid].m_quality);

        for (size_t i = 0; i < (size_t)e.t_winding_number_per_input.cols(); ++i) {
            e.t_winding_number_per_input(index, i) =
                tet_finalize(tid).m_winding_number_per_input[i];
        }

        const auto vs = oriented_tet_vertices(t);
        for (int j = 0; j < 4; j++) {
            e.T(index, j) = vs[j].vid(*this);
        }
        ++index;
    }

    for (size_t i = 0; i < faces.size(); ++i) {
        for (size_t j = 0; j < 3; ++j) {
            e.F(i, j) = (int)faces[i][j];
        }
    }

    for (const auto& v : vs) {
        const auto vid = v.vid(*this);
        e.V.row(vid) = m_vertex_attribute[vid].m_posf;
    }

    return e;
}

} // namespace wmtk::components::tetwild
