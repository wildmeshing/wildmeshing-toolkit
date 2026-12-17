#pragma once

#include "rod_tet_geometry.hpp"
#include "tet_backend.hpp"

#include <numeric>
#include <queue>

namespace wmtk::components::prismatic_mesh::quality {

// Stock TetWild operations with live rod/background region labels. Cell-label
// propagation follows SimWildMesh's split and interior/surface swap hooks.
class TaggedTetPatch final : public StockFixedBackground
{
    wmtk::AttributeCollection<int> regions;
    wmtk::AttributeContainerGroup cell_attributes;
    std::map<wmtk::simplex::Edge, int> split_regions;
    std::map<size_t, int> ring_regions;
    int swap_region = 0;
    size_t rejected_region_invariants = 0;
    bool smoothing_enabled;
    std::vector<int64_t> original_rows;
    wmtk::AttributeCollection<uint8_t> refinement_active;
    wmtk::AttributeCollection<uint8_t> sizing_core;
    bool localized_refinement = false;
    std::shared_ptr<const RodTetGeometry> geometry;
    size_t rejected_geometry = 0;
    bool projected_relocation = false;
    double relocation_threshold = 100;
    std::vector<Vector3d> relocation_origins;
    size_t gradient_attempts = 0, gradient_accepted = 0;
    double radius_coefficient = 0;
    double face_coefficient = 0;
    std::map<std::array<size_t, 2>, double> face_refinement_edges;
    size_t priority_splits = 0, priority_bg_splits = 0;
    size_t neighborhood_bg_moves = 0, neighborhood_interface_moves = 0;

    std::vector<uint8_t> bad_rod_star(double threshold) const
    {
        std::vector<uint8_t> seeds(vert_capacity(), false), active(vert_capacity(), false);
        for (const auto& t : get_tets()) {
            const size_t tid = t.tid(*this);
            if (regions[tid] != 2 || std::cbrt(cell_quality(tid)) <= threshold) continue;
            for (size_t v : oriented_tet_vids(tid)) seeds[v] = true;
        }
        if (geometry && geometry->face_fitting)
            for (const auto& face : get_faces()) {
                const auto other = face.switch_tetrahedron(*this);
                if (!other || regions[face.tid(*this)] == regions[other->tid(*this)]) continue;
                const auto ids = get_face_vids(face);
                if (geometry
                        ->face_radius_sample(
                            {m_vertex_attribute[ids[0]].m_posf,
                             m_vertex_attribute[ids[1]].m_posf,
                             m_vertex_attribute[ids[2]].m_posf})
                        .maximum_relative_error > geometry->face_distance_tolerance_ratio)
                    for (size_t v : ids) seeds[v] = true;
            }
        // Include complete cofaces on BOTH sides of every bad rod vertex. Even
        // a good BG tet may need to move to free the shared interface point.
        for (const auto& t : get_tets()) {
            const auto ids = oriented_tet_vids(t.tid(*this));
            if (std::any_of(ids.begin(), ids.end(), [&](size_t v) { return seeds[v]; }))
                for (size_t v : ids) active[v] = true;
        }
        return active;
    }

    // Vertex surface flags may outlive a material face after a collapse or swap.
    // The region interface itself is the authority for the radius objective.
    std::vector<std::array<size_t, 3>> material_faces_at_vertex(size_t v) const
    {
        std::vector<std::array<size_t, 3>> faces;
        for (size_t tid : get_one_ring_tids_for_vertex(v))
            for (int j = 0; j < 4; ++j) {
                const auto face = tuple_from_face(tid, j);
                const auto other = face.switch_tetrahedron(*this);
                if (!other || regions[tid] == regions[other->tid(*this)]) continue;
                auto ids = get_face_vids(face);
                if (std::find(ids.begin(), ids.end(), v) == ids.end()) continue;
                std::sort(ids.begin(), ids.end());
                faces.push_back(ids);
            }
        std::sort(faces.begin(), faces.end());
        faces.erase(std::unique(faces.begin(), faces.end()), faces.end());
        return faces;
    }

public:
    struct Snapshot
    {
        std::vector<wmtk::Vector3d> points;
        std::vector<int64_t> original;
        std::vector<Tet> cells;
        std::vector<int> regions;
        std::vector<double> sizing;
        std::vector<uint8_t> fixed;
        std::vector<std::array<size_t, 2>> features;
        std::vector<std::array<size_t, 3>> interface_triangles;
        Json quality;
    };

    std::function<bool()> cancelled;

    TaggedTetPatch(
        wmtk::OptimizerParameters& params,
        const std::vector<wmtk::Vector3d>& points,
        const std::vector<Tet>& cells,
        const std::vector<uint8_t>& fixed,
        const std::vector<std::array<size_t, 2>>& features,
        const std::vector<int>& labels,
        const std::vector<double>& sizing,
        bool smooth,
        const std::vector<int64_t>& original = {},
        std::shared_ptr<const RodTetGeometry> reference = nullptr)
        : StockFixedBackground(params, points, cells, fixed, "", sizing)
        , smoothing_enabled(smooth)
        , geometry(std::move(reference))
        , relocation_origins(points)
    {
        if (geometry) m_envelope = geometry->radius_driven ? geometry->curve : geometry->surface;
        original_rows = original;
        if (original_rows.empty()) {
            original_rows.resize(points.size());
            std::iota(original_rows.begin(), original_rows.end(), int64_t(0));
        }
        if (original_rows.size() != points.size())
            throw std::invalid_argument("rod_tet_original_rows_size");
        m_vertex_attr_group.add(&refinement_active);
        m_vertex_attr_group.add(&sizing_core);
        refinement_active.resize(m_vertex_attribute.size());
        sizing_core.resize(m_vertex_attribute.size());
        cell_attributes.add(p_tet_attrs);
        cell_attributes.add(&regions);
        // Operations consume the preallocated slots without resizing. The live
        // count is insufficient for an attribute registered after initialization.
        regions.resize(tet_storage_capacity());
        p_tet_attrs = &cell_attributes;
        for (size_t i = 0; i < cells.size(); ++i) regions[i] = labels.at(i);
        enable_feature_edge_tracking();
        std::set<std::array<size_t, 2>> wanted(features.begin(), features.end());
        for (const auto& edge : get_edges()) {
            std::array<size_t, 2> key{edge.vid(*this), edge.switch_vertex(*this).vid(*this)};
            std::sort(key.begin(), key.end());
            if (wanted.erase(key))
                m_feature_edge_attribute[edge.eid(*this)].add(FeatureEdgeAttributes::feature);
        }
        if (!wanted.empty()) throw std::runtime_error("rod_tet_input_edge_missing");
        for (const auto& face : get_faces()) {
            const auto other = face.switch_tetrahedron(*this);
            if (!other || regions[face.tid(*this)] == regions[other->tid(*this)]) continue;
            auto& attr = m_face_attribute[face.fid(*this)];
            attr.m_is_surface_fs = true;
            attr.labels_mut().insert(0);
            for (size_t v : get_face_vids(face)) m_vertex_attribute[v].m_is_on_surface = true;
        }
        if (geometry && geometry->radius_driven) {
            size_t surface_vertices = 0;
            for (size_t v = 0; v < points.size(); ++v)
                surface_vertices += m_vertex_attribute[v].m_is_on_surface && !fixed[v];
            radius_coefficient =
                surface_vertices ? geometry->radius_weight * cells.size() / double(surface_vertices)
                                 : 0;
            if (geometry->face_fitting)
                face_coefficient =
                    geometry->radius_weight * cells.size() / geometry->reference_area;
        }
    }

    bool allow_surface_swap() const override { return true; }
    bool check_surface_topology() const override { return true; }
    std::shared_ptr<Envelope> surface_envelope_for_face(
        const std::array<size_t, 3>& face,
        const FaceAttributes& attr) const override
    {
        // The centerline's distance structure is an EDGE envelope, not a
        // triangle reference. Radius mode checks its scalar field explicitly.
        return geometry && geometry->radius_driven
                   ? nullptr
                   : TetOptimizerMesh::surface_envelope_for_face(face, attr);
    }
    std::shared_ptr<Envelope> collapsing_edge_envelope(size_t a, size_t b) const override
    {
        return geometry && geometry->radius_driven
                   ? nullptr
                   : TetOptimizerMesh::collapsing_edge_envelope(a, b);
    }
    std::shared_ptr<Envelope> smoothing_energy_envelope(size_t) const override
    {
        return geometry && !geometry->radius_driven ? geometry->surface : nullptr;
    }
    bool smoothing_position_is_allowed(size_t v, const Vector3d& p) const override
    {
        const bool surface = geometry && geometry->radius_driven
                                 ? !material_faces_at_vertex(v).empty()
                                 : m_vertex_attribute[v].m_is_on_surface;
        return TetOptimizerMesh::smoothing_position_is_allowed(v, p) &&
               (!geometry || !surface || geometry->point_allowed(p));
    }
    bool smooth_before(const Tuple& vertex) override
    {
        return smoothing_enabled && StockFixedBackground::smooth_before(vertex);
    }
    bool collapse_before_vertex(size_t removed, size_t survivor, double t) override
    {
        if (geometry && geometry->radius_driven && !material_faces_at_vertex(removed).empty() &&
            material_faces_at_vertex(survivor).empty())
            return false;
        return StockFixedBackground::collapse_before_vertex(removed, survivor, t);
    }
    // Run independently of sizing refinement, before any topology operations.
    // Surface vertices keep their entry identities and stay within one immutable
    // half envelope width of their entry positions. With unchanged triangles this also
    // bounds reverse coverage, rather than only distance to some nearby surface.
    void relocate_projected(double threshold, int sweeps)
    {
        relocation_threshold = threshold;
        projected_relocation = true;
        try {
            local_operations({0, 0, 0, sweeps});
        } catch (...) {
            projected_relocation = false;
            throw;
        }
        projected_relocation = false;
    }

    Json relax_rod_background_neighborhoods(double threshold, int sweeps)
    {
        Json result{
            {"background_interior_attempts", 0},
            {"background_interior_moves", 0},
            {"interface_attempts", 0},
            {"interface_moves", 0},
            {"rod_interior_moves", 0}};
        if (!smoothing_enabled || !geometry || !geometry->radius_driven || sweeps <= 0)
            return result;
        for (int sweep = 0; sweep < sweeps && !(cancelled && cancelled()); ++sweep) {
            const auto active = bad_rod_star(threshold);
            std::array<std::vector<std::pair<double, size_t>>, 3> groups;
            for (const auto& v : get_vertices()) {
                const size_t id = v.vid(*this);
                if (!active[id]) continue;
                bool rod = false, bg = false;
                double worst = 0;
                for (size_t tid : get_one_ring_tids_for_vertex(id)) {
                    rod |= regions[tid] == 2;
                    bg |= regions[tid] == 3;
                    worst = std::max(worst, cell_quality(tid));
                }
                // First relax BG-only vertices, then the shared interface, then
                // rod interiors. Each move still tests its full incident star.
                groups[rod ? (bg ? 1 : 2) : 0].emplace_back(worst, id);
            }
            size_t moves = 0;
            for (size_t group = 0; group < groups.size(); ++group) {
                auto& vertices = groups[group];
                std::sort(vertices.begin(), vertices.end(), std::greater<>());
                for (const auto& [worst, id] : vertices) {
                    if (cancelled && cancelled()) break;
                    const auto v = tuple_from_vertex(id);
                    if (!smooth_before(v)) continue;
                    if (group < 2)
                        result[group ? "interface_attempts" : "background_interior_attempts"] =
                            result[group ? "interface_attempts" : "background_interior_attempts"]
                                .get<size_t>() +
                            1;
                    if (!smooth_vertex(v)) continue;
                    ++moves;
                    const char* key = group == 0   ? "background_interior_moves"
                                      : group == 1 ? "interface_moves"
                                                   : "rod_interior_moves";
                    result[key] = result[key].get<size_t>() + 1;
                    neighborhood_bg_moves += group == 0;
                    neighborhood_interface_moves += group == 1;
                }
            }
            if (!moves) break;
        }
        return result;
    }

    Json split_bad_rod_background_neighborhoods(double threshold, size_t limit)
    {
        Json result{
            {"candidate_edges", 0},
            {"attempted", 0},
            {"committed", 0},
            {"with_background_cofaces", 0},
            {"samples", Json::array()}};
        if (!limit || !geometry || !geometry->radius_driven) return result;
        const auto active = bad_rod_star(threshold);
        struct Candidate
        {
            std::array<size_t, 2> edge;
            double quality;
            int region;
        };
        std::map<std::array<size_t, 2>, Candidate> candidates;
        for (const auto& t : get_tets()) {
            const size_t tid = t.tid(*this);
            const double quality = std::cbrt(cell_quality(tid));
            const auto ids = oriented_tet_vids(tid);
            if (quality <= threshold ||
                !std::any_of(ids.begin(), ids.end(), [&](size_t v) { return active[v]; }))
                continue;
            double longest = -1;
            std::array<size_t, 2> chosen{};
            for (int a = 0; a < 4; ++a)
                for (int b = a + 1; b < 4; ++b) {
                    const auto e = tuple_from_edge({ids[a], ids[b]});
                    if (e.is_boundary_edge(*this) ||
                        m_feature_edge_attribute[e.eid(*this)].is_tagged())
                        continue;
                    const double length = get_length2(e);
                    if (length > longest) {
                        longest = length;
                        chosen = {ids[a], ids[b]};
                        std::sort(chosen.begin(), chosen.end());
                    }
                }
            if (!(longest > 0)) continue;
            const auto it = candidates.find(chosen);
            if (it == candidates.end() || it->second.quality < quality)
                candidates[chosen] = {chosen, quality, regions[tid]};
        }
        std::vector<Candidate> ordered;
        for (const auto& [edge, candidate] : candidates) ordered.push_back(candidate);
        std::sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) {
            return a.quality != b.quality ? a.quality > b.quality : a.edge < b.edge;
        });
        result["candidate_edges"] = ordered.size();
        size_t attempted = 0, committed = 0, with_bg = 0;
        // Original edges only: one generation per batch. These share the same
        // StockFixedBackground budget as the subsequent isotropic split pass.
        for (const auto& candidate : ordered) {
            if (committed >= limit || !remaining_split_budget() || (cancelled && cancelled()))
                break;
            const auto edge = tuple_from_edge(candidate.edge);
            bool bg = false;
            for (size_t tid : get_incident_tids_for_edge(edge)) bg |= regions[tid] == 3;
            std::vector<Tuple> children;
            ++attempted;
            const bool accepted = split_edge(edge, children);
            committed += accepted;
            with_bg += accepted && bg;
            if (result["samples"].size() < 12)
                result["samples"].push_back(
                    {{"edge", candidate.edge},
                     {"source_AMIPS", candidate.quality},
                     {"source_region", candidate.region},
                     {"has_background_cofaces", bg},
                     {"accepted", accepted}});
        }
        priority_splits += committed;
        priority_bg_splits += with_bg;
        result["attempted"] = attempted;
        result["committed"] = committed;
        result["with_background_cofaces"] = with_bg;
        return result;
    }

    Json split_sizing_neighborhood(size_t limit)
    {
        Json result{
            {"due_edges", 0},
            {"attempted", 0},
            {"committed", 0},
            {"with_background_cofaces", 0},
            {"samples", Json::array()}};
        if (!limit || !geometry || !geometry->radius_driven) return result;
        std::vector<std::pair<double, std::array<size_t, 2>>> due;
        const auto& positions = std::as_const(m_vertex_attribute);
        for (const auto& e : get_edges()) {
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            if ((!sizing_core[a] && !sizing_core[b]) || !refinement_active[a] ||
                !refinement_active[b] || e.is_boundary_edge(*this) ||
                m_feature_edge_attribute[e.eid(*this)].is_tagged() || !split_edge_is_due(e))
                continue;
            const double target =
                .5 * m_params.l * (positions[a].m_sizing_scalar + positions[b].m_sizing_scalar);
            std::array<size_t, 2> edge{a, b};
            std::sort(edge.begin(), edge.end());
            due.emplace_back(std::sqrt(get_length2(e)) / target, edge);
        }
        std::sort(due.begin(), due.end(), [](const auto& a, const auto& b) {
            return a.first != b.first ? a.first > b.first : a.second < b.second;
        });
        if (geometry->face_fitting)
            std::stable_sort(due.begin(), due.end(), [&](const auto& a, const auto& b) {
                const auto ai = face_refinement_edges.find(a.second);
                const auto bi = face_refinement_edges.find(b.second);
                const double ae = ai == face_refinement_edges.end() ? 0 : ai->second;
                const double be = bi == face_refinement_edges.end() ? 0 : bi->second;
                return ae > be;
            });
        result["due_edges"] = due.size();
        size_t attempted = 0, committed = 0, with_bg = 0, geometry_splits = 0;
        for (const auto& [ratio, ids] : due) {
            if (committed >= limit || !remaining_split_budget() || (cancelled && cancelled()))
                break;
            const auto e = tuple_from_edge(ids);
            bool bg = false;
            for (size_t tid : get_incident_tids_for_edge(e)) bg |= regions[tid] == 3;
            std::vector<Tuple> children;
            ++attempted;
            const bool accepted = split_edge(e, children);
            committed += accepted;
            with_bg += accepted && bg;
            geometry_splits += accepted && face_refinement_edges.count(ids);
            if (result["samples"].size() < 12)
                result["samples"].push_back(
                    {{"edge", ids},
                     {"length_to_target", ratio},
                     {"has_background_cofaces", bg},
                     {"accepted", accepted}});
        }
        result["attempted"] = attempted;
        result["committed"] = committed;
        result["with_background_cofaces"] = with_bg;
        result["face_distance_splits"] = geometry_splits;
        return result;
    }
    bool smooth_after(const Tuple& vertex) override
    {
        const bool radius_mode = geometry && geometry->radius_driven;
        if (!projected_relocation && !radius_mode) return TetOptimizerMesh::smooth_after(vertex);
        const size_t v = vertex.vid(*this);
        const auto ring = get_one_ring_tets_for_vertex(vertex);
        double maximum = 0;
        for (const auto& t : ring) maximum = std::max(maximum, cell_quality(t.tid(*this)));
        if (!(maximum > 0) || !std::isfinite(maximum)) return false;
        const auto& positions = std::as_const(m_vertex_attribute);
        const Vector3d origin = positions[v].m_posf;
        std::vector<std::array<size_t, 3>> surface_faces;
        if (radius_mode) surface_faces = material_faces_at_vertex(v);
        const bool surface = radius_mode ? !surface_faces.empty() : positions[v].m_is_on_surface;
        const double radius_before =
            radius_mode && surface ? geometry->radius_sample(origin).residual : 0;
        double face_energy = 0, face_error = 0;
        Vector3d face_gradient = Vector3d::Zero();
        if (surface && geometry && geometry->face_fitting)
            for (const auto& ids : surface_faces) {
                const auto sample = geometry->face_radius_sample(
                    {positions[ids[0]].m_posf, positions[ids[1]].m_posf, positions[ids[2]].m_posf});
                face_energy += sample.energy;
                face_error = std::max(face_error, sample.maximum_relative_error);
                for (int k = 0; k < 3; ++k)
                    if (ids[k] == v) face_gradient += sample.gradient[k];
            }
        if (projected_relocation && std::cbrt(maximum) <= relocation_threshold &&
            (!radius_mode || !surface || std::abs(radius_before) <= .01) &&
            (!geometry || !geometry->face_fitting ||
             face_error <= geometry->face_distance_tolerance_ratio))
            return false;
        ++gradient_attempts;
        std::vector<std::array<double, 12>> assembled;
        double before = 0;
        for (const auto& t : ring) {
            if (is_inverted(t)) return false;
            const auto ids = orient_preserve_tet_reorder(oriented_tet_vids(t.tid(*this)), v);
            std::array<double, 12> coordinates;
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 3; ++j) coordinates[3 * i + j] = positions[ids[i]].m_posf[j];
            assembled.push_back(coordinates);
            before += std::cbrt(cell_quality(t.tid(*this)) / maximum);
        }
        optimization::AMIPSEnergy3D energy(assembled);
        VectorXd gradient;
        energy.gradient(origin, gradient);
        const double scale = std::cbrt(maximum);
        if (radius_mode && surface) {
            const auto sample = geometry->radius_sample(origin);
            gradient += 2 * radius_coefficient * sample.residual * sample.gradient;
            before += radius_coefficient * radius_before * radius_before / scale;
            gradient += face_coefficient * face_gradient;
            before += face_coefficient * face_energy / scale;
        }
        if (gradient.size() != 3 || !gradient.allFinite() || !(gradient.stableNorm() > 0))
            return false;
        const Vector3d direction = -Vector3d(gradient) / gradient.stableNorm();
        if (surface && !geometry) return false;
        double mean_length = 0;
        const auto neighbors = get_one_ring_vids_for_vertex(v);
        for (size_t u : neighbors) mean_length += (positions[u].m_posf - origin).norm();
        mean_length /= std::max(size_t(1), neighbors.size());
        const double step =
            surface ? std::min(
                          .25 * mean_length,
                          radius_mode ? .25 * geometry->radius : .5 * geometry->tolerance)
                    : .25 * mean_length;
        if (surface && !radius_mode) {
            const auto incident_surface = get_surface_faces_for_vertex(v);
            for (const auto& f : incident_surface.faces()) {
                const auto ids = f.vertices();
                surface_faces.push_back({ids[0], ids[1], ids[2]});
            }
        }
        const auto restore = [&] {
            m_vertex_attribute[v].m_posf = origin;
            m_vertex_attribute[v].set_pos_to_posf();
        };
        std::vector<double> qualities(ring.size());
        for (int backtrack = 0; backtrack < 32; ++backtrack) {
            restore();
            if (cancelled && cancelled()) break;
            Vector3d candidate = origin + std::ldexp(step, -backtrack) * direction;
            // Test the projected position, not a rejected off-surface precursor.
            if (surface && !radius_mode) {
                Vector3d projected;
                geometry->surface->nearest_point(candidate, projected);
                candidate = projected;
                // FastEnvelope uses conservative inscribed polyhedra (its
                // guaranteed ball is eps/sqrt(3)), rather than a full eps ball.
                // Half eps leaves room for the reverse full-triangle predicate.
                if ((candidate - relocation_origins.at(v)).norm() >
                    .5 * geometry->tolerance * (1 - 1e-10))
                    continue;
            }
            if (candidate == origin || !smoothing_position_is_allowed(v, candidate)) continue;
            auto& attr = m_vertex_attribute[v];
            attr.m_posf = candidate;
            attr.set_pos_to_posf();
            bool valid = true;
            for (const auto& t : ring)
                if (is_inverted(t)) {
                    valid = false;
                    break;
                }
            if (!valid) continue;
            double after = 0, worst = 0;
            for (size_t i = 0; i < ring.size(); ++i) {
                qualities[i] = get_quality(ring[i]);
                worst = std::max(worst, qualities[i]);
                after += std::cbrt(qualities[i] / maximum);
            }
            if (radius_mode && surface) {
                const double residual = geometry->radius_sample(candidate).residual;
                after += radius_coefficient * residual * residual / scale;
                if (geometry->face_fitting)
                    for (const auto& ids : surface_faces)
                        after += face_coefficient *
                                 geometry
                                     ->face_radius_sample(
                                         {positions[ids[0]].m_posf,
                                          positions[ids[1]].m_posf,
                                          positions[ids[2]].m_posf})
                                     .energy /
                                 scale;
            }
            if (!std::isfinite(after) || (!radius_mode && worst > maximum * (1 + 1e-10)) ||
                !(after < before - 1e-12 * std::max(1., before)))
                continue;
            for (const auto& ids : surface_faces)
                if (!geometry->triangle_allowed(
                        {positions[ids[0]].m_posf,
                         positions[ids[1]].m_posf,
                         positions[ids[2]].m_posf})) {
                    valid = false;
                    break;
                }
            if (!valid || (m_track_feature_edges && vertex_has_tagged_edge(v) &&
                           !feature_edges_at_vertex_inside(v)))
                continue;
            for (size_t i = 0; i < ring.size(); ++i)
                set_cell_quality(ring[i].tid(*this), qualities[i]);
            ++gradient_accepted;
            ++m_smooth_rejects.accepted;
            return true;
        }
        restore();
        return false;
    }
    bool split_edge_before(const Tuple& edge) override
    {
        if (m_feature_edge_attribute[edge.eid(*this)].is_tagged()) return false;
        if (localized_refinement && (!refinement_active[edge.vid(*this)] ||
                                     !refinement_active[edge.switch_vertex(*this).vid(*this)]))
            return false;
        return StockFixedBackground::split_edge_before(edge);
    }
    void split_after_vertex(size_t v, bool boundary) override
    {
        // One generation per batch: new edges are reconsidered only after the
        // repair and a fresh sizing/quality selection, not recursively split.
        refinement_active[v] = 0;
        sizing_core[v] = 0;
        if (m_vertex_attribute[v].m_is_rounded)
            StockFixedBackground::split_after_vertex(v, boundary);
    }
    bool split_edge_after(const Tuple& vertex) override
    {
        return TetOptimizerMesh::split_edge_after(vertex) &&
               m_vertex_attribute[vertex.vid(*this)].m_is_rounded;
    }
    bool split_before_cells(const Tuple& edge, const std::vector<Tuple>& parents) override
    {
        split_regions.clear();
        const auto e = simplex_from_edge(edge);
        for (const auto& parent : parents)
            split_regions[simplex_from_tet(parent).opposite_edge(e)] = regions[parent.tid(*this)];
        return true;
    }
    bool split_after_cells(size_t a, size_t b, size_t v, const std::vector<Tuple>& children)
        override
    {
        for (const auto& child : children) {
            const auto ids = oriented_tet_vids(child.tid(*this));
            const bool has_a = std::find(ids.begin(), ids.end(), a) != ids.end();
            const auto opposite =
                simplex_from_tet(child).opposite_edge(wmtk::simplex::Edge(has_a ? a : b, v));
            const auto it = split_regions.find(opposite);
            if (it == split_regions.end()) return false;
            regions[child.tid(*this)] = it->second;
        }
        return true;
    }
    bool swap_edge_before(const Tuple& edge) override
    {
        return !(cancelled && cancelled()) && !edge.is_boundary_edge(*this) &&
               TetOptimizerMesh::swap_edge_before(edge);
    }
    bool swap_face_before(const Tuple& face) override
    {
        return !(cancelled && cancelled()) && !face.is_boundary_face(*this) &&
               TetOptimizerMesh::swap_face_before(face);
    }
    bool swap_before_interior(const std::vector<size_t>& tids) override
    {
        if (cancelled && cancelled()) return false;
        swap_region = regions[tids.at(0)];
        const auto first = oriented_tet_vids(tids[0]);
        std::set<size_t> common(first.begin(), first.end());
        for (size_t t : tids) {
            if (regions[t] != swap_region) return false;
            const auto ids = oriented_tet_vids(t);
            for (auto it = common.begin(); it != common.end();) {
                if (std::find(ids.begin(), ids.end(), *it) == ids.end())
                    it = common.erase(it);
                else
                    ++it;
            }
        }
        if (common.size() == 2 &&
            tuple_from_edge({*common.begin(), *common.rbegin()}).is_boundary_edge(*this))
            return false;
        return true;
    }
    bool swap_before_surface(
        const std::vector<size_t>& tids,
        size_t a,
        size_t b,
        size_t c,
        size_t d) override
    {
        if ((cancelled && cancelled()) || tuple_from_edge({a, b}).is_boundary_edge(*this))
            return false;
        ring_regions.clear();
        for (size_t t : tids)
            for (size_t v : oriented_tet_vids(t)) {
                if (v == a || v == b || v == c || v == d) continue;
                const auto [it, inserted] = ring_regions.try_emplace(v, regions[t]);
                if (!inserted && it->second != regions[t]) return false;
            }
        return true;
    }
    bool swap_after_cells(const std::vector<size_t>& tids, bool surface) override
    {
        for (size_t t : tids) {
            int region = surface ? 0 : swap_region;
            if (surface)
                for (size_t v : oriented_tet_vids(t)) {
                    const auto it = ring_regions.find(v);
                    if (it == ring_regions.end()) continue;
                    if (region && region != it->second) return false;
                    region = it->second;
                }
            if (!region) return false;
            regions[t] = region;
        }
        return true;
    }
    bool invariants(const std::vector<Tuple>& cells) override
    {
        const auto& labels = regions;
        const auto& surfaces = m_face_attribute;
        const auto& positions = std::as_const(m_vertex_attribute);
        for (const auto& cell : cells)
            for (int j = 0; j < 4; ++j) {
                const auto face = tuple_from_face(cell.tid(*this), j);
                const auto other = face.switch_tetrahedron(*this);
                if (!other) continue;
                const bool different = labels[face.tid(*this)] != labels[other->tid(*this)];
                if (different != surfaces[face.fid(*this)].m_is_surface_fs) {
                    ++rejected_region_invariants;
                    return false;
                }
                if (different && geometry) {
                    const auto ids = get_face_vids(face);
                    if (geometry->radius_driven && !geometry->triangle_allowed(
                                                       {positions[ids[0]].m_posf,
                                                        positions[ids[1]].m_posf,
                                                        positions[ids[2]].m_posf})) {
                        ++rejected_geometry;
                        return false;
                    }
                    for (size_t v : ids)
                        if (!geometry->point_allowed(positions[v].m_posf)) {
                            ++rejected_geometry;
                            return false;
                        }
                }
            }
        return TetOptimizerMesh::invariants(cells);
    }

    Json prepare_quality_refinement(
        double threshold,
        int rings,
        int level,
        int background_sizing_rings = 2)
    {
        localized_refinement = true;
        m_force_split_edges.clear();
        face_refinement_edges.clear();
        const size_t capacity = m_vertex_attribute.size();
        std::vector<uint8_t> active(capacity, false);
        std::vector<std::vector<std::pair<size_t, double>>> neighbors(capacity);
        const auto edges = get_edges();
        for (const auto& e : edges) {
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            const double length =
                (m_vertex_attribute[a].m_posf - m_vertex_attribute[b].m_posf).norm();
            neighbors[a].push_back({b, length});
            neighbors[b].push_back({a, length});
        }
        size_t bad = 0;
        for (const auto& t : get_tets()) {
            if (std::cbrt(cell_quality(t.tid(*this))) <= threshold) continue;
            ++bad;
            const auto ids = oriented_tet_vids(t.tid(*this));
            double longest = -1;
            std::array<size_t, 2> chosen{};
            for (size_t v : ids) active[v] = true;
            for (int a = 0; a < 4; ++a)
                for (int b = a + 1; b < 4; ++b) {
                    const auto e = tuple_from_edge({ids[a], ids[b]});
                    if (e.is_boundary_edge(*this) ||
                        m_feature_edge_attribute[e.eid(*this)].is_tagged())
                        continue;
                    const double length = get_length2(e);
                    if (length > longest) {
                        longest = length;
                        chosen = {ids[a], ids[b]};
                    }
                }
            if (longest > 0) m_force_split_edges.insert(wmtk::simplex::Edge(chosen[0], chosen[1]));
        }
        std::vector<double> face_sizes(capacity, m_params.l);
        size_t bad_faces = 0;
        if (geometry && geometry->face_fitting)
            for (const auto& face : get_faces()) {
                const auto other = face.switch_tetrahedron(*this);
                if (!other || regions[face.tid(*this)] == regions[other->tid(*this)]) continue;
                const auto ids = get_face_vids(face);
                const double error = geometry
                                         ->face_radius_sample(
                                             {m_vertex_attribute[ids[0]].m_posf,
                                              m_vertex_attribute[ids[1]].m_posf,
                                              m_vertex_attribute[ids[2]].m_posf})
                                         .maximum_relative_error;
                if (error <= geometry->face_distance_tolerance_ratio) continue;
                ++bad_faces;
                const double target =
                    m_params.l * std::clamp(
                                     std::sqrt(geometry->face_distance_tolerance_ratio / error),
                                     .125,
                                     1.);
                double longest = -1;
                std::array<size_t, 2> chosen{};
                for (int k = 0; k < 3; ++k) {
                    active[ids[k]] = true;
                    face_sizes[ids[k]] = std::min(face_sizes[ids[k]], target);
                    const auto edge = tuple_from_edge({ids[k], ids[(k + 1) % 3]});
                    if (edge.is_boundary_edge(*this) ||
                        m_feature_edge_attribute[edge.eid(*this)].is_tagged())
                        continue;
                    std::array<size_t, 2> key{ids[k], ids[(k + 1) % 3]};
                    std::sort(key.begin(), key.end());
                    face_refinement_edges[key] = std::max(face_refinement_edges[key], error);
                    if (get_length2(edge) > longest) {
                        longest = get_length2(edge);
                        chosen = key;
                    }
                }
                if (longest > 0)
                    m_force_split_edges.insert(wmtk::simplex::Edge(chosen[0], chosen[1]));
            }
        for (int ring = 0; ring < rings; ++ring) {
            auto grown = active;
            for (const auto& v : get_vertices())
                if (active[v.vid(*this)])
                    for (const auto& [u, distance] : neighbors[v.vid(*this)]) grown[u] = true;
            active = std::move(grown);
        }
        const bool radius_mode = geometry && geometry->radius_driven;
        std::vector<uint8_t> core(capacity, false), core_cells(tet_storage_capacity(), false);
        if (radius_mode) {
            for (const auto& t : get_tets())
                if (regions[t.tid(*this)] == 2) {
                    core_cells[t.tid(*this)] = true;
                    for (size_t v : oriented_tet_vids(t.tid(*this))) core[v] = true;
                }
            for (int ring = 0; ring < background_sizing_rings; ++ring) {
                auto grown = core;
                for (const auto& t : get_tets()) {
                    const size_t tid = t.tid(*this);
                    if (regions[tid] != 3) continue;
                    const auto ids = oriented_tet_vids(tid);
                    if (std::any_of(ids.begin(), ids.end(), [&](size_t v) { return core[v]; })) {
                        core_cells[tid] = true;
                        for (size_t v : ids) grown[v] = true;
                    }
                }
                core = std::move(grown);
            }
        }
        std::vector<double> sizes(capacity, m_params.l);
        const double refined_length = m_params.l * std::pow(.5, std::min(level, 3));
        for (const auto& v : get_vertices()) {
            const size_t id = v.vid(*this);
            refinement_active[id] = active[id];
            sizing_core[id] = core[id];
            if (radius_mode) refinement_active[id] = 1;
            sizes[id] =
                active[id] ? refined_length
                : core[id]
                    ? m_params.l
                    : std::max(m_params.l, m_params.l * m_vertex_attribute[id].m_sizing_scalar);
            if (geometry && geometry->face_fitting && active[id])
                sizes[id] = std::min(sizes[id], face_sizes[id]);
        }
        // Reapply immutable-edge floors on the current topology. Collapse takes
        // the smaller endpoint size, and swaps change the grading graph.
        std::vector<uint8_t> immutable(capacity, false);
        for (const auto& e : edges) {
            if (!e.is_boundary_edge(*this) && !m_feature_edge_attribute[e.eid(*this)].is_tagged())
                continue;
            const size_t a = e.vid(*this), b = e.switch_vertex(*this).vid(*this);
            immutable[a] = immutable[b] = true;
            const double floor =
                (m_vertex_attribute[a].m_posf - m_vertex_attribute[b].m_posf).norm() / 1.5;
            sizes[a] = std::max(sizes[a], floor);
            sizes[b] = std::max(sizes[b], floor);
        }
        std::priority_queue<std::pair<double, size_t>> queue;
        for (const auto& v : get_vertices()) queue.push({sizes[v.vid(*this)], v.vid(*this)});
        while (!queue.empty()) {
            const auto [size, v] = queue.top();
            queue.pop();
            if (size < sizes[v] - 1e-14) continue;
            for (const auto& [u, distance] : neighbors[v])
                if (size - distance > sizes[u] + 1e-14) {
                    sizes[u] = size - distance;
                    queue.push({sizes[u], u});
                }
        }
        if (radius_mode) {
            // Coarse cut-boundary floors must not silently overwrite the fine
            // rod + BG core. Keep floors on immutable interfaces, and propagate
            // the fine sizes outward through the extra BG transition buffer.
            for (const auto& v : get_vertices()) {
                const size_t id = v.vid(*this);
                if (core[id] && !immutable[id])
                    sizes[id] = std::min(
                        sizes[id],
                        std::min(active[id] ? refined_length : m_params.l, face_sizes[id]));
            }
            using Entry = std::pair<double, size_t>;
            std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> fine;
            for (const auto& v : get_vertices()) fine.push({sizes[v.vid(*this)], v.vid(*this)});
            while (!fine.empty()) {
                const auto [size, v] = fine.top();
                fine.pop();
                if (size > sizes[v] + 1e-14) continue;
                for (const auto& [u, distance] : neighbors[v])
                    if (!immutable[u] && size + distance < sizes[u] - 1e-14) {
                        sizes[u] = size + distance;
                        fine.push({sizes[u], u});
                    }
            }
        }
        for (const auto& v : get_vertices())
            m_vertex_attribute[v.vid(*this)].m_sizing_scalar = sizes[v.vid(*this)] / m_params.l;
        Json result = {
            {"bad_tets", bad},
            {"active_vertices", std::count(active.begin(), active.end(), uint8_t(1))},
            {"forced_edges", m_force_split_edges.size()},
            {"rings", rings},
            {"interior_target_length", refined_length},
            {"immutable_sizing_refreshed", true}};
        if (geometry && geometry->face_fitting) {
            result["bad_distance_faces"] = bad_faces;
            result["face_distance_edges"] = face_refinement_edges.size();
            result["face_distance_tolerance_ratio"] = geometry->face_distance_tolerance_ratio;
        }
        if (radius_mode) {
            size_t bg_cells = 0, bg_vertices = 0, free_bg_vertices = 0, fixed_core = 0;
            double free_bg_max = 0;
            std::vector<uint8_t> bg(capacity, false);
            for (const auto& t : get_tets())
                if (regions[t.tid(*this)] == 3 && core_cells[t.tid(*this)]) {
                    ++bg_cells;
                    for (size_t v : oriented_tet_vids(t.tid(*this))) bg[v] = true;
                }
            for (const auto& v : get_vertices()) {
                const size_t id = v.vid(*this);
                fixed_core += core[id] && immutable[id];
                if (!bg[id]) continue;
                ++bg_vertices;
                if (immutable[id]) continue;
                ++free_bg_vertices;
                free_bg_max = std::max(free_bg_max, sizes[id]);
            }
            result["background_sizing_rings"] = background_sizing_rings;
            result["sizing_core_background_cells"] = bg_cells;
            result["sizing_core_background_vertices"] = bg_vertices;
            result["free_core_background_vertices"] = free_bg_vertices;
            result["free_core_background_maximum_target_length"] = free_bg_max;
            result["core_vertices_on_immutable_edges"] = fixed_core;
            result["sizing_core_target_length"] = m_params.l;
        }
        return result;
    }

    Snapshot snapshot(double threshold = 100)
    {
        validate_fixed_boundary();
        if (regions.size() < tet_storage_capacity() || !check_mesh_connectivity_validity() ||
            !round_and_check_all_rounded())
            throw std::runtime_error("rod_tet_patch_invalid");
        for (const auto& face : get_faces()) {
            const auto other = face.switch_tetrahedron(*this);
            if (!other) continue;
            const bool different = regions[face.tid(*this)] != regions[other->tid(*this)];
            if (different != m_face_attribute[face.fid(*this)].m_is_surface_fs)
                throw std::runtime_error("rod_tet_region_surface_disagreement");
            if (different && geometry) {
                const auto v = get_face_vids(face);
                if (!geometry->triangle_allowed(
                        {m_vertex_attribute[v[0]].m_posf,
                         m_vertex_attribute[v[1]].m_posf,
                         m_vertex_attribute[v[2]].m_posf}))
                    throw std::runtime_error("rod_tet_surface_outside_geometry_bound");
            }
        }
        Snapshot result;
        export_data(
            result.points,
            result.original,
            result.cells,
            &result.sizing,
            nullptr,
            &result.fixed);
        for (auto& row : result.original)
            if (row >= 0) row = original_rows.at(size_t(row));
        std::vector<size_t> numbering(vert_capacity(), size_t(-1));
        size_t next = 0;
        for (const auto& v : get_vertices()) numbering[v.vid(*this)] = next++;
        for (const auto& e : get_edges())
            if (m_feature_edge_attribute[e.eid(*this)].is_tagged()) {
                std::array<size_t, 2> edge{
                    numbering[e.vid(*this)],
                    numbering[e.switch_vertex(*this).vid(*this)]};
                std::sort(edge.begin(), edge.end());
                result.features.push_back(edge);
            }
        for (const auto& f : get_faces()) {
            const auto other = f.switch_tetrahedron(*this);
            if (!other || regions[f.tid(*this)] == regions[other->tid(*this)]) continue;
            const auto ids = get_face_vids(f);
            result.interface_triangles.push_back(
                {numbering[ids[0]], numbering[ids[1]], numbering[ids[2]]});
        }
        size_t bad = 0, bad_rod = 0;
        for (const auto& cell : get_tets()) {
            const int r = regions[cell.tid(*this)];
            if (r != 2 && r != 3) throw std::runtime_error("rod_tet_invalid_region");
            result.regions.push_back(r);
            if (std::cbrt(cell_quality(cell.tid(*this))) > threshold) {
                ++bad;
                bad_rod += r == 2;
            }
        }
        result.quality = measure();
        result.quality["over_target"] = bad;
        result.quality["rod_over_target"] = bad_rod;
        if (geometry && geometry->radius_driven) {
            double squared = 0, max_error = 0;
            size_t samples = 0;
            std::vector<uint8_t> on_interface(result.points.size(), false);
            for (const auto& face : result.interface_triangles)
                for (size_t v : face) on_interface[v] = true;
            for (size_t i = 0; i < result.points.size(); ++i) {
                if (!on_interface[i] || result.fixed[i]) continue;
                const double residual = geometry->radius_sample(result.points[i]).residual;
                squared += residual * residual;
                max_error = std::max(max_error, std::abs(residual));
                ++samples;
            }
            const double mean_squared = samples ? squared / samples : 0;
            result.quality["radius_samples"] = samples;
            result.quality["radius_rms_relative_error"] = std::sqrt(mean_squared);
            result.quality["radius_max_relative_error"] = max_error;
            result.quality["optimization_energy"] = result.quality["average_AMIPS"].get<double>() +
                                                    geometry->radius_weight * mean_squared;
            if (geometry->face_fitting) {
                double face_energy = 0, area = 0, maximum = 0;
                size_t bad_faces = 0;
                for (const auto& f : result.interface_triangles) {
                    const auto sample = geometry->face_radius_sample(
                        {result.points[f[0]], result.points[f[1]], result.points[f[2]]});
                    face_energy += sample.energy;
                    area += sample.area;
                    maximum = std::max(maximum, sample.maximum_relative_error);
                    bad_faces +=
                        sample.maximum_relative_error > geometry->face_distance_tolerance_ratio;
                }
                result.quality["face_radius_energy"] = face_energy / geometry->reference_area;
                result.quality["face_radius_rms_relative_error"] =
                    area > 0 ? std::sqrt(face_energy / area) : 0;
                result.quality["face_radius_max_relative_error"] = maximum;
                result.quality["face_over_tolerance"] = bad_faces;
                result.quality["optimization_energy"] =
                    result.quality["optimization_energy"].get<double>() +
                    geometry->radius_weight * face_energy / geometry->reference_area;
            }
        }
        return result;
    }
    Json operation_report() const
    {
        auto result = report();
        result["surface_swaps_accepted"] = cnt_surface_swap.load();
        result["rejected_region_tag_invariants"] = rejected_region_invariants;
        result["rejected_geometry_invariants"] = rejected_geometry;
        result["projected_gradient_attempts"] = gradient_attempts;
        result["projected_gradient_accepted"] = gradient_accepted;
        result["priority_neighborhood_splits"] = priority_splits;
        result["priority_splits_with_background_cofaces"] = priority_bg_splits;
        result["neighborhood_background_interior_moves"] = neighborhood_bg_moves;
        result["neighborhood_interface_moves"] = neighborhood_interface_moves;
        return result;
    }
};

} // namespace wmtk::components::prismatic_mesh::quality
