#pragma once

#include "tet_backend.hpp"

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

public:
    struct Snapshot
    {
        std::vector<wmtk::Vector3d> points;
        std::vector<int64_t> original;
        std::vector<Tet> cells;
        std::vector<int> regions;
        std::vector<double> sizing;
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
        bool smooth)
        : StockFixedBackground(params, points, cells, fixed, "", sizing)
        , smoothing_enabled(smooth)
    {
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
    }

    bool allow_surface_swap() const override { return true; }
    bool check_surface_topology() const override { return true; }
    bool smooth_before(const Tuple& vertex) override
    {
        return smoothing_enabled && StockFixedBackground::smooth_before(vertex);
    }
    bool split_edge_before(const Tuple& edge) override
    {
        if (m_feature_edge_attribute[edge.eid(*this)].is_tagged()) return false;
        return StockFixedBackground::split_edge_before(edge);
    }
    void split_after_vertex(size_t v, bool boundary) override
    {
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
            }
        return TetOptimizerMesh::invariants(cells);
    }

    Snapshot snapshot()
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
        }
        Snapshot result;
        export_data(result.points, result.original, result.cells, &result.sizing);
        for (const auto& cell : get_tets()) {
            const int r = regions[cell.tid(*this)];
            if (r != 2 && r != 3) throw std::runtime_error("rod_tet_invalid_region");
            result.regions.push_back(r);
        }
        result.quality = measure();
        return result;
    }
    Json operation_report() const
    {
        auto result = report();
        result["surface_swaps_accepted"] = cnt_surface_swap.load();
        result["rejected_region_tag_invariants"] = rejected_region_invariants;
        return result;
    }
};

} // namespace wmtk::components::prismatic_mesh::quality
