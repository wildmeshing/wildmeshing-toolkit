#pragma once
#include <wmtk/TetMesh.h>
#include <algorithm>
#include <type_traits>
#include <wmtk/components/topological_growth/GrowthMesh3d.hpp>
#include <wmtk/io/tagged_mesh_data.hpp>

namespace wmtk::components::topological_growth {
template <typename Mesh>
void collect_memory_output(Mesh& mesh, const simwild::InputData& input, io::ComponentIO& context)
{
    MeshMap raw;
    if constexpr (std::is_base_of_v<TetMesh, Mesh>) {
        mesh.write_vtu("mesh", &raw, {}, mesh.output_fields());
    } else {
        mesh.write_vtu("mesh", &raw);
    }
    io::collect_exact_positions(mesh, raw.at("mesh.vtu"));
    io::compact_slot_outputs(mesh, raw);
    context.result.first = io::named_outputs(std::move(raw));
    auto& data = context.result.first.at("mesh");
    if constexpr (std::is_base_of_v<TetMesh, Mesh>) {
        io::collect_tags(
            mesh,
            context.result.first,
            CellType::Tetrahedron,
            mesh.get_tets(),
            [&](const auto& t) -> const auto& { return mesh.m_tet_attribute[t.tid(mesh)].tags; },
            mesh.m_overlay_tag_ids);
        io::collect_input_set_tags<CellType::Triangle>(
            mesh,
            context.result.first,
            mesh.m_face_tag_names);
        // a curve of the input that no tag names has a label past the names, and is not written
        io::collect_feature_edge_tags(mesh, context.result.first, mesh.m_feature_edge_names);
        io::collect_point_tags(mesh, context.result.first, mesh.m_point_names);
    } else {
        io::collect_tags(
            mesh,
            context.result.first,
            CellType::Triangle,
            mesh.get_faces(),
            [&](const auto& t) -> const auto& { return mesh.m_face_attribute[t.fid(mesh)].tags; },
            mesh.m_overlay_tag_ids);
        // the tagged edges and the input points, in the blocks that triwild and simwild write
        io::collect_input_set_tags<CellType::Edge>(
            mesh,
            context.result.first,
            mesh.m_edge_tag_names);
        io::collect_point_tags(mesh, context.result.first, mesh.m_point_names);
    }
    if (input.V_envelope.size() != 0) {
        context.result.first["envelope"] = io::geometry_data(
            input.V_envelope,
            input.F_envelope,
            std::is_base_of_v<TetMesh, Mesh> ? CellType::Triangle : CellType::Edge);
    }
    data.validate();
}
/// The band's boundary as rows: its triangles, and per row the labels of the regions it separates.
struct OffsetRows
{
    MatrixXd V = MatrixXd(0, 3);
    MatrixXi F = MatrixXi(0, 3);
    std::vector<std::vector<std::string>> names;
};

/// The faces between band and non-band cells but the wall's, named by the tags that differ across
/// them. The whole boundary: with less, the next component finds faces outside the envelopes.
inline OffsetRows offset_rows(const GrowthMesh3d& mesh)
{
    OffsetRows out;
    const std::vector<std::string> labels =
        io::tag_labels(mesh.m_tag_id_to_name, mesh.m_tags_count);
    std::vector<int> row(mesh.vert_capacity(), -1);
    std::vector<Vector3d> V;
    std::vector<std::array<int, 3>> F;
    for (const TetMesh::Tuple& f : mesh.get_faces()) {
        const auto opp = f.switch_tetrahedron(mesh);
        if (!opp ||
            mesh.cell_is_offset_band(f.tid(mesh)) == mesh.cell_is_offset_band(opp->tid(mesh)))
            continue;
        const auto& a = mesh.m_tet_attribute[f.tid(mesh)].tags;
        const auto& b = mesh.m_tet_attribute[opp->tid(mesh)].tags;
        std::vector<std::string> names;
        for (const auto& [x, y] : {std::pair(&a, &b), std::pair(&b, &a)}) {
            for (const int64_t t : *x)
                if (!y->count(t) && size_t(t) < labels.size()) names.push_back(labels[size_t(t)]);
        }
        if (names.empty()) continue;
        out.names.push_back(std::move(names));
        std::array<int, 3> r;
        const auto vs = mesh.get_face_vids(f);
        for (int k = 0; k < 3; ++k) {
            int& v = row[vs[k]];
            if (v < 0) {
                v = int(V.size());
                V.push_back(mesh.m_vertex_attribute[vs[k]].m_posf);
            }
            r[k] = v;
        }
        F.push_back(r);
    }
    out.V.resize(Eigen::Index(V.size()), 3);
    for (size_t i = 0; i < V.size(); ++i) out.V.row(Eigen::Index(i)) = V[i].transpose();
    out.F.resize(Eigen::Index(F.size()), 3);
    for (size_t i = 0; i < F.size(); ++i)
        for (int k = 0; k < 3; ++k) out.F(Eigen::Index(i), k) = F[i][k];
    return out;
}

/// `reference` with `offset`'s triangles added to its triangle block, labelled by offset.names.
inline MeshData with_offset_surface(const MeshData& reference, const OffsetRows& offset)
{
    struct Block
    {
        MatrixXd V = MatrixXd(0, 3);
        MatrixXi C;
        std::vector<LabelIds> sets;
        std::vector<std::string> names;
    };
    // The `type` rows of the reference on vertices of their own, in first use, with their labels.
    const auto block = [&](const CellType type) {
        Block b;
        const auto it = reference.cells.find(type);
        if (it == reference.cells.end()) return b;
        const auto& C = it->second.connectivity;
        std::vector<int> row(size_t(reference.V.rows()), -1);
        std::vector<Eigen::Index> used;
        b.C.resize(C.rows(), C.cols());
        for (Eigen::Index r = 0; r < C.rows(); ++r) {
            for (Eigen::Index k = 0; k < C.cols(); ++k) {
                int& v = row[size_t(C(r, k))];
                if (v < 0) {
                    v = int(used.size());
                    used.push_back(Eigen::Index(C(r, k)));
                }
                b.C(r, k) = v;
            }
        }
        b.V.resize(Eigen::Index(used.size()), 3);
        for (size_t i = 0; i < used.size(); ++i)
            b.V.row(Eigen::Index(i)) = reference.V.row(used[i]);
        const auto tags = it->second.attributes.find("tags");
        if (tags == it->second.attributes.end()) return b;
        b.names = tags->second.labels;
        const auto member = tags->second.integers();
        b.sets.assign(size_t(C.rows()), LabelIds{});
        for (Eigen::Index r = 0; r < C.rows(); ++r) {
            for (size_t j = 0; j < b.names.size() && j < max_labels; ++j) {
                if (member(r, Eigen::Index(j))) b.sets[size_t(r)].insert(LabelId(j));
            }
        }
        return b;
    };
    Block tri = block(CellType::Triangle);
    tri.sets.resize(size_t(tri.C.rows()), LabelIds{});
    for (const auto& names : offset.names) {
        LabelIds set;
        for (const std::string& name : names) {
            auto k = std::find(tri.names.begin(), tri.names.end(), name);
            if (k == tri.names.end()) k = tri.names.insert(tri.names.end(), name);
            const size_t j = size_t(k - tri.names.begin());
            if (j < max_labels) set.insert(LabelId(j));
        }
        tri.sets.push_back(set);
    }
    const Eigen::Index nv = tri.V.rows(), nf = tri.C.rows();
    tri.V.conservativeResize(nv + offset.V.rows(), 3);
    tri.V.bottomRows(offset.V.rows()) = offset.V;
    tri.C.conservativeResize(nf + offset.F.rows(), 3);
    tri.C.bottomRows(offset.F.rows()) = (offset.F.array() + int(nv)).matrix();
    MeshData out;
    io::append_envelope_block(
        out,
        io::geometry_data(tri.V, tri.C, CellType::Triangle),
        CellType::Triangle,
        tri.sets,
        tri.names);
    const Block curves = block(CellType::Edge);
    if (curves.C.rows() > 0) {
        io::append_envelope_block(
            out,
            io::geometry_data(curves.V, curves.C, CellType::Edge),
            CellType::Edge,
            curves.sets,
            curves.names);
    }
    const Block points = block(CellType::Point);
    std::vector<Vector3d> P(size_t(points.V.rows()));
    for (size_t i = 0; i < P.size(); ++i) P[i] = points.V.row(Eigen::Index(i)).transpose();
    io::append_envelope_points(out, P);
    return out;
}

} // namespace wmtk::components::topological_growth
