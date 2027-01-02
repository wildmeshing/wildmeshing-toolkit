// A two-dimensional curve offset on a tagged sheet inside a full ambient tet mesh.
// Native tet split hooks propagate every sheet split through the whole edge star.
#include <jse/jse.h>
#include <wmtk/components/topological_offset/TopoOffsetTetMesh.h>
#include <fstream>
#include <iostream>
#include <topological_offset_spec.hpp>
#include <wmtk/components/simwild/read_image_msh.hpp>
#include <wmtk/components/topological_offset/output_conversion.hpp>
#include <wmtk/io/mesh_io.hpp>

using namespace wmtk;
using namespace wmtk::components::topological_offset;
using json = nlohmann::json;
using Edge = std::array<size_t, 2>;
using Face = std::array<size_t, 3>;

static Edge key(size_t a, size_t b)
{
    return {std::min(a, b), std::max(a, b)};
}

int main(int argc, char** argv)
{
    try {
        if (argc != 2) throw std::runtime_error("usage: march_surface config.json");
        json cfg;
        std::ifstream(argv[1]) >> cfg;
        const double radius = cfg.at("radius");
        json opts = {
            {"application", "topological_offset"},
            {"input", cfg.at("input")},
            {"offsets",
             json::array(
                 {{{"selection", cfg.value("rod_tag", "rod")},
                   {"output_tags", json::array({"surface_rod_band"})},
                   {"target_distance", radius}}})},
            {"optimize_offset", false},
            {"save_offset_correspondence", true},
            {"protected_tags", cfg.value("protected_tags", "sheet | rim_left | rim_right")},
            {"construction_mode", cfg.value("construction_mode", "per_edge_target")},
            {"EXPERIMENTAL_repulsion_smoothing_passes", 0},
            {"EXPERIMENTAL_repulsion_rounds", 0},
            {"num_threads", 0},
            {"envelope_size", 1e-7}};
        jse::JSE spec_engine;
        const auto spec = jse::embed::wmtk_topological_offset_spec::topological_offset_spec::spec();
        if (!spec_engine.verify_json(opts, spec)) throw std::runtime_error(spec_engine.log2str());
        opts = spec_engine.inject_defaults(opts, spec);
        auto data = io::read_mesh(cfg.at("input").get<std::string>());
        auto raw = components::simwild::read_mesh_data(data);
        Parameters params(opts);
        params.output_enabled = false;
        params.init(raw.V_input.colwise().minCoeff(), raw.V_input.colwise().maxCoeff());
        TopoOffsetTetMesh mesh(params, 0);
        mesh.m_point_names = raw.point_names;
        mesh.m_overlay_tag_names = raw.overlay_names;
        mesh.m_input_point_labels = raw.input_point_labels;
        mesh.init_from_image(
            raw.V_input,
            raw.T_input,
            raw.T_input_tag,
            raw.V_envelope,
            raw.F_envelope,
            raw.tag_names,
            raw.envelope_name,
            raw.F_tagged,
            raw.F_tags,
            raw.face_tag_names,
            raw.F_orientation,
            raw.feature_edge_names,
            &raw.features,
            &raw.features_placed,
            raw.V_input_r);
        for (auto& o : mesh.m_offset_params.offsets)
            o.expression =
                components::simwild::expression_parser::parse(o.selection, mesh.m_tag_name_to_id);
        mesh.m_offset_params.parse_protected_tags(mesh.m_tag_name_to_id);
        mesh.label_input_complex();
        auto bit = std::find(
            raw.face_tag_names.begin(),
            raw.face_tag_names.end(),
            cfg.value("sheet_tag", "sheet"));
        if (bit == raw.face_tag_names.end()) throw std::runtime_error("sheet tag missing");
        const int sheet_bit = int(bit - raw.face_tag_names.begin());
        auto is_sheet = [&](const TetMesh::Tuple& t) {
            return mesh.m_face_attribute[t.fid(mesh)].labels().contains(sheet_bit);
        };
        auto sheet_edges = [&]() {
            std::set<Edge> result;
            for (const auto& f : mesh.get_faces())
                if (is_sheet(f)) {
                    const auto vs = mesh.get_face_vids(f);
                    for (int j = 0; j < 3; ++j) result.insert(key(vs[j], vs[(j + 1) % 3]));
                }
            return result;
        };
        auto violations = [&]() {
            size_t n = 0;
            for (const auto& f : mesh.get_faces())
                if (is_sheet(f)) {
                    const auto vs = mesh.get_face_vids(f);
                    int count = 0;
                    bool bad = false;
                    for (size_t v : vs) count += mesh.m_vertex_extra[v].label == 1;
                    if (count == 3) bad = true;
                    for (int j = 0; j < 3; ++j) {
                        size_t a = vs[j], b = vs[(j + 1) % 3];
                        if (mesh.m_vertex_extra[a].label == 1 &&
                            mesh.m_vertex_extra[b].label == 1 &&
                            mesh.m_edge_attribute[mesh.tuple_from_edge({{a, b}}).eid(mesh)].label !=
                                1)
                            bad = true;
                    }
                    n += bad;
                }
            return n;
        };
        json report = {
            {"method",
             "sheet-only simplicial embedding, marching triangles, full tet-star split "
             "propagation"},
            {"topological_dimension", 2},
            {"ambient_dimension", 3},
            {"radius", radius},
            {"initial_surface_embedding_violations", violations()},
            {"stages", json::array()},
            {"initial_vertices", mesh.get_vertices().size()},
            {"initial_tets", mesh.get_tets().size()}};
        // The 2D simplicial embedding rule: split sheet faces bounded entirely by
        // curve edges, then sheet chords between curve vertices. No ambient-only
        // edge, face or tet is selected for embedding or marching.
        mesh.m_edge_split_mode = TopoOffsetTetMesh::EdgeSplitMode::Midpoint;
        std::vector<Face> bad_faces;
        for (const auto& f : mesh.get_faces())
            if (is_sheet(f)) {
                const auto vs = mesh.get_face_vids(f);
                bool all = true;
                for (int j = 0; j < 3; ++j)
                    all = all &&
                          mesh.m_edge_attribute[mesh.tuple_from_edge({{vs[j], vs[(j + 1) % 3]}})
                                                    .eid(mesh)]
                                  .label == 1;
                if (all) bad_faces.push_back(vs);
            }
        std::vector<TetMesh::Tuple> children;
        for (auto f : bad_faces) {
            auto t = std::get<0>(mesh.tuple_from_face(f));
            mesh.reserve_free_slots(mesh.cell_slot_bound(t), 1);
            if (!mesh.split_face(t, children))
                throw std::runtime_error("surface simplicial face split refused");
        }
        size_t chord_splits = 0;
        for (auto e : sheet_edges()) {
            auto t = mesh.tuple_from_edge(e);
            if (mesh.m_vertex_extra[e[0]].label != 1 || mesh.m_vertex_extra[e[1]].label != 1 ||
                mesh.m_edge_attribute[t.eid(mesh)].label == 1)
                continue;
            mesh.reserve_free_slots(mesh.cell_slot_bound(t), 1);
            if (!mesh.split_edge(t, children))
                throw std::runtime_error("surface simplicial chord split refused");
            ++chord_splits;
        }
        report["simplicial_face_splits"] = bad_faces.size();
        report["simplicial_chord_splits"] = chord_splits;
        report["surface_embedding_violations_before_march"] = violations();
        if (violations() != 0) throw std::runtime_error("surface simplicial embedding failed");
        report["stages"].push_back("surface_simplicial_embedding_locked");
        mesh.init_input_complex_bvh();
        mesh.m_construction_distances = {radius};
        mesh.m_construction_distance = radius;
        mesh.m_construction_traced = {true};
        mesh.m_edge_split_mode = TopoOffsetTetMesh::EdgeSplitMode::SphereTrace;
        std::vector<Edge> march;
        for (auto e : sheet_edges())
            if ((mesh.m_vertex_extra[e[0]].label == 1) != (mesh.m_vertex_extra[e[1]].label == 1))
                march.push_back(e);
        for (auto e : march) {
            auto t = mesh.tuple_from_edge(e);
            mesh.reserve_free_slots(mesh.cell_slot_bound(t), 1);
            if (!mesh.split_edge(t, children))
                throw std::runtime_error("surface marching edge split refused");
        }
        mesh.m_edge_split_mode = TopoOffsetTetMesh::EdgeSplitMode::Midpoint;
        // Mark only the triangle band and its closure. No tet is a rod tube.
        size_t band_faces = 0;
        for (const auto& f : mesh.get_faces())
            if (is_sheet(f)) {
                const auto vs = mesh.get_face_vids(f);
                bool band = false;
                for (size_t v : vs) band = band || mesh.m_vertex_extra[v].label == 1;
                if (!band) continue;
                ++band_faces;
                mesh.m_face_extra[f.fid(mesh)].label = 2;
                for (size_t v : vs)
                    if (mesh.m_vertex_extra[v].label != 1) mesh.m_vertex_extra[v].label = 2;
                for (int j = 0; j < 3; ++j) {
                    auto& label =
                        mesh.m_edge_attribute[mesh.tuple_from_edge({{vs[j], vs[(j + 1) % 3]}})
                                                  .eid(mesh)]
                            .label;
                    if (label != 1) label = 2;
                }
            }
        std::set<size_t> on_sheet;
        for (const auto& f : mesh.get_faces())
            if (is_sheet(f)) {
                auto vs = mesh.get_face_vids(f);
                on_sheet.insert(vs.begin(), vs.end());
            }
        size_t correspondences = 0, off_sheet = 0, band_tets = 0;
        for (const auto& v : mesh.get_vertices())
            if (mesh.m_vertex_extra[v.vid(mesh)].m_corr_input_vid >= 0) {
                ++correspondences;
                off_sheet += !on_sheet.count(v.vid(mesh));
            }
        for (const auto& t : mesh.get_tets())
            band_tets += mesh.m_tet_attribute[t.tid(mesh)].label == 2;
        if (off_sheet || band_tets)
            throw std::runtime_error("surface-only marching created a 3D tube");
        report["marching_sheet_edges"] = march.size();
        report["marched_roots"] = mesh.m_marching_root_splits;
        report["marched_midpoint_fallbacks"] = mesh.m_marching_midpoint_splits;
        report["surface_band_triangles"] = band_faces;
        report["correspondence_vertices"] = correspondences;
        report["off_sheet_correspondence_vertices"] = off_sheet;
        report["rod_tube_tets"] = band_tets;
        report["stages"].push_back("marching_triangles_on_sheet");
        io::ComponentIO context;
        collect_memory_output(mesh, context);
        auto& result = context.result.first.at("mesh");
        if (!result.V_exact.empty())
            throw std::runtime_error("surface marching output contains unrounded points");
        const auto ids = result.vertex_attributes.at("vid").integers();
        std::map<size_t, size_t> row;
        for (int i = 0; i < ids.rows(); ++i) row[ids(i, 0)] = i;
        auto& triangles = result.cells.at(CellType::Triangle);
        DataMatrix<uint8_t> band = DataMatrix<uint8_t>::Zero(triangles.connectivity.rows(), 1);
        std::map<Edge, std::vector<bool>> edge_sides;
        for (int i = 0; i < triangles.connectivity.rows(); ++i) {
            Face f;
            for (int j = 0; j < 3; ++j) f[j] = ids(triangles.connectivity(i, j), 0);
            auto t = std::get<0>(mesh.tuple_from_face(f));
            if (!is_sheet(t)) continue;
            band(i, 0) = mesh.m_face_extra[t.fid(mesh)].label == 2;
            for (int j = 0; j < 3; ++j) edge_sides[key(f[j], f[(j + 1) % 3])].push_back(band(i, 0));
        }
        triangles.attributes["surface_rod_band"].values = band;
        report["front_edges"] = json::array();
        for (const auto& [edge, sides] : edge_sides) {
            if (sides.size() != 2 || sides[0] == sides[1]) continue;
            if (mesh.m_vertex_extra[edge[0]].label == 1 || mesh.m_vertex_extra[edge[1]].label == 1)
                continue;
            report["front_edges"].push_back({row.at(edge[0]), row.at(edge[1])});
        }
        report["distance_field"] = "Euclidean distance to the embedded 3D polyline, traced only "
                                   "along sheet edges; not an intrinsic geodesic distance";
        report["output_vertices"] = result.V.rows();
        report["output_tets"] = result.cells.at(CellType::Tetrahedron).connectivity.rows();
        io::write_mesh(cfg.at("output").get<std::string>(), result);
        std::ofstream(cfg.at("report").get<std::string>()) << report.dump(2) << '\n';
        std::cout << report.dump(2) << std::endl;
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
