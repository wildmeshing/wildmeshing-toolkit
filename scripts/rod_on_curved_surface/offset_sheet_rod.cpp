// Global shell/rod offset from the completed 2D sheet embedding.
// Keep shell-normal fibers for the subsequent shell-prism construction.
#include <jse/jse.h>
#include <wmtk/components/topological_offset/TopoOffsetTetMesh.h>
#include <fstream>
#include <iostream>
#include <topological_offset_spec.hpp>
#include <wmtk/components/simwild/read_image_msh.hpp>
#include <wmtk/components/topological_offset/SimplicialComplexBVH.hpp>
#include <wmtk/components/topological_offset/output_conversion.hpp>
#include <wmtk/io/mesh_io.hpp>

using namespace wmtk;
using namespace wmtk::components::topological_offset;
using json = nlohmann::json;
using Tet = std::array<size_t, 4>;
using Face = std::array<size_t, 3>;
template <class T>
T sorted(T x)
{
    std::sort(x.begin(), x.end());
    return x;
}

int main(int argc, char** argv)
{
    try {
        if (argc != 2) throw std::runtime_error("usage: offset_sheet_rod config.json");
        json cfg;
        std::ifstream(argv[1]) >> cfg;
        auto data = io::read_mesh(cfg.at("input").get<std::string>());
        auto curve = io::read_mesh(cfg.at("rod_source").get<std::string>());
        auto raw = components::simwild::read_mesh_data(data);
        const double h = cfg.at("half_thickness"), radius = cfg.at("radius");
        json opts = {
            {"application", "topological_offset"},
            {"input", cfg.at("input")},
            {"offsets",
             json::array(
                 {{{"selection", "sheet | rod"},
                   {"output_tags", json::array({"shell_rod_band"})},
                   {"target_distance", h}}})},
            {"optimize_offset", false},
            {"save_offset_correspondence", true},
            {"protected_tags", "sheet | rod"},
            {"construction_mode", "per_edge_target"},
            {"EXPERIMENTAL_repulsion_smoothing_passes", 0},
            {"EXPERIMENTAL_repulsion_rounds", 0},
            {"num_threads", 0},
            {"envelope_size", 1e-7}};
        jse::JSE engine;
        const auto spec = jse::embed::wmtk_topological_offset_spec::topological_offset_spec::spec();
        if (!engine.verify_json(opts, spec)) throw std::runtime_error(engine.log2str());
        Parameters params(engine.inject_defaults(opts, spec));
        params.output_enabled = false;
        params.init(raw.V_input.colwise().minCoeff(), raw.V_input.colwise().maxCoeff());
        TopoOffsetTetMesh mesh(params, 0);
        mesh.m_point_names = raw.point_names;
        mesh.m_input_point_labels = raw.input_point_labels;
        mesh.m_overlay_tag_names = raw.overlay_names;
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
        const auto sheet_it =
            std::find(raw.face_tag_names.begin(), raw.face_tag_names.end(), "sheet");
        if (sheet_it == raw.face_tag_names.end()) throw std::runtime_error("sheet tag missing");
        const int sheet_bit = int(sheet_it - raw.face_tag_names.begin());
        std::set<Face> original_sheet;
        std::vector<Face> sheet_faces;
        for (const auto& f : mesh.get_faces())
            if (mesh.m_face_attribute[f.fid(mesh)].labels().contains(sheet_bit)) {
                auto vs = mesh.get_face_vids(f);
                original_sheet.insert(sorted(vs));
                sheet_faces.push_back(vs);
            }
        mesh.m_edge_split_mode = TopoOffsetTetMesh::EdgeSplitMode::Midpoint;
        if (!mesh.is_simplicially_embedded()) mesh.simplicial_embedding();
        if (!mesh.is_simplicially_embedded()) mesh.simplicial_embedding();
        if (!mesh.is_simplicially_embedded())
            throw std::runtime_error("rod-solid/sheet union embedding incomplete");
        mesh.init_input_complex_bvh();
        // Public construction engines: all explicitly tagged rod edges matter,
        // including surface subedges. No native source file is changed.
        MatrixXi triangles(sheet_faces.size(), 3);
        for (size_t i = 0; i < sheet_faces.size(); ++i)
            for (int j = 0; j < 3; ++j) triangles(i, j) = sheet_faces[i][j];
        mesh.m_construction_surface_bvh = std::make_shared<SimplicialComplexBVH>();
        mesh.m_construction_surface_bvh
            ->init(raw.V_input, MatrixXi(0, 4), triangles, MatrixXi(0, 2), MatrixXi(0, 1));
        mesh.m_construction_curve_bvh = std::make_shared<SimplicialComplexBVH>();
        mesh.m_construction_curve_bvh->init(
            curve.V,
            MatrixXi(0, 4),
            MatrixXi(0, 3),
            curve.cells.at(CellType::Edge).connectivity.cast<int>(),
            MatrixXi(0, 1));
        mesh.m_construction_curve_scale = h / radius;
        mesh.m_construction_distance_lipschitz = std::max(1., h / radius);
        mesh.m_input_solid_winding.reset();
        mesh.m_offset_queries.clear();
        mesh.m_construction_distances = {h};
        mesh.m_construction_distance = h;
        mesh.m_construction_traced = {true};
        std::vector<std::array<size_t, 2>> rays;
        size_t already_on_rod_front = 0;
        for (const auto& e : mesh.get_edges()) {
            size_t a = e.vid(mesh), b = e.switch_vertex(mesh).vid(mesh);
            if ((mesh.m_vertex_extra[a].label == 1) == (mesh.m_vertex_extra[b].label == 1))
                continue;
            if (mesh.m_vertex_extra[a].label != 1) std::swap(a, b);
            if (mesh.input_complex_distance(mesh.m_vertex_attribute[a].m_posf) >=
                h - mesh.sphere_trace_tol(h)) {
                ++already_on_rod_front;
                continue;
            }
            rays.push_back({a, b});
        }
        mesh.m_edge_split_mode = TopoOffsetTetMesh::EdgeSplitMode::SphereTrace;
        std::vector<TetMesh::Tuple> children;
        for (auto e : rays) {
            auto t = mesh.tuple_from_edge(e);
            mesh.m_edge_attribute[t.eid(mesh)].label = 2;
            mesh.reserve_free_slots(mesh.cell_slot_bound(t), 1);
            if (!mesh.split_edge(t, children)) throw std::runtime_error("shell ray split refused");
        }
        mesh.m_edge_split_mode = TopoOffsetTetMesh::EdgeSplitMode::Midpoint;
        size_t shell_tets = 0;
        for (const auto& t : mesh.get_tets()) {
            auto v = mesh.oriented_tet_vids(t);
            const bool band = std::any_of(v.begin(), v.end(), [&](size_t i) {
                return mesh.m_vertex_extra[i].label == 1;
            });
            mesh.m_tet_attribute[t.tid(mesh)].label = band ? 2 : 0;
            shell_tets += band;
        }
        mesh.set_offset_tet_tags();
        std::set<Face> final_sheet;
        for (const auto& f : mesh.get_faces())
            if (mesh.m_face_attribute[f.fid(mesh)].labels().contains(sheet_bit))
                final_sheet.insert(sorted(mesh.get_face_vids(f)));
        if (final_sheet != original_sheet)
            throw std::runtime_error("shell offset changed the completed 2D sheet");
        for (int v = 0; v < raw.V_input.rows(); ++v)
            if (mesh.m_vertex_attribute[v].m_posf != Vector3d(raw.V_input.row(v)))
                throw std::runtime_error("shell offset moved an existing point");
        io::ComponentIO context;
        collect_memory_output(mesh, context);
        auto& result = context.result.first.at("mesh");
        std::map<std::array<double, 3>, size_t> reader_rows;
        for (int i = 0; i < raw.V_input.rows(); ++i)
            reader_rows[{raw.V_input(i, 0), raw.V_input(i, 1), raw.V_input(i, 2)}] = i;
        auto old_ids = data.vertex_attributes.at("vid").integers();
        auto old_corr = data.vertex_attributes.at("surface_rod_parent_vid").integers();
        std::map<int64_t, size_t> old_to_reader;
        for (int i = 0; i < data.V.rows(); ++i) {
            auto it = reader_rows.find({data.V(i, 0), data.V(i, 1), data.V(i, 2)});
            if (it != reader_rows.end()) old_to_reader[old_ids(i, 0)] = it->second;
        }
        auto ids = result.vertex_attributes.at("vid").integers();
        DataMatrix<int64_t> rod_labels = DataMatrix<int64_t>::Zero(ids.rows(), 1),
                            rod_corr = DataMatrix<int64_t>::Constant(ids.rows(), 1, -1);
        std::map<size_t, std::pair<int, int64_t>> rod_roles;
        std::set<std::array<double, 3>> curve_points;
        for (int i = 0; i < curve.V.rows(); ++i)
            curve_points.insert({curve.V(i, 0), curve.V(i, 1), curve.V(i, 2)});
        for (int i = 0; i < data.V.rows(); ++i)
            if (old_to_reader.count(old_ids(i, 0))) {
                int label = curve_points.count({data.V(i, 0), data.V(i, 1), data.V(i, 2)}) ? 1
                            : old_corr(i, 0) >= 0                                          ? 2
                                                                                           : 0;
                rod_roles[old_to_reader.at(old_ids(i, 0))] = {
                    label,
                    label == 2 ? int64_t(old_to_reader.at(old_corr(i, 0))) : -1};
            }
        for (int i = 0; i < ids.rows(); ++i)
            if (rod_roles.count(ids(i, 0))) {
                rod_labels(i, 0) = rod_roles.at(ids(i, 0)).first;
                rod_corr(i, 0) = rod_roles.at(ids(i, 0)).second;
            }
        result.vertex_attributes["surface_rod_labels"].values = rod_labels;
        result.vertex_attributes["surface_rod_parent_vid"].values = rod_corr;
        DataMatrix<int64_t> shell_labels(ids.rows(), 1), shell_corr(ids.rows(), 1);
        for (int i = 0; i < ids.rows(); ++i) {
            shell_labels(i, 0) = mesh.m_vertex_extra[ids(i, 0)].label;
            shell_corr(i, 0) = mesh.m_vertex_extra[ids(i, 0)].m_corr_input_vid;
        }
        result.vertex_attributes["shell_labels"].values = shell_labels;
        result.vertex_attributes["shell_corr_input_vid"].values = shell_corr;
        result.vertex_attributes["labels"].values = shell_labels;
        result.vertex_attributes["corr_input_vid"].values = shell_corr;
        io::write_mesh(cfg.at("output").get<std::string>(), result);
        json report = {
            {"method",
             "global shell/rod march from the bijective sheet; normal shell correspondence and "
             "ordinary free-rod correspondence"},

            {"sheet_triangles_unchanged", original_sheet.size()},
            {"shell_tets", shell_tets},
            {"new_shell_rays", rays.size()},
            {"zero_width_rays_skipped", already_on_rod_front},
            {"root_splits", mesh.m_marching_root_splits},
            {"midpoint_fallbacks", mesh.m_marching_midpoint_splits},
            {"source_vid_to_global_vid", json::object()}};
        for (const auto& [a, b] : old_to_reader)
            report["source_vid_to_global_vid"][std::to_string(a)] = b;
        std::ofstream(cfg.at("report").get<std::string>()) << report.dump(2) << '\n';
        std::cout << report.dump(2) << std::endl;
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
