#include "EmbedSurface.hpp"
#include <wmtk/utils/DelaunayBoxMesh.hpp>
#include <wmtk/utils/EmbedTriangles.hpp>

// clang-format off
#include <igl/adjacency_matrix.h>
#include <igl/connected_components.h>
#include <igl/remove_unreferenced.h>
#include <igl/tet_tet_adjacency.h>
#include <igl/read_triangle_mesh.h>
#include <igl/winding_number.h>
#include <numeric>
// igl must be included BEFORE VolumeRemesher
#include <wmtk/utils/VolumeRemesher.hpp>
// clang-format on

#include <wmtk/utils/VectorUtils.h>
#include <bitset>
#include <filesystem>
#include <limits>
#include <map>
#include <paraviewo/VTUWriter.hpp>
#include <queue>
#include <set>
#include <wmtk/io/read_triangle_mesh.hpp>
#include <wmtk/utils/InsertTriangleUtils.hpp>
#include <wmtk/utils/Logger.hpp>
#include <wmtk/utils/WindingNumber.hpp>
#include <wmtk/utils/io.hpp>

#include <wmtk/components/shortest_edge_collapse/ShortestEdgeCollapse.h>

namespace wmtk::components::simwild {

void delaunay_box_mesh(
    const wmtk::Envelope& envelope,
    const MatrixXd& vertices,
    std::vector<wmtk::delaunay::Point3D>& points,
    std::vector<wmtk::delaunay::Tetrahedron>& tets,
    Vector3d& box_min,
    Vector3d& box_max,
    const utils::FeatureInputs* features,
    const bool lattice_jitter)
{
    assert(vertices.cols() == 3);

    Vector3d vertices_max = vertices.colwise().maxCoeff();
    Vector3d vertices_min = vertices.colwise().minCoeff();
    // A feature outside the surface's box must still land inside the triangulated domain, with
    // the margin its forcing triangles need (utils::embed_features_input()).
    if (features != nullptr) features->extend_bbox(vertices_min, vertices_max);

    ///points for delaunay
    points.resize(vertices.rows());
    for (int i = 0; i < vertices.rows(); i++) {
        for (int j = 0; j < 3; j++) {
            points[i][j] = vertices(i, j);
        }
    }

    // Unlike tetwild, the box is grown from the bounding box of the very vertices handed in.
    wmtk::utils::delaunay_box_mesh(
        envelope,
        vertices_min,
        vertices_max,
        (vertices_max - vertices_min).norm(),
        points,
        tets,
        box_min,
        box_max,
        lattice_jitter);
}

void embed_surface(
    const MatrixXd& V_surface,
    const MatrixXi& F_surface,
    const MatrixXd& V_vol,
    const MatrixXi& T_vol,
    MatrixXr& V_emb,
    MatrixXi& T_emb,
    MatrixXi& F_on_surface,
    const bool perform_sanity_checks,
    const std::vector<size_t>& F_input,
    std::vector<std::vector<size_t>>* F_on_surface_inputs,
    std::vector<std::vector<int>>* F_on_surface_orientations,
    FacetSources* facet_sources,
    const utils::EmbedFeaturesInput* features,
    utils::EmbedFeaturesResult* features_out)
{
    // old output
    std::vector<std::array<size_t, 3>> facets_after;
    std::vector<bool> is_v_on_input;
    std::vector<std::array<size_t, 4>> tets_after;
    std::vector<bool> tet_face_on_input_surface;
    std::vector<Vector3r> v_rational;
    std::vector<std::array<size_t, 3>> polygon_faces;

    ////
    std::vector<double> tet_vrt_coord(V_vol.size());
    std::vector<uint32_t> tet_indices(T_vol.size());

    for (int i = 0; i < V_vol.rows(); ++i) {
        tet_vrt_coord[3 * i + 0] = V_vol(i, 0);
        tet_vrt_coord[3 * i + 1] = V_vol(i, 1);
        tet_vrt_coord[3 * i + 2] = V_vol(i, 2);
    }

    for (int i = 0; i < T_vol.rows(); ++i) {
        tet_indices[4 * i + 0] = T_vol(i, 0);
        tet_indices[4 * i + 1] = T_vol(i, 1);
        tet_indices[4 * i + 2] = T_vol(i, 2);
        tet_indices[4 * i + 3] = T_vol(i, 3);
    }

    // Step 2 (cont.): flatten the input surface the same way.
    // prepare input surfaces info
    std::vector<double> tri_vrt_coord(V_surface.size());
    std::vector<uint32_t> triangle_indices(F_surface.size());

    for (int i = 0; i < V_surface.rows(); ++i) {
        tri_vrt_coord[3 * i + 0] = V_surface(i, 0);
        tri_vrt_coord[3 * i + 1] = V_surface(i, 1);
        tri_vrt_coord[3 * i + 2] = V_surface(i, 2);
    }

    for (int i = 0; i < F_surface.rows(); ++i) {
        triangle_indices[3 * i + 0] = (uint32_t)F_surface(i, 0);
        triangle_indices[3 * i + 1] = (uint32_t)F_surface(i, 1);
        triangle_indices[3 * i + 2] = (uint32_t)F_surface(i, 2);
    }

    // Steps 3-5: the exact arrangement and everything that has to happen to its output --
    // bigrational conversion, facet decoding, surface tracking, vertex compaction and the
    // per-tet face-flag reorder. Shared with tetwild, which does the same from its own
    // vector-of-Vector3d inputs.
    std::vector<bool> polygon_faces_on_input;
    wmtk::utils::EmbedTrianglesOptions opts;
    opts.check_orientation = perform_sanity_checks;
    opts.check_surface_provenance = perform_sanity_checks;
    wmtk::utils::EmbedTrianglesProvenance prov;
    prov.want_face_triangles = F_on_surface_inputs != nullptr || facet_sources != nullptr;
    wmtk::utils::embed_triangles_in_tets(
        tri_vrt_coord,
        triangle_indices,
        tet_vrt_coord,
        tet_indices,
        v_rational,
        polygon_faces,
        polygon_faces_on_input,
        is_v_on_input,
        tets_after,
        tet_face_on_input_surface,
        opts,
        F_on_surface_inputs == nullptr && facet_sources == nullptr ? nullptr : &prov,
        /*tet_face_orientation=*/nullptr,
        features,
        features_out);

    // check for consistent orientation of tets: every oriented face must be unique
    // (utils::repeated_oriented_faces()). A repeated face is two tets on one side of it, not a tet
    // mesh, so it throws, as tetwild's does. From 33fbfc9b70 (2026-07, with a VolumeRemesher bump)
    // until 2026-11 simwild only warned. MEASURED (2026-11-10, VolumeRemesher 0258037): 0 repeats
    // in 72 insertions -- two identical, 1e-9-shifted and 1e-7-rotated spheres, identical,
    // face-sharing and staircase cubes, and every model of data/models under 3 MB. Until 2026-11
    // checked after the sanity checks of EmbedSurface::embed_surface(), on the same tets.
    logger().info("Check for consistent orientation between tets...");
    const auto repeated = wmtk::utils::repeated_oriented_faces(tets_after);
    if (!repeated.empty()) {
        log_and_throw_error("Face {} appears more than once in the tet list", repeated.front());
    }
    logger().info("done");

    if (facet_sources != nullptr) {
        // By the positions the facet's corners have here and in the mesh made from this.
        facet_sources->clear();
        for (size_t i = 0; i < prov.face_triangles.size(); ++i) {
            if (prov.face_triangles[i].empty()) continue;
            PositionKey k;
            for (int c = 0; c < 3; ++c) {
                const Vector3d p = to_double(v_rational[polygon_faces[i][c]]);
                k[c] = {{p[0], p[1], p[2]}};
            }
            std::sort(k.begin(), k.end());
            // Copied: F_on_surface_inputs reads them below.
            facet_sources->emplace_back(k, prov.face_triangles[i]);
        }
    }

    T_emb.resize(tets_after.size(), 4);
    for (int i = 0; i < tets_after.size(); ++i) {
        const auto& t = tets_after[i];
        T_emb.row(i) = Vector4i(t[0], t[1], t[2], t[3]);
    }

    V_emb.resize(v_rational.size(), 3);
    for (int i = 0; i < v_rational.size(); ++i) {
        V_emb.row(i) = v_rational[i];
    }

    size_t n_face_on_input = 0;
    for (const bool b : polygon_faces_on_input) {
        if (b) {
            ++n_face_on_input;
        }
    }
    F_on_surface.resize(n_face_on_input, 3);
    n_face_on_input = 0;
    for (int i = 0; i < polygon_faces.size(); ++i) {
        if (!polygon_faces_on_input[i]) {
            continue;
        }
        const auto& f = polygon_faces[i];
        F_on_surface.row(n_face_on_input++) = Vector3i(f[0], f[1], f[2]);
    }

    if (F_on_surface_inputs == nullptr) {
        return;
    }

    // Which input surface each output surface face came from: the inputs of the triangles it
    // overlaps with positive area (EmbedTrianglesProvenance::face_triangles). Not those of its
    // coplanar group: a group spans several inputs wherever they are exactly coplanar and
    // edge-adjacent -- two sheets side by side, the tops of two touching boxes -- and every face
    // of the group would then claim all of them. Several inputs only where they overlap.
    //
    // And each input's direction on the face, against the face's vertex order: +1 along, -1
    // against, 0 where that input's own triangles there face both ways -- a sheet counts once,
    // as in the orientation count (SurfaceTagAttributes::m_orientation). The face's vertex order
    // is the remesher's, which carries no orientation of its own.
    F_on_surface_inputs->assign(n_face_on_input, {});
    if (F_on_surface_orientations != nullptr)
        F_on_surface_orientations->assign(n_face_on_input, {});
    size_t row = 0;
    for (size_t i = 0; i < polygon_faces.size(); ++i) {
        if (!polygon_faces_on_input[i]) {
            continue;
        }
        const auto& f = polygon_faces[i];
        const Vector3d fa = to_double(v_rational[f[0]]);
        const Vector3d normal =
            (to_double(v_rational[f[1]]) - fa).cross(to_double(v_rational[f[2]]) - fa);
        auto& inputs = (*F_on_surface_inputs)[row];
        std::vector<std::array<bool, 2>> facing; // per input: seen along, seen against
        for (const uint32_t t : prov.face_triangles[i]) {
            const size_t in = t < F_input.size() ? F_input[t] : std::numeric_limits<size_t>::max();
            if (in == std::numeric_limits<size_t>::max()) {
                continue;
            }
            auto it = std::find(inputs.begin(), inputs.end(), in);
            if (it == inputs.end()) {
                inputs.push_back(in);
                facing.push_back({{false, false}});
                it = inputs.end() - 1;
            }
            const Vector3d q0 = V_surface.row(F_surface(t, 0)).transpose();
            const Vector3d n_t = (Vector3d(V_surface.row(F_surface(t, 1))) - q0)
                                     .cross(Vector3d(V_surface.row(F_surface(t, 2))) - q0);
            facing[it - inputs.begin()][n_t.dot(normal) > 0 ? 0 : 1] = true;
        }
        std::vector<size_t> order(inputs.size());
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            return inputs[a] < inputs[b];
        });
        std::vector<size_t> sorted(inputs.size());
        std::vector<int> o(inputs.size());
        for (size_t k = 0; k < order.size(); ++k) {
            sorted[k] = inputs[order[k]];
            const auto& [along, against] = facing[order[k]];
            o[k] = along == against ? 0 : (along ? 1 : -1);
        }
        inputs = std::move(sorted);
        if (F_on_surface_orientations != nullptr) (*F_on_surface_orientations)[row] = std::move(o);
        ++row;
    }
    assert(row == n_face_on_input);
}


namespace {

/**
 * @brief Split a triangle mesh into its connected components.
 *
 * Components are vertex-connected: two triangles belong to the same one iff a path of shared
 * vertices joins them. Each piece is returned self-contained -- its own vertex block, indices
 * rebased -- because each becomes an input in its own right, and the winding number of an
 * input is evaluated against its own (V, F).
 */
void split_into_connected_components(
    const MatrixXd& V,
    const MatrixXi& F,
    std::vector<MatrixXd>& V_out,
    std::vector<MatrixXi>& F_out,
    std::vector<std::vector<int>>* faces_out = nullptr,
    std::vector<Eigen::VectorXi>* vertex_maps_out = nullptr)
{
    Eigen::SparseMatrix<int> A;
    igl::adjacency_matrix(F, A);

    Eigen::VectorXi component_of_vertex;
    Eigen::VectorXi component_sizes;
    const int n_components = igl::connected_components(A, component_of_vertex, component_sizes);

    // All three vertices of a triangle are adjacent, so any of them names its component.
    std::vector<std::vector<int>> faces_of_component(n_components);
    for (int f = 0; f < F.rows(); ++f) {
        faces_of_component[component_of_vertex(F(f, 0))].push_back(f);
    }

    for (const auto& faces : faces_of_component) {
        if (faces.empty()) {
            continue; // an isolated vertex is a component with no triangles
        }
        MatrixXi F_component(faces.size(), 3);
        for (size_t k = 0; k < faces.size(); ++k) {
            F_component.row(k) = F.row(faces[k]);
        }

        MatrixXd V_piece;
        MatrixXi F_piece;
        Eigen::VectorXi _I;
        igl::remove_unreferenced(V, F_component, V_piece, F_piece, _I);

        V_out.push_back(std::move(V_piece));
        F_out.push_back(std::move(F_piece));
        if (faces_out) faces_out->push_back(faces);
        if (vertex_maps_out) vertex_maps_out->push_back(std::move(_I));
    }
}

} // namespace

EmbedSurface::EmbedSurface(
    const std::vector<std::string>& img_filenames,
    const std::vector<Matrix4d>& img_transform,
    const double tol_rel,
    const double tol_abs,
    const bool split_connected_components,
    const io::ComponentIO* component_io,
    const bool record_history,
    const std::string& face_labels)
    : m_img_filenames(img_filenames)
    , m_record_history(record_history)
{
    // With record_history: where each vertex and face of the files as read ends up in the
    // concatenated surface, before its unreferenced vertices go.
    std::vector<uint64_t> raw_vertex_to_soup, raw_face_to_soup;
    assert(img_filenames.size() == img_transform.size());

    // One entry per INPUT, which is one per file unless split_connected_components is on, in
    // which case a file contributes one per connected component. Everything downstream sizes
    // itself off Fs.size() -- the tag columns and the per-input winding numbers -- so the split
    // only has to be made here.
    Vs.clear();
    Fs.clear();
    Vs.reserve(m_img_filenames.size());
    Fs.reserve(m_img_filenames.size());

    for (size_t i = 0; i < m_img_filenames.size(); ++i) {
        if (!component_io && !std::filesystem::exists(m_img_filenames[i])) {
            log_and_throw_error("Input file {} does not exist", m_img_filenames[i]);
        }
        MatrixXd V_file;
        MatrixXi F_file;
        io::ReadProvenance read;
        // With face_labels: each cleaned triangle's two labels, carried through the cleaning by
        // its cell_map (a triangle the weld leaves with a repeated vertex goes, with its labels).
        std::vector<std::array<int64_t, 2>> labels;
        if (!face_labels.empty()) {
            if (!component_io || !component_io->memory() || m_record_history) {
                log_and_throw_error(
                    "face_labels: the labels are a triangle attribute, read on the memory route "
                    "without history_output");
            }
            const std::vector<std::string> one{m_img_filenames[i]};
            component_io
                ->triangles(one, V_file, F_file, tol_rel, tol_abs, nullptr, &read, {face_labels});
            const auto& attributes =
                component_io->mesh(m_img_filenames[i]).cell(CellType::Triangle).attributes;
            const auto it = attributes.find(face_labels);
            if (it == attributes.end()) {
                log_and_throw_error(
                    "face_labels: input {} has no triangle attribute {}",
                    m_img_filenames[i],
                    face_labels);
            }
            const DataMatrix<int64_t> L = it->second.integers();
            if (L.cols() != 2 || size_t(L.rows()) != read.cell_map.size()) {
                log_and_throw_error(
                    "face_labels: {} needs two columns and a row per triangle of {}, not {} x {}",
                    face_labels,
                    m_img_filenames[i],
                    L.rows(),
                    L.cols());
            }
            labels.resize(F_file.rows());
            for (size_t r = 0; r < read.cell_map.size(); ++r) {
                if (L(r, 0) < 0 || L(r, 1) < 0 || L(r, 0) == L(r, 1)) {
                    log_and_throw_error(
                        "face_labels: triangle {} of {} has labels {} and {}; a triangle lies "
                        "between two different labels, 0 the background",
                        r,
                        m_img_filenames[i],
                        L(r, 0),
                        L(r, 1));
                }
                if (read.cell_map[r] >= 0) labels[read.cell_map[r]] = {L(r, 0), L(r, 1)};
            }
        } else if (m_record_history) {
            const std::vector<std::string> one{m_img_filenames[i]};
            if (component_io)
                component_io->triangles(one, V_file, F_file, tol_rel, tol_abs, nullptr, &read);
            else
                io::read_triangle_mesh(one, V_file, F_file, tol_rel, tol_abs, nullptr, &read);
        } else if (component_io) {
            component_io->triangles(m_img_filenames[i], V_file, F_file, tol_rel, tol_abs);
        } else {
            io::read_triangle_mesh(m_img_filenames[i], V_file, F_file, tol_rel, tol_abs);
        }
        // With record_history: the file's vertices and faces as read, and the cleaned face
        // each became (a face the weld leaves with a repeated vertex goes).
        std::vector<int> clean_face;
        const size_t raw_v0 = m_input_history.vertices.size();
        if (m_record_history) {
            auto& h = m_input_history;
            for (Eigen::Index v = 0; v < read.V.rows(); ++v) {
                h.vertices.push_back(read.V.row(v).transpose());
            }
            int kept = 0;
            for (Eigen::Index f = 0; f < read.cells.rows(); ++f) {
                h.faces.push_back(
                    {{raw_v0 + uint64_t(read.cells(f, 0)),
                      raw_v0 + uint64_t(read.cells(f, 1)),
                      raw_v0 + uint64_t(read.cells(f, 2))}});
                int c[3];
                for (int k = 0; k < 3; ++k) c[k] = read.vertex_map[read.cells(f, k)];
                const bool gone = c[0] == c[1] || c[1] == c[2] || c[0] == c[2];
                clean_face.push_back(gone ? -1 : kept++);
            }
        }

        assert(V_file.cols() == 3);
        assert(F_file.cols() == 3);

        // apply transform to V_file
        for (size_t j = 0; j < V_file.rows(); ++j) {
            Vector3d v = V_file.row(j);
            Vector4d x = to_homogenuous(v);
            x = img_transform[i] * x;
            V_file.row(j) = from_homogenuous(x);
        }

        // The pieces this file contributes: itself, or one per connected component.
        std::vector<MatrixXd> V_pieces;
        std::vector<MatrixXi> F_pieces;
        std::vector<std::vector<int>> piece_faces;
        std::vector<Eigen::VectorXi> piece_vertices;
        if (!face_labels.empty()) {
            // One piece per label, ascending: the triangles whose pair holds it, on the vertices
            // they use. A triangle between two labels goes into both pieces, the same triangle,
            // so the arrangement has it once, tiled by both inputs.
            std::set<int64_t> present;
            for (const auto& p : labels) {
                for (const int64_t l : p) {
                    if (l != 0) present.insert(l);
                }
            }
            for (const int64_t l : present) {
                std::vector<int> rows;
                for (int f = 0; f < int(labels.size()); ++f) {
                    if (labels[f][0] == l || labels[f][1] == l) rows.push_back(f);
                }
                MatrixXi F_label(rows.size(), 3);
                for (size_t k = 0; k < rows.size(); ++k) F_label.row(k) = F_file.row(rows[k]);
                MatrixXd V_piece;
                MatrixXi F_piece;
                VectorXi I;
                igl::remove_unreferenced(V_file, F_label, V_piece, F_piece, I);
                V_pieces.push_back(std::move(V_piece));
                F_pieces.push_back(std::move(F_piece));
                piece_faces.push_back(std::move(rows));
                piece_vertices.push_back(std::move(I));
                m_input_labels.push_back(l);
            }
            logger().info(
                "Input {} split by its face labels into {} labels: {}",
                m_img_filenames[i],
                present.size(),
                fmt::join(present, ", "));
        } else if (split_connected_components) {
            split_into_connected_components(
                V_file,
                F_file,
                V_pieces,
                F_pieces,
                &piece_faces,
                &piece_vertices);
            logger().info(
                "Input {} split into {} connected components",
                m_img_filenames[i],
                F_pieces.size());
        } else {
            piece_faces.emplace_back(F_file.rows());
            std::iota(piece_faces.back().begin(), piece_faces.back().end(), 0);
            piece_vertices.push_back(
                Eigen::VectorXi::LinSpaced(V_file.rows(), 0, int(V_file.rows()) - 1));
            V_pieces.push_back(std::move(V_file));
            F_pieces.push_back(std::move(F_file));
        }

        if (m_record_history) {
            // Cleaned face -> (piece, row), cleaned vertex -> (piece, row), then the offsets
            // the pieces will be concatenated at.
            std::vector<std::pair<size_t, int>> face_at(clean_face.size(), {0, -1});
            std::vector<std::pair<size_t, int>> vertex_at(read.vertex_map.size(), {0, -1});
            std::vector<int> clean_face_index; // inverse of clean_face over the kept faces
            for (size_t f = 0; f < clean_face.size(); ++f) {
                if (clean_face[f] >= 0) clean_face_index.push_back(int(f));
            }
            std::vector<std::pair<size_t, int>> piece_of_clean_face(
                clean_face_index.size(),
                {0, -1});
            std::vector<std::pair<size_t, int>> piece_of_clean_vertex;
            for (size_t p = 0; p < piece_faces.size(); ++p) {
                for (size_t k = 0; k < piece_faces[p].size(); ++k) {
                    piece_of_clean_face[piece_faces[p][k]] = {p, int(k)};
                }
                if (piece_of_clean_vertex.size() < size_t(piece_vertices[p].size())) {
                    piece_of_clean_vertex.resize(piece_vertices[p].size(), {0, -1});
                }
                for (Eigen::Index c = 0; c < piece_vertices[p].size(); ++c) {
                    if (piece_vertices[p](c) >= 0)
                        piece_of_clean_vertex[c] = {p, piece_vertices[p](c)};
                }
            }
            std::vector<size_t> v_off(F_pieces.size()), f_off(F_pieces.size());
            size_t nv = m_V_surface.rows(), nf = m_F_surface.rows();
            for (size_t p = 0; p < F_pieces.size(); ++p) {
                v_off[p] = nv;
                f_off[p] = nf;
                nv += V_pieces[p].rows();
                nf += F_pieces[p].rows();
            }
            for (size_t r = 0; r < read.vertex_map.size(); ++r) {
                const int c = read.vertex_map[r];
                uint64_t soup = history::kNoVertex;
                if (c >= 0 && size_t(c) < piece_of_clean_vertex.size() &&
                    piece_of_clean_vertex[c].second >= 0) {
                    soup = v_off[piece_of_clean_vertex[c].first] + piece_of_clean_vertex[c].second;
                }
                raw_vertex_to_soup.push_back(soup);
            }
            for (size_t f = 0; f < clean_face.size(); ++f) {
                uint64_t soup = history::kNoVertex;
                if (clean_face[f] >= 0) {
                    const auto [p, k] = piece_of_clean_face[clean_face[f]];
                    if (k >= 0) soup = f_off[p] + k;
                }
                raw_face_to_soup.push_back(soup);
            }
        }

        for (size_t p = 0; p < F_pieces.size(); ++p) {
            Vs.push_back(V_pieces[p]);
            Fs.push_back(F_pieces[p]);

            const size_t nV_old = m_V_surface.rows();
            const size_t nF_old = m_F_surface.rows();

            m_V_surface.conservativeResize(nV_old + V_pieces[p].rows(), 3);
            m_V_surface.block(nV_old, 0, V_pieces[p].rows(), 3) = V_pieces[p];

            MatrixXi F_offset = F_pieces[p];
            F_offset.array() += nV_old;
            m_F_surface.conservativeResize(nF_old + F_offset.rows(), 3);
            m_F_surface.block(nF_old, 0, F_offset.rows(), 3) = F_offset;

            // Which input each row of the concatenated soup came from. Kept alongside
            // m_F_surface from here on -- remove_unreferenced only touches vertices, and
            // simplify_surface permutes both together -- so it still answers the question
            // after the surface has been coarsened, which is where the arrangement sees it.
            m_F_input.resize(m_F_surface.rows(), Fs.size() - 1);
        }
    }


    // process triangle soup
    MatrixXd V;
    MatrixXi F;
    VectorXi _I;

    // remove unreferenced vertices
    igl::remove_unreferenced(m_V_surface, m_F_surface, V, F, _I);

    if (V.rows() == 0 || F.rows() == 0) {
        log_and_throw_error("Empty Input");
    }

    wmtk::logger().info("All inputs #V = {}, #F = {}", V.rows(), F.rows());

    std::vector<Eigen::Vector3d> verts;
    std::vector<std::array<size_t, 3>> tris;
    VF_to_vectors(V, F, verts, tris);

    V_surf_from_vector(verts);
    F_surf_from_vector(tris);

    if (m_record_history) {
        // The files as read, then one relabel to the surface as concatenated: welded,
        // transformed, split, with the unreferenced vertices gone.
        auto& h = m_input_history;
        h.vertex_alive.assign(h.vertices.size(), 1);
        h.face_alive.assign(h.faces.size(), 1);
        history::Edit e{history::EditKind::relabel, {}, raw_face_to_soup, {}};
        for (const uint64_t soup : raw_vertex_to_soup) {
            e.v.push_back(
                soup == history::kNoVertex || _I(soup) < 0 ? history::kNoVertex
                                                           : uint64_t(_I(soup)));
        }
        for (uint64_t v = 0; v < verts.size(); ++v) e.moves.push_back({v, verts[v]});
        h.edits.push_back(std::move(e));
    }
}

void EmbedSurface::simplify_surface(
    const double eps,
    const bool use_exact,
    const int num_threads,
    const double boundary_eps,
    const bool per_input_envelopes)
{
    // convert to STL vectors
    std::vector<Eigen::Vector3d> verts = V_surf_to_vector();
    std::vector<std::array<size_t, 3>> tris = F_surf_to_vector();

    shortest_edge_collapse::ShortestEdgeCollapse surf_mesh(verts, num_threads, use_exact);

    // Which input each triangle came from: with two or more, each face is held to its own
    // input's envelope, as the optimizer holds it after (ShortestEdgeCollapse::m_input_envelopes).
    std::vector<int> tri_input;
    if (m_F_input.size() == tris.size()) tri_input.assign(m_F_input.begin(), m_F_input.end());

    // must be a small envelope to ensure correct tet tags later on
    surf_mesh.create_mesh(
        verts.size(),
        tris,
        modified_nonmanifold_v,
        eps,
        boundary_eps,
        tri_input,
        per_input_envelopes);
    assert(surf_mesh.check_mesh_connectivity_validity());

    std::shared_ptr<history::Recorder> recorder;
    if (m_record_history) {
        recorder = surf_mesh.start_history(
            [&surf_mesh](size_t v) { return surf_mesh.vertex_attrs.at(v).pos; });
    }
    surf_mesh.collapse_shortest(0);

    // Which original row of m_F_surface each surviving triangle is. A collapse removes
    // triangles and rewires the rest, so a survivor keeps its fid, and consolidate_mesh
    // then compacts the fids in ascending order (TriMesh.cpp, map_t_ids) -- so the k-th
    // surviving fid, sorted, becomes triangle k. This is what carries the input labels
    // across the simplification without the arrangement having to guess them back.
    std::vector<size_t> surviving_fids;
    surviving_fids.reserve(surf_mesh.tri_capacity());
    for (const auto& t : surf_mesh.get_faces()) {
        surviving_fids.push_back(t.fid(surf_mesh));
    }
    std::sort(surviving_fids.begin(), surviving_fids.end());

    surf_mesh.consolidate_mesh();
    if (recorder) {
        surf_mesh.stop_history();
        if (!history::append(m_input_history, recorder->history())) {
            log_and_throw_error("history_output: the simplification does not start at the input");
        }
    }
    // surf_mesh.write_triangle_mesh("triangle_soup_coarse.off");

    //// get the simplified input
    std::vector<Eigen::Vector3d> v_simplified;
    std::vector<std::array<size_t, 3>> f_simplified;
    v_simplified.resize(surf_mesh.vert_capacity());
    f_simplified.resize(surf_mesh.tri_capacity());
    for (const auto& t : surf_mesh.get_vertices()) {
        const size_t i = t.vid(surf_mesh);
        v_simplified[i] = surf_mesh.vertex_attrs[i].pos;
    }

    for (const auto& t : surf_mesh.get_faces()) {
        const auto i = t.fid(surf_mesh);
        const auto vs = surf_mesh.oriented_tri_vids(t);
        for (int j = 0; j < 3; j++) {
            f_simplified[i][j] = vs[j];
        }
    }

    V_surf_from_vector(v_simplified);
    F_surf_from_vector(f_simplified);

    if (!m_F_input.empty()) {
        std::vector<size_t> F_input(f_simplified.size(), std::numeric_limits<size_t>::max());
        const size_t n = std::min(F_input.size(), surviving_fids.size());
        for (size_t k = 0; k < n; ++k) {
            F_input[k] = m_F_input[surviving_fids[k]];
        }
        m_F_input = std::move(F_input);
    }
}

void EmbedSurface::remove_duplicates(const double eps)
{
    auto v = V_surf_to_vector();
    auto f = F_surf_to_vector();

    // No caller today. If one appears, m_F_input has to be permuted the same way
    // wmtk::remove_duplicates permutes the triangles, or the input labels stop lining up
    // with m_F_surface -- see simplify_surface.
    m_F_input.clear();

    wmtk::remove_duplicates(v, f, eps);

    V_surf_from_vector(v);
    F_surf_from_vector(f);
}

bool EmbedSurface::embed_surface(
    const bool flood_fill,
    const bool tag_from_winding_number,
    const bool provenance,
    const utils::FeatureInputs* features,
    const std::vector<bool>& is_volume,
    const bool lattice_jitter)
{
    logger().info("Embed with VolumeInsertion");

    double eps = 0.5;
    if (!Fs.empty()) {
        const std::pair<Eigen::Vector3d, Eigen::Vector3d> box_minmax =
            std::pair(m_V_surface.colwise().minCoeff(), m_V_surface.colwise().maxCoeff());
        double diag = (box_minmax.first - box_minmax.second).norm();
        eps = 1e-2 * diag;
    }

    std::shared_ptr<Envelope> ptr_env;
    {
        const auto v_simplified = V_surf_to_vector();

        std::vector<Eigen::Vector3i> tempF(m_F_surface.rows());
        for (size_t i = 0; i < tempF.size(); ++i) {
            tempF[i] = m_F_surface.row(i);
        }
        ptr_env = std::make_shared<Envelope>();
        ptr_env->use_exact = true;
        ptr_env->init(v_simplified, tempF, eps);
    }

    std::vector<wmtk::delaunay::Point3D> points;
    std::vector<wmtk::delaunay::Tetrahedron> tets;
    Vector3d box_min;
    Vector3d box_max;
    delaunay_box_mesh(
        *ptr_env,
        m_V_surface,
        points,
        tets,
        box_min,
        box_max,
        features,
        lattice_jitter);

    // The features as tetwild hands them to the insertion, checked against the padded box.
    const bool has_features = features != nullptr && !features->empty();
    utils::EmbedFeaturesInput vr_features;
    if (has_features) {
        vr_features = utils::embed_features_input(
            features->edge_vertices,
            features->edges,
            features->points,
            box_min,
            box_max);
    }

    MatrixXd V_vol;
    V_vol.resize(points.size(), 3);
    for (int i = 0; i < points.size(); ++i) {
        const auto& v = points[i];
        V_vol.row(i) = Vector3d(v[0], v[1], v[2]);
    }

    MatrixXi T_vol;
    T_vol.resize(tets.size(), 4);
    for (int i = 0; i < tets.size(); ++i) {
        const auto& t = tets[i];
        T_vol.row(i) = Vector4i(t[0], t[1], t[2], t[3]);
    }

    simwild::embed_surface(
        m_V_surface,
        m_F_surface,
        V_vol,
        T_vol,
        m_V_emb_r,
        m_T_emb,
        m_F_on_surface,
        m_perform_sanity_checks,
        m_F_input,
        tag_from_winding_number && !provenance ? nullptr : &m_F_tags_surface,
        &m_F_tags_surface_orientation,
        m_record_history ? &m_facet_sources : nullptr,
        has_features ? &vr_features : nullptr,
        has_features ? &m_features_placed : nullptr);

    if (m_perform_sanity_checks) {
        // check that all tets contain valid vertex indices and no duplicates
        logger().info("Check for duplicate vertices...");
        for (int i = 0; i < m_T_emb.rows(); ++i) {
            const Vector4i& t = m_T_emb.row(i);
            std::set<int> s{t[0], t[1], t[2], t[3]};
            if (s.size() != 4) {
                log_and_throw_error("Tet {} has duplicate vertices: {}", i, t);
            }
            for (int j = 0; j < 4; ++j) {
                if (t[j] < 0 || t[j] >= m_V_emb_r.rows()) {
                    log_and_throw_error(
                        "Tet {} has invalid vertex index {} (out of range [0, {})",
                        i,
                        t[j],
                        m_V_emb_r.rows());
                }
            }
        }

        // check that all surface faces contain valid vertex indices and no duplicates
        for (int i = 0; i < m_F_on_surface.rows(); ++i) {
            const Vector3i& f = m_F_on_surface.row(i);
            std::set<int> s{f[0], f[1], f[2]};
            if (s.size() != 3) {
                log_and_throw_error("Surface face {} has duplicate vertices: {}", i, f);
            }
            for (int j = 0; j < 3; ++j) {
                if (f[j] < 0 || f[j] >= m_V_emb_r.rows()) {
                    log_and_throw_error(
                        "Surface face {} has invalid vertex index {} (out of range [0, {})",
                        i,
                        f[j],
                        m_V_emb_r.rows());
                }
            }
        }
        logger().info("done");

        // // check that all vertices are used in at least one tet
        // logger().info("Check that all vertices are used in at least one tet...");
        // std::vector<bool> vertex_used(m_V_emb_r.rows(), false);
        // for (int i = 0; i < m_T_emb.rows(); ++i) {
        //     const Vector4i& t = m_T_emb.row(i);
        //     for (int j = 0; j < 4; ++j) {
        //         vertex_used[t[j]] = true;
        //     }
        // }

        // for (int i = 0; i < vertex_used.size(); ++i) {
        //     if (!vertex_used[i]) {
        //         log_and_throw_error("Vertex {} is not used in any tet", i);
        //     }
        // }
        // logger().info("done");

        // check for degenerate tets (zero or negative volume)
        logger().info("Check for degenerate tets...");
        for (int i = 0; i < m_T_emb.rows(); ++i) {
            const Vector4i& t = m_T_emb.row(i);
            const Vector3r& v0 = m_V_emb_r.row(t[0]);
            const Vector3r& v1 = m_V_emb_r.row(t[1]);
            const Vector3r& v2 = m_V_emb_r.row(t[2]);
            const Vector3r& v3 = m_V_emb_r.row(t[3]);
            Vector3r v0v1 = v1 - v0;
            Vector3r v0v2 = v2 - v0;
            Vector3r v0v3 = v3 - v0;
            if ((v0v1.cross(v0v2)).dot(v0v3) <= 0) {
                log_and_throw_error(
                    "Tet {} is degenerate (zero or negative volume): vids = {}",
                    i,
                    t);
            }
        }
        logger().info("done");

        // check that each tet appears only once in the tet list
        logger().info("Check for duplicate tets...");
        std::set<std::set<int>> tet_set;
        for (int i = 0; i < m_T_emb.rows(); ++i) {
            const Vector4i& t = m_T_emb.row(i);
            std::set<int> s{t[0], t[1], t[2], t[3]};
            if (tet_set.count(s) > 0) {
                log_and_throw_error("Tet {} is a duplicate: {}", i, t);
            }
            tet_set.insert(s);
        }
        logger().info("done");

        // check that faces appear at most twice in the tet list (once for each adjacent tet)
        logger().info("Check for duplicate faces...");
        std::map<std::set<int>, int> face_count;
        for (int i = 0; i < m_T_emb.rows(); ++i) {
            const Vector4i& t = m_T_emb.row(i);
            std::array<std::set<int>, 4> faces = {{
                std::set<int>{t[0], t[1], t[2]},
                std::set<int>{t[0], t[1], t[3]},
                std::set<int>{t[1], t[2], t[3]},
                std::set<int>{t[2], t[0], t[3]},
            }};
            for (const auto& f : faces) {
                if (face_count.count(f) == 0) {
                    face_count[f] = 0;
                }
                face_count[f]++;
                if (face_count[f] > 2) {
                    log_and_throw_error("Face {} appears more than twice in the tet list", f);
                }
            }
        }
        logger().info("done");
    }

    // const bool all_rounded = VF_rational_to_double(m_V_emb_r, m_T_emb, m_V_emb);
    // if (!all_rounded) {
    //     // log_and_throw_error("Tets are inverted after converting to double precision.");
    //     logger().info("Not all vertices can be rounded to double precision.");
    // }

    m_V_emb.resizeLike(m_V_emb_r);
    for (int i = 0; i < m_V_emb_r.size(); ++i) {
        m_V_emb(i) = m_V_emb_r(i).to_double();
    }
    /**
     * Only do a trivial rounding here. The more complex rounding is performed later on.
     */
    bool all_rounded = true;
    for (int i = 0; i < m_V_emb.rows(); ++i) {
        const Vector3r& r = m_V_emb_r.row(i);
        const Vector3r r_from_d = to_rational(Vector3d(m_V_emb.row(i)));
        if (r != r_from_d) {
            all_rounded = false;
            break;
        }
    }

    // add tags
    if (Fs.empty()) {
        log_and_throw_error("No input surface to embed");
    }
    if (tag_from_winding_number) {
        logger().info("Tag tets from winding number");
        this->tag_from_winding_number(is_volume);
    } else {
        logger().info("Tag tets from provenance");
        tag_from_provenance();
    }
    if (m_perform_sanity_checks) {
        check_tag_surface_invariant(tag_from_winding_number ? "winding number" : "provenance");
    }

    /**
     * Cluster tags by flood-filling regions that are bounded by the surface. All tags within one
     * region are unified by taking the tag with most occurances.
     *
     * This is for several reasons not the best way to do this.
     * 1. The tags should be volume-weighted so that the tag that represents the most volume should
     * be picked.
     * 2. We should not rely on geometric look-up at all, but use the information stored in
     * m_F_tags_surface. This is more work so I took a shortcut here.
     */
    if (flood_fill) {
        logger().info("Use flood fill to unify tags.");
        std::set<simplex::Face> surface;
        for (size_t i = 0; i < m_F_on_surface.rows(); ++i) {
            const simplex::Face f(m_F_on_surface(i, 0), m_F_on_surface(i, 1), m_F_on_surface(i, 2));
            surface.insert(f);
        }

        // flood fill regions
        std::vector<bool> visited(m_T_emb.rows(), false);
        MatrixXi TT;
        igl::tet_tet_adjacency(m_T_emb, TT);

        for (size_t i = 0; i < m_T_emb.rows(); ++i) {
            if (visited[i]) {
                continue;
            }

            std::queue<size_t> q;
            q.push(i);
            visited[i] = true;

            std::vector<size_t> region; // all tets in that region

            while (!q.empty()) {
                size_t tid = q.front();
                q.pop();

                region.push_back(tid);
                const auto& tet = m_T_emb.row(tid);

                // face-vertex IDs according to igl::tet_tet_adjacency
                std::array<simplex::Face, 4> f{{
                    simplex::Face(tet[0], tet[1], tet[2]),
                    simplex::Face(tet[0], tet[1], tet[3]),
                    simplex::Face(tet[1], tet[2], tet[3]),
                    simplex::Face(tet[2], tet[0], tet[3]),
                }};
                for (size_t j = 0; j < 4; ++j) {
                    if (TT(tid, j) < 0) {
                        continue; // boundary
                    }
                    if (surface.count(f[j]) == 0 && !visited[TT(tid, j)]) {
                        visited[TT(tid, j)] = true;
                        q.push(TT(tid, j));
                    }
                }
            }

            // get all tags for one image
            for (size_t img_id = 0; img_id < Fs.size(); ++img_id) {
                std::map<int, int> m;
                for (size_t j = 0; j < region.size(); ++j) {
                    int tag = m_T_tags.coeff(region[j], img_id);
                    if (m.count(tag) == 0) {
                        m[tag] = 1;
                    } else {
                        m[tag] += 1;
                    }
                }
                int max_count = -1;
                int max_tag = -1;
                for (const auto& [tag, count] : m) {
                    if (count > max_count) {
                        max_count = count;
                        max_tag = tag;
                    }
                }
                assert(max_count > 0);
                for (size_t j = 0; j < region.size(); ++j) {
                    if (m_T_tags.coeff(region[j], img_id) != max_tag) {
                        m_T_tags.coeffRef(region[j], img_id) = max_tag;
                    }
                }
            }
        }
    }

    return all_rounded;
}

void EmbedSurface::consolidate()
{
    std::map<size_t, size_t> old2new;
    std::map<size_t, size_t> new2old;
    size_t new_vid_counter = 0;
    for (size_t i = 0; i < m_T_emb.rows(); ++i) {
        for (size_t j = 0; j < 4; ++j) {
            const auto vid = m_T_emb(i, j);
            if (old2new.count(vid) == 0) {
                old2new[vid] = new_vid_counter;
                new2old[new_vid_counter] = vid;
                ++new_vid_counter;
            }
        }
    }

    MatrixXd V;
    MatrixXr Vr;
    V.resize(new_vid_counter, 3);
    Vr.resize(new_vid_counter, 3);
    for (size_t i = 0; i < new_vid_counter; ++i) {
        V.row(i) = m_V_emb.row(new2old[i]);
        Vr.row(i) = m_V_emb_r.row(new2old[i]);
    }

    MatrixXi T;
    T.resizeLike(m_T_emb);
    for (size_t i = 0; i < m_T_emb.rows(); ++i) {
        for (size_t j = 0; j < 4; ++j) {
            T(i, j) = old2new[m_T_emb(i, j)];
        }
    }

    MatrixXi F_surf;
    F_surf.resizeLike(m_F_on_surface);
    for (size_t i = 0; i < m_F_on_surface.rows(); ++i) {
        for (size_t j = 0; j < 3; ++j) {
            F_surf(i, j) = old2new[m_F_on_surface(i, j)];
        }
    }

    // The placed features are renumbered with the vertices: every one is a tet vertex.
    for (auto& tiling : m_features_placed.edge_tiling) {
        for (auto& seg : tiling) {
            for (size_t& v : seg) v = old2new.at(v);
        }
    }
    for (int64_t& v : m_features_placed.point_vertex) {
        if (v >= 0) v = int64_t(old2new.at(size_t(v)));
    }

    m_V_emb = V;
    m_V_emb_r = Vr;
    m_T_emb = T;
    m_F_on_surface = F_surf;
}

void EmbedSurface::write_surf_off(const std::string& filename) const
{
    igl::writeOFF(filename, m_V_surface, m_F_surface);
}

void EmbedSurface::write_emb_surf_off(const std::string& filename) const
{
    igl::writeOFF(filename, m_V_emb, m_F_on_surface);
}

void EmbedSurface::write_emb_msh(const std::string& filename) const
{
    wmtk::MshData msh;
    msh.add_tet_vertices(m_V_emb.rows(), [this](size_t k) -> Vector3d { return m_V_emb.row(k); });

    const size_t n_tet_vertices = m_V_emb.rows();

    msh.add_tets(m_T_emb.rows(), [this](size_t k) { return m_T_emb.row(k); });

    for (size_t i = 0; i < m_T_tags.cols(); ++i) {
        msh.add_tet_attribute<1>(fmt::format("tag_{}", i), [this, i](size_t j) {
            return m_T_tags.coeff(j, i);
        });
    }

    msh.add_physical_group("ImageVolume");

    msh.add_face_vertices();
    msh.add_faces(m_F_on_surface.rows(), [this](size_t k) { return m_F_on_surface.row(k); });
    msh.add_physical_group("EmbeddedSurface");

    msh.add_face_vertices(m_V_surface.rows(), [this](size_t k) { return m_V_surface.row(k); });
    msh.add_faces(m_F_surface.rows(), [this](size_t k) { return m_F_surface.row(k); });
    msh.add_physical_group("EnvelopeSurface");

    msh.save(filename, true);
}

void EmbedSurface::write_emb_vtu(const std::string& filename) const
{
    paraviewo::VTUWriter writer;
    for (size_t i = 0; i < m_T_tags.cols(); ++i) {
        writer.add_cell_field(fmt::format("tag_{}", i), m_T_tags.col(i).cast<double>());
    }
    logger().info("Write {}.vtu and _surf.vtu", filename);
    writer.write_mesh(filename + ".vtu", m_V_emb, m_T_emb, paraviewo::CellType::Tetrahedron);
    writer
        .write_mesh(filename + "_surf.vtu", m_V_emb, m_F_on_surface, paraviewo::CellType::Triangle);
}

std::pair<Vector3d, Vector3d> EmbedSurface::bbox_minmax() const
{
    const Vector3d bbox_max = m_V_emb.colwise().maxCoeff();
    const Vector3d bbox_min = m_V_emb.colwise().minCoeff();

    return std::make_pair(bbox_min, bbox_max);
}

std::pair<Vector3d, Vector3d> EmbedSurface::bbox_surf_minmax() const
{
    const Vector3d bbox_max = m_V_surface.colwise().maxCoeff();
    const Vector3d bbox_min = m_V_surface.colwise().minCoeff();

    return std::make_pair(bbox_min, bbox_max);
}

std::vector<Eigen::Vector3d> EmbedSurface::V_surf_to_vector() const
{
    std::vector<Eigen::Vector3d> verts;

    verts.resize(m_V_surface.rows());
    for (size_t i = 0; i < m_V_surface.rows(); ++i) {
        verts[i] = m_V_surface.row(i);
    }

    return verts;
}

std::vector<std::array<size_t, 3>> EmbedSurface::F_surf_to_vector() const
{
    std::vector<std::array<size_t, 3>> tris;

    tris.resize(m_F_surface.rows());
    for (size_t i = 0; i < m_F_surface.rows(); ++i) {
        tris[i][0] = m_F_surface(i, 0);
        tris[i][1] = m_F_surface(i, 1);
        tris[i][2] = m_F_surface(i, 2);
    }

    return tris;
}

void EmbedSurface::V_surf_from_vector(const std::vector<Eigen::Vector3d>& verts)
{
    const V_MAP V_surface(verts[0].data(), verts.size(), 3);
    m_V_surface = V_surface;
    assert(m_V_surface.rows() == verts.size());
    assert(m_V_surface.cols() == 3);
}

void EmbedSurface::F_surf_from_vector(const std::vector<std::array<size_t, 3>>& tris)
{
    m_F_surface.resize(tris.size(), 3);
    for (size_t i = 0; i < tris.size(); ++i) {
        m_F_surface(i, 0) = tris[i][0];
        m_F_surface(i, 1) = tris[i][1];
        m_F_surface(i, 2) = tris[i][2];
    }
}

void EmbedSurface::check_tag_surface_invariant(const std::string& how) const
{
    // Everything downstream of here reads the surface off the tags: SimWildMesh marks a face
    // m_is_surface_fs exactly when its two tets disagree (init_surfaces_and_boundaries), and
    // the whole swap family rests on that. So the tagging is only right if it reproduces the
    // surface the arrangement actually computed.
    std::set<std::array<int, 3>> surface;
    for (size_t i = 0; i < m_F_on_surface.rows(); ++i) {
        std::array<int, 3> f{{m_F_on_surface(i, 0), m_F_on_surface(i, 1), m_F_on_surface(i, 2)}};
        std::sort(f.begin(), f.end());
        surface.insert(f);
    }

    MatrixXi TT;
    igl::tet_tet_adjacency(m_T_emb, TT);

    size_t differ_not_surface = 0, surface_not_differ = 0, n_internal = 0;
    for (size_t i = 0; i < m_T_emb.rows(); ++i) {
        const auto& tet = m_T_emb.row(i);
        const std::array<std::array<int, 3>, 4> fv{
            {{{tet[0], tet[1], tet[2]}},
             {{tet[0], tet[1], tet[3]}},
             {{tet[1], tet[2], tet[3]}},
             {{tet[2], tet[0], tet[3]}}}};
        for (int j = 0; j < 4; ++j) {
            const int nb = TT(i, j);
            if (nb < 0 || size_t(nb) < i) {
                continue; // outside, or already seen from the other side
            }
            ++n_internal;
            std::array<int, 3> key = fv[j];
            std::sort(key.begin(), key.end());
            const bool on_surface = surface.count(key) > 0;
            const bool tags_differ = m_tags[i] != m_tags[size_t(nb)];
            if (tags_differ && !on_surface) {
                ++differ_not_surface;
            } else if (on_surface && !tags_differ) {
                ++surface_not_differ;
            }
        }
    }

    logger().info(
        "tag/surface invariant ({}): {} internal faces, {} have differing tags but are not on "
        "the surface, {} are on the surface but have equal tags",
        how,
        n_internal,
        differ_not_surface,
        surface_not_differ);
}

void EmbedSurface::tag_from_provenance()
{
    if (m_F_tags_surface.size() != size_t(m_F_on_surface.rows())) {
        log_and_throw_error(
            "tag_from_provenance: surface provenance was not collected ({} entries for {} "
            "surface faces)",
            m_F_tags_surface.size(),
            m_F_on_surface.rows());
    }

    // The surface, keyed by vertex triple, with the inputs it belongs to. A face separates
    // two cells whose tags differ exactly in those inputs.
    std::map<std::array<int, 3>, const std::vector<size_t>*> surface;
    for (size_t i = 0; i < m_F_tags_surface.size(); ++i) {
        std::array<int, 3> f{{m_F_on_surface(i, 0), m_F_on_surface(i, 1), m_F_on_surface(i, 2)}};
        std::sort(f.begin(), f.end());
        surface[f] = &m_F_tags_surface[i];
    }

    MatrixXi TT;
    igl::tet_tet_adjacency(m_T_emb, TT);

    // Seed: the tet holding the lexicographically smallest vertex. That vertex is a corner
    // of the padded Delaunay box (delaunay_box_mesh pads past the input bounding box), so
    // it lies outside every input and its cell carries no tags.
    size_t seed = 0;
    {
        int seed_v = -1;
        for (size_t i = 0; i < m_V_emb.rows(); ++i) {
            const Vector3d p = m_V_emb.row(i);
            if (seed_v < 0 ||
                std::make_tuple(p[0], p[1], p[2]) <
                    std::make_tuple(m_V_emb(seed_v, 0), m_V_emb(seed_v, 1), m_V_emb(seed_v, 2))) {
                seed_v = int(i);
            }
        }
        for (size_t i = 0; i < m_T_emb.rows(); ++i) {
            if (m_T_emb(i, 0) == seed_v || m_T_emb(i, 1) == seed_v || m_T_emb(i, 2) == seed_v ||
                m_T_emb(i, 3) == seed_v) {
                seed = i;
                break;
            }
        }
    }

    m_tags.assign(m_T_emb.rows(), {});
    std::vector<bool> visited(m_T_emb.rows(), false);
    std::queue<size_t> q;
    q.push(seed);
    visited[seed] = true;

    size_t n_inconsistent = 0;
    while (!q.empty()) {
        const size_t tid = q.front();
        q.pop();
        const auto& tet = m_T_emb.row(tid);
        // Face-vertex ids in igl::tet_tet_adjacency's order: face j is opposite vertex j.
        const std::array<std::array<int, 3>, 4> fv{
            {{{tet[0], tet[1], tet[2]}},
             {{tet[0], tet[1], tet[3]}},
             {{tet[1], tet[2], tet[3]}},
             {{tet[2], tet[0], tet[3]}}}};

        for (int j = 0; j < 4; ++j) {
            const int nb = TT(tid, j);
            if (nb < 0) {
                continue; // outside the domain
            }
            std::array<int, 3> key = fv[j];
            std::sort(key.begin(), key.end());

            std::set<int64_t> tags = m_tags[tid];
            const auto it = surface.find(key);
            if (it != surface.end()) {
                for (const size_t in : *it->second) {
                    // Crossing input in's surface flips whether we are inside it.
                    if (!tags.insert(int64_t(in)).second) {
                        tags.erase(int64_t(in));
                    }
                }
            }

            if (!visited[nb]) {
                visited[nb] = true;
                m_tags[nb] = std::move(tags);
                q.push(size_t(nb));
            } else if (m_tags[nb] != tags) {
                ++n_inconsistent;
            }
        }
    }

    if (n_inconsistent > 0) {
        log_and_throw_error(
            "tag_from_provenance: {} face crossings disagree with the tags already assigned. "
            "That means an input surface is not closed, so inside/outside is not decided by "
            "the surface alone -- use the winding-number tagging for this input.",
            n_inconsistent);
    }
    // Every cell must be reached: the domain is connected across non-surface faces and the
    // surface never disconnects it, since crossing a surface face is still a step.
    for (size_t i = 0; i < visited.size(); ++i) {
        if (!visited[i]) {
            log_and_throw_error("tag_from_provenance: tet {} was not reached", i);
        }
    }

    m_T_tags.resize(m_T_emb.rows(), Fs.size());
    m_T_tags.setZero();
    for (size_t i = 0; i < m_tags.size(); ++i) {
        for (const int64_t t : m_tags[i]) {
            m_T_tags.coeffRef(i, t) = 1;
        }
    }
    m_T_tags.makeCompressed();

    size_t n_tagged = 0;
    for (const auto& t : m_tags) {
        if (!t.empty()) {
            ++n_tagged;
        }
    }
    logger().info(
        "Tagged {} of {} cells from the arrangement's surface provenance.",
        n_tagged,
        m_tags.size());
}

void EmbedSurface::tag_from_winding_number(const std::vector<bool>& is_volume)
{
    m_T_tags.resize(m_T_emb.rows(), Fs.size());
    m_T_tags.setZero();
    m_tags.resize(m_T_emb.rows());

    MatrixXd P;
    P.resize(m_T_emb.rows(), 3);
    for (size_t i = 0; i < m_T_emb.rows(); ++i) {
        const Vector3d v0 = m_V_emb.row(m_T_emb(i, 0));
        const Vector3d v1 = m_V_emb.row(m_T_emb(i, 1));
        const Vector3d v2 = m_V_emb.row(m_T_emb(i, 2));
        const Vector3d v3 = m_V_emb.row(m_T_emb(i, 3));
        P.row(i) = (v0 + v1 + v2 + v3) * 0.25;
    }

    VectorXd W;
    W.resize(m_T_emb.rows());
    for (size_t i = 0; i < Fs.size(); ++i) {
        utils::winding_number(Vs[i], Fs[i], P, W, m_num_threads);
        // Nothing is inside, which for a closed surface means it is wound inside out: flip it,
        // as the 2D EmbedCurves::tag_from_winding_number and tetwild's input winding number do.
        // Without this an inward-wound input silently tagged no tet at all.
        if (utils::orient_winding_number(W)) {
            logger().info("Correcting winding number for input {}", i);
        }
        // A surface input encloses nothing by its type, so tagging no tet is no defect of it; its
        // column is dropped (read_mesh()). Until 2026-11 every input warned
        // (simwild-warns-only-for-an-input-meant-to-enclose).
        const bool volume = i >= is_volume.size() || is_volume[i];
        if (volume && !utils::any_winding_number_inside(W)) {
            logger().warn(
                "No winding number above 0.5 for input {}: it tags no tet. An open surface "
                "encloses nothing, so it cannot define a material.",
                i);
        }
        assert(W.size() == m_T_tags.rows());
        for (size_t j = 0; j < W.size(); ++j) {
            if (!utils::winding_number_inside(W[j])) {
                continue;
            }
            m_T_tags.coeffRef(j, i) = 1;
            m_tags[j].insert((int64_t)i);
        }
    }
    m_T_tags.makeCompressed();
}

} // namespace wmtk::components::simwild