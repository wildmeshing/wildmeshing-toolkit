#include <wmtk/components/isotropic_remeshing/IsotropicRemeshing.h>
#include <wmtk/components/tracking/SurfaceMap.hpp>
#include <wmtk/components/tracking/scaffold2d.hpp>
#include <wmtk/components/tracking/surface_io.hpp>
#include <wmtk/components/tracking/transfer.hpp>
#include <wmtk/history/History.hpp>
#include <wmtk/history/Replay.hpp>
#include <wmtk/io/read_triangle_mesh.hpp>
#include <wmtk/utils/predicates.hpp>

#include <igl/readOBJ.h>
#include <Eigen/Geometry>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <random>
#include <set>
#include <string>
#include <thread>

// Cases too slow for the Debug CI jobs, Windows Debug above all: Release builds only.
#ifdef NDEBUG
const std::string release_only = "";
#else
const std::string release_only = "[.]";
#endif

using namespace wmtk;
using namespace wmtk::components;
using tracking::SurfaceMap;
using tracking::SurfacePoint;

namespace {

/// The history of an isotropic remeshing of `model` (a path, or a name under data/models).
history::SurfaceHistory remesh(const std::string& model, int threads, double len_factor, int its)
{
    MatrixXd V;
    MatrixXi F;
    const std::string path = std::filesystem::path(model).is_absolute()
                                 ? model
                                 : std::string(WMTK_DATA_DIR) + "/models/" + model;
    wmtk::io::read_triangle_mesh(path, V, F, 0);
    std::vector<Eigen::Vector3d> verts;
    std::vector<std::array<size_t, 3>> tris;
    VF_to_vectors(V, F, verts, tris);
    isotropic_remeshing::IsotropicRemeshing m(verts, threads);
    m.create_mesh(verts.size(), tris, {}, true, 0, 0);
    const auto rec = m.start_history([&m](size_t v) { return m.vertex_attrs.at(v).pos; });
    m.uniform_remeshing(len_factor * m.average_len_valen()[0], its);
    m.consolidate_mesh();
    m.stop_history();
    return rec->history();
}

Eigen::Vector3d position(
    const SurfacePoint& p,
    const std::vector<Eigen::Vector3d>& V,
    const std::vector<std::array<uint64_t, 3>>& F)
{
    const auto& f = F[p.face];
    return p.bary[0] * V[f[0]] + p.bary[1] * V[f[1]] + p.bary[2] * V[f[2]];
}

/// `n` random points strictly inside every live face.
std::vector<SurfacePoint> sample(const std::vector<uint8_t>& alive, int n, unsigned seed)
{
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> u(0.02, 0.98);
    std::vector<SurfacePoint> pts;
    for (uint64_t f = 0; f < alive.size(); ++f) {
        if (!alive[f]) continue;
        for (int k = 0; k < n; ++k) {
            double a = u(rng), b = u(rng);
            if (a + b > 1) {
                a = 1 - a;
                b = 1 - b;
            }
            pts.push_back({f, Eigen::Vector3d(1 - a - b, a, b)});
        }
    }
    return pts;
}

/// How far a round trip may come back from where it started: rounding, through thousands of local
/// maps whose layouts may hold thin triangles. A map that is not a bijection misses by far more.
constexpr double kRoundTrip = 1e-8;

/// Maps `pts` there and back and returns the largest 3D displacement; every point has to land
/// on a live face both ways.
double round_trip(
    const SurfaceMap& map,
    const std::vector<SurfacePoint>& pts,
    const bool from_input,
    size_t& warnings)
{
    const auto& V = from_input ? map.input_vertices() : map.output_vertices();
    const auto& F = from_input ? map.input_faces() : map.output_faces();
    const auto& other_alive = from_input ? map.output_face_alive() : map.input_face_alive();
    tracking::MapWarnings w;
    const auto there = from_input ? map.to_output(pts, &w) : map.to_input(pts, &w);
    warnings = w.total();
    for (const auto& p : there) {
        REQUIRE(p.face < other_alive.size());
        REQUIRE(other_alive[p.face]);
    }
    const auto back = from_input ? map.to_input(there, &w) : map.to_output(there, &w);
    warnings += w.total();
    double err = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
        REQUIRE(back[i].face < F.size());
        err = std::max(err, (position(back[i], V, F) - position(pts[i], V, F)).norm());
    }
    return err;
}

} // namespace

TEST_CASE("surface-map-round-trip-remeshing", "[tracking][surfaces]" + release_only)
{
    // A closed manifold remeshed with the link condition on: every local map is a bijection, so
    // the map is one, and any point comes back to where it was.
    for (const int threads : {0, 4}) {
        INFO("threads " << threads);
        const auto h = remesh("sphere.obj", threads, 0.6, 2);
        const SurfaceMap map(h);
        CHECK(map.build_warnings().total() == 0);
        CHECK(map.cells_by_kind()[size_t(history::EditKind::collapse_edge)] > 0);
        CHECK(map.cells_by_kind()[size_t(history::EditKind::swap_edge)] > 0);

        size_t warnings = 0;
        const double in_err = round_trip(map, sample(map.input_face_alive(), 3, 1), true, warnings);
        CHECK(warnings == 0);
        CHECK(in_err < kRoundTrip);

        const double out_err =
            round_trip(map, sample(map.output_face_alive(), 3, 2), false, warnings);
        CHECK(warnings == 0);
        CHECK(out_err < kRoundTrip);
    }
}

TEST_CASE("surface-map-round-trip-remeshing-bunny", "[tracking][surfaces][.]")
{
    // The bunny has boundary loops. Its boundary vertices are frozen, but the vertices splits
    // insert on boundary edges are not, and they can collapse along the boundary afterwards: the
    // chord case runs. Where such a vertex has a single triangle, the collapse flattens it onto
    // the chord -- the one way a 2D map breaks -- and the map reports it, with the atlas it
    // inverts, and nothing else. Hidden, a few seconds.
    const auto h = remesh("bunny.obj", 8, 0.8, 3);
    const SurfaceMap map(h);
    const auto& w = map.build_warnings();
    INFO(
        "not a disk " << w.not_a_disk << ", flat " << w.flat_triangle << ", inverted " << w.inverted
                      << ", merged " << w.merged_faces);
    CHECK(map.curve_collapses() > 0);
    CHECK(w.not_a_disk == 0);
    CHECK(w.merged_faces == 0);
    CHECK(w.inverted <= w.flat_triangle);
    size_t warnings = 0;
    const double err = round_trip(map, sample(map.output_face_alive(), 1, 3), false, warnings);
    CHECK(warnings == 0);
    CHECK(err < kRoundTrip);
}

TEST_CASE("surface-map-transfer-face-labels", "[tracking][surfaces]" + release_only)
{
    // Label the sphere's faces by the side of x = 0 their centroid is on, and by octant; remesh
    // from the labelled gmsh file while recording; carry the labels onto the output. An output
    // face clearly on one side gets that side's label. Near x = 0 an output face can straddle
    // the boundary, since the remeshing does not keep it as a curve.
    MatrixXd V;
    MatrixXi F;
    wmtk::io::read_triangle_mesh(std::string(WMTK_DATA_DIR) + "/models/sphere.obj", V, F, 0);
    tracking::SurfaceData in;
    for (int i = 0; i < V.rows(); ++i) in.vertices.push_back(V.row(i).transpose());
    auto& side = in.face_fields["side"];
    auto& octant = in.face_fields["octant"];
    const auto centroid = [](const tracking::SurfaceData& s, size_t f) {
        return (s.vertices[s.faces[f][0]] + s.vertices[s.faces[f][1]] + s.vertices[s.faces[f][2]]) /
               3;
    };
    for (int f = 0; f < F.rows(); ++f) {
        in.faces.push_back({{uint64_t(F(f, 0)), uint64_t(F(f, 1)), uint64_t(F(f, 2))}});
        const Eigen::Vector3d c = centroid(in, size_t(f));
        side.push_back({c.x() > 0 ? 1. : 0.});
        octant.push_back({double((c.x() > 0) + 2 * (c.y() > 0) + 4 * (c.z() > 0))});
    }
    const auto path = (std::filesystem::temp_directory_path() /
                       ("wmtk_tracking_labels_" + std::to_string(std::random_device{}()) + ".msh"))
                          .string();
    tracking::write_surface_msh(path, in);
    const tracking::SurfaceData reread = tracking::read_surface_msh(path);
    REQUIRE(reread.faces == in.faces);
    REQUIRE(reread.face_fields == in.face_fields);

    const auto h = remesh(path, 0, 0.6, 2);
    std::filesystem::remove(path);
    const SurfaceMap map(h);
    std::string why;
    INFO(why);
    REQUIRE(tracking::matches_input(map, reread, why));

    tracking::MapWarnings warnings;
    const tracking::SurfaceData out = tracking::transfer_fields(map, reread, &warnings);
    CHECK(warnings.total() == 0);
    REQUIRE(out.face_fields.at("side").size() == out.faces.size());
    const auto longest_edge = [](const tracking::SurfaceData& s) {
        double h = 0;
        for (const auto& t : s.faces) {
            for (int k = 0; k < 3; ++k) {
                h = std::max(h, (s.vertices[t[k]] - s.vertices[t[(k + 1) % 3]]).norm());
            }
        }
        return h;
    };
    // The labelled side ends within one input face of x = 0, and an output face reaches at most
    // its longest edge from its centroid.
    const double margin = longest_edge(in) + longest_edge(out);
    size_t far = 0, wrong = 0;
    for (size_t f = 0; f < out.faces.size(); ++f) {
        const Eigen::Vector3d c = centroid(out, f);
        if (std::abs(c.x()) < margin) continue;
        ++far;
        wrong += out.face_fields.at("side")[f][0] != (c.x() > 0 ? 1. : 0.);
    }
    INFO(far << " of " << out.faces.size() << " faces clearly on one side");
    CHECK(far > out.faces.size() / 3);
    CHECK(wrong == 0);
}

namespace {

/// The sphere, labelled per face by the sides of three tilted planes through the centroid. They
/// cut across the sphere's latitude-longitude grid, so the label boundaries zigzag along its
/// edges, with triangles holding two boundary edges at the corners.
tracking::SurfaceData labelled_sphere()
{
    MatrixXd V;
    MatrixXi F;
    wmtk::io::read_triangle_mesh(std::string(WMTK_DATA_DIR) + "/models/sphere.obj", V, F, 0);
    tracking::SurfaceData s;
    for (int i = 0; i < V.rows(); ++i) s.vertices.push_back(V.row(i).transpose());
    for (int f = 0; f < F.rows(); ++f) {
        s.faces.push_back({{uint64_t(F(f, 0)), uint64_t(F(f, 1)), uint64_t(F(f, 2))}});
        const Eigen::Vector3d c =
            (s.vertices[s.faces[f][0]] + s.vertices[s.faces[f][1]] + s.vertices[s.faces[f][2]]) / 3;
        const double x = c.x() + 0.37 * c.y() + 0.21 * c.z();
        const double y = c.y() - 0.29 * c.z() + 0.17 * c.x();
        const double z = c.z() + 0.43 * c.x() - 0.13 * c.y();
        s.face_fields["side"].push_back({x > 0 ? 1. : 0.});
        s.face_fields["octant"].push_back({double((x > 0) + 2 * (y > 0) + 4 * (z > 0))});
    }
    return s;
}

/// Edges between two faces with different values of any field.
std::vector<std::array<size_t, 2>> label_boundaries(const tracking::SurfaceData& s)
{
    std::map<std::array<size_t, 2>, std::vector<size_t>> edge_faces;
    for (size_t f = 0; f < s.faces.size(); ++f) {
        for (int k = 0; k < 3; ++k) {
            size_t a = s.faces[f][k], b = s.faces[f][(k + 1) % 3];
            if (a > b) std::swap(a, b);
            edge_faces[{{a, b}}].push_back(f);
        }
    }
    std::vector<std::array<size_t, 2>> out;
    for (const auto& [e, fs] : edge_faces) {
        if (fs.size() != 2) continue;
        for (const auto& [name, field] : s.face_fields) {
            if (field[fs[0]] != field[fs[1]]) {
                out.push_back(e);
                break;
            }
        }
    }
    return out;
}

} // namespace

TEST_CASE("surface-map-conforming-labels", "[tracking][surfaces]" + release_only)
{
    // With the label boundaries kept as feature curves, every output face lies inside one label
    // region: points anywhere in it map to input faces of one label, the labels hold exactly,
    // and the output's label boundaries are its feature curves.
    const tracking::SurfaceData in = labelled_sphere();
    std::vector<Eigen::Vector3d> verts(in.vertices.begin(), in.vertices.end());
    std::vector<std::array<size_t, 3>> tris;
    for (const auto& f : in.faces) tris.push_back({{size_t(f[0]), size_t(f[1]), size_t(f[2])}});
    const auto features = label_boundaries(in);
    REQUIRE(!features.empty());

    for (const int threads : {0, 4}) {
        INFO("threads " << threads);
        isotropic_remeshing::IsotropicRemeshing m(verts, threads);
        m.create_mesh(verts.size(), tris, {}, true, 0, 0);
        m.set_feature_edges(features);
        const auto rec = m.start_history([&m](size_t v) { return m.vertex_attrs.at(v).pos; });
        for (const auto& e : m.feature_edges()) rec->history().features.push_back({{e[0], e[1]}});
        m.uniform_remeshing(0.6 * m.average_len_valen()[0], 2);
        m.consolidate_mesh();
        m.stop_history();
        const auto& h = rec->history();

        // The history carries the curves exactly as the mesh does.
        history::Replay r(h);
        r.apply_all(h);
        std::set<std::array<uint64_t, 2>> mesh_features;
        for (const auto& e : m.feature_edges()) mesh_features.insert({{e[0], e[1]}});
        CHECK(r.features() == mesh_features);
        CHECK(mesh_features.size() > features.size() / 4);

        const SurfaceMap map(h);
        INFO(
            "build: not a disk " << map.build_warnings().not_a_disk << ", flat "
                                 << map.build_warnings().flat_triangle << ", inverted "
                                 << map.build_warnings().inverted);
        CHECK(map.build_warnings().total() == 0);
        // Collapses along the curves, the ears' among them, each split a triangle virtually:
        // the map stays a bijection, both ways.
        CHECK(map.curve_collapses() > 0);
        size_t trip_warnings = 0;
        CHECK(
            round_trip(map, sample(map.input_face_alive(), 3, 5), true, trip_warnings) <
            kRoundTrip);
        CHECK(trip_warnings == 0);
        CHECK(
            round_trip(map, sample(map.output_face_alive(), 3, 6), false, trip_warnings) <
            kRoundTrip);
        CHECK(trip_warnings == 0);

        // Four points in every output face, mapped to the input.
        std::vector<SurfacePoint> pts;
        std::vector<uint64_t> out_faces;
        for (uint64_t f = 0; f < map.output_face_alive().size(); ++f) {
            if (!map.output_face_alive()[f]) continue;
            out_faces.push_back(f);
            pts.push_back({f, Eigen::Vector3d::Constant(1. / 3)});
            pts.push_back({f, Eigen::Vector3d(0.8, 0.1, 0.1)});
            pts.push_back({f, Eigen::Vector3d(0.1, 0.8, 0.1)});
            pts.push_back({f, Eigen::Vector3d(0.1, 0.1, 0.8)});
        }
        tracking::MapWarnings warnings;
        const auto src = map.to_input(pts, &warnings);
        CHECK(warnings.total() == 0);
        size_t mixed = 0;
        for (size_t i = 0; i < out_faces.size(); ++i) {
            const auto label = [&](size_t k) {
                return in.face_fields.at("octant")[src[4 * i + k].face];
            };
            if (label(1) != label(0) || label(2) != label(0) || label(3) != label(0)) ++mixed;
        }
        CHECK(mixed == 0);

        // The transferred labels change exactly across feature edges.
        const tracking::SurfaceData out = tracking::transfer_fields(map, in);
        std::map<std::array<uint64_t, 2>, std::vector<size_t>> edge_faces;
        for (size_t f = 0; f < out.faces.size(); ++f) {
            for (int k = 0; k < 3; ++k) {
                uint64_t a = out.faces[f][k], b = out.faces[f][(k + 1) % 3];
                if (a > b) std::swap(a, b);
                edge_faces[{{a, b}}].push_back(f);
            }
        }
        size_t label_edges = 0, label_edges_not_feature = 0;
        for (const auto& [e, fs] : edge_faces) {
            if (fs.size() != 2) continue;
            if (out.face_fields.at("octant")[fs[0]] == out.face_fields.at("octant")[fs[1]])
                continue;
            ++label_edges;
            // out numbers vertices by rank, as the consolidated mesh does.
            if (!mesh_features.count(e)) ++label_edges_not_feature;
        }
        CHECK(label_edges > 0);
        CHECK(label_edges_not_feature == 0);

        // No triangle holds both curve edges of a vertex inside a curve -- an "ear", which
        // smoothing along the curve would flatten. Where curves meet, a corner triangle may, and
        // so may a triangle with curves all round, a region of its own.
        std::map<uint64_t, size_t> curve_degree;
        for (const auto& e : mesh_features) {
            ++curve_degree[e[0]];
            ++curve_degree[e[1]];
        }
        size_t ears = 0;
        for (const auto& t : out.faces) {
            for (int k = 0; k < 3; ++k) {
                const uint64_t b = t[k], a = t[(k + 2) % 3], c = t[(k + 1) % 3];
                const auto key = [](uint64_t x, uint64_t y) {
                    return x < y ? std::array<uint64_t, 2>{{x, y}}
                                 : std::array<uint64_t, 2>{{y, x}};
                };
                if (curve_degree[b] == 2 && mesh_features.count(key(a, b)) &&
                    mesh_features.count(key(b, c)) && !mesh_features.count(key(a, c))) {
                    ++ears;
                }
            }
        }
        CHECK(ears == 0);
    }
}

TEST_CASE("surface-map-small-regions-survive", "[tracking][surfaces]")
{
    // Single-triangle label regions -- curves all round, or curves and the open boundary --
    // through a coarsening with the boundary free: the remeshing may not collapse one away (that
    // would merge its curves), so every label is still there, and the map, with boundary
    // vertices collapsing inwards among its edits, has no warning and round-trips.
    MatrixXd V0;
    MatrixXi F0;
    wmtk::io::read_triangle_mesh(std::string(WMTK_DATA_DIR) + "/models/sphere.obj", V0, F0, 0);
    // The sphere less its top cap: an open boundary.
    tracking::SurfaceData in;
    std::map<int, uint64_t> vid;
    for (int f = 0; f < F0.rows(); ++f) {
        double y = 0;
        for (int k = 0; k < 3; ++k) y += V0(F0(f, k), 1) / 3;
        if (y > 0.5) continue;
        std::array<uint64_t, 3> t;
        for (int k = 0; k < 3; ++k) {
            const auto [it, inserted] = vid.emplace(F0(f, k), in.vertices.size());
            if (inserted) in.vertices.push_back(V0.row(F0(f, k)).transpose());
            t[k] = it->second;
        }
        in.faces.push_back(t);
    }
    std::map<std::array<uint64_t, 2>, int> edge_count;
    for (const auto& t : in.faces) {
        for (int k = 0; k < 3; ++k) {
            ++edge_count[{{std::min(t[k], t[(k + 1) % 3]), std::max(t[k], t[(k + 1) % 3])}}];
        }
    }
    // A label of its own for every seventh triangle and for every third one on the boundary.
    auto& label = in.face_fields["label"];
    size_t singles = 0, on_boundary = 0;
    for (size_t f = 0; f < in.faces.size(); ++f) {
        bool boundary = false;
        for (int k = 0; k < 3; ++k) {
            const auto& t = in.faces[f];
            boundary =
                boundary ||
                edge_count[{{std::min(t[k], t[(k + 1) % 3]), std::max(t[k], t[(k + 1) % 3])}}] == 1;
        }
        const bool single = f % 7 == 0 || (boundary && f % 3 == 0);
        label.push_back({single ? double(f + 1) : 0.});
        singles += single;
        on_boundary += single && boundary;
    }
    REQUIRE(on_boundary > 0);
    std::vector<Eigen::Vector3d> verts(in.vertices.begin(), in.vertices.end());
    std::vector<std::array<size_t, 3>> tris;
    for (const auto& f : in.faces) tris.push_back({{size_t(f[0]), size_t(f[1]), size_t(f[2])}});
    const auto features = label_boundaries(in);

    for (const int threads : {0, 4}) {
        INFO("threads " << threads);
        isotropic_remeshing::IsotropicRemeshing m(verts, threads);
        m.create_mesh(verts.size(), tris, {}, false, 0, 0);
        m.set_feature_edges(features);
        const auto rec = m.start_history([&m](size_t v) { return m.vertex_attrs.at(v).pos; });
        for (const auto& e : m.feature_edges()) rec->history().features.push_back({{e[0], e[1]}});
        m.uniform_remeshing(1.5 * m.average_len_valen()[0], 3);
        m.consolidate_mesh();
        m.stop_history();

        const SurfaceMap map(rec->history());
        INFO(
            "build: not a disk " << map.build_warnings().not_a_disk << ", flat "
                                 << map.build_warnings().flat_triangle << ", inverted "
                                 << map.build_warnings().inverted);
        CHECK(map.build_warnings().total() == 0);
        size_t trip_warnings = 0;
        CHECK(
            round_trip(map, sample(map.input_face_alive(), 3, 7), true, trip_warnings) <
            kRoundTrip);
        CHECK(trip_warnings == 0);

        const tracking::SurfaceData out = tracking::transfer_fields(map, in);
        std::set<double> labels_in, labels_out;
        for (const auto& l : label) labels_in.insert(l[0]);
        for (const auto& l : out.face_fields.at("label")) labels_out.insert(l[0]);
        CHECK(labels_out == labels_in);
        CHECK(out.faces.size() < in.faces.size()); // it did coarsen
    }
}

TEST_CASE("surface-map-transfer-uv", "[tracking][surfaces]" + release_only)
{
    // The sphere's own texture coordinates, seams kept as curves: carried through the remeshing,
    // they stay continuous away from the seams, no texture triangle turns over away from the
    // poles, and the texture area is what it was.
    Eigen::MatrixXd V, TC, N;
    Eigen::MatrixXi F, FTC, FN;
    REQUIRE(igl::readOBJ(std::string(WMTK_DATA_DIR) + "/models/sphere.obj", V, TC, N, F, FTC, FN));
    tracking::SurfaceData in;
    for (int i = 0; i < V.rows(); ++i) in.vertices.push_back(V.row(i).transpose());
    auto& uv = in.corner_fields["uv"];
    for (int f = 0; f < F.rows(); ++f) {
        in.faces.push_back({{uint64_t(F(f, 0)), uint64_t(F(f, 1)), uint64_t(F(f, 2))}});
        std::vector<double> c;
        for (int k = 0; k < 3; ++k) c.insert(c.end(), {TC(FTC(f, k), 0), TC(FTC(f, k), 1), 0.});
        uv.push_back(c);
    }
    // Seams: edges whose two faces disagree on the texture coordinates at either end.
    const auto corner = [](const tracking::SurfaceData& s,
                           const std::vector<std::vector<double>>& field,
                           size_t f,
                           uint64_t v) {
        for (int c = 0; c < 3; ++c) {
            if (s.faces[f][c] == v) return Eigen::Vector2d(field[f][3 * c], field[f][3 * c + 1]);
        }
        return Eigen::Vector2d(NAN, NAN);
    };
    const auto edge_faces = [](const tracking::SurfaceData& s) {
        std::map<std::array<uint64_t, 2>, std::vector<size_t>> ef;
        for (size_t f = 0; f < s.faces.size(); ++f) {
            for (int k = 0; k < 3; ++k) {
                uint64_t a = s.faces[f][k], b = s.faces[f][(k + 1) % 3];
                if (a > b) std::swap(a, b);
                ef[{{a, b}}].push_back(f);
            }
        }
        return ef;
    };
    std::vector<std::array<size_t, 2>> seams;
    for (const auto& [e, fs] : edge_faces(in)) {
        if (fs.size() == 2 && (corner(in, uv, fs[0], e[0]) != corner(in, uv, fs[1], e[0]) ||
                               corner(in, uv, fs[0], e[1]) != corner(in, uv, fs[1], e[1]))) {
            seams.push_back({{size_t(e[0]), size_t(e[1])}});
        }
    }
    REQUIRE(!seams.empty());
    const auto signed_area = [](const std::vector<double>& c) {
        return 0.5 * ((c[3] - c[0]) * (c[7] - c[1]) - (c[4] - c[1]) * (c[6] - c[0]));
    };
    const auto orientation = [](const std::vector<double>& c) {
        return wmtk::utils::predicates::orient2d(
            Eigen::Vector2d(c[0], c[1]),
            Eigen::Vector2d(c[3], c[4]),
            Eigen::Vector2d(c[6], c[7]));
    };
    double in_area = 0;
    int in_sign = 0;
    for (const auto& c : uv) {
        in_area += std::abs(signed_area(c));
        in_sign += int(orientation(c));
    }
    // The orientation of the texture; the input has no triangle against it, or flat.
    const auto texture_orientation = in_sign > 0 ? wmtk::utils::predicates::Orientation::POSITIVE
                                                 : wmtk::utils::predicates::Orientation::NEGATIVE;
    for (const auto& c : uv) REQUIRE(orientation(c) == texture_orientation);
    // The texture is singular at the poles -- a pole has a coordinate per triangle, and its first
    // ring is a straight line -- so a triangle reaching that far may come out flat or turned over
    // however good the map is. The caps out to the first rings are left out.
    std::map<uint64_t, std::set<std::pair<double, double>>> coordinates;
    std::map<uint64_t, std::set<uint64_t>> neighbours;
    for (size_t f = 0; f < in.faces.size(); ++f) {
        for (int k = 0; k < 3; ++k) {
            coordinates[in.faces[f][k]].insert({uv[f][3 * k], uv[f][3 * k + 1]});
            neighbours[in.faces[f][k]].insert(in.faces[f].begin(), in.faces[f].end());
        }
    }
    std::vector<std::pair<Eigen::Vector3d, double>> caps;
    for (const auto& [v, cs] : coordinates) {
        if (cs.size() <= 2) continue; // a seam has two
        double radius = 0;
        for (const uint64_t u : neighbours[v]) {
            radius = std::max(radius, (in.vertices[u] - in.vertices[v]).norm());
        }
        caps.push_back({in.vertices[v], radius});
    }
    REQUIRE(caps.size() == 2);
    const auto in_caps = [&caps](const Eigen::Vector3d& p) {
        for (const auto& [centre, radius] : caps) {
            if ((p - centre).norm() <= radius) return true;
        }
        return false;
    };

    std::vector<Eigen::Vector3d> verts(in.vertices.begin(), in.vertices.end());
    std::vector<std::array<size_t, 3>> tris;
    for (const auto& f : in.faces) tris.push_back({{size_t(f[0]), size_t(f[1]), size_t(f[2])}});
    for (const int threads : {0, 4}) {
        INFO("threads " << threads);
        isotropic_remeshing::IsotropicRemeshing m(verts, threads);
        m.create_mesh(verts.size(), tris, {}, true, 0, 0);
        m.set_feature_edges(seams);
        const auto rec = m.start_history([&m](size_t v) { return m.vertex_attrs.at(v).pos; });
        for (const auto& e : m.feature_edges()) rec->history().features.push_back({{e[0], e[1]}});
        m.uniform_remeshing(0.6 * m.average_len_valen()[0], 2);
        m.consolidate_mesh();
        m.stop_history();
        const SurfaceMap map(rec->history());
        CHECK(map.build_warnings().total() == 0);

        tracking::MapWarnings warnings;
        const tracking::SurfaceData out = tracking::transfer_fields(map, in, &warnings);
        CHECK(warnings.total() == 0);
        const auto& ouv = out.corner_fields.at("uv");
        REQUIRE(ouv.size() == out.faces.size());

        std::set<std::array<uint64_t, 2>> features;
        for (const auto& e : m.feature_edges()) features.insert({{e[0], e[1]}});
        double jump = 0; // largest disagreement across an edge that is not a seam
        for (const auto& [e, fs] : edge_faces(out)) {
            if (fs.size() != 2 || features.count(e)) continue;
            for (const uint64_t v : e) {
                jump = std::max(
                    jump,
                    (corner(out, ouv, fs[0], v) - corner(out, ouv, fs[1], v)).norm());
            }
        }
        size_t flipped = 0, flipped_in_caps = 0;
        double out_area = 0;
        for (size_t f = 0; f < ouv.size(); ++f) {
            out_area += std::abs(signed_area(ouv[f]));
            if (orientation(ouv[f]) == texture_orientation) continue;
            bool capped = false;
            for (const uint64_t v : out.faces[f]) capped = capped || in_caps(out.vertices[v]);
            ++(capped ? flipped_in_caps : flipped);
        }
        INFO(
            "uv jump " << jump << ", flipped " << flipped << " of " << ouv.size() << " ("
                       << flipped_in_caps << " more at the poles), area " << out_area << " vs "
                       << in_area);
        CHECK(jump < 1e-5);
        CHECK(std::abs(out_area - in_area) < 1e-2 * in_area);
        // The remesher folds no vertex's star over (IsotropicRemeshing::set_check_inversions), so
        // here no local map has to stretch across a fold, and no texture triangle turns over.
        // Exactly so for the serial run, the same on every platform. Neither is guaranteed,
        // though, and a parallel run, which the schedule orders, samples other histories:
        // - about once in 80 runs, one folded cell. The patch of a collapse -- both endpoints'
        //   stars -- held a face at 94 degrees to its summed normal, where every star was fine;
        //   that collapse removed it.
        // - about once in 40, one texture triangle turned over. A texture interpolated linearly
        //   over a coarse triangle can turn over even where the map is a bijection.
        // One in a hundred of either.
        if (threads == 0) {
            CHECK(map.folded_cells() == 0);
            CHECK(flipped == 0);
        } else {
            size_t cells = 0;
            for (const size_t c : map.cells_by_kind()) cells += c;
            CHECK(100 * map.folded_cells() <= cells);
            CHECK(100 * flipped <= ouv.size());
        }
    }
}

TEST_CASE("surface-map-collapse-removes-a-side", "[tracking][surfaces]")
{
    // A sheet A, B, E and a fin F on the edge (0, 1), which is non-manifold, so A+E, B and F
    // are flattened as three sides. Collapsing 1 into 0 removes B and F whole: their points have
    // no image, while A's land on E.
    history::SurfaceHistory h;
    h.vertices = {
        {0, 0, 0},
        {1, 0, 0},
        {0.5, 1, 0},
        {0.5, -1, 0},
        {0, 0, 0}, // unused
        {0.5, 0, 1},
        {1.5, 1, 0}};
    h.vertex_alive = {1, 1, 1, 1, 0, 1, 1};
    h.faces = {{{0, 1, 2}}, {{1, 0, 3}}, {{0, 1, 5}}, {{2, 1, 6}}}; // A, B, F, E
    h.face_alive = {1, 1, 1, 1};
    h.edits.push_back(
        {history::EditKind::collapse_edge, {1, 0}, {}, {{0, Eigen::Vector3d(0.5, 0, 0)}}});

    const SurfaceMap map(h);
    REQUIRE(map.output_face_alive() == std::vector<uint8_t>{0, 0, 0, 1});
    const auto pts = sample(map.input_face_alive(), 10, 3);
    tracking::MapWarnings warnings;
    const auto there = map.to_output(pts, &warnings);
    size_t lost = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (pts[i].face == 1 || pts[i].face == 2) {
            CHECK(there[i].face >= map.output_faces().size());
            ++lost;
        } else {
            CHECK(there[i].face == 3);
        }
    }
    CHECK(warnings.unlocated == lost);

    // Back from the output, every point lands on the side that survived.
    for (const auto& p : map.to_input(sample(map.output_face_alive(), 10, 4))) {
        CHECK((p.face == 0 || p.face == 3));
    }
}

TEST_CASE("surface-map-boundary-vertex-into-one-inside", "[tracking][surfaces]")
{
    // An open patch's boundary vertex r collapsed into its neighbour k inside: k stands for r on
    // the outline after. With k of three faces -- the triangle (a, b, r) split at k -- the face
    // (a, b, k) survives, and its side (a, b) was there before; splitting it for r's place cut
    // the outline, and the map counted not_a_disk (tetwild on the open bunny, 2026-11). With k of
    // four faces, the control, no such side exists.
    const auto check = [](const std::vector<Eigen::Vector3d>& V,
                          const std::vector<std::array<uint64_t, 3>>& F,
                          const uint64_t r,
                          const uint64_t k) {
        history::SurfaceHistory h;
        h.vertices = V;
        h.vertex_alive.assign(V.size(), 1);
        h.faces = F;
        h.face_alive.assign(F.size(), 1);
        h.edits.push_back({history::EditKind::collapse_edge, {r, k}, {}, {}});
        const SurfaceMap map(h);
        CHECK(map.build_warnings().total() == 0);
        size_t warnings = 0;
        CHECK(round_trip(map, sample(map.input_face_alive(), 10, 5), true, warnings) < kRoundTrip);
        CHECK(warnings == 0);
        CHECK(
            round_trip(map, sample(map.output_face_alive(), 10, 6), false, warnings) < kRoundTrip);
        CHECK(warnings == 0);
    };
    SECTION("survivor of three faces")
    {
        // a, b, r, k
        check(
            {{0, 0, 0}, {1, 0, 0}, {0.5, 1, 0}, {0.5, 0.3, 0}},
            {{{0, 1, 3}}, {{1, 2, 3}}, {{2, 0, 3}}},
            2,
            3);
    }
    SECTION("survivor of four faces")
    {
        // a, r, b, c, k
        check(
            {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0.5, 0.5, 0}},
            {{{0, 1, 4}}, {{1, 2, 4}}, {{2, 3, 4}}, {{3, 0, 4}}},
            1,
            4);
    }
}

TEST_CASE("surface-map-embed-on-a-sliver", "[tracking][surfaces]")
{
    // An input triangle and, embedded on it, three faces, one of them a sliver of aspect 1e5
    // along an edge -- which an insertion leaves behind. Points on the sliver go to the input
    // and come back where they were. Barycentric coordinates on a sliver are ill-conditioned:
    // through the normal equations they came back off by 1e-6, and later steps amplified that.
    const Eigen::Matrix3d R = (Eigen::AngleAxisd(0.7, Eigen::Vector3d(1, 2, 3).normalized()) *
                               Eigen::AngleAxisd(1.3, Eigen::Vector3d::UnitX()))
                                  .toRotationMatrix();
    const Eigen::Vector3d o(0.37, -1.21, 2.9);
    const auto at = [&](double x, double y) {
        return Eigen::Vector3d(o + R * Eigen::Vector3d(x, y, 0));
    };
    history::SurfaceHistory h;
    h.vertices = {at(0, 0), at(1.3, 0), at(0.2, 1.1)};
    h.vertex_alive = {1, 1, 1};
    h.faces = {{{0, 1, 2}}};
    h.face_alive = {1};
    // The sliver (0, 1, 3), vertex 3 a hair above the edge (0, 1); then (0, 3, 2), (3, 1, 2).
    // Each lies on the input face 0.
    history::Edit e{history::EditKind::embed, {0, 1, 3, 0, 3, 2, 3, 1, 2}, {1, 0, 1, 0, 1, 0}, {}};
    for (uint64_t v = 0; v < 3; ++v) e.moves.push_back({v, h.vertices[v]});
    e.moves.push_back({3, at(0.6180339887, 1.37e-5)});
    h.edits.push_back(e);

    const SurfaceMap map(h);
    std::mt19937 rng(11);
    std::uniform_real_distribution<double> u(0.02, 0.98);
    std::vector<SurfacePoint> pts;
    for (int i = 0; i < 200; ++i) {
        double a = u(rng), b = u(rng);
        if (a + b > 1) {
            a = 1 - a;
            b = 1 - b;
        }
        pts.push_back({0, Eigen::Vector3d(1 - a - b, a, b)});
    }
    tracking::MapWarnings to_input_warnings, to_output_warnings;
    const auto there = map.to_input(pts, &to_input_warnings);
    const auto back = map.to_output(there, &to_output_warnings);
    CHECK(to_input_warnings.total() == 0);
    CHECK(to_output_warnings.total() == 0);
    double err = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
        REQUIRE(there[i].face == 0);
        REQUIRE(back[i].face == 0);
        err = std::max(err, (back[i].bary - pts[i].bary).cwiseAbs().maxCoeff());
    }
    CHECK(err < 1e-9);
}

TEST_CASE("surface-map-damaged-history", "[tracking][surfaces]" + release_only)
{
    // A damaged tracking file that still loads -- a byte changed where the format cannot tell --
    // builds a map that may be wrong, but builds it or throws: no crash. The cheapest map does:
    // what is under test is the loading, and a hundred maps with the box scaffold took most of
    // this suite's time in a Windows Debug build, which tries a quarter as many files.
    const auto h = remesh("sphere.obj", 0, 1.5, 2);
    const auto dir = std::filesystem::temp_directory_path() /
                     ("wmtk_tracking_damaged_" + std::to_string(std::random_device{}()));
    std::filesystem::create_directories(dir);
    const auto path = (dir / "history.bin").string();
    h.save(path);
    std::string bytes;
    {
        std::ifstream in(path, std::ios::binary);
        bytes.assign(std::istreambuf_iterator<char>(in), {});
    }
    std::mt19937 rng(2);
    size_t built = 0;
#ifdef NDEBUG
    const int n_damaged = 100;
#else
    const int n_damaged = 25;
#endif
    for (int i = 0; i < n_damaged; ++i) {
        std::string d = bytes;
        d[rng() % d.size()] ^= char(1 + rng() % 255);
        {
            std::ofstream o(path, std::ios::binary | std::ios::trunc);
            o.write(d.data(), std::streamsize(d.size()));
        }
        try {
            const SurfaceMap map(
                history::SurfaceHistory::load(path),
                {tracking::Smoothing::barycentric, tracking::Scaffold::ring});
            map.to_output(sample(map.input_face_alive(), 1, 3));
            map.to_input(sample(map.output_face_alive(), 1, 4));
            ++built;
        } catch (const std::exception&) {
        }
    }
    CHECK(built > 0);
    std::filesystem::remove_all(dir);
}

TEST_CASE("surface-map-points-on-faces-that-are-not-there", "[tracking][surfaces]")
{
    // One triangle, split in two: face 1 exists on the output only. A point given on it, or on
    // any face the input does not have, comes back with no face, not wherever the split's new
    // face 1 would take it.
    history::SurfaceHistory h;
    h.vertices = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    h.vertex_alive = {1, 1, 1};
    h.faces = {{{0, 1, 2}}};
    h.face_alive = {1};
    h.edits.push_back(
        {history::EditKind::split_edge, {0, 1, 3}, {0, 1}, {{3, Eigen::Vector3d(0.5, 0, 0)}}});
    const SurfaceMap map(h);
    REQUIRE(map.output_face_alive() == std::vector<uint8_t>{1, 1});
    const Eigen::Vector3d b(0.2, 0.3, 0.5);

    tracking::MapWarnings warnings;
    const auto there = map.to_output({{0, b}, {1, b}, {7, b}}, &warnings);
    CHECK(there[0].face < 2);
    CHECK(there[1].face >= map.output_faces().size());
    CHECK(there[2].face >= map.output_faces().size());
    CHECK(warnings.unlocated == 2);

    const auto back = map.to_input({{1, b}, {2, b}}, &warnings);
    CHECK(back[0].face == 0);
    CHECK(back[1].face >= map.input_faces().size());
    CHECK(warnings.unlocated == 1);
}

TEST_CASE("surface-map-maps-from-several-threads", "[tracking][surfaces]" + release_only)
{
    // Mapping does not write to the map: threads mapping through one at once each get their own
    // points and their own warnings, those a call alone gets. Every thread's batch has as many
    // points on faces the input does not have as its number, each one unlocated.
    const auto h = remesh("sphere.obj", 0, 0.6, 2);
    const SurfaceMap map(h);
    const auto pts = sample(map.input_face_alive(), 1, 4);
    std::vector<std::vector<SurfacePoint>> batches(8, pts);
    for (size_t t = 0; t < batches.size(); ++t) {
        for (size_t k = 0; k < t; ++k) {
            batches[t].push_back({map.input_faces().size() + k, Eigen::Vector3d::Constant(1. / 3)});
        }
    }
    const auto serial = map.to_output(pts);
    std::vector<std::vector<SurfacePoint>> there(batches.size());
    std::vector<tracking::MapWarnings> warnings(batches.size());
    {
        std::vector<std::thread> threads;
        for (size_t t = 0; t < batches.size(); ++t) {
            threads.emplace_back([&, t] {
                for (int repeat = 0; repeat < 3; ++repeat) {
                    there[t] = map.to_output(batches[t], &warnings[t]);
                }
            });
        }
        for (auto& t : threads) t.join();
    }
    for (size_t t = 0; t < batches.size(); ++t) {
        INFO("thread " << t);
        CHECK(warnings[t].unlocated == t);
        CHECK(warnings[t].total() == t);
        REQUIRE(there[t].size() == pts.size() + t);
        for (size_t i = 0; i < pts.size(); ++i) {
            CHECK(there[t][i].face == serial[i].face);
            CHECK(there[t][i].bary == serial[i].bary);
        }
    }
}

TEST_CASE("surface-map-smoothing", "[tracking][surfaces]")
{
    // A flat hexagonal fan whose centre moves. Smoothing::barycentric, as the paper does: a
    // point keeps its face and barycentric coordinates, and so moves with the centre.
    // Smoothing::flatten, the default: the point stays where it was on the surface, as far as
    // the joint flattening can -- here, the fan being flat, much closer than barycentric.
    history::SurfaceHistory h;
    h.vertices.push_back(Eigen::Vector3d::Zero());
    for (int k = 0; k < 6; ++k) {
        const double a = k * M_PI / 3;
        h.vertices.push_back(Eigen::Vector3d(std::cos(a), std::sin(a), 0));
    }
    h.vertex_alive.assign(7, 1);
    for (uint64_t k = 0; k < 6; ++k) h.faces.push_back({{0, 1 + k, 1 + (k + 1) % 6}});
    h.face_alive.assign(6, 1);
    h.edits.push_back(
        {history::EditKind::move_vertices, {}, {}, {{0, Eigen::Vector3d(0.3, 0.1, 0)}}});

    const auto pts = sample(h.face_alive, 20, 5);
    const auto drift = [&](const SurfaceMap& map, const std::vector<SurfacePoint>& there) {
        double d = 0;
        for (size_t i = 0; i < pts.size(); ++i) {
            REQUIRE(there[i].face < map.output_faces().size());
            d += (position(there[i], map.output_vertices(), map.output_faces()) -
                  position(pts[i], map.input_vertices(), map.input_faces()))
                     .norm();
        }
        return d / double(pts.size());
    };

    const SurfaceMap bary(h, {tracking::Smoothing::barycentric});
    const auto there_b = bary.to_output(pts);
    for (size_t i = 0; i < pts.size(); ++i) {
        CHECK(there_b[i].face == pts[i].face);
        CHECK(there_b[i].bary == pts[i].bary);
    }
    CHECK(bary.kept_moves() == 1);

    const SurfaceMap flat(h); // Smoothing::flatten
    const auto there_f = flat.to_output(pts);
    CHECK(flat.kept_moves() == 0);
    CHECK(drift(flat, there_f) < 0.5 * drift(bary, there_b));

    for (const SurfaceMap* map : {&bary, &flat}) {
        size_t warnings = 0;
        CHECK(round_trip(*map, pts, true, warnings) < kRoundTrip);
        CHECK(warnings == 0);
    }
}

TEST_CASE("surface-map-box-scaffold", "[tracking][surfaces]")
{
    // The region between a polygon and a box around it: every triangle positive, the triangles
    // covering exactly the box minus the polygon, and every polygon edge an edge of exactly one
    // of them. A polygon that crosses itself, or repeats a vertex, is refused.
    using utils::predicates::orient2d;
    using utils::predicates::Orientation;
    const Eigen::Vector2d lo(-3, -3), hi(3.5, 3);
    const auto check = [&](const std::vector<Eigen::Vector2d>& polygon) {
        std::vector<Eigen::Vector2d> corners;
        std::vector<std::array<int, 3>> tris;
        REQUIRE(tracking::box_scaffold(polygon, lo, hi, corners, tris));
        const size_t n = polygon.size();
        const auto at = [&](const int i) {
            return i < int(n) ? polygon[size_t(i)] : corners[size_t(i) - n];
        };
        double area = 0;
        std::map<std::pair<int, int>, int> edges;
        for (const auto& t : tris) {
            CHECK(orient2d(at(t[0]), at(t[1]), at(t[2])) == Orientation::POSITIVE);
            const Eigen::Vector2d a = at(t[1]) - at(t[0]), b = at(t[2]) - at(t[0]);
            area += 0.5 * (a.x() * b.y() - a.y() * b.x());
            for (int k = 0; k < 3; ++k) ++edges[std::minmax(t[k], t[(k + 1) % 3])];
        }
        // The triangulation fills the box of its corners -- the arrangement adds its own, a
        // tenth beyond the points'.
        Eigen::Vector2d clo = corners[0], chi = corners[0];
        for (const auto& c : corners) {
            clo = clo.cwiseMin(c);
            chi = chi.cwiseMax(c);
        }
        const double box = (chi - clo).prod();
        double poly = 0;
        for (size_t i = 0; i < n; ++i) {
            const Eigen::Vector2d& p = polygon[i];
            const Eigen::Vector2d& q = polygon[(i + 1) % n];
            poly += 0.5 * (p.x() * q.y() - p.y() * q.x());
        }
        CHECK(std::abs(area - (box - std::abs(poly))) < 1e-12 * box);
        for (size_t i = 0; i < n; ++i) {
            CHECK(edges[std::minmax(int(i), int((i + 1) % n))] == 1);
        }
    };
    std::vector<Eigen::Vector2d> hexagon, star;
    for (int k = 0; k < 6; ++k)
        hexagon.emplace_back(std::cos(k * M_PI / 3), std::sin(k * M_PI / 3));
    for (int k = 0; k < 10; ++k) {
        const double r = k % 2 ? 0.4 : 1.7;
        star.emplace_back(r * std::cos(k * M_PI / 5 + 0.1), r * std::sin(k * M_PI / 5 + 0.1));
    }
    check(hexagon);
    check(star);
    std::reverse(star.begin(), star.end()); // either orientation
    check(star);

    std::vector<Eigen::Vector2d> corners;
    std::vector<std::array<int, 3>> tris;
    const std::vector<Eigen::Vector2d> bowtie = {{0, 0}, {1, 1}, {1, 0}, {0, 1}};
    CHECK_FALSE(tracking::box_scaffold(bowtie, lo, hi, corners, tris));
    const std::vector<Eigen::Vector2d> repeated = {{0, 0}, {1, 0}, {1, 1}, {1, 0}, {0, 1}};
    CHECK_FALSE(tracking::box_scaffold(repeated, lo, hi, corners, tris));
}

TEST_CASE("surface-map-scaffolds", "[tracking][surfaces]" + release_only)
{
    // Both scaffolds keep every local map a bijection: the map round-trips exactly.
    const auto h = remesh("sphere.obj", 0, 0.6, 2);
    for (const auto scaffold : {tracking::Scaffold::box, tracking::Scaffold::ring}) {
        INFO("scaffold " << int(scaffold));
        const SurfaceMap map(h, {tracking::Smoothing::flatten, scaffold});
        CHECK(map.build_warnings().total() == 0);
        size_t warnings = 0;
        CHECK(round_trip(map, sample(map.input_face_alive(), 3, 1), true, warnings) < kRoundTrip);
        CHECK(warnings == 0);
        CHECK(round_trip(map, sample(map.output_face_alive(), 3, 2), false, warnings) < kRoundTrip);
        CHECK(warnings == 0);
    }
}

TEST_CASE("surface-map-collapse-patch", "[surface_map]" + release_only)
{
    // An octahedron, vertex 4 (the top) collapsed into 2. CollapsePatch::removed_star maps only
    // the faces the collapse changes, the top's four: points on the faces only 2 had -- below the
    // equator, on its side -- keep their face and coordinates. CollapsePatch::both_stars lays out
    // 2's star too, and moves them.
    history::SurfaceHistory h;
    h.vertices = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    h.vertex_alive.assign(6, 1);
    h.faces = {
        {{0, 2, 4}},
        {{2, 1, 4}},
        {{1, 3, 4}},
        {{3, 0, 4}},
        {{2, 0, 5}},
        {{1, 2, 5}},
        {{3, 1, 5}},
        {{0, 3, 5}}};
    h.face_alive.assign(8, 1);
    h.edits.push_back({history::EditKind::collapse_edge, {4, 2}, {}, {}});

    const auto pts = sample(h.face_alive, 20, 7);
    const auto kept_only = [](uint64_t f) { return f == 4 || f == 5; };
    const SurfaceMap star(h, {{}, {}, tracking::CollapsePatch::removed_star});
    const SurfaceMap both(h); // CollapsePatch::both_stars
    const auto there_star = star.to_output(pts), there_both = both.to_output(pts);
    size_t moved_both = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (!kept_only(pts[i].face)) continue;
        CHECK(there_star[i].face == pts[i].face);
        CHECK(there_star[i].bary == pts[i].bary);
        moved_both += there_both[i].face != pts[i].face || there_both[i].bary != pts[i].bary;
    }
    CHECK(moved_both > 0);
    for (const SurfaceMap* map : {&star, &both}) {
        CHECK(map->build_warnings().total() == 0);
        size_t warnings = 0;
        CHECK(round_trip(*map, pts, true, warnings) < kRoundTrip);
        CHECK(warnings == 0);
    }

    // A remeshing, with curves: each collapse maps the removed vertex's star, or both where a
    // curve or boundary vertex went into one off it, and the map is a bijection both ways.
    const tracking::SurfaceData in = labelled_sphere();
    std::vector<Eigen::Vector3d> verts(in.vertices.begin(), in.vertices.end());
    std::vector<std::array<size_t, 3>> tris;
    for (const auto& f : in.faces) tris.push_back({{size_t(f[0]), size_t(f[1]), size_t(f[2])}});
    isotropic_remeshing::IsotropicRemeshing m(verts, 0);
    m.create_mesh(verts.size(), tris, {}, true, 0, 0);
    m.set_feature_edges(label_boundaries(in));
    const auto rec = m.start_history([&m](size_t v) { return m.vertex_attrs.at(v).pos; });
    for (const auto& e : m.feature_edges()) rec->history().features.push_back({{e[0], e[1]}});
    m.uniform_remeshing(0.6 * m.average_len_valen()[0], 2);
    m.consolidate_mesh();
    m.stop_history();
    const SurfaceMap remeshed(rec->history(), {{}, {}, tracking::CollapsePatch::removed_star});
    CHECK(remeshed.build_warnings().total() == 0);
    CHECK(remeshed.curve_collapses() > 0);
    size_t warnings = 0;
    CHECK(
        round_trip(remeshed, sample(remeshed.input_face_alive(), 3, 8), true, warnings) <
        kRoundTrip);
    CHECK(warnings == 0);
    CHECK(
        round_trip(remeshed, sample(remeshed.output_face_alive(), 3, 9), false, warnings) <
        kRoundTrip);
    CHECK(warnings == 0);
}

TEST_CASE("surface-map-point-on-a-split-edge-sums-to-one", "[tracking][surfaces]")
{
    // A point on an edge that a split_edge splits lands by the split's rule, whose weights sum
    // to t0 or t1: it comes back scaled to sum 1, and maps back to where it started.
    history::SurfaceHistory h;
    h.vertices = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    h.vertex_alive = {1, 1, 1};
    h.faces = {{{0, 1, 2}}};
    h.face_alive = {1};
    h.edits.push_back(
        {history::EditKind::split_edge, {0, 1, 3}, {0, 1}, {{3, Eigen::Vector3d(0.5, 0, 0)}}});
    const SurfaceMap map(h);
    for (const Eigen::Vector3d b : {Eigen::Vector3d(0.3, 0.7, 0), Eigen::Vector3d(0.2, 0.3, 0.5)}) {
        const auto there = map.to_output({{0, b}});
        const double sum = (there[0].bary + there[0].lo).sum();
        INFO(
            "forward bary " << b.transpose() << " -> face " << there[0].face << " bary "
                            << there[0].bary.transpose() << " sum " << sum);
        CHECK(std::abs(sum - 1) < 1e-12);
        const auto back = map.to_input(there);
        INFO("back -> face " << back[0].face << " bary " << back[0].bary.transpose());
        CHECK(std::abs((back[0].bary + back[0].lo).sum() - 1) < 1e-12);
        CHECK((back[0].bary - b).norm() < 1e-12);
    }
}

TEST_CASE("surface-map-triple-junction-collapse-continuity", "[tracking][surfaces]")
{
    // Three sheets meet along three seam curves at a triple junction (vertex 0), which collapses
    // along one seam curve into a regular curve vertex (vertex 1, continuing to vertex 2). Sheet 1
    // does not contain edge (0, 1) and maps 0 -> 1; sheets 2 and 3 contain (0, 1) and must also
    // map 0 -> 1 (sliding 1 onto (1, 2) at the same canonical ratio) so the shared seams (0, 3),
    // (0, 4), and (0, 1)-(1, 2) remain continuous across all three sheets.
    history::SurfaceHistory h;
    h.vertices = {
        {0, 0, 0}, // 0: triple junction (removed)
        {1, 0, 0}, // 1: regular curve vertex on seam 23 (kept)
        {2, 0, 0}, // 2: next curve vertex on seam 23 (slide_other)
        {0, 1, 0}, // 3: on seam 12
        {0, 0, 1}, // 4: on seam 13
        {0, 1, 1}, // 5: sheet 1 corner
        {1, 1, 0}, // 6: sheet 2 corner above 1
        {2, 1, 0}, // 7: sheet 2 corner above 2
        {1, 0, 1}, // 8: sheet 3 corner above 1
        {2, 0, 1}, // 9: sheet 3 corner above 2
    };
    h.vertex_alive.assign(h.vertices.size(), 1);
    h.faces = {
        // Sheet 1 (x = 0): touches seams (0, 3) and (0, 4), not (0, 1)
        {{0, 3, 4}}, // 0
        {{3, 5, 4}}, // 1
        // Sheet 2 (z = 0): touches seams (0, 3) and (0, 1)-(1, 2)
        {{0, 1, 3}}, // 2
        {{1, 6, 3}}, // 3
        {{1, 2, 6}}, // 4
        {{2, 7, 6}}, // 5
        // Sheet 3 (y = 0): touches seams (0, 4) and (0, 1)-(1, 2)
        {{0, 4, 1}}, // 6
        {{1, 4, 8}}, // 7
        {{1, 8, 2}}, // 8
        {{2, 8, 9}}, // 9
    };
    h.face_alive.assign(h.faces.size(), 1);
    h.features = {{{0, 3}}, {{0, 4}}, {{0, 1}}, {{1, 2}}};
    h.edits.push_back({history::EditKind::collapse_edge, {0, 1}, {}, {}});

    for (const auto patch :
         {tracking::CollapsePatch::removed_star, tracking::CollapsePatch::both_stars}) {
        const SurfaceMap map(h, {{}, {}, patch});
        CHECK(map.build_warnings().total() == 0);
        // Sample points along all three seams from both incident sheets and verify exact 3D match.
        for (const double s : {0.0, 0.25, 0.5, 0.75, 1.0}) {
            // Seam (0, 3): face 0 = (0, 3, 4) vs face 2 = (0, 1, 3)
            const auto out12 = map.to_output(
                {{0, Eigen::Vector3d(1.0 - s, s, 0.0)}, {2, Eigen::Vector3d(1.0 - s, 0.0, s)}});
            const Eigen::Vector3d p1 =
                position(out12[0], map.output_vertices(), map.output_faces());
            const Eigen::Vector3d p2 =
                position(out12[1], map.output_vertices(), map.output_faces());
            CHECK((p1 - p2).norm() < 1e-13);

            // Seam (0, 4): face 0 = (0, 3, 4) vs face 6 = (0, 4, 1)
            const auto out13 = map.to_output(
                {{0, Eigen::Vector3d(1.0 - s, 0.0, s)}, {6, Eigen::Vector3d(1.0 - s, s, 0.0)}});
            const Eigen::Vector3d q1 =
                position(out13[0], map.output_vertices(), map.output_faces());
            const Eigen::Vector3d q3 =
                position(out13[1], map.output_vertices(), map.output_faces());
            CHECK((q1 - q3).norm() < 1e-13);

            // Seam (0, 1): face 2 = (0, 1, 3) vs face 6 = (0, 4, 1)
            const auto out23 = map.to_output(
                {{2, Eigen::Vector3d(1.0 - s, s, 0.0)}, {6, Eigen::Vector3d(1.0 - s, 0.0, s)}});
            const Eigen::Vector3d r2 =
                position(out23[0], map.output_vertices(), map.output_faces());
            const Eigen::Vector3d r3 =
                position(out23[1], map.output_vertices(), map.output_faces());
            CHECK((r2 - r3).norm() < 1e-13);

            // Seam (1, 2): face 4 = (1, 2, 6) vs face 8 = (1, 8, 2)
            const auto out23b = map.to_output(
                {{4, Eigen::Vector3d(1.0 - s, s, 0.0)}, {8, Eigen::Vector3d(1.0 - s, 0.0, s)}});
            const Eigen::Vector3d u2 =
                position(out23b[0], map.output_vertices(), map.output_faces());
            const Eigen::Vector3d u3 =
                position(out23b[1], map.output_vertices(), map.output_faces());
            CHECK((u2 - u3).norm() < 1e-13);
        }
        size_t warnings = 0;
        CHECK(round_trip(map, sample(map.input_face_alive(), 10, 11), true, warnings) < kRoundTrip);
        CHECK(warnings == 0);
        CHECK(
            round_trip(map, sample(map.output_face_alive(), 10, 12), false, warnings) < kRoundTrip);
        CHECK(warnings == 0);
    }
}

TEST_CASE("surface-map-embed-after-a-split", "[tracking][surfaces]")
{
    // A split, then an embed. A point the split maps keeps coordinates that sum to t0 or t1, not
    // 1, until the end of the map: the embed has to place it by them scaled to 1. Unscaled, it
    // was placed at that sum times where it is, from the origin, then clamped onto the nearest
    // face -- 0.4 m off on the offsetting pyramid (2026-12).
    history::SurfaceHistory h;
    h.vertices = {{1, 1, 1}, {3, 1, 1}, {1, 3, 1}};
    h.vertex_alive = {1, 1, 1};
    h.faces = {{{0, 1, 2}}};
    h.face_alive = {1};
    h.edits.push_back(
        {history::EditKind::split_edge, {0, 1, 3}, {0, 1}, {{3, Eigen::Vector3d(2, 1, 1)}}});
    // One face again, on both halves.
    history::Edit e{history::EditKind::embed, {0, 1, 2}, {2, 0, 1}, {}};
    for (uint64_t v = 0; v < 3; ++v) e.moves.push_back({v, h.vertices[v]});
    h.edits.push_back(e);

    const SurfaceMap map(h);
    CHECK(map.build_warnings().total() == 0);
    for (const Eigen::Vector3d b :
         {Eigen::Vector3d(0.3, 0.7, 0),
          Eigen::Vector3d(0.8, 0.2, 0),
          Eigen::Vector3d(0.2, 0.3, 0.5),
          Eigen::Vector3d(0.1, 0.6, 0.3)}) {
        tracking::MapWarnings w;
        const SurfacePoint p{0, b};
        const auto there = map.to_output({p}, &w);
        CHECK(w.total() == 0);
        REQUIRE(there[0].face == 0);
        const Eigen::Vector3d x = position(p, map.input_vertices(), map.input_faces());
        const Eigen::Vector3d y = position(there[0], map.output_vertices(), map.output_faces());
        INFO("bary " << b.transpose() << " -> " << there[0].bary.transpose());
        CHECK((x - y).norm() < 1e-12);
    }
}

TEST_CASE("surface-map-misoriented-patch", "[tracking][surfaces]")
{
    // A bumpy grid, smoothed, swapped and collapsed inside: once with its faces oriented, once
    // with some of them turned over, as tetwild leaves its tracked surface where coincident
    // inputs face opposite ways (the offsetting pyramid, 2026-12). Each patch is oriented before
    // it is flattened, so the two map alike; the second's patches were not disks, relabelled
    // (not_a_disk), and their points jumped by up to an edge.
    const auto grid = [](const std::set<size_t>& turned) {
        history::SurfaceHistory h;
        for (int j = 0; j < 4; ++j) {
            for (int i = 0; i < 4; ++i) {
                h.vertices.push_back({double(i), double(j), 0.1 * std::sin(1.3 * i + 0.7 * j)});
            }
        }
        h.vertex_alive.assign(h.vertices.size(), 1);
        for (int j = 0; j < 3; ++j) {
            for (int i = 0; i < 3; ++i) {
                const uint64_t a = uint64_t(i + 4 * j), b = a + 1, c = a + 5, d = a + 4;
                h.faces.push_back({{a, b, c}});
                h.faces.push_back({{a, c, d}});
            }
        }
        for (const size_t f : turned) std::swap(h.faces[f][0], h.faces[f][1]);
        h.face_alive.assign(h.faces.size(), 1);
        // Vertex 5 moves; the edge (5, 10) between faces 8 (5, 6, 10) and 9 (5, 10, 9) becomes
        // (6, 9); 10 collapses into 9. All inside.
        h.edits.push_back(
            {history::EditKind::move_vertices, {}, {}, {{5, Eigen::Vector3d(1.2, 1.1, 0.05)}}});
        h.edits.push_back({history::EditKind::swap_edge, {5, 10, 9, 6}, {8, 9}, {}});
        h.edits.push_back({history::EditKind::collapse_edge, {10, 9}, {}, {}});
        return h;
    };
    const std::set<size_t> turned = {3, 8, 15};
    const SurfaceMap oriented(grid({})), misoriented(grid(turned));
    CHECK(oriented.build_warnings().total() == 0);
    CHECK(misoriented.build_warnings().total() == 0);

    // The same points, in each map's own corner order, land at the same place.
    const auto pts = sample(oriented.input_face_alive(), 10, 21);
    std::vector<SurfacePoint> pts_turned = pts;
    for (auto& p : pts_turned) {
        if (turned.count(p.face)) std::swap(p.bary[0], p.bary[1]);
    }
    tracking::MapWarnings w;
    const auto a = oriented.to_output(pts, &w);
    CHECK(w.total() == 0);
    const auto b = misoriented.to_output(pts_turned, &w);
    CHECK(w.total() == 0);
    double err = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
        const Eigen::Vector3d x =
            position(a[i], oriented.output_vertices(), oriented.output_faces());
        const Eigen::Vector3d y =
            position(b[i], misoriented.output_vertices(), misoriented.output_faces());
        err = std::max(err, (x - y).norm());
    }
    CHECK(err < 1e-9);

    size_t warnings = 0;
    CHECK(
        round_trip(misoriented, sample(misoriented.input_face_alive(), 10, 22), true, warnings) <
        kRoundTrip);
    CHECK(warnings == 0);
    CHECK(
        round_trip(misoriented, sample(misoriented.output_face_alive(), 10, 23), false, warnings) <
        kRoundTrip);
    CHECK(warnings == 0);
}

TEST_CASE("surface-map-curve-vertex-collapsed-off-the-curve", "[tracking][surfaces]")
{
    // Four half-sheets meet along the curve 0 - 1 - 2 (on the x axis). Vertex 1 collapses into
    // 4, inside the sheet y > 0: 4 takes its place on the curve, on every sheet. The sheets
    // without 4 used to keep their layouts, so their points rode along with the vertex, by up to
    // the 0.4 from 1 to 4 (the offsetting pyramid, 2026-12); the curve now slides instead, its
    // points keeping their places along it, alike on all four sheets.
    history::SurfaceHistory h;
    h.vertices = {
        {0, 0, 0}, // 0: curve
        {1, 0, 0}, // 1: curve, removed
        {2, 0, 0}, // 2: curve
        // y > 0, z = 0: 4 inside
        {0, 0.5, 0},
        {1.3, 0.25, 0}, // 4: kept
        {2, 0.5, 0},
        {0, 1, 0},
        {1, 1, 0},
        {2, 1, 0},
        // y < 0, z = 0
        {0, -1, 0},
        {1, -1, 0},
        {2, -1, 0},
        // z > 0, y = 0
        {0, 0, 1},
        {1, 0, 1},
        {2, 0, 1},
        // z < 0, y = 0
        {0, 0, -1},
        {1, 0, -1},
        {2, 0, -1},
    };
    h.vertex_alive.assign(h.vertices.size(), 1);
    h.faces = {
        // y > 0
        {{0, 1, 4}}, // 0
        {{0, 4, 3}},
        {{1, 2, 5}}, // 2
        {{1, 5, 4}},
        {{3, 4, 7}},
        {{3, 7, 6}},
        {{4, 5, 8}},
        {{4, 8, 7}},
        // y < 0
        {{1, 0, 9}}, // 8
        {{1, 9, 10}},
        {{2, 1, 10}}, // 10
        {{2, 10, 11}},
        // z > 0
        {{0, 1, 13}}, // 12
        {{0, 13, 12}},
        {{1, 2, 14}}, // 14
        {{1, 14, 13}},
        // z < 0
        {{1, 0, 15}}, // 16
        {{1, 15, 16}},
        {{2, 1, 16}}, // 18
        {{2, 16, 17}},
    };
    h.face_alive.assign(h.faces.size(), 1);
    h.edits.push_back({history::EditKind::collapse_edge, {1, 4}, {}, {}});

    const SurfaceMap map(h);
    CHECK(map.build_warnings().total() == 0);
    const auto& V = map.output_vertices();
    const auto& F = map.output_faces();
    const auto at = [&](const SurfacePoint& p) {
        tracking::MapWarnings w;
        const auto there = map.to_output({p}, &w);
        CHECK(w.total() == 0);
        return position(there[0], V, F);
    };
    // The faces of each sheet on the edges (0, 1) and (1, 2), and the coordinates of a point s of
    // the way along the edge in each.
    const std::array<std::pair<uint64_t, bool>, 4> on_01 = {
        {{0, true}, {8, false}, {12, true}, {16, false}}};
    const std::array<std::pair<uint64_t, bool>, 4> on_12 = {
        {{2, true}, {10, false}, {14, true}, {18, false}}};
    const auto along = [](const double s, const bool forward) {
        return forward ? Eigen::Vector3d(1 - s, s, 0) : Eigen::Vector3d(s, 1 - s, 0);
    };
    // Every sheet takes a point of the curve to the same place.
    for (const double s : {0.0, 0.2, 0.5, 0.8, 1.0}) {
        for (const auto* faces : {&on_01, &on_12}) {
            const Eigen::Vector3d x = at({(*faces)[0].first, along(s, (*faces)[0].second)});
            for (const auto& [f, forward] : *faces) {
                CHECK((at({f, along(s, forward)}) - x).norm() < 1e-12);
            }
        }
    }
    // Vertex 1, half way along the curve, goes half way along it after: on (0, 4), at its share
    // of the curve's length -- not to 4.
    const Eigen::Vector3d k = h.vertices[4], c0 = h.vertices[0], c2 = h.vertices[2];
    const double l0 = (k - c0).norm(), l1 = (c2 - k).norm();
    const Eigen::Vector3d half = c0 + (0.5 * (l0 + l1) / l0) * (k - c0);
    for (const auto& [f, forward] : on_01) {
        CHECK((at({f, along(1, forward)}) - half).norm() < 1e-12);
    }
    // The sheets without 4 move by about as much as the curve does near 1 (0.2), not as 1 does.
    double moved = 0;
    for (const SurfacePoint& p : sample(map.input_face_alive(), 10, 31)) {
        if (p.face < 8) continue;
        moved =
            std::max(moved, (at(p) - position(p, map.input_vertices(), map.input_faces())).norm());
    }
    CHECK(moved < 0.25);

    size_t warnings = 0;
    CHECK(round_trip(map, sample(map.input_face_alive(), 10, 32), true, warnings) < kRoundTrip);
    CHECK(warnings == 0);
    CHECK(round_trip(map, sample(map.output_face_alive(), 10, 33), false, warnings) < kRoundTrip);
    CHECK(warnings == 0);
}

namespace {

/// A surface history that starts at the triangles `faces`.
history::SurfaceHistory start_at(
    const std::vector<Eigen::Vector3d>& vertices,
    const std::vector<std::array<uint64_t, 3>>& faces)
{
    history::SurfaceHistory h;
    h.vertices = vertices;
    h.vertex_alive.assign(vertices.size(), 1);
    h.faces = faces;
    h.face_alive.assign(faces.size(), 1);
    return h;
}

/// The largest distance between a point and where the map sends it, over points on every face of
/// the input (to the output) or the output (to the input); infinite if one is lost.
double largest_offset(const SurfaceMap& map, const bool on_input)
{
    const auto& V = on_input ? map.input_vertices() : map.output_vertices();
    const auto& F = on_input ? map.input_faces() : map.output_faces();
    const auto& alive = on_input ? map.input_face_alive() : map.output_face_alive();
    const auto& W = on_input ? map.output_vertices() : map.input_vertices();
    const auto& G = on_input ? map.output_faces() : map.input_faces();
    std::mt19937 rng(11);
    std::uniform_real_distribution<double> u(0, 1);
    std::vector<SurfacePoint> pts;
    for (uint64_t f = 0; f < F.size(); ++f) {
        if (!alive[f]) continue;
        for (int i = 0; i < 200; ++i) {
            const Eigen::Vector3d b(u(rng), u(rng), u(rng));
            pts.push_back({f, b / b.sum()});
        }
    }
    const auto there = on_input ? map.to_output(pts) : map.to_input(pts);
    double worst = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
        if (there[i].face == history::kNoVertex) return std::numeric_limits<double>::infinity();
        worst = std::max(worst, (position(there[i], W, G) - position(pts[i], V, F)).norm());
    }
    return worst;
}

tracking::SurfaceMapOptions nearest_anchors()
{
    tracking::SurfaceMapOptions options;
    options.anchors = tracking::CurveAnchors::nearest;
    return options;
}

} // namespace

TEST_CASE("surface-map-anchors-seam-slides-along-an-overlap", "[tracking][surfaces]")
{
    // Two sheets over [0, 10] x [0, 1], 0.01 apart at most, that cross along the seam at x = 5,
    // and the seam's two vertices collapse into those at x = 8: within any envelope wider than
    // 0.01, as the operations allow. The sides of the seam, each flattened on its own, stretch by
    // the 3 the seam moved. Nearest keeps every point where it is, up to the gap.
    using P = Eigen::Vector3d;
    history::SurfaceHistory h = start_at(
        {P(0, 0, 0),
         P(0, 1, 0),
         P(5, 0, 0),
         P(5, 1, 0),
         P(8, 0, 0),
         P(8, 1, 0),
         P(10, 0, 0),
         P(10, 1, 0),
         P(0, 0, -0.01),
         P(0, 1, -0.01),
         P(10, 0, 0.01),
         P(10, 1, 0.01)},
        {{{0, 2, 1}},
         {{2, 3, 1}},
         {{2, 4, 3}},
         {{4, 5, 3}},
         {{4, 6, 5}},
         {{6, 7, 5}},
         {{8, 2, 9}},
         {{2, 3, 9}},
         {{2, 10, 3}},
         {{10, 11, 3}}});
    h.edits.push_back({history::EditKind::collapse_edge, {2, 4}, {}, {}});
    h.edits.push_back({history::EditKind::collapse_edge, {3, 5}, {}, {}});
    CHECK(largest_offset(SurfaceMap(h), false) > 1);
    const SurfaceMap map(h, nearest_anchors());
    CHECK(map.nearest_steps() == 2);
    CHECK(largest_offset(map, true) < 0.03);
    CHECK(largest_offset(map, false) < 0.03);
    // A curve is mapped by the local maps, the image of a segment being connected: one that crosses
    // the seam on the first sheet still does, unbroken, where the seam is now.
    const tracking::SurfaceCurve crossing = {
        {1, {Eigen::Vector3d(0.2, 0.2, 0.6), Eigen::Vector3d(0.5, 0.5, 0)}},
        {2, {Eigen::Vector3d(0.5, 0, 0.5), Eigen::Vector3d(0.1, 0.8, 0.1)}}};
    tracking::MapWarnings w;
    const auto image = map.curves_to_output({crossing}, &w);
    CHECK(w.total() == 0);
    REQUIRE(image.size() == 1);
    CHECK(image[0].size() == 1);
}

TEST_CASE("surface-map-anchors-merged-sheet-keeps-its-points", "[tracking][surfaces]")
{
    // Two triangles on one edge, 0.01 apart at their third corners, which a collapse makes one:
    // two sheets that lie on each other and merge. The points of the one that goes have no image
    // by default, though the other is right there; nearest puts them on it. A third triangle
    // that ends up alone above them goes altogether, with nothing left around the vertex it
    // collapses into: its points go to the surface under it.
    using P = Eigen::Vector3d;
    history::SurfaceHistory h = start_at(
        {P(0, 0, 0),
         P(0, 1, 0),
         P(1, 0.5, 0.01),
         P(1, 0.5, 0),
         P(0.2, 0.4, 0.02),
         P(0.2, 0.6, 0.02),
         P(0.6, 0.5, 0.02)},
        {{{0, 2, 1}}, {{0, 3, 1}}, {{4, 6, 5}}});
    h.edits.push_back({history::EditKind::collapse_edge, {2, 3}, {}, {}});
    h.edits.push_back({history::EditKind::collapse_edge, {4, 5}, {}, {}});
    const SurfaceMap plain(h);
    CHECK(plain.build_warnings().merged_faces == 1);
    const auto lost = [&plain](const uint64_t f) {
        const auto q = plain.to_output({{f, Eigen::Vector3d::Constant(1. / 3)}})[0];
        return q.face == history::kNoVertex;
    };
    CHECK(lost(0) != lost(1)); // the one of the two that goes
    CHECK(lost(2));
    for (const auto patch :
         {tracking::CollapsePatch::both_stars, tracking::CollapsePatch::removed_star}) {
        auto options = nearest_anchors();
        options.collapse_patch = patch;
        const SurfaceMap map(h, options);
        CHECK(map.nearest_steps() == 2);
        CHECK(largest_offset(map, true) < 0.025);
        CHECK(largest_offset(map, false) < 0.025);
    }
}

TEST_CASE("surface-map-anchors-collapse-to-the-middle-of-a-boundary-edge", "[tracking][surfaces]")
{
    // A flat strip whose boundary vertices 1 = (2, 0) and 2 = (6, 0) collapse to the middle of
    // their edge, as shortest_edge_collapse does. Nothing moves in space, and with nearest no
    // point does: the survivor slides along the boundary, a step of its own, and patches that are
    // flat are laid out as they are. One to one, so certified.
    using P = Eigen::Vector3d;
    history::SurfaceHistory h = start_at(
        {P(0, 0, 0), P(2, 0, 0), P(6, 0, 0), P(8, 0, 0), P(8, 3, 0), P(4, 3, 0), P(0, 3, 0)},
        {{{0, 1, 6}}, {{1, 5, 6}}, {{1, 2, 5}}, {{2, 4, 5}}, {{2, 3, 4}}});
    h.edits.push_back(
        {history::EditKind::collapse_edge, {1, 2}, {}, {{2, Eigen::Vector3d(4, 0, 0)}}});
    for (const auto patch :
         {tracking::CollapsePatch::both_stars, tracking::CollapsePatch::removed_star}) {
        auto options = nearest_anchors();
        options.collapse_patch = patch;
        const SurfaceMap map(h, options);
        CHECK(map.output_vertices()[2] == P(4, 0, 0));
        CHECK(map.nearest_steps() == 0);
        CHECK(map.build_warnings().total() == 0);
        CHECK(largest_offset(map, true) < 1e-12);
        CHECK(largest_offset(map, false) < 1e-12);
        tracking::MapWarnings warnings;
        const SurfacePoint p{2, Eigen::Vector3d(0.2, 0.3, 0.5)};
        const auto back = map.to_input(map.to_output({p}, &warnings), &warnings)[0];
        CHECK(warnings.total() == 0);
        CHECK(back.face == p.face);
        CHECK((back.bary - p.bary).norm() < 1e-12);
    }
}

TEST_CASE("surface-map-anchors-remeshing", "[tracking][surfaces]" + release_only)
{
    // A closed surface with no curves on it, remeshed: nothing for nearest to do but the few
    // patches that fold over, so nothing is lost, and the points stay closer to where they were
    // than a flattening leaves them.
    const history::SurfaceHistory h = remesh("sphere.obj", 0, 0.6, 2);
    const SurfaceMap plain(h), map(h, nearest_anchors());
    CHECK(20 * map.nearest_steps() <= h.edits.size());
    for (const bool on_input : {true, false}) {
        CHECK(largest_offset(map, on_input) <= 1.1 * largest_offset(plain, on_input));
    }
}

TEST_CASE("surface-map-collapse-that-moves-its-survivor-along-a-curve", "[tracking][surfaces]")
{
    // Vertices 1 = (2, 0) and 2 = (6, 0) of a curve collapse to the middle of their edge, as
    // shortest_edge_collapse, tetwild's simplification and isotropic_remeshing place them. The
    // sheets are flat and stay where they are, so every point can stay where it is too. The
    // survivor used to be the same corner of the patch before and after, and the points beside it
    // rode along by up to the 2 it moved.
    const auto strips = [](const std::vector<Eigen::Vector3d>& away) {
        history::SurfaceHistory h;
        h.vertices = {{0, 0, 0}, {2, 0, 0}, {6, 0, 0}, {8, 0, 0}}; // the curve
        for (const Eigen::Vector3d& d : away) {
            const uint64_t a = h.vertices.size(), b = a + 1, c = a + 2;
            const Eigen::Vector3d x(4, 0, 0);
            h.vertices.insert(h.vertices.end(), {2 * x + d, x + d, d});
            h.faces.insert(
                h.faces.end(),
                {{{0, 1, c}}, {{1, b, c}}, {{1, 2, b}}, {{2, a, b}}, {{2, 3, a}}});
        }
        h.vertex_alive.assign(h.vertices.size(), 1);
        h.face_alive.assign(h.faces.size(), 1);
        h.edits.push_back(
            {history::EditKind::collapse_edge, {1, 2}, {}, {{2, Eigen::Vector3d(4, 0, 0)}}});
        return h;
    };
    const auto check = [&](const history::SurfaceHistory& h,
                           const tracking::CollapsePatch patch,
                           const tracking::Smoothing smoothing) {
        tracking::SurfaceMapOptions options;
        options.collapse_patch = patch;
        options.smoothing = smoothing;
        const SurfaceMap map(h, options);
        CHECK(map.build_warnings().total() == 0);
        CHECK(map.output_vertices()[2] == Eigen::Vector3d(4, 0, 0));
        CHECK(map.cells_by_kind()[size_t(history::EditKind::collapse_edge)] == 1);
        CHECK(map.cells_by_kind()[size_t(history::EditKind::move_vertices)] == 0);
        for (const bool forward : {true, false}) {
            const auto& V = forward ? map.input_vertices() : map.output_vertices();
            const auto& F = forward ? map.input_faces() : map.output_faces();
            const auto& VV = forward ? map.output_vertices() : map.input_vertices();
            const auto& FF = forward ? map.output_faces() : map.input_faces();
            const auto& alive = forward ? map.input_face_alive() : map.output_face_alive();
            size_t warnings = 0;
            const auto pts = sample(alive, 200, 7);
            CHECK(round_trip(map, pts, forward, warnings) < kRoundTrip);
            CHECK(warnings == 0);
            const auto there = forward ? map.to_output(pts) : map.to_input(pts);
            double worst = 0;
            for (size_t i = 0; i < pts.size(); ++i) {
                const Eigen::Vector3d d = position(there[i], VV, FF) - position(pts[i], V, F);
                worst = std::max(worst, d.norm());
            }
            CAPTURE(int(patch), int(smoothing), forward);
            CHECK(worst < 0.05);
        }
        // A point of the curve goes to one place, whichever sheet it is taken on.
        for (const double s : {0.0, 0.25, 0.5, 0.9, 1.0}) {
            for (const auto& [k, i] : {std::pair<uint64_t, int>{0, 0}, {2, 0}, {4, 0}}) {
                Eigen::Vector3d b = Eigen::Vector3d::Zero();
                b[i] = 1 - s;
                b[i + 1] = s;
                std::vector<SurfacePoint> on;
                for (uint64_t f = k; f < h.faces.size(); f += 5) on.push_back({f, b});
                const auto there = map.to_output(on);
                const Eigen::Vector3d x =
                    position(there[0], map.output_vertices(), map.output_faces());
                for (const SurfacePoint& p : there) {
                    CHECK(
                        (position(p, map.output_vertices(), map.output_faces()) - x).norm() <
                        1e-12);
                }
            }
        }
    };
    // A boundary; a fold of two sheets held as a feature curve; three sheets that meet.
    history::SurfaceHistory feature = strips({{0, 3, 0}, {0, 0, 3}});
    feature.features = {{{0, 1}}, {{1, 2}}, {{2, 3}}};
    const std::array<history::SurfaceHistory, 3> all = {
        {strips({{0, 3, 0}}), feature, strips({{0, 3, 0}, {0, 0, 3}, {0, -3, 0}})}};
    for (const auto& h : all) {
        for (const auto patch :
             {tracking::CollapsePatch::both_stars, tracking::CollapsePatch::removed_star}) {
            for (const auto smoothing :
                 {tracking::Smoothing::flatten, tracking::Smoothing::barycentric}) {
                check(h, patch, smoothing);
            }
        }
    }
}
