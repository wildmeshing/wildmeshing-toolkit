#include <jse/jse.h>
#include <math.h>
#include <spdlog/sinks/ostream_sink.h>
#include <wmtk/TetMesh.h>
#include <wmtk/TriMesh.h>
#include <wmtk/components/topological_offset/TopoOffsetTetMesh.h>
#include <wmtk/components/topological_offset/TopoOffsetTriMesh.h>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <numeric>
#include <queue>
#include <set>
#include <sstream>
#include <topological_offset_spec.hpp>
#include <tuple>
#include <wmtk/Types.hpp>
#include <wmtk/components/simwild/expression_parser/Parser.hpp>
#include <wmtk/components/simwild/read_image_msh.hpp>
#include <wmtk/components/topological_offset/Growth2d.hpp>
#include <wmtk/components/topological_offset/Growth3d.hpp>
#include <wmtk/components/topological_offset/SimplicialComplexBVH.hpp>
#include <wmtk/components/topological_offset/output_conversion.hpp>
#include <wmtk/components/topological_offset/topological_offset.hpp>
#include <wmtk/io/mesh_io.hpp>
#include <wmtk/simplex/Simplex.hpp>
#include <wmtk/utils/io.hpp>

// Cases too slow for the Debug CI jobs, Windows Debug above all: Release builds only.
#ifdef NDEBUG
const std::string release_only = "";
#else
const std::string release_only = "[.]";
#endif

using namespace wmtk;
using namespace components::topological_offset;
using namespace components::simwild::expression_parser;

namespace {
MeshData rod_grid();

/// Select `selection` as the one offset, as topological_offset.cpp parses an entry's selection:
/// into the entry the json gave (its output tags and distance kept), or into one added for a
/// Parameters built by hand, which offsets at the run's target_distance with no output tag; and
/// parse protected_tags beside it. Either dimension's mesh.
template <typename Mesh>
void select_offset(Mesh& mesh, const std::string& selection)
{
    auto& offsets = mesh.m_offset_params.offsets;
    if (offsets.empty()) offsets.emplace_back();
    offsets[0].selection = selection;
    offsets[0].expression = parse(selection, mesh.m_tag_name_to_id);
    mesh.m_offset_params.parse_protected_tags(mesh.m_tag_name_to_id);
}
} // namespace


// used for checking attribute propagation. values are arbitrary
const int V0_LABEL = 10;
const int V1_LABEL = 11;
const int V2_LABEL = 12;
const int V3_LABEL = 13;
const int E0_LABEL = 20;
const int E1_LABEL = 21;
const int E2_LABEL = 22;
const int E3_LABEL = 23;
const int E4_LABEL = 24;
const int E5_LABEL = 25;
const int F0_LABEL = 30;
const int F1_LABEL = 31;
const int F2_LABEL = 32;
const int F3_LABEL = 33;
const int T0_LABEL = 40;
const std::set<std::string> T0_TAGS = {{"c"}};
const std::set<std::string> F0_TAGS = {{"c"}};
const std::set<std::string> F1_TAGS = {{"b"}};


TEST_CASE("edge_split_3d", "[split_op][3d]")
{
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(4, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1;
    Eigen::MatrixXi T(1, 4);
    T << 0, 1, 2, 3;

    // set tet tags
    MatrixSi Tags(1, 3);
    std::vector<std::string> tag_names = {"a", "b", "c"};
    for (int i = 0; i < tag_names.size(); i++) {
        bool exists = false;
        for (const std::string& tag : T0_TAGS) {
            if (tag == tag_names[i]) {
                exists = true;
            }
        }
        Tags.coeffRef(0, i) = exists ? 1 : 0;
    }

    Parameters param;
    // param.offset_selection = parse("tag_0 & tag_1");
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);

    // give every component unique tag combo
    mesh.m_vertex_extra[0].label = V0_LABEL;
    mesh.m_vertex_extra[1].label = V1_LABEL;
    mesh.m_vertex_extra[2].label = V2_LABEL;
    mesh.m_vertex_extra[3].label = V3_LABEL;
    mesh.m_edge_attribute[0].label = E0_LABEL;
    mesh.m_edge_attribute[1].label = E1_LABEL;
    mesh.m_edge_attribute[2].label = E2_LABEL;
    mesh.m_edge_attribute[3].label = E3_LABEL;
    mesh.m_edge_attribute[4].label = E4_LABEL;
    mesh.m_edge_attribute[5].label = E5_LABEL;
    mesh.m_face_extra[0].label = F0_LABEL;
    mesh.m_face_extra[1].label = F1_LABEL;
    mesh.m_face_extra[2].label = F2_LABEL;
    mesh.m_face_extra[3].label = F3_LABEL;
    mesh.m_tet_attribute[0].label = T0_LABEL;

    // split edge
    TetMesh::Tuple e = mesh.tuple_from_edge({{1, 2}});
    std::vector<TetMesh::Tuple> garbage;
    mesh.split_edge(e, garbage);

    // // ensure proper propagation of attributes
    // vertex
    REQUIRE(mesh.m_vertex_extra[0].label == V0_LABEL);
    REQUIRE(mesh.m_vertex_extra[1].label == V1_LABEL);
    REQUIRE(mesh.m_vertex_extra[2].label == V2_LABEL);
    REQUIRE(mesh.m_vertex_extra[3].label == V3_LABEL);
    REQUIRE(mesh.m_vertex_extra[4].label == E1_LABEL);

    // edges
    std::array<std::array<size_t, 3>, 9> edges = {
        {// {v0id, v1id, correct label}
         {{0, 1, E0_LABEL}},
         {{0, 2, E2_LABEL}},
         {{0, 3, E3_LABEL}},
         {{0, 4, F0_LABEL}},
         {{1, 3, E4_LABEL}},
         {{1, 4, E1_LABEL}},
         {{2, 3, E5_LABEL}},
         {{2, 4, E1_LABEL}},
         {{3, 4, F3_LABEL}}}};
    for (int i = 0; i < 9; i++) {
        size_t v0 = edges[i][0];
        size_t v1 = edges[i][1];
        int correct_label = edges[i][2];
        int actual_label = mesh.m_edge_attribute[mesh.tuple_from_edge({{v0, v1}}).eid(mesh)].label;
        REQUIRE(actual_label == correct_label);
    }

    // faces
    std::array<std::array<size_t, 4>, 7> faces = {
        {{{0, 1, 3, F2_LABEL}},
         {{0, 1, 4, F0_LABEL}},
         {{0, 2, 3, F1_LABEL}},
         {{0, 2, 4, F0_LABEL}},
         {{0, 3, 4, T0_LABEL}},
         {{1, 3, 4, F3_LABEL}},
         {{2, 3, 4, F3_LABEL}}}};
    for (int i = 0; i < 7; i++) {
        size_t v0 = faces[i][0];
        size_t v1 = faces[i][1];
        size_t v2 = faces[i][2];
        int correct_label = faces[i][3];
        int actual_label =
            mesh.m_face_extra[std::get<1>(mesh.tuple_from_face({{v0, v1, v2}}))].label;
        REQUIRE(correct_label == actual_label);
    }

    // tets
    for (int i = 0; i < 2; i++) {
        REQUIRE(mesh.m_tet_attribute[i].label == T0_LABEL);

        // convert tags to string for check
        std::set<std::string> tags;
        for (const size_t tag_int : mesh.m_tet_attribute[i].tag) {
            tags.insert(mesh.m_tag_id_to_name[tag_int]);
        }
        REQUIRE(tags == T0_TAGS);
    }
}


TEST_CASE("held_faces_and_their_envelopes", "[3d][envelope]")
{
    // Two tets sharing a face, one tagged a and one tagged b: the shared face is the a/b
    // boundary, every outer face a domain-wall face. Only the shared face is tracked: the wall
    // never is, the box rule holding it, as in tetwild and simwild (until 2026-11-05 it was
    // tracked, and face_is_held() exempted it). The HELD faces are every tracked face but the
    // offset surface, in the loop as in a TetWild pass, read live off the cells -- every tracked
    // surface held, as in tetwild and simwild (2026-11-04; until then the loop held the input
    // complex's boundary alone). A held face is held to the envelopes of its labels, here the
    // tags of the two regions it bounds.
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(5, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 1;
    Eigen::MatrixXi T(2, 4);
    T << 0, 1, 2, 3, 4, 1, 2, 3;

    MatrixSi Tags(2, 2);
    Tags.coeffRef(0, 0) = 1; // tet 0 -> a
    Tags.coeffRef(1, 1) = 1; // tet 1 -> b
    std::vector<std::string> tag_names = {"a", "b"};

    Parameters param;
    param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);

    const auto face = [&](size_t a, size_t b, size_t c) {
        return std::get<0>(mesh.tuple_from_face({{a, b, c}}));
    };
    const auto envelope_of = [&](size_t a, size_t b, size_t c) {
        return mesh.surface_envelope_for_face(
            {{a, b, c}},
            mesh.m_face_attribute[face(a, b, c).fid(mesh)]);
    };
    for (const auto& f : mesh.get_faces()) {
        REQUIRE(
            mesh.m_face_attribute[f.fid(mesh)].m_is_surface_fs ==
            f.switch_tetrahedron(mesh).has_value());
    }

    // In the loop, no input complex: the a/b boundary is a region boundary off the input
    // complex, and held all the same, to its labels' envelopes.
    REQUIRE(!mesh.m_tetwild_pass);
    REQUIRE(mesh.m_tet_attribute[0].label == 0);
    REQUIRE(mesh.m_tet_attribute[1].label == 0);
    REQUIRE(mesh.face_is_held(face(1, 2, 3)));
    mesh.build_envelopes();
    const auto loop_env = mesh.m_envelope;
    REQUIRE(loop_env != nullptr);
    const Eigen::Vector3d on_shared = (V.row(1) + V.row(2) + V.row(3)).transpose() / 3.;
    const auto shared_env = envelope_of(1, 2, 3);
    REQUIRE(shared_env != nullptr);
    REQUIRE(!shared_env->is_outside(on_shared));
    REQUIRE(shared_env->is_outside(Eigen::Vector3d(0.2, 0.2, 0.2)));
    // The shared face is on both tags, so held to the intersection of their envelopes, which the
    // containment audit must read through its members: it once asked the composite itself.
    REQUIRE(dynamic_cast<const wmtk::IntersectionEnvelope*>(shared_env.get()) != nullptr);
    const auto& shared_attr = mesh.m_face_attribute[face(1, 2, 3).fid(mesh)];
    REQUIRE(!mesh.surface_triangle_is_outside(1, 2, 3, shared_attr));
    REQUIRE_NOTHROW(mesh.audit_surface_containment("loop"));
    for (size_t v = 1; v < 4; ++v) REQUIRE(mesh.vertex_is_held(v));
    REQUIRE(!mesh.vertex_is_held(0)); // on wall faces only, none tracked
    REQUIRE(!mesh.vertex_is_held(4));
    REQUIRE(!mesh.m_envelope->is_outside(on_shared));
    REQUIRE(mesh.m_envelope->is_outside(Eigen::Vector3d(V.row(0).transpose())));
    // A corner pushed 10 eps off the face's plane takes the face out of its envelope, so the
    // loop's operations and smoother refuse the move; until 2026-11-04 they took it.
    const Eigen::Vector3d p1 = V.row(1).transpose();
    mesh.set_vertex_position(1, p1 + 1e-2 * Eigen::Vector3d(1., 1., 1.).normalized());
    REQUIRE(mesh.surface_triangle_is_outside(1, 2, 3, shared_attr));
    mesh.set_vertex_position(1, p1);
    REQUIRE(!mesh.surface_triangle_is_outside(1, 2, 3, shared_attr));

    // A TetWild pass holds the same faces in the same envelopes: build_final_envelopes() adds
    // only the offset surface's own (none here), and m_envelope stays the loop's.
    mesh.build_final_envelopes();
    mesh.m_tetwild_pass = true;
    REQUIRE(mesh.face_is_held(face(1, 2, 3)));
    REQUIRE(mesh.m_envelope == loop_env);
    REQUIRE(envelope_of(1, 2, 3) == shared_env);
    REQUIRE_NOTHROW(mesh.audit_surface_containment("final pass"));
    mesh.m_tetwild_pass = false;

    // ... and with tet 0 the input complex, the shared face is its boundary: held as before.
    mesh.m_tet_attribute[0].label = 1;
    REQUIRE(mesh.face_is_held(face(1, 2, 3)));
}


TEST_CASE("growth-front-does-not-close-on-the-wall", "[3d][growth]")
{
    // O lies along the wall z = 0 as a bar whose cross-section here is one triangle (a, b, w), with
    // b and w on the wall. The collapse a -> b leaves (b, w) of it, one edge: Growth's remeshing
    // refuses it, for which the link condition has to see the wall.
    const size_t a = 0, b = 1, w = 2;
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(6, 3);
    V << 0, 0, 0.5, 0, 1, 0, 0, -1, 0, 1, 0, 0, -1, 0, 0, 0, 0, 2;
    Eigen::MatrixXi T(6, 4); // two tets of O, then four around a
    T << 0, 2, 1, 3, 0, 1, 2, 4, 0, 1, 5, 3, 0, 2, 3, 5, 0, 1, 4, 5, 0, 2, 5, 4;
    Parameters param;
    param.t_ops_grow = true;
    param.box_min = Vector3d(-1, -1, 0);
    param.box_max = Vector3d(1, 1, 2);
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env;
    MatrixXi F_env;
    mesh.init_from_image(V, T, MatrixSi(6, 1), V_env, F_env, {"a"});
    for (size_t t = 0; t < 2; ++t) mesh.m_tet_attribute[t].label = 2;
    mesh.close_labels({0, 1});
    mesh.label_offset_boundary();
    mesh.m_tetwild_pass = true;
    mesh.init_vertex_order();
    CHECK(mesh.vertex_is_on_surface(a));
    CHECK(mesh.face_is_on_surface(std::get<1>(mesh.tuple_from_face({{b, w, 3}}))));
    CHECK_FALSE(mesh.substructure_link_condition(mesh.tuple_from_edge({{a, b}})));
}

TEST_CASE("held_and_front_face_keeps_its_envelope", "[3d][envelope]")
{
    // A HELD face that is also FRONT: held_faces_and_their_envelopes' two tets, tet 0 the band and
    // tet 1 not, so their shared face -- the a/b boundary -- is a face of the offset surface too,
    // as where the front lies along a held sphere. It keeps its region class
    // (label_offset_boundary(), with label growth and without) and stays held, to the envelopes of
    // its labels, as 2D holds a region edge the front lies along (surface_envelope_for_edge()).
    // Until this change 3D held such a face by nothing, its class unread, and a corner pushed off
    // went unrefused. MEASURED then (t100033_out 0.5, two held spheres, one thread): 75 of 145 such
    // sphere faces more than envelope_size from the sphere as loaded at turn 12.
    const bool growth = GENERATE(true, false);
    INFO((growth ? "label growth" : "no label growth"));
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(5, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 1;
    Eigen::MatrixXi T(2, 4);
    T << 0, 1, 2, 3, 4, 1, 2, 3;
    MatrixSi Tags(2, 2);
    Tags.coeffRef(0, 0) = 1; // tet 0 -> a
    Tags.coeffRef(1, 1) = 1; // tet 1 -> b
    std::vector<std::string> tag_names = {"a", "b"};
    Parameters param;
    param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
    param.label_growth = growth;
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);
    mesh.build_envelopes();
    const auto f = std::get<0>(mesh.tuple_from_face({{1, 2, 3}}));
    const size_t fid = f.fid(mesh);
    const auto envelope_of = [&]() {
        return mesh.surface_envelope_for_face({{1, 2, 3}}, mesh.m_face_attribute[fid]);
    };
    const auto held_env = envelope_of();
    REQUIRE(held_env != nullptr);

    // What the construction leaves where the band ends on the a/b boundary.
    mesh.m_tet_attribute[0].label = 2;
    mesh.m_face_extra[fid].label = 2;
    mesh.label_offset_boundary();
    REQUIRE(mesh.face_is_offset_surface_live(f));
    CHECK(mesh.face_is_region(fid));
    CHECK(mesh.face_is_held(f));
    CHECK(envelope_of() == held_env);
    for (size_t v = 1; v < 4; ++v) CHECK(mesh.vertex_is_held(v));
    const auto& attr = mesh.m_face_attribute[fid];
    CHECK(!mesh.surface_triangle_is_outside(1, 2, 3, attr));
    // A corner pushed 10 eps off the face's plane takes it out of its envelope: the loop's
    // operations and smoother refuse the move.
    const Eigen::Vector3d p1 = V.row(1).transpose();
    mesh.set_vertex_position(1, p1 + 1e-2 * Eigen::Vector3d(1., 1., 1.).normalized());
    CHECK(mesh.surface_triangle_is_outside(1, 2, 3, attr));
    mesh.set_vertex_position(1, p1);
}


namespace {
/// A Kuhn grid of the unit cube, n cells a side, six positive tets a cell, each tet tagged
/// region(i, j, k) of its cell in an n_tags-column tag matrix.
struct KuhnGrid
{
    Eigen::Matrix<double, Eigen::Dynamic, 3> V;
    Eigen::MatrixXi T;
    MatrixSi Tags;
    int n = 0;
    size_t vid(int i, int j, int k) const { return size_t((k * (n + 1) + j) * (n + 1) + i); }
};
KuhnGrid kuhn_grid(const int n, const int n_tags, const std::function<int(int, int, int)>& region)
{
    KuhnGrid g;
    g.n = n;
    g.V.resize((n + 1) * (n + 1) * (n + 1), 3);
    for (int k = 0; k <= n; ++k)
        for (int j = 0; j <= n; ++j)
            for (int i = 0; i <= n; ++i)
                g.V.row(g.vid(i, j, k)) << double(i) / n, double(j) / n, double(k) / n;
    std::vector<std::array<int, 4>> tets;
    std::vector<Eigen::Triplet<int>> tags;
    for (int k = 0; k < n; ++k) {
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                std::array<int, 3> axes = {{0, 1, 2}};
                do {
                    std::array<int, 3> c = {{i, j, k}};
                    std::array<int, 4> t;
                    t[0] = int(g.vid(c[0], c[1], c[2]));
                    for (int s = 0; s < 3; ++s) {
                        ++c[axes[s]];
                        t[s + 1] = int(g.vid(c[0], c[1], c[2]));
                    }
                    const Eigen::Vector3d a = g.V.row(t[0]), b = g.V.row(t[1]), p = g.V.row(t[2]),
                                          q = g.V.row(t[3]);
                    if ((b - a).cross(p - a).dot(q - a) < 0) std::swap(t[2], t[3]);
                    tags.emplace_back(int(tets.size()), region(i, j, k), 1);
                    tets.push_back(t);
                } while (std::next_permutation(axes.begin(), axes.end()));
            }
        }
    }
    g.T.resize(tets.size(), 4);
    for (size_t r = 0; r < tets.size(); ++r)
        g.T.row(Eigen::Index(r)) << tets[r][0], tets[r][1], tets[r][2], tets[r][3];
    g.Tags.resize(Eigen::Index(tets.size()), n_tags);
    g.Tags.setFromTriplets(tags.begin(), tags.end());
    return g;
}

/// Every held face of `mesh` inside its envelope, asked at its vertices' exact positions.
bool held_faces_inside(const TopoOffsetTetMesh& mesh)
{
    for (const auto& f : mesh.get_faces()) {
        const size_t fid = f.fid(mesh);
        const auto& attr = mesh.m_face_attribute[fid];
        if (!attr.m_is_surface_fs) continue;
        const auto v = mesh.get_face_vids(f);
        if (mesh.surface_triangle_is_outside(v[0], v[1], v[2], attr)) return false;
    }
    return true;
}
} // namespace

TEST_CASE(
    "zero-width-split-keeps-the-exact-midpoint-on-a-slanted-face",
    "[3d][envelope][zero_width]")
{
    // Two tets sharing the face (A, B, C) on the plane x + y + z = 1, tagged a and b, so the face
    // is held; (A, B) is the longest edge of both, which the optimizer's split asks (its
    // longest-edge order). The double midpoint of A and B is off the plane (its x is not a double,
    // the sum 2^-54 above 1): at width eps the split keeps it, at width zero it keeps the exact
    // midpoint, un-rounded, and the rounding sweep leaves it so (count_kept_exact()). The march's
    // split (Midpoint, place_split_vertex_at()) and the optimizer's (the shared engine's midpoint).
    const bool zero_width = GENERATE(true, false);
    const bool optimization = GENERATE(true, false);
    INFO(
        (zero_width ? "width zero" : "width eps") << (optimization ? ", optimization" : ", march"));
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(5, 3);
    V << 0.375, 0, 0.0625, // O
        1 - std::ldexp(1., -53), std::ldexp(1., -53), 0, // A
        0.25, 0.25, 0.5, // B
        0.5, 0.25, 0.25, // C
        0.75, 0.375, 0.4375; // X
    Eigen::MatrixXi T(2, 4);
    T << 0, 1, 2, 3, 4, 1, 2, 3;
    for (int t = 0; t < 2; ++t) {
        const Eigen::Vector3d a = V.row(T(t, 0)), b = V.row(T(t, 1)), c = V.row(T(t, 2)),
                              d = V.row(T(t, 3));
        if ((b - a).cross(c - a).dot(d - a) < 0) std::swap(T(t, 2), T(t, 3));
    }
    MatrixSi Tags(2, 2);
    Tags.coeffRef(0, 0) = 1;
    Tags.coeffRef(1, 1) = 1;
    Parameters param;
    param.envelope_size = 1e-3;
    param.zero_width_envelope = zero_width;
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, {"a", "b"});
    mesh.build_envelopes();
    REQUIRE(mesh.m_envelope != nullptr);
    REQUIRE(mesh.m_envelope->zero_width == zero_width);
    const auto& VA = mesh.m_vertex_attribute;
    // The premise: the double midpoint is not the midpoint, and only width zero sees it off.
    const Eigen::Vector3d mid_d = (VA[1].m_posf + VA[2].m_posf) / 2;
    const Vector3r mid = (VA[1].pos() + VA[2].pos()) / Rational(2);
    REQUIRE((to_rational(mid_d) != mid));
    REQUIRE(mesh.m_envelope->is_outside(mid_d) == zero_width);

    if (optimization) mesh.m_edge_split_mode = TopoOffsetTetMesh::EdgeSplitMode::Optimization;
    std::vector<TetMesh::Tuple> garbage;
    REQUIRE(mesh.split_edge(mesh.tuple_from_edge({{1, 2}}), garbage));
    const size_t v = mesh.vert_capacity() - 1;
    CHECK(VA[v].m_is_rounded == !zero_width);
    if (zero_width) CHECK((VA[v].pos() == mid));
    CHECK(held_faces_inside(mesh));
    mesh.round_all_vertices();
    CHECK(mesh.count_kept_exact() == (zero_width ? 1 : 0));
    CHECK(mesh.count_unrounded() == (zero_width ? 1 : 0));
}

TEST_CASE("zero-width-collapse-across-a-ridge", "[3d][envelope][zero_width]")
{
    // A 4x4x4 Kuhn grid, region a the cells x, y < 1/2: the held a/b boundary is the planes
    // x = 1/2 and y = 1/2, meeting at the ridge x = y = 1/2. r = (1/2, 1/2, 1/2) is on the ridge,
    // v on the plane x = 1/2 at 2^-20 from r, inside eps. r collapsing into v moves r's faces on
    // y = 1/2 off that plane by 2^-20: width eps takes it, width zero refuses it. v collapsing
    // into r keeps every face on its plane: width zero takes it.
    const int n = 4;
    const KuhnGrid g =
        kuhn_grid(n, 2, [&](int i, int j, int) { return 2 * i < n && 2 * j < n ? 0 : 1; });
    const size_t r = g.vid(2, 2, 2), v = g.vid(2, 1, 2);
    // The mesh keeps a reference to its parameters: the caller owns them.
    const auto build = [&](Parameters& param, const bool zero_width) {
        param.envelope_size = 1e-3;
        param.zero_width_envelope = zero_width;
        auto mesh = std::make_unique<TopoOffsetTetMesh>(param, 0);
        MatrixXd V_env_dummy;
        MatrixXi F_env_dummy;
        mesh->init_from_image(g.V, g.T, g.Tags, V_env_dummy, F_env_dummy, {"a", "b"});
        mesh->build_envelopes();
        mesh->set_vertex_position(v, Eigen::Vector3d(0.5, 0.5 - std::ldexp(1., -20), 0.5));
        REQUIRE(held_faces_inside(*mesh)); // v is still on x = 1/2
        return mesh;
    };
    const auto collapse = [](TopoOffsetTetMesh& m, const size_t from, const size_t to) {
        TetMesh::Tuple t = m.tuple_from_edge({{from, to}});
        if (t.vid(m) != from) t = t.switch_vertex(m);
        REQUIRE(t.vid(m) == from);
        std::vector<TetMesh::Tuple> new_tets;
        return m.collapse_edge(t, new_tets);
    };
    {
        Parameters param;
        auto mesh = build(param, false);
        CHECK(collapse(*mesh, r, v)); // the premise: only the width refuses it
    }
    {
        Parameters param;
        auto mesh = build(param, true);
        CHECK(!collapse(*mesh, r, v));
        CHECK(held_faces_inside(*mesh));
        CHECK(collapse(*mesh, v, r));
        CHECK(held_faces_inside(*mesh));
    }
}

TEST_CASE("zero-width-smoothing-slides-on-the-plane", "[3d][envelope][zero_width]")
{
    // The ridge grid of zero-width-collapse-across-a-ridge; v on the plane x = 1/2, pushed off
    // its ring's centre within the plane. Smoothing at width zero moves it, and only within the
    // plane: x stays exactly 1/2 and every held face stays on the input.
    const int n = 4;
    const KuhnGrid g =
        kuhn_grid(n, 2, [&](int i, int j, int) { return 2 * i < n && 2 * j < n ? 0 : 1; });
    const size_t v = g.vid(2, 1, 2);
    Parameters param;
    param.envelope_size = 1e-3;
    param.zero_width_envelope = true;
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(g.V, g.T, g.Tags, V_env_dummy, F_env_dummy, {"a", "b"});
    mesh.build_envelopes();
    const Eigen::Vector3d p0(0.5, 0.3, 0.55);
    mesh.set_vertex_position(v, p0);
    REQUIRE(held_faces_inside(mesh));
    REQUIRE(mesh.smooth_vertex(mesh.tuple_from_vertex(v)));
    const auto& va = mesh.m_vertex_attribute[v];
    CHECK(va.m_posf != p0);
    CHECK(va.m_is_rounded);
    CHECK(va.m_posf[0] == 0.5);
    CHECK(held_faces_inside(mesh));
}

namespace {
/// An n x n grid of the unit square, two triangles a square, each tagged region(i, j) of its
/// square; a mesh of it at width zero or eps, built on the caller's parameters (the mesh keeps a
/// reference to them).
std::unique_ptr<TopoOffsetTriMesh>
ridge_grid_2d(Parameters& param, const int n, const bool zero_width)
{
    const auto vid = [n](int i, int j) { return j * (n + 1) + i; };
    Eigen::MatrixXd V((n + 1) * (n + 1), 2);
    for (int j = 0; j <= n; ++j)
        for (int i = 0; i <= n; ++i) V.row(vid(i, j)) << double(i) / n, double(j) / n;
    Eigen::MatrixXi F(2 * n * n, 3);
    MatrixSi Tags(2 * n * n, 2);
    for (int j = 0, f = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const int tag = 2 * i < n && 2 * j < n ? 0 : 1;
            F.row(f) << vid(i, j), vid(i + 1, j), vid(i + 1, j + 1);
            Tags.coeffRef(f++, tag) = 1;
            F.row(f) << vid(i, j), vid(i + 1, j + 1), vid(i, j + 1);
            Tags.coeffRef(f++, tag) = 1;
        }
    }
    param.envelope_size = 1e-3;
    param.box_min = Eigen::Vector2d(0., 0.);
    param.box_max = Eigen::Vector2d(1., 1.);
    param.zero_width_envelope = zero_width;
    auto mesh = std::make_unique<TopoOffsetTriMesh>(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi E_env_dummy;
    mesh->init_from_image(V, F, Tags, V_env_dummy, E_env_dummy, {"a", "b"});
    return mesh;
}

/// Every held segment of `mesh` inside its envelope, asked at its vertices' exact positions.
bool held_segments_inside(const TopoOffsetTriMesh& mesh)
{
    for (const auto& e : mesh.get_edges()) {
        const auto& attr = mesh.m_edge_attribute[e.eid(mesh)];
        if (!attr.m_is_surface_fs) continue;
        const size_t a = e.vid(mesh), b = e.switch_vertex(mesh).vid(mesh);
        if (mesh.surface_segment_is_outside(a, b, attr)) return false;
    }
    return true;
}
} // namespace

TEST_CASE("zero-width-collapse-across-a-corner-2d", "[2d][envelope][zero_width]")
{
    // The 2D twin of zero-width-collapse-across-a-ridge. A 4 x 4 grid, region a the squares
    // x, y < 1/2: the held a/b boundary is the segments x = 1/2 and y = 1/2, meeting at the
    // corner r = (1/2, 1/2); v on x = 1/2 at 2^-20 from r, inside eps. r collapsing into v moves
    // r's segment on y = 1/2 off that line by 2^-20: width eps takes it, width zero refuses it.
    // v collapsing into r keeps every segment on its line: width zero takes it.
    const int n = 4;
    const size_t r = 2 * (n + 1) + 2, v = 1 * (n + 1) + 2;
    const auto collapse = [](TopoOffsetTriMesh& m, const size_t from, const size_t to) {
        TriMesh::Tuple t = std::get<0>(m.tuple_from_edge({{from, to}}));
        if (t.vid(m) != from) t = t.switch_vertex(m);
        REQUIRE(t.vid(m) == from);
        std::vector<TriMesh::Tuple> new_tris;
        return m.collapse_edge(t, new_tris);
    };
    for (const bool zero_width : {false, true}) {
        INFO((zero_width ? "width zero" : "width eps"));
        Parameters param;
        auto mesh = ridge_grid_2d(param, n, zero_width);
        REQUIRE(mesh->m_vertex_attribute[r].m_posf == Eigen::Vector2d(0.5, 0.5));
        mesh->set_vertex_position(v, Eigen::Vector2d(0.5, 0.5 - std::ldexp(1., -20)));
        REQUIRE(held_segments_inside(*mesh)); // v is still on x = 1/2
        if (!zero_width) {
            CHECK(collapse(*mesh, r, v)); // the premise: only the width refuses it
            continue;
        }
        CHECK(!collapse(*mesh, r, v));
        CHECK(held_segments_inside(*mesh));
        CHECK(collapse(*mesh, v, r));
        CHECK(held_segments_inside(*mesh));
    }
}

TEST_CASE("zero-width-smoothing-slides-on-the-line-2d", "[2d][envelope][zero_width]")
{
    // The 2D twin of zero-width-smoothing-slides-on-the-plane: v on the segment x = 1/2 of the
    // corner grid, pushed off its ring's centre along it. Smoothing at width zero moves it, and
    // only along the line: x stays exactly 1/2 and every held segment stays on the input.
    const int n = 4;
    const size_t v = 1 * (n + 1) + 2;
    Parameters param;
    auto mesh = ridge_grid_2d(param, n, true);
    const Eigen::Vector2d p0(0.5, 0.3);
    mesh->set_vertex_position(v, p0);
    REQUIRE(held_segments_inside(*mesh));
    REQUIRE(mesh->smooth_vertex(mesh->tuple_from_vertex(v)));
    const auto& va = mesh->m_vertex_attribute[v];
    CHECK(va.m_posf != p0);
    CHECK(va.m_is_rounded);
    CHECK(va.m_posf[0] == 0.5);
    CHECK(held_segments_inside(*mesh));
}

TEST_CASE(
    "zero-width-split-keeps-the-exact-midpoint-on-a-slanted-segment-2d",
    "[2d][envelope][zero_width]")
{
    // The 2D twin of zero-width-split-keeps-the-exact-midpoint-on-a-slanted-face, both splits. The
    // unit square cut by its diagonal x + y = 1 into a (below) and b (above), the diagonal through
    // c1 = (1, 0), B, A, c3 = (0, 1): the diagonal is held. The double midpoint of A and B is off
    // the diagonal (its x is not a double, the sum 2^-54 below 1): at width eps the split keeps
    // it, at width zero it keeps the exact midpoint, un-rounded, and the rounding sweep leaves it
    // so (count_kept_exact()).
    const bool zero_width = GENERATE(true, false);
    const bool optimization = GENERATE(true, false);
    INFO(
        (zero_width ? "width zero" : "width eps") << (optimization ? ", optimization" : ", march"));
    Eigen::MatrixXd V(6, 2);
    V << 0, 0, // c0
        1, 0, // c1
        1, 1, // c2
        0, 1, // c3
        0.5 + std::ldexp(1., -53), 0.5 - std::ldexp(1., -53), // A
        0.75, 0.25; // B
    Eigen::MatrixXi F(6, 3);
    F << 0, 1, 5, 0, 5, 4, 0, 4, 3, // a
        1, 2, 5, 5, 2, 4, 4, 2, 3; // b
    for (int f = 0; f < 6; ++f) {
        const Eigen::Vector2d a = V.row(F(f, 0)), b = V.row(F(f, 1)), c = V.row(F(f, 2));
        const Eigen::Vector2d u = b - a, w = c - a;
        if (u[0] * w[1] - u[1] * w[0] < 0) std::swap(F(f, 1), F(f, 2));
    }
    MatrixSi Tags(6, 2);
    for (int f = 0; f < 6; ++f) Tags.coeffRef(f, f < 3 ? 0 : 1) = 1;
    Parameters param;
    param.envelope_size = 1e-3;
    param.box_min = Eigen::Vector2d(0., 0.);
    param.box_max = Eigen::Vector2d(1., 1.);
    param.zero_width_envelope = zero_width;
    TopoOffsetTriMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi E_env_dummy;
    mesh.init_from_image(V, F, Tags, V_env_dummy, E_env_dummy, {"a", "b"});
    REQUIRE(mesh.m_envelope != nullptr);
    REQUIRE(mesh.m_envelope->zero_width == zero_width);
    const auto& VA = mesh.m_vertex_attribute;
    // The premise: the double midpoint is not the midpoint, and only width zero sees it off.
    const Eigen::Vector2d mid_d = (VA[4].m_posf + VA[5].m_posf) / 2;
    const Vector2r mid = (VA[4].pos() + VA[5].pos()) / Rational(2);
    REQUIRE((to_rational(mid_d) != mid));
    REQUIRE(mesh.m_envelope->is_outside(mid_d) == zero_width);

    if (optimization) mesh.m_edge_split_mode = TopoOffsetTriMesh::EdgeSplitMode::Optimization;
    std::vector<TriMesh::Tuple> garbage;
    REQUIRE(mesh.split_edge(std::get<0>(mesh.tuple_from_edge({{4, 5}})), garbage));
    const size_t v = mesh.vert_capacity() - 1;
    CHECK(VA[v].m_is_rounded == !zero_width);
    if (zero_width) CHECK((VA[v].pos() == mid));
    CHECK(held_segments_inside(mesh));
    mesh.round_all_vertices();
    CHECK(mesh.count_kept_exact() == (zero_width ? 1 : 0));
    CHECK(mesh.count_unrounded() == (zero_width ? 1 : 0));
}

TEST_CASE("held_edges_and_their_envelopes_2d", "[2d][envelope]")
{
    // The 2D twin of held_faces_and_their_envelopes. A 2 x 2 grid of squares on [0, 2]^2, the
    // left column tagged a and the right b: the two edges on x = 1 are the a/b boundary, the
    // eight outer edges the domain wall. Only the a/b boundary is tracked and held in an
    // envelope: the wall never is, the box rule holding it, as in triwild, simwild and the 3D
    // offset -- its vertices are not smoothed. Until 2026-11-30 the 2D offset tracked the wall,
    // held it in its region's envelope and smoothed its vertices inside it, which left them up to
    // an ulp off the box, and simwild refused the output.
    Eigen::MatrixXd V(9, 2);
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            V(i + 3 * j, 0) = i;
            V(i + 3 * j, 1) = j;
        }
    }
    Eigen::MatrixXi F(8, 3);
    F << 0, 1, 4, 0, 4, 3, 1, 2, 5, 1, 5, 4, 3, 4, 7, 3, 7, 6, 4, 5, 8, 4, 8, 7;
    MatrixSi Tags(8, 2);
    for (const int f : {0, 1, 4, 5}) Tags.coeffRef(f, 0) = 1; // a: x in [0, 1]
    for (const int f : {2, 3, 6, 7}) Tags.coeffRef(f, 1) = 1; // b: x in [1, 2]
    std::vector<std::string> tag_names = {"a", "b"};

    Parameters param;
    param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps,
    param.box_min = Eigen::Vector2d(0., 0.); // and the box init() takes from the input
    param.box_max = Eigen::Vector2d(2., 2.);
    TopoOffsetTriMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi E_env_dummy;
    mesh.init_from_image(V, F, Tags, V_env_dummy, E_env_dummy, tag_names);

    // Tracked: the two a/b edges and nothing else. Every wall edge lies on a line of the box.
    const auto on_ab = [](const size_t a, const size_t b) {
        const size_t lo = std::min(a, b), hi = std::max(a, b);
        return (lo == 1 && hi == 4) || (lo == 4 && hi == 7);
    };
    size_t n_wall = 0;
    for (const auto& e : mesh.get_edges()) {
        const size_t a = e.vid(mesh), b = e.switch_vertex(mesh).vid(mesh);
        const auto& attr = mesh.m_edge_attribute[e.eid(mesh)];
        CHECK(attr.m_is_surface_fs == on_ab(a, b));
        if (!e.switch_face(mesh)) {
            ++n_wall;
            CHECK(attr.m_is_bbox_fs >= 0);
        }
    }
    REQUIRE(n_wall == 8);
    // On a region boundary, with labels, and on the base's union flag: the a/b vertices only.
    for (size_t v = 0; v < 9; ++v) {
        const bool ab = (v == 1 || v == 4 || v == 7);
        CHECK(mesh.m_vertex_extra[v].m_is_on_region == ab);
        CHECK(mesh.m_vertex_attribute[v].m_is_on_surface == ab);
        CHECK(mesh.m_vertex_extra[v].m_boundary_labels.none() == !ab);
        CHECK(mesh.vertex_is_on_domain_boundary(v) == (v != 4));
    }

    // Held in the envelopes of a and b, the a/b boundary alone: a point on the wall is in none.
    REQUIRE(mesh.m_envelope != nullptr);
    CHECK(!mesh.m_envelope->is_outside(Eigen::Vector2d(1., 0.5)));
    CHECK(mesh.m_envelope->is_outside(Eigen::Vector2d(0., 0.5)));
    CHECK(mesh.m_envelope->is_outside(Eigen::Vector2d(2., 1.5)));
    REQUIRE(mesh.m_tag_envelopes.size() == 2);
    for (const auto& [tag, env] : mesh.m_tag_envelopes) {
        CHECK(!env->is_outside(Eigen::Vector2d(1., 1.5)));
        CHECK(env->is_outside(Eigen::Vector2d(0., 1.)));
        CHECK(env->is_outside(Eigen::Vector2d(0.5, 2.)));
        CHECK(env->is_outside(Eigen::Vector2d(1.5, 0.)));
    }

    // Smoothing: a vertex on the wall is not smoothed, the a/b boundary's end on it included; the
    // centre vertex is.
    const size_t refused = mesh.m_smooth_trace.before_bbox.load();
    CHECK(!mesh.smooth_before(mesh.tuple_from_vertex(3))); // on x = 0
    CHECK(!mesh.smooth_before(mesh.tuple_from_vertex(1))); // the a/b boundary meeting y = 0
    CHECK(mesh.m_smooth_trace.before_bbox.load() == refused + 2);
    CHECK(mesh.smooth_before(mesh.tuple_from_vertex(4)));
}


TEST_CASE("face_split_3d", "[split_op][3d]")
{
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(4, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1;
    Eigen::MatrixXi T(1, 4);
    T << 0, 1, 2, 3;

    // set tet tags
    MatrixSi Tags(1, 3);
    std::vector<std::string> tag_names = {"a", "b", "c"};
    for (int i = 0; i < tag_names.size(); i++) {
        bool exists = false;
        for (const std::string& tag : T0_TAGS) {
            if (tag == tag_names[i]) {
                exists = true;
            }
        }
        Tags.coeffRef(0, i) = exists ? 1 : 0;
    }

    Parameters param;
    // param.offset_selection = parse("tag_0 & tag_1");
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);

    // give every component unique tag combo
    mesh.m_vertex_extra[0].label = V0_LABEL;
    mesh.m_vertex_extra[1].label = V1_LABEL;
    mesh.m_vertex_extra[2].label = V2_LABEL;
    mesh.m_vertex_extra[3].label = V3_LABEL;
    mesh.m_edge_attribute[0].label = E0_LABEL;
    mesh.m_edge_attribute[1].label = E1_LABEL;
    mesh.m_edge_attribute[2].label = E2_LABEL;
    mesh.m_edge_attribute[3].label = E3_LABEL;
    mesh.m_edge_attribute[4].label = E4_LABEL;
    mesh.m_edge_attribute[5].label = E5_LABEL;
    mesh.m_face_extra[0].label = F0_LABEL;
    mesh.m_face_extra[1].label = F1_LABEL;
    mesh.m_face_extra[2].label = F2_LABEL;
    mesh.m_face_extra[3].label = F3_LABEL;
    mesh.m_tet_attribute[0].label = T0_LABEL;

    // split face
    auto [ftup, _] = mesh.tuple_from_face({{1, 2, 3}});
    std::vector<TetMesh::Tuple> garbage;
    mesh.split_face(ftup, garbage);

    // // ensure proper propagation of attributes
    // vertex
    REQUIRE(mesh.m_vertex_extra[0].label == V0_LABEL);
    REQUIRE(mesh.m_vertex_extra[1].label == V1_LABEL);
    REQUIRE(mesh.m_vertex_extra[2].label == V2_LABEL);
    REQUIRE(mesh.m_vertex_extra[3].label == V3_LABEL);
    REQUIRE(mesh.m_vertex_extra[4].label == F3_LABEL);

    // edges
    std::array<std::array<size_t, 3>, 10> edges = {
        {// {v0id, v1id, correct label}
         {{0, 1, E0_LABEL}},
         {{0, 2, E2_LABEL}},
         {{0, 3, E3_LABEL}},
         {{0, 4, T0_LABEL}},
         {{1, 2, E1_LABEL}},
         {{1, 3, E4_LABEL}},
         {{1, 4, F3_LABEL}},
         {{2, 3, E5_LABEL}},
         {{2, 4, F3_LABEL}},
         {{3, 4, F3_LABEL}}}};
    for (int i = 0; i < 9; i++) {
        size_t v0 = edges[i][0];
        size_t v1 = edges[i][1];
        int correct_label = edges[i][2];
        int actual_label = mesh.m_edge_attribute[mesh.tuple_from_edge({{v0, v1}}).eid(mesh)].label;
        REQUIRE(actual_label == correct_label);
    }

    // faces
    std::array<std::array<size_t, 4>, 9> faces = {
        {// {v0id, v1id, v2id, correct label}
         {{0, 1, 2, F0_LABEL}},
         {{0, 1, 3, F2_LABEL}},
         {{0, 1, 4, T0_LABEL}},
         {{0, 2, 3, F1_LABEL}},
         {{0, 2, 4, T0_LABEL}},
         {{0, 3, 4, T0_LABEL}},
         {{1, 2, 4, F3_LABEL}},
         {{1, 3, 4, F3_LABEL}},
         {{2, 3, 4, F3_LABEL}}}};
    for (int i = 0; i < 7; i++) {
        size_t v0 = faces[i][0];
        size_t v1 = faces[i][1];
        size_t v2 = faces[i][2];
        int correct_label = faces[i][3];
        int actual_label =
            mesh.m_face_extra[std::get<1>(mesh.tuple_from_face({{v0, v1, v2}}))].label;
        REQUIRE(correct_label == actual_label);
    }

    // tets
    for (int i = 0; i < 3; i++) {
        REQUIRE(mesh.m_tet_attribute[i].label == T0_LABEL);

        // convert tags to string for check
        std::set<std::string> tags;
        for (const size_t tag_int : mesh.m_tet_attribute[i].tag) {
            tags.insert(mesh.m_tag_id_to_name[tag_int]);
        }
        REQUIRE(tags == T0_TAGS);
    }
}


TEST_CASE("tet_split_3d", "[split_op][3d]")
{
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(4, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1;
    Eigen::MatrixXi T(1, 4);
    T << 0, 1, 2, 3;

    // set tet tags
    MatrixSi Tags(1, 3);
    std::vector<std::string> tag_names = {"a", "b", "c"};
    for (int i = 0; i < tag_names.size(); i++) {
        bool exists = false;
        for (const std::string& tag : T0_TAGS) {
            if (tag == tag_names[i]) {
                exists = true;
            }
        }
        Tags.coeffRef(0, i) = exists ? 1 : 0;
    }

    Parameters param;
    // param.offset_selection = parse("tag_0 & tag_1");
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);

    // give every component unique tag combo
    mesh.m_vertex_extra[0].label = V0_LABEL;
    mesh.m_vertex_extra[1].label = V1_LABEL;
    mesh.m_vertex_extra[2].label = V2_LABEL;
    mesh.m_vertex_extra[3].label = V3_LABEL;
    mesh.m_edge_attribute[0].label = E0_LABEL;
    mesh.m_edge_attribute[1].label = E1_LABEL;
    mesh.m_edge_attribute[2].label = E2_LABEL;
    mesh.m_edge_attribute[3].label = E3_LABEL;
    mesh.m_edge_attribute[4].label = E4_LABEL;
    mesh.m_edge_attribute[5].label = E5_LABEL;
    mesh.m_face_extra[0].label = F0_LABEL;
    mesh.m_face_extra[1].label = F1_LABEL;
    mesh.m_face_extra[2].label = F2_LABEL;
    mesh.m_face_extra[3].label = F3_LABEL;
    mesh.m_tet_attribute[0].label = T0_LABEL;

    // split tet
    TetMesh::Tuple ttup = mesh.tuple_from_tet(0);
    std::vector<TetMesh::Tuple> garbage;
    mesh.split_tet(ttup, garbage);

    // // ensure proper propagation of attributes
    // vertex
    REQUIRE(mesh.m_vertex_extra[0].label == V0_LABEL);
    REQUIRE(mesh.m_vertex_extra[1].label == V1_LABEL);
    REQUIRE(mesh.m_vertex_extra[2].label == V2_LABEL);
    REQUIRE(mesh.m_vertex_extra[3].label == V3_LABEL);
    REQUIRE(mesh.m_vertex_extra[4].label == T0_LABEL);

    // edges
    std::array<std::array<size_t, 3>, 10> edges = {
        {// {v0id, v1id, correct label}
         {{0, 1, E0_LABEL}},
         {{0, 2, E2_LABEL}},
         {{0, 3, E3_LABEL}},
         {{0, 4, T0_LABEL}},
         {{1, 2, E1_LABEL}},
         {{1, 3, E4_LABEL}},
         {{1, 4, T0_LABEL}},
         {{2, 3, E5_LABEL}},
         {{2, 4, T0_LABEL}},
         {{3, 4, T0_LABEL}}}};
    for (int i = 0; i < 9; i++) {
        size_t v0 = edges[i][0];
        size_t v1 = edges[i][1];
        int correct_label = edges[i][2];
        int actual_label = mesh.m_edge_attribute[mesh.tuple_from_edge({{v0, v1}}).eid(mesh)].label;
        REQUIRE(actual_label == correct_label);
    }

    // faces
    std::array<std::array<size_t, 4>, 10> faces = {
        {// {v0id, v1id, v2id, correct label}
         {{0, 1, 2, F0_LABEL}},
         {{0, 1, 3, F2_LABEL}},
         {{0, 1, 4, T0_LABEL}},
         {{0, 2, 3, F1_LABEL}},
         {{0, 2, 4, T0_LABEL}},
         {{0, 3, 4, T0_LABEL}},
         {{1, 2, 3, F3_LABEL}},
         {{1, 2, 4, T0_LABEL}},
         {{1, 3, 4, T0_LABEL}},
         {{2, 3, 4, T0_LABEL}}}};
    for (int i = 0; i < 7; i++) {
        size_t v0 = faces[i][0];
        size_t v1 = faces[i][1];
        size_t v2 = faces[i][2];
        int correct_label = faces[i][3];
        int actual_label =
            mesh.m_face_extra[std::get<1>(mesh.tuple_from_face({{v0, v1, v2}}))].label;
        REQUIRE(correct_label == actual_label);
    }

    // tets
    for (int i = 0; i < 4; i++) {
        REQUIRE(mesh.m_tet_attribute[i].label == T0_LABEL);

        // convert tags to string for check
        std::set<std::string> tags;
        for (const size_t tag_int : mesh.m_tet_attribute[i].tag) {
            tags.insert(mesh.m_tag_id_to_name[tag_int]);
        }
        REQUIRE(tags == T0_TAGS);
    }
}


// A face or tet split reuses the split tet's slot, so a new interior face must be written whole,
// not just labelled: otherwise it keeps the surface tags its slot held. Measured on the Geneva
// base, where the simplicial embedding's face split left an input face's tag on an interior face
// 0.48 delta off the input and held the march's vertices on it.
TEST_CASE("split_new_interior_faces_untracked_3d", "[split_op][3d]")
{
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(4, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1;
    Eigen::MatrixXi T(1, 4);
    T << 0, 1, 2, 3;
    MatrixSi Tags(1, 3);
    std::vector<std::string> tag_names = {"a", "b", "c"};
    for (int i = 0; i < 3; i++) Tags.coeffRef(0, i) = T0_TAGS.count(tag_names[i]) ? 1 : 0;

    Parameters param;
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);

    // every face of the tet tracked, as an input tet's faces would be
    const std::array<std::array<size_t, 3>, 4> outer = {
        {{{0, 1, 2}}, {{0, 1, 3}}, {{0, 2, 3}}, {{1, 2, 3}}}};
    for (const auto& f : outer) {
        mesh.m_face_attribute[std::get<1>(mesh.tuple_from_face(f))].m_is_surface_fs = true;
    }
    const auto tracked = [&](size_t a, size_t b, size_t c) {
        return bool(
            mesh.m_face_attribute[std::get<1>(mesh.tuple_from_face({{a, b, c}}))].m_is_surface_fs);
    };
    std::vector<TetMesh::Tuple> garbage;

    SECTION("face split")
    {
        auto [ftup, _] = mesh.tuple_from_face({{1, 2, 3}});
        REQUIRE(mesh.split_face(ftup, garbage));
        // the three faces through the new vertex 4 and the opposite vertex 0 are interior
        for (size_t v : {1, 2, 3}) REQUIRE_FALSE(tracked(0, v, 4));
        for (int i = 0; i < 3; i++) REQUIRE(tracked(outer[i][0], outer[i][1], outer[i][2]));
    }
    SECTION("tet split")
    {
        REQUIRE(mesh.split_tet(mesh.tuple_from_tet(0), garbage));
        // the six faces through the new vertex 4 are interior
        for (size_t a = 0; a < 4; a++) {
            for (size_t b = a + 1; b < 4; b++) REQUIRE_FALSE(tracked(a, b, 4));
        }
        for (const auto& f : outer) REQUIRE(tracked(f[0], f[1], f[2]));
    }
}


TEST_CASE("construction-splits-carry-feature-inputs", "[split_op][3d]")
{
    // Before hold_curves_and_points(), edge tags live in feature_inputs. Splitting
    // a face or tet can reuse a tagged edge's slot for a new interior edge; that
    // edge must start untagged. Retained edges and an edge split's halves keep
    // their original tags, so the later curve-tube check sees only actual curves.
    using Tuple = TetMesh::Tuple;
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(4, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1;
    Eigen::MatrixXi T(1, 4);
    T << 0, 1, 2, 3;
    MatrixSi tags(1, 1);
    tags.coeffRef(0, 0) = 0;
    Parameters param;
    TopoOffsetTetMesh mesh(param, 0);
    mesh.init_from_image(V, T, tags, MatrixXd(), MatrixXi(), {"ambient"});

    std::map<std::array<size_t, 2>, LabelIds> original;
    LabelId bit = 0;
    for (const Tuple& edge : mesh.get_edges()) {
        std::array<size_t, 2> key = {{edge.vid(mesh), edge.switch_vertex(mesh).vid(mesh)}};
        std::sort(key.begin(), key.end());
        auto& labels = mesh.m_edge_attribute[edge.eid(mesh)].feature_inputs;
        labels.insert(bit++);
        original.emplace(key, labels);
    }
    std::vector<Tuple> garbage;
    bool edge_split = false;
    SECTION("edge split")
    {
        edge_split = true;
        REQUIRE(mesh.split_edge(mesh.tuple_from_edge({{1, 2}}), garbage));
    }
    SECTION("face split")
    {
        REQUIRE(mesh.split_face(std::get<0>(mesh.tuple_from_face({{1, 2, 3}})), garbage));
    }
    SECTION("tet split")
    {
        REQUIRE(mesh.split_tet(mesh.tuple_from_tet(0), garbage));
    }
    for (const Tuple& edge : mesh.get_edges()) {
        std::array<size_t, 2> key = {{edge.vid(mesh), edge.switch_vertex(mesh).vid(mesh)}};
        std::sort(key.begin(), key.end());
        LabelIds expected;
        if (const auto it = original.find(key); it != original.end())
            expected = it->second;
        else if (edge_split && key[1] == 4 && (key[0] == 1 || key[0] == 2))
            expected = original.at({{1, 2}});
        INFO("edge " << key[0] << ", " << key[1]);
        CHECK(mesh.m_edge_attribute[edge.eid(mesh)].feature_inputs == expected);
    }
}

TEST_CASE("curve-offset-after-simplicial-face-split", "[offset][3d][split_op]")
{
    // Rod edges surround the faces of an interior tet, but none of those faces
    // is part of the rod. Simplicial embedding inserts their centroids. A new
    // edge from a centroid to an opposite vertex must not inherit a rod tag:
    // it is off every input segment and hold_curves_and_points() would throw.
    MeshData input = rod_grid();
    const MatrixXd& V = input.V;
    const DataMatrix<uint8_t> ambient =
        DataMatrix<uint8_t>::Ones(input.cells.at(CellType::Tetrahedron).connectivity.rows(), 1);
    input.cells.at(CellType::Tetrahedron).attributes["tags"] = {ambient, {"ambient"}};
    auto& edges = input.cells[CellType::Edge];
    edges.connectivity.resize(6, 2);
    // rod_grid() has a 5 x 5 x 5 vertex grid; these are one interior tet's edges.
    edges.connectivity << 31, 32, 31, 37, 31, 62, 32, 37, 32, 62, 37, 62;
    const DataMatrix<uint8_t> rod = DataMatrix<uint8_t>::Ones(6, 1);
    edges.attributes["tags"] = {rod, {"rod"}};
    const nlohmann::json options = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "rod"}, {"target_distance", 0.05}}})},
        {"construction_mode", "max_marchable_fallback"},
        {"optimize_offset", false},
        {"label_growth", false},
        {"EXPERIMENTAL_repulsion_smoothing_passes", 0},
        {"save_offset_correspondence", true},
        {"num_threads", 1}};
    ComponentResult result;
    REQUIRE_NOTHROW(
        result = components::topological_offset::topological_offset(options, {{"m", input}}));
    const auto& output = result.first.at("mesh");
    REQUIRE(output.cells.count(CellType::Edge) == 1);
    const auto& curves = output.cells.at(CellType::Edge);
    REQUIRE(curves.attributes.at("tags").labels == std::vector<std::string>{"rod"});
    REQUIRE(curves.connectivity.rows() == edges.connectivity.rows());
    std::set<std::pair<size_t, size_t>> original_edges, actual_edges;
    for (Eigen::Index r = 0; r < edges.connectivity.rows(); ++r)
        original_edges.insert(
            std::minmax(size_t(edges.connectivity(r, 0)), size_t(edges.connectivity(r, 1))));
    for (Eigen::Index r = 0; r < curves.connectivity.rows(); ++r) {
        std::array<size_t, 2> original_vertices;
        for (size_t j = 0; j < 2; ++j) {
            const Vector3d point = output.V.row(curves.connectivity(r, j)).transpose();
            size_t match = size_t(V.rows());
            for (Eigen::Index v = 0; v < V.rows(); ++v)
                if ((point - V.row(v).transpose()).norm() < 1e-12) match = size_t(v);
            REQUIRE(match < size_t(V.rows()));
            original_vertices[j] = match;
        }
        actual_edges.insert(std::minmax(original_vertices[0], original_vertices[1]));
    }
    CHECK(actual_edges == original_edges);
}

TEST_CASE("invariant_3d", "[3d]")
{
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(4, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1;
    MatrixSi Tags(1, 1);
    std::vector<std::string> tag_names = {"a"};
    Tags.coeffRef(0, 0) = 0;
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;

    { // mesh 1 (bad)
        Eigen::MatrixXi T(1, 4);
        T << 0, 1, 3, 2;

        Parameters param;
        // param.offset_selection = parse("tag_0 & tag_1");
        TopoOffsetTetMesh mesh(param, 0);
        mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);

        std::vector<TetMesh::Tuple> tets;
        tets.push_back(mesh.tuple_from_tet(0));
        REQUIRE((mesh.invariants(tets) == false));
    }
    { // mesh 2 (good)
        Eigen::MatrixXi T(1, 4);
        T << 0, 1, 2, 3;

        Parameters param;
        // param.offset_selection = parse("tag_0 & tag_1");
        TopoOffsetTetMesh mesh(param, 0);
        mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);

        std::vector<TetMesh::Tuple> tets;
        tets.push_back(mesh.tuple_from_tet(0));
        REQUIRE(mesh.invariants(tets));
    }
}


TEST_CASE("edge_split_2d_1face", "[split_op][2d]")
{
    Eigen::Matrix<double, 3, 2> V(3, 2);
    V << 0, 0, 1, 0, 0, 1;
    Eigen::MatrixXi F(1, 3);
    F << 0, 1, 2;
    MatrixSi Tags(1, 3);
    std::vector<std::string> tag_names = {"a", "b", "c"};
    Tags.coeffRef(0, 0) = 0;
    Tags.coeffRef(0, 1) = 0;
    Tags.coeffRef(0, 2) = 1;

    Parameters param;
    param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
    // param.offset_selection = parse("tag_0 & tag_1");
    TopoOffsetTriMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(V, F, Tags, V_env_dummy, F_env_dummy, tag_names);

    // give every component unique tag combo
    mesh.m_vertex_extra[0].label = V0_LABEL;
    mesh.m_vertex_extra[1].label = V1_LABEL;
    mesh.m_vertex_extra[2].label = V2_LABEL;
    mesh.m_edge_extra[0].label = E0_LABEL;
    mesh.m_edge_extra[1].label = E1_LABEL;
    mesh.m_edge_extra[2].label = E2_LABEL;
    mesh.m_face_extra[0].label = F0_LABEL;

    // split edge
    TriMesh::Tuple e = mesh.tuple_from_edge(1, 2, 0);
    std::vector<TriMesh::Tuple> garbage;
    mesh.split_edge(e, garbage);

    // // ensure proper propagation of attributes
    // vertex
    REQUIRE(mesh.m_vertex_extra[0].label == V0_LABEL);
    REQUIRE(mesh.m_vertex_extra[1].label == V1_LABEL);
    REQUIRE(mesh.m_vertex_extra[2].label == V2_LABEL);
    REQUIRE(mesh.m_vertex_extra[3].label == E0_LABEL);

    // edges
    std::array<std::array<size_t, 4>, 5> edges = {
        {// {v0id, v1id, v_other, correct label}
         {{0, 1, 3, E2_LABEL}},
         {{0, 2, 3, E1_LABEL}},
         {{0, 3, 1, F0_LABEL}},
         {{1, 3, 0, E0_LABEL}},
         {{2, 3, 0, E0_LABEL}}}};
    for (int i = 0; i < 5; i++) {
        size_t v0 = edges[i][0];
        size_t v1 = edges[i][1];
        size_t v_other = edges[i][2];
        int correct_label = edges[i][3];
        TriMesh::Tuple ftup = mesh.tuple_from_simplex(simplex::Face(v0, v1, v_other));
        int actual_label =
            mesh.m_edge_extra[mesh.tuple_from_edge(v0, v1, ftup.fid(mesh)).eid(mesh)].label;
        REQUIRE(actual_label == correct_label);
    }

    // faces
    for (int i = 0; i < 2; i++) {
        REQUIRE(mesh.m_face_extra[i].label == F0_LABEL);

        // convert tags to string for check
        std::set<std::string> tags;
        for (const size_t tag_int : mesh.m_face_attribute[i].tags) {
            tags.insert(mesh.m_tag_id_to_name[tag_int]);
        }
        REQUIRE(tags == F0_TAGS);
    }
}


TEST_CASE("edge_split_2d_2faces", "[split_op][2d]")
{
    Eigen::Matrix<double, 4, 2> V(4, 2);
    V << 0, 0, 1, 0, 0, 1, 1, 1;
    Eigen::MatrixXi F(2, 3);
    F << 0, 1, 2, 1, 3, 2;
    MatrixSi Tags(2, 3);
    std::vector<std::string> tag_names = {"a", "b", "c"};
    Tags.coeffRef(0, 0) = 0;
    Tags.coeffRef(0, 1) = 0;
    Tags.coeffRef(0, 2) = 1;
    Tags.coeffRef(1, 0) = 0;
    Tags.coeffRef(1, 1) = 1;
    Tags.coeffRef(1, 2) = 0;

    Parameters param;
    param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
    // param.offset_selection = parse("tag_0 & tag_1");
    TopoOffsetTriMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(V, F, Tags, V_env_dummy, F_env_dummy, tag_names);

    // give every component unique tag combo
    mesh.m_vertex_extra[0].label = V0_LABEL;
    mesh.m_vertex_extra[1].label = V1_LABEL;
    mesh.m_vertex_extra[2].label = V2_LABEL;
    mesh.m_vertex_extra[3].label = V3_LABEL;
    mesh.m_edge_extra[0].label = E0_LABEL;
    mesh.m_edge_extra[1].label = E1_LABEL;
    mesh.m_edge_extra[2].label = E2_LABEL;
    mesh.m_edge_extra[3].label = E3_LABEL;
    mesh.m_edge_extra[5].label = E5_LABEL;
    mesh.m_face_extra[0].label = F0_LABEL;
    mesh.m_face_extra[1].label = F1_LABEL;

    // split edge
    TriMesh::Tuple e = mesh.tuple_from_edge(1, 2, 0);
    std::vector<TriMesh::Tuple> garbage;
    mesh.split_edge(e, garbage);

    // // ensure proper propagation of attributes
    // vertex
    REQUIRE(mesh.m_vertex_extra[0].label == V0_LABEL);
    REQUIRE(mesh.m_vertex_extra[1].label == V1_LABEL);
    REQUIRE(mesh.m_vertex_extra[2].label == V2_LABEL);
    REQUIRE(mesh.m_vertex_extra[3].label == V3_LABEL);
    REQUIRE(mesh.m_vertex_extra[4].label == E0_LABEL);

    // edges
    std::array<std::array<size_t, 4>, 8> edges = {
        {// {v0id, v1id, correct label}
         {{0, 1, E2_LABEL}},
         {{0, 2, E1_LABEL}},
         {{0, 4, F0_LABEL}},
         {{1, 3, E5_LABEL}},
         {{1, 4, E0_LABEL}},
         {{2, 3, E3_LABEL}},
         {{2, 4, E0_LABEL}},
         {{3, 4, F1_LABEL}}}};
    for (int i = 0; i < 8; i++) {
        size_t v0 = edges[i][0];
        size_t v1 = edges[i][1];
        int correct_label = edges[i][2];
        size_t e_id = mesh.edge_id_from_simplex(simplex::Edge(v0, v1));
        int actual_label = mesh.m_edge_extra[e_id].label;
        REQUIRE(actual_label == correct_label);
    }

    // faces
    std::array<std::array<size_t, 3>, 4> faces = {
        {{{0, 1, 4}}, {{0, 4, 2}}, {{1, 3, 4}}, {{4, 3, 2}}}};
    for (int i = 0; i < 4; i++) {
        TriMesh::Tuple ftup =
            mesh.tuple_from_simplex(simplex::Face(faces[i][0], faces[i][1], faces[i][2]));
        size_t f_id = ftup.fid(mesh);
        if (i < 2) {
            REQUIRE(mesh.m_face_extra[f_id].label == F0_LABEL);

            // convert tags to string for check
            std::set<std::string> tags;
            for (const size_t tag_int : mesh.m_face_attribute[f_id].tags) {
                tags.insert(mesh.m_tag_id_to_name[tag_int]);
            }
            REQUIRE(tags == F0_TAGS);
        } else {
            REQUIRE(mesh.m_face_extra[f_id].label == F1_LABEL);

            // convert tags to string for check
            std::set<std::string> tags;
            for (const size_t tag_int : mesh.m_face_attribute[f_id].tags) {
                tags.insert(mesh.m_tag_id_to_name[tag_int]);
            }
            REQUIRE(tags == F1_TAGS);
        }
    }
}


TEST_CASE("face_split_2d", "[split_op][2d]")
{
    Eigen::Matrix<double, 3, 2> V(3, 2);
    V << 0, 0, 1, 0, 0, 1;
    Eigen::MatrixXi F(1, 3);
    F << 0, 1, 2;
    MatrixSi Tags(1, 3);
    std::vector<std::string> tag_names = {"a", "b", "c"};
    Tags.coeffRef(0, 0) = 0;
    Tags.coeffRef(0, 1) = 0;
    Tags.coeffRef(0, 2) = 1;

    Parameters param;
    param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
    // param.offset_selection = parse("tag_0 & tag_1");
    TopoOffsetTriMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(V, F, Tags, V_env_dummy, F_env_dummy, tag_names);

    // give every component unique tag combo
    mesh.m_vertex_extra[0].label = V0_LABEL;
    mesh.m_vertex_extra[1].label = V1_LABEL;
    mesh.m_vertex_extra[2].label = V2_LABEL;
    mesh.m_edge_extra[0].label = E0_LABEL;
    mesh.m_edge_extra[1].label = E1_LABEL;
    mesh.m_edge_extra[2].label = E2_LABEL;
    mesh.m_face_extra[0].label = F0_LABEL;

    // split face
    TriMesh::Tuple f = mesh.tuple_from_simplex(simplex::Face(0, 1, 2));
    std::vector<TriMesh::Tuple> garbage;
    mesh.split_face(f, garbage);

    // // ensure proper propagation of attributes
    // vertex
    REQUIRE(mesh.m_vertex_extra[0].label == V0_LABEL);
    REQUIRE(mesh.m_vertex_extra[1].label == V1_LABEL);
    REQUIRE(mesh.m_vertex_extra[2].label == V2_LABEL);
    REQUIRE(mesh.m_vertex_extra[3].label == F0_LABEL);

    // edges
    std::array<std::array<size_t, 4>, 6> edges = {
        {// {v0id, v1id, correct label}
         {{0, 1, E2_LABEL}},
         {{0, 2, E1_LABEL}},
         {{0, 3, F0_LABEL}},
         {{1, 2, E0_LABEL}},
         {{1, 3, F0_LABEL}},
         {{2, 3, F0_LABEL}}}};
    for (int i = 0; i < 6; i++) {
        size_t v0 = edges[i][0];
        size_t v1 = edges[i][1];
        int correct_label = edges[i][2];
        size_t e_id = mesh.edge_id_from_simplex(simplex::Edge(v0, v1));
        int actual_label = mesh.m_edge_extra[e_id].label;
        REQUIRE(actual_label == correct_label);
    }

    // faces
    std::array<std::array<size_t, 3>, 4> faces = {{{{0, 1, 3}}, {{0, 3, 2}}, {{1, 2, 3}}}};
    for (int i = 0; i < 3; i++) {
        TriMesh::Tuple ftup =
            mesh.tuple_from_simplex(simplex::Face(faces[i][0], faces[i][1], faces[i][2]));
        size_t f_id = ftup.fid(mesh);
        REQUIRE(mesh.m_face_extra[f_id].label == F0_LABEL);

        // convert tags to string for check
        std::set<std::string> tags;
        for (const size_t tag_int : mesh.m_face_attribute[i].tags) {
            tags.insert(mesh.m_tag_id_to_name[tag_int]);
        }
        REQUIRE(tags == F0_TAGS);
    }
}


TEST_CASE("invariant_2d", "[2d]")
{
    Eigen::Matrix<double, 3, 2> V(3, 2);
    V << 0, 0, 1, 0, 0, 1;
    MatrixSi Tags(1, 1);
    std::vector<std::string> tag_names = {"a"};
    Tags.coeffRef(0, 0) = 0;
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;

    { // mesh 1 (bad)
        Eigen::MatrixXi F(1, 3);
        F << 0, 2, 1;

        Parameters param;
        param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
        // param.offset_selection = parse("tag_0 & tag_1");
        TopoOffsetTriMesh mesh(param, 0);
        mesh.init_from_image(V, F, Tags, V_env_dummy, F_env_dummy, tag_names);

        std::vector<TriMesh::Tuple> tris;
        tris.push_back(mesh.tuple_from_tri(0));
        REQUIRE((mesh.invariants(tris) == false));
    }
    { // mesh 2 (good)
        Eigen::MatrixXi F(1, 3);
        F << 0, 1, 2;

        Parameters param;
        param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
        // param.offset_selection = parse("tag_0 & tag_1");
        TopoOffsetTriMesh mesh(param, 0);
        mesh.init_from_image(V, F, Tags, V_env_dummy, F_env_dummy, tag_names);

        std::vector<TriMesh::Tuple> tris;
        tris.push_back(mesh.tuple_from_tri(0));
        REQUIRE(mesh.invariants(tris));
    }
}


TEST_CASE("dist_to_trimesh", "[dist_growth][2d]")
{
    Eigen::MatrixXd V(3, 2);
    V << 0, 0, 0, 1, 1, 0;
    Eigen::MatrixXi F(1, 3);
    F << 0, 1, 2;
    MatrixSi Tags(1, 1); // dont care
    std::vector<std::string> tag_names = {"a"};
    Tags.coeffRef(0, 0) = 0;
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;

    Parameters param;
    param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
    // param.offset_selection = parse("tag_0 & tag_1");
    TopoOffsetTriMesh mesh(param, 0);
    mesh.init_from_image(V, F, Tags, V_env_dummy, F_env_dummy, tag_names);

    // label one vert as input
    mesh.m_vertex_extra[0].label = 1;
    mesh.init_input_complex_bvh();
    Vector2d q(1.0, 1.0);
    double dist = mesh.m_input_complex_bvh->dist(q);
    REQUIRE(fabs(dist - sqrt(2.0)) < pow(10, -6));

    Vector2d q0(0.0, 0.0);
    dist = mesh.m_input_complex_bvh->dist(q0);
    REQUIRE(fabs(dist) < pow(10, -6));

    // label edges and vertices as input
    for (int i = 0; i < 3; i++) {
        mesh.m_edge_extra[i].label = 1;
        mesh.m_vertex_extra[i].label = 1;
    }
    mesh.init_input_complex_bvh();

    Vector2d q1(1.0, 1.0);
    dist = mesh.m_input_complex_bvh->dist(q1);
    REQUIRE(fabs(dist - (sqrt(2) / 2.0)) < pow(10, -6));

    Vector2d q2(0.0, 0.0);
    dist = mesh.m_input_complex_bvh->dist(q2);
    REQUIRE(fabs(dist) < pow(10, -6));

    Vector2d q3(10.0, 0.0);
    dist = mesh.m_input_complex_bvh->dist(q3);
    REQUIRE(fabs(dist - 9.0) < pow(10, -6));
}


TEST_CASE("dist_to_tetmesh", "[dist_growth][3d]")
{
    Eigen::MatrixXd V(4, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1;
    Eigen::MatrixXi T(1, 4);
    T << 0, 1, 2, 3;
    MatrixSi Tags(1, 1); // dont care
    std::vector<std::string> tag_names = {"a"};
    Tags.coeffRef(0, 0) = 0;
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;

    Parameters param;
    // param.offset_selection = parse("tag_0 & tag_1");
    // tests skip Parameters::init(); the input complex's query engine is built at target_distance
    param.target_distance = 0.;
    TopoOffsetTetMesh mesh(param, 0);
    mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);

    // label one vert as input
    mesh.m_vertex_extra[0].label = 1;
    mesh.init_input_complex_bvh();
    Vector3d q(1.0, 1.0, 1.0);
    double dist = mesh.input_complex_distance(q);
    REQUIRE(fabs(dist - sqrt(3.0)) < pow(10, -6));

    Vector3d q0(0.0, 0.0, 0.0);
    dist = mesh.input_complex_distance(q0);
    REQUIRE(fabs(dist) < pow(10, -6));

    // label faces, edges, and vertices as input
    for (int i = 0; i < 4; i++) {
        mesh.m_face_extra[i].label = 1;
    }
    for (int i = 0; i < 6; i++) {
        mesh.m_edge_attribute[i].label = 1;
    }
    for (int i = 0; i < 4; i++) {
        mesh.m_vertex_extra[i].label = 1;
    }
    mesh.init_input_complex_bvh();

    Vector3d q1(1.0, 1.0, 1.0);
    dist = mesh.input_complex_distance(q1);
    REQUIRE(fabs(dist - (2.0 / sqrt(3.0))) < pow(10, -6));

    Vector3d q2(0.0, 0.0, 0.0);
    dist = mesh.input_complex_distance(q2);
    REQUIRE(fabs(dist) < pow(10, -6));

    Vector3d q3(10.0, 2.0, 1.0);
    dist = mesh.input_complex_distance(q3);
    REQUIRE(fabs(dist - sqrt(86.0)) < pow(10, -6));

    Vector3d q4(0.1, 0.2, 0.3);
    dist = mesh.input_complex_distance(q4);
    REQUIRE(fabs(dist - 0.1) < pow(10, -6));

    // label tet as input
    mesh.m_tet_attribute[0].label = 1;
    mesh.init_input_complex_bvh();

    dist = mesh.input_complex_distance(q4);
    REQUIRE(fabs(dist) < pow(10, -6));

    dist = mesh.input_complex_distance(q3);
    REQUIRE(fabs(dist - sqrt(86.0)) < pow(10, -6));
}


TEST_CASE("stencil-order-point-counts", "[offset]")
{
    // The stencil the whole 3D criterion and energy sample, checked against the counts the
    // design states: 3 at order 0 (the corners alone), then the vertices of the triangle
    // subdivided k-1 times plus one centroid per sub-triangle -- 4, 10, 31, 109, 409.
    //
    // This also pins stencil_points_per_face() to for_each_face_sample(), which are two separate
    // pieces of arithmetic that have to agree: the accessor is used in the logs and in the
    // criterion's own reporting, the loop is what actually visits the points.
    Parameters param;
    TopoOffsetTetMesh mesh(param, 0);

    const Vector3d p0(0., 0., 0.), p1(1., 0., 0.), p2(0., 1., 0.);
    const std::array<int, 6> expected = {{3, 4, 10, 31, 109, 409}};

    for (int k = 0; k < int(expected.size()); ++k) {
        mesh.m_offset_params.stencil_order = k;

        std::vector<std::array<double, 3>> w;
        mesh.for_each_face_sample(
            p0,
            p1,
            p2,
            [&](const Vector3d& q, const double wa, const double wb, const double wc) {
                // The visited point must be the barycentric combination it reports.
                const Vector3d want = wa * p0 + wb * p1 + wc * p2;
                CHECK((q - want).norm() <= 1e-15);
                w.push_back({{wa, wb, wc}});
            });

        INFO("stencil_order " << k);
        CHECK(int(w.size()) == expected[size_t(k)]);
        CHECK(mesh.stencil_points_per_face() == expected[size_t(k)]);

        for (const auto& b : w) {
            CHECK(std::abs(b[0] + b[1] + b[2] - 1.) <= 1e-14);
            CHECK(b[0] >= -1e-15);
            CHECK(b[1] >= -1e-15);
            CHECK(b[2] >= -1e-15);
        }

        // No duplicated sample: a repeated point would silently weight part of the face twice.
        // Quantised into a set rather than compared pairwise, so the check stays one assertion
        // instead of ~83000 at order 5.
        std::set<std::array<long long, 3>> seen;
        for (const auto& b : w) {
            seen.insert({{llround(b[0] * 1e9), llround(b[1] * 1e9), llround(b[2] * 1e9)}});
        }
        CHECK(seen.size() == w.size());
    }

    // Order 0 is exactly the three corners, which is what lets one stencil carry the vertex
    // placement test as well as the face resolution test.
    mesh.m_offset_params.stencil_order = 0;
    std::vector<Vector3d> pts;
    mesh.for_each_face_sample(p0, p1, p2, [&](const Vector3d& q, double, double, double) {
        pts.push_back(q);
    });
    REQUIRE(pts.size() == 3);
    CHECK((pts[0] - p0).norm() <= 1e-15);
    CHECK((pts[1] - p1).norm() <= 1e-15);
    CHECK((pts[2] - p2).norm() <= 1e-15);
}

TEST_CASE("interior-stencil-point-counts", "[offset]")
{
    // EXPERIMENTAL_stencil_type "interior" (2026-10-27), checked against the counts the design
    // states: the interior lattice (i, j, l) / (k + 2), i, j,
    // l >= 1, k (k + 1) / 2 points -- 1, 3, 6, 10, 15, 21 for k = 1..6 -- and nothing at order 0.
    //
    // This also pins stencil_points_per_face() to for_each_face_sample(), which are two separate
    // pieces of arithmetic that have to agree: the accessor is used in the logs and in the
    // criterion's own reporting, the loop is what actually visits the points.
    Parameters param;
    param.stencil_type = "interior";
    TopoOffsetTetMesh mesh(param, 0);

    const Vector3d p0(0., 0., 0.), p1(1., 0., 0.), p2(0., 1., 0.);
    const std::array<int, 7> expected = {{0, 1, 3, 6, 10, 15, 21}};

    for (int k = 0; k < int(expected.size()); ++k) {
        mesh.m_offset_params.stencil_order = k;

        std::vector<std::array<double, 3>> w;
        mesh.for_each_face_sample(
            p0,
            p1,
            p2,
            [&](const Vector3d& q, const double wa, const double wb, const double wc) {
                // The visited point must be the barycentric combination it reports.
                const Vector3d want = wa * p0 + wb * p1 + wc * p2;
                CHECK((q - want).norm() <= 1e-15);
                w.push_back({{wa, wb, wc}});
            });

        INFO("stencil_order " << k);
        CHECK(int(w.size()) == expected[size_t(k)]);
        CHECK(mesh.stencil_points_per_face() == expected[size_t(k)]);

        // Every point interior: each weight at least 1 / (k + 2), so none on an edge or corner.
        for (const auto& b : w) {
            CHECK(std::abs(b[0] + b[1] + b[2] - 1.) <= 1e-14);
            CHECK(b[0] >= 1. / double(k + 2) - 1e-15);
            CHECK(b[1] >= 1. / double(k + 2) - 1e-15);
            CHECK(b[2] >= 1. / double(k + 2) - 1e-15);
        }

        // No duplicated sample: a repeated point would silently weight part of the face twice.
        // Quantised into a set rather than compared pairwise, so the check stays one assertion
        // instead of ~83000 at order 5.
        std::set<std::array<long long, 3>> seen;
        for (const auto& b : w) {
            seen.insert({{llround(b[0] * 1e9), llround(b[1] * 1e9), llround(b[2] * 1e9)}});
        }
        CHECK(seen.size() == w.size());
    }

    // Order 1 is exactly the centroid; the lattice is symmetric, so at every order the points'
    // mean is the centroid too (the stencil integrates affine functions exactly).
    const Vector3d centroid = (p0 + p1 + p2) / 3.;
    for (int k = 1; k <= 6; ++k) {
        mesh.m_offset_params.stencil_order = k;
        Vector3d mean = Vector3d::Zero();
        int n = 0;
        mesh.for_each_face_sample(p0, p1, p2, [&](const Vector3d& q, double, double, double) {
            mean += q;
            ++n;
        });
        INFO("stencil_order " << k);
        REQUIRE(n > 0);
        CHECK((mean / double(n) - centroid).norm() <= 1e-15);
    }
    // The shared table and the visitor agree point for point.
    mesh.m_offset_params.stencil_order = 5;
    const auto& table = interior_face_stencil(5);
    size_t i = 0;
    mesh.for_each_face_sample(p0, p1, p2, [&](const Vector3d&, double wa, double wb, double wc) {
        REQUIRE(i < table.size());
        CHECK(table[i][0] == wa);
        CHECK(table[i][1] == wb);
        CHECK(table[i][2] == wc);
        ++i;
    });
    CHECK(i == 15);
}

TEST_CASE("fem-face-stencil", "[offset][3d]")
{
    // EXPERIMENTAL_stencil_type "fem": fem_face_stencil(k), the degree-k Lagrange nodes (i, j, l) /
    // k, i + j + l = k -- (k + 1) (k + 2) / 2 points: order 1 the corners, order 2 the corners and
    // the edge midpoints, order 3 the corners, two points per edge (1/3, 2/3) and the centroid --
    // and the mesh's face stencil, for_each_face_sample() and stencil_points_per_face() following
    // the key ("subdivision" the default).
    using W3 = std::array<long long, 3>;
    const auto key = [](const std::array<double, 3>& w, const int k) {
        return W3{{llround(w[0] * k), llround(w[1] * k), llround(w[2] * k)}};
    };
    CHECK(fem_face_stencil(0).empty());
    for (int k = 1; k <= 13; ++k) {
        INFO("order " << k);
        const auto& st = fem_face_stencil(k);
        CHECK(int(st.size()) == (k + 1) * (k + 2) / 2);
        std::set<W3> seen;
        for (const auto& w : st) {
            CHECK(std::abs(w[0] + w[1] + w[2] - 1.) <= 1e-14);
            for (int c = 0; c < 3; ++c) {
                CHECK(w[size_t(c)] >= 0.);
                // every weight a multiple of 1 / k
                CHECK(std::abs(w[size_t(c)] * k - std::round(w[size_t(c)] * k)) <= 1e-12);
            }
            seen.insert(key(w, k));
        }
        CHECK(seen.size() == st.size()); // no point twice
    }
    const auto as_set = [&](const int k) {
        std::set<W3> s;
        for (const auto& w : fem_face_stencil(k)) s.insert(key(w, k));
        return s;
    };
    CHECK(as_set(1) == std::set<W3>{{{1, 0, 0}}, {{0, 1, 0}}, {{0, 0, 1}}});
    CHECK(
        as_set(2) ==
        std::set<W3>{{{2, 0, 0}}, {{0, 2, 0}}, {{0, 0, 2}}, {{1, 1, 0}}, {{1, 0, 1}}, {{0, 1, 1}}});
    CHECK(
        as_set(3) == std::set<W3>{
                         {{3, 0, 0}},
                         {{0, 3, 0}},
                         {{0, 0, 3}},
                         {{2, 1, 0}},
                         {{1, 2, 0}},
                         {{2, 0, 1}},
                         {{1, 0, 2}},
                         {{0, 2, 1}},
                         {{0, 1, 2}},
                         {{1, 1, 1}}});

    // The lumped area weights (fem_face_stencil_weights()): one per point, in the stencil's order,
    // 1 / (3 k^2) at a corner, 1 / k^2 at an edge point, 2 / k^2 inside, summing to 1.
    CHECK(fem_face_stencil_weights(0).empty());
    for (int k = 1; k <= 13; ++k) {
        INFO("order " << k);
        const auto& st = fem_face_stencil(k);
        const auto& mu = fem_face_stencil_weights(k);
        REQUIRE(mu.size() == st.size());
        double sum = 0.;
        for (size_t i = 0; i < st.size(); ++i) {
            const W3 n = key(st[i], k);
            const int zeros = int(n[0] == 0) + int(n[1] == 0) + int(n[2] == 0);
            const double want = (zeros == 2 ? 1. : zeros == 1 ? 3. : 6.) / (3. * k * k);
            CHECK(mu[i] == Catch::Approx(want).epsilon(1e-14));
            sum += mu[i];
        }
        CHECK(sum == Catch::Approx(1.).epsilon(1e-13));
    }
    // What the weights are for: on a face, sum_p mu_p f(x_p) is exact for affine f and converges
    // to the face mean of a smooth f at second order in 1 / k (the composite trapezoid rule);
    // the plain mean over the same points only at first order. f = l0^2 (barycentric), face
    // mean 1 / 6; and an affine f = 0.3 + 2 l0 - l1, mean 0.3 + 1 / 3.
    const auto quad = [&](const int k, const bool lumped, const auto& f) {
        const auto& st = fem_face_stencil(k);
        const auto& mu = fem_face_stencil_weights(k);
        double s = 0.;
        for (size_t i = 0; i < st.size(); ++i) {
            s += (lumped ? mu[i] : 1. / double(st.size())) * f(st[i]);
        }
        return s;
    };
    const auto sq = [](const std::array<double, 3>& l) { return l[0] * l[0]; };
    const auto aff = [](const std::array<double, 3>& l) { return 0.3 + 2. * l[0] - l[1]; };
    for (const int k : {1, 2, 3, 5, 8}) {
        INFO("order " << k);
        CHECK(quad(k, true, aff) == Catch::Approx(0.3 + 1. / 3.).epsilon(1e-13));
    }
    for (const int k : {2, 4, 8}) {
        INFO("order " << k << " -> " << 2 * k);
        const double e_l = std::abs(quad(k, true, sq) - 1. / 6.);
        const double e_l2 = std::abs(quad(2 * k, true, sq) - 1. / 6.);
        const double e_p = std::abs(quad(k, false, sq) - 1. / 6.);
        const double e_p2 = std::abs(quad(2 * k, false, sq) - 1. / 6.);
        CHECK(e_l / e_l2 == Catch::Approx(4.).epsilon(1e-9)); // second order, lumped
        CHECK(e_p / e_p2 < 2.5); // at best first order, the plain mean
        CHECK(e_l < e_p);
    }

    // The mesh follows the key: the same points through face_stencil() and for_each_face_sample(),
    // the count through stencil_points_per_face(); "subdivision" by default and "interior" with no
    // weights.
    Parameters param;
    TopoOffsetTetMesh mesh(param, 0);
    CHECK(mesh.m_offset_params.stencil_type == "subdivision"); // the default
    CHECK(mesh.m_offset_params.stencil_order == 1);
    CHECK(&mesh.face_stencil() == &subdivision_face_stencil(1));
    CHECK(mesh.face_stencil_weights() == nullptr);
    CHECK(mesh.stencil_points_per_face() == 4);
    mesh.m_offset_params.stencil_type = "interior";
    mesh.m_offset_params.stencil_order = 3;
    CHECK(&mesh.face_stencil() == &interior_face_stencil(3));
    CHECK(mesh.face_stencil_weights() == nullptr);
    CHECK(mesh.stencil_points_per_face() == 6);
    mesh.m_offset_params.stencil_type = "fem";
    const Vector3d p0(0.3, -0.2, 1.), p1(1.4, 0.1, 0.2), p2(-0.5, 0.9, 0.4);
    for (int k = 1; k <= 6; ++k) {
        INFO("order " << k);
        mesh.m_offset_params.stencil_order = k;
        CHECK(&mesh.face_stencil() == &fem_face_stencil(k));
        CHECK(mesh.face_stencil_weights() == &fem_face_stencil_weights(k));
        const auto& st = fem_face_stencil(k);
        size_t i = 0;
        mesh.for_each_face_sample(
            p0,
            p1,
            p2,
            [&](const Vector3d& q, const double wa, const double wb, const double wc) {
                REQUIRE(i < st.size());
                CHECK(wa == st[i][0]);
                CHECK(wb == st[i][1]);
                CHECK(wc == st[i][2]);
                CHECK((q - (wa * p0 + wb * p1 + wc * p2)).norm() <= 1e-15);
                ++i;
            });
        CHECK(i == st.size());
        CHECK(mesh.stencil_points_per_face() == int(st.size()));
    }
}

// ---------------------------------------------------------------------------------------------
// The per-tet energy (TopoOffsetTetMesh::tet_energy()) and the face measure.
//
// Fixtures share one input: a large triangle in the plane z = 0, the euclidean field of its
// distance at level delta = 0.5, and the same triangle as the band term's input envelope. Above
// the triangle's interior d = z, affine, so relative_residual(q) = (z - 0.5) / 0.5 and the band
// term's corner mean is exact. Beyond its apex (0, 10, 0) -- y > 10, |x| < 2 (y - 10) -- d is the
// distance to the apex, curved, and the corner mean is an upper bound that depends on how a
// region is cut into cells: the swap fixtures sit there. front_conv = 0.01 makes
// front_conv_frac() = 0.02.
// ---------------------------------------------------------------------------------------------

namespace {

constexpr double kEnergyDelta = 0.5;
constexpr double kEnergyConv = 0.01;
constexpr double kEnergyFrac = kEnergyConv / kEnergyDelta;
const Vector3d kApex(0., 10., 0.);

std::shared_ptr<EuclideanOffsetPotential3D> plane_field()
{
    auto env = std::make_shared<Envelope>();
    env->use_exact = true;
    const std::vector<Eigen::Vector3d> verts = {{-10., -10., 0.}, {10., -10., 0.}, kApex};
    const std::vector<Eigen::Vector3i> tris = {{0, 1, 2}};
    env->init(verts, tris, kEnergyDelta);
    return std::make_shared<EuclideanOffsetPotential3D>(env, kEnergyDelta);
}

/// The triangle's corners.
Eigen::MatrixXd plane_vertices()
{
    Eigen::MatrixXd V(3, 3);
    V << -10., -10., 0., 10., -10., 0., kApex.x(), kApex.y(), kApex.z();
    return V;
}

/// The same triangle as the band term's convex pieces (TopoOffsetTetMesh::
/// m_input_complex_envelope, which the band term searches).
std::shared_ptr<Envelope> plane_triangles()
{
    const Eigen::MatrixXd V = plane_vertices();
    Eigen::MatrixXi F(1, 3);
    F << 0, 1, 2;
    auto env = std::make_shared<Envelope>(true);
    env->init(V, F, kEnergyDelta);
    return env;
}

/// The distance to the triangle at a point above its interior or beyond its apex, the two
/// regions the fixtures use.
double plane_distance(const Vector3d& q)
{
    const Vector3d t = q - kApex;
    if (t.y() > 0. && std::abs(t.x()) < 2. * t.y()) return t.norm();
    return std::abs(q.z());
}

/// The band term b(t) the energy definition states, computed here from the corners: unsigned
/// volume times (mean corner distance - delta) / delta (one triangle, so the min over triangles is
/// that triangle).
double band_term_by_hand(const std::array<Vector3d, 4>& p)
{
    const double vol = std::abs((p[1] - p[0]).dot((p[2] - p[0]).cross(p[3] - p[0]))) / 6.;
    double mean = 0.;
    for (const Vector3d& q : p) mean += plane_distance(q) / 4.;
    return vol * (mean - kEnergyDelta) / kEnergyDelta;
}

/// The face term O(f) the face measure's definition states, computed here from the stencil
/// for_each_face_sample() visits and nothing else: mean over the points of
/// (relative_residual(q) / front_conv_frac())^2.
double face_term_by_hand(
    const TopoOffsetTetMesh& m,
    const OffsetPotential3D& pot,
    const Vector3d& p0,
    const Vector3d& p1,
    const Vector3d& p2)
{
    double s = 0.;
    int n = 0;
    m.for_each_face_sample(p0, p1, p2, [&](const Vector3d&, double wa, double wb, double wc) {
        const Vector3d q = wa * p0 + wb * p1 + wc * p2;
        const double r = pot.relative_residual(q) / kEnergyFrac;
        s += r * r;
        ++n;
    });
    return s / double(n);
}

/// Positive orientation, the invariant_3d test's good tet: (p1-p0).((p2-p0)x(p3-p0)) > 0.
std::array<int, 4> positive(const Eigen::MatrixXd& V, std::array<int, 4> t)
{
    const auto p = [&](int i) { return Vector3d(V.row(t[size_t(i)])); };
    if ((p(1) - p(0)).dot((p(2) - p(0)).cross(p(3) - p(0))) < 0.) std::swap(t[2], t[3]);
    return t;
}

/// A mesh of the given cells with the given construction labels on the shared field and
/// triangles. Tet i is row i of T, which the caller relies on to label and look up cells.
std::unique_ptr<TopoOffsetTetMesh> energy_mesh(
    Parameters& param,
    const Eigen::MatrixXd& V,
    const std::vector<std::array<int, 4>>& T,
    const std::vector<int>& labels,
    const std::shared_ptr<EuclideanOffsetPotential3D>& pot)
{
    param.target_distance = kEnergyDelta;
    param.front_conv = kEnergyConv;
    param.stencil_order = 1;
    auto mesh = std::make_unique<TopoOffsetTetMesh>(param, 0);
    Eigen::MatrixXi Tm(T.size(), 4);
    for (size_t i = 0; i < T.size(); ++i) {
        const auto t = positive(V, T[i]);
        for (int j = 0; j < 4; ++j) Tm(int(i), j) = t[size_t(j)];
    }
    MatrixSi Tags(int(T.size()), 1);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh->init_from_image(V, Tm, Tags, V_env_dummy, F_env_dummy, {"a"});
    // A piece cut out of a domain: its outer faces stand for interior faces, not the domain wall,
    // which a run holds to the envelope (face_is_held()). Untracked, so no vertex is held.
    for (const auto& f : mesh->get_faces()) {
        mesh->m_face_attribute[f.fid(*mesh)].m_is_surface_fs = false;
    }
    for (size_t v = 0; v < size_t(V.rows()); ++v) {
        mesh->m_vertex_attribute[v].m_is_on_surface = false;
    }
    for (size_t i = 0; i < T.size(); ++i) {
        std::array<size_t, 4> want{
            {size_t(Tm(int(i), 0)),
             size_t(Tm(int(i), 1)),
             size_t(Tm(int(i), 2)),
             size_t(Tm(int(i), 3))}};
        auto got = mesh->oriented_tet_vids(i);
        std::sort(want.begin(), want.end());
        std::sort(got.begin(), got.end());
        REQUIRE(got == want);
        REQUIRE(!mesh->is_inverted(mesh->tuple_from_tet(i)));
        mesh->m_tet_attribute[i].label = labels[i];
    }
    mesh->m_offset_potential = pot;
    mesh->m_input_complex_envelope = plane_triangles();
    mesh->m_input_complex_pad = input_pad(plane_vertices());
    // The exact band integral on the same triangle, built as a run builds it: only for the
    // settings that read it (TopoOffsetTetMesh::init_band_exact()).
    mesh->m_phi_V = plane_vertices();
    mesh->m_phi_F.resize(1, 3);
    mesh->m_phi_F << 0, 1, 2;
    mesh->m_phi_F_inner = {0}; // a lone triangle: it bounds no solid
    mesh->init_band_exact();
    return mesh;
}

/// The cells' corner positions, in the mesh's order.
std::array<Vector3d, 4> corners(const TopoOffsetTetMesh& m, const size_t tid)
{
    const auto vs = m.oriented_tet_vids(tid);
    std::array<Vector3d, 4> p;
    for (int j = 0; j < 4; ++j) p[size_t(j)] = m.m_vertex_attribute[vs[size_t(j)]].m_posf;
    return p;
}

} // namespace

TEST_CASE("face-term-is-the-stencil-mean", "[offset][3d]")
{
    // face_offset_term(), the face measure the exit, the refinement and the frames read, is its
    // definition computed by hand from the stencil for_each_face_sample() visits, at stencil
    // orders 0 (corners only), 1 and 2, on three faces placed above and below the level set; then
    // under EXPERIMENTAL_stencil_type "interior" at orders 1 (the centroid), 2 and 5, and "fem".
    Parameters param;
    param.target_distance = kEnergyDelta;
    param.front_conv = kEnergyConv;
    TopoOffsetTetMesh mesh(param, 0);
    const auto pot = plane_field();
    REQUIRE(std::abs(mesh.m_offset_params.front_conv_frac() - kEnergyFrac) <= 1e-15);
    REQUIRE(mesh.offset_term_weight() == Catch::Approx(1. / (kEnergyFrac * kEnergyFrac)));

    const Vector3d x(0.1, -0.05, 0.53);
    const std::vector<std::pair<Vector3d, Vector3d>> others = {
        {{0.4, 0.1, 0.61}, {0.2, 0.35, 0.44}},
        {{0.2, 0.35, 0.44}, {-0.25, 0.2, 0.58}},
        {{-0.25, 0.2, 0.58}, {-0.1, -0.4, 0.37}}};
    for (const char* type : {"subdivision", "interior"}) {
        mesh.m_offset_params.stencil_type = type;
        for (const int k : std::string(type) == "subdivision" ? std::vector<int>{0, 1, 2}
                                                              : std::vector<int>{1, 2, 5}) {
            mesh.m_offset_params.stencil_order = k;
            double by_hand = 0., by_term = 0.;
            for (const auto& [q1, q2] : others) {
                by_hand += face_term_by_hand(mesh, *pot, x, q1, q2);
                by_term += mesh.face_offset_term(*pot, x, q1, q2);
            }
            INFO(type << " stencil_order " << k);
            CHECK(by_hand > 10.); // the fixture really is off the level set
            CHECK(by_term == Catch::Approx(by_hand).epsilon(1e-12));
        }
    }
    // EXPERIMENTAL_stencil_type "fem": the same measure, the mean weighted by the points' lumped
    // area weights (fem_face_stencil_weights()), by hand.
    mesh.m_offset_params.stencil_type = "fem";
    for (const int k : {1, 2, 3, 5}) {
        mesh.m_offset_params.stencil_order = k;
        const auto& st = fem_face_stencil(k);
        const auto& mu = fem_face_stencil_weights(k);
        double by_hand = 0., by_term = 0.;
        for (const auto& [q1, q2] : others) {
            double m = 0.;
            for (size_t i = 0; i < st.size(); ++i) {
                const auto& w = st[i];
                const double r =
                    pot->relative_residual(w[0] * x + w[1] * q1 + w[2] * q2) / kEnergyFrac;
                m += mu[i] * r * r;
            }
            by_hand += m;
            by_term += mesh.face_offset_term(*pot, x, q1, q2);
        }
        INFO("fem stencil_order " << k);
        CHECK(by_hand > 10.);
        CHECK(by_term == Catch::Approx(by_hand).epsilon(1e-12));
    }
}

TEST_CASE("per-tet-energy", "[offset][3d]")
{
    // tet_energy() against its definition computed by hand: (w / s^3) vol AMIPS^3 for every
    // cell, plus the band term b = vol (mean corner d - delta) / delta for a band cell; MAX_ENERGY
    // for a degenerate cell. Four cells around the edge (a, b): 0 and 1 band, 2 background, 3
    // input complex. At (w, s) = (1, stop_energy 3), where both terms matter, (1, 100) and the
    // default w at 100. Under both band rules, "corner_bound" (the default until 2026-10-29) and
    // "exact": above the triangle's interior d is affine, so the exact integral of d over a cell
    // is its volume times the corner mean.
    // Lifted 0.25 above the level set, so the band cells' mean distance is off it.
    Eigen::MatrixXd V(6, 3);
    V << 0., 0., 0.37, // a
        0., 0., 1.13, // b
        0.4, 0., 0.75, // c0
        0., 0.4, 0.8, // c1
        -0.4, 0., 0.7, // c2
        0., -0.4, 0.75; // c3
    const int a = 0, b = 1, c0 = 2, c1 = 3, c2 = 4, c3 = 5;
    const std::vector<int> labels = {2, 2, 0, 1};
    for (const auto& [rule, w, s] : std::vector<std::tuple<std::string, double, double>>{
             {"corner_bound", 1., 3.},
             {"corner_bound", 1., 100.},
             {"corner_bound", Parameters().offset_amips_weight, 100.},
             {"exact", 1., 3.},
             {"exact", 1., 100.},
             {"exact", Parameters().offset_amips_weight, 100.}}) {
        Parameters param;
        param.band_volume_rule = rule;
        param.offset_amips_weight = w;
        param.stop_energy = s;
        const auto pot = plane_field();
        auto mesh = energy_mesh(
            param,
            V,
            {{{a, b, c0, c1}}, {{a, b, c1, c2}}, {{a, b, c2, c3}}, {{a, b, c3, c0}}},
            labels,
            pot);
        for (size_t tid = 0; tid < 4; ++tid) {
            // The engine's cell quality, AMIPS^3 from the positions.
            const double a3 = mesh->TetOptimizerMesh::get_quality(mesh->oriented_tet_vids(tid));
            REQUIRE(a3 < TetOptimizerMesh::MAX_ENERGY);
            const auto p = corners(*mesh, tid);
            const double vol = std::abs((p[1] - p[0]).dot((p[2] - p[0]).cross(p[3] - p[0]))) / 6.;
            const double want =
                w / (s * s * s) * vol * a3 + (labels[tid] == 2 ? band_term_by_hand(p) : 0.);
            INFO(rule << ", w " << w << ", s " << s << ", tet " << tid);
            CHECK(mesh->tet_energy(tid) == Catch::Approx(want).epsilon(1e-10));
            if (labels[tid] == 2) CHECK(std::abs(band_term_by_hand(p)) > 1e-3);
        }
        // A degenerate cell: c3 into the plane y = 0 of a, b, c0 and c2 flattens cells 2 and 3.
        mesh->set_vertex_position(size_t(c3), Vector3d(0.2, 0., 0.75));
        for (const size_t tid : {size_t(2), size_t(3)}) {
            REQUIRE(
                mesh->TetOptimizerMesh::get_quality(mesh->oriented_tet_vids(tid)) >=
                TetOptimizerMesh::MAX_ENERGY);
            CHECK(mesh->tet_energy(tid) == TetOptimizerMesh::MAX_ENERGY);
        }
    }
}

TEST_CASE("smoothing-objective-is-the-ring-energy", "[offset][3d]")
{
    // One energy for the smoother and the rules: at every vertex not held on the input, the
    // objective the shared smoother minimises (smoothing_extra_energy(); every caller passes
    // w_amips 0, so the smoother adds no AMIPS term of its own) is the sum of tet_energy() over
    // the vertex's ring -- every term of which moves with the vertex. Two fixtures: the
    // per-tet-energy one (front vertices a, b, c0, c1, c2; c3 on no front face and in no band
    // cell), and a star of eight band cells around a vertex inside the band, which is on no front
    // face but carries the band term of all eight. Each vertex is moved to three nearby positions;
    // the objective's gradient and Hessian against central differences. The engine's ring hook
    // (smoothing_ring_energy(), the projected step's test) is the same ring sum. Under both band
    // rules, "corner_bound" (the default until 2026-10-29) and "exact". Under "exact" the star's
    // band term does not move with its inner vertex (BAND TERM THAT CANCELS, tet_energy()): the
    // eight cells tile the star, whose union is fixed. The objective there leaves it out -- it is
    // the AMIPS term (amips3_energy()) -- so the ring sum less the objective is the band term,
    // which is checked to keep its value and to have no derivatives.
    Eigen::MatrixXd V1(6, 3);
    V1 << 0., 0., 0.37, // a
        0., 0., 1.13, // b
        0.4, 0., 0.75, // c0
        0., 0.4, 0.8, // c1
        -0.4, 0., 0.7, // c2
        0., -0.4, 0.75; // c3
    const std::vector<std::array<int, 4>> T1 = {
        {{0, 1, 2, 3}},
        {{0, 1, 3, 4}},
        {{0, 1, 4, 5}},
        {{0, 1, 5, 2}}};
    // Beyond the apex, where d is curved: above the triangle's interior d is affine, the band
    // term's corner mean is exact there, and the sum over a closed star would not move with its
    // inner vertex at all -- as under "exact", anywhere.
    Eigen::MatrixXd V2(7, 3);
    V2 << 0.05, 0.58, -0.02, // the inner vertex
        0.33, 0.6, 0.01, // +x
        -0.28, 0.61, -0.01, // -x
        0.02, 0.91, 0.03, // +y
        -0.01, 0.31, -0.02, // -y
        0., 0.62, 0.3, // +z
        0.03, 0.6, -0.29; // -z
    V2.rowwise() += kApex.transpose();
    std::vector<std::array<int, 4>> T2;
    for (const int x : {1, 2})
        for (const int y : {3, 4})
            for (const int z : {5, 6}) T2.push_back({{0, x, y, z}});
    struct Fixture
    {
        const Eigen::MatrixXd& V;
        const std::vector<std::array<int, 4>>& T;
        std::vector<int> labels;
        size_t not_front; ///< the one vertex on no front face
        bool has_band_ring; ///< whether that vertex's ring holds band cells
    };
    const std::vector<Fixture> fixtures = {
        {V1, T1, {2, 2, 0, 1}, 5, false},
        {V2, T2, std::vector<int>(8, 2), 0, true}};
    for (size_t fi = 0; fi < fixtures.size(); ++fi) {
        const Fixture& fx = fixtures[fi];
        for (const auto& [rule, w, s] : std::vector<std::tuple<std::string, double, double>>{
                 {"corner_bound", 1., 3.},
                 {"corner_bound", Parameters().offset_amips_weight, 100.},
                 {"exact", 1., 3.},
                 {"exact", Parameters().offset_amips_weight, 100.}}) {
            Parameters param;
            param.band_volume_rule = rule;
            param.offset_amips_weight = w;
            param.stop_energy = s;
            const auto pot = plane_field();
            auto mesh = energy_mesh(param, fx.V, fx.T, fx.labels, pot);
            // What label_offset_boundary() sets in a run: a corner of a live front face.
            for (size_t v = 0; v < size_t(fx.V.rows()); ++v) {
                mesh->m_vertex_extra[v].m_is_on_offset =
                    !mesh->offset_surface_faces_live_at(v).empty();
            }
            for (size_t v = 0; v < size_t(fx.V.rows()); ++v) {
                const std::vector<size_t> ring = mesh->get_one_ring_tids_for_vertex(v);
                const auto ring_energy = [&]() {
                    double e = 0.;
                    for (const size_t tid : ring) e += mesh->tet_energy(tid);
                    return e;
                };
                const bool front = mesh->vertex_carries_offset_term(v);
                INFO(
                    "fixture " << fi << ", " << rule << ", w " << w << ", s " << s << ", vertex "
                               << v << (front ? " (front)" : ""));
                REQUIRE(front == (v != fx.not_front));
                REQUIRE(!mesh->vertex_is_held(v));
                if (v == fx.not_front) {
                    REQUIRE((mesh->band_volume_energy_at(v) != nullptr) == fx.has_band_ring);
                }
                const auto energy = mesh->smoothing_extra_energy(v);
                // Under "exact", fixture 1's inner vertex: its ring's band term does not move with
                // it (band_term_cancels(), the smoother's own test), and the objective is the
                // AMIPS term (amips3_energy()) alone.
                const bool band_fixed = !front && mesh->band_term_cancels(ring);
                REQUIRE(band_fixed == (rule == "exact" && v == fx.not_front && fx.has_band_ring));
                const auto band = band_fixed ? mesh->band_volume_energy_at(v) : nullptr;
                const auto amips = mesh->amips3_energy(v);
                const Vector3d x0 = mesh->m_vertex_attribute[v].m_posf;
                Eigen::VectorXd xv = x0;
                const double e0 = energy->value(xv);
                const double b0 = band ? band->value(xv) : 0.;
                const double d0 = e0 - ring_energy();
                CHECK(
                    d0 ==
                    Catch::Approx(-b0).margin(1e-12 * std::max({1., std::abs(e0), std::abs(b0)})));
                if (band) CHECK(e0 == amips->value(xv));
                for (const Vector3d& dx :
                     {Vector3d(0.01, 0., 0.),
                      Vector3d(0., -0.008, 0.005),
                      Vector3d(-0.004, 0.006, -0.007)}) {
                    mesh->set_vertex_position(v, x0 + dx);
                    for (const size_t tid : ring)
                        REQUIRE(!mesh->is_inverted(mesh->tuple_from_tet(tid)));
                    xv = x0 + dx;
                    const double e = energy->value(xv);
                    CHECK(
                        e - ring_energy() ==
                        Catch::Approx(d0).margin(1e-12 * std::max(1., std::abs(e))));
                    if (band) {
                        CHECK(e == amips->value(xv));
                        CHECK(
                            band->value(xv) ==
                            Catch::Approx(b0).margin(1e-12 * std::max(1., std::abs(b0))));
                    }
                    // The projected step's test is the same ring sum, before and at a candidate.
                    std::vector<TetMesh::Tuple> ring_t;
                    for (const size_t tid : ring) ring_t.push_back(mesh->tuple_from_tet(tid));
                    CHECK(mesh->smoothing_ring_energy(ring_t, false) == ring_energy());
                    CHECK(mesh->smoothing_ring_energy(ring_t, true) == ring_energy());
                }
                mesh->set_vertex_position(v, x0);

                // The objective's derivatives against central differences.
                const double h = 1e-6;
                Eigen::VectorXd g(3);
                Eigen::MatrixXd H(3, 3);
                xv = x0;
                energy->gradient(xv, g);
                energy->hessian(xv, H);
                if (band) {
                    // The objective is the AMIPS term's, and the band part it leaves out has no
                    // derivatives, to the margins the central differences allow.
                    Eigen::VectorXd ga(3), gb(3);
                    Eigen::MatrixXd Ha(3, 3), Hb(3, 3);
                    amips->gradient(xv, ga);
                    amips->hessian(xv, Ha);
                    CHECK(g == ga);
                    CHECK(H == Ha);
                    band->gradient(xv, gb);
                    band->hessian(xv, Hb);
                    CHECK(gb.norm() <= 1e-7 * g.norm());
                    CHECK(Hb.norm() <= 1e-6 * H.norm());
                }
                for (int i = 0; i < 3; ++i) {
                    Eigen::VectorXd xp = xv, xm = xv;
                    xp[i] += h;
                    xm[i] -= h;
                    const double fd = (energy->value(xp) - energy->value(xm)) / (2. * h);
                    CHECK(g[i] == Catch::Approx(fd).epsilon(1e-6).margin(1e-7 * g.norm()));
                    Eigen::VectorXd gp(3), gm(3);
                    energy->gradient(xp, gp);
                    energy->gradient(xm, gm);
                    for (int j = 0; j < 3; ++j) {
                        const double fdh = (gp[j] - gm[j]) / (2. * h);
                        CHECK(H(j, i) == Catch::Approx(fdh).epsilon(1e-5).margin(1e-6 * H.norm()));
                    }
                }
            }
        }
    }
}

TEST_CASE("stencil-order-point-counts-2d", "[offset][2d]")
{
    // The 2D twin of stencil-order-point-counts: the chord stencil the 2D criterion and energy
    // sample, against the counts the design states -- 2 at order 0 (the ends alone), then the
    // vertices of the chord cut into 2^(k-1) pieces plus one midpoint per piece: 3, 5, 9, 17, 33.
    // Also pins stencil_points_per_edge() to for_each_edge_sample().
    Parameters param;
    TopoOffsetTriMesh mesh(param, 0);
    const Vector2d p0(0., 0.), p1(1., 0.5);
    const std::array<int, 6> expected = {{2, 3, 5, 9, 17, 33}};
    for (int k = 0; k < int(expected.size()); ++k) {
        mesh.m_offset_params.stencil_order = k;
        std::vector<std::array<double, 2>> w;
        mesh.for_each_edge_sample(p0, p1, [&](const Vector2d& q, const double wa, const double wb) {
            CHECK((q - (wa * p0 + wb * p1)).norm() <= 1e-15);
            w.push_back({{wa, wb}});
        });
        INFO("stencil_order " << k);
        CHECK(int(w.size()) == expected[size_t(k)]);
        CHECK(mesh.stencil_points_per_edge() == expected[size_t(k)]);
        std::set<long long> seen;
        for (const auto& b : w) {
            CHECK(std::abs(b[0] + b[1] - 1.) <= 1e-14);
            CHECK(b[0] >= -1e-15);
            CHECK(b[1] >= -1e-15);
            seen.insert(llround(b[0] * 1e9));
        }
        CHECK(seen.size() == w.size()); // no repeated sample
    }
    // Order 0 is exactly the two ends.
    mesh.m_offset_params.stencil_order = 0;
    std::vector<Vector2d> pts;
    mesh.for_each_edge_sample(p0, p1, [&](const Vector2d& q, double, double) { pts.push_back(q); });
    REQUIRE(pts.size() == 2);
    CHECK((pts[0] - p0).norm() <= 1e-15);
    CHECK((pts[1] - p1).norm() <= 1e-15);
}

// ---------------------------------------------------------------------------------------------
// The 2D per-cell energy (TopoOffsetTriMesh::tri_energy()), its rules, and the 2D front
// smoother's offset term, on the 2D twin of the 3D fixtures: the euclidean distance to a long
// segment on the x axis, at level delta = 0.5, so relative_residual(q) = (|y| - 0.5) / 0.5 above
// the segment's interior, where d is affine and the band term's corner mean is exact. Beyond its
// end (10, 0) -- x > 10 -- d is the distance to the end, curved, and the corner mean is an upper
// bound that depends on how a region is cut into faces: the swap fixture sits there. front_conv =
// 0.01 (front_conv_frac() 0.02).
// ---------------------------------------------------------------------------------------------

namespace {

const Vector2d kLineEnd(10., 0.);

/// The segment's ends.
Eigen::MatrixXd line_vertices()
{
    Eigen::MatrixXd SV(2, 2);
    SV << -10., 0., kLineEnd.x(), kLineEnd.y();
    return SV;
}

std::shared_ptr<EuclideanOffsetPotential2D> line_field()
{
    auto bvh = std::make_shared<SimplicialComplexBVH>();
    MatrixXi SE(1, 2);
    SE << 0, 1;
    bvh->init(line_vertices(), MatrixXi(0, 4), MatrixXi(0, 3), SE, MatrixXi(0, 1));
    return std::make_shared<EuclideanOffsetPotential2D>(bvh, kEnergyDelta);
}

/// The distance to the segment at a point above its interior or beyond its end (10, 0), the two
/// regions the fixtures use.
double line_distance(const Vector2d& q)
{
    if (q.x() > kLineEnd.x()) return (q - kLineEnd).norm();
    return std::abs(q.y());
}

/// The band term b(t) the energy definition states, computed here from the corners: unsigned area
/// times (mean corner distance - delta) / delta (one segment, so the min over primitives is that
/// segment). The 2D twin of band_term_by_hand().
double band_term_by_hand_2d(const std::array<Vector2d, 3>& p)
{
    const Vector2d u = p[1] - p[0], v = p[2] - p[0];
    const double area = std::abs(u.x() * v.y() - u.y() * v.x()) / 2.;
    double mean = 0.;
    for (const Vector2d& q : p) mean += line_distance(q) / 3.;
    return area * (mean - kEnergyDelta) / kEnergyDelta;
}

/// The face's corner positions, in the mesh's order.
std::array<Vector2d, 3> corners_2d(const TopoOffsetTriMesh& m, const size_t fid)
{
    const auto vs = m.oriented_tri_vids(fid);
    std::array<Vector2d, 3> p;
    for (int j = 0; j < 3; ++j) p[size_t(j)] = m.m_vertex_attribute[vs[size_t(j)]].m_posf;
    return p;
}

/// The chord term O(e) the energy definition states, from the stencil for_each_edge_sample()
/// visits and nothing else: mean over the points of (relative_residual(q) / front_conv_frac())^2.
double edge_term_by_hand(
    const TopoOffsetTriMesh& m,
    const OffsetPotential2D& pot,
    const Vector2d& p0,
    const Vector2d& p1)
{
    double s = 0.;
    int n = 0;
    m.for_each_edge_sample(p0, p1, [&](const Vector2d&, double wa, double wb) {
        const double r = pot.relative_residual(Vector2d(wa * p0 + wb * p1)) / kEnergyFrac;
        s += r * r;
        ++n;
    });
    return s / double(n);
}

/// A 2D mesh of the given faces with the given construction labels on the segment's field and
/// band term (the 2D twin of energy_mesh()). Face i is row i of F, which the caller relies on to
/// look up faces.
std::unique_ptr<TopoOffsetTriMesh> energy_mesh_2d(
    Parameters& param,
    const Eigen::MatrixXd& V,
    const std::vector<std::array<int, 3>>& F,
    const std::vector<int>& labels,
    const std::shared_ptr<EuclideanOffsetPotential2D>& pot)
{
    param.target_distance = kEnergyDelta;
    param.front_conv = kEnergyConv;
    param.stencil_order = 1;
    param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
    auto mesh = std::make_unique<TopoOffsetTriMesh>(param, 0);
    Eigen::MatrixXi Fm(F.size(), 3);
    for (size_t i = 0; i < F.size(); ++i) {
        std::array<int, 3> f = F[i];
        const Vector2d a = V.row(f[0]), b = V.row(f[1]), c = V.row(f[2]);
        const double cross = (b - a).x() * (c - a).y() - (b - a).y() * (c - a).x();
        if (cross < 0.) std::swap(f[1], f[2]); // counter-clockwise
        for (int j = 0; j < 3; ++j) Fm(int(i), j) = f[size_t(j)];
    }
    MatrixSi Tags(int(F.size()), 1);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh->init_from_image(V, Fm, Tags, V_env_dummy, F_env_dummy, {"a"});
    // A piece cut out of a domain, as 3D's energy_mesh(): its outer edges stand for interior
    // edges, not the domain wall, which a run holds to ambient's envelope. Untracked, and with no
    // boundary mask, so no vertex is held.
    for (const auto& e : mesh->get_edges()) {
        mesh->m_edge_attribute[e.eid(*mesh)].m_is_surface_fs = false;
    }
    for (size_t v = 0; v < size_t(V.rows()); ++v) {
        mesh->m_vertex_attribute[v].m_is_on_surface = false;
        mesh->m_vertex_extra[v].m_is_on_region = false;
        mesh->m_vertex_extra[v].m_boundary_labels.clear();
    }
    for (size_t i = 0; i < F.size(); ++i) {
        std::array<size_t, 3> want{
            {size_t(Fm(int(i), 0)), size_t(Fm(int(i), 1)), size_t(Fm(int(i), 2))}};
        auto got = mesh->oriented_tri_vids(i);
        std::sort(want.begin(), want.end());
        std::sort(got.begin(), got.end());
        REQUIRE(got == want);
        REQUIRE(!mesh->is_inverted(i));
        mesh->m_face_extra[i].label = labels[i];
    }
    mesh->m_offset_potential = pot;
    // The band term's primitives on the same segment, built as a run builds them
    // (TopoOffsetTriMesh::init_band_exact()): a lone segment, which bounds no region.
    mesh->m_phi_V = line_vertices();
    mesh->m_phi_E.resize(1, 2);
    mesh->m_phi_E << 0, 1;
    mesh->m_phi_E_inner = {0};
    mesh->init_band_exact();
    REQUIRE(mesh->m_band_exact != nullptr);
    return mesh;
}

/// o, r0, r1, r2, r3: a fan of four faces around o; rows of V.
Eigen::MatrixXd fan_vertices()
{
    Eigen::MatrixXd V(5, 2);
    V << 0., 0.5, // o
        0.4, 0.45, // r0
        0.05, 0.9, // r1
        -0.4, 0.55, // r2
        0.02, 0.12; // r3
    return V;
}

} // namespace

TEST_CASE("edge-term-is-the-stencil-mean-2d", "[offset][2d]")
{
    // The 2D twin of face-term-is-the-stencil-mean: edge_offset_term(), the chord measure the
    // exit, the refinement and the frames read, is its definition computed by hand from the
    // stencil for_each_edge_sample() visits, at stencil orders 0 (ends only), 1 and 2, with three
    // chords around a vertex placed above and below the level set. 2D has the one stencil type.
    Parameters param;
    param.target_distance = kEnergyDelta;
    param.front_conv = kEnergyConv;
    TopoOffsetTriMesh mesh(param, 0);
    const auto pot = line_field();
    REQUIRE(std::abs(mesh.m_offset_params.front_conv_frac() - kEnergyFrac) <= 1e-15);
    REQUIRE(mesh.offset_term_weight() == Catch::Approx(1. / (kEnergyFrac * kEnergyFrac)));

    const Vector2d x(0.1, 0.53);
    const std::vector<Vector2d> others = {{0.4, 0.61}, {-0.25, 0.44}, {0.05, 0.37}};
    for (const int k : {0, 1, 2}) {
        mesh.m_offset_params.stencil_order = k;
        double by_hand = 0., by_term = 0.;
        for (const Vector2d& q1 : others) {
            by_hand += edge_term_by_hand(mesh, *pot, x, q1);
            by_term += mesh.edge_offset_term(*pot, x, q1);
        }
        INFO("stencil_order " << k);
        CHECK(by_hand > 10.); // the fixture really is off the level set
        CHECK(by_term == Catch::Approx(by_hand).epsilon(1e-12));
    }
}

TEST_CASE("per-tri-energy", "[offset][2d]")
{
    // The 2D twin of per-tet-energy: tri_energy() against its definition computed by hand,
    // (w / s^3) area AMIPS^3 for every face, plus the band term b = area (mean corner d - delta) /
    // delta for a band face; MAX_ENERGY for an inverted face (the 2D engine scores a flat or
    // inverted face MAX_ENERGY). Four faces around o: f0 = (o, r0, r1) and f1 = (o, r1, r2) band,
    // f2 = (o, r2, r3) background, f3 = (o, r3, r0) input complex. At (w, s) = (1, stop_energy 3),
    // where both terms matter, (1, 100) and the default w at 100. Under both band rules,
    // "corner_bound" and "exact": above the segment's interior d is affine, so the exact integral
    // of d over a face is its area times the corner mean. The area by hand is the determinant's;
    // the energy's comes from the AMIPS and the edge lengths (area_amips3()).
    const Eigen::MatrixXd V = fan_vertices();
    const int o = 0, r0 = 1, r1 = 2, r2 = 3, r3 = 4;
    const std::vector<int> labels = {2, 2, 0, 1};
    for (const auto& [rule, w, s] : std::vector<std::tuple<std::string, double, double>>{
             {"corner_bound", 1., 3.},
             {"corner_bound", 1., 100.},
             {"corner_bound", Parameters().offset_amips_weight, 100.},
             {"exact", 1., 3.},
             {"exact", 1., 100.},
             {"exact", Parameters().offset_amips_weight, 100.}}) {
        Parameters param;
        param.band_volume_rule = rule;
        param.offset_amips_weight = w;
        param.stop_energy = s;
        const auto pot = line_field();
        auto mesh = energy_mesh_2d(
            param,
            V,
            {{{o, r0, r1}}, {{o, r1, r2}}, {{o, r2, r3}}, {{o, r3, r0}}},
            labels,
            pot);
        for (size_t fid = 0; fid < 4; ++fid) {
            // The engine's face quality, AMIPS2D from the positions.
            const double a = mesh->TriOptimizerMesh::get_quality(fid);
            REQUIRE(a < TriOptimizerMesh::MAX_ENERGY);
            const auto p = corners_2d(*mesh, fid);
            const Vector2d u = p[1] - p[0], v = p[2] - p[0];
            const double area = std::abs(u.x() * v.y() - u.y() * v.x()) / 2.;
            const double want = w / (s * s * s) * area * a * a * a +
                                (labels[fid] == 2 ? band_term_by_hand_2d(p) : 0.);
            INFO(rule << ", w " << w << ", s " << s << ", face " << fid);
            CHECK(mesh->tri_energy(fid) == Catch::Approx(want).epsilon(1e-10));
            if (labels[fid] == 2) CHECK(std::abs(band_term_by_hand_2d(p)) > 1e-3);
            // Without the band term (what an operation's sums read where it cancels): the AMIPS
            // term alone.
            CHECK(
                mesh->tri_energy(fid, false) ==
                Catch::Approx(w / (s * s * s) * area * a * a * a).epsilon(1e-10));
        }
        // An inverted face: r3 across the line through r0, o and r2 turns faces 2 and 3 over.
        mesh->set_vertex_position(size_t(r3), Vector2d(0., 0.75));
        for (const size_t fid : {size_t(2), size_t(3)}) {
            REQUIRE(mesh->TriOptimizerMesh::get_quality(fid) >= TriOptimizerMesh::MAX_ENERGY);
            CHECK(mesh->tri_energy(fid) == TriOptimizerMesh::MAX_ENERGY);
        }
    }
}

TEST_CASE("swap-edge-2d-on-energy", "[offset][2d]")
{
    // The 2D twin of swap-face-gate-on-energy, on 2D's only swap, the edge flip: the rule
    // (TopoOffsetTriMesh::swap_edge_after()) compares the sum of the energy over the two new faces
    // with the sum over the two old ones, not AMIPS. Two equilateral triangles glued on (a, b),
    // beyond the segment's end, their axis (c, d) on the ray from the end: AMIPS is 2 on both, its
    // minimum, so the flip raises AMIPS and the engine's AMIPS rule (switched off,
    // swap_quality_allowed()) would refuse it. d, the distance to the end, is linear along the
    // axis and convex across it, so the band term's corner mean -- the integral of the linear
    // interpolant of d -- is lower when the faces share (c, d) than when they share (a, b): with
    // both faces band the energy's sum falls and the rule admits the flip. With both faces
    // background the energy is the AMIPS term alone and the flip is refused. That is
    // "corner_bound". Under "exact" the band term is the integral of d over the faces' union, which
    // the flip keeps: the band sums agree, the energy rises with AMIPS, and the flip is refused on
    // the band too. The whole engine swap runs (TriMesh::swap_edge()); the engine's swap pass,
    // whose scheduler drops a flip that does not lower max AMIPS, is not involved.
    const auto pot = line_field();
    const double h = 0.2, k = std::sqrt(3.) * h;
    const Vector2d m = kLineEnd + Vector2d(0.6, 0.);
    Eigen::MatrixXd V(4, 2);
    V.row(0) = (m + Vector2d(0., h)).transpose(); // a
    V.row(1) = (m - Vector2d(0., h)).transpose(); // b
    V.row(2) = (m + Vector2d(k, 0.)).transpose(); // c, on the ray from the end
    V.row(3) = (m - Vector2d(k, 0.)).transpose(); // d, on the ray from the end
    const int a = 0, b = 1, c = 2, d = 3;
    const std::vector<std::array<int, 3>> FA = {{{a, b, c}}, {{b, a, d}}};
    const std::vector<std::array<int, 3>> FB = {{{c, d, a}}, {{d, c, b}}};

    for (const auto& [rule, x] : std::vector<std::pair<std::string, int>>{
             {"corner_bound", 2},
             {"corner_bound", 0},
             {"exact", 2},
             {"exact", 0}}) {
        INFO(rule << ", label " << x);
        const bool admits = rule == "corner_bound" && x == 2;
        Parameters pa, pb;
        pa.band_volume_rule = pb.band_volume_rule = rule;
        auto A = energy_mesh_2d(pa, V, FA, {x, x}, pot);
        auto B = energy_mesh_2d(pb, V, FB, {x, x}, pot);
        // The engine's AMIPS rules admit everything (3D's loop rules, op-rules-switch).
        CHECK(A->collapse_quality_allowed(0, 1, 1e30, 2.));
        CHECK(A->swap_quality_allowed(1e30, 2., false));
        double amips_a = 0., amips_b = 0., energy_a = 0., energy_b = 0., band_a = 0., band_b = 0.;
        for (size_t f = 0; f < 2; ++f) {
            amips_a = std::max(amips_a, A->TriOptimizerMesh::get_quality(f));
            energy_a += A->tri_energy(f);
            band_a += A->tri_energy(f) - A->tri_energy(f, false);
            amips_b = std::max(amips_b, B->TriOptimizerMesh::get_quality(f));
            energy_b += B->tri_energy(f);
            band_b += B->tri_energy(f) - B->tri_energy(f, false);
        }
        // The premises: AMIPS alone refuses this flip, and the energy admits it on the band under
        // "corner_bound" alone. Under "exact" the band sums agree.
        REQUIRE(amips_a == Catch::Approx(2.).epsilon(1e-9));
        REQUIRE(amips_b > amips_a);
        REQUIRE((energy_b < energy_a) == admits);
        if (rule == "exact" && x == 2) {
            CHECK(std::abs(band_a) > 1e-4);
            CHECK(band_b == Catch::Approx(band_a).margin(1e-12 * std::max(1., std::abs(band_a))));
        }

        const auto [edge, eid] = A->tuple_from_edge(std::array<size_t, 2>{{size_t(a), size_t(b)}});
        (void)eid;
        const int refused0 = A->iter_cnt_swap_energy_reject.load();
        std::vector<TopoOffsetTriMesh::Tuple> new_faces;
        CHECK(A->swap_edge(edge, new_faces) == admits);
        CHECK(A->iter_cnt_swap_energy_reject.load() - refused0 == (admits ? 0 : 1));
        if (!admits) continue;
        double energy_new = 0.;
        size_t n_new = 0;
        for (const auto& f : A->get_faces()) {
            const auto vs = A->oriented_tri_vids(f.fid(*A));
            CHECK(std::count(vs.begin(), vs.end(), size_t(c)) == 1);
            CHECK(std::count(vs.begin(), vs.end(), size_t(d)) == 1);
            energy_new += A->tri_energy(f.fid(*A));
            ++n_new;
        }
        CHECK(n_new == 2);
        CHECK(energy_new == Catch::Approx(energy_b).epsilon(1e-12));
    }
}

TEST_CASE("exact-band-offset-side-inward-and-outward-2d", "[offset][2d][exact_band]")
{
    // The 2D twin of exact-band-offset-side-inward-and-outward: the exact rule's band integral
    // counts the offset side of the input only (ExactBandIntegral2D's class doc): outside the
    // selection for direction out (sigma +1 against its faces), inside it for in (sigma -1 against
    // the selection, whose boundary is the complex). On a 3 x 3 grid of unit squares with the
    // center square as tag_0, a triangle just inside tag_0 and its mirror just outside, both within
    // delta of the edge x = 0.5: the band side gives the unclipped integral, the other side 0.
    Eigen::MatrixXd V(16, 2);
    const auto vid = [](int i, int j) { return i + 4 * j; };
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < 4; ++i) V.row(vid(i, j)) << i - 1.5, j - 1.5;
    }
    std::vector<std::array<int, 3>> F;
    std::vector<int> center;
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            if (i == 1 && j == 1) center.push_back(int(F.size()));
            F.push_back({{vid(i, j), vid(i + 1, j), vid(i + 1, j + 1)}}); // counter-clockwise
            if (i == 1 && j == 1) center.push_back(int(F.size()));
            F.push_back({{vid(i, j), vid(i + 1, j + 1), vid(i, j + 1)}});
        }
    }
    Eigen::MatrixXi Fm(int(F.size()), 3);
    for (size_t i = 0; i < F.size(); ++i) {
        for (int j = 0; j < 3; ++j) Fm(int(i), j) = F[i][size_t(j)];
    }
    MatrixSi Tags(int(F.size()), 1);
    for (const int f : center) Tags.coeffRef(f, 0) = 1;

    const double delta = 0.2;
    const std::array<Vector2d, 3> inside = {{{0.45, -0.1}, {0.45, 0.1}, {0.35, 0.}}};
    std::array<Vector2d, 3> outside = inside;
    for (Vector2d& q : outside) q.x() = 1. - q.x();

    for (const bool inward : {true, false}) {
        Parameters param;
        param.offsets.emplace_back().direction =
            inward ? Parameters::Offset::Direction::In : Parameters::Offset::Direction::Out;
        param.band_volume_rule = "exact";
        param.target_distance = delta;
        param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
        TopoOffsetTriMesh mesh(param, 0);
        MatrixXd V_env;
        MatrixXi F_env;
        mesh.init_from_image(V, Fm, Tags, V_env, F_env, {"tag_0"});
        select_offset(mesh, "tag_0");
        mesh.label_input_complex();
        mesh.init_input_complex_bvh();
        mesh.init_offset_potential();
        REQUIRE(mesh.m_band_exact);
        const ExactBandIntegral2D plain(mesh.m_phi_V, mesh.m_phi_E, mesh.m_phi_P);
        const auto& band = inward ? inside : outside;
        const auto& far_side = inward ? outside : inside;
        INFO((inward ? "direction in" : "direction out"));
        const double J_band = mesh.m_band_exact->value(band, delta);
        CHECK(J_band < 0.);
        CHECK(J_band == plain.value(band, delta));
        CHECK(mesh.m_band_exact->value(far_side, delta) == 0.);
        CHECK(plain.value(far_side, delta) < 0.);
    }
}

TEST_CASE("smoothing-objective-is-the-ring-energy-2d", "[offset][2d]")
{
    // The 2D twin of smoothing-objective-is-the-ring-energy. One energy for the smoother and the
    // rules: at every vertex not held on the input, the objective the shared smoother minimises
    // (smoothing_extra_energy(); every caller passes w_amips 0, so the smoother adds no AMIPS term
    // of its own) is the sum of tri_energy() over the vertex's ring -- every term of which moves
    // with the vertex. Two fixtures: the per-tri-energy fan (front vertices o, r0, r1, r2; r3 on
    // no front chord and in no band face), and a star of six band faces around a vertex inside
    // the band beyond the segment's end, where d is curved, which is on no front chord but
    // carries the band term of all six. Each vertex is moved to three nearby positions; the
    // objective's gradient and Hessian against central differences. Under both band rules,
    // "corner_bound" and "exact", at (w, s) = (1, 3), where both terms matter, and the default w
    // at 100. Under "exact" the star's band term does not move with its inner vertex: the six
    // faces tile the star, whose union is fixed; it is checked to keep its value and to have no
    // derivatives. Where 2D differs: 3D leaves that constant out of the objective (BAND TERM
    // THAT CANCELS, band_term_cancels(), false in 2D), 2D keeps it, so the objective there is the
    // ring sum itself. The engine's ring hook (smoothing_ring_energy(), the projected step's test)
    // is the same ring sum.
    const Eigen::MatrixXd V1 = fan_vertices();
    const std::vector<std::array<int, 3>> F1 = {{{0, 1, 2}}, {{0, 2, 3}}, {{0, 3, 4}}, {{0, 4, 1}}};
    // Beyond the end (10, 0), where d is the distance to the end and curved: above the segment's
    // interior d is affine, the band term's corner mean is exact there, and the sum over a closed
    // star would not move with its inner vertex at all -- as under "exact", anywhere.
    Eigen::MatrixXd V2(7, 2);
    V2 << 0.01, -0.02, // the inner vertex
        0.31, 0.03, // arms, counter-clockwise
        0.17, 0.27, //
        -0.15, 0.24, //
        -0.29, -0.04, //
        -0.12, -0.28, //
        0.2, -0.22;
    V2.rowwise() += (kLineEnd + Vector2d(0.6, 0.1)).transpose();
    std::vector<std::array<int, 3>> F2;
    for (int i = 1; i <= 6; ++i) F2.push_back({{0, i, i % 6 + 1}});
    struct Fixture
    {
        const Eigen::MatrixXd& V;
        const std::vector<std::array<int, 3>>& F;
        std::vector<int> labels;
        size_t not_front; ///< the one vertex on no front chord
        bool has_band_ring; ///< whether that vertex's ring holds band faces
    };
    const std::vector<Fixture> fixtures = {
        {V1, F1, {2, 2, 0, 1}, 4, false},
        {V2, F2, std::vector<int>(6, 2), 0, true}};
    double worst_part[2][2] = {{0., 0.}, {0., 0.}}; // AMIPS, band: gradient, Hessian
    int n_at_floor = 0;
    for (size_t fi = 0; fi < fixtures.size(); ++fi) {
        const Fixture& fx = fixtures[fi];
        for (const auto& [rule, w, s] : std::vector<std::tuple<std::string, double, double>>{
                 {"corner_bound", 1., 3.},
                 {"corner_bound", Parameters().offset_amips_weight, 100.},
                 {"exact", 1., 3.},
                 {"exact", Parameters().offset_amips_weight, 100.}}) {
            Parameters param;
            param.band_volume_rule = rule;
            param.offset_amips_weight = w;
            param.stop_energy = s;
            const auto pot = line_field();
            auto mesh = energy_mesh_2d(param, fx.V, fx.F, fx.labels, pot);
            // What label_offset_boundary() and the operations maintain in a run: an end of a live
            // front chord.
            for (size_t v = 0; v < size_t(fx.V.rows()); ++v) mesh->refresh_offset_membership(v);
            for (size_t v = 0; v < size_t(fx.V.rows()); ++v) {
                const std::vector<size_t> ring = mesh->get_one_ring_fids_for_vertex(v);
                const auto ring_energy = [&]() {
                    double e = 0.;
                    for (const size_t fid : ring) e += mesh->tri_energy(fid);
                    return e;
                };
                const bool front = mesh->vertex_carries_offset_term(v);
                INFO(
                    "fixture " << fi << ", " << rule << ", w " << w << ", s " << s << ", vertex "
                               << v << (front ? " (front)" : ""));
                REQUIRE(front == (v != fx.not_front));
                REQUIRE(!mesh->smoothing_containment_envelope(v)); // no envelope holds it
                if (v == fx.not_front) {
                    REQUIRE((mesh->band_volume_energy_at(v) != nullptr) == fx.has_band_ring);
                }
                const auto energy = mesh->smoothing_extra_energy(v);
                // Under "exact", fixture 1's inner vertex: its ring's band term does not move with
                // it. 2D's objective keeps it (band_term_cancels() is false in 2D).
                const bool band_fixed = rule == "exact" && v == fx.not_front && fx.has_band_ring;
                REQUIRE(!mesh->band_term_cancels(ring));
                const auto band = band_fixed ? mesh->band_volume_energy_at(v) : nullptr;
                const Vector2d x0 = mesh->m_vertex_attribute[v].m_posf;
                Eigen::VectorXd xv = x0;
                const double e0 = energy->value(xv);
                const double b0 = band ? band->value(xv) : 0.;
                const double d0 = e0 - ring_energy();
                CHECK(d0 == Catch::Approx(0.).margin(1e-12 * std::max(1., std::abs(e0))));
                if (band) CHECK(std::abs(b0) > 1e-3); // the constant is not 0
                for (const Vector2d& dx :
                     {Vector2d(0.01, 0.), Vector2d(0., -0.008), Vector2d(-0.004, 0.006)}) {
                    mesh->set_vertex_position(v, x0 + dx);
                    for (const size_t fid : ring) REQUIRE(!mesh->is_inverted(fid));
                    xv = x0 + dx;
                    const double e = energy->value(xv);
                    CHECK(
                        e - ring_energy() ==
                        Catch::Approx(d0).margin(1e-12 * std::max(1., std::abs(e))));
                    if (band) {
                        CHECK(
                            band->value(xv) ==
                            Catch::Approx(b0).margin(1e-12 * std::max(1., std::abs(b0))));
                    }
                    // The projected step's test is the same ring sum, before and at a candidate.
                    CHECK(mesh->smoothing_ring_energy(ring, false) == ring_energy());
                    CHECK(mesh->smoothing_ring_energy(ring, true) == ring_energy());
                }
                mesh->set_vertex_position(v, x0);

                // The objective's derivatives against central differences. Besides 3D's margins,
                // the differences' own rounding floor, 50 eps |E| / h: at w 1, s 100 the AMIPS
                // term's weight is 1e-6, and where the band term's gradient cancels (fixture 0's
                // o, with r0, o and r2 on one line; fixture 1's inner vertex under "exact") |g| is
                // ~3e-6 against |E| ~ 0.1, whose value differences round at ~1e-11.
                const double h = 1e-6;
                Eigen::VectorXd g(2);
                Eigen::MatrixXd H(2, 2);
                xv = x0;
                energy->gradient(xv, g);
                energy->hessian(xv, H);
                const double fd_floor = 50. * 2.2e-16 * std::abs(e0) / h;
                if (band) {
                    // The constant band part has no derivatives, to the margins the central
                    // differences allow.
                    Eigen::VectorXd gb(2);
                    Eigen::MatrixXd Hb(2, 2);
                    band->gradient(xv, gb);
                    band->hessian(xv, Hb);
                    CHECK(gb.norm() <= 1e-7 * g.norm());
                    CHECK(Hb.norm() <= 1e-6 * H.norm());
                }
                for (int i = 0; i < 2; ++i) {
                    Eigen::VectorXd xp = xv, xm = xv;
                    xp[i] += h;
                    xm[i] -= h;
                    const double fd = (energy->value(xp) - energy->value(xm)) / (2. * h);
                    CHECK(
                        g[i] == Catch::Approx(fd).epsilon(1e-6).margin(
                                    std::max(1e-7 * g.norm(), fd_floor)));
                    Eigen::VectorXd gp(2), gm(2);
                    energy->gradient(xp, gp);
                    energy->gradient(xm, gm);
                    for (int j = 0; j < 2; ++j) {
                        const double fdh = (gp[j] - gm[j]) / (2. * h);
                        CHECK(H(j, i) == Catch::Approx(fdh).epsilon(1e-5).margin(1e-6 * H.norm()));
                    }
                }
                // Beyond 3D's test: each part on its own, the AMIPS term (amips3_energy()) and the
                // band term (band_volume_energy_at()), so a part small beside the other is judged
                // at its own scale: |fd - g| <= 1e-6 |g| + floor_g and |fd - H| <= 1e-5 |H| +
                // floor_H, with the differences' rounding floors, 50 eps |E| / h from the part's
                // value and 50 eps |E| / (L h) from its gradient, whose face terms are about
                // |E| / L and may cancel (L the longest edge at v). The relative errors of the
                // parts whose |g| is above 1e3 floor_g are printed; the others' gradient is 0 to
                // rounding (the band part at fixture 0's o).
                double L = 0.;
                for (const size_t fid : ring) {
                    for (const size_t u : mesh->oriented_tri_vids(fid)) {
                        L = std::max(L, (mesh->m_vertex_attribute[u].m_posf - x0).norm());
                    }
                }
                std::vector<std::shared_ptr<polysolve::nonlinear::Problem>> parts = {
                    mesh->amips3_energy(v)};
                if (!band_fixed) {
                    if (const auto bv = mesh->band_volume_energy_at(v)) parts.push_back(bv);
                }
                for (size_t pi = 0; pi < parts.size(); ++pi) {
                    auto& part = *parts[pi];
                    Eigen::VectorXd gq(2);
                    Eigen::MatrixXd Hq(2, 2);
                    part.gradient(xv, gq);
                    part.hessian(xv, Hq);
                    const double floor_g = 50. * 2.2e-16 * std::abs(part.value(xv)) / h;
                    const double floor_H = floor_g / L;
                    Eigen::Vector2d fg;
                    Eigen::Matrix2d fH;
                    for (int i = 0; i < 2; ++i) {
                        Eigen::VectorXd xp = xv, xm = xv, gp(2), gm(2);
                        xp[i] += h;
                        xm[i] -= h;
                        fg[i] = (part.value(xp) - part.value(xm)) / (2. * h);
                        part.gradient(xp, gp);
                        part.gradient(xm, gm);
                        fH.col(i) = (gp - gm) / (2. * h);
                    }
                    const double dg = (fg - Eigen::Vector2d(gq)).norm();
                    const double dH = (fH - Eigen::Matrix2d(Hq)).norm();
                    INFO(
                        (pi == 0 ? "AMIPS" : "band")
                        << " part: |fd - g| " << dg << " of |g| " << gq.norm() << ", |fd - H| "
                        << dH << " of |H| " << Hq.norm());
                    CHECK(dg <= 1e-6 * gq.norm() + floor_g);
                    CHECK(dH <= 1e-5 * Hq.norm() + floor_H);
                    if (gq.norm() > 1e3 * floor_g) {
                        worst_part[pi][0] = std::max(worst_part[pi][0], dg / gq.norm());
                        worst_part[pi][1] = std::max(worst_part[pi][1], dH / Hq.norm());
                    } else {
                        ++n_at_floor;
                    }
                }
            }
        }
    }
    std::printf(
        "smoothing-objective-is-the-ring-energy-2d: max relative error, AMIPS part: gradient %.1e "
        "Hessian %.1e; band part: gradient %.1e Hessian %.1e; %d parts with |g| at the rounding "
        "floor\n",
        worst_part[0][0],
        worst_part[0][1],
        worst_part[1][0],
        worst_part[1][1],
        n_at_floor);
}

TEST_CASE("swap-candidate-record", "[offset][3d]")
{
    // The swap's candidate cells (TopoOffsetTetMesh::candidate_energy()) against the swapped mesh
    // itself: mesh A is the ring before the swap, mesh B the cells after it, built separately with
    // the labels the swap gives them, and every cell of B scored on A must read what B reads from
    // its own labels (tet_energy()) -- the label a candidate takes is the whole of what the swap's
    // record supplies. A 4-4 surface flip, a 5-6 surface flip under both of its fans, a 3-2
    // surface flip, each under four side labelings; an interior 4-4 swap of a band ring; a face
    // swap of a band pair and of a background pair. A 3-2 fills no record (it has no case search),
    // so its candidates are not read: for it only the band term is checked. For the 4-4s and 5-6s
    // the case search's score is checked too: op_case 0 is the sum of tet_energy() over A's cells,
    // a candidate the sum of candidate_energy() over B's cells.
    // Under both band rules, "corner_bound" (the default until 2026-10-29) and "exact"; under
    // "exact" the interior swap and the band face swap leave the band term out of every sum, and
    // the term they leave out is the same before and after.
    const auto pot = plane_field();
    const auto ring_V = [](int k) {
        Eigen::MatrixXd V(2 + k, 3);
        V.row(0) << 0.02, -0.01, 0.12;
        V.row(1) << -0.01, 0.02, 0.88;
        for (int i = 0; i < k; ++i) {
            const double t = 2. * M_PI * i / k;
            V.row(2 + i) << 0.4 * std::cos(t), 0.4 * std::sin(t), 0.5 + 0.03 * i;
        }
        return V;
    };
    const int a = 0, b = 1;
    using K = TopoOffsetTetMesh::OpKind;
    // search: 0 none (3-2, face swap), 4 swap_edge_44_energy(), 5 swap_edge_56_energy().
    // kind: the operation the before-hook runs under. The hooks read it (current_op_kind(), set
    // by the engine at the operation's attempt: a 3-2 fills no record); the test reports the
    // attempt itself, as the engine does, or the hooks would read the kind of this thread's last
    // operation in an earlier test.
    const auto check =
        [&](const Eigen::MatrixXd& V,
            const std::vector<std::array<int, 4>>& TA,
            const std::vector<int>& labA,
            const std::vector<std::array<int, 4>>& TB,
            const std::vector<int>& labB,
            const int search,
            const K kind,
            const std::function<void(TopoOffsetTetMesh&, const std::vector<size_t>&)>& before) {
            for (const std::string rule : {"corner_bound", "exact"}) {
                INFO(rule);
                Parameters pa, pb;
                pa.band_volume_rule = pb.band_volume_rule = rule;
                auto A = energy_mesh(pa, V, TA, labA, pot);
                auto B = energy_mesh(pb, V, TB, labB, pot);
                std::vector<size_t> tids(TA.size());
                std::iota(tids.begin(), tids.end(), size_t(0));
                A->op_event(kind, TopoOffsetTetMesh::OpEvent::attempt);
                before(*A, tids);
                // BAND TERM THAT CANCELS (tet_energy()): under "exact" a swap of band cells keeps
                // their union, so its band term is the same before and after, and the record
                // leaves it out of both sums.
                const bool cancels = A->band_term_cancels(tids);
                const bool all_band =
                    std::all_of(labA.begin(), labA.end(), [](int l) { return l == 2; });
                REQUIRE(cancels == (rule == "exact" && all_band));
                std::vector<std::array<size_t, 4>> cells_b;
                double sum_b = 0., band_b = 0.;
                for (size_t tb = 0; tb < TB.size(); ++tb) {
                    const auto vs = B->oriented_tet_vids(tb);
                    const double truth = B->tet_energy(tb, !cancels);
                    INFO("new cell " << tb);
                    if (kind != K::swap_32)
                        CHECK(A->candidate_energy(vs) == Catch::Approx(truth).epsilon(1e-12));
                    cells_b.push_back(vs);
                    sum_b += truth;
                    band_b += B->tet_energy(tb) - B->tet_energy(tb, false);
                }
                std::vector<std::array<size_t, 4>> cells_a;
                double sum_a = 0., band_a = 0.;
                for (const size_t t : tids) {
                    cells_a.push_back(A->oriented_tet_vids(t));
                    sum_a += A->tet_energy(t, !cancels);
                    band_a += A->tet_energy(t) - A->tet_energy(t, false);
                }
                if (cancels) {
                    CHECK(std::abs(band_a) > 1e-4); // the term left out is not 0
                    CHECK(
                        band_b ==
                        Catch::Approx(band_a).margin(1e-12 * std::max(1., std::abs(band_a))));
                }
                if (search == 0) continue;
                const auto score = [&](const std::vector<std::array<size_t, 4>>& cells,
                                       int op_case) {
                    return search == 4 ? A->swap_edge_44_energy(cells, op_case)
                                       : A->swap_edge_56_energy(cells, op_case);
                };
                CHECK(score(cells_a, 0) == sum_a);
                CHECK(score(cells_b, 1) == Catch::Approx(sum_b).epsilon(1e-12));
            }
        };
    const std::vector<std::pair<int, int>> sides = {{2, 0}, {0, 2}, {2, 1}, {1, 2}};

    // 4-4 flip of (a,b) onto (c0,c2): sides are the arcs {c1} and {c3}.
    {
        const auto V = ring_V(4);
        const int c0 = 2, c1 = 3, c2 = 4, c3 = 5;
        const std::vector<std::array<int, 4>> TA = {
            {{a, b, c0, c1}},
            {{a, b, c1, c2}},
            {{a, b, c2, c3}},
            {{a, b, c3, c0}}};
        const std::vector<std::array<int, 4>> TB = {
            {{a, c0, c1, c2}},
            {{b, c0, c1, c2}},
            {{a, c0, c2, c3}},
            {{b, c0, c2, c3}}};
        for (const auto& [x1, x2] : sides) {
            INFO("4-4 flip, sides " << x1 << " / " << x2);
            check(
                V,
                TA,
                {x1, x1, x2, x2},
                TB,
                {x1, x1, x2, x2},
                4,
                K::swap_44,
                [&](auto& m, const auto& tids) {
                    REQUIRE(
                        m.swap_before_surface(tids, size_t(a), size_t(b), size_t(c0), size_t(c2)));
                });
        }
    }
    // 5-6 flip of (a,b) onto (r0,r2): sides are the arcs {r1} and {r3, r4}. The case search
    // offers two fans that make (r0,r2), with apex r0 and with apex r2; both are checked.
    {
        const auto V = ring_V(5);
        const int r0 = 2, r1 = 3, r2 = 4, r3 = 5, r4 = 6;
        const std::vector<std::array<int, 4>> TA = {
            {{a, b, r0, r1}},
            {{a, b, r1, r2}},
            {{a, b, r2, r3}},
            {{a, b, r3, r4}},
            {{a, b, r4, r0}}};
        const std::vector<std::array<int, 4>> fan_r0 = {
            {{a, r0, r1, r2}},
            {{b, r0, r1, r2}},
            {{a, r0, r2, r3}},
            {{b, r0, r2, r3}},
            {{a, r0, r3, r4}},
            {{b, r0, r3, r4}}};
        const std::vector<std::array<int, 4>> fan_r2 = {
            {{a, r2, r0, r1}},
            {{b, r2, r0, r1}},
            {{a, r2, r3, r4}},
            {{b, r2, r3, r4}},
            {{a, r2, r4, r0}},
            {{b, r2, r4, r0}}};
        for (const auto& [x1, x2] : sides) {
            INFO("5-6 flip, sides " << x1 << " / " << x2);
            const auto flip = [&](auto& m, const auto& tids) {
                REQUIRE(m.swap_before_surface(tids, size_t(a), size_t(b), size_t(r0), size_t(r2)));
            };
            check(
                V,
                TA,
                {x1, x1, x2, x2, x2},
                fan_r0,
                {x1, x1, x2, x2, x2, x2},
                5,
                K::swap_56,
                flip);
            check(
                V,
                TA,
                {x1, x1, x2, x2, x2},
                fan_r2,
                {x1, x1, x2, x2, x2, x2},
                5,
                K::swap_56,
                flip);
        }
    }
    // 3-2 flip of (a,b) with surface faces (a,b,c0), (a,b,c1): the old cell (a,b,c0,c1) is one
    // side, the cells holding c2 the other, and both new cells take c2's side.
    {
        const auto V = ring_V(3);
        const int c0 = 2, c1 = 3, c2 = 4;
        const std::vector<std::array<int, 4>> TA = {
            {{a, b, c0, c1}},
            {{a, b, c1, c2}},
            {{a, b, c2, c0}}};
        const std::vector<std::array<int, 4>> TB = {{{a, c0, c1, c2}}, {{b, c0, c1, c2}}};
        for (const auto& [x1, x2] : sides) {
            INFO("3-2 flip, sides " << x1 << " / " << x2);
            check(V, TA, {x1, x2, x2}, TB, {x2, x2}, 0, K::swap_32, [&](auto& m, const auto& tids) {
                REQUIRE(m.swap_before_surface(tids, size_t(a), size_t(b), size_t(c0), size_t(c1)));
            });
        }
    }
    // Interior 4-4 swap of a band ring: every new cell takes the ring's one label.
    {
        const auto V = ring_V(4);
        const int c0 = 2, c1 = 3, c2 = 4, c3 = 5;
        const std::vector<std::array<int, 4>> TA = {
            {{a, b, c0, c1}},
            {{a, b, c1, c2}},
            {{a, b, c2, c3}},
            {{a, b, c3, c0}}};
        const std::vector<std::array<int, 4>> TB = {
            {{a, c1, c2, c3}},
            {{b, c1, c2, c3}},
            {{a, c3, c0, c1}},
            {{b, c3, c0, c1}}};
        INFO("interior 4-4");
        check(V, TA, {2, 2, 2, 2}, TB, {2, 2, 2, 2}, 4, K::swap_44, [&](auto& m, const auto& tids) {
            REQUIRE(m.swap_before_interior(tids));
        });
    }
    // Face swap (2-3) of (a,b,c) between apexes d and e.
    {
        Eigen::MatrixXd V(5, 3);
        V << 0.3, 0., 0.5, //
            -0.15, 0.26, 0.52, //
            -0.15, -0.26, 0.48, //
            0.02, 0.01, 0.85, //
            -0.01, -0.02, 0.2;
        const int c = 2, d = 3, e = 4;
        const std::vector<std::array<int, 4>> TA = {{{a, b, c, d}}, {{a, b, c, e}}};
        const std::vector<std::array<int, 4>> TB = {{{a, b, d, e}}, {{b, c, d, e}}, {{c, a, d, e}}};
        for (const int x : {2, 0}) {
            INFO("face swap, label " << x);
            check(V, TA, {x, x}, TB, {x, x, x}, 0, K::swap_face, [&](auto& m, const auto& tids) {
                REQUIRE(m.swap_before_interior(tids));
            });
        }
    }
}

TEST_CASE("surface-flip-membership", "[offset][3d]")
{
    // The engine's whole swap, 3-2, 4-4 and 5-6, on an edge (a,b) between two regions: the tracked
    // triangles (a,b,c) and (a,b,d) are replaced by (a,c,d) and (b,c,d), which are in the input
    // complex I exactly when the replaced ones are. A new tetrahedron is in I exactly when the
    // removed ones on its side of the surface are; where the two new triangles are faces of a
    // removed tetrahedron (a,b,c,d), the 3-2, exactly when the other removed ones are. The two
    // sides carry the tags {a} and {b} and every pair of different labels, and once no label but
    // the replaced triangles' own 1 (I is the sheet between the regions).
    const size_t a = 0, b = 1, c = 2, d = 3;
    struct Fixture
    {
        std::string name;
        std::vector<Vector3d> V;
        std::vector<std::array<int, 4>> T; // the ring first
        std::vector<int> side; // of each cell, 0 or 1
        std::map<size_t, int> side_of; // of the ring's vertices but c and d, for the new cells
        size_t n_ring, n_new;
    };
    const double q3 = std::sqrt(3.), q6 = std::sqrt(6.);
    std::vector<Fixture> fixtures;
    {
        // Two regular tets on (c,d,e), with apexes a and b, are what the 3-2 makes; a, c and d lie
        // in the plane x = 0, and a cell of (a,b,c,d)'s side is beyond (a,c,d) and (b,c,d).
        const Vector3d vc(0., 0., 0.), vd(0., 1., 0.), va(0., 0.5, q3 / 2.),
            ve(q6 / 3., 0.5, q3 / 6.);
        const Vector3d vb = 2. / 3. * (vc + vd + ve) - va;
        const Vector3d p(-q6 / 3., 0.5, q3 / 6.), q = 2. / 3. * (vb + vc + vd) - va;
        fixtures.push_back(
            {"3-2",
             {va, vb, vc, vd, ve, q, p},
             {{{0, 1, 2, 3}}, {{0, 1, 3, 4}}, {{0, 1, 4, 2}}, {{1, 2, 3, 5}}, {{0, 2, 3, 6}}},
             {0, 1, 1, 0, 0},
             {{4, 1}},
             3,
             2});
    }
    fixtures.push_back(
        {"4-4",
         {{0., 0., 1.3},
          {0., 0., -1.3},
          {0.8, 0., 0.},
          {-0.8, 0., 0.},
          {0., 1., 0.},
          {0., -1., 0.}},
         {{{0, 1, 2, 4}}, {{0, 1, 4, 3}}, {{0, 1, 3, 5}}, {{0, 1, 5, 2}}},
         {0, 0, 1, 1},
         {{4, 0}, {5, 1}},
         4,
         4});
    {
        // the ring c, 4 | d, 5, 6
        std::vector<Vector3d> V = {{0., 0., 2.}, {0., 0., -2.}, {}, {}, {}, {}, {}};
        const std::array<size_t, 5> ring{{2, 4, 3, 5, 6}};
        for (int i = 0; i < 5; ++i) {
            const double t = 2. * M_PI * i / 5.;
            V[ring[size_t(i)]] = Vector3d(std::cos(t), std::sin(t), 0.);
        }
        fixtures.push_back(
            {"5-6",
             V,
             {{{0, 1, 2, 4}}, {{0, 1, 4, 3}}, {{0, 1, 3, 5}}, {{0, 1, 5, 6}}, {{0, 1, 6, 2}}},
             {0, 0, 1, 1, 1},
             {{4, 0}, {5, 1}, {6, 1}},
             5,
             6});
    }
    // The cells' tags {a} and {b} by side; labels, one per cell; sheet: the triangles between the
    // sides carry label 1 of their own. x_min: the box's plane x = x_min.
    const auto make = [&](Parameters& param,
                          const Fixture& fx,
                          const std::vector<int>& labels,
                          const bool sheet,
                          const double x_min) {
        param.envelope_size = 10.; // the envelopes are not what is tested
        param.box_min = Vector3d(x_min, -10., -10.);
        param.box_max = Vector3d(10., 10., 10.);
        Eigen::MatrixXd V(fx.V.size(), 3);
        for (size_t i = 0; i < fx.V.size(); ++i) V.row(int(i)) = fx.V[i].transpose();
        Eigen::MatrixXi T(fx.T.size(), 4);
        MatrixSi Tags(int(fx.T.size()), 2);
        for (size_t i = 0; i < fx.T.size(); ++i) {
            const auto t = positive(V, fx.T[i]);
            for (int j = 0; j < 4; ++j) T(int(i), j) = t[size_t(j)];
            Tags.coeffRef(int(i), fx.side[i]) = 1;
        }
        auto mesh = std::make_unique<TopoOffsetTetMesh>(param, 0);
        MatrixXd V_env_dummy;
        MatrixXi F_env_dummy;
        mesh->init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, {"a", "b"});
        mesh->m_op_rules = TopoOffsetTetMesh::OpRules::TetWild; // as Growth's remeshing swaps
        std::vector<size_t> tids;
        for (size_t i = 0; i < fx.T.size(); ++i) {
            mesh->m_tet_attribute[i].label = labels[i];
            mesh->m_tet_attribute[i].m_quality = mesh->get_quality(mesh->tuple_from_tet(i));
            tids.push_back(i);
        }
        for (const size_t x : {c, d}) {
            const auto [f, fid] = mesh->tuple_from_face(std::array<size_t, 3>{{a, b, x}});
            (void)f;
            REQUIRE(mesh->m_face_attribute[fid].m_is_surface_fs);
            if (sheet) mesh->m_face_extra[fid].label = 1;
        }
        mesh->close_labels(tids);
        return mesh;
    };
    const auto flip = [&](TopoOffsetTetMesh& m, const Fixture& fx, auto& made) {
        const auto e = m.tuple_from_edge({{a, b}});
        return fx.n_ring == 3   ? m.swap_edge(e, made)
               : fx.n_ring == 4 ? m.swap_edge_44(e, made)
                                : m.swap_edge_56(e, made);
    };
    const auto fid_of = [](const TopoOffsetTetMesh& m, const size_t x, const size_t y, size_t z) {
        return std::get<1>(m.tuple_from_face(std::array<size_t, 3>{{x, y, z}}));
    };

    const std::vector<std::array<int, 3>> cases = {
        {{1, 0, 0}},
        {{0, 1, 0}},
        {{2, 0, 0}},
        {{0, 2, 0}},
        {{1, 2, 0}},
        {{2, 1, 0}},
        {{2, 2, 0}},
        {{0, 0, 1}}}; // labels of the two sides; sheet
    for (const Fixture& fx : fixtures) {
        for (const auto& [l0, l1, sheet] : cases) {
            INFO(fx.name << ", labels " << l0 << " / " << l1 << ", sheet " << sheet);
            const std::array<int, 2> lab{{l0, l1}};
            std::vector<int> labels;
            for (const int s : fx.side) labels.push_back(lab[size_t(s)]);
            Parameters param;
            auto m = make(param, fx, labels, sheet, -10.);
            const std::array<CellTag, 2> tag{
                {m->m_tet_attribute[0].tag, m->m_tet_attribute[2].tag}};
            REQUIRE(tag[0] != tag[1]);
            const size_t old_f = fid_of(*m, a, b, c);
            const bool old_in_i = m->m_face_extra[old_f].label == 1;
            REQUIRE((m->m_face_extra[fid_of(*m, a, b, d)].label == 1) == old_in_i);
            const auto old_labels = m->m_face_attribute[old_f].labels();
            std::set<std::array<size_t, 3>> old_faces;
            for (const auto& f : m->get_faces()) {
                auto vs = m->get_face_vids(f);
                std::sort(vs.begin(), vs.end());
                old_faces.insert(vs);
            }

            std::vector<TopoOffsetTetMesh::Tuple> made;
            REQUIRE(flip(*m, fx, made));
            // the cells it made: every cell but the outer ones
            std::vector<size_t> cells;
            for (const auto& t : m->get_tets()) {
                const auto vs = m->oriented_tet_vids(t);
                const auto s = std::find_if(vs.begin(), vs.end(), [&](const size_t v) {
                    return fx.side_of.count(v) != 0;
                });
                if (s != vs.end()) cells.push_back(t.tid(*m));
            }
            REQUIRE(cells.size() == fx.n_new);
            for (const size_t t : cells) {
                int side = -1;
                for (const size_t v : m->oriented_tet_vids(t)) {
                    const auto it = fx.side_of.find(v);
                    if (it == fx.side_of.end()) continue;
                    CHECK((side == -1 || side == it->second));
                    side = it->second;
                }
                const auto& x = m->m_tet_attribute[t];
                CHECK(x.label == lab[size_t(side)]);
                CHECK(x.tag == tag[size_t(side)]);
                // a triangle it makes other than the two is a face of its cells alone
                for (int j = 0; j < 4; ++j) {
                    const auto f = m->tuple_from_face(t, j);
                    auto vs = m->get_face_vids(f);
                    std::sort(vs.begin(), vs.end());
                    if (vs[1] == c && vs[2] == d) continue; // (a,c,d), (b,c,d)
                    if (old_faces.count(vs)) continue;
                    CHECK(!m->m_face_attribute[f.fid(*m)].m_is_surface_fs);
                    CHECK(m->m_face_extra[f.fid(*m)].label == lab[size_t(side)]);
                }
            }
            for (const size_t x : {a, b}) {
                const size_t fid = fid_of(*m, x, c, d);
                CHECK(m->m_face_attribute[fid].m_is_surface_fs);
                CHECK(m->m_face_attribute[fid].labels() == old_labels);
                CHECK((m->m_face_extra[fid].label == 1) == old_in_i);
                // in the regions of the two sides, as the replaced triangles were
                const auto f = std::get<0>(m->tuple_from_face(std::array<size_t, 3>{{x, c, d}}));
                const auto o = f.switch_tetrahedron(*m);
                REQUIRE(o);
                CHECK(
                    std::set<CellTag>{
                        m->m_tet_attribute[f.tid(*m)].tag,
                        m->m_tet_attribute[o->tid(*m)].tag} == std::set<CellTag>{tag[0], tag[1]});
            }
            CHECK(
                (m->m_edge_attribute[m->tuple_from_edge({{c, d}}).eid(*m)].label == 1) == old_in_i);
        }
        // A side whose cells are not all in O or all not: refused, nothing changes.
        {
            INFO(fx.name << ", one side in O and not in O");
            std::vector<int> labels(fx.T.size(), 0);
            labels[2] = 2; // of two or three cells of the second side
            Parameters param;
            auto m = make(param, fx, labels, false, -10.);
            std::vector<TopoOffsetTetMesh::Tuple> made;
            CHECK(!flip(*m, fx, made));
            REQUIRE(m->get_tets().size() == fx.T.size());
            for (size_t t = 0; t < fx.T.size(); ++t)
                CHECK(m->m_tet_attribute[t].label == labels[t]);
        }
    }
    // Growth: the 3-2 with (a,c,d) on the domain boundary, no cell beyond it: the triangle would
    // leave the region {a}, which the replaced triangles are in, and carry the surface's marks in
    // place of the wall's. Refused.
    {
        Fixture fx = fixtures[0];
        fx.V.pop_back();
        fx.T.pop_back();
        fx.side.pop_back();
        Parameters param;
        param.t_ops_grow = true;
        auto m = make(param, fx, {0, 0, 0, 0}, false, 0.);
        const size_t wall = fid_of(*m, a, c, d);
        REQUIRE(m->m_face_attribute[wall].m_is_bbox_fs == 0);
        REQUIRE(!m->m_face_attribute[wall].m_is_surface_fs);
        std::vector<TopoOffsetTetMesh::Tuple> made;
        CHECK(!flip(*m, fx, made));
        const auto& x = m->m_face_attribute[fid_of(*m, a, c, d)];
        CHECK(x.m_is_bbox_fs == 0);
        CHECK(!x.m_is_surface_fs);
    }
}

TEST_CASE("swap-face-gate-on-energy", "[offset][3d]")
{
    // The face swap's gate (TopoOffsetTetMesh::swap_face_before()) compares the sum of the energy
    // over the three new cells with the sum over the two old ones, not AMIPS^3. Two regular tets
    // glued on (a,b,c), beyond the input triangle's apex, their axis (d,e) on a ray from the apex:
    // AMIPS^3 is 27 on both, its minimum, so the swap raises AMIPS and the engine's AMIPS gate
    // refuses it. d, the distance to the apex, is linear along the axis and convex across it, so
    // the band term's corner mean -- the integral of the linear interpolant of d -- is lower when
    // the cells share the edge (d,e) than when they share the face (a,b,c): with both cells band
    // the energy's sum falls and the gate admits the swap. With both cells background the energy
    // is the AMIPS term alone and the swap is refused. The whole engine swap runs, with
    // perform_sanity_checks, so swap_after_cells() applies its rule and compares the gate's score
    // with the mesh. That is "corner_bound" (the default until 2026-10-29). Under "exact" the band
    // term is the integral of d over the cells' union, which the swap keeps (BAND TERM THAT
    // CANCELS, tet_energy()): the band sums agree, the energy rises with AMIPS, and the swap is
    // refused on the band too.
    const auto pot = plane_field();
    const double L = 0.4, h = L * std::sqrt(2. / 3.), R = L / std::sqrt(3.);
    const Vector3d m = kApex + Vector3d(0., 0.6, 0.);
    Eigen::MatrixXd V(5, 3);
    for (int i = 0; i < 3; ++i) {
        const double t = 2. * M_PI * i / 3.;
        V.row(i) = (m + Vector3d(R * std::cos(t), 0., R * std::sin(t))).transpose();
    }
    V.row(3) = (m + Vector3d(0., h, 0.)).transpose();
    V.row(4) = (m - Vector3d(0., h, 0.)).transpose();
    const int a = 0, b = 1, c = 2, d = 3, e = 4;
    const std::vector<std::array<int, 4>> TA = {{{a, b, c, d}}, {{a, b, c, e}}};
    const std::vector<std::array<int, 4>> TB = {{{a, b, d, e}}, {{b, c, d, e}}, {{c, a, d, e}}};

    for (const auto& [rule, x] : std::vector<std::pair<std::string, int>>{
             {"corner_bound", 2},
             {"corner_bound", 0},
             {"exact", 2},
             {"exact", 0}}) {
        INFO(rule << ", label " << x);
        const bool admits = rule == "corner_bound" && x == 2;
        Parameters pa, pb;
        pa.band_volume_rule = pb.band_volume_rule = rule;
        pa.perform_sanity_checks = true;
        auto A = energy_mesh(pa, V, TA, {x, x}, pot);
        auto B = energy_mesh(pb, V, TB, {x, x, x}, pot);
        double amips_a = 0., amips_b = 0., energy_a = 0., energy_b = 0., band_a = 0., band_b = 0.;
        for (size_t t = 0; t < 2; ++t) {
            amips_a = std::max(amips_a, A->TetOptimizerMesh::get_quality(A->oriented_tet_vids(t)));
            energy_a += A->tet_energy(t);
            band_a += A->tet_energy(t) - A->tet_energy(t, false);
        }
        for (size_t t = 0; t < 3; ++t) {
            amips_b = std::max(amips_b, B->TetOptimizerMesh::get_quality(B->oriented_tet_vids(t)));
            energy_b += B->tet_energy(t);
            band_b += B->tet_energy(t) - B->tet_energy(t, false);
        }
        // The premises: AMIPS alone refuses this swap, and the energy admits it on the band under
        // "corner_bound" alone. Under "exact" the band sums agree.
        REQUIRE(amips_a == Catch::Approx(27.).epsilon(1e-9));
        REQUIRE(amips_b > amips_a);
        REQUIRE((energy_b < energy_a) == admits);
        if (rule == "exact" && x == 2) {
            CHECK(std::abs(band_a) > 1e-4);
            CHECK(band_b == Catch::Approx(band_a).margin(1e-12 * std::max(1., std::abs(band_a))));
        }

        std::vector<TopoOffsetTetMesh::Tuple> new_tets;
        const auto [face, fid] =
            A->tuple_from_face(std::array<size_t, 3>{{size_t(a), size_t(b), size_t(c)}});
        (void)fid;
        CHECK(A->swap_face(face, new_tets) == admits);
        CHECK(A->m_swap_scoring_mismatch.load() == 0);
        CHECK(A->m_swap_scoring_checked.load() == (admits ? 1 : 0));
        if (!admits) continue;
        REQUIRE(new_tets.size() == 3);
        double energy_new = 0.;
        for (const auto& t : new_tets) energy_new += A->tet_energy(t.tid(*A));
        CHECK(energy_new == Catch::Approx(energy_b).epsilon(1e-12));
    }
}

TEST_CASE("swap-face-keeps-edge-tags", "[offset][3d]")
{
    // The loop's face swap (TopoOffsetTetMesh::swap_face_before(), the loop's copy of the base's)
    // caches the two cells' edge tags, which the base's swap_face_after() restores on the three
    // new cells. The swap of swap-face-gate-on-energy that the gate admits ("corner_bound", both
    // cells band), with the edge (a,d) tagged order-2 as hold_curves_and_points() tags a curve:
    // after the 2-3 swap the edge keeps its tag and its input, and no other edge has one. Until
    // 2026-11-05 the copy cached no edge tag, and the after hook restored whatever the previous
    // operation on the thread had left in the cache.
    using EdgeTags = TetOptimizerMesh::FeatureEdgeAttributes;
    const auto pot = plane_field();
    const double L = 0.4, h = L * std::sqrt(2. / 3.), R = L / std::sqrt(3.);
    const Vector3d m = kApex + Vector3d(0., 0.6, 0.);
    Eigen::MatrixXd V(5, 3);
    for (int i = 0; i < 3; ++i) {
        const double t = 2. * M_PI * i / 3.;
        V.row(i) = (m + Vector3d(R * std::cos(t), 0., R * std::sin(t))).transpose();
    }
    V.row(3) = (m + Vector3d(0., h, 0.)).transpose();
    V.row(4) = (m - Vector3d(0., h, 0.)).transpose();
    const size_t a = 0, b = 1, c = 2, d = 3, e = 4;
    const std::vector<std::array<int, 4>> TA = {{{0, 1, 2, 3}}, {{0, 1, 2, 4}}};
    Parameters pa;
    pa.band_volume_rule = "corner_bound";
    auto A = energy_mesh(pa, V, TA, {2, 2}, pot);
    A->enable_feature_edge_tracking();
    const auto tags = [&](const size_t p, const size_t q) -> EdgeTags& {
        return A->m_feature_edge_attribute[A->tuple_from_edge({{p, q}}).eid(*A)];
    };
    tags(a, d).add(EdgeTags::order2);
    tags(a, d).labels(EdgeTags::order2) = LabelIds{0};

    std::vector<TopoOffsetTetMesh::Tuple> new_tets;
    const auto [face, fid] = A->tuple_from_face(std::array<size_t, 3>{{a, b, c}});
    (void)fid;
    REQUIRE(A->swap_face(face, new_tets));
    REQUIRE(new_tets.size() == 3);
    CHECK(tags(a, d).has(EdgeTags::order2));
    CHECK(tags(a, d).labels(EdgeTags::order2) == LabelIds{0});
    size_t n_tagged = 0;
    for (const auto& edge : A->get_edges()) {
        n_tagged += A->m_feature_edge_attribute[edge.eid(*A)].is_tagged();
    }
    CHECK(n_tagged == 1);
    CHECK(!tags(d, e).is_tagged());
}

TEST_CASE("swap-44-case-search-on-energy", "[offset][3d]")
{
    // The 4-4 case search (TetMesh::swap_edge_44()) scores the sum of the energy through
    // TopoOffsetTetMesh::swap_edge_44_energy(). An octahedron around the edge (a,b) beyond the
    // input triangle's apex, (a,b) slightly shorter than the other two diagonals (c0,c2) and
    // (c1,c3), so both 4-4 cases raise max AMIPS^3 and the engine's AMIPS search takes neither.
    // (c1,c3) lies on a ray from the apex, along which d is linear, while d is convex across it:
    // the band term's corner mean over the four cells around a diagonal is lowest around (c1,c3)
    // and highest around the longer (c0,c2). With the ring band the energy's sum falls under the
    // case (c1,c3) alone; the engine commits it, the after-hook's rule agrees, and the sanity check
    // compares the case search's score with the mesh. With the ring background the energy is the
    // AMIPS term and nothing is taken. That is "corner_bound" (the default until 2026-10-29).
    // Under "exact" the band term is the integral of d over the ring's union, which every case
    // keeps (BAND TERM THAT CANCELS, tet_energy()): the band sums agree, and nothing is taken on
    // the band either.
    const auto pot = plane_field();
    const double s = 0.2;
    const Vector3d m = kApex + Vector3d(0., 0.6, 0.);
    Eigen::MatrixXd V(6, 3);
    V.row(0) = (m + Vector3d(-0.95 * s, 0., 0.)).transpose(); // a
    V.row(1) = (m + Vector3d(0.95 * s, 0., 0.)).transpose(); // b
    V.row(2) = (m + Vector3d(0., 0., s)).transpose(); // c0
    V.row(3) = (m + Vector3d(0., s, 0.)).transpose(); // c1, on the ray from the apex
    V.row(4) = (m + Vector3d(0., 0., -s)).transpose(); // c2
    V.row(5) = (m + Vector3d(0., -s, 0.)).transpose(); // c3, on the ray from the apex
    const int a = 0, b = 1, c0 = 2, c1 = 3, c2 = 4, c3 = 5;
    const std::vector<std::array<int, 4>> TA = {
        {{a, b, c0, c1}},
        {{a, b, c1, c2}},
        {{a, b, c2, c3}},
        {{a, b, c3, c0}}};
    const std::vector<std::array<int, 4>> T02 = {
        {{a, c0, c1, c2}},
        {{b, c0, c1, c2}},
        {{a, c0, c2, c3}},
        {{b, c0, c2, c3}}};
    const std::vector<std::array<int, 4>> T13 = {
        {{a, c1, c2, c3}},
        {{b, c1, c2, c3}},
        {{a, c3, c0, c1}},
        {{b, c3, c0, c1}}};
    for (const auto& [rule, x] : std::vector<std::pair<std::string, int>>{
             {"corner_bound", 2},
             {"corner_bound", 0},
             {"exact", 2},
             {"exact", 0}}) {
        INFO(rule << ", label " << x);
        const bool takes = rule == "corner_bound" && x == 2;
        const std::vector<int> lab(4, x);
        Parameters pa, p02, p13;
        pa.band_volume_rule = p02.band_volume_rule = p13.band_volume_rule = rule;
        pa.perform_sanity_checks = true;
        auto A = energy_mesh(pa, V, TA, lab, pot);
        auto B02 = energy_mesh(p02, V, T02, lab, pot);
        auto B13 = energy_mesh(p13, V, T13, lab, pot);
        const auto amips_and_sum = [](TopoOffsetTetMesh& mesh) {
            double amips = 0., energy = 0.;
            for (size_t t = 0; t < 4; ++t) {
                amips =
                    std::max(amips, mesh.TetOptimizerMesh::get_quality(mesh.oriented_tet_vids(t)));
                energy += mesh.tet_energy(t);
            }
            return std::make_pair(amips, energy);
        };
        const auto band_sum = [](TopoOffsetTetMesh& mesh) {
            double band = 0.;
            for (size_t t = 0; t < 4; ++t) band += mesh.tet_energy(t) - mesh.tet_energy(t, false);
            return band;
        };
        const auto [amips_a, energy_a] = amips_and_sum(*A);
        const auto [amips_02, energy_02] = amips_and_sum(*B02);
        const auto [amips_13, energy_13] = amips_and_sum(*B13);
        // The premises: AMIPS takes no case; on the band the energy takes (c1,c3) alone under
        // "corner_bound", and under "exact" the band sums agree.
        REQUIRE(amips_02 > amips_a);
        REQUIRE(amips_13 > amips_a);
        REQUIRE((energy_13 < energy_a) == takes);
        REQUIRE(!(energy_02 < energy_a));
        if (rule == "exact" && x == 2) {
            const double band_a = band_sum(*A);
            const double margin = 1e-12 * std::max(1., std::abs(band_a));
            CHECK(std::abs(band_a) > 1e-4);
            CHECK(band_sum(*B02) == Catch::Approx(band_a).margin(margin));
            CHECK(band_sum(*B13) == Catch::Approx(band_a).margin(margin));
        }

        std::vector<TopoOffsetTetMesh::Tuple> new_tets;
        const auto edge = A->tuple_from_edge(std::array<size_t, 2>{{size_t(a), size_t(b)}});
        CHECK(A->swap_edge_44(edge, new_tets) == takes);
        CHECK(A->m_swap_scoring_mismatch.load() == 0);
        CHECK(A->m_swap_scoring_checked.load() == (takes ? 1 : 0));
        if (!takes) continue;
        REQUIRE(new_tets.size() == 4);
        double energy_new = 0.;
        bool has_c1c3 = true;
        for (const auto& t : new_tets) {
            const auto vs = A->oriented_tet_vids(t);
            energy_new += A->tet_energy(t.tid(*A));
            has_c1c3 = has_c1c3 && std::count(vs.begin(), vs.end(), size_t(c1)) == 1 &&
                       std::count(vs.begin(), vs.end(), size_t(c3)) == 1;
        }
        CHECK(has_c1c3);
        CHECK(energy_new == Catch::Approx(energy_13).epsilon(1e-12));
    }
}

TEST_CASE("exact-band-offset-side-inward-and-outward", "[offset][3d][exact_band]")
{
    // The exact rule's band integral counts the offset side of the input only (ExactBandIntegral's
    // class doc): outside the selection for direction out (sigma +1 against its cells), inside it
    // for in (sigma -1 against the selection, whose boundary is the complex). On a 3 x 3 x 3 grid
    // of unit cubes with the center cube as tag_0, a cell just inside tag_0 and its mirror just
    // outside, both within delta of the face x = 0.5: the band side gives the unclipped integral,
    // the other side 0. MEASURED before this test (Geneva base, offset_in, 2026-10-13): the side
    // was read against the selection while the faces were oriented against the region outside
    // it (offset_in's complex until 2026-11), the clip kept the far side, and the band term at
    // construction was 0 against -7.5046.
    Eigen::MatrixXd V(64, 3);
    const auto vid = [](int i, int j, int k) { return i + 4 * j + 16 * k; };
    for (int k = 0; k < 4; ++k) {
        for (int j = 0; j < 4; ++j) {
            for (int i = 0; i < 4; ++i) V.row(vid(i, j, k)) << i - 1.5, j - 1.5, k - 1.5;
        }
    }
    std::vector<std::array<int, 4>> T;
    std::vector<int> center;
    const std::array<std::array<int, 3>, 6> perms = {
        {{{0, 1, 2}}, {{0, 2, 1}}, {{1, 0, 2}}, {{1, 2, 0}}, {{2, 0, 1}}, {{2, 1, 0}}}};
    for (int k = 0; k < 3; ++k) {
        for (int j = 0; j < 3; ++j) {
            for (int i = 0; i < 3; ++i) {
                for (const auto& pm : perms) { // the cube's 6 tets around its main diagonal
                    std::array<int, 3> c = {{i, j, k}};
                    std::array<int, 4> t;
                    t[0] = vid(c[0], c[1], c[2]);
                    for (int s = 0; s < 3; ++s) {
                        ++c[size_t(pm[size_t(s)])];
                        t[size_t(s + 1)] = vid(c[0], c[1], c[2]);
                    }
                    if (i == 1 && j == 1 && k == 1) center.push_back(int(T.size()));
                    T.push_back(positive(V, t));
                }
            }
        }
    }
    Eigen::MatrixXi Tm(int(T.size()), 4);
    for (size_t i = 0; i < T.size(); ++i) {
        for (int j = 0; j < 4; ++j) Tm(int(i), j) = T[i][size_t(j)];
    }
    MatrixSi Tags(int(T.size()), 1);
    for (const int t : center) Tags.coeffRef(t, 0) = 1;

    const double delta = 0.2;
    const std::array<Vector3d, 4> inside = {
        {{0.45, -0.1, -0.1}, {0.45, 0.1, -0.1}, {0.45, 0., 0.1}, {0.35, 0., 0.}}};
    std::array<Vector3d, 4> outside = inside;
    for (Vector3d& q : outside) q.x() = 1. - q.x();

    for (const bool inward : {true, false}) {
        Parameters param;
        param.offsets.emplace_back().direction =
            inward ? Parameters::Offset::Direction::In : Parameters::Offset::Direction::Out;
        param.band_volume_rule = "exact";
        param.target_distance = delta;
        TopoOffsetTetMesh mesh(param, 0);
        MatrixXd V_env;
        MatrixXi F_env;
        mesh.init_from_image(V, Tm, Tags, V_env, F_env, {"tag_0"});
        select_offset(mesh, "tag_0");
        mesh.label_input_complex();
        mesh.init_input_complex_bvh();
        mesh.init_offset_potential();
        REQUIRE(mesh.m_band_exact);
        const ExactBandIntegral plain(mesh.m_phi_V, mesh.m_phi_F);
        const auto& band = inward ? inside : outside;
        const auto& far_side = inward ? outside : inside;
        INFO((inward ? "direction in" : "direction out"));
        const double J_band = mesh.m_band_exact->value(band, delta);
        CHECK(J_band < 0.);
        CHECK(J_band == plain.value(band, delta));
        CHECK(mesh.m_band_exact->value(far_side, delta) == 0.);
        CHECK(plain.value(far_side, delta) < 0.);
    }
}

namespace {
/// Parameters as the app builds them: the spec's defaults injected into `j`, then the bounding
/// box. A default-constructed Parameters leaves most keys unset, and construction reads many.
Parameters construction_params(nlohmann::json j, const Eigen::MatrixXd& V)
{
    j["application"] = "topological_offset";
    j["input"] = "unused.msh";
    if (!j.contains("offsets")) j["offsets"] = nlohmann::json::array({{{"selection", "tag_0"}}});
    const auto spec = jse::embed::wmtk_topological_offset_spec::topological_offset_spec::spec();
    jse::JSE spec_engine;
    spec_engine.strict = true;
    REQUIRE(spec_engine.verify_json(j, spec));
    Parameters param(spec_engine.inject_defaults(j, spec));
    param.init(V.colwise().minCoeff(), V.colwise().maxCoeff());
    return param;
}

nlohmann::json correspondence_json()
{
    return {
        {"offsets",
         nlohmann::json::array(
             {{{"selection", "tag_0"}, {"output_tags", {"offset"}}, {"target_distance", 0.2}}})},
        {"optimize_offset", false},
        {"save_offset_correspondence", true},
        {"label_growth", false}, // its vertices carry no correspondence
        {"num_threads", 0}};
}

/// The marched edges as marching_tets() / marching_tris() pick them: exactly one endpoint labelled
/// 0. Each as (endpoint on the complex, the other endpoint).
template <typename Mesh>
std::vector<std::pair<size_t, size_t>> marched_edges(const Mesh& mesh)
{
    std::vector<std::pair<size_t, size_t>> P;
    for (const auto& e : mesh.get_edges()) {
        const size_t v1 = e.vid(mesh);
        const size_t v2 = e.switch_vertex(mesh).vid(mesh);
        const bool in1 = mesh.m_vertex_extra[v1].label != 0;
        const bool in2 = mesh.m_vertex_extra[v2].label != 0;
        if (in1 != in2) P.emplace_back(in1 ? v1 : v2, in1 ? v2 : v1);
    }
    return P;
}

/**
 * Checks the .msh save_offset_correspondence wrote, read the way the prismatic_mesh component
 * reads it: node k is the node with tag k + 1, the input vertices are the nodes of the tag_0
 * cells, the offset vertices those with corr_input_vid >= 0. The march makes an offset vertex v on
 * the marched edge (c, w), c on the complex, at v = c + t (w - c) with 0 < t < 1: where the
 * sphere trace reached the level set, |d(v) - D| <= sphere_trace_target_rel_tol x D (d the
 * distance to the complex, D = m_construction_distance), otherwise at t = 1/2. Construction only
 * adds vertices, so c and w keep their ids and positions. The fixtures trace every edge.
 */
template <typename Mesh, typename Dist>
void check_correspondence_msh(
    const std::string& file,
    const Mesh& mesh,
    const std::vector<std::pair<size_t, size_t>>& P,
    const size_t n_before,
    const int dim,
    const Dist& dist)
{
    MshData msh;
    msh.load(file);
    const auto& spec = msh.m_spec;

    // nodes, by row = tag - 1
    const size_t n = spec.nodes.num_nodes;
    REQUIRE(n == mesh.get_vertices().size());
    REQUIRE(n == n_before + P.size()); // no embedding split, one vertex per marched edge
    std::vector<Vector3d> pos(n);
    for (const auto& block : spec.nodes.entity_blocks) {
        for (size_t i = 0; i < block.num_nodes_in_block; ++i) {
            const size_t row = block.tags[i] - 1;
            REQUIRE(row < n);
            pos[row] = Vector3d(block.data[3 * i], block.data[3 * i + 1], block.data[3 * i + 2]);
        }
    }

    // corr_input_vid covers every node exactly once, with integer values
    std::vector<int64_t> corr(n, -2);
    size_t n_fields = 0;
    for (const auto& data : spec.node_data) {
        if (data.header.string_tags.front() != "corr_input_vid") continue;
        ++n_fields;
        REQUIRE(data.header.int_tags[1] == 1); // scalar
        REQUIRE(size_t(data.header.int_tags[2]) == n);
        REQUIRE(data.entries.size() == n);
        for (const auto& entry : data.entries) {
            const size_t row = entry.tag - 1;
            REQUIRE(row < n);
            REQUIRE(corr[row] == -2);
            REQUIRE(entry.data.size() == 1);
            REQUIRE(entry.data[0] == std::floor(entry.data[0]));
            corr[row] = int64_t(entry.data[0]);
        }
    }
    REQUIRE(n_fields == 1);

    // cells by physical group name, through the entities
    std::map<int, std::string> group_name;
    for (const auto& g : spec.physical_groups) {
        if (g.dim == dim) group_name[g.tag] = g.name;
    }
    std::map<int, std::string> entity_group;
    const auto add_entities = [&](const auto& entities) {
        for (const auto& ent : entities) {
            REQUIRE(ent.physical_group_tags.size() == 1);
            entity_group[ent.tag] = group_name.at(ent.physical_group_tags.front());
        }
    };
    if (dim == 3) {
        add_entities(spec.entities.volumes);
    } else {
        add_entities(spec.entities.surfaces);
    }
    std::set<size_t> input_nodes, band_nodes;
    for (const auto& block : spec.elements.entity_blocks) {
        REQUIRE(block.entity_dim == dim);
        const std::string& name = entity_group.at(block.entity_tag);
        REQUIRE((name == "ambient" || name == "tag_0" || name == "offset"));
        const size_t stride = size_t(dim) + 2;
        for (size_t i = 0; i < block.num_elements_in_block; ++i) {
            for (size_t j = 1; j < stride; ++j) {
                const size_t row = block.data[stride * i + j] - 1;
                if (name == "tag_0") input_nodes.insert(row);
                if (name == "offset") band_nodes.insert(row);
            }
        }
    }
    REQUIRE(!input_nodes.empty());

    // The offset vertices are exactly the band's vertices off the input, every one labelled 2;
    // every other vertex carries -1.
    std::map<std::pair<size_t, size_t>, size_t> uses;
    for (const auto& e : P) uses[e] = 0;
    const double D = mesh.m_construction_distance;
    const double tol = mesh.m_offset_params.sphere_trace_target_rel_tol * D;
    size_t n_offset = 0;
    for (size_t v = 0; v < n; ++v) {
        const bool offset = band_nodes.count(v) && !input_nodes.count(v);
        CHECK(offset == (mesh.m_vertex_extra[v].label == 2));
        if (!offset) {
            CHECK(corr[v] == -1);
            continue;
        }
        ++n_offset;
        REQUIRE(corr[v] >= 0);
        const size_t c = size_t(corr[v]);
        CHECK(input_nodes.count(c) == 1);
        // the marched edge v was split off: v on the segment from c to w, at the level set
        size_t found = 0;
        for (const auto& e : P) {
            if (e.first != c) continue;
            const Vector3d a = pos[c], b = pos[e.second];
            const double t = (pos[v] - a).dot(b - a) / (b - a).squaredNorm();
            if (!(t > 0. && t < 1.)) continue;
            if ((pos[v] - (a + t * (b - a))).norm() > 1e-12 * (b - a).norm()) continue;
            ++found;
            ++uses[e];
        }
        CHECK(found == 1);
        CHECK(std::abs(dist(pos[v]) - D) <= tol);
    }
    CHECK(n_offset == P.size());
    for (const auto& [e, k] : uses) CHECK(k == 1);
}
} // namespace

TEST_CASE("save-offset-correspondence-3d", "[offset][3d][correspondence]")
{
    // A 3 x 3 x 3 grid of unit cubes with the center cube as tag_0, construction only. Every outer
    // end is a unit away from the complex, so the target 0.2 is below the maximum marchable
    // distance and every marched edge is traced to it.
    Eigen::MatrixXd V(64, 3);
    const auto vid = [](int i, int j, int k) { return i + 4 * j + 16 * k; };
    for (int k = 0; k < 4; ++k) {
        for (int j = 0; j < 4; ++j) {
            for (int i = 0; i < 4; ++i) V.row(vid(i, j, k)) << i - 1.5, j - 1.5, k - 1.5;
        }
    }
    std::vector<std::array<int, 4>> T;
    std::vector<int> center;
    const std::array<std::array<int, 3>, 6> perms = {
        {{{0, 1, 2}}, {{0, 2, 1}}, {{1, 0, 2}}, {{1, 2, 0}}, {{2, 0, 1}}, {{2, 1, 0}}}};
    for (int k = 0; k < 3; ++k) {
        for (int j = 0; j < 3; ++j) {
            for (int i = 0; i < 3; ++i) {
                for (const auto& pm : perms) { // the cube's 6 tets around its main diagonal
                    std::array<int, 3> c = {{i, j, k}};
                    std::array<int, 4> t;
                    t[0] = vid(c[0], c[1], c[2]);
                    for (int s = 0; s < 3; ++s) {
                        ++c[size_t(pm[size_t(s)])];
                        t[size_t(s + 1)] = vid(c[0], c[1], c[2]);
                    }
                    if (i == 1 && j == 1 && k == 1) center.push_back(int(T.size()));
                    T.push_back(positive(V, t));
                }
            }
        }
    }
    Eigen::MatrixXi Tm(int(T.size()), 4);
    for (size_t i = 0; i < T.size(); ++i) {
        for (int j = 0; j < 4; ++j) Tm(int(i), j) = T[i][size_t(j)];
    }
    MatrixSi Tags(int(T.size()), 1);
    for (const int t : center) Tags.coeffRef(t, 0) = 1;

    // The steps topological_offset() runs up to the construction.
    Parameters param = construction_params(correspondence_json(), V);
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env;
    MatrixXi F_env;
    mesh.init_from_image(V, Tm, Tags, V_env, F_env, {"tag_0"});
    select_offset(mesh, "tag_0");
    mesh.label_input_complex();
    mesh.init_input_complex_bvh();
    mesh.consolidate_mesh();
    const auto P = marched_edges(mesh);
    const size_t n_before = mesh.get_vertices().size();
    REQUIRE(!P.empty());

    const std::filesystem::path out =
        std::filesystem::temp_directory_path() / "wmtk_offset_correspondence_3d";
    mesh.construct_offset(out);
    REQUIRE(mesh.m_marching_midpoint_splits == 0);
    io::ComponentIO context;
    collect_memory_output(mesh, context);
    io::write_mesh(out.string() + ".msh", context.result.first.at("mesh"));
    check_correspondence_msh(out.string() + ".msh", mesh, P, n_before, 3, [&](const Vector3d& p) {
        return mesh.input_complex_distance(p);
    });
    std::filesystem::remove(out.string() + ".msh");

    // The field is recorded by the march only, so the app refuses it with the optimization on.
    nlohmann::json j = correspondence_json();
    j["application"] = "topological_offset";
    j["input"] = "unused.msh";
    if (!j.contains("offsets")) j["offsets"] = nlohmann::json::array({{{"selection", "tag_0"}}});
    j["optimize_offset"] = true;
    REQUIRE_THROWS_WITH(
        components::topological_offset::topological_offset(j),
        Catch::Matchers::ContainsSubstring("save_offset_correspondence requires"));
    // Nor label growth, whose vertices carry none (2026-12-03).
    j["optimize_offset"] = false;
    j["label_growth"] = true;
    REQUIRE_THROWS_WITH(
        components::topological_offset::topological_offset(j),
        Catch::Matchers::ContainsSubstring("requires label_growth false"));
}

namespace {
/// tests/python/test_face_tags.py's tagged grid: [0, 2]^3 in 8^3 cubes of six tets, the corner
/// cube [0, 0.25]^3 tagged red, and two open sheets on [0.5, 1.5]^2 as face tags, yellow at z = 1
/// and blue at z = z_blue, a multiple of the cube size 0.25.
MeshData two_sheet_grid(const double z_blue)
{
    const int n = 8;
    const double h = 0.25;
    const auto vid = [&](int i, int j, int k) { return i + (n + 1) * (j + (n + 1) * k); };
    Eigen::MatrixXd V((n + 1) * (n + 1) * (n + 1), 3);
    for (int k = 0; k <= n; ++k) {
        for (int j = 0; j <= n; ++j) {
            for (int i = 0; i <= n; ++i) V.row(vid(i, j, k)) << i * h, j * h, k * h;
        }
    }
    std::vector<std::array<int, 4>> T;
    std::vector<uint8_t> red;
    const std::array<std::array<int, 3>, 6> perms = {
        {{{0, 1, 2}}, {{0, 2, 1}}, {{1, 0, 2}}, {{1, 2, 0}}, {{2, 0, 1}}, {{2, 1, 0}}}};
    for (int k = 0; k < n; ++k) {
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                for (const auto& pm : perms) { // the cube's 6 tets around its main diagonal
                    std::array<int, 3> c = {{i, j, k}};
                    std::array<int, 4> t;
                    t[0] = vid(c[0], c[1], c[2]);
                    for (int s = 0; s < 3; ++s) {
                        ++c[size_t(pm[size_t(s)])];
                        t[size_t(s + 1)] = vid(c[0], c[1], c[2]);
                    }
                    T.push_back(positive(V, t));
                    red.push_back(i == 0 && j == 0 && k == 0);
                }
            }
        }
    }
    // The tets' faces on a sheet, once each.
    const auto on_sheet = [&](const std::array<int, 3>& f, const double z) {
        for (const int v : f) {
            if (V(v, 2) != z || V(v, 0) < 0.5 || V(v, 0) > 1.5 || V(v, 1) < 0.5 || V(v, 1) > 1.5)
                return false;
        }
        return true;
    };
    std::set<std::array<int, 3>> yellow, blue;
    for (const auto& t : T) {
        for (int s = 0; s < 4; ++s) {
            std::array<int, 3> f;
            for (int c = 0, m = 0; c < 4; ++c) {
                if (c != s) f[size_t(m++)] = t[size_t(c)];
            }
            std::sort(f.begin(), f.end());
            if (on_sheet(f, 1.0)) yellow.insert(f);
            if (on_sheet(f, z_blue)) blue.insert(f);
        }
    }
    Eigen::MatrixXi Tm(int(T.size()), 4);
    DataMatrix<uint8_t> tags(T.size(), 2);
    for (size_t i = 0; i < T.size(); ++i) {
        for (int j = 0; j < 4; ++j) Tm(int(i), j) = T[i][size_t(j)];
        tags(i, 0) = red[i];
        tags(i, 1) = 1 - red[i];
    }
    MeshData m = io::geometry_data(V, Tm, CellType::Tetrahedron);
    m.cells.at(CellType::Tetrahedron).attributes["tags"] = {tags, {"red", "ambient"}};
    auto& faces = m.cells[CellType::Triangle];
    faces.connectivity.resize(yellow.size() + blue.size(), 3);
    DataMatrix<uint8_t> member = DataMatrix<uint8_t>::Zero(faces.connectivity.rows(), 2);
    Eigen::Index r = 0;
    for (const auto* sheet : {&yellow, &blue}) {
        for (const auto& f : *sheet) {
            for (int c = 0; c < 3; ++c) faces.connectivity(r, c) = f[size_t(c)];
            member(r++, sheet == &yellow ? 0 : 1) = 1;
        }
    }
    faces.attributes["tags"] = {member, {"yellow", "blue"}};
    return m;
}

/// One construction-only offset of the face tag `sheet`, its band tagged `band`, the
/// correspondence saved, the tag expression `protect` protected: the step a pipeline runs once per sheet
/// before prismatic_mesh.
MeshData offset_sheet(
    const MeshData& m,
    const std::string& sheet,
    const std::string& band,
    const std::string& protect = "")
{
    return components::topological_offset::topological_offset(
               {{"input", "m"},
                {"offsets",
                 nlohmann::json::array(
                     {{{"selection", sheet}, {"output_tags", {band}}, {"target_distance", 0.1}}})},
                {"optimize_offset", false},
                {"save_offset_correspondence", true},
                {"label_growth", false}, // its vertices carry no correspondence
                {"protected_tags", protect},
                {"num_threads", 1}},
               {{"m", m}})
        .first.at("mesh");
}

/// Each offset vertex (corr_input_vid >= 0) as its position followed by its input vertex's,
/// which corr_input_vid names by `vid`.
std::set<std::array<double, 6>> correspondence_pairs(const MeshData& m)
{
    const auto corr = m.vertex_attributes.at("corr_input_vid").integers();
    const auto vid = m.vertex_attributes.at("vid").integers();
    std::map<int64_t, Eigen::Index> row_of;
    for (Eigen::Index r = 0; r < vid.rows(); ++r) row_of[vid(r, 0)] = r;
    std::set<std::array<double, 6>> pairs;
    for (Eigen::Index r = 0; r < corr.rows(); ++r) {
        if (corr(r, 0) < 0) continue;
        const Eigen::Index u = row_of.at(corr(r, 0));
        pairs.insert({{m.V(r, 0), m.V(r, 1), m.V(r, 2), m.V(u, 0), m.V(u, 1), m.V(u, 2)}});
    }
    return pairs;
}
} // namespace

TEST_CASE("offset-carries-an-earlier-correspondence", "[offset][3d][correspondence]")
{
    // Two offsets one after another, yellow's band and then blue's. The second run carries the
    // first's corr_input_vid, so prismatic_mesh sees both bands' correspondence. Construction moves
    // no vertex, so the pairs compare by position, exactly.
    SECTION("sheets three cubes apart: every carried value survives")
    {
        const auto first = offset_sheet(two_sheet_grid(0.25), "yellow", "band_yellow");
        const auto second = offset_sheet(first, "blue", "band_blue");
        const auto carried = correspondence_pairs(first);
        REQUIRE(!carried.empty());
        std::set<std::array<double, 6>> to_yellow, to_blue;
        for (const auto& p : correspondence_pairs(second))
            (p[5] == 1.0 ? to_yellow : to_blue).insert(p);
        CHECK(to_yellow == carried);
        CHECK(!to_blue.empty());
        for (const auto& p : to_blue) CHECK(p[5] == 0.25);
    }
    SECTION("sheets one cube apart: blue's march cuts beside yellow's pairs, not them")
    {
        // Blue's marched edges end at yellow's offset vertices, not at the input vertices they
        // name, so no carried edge is cut and every carried value survives. Until 2026-11-06 the
        // run compared whole stars and refused this.
        const auto first = offset_sheet(two_sheet_grid(0.75), "yellow", "band_yellow");
        const auto second = offset_sheet(first, "blue", "band_blue");
        const auto carried = correspondence_pairs(first);
        REQUIRE(!carried.empty());
        const auto pairs = correspondence_pairs(second);
        CHECK(std::includes(pairs.begin(), pairs.end(), carried.begin(), carried.end()));
    }
    SECTION("yellow offset again: the march cuts yellow's carried edges, and the run throws")
    {
        // The second march's edges run from yellow's vertices out, among them each carried edge
        // from an offset vertex to the yellow vertex it names.
        const auto first = offset_sheet(two_sheet_grid(0.25), "yellow", "band_yellow");
        REQUIRE_THROWS_WITH(
            offset_sheet(first, "yellow", "band_yellow_2"),
            Catch::Matchers::ContainsSubstring("a chain of offsets that keeps an earlier band"));
    }
    SECTION("sheets one cube apart, yellow's band protected: every carried value survives")
    {
        // A protected cell is marched like any other and keeps its protected tags (since
        // 2026-11-20, marching_tets()); one cube apart, blue's march cuts none of yellow's
        // carried edges, so every carried value survives.
        const auto first = offset_sheet(two_sheet_grid(0.75), "yellow", "band_yellow");
        const auto second = offset_sheet(first, "blue", "band_blue", "band_yellow");
        const auto carried = correspondence_pairs(first);
        REQUIRE(!carried.empty());
        std::set<std::array<double, 6>> to_yellow;
        for (const auto& p : correspondence_pairs(second))
            if (carried.count(p)) to_yellow.insert(p);
        CHECK(to_yellow == carried);
    }
}

namespace {
/// The input of save-offset-correspondence-3d: a 3 x 3 x 3 grid of unit cubes, six tets each,
/// the center cube tag_0.
struct GridInput
{
    Eigen::MatrixXd V;
    Eigen::MatrixXi Tm;
    MatrixSi Tags;
};
/// n x n x n unit cubes (n odd, default 3) centred at the origin, 6 tets each, the middle cube
/// tagged 1.
GridInput grid_input(const int n = 3)
{
    const int m = n + 1;
    const double h = 0.5 * double(n);
    Eigen::MatrixXd V(m * m * m, 3);
    const auto vid = [m](int i, int j, int k) { return i + m * j + m * m * k; };
    for (int k = 0; k < m; ++k) {
        for (int j = 0; j < m; ++j) {
            for (int i = 0; i < m; ++i) V.row(vid(i, j, k)) << i - h, j - h, k - h;
        }
    }
    std::vector<std::array<int, 4>> T;
    std::vector<int> center;
    const std::array<std::array<int, 3>, 6> perms = {
        {{{0, 1, 2}}, {{0, 2, 1}}, {{1, 0, 2}}, {{1, 2, 0}}, {{2, 0, 1}}, {{2, 1, 0}}}};
    for (int k = 0; k < n; ++k) {
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                for (const auto& pm : perms) { // the cube's 6 tets around its main diagonal
                    std::array<int, 3> c = {{i, j, k}};
                    std::array<int, 4> t;
                    t[0] = vid(c[0], c[1], c[2]);
                    for (int s = 0; s < 3; ++s) {
                        ++c[size_t(pm[size_t(s)])];
                        t[size_t(s + 1)] = vid(c[0], c[1], c[2]);
                    }
                    if (i == n / 2 && j == n / 2 && k == n / 2) center.push_back(int(T.size()));
                    T.push_back(positive(V, t));
                }
            }
        }
    }
    Eigen::MatrixXi Tm(int(T.size()), 4);
    for (size_t i = 0; i < T.size(); ++i) {
        for (int j = 0; j < 4; ++j) Tm(int(i), j) = T[i][size_t(j)];
    }
    MatrixSi Tags(int(T.size()), 1);
    for (const int t : center) Tags.coeffRef(t, 0) = 1;

    return {V, Tm, Tags};
}

/// The grid constructed serially at the target in `param`, the field built and the
/// optimization's labels set: a small mesh with a band, a front and offset faces.
std::unique_ptr<TopoOffsetTetMesh>
grid_offset_mesh(const GridInput& g, Parameters& param, const std::filesystem::path& out)
{
    auto mesh = std::make_unique<TopoOffsetTetMesh>(param, 0);
    MatrixXd V_env;
    MatrixXi F_env;
    mesh->init_from_image(g.V, g.Tm, g.Tags, V_env, F_env, {"tag_0"});
    select_offset(*mesh, "tag_0");
    mesh->label_input_complex();
    mesh->init_input_complex_bvh();
    mesh->consolidate_mesh();
    mesh->construct_offset(out);
    mesh->init_offset_potential();
    mesh->label_offset_boundary();
    return mesh;
}

/// grid_offset_mesh() with the caller's tags -- tet tags (a column each, named tag_names), face-
/// tagged triangles (F_tagged, a column of F_tags each, named face_tag_names), the complex
/// `selection` -- and no field: constructed, the optimization's labels set.
std::unique_ptr<TopoOffsetTetMesh> tagged_grid_offset_mesh(
    const GridInput& g,
    const MatrixSi& tags,
    const std::vector<std::string>& tag_names,
    const Eigen::MatrixXi& F_tagged,
    const MatrixSi& F_tags,
    const std::vector<std::string>& face_tag_names,
    const std::string& selection,
    Parameters& param,
    const std::filesystem::path& out)
{
    auto mesh = std::make_unique<TopoOffsetTetMesh>(param, 0);
    MatrixXd V_env;
    MatrixXi F_env;
    mesh->init_from_image(
        g.V,
        g.Tm,
        tags,
        V_env,
        F_env,
        tag_names,
        "",
        F_tagged,
        F_tags,
        face_tag_names);
    select_offset(*mesh, selection);
    mesh->label_input_complex();
    mesh->init_input_complex_bvh();
    mesh->consolidate_mesh();
    mesh->construct_offset(out);
    mesh->label_offset_boundary();
    return mesh;
}

/// The faces on the square `axis` = `value` (every corner exactly on the plane, the centroid's
/// other two coordinates strictly between lo's and hi's), by the band's cells on their two sides:
/// COVERED, both band; BEYOND, neither. The front, one of each, is left out.
struct SquareFaces
{
    std::vector<TetMesh::Tuple> covered, beyond;
};
SquareFaces square_faces(
    const TopoOffsetTetMesh& mesh,
    const int axis,
    const double value,
    const Eigen::Vector3d& lo,
    const Eigen::Vector3d& hi)
{
    SquareFaces out;
    for (const auto& f : mesh.get_faces()) {
        bool on = true;
        Eigen::Vector3d c = Eigen::Vector3d::Zero();
        for (const size_t v : mesh.get_face_vids(f)) {
            const Eigen::Vector3d p = mesh.m_vertex_attribute[v].m_posf;
            on = on && p[axis] == value;
            c += p / 3.;
        }
        for (int k = 0; k < 3; ++k) {
            if (k != axis) on = on && lo[k] < c[k] && c[k] < hi[k];
        }
        const auto opp = f.switch_tetrahedron(mesh);
        if (!on || !opp) continue;
        const bool a = mesh.cell_is_offset_band(f.tid(mesh));
        const bool b = mesh.cell_is_offset_band(opp->tid(mesh));
        if (a && b) out.covered.push_back(f);
        if (!a && !b) out.beyond.push_back(f);
    }
    return out;
}
} // namespace

TEST_CASE("band-covered-region-boundaries", "[offset][3d][envelope]")
{
    // The 5 x 5 x 5 grid (tag_0 the centre cube) with tag_1 the cube next to it along +x, both
    // clear of the wall, constructed at target 0.2. The band takes tag_1's cells next to the
    // complex, so near the shared face tag_1's four side squares lie between two band cells
    // (COVERED), and farther out between two cells the band did not take (BEYOND). A covered face
    // bounds nothing once the band's cells carry its tags: untracked, so not held
    // (untrack_covered_boundaries()). With tag_1 protected the band's cells taken from tag_1 keep
    // tag_1 (set_offset_tet_tags(), since 2026-11-20), so a covered face still separates two tag
    // sets: tracked and held. Beyond, tracked and held either way.
    const GridInput g = grid_input(5);
    MatrixSi tags(g.Tm.rows(), 2);
    for (Eigen::Index t = 0; t < g.Tm.rows(); ++t) {
        Eigen::Vector3d c = Eigen::Vector3d::Zero();
        for (int j = 0; j < 4; ++j) c += g.V.row(g.Tm(t, j)).transpose() / 4.;
        if (g.Tags.coeff(t, 0) != 0) tags.coeffRef(t, 0) = 1;
        if (c[0] > 0.5 && c[0] < 1.5 && std::abs(c[1]) < 0.5 && std::abs(c[2]) < 0.5) {
            tags.coeffRef(t, 1) = 1;
        }
    }
    for (const bool protect : {false, true}) {
        INFO("protected_tags " << (protect ? "tag_1" : "(none)"));
        nlohmann::json j = {
            {"offsets",
             nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.2}}})},
            {"num_threads", 0}};
        if (protect) j["protected_tags"] = "tag_1";
        Parameters param = construction_params(j, g.V);
        const auto mesh = tagged_grid_offset_mesh(
            g,
            tags,
            {"tag_0", "tag_1"},
            Eigen::MatrixXi(),
            MatrixSi(),
            {},
            "tag_0",
            param,
            std::filesystem::temp_directory_path() / "wmtk_offset_covered_regions");
        const auto tracked = [&](const TetMesh::Tuple& f) {
            return mesh->m_face_attribute[f.fid(*mesh)].m_is_surface_fs;
        };
        const auto held = [&](const TetMesh::Tuple& f) {
            return tracked(f) && mesh->face_is_held(f);
        };
        size_t n_covered = 0, n_beyond = 0;
        for (const auto& [axis, value] :
             std::vector<std::pair<int, double>>{{1, 0.5}, {1, -0.5}, {2, 0.5}, {2, -0.5}}) {
            const SquareFaces s = square_faces(
                *mesh,
                axis,
                value,
                Eigen::Vector3d(0.5, -0.5, -0.5),
                Eigen::Vector3d(1.5, 0.5, 0.5));
            for (const auto& f : s.covered) {
                CHECK(tracked(f) == protect);
                CHECK(held(f) == protect);
            }
            for (const auto& f : s.beyond) CHECK(held(f));
            n_covered += s.covered.size();
            n_beyond += s.beyond.size();
        }
        CHECK(n_covered > 0);
        REQUIRE(n_beyond > 0);
        REQUIRE_NOTHROW(mesh->audit_surface_containment("construction"));
    }
}

TEST_CASE("protected-tags-expression", "[offset][3d]")
{
    // protected_tags is a tag expression (until 2026-11 a list of names). A simplex is protected
    // when its own tags satisfy it, and keeps those of them it names
    // (Parameters::protected_kept()); a list's names joined by '|' keep what the list kept.
    nlohmann::json j = {{"num_threads", 0}};
    const std::map<std::string, int64_t> ids = {{"ambient", 0}, {"a", 1}, {"b", 2}, {"c", 3}};
    const auto rule = [&](const std::string& expr) {
        j["protected_tags"] = expr;
        Parameters p = construction_params(j, Eigen::MatrixXd::Identity(3, 3));
        p.parse_protected_tags(ids);
        return p;
    };
    using Tags = std::set<int64_t>;
    CHECK(!rule("").protected_expression); // nothing protected
    CHECK(rule("").protected_kept({1, 2}).empty());
    const Parameters list = rule("a | b"); // the list [a, b]
    CHECK(list.protected_kept({1, 3}) == Tags{1});
    CHECK(list.protected_kept({1, 2, 3}) == Tags{1, 2});
    CHECK(list.protected_kept({3}).empty());
    CHECK(rule("a & b").protected_kept({1, 3}).empty()); // not protected: no b
    CHECK(rule("a & b").protected_kept({1, 2, 3}) == Tags{1, 2});
    CHECK(rule("a & !c").protected_kept({1}) == Tags{1});
    CHECK(rule("a & !c").protected_kept({1, 3}).empty());
    CHECK_THROWS(rule("a | ambient"));

    // In the march: the grid of band-covered-region-boundaries, tag_1 the cube next to the
    // complex along +x and tag_2 the same cells. The band enters the cube either way; a
    // protected cube's cells keep the tags the expression names (since 2026-11-20), so the side
    // faces the band covers still separate two tag sets and stay tracked; an unprotected cube's
    // tags give way and those faces are untracked.
    const GridInput g = grid_input(5);
    MatrixSi tags(g.Tm.rows(), 3);
    for (Eigen::Index t = 0; t < g.Tm.rows(); ++t) {
        Eigen::Vector3d c = Eigen::Vector3d::Zero();
        for (int k = 0; k < 4; ++k) c += g.V.row(g.Tm(t, k)).transpose() / 4.;
        if (g.Tags.coeff(t, 0) != 0) tags.coeffRef(t, 0) = 1;
        if (c[0] > 0.5 && c[0] < 1.5 && std::abs(c[1]) < 0.5 && std::abs(c[2]) < 0.5) {
            tags.coeffRef(t, 1) = 1;
            tags.coeffRef(t, 2) = 1;
        }
    }
    for (const auto& [expr, cube_protected] : std::vector<std::pair<std::string, bool>>{
             {"", false},
             {"tag_1", true},
             {"tag_1 & tag_2", true},
             {"tag_2 | tag_1", true},
             {"tag_1 & !tag_2", false}}) {
        INFO("protected_tags '" << expr << "'");
        nlohmann::json jm = {
            {"offsets",
             nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.2}}})},
            {"num_threads", 0},
            {"protected_tags", expr}};
        Parameters param = construction_params(jm, g.V);
        const auto mesh = tagged_grid_offset_mesh(
            g,
            tags,
            {"tag_0", "tag_1", "tag_2"},
            Eigen::MatrixXi(),
            MatrixSi(),
            {},
            "tag_0",
            param,
            std::filesystem::temp_directory_path() / "wmtk_offset_protected_expression");
        size_t n_covered = 0, n_tracked = 0;
        for (const auto& [axis, value] :
             std::vector<std::pair<int, double>>{{1, 0.5}, {1, -0.5}, {2, 0.5}, {2, -0.5}}) {
            const SquareFaces s = square_faces(
                *mesh,
                axis,
                value,
                Eigen::Vector3d(0.5, -0.5, -0.5),
                Eigen::Vector3d(1.5, 0.5, 0.5));
            for (const auto& f : s.covered) {
                ++n_covered;
                n_tracked += mesh->m_face_attribute[f.fid(*mesh)].m_is_surface_fs ? 1 : 0;
            }
        }
        CHECK(n_covered > 0);
        CHECK(n_tracked == (cube_protected ? n_covered : 0));
    }
}

TEST_CASE("band-covered-face-tags", "[offset][3d][envelope]")
{
    // The same grid with no second region and a face-tagged surface S instead: the square
    // y = 0.5, 0.5 < x < 1.5, -0.5 < z < 0.5, one edge on the centre cube, so the band crosses it
    // there. Inside the band (COVERED: both tets band cells) S's tag gives way as the cells' tags
    // do (set_offset_tet_tags()), and the face, bounding nothing then, is untracked; BEYOND, S
    // keeps tag, tracking and hold. With S protected the covered faces keep all three. With S the
    // selection, its faces are the input complex, band cells on both sides, and keep theirs.
    const GridInput g = grid_input(5);
    std::set<std::array<int, 3>> seen;
    std::vector<std::array<int, 3>> S;
    for (Eigen::Index t = 0; t < g.Tm.rows(); ++t) {
        for (int skip = 0; skip < 4; ++skip) {
            std::array<int, 3> f{};
            int n = 0;
            for (int j = 0; j < 4; ++j) {
                if (j != skip) f[size_t(n++)] = g.Tm(t, j);
            }
            bool on = true;
            Eigen::Vector3d c = Eigen::Vector3d::Zero();
            for (const int v : f) {
                on = on && g.V(v, 1) == 0.5;
                c += g.V.row(v).transpose() / 3.;
            }
            if (!on || !(c[0] > 0.5 && c[0] < 1.5 && std::abs(c[2]) < 0.5)) continue;
            std::array<int, 3> key = f;
            std::sort(key.begin(), key.end());
            if (seen.insert(key).second) S.push_back(f);
        }
    }
    REQUIRE(S.size() == 2);
    Eigen::MatrixXi F_tagged(int(S.size()), 3);
    MatrixSi F_tags(int(S.size()), 1);
    for (size_t r = 0; r < S.size(); ++r) {
        for (int k = 0; k < 3; ++k) F_tagged(int(r), k) = S[r][size_t(k)];
        F_tags.coeffRef(int(r), 0) = 1;
    }
    struct Case
    {
        const char* name;
        std::string selection;
        bool protect;
    };
    for (const Case& c :
         {Case{"S crossing the band", "tag_0", false},
          Case{"S protected", "tag_0", true},
          Case{"S the selection", "S", false}}) {
        INFO(c.name);
        nlohmann::json j = {
            {"offsets",
             nlohmann::json::array({{{"selection", c.selection}, {"target_distance", 0.2}}})},
            {"num_threads", 0}};
        if (c.protect) j["protected_tags"] = "S";
        // The driver refuses a face-tag selection with the optimization, which holds no face
        // tags yet; the construction alone is what this case checks.
        if (c.selection == "S") j["optimize_offset"] = false;
        Parameters param = construction_params(j, g.V);
        const auto mesh = tagged_grid_offset_mesh(
            g,
            g.Tags,
            {"tag_0"},
            F_tagged,
            F_tags,
            {"S"},
            c.selection,
            param,
            std::filesystem::temp_directory_path() / "wmtk_offset_covered_face_tags");
        const auto tagged = [&](const TetMesh::Tuple& f) {
            return mesh->m_face_attribute[f.fid(*mesh)].labels().contains(0); // S is label 0
        };
        const auto tracked = [&](const TetMesh::Tuple& f) {
            return mesh->m_face_attribute[f.fid(*mesh)].m_is_surface_fs;
        };
        const auto held = [&](const TetMesh::Tuple& f) {
            return tracked(f) && mesh->face_is_held(f);
        };
        const SquareFaces s = square_faces(
            *mesh,
            1,
            0.5,
            Eigen::Vector3d(0.5, -0.5, -0.5),
            Eigen::Vector3d(1.5, 0.5, 0.5));
        REQUIRE(!s.covered.empty());
        const bool selected = c.selection == "S";
        const bool keeps = c.protect || selected;
        for (const auto& f : s.covered) {
            CHECK(tagged(f) == keeps);
            CHECK(tracked(f) == keeps);
            CHECK(held(f) == keeps);
            if (selected) CHECK(mesh->m_face_extra[f.fid(*mesh)].label == 1);
        }
        if (!selected) {
            REQUIRE(!s.beyond.empty());
            for (const auto& f : s.beyond) {
                CHECK(tagged(f));
                CHECK(held(f));
            }
        }
        REQUIRE_NOTHROW(mesh->audit_surface_containment("construction"));
    }
}

TEST_CASE("band-crossed-sheet-keeps-its-orientation", "[offset][3d][split_op]")
{
    // The square S of band-covered-face-tags, protected, so the march splits its faces both
    // inside the band and beyond it and every half keeps the tag. S is given with its normal +y.
    // A face tag's orientation is stored against the ascending order of the face's own ids, so a
    // half of a split face, whose ids differ, has to have it converted
    // (marching_split_edge_after()). After construction every tagged face of S, oriented as the
    // output orients it (io::collect_input_set_tags(): ascending, the last two swapped when the
    // orientation is negative), still faces +y.
    const GridInput g = grid_input(5);
    std::set<std::array<int, 3>> seen;
    std::vector<std::array<int, 3>> S;
    for (Eigen::Index t = 0; t < g.Tm.rows(); ++t) {
        for (int skip = 0; skip < 4; ++skip) {
            std::array<int, 3> f{};
            int n = 0;
            for (int j = 0; j < 4; ++j) {
                if (j != skip) f[size_t(n++)] = g.Tm(t, j);
            }
            bool on = true;
            Eigen::Vector3d c = Eigen::Vector3d::Zero();
            for (const int v : f) {
                on = on && g.V(v, 1) == 0.5;
                c += g.V.row(v).transpose() / 3.;
            }
            if (!on || !(c[0] > 0.5 && c[0] < 1.5 && std::abs(c[2]) < 0.5)) continue;
            std::array<int, 3> key = f;
            std::sort(key.begin(), key.end());
            if (!seen.insert(key).second) continue;
            const Eigen::Vector3d a = g.V.row(f[0]).transpose();
            const Eigen::Vector3d b = g.V.row(f[1]).transpose();
            const Eigen::Vector3d d = g.V.row(f[2]).transpose();
            if ((b - a).cross(d - a)[1] < 0.) std::swap(f[1], f[2]); // normal +y
            S.push_back(f);
        }
    }
    REQUIRE(S.size() == 2);
    Eigen::MatrixXi F_tagged(int(S.size()), 3);
    MatrixSi F_tags(int(S.size()), 1);
    for (size_t r = 0; r < S.size(); ++r) {
        for (int k = 0; k < 3; ++k) F_tagged(int(r), k) = S[r][size_t(k)];
        F_tags.coeffRef(int(r), 0) = 1;
    }
    Parameters param = construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.2}}})},
         {"num_threads", 0},
         {"protected_tags", "S"}},
        g.V);
    const auto mesh = tagged_grid_offset_mesh(
        g,
        g.Tags,
        {"tag_0"},
        F_tagged,
        F_tags,
        {"S"},
        "tag_0",
        param,
        std::filesystem::temp_directory_path() / "wmtk_offset_sheet_orientation");
    const SquareFaces s = square_faces(
        *mesh,
        1,
        0.5,
        Eigen::Vector3d(0.5, -0.5, -0.5),
        Eigen::Vector3d(1.5, 0.5, 0.5));
    REQUIRE(!s.covered.empty()); // halves inside the band ...
    REQUIRE(!s.beyond.empty()); // ... and beyond it
    size_t n_tagged = 0;
    for (const auto& f : mesh->get_faces()) {
        const auto& attr = mesh->m_face_attribute[f.fid(*mesh)];
        if (!attr.m_is_surface_fs || !attr.labels().contains(0)) continue; // S is label 0
        std::array<size_t, 3> vs = mesh->get_face_vids(f);
        std::sort(vs.begin(), vs.end());
        const int o = attr.orientation_along(vs);
        INFO("face (" << vs[0] << ", " << vs[1] << ", " << vs[2] << "), orientation " << o);
        CHECK(o != 0);
        if (o < 0) std::swap(vs[1], vs[2]);
        const Eigen::Vector3d a = mesh->m_vertex_attribute[vs[0]].m_posf;
        const Eigen::Vector3d b = mesh->m_vertex_attribute[vs[1]].m_posf;
        const Eigen::Vector3d d = mesh->m_vertex_attribute[vs[2]].m_posf;
        CHECK((b - a).cross(d - a)[1] > 0.);
        ++n_tagged;
    }
    CHECK(n_tagged > S.size()); // S's faces were split
}

TEST_CASE("face-split-keeps-the-surface", "[split_op][3d]")
{
    // The corner pocket. p is a vertex of the input complex C (tag_0, three tets) where three of
    // C's boundary faces meet, their outer edges the loop (q, r, s); f = (q, r, s) is a face of
    // another surface -- the boundary of tag_1, the tet beyond f, and a face-tagged input S --
    // spanning the loop outside C. The tet (p, q, r, s) between them is not C's but its four
    // corners are, so simplicial_embedding() splits f (its three edges are C's, it is not). The
    // three pieces lie on f's surfaces: tracked, with f's input set and its orientation; the new
    // vertex is on the surface; the faces new inside the two cells are on none.
    Eigen::MatrixXd V(8, 3);
    V << 0, 0, 0, // p
        1, 0, 0, // q
        0, 1, 0, // r
        0, 0, 1, // s
        0, 0, -1, // C's tet below (p, q, r)
        -1, 0, 0, // ... beside (p, r, s)
        0, -1, 0, // ... beside (p, s, q)
        1, 1, 1; // tag_1's tet beyond f
    const std::vector<std::array<int, 4>> cells =
        {{{0, 1, 2, 3}}, {{0, 1, 2, 4}}, {{0, 2, 3, 5}}, {{0, 3, 1, 6}}, {{1, 2, 3, 7}}};
    Eigen::MatrixXi T(int(cells.size()), 4);
    for (size_t i = 0; i < cells.size(); ++i) {
        const auto t = positive(V, cells[i]);
        for (int j = 0; j < 4; ++j) T(int(i), j) = t[size_t(j)];
    }
    MatrixSi tags(int(cells.size()), 2);
    for (const int i : {1, 2, 3}) tags.coeffRef(i, 0) = 1; // C
    tags.coeffRef(4, 1) = 1; // tag_1, beyond f
    Eigen::MatrixXi F_tagged(1, 3);
    F_tagged << 1, 2, 3; // f, the face tag oriented along (q, r, s)
    MatrixSi F_tags(1, 1);
    F_tags.coeffRef(0, 0) = 1;
    Parameters param = construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.2}}})},
         {"num_threads", 0}},
        V);
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env;
    MatrixXi F_env;
    mesh.init_from_image(V, T, tags, V_env, F_env, {"tag_0", "tag_1"}, "", F_tagged, F_tags, {"S"});
    select_offset(mesh, "tag_0");
    mesh.label_input_complex();

    const auto fid_of = [&](size_t a, size_t b, size_t c) {
        return std::get<1>(mesh.tuple_from_face({{a, b, c}}));
    };
    const auto f_attr = mesh.m_face_attribute[fid_of(1, 2, 3)]; // a copy: f goes
    REQUIRE(f_attr.m_is_surface_fs);
    REQUIRE(f_attr.labels() == LabelIds{0});
    REQUIRE(f_attr.orientation_along(std::array<size_t, 3>{{1, 2, 3}}) == 1);
    REQUIRE(!mesh.is_simplicially_embedded());
    mesh.m_edge_split_mode = TopoOffsetTetMesh::EdgeSplitMode::Midpoint;
    mesh.simplicial_embedding();
    REQUIRE(mesh.is_simplicially_embedded());
    REQUIRE(!mesh.try_tuple_from_face({{1, 2, 3}})); // f was split

    size_t v = size_t(-1); // the new vertex
    for (const auto& t : mesh.get_vertices()) {
        if (t.vid(mesh) < 8) continue;
        REQUIRE(v == size_t(-1));
        v = t.vid(mesh);
    }
    REQUIRE(v != size_t(-1));
    CHECK((mesh.m_vertex_attribute[v].m_posf - Vector3d(1., 1., 1.) / 3.).norm() < 1e-12);
    CHECK(mesh.m_vertex_extra[v].m_is_on_region);
    CHECK(mesh.m_vertex_attribute[v].m_is_on_surface);
    for (const auto& [a, b] : std::vector<std::pair<size_t, size_t>>{{1, 2}, {2, 3}, {3, 1}}) {
        INFO("piece (" << a << ", " << b << ", v)");
        const size_t fid = fid_of(a, b, v);
        const auto& piece = mesh.m_face_attribute[fid];
        CHECK(piece.m_is_surface_fs);
        CHECK(piece.labels() == f_attr.labels());
        CHECK(piece.orientation_along(std::array<size_t, 3>{{a, b, v}}) == 1);
        CHECK(mesh.m_face_extra[fid].label == 0); // f's: not the complex's
        CHECK(mesh.m_face_attribute[fid_of(0, a, b)].m_is_surface_fs); // C's boundary, as it was
    }
    for (const size_t u : {size_t(0), size_t(7)}) {
        for (const size_t w : {size_t(1), size_t(2), size_t(3)}) {
            INFO("interior face (v, " << w << ", " << u << ")");
            const auto& inner = mesh.m_face_attribute[fid_of(v, w, u)];
            CHECK(!inner.m_is_surface_fs);
            CHECK(inner.labels().none());
        }
    }
}

TEST_CASE("frame-gather-threads-identical", "[offset][3d]")
{
    // gather_vtu_frame() and energy_parts() evaluate their cells, vertices and faces on the mesh's
    // threads (diagnostic_parallel_for()); what they return must not depend on the thread count.
    // Two identical meshes -- the grid of save-offset-correspondence-3d, constructed serially at
    // target 0.2, the field built under the exact rule, the optimization's labels -- one gathered
    // at 1 thread and one at 4, each from its own empty value table, compared bit for bit (NaN
    // equal to NaN).
    const GridInput g = grid_input();

    Parameters param = construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.2}}})},
         {"num_threads", 0},
         {"EXPERIMENTAL_band_volume_rule", "exact"}},
        g.V);
    param.debug_stencil = true; // the _stencil file's arrays too (DEBUG_stencil)
    const std::filesystem::path out =
        std::filesystem::temp_directory_path() / "wmtk_offset_frame_threads";
    const auto make_mesh = [&](const int threads) {
        auto mesh = grid_offset_mesh(g, param, out);
        mesh->NUM_THREADS = threads;
        return mesh;
    };
    const auto serial = make_mesh(1);
    const auto threaded = make_mesh(4);
    REQUIRE(serial->m_band_exact);
    const size_t chunk = TopoOffsetTetMesh::kDiagnosticChunk;
    INFO(serial->get_tets().size() << " tets, " << serial->get_vertices().size() << " vertices");
    REQUIRE(serial->get_tets().size() > 4 * chunk); // every task has cells to evaluate

    const auto [a_serial, b_serial] = serial->energy_parts();
    const auto [a_threaded, b_threaded] = threaded->energy_parts();
    CHECK(std::memcmp(&a_serial, &a_threaded, sizeof(double)) == 0);
    CHECK(std::memcmp(&b_serial, &b_threaded, sizeof(double)) == 0);
    CHECK(b_serial < 0.); // the band is inside the level set at construction

    const TopoOffsetTetMesh::VtuFrame fs = serial->gather_vtu_frame(out.string() + "_serial");
    const TopoOffsetTetMesh::VtuFrame ft = threaded->gather_vtu_frame(out.string() + "_threaded");
    // Bit for bit, NaN equal to NaN; and how many entries are finite, so no field passes empty.
    const auto same = [](const auto& x, const auto& y, size_t& n_finite) {
        if (x.rows() != y.rows() || x.cols() != y.cols()) return false;
        n_finite = 0;
        for (Eigen::Index i = 0; i < x.size(); ++i) {
            const double p = double(x.data()[i]), q = double(y.data()[i]);
            if (std::isnan(p) && std::isnan(q)) continue;
            if (std::memcmp(&p, &q, sizeof(double)) != 0) return false;
            n_finite += std::isfinite(p) ? 1 : 0;
        }
        return true;
    };
    const std::vector<std::tuple<const char*, const VectorXd*, const VectorXd*>> fields = {
        {"amips", &fs.amips, &ft.amips},
        {"tet_energy", &fs.tet_e, &ft.tet_e},
        {"amips_term", &fs.amips_term, &ft.amips_term},
        {"band_term", &fs.band_term, &ft.band_term},
        {"band_gap_bars", &fs.band_gap, &ft.band_gap},
        {"labels", &fs.labels, &ft.labels},
        {"order", &fs.order, &ft.order},
        {"vid", &fs.vid, &ft.vid},
        {"sizing", &fs.sizing, &ft.sizing},
        {"input_distance", &fs.in_dist, &ft.in_dist},
        {"distance_over_target", &fs.dist_ratio, &ft.dist_ratio},
        {"front_error_bars", &fs.front_err, &ft.front_err},
        {"front_last_change", &fs.front_change, &ft.front_change},
        {"front_err_ratio", &fs.f_err, &ft.f_err},
        {"chord_length", &fs.f_len, &ft.f_len},
        {"settle_inside_bars", &fs.f_inside, &ft.f_inside},
        {"settle_outside_bars", &fs.f_outside, &ft.f_outside},
        {"offset_foldover", &fs.f_fold, &ft.f_fold},
        {"field_angle_turned", &fs.f_field_turned, &ft.f_field_turned},
        {"field_normal_angle", &fs.f_field_angle, &ft.f_field_angle},
        {"dihedral_angle", &fs.f_dihedral, &ft.f_dihedral},
        {"front_ring_ratio", &fs.ring, &ft.ring}};
    for (const auto& [name, x, y] : fields) {
        INFO(name);
        size_t n_finite = 0;
        CHECK(same(*x, *y, n_finite));
        CHECK(n_finite > 0);
    }
    size_t n = 0;
    CHECK(same(fs.V, ft.V, n));
    CHECK(same(fs.T, ft.T, n));
    CHECK(same(fs.F_in, ft.F_in, n));
    CHECK(same(fs.F_off, ft.F_off, n));
    CHECK(fs.F_off.rows() > 0);
    CHECK(same(fs.E, ft.E, n));
    REQUIRE(fs.tags.size() == ft.tags.size());
    for (size_t i = 0; i < fs.tags.size(); ++i) CHECK(same(fs.tags[i], ft.tags[i], n));
    CHECK(fs.tag_names == ft.tag_names);
}

TEST_CASE("construction-target-distance-inert", "[offset][3d]")
{
    // The grid of save-offset-correspondence-3d, constructed: every outer end of a marched edge
    // is a unit from the complex, the maximum marchable distance 1. A target from 1 up is not
    // traced to; the march traces to half of it, 0.5, the same construction for every such
    // target. With optimize_offset false nothing after the march reads target_distance, so it has
    // no effect on the result, and the march warns. Below 1 the march traces to the target, and
    // with optimize_offset true the optimization carries the front out to it: no warning.
    const GridInput g = grid_input();
    struct Run
    {
        std::vector<Vector3d> positions;
        bool warned;
    };
    const auto construct = [&](const double target, const bool optimize) {
        Parameters param = construction_params(
            {{"offsets",
              nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", target}}})},
             {"num_threads", 0},
             {"label_growth", false}, // growth reads target_distance (on by default)
             {"optimize_offset", optimize}},
            g.V);
        TopoOffsetTetMesh mesh(param, 0);
        MatrixXd V_env;
        MatrixXi F_env;
        mesh.init_from_image(g.V, g.Tm, g.Tags, V_env, F_env, {"tag_0"});
        select_offset(mesh, "tag_0");
        mesh.label_input_complex();
        mesh.init_input_complex_bvh();
        mesh.consolidate_mesh();
        std::ostringstream log;
        const auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(log);
        wmtk::logger().sinks().push_back(sink);
        mesh.construct_offset(std::filesystem::temp_directory_path() / "wmtk_offset_inert");
        wmtk::logger().sinks().pop_back();
        Run run{{}, log.str().find("has no effect") != std::string::npos};
        for (const auto& v : mesh.get_vertices())
            run.positions.push_back(mesh.m_vertex_attribute[v.vid(mesh)].m_posf);
        return run;
    };
    const Run traced = construct(0.3, false);
    const Run above = construct(1.5, false);
    const Run far_above = construct(3., false);
    CHECK_FALSE(traced.warned);
    CHECK(above.warned);
    CHECK(far_above.warned);
    CHECK(above.positions == far_above.positions); // bit for bit
    CHECK(traced.positions != above.positions);
    CHECK_FALSE(construct(1.5, true).warned);
}

TEST_CASE("save-offset-correspondence-2d", "[offset][2d][correspondence]")
{
    // The 2D twin: a 3 x 3 grid of unit squares, two triangles each along the same diagonal, the
    // center square as tag_0, construction only. Every outer end is a unit away, so every marched
    // edge is traced to the target 0.2.
    Eigen::MatrixXd V(16, 2);
    const auto vid = [](int i, int j) { return i + 4 * j; };
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < 4; ++i) V.row(vid(i, j)) << i - 1.5, j - 1.5;
    }
    std::vector<std::array<int, 3>> F;
    std::vector<int> center;
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            if (i == 1 && j == 1) center.push_back(int(F.size()));
            F.push_back({{vid(i, j), vid(i + 1, j), vid(i + 1, j + 1)}}); // counter-clockwise
            if (i == 1 && j == 1) center.push_back(int(F.size()));
            F.push_back({{vid(i, j), vid(i + 1, j + 1), vid(i, j + 1)}});
        }
    }
    Eigen::MatrixXi Fm(int(F.size()), 3);
    for (size_t i = 0; i < F.size(); ++i) {
        for (int j = 0; j < 3; ++j) Fm(int(i), j) = F[i][size_t(j)];
    }
    MatrixSi Tags(int(F.size()), 1);
    for (const int f : center) Tags.coeffRef(f, 0) = 1;

    // The steps the 2D branch of topological_offset() runs up to the construction.
    Parameters param = construction_params(correspondence_json(), V);
    TopoOffsetTriMesh mesh(param, 0);
    MatrixXd V_env;
    MatrixXi F_env;
    mesh.init_from_image(V, Fm, Tags, V_env, F_env, {"tag_0"});
    select_offset(mesh, "tag_0");
    mesh.label_input_complex();
    mesh.init_input_complex_bvh();
    mesh.consolidate_mesh();
    const auto P = marched_edges(mesh);
    const size_t n_before = mesh.get_vertices().size();
    REQUIRE(!P.empty());

    const std::filesystem::path out =
        std::filesystem::temp_directory_path() / "wmtk_offset_correspondence_2d";
    mesh.construct_offset(out);
    REQUIRE(mesh.m_marching_midpoint_splits == 0);
    io::ComponentIO context;
    collect_memory_output(mesh, context);
    io::write_mesh(out.string() + ".msh", context.result.first.at("mesh"));
    check_correspondence_msh(out.string() + ".msh", mesh, P, n_before, 2, [&](const Vector3d& p) {
        REQUIRE(p.z() == 0.);
        return mesh.m_input_complex_bvh->dist(Vector2d(p.x(), p.y()));
    });
    std::filesystem::remove(out.string() + ".msh");
}

TEST_CASE("remesh-pass-keys", "[offset][3d]")
{
    // remesh_pass_after_growth through the spec, as the app reads it: on by default, false read
    // through, and accepted with optimize_offset false (the pass is then never reached). The keys
    // it replaced, and the features removed with them (EXPERIMENTAL_amips_pow,
    // EXPERIMENTAL_laplacian, EXPERIMENTAL_initial_smoothing_passes), and the final pass's
    // remesh_pass_post_optim, are refused by the strict spec.
    const auto spec = jse::embed::wmtk_topological_offset_spec::topological_offset_spec::spec();
    const auto base = [](nlohmann::json j) {
        j["application"] = "topological_offset";
        j["input"] = "unused.msh";
        if (!j.contains("offsets"))
            j["offsets"] = nlohmann::json::array({{{"selection", "tag_0"}}});
        return j;
    };
    const auto injected = [&](nlohmann::json j) {
        jse::JSE spec_engine;
        spec_engine.strict = true;
        REQUIRE(spec_engine.verify_json(base(j), spec));
        return spec_engine.inject_defaults(base(j), spec);
    };
    const Parameters by_default(injected(nlohmann::json::object()));
    CHECK(by_default.remesh_pass_after_growth);
    CHECK(by_default.remesh_pass_after_growth_envelope == "front_conv");
    CHECK_FALSE(by_default.remesh_pass_before_growth);
    CHECK(by_default.remesh_pass_before_growth_envelope == "half_traced_distance");
    CHECK_FALSE(
        Parameters(injected({{"remesh_pass_after_growth", false}})).remesh_pass_after_growth);
    CHECK(
        Parameters(injected({{"remesh_pass_after_growth_envelope", "envelope_size"}}))
            .remesh_pass_after_growth_envelope == "envelope_size");
    CHECK(
        Parameters(injected({{"remesh_pass_before_growth_envelope", "front_conv"}}))
            .remesh_pass_before_growth_envelope == "front_conv");
    // the modes each envelope key does not have: refused by the strict spec
    for (const auto& [key, mode] : std::vector<std::pair<std::string, std::string>>{
             {"remesh_pass_after_growth_envelope", "half_traced_distance"},
             {"remesh_pass_after_growth_envelope", "bogus"},
             {"remesh_pass_before_growth_envelope", "bogus"}}) {
        INFO(key << " " << mode);
        jse::JSE spec_engine;
        spec_engine.strict = true;
        CHECK_FALSE(spec_engine.verify_json(base({{key, mode}}), spec));
    }
    CHECK_NOTHROW(Parameters(injected({{"optimize_offset", false}})));
    for (const char* removed :
         {"EXPERIMENTAL_construction_tetwild_run",
          "EXPERIMENTAL_refine_construction",
          "EXPERIMENTAL_amips_pow",
          "remesh_pass_post_optim"}) {
        INFO(removed);
        jse::JSE spec_engine;
        spec_engine.strict = true;
        CHECK_FALSE(spec_engine.verify_json(base({{removed, true}}), spec));
    }
    for (const char* removed :
         {"EXPERIMENTAL_refine_construction_factor",
          "EXPERIMENTAL_laplacian",
          "EXPERIMENTAL_initial_smoothing_passes"}) {
        INFO(removed);
        jse::JSE spec_engine;
        spec_engine.strict = true;
        CHECK_FALSE(spec_engine.verify_json(base({{removed, 1.}}), spec));
    }
}

TEST_CASE("front-conv-rel-of-target", "[offset][3d]")
{
    // front_conv_rel is a fraction of target_distance since 2026-10-21 (Parameters::init()): the
    // default 0.1, a value read through, an absolute front_conv with its fraction derived, and
    // the refusal of a bar coarser than the offset. The box's diagonal is 13, so a bar read
    // against it would come out 26 times the target-relative one here.
    Eigen::MatrixXd V(2, 3);
    V << 0, 0, 0, 3, 4, 12;
    const Parameters by_default = construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.5}}})}},
        V);
    CHECK(by_default.front_conv_rel == 0.1);
    CHECK(by_default.front_conv == 0.1 * 0.5);
    const Parameters rel = construction_params(
        {{"offsets",
          nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance_rel", 0.02}}})},
         {"front_conv_rel", 0.1}},
        V);
    CHECK(rel.target_distance == Catch::Approx(0.26));
    CHECK(rel.front_conv == 0.1 * rel.target_distance);
    const Parameters abs = construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.5}}})},
         {"front_conv", 0.05}},
        V);
    CHECK(abs.front_conv == 0.05);
    CHECK(abs.front_conv_rel == Catch::Approx(0.1));
    CHECK_THROWS(construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.5}}})},
         {"front_conv_rel", 1.5}},
        V));
}

TEST_CASE("band-side-dihedral", "[offset][3d]")
{
    // The debug frames' dihedral angle (band_side_dihedral()). Face 1 lies in z = 0 with its normal
    // +z out of the band and runs the shared edge along +y; face 2 turns about that edge by phi,
    // its normal (sin phi, 0, cos phi): phi > 0 bends the front away from the band (convex seen
    // from the offset side), the band-side angle 180 - phi; phi -> 180 folds face 2 flat onto face
    // 1 from the offset side (angle -> 0), phi -> -180 from the band side (-> 360).
    const Vector3d n1(0., 0., 1.), t(0., 1., 0.);
    const auto n2 = [](const double deg) {
        const double r = deg * M_PI / 180.;
        return Vector3d(std::sin(r), 0., std::cos(r));
    };
    const auto angle = [&](const double deg) {
        return TopoOffsetTetMesh::band_side_dihedral(n1, n2(deg), t);
    };
    CHECK(angle(0.) == Catch::Approx(180.));
    CHECK(angle(45.) == Catch::Approx(135.));
    CHECK(angle(-45.) == Catch::Approx(225.));
    CHECK(angle(170.) == Catch::Approx(10.));
    CHECK(angle(-170.) == Catch::Approx(350.));
    // Swapping the faces runs the edge the other way: the same angle.
    CHECK(TopoOffsetTetMesh::band_side_dihedral(n2(45.), n1, -t) == Catch::Approx(135.));
}

TEST_CASE("fold-test", "[offset][3d]")
{
    // The fold predicate (fold_test()), over the whole range of foldover_angle. Face 1's normal
    // out of the band is +z; face 2 turns about the shared edge by phi, its normal (sin phi, 0,
    // cos phi), 180 - phi degrees from opposite. A fold: the normals within `angle` of opposite
    // and one face turned from the field (its field angle over `angle`, or NaN); two opposite
    // faces both along the field are a ridge edge; faces not opposite are neither, and the field
    // is not asked of them (it costs a nearest-primitive query).
    using FT = TopoOffsetTetMesh::FoldTest;
    const Vector3d n1(0., 0., 1.);
    const auto n2 = [](const double deg) {
        const double r = deg * M_PI / 180.;
        return Vector3d(std::sin(r), 0., std::cos(r));
    };
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (const double angle : {1., 10., 29., 30., 31., 45., 90., 120., 170., 179.}) {
        INFO("foldover_angle " << angle);
        int asked = 0;
        const auto test = [&](const double phi, const double a0, const double a1) {
            asked = 0;
            const auto field = [&](const int k) {
                ++asked;
                return k == 0 ? a0 : a1;
            };
            return TopoOffsetTetMesh::fold_test(n1, n2(phi), field, angle);
        };
        // within `angle` of opposite, and beyond it (halfway to the face lying flat)
        const double within = 180. - 0.5 * angle, beyond = 0.5 * (180. - angle);
        // a field angle within `angle` (along the field) and one over it (turned)
        const double along = 0.5 * angle, turned = 0.5 * (angle + 180.);
        CHECK(test(beyond, turned, turned) == FT::none);
        CHECK(asked == 0);
        CHECK(test(within, along, along) == FT::ridge_edge);
        CHECK(test(within, angle, angle) == FT::ridge_edge); // exactly `angle` is not over it
        CHECK(test(within, turned, along) == FT::fold);
        CHECK(test(within, along, turned) == FT::fold);
        CHECK(test(within, nan, along) == FT::fold); // unmeasured is never taken for no fold
        CHECK(test(within, along, nan) == FT::fold);
        CHECK(test(180., turned, turned) == FT::fold); // flat onto each other
    }
}

TEST_CASE("foldover-face-angle", "[offset][3d]")
{
    // foldover_angle through the spec (default 30, range 0..180), and front_face_field_angle():
    // the angle between a front face's normal, out of its band cell, and grad d at its centroid.
    // One band tet, the unit tet, over an input plane x + y + z = -1, where grad d =
    // (1, 1, 1) / sqrt(3): the face opposite vertex 0 faces along the field (0 degrees), each face
    // through vertex 0 faces away from it, acos(-1 / sqrt(3)) = 125.26 degrees.
    const auto spec = jse::embed::wmtk_topological_offset_spec::topological_offset_spec::spec();
    const auto with_app = [](nlohmann::json j) {
        j["application"] = "topological_offset";
        j["input"] = "unused.msh";
        if (!j.contains("offsets"))
            j["offsets"] = nlohmann::json::array({{{"selection", "tag_0"}}});
        return j;
    };
    const auto injected = [&](const nlohmann::json& j) {
        jse::JSE spec_engine;
        spec_engine.strict = true;
        REQUIRE(spec_engine.verify_json(with_app(j), spec));
        return spec_engine.inject_defaults(with_app(j), spec);
    };
    CHECK(Parameters(injected(nlohmann::json::object())).foldover_angle == 30.);
    // offset_envelope / offset_envelope_rel are gone (2026-10-20): the offset surface's envelope
    // is envelope_size's; the strict spec refuses a config that still sets either.
    for (const char* gone : {"offset_envelope", "offset_envelope_rel"}) {
        jse::JSE spec_engine;
        spec_engine.strict = true;
        CHECK_FALSE(spec_engine.verify_json(with_app({{gone, 1e-3}}), spec));
    }
    CHECK(Parameters(injected({{"foldover_angle", 45.}})).foldover_angle == 45.);
    for (const double bad : {-1., 181.}) {
        jse::JSE spec_engine;
        spec_engine.strict = true;
        CHECK_FALSE(spec_engine.verify_json(with_app({{"foldover_angle", bad}}), spec));
    }

    Eigen::Matrix<double, Eigen::Dynamic, 3> V(4, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1;
    Eigen::MatrixXi T(1, 4);
    T << 0, 1, 2, 3;
    MatrixSi Tags(1, 3);
    std::vector<std::string> tag_names = {"a", "b", "c"};
    for (int i = 0; i < 3; i++) Tags.coeffRef(0, i) = T0_TAGS.count(tag_names[i]) ? 1 : 0;
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    Parameters param;
    TopoOffsetTetMesh mesh(param, 0);
    mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);
    // Before an input envelope exists nothing is measurable.
    CHECK(std::isnan(mesh.front_face_field_angle(1, 2, 3)));
    auto env = std::make_shared<Envelope>(true);
    env->init(
        std::vector<Eigen::Vector3d>{{-21., 10., 10.}, {10., -21., 10.}, {10., 10., -21.}},
        std::vector<Eigen::Vector3i>{{0, 1, 2}},
        0.1);
    mesh.m_input_complex_envelope = env;
    mesh.m_input_complex_pad = 1e-9;
    // Not a band cell: no side to orient by.
    mesh.m_tet_attribute[0].label = 0;
    CHECK(std::isnan(mesh.front_face_field_angle(1, 2, 3)));
    mesh.m_tet_attribute[0].label = 2;
    const double away = std::acos(-1. / std::sqrt(3.)) * 180. / M_PI;
    CHECK(mesh.front_face_field_angle(1, 2, 3) == Catch::Approx(0.).margin(1e-6));
    CHECK(mesh.front_face_field_angle(3, 2, 1) == Catch::Approx(0.).margin(1e-6));
    CHECK(mesh.front_face_field_angle(0, 1, 2) == Catch::Approx(away).epsilon(1e-9));
    CHECK(mesh.front_face_field_angle(0, 1, 3) == Catch::Approx(away).epsilon(1e-9));
}

TEST_CASE("op-rules-switch", "[offset][3d]")
{
    // m_op_rules: in the loop the engine's AMIPS^3 rules admit everything, the smoother gets the
    // component's energy and the projected step the ring's sum of tet_energy(); under TetWild's
    // rules (every TetWild pass) the base's own: q <= ring_max for a collapse, after < before for
    // a swap, no extra energy (the raw AMIPS sum), the base's ring measure. One unit tet.
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(4, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1;
    Eigen::MatrixXi T(1, 4);
    T << 0, 1, 2, 3;
    MatrixSi Tags(1, 3);
    std::vector<std::string> tag_names = {"a", "b", "c"};
    for (int i = 0; i < 3; i++) Tags.coeffRef(0, i) = T0_TAGS.count(tag_names[i]) ? 1 : 0;
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    Parameters param;
    TopoOffsetTetMesh mesh(param, 0);
    mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);
    REQUIRE(mesh.m_vertex_attribute[0].m_is_rounded);
    const std::vector<TetMesh::Tuple> ring =
        mesh.get_one_ring_tets_for_vertex(mesh.tuple_from_vertex(0));
    for (const auto& t : ring) mesh.set_cell_quality(t.tid(mesh), mesh.get_quality(t));

    REQUIRE(mesh.m_op_rules == TopoOffsetTetMesh::OpRules::Loop);
    CHECK(mesh.collapse_quality_allowed(0, 2., 1.));
    CHECK(mesh.swap_quality_allowed(2., 1., false));
    CHECK(mesh.smoothing_extra_energy(0) != nullptr);
    CHECK(mesh.smoothing_ring_energy(ring, true) == mesh.tet_energy(ring[0].tid(mesh)));
    CHECK_FALSE(mesh.optimization_bare_coarsen_passes());

    mesh.m_op_rules = TopoOffsetTetMesh::OpRules::TetWild;
    CHECK_FALSE(mesh.collapse_quality_allowed(0, 2., 1.));
    CHECK(mesh.collapse_quality_allowed(0, 1., 2.));
    CHECK_FALSE(mesh.swap_quality_allowed(2., 1., false));
    CHECK_FALSE(mesh.swap_quality_allowed(1., 1., false));
    CHECK(mesh.swap_quality_allowed(1., 2., false));
    CHECK(mesh.smoothing_extra_energy(0) == nullptr);
    CHECK(mesh.optimization_bare_coarsen_passes());
    CHECK(
        mesh.smoothing_ring_energy(ring, true) ==
        mesh.TetOptimizerMesh::smoothing_ring_energy(ring, true));
}

TEST_CASE("construction-splits-carry-sizing", "[split_op][3d]")
{
    // The construction's own splits (the simplicial embedding's, and the march's under
    // EdgeSplitMode::Midpoint) give the new vertex the sizing field's value where it is: the mean
    // of its edge's, face's or tet's scalars, as the engine's split does for an edge. So the field
    // set before the march reaches the loop. Powers of two keep every sum exact in any
    // order; with every scalar 1 the new one is exactly 1.
    Eigen::Matrix<double, Eigen::Dynamic, 3> V(4, 3);
    V << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1;
    Eigen::MatrixXi T(1, 4);
    T << 0, 1, 2, 3;
    MatrixSi Tags(1, 3);
    std::vector<std::string> tag_names = {"a", "b", "c"};
    for (int i = 0; i < 3; i++) Tags.coeffRef(0, i) = T0_TAGS.count(tag_names[i]) ? 1 : 0;
    Parameters param;
    TopoOffsetTetMesh mesh(param, 0);
    MatrixXd V_env_dummy;
    MatrixXi F_env_dummy;
    mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, tag_names);
    REQUIRE(mesh.m_edge_split_mode == TopoOffsetTetMesh::EdgeSplitMode::Midpoint);
    const std::array<double, 4> s = {{0.125, 0.25, 0.5, 1.}};
    std::vector<TetMesh::Tuple> garbage;
    // The one vertex the split added (the mesh had 0..3).
    const auto new_scalar = [&]() {
        std::vector<size_t> added;
        for (const TetMesh::Tuple& v : mesh.get_vertices()) {
            if (v.vid(mesh) > 3) added.push_back(v.vid(mesh));
        }
        REQUIRE(added.size() == 1);
        return mesh.m_vertex_attribute[added[0]].m_sizing_scalar;
    };
    SECTION("every scalar 1")
    {
        REQUIRE(mesh.split_edge(mesh.tuple_from_edge({{0, 1}}), garbage));
        CHECK(new_scalar() == 1.);
    }
    for (size_t v = 0; v < 4; ++v) mesh.m_vertex_attribute[v].m_sizing_scalar = s[v];
    SECTION("edge")
    {
        REQUIRE(mesh.split_edge(mesh.tuple_from_edge({{0, 1}}), garbage));
        CHECK(new_scalar() == (s[0] + s[1]) / 2);
    }
    SECTION("face")
    {
        REQUIRE(mesh.split_face(std::get<0>(mesh.tuple_from_face({{0, 1, 2}})), garbage));
        CHECK(new_scalar() == (s[0] + s[1] + s[2]) / 3);
    }
    SECTION("tet")
    {
        REQUIRE(mesh.split_tet(mesh.tuple_from_tet(0), garbage));
        CHECK(new_scalar() == (s[0] + s[1] + s[2] + s[3]) / 4);
    }
}

namespace {

/// The pocket-split fixtures (TopoOffsetTetMesh::front_pocket_split()). The corner cell
/// P = (o, x, y, z) -- o the origin, x, y, z the unit points on the axes -- is background
/// (label 0) and tet 0. On the face of P in the plane where coordinate a is 0, for each axis a in
/// `axes`, sits a band blob: the tet on that face with its apex u 0.5 beyond the face's centroid,
/// coned from its own centroid e into four band cells (label 2); axis 3 stands for P's fourth
/// face (x, y, z), its apex u = (1, 1, 1). A blob lies where coordinate a is <= 0 and the other
/// two are >= 0 (axis 3: where x + y + z >= 1, all three >= 0), so no two cells overlap, and every
/// blob cell has e, which is on no offset face, as a corner. The offset surface (face_is_offset_surface_live()) is each
/// blob's face against P and its three faces on the domain boundary. Vertex ids: o 0, x 1, y 2,
/// z 3, then u and e of each blob in turn. The front flags are derived from the labels
/// (refresh_offset_membership()), and every split is the loop's (EdgeSplitMode::Optimization).
/// `cone`: P is instead coned from its centroid c (vertex 4, before the blobs) into four cells, so
/// no cell of P is pinned while P's edges stay where they were.
std::unique_ptr<TopoOffsetTetMesh>
pocket_mesh(Parameters& param, const std::vector<int>& axes, const bool cone = false)
{
    std::vector<Vector3d> pos = {
        Vector3d(0., 0., 0.),
        Vector3d(1., 0., 0.),
        Vector3d(0., 1., 0.),
        Vector3d(0., 0., 1.)};
    std::vector<std::array<int, 4>> T = {{{0, 1, 2, 3}}};
    std::vector<int> labels = {0};
    if (cone) {
        pos.push_back(Vector3d(0.25, 0.25, 0.25));
        T = {{{0, 1, 2, 4}}, {{0, 1, 4, 3}}, {{0, 4, 2, 3}}, {{4, 1, 2, 3}}};
        labels = {0, 0, 0, 0};
    }
    for (const int a : axes) {
        // The face of P in the plane coordinate a = 0: every corner but the one on axis a; for
        // a = 3, (x, y, z).
        std::array<int, 3> f{};
        int n = 0;
        for (int i = 0; i < 4; ++i) {
            if (i != (a + 1) % 4) f[size_t(n++)] = i;
        }
        const Vector3d& p0 = pos[size_t(f[0])];
        const Vector3d& p1 = pos[size_t(f[1])];
        const Vector3d& p2 = pos[size_t(f[2])];
        Vector3d u = (p0 + p1 + p2) / 3.;
        if (a < 3) {
            u[a] = -0.5;
        } else {
            u = Vector3d(1., 1., 1.);
        }
        const Vector3d e = (p0 + p1 + p2 + u) / 4.;
        const int iu = int(pos.size()), ie = iu + 1;
        pos.push_back(u);
        pos.push_back(e);
        T.push_back({{f[0], f[1], f[2], ie}});
        T.push_back({{f[0], f[1], iu, ie}});
        T.push_back({{f[1], f[2], iu, ie}});
        T.push_back({{f[2], f[0], iu, ie}});
        labels.insert(labels.end(), 4, 2);
    }
    Eigen::MatrixXd V(int(pos.size()), 3);
    for (size_t i = 0; i < pos.size(); ++i) V.row(int(i)) = pos[i].transpose();
    auto mesh = energy_mesh(param, V, T, labels, plane_field());
    for (const TetMesh::Tuple& v : mesh->get_vertices()) {
        mesh->refresh_offset_membership(v.vid(*mesh));
    }
    mesh->m_edge_split_mode = TopoOffsetTetMesh::EdgeSplitMode::Optimization;
    return mesh;
}

/// The pinned cells, counted from the definition: outside the input complex, all four corners
/// front vertices (m_is_on_offset).
size_t count_pinned(const TopoOffsetTetMesh& m)
{
    size_t n = 0;
    for (const TetMesh::Tuple& t : m.get_tets()) {
        const size_t tid = t.tid(m);
        if (m.cell_is_input_complex(tid)) continue;
        const auto vs = m.oriented_tet_vids(tid);
        if (std::all_of(vs.begin(), vs.end(), [&](const size_t v) {
                return m.m_vertex_extra[v].m_is_on_offset;
            })) {
            ++n;
        }
    }
    return n;
}

/// The spanned edges (front_pocket_split()'s): both ends front
/// vertices, on no offset-surface face, no cell around them in the input complex.
size_t count_spanned_edges(const TopoOffsetTetMesh& m)
{
    size_t n = 0;
    for (const TetMesh::Tuple& e : m.get_edges()) {
        const size_t a = e.vid(m), b = e.switch_vertex(m).vid(m);
        if (!m.m_vertex_extra[a].m_is_on_offset || !m.m_vertex_extra[b].m_is_on_offset) continue;
        if (m.edge_is_offset_surface_live(a, b)) continue;
        const auto tids = m.get_incident_tids_for_edge(a, b);
        if (std::any_of(tids.begin(), tids.end(), [&](const size_t t) {
                return m.cell_is_input_complex(t);
            })) {
            continue;
        }
        ++n;
    }
    return n;
}

/// Whether every vertex's front flag is what the cell labels say (offset_membership_mismatches()).
bool front_flags_live(const TopoOffsetTetMesh& m)
{
    const auto mismatches = m.offset_membership_mismatches();
    return mismatches.first == 0 && mismatches.second == 0;
}

/// The live cells as sorted corner arrays, sorted: the connectivity, independent of tet ids.
std::vector<std::array<size_t, 4>> sorted_cells(const TopoOffsetTetMesh& m)
{
    std::vector<std::array<size_t, 4>> cells;
    for (const TetMesh::Tuple& t : m.get_tets()) {
        auto vs = m.oriented_tet_vids(t.tid(m));
        std::sort(vs.begin(), vs.end());
        cells.push_back(vs);
    }
    std::sort(cells.begin(), cells.end());
    return cells;
}

bool has_face(const std::vector<std::array<size_t, 3>>& faces, std::array<size_t, 3> f)
{
    std::sort(f.begin(), f.end());
    return std::find(faces.begin(), faces.end(), f) != faces.end();
}

} // namespace

TEST_CASE("pocket-split-pinned-cell", "[offset][3d][pocket_split]")
{
    // The pocket splits on one pinned cell with one edge off the offset surface: P
    // with blobs on its faces z = 0 and x = 0, so o, x, y are on the one offset face of P and z
    // on the other, and the edge (x, z) is on neither. The slot splits (x, z), whose only cell is
    // P; both children have the midpoint, off the offset surface, as a corner, so no pinned cell
    // is left, and the offset surface, none of whose faces has the split edge, is the same set of
    // faces.
    Parameters param;
    auto mesh = pocket_mesh(param, {2, 0});
    // The premises: P is the one pinned cell, and (x, z) is its one edge off the offset surface.
    REQUIRE(count_pinned(*mesh) == 1);
    for (size_t i = 0; i < 4; ++i) {
        for (size_t j = i + 1; j < 4; ++j) {
            INFO("edge " << i << " " << j);
            REQUIRE(mesh->edge_is_offset_surface_live(i, j) == !(i == 1 && j == 3));
        }
    }
    REQUIRE(front_flags_live(*mesh));
    const auto faces0 = mesh->offset_surface_faces();
    const size_t n_cells0 = mesh->get_tets().size(), n_verts0 = mesh->get_vertices().size();

    mesh->front_pocket_split("test");

    CHECK(count_pinned(*mesh) == 0);
    CHECK(mesh->check_mesh_connectivity_validity());
    CHECK(front_flags_live(*mesh));
    CHECK(mesh->offset_surface_faces() == faces0);
    // One split, of (x, z): one vertex and one cell more, and the edge is gone.
    CHECK(mesh->get_vertices().size() == n_verts0 + 1);
    CHECK(mesh->get_tets().size() == n_cells0 + 1);
    CHECK(mesh->get_incident_tids_for_edge(1, 3).empty());
}

TEST_CASE("pocket-split-six-edge-cell", "[offset][3d][pocket_split]")
{
    // A pinned cell with all six edges on the offset surface: P with blobs on its three faces
    // through o, so (x, y, z) is its one face that is not an offset face. The slot splits an edge
    // (p, q) of (x, y, z) at m, on the offset surface: P's two children are pinned, each with the
    // edge (m, c) off it, c the face's third corner, and the next round splits (m, c) at
    // (p + q + 2c) / 4, a corner of all four of P's descendants. Two splits, no pinned cell left;
    // the offset surface is the same point set, its faces through (p, q) halved at m.
    Parameters param;
    auto mesh = pocket_mesh(param, {0, 1, 2});
    // The premises: P is the one pinned cell, its six edges are on the offset surface, and so are
    // its faces but (x, y, z).
    REQUIRE(count_pinned(*mesh) == 1);
    for (size_t i = 0; i < 4; ++i) {
        for (size_t j = i + 1; j < 4; ++j) REQUIRE(mesh->edge_is_offset_surface_live(i, j));
    }
    REQUIRE(front_flags_live(*mesh));
    const auto faces0 = mesh->offset_surface_faces();
    REQUIRE_FALSE(has_face(faces0, {{1, 2, 3}}));
    REQUIRE(has_face(faces0, {{0, 1, 2}}));
    REQUIRE(has_face(faces0, {{0, 1, 3}}));
    REQUIRE(has_face(faces0, {{0, 2, 3}}));
    const size_t n_cells0 = mesh->get_tets().size(), n_verts0 = mesh->get_vertices().size();
    std::vector<Vector3d> pos0;
    for (size_t v = 0; v < n_verts0; ++v) pos0.push_back(mesh->m_vertex_attribute[v].m_posf);

    mesh->front_pocket_split("test");

    CHECK(count_pinned(*mesh) == 0);
    CHECK(mesh->check_mesh_connectivity_validity());
    CHECK(front_flags_live(*mesh));
    // Two splits: m on the offset surface, n off it. (p, q) is an edge of P and of two cells of
    // the blob on (o, p, q); (m, c) of P's two children alone: five cells more.
    std::vector<size_t> added;
    for (const TetMesh::Tuple& v : mesh->get_vertices()) {
        if (v.vid(*mesh) >= n_verts0) added.push_back(v.vid(*mesh));
    }
    REQUIRE(added.size() == 2);
    CHECK(mesh->get_tets().size() == n_cells0 + 5);
    size_t m = added[0], n = added[1];
    if (!mesh->m_vertex_extra[m].m_is_on_offset) std::swap(m, n);
    REQUIRE(mesh->m_vertex_extra[m].m_is_on_offset);
    REQUIRE_FALSE(mesh->m_vertex_extra[n].m_is_on_offset);
    // m is the midpoint of an edge (p, q) of (x, y, z), and n is (p + q + 2c) / 4: the corner
    // coordinates are 0 and 1, so both are exact.
    const Vector3d xm = mesh->m_vertex_attribute[m].m_posf;
    const Vector3d xn = mesh->m_vertex_attribute[n].m_posf;
    size_t p = 0, q = 0, c = 0;
    for (size_t i = 1; i < 4; ++i) {
        for (size_t j = i + 1; j < 4; ++j) {
            if (xm == (pos0[i] + pos0[j]) / 2.) {
                p = i;
                q = j;
                c = 6 - i - j;
            }
        }
    }
    REQUIRE(p != 0);
    CHECK(xn == (pos0[p] + pos0[q] + 2. * pos0[c]) / 4.);
    // The offset surface as a point set: a face before without both p and q is still a face, one
    // with both is gone; a face now without m is a face before, and one with m is a half of a face
    // before through (p, q).
    const auto faces1 = mesh->offset_surface_faces();
    const auto holds = [](const std::array<size_t, 3>& f, const size_t v) {
        return std::find(f.begin(), f.end(), v) != f.end();
    };
    size_t through_pq = 0;
    for (const auto& f : faces0) {
        const bool pq = holds(f, p) && holds(f, q);
        if (pq) ++through_pq;
        CHECK(has_face(faces1, f) == !pq);
    }
    CHECK(through_pq == 2); // (o, p, q), and the blob's face on the domain boundary
    size_t with_m = 0;
    for (const auto& f : faces1) {
        if (!holds(f, m)) {
            CHECK(has_face(faces0, f));
            continue;
        }
        ++with_m;
        std::array<size_t, 3> to_p = f, to_q = f;
        std::replace(to_p.begin(), to_p.end(), m, p);
        std::replace(to_q.begin(), to_q.end(), m, q);
        CHECK(
            ((holds(to_p, q) && has_face(faces0, to_p)) ||
             (holds(to_q, p) && has_face(faces0, to_q))));
    }
    CHECK(with_m == 2 * through_pq);
}

TEST_CASE("pocket-split-four-face-cell", "[offset][3d][pocket_split]")
{
    // A pinned cell with all four faces on the offset surface, a one-cell component of its label:
    // P with blobs on all four faces. Round 1 splits its longest edge, (x, y) (ties by vertex
    // ids), at m = (0.5, 0.5, 0), on the offset surface; both children have all six edges on it
    // and the face (o, m, z) between them off it, whose longest edge (m, z) round 2 splits at
    // m' = (0.25, 0.25, 0.5), on the offset surface too (by the spanned-face pass); round 3 splits
    // (o, m') at n = (0.125, 0.125, 0.25), off it. Left: no pinned cell, and n, off the front, a
    // corner of P's descendants alone. (x, y) is in P and two cells of each blob on (o, x, y) and
    // (x, y, z); (m, z) in two of P's descendants and two of the blob on (x, y, z); (o, m') in
    // four of P's: 13 cells more.
    Parameters param;
    auto mesh = pocket_mesh(param, {0, 1, 2, 3});
    // The premises: P is the one pinned cell, and its six edges and four faces are on the offset
    // surface.
    REQUIRE(count_pinned(*mesh) == 1);
    for (size_t i = 0; i < 4; ++i) {
        for (size_t j = i + 1; j < 4; ++j) REQUIRE(mesh->edge_is_offset_surface_live(i, j));
    }
    const auto faces0 = mesh->offset_surface_faces();
    for (const auto& f :
         std::vector<std::array<size_t, 3>>{{{0, 1, 2}}, {{0, 1, 3}}, {{0, 2, 3}}, {{1, 2, 3}}}) {
        REQUIRE(has_face(faces0, f));
    }
    REQUIRE(front_flags_live(*mesh));
    const size_t n_cells0 = mesh->get_tets().size(), n_verts0 = mesh->get_vertices().size();

    mesh->front_pocket_split("test");

    CHECK(count_pinned(*mesh) == 0);
    CHECK(mesh->check_mesh_connectivity_validity());
    CHECK(front_flags_live(*mesh));
    CHECK(mesh->get_vertices().size() == n_verts0 + 3);
    CHECK(mesh->get_tets().size() == n_cells0 + 13);
    const auto at = [&](const Vector3d& x) {
        for (const TetMesh::Tuple& v : mesh->get_vertices()) {
            if (mesh->m_vertex_attribute[v.vid(*mesh)].m_posf == x) return v.vid(*mesh);
        }
        return std::numeric_limits<size_t>::max();
    };
    const size_t m = at(Vector3d(0.5, 0.5, 0.)), m2 = at(Vector3d(0.25, 0.25, 0.5)),
                 n = at(Vector3d(0.125, 0.125, 0.25));
    REQUIRE(m != std::numeric_limits<size_t>::max());
    REQUIRE(m2 != std::numeric_limits<size_t>::max());
    REQUIRE(n != std::numeric_limits<size_t>::max());
    CHECK(mesh->m_vertex_extra[m].m_is_on_offset);
    CHECK(mesh->m_vertex_extra[m2].m_is_on_offset);
    CHECK_FALSE(mesh->m_vertex_extra[n].m_is_on_offset);
    for (const size_t t : mesh->get_one_ring_tids_for_vertex(n)) {
        CHECK(mesh->m_tet_attribute[t].label == 0);
    }
}

TEST_CASE("split-midpoint-on-input", "[offset][3d]")
{
    // The 3D twin of split-midpoint-on-input-2d. 3D gives the midpoint the split edge's own label
    // (close_labels()), so a chord between two input vertices has its midpoint off the input.
    // P = (o, x, y, z), background, with input-complex blobs (label 1) on its faces (o, x, y) and
    // (o, y, z): all four corners are on the input. (x, z) is an edge of P alone, a chord; (x, y)
    // an edge of the blob on (o, x, y).
    const bool chord = GENERATE(true, false);
    INFO("split edge " << (chord ? "(x, z), a chord" : "(x, y), an edge of the complex"));
    Parameters param;
    auto mesh = pocket_mesh(param, {2, 0});
    std::vector<size_t> all;
    for (const TetMesh::Tuple& t : mesh->get_tets()) {
        const size_t tid = t.tid(*mesh);
        if (tid > 0) mesh->m_tet_attribute[tid].label = 1;
        all.push_back(tid);
    }
    mesh->close_labels(all);
    for (size_t v = 0; v < 4; ++v) REQUIRE(mesh->m_vertex_extra[v].m_is_on_input);
    const std::array<size_t, 2> e =
        chord ? std::array<size_t, 2>{{1, 3}} : std::array<size_t, 2>{{1, 2}};
    std::vector<TetMesh::Tuple> new_edges;
    REQUIRE(mesh->split_edge(mesh->tuple_from_edge(e), new_edges));
    const Vector3d mid =
        (mesh->m_vertex_attribute[e[0]].m_posf + mesh->m_vertex_attribute[e[1]].m_posf) / 2.;
    size_t m = std::numeric_limits<size_t>::max();
    for (const TetMesh::Tuple& v : mesh->get_vertices()) {
        if (mesh->m_vertex_attribute[v.vid(*mesh)].m_posf == mid) m = v.vid(*mesh);
    }
    REQUIRE(m != std::numeric_limits<size_t>::max());
    CHECK(mesh->m_vertex_extra[m].m_is_on_input == !chord);
}

TEST_CASE("envelope-wider-than-the-bar-refused", "[offset]")
{
    // Parameters::init() refuses an envelope_size wider than front_conv (Uday 2026-11-12): the
    // held surfaces, the input complex among them, may move within envelope_size, and the offset
    // is measured to front_conv. Equal is allowed, in the absolute form and in the relative one
    // (the medium simple-shape cases: target_distance_rel 1e-2, front_conv_rel 0.1,
    // envelope_size_rel 1e-3, equal up to the rounding of the products). With several offsets the
    // bar is the smallest distance's.
    Eigen::MatrixXd V(2, 2);
    V << 0., 0., 1., 1.;
    const auto with = [](nlohmann::json offsets, nlohmann::json more) {
        nlohmann::json j = {{"offsets", offsets}, {"front_conv_rel", 0.1}};
        j.update(more);
        return j;
    };
    const nlohmann::json one =
        nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.1}}});
    const nlohmann::json two = nlohmann::json::array(
        {{{"selection", "tag_0"}, {"target_distance", 0.1}},
         {{"selection", "tag_1"}, {"target_distance", 0.3}}});
    const auto refused = Catch::Matchers::ContainsSubstring("is wider than the bar");
    CHECK_THROWS_WITH(construction_params(with(one, {{"envelope_size", 0.02}}), V), refused);
    CHECK_NOTHROW(construction_params(with(one, {{"envelope_size", 0.01}}), V));
    CHECK_THROWS_WITH(construction_params(with(two, {{"envelope_size", 0.02}}), V), refused);
    CHECK_NOTHROW(construction_params(with(two, {{"envelope_size", 0.01}}), V));
    const nlohmann::json rel =
        nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance_rel", 1e-2}}});
    CHECK_NOTHROW(construction_params(with(rel, {{"envelope_size_rel", 1e-3}}), V));
    CHECK_THROWS_WITH(construction_params(with(rel, {{"envelope_size_rel", 2e-3}}), V), refused);
}

TEST_CASE("pocket-split-tetwild-pass", "[offset][3d][pocket_split]")
{
    // In a TetWild pass the slot is a no-op: the first fixture's pinned cell stays and the mesh
    // is unchanged.
    Parameters param;
    auto mesh = pocket_mesh(param, {2, 0});
    REQUIRE(count_pinned(*mesh) == 1);
    const auto cells0 = sorted_cells(*mesh);
    const auto faces0 = mesh->offset_surface_faces();
    const size_t n_verts0 = mesh->get_vertices().size();
    const auto unchanged = [&]() {
        CHECK(count_pinned(*mesh) == 1);
        CHECK(mesh->get_vertices().size() == n_verts0);
        CHECK(sorted_cells(*mesh) == cells0);
        CHECK(mesh->offset_surface_faces() == faces0);
    };

    mesh->m_tetwild_pass = true;
    mesh->front_pocket_split("test");
    unchanged();
    mesh->m_tetwild_pass = false;
}

TEST_CASE("spanned-split-edge", "[offset][3d][pocket_split]")
{
    // The spanned split on a spanned edge with no pinned cell: the first fixture with P coned from
    // its centroid c, so (x, z) is still on no offset face while both its cells, (o, x, z, c) and
    // (x, y, z, c), have c off the front. The slot splits (x, z), and the offset surface is the
    // same set of faces.
    Parameters param;
    auto mesh = pocket_mesh(param, {2, 0}, true);
    REQUIRE(count_pinned(*mesh) == 0);
    REQUIRE_FALSE(mesh->edge_is_offset_surface_live(1, 3));
    REQUIRE(mesh->get_incident_tids_for_edge(1, 3).size() == 2);
    REQUIRE(count_spanned_edges(*mesh) == 1);
    REQUIRE(front_flags_live(*mesh));
    const auto faces0 = mesh->offset_surface_faces();
    const auto cells0 = sorted_cells(*mesh);
    const size_t n_cells0 = mesh->get_tets().size(), n_verts0 = mesh->get_vertices().size();

    mesh->front_pocket_split("test");

    CHECK(count_spanned_edges(*mesh) == 0);
    CHECK(count_pinned(*mesh) == 0);
    CHECK(mesh->check_mesh_connectivity_validity());
    CHECK(front_flags_live(*mesh));
    CHECK(mesh->offset_surface_faces() == faces0);
    // One split, of (x, z): one vertex, off the front, and two cells more; the edge is gone.
    CHECK(mesh->get_vertices().size() == n_verts0 + 1);
    CHECK(mesh->get_tets().size() == n_cells0 + 2);
    CHECK(mesh->get_incident_tids_for_edge(1, 3).empty());
    CHECK_FALSE(mesh->m_vertex_extra[n_verts0].m_is_on_offset);
}

namespace {
/// The 2D twin of pocket_mesh(): the triangle P = (o, x, y), o = (0, 0), x = (1, 0), y = (0, 1),
/// outside the band (label 0) and face 0. On the edge of P on the line where coordinate a is 0,
/// for each axis a in `axes`, sits a band blob: the triangle on that edge with its apex u 0.5
/// beyond the edge's midpoint, coned from its own centroid e into three band triangles (label 2);
/// axis 2 stands for P's third edge (x, y), its apex u = (1, 1). No two blobs overlap, and every
/// blob triangle has e, which is on no front edge, as a corner. The front
/// (edge_is_offset_surface_live()) is each blob's edge against P and its two edges on the domain
/// boundary. Vertex ids: o 0, x 1, y 2, then u and e of each blob in turn. A piece cut out of a
/// domain, as pocket_mesh()'s: no edge tracked, so no vertex is held. The front flags are derived
/// from the labels (refresh_offset_membership()), and every split is the loop's
/// (EdgeSplitMode::Optimization). `cone`: P is instead coned from its centroid c (vertex 3, before
/// the blobs) into three triangles, so no triangle of P is pinned while P's edges stay where they
/// were.
std::unique_ptr<TopoOffsetTriMesh>
pocket_mesh_2d(Parameters& param, const std::vector<int>& axes, const bool cone = false)
{
    std::vector<Vector2d> pos = {Vector2d(0., 0.), Vector2d(1., 0.), Vector2d(0., 1.)};
    std::vector<std::array<int, 3>> F = {{{0, 1, 2}}};
    std::vector<int> labels = {0};
    if (cone) {
        pos.push_back(Vector2d(1. / 3., 1. / 3.));
        F = {{{0, 1, 3}}, {{1, 2, 3}}, {{2, 0, 3}}};
        labels = {0, 0, 0};
    }
    for (const int a : axes) {
        // The edge of P on the line coordinate a = 0, or (x, y) for a = 2.
        const std::array<int, 2> f = a == 0   ? std::array<int, 2>{{0, 2}}
                                     : a == 1 ? std::array<int, 2>{{0, 1}}
                                              : std::array<int, 2>{{1, 2}};
        const Vector2d& p0 = pos[size_t(f[0])];
        const Vector2d& p1 = pos[size_t(f[1])];
        Vector2d u = (p0 + p1) / 2.;
        if (a < 2) {
            u[a] = -0.5;
        } else {
            u = Vector2d(1., 1.);
        }
        const Vector2d e = (p0 + p1 + u) / 3.;
        const int iu = int(pos.size()), ie = iu + 1;
        pos.push_back(u);
        pos.push_back(e);
        F.push_back({{f[0], f[1], ie}});
        F.push_back({{f[0], iu, ie}});
        F.push_back({{f[1], iu, ie}});
        labels.insert(labels.end(), 3, 2);
    }
    Eigen::MatrixXd V(int(pos.size()), 2);
    for (size_t i = 0; i < pos.size(); ++i) V.row(int(i)) = pos[i].transpose();
    param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
    auto mesh = energy_mesh_2d(param, V, F, labels, line_field());
    for (const auto& e : mesh->get_edges()) {
        mesh->m_edge_attribute[e.eid(*mesh)].m_is_surface_fs = false;
    }
    for (const auto& v : mesh->get_vertices()) {
        mesh->m_vertex_attribute[v.vid(*mesh)].m_is_on_surface = false;
        mesh->refresh_offset_membership(v.vid(*mesh));
    }
    mesh->m_edge_split_mode = TopoOffsetTriMesh::EdgeSplitMode::Optimization;
    return mesh;
}

/// Whether the edge (a, b) is on the front (edge_is_offset_surface_live()).
bool front_edge_2d(const TopoOffsetTriMesh& m, const size_t a, const size_t b)
{
    return m.edge_is_offset_surface_live(std::get<0>(m.tuple_from_edge({{a, b}})));
}

/// The pinned cells, counted from the definition: outside the input complex, all three corners
/// front vertices (m_is_on_offset).
size_t count_pinned_2d(const TopoOffsetTriMesh& m)
{
    size_t n = 0;
    for (const auto& f : m.get_faces()) {
        const size_t fid = f.fid(m);
        if (m.face_is_input_complex(fid)) continue;
        const auto vs = m.oriented_tri_vids(fid);
        if (std::all_of(vs.begin(), vs.end(), [&](const size_t v) {
                return m.m_vertex_extra[v].m_is_on_offset;
            })) {
            ++n;
        }
    }
    return n;
}

/// The spanned edges (front_pocket_split()'s): both ends front
/// vertices, not a front edge, no triangle at it in the input complex.
size_t count_spanned_edges_2d(const TopoOffsetTriMesh& m)
{
    size_t n = 0;
    for (const auto& e : m.get_edges()) {
        const size_t a = e.vid(m), b = e.switch_vertex(m).vid(m);
        if (!m.m_vertex_extra[a].m_is_on_offset || !m.m_vertex_extra[b].m_is_on_offset) continue;
        if (m.edge_is_offset_surface_live(e)) continue;
        const auto fids = m.get_incident_fids_for_edge(a, b);
        if (std::any_of(fids.begin(), fids.end(), [&](const size_t f) {
                return m.face_is_input_complex(f);
            })) {
            continue;
        }
        ++n;
    }
    return n;
}

/// Whether every vertex's front flag is what the labels say (offset_membership_mismatches()).
bool front_flags_live_2d(const TopoOffsetTriMesh& m)
{
    const auto mismatches = m.offset_membership_mismatches();
    return mismatches.first == 0 && mismatches.second == 0;
}

/// The vertex at the midpoint of (x, y), (0.5, 0.5) exactly: a split of (x, y) made it.
size_t midpoint_xy_2d(const TopoOffsetTriMesh& m)
{
    size_t found = std::numeric_limits<size_t>::max();
    for (const auto& v : m.get_vertices()) {
        if (m.m_vertex_attribute[v.vid(m)].m_posf == Vector2d(0.5, 0.5)) found = v.vid(m);
    }
    REQUIRE(found != std::numeric_limits<size_t>::max());
    return found;
}

/// The live triangles as sorted corner arrays, sorted: the connectivity, independent of face ids.
std::vector<std::array<size_t, 3>> sorted_cells_2d(const TopoOffsetTriMesh& m)
{
    std::vector<std::array<size_t, 3>> cells;
    for (const auto& f : m.get_faces()) {
        auto vs = m.oriented_tri_vids(f.fid(m));
        std::sort(vs.begin(), vs.end());
        cells.push_back(vs);
    }
    std::sort(cells.begin(), cells.end());
    return cells;
}
} // namespace

TEST_CASE("pocket-split-pinned-cell-2d", "[offset][2d][pocket_split]")
{
    // The 2D twin of pocket-split-pinned-cell: one pinned triangle with one edge off the front. P
    // with blobs on its edges y = 0 and x = 0, so o and x are on the one front edge (o, x) of P
    // and o and y on the other, and the edge (x, y) is on neither. The slot splits (x, y), whose
    // only triangle is P; both children have the midpoint, off the front, as a corner, so no
    // pinned cell is left, and the front, none of whose edges is the split edge, is the same set
    // of edges. (x, y) is a spanned edge too, so the spanned pass splits it.
    Parameters param;
    auto mesh = pocket_mesh_2d(param, {1, 0});
    // The premises: P is the one pinned cell, and (x, y) is its one edge off the front.
    REQUIRE(count_pinned_2d(*mesh) == 1);
    for (size_t i = 0; i < 3; ++i) {
        for (size_t j = i + 1; j < 3; ++j) {
            INFO("edge " << i << " " << j);
            REQUIRE(front_edge_2d(*mesh, i, j) == !(i == 1 && j == 2));
        }
    }
    REQUIRE(front_flags_live_2d(*mesh));
    const auto edges0 = mesh->offset_surface_edges();
    const size_t n_cells0 = mesh->get_faces().size(), n_verts0 = mesh->get_vertices().size();

    mesh->front_pocket_split("test");

    CHECK(count_pinned_2d(*mesh) == 0);
    CHECK(mesh->check_mesh_connectivity_validity());
    CHECK(front_flags_live_2d(*mesh));
    CHECK(mesh->offset_surface_edges() == edges0);
    // One split, of (x, y), on the domain boundary: one vertex, off the front, and one triangle
    // more, and the edge is gone.
    CHECK(mesh->get_vertices().size() == n_verts0 + 1);
    CHECK(mesh->get_faces().size() == n_cells0 + 1);
    CHECK(mesh->get_incident_fids_for_edge(1, 2).empty());
    CHECK_FALSE(mesh->m_vertex_extra[midpoint_xy_2d(*mesh)].m_is_on_offset);
}

TEST_CASE("pocket-split-front-cell-2d", "[offset][2d][pocket_split]")
{
    // A pinned triangle with all three edges on the front, a one-triangle component of its label
    // (3D's cell with all four faces on the offset surface): the slot splits it as 3D's six-edge
    // split splits a face, with two of the loop's edge splits. P with blobs on all three edges:
    // the one pinned cell, no edge of it off the front. Round 1 splits its longest front edge,
    // (x, y), at m = (0.5, 0.5), on the front; both children of P are pinned with the one edge
    // (o, m) off the front, a spanned edge, which round 2 splits at c = (0.25, 0.25), off the
    // front (by the spanned pass). Left: no pinned cell; P's four descendants, all non-band, around
    // c; the front the same curve, (x, y) now (x, m) and (m, y). The front edges are tracked as the
    // offset class here, as the loop tracks them (the fixture tracks none): a split takes the
    // midpoint's front flag from the split edge's class (split_after_vertex()), which a front-edge
    // split reads.
    Parameters param;
    auto mesh = pocket_mesh_2d(param, {0, 1, 2});
    for (const auto& e : mesh->get_edges()) {
        if (!mesh->edge_is_offset_surface_live(e)) continue;
        auto& a = mesh->m_edge_attribute[e.eid(*mesh)];
        a.m_is_surface_fs = true;
        a.m_surface_class = TopoOffsetTriMesh::OFFSET_SURFACE_CLASS;
    }
    REQUIRE(count_pinned_2d(*mesh) == 1);
    for (size_t i = 0; i < 3; ++i) {
        for (size_t j = i + 1; j < 3; ++j) REQUIRE(front_edge_2d(*mesh, i, j));
    }
    REQUIRE(count_spanned_edges_2d(*mesh) == 0);
    REQUIRE(front_flags_live_2d(*mesh));
    const size_t n_edges0 = mesh->offset_surface_edges().size();
    const size_t n_cells0 = mesh->get_faces().size(), n_verts0 = mesh->get_vertices().size();

    mesh->front_pocket_split("test");

    CHECK(count_pinned_2d(*mesh) == 0);
    CHECK(count_spanned_edges_2d(*mesh) == 0);
    CHECK(mesh->check_mesh_connectivity_validity());
    CHECK(front_flags_live_2d(*mesh));
    // Two splits: m and c; (x, y) splits P and its blob triangle, (o, m) both children of P.
    CHECK(mesh->get_vertices().size() == n_verts0 + 2);
    CHECK(mesh->get_faces().size() == n_cells0 + 4);
    CHECK(mesh->get_incident_fids_for_edge(1, 2).empty());
    const size_t m = midpoint_xy_2d(*mesh);
    CHECK(mesh->m_vertex_extra[m].m_is_on_offset);
    CHECK(mesh->offset_surface_edges().size() == n_edges0 + 1);
    CHECK(front_edge_2d(*mesh, 1, m));
    CHECK(front_edge_2d(*mesh, m, 2));
    size_t c = std::numeric_limits<size_t>::max();
    for (const auto& v : mesh->get_vertices()) {
        if (mesh->m_vertex_attribute[v.vid(*mesh)].m_posf == Vector2d(0.25, 0.25)) c = v.vid(*mesh);
    }
    REQUIRE(c != std::numeric_limits<size_t>::max());
    CHECK_FALSE(mesh->m_vertex_extra[c].m_is_on_offset);
    const auto ring = mesh->get_one_ring_fids_for_vertex(c);
    CHECK(ring.size() == 4);
    for (const size_t f : ring) CHECK_FALSE(mesh->face_is_offset_band(f));
}

TEST_CASE("split-midpoint-on-input-2d", "[offset][2d]")
{
    // A split's midpoint is on the input complex only if the split edge is in it: both ends on
    // the complex AND the edge an edge of an input-complex face, or a tracked edge that is not the
    // front (a curve of the complex). The unit square as two triangles; its diagonal (0, 2) joins
    // two input vertices, and is split. As a chord -- untracked, between two background triangles
    // -- the midpoint is NOT on the input (the ends' AND alone said it was: triwild20k_172573's
    // hairpin chords, flagged up to 2.3 delta off the input). Tracked, or between two
    // input-complex triangles, it is.
    const int label = GENERATE(0, 1);
    const bool tracked = GENERATE(false, true);
    INFO("face label " << label << ", the diagonal tracked " << tracked);
    Parameters param;
    Eigen::MatrixXd V(4, 2);
    V << 0., 0., 1., 0., 1., 1., 0., 1.;
    auto mesh = energy_mesh_2d(param, V, {{{0, 1, 2}}, {{0, 2, 3}}}, {label, label}, line_field());
    mesh->m_edge_split_mode = TopoOffsetTriMesh::EdgeSplitMode::Optimization;
    for (size_t v = 0; v < 4; ++v) mesh->m_vertex_extra[v].m_is_on_input = v == 0 || v == 2;
    const TriMesh::Tuple diag = std::get<0>(mesh->tuple_from_edge({{0, 2}}));
    if (tracked) {
        auto& a = mesh->m_edge_attribute[diag.eid(*mesh)];
        a.m_is_surface_fs = true;
        a.m_surface_class = 0;
    }
    std::vector<TriMesh::Tuple> new_tris;
    REQUIRE(mesh->split_edge(diag, new_tris));
    size_t m = std::numeric_limits<size_t>::max();
    for (const auto& v : mesh->get_vertices()) {
        if (mesh->m_vertex_attribute[v.vid(*mesh)].m_posf == Vector2d(0.5, 0.5)) m = v.vid(*mesh);
    }
    REQUIRE(m != std::numeric_limits<size_t>::max());
    CHECK(mesh->m_vertex_extra[m].m_is_on_input == (label == 1 || tracked));
}

TEST_CASE("pocket-split-final-pass-2d", "[offset][2d][pocket_split]")
{
    // The 2D twin of pocket-split-tetwild-pass: in the final pass (m_freeze_front; 3D: a TetWild
    // pass) the slot is a no-op: the first fixture's pinned cell stays and the mesh is unchanged.
    Parameters param;
    auto mesh = pocket_mesh_2d(param, {1, 0});
    REQUIRE(count_pinned_2d(*mesh) == 1);
    const auto cells0 = sorted_cells_2d(*mesh);
    const auto edges0 = mesh->offset_surface_edges();
    const size_t n_verts0 = mesh->get_vertices().size();
    const auto unchanged = [&]() {
        CHECK(count_pinned_2d(*mesh) == 1);
        CHECK(mesh->get_vertices().size() == n_verts0);
        CHECK(sorted_cells_2d(*mesh) == cells0);
        CHECK(mesh->offset_surface_edges() == edges0);
    };

    mesh->m_freeze_front = true;
    mesh->front_pocket_split("test");
    unchanged();
    mesh->m_freeze_front = false;
}

TEST_CASE("spanned-split-edge-2d", "[offset][2d][pocket_split]")
{
    // The 2D twin of spanned-split-edge: the spanned split on a spanned edge with no pinned cell.
    // The first fixture with P coned from its centroid c, so (x, y) is still not a front edge
    // while its triangle (x, y, c) has c off the front (3D's (x, z) has two cells; this one is on
    // the domain boundary). The slot splits (x, y), and the front is the same set of edges.
    Parameters param;
    auto mesh = pocket_mesh_2d(param, {1, 0}, true);
    REQUIRE(count_pinned_2d(*mesh) == 0);
    REQUIRE_FALSE(front_edge_2d(*mesh, 1, 2));
    REQUIRE(mesh->get_incident_fids_for_edge(1, 2).size() == 1);
    REQUIRE(count_spanned_edges_2d(*mesh) == 1);
    REQUIRE(front_flags_live_2d(*mesh));
    const auto edges0 = mesh->offset_surface_edges();
    const auto cells0 = sorted_cells_2d(*mesh);
    const size_t n_cells0 = mesh->get_faces().size(), n_verts0 = mesh->get_vertices().size();

    mesh->front_pocket_split("test");

    CHECK(count_spanned_edges_2d(*mesh) == 0);
    CHECK(count_pinned_2d(*mesh) == 0);
    CHECK(mesh->check_mesh_connectivity_validity());
    CHECK(front_flags_live_2d(*mesh));
    CHECK(mesh->offset_surface_edges() == edges0);
    // One split, of (x, y): one vertex, off the front, and one triangle more; the edge is gone.
    CHECK(mesh->get_vertices().size() == n_verts0 + 1);
    CHECK(mesh->get_faces().size() == n_cells0 + 1);
    CHECK(mesh->get_incident_fids_for_edge(1, 2).empty());
    CHECK_FALSE(mesh->m_vertex_extra[midpoint_xy_2d(*mesh)].m_is_on_offset);
}

TEST_CASE("offset-energy-keys", "[offset][3d]" + release_only)
{
    // The energy's and the stencil's keys through the spec, as the app reads it: the defaults
    // ("exact_swept", offset_amips_weight 1, label_cleanup "one_sided_at_target", exit_no_folds
    // on, interleaved_smoothing off, coarsen_pass off, stencil_order 1 with
    // EXPERIMENTAL_stencil_type "subdivision", DEBUG_stencil off), each opt-in read through, and
    // the refusals (a negative weight, the spec's min; the "one_sided_at_target" clean-up under
    // "corner_bound"; "interior" / "fem" at order 0; DEBUG_stencil without DEBUG_output; the
    // removed band rule "surface", coarsening guard "no_rise" and settle_mark "stencil", and
    // their keys; the coarsening keys, the offset not coarsening).
    const auto spec = jse::embed::wmtk_topological_offset_spec::topological_offset_spec::spec();
    const auto with_app = [](nlohmann::json j) {
        j["application"] = "topological_offset";
        j["input"] = "unused.msh";
        if (!j.contains("offsets"))
            j["offsets"] = nlohmann::json::array({{{"selection", "tag_0"}}});
        return j;
    };
    const auto injected = [&](const nlohmann::json& j) {
        jse::JSE spec_engine;
        spec_engine.strict = true;
        REQUIRE(spec_engine.verify_json(with_app(j), spec));
        return spec_engine.inject_defaults(with_app(j), spec);
    };
    const Parameters by_default(injected(nlohmann::json::object()));
    CHECK(by_default.band_volume_rule == "exact_swept");
    CHECK(by_default.offset_amips_weight == 1.);
    CHECK(by_default.label_cleanup == "one_sided_at_target");
    CHECK(by_default.exit_no_folds);
    CHECK_FALSE(by_default.interleaved_smoothing);
    CHECK_FALSE(by_default.coarsen_pass);
    CHECK_FALSE(by_default.debug_stencil);
    CHECK(by_default.stencil_order == 1);
    CHECK(by_default.stencil_type == "subdivision");
    // the in-class defaults (a Parameters built without JSON) are the spec's
    const Parameters in_class{};
    CHECK(in_class.band_volume_rule == by_default.band_volume_rule);
    CHECK(in_class.offset_amips_weight == by_default.offset_amips_weight);
    CHECK(in_class.label_cleanup == by_default.label_cleanup);
    CHECK(in_class.exit_no_folds == by_default.exit_no_folds);
    CHECK(in_class.stencil_order == by_default.stencil_order);
    CHECK(in_class.stencil_type == by_default.stencil_type);
    CHECK(in_class.debug_stencil == by_default.debug_stencil);
    const Parameters weighted(injected({{"offset_amips_weight", 0.25}}));
    CHECK(weighted.offset_amips_weight == 0.25);
    // the stencil opt-ins read through together
    const Parameters opt_ins(injected(
        {{"offset_amips_weight", 100.},
         {"EXPERIMENTAL_stencil_type", "fem"},
         {"stencil_order", 5},
         {"EXPERIMENTAL_exit_no_folds", true},
         {"interleaved_smoothing", false},
         {"num_smoothing_passes", 2}}));
    CHECK(opt_ins.stencil_type == "fem");
    CHECK(opt_ins.stencil_order == 5);
    // "corner_bound": refused with the "one_sided_at_target" clean-up, the default (no exact
    // integral to read d through), read with the clean-up off
    CHECK_THROWS(Parameters{injected({{"EXPERIMENTAL_band_volume_rule", "corner_bound"}})});
    CHECK(
        Parameters{injected(
                       {{"EXPERIMENTAL_band_volume_rule", "corner_bound"},
                        {"EXPERIMENTAL_label_cleanup", "off"}})}
            .band_volume_rule == "corner_bound");
    const Parameters exact(injected(
        {{"EXPERIMENTAL_band_volume_rule", "exact"},
         {"EXPERIMENTAL_label_cleanup", "one_sided_at_target"}}));
    CHECK(exact.label_cleanup == "one_sided_at_target");
    jse::JSE negative;
    negative.strict = true;
    CHECK_FALSE(negative.verify_json(with_app({{"offset_amips_weight", -0.5}}), spec));
    // stencil_order 0: the corners under "subdivision", refused under "interior" and "fem"
    const Parameters corners(injected({{"stencil_order", 0}}));
    CHECK(corners.stencil_order == 0);
    CHECK_THROWS(
        Parameters{injected({{"stencil_order", 0}, {"EXPERIMENTAL_stencil_type", "interior"}})});
    CHECK_THROWS(
        Parameters{injected({{"stencil_order", 0}, {"EXPERIMENTAL_stencil_type", "fem"}})});
    jse::JSE strict;
    strict.strict = true;
    CHECK_FALSE(strict.verify_json(with_app({{"stencil_order", -1}}), spec));
    CHECK_FALSE(strict.verify_json(with_app({{"EXPERIMENTAL_stencil_type", "lagrange"}}), spec));
    const Parameters interior(injected({{"EXPERIMENTAL_stencil_type", "interior"}}));
    CHECK(interior.stencil_type == "interior");
    // DEBUG_stencil needs DEBUG_output; DEBUG_remote_output is gone: the spec refuses it
    CHECK_THROWS(Parameters{injected({{"DEBUG_stencil", true}})});
    CHECK(Parameters{injected({{"DEBUG_stencil", true}, {"DEBUG_output", true}})}.debug_stencil);
    CHECK_FALSE(strict.verify_json(with_app({{"DEBUG_remote_output", true}}), spec));
    // the band rule "surface", its settle keys and the "energy_decrease" clean-up are gone: the
    // spec refuses them
    CHECK_FALSE(strict.verify_json(with_app({{"EXPERIMENTAL_band_volume_rule", "surface"}}), spec));
    CHECK_FALSE(strict.verify_json(with_app({{"EXPERIMENTAL_settle_test", "stall"}}), spec));
    CHECK_FALSE(strict.verify_json(with_app({{"settle_stall_eps", 0.1}}), spec));
    CHECK_FALSE(
        strict.verify_json(with_app({{"EXPERIMENTAL_label_cleanup", "energy_decrease"}}), spec));
    // ... and so are the coarsening guard key and settle_mark "stencil"
    CHECK_FALSE(strict.verify_json(with_app({{"EXPERIMENTAL_coarsen_guard", "bar"}}), spec));
    CHECK_FALSE(strict.verify_json(with_app({{"settle_mark", "stencil"}}), spec));
    // ... and so is the coarsening group: the offset does not coarsen
    CHECK_FALSE(strict.verify_json(with_app({{"coarsen_pass", true}}), spec));
    CHECK_FALSE(strict.verify_json(with_app({{"coarsen_unbounded", false}}), spec));
    CHECK_FALSE(strict.verify_json(with_app({{"coarsen_max_rounds", 1}}), spec));
}

TEST_CASE("settle-turned-mark", "[offset][3d]" + release_only)
{
    // The turned mark (2026-12-02): a turn whose exit test passes halves the corners of every
    // offset face turned from the field, fold_test()'s face half (fold_face_turned()), and refines
    // only. On the 5 x 5 x 5 grid constructed at 0.2 under the default settle_mark, with
    // front_conv so large that no distance test marks anything, one turn (e_prev = the offset
    // energy, so it settles) at foldover_angle (a) 180: nothing turned, exit, nothing lowered;
    // (b) the median of the faces' field angles: exit still, every corner of a turned face
    // halved; refine_now false: exit, nothing lowered. (c) front_conv just under the worst front
    // vertex's distance from the level set, so the vertex test marks and the exit test fails: the
    // turned mark adds nothing, the same vertices lowered at the median as at 180.
    CHECK(TopoOffsetTetMesh::fold_face_turned(30.0001, 30.));
    CHECK_FALSE(TopoOffsetTetMesh::fold_face_turned(30., 30.));
    CHECK(TopoOffsetTetMesh::fold_face_turned(std::numeric_limits<double>::quiet_NaN(), 30.));
    const GridInput g = grid_input(5);
    Parameters param = construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.2}}})},
         {"num_threads", 0}},
        g.V);
    auto mesh =
        grid_offset_mesh(g, param, std::filesystem::temp_directory_path() / "wmtk_offset_turned");
    REQUIRE(mesh->m_offset_params.settle_mark == "vertex_edge");
    mesh->m_offset_params.front_conv = 10. * mesh->m_offset_params.target_distance;
    // The faces the mark reads (count_folds()'s: live, not on the domain boundary) and their
    // field angles.
    std::vector<std::pair<std::array<size_t, 3>, double>> faces;
    for (const auto& t : mesh->get_faces()) {
        if (!mesh->face_is_offset_surface_live(t) || !t.switch_tetrahedron(*mesh)) continue;
        const auto f = mesh->get_face_vids(t);
        faces.push_back({f, mesh->front_face_field_angle(f[0], f[1], f[2])});
    }
    REQUIRE(faces.size() > 2);
    for (const auto& [f, a] : faces) REQUIRE(std::isfinite(a));
    std::vector<double> angles;
    for (const auto& [f, a] : faces) angles.push_back(a);
    std::sort(angles.begin(), angles.end());
    const size_t nv = mesh->vert_capacity();
    std::vector<double> s0(nv);
    for (size_t v = 0; v < nv; ++v) s0[v] = mesh->m_vertex_attribute[v].m_sizing_scalar;
    const double s_floor = std::max(
        mesh->m_offset_params.min_sizing_scalar,
        mesh->m_offset_params.min_edge_length / mesh->m_params.l);
    struct Turn
    {
        bool exit = false;
        size_t lowered = 0, not_halved = 0, corners = 0;
    };
    const double fc_none = mesh->m_offset_params.front_conv;
    const auto turn = [&](const double angle, const bool refine, const double fc) {
        mesh->m_offset_params.foldover_angle = angle;
        mesh->m_offset_params.front_conv = fc;
        double e_prev = mesh->offset_energy();
        Turn t;
        t.exit = mesh->settle_refinement_turn(1, e_prev, refine);
        std::set<size_t> corners;
        for (const auto& [f, a] : faces) {
            if (a > angle) corners.insert(f.begin(), f.end());
        }
        t.corners = corners.size();
        for (size_t v = 0; v < nv; ++v) {
            double& s = mesh->m_vertex_attribute[v].m_sizing_scalar;
            if (s < s0[v]) ++t.lowered;
            if (corners.count(v) && !(s <= std::max(0.5 * s0[v], s_floor))) ++t.not_halved;
            s = s0[v]; // put back for the next turn
        }
        return t;
    };
    {
        const Turn a = turn(180., true, fc_none);
        CHECK(a.exit);
        CHECK(a.corners == 0);
        CHECK(a.lowered == 0);
    }
    const double median = angles[angles.size() / 2];
    REQUIRE(median < angles.back());
    {
        const Turn b = turn(median, true, fc_none);
        INFO("median field angle " << median << ", corners of turned faces " << b.corners);
        CHECK(b.exit); // refines only
        CHECK(b.corners >= 3);
        CHECK(b.not_halved == 0);
        CHECK(b.lowered >= b.corners);
        const Turn b0 = turn(median, false, fc_none);
        CHECK(b0.exit);
        CHECK(b0.lowered == 0);
    }
    {
        double worst_vertex = 0.;
        std::set<size_t> front;
        for (const auto& [f, a] : faces) front.insert(f.begin(), f.end());
        for (const size_t v : front) {
            const double r =
                mesh->m_offset_potential->relative_residual(mesh->m_vertex_attribute[v].m_posf);
            worst_vertex =
                std::max(worst_vertex, std::abs(mesh->m_offset_params.target_distance * r));
        }
        REQUIRE(worst_vertex > 0.);
        const double fc_c = worst_vertex * (1. - 1e-6);
        const Turn c = turn(median, true, fc_c);
        const Turn c180 = turn(180., true, fc_c);
        INFO("worst front vertex " << worst_vertex << ", lowered " << c.lowered);
        CHECK_FALSE(c.exit);
        CHECK(c180.lowered > 0);
        CHECK(c.lowered == c180.lowered);
    }
}

TEST_CASE("memory-output-with-offset-front", "[offset][3d][io]")
{
    // The memory export (collect_memory_output(), the route every run's output takes since the
    // new mesh IO) of a mesh with an offset potential and a front, as a run ends: under
    // DEBUG_stencil write_vtu() then also writes the stencil file (one point per stencil point of
    // every offset face), whose points are not the mesh's vertex slots. MEASURED 2026-10-29: every
    // run of the sonic stencil sweep on f9e9b94971 converged and then aborted in the export,
    // "Export references an inactive vertex" (compact_slot_outputs()). The export must succeed, its
    // keys be the offsets' own, and the mesh's rows be the live vertices.
    const GridInput g = grid_input(5);
    Parameters param = construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.2}}})},
         {"num_threads", 0}},
        g.V);
    param.debug_stencil = true;
    auto mesh =
        grid_offset_mesh(g, param, std::filesystem::temp_directory_path() / "wmtk_offset_memout");
    REQUIRE(mesh->m_offset_potential);
    REQUIRE(!mesh->offset_surface_faces().empty());
    io::ComponentIO context;
    REQUIRE_NOTHROW(collect_memory_output(*mesh, context));
    const auto& out = context.result.first;
    // The mesh alone, no envelope given: the front, the input complex and its edges are the
    // mesh's tags, not outputs of their own.
    CHECK(out.size() == 1);
    CHECK(out.count("mesh") == 1);
    CHECK(size_t(out.at("mesh").V.rows()) == mesh->get_vertices().size());
}

namespace {
/// [-n h / 2, n h / 2]^3 in n^3 cubes of edge h, six tets each around the cube's main diagonal:
/// the vertices, vertex (i, j, k) row i + (n + 1) (j + (n + 1) k); the tets, positively
/// oriented; per tet its cube (i, j, k).
struct CubeGrid
{
    Eigen::MatrixXd V;
    std::vector<std::array<int, 4>> T;
    std::vector<std::array<int, 3>> cube;
};
CubeGrid cube_grid(const int n, const double h)
{
    const auto vid = [&](int i, int j, int k) { return i + (n + 1) * (j + (n + 1) * k); };
    CubeGrid g;
    g.V.resize((n + 1) * (n + 1) * (n + 1), 3);
    for (int k = 0; k <= n; ++k) {
        for (int j = 0; j <= n; ++j) {
            for (int i = 0; i <= n; ++i) {
                g.V.row(vid(i, j, k)) << (i - 0.5 * n) * h, (j - 0.5 * n) * h, (k - 0.5 * n) * h;
            }
        }
    }
    const std::array<std::array<int, 3>, 6> perms = {
        {{{0, 1, 2}}, {{0, 2, 1}}, {{1, 0, 2}}, {{1, 2, 0}}, {{2, 0, 1}}, {{2, 1, 0}}}};
    for (int k = 0; k < n; ++k) {
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                for (const auto& pm : perms) {
                    std::array<int, 3> c = {{i, j, k}};
                    std::array<int, 4> t;
                    t[0] = vid(c[0], c[1], c[2]);
                    for (int s = 0; s < 3; ++s) {
                        ++c[size_t(pm[size_t(s)])];
                        t[size_t(s + 1)] = vid(c[0], c[1], c[2]);
                    }
                    g.T.push_back(positive(g.V, t));
                    g.cube.push_back({{i, j, k}});
                }
            }
        }
    }
    return g;
}

/// A rod where three blocks meet: [-1, 1]^3 in 4^3 cubes of edge 0.5 (cube_grid()), the cubes
/// in -0.5 <= z <= 0.5 tagged by quadrant around the z axis -- tag_0 x > 0 and y > 0, tag_1
/// x < 0, tag_2 x > 0 and y < 0 -- the rest ambient. "tag_0 & tag_1 & tag_2" is the segment
/// x = y = 0, -0.5 <= z <= 0.5, two grid edges with both ends inside the domain: the rod of the
/// 2026-10-16 rod fixture (rod.msh), on the grid.
MeshData rod_grid()
{
    const int n = 4;
    const double h = 0.5;
    const CubeGrid g = cube_grid(n, h);
    Eigen::MatrixXi Tm(int(g.T.size()), 4);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(g.T.size(), 4);
    for (size_t i = 0; i < g.T.size(); ++i) {
        for (int j = 0; j < 4; ++j) Tm(int(i), j) = g.T[i][size_t(j)];
        const double cx = (g.cube[i][0] + 0.5) * h - 1, cy = (g.cube[i][1] + 0.5) * h - 1,
                     cz = (g.cube[i][2] + 0.5) * h - 1;
        const int b = std::abs(cz) > 0.5 ? 3 : cx < 0 ? 1 : cy > 0 ? 0 : 2; // 3: ambient
        tags(i, b) = 1;
    }
    MeshData m = io::geometry_data(g.V, Tm, CellType::Tetrahedron);
    m.cells.at(CellType::Tetrahedron).attributes["tags"] = {
        tags,
        {"tag_0", "tag_1", "tag_2", "ambient"}};
    return m;
}
} // namespace

TEST_CASE("curve-offset-rod-held", "[offset][3d]" + release_only)
{
    // A curve offset (an input complex of segments): the band integral over segments, and the rod
    // held as tetwild holds its feature curves (hold_curves_and_points()). The run must not throw
    // -- construct_offset() checks that the rod's edges keep their feature tags through the march
    // -- and the input complex in the result must lie in the tube around the input segment, its
    // two ends still there. MEASURED (the rod fixture, exact rule, 7 turns): before the hold, the
    // rod's vertices 0.43 target_distance off the input, none of its edges tagged; before the
    // march carried the tags (EdgeSplittingTet), neither of its 2 edges tagged after it; with
    // both, every vertex on the input to 3e-16.
    // One turn: every operation -- split, collapse, swap, smoothing -- runs over the tags.
    const MeshData input = rod_grid();
    for (const std::string rule : {"exact", "exact_swept", "corner_bound"}) {
        INFO("EXPERIMENTAL_band_volume_rule " << rule);
        nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array(
                 {{{"selection", "tag_0 & tag_1 & tag_2"}, {"target_distance", 0.2}}})},
            {"EXPERIMENTAL_band_volume_rule", rule},
            {"max_rounds", 1},
            {"num_threads", 1},
            {"throw_on_nonconvergence", false}};
        // the default clean-up reads the exact integral, which "corner_bound" does not build
        if (rule == "corner_bound") j["EXPERIMENTAL_label_cleanup"] = "off";
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(j, {{"m", input}}));
        const MeshData& out = res.first.at("mesh");
        const auto labels = out.vertex_attributes.at("labels").doubles();
        // the tube's half-width: feature_envelope_ratio 1 x envelope_size, envelope_size_rel
        // 1e-3 of the box's diagonal
        const double eps = 1e-3 * 2. * std::sqrt(3.);
        size_t n_rod = 0;
        bool end_lo = false, end_hi = false;
        for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
            if (labels(v, 0) != 1.) continue;
            ++n_rod;
            const Vector3d p = out.V.row(v).transpose();
            const double z = std::clamp(p[2], -0.5, 0.5);
            CHECK((p - Vector3d(0, 0, z)).norm() <= eps);
            end_lo = end_lo || (p - Vector3d(0, 0, -0.5)).norm() <= eps;
            end_hi = end_hi || (p - Vector3d(0, 0, 0.5)).norm() <= eps;
        }
        CHECK(n_rod >= 3);
        CHECK(end_lo);
        CHECK(end_hi);
    }
}

TEST_CASE("curve-offset-inward-is-dropped", "[offset][3d]")
{
    // A curve has no cell to grow into: an offset with direction in whose selection has no cells
    // is dropped with a warning (label_input_complex()), and with no other entry the input comes
    // back unchanged. Until 2026-11 the run-wide offset_in on a curve threw.
    const MeshData input = rod_grid();
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets",
         nlohmann::json::array(
             {{{"selection", "tag_0 & tag_1 & tag_2"},
               {"direction", "in"},
               {"target_distance", 0.2}}})},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const MeshData& out = res.first.at("mesh");
    CHECK(out.V.rows() == input.V.rows());
    CHECK(
        out.cells.at(CellType::Tetrahedron).connectivity.rows() ==
        input.cells.at(CellType::Tetrahedron).connectivity.rows());
}

namespace {
/// rod_grid() with every tet ambient and two edge tags, the edge block tetwild and simwild write:
/// "curve", the segment x = y = 0, -0.5 <= z <= 0.5 (rod_grid()'s rod, without the blocks), and
/// "other", the segment x = y = 0.5, -0.5 <= z <= 0.5, 0.71 from it and out of the band.
MeshData rod_edge_grid()
{
    MeshData m = rod_grid();
    auto& tets = m.cells.at(CellType::Tetrahedron);
    const DataMatrix<uint8_t> ambient = DataMatrix<uint8_t>::Ones(tets.connectivity.rows(), 1);
    tets.attributes["tags"] = {ambient, {"ambient"}};
    const auto vid = [](int i, int j, int k) { return i + 5 * (j + 5 * k); }; // rod_grid()'s
    auto& edges = m.cells[CellType::Edge];
    edges.connectivity.resize(4, 2);
    DataMatrix<uint8_t> member = DataMatrix<uint8_t>::Zero(4, 2);
    for (int k = 1; k <= 2; ++k) {
        edges.connectivity(k - 1, 0) = vid(2, 2, k);
        edges.connectivity(k - 1, 1) = vid(2, 2, k + 1);
        member(k - 1, 0) = 1;
        edges.connectivity(k + 1, 0) = vid(3, 3, k);
        edges.connectivity(k + 1, 1) = vid(3, 3, k + 1);
        member(k + 1, 1) = 1;
    }
    edges.attributes["tags"] = {member, {"curve", "other"}};
    return m;
}
} // namespace

TEST_CASE("curve-offset-edge-tag", "[offset][3d]" + release_only)
{
    // An edge tag selected (label_input_complex()): the curve offset of a tetwild or simwild
    // feature curve, with no region around it. Every edge tag is held, selected or not
    // (hold_curves_and_points()), and written back as the result's edge block: each tag's edges
    // in the tube around its segment, the selected curve's ends kept.
    const MeshData input = rod_edge_grid();
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "curve"}, {"target_distance", 0.2}}})},
        {"max_rounds", 1},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const MeshData& out = res.first.at("mesh");
    const double eps = 1e-3 * 2. * std::sqrt(3.); // feature_envelope_ratio 1 x envelope_size
    REQUIRE(out.cells.count(CellType::Edge) == 1);
    const auto& block = out.cells.at(CellType::Edge);
    const auto& tags = block.attributes.at("tags");
    REQUIRE(tags.labels == std::vector<std::string>{"curve", "other"});
    const auto member = tags.integers();
    const auto dist = [](const Vector3d& p, const double x, const double y) {
        const double z = std::clamp(p[2], -0.5, 0.5);
        return (p - Vector3d(x, y, z)).norm();
    };
    double zlo[2] = {1., 1.}, zhi[2] = {-1., -1.};
    for (Eigen::Index r = 0; r < block.connectivity.rows(); ++r) {
        for (int t = 0; t < 2; ++t) {
            if (member(r, t) == 0) continue;
            for (int c = 0; c < 2; ++c) {
                const Vector3d p = out.V.row(block.connectivity(r, c)).transpose();
                CHECK(dist(p, t == 0 ? 0. : 0.5, t == 0 ? 0. : 0.5) <= eps);
                zlo[t] = std::min(zlo[t], p[2]);
                zhi[t] = std::max(zhi[t], p[2]);
            }
        }
    }
    for (int t = 0; t < 2; ++t) { // each curve whole, end to end
        INFO("edge tag " << tags.labels[size_t(t)]);
        CHECK(std::abs(zlo[t] + 0.5) <= eps);
        CHECK(std::abs(zhi[t] - 0.5) <= eps);
    }
    const auto labels = out.vertex_attributes.at("labels").doubles();
    size_t n_rod = 0;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        if (labels(v, 0) != 1.) continue;
        ++n_rod;
        CHECK(dist(out.V.row(v).transpose(), 0., 0.) <= eps);
    }
    CHECK(n_rod >= 3);
}

TEST_CASE("curve-offset-edge-tags-in-expression", "[offset][3d]")
{
    // An edge tag in an expression means what it means alone (label_offset()): "curve | other" is
    // both curves, every input-complex vertex on one of the two segments and both segments
    // whole, end to end. Refused until 2026-11 ("is selected alone").
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets",
         nlohmann::json::array({{{"selection", "curve | other"}, {"target_distance", 0.2}}})},
        {"optimize_offset", false},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(j, {{"m", rod_edge_grid()}}));
    const MeshData& out = res.first.at("mesh");
    const auto labels = out.vertex_attributes.at("labels").doubles();
    double zlo[2] = {1., 1.}, zhi[2] = {-1., -1.};
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        if (labels(v, 0) != 1.) continue;
        const Vector3d p = out.V.row(v).transpose();
        const int t = p[0] > 0.25 ? 1 : 0; // "curve" at x = y = 0, "other" at x = y = 0.5
        CHECK(std::abs(p[0] - 0.5 * t) < 1e-12);
        CHECK(std::abs(p[1] - 0.5 * t) < 1e-12);
        zlo[t] = std::min(zlo[t], p[2]);
        zhi[t] = std::max(zhi[t], p[2]);
    }
    for (int t = 0; t < 2; ++t) {
        CHECK(zlo[t] == -0.5);
        CHECK(zhi[t] == 0.5);
    }
}

namespace {
/// A curve as grid points (i, j, k) of curve_grid(), consecutive ones on one grid line.
using GridPolyline = std::vector<std::array<int, 3>>;
/// [-1, 1]^3 in 8^3 cubes of edge 0.25 (cube_grid()), every tet ambient, and an edge block: each
/// (name, polyline), every grid edge between consecutive points tagged with the name (a name given
/// twice tags both polylines), as tetwild and simwild write their feature curves.
MeshData curve_grid(const std::vector<std::pair<std::string, GridPolyline>>& curves)
{
    const int n = 8;
    const CubeGrid g = cube_grid(n, 0.25);
    const auto vid = [&](int i, int j, int k) { return i + (n + 1) * (j + (n + 1) * k); };
    Eigen::MatrixXi Tm(int(g.T.size()), 4);
    for (size_t i = 0; i < g.T.size(); ++i) {
        for (int j = 0; j < 4; ++j) Tm(int(i), j) = g.T[i][size_t(j)];
    }
    MeshData m = io::geometry_data(g.V, Tm, CellType::Tetrahedron);
    const DataMatrix<uint8_t> ambient = DataMatrix<uint8_t>::Ones(g.T.size(), 1);
    m.cells.at(CellType::Tetrahedron).attributes["tags"] = {ambient, {"ambient"}};
    std::vector<std::string> names;
    std::vector<std::pair<std::array<int, 2>, size_t>> edges; // grid edge, its name's column
    for (const auto& [name, poly] : curves) {
        auto it = std::find(names.begin(), names.end(), name);
        if (it == names.end()) it = names.insert(names.end(), name);
        const size_t col = size_t(it - names.begin());
        for (size_t p = 0; p + 1 < poly.size(); ++p) {
            std::array<int, 3> c = poly[p];
            while (c != poly[p + 1]) {
                const int a = vid(c[0], c[1], c[2]);
                for (int d = 0; d < 3; ++d)
                    c[size_t(d)] += (poly[p + 1][size_t(d)] > c[size_t(d)]) -
                                    (poly[p + 1][size_t(d)] < c[size_t(d)]);
                edges.push_back({{{a, vid(c[0], c[1], c[2])}}, col});
            }
        }
    }
    auto& block = m.cells[CellType::Edge];
    block.connectivity.resize(Eigen::Index(edges.size()), 2);
    DataMatrix<uint8_t> member = DataMatrix<uint8_t>::Zero(edges.size(), names.size());
    for (size_t r = 0; r < edges.size(); ++r) {
        block.connectivity(Eigen::Index(r), 0) = edges[r].first[0];
        block.connectivity(Eigen::Index(r), 1) = edges[r].first[1];
        member(r, edges[r].second) = 1;
    }
    block.attributes["tags"] = {member, names};
    return m;
}

/// The distance from p to the polyline of grid points (curve_grid()'s coordinates).
double grid_polyline_distance(const Vector3d& p, const GridPolyline& poly)
{
    const auto x = [](const std::array<int, 3>& c) {
        return Vector3d(c[0] * 0.25 - 1, c[1] * 0.25 - 1, c[2] * 0.25 - 1);
    };
    double d = std::numeric_limits<double>::infinity();
    for (size_t k = 0; k + 1 < poly.size(); ++k) {
        const Vector3d a = x(poly[k]), b = x(poly[k + 1]);
        const double t = std::clamp((p - a).dot(b - a) / (b - a).squaredNorm(), 0., 1.);
        d = std::min(d, (p - a - t * (b - a)).norm());
    }
    return d;
}
} // namespace

TEST_CASE("curve-offset-converges", "[offset][3d][.]")
{
    // Hidden, for the runs before a merge: a curve offset run to convergence (the settle exit,
    // throw_on_nonconvergence) on two curves no region surrounds -- a corner, and three arms
    // meeting out of a plane -- and every edge tag in its tube in the result. MEASURED
    // (2026-11-05, exact rule, 1 thread, Release, laptop): resolved at turns 6 and 5, 22 s and
    // 21 s. Its third case, a line with a second edge tag held inside its band, throws since the
    // held objects' rule (curve-offset-held-curve-inside-the-band).
    struct Case
    {
        std::string name;
        std::vector<std::pair<std::string, GridPolyline>> curves;
        double delta;
    };
    const std::vector<Case> cases = {
        {"corner", {{"curve", {{{2, 4, 4}}, {{4, 4, 4}}, {{4, 6, 4}}}}}, 0.2},
        {"junction",
         {{"curve", {{{4, 4, 4}}, {{6, 4, 4}}}},
          {"curve", {{{4, 4, 4}}, {{4, 6, 4}}}},
          {"curve", {{{4, 4, 4}}, {{4, 4, 6}}}}},
         0.2},
    };
    for (const Case& c : cases) {
        INFO(c.name);
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array({{{"selection", "curve"}, {"target_distance", c.delta}}})},
            {"max_rounds", 15},
            {"num_threads", 1},
            {"throw_on_nonconvergence", true}};
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(
                j,
                {{"m", curve_grid(c.curves)}}));
        const MeshData& out = res.first.at("mesh");
        const auto& block = out.cells.at(CellType::Edge);
        const auto& tags = block.attributes.at("tags");
        const auto member = tags.integers();
        const double eps = 1e-3 * 2. * std::sqrt(3.);
        for (Eigen::Index r = 0; r < block.connectivity.rows(); ++r) {
            for (size_t t = 0; t < tags.labels.size(); ++t) {
                if (member(r, Eigen::Index(t)) == 0) continue;
                for (int e = 0; e < 2; ++e) {
                    const Vector3d p = out.V.row(block.connectivity(r, e)).transpose();
                    double d = std::numeric_limits<double>::infinity();
                    for (const auto& [name, poly] : c.curves) {
                        if (name == tags.labels[t])
                            d = std::min(d, grid_polyline_distance(p, poly));
                    }
                    CHECK(d <= eps);
                }
            }
        }
    }
}


TEST_CASE("curve-offset-held-curve-inside-the-band", "[offset][3d][.]")
{
    // Hidden, and failing as the record of the case, as point-offset-held-point-inside-the-band:
    // a line offset to 0.3 with a second edge tag held 0.25 from it, inside its band. MEASURED
    // (2026-11-05): resolved at turn 11, 47 s, as the third case of curve-offset-converges. Since
    // the held objects' rule (the label clean-up keeps the band off a held object it did not touch
    // as constructed) the level set there is out of reach and the run throws at turn 2 (MEASURED
    // 2026-11-17, the hidden run before #1180's merge: "the label clean-up keeps 12 non-band
    // cell(s) wholly inside the level set out of the band, the first at a held curve"). Kept
    // until a flag lets the front go beyond the throw.
    const std::vector<std::pair<std::string, GridPolyline>> curves = {
        {"curve", {{{4, 4, 2}}, {{4, 4, 6}}}},
        {"other", {{{5, 4, 2}}, {{5, 4, 6}}}}};
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "curve"}, {"target_distance", 0.3}}})},
        {"max_rounds", 15},
        {"num_threads", 1},
        {"throw_on_nonconvergence", true}};
    REQUIRE_NOTHROW(
        components::topological_offset::topological_offset(j, {{"m", curve_grid(curves)}}));
}
namespace {
/// A grid point of curve_grid(), in its coordinates.
Vector3d grid_point(const std::array<int, 3>& c)
{
    return Vector3d(c[0] * 0.25 - 1, c[1] * 0.25 - 1, c[2] * 0.25 - 1);
}

/// curve_grid(curves) and a point block: each (name, grid point), its vertex under the name (a
/// name given twice labels both), as tetwild and simwild write their input points.
MeshData point_grid(
    const std::vector<std::pair<std::string, std::array<int, 3>>>& points,
    const std::vector<std::pair<std::string, GridPolyline>>& curves = {})
{
    MeshData m = curve_grid(curves);
    if (curves.empty()) m.cells.erase(CellType::Edge);
    const auto vid = [](const std::array<int, 3>& c) { return c[0] + 9 * (c[1] + 9 * c[2]); };
    std::vector<std::string> names;
    auto& block = m.cells[CellType::Point];
    block.connectivity.resize(Eigen::Index(points.size()), 1);
    std::vector<size_t> col;
    for (size_t r = 0; r < points.size(); ++r) {
        auto it = std::find(names.begin(), names.end(), points[r].first);
        if (it == names.end()) it = names.insert(names.end(), points[r].first);
        col.push_back(size_t(it - names.begin()));
        block.connectivity(Eigen::Index(r), 0) = vid(points[r].second);
    }
    DataMatrix<uint8_t> member = DataMatrix<uint8_t>::Zero(points.size(), names.size());
    for (size_t r = 0; r < points.size(); ++r) member(r, col[r]) = 1;
    block.attributes["tags"] = {member, names};
    return m;
}

/// The result's point block: per label, the positions of its rows' vertices.
std::map<std::string, std::vector<Vector3d>> result_points(const MeshData& out)
{
    std::map<std::string, std::vector<Vector3d>> by_label;
    const auto& block = out.cells.at(CellType::Point);
    const auto& tags = block.attributes.at("tags");
    const auto member = tags.integers();
    for (Eigen::Index r = 0; r < block.connectivity.rows(); ++r) {
        for (size_t t = 0; t < tags.labels.size(); ++t) {
            if (member(r, Eigen::Index(t)) != 0)
                by_label[tags.labels[t]].push_back(out.V.row(block.connectivity(r, 0)).transpose());
        }
    }
    return by_label;
}
} // namespace

TEST_CASE("point-offset-point-label", "[offset][3d]" + release_only)
{
    // A point label selected (label_input_complex()): the point offset of a tetwild or simwild
    // input point, its band a ball. Every input point is anchored, selected or not
    // (hold_curves_and_points()), and written back as the result's point block: each within its
    // anchor's radius, feature_envelope_ratio x envelope_size, of where it was given. The rules
    // and the ratio over its range: 0.01, 1 and 10.
    struct Case
    {
        std::string rule;
        double ratio;
    };
    const Case c = GENERATE(
        Case{"exact", 1.},
        Case{"exact_swept", 1.},
        Case{"corner_bound", 1.},
        Case{"exact", 0.01},
        Case{"exact", 10.});
    INFO("EXPERIMENTAL_band_volume_rule " << c.rule << ", feature_envelope_ratio " << c.ratio);
    // p at the origin, q 0.5 from it, out of the band at 0.2
    const std::array<int, 3> p{{4, 4, 4}}, q{{6, 4, 4}};
    nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.2}}})},
        {"EXPERIMENTAL_band_volume_rule", c.rule},
        {"feature_envelope_ratio", c.ratio},
        {"max_rounds", 1},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    // the default clean-up reads the exact integral, which "corner_bound" does not build
    if (c.rule == "corner_bound") j["EXPERIMENTAL_label_cleanup"] = "off";
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", point_grid({{"p", p}, {"q", q}})}}));
    const MeshData& out = res.first.at("mesh");
    const double r = c.ratio * 1e-3 * 2. * std::sqrt(3.); // the anchors' radius
    const auto points = result_points(out);
    REQUIRE(points.size() == 2);
    for (const auto& [label, at] : {std::pair("p", p), std::pair("q", q)}) {
        INFO("point " << label);
        REQUIRE(points.at(label).size() == 1);
        CHECK((points.at(label)[0] - grid_point(at)).norm() <= r);
    }
    // the complex: p alone, its vertex
    const auto labels = out.vertex_attributes.at("labels").doubles();
    size_t n_complex = 0;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        if (labels(v, 0) != 1.) continue;
        ++n_complex;
        CHECK((out.V.row(v).transpose() - grid_point(p)).norm() <= r);
    }
    CHECK(n_complex == 1);
}

TEST_CASE("point-offset-labels-in-expression", "[offset][3d]")
{
    // A point label in an expression means what it means alone, as an edge tag: "p | q" is both
    // points, and no other vertex. Refused until 2026-11 ("is selected alone").
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p | q"}, {"target_distance", 0.2}}})},
        {"optimize_offset", false},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", point_grid({{"p", {{4, 4, 4}}}, {"q", {{6, 4, 4}}}})}}));
    const MeshData& out = res.first.at("mesh");
    const auto labels = out.vertex_attributes.at("labels").doubles();
    std::vector<Vector3d> complex;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        if (labels(v, 0) == 1.) complex.push_back(out.V.row(v).transpose());
    }
    REQUIRE(complex.size() == 2);
    const bool p_first = (complex[0] - grid_point({{4, 4, 4}})).norm() < 1e-12;
    CHECK((complex[p_first ? 0 : 1] - grid_point({{4, 4, 4}})).norm() < 1e-12);
    CHECK((complex[p_first ? 1 : 0] - grid_point({{6, 4, 4}})).norm() < 1e-12);
}

TEST_CASE("point-offset-label-names", "[offset][3d]")
{
    // One name is one input (init_from_image()): a point label an edge tag also has is that
    // input's points beside its curve, selected with it; one a region has is refused.
    SECTION("an edge tag's")
    {
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array({{{"selection", "curve"}, {"target_distance", 0.2}}})},
            {"optimize_offset", false},
            {"num_threads", 1}};
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(
                j,
                {{"m",
                  point_grid({{"curve", {{6, 4, 4}}}}, {{"curve", {{{2, 4, 4}}, {{4, 4, 4}}}}})}}));
        const MeshData& out = res.first.at("mesh");
        const auto labels = out.vertex_attributes.at("labels").doubles();
        bool point_in_complex = false;
        for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
            if (labels(v, 0) == 1. &&
                (out.V.row(v).transpose() - grid_point({{6, 4, 4}})).norm() < 1e-12)
                point_in_complex = true;
        }
        CHECK(point_in_complex);
        CHECK(result_points(out).at("curve").size() == 1);
    }
    SECTION("a region's")
    {
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array({{{"selection", "ambient"}, {"target_distance", 0.2}}})},
            {"num_threads", 1}};
        REQUIRE_THROWS_WITH(
            components::topological_offset::topological_offset(
                j,
                {{"m", point_grid({{"ambient", {{4, 4, 4}}}})}}),
            Catch::Matchers::ContainsSubstring("is also a tet or face tag"));
    }
}

TEST_CASE("empty-input-complex-keeps-curves-and-points", "[offset][3d]")
{
    // An offset_selection naming a region with no tet: the input complex is empty, and the run
    // returns the mesh as loaded before anything is held (topological_offset.cpp). Its result
    // keeps the input's edge block and point block, as a run with a band does.
    MeshData input = point_grid({{"p", {{4, 4, 4}}}}, {{"curve", {{{2, 4, 4}}, {{6, 4, 4}}}}});
    auto& tets = input.cells.at(CellType::Tetrahedron);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(tets.connectivity.rows(), 2);
    tags.col(0).setOnes();
    tets.attributes["tags"] = {tags, {"ambient", "nothing"}};
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "nothing"}, {"target_distance", 0.2}}})},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const MeshData& out = res.first.at("mesh");
    // the curve: the four grid edges from x = -0.5 to x = 0.5 on the x axis
    REQUIRE(out.cells.count(CellType::Edge) == 1);
    const auto& edges = out.cells.at(CellType::Edge);
    CHECK(edges.attributes.at("tags").labels == std::vector<std::string>{"curve"});
    CHECK(edges.connectivity.rows() == 4);
    for (Eigen::Index r = 0; r < edges.connectivity.rows(); ++r) {
        for (int c = 0; c < 2; ++c) {
            const Vector3d x = out.V.row(edges.connectivity(r, c)).transpose();
            CHECK(std::abs(x[0]) <= 0.5);
            CHECK(x.tail<2>().norm() == 0.);
        }
    }
    // the point, at the origin
    REQUIRE(out.cells.count(CellType::Point) == 1);
    const auto points = result_points(out);
    REQUIRE(points.size() == 1);
    REQUIRE(points.at("p").size() == 1);
    CHECK(points.at("p")[0] == grid_point({{4, 4, 4}}));
}

namespace {
/// The offset of point_grid(points)'s point p at `delta`, run to convergence (the settle exit,
/// throw_on_nonconvergence), and every input point within its anchor's radius in the result.
void require_point_offset_converges(
    const std::vector<std::pair<std::string, std::array<int, 3>>>& points,
    const double delta)
{
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", delta}}})},
        {"max_rounds", 15},
        {"num_threads", 1},
        {"throw_on_nonconvergence", true}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(j, {{"m", point_grid(points)}}));
    const auto out = result_points(res.first.at("mesh"));
    const double r = 1e-3 * 2. * std::sqrt(3.);
    for (const auto& [name, at] : points) {
        INFO("point " << name);
        REQUIRE(out.at(name).size() == 1);
        CHECK((out.at(name)[0] - grid_point(at)).norm() <= r);
    }
}
} // namespace

TEST_CASE("point-offset-converges", "[offset][3d][.]")
{
    // Hidden, for the runs before a merge: a point offset alone, run to convergence.
    require_point_offset_converges({{"p", {{4, 4, 4}}}}, 0.2);
}

TEST_CASE("point-offset-held-point-inside-the-band", "[offset][3d][.]")
{
    // Hidden, and failing until the front can be kept off a held vertex that cannot reach the
    // level set; the hidden runs record it until then. p is offset to 0.3, and q, a second input
    // point, is held 0.25 from it, inside the band. MEASURED (2026-11-06, frames): turn 1's label
    // clean-up puts q's vertex on the front. Its anchor (feature_envelope_ratio x envelope_size,
    // 0.0035) lets it reach at most 0.2535, 0.047 short of the level set and beyond the bar
    // (front_conv, 0.1 x 0.3), so the front never resolves there and folds around q through the
    // 15th turn. With feature_envelope_ratio 10, q reaches 0.274, within the bar, and the run
    // converges. It is the contradiction check_no_vertex_on_both_surfaces() refuses at
    // construction for a vertex on the input complex (double_sphere with tag_1 protected throws
    // there, 2026-11-09): a front vertex held where it cannot reach the level set. Since
    // 2026-11-10 the clean-up keeps q out of the band
    // (label-cleanup-keeps-held-point-off-the-band); the run still does not converge (MEASURED, 15
    // turns, exact and exact_swept: q never on the front, 2-6 folded faces on the boundary of q's
    // cells), as the level set near q is not attainable without the band touching q; since the
    // same day it throws there (unreachable-level-set-throws: turn 2), and stays hidden and failing
    // as the record of the case until a flag lets the front go beyond the throw.
    require_point_offset_converges({{"p", {{4, 4, 4}}}, {"q", {{5, 4, 4}}}}, 0.3);
}

namespace {
/// Per vertex of the result: whether a band cell (a tet tagged `band_tag`) has it as a corner.
std::vector<char> band_touched(const MeshData& out, const std::string& band_tag = "newtag")
{
    const auto& tets = out.cells.at(CellType::Tetrahedron);
    const auto& tags = tets.attributes.at("tags");
    const auto it = std::find(tags.labels.begin(), tags.labels.end(), band_tag);
    REQUIRE(it != tags.labels.end());
    const Eigen::Index col = Eigen::Index(it - tags.labels.begin());
    const auto member = tags.integers();
    std::vector<char> touched(size_t(out.V.rows()), 0);
    for (Eigen::Index r = 0; r < tets.connectivity.rows(); ++r) {
        if (member(r, col) == 0) continue;
        for (int c = 0; c < 4; ++c) touched[size_t(tets.connectivity(r, c))] = 1;
    }
    return touched;
}

/// The result's curve vertices on the side sign(x) = `side` of the origin, nearest first: their
/// |x| and whether a band cell touches them.
std::vector<std::pair<double, bool>>
curve_side(const MeshData& out, const std::vector<char>& touched, const int side)
{
    std::vector<Eigen::Index> vs;
    const auto& edges = out.cells.at(CellType::Edge);
    for (Eigen::Index r = 0; r < edges.connectivity.rows(); ++r) {
        for (int c = 0; c < 2; ++c) vs.push_back(edges.connectivity(r, c));
    }
    std::sort(vs.begin(), vs.end());
    vs.erase(std::unique(vs.begin(), vs.end()), vs.end());
    std::vector<std::pair<double, bool>> side_vs;
    for (const Eigen::Index v : vs) {
        const double x = out.V(v, 0);
        if (x * side > 0) side_vs.emplace_back(std::abs(x), touched[size_t(v)] != 0);
    }
    std::sort(side_vs.begin(), side_vs.end());
    return side_vs;
}
} // namespace

namespace {
/// The cells (2D: triangles) the label clean-up flipped, either way, summed over a run's log.
size_t cleanup_flips(const std::string& log)
{
    size_t n = 0;
    for (const std::string head : {"flipped non-band -> band ", "band -> non-band "}) {
        for (size_t at = log.find(head); at != std::string::npos; at = log.find(head, at + 1)) {
            n += std::stoul(log.substr(at + head.size()));
        }
    }
    return n;
}
} // namespace

TEST_CASE("label-cleanup-keeps-the-surface-flag-exact", "[offset][3d]" + release_only)
{
    // The base's m_is_on_surface is exactly vertex_has_tracked_face() through the loop: the label
    // clean-up re-derives it for the corners of every cell it flips, so a vertex the band grows
    // past, whose front faces stop being front, loses it. The engine decides from the flag (its
    // collapse keeps a flagged vertex on the surface). perform_sanity_checks compares the two
    // after every clean-up and every turn and throws on a difference. MEASURED (2026-11-17), when
    // the flag was never cleared: the held-point input of 2026-11-06 (q 0.25 from p, p offset to
    // 0.3, exact_swept, 15 turns) flipped 61 cells at turn 1 and left 4 vertices flagged with no
    // tracked face to the end. Here the same geometry on point_grid() (q held as in
    // label-cleanup-keeps-held-point-off-the-band), one turn, the check on: MEASURED
    // (2026-11-17), turn 1's clean-up flips 61 cells, and with the flag never cleared the check
    // after it throws. (A run on meshes in memory logs to its own console logger, so the count
    // is not read back here.)
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
        {"max_rounds", 1},
        {"throw_on_unreachable_level_set", false},
        {"perform_sanity_checks", true},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    REQUIRE_NOTHROW(
        components::topological_offset::topological_offset(
            j,
            {{"m", point_grid({{"p", {{4, 4, 4}}}, {"q", {{5, 4, 4}}}})}}));
}

TEST_CASE("label-cleanup-keeps-held-point-off-the-band", "[offset][3d]" + release_only)
{
    // The construction's topology kept (the clean-up's held objects' test, 2026-11-10): q, a held
    // point 0.25 from p and so inside p's level set at 0.3, is out of the band as constructed
    // (the march traces to 0.125), and no band cell ever has it as a corner. MEASURED before the
    // test, 15 turns: turn 1's clean-up took 6 of q's 30 cells into the band, so q joined the
    // front; under exact_swept turn 11 took its last non-band cell and the band enclosed q.
    const std::string rule = GENERATE("exact", "exact_swept");
    INFO("EXPERIMENTAL_band_volume_rule " << rule);
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
        {"EXPERIMENTAL_band_volume_rule", rule},
        {"max_rounds", 3},
        {"throw_on_unreachable_level_set", false}, // the topology is what is tested
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", point_grid({{"p", {{4, 4, 4}}}, {"q", {{5, 4, 4}}}})}}));
    const MeshData& out = res.first.at("mesh");
    const auto touched = band_touched(out);
    const Vector3d q = result_points(out).at("q").at(0);
    Eigen::Index qv = 0;
    for (Eigen::Index v = 1; v < out.V.rows(); ++v) {
        if ((out.V.row(v).transpose() - q).norm() < (out.V.row(qv).transpose() - q).norm()) qv = v;
    }
    REQUIRE((out.V.row(qv).transpose() - q).norm() == 0.);
    CHECK(touched[size_t(qv)] == 0);
}

TEST_CASE("label-cleanup-held-curves", "[offset][3d]" + release_only)
{
    // The construction's topology kept on held curves (the clean-up's held objects' test,
    // 2026-11-10), p offset to 0.3:
    //   a curve out of the band as constructed, 0.25 from p at its nearest (y = 0.25, x in
    //     [-0.5, 0.5]), part of it inside the level set: no band cell touches it;
    //   a curve through p (the x axis, x in [-0.75, 0.75]), in the band near p and crossing the
    //     front once on each side: the crossing moves out along it -- the band reaches past the
    //     march's 0.125, to the grid vertex at 0.25 -- and stays one crossing, the band's cells
    //     touching a run of the curve from p outward and nothing beyond it.
    const std::string rule = GENERATE("exact", "exact_swept");
    const bool through = GENERATE(false, true);
    INFO(
        "EXPERIMENTAL_band_volume_rule " << rule << ", curve "
                                         << (through ? "through p" : "off the band"));
    const GridPolyline curve =
        through ? GridPolyline{{{1, 4, 4}}, {{7, 4, 4}}} : GridPolyline{{{2, 5, 4}}, {{6, 5, 4}}};
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
        {"EXPERIMENTAL_band_volume_rule", rule},
        {"max_rounds", 3},
        {"throw_on_unreachable_level_set", false}, // the topology is what is tested
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", point_grid({{"p", {{4, 4, 4}}}}, {{"curve", curve}})}}));
    const MeshData& out = res.first.at("mesh");
    const auto touched = band_touched(out);
    for (const int side : {-1, 1}) {
        INFO("side " << side);
        const auto vs = curve_side(out, touched, side);
        REQUIRE(!vs.empty());
        if (!through) {
            for (const auto& [x, t] : vs) CHECK(!t);
            continue;
        }
        size_t n_touched = 0;
        while (n_touched < vs.size() && vs[n_touched].second) ++n_touched;
        for (size_t k = n_touched; k < vs.size(); ++k) CHECK(!vs[k].second);
        REQUIRE(n_touched > 0);
        CHECK(vs[n_touched - 1].first >= 0.25);
    }
}

TEST_CASE("label-cleanup-held-curve-contact-stays-points", "[offset][3d]" + release_only)
{
    // The fixture of label-cleanup-held-curves, the curve through p: the front meets the held
    // curve at points, as constructed, and keeps meeting it at points. A curve edge with band and
    // non-band cells around it is the front running along the curve -- a point of contact grown
    // into a segment, which no homeomorphism of the domain gives. The label-change test refuses
    // every one-cell change touching the curve, and the crossing moves along it only as a group
    // move (LabelChangeSlides.hpp, edge_star_3d: all cells around a curve edge at once).
    const std::string rule = GENERATE("exact", "exact_swept");
    INFO("EXPERIMENTAL_band_volume_rule " << rule);
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
        {"EXPERIMENTAL_band_volume_rule", rule},
        {"max_rounds", 3},
        {"throw_on_unreachable_level_set", false},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m",
              point_grid(
                  {{"p", {{4, 4, 4}}}},
                  {{"curve", GridPolyline{{{1, 4, 4}}, {{7, 4, 4}}}}})}}));
    const MeshData& out = res.first.at("mesh");
    const auto& tets = out.cells.at(CellType::Tetrahedron);
    const auto& tags = tets.attributes.at("tags");
    const Eigen::Index col = Eigen::Index(
        std::find(tags.labels.begin(), tags.labels.end(), "newtag") - tags.labels.begin());
    REQUIRE(col < Eigen::Index(tags.labels.size()));
    const auto member = tags.integers();
    const auto& edges = out.cells.at(CellType::Edge);
    REQUIRE(edges.connectivity.rows() > 0);
    for (Eigen::Index r = 0; r < edges.connectivity.rows(); ++r) {
        const Eigen::Index a = edges.connectivity(r, 0), b = edges.connectivity(r, 1);
        bool band = false, non = false;
        for (Eigen::Index s = 0; s < tets.connectivity.rows(); ++s) {
            bool has_a = false, has_b = false;
            for (int c = 0; c < 4; ++c) {
                has_a = has_a || tets.connectivity(s, c) == a;
                has_b = has_b || tets.connectivity(s, c) == b;
            }
            if (!has_a || !has_b) continue;
            (member(s, col) != 0 ? band : non) = true;
        }
        if (band && non) {
            FAIL_CHECK(
                "curve edge x = " << out.V(a, 0) << " to " << out.V(b, 0) << " on the front");
        }
    }
}

TEST_CASE("label-cleanup-held-surfaces", "[offset][3d]" + release_only)
{
    // The construction's topology kept on held surfaces (the clean-up's held objects' test,
    // 2026-11-10): p offset to 0.3 with a held surface 0.25 from it, which the band as
    // constructed (the march traces to 0.125) does not touch, so no band cell ever has a corner
    // on it -- the front stops a layer of cells short of it:
    //   a region boundary, the plane x = 0.25 between region A (x < 0.25) and region B;
    //   the box: p at x = -0.75, the wall x = -1 0.25 away.
    const std::string rule = GENERATE("exact", "exact_swept");
    const bool box = GENERATE(false, true);
    INFO(
        "EXPERIMENTAL_band_volume_rule " << rule << ", "
                                         << (box ? "the box" : "a region boundary"));
    const std::array<int, 3> p =
        box ? std::array<int, 3>{{1, 4, 4}} : std::array<int, 3>{{4, 4, 4}};
    MeshData input = point_grid({{"p", p}});
    if (!box) {
        auto& tets = input.cells.at(CellType::Tetrahedron);
        DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(tets.connectivity.rows(), 2);
        for (Eigen::Index r = 0; r < tets.connectivity.rows(); ++r) {
            double x = 0.;
            for (int c = 0; c < 4; ++c) x += input.V(tets.connectivity(r, c), 0) / 4.;
            tags(r, x > 0.25 ? 1 : 0) = 1;
        }
        tets.attributes["tags"] = {tags, {"A", "B"}};
    }
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
        {"EXPERIMENTAL_band_volume_rule", rule},
        {"max_rounds", 3},
        {"throw_on_unreachable_level_set", false}, // the topology is what is tested
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const MeshData& out = res.first.at("mesh");
    const auto touched = band_touched(out);
    const std::vector<char> held =
        box ? std::vector<char>{} : band_touched(out, "B"); // the corners of region B's cells
    size_t n_held = 0;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        const bool on = box ? out.V(v, 0) == -1. : held[size_t(v)] != 0;
        if (!on) continue;
        ++n_held;
        CHECK(touched[size_t(v)] == 0);
    }
    CHECK(n_held > 0);
}

TEST_CASE("unreachable-level-set-throws", "[offset][3d]" + release_only)
{
    // The level set out of reach (check_level_set_reachable(), 2026-11-10): p offset to 0.3 with
    // a held object the band did not touch as constructed. Inside the level set -- a curve, a
    // region boundary, the box, each 0.25 from p -- the run throws at a settled turn or at the
    // loop's end. A curve the band crosses as constructed (through p) is reachable by moving the
    // crossing along it: no throw. Nor a held point inside the level set by less than front_conv
    // (q 0.25 from p at target 0.27: 0.02 inside, front_conv 0.027): a front passing outside it
    // is within the bar. A held point deeper inside (q at target 0.3) is not asserted: the check
    // sees it only through a non-band cell wholly inside the level set that the clean-up keeps
    // out, and the cells around q need not be one. MEASURED (CI, 2026-11-17): macOS and Linux
    // throw at turn 2; on Windows the mesh differs from turn 1, every cell next to q crosses the
    // level set, and the run ends after 3 turns, unconverged, without the throw.
    const std::string rule = GENERATE("exact", "exact_swept");
    const std::string held =
        GENERATE("curve", "region", "box", "curve through p", "point within the bar");
    INFO("EXPERIMENTAL_band_volume_rule " << rule << ", held: " << held);
    const std::array<int, 3> p =
        held == "box" ? std::array<int, 3>{{1, 4, 4}} : std::array<int, 3>{{4, 4, 4}};
    std::vector<std::pair<std::string, std::array<int, 3>>> points{{"p", p}};
    if (held == "point within the bar") points.push_back({"q", {{5, 4, 4}}});
    std::vector<std::pair<std::string, GridPolyline>> curves;
    if (held == "curve") curves.push_back({"curve", {{{2, 5, 4}}, {{6, 5, 4}}}});
    if (held == "curve through p") curves.push_back({"curve", {{{1, 4, 4}}, {{7, 4, 4}}}});
    MeshData input = point_grid(points, curves);
    if (held == "region") {
        auto& tets = input.cells.at(CellType::Tetrahedron);
        DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(tets.connectivity.rows(), 2);
        for (Eigen::Index r = 0; r < tets.connectivity.rows(); ++r) {
            double x = 0.;
            for (int c = 0; c < 4; ++c) x += input.V(tets.connectivity(r, c), 0) / 4.;
            tags(r, x > 0.25 ? 1 : 0) = 1;
        }
        tets.attributes["tags"] = {tags, {"A", "B"}};
    }
    const double target = held == "point within the bar" ? 0.27 : 0.3;
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", target}}})},
        {"EXPERIMENTAL_band_volume_rule", rule},
        {"max_rounds", 3},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    if (held == "curve through p" || held == "point within the bar") {
        REQUIRE_NOTHROW(components::topological_offset::topological_offset(j, {{"m", input}}));
    } else {
        REQUIRE_THROWS_WITH(
            components::topological_offset::topological_offset(j, {{"m", input}}),
            Catch::Matchers::ContainsSubstring("the level set is out of reach"));
    }
}

namespace {
/// The 2D twin of grid_point(): grid point (i, j) of point_grid_2d().
Vector2d grid_point_2d(const std::array<int, 2>& c)
{
    return Vector2d(c[0] * 0.25 - 1, c[1] * 0.25 - 1);
}

/// A curve as grid points (i, j) of point_grid_2d(), consecutive ones on one grid line: the 2D
/// twin of GridPolyline.
using GridPolyline2d = std::vector<std::array<int, 2>>;

/// The clean-up tests' Parameters in 2D: p offset to `target`, the clean-up "one_sided_at_target"
/// ("one_sided", its side test alone, until that mode was removed 2026-12).
Parameters cleanup_params_2d(const double target)
{
    Eigen::MatrixXd box(2, 2);
    box << -1., -1., 1., 1.;
    return construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", target}}})},
         {"EXPERIMENTAL_label_cleanup", "one_sided_at_target"},
         {"num_threads", 0}},
        box);
}

/// Input points as (name, grid point (i, j)), the 2D twin of point_grid()'s point block.
using GridPoints2d = std::vector<std::pair<std::string, std::array<int, 2>>>;

/// The 2D twin of point_grid() and the 3D tests' construction, driven directly (the end-to-end
/// twins drive the app, grid_2d()): [-1, 1]^2 in 8^2 squares of edge 0.25, each split along its
/// diagonal from (i, j) to (i + 1, j + 1); every triangle ambient, or with `regions` tagged A
/// (centroid x < 0.25) or B; a curve group along `curve` (none if empty); `points` the input
/// points (a point block, each vertex under its name), as the 2D driver passes them; the grid
/// point p the input complex, a point, labelled by hand (the app selects it by label, as 3D's).
/// Constructed at `param`'s target -- the construction holds the points
/// (hold_curves_and_points()) -- the field and the exact integral built, the optimization's labels
/// set, as optimize_offset() sets them before the loop.
std::unique_ptr<TopoOffsetTriMesh> point_grid_2d(
    Parameters& param,
    const std::array<int, 2>& p,
    const GridPolyline2d& curve = {},
    const bool regions = false,
    const GridPoints2d& points = {})
{
    const int n = 8;
    const auto vid = [&](const int i, const int j) { return i + (n + 1) * j; };
    Eigen::MatrixXd V((n + 1) * (n + 1), 2);
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) V.row(vid(i, j)) = grid_point_2d({{i, j}}).transpose();
    }
    Eigen::MatrixXi F(2 * n * n, 3);
    int r = 0;
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            F.row(r++) << vid(i, j), vid(i + 1, j), vid(i + 1, j + 1);
            F.row(r++) << vid(i, j), vid(i + 1, j + 1), vid(i, j + 1);
        }
    }
    MatrixSi tags(F.rows(), regions ? 2 : 1);
    if (regions) {
        for (Eigen::Index f = 0; f < F.rows(); ++f) {
            const double x = (V(F(f, 0), 0) + V(F(f, 1), 0) + V(F(f, 2), 0)) / 3.;
            tags.coeffRef(f, x > 0.25 ? 1 : 0) = 1;
        }
    }
    Eigen::MatrixXd CV(Eigen::Index(curve.size()), 2);
    Eigen::MatrixXi CE(curve.empty() ? 0 : Eigen::Index(curve.size() - 1), 2);
    for (size_t k = 0; k < curve.size(); ++k) {
        CV.row(Eigen::Index(k)) = grid_point_2d(curve[k]).transpose();
        if (k + 1 < curve.size()) CE.row(Eigen::Index(k)) << int(k), int(k + 1);
    }
    auto mesh = std::make_unique<TopoOffsetTriMesh>(param, 0);
    // The point block, as the 3D driver sets it before init_from_image(): the names, and per
    // point its vertex and the index of its name.
    std::vector<size_t> point_vids;
    for (const auto& [name, at] : points) {
        auto it = std::find(mesh->m_point_names.begin(), mesh->m_point_names.end(), name);
        if (it == mesh->m_point_names.end())
            it = mesh->m_point_names.insert(mesh->m_point_names.end(), name);
        mesh->m_input_point_labels.push_back(int(it - mesh->m_point_names.begin()));
        point_vids.push_back(size_t(vid(at[0], at[1])));
    }
    mesh->init_from_image(
        V,
        F,
        tags,
        CV,
        CE,
        regions ? std::vector<std::string>{"A", "B"} : std::vector<std::string>{"a"},
        "curve",
        Eigen::MatrixXi(),
        MatrixSi(),
        {},
        MatrixSi(),
        point_vids);
    // protected_tags names tags of this mesh (the curve group "curve" among them): parsed here, as
    // topological_offset.cpp parses it once the mesh is read.
    mesh->m_offset_params.parse_protected_tags(mesh->m_tag_name_to_id);
    mesh->m_vertex_extra[size_t(vid(p[0], p[1]))].label = 1;
    mesh->mark_input_complex_vertices();
    mesh->init_input_complex_bvh();
    mesh->consolidate_mesh();
    mesh->construct_offset(std::filesystem::temp_directory_path() / "wmtk_offset_cleanup_2d");
    mesh->init_offset_potential();
    mesh->label_offset_boundary();
    REQUIRE(mesh->m_band_exact != nullptr);
    return mesh;
}

/// The 2D twin of band_touched(): per vertex, whether a band triangle has it as a corner.
std::vector<char> band_touched_2d(const TopoOffsetTriMesh& m)
{
    std::vector<char> touched(m.vert_capacity(), 0);
    for (const auto& f : m.get_faces()) {
        const size_t fid = f.fid(m);
        if (!m.face_is_offset_band(fid)) continue;
        for (const size_t v : m.oriented_tri_vids(fid)) touched[v] = 1;
    }
    return touched;
}

/// The band's triangles.
size_t band_count_2d(const TopoOffsetTriMesh& m)
{
    size_t n = 0;
    for (const auto& f : m.get_faces()) n += m.face_is_offset_band(f.fid(m)) ? 1 : 0;
    return n;
}

/// The vertex at x exactly.
size_t vertex_at_2d(const TopoOffsetTriMesh& m, const Vector2d& x)
{
    size_t found = std::numeric_limits<size_t>::max();
    for (const auto& v : m.get_vertices()) {
        if (m.m_vertex_attribute[v.vid(m)].m_posf == x) found = v.vid(m);
    }
    INFO("a vertex at (" << x.x() << ", " << x.y() << ")");
    REQUIRE(found != std::numeric_limits<size_t>::max());
    return found;
}

/// Whether vertex v is anchored (hold_curves_and_points()).
bool anchored_2d(const TopoOffsetTriMesh& m, const size_t v)
{
    return m.m_track_feature_points &&
           m.m_feature_point_attribute[v].m_feature_point_id != TriOptimizerMesh::NO_FEATURE_POINT;
}
} // namespace

TEST_CASE("hold-curves-and-points-2d", "[offset][2d]")
{
    // What the construction holds (hold_curves_and_points()), the 2D twin of
    // point-offset-point-label's holding, on the construction (point-offset-point-label-2d runs
    // it through the app): p, the
    // complex, offset to 0.2, q an input point 0.5 from it, out of the band, and an open curve
    // y = 0.5, x in [-0.5, 0.5]. Every input point is anchored with its label, selected or not,
    // in a ball of feature_envelope_ratio x envelope_size about where it was given; p as an input
    // point or, labelled by hand alone, as an isolated point of a complex without faces, at the
    // same radius; the curve's two ends, where a held curve ends, in balls of
    // order2_envelope_ratio x envelope_size; nothing else, the march's vertices included. The
    // result's point block, written from the anchors, has each input point at its vertex. The two
    // ratios over their range, each against the other: 0.01, 1 and 10.
    struct Case
    {
        double feature, order2;
    };
    const Case c = GENERATE(Case{0.01, 10.}, Case{1., 1.}, Case{10., 0.01});
    const bool p_input = GENERATE(true, false);
    INFO(
        "feature_envelope_ratio " << c.feature << ", order2_envelope_ratio " << c.order2 << ", p "
                                  << (p_input ? "an input point" : "the complex alone"));
    Eigen::MatrixXd box(2, 2);
    box << -1., -1., 1., 1.;
    Parameters param = construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.2}}})},
         {"EXPERIMENTAL_label_cleanup", "one_sided_at_target"},
         {"feature_envelope_ratio", c.feature},
         {"order2_envelope_ratio", c.order2},
         {"num_threads", 0}},
        box);
    GridPoints2d points{{"q", {{6, 4}}}};
    if (p_input) points.insert(points.begin(), GridPoints2d::value_type{"p", {{4, 4}}});
    auto mesh = point_grid_2d(param, {{4, 4}}, {{{2, 6}}, {{6, 6}}}, false, points);
    REQUIRE(mesh->m_points_held);
    const double eps = param.envelope_size;
    struct Anchor
    {
        Vector2d at;
        double radius;
        std::string label; // empty: no input point
    };
    const std::vector<Anchor> want = {
        {grid_point_2d({{4, 4}}), c.feature * eps, p_input ? "p" : ""},
        {grid_point_2d({{6, 4}}), c.feature * eps, "q"},
        {grid_point_2d({{2, 6}}), c.order2 * eps, ""},
        {grid_point_2d({{6, 6}}), c.order2 * eps, ""}};
    size_t n_anchored = 0;
    for (const auto& v : mesh->get_vertices()) {
        const size_t vid = v.vid(*mesh);
        CHECK(mesh->m_vertex_extra[vid].point_inputs.none()); // the anchors carry them now
        if (!anchored_2d(*mesh, vid)) continue;
        ++n_anchored;
        const Vector2d x = mesh->m_vertex_attribute[vid].m_posf;
        INFO("anchor at (" << x.x() << ", " << x.y() << ")");
        const auto it =
            std::find_if(want.begin(), want.end(), [&](const Anchor& a) { return a.at == x; });
        REQUIRE(it != want.end());
        const size_t f = mesh->m_feature_point_attribute[vid].m_feature_point_id;
        CHECK(mesh->m_feature_points[f] == it->at);
        CHECK(mesh->m_feature_point_radius[f] == it->radius);
        // The smoother keeps it in its ball (smoothing_position_is_allowed(), the base's; this
        // mesh answered true until it anchored anything).
        CHECK(mesh->smoothing_position_is_allowed(vid, it->at + Vector2d(it->radius / 2., 0.)));
        CHECK_FALSE(
            mesh->smoothing_position_is_allowed(vid, it->at + Vector2d(2. * it->radius, 0.)));
        const LabelIds labels =
            f < mesh->m_feature_point_inputs.size() ? mesh->m_feature_point_inputs[f] : LabelIds{};
        if (it->label.empty()) {
            CHECK(labels.none());
        } else {
            const auto& names = mesh->m_point_names;
            const size_t bit =
                size_t(std::find(names.begin(), names.end(), it->label) - names.begin());
            REQUIRE(bit < names.size());
            CHECK(labels == LabelIds{LabelId(bit)});
        }
    }
    CHECK(n_anchored == want.size());
    // The result's point block, from the anchors.
    io::ComponentIO context;
    collect_memory_output(*mesh, context);
    const MeshData& out = context.result.first.at("mesh");
    const auto& block = out.cells.at(CellType::Point);
    const auto& tags = block.attributes.at("tags");
    const auto member = tags.integers();
    std::map<std::string, std::vector<Vector2d>> at;
    for (Eigen::Index r = 0; r < block.connectivity.rows(); ++r) {
        for (size_t t = 0; t < tags.labels.size(); ++t) {
            if (member(r, Eigen::Index(t)) != 0)
                at[tags.labels[t]].push_back(
                    out.V.row(block.connectivity(r, 0)).head<2>().transpose());
        }
    }
    CHECK(at.size() == points.size());
    for (const auto& [name, g] : points) {
        INFO("point " << name);
        REQUIRE(at[name].size() == 1);
        CHECK(at[name][0] == grid_point_2d(g));
    }
}

TEST_CASE("label-cleanup-keeps-held-point-off-the-band-2d", "[offset][2d]")
{
    // The 2D twin of label-cleanup-keeps-held-point-off-the-band, on the clean-up slot itself
    // (the 2D loop has no 3D-twin energy yet): q, a held point -- an input point, anchored by the
    // construction (hold_curves_and_points()), as in 3D -- 0.25 from p and so inside p's level
    // set at 0.3, is out of the band as constructed (the march traces to 0.125). The
    // clean-up takes in the triangles at the front wholly inside the level set, and none with q
    // as a corner; the held objects' contact topology is unchanged.
    Parameters param = cleanup_params_2d(0.3);
    auto mesh = point_grid_2d(param, {{4, 4}}, {}, false, {{"q", {{5, 4}}}});
    const size_t q = vertex_at_2d(*mesh, grid_point_2d({{5, 4}}));
    REQUIRE(anchored_2d(*mesh, q)); // an input point: the construction held it
    REQUIRE(band_touched_2d(*mesh)[q] == 0);
    const size_t band0 = band_count_2d(*mesh);
    const auto signature0 = mesh->held_topology_signature();
    mesh->label_cleanup("test");
    CHECK(band_count_2d(*mesh) > band0); // the clean-up took triangles in, elsewhere
    CHECK(band_touched_2d(*mesh)[q] == 0);
    CHECK(mesh->held_topology_signature() == signature0);
}

TEST_CASE("label-cleanup-held-curves-2d", "[offset][2d]")
{
    // The 2D twin of label-cleanup-held-curves, p offset to 0.3. A 2D held curve -- the curve
    // group, tracked and held in its tube as a region boundary is -- is codimension 1, as a 3D
    // held surface is; 3D's held curves are codimension 2:
    //   a curve out of the band as constructed, 0.25 from p at its nearest (y = 0.25, x in
    //     [-0.5, 0.5]), part of it inside the level set: no band triangle touches it;
    //   a curve through p (the x axis, x in [-0.75, 0.75]), crossed by the front at the march's
    //     0.125 on each side: the crossing is never lost, never moves back and stays inside the
    //     level set, and the band touches a run of the curve from p to the crossing and nothing
    //     beyond it. Since 2026-11-20 the construction releases the curve group where the band
    //     covers it and untracks it there (release_covered_edge_tags(),
    //     untrack_covered_boundaries(), as 3D), so the curve ends at the two crossings, and THE
    //     CROSSING SLIDE, which moves a crossing along a held edge behind it, has none: MEASURED,
    //     both crossings stay at 0.125. From 2026-11-12 to then, with the curve held inside the
    //     band, the slide moved the one on x < 0 to 0.25 (on x > 0 the far triangle across
    //     (0.125, 0)-(0.25, 0) had the corner (0.25, 0.25) 0.354 from p, outside the level set);
    //     before 2026-11-12 eligibility refused every corner on a held boundary and the front.
    const bool through = GENERATE(false, true);
    INFO("curve " << (through ? "through p" : "off the band"));
    Parameters param = cleanup_params_2d(0.3);
    const GridPolyline2d curve =
        through ? GridPolyline2d{{{1, 4}}, {{7, 4}}} : GridPolyline2d{{{2, 5}}, {{6, 5}}};
    auto mesh = point_grid_2d(param, {{4, 4}}, curve);
    const size_t band0 = band_count_2d(*mesh);
    const auto signature0 = mesh->held_topology_signature();
    mesh->label_cleanup("test");
    const auto touched = band_touched_2d(*mesh);
    const double y0 = through ? 0. : 0.25, half = through ? 0.75 : 0.5;
    // The curve's vertices (x, touched).
    std::vector<std::pair<double, bool>> on_curve;
    for (const auto& v : mesh->get_vertices()) {
        const Vector2d& x = mesh->m_vertex_attribute[v.vid(*mesh)].m_posf;
        if (x.y() == y0 && std::abs(x.x()) <= half)
            on_curve.emplace_back(x.x(), touched[v.vid(*mesh)] != 0);
    }
    REQUIRE(!on_curve.empty());
    if (!through) {
        CHECK(band_count_2d(*mesh) > band0); // the clean-up took triangles in, elsewhere
        for (const auto& [x, t] : on_curve) CHECK(!t);
    }
    for (const int side : {-1, 1}) {
        if (!through) break;
        INFO("side " << side);
        // The curve's vertices on the side sign(x) = side of p, nearest first.
        std::vector<std::pair<double, bool>> vs;
        for (const auto& [x, t] : on_curve) {
            if (x * side > 0) vs.emplace_back(std::abs(x), t);
        }
        std::sort(vs.begin(), vs.end());
        REQUIRE(!vs.empty());
        size_t n_touched = 0;
        while (n_touched < vs.size() && vs[n_touched].second) ++n_touched;
        for (size_t k = n_touched; k < vs.size(); ++k) CHECK(!vs[k].second);
        REQUIRE(n_touched > 0);
        // The crossing: never behind where the march put it, and inside the level set.
        CHECK(vs[n_touched - 1].first >= 0.125);
        CHECK(vs[n_touched - 1].first < 0.3);
    }
    CHECK(mesh->held_topology_signature() == signature0);
}

TEST_CASE("label-cleanup-held-contact-stays-points-2d", "[offset][2d]")
{
    // The fixture of label-cleanup-held-curves-2d: the front meets a held curve at points, as
    // constructed, and the clean-up keeps it so. A held edge between a band and a non-band
    // triangle is the front running along the curve -- a point of contact grown into a segment,
    // which no homeomorphism of the domain gives. Before the label-change test the clean-up flipped
    // a triangle alone where the crossing slide's partner failed, putting its held edge on the
    // front. The label-change test refuses that; the crossing moves only as the pair
    // (LabelChangeSlides.hpp, pair_2d).
    const bool through = GENERATE(false, true);
    INFO("curve " << (through ? "through p" : "off the band"));
    Parameters param = cleanup_params_2d(0.3);
    const GridPolyline2d curve =
        through ? GridPolyline2d{{{1, 4}}, {{7, 4}}} : GridPolyline2d{{{2, 5}}, {{6, 5}}};
    auto mesh = point_grid_2d(param, {{4, 4}}, curve);
    const auto held_front = [&]() {
        std::set<std::array<size_t, 2>> r;
        for (const auto& f : mesh->get_faces()) {
            const size_t fid = f.fid(*mesh);
            if (!mesh->face_is_offset_band(fid)) continue;
            for (size_t j = 0; j < 3; ++j) {
                const auto e = mesh->tuple_from_edge(fid, j);
                if (!mesh->held_object_edge(e)) continue;
                const auto o = e.switch_face(*mesh);
                if (!o || mesh->m_face_extra[o->fid(*mesh)].label != 0) continue;
                std::array<size_t, 2> ev = mesh->get_edge_vids(e);
                std::sort(ev.begin(), ev.end());
                r.insert(ev);
            }
        }
        return r;
    };
    const auto before = held_front();
    mesh->label_cleanup("test");
    for (const auto& ev : held_front()) {
        INFO(
            "held edge (" << mesh->m_vertex_attribute[ev[0]].m_posf.transpose() << ") - ("
                          << mesh->m_vertex_attribute[ev[1]].m_posf.transpose()
                          << ") on the front after the clean-up");
        CHECK(before.count(ev) > 0);
    }
}

TEST_CASE("label-cleanup-held-boundaries-2d", "[offset][2d]")
{
    // The 2D twin of label-cleanup-held-surfaces (3D's held surfaces, codimension 1, are lines
    // in 2D): p offset to 0.3 with a held boundary 0.25 from it, which the band as constructed
    // (the march traces to 0.125) does not touch, so no band triangle ever has a corner on it --
    // the front stops a layer of triangles short of it:
    //   a region boundary, the line x = 0.25 between region A (x < 0.25) and region B;
    //   the box: p at x = -0.75, the wall x = -1 0.25 away.
    const bool box = GENERATE(false, true);
    INFO((box ? "the box" : "a region boundary"));
    Parameters param = cleanup_params_2d(0.3);
    auto mesh = point_grid_2d(
        param,
        box ? std::array<int, 2>{{1, 4}} : std::array<int, 2>{{4, 4}},
        {},
        !box);
    // The held vertices: on the wall, or the corners of region B's triangles.
    std::vector<char> held(mesh->vert_capacity(), 0);
    for (const auto& f : mesh->get_faces()) {
        const size_t fid = f.fid(*mesh);
        const bool b =
            !box && mesh->m_face_attribute[fid].tags.count(mesh->m_tag_name_to_id.at("B")) > 0;
        for (const size_t v : mesh->oriented_tri_vids(fid)) {
            if (b || (box && mesh->m_vertex_attribute[v].m_posf.x() == -1.)) held[v] = 1;
        }
    }
    const size_t band0 = band_count_2d(*mesh);
    const auto signature0 = mesh->held_topology_signature();
    mesh->label_cleanup("test");
    CHECK(band_count_2d(*mesh) > band0); // the clean-up took triangles in, elsewhere
    const auto touched = band_touched_2d(*mesh);
    size_t n_held = 0;
    for (const auto& v : mesh->get_vertices()) {
        const size_t vid = v.vid(*mesh);
        if (!held[vid]) continue;
        ++n_held;
        CHECK(touched[vid] == 0);
    }
    CHECK(n_held > 0);
    CHECK(mesh->held_topology_signature() == signature0);
}

TEST_CASE("unreachable-level-set-throws-2d", "[offset][2d]")
{
    // The 2D twin of unreachable-level-set-throws, on the clean-up slot and the check the loop
    // makes at its end (check_level_set_reachable()): p offset to 0.3 with a held object the band
    // did not touch as constructed, inside the level set -- a held point, a curve, a region
    // boundary, the box, each 0.25 from p -- throws. Not a held point inside the level set by
    // less than front_conv (q 0.25 from p at target 0.27: 0.02 inside, front_conv 0.027): a front
    // passing outside it is within the bar. 3D's curve through p, whose crossing the clean-up
    // moves along it, has no twin here: a 2D curve is codimension 1, and the clean-up keeps its
    // crossing where it is (label-cleanup-held-curves-2d).
    const std::string held = GENERATE("point", "curve", "region", "box", "point within the bar");
    INFO("held: " << held);
    Parameters param = cleanup_params_2d(held == "point within the bar" ? 0.27 : 0.3);
    const bool point = held == "point" || held == "point within the bar";
    auto mesh = point_grid_2d(
        param,
        held == "box" ? std::array<int, 2>{{1, 4}} : std::array<int, 2>{{4, 4}},
        held == "curve" ? GridPolyline2d{{{2, 5}}, {{6, 5}}} : GridPolyline2d{},
        held == "region",
        point ? GridPoints2d{{"q", {{5, 4}}}} : GridPoints2d{});
    if (point) REQUIRE(anchored_2d(*mesh, vertex_at_2d(*mesh, grid_point_2d({{5, 4}}))));
    mesh->label_cleanup("test");
    if (held == "point within the bar") {
        REQUIRE_NOTHROW(mesh->check_level_set_reachable("test"));
    } else {
        REQUIRE_THROWS_WITH(
            mesh->check_level_set_reachable("test"),
            Catch::Matchers::ContainsSubstring("the level set is out of reach"));
    }
}

TEST_CASE("label-cleanup-modes-2d", "[offset][2d]")
{
    // EXPERIMENTAL_label_cleanup's band-term modes in 2D, now that its per-cell energy carries the
    // band term (tri_energy()): "one_sided_at_target" (the default) runs on the fixture of
    // label-cleanup-keeps-held-point-off-the-band-2d and keeps what the side test keeps there -- q
    // out of the band, the held objects' contact topology. Under "exact" and
    // "exact_swept" (the default rule).
    const std::string rule = GENERATE("exact", "exact_swept");
    INFO(rule);
    Eigen::MatrixXd box(2, 2);
    box << -1., -1., 1., 1.;
    Parameters param = construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
         {"EXPERIMENTAL_label_cleanup", "one_sided_at_target"},
         {"EXPERIMENTAL_band_volume_rule", rule},
         {"num_threads", 0}},
        box);
    auto mesh = point_grid_2d(param, {{4, 4}}, {}, false, {{"q", {{5, 4}}}});
    const size_t q = vertex_at_2d(*mesh, grid_point_2d({{5, 4}}));
    REQUIRE(anchored_2d(*mesh, q)); // an input point: the construction held it
    REQUIRE(band_touched_2d(*mesh)[q] == 0);
    const auto signature0 = mesh->held_topology_signature();
    REQUIRE_NOTHROW(mesh->label_cleanup("test"));
    CHECK(band_touched_2d(*mesh)[q] == 0);
    CHECK(mesh->held_topology_signature() == signature0);
}

TEST_CASE("exact-swept-smoothing-held-on-another-region-2d", "[offset][2d]")
{
    // The 2D twin of exact-swept-front-vertex-held-on-another-region, on the constructed band:
    // p on the boundary between regions A and B (x = 0.25), held, offset to 0.3 (the march traces
    // to 0.125, half the grid's edge), so the vertices on that boundary take the engine's
    // projected step, whose ring value (smoothing_ring_energy()) takes each candidate's swept
    // change from the vertex smoothed, and the front ones then the swept test; the others the
    // swept test alone. Two sweeps of the shared smoother over every vertex (smooth_vertex())
    // under "exact_swept": no move raises E, the sum of tri_energy() with "exact"'s band term
    // (the input a point: every piece exact, so the swept change is E's band change), the swept
    // tests ran on front and other moves, and held vertices moved.
    Parameters param = cleanup_params_2d(0.3);
    param.band_volume_rule = "exact_swept";
    auto mesh = point_grid_2d(param, {{5, 4}}, {}, true);
    size_t held_front = 0;
    for (const auto& v : mesh->get_vertices()) {
        const size_t vid = v.vid(*mesh);
        if (mesh->m_vertex_extra[vid].m_is_on_offset && mesh->smoothing_energy_envelope(vid)) {
            ++held_front;
        }
    }
    REQUIRE(held_front > 0); // the premise: the front crosses the held boundary
    const auto energy = [&]() {
        double e = 0., scale = 0.;
        for (const auto& f : mesh->get_faces()) {
            const double t = mesh->tri_energy(f.fid(*mesh));
            e += t;
            scale += std::abs(t);
        }
        return std::pair<double, double>(e, scale);
    };
    double worst_rise = 0.;
    size_t moved = 0, held_moved = 0, tried = 0;
    for (int sweep = 0; sweep < 2; ++sweep) {
        for (const auto& v : mesh->get_vertices()) {
            const auto [e0, scale] = energy();
            const size_t vid = v.vid(*mesh);
            const Vector2d x0 = mesh->m_vertex_attribute[vid].m_posf;
            ++tried;
            if (!mesh->smooth_vertex(v)) continue;
            const bool m = mesh->m_vertex_attribute[vid].m_posf != x0;
            moved += m;
            held_moved += m && mesh->smoothing_energy_envelope(vid) != nullptr;
            worst_rise = std::max(worst_rise, (energy().first - e0) / scale);
        }
    }
    const size_t front = mesh->m_swept_front.solves.load();
    const size_t other = mesh->m_swept_nonfront.solves.load();
    CHECK(front > 0);
    CHECK(other > 0);
    CHECK(held_moved > 0);
    CHECK(worst_rise <= 1e-13);
    std::printf(
        "exact-swept-smoothing-held-on-another-region-2d: %zu held front vertices; %zu of %zu "
        "smooths moved, %zu of them held (the projected step); swept tests: front %zu, other %zu; "
        "largest rise of E %.1e of its scale\n",
        held_front,
        moved,
        tried,
        held_moved,
        front,
        other,
        worst_rise);
}

TEST_CASE("fold-test-2d", "[offset][2d]")
{
    // The 2D twin of fold-test: the fold predicate (TopoOffsetTriMesh::fold_test()) over the
    // whole range of foldover_angle. Edge 1's normal out of the band is +y; edge 2's is (sin phi,
    // cos phi), 180 - phi degrees from opposite. A fold: the normals within `angle` of opposite
    // and one edge turned from the field (its field angle over `angle`, or NaN); two opposite
    // edges both along the field are a ridge vertex; edges not opposite are neither, and the
    // field is not asked of them.
    using FT = TopoOffsetTriMesh::FoldTest;
    const Vector2d n1(0., 1.);
    const auto n2 = [](const double deg) {
        const double r = deg * M_PI / 180.;
        return Vector2d(std::sin(r), std::cos(r));
    };
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (const double angle : {1., 10., 29., 30., 31., 45., 90., 120., 170., 179.}) {
        INFO("foldover_angle " << angle);
        int asked = 0;
        const auto test = [&](const double phi, const double a0, const double a1) {
            asked = 0;
            const auto field = [&](const int k) {
                ++asked;
                return k == 0 ? a0 : a1;
            };
            return TopoOffsetTriMesh::fold_test(n1, n2(phi), field, angle);
        };
        const double within = 180. - 0.5 * angle, beyond = 0.5 * (180. - angle);
        const double along = 0.5 * angle, turned = 0.5 * (angle + 180.);
        CHECK(test(beyond, turned, turned) == FT::none);
        CHECK(asked == 0);
        CHECK(test(within, along, along) == FT::ridge_vertex);
        CHECK(test(within, angle, angle) == FT::ridge_vertex); // exactly `angle` is not over it
        CHECK(test(within, turned, along) == FT::fold);
        CHECK(test(within, along, turned) == FT::fold);
        CHECK(test(within, nan, along) == FT::fold); // unmeasured is never taken for no fold
        CHECK(test(within, along, nan) == FT::fold);
        CHECK(test(180., turned, turned) == FT::fold); // flat onto each other
    }
}

TEST_CASE("front-edge-field-angle-2d", "[offset][2d]")
{
    // The 2D twin of foldover-face-angle's mesh half: front_edge_field_angle(), the angle between
    // an offset edge's normal, out of its band face, and grad d at its midpoint. One band
    // triangle (0, 1), (1, 1), (0, 2) over the input segment y = 0, x in [-10, 10]
    // (energy_mesh_2d()), where grad d = (0, 1): the edge (0, 1)-(1, 1) faces back at the input
    // (180 degrees), (0, 1)-(0, 2) across the field (90), (1, 1)-(0, 2) along it at 45. Either
    // order of an edge's ends. Not a band face, or no exact integral: NaN.
    Parameters param;
    Eigen::MatrixXd V(3, 2);
    V << 0., 1., 1., 1., 0., 2.;
    auto mesh = energy_mesh_2d(param, V, {{{0, 1, 2}}}, {2}, line_field());
    CHECK(mesh->front_edge_band_face(0, 1) == 0);
    CHECK(mesh->front_edge_field_angle(0, 1) == Catch::Approx(180.).margin(1e-9));
    CHECK(mesh->front_edge_field_angle(1, 0) == Catch::Approx(180.).margin(1e-9));
    CHECK(mesh->front_edge_field_angle(0, 2) == Catch::Approx(90.).margin(1e-9));
    CHECK(mesh->front_edge_field_angle(2, 1) == Catch::Approx(45.).margin(1e-9));
    mesh->m_face_extra[0].label = 0;
    CHECK(mesh->front_edge_band_face(1, 2) == -1);
    CHECK(std::isnan(mesh->front_edge_field_angle(1, 2)));
    mesh->m_face_extra[0].label = 2;
    mesh->m_band_exact.reset();
    CHECK(std::isnan(mesh->front_edge_field_angle(1, 2)));
}

TEST_CASE("count-folds-2d", "[offset][2d]")
{
    // count_folds() and offset_surface_foldover_labels() on a vertex V where two offset edges
    // nearly coincide, over foldover_angle's range. The input is the points P1 = (-a, 0) and P2
    // = (a, 0), and V = (0, h) is at delta = 0.5 from both (a = delta cos 3deg); A and B lie on the
    // circles about P1 and P2, 4 degrees on from V, so the chords VA and VB follow the level set
    // d = delta into its corner at V, their normals out of the band 10 degrees from opposite.
    // Band triangles (P1, P2, V), (P1, V, A), (P2, B, V), and the background triangle (V, B, A)
    // in the corner; VA and VB are V's two offset edges (the others are on the domain boundary,
    // which the count leaves out, as 3D's does). The field angles, by hand from the nearest input
    // point at each chord's midpoint, decide with the opposite test:
    //   - P1 and P2: both chords along the field (0 degrees): a ridge vertex once foldover_angle
    //     is over 10 degrees, never a fold;
    //   - P1 alone: VB faces back at it (170 degrees): a fold for foldover_angle in (10, 170),
    //     a ridge vertex above;
    //   - P1 and P2 with the labels swapped (the thin background corner is the band): both
    //     chords face back (180 degrees), a fold above 10 degrees -- the sheet of the band caught
    //     as the sheet of the background is.
    const double delta = 0.5, beta = 3. * M_PI / 180., gamma = 4. * M_PI / 180.;
    const Vector2d P1(-delta * std::cos(beta), 0.), P2(delta * std::cos(beta), 0.);
    const Vector2d Vv(0., delta * std::sin(beta));
    const Vector2d A = P1 + delta * Vector2d(std::cos(beta + gamma), std::sin(beta + gamma));
    const Vector2d B = P2 + delta * Vector2d(-std::cos(beta + gamma), std::sin(beta + gamma));
    Eigen::MatrixXd V(5, 2);
    V << P1.transpose(), P2.transpose(), Vv.transpose(), A.transpose(), B.transpose();
    const size_t iV = 2;
    for (const std::string inputs : {"P1 and P2", "P1", "P1 and P2, labels swapped"}) {
        const bool swapped = inputs == "P1 and P2, labels swapped";
        Parameters param;
        auto mesh = energy_mesh_2d(
            param,
            V,
            {{{0, 1, 2}}, {{0, 2, 3}}, {{1, 4, 2}}, {{2, 4, 3}}},
            swapped ? std::vector<int>{0, 0, 0, 2} : std::vector<int>{2, 2, 2, 0},
            line_field());
        // The input: the points alone (no segment), as init_band_exact() builds it.
        const bool two = inputs != "P1";
        mesh->m_phi_V.resize(two ? 2 : 1, 2);
        mesh->m_phi_V.row(0) = P1.transpose();
        if (two) mesh->m_phi_V.row(1) = P2.transpose();
        mesh->m_phi_E.resize(0, 2);
        mesh->m_phi_E_inner.clear();
        mesh->m_phi_P = two ? std::vector<int>{0, 1} : std::vector<int>{0};
        mesh->init_band_exact();
        // The chords' normals out of the band and their field angles, by hand.
        const auto unit_angle = [](const Vector2d& u, const Vector2d& v) {
            return std::atan2(std::abs(u.x() * v.y() - u.y() * v.x()), u.dot(v)) * 180. / M_PI;
        };
        const auto by_hand = [&](const Vector2d& e, const Vector2d& away, const Vector2d& mid) {
            Vector2d n(-e.y(), e.x());
            n.normalize();
            if (n.dot(-away) < 0.) n = -n;
            Vector2d g = mid - P1;
            if (two && (mid - P2).norm() < g.norm()) g = mid - P2;
            return std::pair<Vector2d, double>{n, unit_angle(n, g)};
        };
        // VA's band face's third corner is P1 (B when swapped), VB's P2 (A).
        const auto [nA, fA] = by_hand(A - Vv, (swapped ? B : P1) - Vv, 0.5 * (Vv + A));
        const auto [nB, fB] = by_hand(B - Vv, (swapped ? A : P2) - Vv, 0.5 * (Vv + B));
        CHECK(mesh->front_edge_field_angle(iV, 3) == Catch::Approx(fA).margin(1e-9));
        CHECK(mesh->front_edge_field_angle(iV, 4) == Catch::Approx(fB).margin(1e-9));
        const double opposite = 180. - unit_angle(nA, nB); // how far from opposite
        CHECK(opposite == Catch::Approx(10.).margin(1e-9));
        for (const double angle : {1., 5., 9., 11., 30., 90., 150., 169., 171., 179.}) {
            INFO(inputs << ", foldover_angle " << angle << ", field angles " << fA << ", " << fB);
            mesh->m_offset_params.foldover_angle = angle;
            const bool opp = opposite < angle;
            const bool turned = fA > angle || fB > angle;
            std::vector<size_t> fv;
            const auto fc = mesh->count_folds(&fv);
            CHECK(fc.folds == (opp && turned ? 1u : 0u));
            CHECK(fc.ridge_vertices == (opp && !turned ? 1u : 0u));
            CHECK(fv == (opp && turned ? std::vector<size_t>{iV} : std::vector<size_t>{}));
            const auto labels = mesh->offset_surface_foldover_labels();
            for (size_t v = 0; v < labels.size(); ++v) {
                CHECK(labels[v] == (v == iV && opp && turned ? 1 : 0));
            }
            if (opp && !turned) {
                CHECK(fc.ridge_max_angle == Catch::Approx(std::max(fA, fB)).margin(1e-9));
            }
        }
    }
}

TEST_CASE("energy-sums-2d", "[offset][2d]")
{
    // The 2D twin of surface-energy-sums' volume half: global_energy() is the sum of tri_energy()
    // over the live faces in get_faces() order; offset_energy() the sum of band_cell_term() over
    // the band faces, and the settle test's metric; energy_parts() splits E into the two, its
    // band part the offset energy. On the constructed 8 x 8 grid, p offset to 0.3, under every
    // 2D band rule.
    const std::string rule = GENERATE("exact", "exact_swept", "corner_bound");
    INFO("EXPERIMENTAL_band_volume_rule " << rule);
    Eigen::MatrixXd box(2, 2);
    box << -1., -1., 1., 1.;
    Parameters param = construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
         {"EXPERIMENTAL_band_volume_rule", rule},
         // Parameters refuses the default clean-up beside "corner_bound"
         {"EXPERIMENTAL_label_cleanup", rule == "corner_bound" ? "off" : "one_sided_at_target"},
         {"num_threads", 0}},
        box);
    auto mesh = point_grid_2d(param, {{4, 4}});
    double e = 0., band = 0.;
    size_t n_band = 0;
    for (const auto& f : mesh->get_faces()) {
        const size_t fid = f.fid(*mesh);
        e += mesh->tri_energy(fid);
        if (!mesh->face_is_offset_band(fid)) continue;
        ++n_band;
        band += mesh->band_cell_term(mesh->oriented_tri_vids(fid));
    }
    REQUIRE(n_band > 0);
    CHECK(mesh->global_energy() == e);
    CHECK(mesh->offset_energy() == band);
    CHECK(band != 0.);
    const auto [a_part, b_part] = mesh->energy_parts();
    CHECK(b_part == band);
    CHECK(a_part + b_part == Catch::Approx(e).epsilon(1e-12));
}

namespace {
/// The settle tests' fixture: the constructed 8 x 8 grid (point_grid_2d()), p = (0, 0), the
/// input complex, offset to `target`, the input the point alone, so d(x) = |x|.
std::unique_ptr<TopoOffsetTriMesh> settle_grid_2d(Parameters& param)
{
    auto mesh = point_grid_2d(param, {{4, 4}});
    mesh->m_edge_split_mode = TopoOffsetTriMesh::EdgeSplitMode::Optimization;
    return mesh;
}
Parameters settle_params_2d(const double target)
{
    Eigen::MatrixXd box(2, 2);
    box << -1., -1., 1., 1.;
    return construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", target}}})},
         {"num_threads", 0}},
        box);
}
} // namespace

TEST_CASE("settle-marks-2d", "[offset][2d]")
{
    // Every settle_mark in 2D. On the fixture
    // (settle_grid_2d(), d = |x|), each mark's measure per front chord or vertex is computed here
    // from d alone: "max" max(delta - min over the chord of |x|, max of |x| at its ends - delta);
    // "rms" the 2-point Gauss mean of (|x| - delta)^2 n.(x / |x|), n the chord's normal out of
    // its band face;
    // "vertex" | |v| - delta |; "vertex_edge" adds the chords whose ends are within front_conv
    // and whose midpoint is not. T is the max of the measure that holds the
    // exit. One turn of the settle test (e_prev = the offset energy, so the turn settles) with
    // front_conv set (a) just above T: exit; (b) just below: no exit, every corner the mark names
    // halved; refine_now false at (b): the same verdict, nothing halved; (c) a turn whose offset
    // energy fell by twice the bar energy: not settled, no exit, nothing halved. "vertex_edge" at
    // (a) halves the ends of the chords whose midpoint is over and still exits. At two targets:
    // 0.3, where the march traces the front short of the level set (every vertex 0.175 off), and
    // 0.1, where it puts every front vertex on it: there the vertex marks' T is 0, (a) runs at half
    // the chords' midpoint max and (b) has no front_conv to run at.
    const double target = GENERATE(0.3, 0.1);
    const std::string mark = GENERATE("max", "rms", "vertex", "vertex_edge");
    INFO("target " << target << ", settle_mark " << mark);
    Parameters param = settle_params_2d(target);
    auto mesh = settle_grid_2d(param);
    mesh->m_offset_params.settle_mark = mark;
    const double delta = mesh->m_offset_params.target_distance;
    const auto edges = mesh->offset_surface_edges();
    REQUIRE(!edges.empty());
    const auto pos = [&](const size_t v) { return mesh->m_vertex_attribute[v].m_posf; };
    const auto seg_d = [](const Vector2d& a, const Vector2d& b) { // min over ab of |x|
        const Vector2d ab = b - a;
        const double t = std::clamp(-a.dot(ab) / ab.squaredNorm(), 0., 1.);
        return (a + t * ab).norm();
    };
    // Per chord: the max mark, the rms mean, the midpoint error.
    std::vector<double> m_max(edges.size()), m_rms(edges.size());
    std::vector<double> m_mid(edges.size());
    for (size_t k = 0; k < edges.size(); ++k) {
        const Vector2d a = pos(edges[k][0]), b = pos(edges[k][1]);
        m_max[k] = std::max(delta - seg_d(a, b), std::max(a.norm(), b.norm()) - delta);
        m_mid[k] = std::abs((0.5 * (a + b)).norm() - delta);
        Vector2d n;
        REQUIRE(mesh->front_edge_out_normal(edges[k][0], edges[k][1], n));
        double q = 0.;
        const double h = 0.5 / std::sqrt(3.);
        for (const double w : {0.5 - h, 0.5 + h}) {
            const Vector2d x = (1. - w) * a + w * b;
            q += 0.5 * (x.norm() - delta) * (x.norm() - delta) * n.dot(x / x.norm());
        }
        m_rms[k] = std::sqrt(std::max(q, 0.));
    }
    std::set<size_t> front;
    for (const auto& e : edges) front.insert(e.begin(), e.end());
    std::map<size_t, double> m_vtx;
    for (const size_t v : front) m_vtx[v] = std::abs(pos(v).norm() - delta);
    double v_max = 0.;
    for (const auto& [v, x] : m_vtx) v_max = std::max(v_max, x);
    const bool vertex_marks = mark == "vertex" || mark == "vertex_edge";
    const std::vector<double>& chord_measure = mark == "max" ? m_max : m_rms;
    const double T =
        vertex_marks ? v_max : *std::max_element(chord_measure.begin(), chord_measure.end());
    const double mid_max = *std::max_element(m_mid.begin(), m_mid.end());
    // At 0.1 the march puts every front vertex on the level set, |v| = 0.1 exactly: no front_conv
    // > 0 marks a vertex, so (a) is at half the midpoint max and (b) has no front_conv to run at.
    const bool on_level_set = vertex_marks && T == 0.;
    REQUIRE((T > 0. || on_level_set));
    REQUIRE(mid_max > 0.);
    const double fc_a = on_level_set ? 0.5 * mid_max : T * (1. + 1e-6);
    std::printf(
        "  settle-marks-2d target %g %-12s %zu chords, %zu front vertices: T %.6g (max vertex "
        "%.6g, max midpoint %.6g)\n",
        target,
        mark.c_str(),
        edges.size(),
        front.size(),
        T,
        v_max,
        mid_max);

    // The corners the mark names at front_conv fc.
    const auto named = [&](const double fc) {
        std::set<size_t> c;
        if (!vertex_marks) {
            for (size_t k = 0; k < edges.size(); ++k) {
                const bool over = mark == "rms" ? m_rms[k] * m_rms[k] > fc * fc : m_max[k] > fc;
                if (over) c.insert(edges[k].begin(), edges[k].end());
            }
            return c;
        }
        for (const auto& [v, x] : m_vtx) {
            if (x > fc) c.insert(v);
        }
        for (size_t k = 0; k < edges.size(); ++k) {
            const auto& e = edges[k];
            if (m_vtx[e[0]] > fc || m_vtx[e[1]] > fc || !(m_mid[k] > fc)) continue;
            if (mark == "vertex_edge") c.insert(e.begin(), e.end());
        }
        return c;
    };
    const size_t nv = mesh->vert_capacity();
    std::vector<double> s0(nv);
    for (size_t v = 0; v < nv; ++v) s0[v] = mesh->m_vertex_attribute[v].m_sizing_scalar;
    const double s_floor = std::max(
        mesh->m_offset_params.min_sizing_scalar,
        mesh->m_offset_params.min_edge_length / mesh->m_params.l);
    double length = 0.;
    for (const auto& e : edges) length += (pos(e[1]) - pos(e[0])).norm();
    struct Turn
    {
        bool exit = false, settled = false;
        size_t lowered = 0, not_halved = 0, corners = 0;
    };
    const auto turn = [&](const double fc, const bool refine, const double fall_in_bars) {
        mesh->m_offset_params.front_conv = fc;
        const double bar = fc * fc * length / (2. * delta);
        double e_prev = mesh->offset_energy() + fall_in_bars * bar;
        Turn t;
        t.exit = mesh->settle_refinement_turn(1, e_prev, refine);
        t.settled = mesh->m_turn_settled;
        const std::set<size_t> c = named(fc);
        t.corners = c.size();
        for (size_t v = 0; v < nv; ++v) {
            double& s = mesh->m_vertex_attribute[v].m_sizing_scalar;
            if (s < s0[v]) ++t.lowered;
            if (c.count(v) && !(s <= std::max(0.5 * s0[v], s_floor))) ++t.not_halved;
            s = s0[v]; // put back for the next turn
        }
        return t;
    };
    {
        const Turn a = turn(fc_a, true, 0.);
        CHECK(a.settled);
        CHECK(a.exit);
        CHECK(a.not_halved == 0);
        if (mark == "vertex_edge") {
            CHECK(a.lowered >= a.corners); // the chord marks refine, and do not hold the exit
        } else {
            CHECK(a.corners == 0);
            CHECK(a.lowered == 0);
        }
        if (mark == "vertex_edge") {
            INFO("chords with both ends within and the midpoint over: " << a.corners << " corners");
            CHECK(a.corners > 0);
        }
    }
    if (!on_level_set) {
        const Turn b = turn(T * (1. - 1e-6), true, 0.);
        CHECK(b.settled);
        CHECK_FALSE(b.exit);
        CHECK(b.corners > 0);
        CHECK(b.not_halved == 0);
        CHECK(b.lowered >= b.corners);
        const Turn b0 = turn(T * (1. - 1e-6), false, 0.);
        CHECK(b0.settled);
        CHECK_FALSE(b0.exit);
        CHECK(b0.lowered == 0);
    }
    {
        const Turn c = turn(fc_a, true, 2.);
        CHECK_FALSE(c.settled);
        CHECK_FALSE(c.exit);
        CHECK(c.lowered == 0);
        // Half a bar's fall: settled.
        CHECK(turn(fc_a, false, 0.5).settled);
    }
}

TEST_CASE("settle-turned-mark-2d", "[offset][2d]")
{
    // The 2D twin of settle-turned-mark: a turn whose exit test passes halves the ends of every
    // offset edge turned from the field (fold_edge_turned()), and refines only. On settle_grid_2d()
    // at 0.3 with front_conv so large that no distance test marks anything, one turn at
    // foldover_angle (a) 180: exit, nothing lowered; (b) below every edge's field angle (the
    // fixture's chords all follow the field, d = |x|, so no angle splits them): exit, every end of
    // every edge halved; refine_now false: exit, nothing lowered.
    CHECK(TopoOffsetTriMesh::fold_edge_turned(30.0001, 30.));
    CHECK_FALSE(TopoOffsetTriMesh::fold_edge_turned(30., 30.));
    CHECK(TopoOffsetTriMesh::fold_edge_turned(std::numeric_limits<double>::quiet_NaN(), 30.));
    Parameters param = settle_params_2d(0.3);
    auto mesh = settle_grid_2d(param);
    REQUIRE(mesh->m_offset_params.settle_mark == "vertex_edge");
    mesh->m_offset_params.front_conv = 10. * mesh->m_offset_params.target_distance;
    std::vector<std::pair<std::array<size_t, 2>, double>> edges;
    for (const auto& t : mesh->get_edges()) {
        if (!mesh->edge_is_offset_surface_live(t) || !t.switch_face(*mesh)) continue;
        const size_t a = t.vid(*mesh), b = t.switch_vertex(*mesh).vid(*mesh);
        edges.push_back({{{a, b}}, mesh->front_edge_field_angle(a, b)});
    }
    REQUIRE(edges.size() > 2);
    std::vector<double> angles;
    for (const auto& [e, a] : edges) {
        REQUIRE(std::isfinite(a));
        angles.push_back(a);
    }
    std::sort(angles.begin(), angles.end());
    const size_t nv = mesh->vert_capacity();
    std::vector<double> s0(nv);
    for (size_t v = 0; v < nv; ++v) s0[v] = mesh->m_vertex_attribute[v].m_sizing_scalar;
    const double s_floor = std::max(
        mesh->m_offset_params.min_sizing_scalar,
        mesh->m_offset_params.min_edge_length / mesh->m_params.l);
    struct Turn
    {
        bool exit = false;
        size_t lowered = 0, not_halved = 0, ends = 0;
    };
    const auto turn = [&](const double angle, const bool refine) {
        mesh->m_offset_params.foldover_angle = angle;
        double e_prev = mesh->offset_energy();
        Turn t;
        t.exit = mesh->settle_refinement_turn(1, e_prev, refine);
        std::set<size_t> ends;
        for (const auto& [e, a] : edges) {
            if (a > angle) ends.insert(e.begin(), e.end());
        }
        t.ends = ends.size();
        for (size_t v = 0; v < nv; ++v) {
            double& s = mesh->m_vertex_attribute[v].m_sizing_scalar;
            if (s < s0[v]) ++t.lowered;
            if (ends.count(v) && !(s <= std::max(0.5 * s0[v], s_floor))) ++t.not_halved;
            s = s0[v]; // put back for the next turn
        }
        return t;
    };
    {
        const Turn a = turn(180., true);
        CHECK(a.exit);
        CHECK(a.ends == 0);
        CHECK(a.lowered == 0);
    }
    const double below = angles.front() - 1.;
    {
        const Turn b = turn(below, true);
        INFO("foldover_angle " << below << ", ends of turned edges " << b.ends);
        CHECK(b.exit); // refines only
        CHECK(b.ends >= 2);
        CHECK(b.not_halved == 0);
        CHECK(b.lowered >= b.ends);
        const Turn b0 = turn(below, false);
        CHECK(b0.exit);
        CHECK(b0.lowered == 0);
    }
}

namespace {
/// The 2D loop run on point_grid_2d(), the mesh in hand: p offset to `target` with
/// `j`'s keys besides, optimize_offset() as the driver calls it after the construction, its log
/// captured. Returns the exception's message, or "" for none.
std::string run_loop_2d(
    const double target,
    const nlohmann::json& j,
    std::string& log_out,
    const std::array<int, 2>& p = {{4, 4}},
    const GridPolyline2d& curve = {},
    const bool regions = false,
    const GridPoints2d& points = {},
    std::unique_ptr<TopoOffsetTriMesh>* keep = nullptr)
{
    Eigen::MatrixXd box(2, 2);
    box << -1., -1., 1., 1.;
    nlohmann::json k = j;
    k["offsets"] = nlohmann::json::array({{{"selection", "p"}, {"target_distance", target}}});
    k["num_threads"] = 0;
    k["throw_on_nonconvergence"] = false;
    auto param = std::make_unique<Parameters>(construction_params(k, box));
    auto mesh = point_grid_2d(*param, p, curve, regions, points);
    std::ostringstream log;
    const auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(log);
    wmtk::logger().sinks().push_back(sink);
    std::string what;
    try {
        mesh->optimize_offset(std::filesystem::temp_directory_path() / "wmtk_offset_loop_2d");
    } catch (const std::exception& e) {
        what = e.what();
    }
    wmtk::logger().sinks().pop_back();
    log_out = log.str();
    if (keep) {
        // the mesh holds a reference to its parameters: keep them alive with it
        static std::vector<std::unique_ptr<Parameters>> params;
        params.push_back(std::move(param));
        *keep = std::move(mesh);
    }
    return what;
}
} // namespace

TEST_CASE("settle-exit-2d", "[offset][2d]")
{
    // The 2D loop's convergence and exit, as 3D's: p offset to 0.3, max_rounds 8, front_conv_rel
    // 0.2, where the energy criterion passes at turn 1 (ring measure 0.46x the bar) while the
    // front there has folds: MEASURED (the band-area smoother, 0471dbf2de), 2 at turn 1 -- a
    // blade of two non-band triangles whose tip, 0.278 from p (inside the level set by 0.37
    // front_conv), meets two offset edges 14 degrees apart and 84 degrees from the field -- and
    // none at turn 2. 3D's twin (point_grid() p at 0.3, the same keys) MEASURED the same: turn 1
    // passes the energy criterion with 1 fold, held, exit at turn 2. The fixture needs turn 1's
    // folds (REQUIRE): the smoother before 0471dbf2de left none there, and the energy criterion
    // exited at turn 1 with EXPERIMENTAL_exit_no_folds on.
    //   - the settle test (always on since 2026-12; until then the energy criterion's exit could
    //     replace it): every turn logs its [settle] line; turn 1 does not settle (the
    //     construction's front moves by more than the bar energy), so the loop exits later, at a
    //     settled turn with nothing marked, and the verdict's front half is that exit ("[settle]
    //     verdict: front resolved"), with exit_no_folds on or off.
    // Every group logs its [band volume energy] E line and its [energy step] baseline, every turn
    // its [exit folds] count.
    const bool no_folds = GENERATE(true, false);
    INFO("EXPERIMENTAL_exit_no_folds " << no_folds);
    std::string log;
    std::unique_ptr<TopoOffsetTriMesh> mesh;
    const std::string what = run_loop_2d(
        0.3,
        {{"max_rounds", 8}, {"front_conv_rel", 0.2}, {"EXPERIMENTAL_exit_no_folds", no_folds}},
        log,
        {{4, 4}},
        {},
        false,
        {},
        &mesh);
    INFO(log.substr(log.size() > 6000 ? log.size() - 6000 : 0));
    REQUIRE(what.empty());
    CHECK(mesh->m_converged);
    CHECK(mesh->m_energy_verdict.has_value());
    const int turns = mesh->m_iterations_used;
    // The line up to its end, '\r' excluded: the log's lines end in "\r\n" on Windows.
    const auto line_of = [&](const std::string& head) {
        const size_t at = log.find(head);
        return at == std::string::npos ? std::string()
                                       : log.substr(at, log.find_first_of("\r\n", at) - at);
    };
    CHECK(log.find("[band volume energy] turn 1 ops group: E ") != std::string::npos);
    CHECK(log.find("[energy step] turn 1 start: E ") != std::string::npos);
    // The exit turn has no fold.
    CHECK(
        line_of("[exit folds] turn " + std::to_string(turns) + ": ") ==
        "[exit folds] turn " + std::to_string(turns) + ": folds 0");
    // Turn 1's folds, which the fixture needs.
    const std::string folds1 = line_of("[exit folds] turn 1: folds ");
    REQUIRE(!folds1.empty());
    REQUIRE(std::stoi(folds1.substr(std::string("[exit folds] turn 1: folds ").size())) > 0);
    CHECK(log.find("[settle] turn 1:") != std::string::npos);
    CHECK(log.find("[settle] verdict: front resolved") != std::string::npos);
    CHECK(turns > 1);
    CHECK(folds1.find(" -- ") == std::string::npos); // turn 1 did not pass the exit test
    CHECK(line_of("[settle] turn 1: ").find("settled no -- no chord test") != std::string::npos);
    CHECK(
        line_of("[settle] turn " + std::to_string(turns) + ": ").find("settled yes | marked 0 ") !=
        std::string::npos);
}

TEST_CASE("label-cleanup-keeps-the-surface-flag-exact-2d", "[offset][2d]")
{
    // The base's m_is_on_surface is exactly vertex_has_tracked_edge() through the loop: the label
    // clean-up re-derives it for the corners of every triangle it flips, so a vertex the band
    // grows past, whose front edges stop being front, loses it. The engine decides from the flag
    // (its collapse keeps a flagged vertex on the surface; its smoother asserts a flagged vertex
    // has a tracked edge). perform_sanity_checks compares the two after every clean-up and every
    // turn and throws on a difference; the mesh at the end is compared here too. MEASURED
    // (2026-11-17), when the flag was never cleared: this run (settle-exit-2d's, p offset to 0.3
    // from the march's 0.125) left the vertex at (0.088, 0.088), 0.125 from p, flagged with no
    // tracked edge, and the engine's 2D smoother asserted on it in a Debug build.
    std::string log;
    std::unique_ptr<TopoOffsetTriMesh> mesh;
    const std::string what = run_loop_2d(
        0.3,
        {{"max_rounds", 2}, {"front_conv_rel", 0.2}, {"perform_sanity_checks", true}},
        log,
        {{4, 4}},
        {},
        false,
        {},
        &mesh);
    INFO(log.substr(log.size() > 6000 ? log.size() - 6000 : 0));
    REQUIRE(what.empty());
    // The clean-up flipped triangles, so the check after it had flags to re-derive.
    CHECK(cleanup_flips(log) > 0);
    CHECK(log.find("[sanity] m_is_on_surface @ label cleanup") != std::string::npos);
    for (const auto& v : mesh->get_vertices()) {
        const size_t vid = v.vid(*mesh);
        INFO("vertex " << vid);
        CHECK(mesh->m_vertex_attribute[vid].m_is_on_surface == mesh->vertex_has_tracked_edge(vid));
    }
}

TEST_CASE("unreachable-level-set-throws-in-the-loop-2d", "[offset][2d]")
{
    // The 2D twin of unreachable-level-set-throws, through the loop: p offset to 0.3 with a held
    // object the band did not touch as constructed, inside the level set -- a held point, a curve,
    // a region boundary, the box, each 0.25 from p -- throws at a settled turn
    // (check_level_set_reachable() after settle_refinement_turn()): a loop that resolves never
    // reaches the loop's end, where the only other check is. Not a held point inside the level
    // set by less than front_conv (q 0.25 from p at 0.27): a front passing outside it is within
    // the bar, and the run resolves.
    const std::string held = GENERATE("point", "curve", "region", "box", "point within the bar");
    INFO("held: " << held);
    const bool point = held == "point" || held == "point within the bar";
    std::string log;
    const std::string what = run_loop_2d(
        held == "point within the bar" ? 0.27 : 0.3,
        {{"max_rounds", 8}},
        log,
        held == "box" ? std::array<int, 2>{{1, 4}} : std::array<int, 2>{{4, 4}},
        held == "curve" ? GridPolyline2d{{{2, 5}}, {{6, 5}}} : GridPolyline2d{},
        held == "region",
        point ? GridPoints2d{{"q", {{5, 4}}}} : GridPoints2d{});
    INFO(log.substr(log.size() > 6000 ? log.size() - 6000 : 0));
    if (held == "point within the bar") {
        CHECK(what.empty());
    } else {
        CHECK(what.find("the level set is out of reach") != std::string::npos);
        CHECK(what.find("[held objects] turn ") != std::string::npos);
    }
}

namespace {
/// The 2D twin of point_grid() and curve_grid(), as the driver reads it (a MeshData):
/// [-1, 1]^2 in 8^2 squares of edge 0.25, each split along its diagonal from (i, j) to
/// (i + 1, j + 1), point_grid_2d()'s triangles; each triangle under the name `region` gives its
/// centroid, or ambient where it gives none (or no `region`); `curves`, grid polylines, as an
/// edge block without tags -- the envelope, which the 2D offset holds as its curve group and
/// selects by the envelope's name, "EnvelopeSurface" on the memory route (read_mesh_data()): the
/// 2D input of a curve no region surrounds, 3D's edge tag one dimension down; `edge_tags`, a
/// tagged edge block (2D's edge tags, the twin of 3D's face tags), each (name, polyline); and
/// `points`, a point block, each vertex under its name, as triwild and simwild write their input
/// points.
using GridRegion2d = std::function<std::string(const Vector2d&)>;
MeshData grid_2d(
    const GridPoints2d& points,
    const std::vector<GridPolyline2d>& curves = {},
    const GridRegion2d& region = nullptr,
    const std::vector<std::pair<std::string, GridPolyline2d>>& edge_tags = {})
{
    const int n = 8;
    const auto vid = [&](const int i, const int j) { return i + (n + 1) * j; };
    Eigen::MatrixXd V((n + 1) * (n + 1), 2);
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) V.row(vid(i, j)) = grid_point_2d({{i, j}}).transpose();
    }
    Eigen::MatrixXi F(2 * n * n, 3);
    int r = 0;
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            F.row(r++) << vid(i, j), vid(i + 1, j), vid(i + 1, j + 1);
            F.row(r++) << vid(i, j), vid(i + 1, j + 1), vid(i, j + 1);
        }
    }
    MeshData m = io::geometry_data(V, F, CellType::Triangle);
    std::vector<std::string> names{"ambient"};
    std::vector<size_t> col(size_t(F.rows()), 0);
    for (Eigen::Index f = 0; f < F.rows(); ++f) {
        const Vector2d c = (V.row(F(f, 0)) + V.row(F(f, 1)) + V.row(F(f, 2))).transpose() / 3.;
        const std::string name = region ? region(c) : std::string();
        if (name.empty()) continue;
        auto it = std::find(names.begin(), names.end(), name);
        if (it == names.end()) it = names.insert(names.end(), name);
        col[size_t(f)] = size_t(it - names.begin());
    }
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(F.rows(), names.size());
    for (size_t f = 0; f < col.size(); ++f) tags(f, col[f]) = 1;
    m.cells.at(CellType::Triangle).attributes["tags"] = {tags, names};
    // The grid edges of a polyline, consecutive points on one grid line.
    const auto grid_edges = [&](const GridPolyline2d& poly) {
        std::vector<std::array<int, 2>> edges;
        for (size_t p = 0; p + 1 < poly.size(); ++p) {
            std::array<int, 2> c = poly[p];
            while (c != poly[p + 1]) {
                const int a = vid(c[0], c[1]);
                for (int d = 0; d < 2; ++d)
                    c[size_t(d)] += (poly[p + 1][size_t(d)] > c[size_t(d)]) -
                                    (poly[p + 1][size_t(d)] < c[size_t(d)]);
                edges.push_back({{a, vid(c[0], c[1])}});
            }
        }
        return edges;
    };
    if (!curves.empty() || !edge_tags.empty()) {
        std::vector<std::array<int, 2>> rows;
        std::vector<int> row_tag; // -1: the envelope (no tags)
        std::vector<std::string> tag_names;
        for (const auto& poly : curves) {
            for (const auto& e : grid_edges(poly)) {
                rows.push_back(e);
                row_tag.push_back(-1);
            }
        }
        for (const auto& [name, poly] : edge_tags) {
            auto it = std::find(tag_names.begin(), tag_names.end(), name);
            if (it == tag_names.end()) it = tag_names.insert(tag_names.end(), name);
            for (const auto& e : grid_edges(poly)) {
                rows.push_back(e);
                row_tag.push_back(int(it - tag_names.begin()));
            }
        }
        auto& block = m.cells[CellType::Edge];
        block.connectivity.resize(Eigen::Index(rows.size()), 2);
        for (size_t k = 0; k < rows.size(); ++k) {
            block.connectivity(Eigen::Index(k), 0) = rows[k][0];
            block.connectivity(Eigen::Index(k), 1) = rows[k][1];
        }
        if (!edge_tags.empty()) {
            // With tags, the envelope's rows are those labelled EnvelopeSurface, the reader's
            // reserved name.
            if (!curves.empty()) tag_names.push_back("EnvelopeSurface");
            DataMatrix<uint8_t> member = DataMatrix<uint8_t>::Zero(rows.size(), tag_names.size());
            for (size_t k = 0; k < rows.size(); ++k)
                member(k, row_tag[k] < 0 ? tag_names.size() - 1 : size_t(row_tag[k])) = 1;
            block.attributes["tags"] = {member, tag_names};
        }
    }
    if (!points.empty()) {
        std::vector<std::string> pnames;
        std::vector<size_t> pcol;
        auto& block = m.cells[CellType::Point];
        block.connectivity.resize(Eigen::Index(points.size()), 1);
        for (size_t k = 0; k < points.size(); ++k) {
            auto it = std::find(pnames.begin(), pnames.end(), points[k].first);
            if (it == pnames.end()) it = pnames.insert(pnames.end(), points[k].first);
            pcol.push_back(size_t(it - pnames.begin()));
            block.connectivity(Eigen::Index(k), 0) = vid(points[k].second[0], points[k].second[1]);
        }
        DataMatrix<uint8_t> member = DataMatrix<uint8_t>::Zero(points.size(), pnames.size());
        for (size_t k = 0; k < points.size(); ++k) member(k, pcol[k]) = 1;
        block.attributes["tags"] = {member, pnames};
    }
    return m;
}

/// The 2D twin of result_points(): per label of the result's point block, its vertices.
std::map<std::string, std::vector<Vector2d>> result_points_2d(const MeshData& out)
{
    std::map<std::string, std::vector<Vector2d>> by_label;
    const auto& block = out.cells.at(CellType::Point);
    const auto& tags = block.attributes.at("tags");
    const auto member = tags.integers();
    for (Eigen::Index r = 0; r < block.connectivity.rows(); ++r) {
        for (size_t t = 0; t < tags.labels.size(); ++t) {
            if (member(r, Eigen::Index(t)) != 0)
                by_label[tags.labels[t]].push_back(
                    out.V.row(block.connectivity(r, 0)).head<2>().transpose());
        }
    }
    return by_label;
}

/// The 2D twin of band_touched(): per vertex of the result, whether a triangle tagged
/// `band_tag` has it as a corner.
std::vector<char> band_touched_2d(const MeshData& out, const std::string& band_tag = "newtag")
{
    const auto& tris = out.cells.at(CellType::Triangle);
    const auto& tags = tris.attributes.at("tags");
    const auto it = std::find(tags.labels.begin(), tags.labels.end(), band_tag);
    REQUIRE(it != tags.labels.end());
    const Eigen::Index col = Eigen::Index(it - tags.labels.begin());
    const auto member = tags.integers();
    std::vector<char> touched(size_t(out.V.rows()), 0);
    for (Eigen::Index r = 0; r < tris.connectivity.rows(); ++r) {
        if (member(r, col) == 0) continue;
        for (int c = 0; c < 3; ++c) touched[size_t(tris.connectivity(r, c))] = 1;
    }
    return touched;
}

/// The result's input complex (vertex field labels 1).
std::vector<Vector2d> result_complex_2d(const MeshData& out)
{
    const auto labels = out.vertex_attributes.at("labels").doubles();
    std::vector<Vector2d> complex;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        if (labels(v, 0) == 1.) complex.push_back(out.V.row(v).head<2>().transpose());
    }
    return complex;
}

/// The front of the result: the edges between a triangle tagged `band_tag` and one not, the
/// domain wall's excepted, as (a, b) positions.
std::vector<std::array<Vector2d, 2>> result_front_2d(
    const MeshData& out,
    const std::string& band_tag = "newtag")
{
    const auto& tris = out.cells.at(CellType::Triangle);
    const auto& tags = tris.attributes.at("tags");
    const auto it = std::find(tags.labels.begin(), tags.labels.end(), band_tag);
    REQUIRE(it != tags.labels.end());
    const Eigen::Index col = Eigen::Index(it - tags.labels.begin());
    const auto member = tags.integers();
    std::map<std::array<int64_t, 2>, std::vector<bool>> sides;
    for (Eigen::Index r = 0; r < tris.connectivity.rows(); ++r) {
        for (int c = 0; c < 3; ++c) {
            const int64_t a = tris.connectivity(r, c), b = tris.connectivity(r, (c + 1) % 3);
            sides[{{std::min(a, b), std::max(a, b)}}].push_back(member(r, col) != 0);
        }
    }
    std::vector<std::array<Vector2d, 2>> front;
    for (const auto& [e, s] : sides) {
        if (s.size() != 2 || s[0] == s[1]) continue;
        front.push_back(
            {{out.V.row(e[0]).head<2>().transpose(), out.V.row(e[1]).head<2>().transpose()}});
    }
    return front;
}

/// The diagonal of grid_2d()'s box and the envelopes' half-width at the default
/// envelope_size_rel 1e-3.
const double grid_2d_eps = 1e-3 * 2. * std::sqrt(2.);
} // namespace

TEST_CASE("point-offset-point-label-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of point-offset-point-label, through the driver: a point label selected
    // (label_input_complex()), the point offset of a triwild or simwild input point, its band a
    // disk. Every input point is anchored, selected or not (hold_curves_and_points()), and written
    // back as the result's point block: each within its anchor's radius,
    // feature_envelope_ratio x envelope_size, of where it was given. The rules and the ratio over
    // its range: 0.01, 1 and 10.
    struct Case
    {
        std::string rule;
        double ratio;
    };
    const Case c = GENERATE(
        Case{"exact", 1.},
        Case{"exact_swept", 1.},
        Case{"corner_bound", 1.},
        Case{"exact", 0.01},
        Case{"exact", 10.});
    INFO("EXPERIMENTAL_band_volume_rule " << c.rule << ", feature_envelope_ratio " << c.ratio);
    // p at the origin, q 0.5 from it, out of the band at 0.2
    const std::array<int, 2> p{{4, 4}}, q{{6, 4}};
    nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.2}}})},
        {"EXPERIMENTAL_band_volume_rule", c.rule},
        {"feature_envelope_ratio", c.ratio},
        {"max_rounds", 1},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    // the default clean-up reads the exact integral, which "corner_bound" does not build
    if (c.rule == "corner_bound") j["EXPERIMENTAL_label_cleanup"] = "off";
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", grid_2d({{"p", p}, {"q", q}})}}));
    const MeshData& out = res.first.at("mesh");
    const double r = c.ratio * grid_2d_eps; // the anchors' radius
    const auto points = result_points_2d(out);
    REQUIRE(points.size() == 2);
    for (const auto& [label, at] : {std::pair("p", p), std::pair("q", q)}) {
        INFO("point " << label);
        REQUIRE(points.at(label).size() == 1);
        CHECK((points.at(label)[0] - grid_point_2d(at)).norm() <= r);
    }
    // the complex: p alone, its vertex
    const auto complex = result_complex_2d(out);
    REQUIRE(complex.size() == 1);
    CHECK((complex[0] - grid_point_2d(p)).norm() <= r);
    // the result json: the optimization ran one turn
    CHECK(res.second.at("converged").is_boolean());
    CHECK(res.second.at("optimization_metrics").at("max_l2_dist_err").size() == 1);
}

TEST_CASE("point-offset-labels-in-expression-2d", "[offset][2d]")
{
    // The 2D twin of point-offset-labels-in-expression: a point label in an expression means
    // what it means alone, "p | q" both points and no other vertex; and the curve group in one
    // its edges: "EnvelopeSurface | q" the curve (y = 0.5, x in [-0.5, 0.5]) and q. Refused, as
    // the whole 2D offset, until 2026-11; before then neither selected anything in an
    // expression.
    SECTION("two point labels")
    {
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array({{{"selection", "p | q"}, {"target_distance", 0.2}}})},
            {"optimize_offset", false},
            {"num_threads", 1}};
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(
                j,
                {{"m", grid_2d({{"p", {{4, 4}}}, {"q", {{6, 4}}}})}}));
        const auto complex = result_complex_2d(res.first.at("mesh"));
        REQUIRE(complex.size() == 2);
        const bool p_first = (complex[0] - grid_point_2d({{4, 4}})).norm() < 1e-12;
        CHECK((complex[p_first ? 0 : 1] - grid_point_2d({{4, 4}})).norm() < 1e-12);
        CHECK((complex[p_first ? 1 : 0] - grid_point_2d({{6, 4}})).norm() < 1e-12);
    }
    SECTION("the curve group and a point label")
    {
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array(
                 {{{"selection", "EnvelopeSurface | q"}, {"target_distance", 0.1}}})},
            {"optimize_offset", false},
            {"num_threads", 1}};
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(
                j,
                {{"m", grid_2d({{"q", {{4, 1}}}}, {{{{2, 6}}, {{6, 6}}}})}}));
        size_t n_curve = 0, n_q = 0;
        for (const Vector2d& x : result_complex_2d(res.first.at("mesh"))) {
            const bool on_curve = x.y() == 0.5 && std::abs(x.x()) <= 0.5;
            const bool at_q = x == grid_point_2d({{4, 1}});
            CHECK((on_curve || at_q));
            n_curve += on_curve;
            n_q += at_q;
        }
        CHECK(n_curve == 5); // the curve's grid vertices, x = -0.5, -0.25, ..., 0.5
        CHECK(n_q == 1);
    }
}

TEST_CASE("point-offset-label-names-2d", "[offset][2d]")
{
    // The 2D twin of point-offset-label-names: one name is one input (init_from_image()), so a
    // point label an edge tag also has is that input's points beside its curve, selected with it.
    // Where 2D differs (m_point_tag_bit): triwild names an input's region, its curve and its
    // points alike, so a point label a region has keeps apart -- its points held and written
    // back, the name selecting the region -- where 3D refuses it ("is also a tet or face tag").
    // So does one the curve group has.
    SECTION("a region's")
    {
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets", nlohmann::json::array({{{"selection", "A"}, {"target_distance", 0.2}}})},
            {"optimize_offset", false},
            {"num_threads", 1}};
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(
                j,
                {{"m", grid_2d({{"A", {{6, 4}}}}, {}, [](const Vector2d& c) {
                      return c.x() < 0. ? "A" : "";
                  })}}));
        const MeshData& out = res.first.at("mesh");
        // the complex: region A's triangles and their corners, x <= 0, not the point at x = 0.5
        for (const Vector2d& x : result_complex_2d(out)) CHECK(x.x() <= 0.);
        const auto points = result_points_2d(out);
        REQUIRE(points.at("A").size() == 1);
        CHECK(points.at("A")[0] == grid_point_2d({{6, 4}}));
    }
    SECTION("an edge tag's")
    {
        // as in 3D: a curve input's points share its curve's name, and selecting it selects both
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array({{{"selection", "curve"}, {"target_distance", 0.2}}})},
            {"optimize_offset", false},
            {"num_threads", 1}};
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(
                j,
                {{"m",
                  grid_2d(
                      {{"curve", {{6, 4}}}},
                      {},
                      nullptr,
                      {{"curve", {{{2, 4}}, {{4, 4}}}}})}}));
        const MeshData& out = res.first.at("mesh");
        bool point_in_complex = false;
        for (const Vector2d& x : result_complex_2d(out))
            point_in_complex = point_in_complex || x == grid_point_2d({{6, 4}});
        CHECK(point_in_complex);
        CHECK(result_points_2d(out).at("curve").size() == 1);
    }
    SECTION("the curve group's")
    {
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array({{{"selection", "EnvelopeSurface"}, {"target_distance", 0.1}}})},
            {"optimize_offset", false},
            {"num_threads", 1}};
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(
                j,
                {{"m", grid_2d({{"EnvelopeSurface", {{4, 1}}}}, {{{{2, 6}}, {{6, 6}}}})}}));
        const MeshData& out = res.first.at("mesh");
        for (const Vector2d& x : result_complex_2d(out)) CHECK(x.y() == 0.5);
        CHECK(result_points_2d(out).at("EnvelopeSurface").size() == 1);
    }
}

TEST_CASE("empty-input-complex-keeps-curves-and-points-2d", "[offset][2d]")
{
    // The 2D twin of empty-input-complex-keeps-curves-and-points: a selection naming a region
    // with no triangle, so the input complex is empty and the run returns the mesh as loaded
    // before anything is held (topological_offset.cpp). Its result keeps the input's edge block
    // (2D's edge tags, the twin of 3D's face tags; 3D's edge block is codimension 2) and its
    // point block, as a run with a band does.
    MeshData input = grid_2d({{"p", {{4, 4}}}}, {}, nullptr, {{"curve", {{{2, 4}}, {{6, 4}}}}});
    auto& tris = input.cells.at(CellType::Triangle);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(tris.connectivity.rows(), 2);
    tags.col(0).setOnes();
    tris.attributes["tags"] = {tags, {"ambient", "nothing"}};
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "nothing"}, {"target_distance", 0.2}}})},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const MeshData& out = res.first.at("mesh");
    // the curve: the four grid edges from x = -0.5 to x = 0.5 on the x axis
    REQUIRE(out.cells.count(CellType::Edge) == 1);
    const auto& edges = out.cells.at(CellType::Edge);
    CHECK(edges.attributes.at("tags").labels == std::vector<std::string>{"curve"});
    CHECK(edges.connectivity.rows() == 4);
    for (Eigen::Index r = 0; r < edges.connectivity.rows(); ++r) {
        for (int c = 0; c < 2; ++c) {
            const Vector2d x = out.V.row(edges.connectivity(r, c)).head<2>().transpose();
            CHECK(std::abs(x[0]) <= 0.5);
            CHECK(x[1] == 0.);
        }
    }
    // the point, at the origin
    REQUIRE(out.cells.count(CellType::Point) == 1);
    const auto points = result_points_2d(out);
    REQUIRE(points.size() == 1);
    REQUIRE(points.at("p").size() == 1);
    CHECK(points.at("p")[0] == grid_point_2d({{4, 4}}));
}

namespace {
/// The 2D twin of rod_grid(), three regions meeting at both ends of a segment: grid_2d() with
/// A (x < 0) and B (x > 0) in -0.5 <= y <= 0.5, ambient elsewhere. "A & B" is the segment x = 0,
/// -0.5 <= y <= 0.5, four grid edges with both ends inside the domain, where A, B and ambient
/// meet -- the rod of 3D's rod_grid(), one dimension down: a curve an expression selects, held as
/// the region boundary it is (in the tubes of A and B), its ends anchored where three regions
/// meet (hold_curves_and_points()).
MeshData rod_grid_2d()
{
    return grid_2d({}, {}, [](const Vector2d& c) {
        return std::abs(c.y()) > 0.5 ? "" : c.x() < 0. ? "A" : "B";
    });
}
} // namespace

TEST_CASE("curve-offset-region-boundary-held-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of curve-offset-rod-held: a curve offset (an input complex of segments), the
    // band integral over segments, the curve held. The run must not throw, and the input complex
    // in the result must lie in the tube around the input segment, its two ends still there. A 2D
    // curve an expression selects is a region boundary, held in its regions' tubes (half-width
    // envelope_size; 3D holds its codimension-2 curve in a feature tube of the same default
    // width), its ends where three regions meet in balls of order2_envelope_ratio x
    // envelope_size. One turn: every operation -- split, collapse, swap, smoothing -- runs over
    // the curve.
    const MeshData input = rod_grid_2d();
    for (const std::string rule : {"exact", "exact_swept", "corner_bound"}) {
        INFO("EXPERIMENTAL_band_volume_rule " << rule);
        nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array({{{"selection", "A & B"}, {"target_distance", 0.2}}})},
            {"EXPERIMENTAL_band_volume_rule", rule},
            {"max_rounds", 1},
            {"num_threads", 1},
            {"throw_on_nonconvergence", false}};
        // the default clean-up reads the exact integral, which "corner_bound" does not build
        if (rule == "corner_bound") j["EXPERIMENTAL_label_cleanup"] = "off";
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(j, {{"m", input}}));
        const MeshData& out = res.first.at("mesh");
        size_t n_rod = 0;
        bool end_lo = false, end_hi = false;
        for (const Vector2d& p : result_complex_2d(out)) {
            ++n_rod;
            const double y = std::clamp(p[1], -0.5, 0.5);
            CHECK((p - Vector2d(0, y)).norm() <= grid_2d_eps);
            end_lo = end_lo || (p - Vector2d(0, -0.5)).norm() <= grid_2d_eps;
            end_hi = end_hi || (p - Vector2d(0, 0.5)).norm() <= grid_2d_eps;
        }
        CHECK(n_rod >= 3);
        CHECK(end_lo);
        CHECK(end_hi);
        // and the result's complex is the whole curve: every vertex in the tube carries label 1,
        // the split pass's midpoints included (carried_vertex_label(); before it, 4 of the 9 did
        // not)
        const auto labels = out.vertex_attributes.at("labels").doubles();
        size_t n_tube = 0;
        for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
            const Vector2d p = out.V.row(v).head<2>().transpose();
            if ((p - Vector2d(0, std::clamp(p[1], -0.5, 0.5))).norm() > grid_2d_eps) continue;
            ++n_tube;
            CHECK(labels(v, 0) == 1.);
        }
        CHECK(n_tube == n_rod);
    }
}

TEST_CASE("curve-offset-inward-is-dropped-2d", "[offset][2d]")
{
    // The 2D twin of curve-offset-inward-is-dropped: a curve has no face to grow into, so an offset
    // with direction in whose selection has no faces is dropped with a warning
    // (label_input_complex()), and with no other entry the input comes back unchanged. Until
    // 2026-11 the run-wide offset_in on a curve threw.
    const MeshData input = rod_grid_2d();
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets",
         nlohmann::json::array(
             {{{"selection", "A & B"}, {"direction", "in"}, {"target_distance", 0.2}}})},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const MeshData& out = res.first.at("mesh");
    CHECK(out.V.rows() == input.V.rows());
    CHECK(
        out.cells.at(CellType::Triangle).connectivity.rows() ==
        input.cells.at(CellType::Triangle).connectivity.rows());
}

TEST_CASE("curve-offset-curve-group-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of curve-offset-edge-tag: a curve no region surrounds, selected by name -- 2D's
    // curve group (the envelope, classify_curve_edges()), the twin of 3D's edge tag -- held in its
    // tube (envelope_size) and its ends anchored (order2_envelope_ratio x envelope_size): every
    // input-complex vertex of the result in the tube around its segment, both ends kept. The
    // envelope is handed back as the result's `envelope`.
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets",
         nlohmann::json::array({{{"selection", "EnvelopeSurface"}, {"target_distance", 0.2}}})},
        {"max_rounds", 1},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", grid_2d({}, {{{{2, 4}}, {{6, 4}}}})}}));
    const MeshData& out = res.first.at("mesh");
    size_t n = 0;
    bool end_lo = false, end_hi = false;
    for (const Vector2d& p : result_complex_2d(out)) {
        ++n;
        const double x = std::clamp(p[0], -0.5, 0.5);
        CHECK((p - Vector2d(x, 0)).norm() <= grid_2d_eps);
        end_lo = end_lo || (p - Vector2d(-0.5, 0)).norm() <= grid_2d_eps;
        end_hi = end_hi || (p - Vector2d(0.5, 0)).norm() <= grid_2d_eps;
    }
    CHECK(n >= 3);
    CHECK(end_lo);
    CHECK(end_hi);
    // the result's complex is the whole curve, the split pass's midpoints included
    const auto labels = out.vertex_attributes.at("labels").doubles();
    size_t n_tube = 0;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        const Vector2d p = out.V.row(v).head<2>().transpose();
        if ((p - Vector2d(std::clamp(p[0], -0.5, 0.5), 0)).norm() > grid_2d_eps) continue;
        ++n_tube;
        CHECK(labels(v, 0) == 1.);
    }
    CHECK(n_tube == n);
    CHECK(res.first.count("envelope") == 1);
}

TEST_CASE("curve-offset-edge-tag-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of curve-offset-edge-tag: an edge tag selected (label_input_complex()), the
    // curve offset of a triwild or simwild curve, with no region around it. Every edge tag is
    // held, selected or not (init_surfaces_and_boundaries(): tracked, in its own tube of
    // envelope_size, its ends anchored), and written back as the result's edge block: each tag's
    // edges in the tube around its segment, each curve whole, end to end. "curve" is y = 0,
    // x in [-0.5, 0.5]; "other" y = 0.5, out of the band at 0.2.
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "curve"}, {"target_distance", 0.2}}})},
        {"max_rounds", 1},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m",
              grid_2d(
                  {},
                  {},
                  nullptr,
                  {{"curve", {{{2, 4}}, {{6, 4}}}}, {"other", {{{2, 6}}, {{6, 6}}}}})}}));
    const MeshData& out = res.first.at("mesh");
    REQUIRE(out.cells.count(CellType::Edge) == 1);
    const auto& block = out.cells.at(CellType::Edge);
    const auto& tags = block.attributes.at("tags");
    REQUIRE(tags.labels == std::vector<std::string>{"curve", "other"});
    const auto member = tags.integers();
    const auto dist = [](const Vector2d& p, const double y) {
        return (p - Vector2d(std::clamp(p[0], -0.5, 0.5), y)).norm();
    };
    double xlo[2] = {1., 1.}, xhi[2] = {-1., -1.};
    for (Eigen::Index r = 0; r < block.connectivity.rows(); ++r) {
        for (int t = 0; t < 2; ++t) {
            if (member(r, t) == 0) continue;
            for (int c = 0; c < 2; ++c) {
                const Vector2d p = out.V.row(block.connectivity(r, c)).head<2>().transpose();
                CHECK(dist(p, t == 0 ? 0. : 0.5) <= grid_2d_eps);
                xlo[t] = std::min(xlo[t], p[0]);
                xhi[t] = std::max(xhi[t], p[0]);
            }
        }
    }
    for (int t = 0; t < 2; ++t) { // each curve whole, end to end
        INFO("edge tag " << tags.labels[size_t(t)]);
        CHECK(std::abs(xlo[t] + 0.5) <= grid_2d_eps);
        CHECK(std::abs(xhi[t] - 0.5) <= grid_2d_eps);
    }
    size_t n = 0;
    for (const Vector2d& p : result_complex_2d(out)) {
        ++n;
        CHECK(dist(p, 0.) <= grid_2d_eps);
    }
    CHECK(n >= 3);
}

TEST_CASE("curve-offset-edge-tags-in-expression-2d", "[offset][2d]")
{
    // The 2D twin of curve-offset-edge-tags-in-expression: an edge tag in an expression means
    // what it means alone, "curve | other" both curves, every input-complex vertex on one of the
    // two segments and both segments whole, end to end.
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets",
         nlohmann::json::array({{{"selection", "curve | other"}, {"target_distance", 0.1}}})},
        {"optimize_offset", false},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m",
              grid_2d(
                  {},
                  {},
                  nullptr,
                  {{"curve", {{{2, 4}}, {{6, 4}}}}, {"other", {{{2, 6}}, {{6, 6}}}}})}}));
    double xlo[2] = {1., 1.}, xhi[2] = {-1., -1.};
    for (const Vector2d& p : result_complex_2d(res.first.at("mesh"))) {
        const int t = p[1] > 0.25 ? 1 : 0; // "curve" at y = 0, "other" at y = 0.5
        CHECK(p[1] == 0.5 * t);
        xlo[t] = std::min(xlo[t], p[0]);
        xhi[t] = std::max(xhi[t], p[0]);
    }
    for (int t = 0; t < 2; ++t) {
        CHECK(xlo[t] == -0.5);
        CHECK(xhi[t] == 0.5);
    }
}

TEST_CASE("edge-tags-held-2d", "[offset][2d]" + release_only)
{
    // 2D's edge tags held through the loop, selected or not, as 3D's face tags: p offset to 0.2
    // with two edge tags, "near" on y = 0.25 (0.05 outside the level set) and "far" on y = 0.5;
    // after 3 turns each tag's edges are in the tube around its segment, end to end. MEASURED
    // before they were tracked (init_surfaces_and_boundaries()): after 1 turn "near" was 0.043 off
    // its line, after 3 turns 0.103, and "far" 0.034, against envelope_size 0.0028.
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.2}}})},
        {"max_rounds", 3},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m",
              grid_2d(
                  {{"p", {{4, 4}}}},
                  {},
                  nullptr,
                  {{"near", {{{1, 5}}, {{7, 5}}}}, {"far", {{{2, 6}}, {{6, 6}}}}})}}));
    const MeshData& out = res.first.at("mesh");
    const auto& block = out.cells.at(CellType::Edge);
    const auto& tags = block.attributes.at("tags");
    REQUIRE(tags.labels == std::vector<std::string>{"near", "far"});
    const auto member = tags.integers();
    const double y0[2] = {0.25, 0.5}, half[2] = {0.75, 0.5};
    double xlo[2] = {1., 1.}, xhi[2] = {-1., -1.};
    for (Eigen::Index r = 0; r < block.connectivity.rows(); ++r) {
        for (int t = 0; t < 2; ++t) {
            if (member(r, t) == 0) continue;
            for (int c = 0; c < 2; ++c) {
                const Vector2d p = out.V.row(block.connectivity(r, c)).head<2>().transpose();
                INFO("edge tag " << tags.labels[size_t(t)]);
                CHECK(
                    (p - Vector2d(std::clamp(p[0], -half[t], half[t]), y0[t])).norm() <=
                    grid_2d_eps);
                xlo[t] = std::min(xlo[t], p[0]);
                xhi[t] = std::max(xhi[t], p[0]);
            }
        }
    }
    for (int t = 0; t < 2; ++t) {
        INFO("edge tag " << tags.labels[size_t(t)]);
        CHECK(std::abs(xlo[t] + half[t]) <= grid_2d_eps);
        CHECK(std::abs(xhi[t] - half[t]) <= grid_2d_eps);
    }
}

TEST_CASE("driver-refusals-2d", "[offset][2d]")
{
    // What the 2D driver (topological_offset.cpp) refuses before it builds the mesh: a labelled
    // envelope reference, which 3D holds to and 2D cannot yet (the envelope-passing step of the
    // port). Several entries of offsets were refused until 2026-11-11 (the several-offsets-*-run-2d
    // cases).
    const MeshData input = grid_2d({{"p", {{4, 4}}}, {"q", {{6, 4}}}});
    nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.2}}})},
        {"num_threads", 1}};
    MeshMap meshes{{"m", input}};
    std::string want;
    SECTION("a labelled reference")
    {
        Eigen::MatrixXd V(2, 3);
        V << -0.5, 0.5, 0., 0.5, 0.5, 0.;
        Eigen::MatrixXi E(1, 2);
        E << 0, 1;
        MeshData reference;
        io::append_envelope_block(
            reference,
            io::geometry_data(V, E, CellType::Edge),
            CellType::Edge,
            {LabelIds{0}},
            {"curve"});
        meshes["e"] = reference;
        j["envelope"] = "e";
        want = "labelled reference";
    }
    REQUIRE_THROWS_WITH(
        components::topological_offset::topological_offset(j, meshes),
        Catch::Matchers::ContainsSubstring(want));
}

TEST_CASE("memory-output-with-offset-front-2d", "[offset][2d][io]")
{
    // The 2D twin of memory-output-with-offset-front: the memory export (collect_memory_output())
    // of a mesh with an offset potential and a front, as a run ends, under DEBUG_stencil. The
    // export must succeed, its keys be the offsets' own, and the mesh's rows be the live
    // vertices.
    Eigen::MatrixXd box(2, 2);
    box << -1., -1., 1., 1.;
    Parameters param = construction_params(
        {{"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.2}}})},
         {"num_threads", 0}},
        box);
    param.debug_stencil = true;
    auto mesh = point_grid_2d(param, {{4, 4}});
    REQUIRE(mesh->m_offset_potential);
    size_t n_front = 0;
    for (const auto& e : mesh->get_edges()) n_front += mesh->edge_is_offset(e.eid(*mesh));
    REQUIRE(n_front > 0);
    io::ComponentIO context;
    REQUIRE_NOTHROW(collect_memory_output(*mesh, context));
    const auto& out = context.result.first;
    // The mesh alone, no envelope given.
    CHECK(out.size() == 1);
    CHECK(out.count("mesh") == 1);
    CHECK(size_t(out.at("mesh").V.rows()) == mesh->get_vertices().size());
}

namespace {
/// One construction-only 2D offset of the edge tag `curve`, its band tagged `band`, the
/// correspondence saved: the 2D twin of offset_sheet(), 2D's edge tags the twin of 3D's face
/// tags.
MeshData offset_curve_2d(const MeshData& m, const std::string& curve, const std::string& band)
{
    return components::topological_offset::topological_offset(
               {{"input", "m"},
                {"offsets",
                 nlohmann::json::array(
                     {{{"selection", curve}, {"output_tags", {band}}, {"target_distance", 0.1}}})},
                {"optimize_offset", false},
                {"save_offset_correspondence", true},
                {"label_growth", false}, // its vertices carry no correspondence
                {"num_threads", 1}},
               {{"m", m}})
        .first.at("mesh");
}

/// The 2D twin of correspondence_pairs(): each offset vertex as its position followed by its
/// input vertex's.
std::set<std::array<double, 4>> correspondence_pairs_2d(const MeshData& m)
{
    const auto corr = m.vertex_attributes.at("corr_input_vid").integers();
    const auto vid = m.vertex_attributes.at("vid").integers();
    std::map<int64_t, Eigen::Index> row_of;
    for (Eigen::Index r = 0; r < vid.rows(); ++r) row_of[vid(r, 0)] = r;
    std::set<std::array<double, 4>> pairs;
    for (Eigen::Index r = 0; r < corr.rows(); ++r) {
        if (corr(r, 0) < 0) continue;
        const Eigen::Index u = row_of.at(corr(r, 0));
        pairs.insert({{m.V(r, 0), m.V(r, 1), m.V(u, 0), m.V(u, 1)}});
    }
    return pairs;
}

/// The 2D twin of two_sheet_grid(): grid_2d() with two open curves as edge tags, yellow on
/// y = 0 and blue on y = y_blue, both x in [-0.5, 0.5].
MeshData two_curve_grid_2d(const int j_blue)
{
    return grid_2d(
        {},
        {},
        nullptr,
        {{"yellow", {{{2, 4}}, {{6, 4}}}}, {"blue", {{{2, j_blue}}, {{6, j_blue}}}}});
}
} // namespace

TEST_CASE("offset-carries-an-earlier-correspondence-2d", "[offset][2d][correspondence]")
{
    // The 2D twin of offset-carries-an-earlier-correspondence, 2D's edge tags in place of 3D's
    // face tags: two offsets one after another, yellow's band and then blue's. The second run
    // carries the first's corr_input_vid. Construction moves no vertex, so the pairs compare by
    // position, exactly. 3D's fourth section (the earlier band protected) has no twin: 2D's march
    // still cuts protected cells (split_edge_before()).
    SECTION("curves three squares apart: every carried value survives")
    {
        const auto first = offset_curve_2d(two_curve_grid_2d(7), "yellow", "band_yellow");
        const auto second = offset_curve_2d(first, "blue", "band_blue");
        const auto carried = correspondence_pairs_2d(first);
        REQUIRE(!carried.empty());
        std::set<std::array<double, 4>> to_yellow, to_blue;
        for (const auto& p : correspondence_pairs_2d(second))
            (p[3] == 0. ? to_yellow : to_blue).insert(p);
        CHECK(to_yellow == carried);
        CHECK(!to_blue.empty());
        for (const auto& p : to_blue) CHECK(p[3] == 0.75);
    }
    SECTION("curves one square apart: blue's march cuts beside yellow's pairs, not them")
    {
        // Blue's marched edges end at yellow's offset vertices, not at the input vertices they
        // name, so no carried edge is cut and every carried value survives.
        const auto first = offset_curve_2d(two_curve_grid_2d(5), "yellow", "band_yellow");
        const auto second = offset_curve_2d(first, "blue", "band_blue");
        const auto carried = correspondence_pairs_2d(first);
        REQUIRE(!carried.empty());
        const auto pairs = correspondence_pairs_2d(second);
        CHECK(std::includes(pairs.begin(), pairs.end(), carried.begin(), carried.end()));
    }
    SECTION("yellow offset again: the march cuts yellow's carried edges, and the run throws")
    {
        const auto first = offset_curve_2d(two_curve_grid_2d(7), "yellow", "band_yellow");
        REQUIRE_THROWS_WITH(
            offset_curve_2d(first, "yellow", "band_yellow_2"),
            Catch::Matchers::ContainsSubstring("corr_input_vid"));
    }
}

TEST_CASE("label-cleanup-keeps-held-point-off-the-band-run-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of label-cleanup-keeps-held-point-off-the-band through the driver (its
    // clean-up-slot twin is label-cleanup-keeps-held-point-off-the-band-2d): q, a held point
    // 0.25 from p and so inside p's level set at 0.3, out of the band as constructed (the march
    // traces to 0.125); no band triangle ever has it as a corner.
    const std::string rule = GENERATE("exact", "exact_swept");
    INFO("EXPERIMENTAL_band_volume_rule " << rule);
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
        {"EXPERIMENTAL_band_volume_rule", rule},
        {"max_rounds", 3},
        {"throw_on_unreachable_level_set", false}, // the topology is what is tested
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", grid_2d({{"p", {{4, 4}}}, {"q", {{5, 4}}}})}}));
    const MeshData& out = res.first.at("mesh");
    const auto touched = band_touched_2d(out);
    const Vector2d q = result_points_2d(out).at("q").at(0);
    Eigen::Index qv = 0;
    for (Eigen::Index v = 1; v < out.V.rows(); ++v) {
        if ((out.V.row(v).head<2>().transpose() - q).norm() <
            (out.V.row(qv).head<2>().transpose() - q).norm())
            qv = v;
    }
    REQUIRE((out.V.row(qv).head<2>().transpose() - q).norm() == 0.);
    CHECK(touched[size_t(qv)] == 0);
}

TEST_CASE("unreachable-level-set-throws-run-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of unreachable-level-set-throws through the driver (its loop twin is
    // unreachable-level-set-throws-in-the-loop-2d): p offset to 0.3 with a held object the band
    // did not touch as constructed. Inside the level set -- a held point, a curve, a region
    // boundary, the box, each 0.25 from p -- the run throws. Not a held point inside the level set
    // by less than front_conv (q 0.25 from p at target 0.27). 3D's curve through p has no twin
    // (unreachable-level-set-throws-2d says why).
    const std::string rule = GENERATE("exact", "exact_swept");
    const std::string held = GENERATE("point", "curve", "region", "box", "point within the bar");
    INFO("EXPERIMENTAL_band_volume_rule " << rule << ", held: " << held);
    const std::array<int, 2> p =
        held == "box" ? std::array<int, 2>{{1, 4}} : std::array<int, 2>{{4, 4}};
    GridPoints2d points{{"p", p}};
    if (held == "point" || held == "point within the bar") points.push_back({"q", {{5, 4}}});
    std::vector<GridPolyline2d> curves;
    if (held == "curve") curves.push_back({{{2, 5}}, {{6, 5}}});
    const MeshData input = grid_2d(
        points,
        curves,
        held == "region" ? GridRegion2d([](const Vector2d& c) { return c.x() < 0.25 ? "A" : "B"; })
                         : GridRegion2d());
    const double target = held == "point within the bar" ? 0.27 : 0.3;
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", target}}})},
        {"EXPERIMENTAL_band_volume_rule", rule},
        {"max_rounds", 3},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    if (held == "point within the bar") {
        REQUIRE_NOTHROW(components::topological_offset::topological_offset(j, {{"m", input}}));
    } else {
        REQUIRE_THROWS_WITH(
            components::topological_offset::topological_offset(j, {{"m", input}}),
            Catch::Matchers::ContainsSubstring("the level set is out of reach"));
    }
}

namespace {
/// The 2D twin of require_point_offset_converges(): grid_2d(points)'s point p offset to `delta`,
/// run to convergence (the settle exit, throw_on_nonconvergence), every input point within its
/// anchor's radius in the result, and the front within the bar of the level set: every front
/// vertex within front_conv (0.1 x delta) of distance delta from p.
void require_point_offset_converges_2d(const GridPoints2d& points, const double delta)
{
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", delta}}})},
        {"max_rounds", 15},
        {"num_threads", 1},
        {"throw_on_nonconvergence", true}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(j, {{"m", grid_2d(points)}}));
    CHECK(res.second.at("converged") == true);
    const MeshData& out = res.first.at("mesh");
    const auto at = result_points_2d(out);
    for (const auto& [name, g] : points) {
        INFO("point " << name);
        REQUIRE(at.at(name).size() == 1);
        CHECK((at.at(name)[0] - grid_point_2d(g)).norm() <= grid_2d_eps);
    }
    const Vector2d p = grid_point_2d(std::find_if(points.begin(), points.end(), [](const auto& x) {
                                         return x.first == "p";
                                     })->second);
    const auto front = result_front_2d(out);
    REQUIRE(!front.empty());
    for (const auto& e : front) {
        for (const Vector2d& x : e) CHECK(std::abs((x - p).norm() - delta) <= 0.1 * delta);
    }
}
} // namespace

TEST_CASE("point-offset-converges-2d", "[offset][2d][.]")
{
    // Hidden, for the runs before a merge: the 2D twin of point-offset-converges.
    require_point_offset_converges_2d({{"p", {{4, 4}}}}, 0.2);
}

TEST_CASE("point-offset-held-point-inside-the-band-2d", "[offset][2d][.]")
{
    // Hidden, the 2D twin of point-offset-held-point-inside-the-band, and failing as it does: q,
    // a held point 0.25 from p, inside p's level set at 0.3; since 2026-11-10 the run throws at
    // a settled turn (unreachable-level-set-throws-run-2d). Kept as the record of the case until
    // a flag lets the front go beyond the throw.
    require_point_offset_converges_2d({{"p", {{4, 4}}}, {"q", {{5, 4}}}}, 0.3);
}

TEST_CASE("curve-offset-converges-2d", "[offset][2d][.]")
{
    // Hidden, for the runs before a merge: the 2D twin of curve-offset-converges, on curves no
    // region surrounds (an edge tag) -- a corner, and three arms meeting in a junction (3D's
    // meet out of a plane) -- and the input complex in the curves' tube in the result. 3D's third
    // case, a second curve held inside the band, has no 2D twin here: a held curve is
    // codimension 1 in 2D, so one inside the level set is out of reach and the run throws
    // (unreachable-level-set-throws-run-2d); the codimension-2 held object inside the band is a
    // point (point-offset-held-point-inside-the-band-2d).
    struct Case
    {
        std::string name;
        std::vector<GridPolyline2d> curves;
        double delta;
    };
    const std::vector<Case> cases = {
        {"corner", {{{{2, 4}}, {{4, 4}}, {{4, 6}}}}, 0.2},
        {"junction", {{{{4, 4}}, {{6, 4}}}, {{{4, 4}}, {{4, 6}}}, {{{4, 4}}, {{2, 4}}}}, 0.2},
    };
    for (const Case& c : cases) {
        INFO(c.name);
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array({{{"selection", "curve"}, {"target_distance", c.delta}}})},
            {"max_rounds", 15},
            {"num_threads", 1},
            {"throw_on_nonconvergence", true}};
        std::vector<std::pair<std::string, GridPolyline2d>> tagged;
        for (const auto& poly : c.curves) tagged.push_back({"curve", poly});
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(
                j,
                {{"m", grid_2d({}, {}, nullptr, tagged)}}));
        CHECK(res.second.at("converged") == true);
        for (const Vector2d& x : result_complex_2d(res.first.at("mesh"))) {
            double d = std::numeric_limits<double>::infinity();
            for (const auto& poly : c.curves) {
                for (size_t k = 0; k + 1 < poly.size(); ++k) {
                    const Vector2d a = grid_point_2d(poly[k]), b = grid_point_2d(poly[k + 1]);
                    const double t = std::clamp((x - a).dot(b - a) / (b - a).squaredNorm(), 0., 1.);
                    d = std::min(d, (x - a - t * (b - a)).norm());
                }
            }
            CHECK(d <= grid_2d_eps);
        }
    }
}

TEST_CASE("double-sphere-other-region-held-or-protected", "[offset][3d][.]")
{
    // Hidden until the junction is fixed: neither variant converges reliably without it, so it
    // would fail every CI run; the hidden runs record it until then, and it moves back into CI
    // (release_only) once it passes.
    // double_sphere, offset of tag_0 at 0.05 with the other region, tag_1, held (every region
    // boundary is held since 2026-11-04) or protected: the front meets tag_1's surface along a
    // junction curve, a T-junction when held (the band takes tag_1's cells) and an X-junction
    // when protected (the band overlaps them). The run must converge -- EXPERIMENTAL_exit_no_folds
    // holds the exit while a fold remains -- at 4 threads, which is nondeterministic, as the
    // batches run. MEASURED (2026-11-04, 15 turns, 4 threads, one run each): neither converged,
    // held with 13 folds left, protected with 3; main, which held only the input complex and
    // let the band push tag_1's surface aside, converged in 2 turns. Fails until the junction is
    // fixed.
    const MeshData input = io::read_mesh(
        (std::filesystem::path(WMTK_DATA_DIR) / "models" / "double_sphere.msh").string());
    const bool protect = GENERATE(false, true);
    INFO((protect ? "tag_1 protected" : "tag_1 held"));
    nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.05}}})},
        {"optimize_offset", true},
        {"max_rounds", 15},
        {"num_threads", 4},
        {"throw_on_nonconvergence", true}};
    if (protect) j["protected_tags"] = "tag_1";
    REQUIRE_NOTHROW(components::topological_offset::topological_offset(j, {{"m", input}}));
}

TEST_CASE("exact-swept-front-vertex-held-on-another-region", "[offset][3d]" + release_only)
{
    // double_sphere, offset of tag_0 with exact_swept: the loop holds every region boundary
    // (since 2026-11-04), so a front vertex on tag_1's surface is held and takes the engine's
    // projected step, whose energy (smoothing_ring_energy()) reads the vertex smoothed. Only
    // smooth_vertex_under_energy() recorded it: one round threw "exact_swept: the projected step's
    // ring is not vertex N's" (2026-11-05).
    const MeshData input = io::read_mesh(
        (std::filesystem::path(WMTK_DATA_DIR) / "models" / "double_sphere.msh").string());
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "tag_0"}, {"target_distance", 0.05}}})},
        {"EXPERIMENTAL_band_volume_rule", "exact_swept"},
        {"max_rounds", 1},
        {"num_threads", 1}};
    REQUIRE_NOTHROW(components::topological_offset::topological_offset(j, {{"m", input}}));
}

namespace {
/// [-1, 1]^3 in n^3 cubes of edge 2 / n (cube_grid()), 0.25 unless n is given, the cubes (i, j, k)
/// of each named box -- i, j, k in [lo, hi] of its {i_lo, i_hi, j_lo, j_hi, k_lo, k_hi} -- tagged by
/// its name, every other cube ambient. Boxes do not overlap.
MeshData box_grid(
    const std::vector<std::pair<std::string, std::array<int, 6>>>& boxes,
    const int n = 8)
{
    const CubeGrid g = cube_grid(n, 2. / n);
    Eigen::MatrixXi Tm(int(g.T.size()), 4);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(g.T.size(), boxes.size() + 1);
    std::vector<std::string> names;
    for (const auto& [name, box] : boxes) names.push_back(name);
    names.push_back("ambient");
    for (size_t i = 0; i < g.T.size(); ++i) {
        for (int j = 0; j < 4; ++j) Tm(int(i), j) = g.T[i][size_t(j)];
        size_t col = boxes.size();
        for (size_t b = 0; b < boxes.size(); ++b) {
            const auto& r = boxes[b].second;
            bool in = true;
            for (int a = 0; a < 3; ++a)
                in = in && g.cube[i][size_t(a)] >= r[size_t(2 * a)] &&
                     g.cube[i][size_t(a)] <= r[size_t(2 * a + 1)];
            if (in) col = b;
        }
        tags(i, col) = 1;
    }
    MeshData m = io::geometry_data(g.V, Tm, CellType::Tetrahedron);
    m.cells.at(CellType::Tetrahedron).attributes["tags"] = {tags, names};
    return m;
}

/// The distance from p to box_grid()'s box of cube indices r.
double box_distance(const Vector3d& p, const std::array<int, 6>& r)
{
    double s = 0.;
    for (int a = 0; a < 3; ++a) {
        const double lo = r[size_t(2 * a)] * 0.25 - 1., hi = (r[size_t(2 * a + 1)] + 1) * 0.25 - 1.;
        const double e = std::max({lo - p[a], 0., p[a] - hi});
        s += e * e;
    }
    return std::sqrt(s);
}

/// The cells of a result carrying `tag`, each as its corners' positions in sorted order: a cell's
/// identity across two runs that number the vertices differently.
using CellCorners = std::array<std::array<double, 3>, 4>;
std::set<CellCorners> cells_tagged(const MeshData& m, const std::string& tag)
{
    const auto& block = m.cells.at(CellType::Tetrahedron);
    const auto& tags = block.attributes.at("tags");
    const auto it = std::find(tags.labels.begin(), tags.labels.end(), tag);
    REQUIRE(it != tags.labels.end());
    const Eigen::Index col = Eigen::Index(it - tags.labels.begin());
    const auto member = tags.integers();
    std::set<CellCorners> out;
    for (Eigen::Index r = 0; r < block.connectivity.rows(); ++r) {
        if (member(r, col) == 0) continue;
        CellCorners c;
        for (int k = 0; k < 4; ++k) {
            const auto p = m.V.row(block.connectivity(r, k));
            c[size_t(k)] = {{p(0), p(1), p(2)}};
        }
        std::sort(c.begin(), c.end());
        out.insert(c);
    }
    return out;
}

/// One construction-only run with these offsets.
MeshData construct_offsets(const MeshData& m, const nlohmann::json& offsets)
{
    return components::topological_offset::topological_offset(
               {{"input", "m"},
                {"offsets", offsets},
                {"label_growth", false}, // the march alone (growth is on by default)
                {"optimize_offset", false},
                {"num_threads", 1}},
               {{"m", m}})
        .first.at("mesh");
}
} // namespace

TEST_CASE("several-offsets-as-alone", "[offset][3d]")
{
    // Three bodies, each two cubes from the next, offset in one march: each entry's band is the
    // one a run of that entry alone makes -- the same cells at the same positions -- and takes its
    // own output tags. Each entry decides its fallback itself (marching_tets()): every outer end is
    // a grid edge (0.25) or more from its body, so a at 0.1 and c at 0.2 are traced to, and b at
    // 0.3 falls back to half of 0.25. Before 2026-11 the union "a | b | c" was one input under one
    // maximum marchable distance, one target and one set of output tags.
    const std::vector<std::pair<std::string, std::array<int, 6>>> boxes = {
        {"a", {{1, 2, 1, 2, 1, 2}}},
        {"b", {{5, 6, 1, 2, 1, 2}}},
        {"c", {{1, 2, 5, 6, 5, 6}}}};
    const MeshData m = box_grid(boxes);
    const std::vector<double> D = {0.1, 0.3, 0.2};
    nlohmann::json all = nlohmann::json::array();
    for (size_t k = 0; k < boxes.size(); ++k) {
        all.push_back(
            {{"selection", boxes[k].first},
             {"output_tags", {boxes[k].first + "_band"}},
             {"target_distance", D[k]}});
    }
    const MeshData joint = construct_offsets(m, all);
    for (size_t k = 0; k < boxes.size(); ++k) {
        const std::string band = boxes[k].first + "_band";
        INFO("offsets[" << k << "] " << boxes[k].first << " at " << D[k]);
        const auto cells = cells_tagged(joint, band);
        CHECK(!cells.empty());
        CHECK(cells == cells_tagged(construct_offsets(m, nlohmann::json::array({all[k]})), band));
        const double traced = D[k] < 0.25 ? D[k] : 0.125;
        size_t n_outer = 0;
        for (const CellCorners& c : cells) {
            for (const auto& q : c) {
                const double d = box_distance(Vector3d(q[0], q[1], q[2]), boxes[k].second);
                if (d == 0.) continue; // on the body
                ++n_outer;
                CHECK(std::abs(d - traced) <= 0.01 * traced);
            }
        }
        CHECK(n_outer > 0);
    }
    // The comparison tells positions apart: a alone at c's distance is not a's band.
    nlohmann::json a_at_c = all[0];
    a_at_c["target_distance"] = D[2];
    CHECK(
        cells_tagged(joint, "a_band") !=
        cells_tagged(construct_offsets(m, nlohmann::json::array({a_at_c})), "a_band"));
}

namespace {
/// A run of Growth (EXPERIMENTAL_t_ops_grow) through the driver: tau a hundredth of the first
/// entry's distance, l twice that, max_tol off.
MeshData grow_offsets(const MeshData& m, const nlohmann::json& offsets, const nlohmann::json& keys)
{
    const double tau = 0.01 * offsets[0].at("target_distance").get<double>();
    nlohmann::json j = {
        {"input", "m"},
        {"offsets", offsets},
        {"EXPERIMENTAL_t_ops_grow", true},
        {"EXPERIMENTAL_t_ops_grow_tau", tau},
        {"EXPERIMENTAL_t_ops_grow_max_tol", 1e6},
        {"EXPERIMENTAL_t_ops_growth_termination_len", 2 * tau},
        {"max_rounds", 2},
        {"num_threads", 0}};
    for (const auto& [key, value] : keys.items()) j[key] = value;
    const auto res = components::topological_offset::topological_offset(j, {{"m", m}});
    CHECK(res.second.at("loop_turns") >= 1);
    return res.first.at("mesh");
}

/// Growth with several entries of offsets: `mesh` makes the grid with the box a and b on its right,
/// away from it, touching it, or touching it and deep; `cells` reads a tag's cells of a result;
/// `nearer` whether a cell's centroid is nearer to a than to such a b, or as near.
template <class Mesh, class Cells, class Nearer>
void check_growth_several_offsets(const Mesh& mesh, const Cells& cells, const Nearer& nearer)
{
    const auto entry = [](const std::string& selection, const std::string& tag) {
        return nlohmann::json{
            {"selection", selection},
            {"output_tags", {tag}},
            {"target_distance", 0.1}};
    };
    const auto one = [](const nlohmann::json& x) { return nlohmann::json::array({x}); };
    const auto with = [](auto x, const auto& y) {
        x.insert(y.begin(), y.end());
        return x;
    };
    const nlohmann::json both = nlohmann::json::array({entry("a", "a_new"), entry("b", "b_new")});
    // Two entries make the offset that one of both inputs makes, and each cell of it has the tag of
    // the entry whose input is nearer: apart, that of its part, and where they touch too.
    for (const std::string& b : {"apart", "touching"}) {
        INFO("b " << b);
        const MeshData two = grow_offsets(mesh(b), both, {});
        const auto of_a = cells(two, "a_new"), of_b = cells(two, "b_new");
        CHECK(!of_a.empty());
        CHECK(!of_b.empty());
        CHECK(of_a.size() + of_b.size() == with(of_a, of_b).size());
        CHECK(
            with(of_a, of_b) ==
            cells(grow_offsets(mesh(b), one(entry("a | b", "new")), {}), "new"));
        for (const auto& c : of_a) CHECK(nearer(c, b));
        for (const auto& c : of_b) CHECK(!nearer(c, b));
    }
    // The output tags take the place of the bodies' as in the march's offset: "ambient" carves b,
    // and a tag that the input has already changes no other cell and no name of a feature.
    const MeshData m = mesh("deep");
    const auto run = [&](const std::string& tag, const nlohmann::json& keys) {
        return grow_offsets(m, one(entry("a", tag)), keys);
    };
    const auto forbid_b = [](const std::string& tag) {
        return nlohmann::json{
            {"EXPERIMENTAL_t_ops_allow_contact",
             nlohmann::json::array({nlohmann::json::array({tag, "region b", "forbid"})})}};
    };
    const MeshData fresh = run("new", {}), carved = run("ambient", {});
    // the volume (area) of b, up to the same factor
    const auto size_of_b = [&](const MeshData& x) {
        double size = 0;
        for (const auto& c : cells(x, "b")) {
            Eigen::MatrixXd M(c[0].size(), c[0].size());
            for (Eigen::Index i = 0; i < M.rows(); ++i)
                for (Eigen::Index k = 0; k < M.cols(); ++k) M(i, k) = c[k + 1][i] - c[0][i];
            size += std::abs(M.determinant());
        }
        return size;
    };
    CHECK(size_of_b(fresh) < size_of_b(run("new", forbid_b("new"))));
    CHECK(cells(carved, "b") == cells(fresh, "b"));
    CHECK(cells(carved, "ambient") == with(cells(fresh, "ambient"), cells(fresh, "new")));
    const MeshData beside = run("new", forbid_b("new")), joined = run("b", forbid_b("b"));
    CHECK(cells(joined, "b") == with(cells(beside, "b"), cells(beside, "new")));
    CHECK(cells(joined, "ambient") == cells(beside, "ambient"));

    // What Growth does not read, or reads for the whole run, is refused with what to write.
    const auto refused =
        [&](const nlohmann::json& offsets, const nlohmann::json& keys, const std::string& what) {
            CHECK_THROWS_WITH(
                grow_offsets(mesh("apart"), offsets, keys),
                Catch::Matchers::ContainsSubstring(what));
        };
    nlohmann::json x = both;
    x[1]["direction"] = "in";
    refused(x, {}, "offsets[1] has a direction");
    x = both;
    x[1]["target_distance"] = 0.2;
    refused(x, {}, "offsets[0] and offsets[1] have different distances");
    refused(both, {{"protected_tags", "b"}}, "protected_tags ('b') is not read");
    const auto contact = [](const nlohmann::json& pairs) {
        return nlohmann::json{{"EXPERIMENTAL_t_ops_allow_contact", pairs}};
    };
    refused(
        both,
        contact({{"a_new", "region b", "forbid"}, {"b_new", "region a", "forbid"}}),
        "only one of offsets[0] and offsets[1] forbids: region a ; region b");
    const auto itself = [](const std::string& t) { return nlohmann::json::array({t, t}); };
    refused(
        both,
        contact(nlohmann::json::array({itself("a_new"), itself("b_new")})),
        "whether offsets may touch");
}
} // namespace

namespace {
/// The settings of Growth that have a default: `mesh` holds the box a, `cells` reads a tag's cells.
template <class Cells>
void check_growth_settings(const MeshData& mesh, const Cells& cells)
{
    const auto run = [&](const nlohmann::json& keys) {
        const nlohmann::json a = {
            {"selection", "a"},
            {"output_tags", {"new"}},
            {"target_distance", 0.1}};
        return cells(grow_offsets(mesh, nlohmann::json::array({a}), keys), "new");
    };
    // tau has to be given: 0 is its default, and the distance is 0.1.
    const double inf = std::numeric_limits<double>::infinity();
    for (const double x : {0., -0.001, 0.1, inf, std::numeric_limits<double>::quiet_NaN()}) {
        INFO("tau " << x);
        CHECK_THROWS_WITH(
            run({{"EXPERIMENTAL_t_ops_grow_tau", x}}),
            Catch::Matchers::ContainsSubstring("needs 0 < EXPERIMENTAL_t_ops_grow_tau"));
    }
    for (const double x : {0., -1., 1e-300}) {
        INFO("length_rel " << x);
        CHECK_THROWS_WITH(
            run({{"length_rel", x}}),
            Catch::Matchers::ContainsSubstring("needs a target length > 0"));
    }
    CHECK_THROWS_WITH(
        run({{"num_threads", -1}}),
        Catch::Matchers::ContainsSubstring("needs num_threads >= 0"));
    // max_tol is 10 tau, a tenth of the distance here.
    const auto max_tol = [&](const double x) {
        return run({{"EXPERIMENTAL_t_ops_grow_max_tol", x}});
    };
    CHECK(max_tol(-1) == max_tol(0.01));
    CHECK(max_tol(-1) != max_tol(1e6));
    // The bound on the envelope is Growth's own: front_conv, 0.01 here, is not read.
    CHECK_NOTHROW(run({{"envelope_size", 0.02}}));
    // No cell is as good as this stop energy asks. Without the remeshing the offset is still the
    // one that grows from the input, as in a run that ends before its first remeshing.
    const auto remeshed = [&](const bool x) {
        return run({{"stop_energy", 0.1}, {"remeshing_during_optim", x}});
    };
    CHECK(remeshed(false) == run({{"stop_energy", 1e30}}));
    CHECK(remeshed(false) != remeshed(true));
}

/// A body with a well, open upwards, that is narrower above its lowest layer. Two rows of vertices
/// around its axis, 0.5 apart, are 1 from the walls and the floor in the lower part and 0.65 from the
/// walls above it. `axis_p` gets such a vertex of the upper part.
MeshData body_with_well(const int dim, Eigen::VectorXd& axis_p)
{
    // The coordinates across the well, in the lower and in the upper part, and along it.
    const std::vector<double> low = {-9, -1, 0, 1, 1.5, 2.5, 3.5, 11.5},
                              up = {-9, -1, 0.35, 1, 1.5, 2.15, 3.5, 11.5},
                              along = {-9, -2, -1, 0, 0.5, 1, 1.5, 9};
    const int n = int(low.size());
    const auto number = [&](const std::vector<int>& at) {
        int v = 0;
        for (const int i : at) v = n * v + i;
        return v;
    };
    // The grid points; the last coordinate is along the well.
    std::vector<std::vector<int>> grid{{}};
    for (int k = 0; k < dim; ++k) {
        std::vector<std::vector<int>> next;
        for (const auto& at : grid)
            for (int i = 0; i < n; ++i) {
                next.push_back(at);
                next.back().push_back(i);
            }
        grid = next;
    }
    Eigen::MatrixXd V(grid.size(), dim);
    std::vector<std::vector<int>> cells;
    std::vector<bool> in_body;
    for (const auto& at : grid) {
        for (int k = 0; k + 1 < dim; ++k)
            V(number(at), k) = (at[dim - 1] < 5 ? low : up)[size_t(at[k])];
        V(number(at), dim - 1) = along[size_t(at[dim - 1])];
        if (std::any_of(at.begin(), at.end(), [&](const int i) { return i == n - 1; })) continue;
        const auto between = [&](const int k, const int a, const int b) {
            return a <= at[k] && at[k] < b;
        };
        bool body = between(dim - 1, 1, 6), well = !between(dim - 1, 1, 2);
        for (int k = 0; k + 1 < dim; ++k) {
            body = body && between(k, 1, 6);
            well = well && between(k, 2, 5);
        }
        // The simplices of the grid cell: one for each order of the axes.
        std::vector<int> order(dim);
        std::iota(order.begin(), order.end(), 0);
        do {
            std::vector<int> x = at, cell{number(x)};
            for (const int k : order) {
                ++x[k];
                cell.push_back(number(x));
            }
            cells.push_back(cell);
            in_body.push_back(body && !well);
        } while (std::next_permutation(order.begin(), order.end()));
    }
    std::vector<int> p(dim, 3);
    p.back() = 5;
    axis_p = V.row(number(p)).transpose();
    Eigen::MatrixXi C(cells.size(), dim + 1);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(cells.size(), 2);
    for (size_t i = 0; i < cells.size(); ++i) {
        std::vector<int>& x = cells[i];
        Eigen::MatrixXd M(dim, dim);
        for (int k = 0; k < dim; ++k) M.col(k) = (V.row(x[k + 1]) - V.row(x[0])).transpose();
        if (M.determinant() < 0) std::swap(x[0], x[1]);
        for (int k = 0; k <= dim; ++k) C(i, k) = x[k];
        tags(i, in_body[i] ? 0 : 1) = 1;
    }
    const CellType type = dim == 2 ? CellType::Triangle : CellType::Tetrahedron;
    MeshData m = io::geometry_data(V, C, type);
    m.cells.at(type).attributes["tags"] = {tags, std::vector<std::string>{"a", "ambient"}};
    return m;
}

/// The Euler characteristic of the union of these cells, each given by its corners.
template <class CellSet>
int euler_characteristic(const CellSet& cells)
{
    std::set<std::vector<std::decay_t<decltype((*cells.begin())[0])>>> faces;
    for (const auto& c : cells)
        for (size_t subset = 1; subset < size_t(1) << c.size(); ++subset) {
            typename decltype(faces)::value_type f;
            for (size_t k = 0; k < c.size(); ++k)
                if (subset >> k & 1) f.push_back(c[k]);
            faces.insert(f);
        }
    int x = 0;
    for (const auto& f : faces) x += f.size() % 2 ? 1 : -1;
    return x;
}

/// The offset grows from the walls and the floor of the well up to its axis, where a gap one cell wide
/// is left between two parts of it. Every cell of the gap touches both, and l is so large that no gap
/// cut is due. Only at the bottom, where the two parts meet, can the offset enter the gap, and the
/// cells there have all their vertices on the level set. Without partial_takes() the vertices above them
/// stay off it, axis_p among them.
template <class Cells>
void check_growth_partial_takes(const int dim, const Cells& cells)
{
    Eigen::VectorXd axis_p;
    const MeshData m = body_with_well(dim, axis_p);
    const MeshData out = grow_offsets(
        m,
        nlohmann::json::array(
            {{{"selection", "a"}, {"output_tags", {"new"}}, {"target_distance", 1.}}}),
        {{"EXPERIMENTAL_t_ops_grow_tau", 0.25},
         {"EXPERIMENTAL_t_ops_growth_termination_len", 100.},
         {"remeshing_during_optim", false},
         {"max_rounds", 20}});
    auto all = cells(out, "a");
    CHECK(euler_characteristic(all) == 1);
    const auto in_new = cells(out, "new");
    all.insert(in_new.begin(), in_new.end());
    CHECK(euler_characteristic(all) == 1);
    const auto with_p = [&](const auto& cs) {
        return std::count_if(cs.begin(), cs.end(), [&](const auto& c) {
            return std::any_of(c.begin(), c.end(), [&](const auto& x) {
                return std::equal(x.begin(), x.end(), axis_p.data());
            });
        });
    };
    CHECK(with_p(in_new) > 0);
    CHECK(with_p(cells(out, "ambient")) == 0);
}

} // namespace

TEST_CASE("growth-partial-takes", "[offset][3d][growth]")
{
    check_growth_partial_takes(3, cells_tagged);
}

TEST_CASE("growth-smallest-size", "[offset][growth]")
{
    // The stall refinement reaches Growth's smallest target length l, however long the target
    // length of the mesh is: 0.001 of that one was above l here, and the sizing stopped there.
    const double l = 1e-5;
    const Eigen::MatrixXd V{{0., 0., 0.}, {1., 1., 1.}};
    const auto params = [&](nlohmann::json j) {
        j["offsets"] = nlohmann::json::array(
            {{{"selection", "tag_0"}, {"output_tags", {"offset"}}, {"target_distance", 0.1}}});
        j["EXPERIMENTAL_t_ops_grow_tau"] = 1e-3;
        j["EXPERIMENTAL_t_ops_growth_termination_len"] = l;
        return construction_params(j, V);
    };
    const Parameters growth = params({{"EXPERIMENTAL_t_ops_grow", true}});
    REQUIRE(l < 1e-3 * growth.l);
    CHECK(growth.stuck_refine_floor() == l / growth.l);
    // not without Growth, nor where the config gives the floor
    CHECK(params({{"EXPERIMENTAL_t_ops_grow", false}}).stuck_refine_floor() == 1e-3);
    CHECK(
        params({{"EXPERIMENTAL_t_ops_grow", true}, {"stuck_refine_min_scalar", 0.01}})
            .stuck_refine_floor() == 0.01);
}

TEST_CASE("growth-stop-energy", "[offset][growth]")
{
    // Growth asks for no quality unless the config does; the old loop asks for 100.
    const Eigen::MatrixXd V{{0., 0., 0.}, {1., 1., 1.}};
    const auto stop_energy = [&](nlohmann::json j) {
        j["offsets"] = nlohmann::json::array(
            {{{"selection", "tag_0"}, {"output_tags", {"offset"}}, {"target_distance", 0.1}}});
        j["EXPERIMENTAL_t_ops_grow_tau"] = 1e-3;
        j["EXPERIMENTAL_t_ops_growth_termination_len"] = 1e-3;
        return construction_params(j, V).stop_energy;
    };
    CHECK(stop_energy({{"EXPERIMENTAL_t_ops_grow", true}}) == 1e30);
    CHECK(stop_energy({{"EXPERIMENTAL_t_ops_grow", false}}) == 100.);
    CHECK(stop_energy({{"EXPERIMENTAL_t_ops_grow", true}, {"stop_energy", 100}}) == 100.);
}

TEST_CASE("growth-front-beside-a-forbidden-body", "[offset][3d][growth]" + release_only)
{
    // The offset of a grows along the forbidden body b that a touches. The remeshing leaves two
    // front vertices on b inside the level set; Growth took the tets of b behind them for a gap
    // that the offset cannot fill, never tried them, and the run ended as converged with them 7 tau
    // inside.
    const std::array<int, 6> a = {{3, 3, 3, 3, 3, 3}};
    const double d = 0.15, tau = 0.01 * d;
    const MeshData out = grow_offsets(
        box_grid({{"a", a}, {"b", {{4, 5, 2, 4, 2, 4}}}}),
        nlohmann::json::array(
            {{{"selection", "a"}, {"output_tags", {"new"}}, {"target_distance", d}}}),
        {{"EXPERIMENTAL_t_ops_allow_contact",
          nlohmann::json::array({nlohmann::json::array({"new", "region b", "forbid"})})},
         {"EXPERIMENTAL_t_ops_grow_max_tol", 3 * tau},
         {"stop_energy", 30},
         {"max_rounds", 3}});
    std::set<std::array<double, 3>> of_new, free;
    for (const CellCorners& c : cells_tagged(out, "new")) of_new.insert(c.begin(), c.end());
    for (const CellCorners& c : cells_tagged(out, "ambient")) free.insert(c.begin(), c.end());
    size_t n = 0;
    for (const auto& p : of_new) {
        if (!free.count(p)) continue;
        ++n;
        CHECK(std::abs(box_distance(Vector3d(p[0], p[1], p[2]), a) - d) <= 1.001 * tau);
    }
    CHECK(n > 0);
}

TEST_CASE("growth-settings", "[offset][3d][growth]" + release_only)
{
    check_growth_settings(box_grid({{"a", {{2, 4, 2, 4, 2, 4}}}}), cells_tagged);
}

TEST_CASE("growth-cuts-two-front-edges", "[offset][3d][growth]" + release_only)
{
    // Two front edges leave one vertex almost in line, 1 tau apart at their middles, where both are
    // 14.6 tau inside the level set, with a front vertex beside the middle of each. The max_tol cut
    // of either alone folds the front at the other, so one trial makes both cuts. It does not free
    // every such pair: with the vertices beside them at 0.04 instead of 0.06 a fold is left at an
    // edge that the trial itself made, which it does not cut, and only the remeshing goes on there.
    const double r = 0.01, distance = 0.1, max_tol = 0.01;
    const auto d = [&](const Vector3d& p) {
        return (p.cwiseAbs().array() - r).max(0.).matrix().norm();
    };
    // One triangulation of the surface of [-1, 1]^3: the corners, on top the vertex 8, the other
    // ends 9 and 10 and the two beside the edges, and the middles of the other sides.
    Eigen::Matrix<double, 18, 3, Eigen::RowMajor> P;
    P << -1, -1, -1, 1, -1, -1, -1, 1, -1, 1, 1, -1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, -0.65,
        0, 1, 0.65, -0.01, 1, 0.65, 0.01, 1, 0, 0.06, 1, 0, -0.06, 1, 0, 0, -1, -1, 0, 0, 1, 0, 0,
        0, -1, 0, 0, 1, 0;
    Eigen::Matrix<int, 32, 3, Eigen::RowMajor> F;
    F << 8, 9, 10, 8, 10, 11, 8, 12, 9, 8, 11, 6, 11, 7, 6, 11, 10, 7, 8, 4, 12, 12, 4, 5, 12, 5, 9,
        8, 6, 4, 9, 10, 5, 10, 5, 7, 13, 0, 2, 13, 2, 3, 13, 3, 1, 13, 1, 0, 14, 0, 4, 14, 4, 6, 14,
        6, 2, 14, 2, 0, 15, 1, 3, 15, 3, 7, 15, 7, 5, 15, 5, 1, 16, 0, 1, 16, 1, 5, 16, 5, 4, 16, 4,
        0, 17, 2, 6, 17, 6, 7, 17, 7, 3, 17, 3, 2;
    // The body is [-r, r]^3, a cone over it; around it two layers of cells, to the same
    // triangulation with its vertices on the level set and from there to the box.
    const int n = int(P.rows());
    Eigen::MatrixXd V = Eigen::MatrixXd::Zero(1 + 3 * n, 3);
    for (int i = 0; i < n; ++i) {
        double in = 0., out = 1.;
        for (int k = 0; k < 60; ++k) {
            const double t = (in + out) / 2.;
            (d(t * P.row(i).transpose()) < distance ? in : out) = t;
        }
        V.row(1 + i) = r * P.row(i);
        V.row(1 + n + i) = out * P.row(i);
        V.row(1 + 2 * n + i) = P.row(i);
    }
    Eigen::MatrixXi T(7 * F.rows(), 4);
    for (Eigen::Index i = 0; i < F.rows(); ++i) {
        std::array<int, 3> f = {{F(i, 0) + 1, F(i, 1) + 1, F(i, 2) + 1}};
        std::sort(f.begin(), f.end());
        T.row(i) << 0, f[0], f[1], f[2];
        for (const int k : {0, 1}) {
            const int in = k * n, out = in + n;
            const Eigen::Index at = F.rows() + 6 * i + 3 * k;
            T.row(at) << in + f[0], in + f[1], in + f[2], out + f[2];
            T.row(at + 1) << in + f[0], in + f[1], out + f[1], out + f[2];
            T.row(at + 2) << in + f[0], out + f[0], out + f[1], out + f[2];
        }
    }
    for (Eigen::Index i = 0; i < T.rows(); ++i) {
        Eigen::Matrix3d e;
        for (int k = 0; k < 3; ++k) e.row(k) = V.row(T(i, k + 1)) - V.row(T(i, 0));
        if (e.determinant() < 0) std::swap(T(i, 2), T(i, 3));
    }
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(T.rows(), 2);
    tags.col(0).head(F.rows()).setOnes();
    tags.col(1).tail(T.rows() - F.rows()).setOnes();
    MeshData m = io::geometry_data(V, T, CellType::Tetrahedron);
    m.cells.at(CellType::Tetrahedron).attributes["tags"] = {
        tags,
        std::vector<std::string>{"a", "ambient"}};

    const MeshData grown = grow_offsets(
        m,
        nlohmann::json::array(
            {{{"selection", "a"}, {"output_tags", {"new"}}, {"target_distance", distance}}}),
        {{"EXPERIMENTAL_t_ops_grow_max_tol", max_tol},
         {"remeshing_during_optim", false},
         {"max_rounds", 1}});
    // The front: the faces of one cell of the offset that are not on the body.
    std::map<std::array<std::array<double, 3>, 3>, int> cells_at;
    for (const CellCorners& c : cells_tagged(grown, "new"))
        for (size_t i = 0; i < 4; ++i)
            ++cells_at[{{c[i == 0 ? 1 : 0], c[i < 2 ? 2 : 1], c[i < 3 ? 3 : 2]}}];
    size_t n_front = 0;
    for (const auto& [f, count] : cells_at) {
        const auto x = [&f = f](const size_t i) { return Vector3d(f[i][0], f[i][1], f[i][2]); };
        if (count != 1 || d((x(0) + x(1) + x(2)) / 3.) < 1e-12) continue;
        ++n_front;
        for (size_t i = 0; i < 3; ++i) CHECK(d((x(i) + x((i + 1) % 3)) / 2.) >= distance - max_tol);
    }
    CHECK(n_front > 0);
}

TEST_CASE("growth-several-offsets", "[offset][3d][growth]" + release_only)
{
    const std::array<int, 6> a = {{1, 2, 3, 4, 3, 4}};
    const std::map<std::string, std::array<int, 6>> b = {
        {"apart", {{5, 6, 3, 4, 3, 4}}},
        {"touching", {{3, 4, 3, 4, 3, 4}}},
        {"deep", {{3, 6, 2, 5, 2, 5}}}};
    check_growth_several_offsets(
        [&](const std::string& where) { return box_grid({{"a", a}, {"b", b.at(where)}}); },
        cells_tagged,
        [&](const CellCorners& c, const std::string& where) {
            Vector3d x = Vector3d::Zero();
            for (const auto& q : c) x += Vector3d(q[0], q[1], q[2]) / 4.;
            return box_distance(x, a) <= box_distance(x, b.at(where));
        });
}

TEST_CASE("several-offsets-touch", "[offset][3d]")
{
    // Entries that share cells are refused (label_input_complex()); b's cubes next to a's share
    // only their vertices, and the two touch (offset-direction-permissible-pairs; refused until
    // 2026-12-03). One cube apart, a's and b's vertices are joined by grid edges; the simplicial
    // embedding splits them, and the two bands come out apart -- no vertex in both -- each within
    // half of such an edge (0.125, from the half-edge midpoint 0.125 from both), so a target of 0.1
    // is still traced to.
    const auto run = [](const std::array<int, 6>& b) {
        return construct_offsets(
            box_grid({{"a", {{1, 2, 1, 2, 1, 2}}}, {"b", b}}),
            nlohmann::json::array(
                {{{"selection", "a"}, {"output_tags", {"a_band"}}, {"target_distance", 0.1}},
                 {{"selection", "b"}, {"output_tags", {"b_band"}}, {"target_distance", 0.1}}}));
    };
    REQUIRE_NOTHROW(run({{3, 4, 1, 2, 1, 2}}));
    const std::array<int, 6> b = {{4, 5, 1, 2, 1, 2}};
    MeshData out;
    REQUIRE_NOTHROW(out = run(b));
    std::set<std::array<double, 3>> corners_a;
    for (const CellCorners& c : cells_tagged(out, "a_band")) corners_a.insert(c.begin(), c.end());
    size_t n_b = 0;
    for (const CellCorners& c : cells_tagged(out, "b_band")) {
        ++n_b;
        for (const auto& q : c) {
            CHECK(corners_a.count(q) == 0);
            const double d = box_distance(Vector3d(q[0], q[1], q[2]), b);
            if (d > 0.) CHECK(std::abs(d - 0.1) <= 0.01 * 0.1);
        }
    }
    CHECK(!corners_a.empty());
    CHECK(n_b > 0);
}

namespace {
/// The signed distance from p to the boundary of box_grid()'s box r: positive inside the box (its
/// distance to the nearest face), minus the distance to the box outside it.
double box_signed_distance(const Vector3d& p, const std::array<int, 6>& r)
{
    const double out = box_distance(p, r);
    if (out > 0.) return -out;
    double in = std::numeric_limits<double>::infinity();
    for (int a = 0; a < 3; ++a) {
        const double lo = r[size_t(2 * a)] * 0.25 - 1., hi = (r[size_t(2 * a + 1)] + 1) * 0.25 - 1.;
        in = std::min({in, p[a] - lo, hi - p[a]});
    }
    return in;
}

/// The band cells of `tag` in a result, sorted by side of box r: entirely inside (every corner in
/// the box), entirely outside (no corner strictly inside), and every corner off the boundary
/// within 1% of `traced` from it.
struct BandSides
{
    size_t inside = 0, outside = 0, corners_off = 0;
    bool corners_traced = true;
};
BandSides band_sides(
    const MeshData& out,
    const std::string& tag,
    const std::array<int, 6>& r,
    const double traced)
{
    BandSides s;
    for (const CellCorners& c : cells_tagged(out, tag)) {
        bool all_in = true, any_strictly_in = false;
        for (const auto& q : c) {
            const double d = box_signed_distance(Vector3d(q[0], q[1], q[2]), r);
            all_in = all_in && d >= 0.;
            any_strictly_in = any_strictly_in || d > 0.;
            if (d == 0.) continue; // on the boundary
            ++s.corners_off;
            s.corners_traced = s.corners_traced && std::abs(std::abs(d) - traced) <= 0.01 * traced;
        }
        if (all_in) ++s.inside;
        if (!any_strictly_in) ++s.outside;
    }
    return s;
}
} // namespace

TEST_CASE("offset-direction-in-out-both", "[offset][3d]")
{
    // One box, each direction (the spec's direction, since 2026-11; before, the run-wide offset_in
    // and offset_out). out: every band cell outside the box, in: inside it, from its boundary,
    // both: on either side; every new corner at the traced distance, 0.1 here (below the grid
    // edge 0.25, so traced to).
    const std::array<int, 6> a = {{2, 5, 2, 5, 2, 5}};
    const MeshData m = box_grid({{"a", a}});
    const auto run = [&](const std::string& direction) {
        return construct_offsets(
            m,
            nlohmann::json::array(
                {{{"selection", "a"},
                  {"direction", direction},
                  {"output_tags", {"band"}},
                  {"target_distance", 0.1}}}));
    };
    const BandSides out = band_sides(run("out"), "band", a, 0.1);
    const BandSides in = band_sides(run("in"), "band", a, 0.1);
    const BandSides both = band_sides(run("both"), "band", a, 0.1);
    CHECK(out.outside > 0);
    CHECK(out.inside == 0);
    CHECK(in.inside > 0);
    CHECK(in.outside == 0);
    CHECK(both.inside > 0);
    CHECK(both.outside > 0);
    for (const BandSides& s : {out, in, both}) {
        CHECK(s.corners_off > 0);
        CHECK(s.corners_traced);
    }
    // The default is out.
    const MeshData dflt = construct_offsets(
        m,
        nlohmann::json::array(
            {{{"selection", "a"}, {"output_tags", {"band"}}, {"target_distance", 0.1}}}));
    CHECK(cells_tagged(dflt, "band") == cells_tagged(run("out"), "band"));
}

TEST_CASE("offset-direction-several-in", "[offset][3d]")
{
    // Two inward offsets of separate bodies, and an inward one beside an outward one, each as
    // alone. Until 2026-11 an inward offset's complex was every cell outside its body, so two of
    // them always shared vertices and were refused.
    const std::array<int, 6> a = {{1, 2, 1, 2, 1, 2}}, b = {{5, 6, 1, 2, 1, 2}};
    const MeshData m = box_grid({{"a", a}, {"b", b}});
    for (const std::string b_direction : {"in", "out"}) {
        INFO("b " << b_direction);
        const nlohmann::json ea = {
            {"selection", "a"},
            {"direction", "in"},
            {"output_tags", {"a_band"}},
            {"target_distance", 0.1}};
        const nlohmann::json eb = {
            {"selection", "b"},
            {"direction", b_direction},
            {"output_tags", {"b_band"}},
            {"target_distance", 0.1}};
        MeshData joint;
        REQUIRE_NOTHROW(joint = construct_offsets(m, nlohmann::json::array({ea, eb})));
        CHECK(
            cells_tagged(joint, "a_band") ==
            cells_tagged(construct_offsets(m, nlohmann::json::array({ea})), "a_band"));
        CHECK(
            cells_tagged(joint, "b_band") ==
            cells_tagged(construct_offsets(m, nlohmann::json::array({eb})), "b_band"));
        const BandSides sa = band_sides(joint, "a_band", a, 0.1);
        CHECK(sa.inside > 0);
        CHECK(sa.outside == 0);
        const BandSides sb = band_sides(joint, "b_band", b, 0.1);
        CHECK((b_direction == "in" ? sb.inside : sb.outside) > 0);
        CHECK((b_direction == "in" ? sb.outside : sb.inside) == 0);
    }
}

TEST_CASE("offset-direction-permissible-pairs", "[offset][3d]")
{
    // Two selections may share no cell.
    const MeshData m = box_grid({{"a", {{1, 2, 1, 2, 1, 2}}}, {"b", {{3, 4, 1, 2, 1, 2}}}});
    const auto run = [&](const std::string& sa,
                         const std::string& da,
                         const std::string& sb,
                         const std::string& db) {
        return construct_offsets(
            m,
            nlohmann::json::array(
                {{{"selection", sa},
                  {"direction", da},
                  {"output_tags", {"a_band"}},
                  {"target_distance", 0.1}},
                 {{"selection", sb},
                  {"direction", db},
                  {"output_tags", {"b_band"}},
                  {"target_distance", 0.1}}}));
    };
    using Catch::Matchers::ContainsSubstring;
    REQUIRE_THROWS_WITH(run("a", "out", "a | b", "out"), ContainsSubstring("share no cell"));
    REQUIRE_NOTHROW(run("a", "in", "b", "in"));
    // An inward offset with no cells -- the faces between a and b -- is dropped before the check,
    // so it does not touch a.
    MeshData out;
    REQUIRE_NOTHROW(out = run("a & b", "in", "a", "out"));
    CHECK(!cells_tagged(out, "b_band").empty());
    // a and b share the wall x = -0.25: they touch, whatever their directions (2026-12-03; until
    // then refused unless both were in). No band enters the other's cells; an In band stays in
    // its own selection, an Out band out of it.
    const std::array<int, 6> ba = {{1, 2, 1, 2, 1, 2}}, bb = {{3, 4, 1, 2, 1, 2}};
    const auto inside = [](const CellCorners& c, const std::array<int, 6>& r) {
        Vector3d p = Vector3d::Zero();
        for (const auto& q : c) p += Vector3d(q[0], q[1], q[2]) / 4.;
        return box_distance(p, r) == 0.;
    };
    for (const auto& [da, db] : std::vector<std::pair<std::string, std::string>>{
             {"in", "out"},
             {"both", "in"},
             {"out", "out"},
             {"out", "both"}}) {
        INFO("a " << da << ", b " << db);
        REQUIRE_NOTHROW(out = run("a", da, "b", db));
        const auto A = cells_tagged(out, "a_band"), B = cells_tagged(out, "b_band");
        CHECK(!A.empty());
        CHECK(!B.empty());
        for (const CellCorners& c : A) {
            CHECK(!inside(c, bb));
            if (da == "in") CHECK(inside(c, ba));
            if (da == "out") CHECK(!inside(c, ba));
        }
        for (const CellCorners& c : B) {
            CHECK(!inside(c, ba));
            if (db == "in") CHECK(inside(c, bb));
            if (db == "out") CHECK(!inside(c, bb));
        }
        // An In band's front, against the rest of its selection, at 0.1 from all its boundary,
        // the shared wall included (each entry its own copy of the wall).
        const auto in_front =
            [&](const std::string& sel, const std::string& band, const std::array<int, 6>& r) {
                std::set<std::array<double, 3>> rest;
                for (const CellCorners& c : cells_tagged(out, sel)) rest.insert(c.begin(), c.end());
                size_t n = 0;
                for (const CellCorners& c : cells_tagged(out, band)) {
                    for (const auto& q : c) {
                        if (!rest.count(q)) continue;
                        double d = std::numeric_limits<double>::infinity();
                        for (int a = 0; a < 3; ++a)
                            d = std::min(
                                {d,
                                 q[a] - (r[size_t(2 * a)] * 0.25 - 1.),
                                 (r[size_t(2 * a + 1)] + 1) * 0.25 - 1. - q[a]});
                        if (d < 1e-12) continue; // on the boundary
                        ++n;
                        INFO(band << " front corner " << q[0] << " " << q[1] << " " << q[2]);
                        CHECK(std::abs(d - 0.1) <= 0.0101 * 0.1);
                    }
                }
                CHECK(n > 0);
            };
        if (da == "in") in_front("a", "a_band", ba);
        if (db == "in") in_front("b", "b_band", bb);
    }
}

TEST_CASE("offset-report-counts", "[offset][3d]")
{
    // The report's counts on offset-direction-in-optimized's box, one turn: the loop's turns and
    // whether each remesh pass ran. A remesh pass runs only when the max AMIPS is at or over
    // stop_energy: at 1e10 none does; at 20 the pass after growth does (MEASURED: max AMIPS 23.89
    // when it starts, 6.88 after; at the default 100 it does not run). The pass before growth is
    // off by default.
    const std::array<int, 6> a = {{1, 3, 1, 3, 1, 3}};
    for (const double stop : {1e10, 20.}) {
        INFO("stop_energy " << stop);
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array(
                 {{{"selection", "a"},
                   {"direction", "in"},
                   {"output_tags", {"a_band"}},
                   {"target_distance", 0.1}}})},
            {"front_conv_rel", 0.005},
            {"envelope_size_rel", 1e-4},
            {"stop_energy", stop},
            {"max_rounds", 1},
            {"num_threads", 1},
            {"throw_on_nonconvergence", false}};
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(
                j,
                {{"m", box_grid({{"a", a}})}}));
        const nlohmann::json& r = res.second;
        CHECK(r.contains("loop_turns"));
        CHECK(r.at("remesh_pass_before_growth") == false);
        CHECK(r.at("remesh_pass_after_growth") == (stop == 20.));
        CHECK_FALSE(r.contains("remesh_pass_post_optim"));
    }
}

TEST_CASE("offset-report-counts-2d", "[offset][2d]")
{
    // The 2D twin of offset-report-counts: the point p offset to 0.3 on grid_2d(), one turn. The
    // remesh pass after growth runs only when the max AMIPS is at or over stop_energy: at 1e10 it
    // does not; at 2.01 it does. The pass before growth is off by default; nothing reports the
    // removed final pass.
    for (const double stop : {1e10, 2.01}) {
        INFO("stop_energy " << stop);
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
            {"stop_energy", stop},
            {"max_iterations", 3},
            {"max_rounds", 1},
            {"num_threads", 1},
            {"throw_on_nonconvergence", false}};
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(
                j,
                {{"m", grid_2d({{"p", {{4, 4}}}})}}));
        const nlohmann::json& r = res.second;
        CHECK(r.contains("loop_turns"));
        CHECK(r.at("remesh_pass_before_growth") == false);
        CHECK(r.at("remesh_pass_after_growth") == (stop < 10.));
        CHECK_FALSE(r.contains("remesh_pass_post_optim"));
    }
}

TEST_CASE("remesh-pass-widths-2d", "[offset][2d]")
{
    // optimize_construction_pass() in 2D, on the settle fixture at 0.3 (p = (0, 0), the march at
    // its target), 3 iterations: at stop_energy 2.01 it runs, its tube's eps the width it is given
    // -- front_conv, envelope_size (offset_envelope) or half the traced distance -- and every
    // front vertex after it within that eps of the front before; the pass's flags back off. At
    // 1e10 it does not run and leaves the mesh as it was.
    for (const std::string width : {"front_conv", "envelope_size", "half_traced_distance"}) {
        INFO("front envelope " << width);
        Parameters param = settle_params_2d(0.3);
        auto mesh = settle_grid_2d(param);
        mesh->m_offset_params.max_iterations = 3;
        mesh->m_params.stop_energy = 2.01;
        REQUIRE(mesh->m_construction_distance > 0.);
        const double eps = width == "front_conv"      ? mesh->m_offset_params.front_conv
                           : width == "envelope_size" ? mesh->m_offset_params.offset_envelope
                                                      : 0.5 * mesh->m_construction_distance;
        std::vector<std::array<Vector2d, 2>> edges0;
        for (const auto& e : mesh->offset_surface_edges()) {
            edges0.push_back(
                {mesh->m_vertex_attribute[e[0]].m_posf, mesh->m_vertex_attribute[e[1]].m_posf});
        }
        REQUIRE(!edges0.empty());
        REQUIRE(mesh->optimize_construction_pass(width));
        REQUIRE(mesh->m_offset_envelope);
        CHECK(mesh->m_offset_envelope->eps() == Catch::Approx(eps).epsilon(1e-12));
        CHECK(mesh->m_construction_envelope_eps == 0.);
        CHECK_FALSE(mesh->m_freeze_front);
        CHECK_FALSE(mesh->m_final_front_tube);
        CHECK(mesh->m_op_rules == TopoOffsetTriMesh::OpRules::Loop);
        double worst = 0.;
        for (const auto& e : mesh->offset_surface_edges()) {
            for (const size_t v : e) {
                const Vector2d q = mesh->m_vertex_attribute[v].m_posf;
                double d = std::numeric_limits<double>::infinity();
                for (const auto& s0 : edges0) {
                    const Vector2d ab = s0[1] - s0[0];
                    const double t = std::clamp((q - s0[0]).dot(ab) / ab.squaredNorm(), 0., 1.);
                    d = std::min(d, (s0[0] + t * ab - q).norm());
                }
                worst = std::max(worst, d);
            }
        }
        INFO("front vertices at most " << worst << " from the front before, eps " << eps);
        CHECK(worst <= eps * (1. + 1e-9));
    }
    {
        Parameters param = settle_params_2d(0.3);
        auto mesh = settle_grid_2d(param);
        mesh->m_params.stop_energy = 1e10;
        std::vector<Vector2d> before;
        for (const auto& v : mesh->get_vertices())
            before.push_back(mesh->m_vertex_attribute[v.vid(*mesh)].m_posf);
        CHECK_FALSE(mesh->optimize_construction_pass("front_conv"));
        CHECK_FALSE(mesh->m_offset_envelope);
        CHECK(mesh->m_construction_envelope_eps == 0.);
        std::vector<Vector2d> after;
        for (const auto& v : mesh->get_vertices())
            after.push_back(mesh->m_vertex_attribute[v.vid(*mesh)].m_posf);
        CHECK(after == before);
    }
}

TEST_CASE("op-rules-switch-2d", "[offset][2d]")
{
    // The 2D twin of op-rules-switch. m_op_rules: in the loop the engine's AMIPS rules admit
    // everything and the smoother gets the component's energy; under TriWild's rules (every
    // remesh pass) the base's own: for a collapse q <= stop_energy or q <= ring_max, but in Growth
    // q <= ring_max alone; for a swap after < before, no extra energy (the raw AMIPS sum), the
    // base's ring measure, the bare coarsening passes, a face's energy its AMIPS term alone. A
    // remesh pass runs under them: optimize_construction_pass() counts no energy-rule refusal and
    // puts the loop's rules back; the same pass body under the loop's rules counts some (so the
    // check can tell the two apart). The settle fixture at 0.3.
    Parameters param = settle_params_2d(0.3);
    auto mesh = settle_grid_2d(param);
    size_t vid = size_t(-1), band_fid = size_t(-1);
    for (const auto& v : mesh->get_vertices()) {
        if (mesh->m_vertex_attribute[v.vid(*mesh)].m_is_rounded) {
            vid = v.vid(*mesh);
            break;
        }
    }
    for (const auto& f : mesh->get_faces()) {
        const size_t fid = f.fid(*mesh);
        if (mesh->face_is_offset_band(fid) &&
            mesh->tri_energy(fid) != mesh->tri_energy(fid, false)) {
            band_fid = fid;
            break;
        }
    }
    REQUIRE(vid != size_t(-1));
    REQUIRE(band_fid != size_t(-1));
    const std::vector<size_t> ring = mesh->get_one_ring_fids_for_vertex(vid);
    const double stop = mesh->m_params.stop_energy;

    REQUIRE(mesh->m_op_rules == TopoOffsetTriMesh::OpRules::Loop);
    CHECK(mesh->collapse_quality_allowed(vid, vid, 2. * stop, stop));
    CHECK(mesh->swap_quality_allowed(2., 1., false));
    CHECK(mesh->smoothing_extra_energy(vid) != nullptr);
    CHECK_FALSE(mesh->optimization_bare_coarsen_passes());

    mesh->m_op_rules = TopoOffsetTriMesh::OpRules::TriWild;
    CHECK_FALSE(mesh->collapse_quality_allowed(vid, vid, 2. * stop, stop));
    CHECK(mesh->collapse_quality_allowed(vid, vid, 2. * stop, 3. * stop));
    CHECK(mesh->collapse_quality_allowed(vid, vid, stop, 0.));
    mesh->m_offset_params.t_ops_grow = true;
    CHECK_FALSE(mesh->collapse_quality_allowed(vid, vid, stop, 0.));
    CHECK(mesh->collapse_quality_allowed(vid, vid, 2. * stop, 2. * stop));
    mesh->m_offset_params.t_ops_grow = false;
    CHECK_FALSE(mesh->swap_quality_allowed(2., 1., false));
    CHECK_FALSE(mesh->swap_quality_allowed(1., 1., false));
    CHECK(mesh->swap_quality_allowed(1., 2., false));
    CHECK(mesh->smoothing_extra_energy(vid) == nullptr);
    CHECK(mesh->optimization_bare_coarsen_passes());
    CHECK(
        mesh->smoothing_ring_energy(ring, true) ==
        mesh->TriOptimizerMesh::smoothing_ring_energy(ring, true));
    CHECK(mesh->tri_energy(band_fid) == mesh->tri_energy(band_fid, false));
    mesh->m_op_rules = TopoOffsetTriMesh::OpRules::Loop;

    mesh->m_offset_params.max_iterations = 3;
    mesh->m_params.stop_energy = 2.01;
    const int collapse0 = mesh->iter_cnt_collapse_energy_reject.load();
    const int swap0 = mesh->iter_cnt_swap_energy_reject.load();
    REQUIRE(mesh->optimize_construction_pass("front_conv"));
    CHECK(mesh->m_op_rules == TopoOffsetTriMesh::OpRules::Loop);
    CHECK(mesh->iter_cnt_collapse_energy_reject.load() == collapse0);
    CHECK(mesh->iter_cnt_swap_energy_reject.load() == swap0);

    // The pass's body on a fresh fixture under the loop's rules.
    auto loop = settle_grid_2d(param);
    loop->m_params.stop_energy = 2.01;
    const int loop_collapse0 = loop->iter_cnt_collapse_energy_reject.load();
    const int loop_swap0 = loop->iter_cnt_swap_energy_reject.load();
    loop->m_construction_envelope_eps = loop->m_offset_params.front_conv;
    loop->rebuild_offset_envelope();
    loop->m_freeze_front = true;
    loop->m_final_front_tube = true;
    loop->mesh_improvement(3);
    loop->m_final_front_tube = false;
    loop->m_freeze_front = false;
    loop->m_construction_envelope_eps = 0.;
    CHECK(
        loop->iter_cnt_collapse_energy_reject.load() - loop_collapse0 +
            loop->iter_cnt_swap_energy_reject.load() - loop_swap0 >
        0);
}

TEST_CASE("remesh-pass-before-growth-2d", "[offset][2d]")
{
    // remesh_pass_before_growth in 2D, inside label_growth() as in 3D: on the settle fixture the
    // march traced p's front to 0.125, short of its target 0.3, so the pass runs, at stop_energy
    // 2.01; with the traced distance set to the target (a march that reached it) it is not run.
    // Off (the default) it never runs. Under perform_sanity_checks, so the membership check after
    // the pass (check_offset_membership(), which throws on a mismatch) compares the front's flags
    // the operations kept with the labels.
    for (const bool reached : {true, false}) {
        for (const bool on : {true, false}) {
            INFO("reached " << reached << ", remesh_pass_before_growth " << on);
            Parameters param = settle_params_2d(0.3);
            auto mesh = settle_grid_2d(param);
            mesh->m_offset_params.remesh_pass_before_growth = on;
            mesh->m_offset_params.max_iterations = 3;
            mesh->m_params.stop_energy = 2.01;
            mesh->m_params.perform_sanity_checks = true;
            REQUIRE(mesh->m_construction_distances.size() == 1);
            REQUIRE(mesh->m_construction_distances[0] < mesh->offset_target(0));
            if (reached) {
                mesh->m_construction_distances[0] = mesh->offset_target(0);
                mesh->m_construction_distance = mesh->m_construction_distances[0];
            }
            mesh->label_growth();
            CHECK(mesh->m_remesh_pass_before_growth_ran == (on && !reached));
        }
    }
}

TEST_CASE("offset-direction-in-optimized", "[offset][3d]")
{
    // One box inward through the optimization: every band cell stays in the box and every input
    // vertex on its surface. An In entry's complex is its selection's boundary, with no cell
    // beyond it to restore its labels from; close_labels() restores them. MEASURED before
    // (remesh_pass_after_growth on, one turn): 7 input vertices on the box's edges and corner
    // flagged on the front and pulled off it by up to 0.042 (the envelope 0.0035), and 24 band
    // cells outside the box. front_conv_rel 0.005, so that the loop runs its turn: at 0.2 the
    // front passes the exit test at the loop's entry (exit-test-at-entry) and no turn runs; and
    // envelope_size_rel 1e-4, the envelope no wider than that bar (Parameters::init()).
    const std::array<int, 6> a = {{1, 3, 1, 3, 1, 3}};
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets",
         nlohmann::json::array(
             {{{"selection", "a"},
               {"direction", "in"},
               {"output_tags", {"a_band"}},
               {"target_distance", 0.1}}})},
        {"front_conv_rel", 0.005},
        {"envelope_size_rel", 1e-4},
        {"max_rounds", 1},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(j, {{"m", box_grid({{"a", a}})}}));
    REQUIRE(res.second.at("loop_turns") == 1);
    const MeshData& out = res.first.at("mesh");
    const auto cells = cells_tagged(out, "a_band");
    CHECK(!cells.empty());
    for (const CellCorners& c : cells) {
        Vector3d x = Vector3d::Zero();
        for (const auto& q : c) x += Vector3d(q[0], q[1], q[2]) / 4.;
        CHECK(box_signed_distance(x, a) > 0.);
    }
    const auto labels = out.vertex_attributes.at("labels").doubles();
    size_t n_input = 0;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        if (labels(v, 0) != 1.) continue;
        ++n_input;
        CHECK(std::abs(box_signed_distance(out.V.row(v).transpose(), a)) <= 1e-2);
    }
    CHECK(n_input > 0);
}

TEST_CASE("exit-test-at-entry", "[offset][3d]")
{
    // The 3D twin of exit-test-at-entry-2d, through the component: it logs to its own logger, so
    // the test reads the report's loop_turns, not the log. The box inward at 0.1
    // (offset-direction-in-optimized's box) at two bars. MEASURED, after turn 0 (the TetWild pass
    // on the mesh as constructed) every front vertex within 0.00077 of the level set and no fold:
    // 0.039 front_conv at front_conv_rel 0.2, so the front passes the test at the loop's entry
    // and no turn runs; 1.5 front_conv at 0.005, so it fails and the loop runs its one turn
    // (max_rounds 1). envelope_size_rel 1e-4 at both: the envelope no wider than the smaller bar
    // (Parameters::init()). The bar alone differs: MEASURED, the same turn-0 offset energy, max
    // AMIPS and worst front vertex at both.
    const std::array<int, 6> a = {{1, 3, 1, 3, 1, 3}};
    for (const double rel : {0.2, 0.005}) {
        INFO("front_conv_rel " << rel);
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array(
                 {{{"selection", "a"},
                   {"direction", "in"},
                   {"output_tags", {"a_band"}},
                   {"target_distance", 0.1}}})},
            {"front_conv_rel", rel},
            {"envelope_size_rel", 1e-4},
            {"max_rounds", 1},
            {"num_threads", 1},
            {"throw_on_nonconvergence", false}};
        ComponentResult res;
        REQUIRE_NOTHROW(
            res = components::topological_offset::topological_offset(
                j,
                {{"m", box_grid({{"a", a}})}}));
        CHECK(res.second.at("loop_turns") == (rel == 0.2 ? 0 : 1));
        if (rel == 0.2) CHECK(res.second.at("converged") == true);
    }
}

TEST_CASE("offset-direction-touching-in", "[offset][3d]")
{
    // Two bodies that share a face of cubes, both inward, at different distances: each band grows
    // into its own body from all its boundary, the shared one included, and is the band a run of
    // that entry alone makes. The shared faces are in both complexes, each entry's own copy
    // (init_input_complex_bvh()), so each is traced on its own distance and to its own target.
    const std::array<int, 6> a = {{1, 3, 1, 3, 1, 3}}, b = {{4, 6, 1, 3, 1, 3}};
    const MeshData m = box_grid({{"a", a}, {"b", b}});
    const nlohmann::json ea = {
        {"selection", "a"},
        {"direction", "in"},
        {"output_tags", {"a_band"}},
        {"target_distance", 0.1}};
    const nlohmann::json eb = {
        {"selection", "b"},
        {"direction", "in"},
        {"output_tags", {"b_band"}},
        {"target_distance", 0.05}};
    MeshData joint;
    REQUIRE_NOTHROW(joint = construct_offsets(m, nlohmann::json::array({ea, eb})));
    const auto cells_a = cells_tagged(joint, "a_band"), cells_b = cells_tagged(joint, "b_band");
    CHECK(cells_a == cells_tagged(construct_offsets(m, nlohmann::json::array({ea})), "a_band"));
    CHECK(cells_b == cells_tagged(construct_offsets(m, nlohmann::json::array({eb})), "b_band"));
    const BandSides sa = band_sides(joint, "a_band", a, 0.1);
    const BandSides sb = band_sides(joint, "b_band", b, 0.05);
    CHECK(sa.inside > 0);
    CHECK(sa.outside == 0);
    CHECK(sa.corners_traced);
    CHECK(sb.inside > 0);
    CHECK(sb.outside == 0);
    CHECK(sb.corners_traced);
    for (const CellCorners& c : cells_a) CHECK(cells_b.count(c) == 0);
    // Both bands reach the shared face x = 0 (cube index 4 starts there).
    const auto touches_shared_face = [](const std::set<CellCorners>& cells) {
        for (const CellCorners& c : cells) {
            for (const auto& q : c) {
                if (q[0] == 0.) return true;
            }
        }
        return false;
    };
    CHECK(touches_shared_face(cells_a));
    CHECK(touches_shared_face(cells_b));
}

TEST_CASE("offset-direction-touching-in-optimized", "[offset][3d]" + release_only)
{
    // The same two touching bodies through the optimization: each band stays in its own body,
    // its places reading its own piece (assign_band_regions() seeds a band cell with its entry's
    // piece and does not cross the shared face; place_piece()). front_conv_rel 0.005, so that the
    // loop runs: at 0.2 the front passes the exit test at the loop's entry and no turn runs
    // (MEASURED: every front vertex within 0.043 front_conv after turn 0; at 0.005 within 1.72,
    // and the loop exits after 2 turns; 0.01 to 0.1 run no turn either); and envelope_size_rel
    // 5e-5, the envelope no wider than the smaller bar, b's (Parameters::init()). One turn
    // (max_rounds 1) is what is tested: with 3, the second turn took the test to 1233.7 s on
    // Windows Debug (CI, 2026-12-01; the limit is 1500 s). MEASURED (kirby, Release): 14.8 s with
    // 3 turns allowed, 8.3 s with 1; every band cell in its own body both ways. Release only: a
    // turn is ~85% the collapse pass (exact band energy at this bar), still ~10 min on Windows
    // Debug with one turn.
    const std::array<int, 6> a = {{1, 3, 1, 3, 1, 3}}, b = {{4, 6, 1, 3, 1, 3}};
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets",
         nlohmann::json::array(
             {{{"selection", "a"},
               {"direction", "in"},
               {"output_tags", {"a_band"}},
               {"target_distance", 0.1}},
              {{"selection", "b"},
               {"direction", "in"},
               {"output_tags", {"b_band"}},
               {"target_distance", 0.05}}})},
        {"front_conv_rel", 0.005},
        {"envelope_size_rel", 5e-5},
        {"max_rounds", 1},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", box_grid({{"a", a}, {"b", b}})}}));
    REQUIRE(res.second.at("loop_turns") >= 1);
    const MeshData& out = res.first.at("mesh");
    const auto centroid = [](const CellCorners& c) {
        Vector3d x = Vector3d::Zero();
        for (const auto& q : c) x += Vector3d(q[0], q[1], q[2]) / 4.;
        return x;
    };
    const auto cells_a = cells_tagged(out, "a_band"), cells_b = cells_tagged(out, "b_band");
    CHECK(!cells_a.empty());
    CHECK(!cells_b.empty());
    for (const CellCorners& c : cells_a) CHECK(box_signed_distance(centroid(c), a) > 0.);
    for (const CellCorners& c : cells_b) CHECK(box_signed_distance(centroid(c), b) > 0.);
}

namespace {
/// A full run on the mesh itself, as the driver runs it (topological_offset.cpp, 3D): the input
/// read as the driver reads a mesh in memory, the construction, then the optimization. The 3D
/// twin of run_offsets_2d(), for tests that read the mesh's labels after the run. With `loop`
/// false, the driver's steps before the loop instead of the optimization: label growth (when on)
/// and the held-patch check (check_held_patches_reachable()), which throws where it fires.
std::unique_ptr<TopoOffsetTetMesh>
run_offsets_3d(const MeshData& m, const nlohmann::json& j, const bool loop = true)
{
    components::simwild::InputData in = components::simwild::read_mesh_data(m);
    nlohmann::json k = j;
    if (!k.contains("num_threads")) k["num_threads"] = 1;
    if (!k.contains("throw_on_nonconvergence")) k["throw_on_nonconvergence"] = false;
    // the mesh holds a reference to its parameters: keep them alive with it
    static std::vector<std::unique_ptr<Parameters>> params;
    params.push_back(std::make_unique<Parameters>(construction_params(k, in.V_input)));
    auto mesh = std::make_unique<TopoOffsetTetMesh>(*params.back(), 0);
    mesh->m_point_names = in.point_names;
    mesh->m_input_point_labels = in.input_point_labels;
    mesh->init_from_image(
        in.V_input,
        in.T_input,
        in.T_input_tag,
        in.V_envelope,
        in.F_envelope,
        in.tag_names,
        in.envelope_name,
        in.F_tagged,
        in.F_tags,
        in.face_tag_names,
        in.F_orientation,
        in.feature_edge_names,
        &in.features,
        &in.features_placed,
        in.V_input_r);
    for (Parameters::Offset& o : mesh->m_offset_params.offsets)
        o.expression = parse(o.selection, mesh->m_tag_name_to_id);
    mesh->m_offset_params.parse_protected_tags(mesh->m_tag_name_to_id);
    mesh->label_input_complex();
    mesh->init_input_complex_bvh();
    mesh->consolidate_mesh();
    const std::filesystem::path out =
        std::filesystem::temp_directory_path() / "wmtk_offset_complex_labels";
    mesh->construct_offset(out);
    mesh->init_offset_potential();
    if (loop) {
        mesh->optimize_offset(out);
    } else {
        if (mesh->m_offset_params.label_growth) mesh->label_growth();
        mesh->check_held_patches_reachable();
    }
    return mesh;
}

/// A square of the input complex: the plane where coordinate `axis` is `value`, the other two
/// coordinates (axis + 1, axis + 2, mod 3) in [lo, hi].
struct ComplexSquare
{
    int axis;
    double value;
    std::array<double, 2> lo, hi;
};

/// The six sides of box_grid()'s box of cube indices r.
std::vector<ComplexSquare> box_sides(const std::array<int, 6>& r)
{
    const auto lo = [&](const int x) { return r[size_t(2 * x)] * 0.25 - 1.; };
    const auto hi = [&](const int x) { return (r[size_t(2 * x + 1)] + 1) * 0.25 - 1.; };
    std::vector<ComplexSquare> out;
    for (int a = 0; a < 3; ++a) {
        const int b = (a + 1) % 3, c = (a + 2) % 3;
        for (const double v : {lo(a), hi(a)})
            out.push_back({a, v, {{lo(b), lo(c)}}, {{hi(b), hi(c)}}});
    }
    return out;
}

/// The input complex after a run, read off the construction labels. On each square: the faces
/// lying on it -- every corner within the envelope of it, as far as the optimization may move a
/// vertex of the complex -- whose areas projected onto its plane must tile it but for a strip
/// one envelope wide along its border (area_bound), so that a face with a corner pulled off the
/// complex drops out of the sum; and among them the faces, edges and corners not labelled 1 (a
/// corner also not m_is_on_input). MEASURED (two touching boxes, 3 rounds): a corner of the
/// box, label 1 and on the input, 1.4e-4 off two of its sides, within the envelope's 1.7e-4.
struct ComplexLabels
{
    double area_missing = 0., area_bound = 0.;
    size_t faces = 0, faces_off = 0, edges_off = 0, corners_off = 0;
};
ComplexLabels complex_labels(const TopoOffsetTetMesh& m, const std::vector<ComplexSquare>& squares)
{
    ComplexLabels out;
    std::set<size_t> edges_off, corners_off;
    const double tol = m.m_offset_params.envelope_size;
    for (const ComplexSquare& s : squares) {
        const int b = (s.axis + 1) % 3, c = (s.axis + 2) % 3;
        const auto on = [&](const Vector3d& p) {
            return std::abs(p[s.axis] - s.value) <= tol && p[b] >= s.lo[0] - tol &&
                   p[b] <= s.hi[0] + tol && p[c] >= s.lo[1] - tol && p[c] <= s.hi[1] + tol;
        };
        double area = 0.;
        for (const auto& f : m.get_faces()) {
            const auto vids = m.get_face_vids(f);
            std::array<Vector3d, 3> p;
            bool all_on = true;
            for (size_t i = 0; i < 3; ++i) {
                p[i] = m.m_vertex_attribute[vids[i]].m_posf;
                all_on = all_on && on(p[i]);
            }
            if (!all_on) continue;
            ++out.faces;
            area += 0.5 * std::abs((p[1] - p[0]).cross(p[2] - p[0])[s.axis]);
            if (m.m_face_extra[f.fid(m)].label != 1) ++out.faces_off;
            for (const auto& e : {f, f.switch_edge(m), f.switch_vertex(m).switch_edge(m)}) {
                if (m.m_edge_attribute[e.eid(m)].label != 1) edges_off.insert(e.eid(m));
            }
            for (const size_t v : vids) {
                if (m.m_vertex_extra[v].label != 1 || !m.m_vertex_extra[v].m_is_on_input)
                    corners_off.insert(v);
            }
        }
        out.area_missing += (s.hi[0] - s.lo[0]) * (s.hi[1] - s.lo[1]) - area;
        out.area_bound += 2. * ((s.hi[0] - s.lo[0]) + (s.hi[1] - s.lo[1])) * tol;
    }
    out.edges_off = edges_off.size();
    out.corners_off = corners_off.size();
    return out;
}
} // namespace

TEST_CASE("offset-complex-keeps-its-label", "[offset][3d]" + release_only)
{
    // The input complex keeps label 1 through the optimization: every face, edge and corner of
    // it, on every kind of complex, whether or not a cell beside it is labelled 1 -- a solid's
    // boundary inward and both ways, two inward solids' shared wall, a sheet, and the outward
    // solid, whose own cells carry the 1. Each case flips the complex (m_complex_flips), the
    // operation that remakes a face of it. MEASURED before (2026-11-26, the two touching boxes
    // of offset-direction-touching-in-optimized, #1208's head): after two turns 16 of the wall's
    // 58 faces read 2, though no corner had lost its 1 yet, and that test, which reads only the
    // band cells' centroids, passed. Geneva's one-shot went on to split such an edge: the new
    // vertex closed to 2, off the input, and the band regions' flood crossed the wall.
    // front_conv_rel 0.005 and the envelope as in offset-direction-touching-in-optimized: the loop
    // runs. The box inward at 0.15, not 0.1: MEASURED (2026-11-26) at 0.1 with label growth on
    // (#1208) the front is resolved after one turn and no flip reaches the box (0 at 3 and 6
    // rounds, front_conv_rel 0.005 and 0.002); at 0.15, 4 to 7 (without growth 30 to 32).
    const std::array<int, 6> a = {{1, 3, 1, 3, 1, 3}}, b = {{4, 6, 1, 3, 1, 3}};
    const auto entry = [](const std::string& s, const std::string& dir, const double d) {
        return nlohmann::json{
            {"selection", s},
            {"direction", dir},
            {"output_tags", {s + "_band"}},
            {"target_distance", d}};
    };
    std::vector<ComplexSquare> both_boxes = box_sides(a);
    for (const ComplexSquare& s : box_sides(b)) both_boxes.push_back(s);
    struct Case
    {
        std::string name;
        MeshData m;
        // a vector: MSVC reads a json from {one json} as that json, not an array of it
        std::vector<nlohmann::json> offsets;
        std::vector<ComplexSquare> squares;
    };
    const std::vector<Case> cases = {
        {"a box inward", box_grid({{"a", a}}), {entry("a", "in", 0.15)}, box_sides(a)},
        {"two boxes inward, sharing a wall",
         box_grid({{"a", a}, {"b", b}}),
         {entry("a", "in", 0.1), entry("b", "in", 0.05)},
         both_boxes},
        {"a box both ways", box_grid({{"a", a}}), {entry("a", "both", 0.1)}, box_sides(a)},
        {"a box outward", box_grid({{"a", a}}), {entry("a", "out", 0.1)}, box_sides(a)},
        {"a sheet",
         two_sheet_grid(1.5),
         {entry("yellow", "out", 0.1)},
         {{2, 1., {{0.5, 0.5}}, {{1.5, 1.5}}}}},
    };
    for (const Case& c : cases) {
        INFO(c.name);
        const auto mesh = run_offsets_3d(
            c.m,
            {{"offsets", c.offsets},
             {"front_conv_rel", 0.005},
             {"envelope_size_rel", 5e-5},
             {"max_rounds", 3}});
        CHECK(mesh->m_complex_flips > 0);
        const ComplexLabels l = complex_labels(*mesh, c.squares);
        INFO(l.faces << " faces on the complex");
        CHECK(std::abs(l.area_missing) <= l.area_bound);
        CHECK(l.faces_off == 0);
        CHECK(l.edges_off == 0);
        CHECK(l.corners_off == 0);
    }
}

TEST_CASE("offset-several-in-crease", "[offset][3d]" + release_only)
{
    // Two In bodies whose contact has creases, as Geneva's base and cross at the pin: b fills a
    // corner notch of a, its three inner faces the contact, both inward at one target, their
    // output tags shared (["ambient"]), as Geneva's. A band cell's piece is its own body's, a
    // function of the cell alone (cell_piece()): the In entry whose selection holds its centroid,
    // whatever the order of its corners and whatever the regions of the cells around it.
    // MEASURED before (2026-11-26, 1 thread): turn 7's swap pass never returned -- a cell with no
    // corner of one piece read its piece from the regions of the cells around it, b's when a swap
    // made it and a's when the next swap removed it (a's one-sided integral is 0 in b), and three
    // swaps cycled, each booking 1.3e-5 of band term the cells never lost. Two turns here
    // (2026-11-27, mac mini, main with the label carry): 1 of 3471 band cells charged to the
    // other body, 411 changing piece with their corners' order or the regions cleared; with
    // cell_piece() 0 and 0, in 12 s.
    const std::array<int, 6> a = {{1, 6, 1, 6, 1, 6}}, b = {{4, 6, 4, 6, 4, 6}};
    const auto entry = [](const std::string& s) {
        return nlohmann::json{
            {"selection", s},
            {"direction", "in"},
            {"output_tags", nlohmann::json::array({"ambient"})},
            {"target_distance", 0.1}};
    };
    const auto mesh = run_offsets_3d(
        box_grid({{"a", a}, {"b", b}}),
        {{"offsets", {entry("a"), entry("b")}},
         {"front_conv_rel", 0.002},
         {"envelope_size_rel", 5e-5},
         {"max_rounds", 2}});
    size_t n = 0, off_body = 0, order_or_context = 0;
    std::vector<std::pair<std::array<size_t, 4>, int>> pieces;
    for (const auto& t : mesh->get_tets()) {
        const size_t tid = t.tid(*mesh);
        if (!mesh->cell_is_offset_band(tid)) continue;
        ++n;
        std::array<size_t, 4> v = mesh->oriented_tet_vids(tid);
        Vector3d c = Vector3d::Zero();
        for (const size_t u : v) c += mesh->m_vertex_attribute[u].m_posf / 4.;
        const int piece = mesh->place_piece(v.data(), 4);
        const int own = mesh->side_distance(0, c) < std::numeric_limits<double>::infinity() ? 0 : 1;
        if (piece < 0 || mesh->m_region_offset[size_t(piece)] != own) ++off_body;
        pieces.push_back({v, piece});
        std::reverse(v.begin(), v.end());
        if (mesh->place_piece(v.data(), 4) != piece) ++order_or_context;
    }
    // the regions of the cells and vertices around, cleared: no cell's piece changes
    std::fill(mesh->m_cell_region.begin(), mesh->m_cell_region.end(), -1);
    std::fill(mesh->m_vertex_region.begin(), mesh->m_vertex_region.end(), -1);
    for (const auto& [v, piece] : pieces) {
        if (mesh->place_piece(v.data(), 4) != piece) ++order_or_context;
    }
    INFO(n << " band cells");
    CHECK(n > 0);
    CHECK(off_body == 0);
    CHECK(order_or_context == 0);
}

TEST_CASE("offset-direction-in-thin-slab", "[offset][3d]")
{
    // A slab one cube thick: every vertex of its cells is on its boundary, so the march has no edge
    // into it unless the embedding, with respect to the boundary for 'in', gives its cells a
    // vertex off it. Inward at 0.05, under half its thickness.
    const std::array<int, 6> s = {{1, 6, 1, 6, 3, 3}};
    const MeshData out = construct_offsets(
        box_grid({{"s", s}}),
        nlohmann::json::array(
            {{{"selection", "s"},
              {"direction", "in"},
              {"output_tags", {"band"}},
              {"target_distance", 0.05}}}));
    const BandSides b = band_sides(out, "band", s, 0.05);
    CHECK(b.inside > 0);
    CHECK(b.outside == 0);
}

TEST_CASE("offset-direction-complement-out-is-in", "[offset][3d]")
{
    // '!a' is every cell but a's, closed: its faces on a carry a and do not satisfy '!a', but they
    // are faces of cells that do. Its boundary is a's plus the mesh's, and out of it, into a, is
    // a's inward offset: the same band.
    const MeshData m = box_grid({{"a", {{2, 5, 2, 5, 2, 5}}}});
    const auto run = [&](const std::string& selection, const std::string& direction) {
        return cells_tagged(
            construct_offsets(
                m,
                nlohmann::json::array(
                    {{{"selection", selection},
                      {"direction", direction},
                      {"output_tags", {"band"}},
                      {"target_distance", 0.1}}})),
            "band");
    };
    const auto in = run("a", "in");
    CHECK(!in.empty());
    CHECK(run("!a", "out") == in);
}

TEST_CASE("offset-direction-in-pinched-body", "[offset][3d]")
{
    // An inward offset of a body that is two boxes sharing one edge: a non-manifold input surface,
    // four of its faces on that edge. The band lines each box, and the two linings meet along the
    // shared edge, which is the input's; the front is two separate closed surfaces. The manifold
    // check judges the front, not the input: MEASURED (2026-11-26), it refused this case ("OFFSET
    // REGION IS NOT MANIFOLD") while it tested the band's whole boundary, as it refused piece01_in
    // (a Thingi10K 70565 piece with one such edge), which passed and resolved at turn 7 when an
    // inward offset's complex was every cell outside the body (before 2026-11-17): the edge then
    // lay inside the checked region. Outward, and one box alone inward, pass either way.
    const std::array<int, 6> a = {{1, 2, 1, 2, 1, 2}}, b = {{3, 4, 3, 4, 1, 2}};
    const MeshData m = box_grid({{"a", a}, {"b", b}});
    const auto run = [&](const std::string& selection, const std::string& direction) {
        return construct_offsets(
            m,
            nlohmann::json::array(
                {{{"selection", selection},
                  {"direction", direction},
                  {"output_tags", {"band"}},
                  {"target_distance", 0.1}}}));
    };
    MeshData in;
    REQUIRE_NOTHROW(in = run("a | b", "in"));
    const BandSides sa = band_sides(in, "band", a, 0.1);
    const BandSides sb = band_sides(in, "band", b, 0.1);
    CHECK(sa.inside > 0);
    CHECK(sb.inside > 0);
    CHECK(sa.inside + sb.inside == cells_tagged(in, "band").size()); // every band cell in a or b
    CHECK_NOTHROW(run("a | b", "out"));
    CHECK_NOTHROW(run("a", "in"));
}

TEST_CASE("several-offsets-sheets", "[offset][3d]")
{
    // A body and two sheets (face tags) in one march, each as alone: the sheets' faces are each
    // entry's own (label_input_complex()'s on_sheet union), not the last one's.
    const MeshData m = two_sheet_grid(1.5);
    const std::vector<std::string> names = {"red", "yellow", "blue"};
    nlohmann::json all = nlohmann::json::array();
    for (const std::string& name : names) {
        all.push_back(
            {{"selection", name}, {"output_tags", {name + "_band"}}, {"target_distance", 0.1}});
    }
    const MeshData joint = construct_offsets(m, all);
    for (size_t k = 0; k < names.size(); ++k) {
        INFO("offsets[" << k << "] " << names[k]);
        const auto cells = cells_tagged(joint, names[k] + "_band");
        CHECK(!cells.empty());
        CHECK(
            cells == cells_tagged(
                         construct_offsets(m, nlohmann::json::array({all[k]})),
                         names[k] + "_band"));
    }
}

TEST_CASE("offsets-face-tags-in-expression", "[offset][3d]")
{
    // A face tag in an expression means what it means alone (label_offset()): "yellow | red" is
    // the yellow sheet and the red solid, one input of triangles -- the sheet's faces and the
    // solid's boundary -- and its band the band of both. Until 2026-11 a face tag in an
    // expression selected nothing, silently: no cell carries it. An empty list makes no offset.
    const MeshData m = two_sheet_grid(1.5);
    const MeshData out = construct_offsets(
        m,
        nlohmann::json::array(
            {{{"selection", "yellow | red"},
              {"output_tags", {"band"}},
              {"target_distance", 0.1}}}));
    const auto labels = out.vertex_attributes.at("labels").doubles();
    size_t on_sheet = 0, on_red = 0, elsewhere = 0;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        if (labels(v, 0) != 1.) continue;
        const Vector3d p = out.V.row(v).transpose();
        if (p[2] == 1. && p[0] >= 0.5 && p[0] <= 1.5 && p[1] >= 0.5 && p[1] <= 1.5) {
            ++on_sheet;
        } else if (p.maxCoeff() <= 0.25) {
            ++on_red;
        } else {
            ++elsewhere;
        }
    }
    CHECK(on_sheet == 25); // the sheet's 5 x 5 grid vertices
    CHECK(on_red == 8); // the red cube's corners
    CHECK(elsewhere == 0);
    // The band of the union: the bands each makes alone, together.
    std::set<CellCorners> both = cells_tagged(
        construct_offsets(
            m,
            nlohmann::json::array(
                {{{"selection", "yellow"}, {"output_tags", {"band"}}, {"target_distance", 0.1}}})),
        "band");
    for (const CellCorners& c : cells_tagged(
             construct_offsets(
                 m,
                 nlohmann::json::array(
                     {{{"selection", "red"},
                       {"output_tags", {"band"}},
                       {"target_distance", 0.1}}})),
             "band"))
        both.insert(c);
    CHECK(cells_tagged(out, "band") == both);
    REQUIRE_THROWS_WITH(
        construct_offsets(m, nlohmann::json::array()),
        Catch::Matchers::ContainsSubstring("at least one offset"));
}

TEST_CASE("several-offsets-optimize", "[offset][3d]" + release_only)
{
    // Several entries run the optimization: an input complex of several connected pieces is no
    // longer refused (TESTING_allow_mult_comp, until 2026-11).
    const MeshData m = box_grid({{"a", {{1, 2, 1, 2, 1, 2}}}, {"b", {{5, 6, 1, 2, 1, 2}}}});
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets",
         nlohmann::json::array(
             {{{"selection", "a"}, {"output_tags", {"a_band"}}, {"target_distance", 0.1}},
              {{"selection", "b"}, {"output_tags", {"b_band"}}, {"target_distance", 0.1}}})},
        {"max_rounds", 1},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", m}}));
    CHECK(!cells_tagged(res.first.at("mesh"), "a_band").empty());
    CHECK(!cells_tagged(res.first.at("mesh"), "b_band").empty());
}

namespace {
/// The front of `tag`'s band in an optimized result: the corners its cells share with ambient
/// cells, off the body's own box.
std::vector<double>
front_distances(const MeshData& out, const std::string& tag, const std::array<int, 6>& box)
{
    std::set<std::array<double, 3>> ambient;
    for (const CellCorners& c : cells_tagged(out, "ambient")) ambient.insert(c.begin(), c.end());
    std::set<std::array<double, 3>> front;
    for (const CellCorners& c : cells_tagged(out, tag)) {
        for (const auto& q : c) {
            if (ambient.count(q)) front.insert(q);
        }
    }
    std::vector<double> d;
    for (const auto& q : front) {
        const double x = box_distance(Vector3d(q[0], q[1], q[2]), box);
        if (x > 0.) d.push_back(x);
    }
    return d;
}
} // namespace

TEST_CASE("several-offsets-optimize-distances", "[offset][3d]" + release_only)
{
    // Each piece its own target distance in the optimization: its field, the band term's distance
    // and integral, the settle tests' bar (front_conv_rel of its distance) -- place_piece(). Two
    // boxes 0.5 apart, a at 0.1, b at 0.2: both fronts at their own targets and converged.
    // MEASURED (2026-11-09, 5 turns): a's front mean 0.1025, b's 0.2031 (each alone: 0.1023,
    // 0.2037); before, b's bar was a's (the settle vertex test against the run's front_conv) and
    // the run refined b's front to 7905 vertices (alone 227) without converging.
    const std::array<int, 6> a = {{1, 2, 1, 2, 1, 2}}, b = {{5, 6, 1, 2, 1, 2}};
    const auto run = [](const MeshData& m, const double db) {
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets",
             nlohmann::json::array(
                 {{{"selection", "a"}, {"output_tags", {"a_band"}}, {"target_distance", 0.1}},
                  {{"selection", "b"}, {"output_tags", {"b_band"}}, {"target_distance", db}}})},
            {"max_rounds", 5},
            {"num_threads", 1},
            {"throw_on_nonconvergence", false}};
        return components::topological_offset::topological_offset(j, {{"m", m}});
    };
    {
        const ComponentResult res = run(box_grid({{"a", a}, {"b", b}}), 0.2);
        CHECK(res.second.value("converged", false));
    }
    // b a one cube at 0.3, above the maximum marchable distance (constructed at 0.125), a 0.5 away:
    // the cells within 0.3 of a reach past b's front. Over the whole complex the band term
    // rewarded b's band for them (d there is a's, below b's 0.3): MEASURED (2026-11-09, boxes 0.5
    // apart, b at 0.3, 5 turns) b's band reached around a, its front vertices up to 1.05 from b
    // and 0.12 from a. Each piece's own integral: b's front at 0.3 (MEASURED 0.297..0.313, 5
    // turns, converged), as far from a as the gap leaves.
    {
        const std::array<int, 6> a1 = {{1, 2, 3, 3, 3, 3}}, b1 = {{5, 5, 3, 3, 3, 3}};
        const ComponentResult res = run(box_grid({{"a", a1}, {"b", b1}}), 0.3);
        CHECK(res.second.value("converged", false));
    }
}

TEST_CASE("several-offsets-own-band", "[offset][3d]" + release_only)
{
    // A band cell is read at its own band's piece (cell_piece(): the entry its tags name), and a
    // cell the clean-up would take into a band at that band's (the tag it joins). Boxes a and b
    // 0.25 apart, both outward, their level sets overlapping: a at 0.1 and b at 0.2, whose level
    // set reaches 0.05 from a while b's front starts at the march's 0.125 from b. Through the
    // loop each band stays within its own level set, up to the bar: every corner of a's band
    // within its target + front_conv of a, of b's of b, and no vertex in both.
    // MEASURED before (2026-11-27, boxes 0.5 apart at 0.3 under #1208's label growth, its test
    // label-growth-two-bands-3d): a cell beyond a's level set and inside b's, at a's band's
    // corners, was read at b's integral, which put it inside, and taken into a's band; a's
    // corners reached 0.42 from a, b's 0.55 from b. Here (6 turns, mac mini) without the tags:
    // a's corners up to 0.196 from a, 36551 checks failing; with them up to 0.1086 against 0.11,
    // in 25 s. Two equal targets do not tell the rules apart without growth.
    const double delta_a = 0.1, delta_b = 0.2;
    const double conv_a = 0.1 * delta_a, conv_b = 0.1 * delta_b; // front_conv_rel's default
    const std::array<int, 6> a = {{2, 2, 3, 4, 3, 4}}, b = {{4, 4, 3, 4, 3, 4}};
    const MeshData out =
        components::topological_offset::topological_offset(
            {{"input", "m"},
             {"offsets",
              nlohmann::json::array(
                  {{{"selection", "a"}, {"output_tags", {"a_band"}}, {"target_distance", delta_a}},
                   {{"selection", "b"},
                    {"output_tags", {"b_band"}},
                    {"target_distance", delta_b}}})},
             {"max_rounds", 6},
             {"num_threads", 1},
             {"throw_on_nonconvergence", false}},
            {{"m", box_grid({{"a", a}, {"b", b}})}})
            .first.at("mesh");
    std::set<std::array<double, 3>> corners_a;
    for (const CellCorners& c : cells_tagged(out, "a_band")) {
        for (const auto& q : c) {
            corners_a.insert(q);
            CHECK(box_distance(Vector3d(q[0], q[1], q[2]), a) <= delta_a + conv_a);
        }
    }
    size_t n_b = 0;
    for (const CellCorners& c : cells_tagged(out, "b_band")) {
        ++n_b;
        for (const auto& q : c) {
            CHECK(corners_a.count(q) == 0);
            CHECK(box_distance(Vector3d(q[0], q[1], q[2]), b) <= delta_b + conv_b);
        }
    }
    CHECK(!corners_a.empty());
    CHECK(n_b > 0);
}

TEST_CASE("several-offsets-absolute-front-conv", "[offset][3d]")
{
    // An absolute front_conv is one length for every piece; entries of different distances
    // take front_conv_rel, each bar its own distance's fraction (Parameters::init()). Equal
    // distances keep it.
    Eigen::MatrixXd V(2, 3);
    V << 0, 0, 0, 3, 4, 12;
    const auto with = [&](const double d1) {
        return construction_params(
            {{"offsets",
              nlohmann::json::array(
                  {{{"selection", "a"}, {"target_distance", 0.5}},
                   {{"selection", "b"}, {"target_distance", d1}}})},
             {"front_conv", 0.05}},
            V);
    };
    CHECK_THROWS(with(0.6));
    const Parameters same = with(0.5);
    CHECK(same.front_conv == 0.05);
}

TEST_CASE("several-offsets-solid-and-curve", "[offset][3d]")
{
    // Entries of different primitive kinds in one run, a solid (triangles) and an edge tag (a
    // curve, segments): one kind per entry, each entry its own engine (init_input_complex_bvh()).
    // Refused until 2026-11 ("the input complex mixes primitive kinds: 48 triangles, 4 segments
    // not on a triangle"). Each band is the one its entry makes alone.
    const GridPolyline rod = {{{1, 6, 6}}, {{2, 6, 6}}, {{3, 6, 6}}, {{4, 6, 6}}, {{5, 6, 6}}};
    MeshData m = curve_grid({{"rod", rod}});
    m.cells.at(CellType::Tetrahedron).attributes["tags"] = box_grid({{"a", {{1, 2, 1, 2, 1, 2}}}})
                                                               .cells.at(CellType::Tetrahedron)
                                                               .attributes.at("tags");
    const nlohmann::json a = {
        {"selection", "a"},
        {"output_tags", {"a_band"}},
        {"target_distance", 0.1}};
    const nlohmann::json r = {
        {"selection", "rod"},
        {"output_tags", {"rod_band"}},
        {"target_distance", 0.1}};
    const MeshData joint = construct_offsets(m, nlohmann::json::array({a, r}));
    CHECK(!cells_tagged(joint, "a_band").empty());
    CHECK(!cells_tagged(joint, "rod_band").empty());
    CHECK(
        cells_tagged(joint, "a_band") ==
        cells_tagged(construct_offsets(m, nlohmann::json::array({a})), "a_band"));
    CHECK(
        cells_tagged(joint, "rod_band") ==
        cells_tagged(construct_offsets(m, nlohmann::json::array({r})), "rod_band"));
    // An optimized field may not mix the kinds within one entry.
    REQUIRE_THROWS_WITH(
        components::topological_offset::topological_offset(
            {{"input", "m"},
             {"offsets", nlohmann::json::array({{{"selection", "a | rod"}}})},
             {"optimize_offset", true},
             {"num_threads", 1}},
            {{"m", m}}),
        Catch::Matchers::ContainsSubstring("mixes primitive kinds"));
}

TEST_CASE("mixed-solid-sheet-rod-construction", "[offset][3d]")
{
    // One connected complex: a wire runs from a solid's face to an open sheet. Its regular
    // neighbourhood must be constructed in one march, with distance to all three inputs.
    const std::array<int, 6> box = {{1, 2, 1, 2, 1, 2}};
    const GridPolyline rod = {{{3, 2, 2}}, {{4, 2, 2}}, {{5, 2, 2}}};
    MeshData m = curve_grid({{"rod", rod}});
    m.cells.at(CellType::Tetrahedron).attributes["tags"] =
        box_grid({{"solid", box}}).cells.at(CellType::Tetrahedron).attributes.at("tags");
    std::set<std::array<int64_t, 3>> sheet;
    const auto& tets = m.cells.at(CellType::Tetrahedron).connectivity;
    for (Eigen::Index r = 0; r < tets.rows(); ++r) {
        for (int omitted = 0; omitted < 4; ++omitted) {
            std::array<int64_t, 3> face;
            int n = 0;
            for (int j = 0; j < 4; ++j) {
                if (j == omitted) continue;
                face[size_t(n++)] = tets(r, j);
            }
            bool on = true;
            for (const auto v : face) {
                on = on && m.V(v, 0) == 0.25 && m.V(v, 1) >= -0.5 && m.V(v, 1) <= -0.25 &&
                     m.V(v, 2) >= -0.5 && m.V(v, 2) <= -0.25;
            }
            if (on) {
                std::sort(face.begin(), face.end());
                sheet.insert(face);
            }
        }
    }
    REQUIRE(sheet.size() == 2);
    auto& block = m.cells[CellType::Triangle];
    block.connectivity.resize(Eigen::Index(sheet.size()), 3);
    Eigen::Index r = 0;
    for (const auto& face : sheet) {
        for (int j = 0; j < 3; ++j) block.connectivity(r, j) = face[size_t(j)];
        ++r;
    }
    const DataMatrix<uint8_t> member = DataMatrix<uint8_t>::Ones(sheet.size(), 1);
    block.attributes["tags"] = {member, {"sheet"}};
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets",
         nlohmann::json::array(
             {{{"selection", "solid | sheet | rod"},
               {"output_tags", {"band"}},
               {"target_distance", 0.05}}})},
        {"optimize_offset", false},
        {"label_growth", false},
        {"save_offset_correspondence", true},
        {"num_threads", 1}};
    ComponentResult result;
    REQUIRE_NOTHROW(result = components::topological_offset::topological_offset(j, {{"m", m}}));
    size_t front_corners = 0, wire_front_corners = 0;
    for (const CellCorners& c : cells_tagged(result.first.at("mesh"), "band")) {
        for (const auto& q : c) {
            const Vector3d p(q[0], q[1], q[2]);
            const double y = std::clamp(p[1], -0.5, -0.25);
            const double z = std::clamp(p[2], -0.5, -0.25);
            const double wire = grid_polyline_distance(p, rod);
            const double other = std::min(box_distance(p, box), (p - Vector3d(0.25, y, z)).norm());
            const double d = std::min(wire, other);
            if (d < 1e-12) continue;
            ++front_corners;
            if (wire < other) ++wire_front_corners;
            CHECK(std::abs(d - 0.05) <= 0.0005);
        }
    }
    CHECK(front_corners > 0);
    CHECK(wire_front_corners > 0);
    auto repulsion = j;
    repulsion["EXPERIMENTAL_repulsion_smoothing_passes"] = 1;
    CHECK_THROWS_WITH(
        components::topological_offset::topological_offset(repulsion, {{"m", m}}),
        Catch::Matchers::ContainsSubstring("mixes primitive kinds"));

    // A connected sheet/solid and wire may request different distances without losing their
    // common attachment. A short background layer must affect only its own marched edges.
    for (const bool narrow_layer : {false, true}) {
        INFO("narrow background layer: " << narrow_layer);
        MeshData input = m;
        const double sheet_y_max = narrow_layer ? -0.4999 : -0.25;
        if (narrow_layer)
            for (Eigen::Index v = 0; v < input.V.rows(); ++v)
                if (input.V(v, 1) == -0.25) input.V(v, 1) = sheet_y_max;
        auto local = j;
        local["construction_mode"] = "per_edge_target";
        local["construction_curve_target_distance"] = 0.025;
        local["sphere_trace_target_rel_tol"] = 1e-6;
        const MeshData out =
            components::topological_offset::topological_offset(local, {{"m", input}})
                .first.at("mesh");
        size_t on_target = 0, wire_on_target = 0, short_fallbacks = 0;
        for (const auto& pair : correspondence_pairs(out)) {
            const Vector3d p(pair[0], pair[1], pair[2]);
            const double y = std::clamp(p[1], -0.5, sheet_y_max);
            const double z = std::clamp(p[2], -0.5, -0.25);
            const double wire = grid_polyline_distance(p, rod) / 0.025;
            const double surface =
                std::min(box_distance(p, box), (p - Vector3d(0.25, y, z)).norm()) / 0.05;
            const double normalized = std::min(wire, surface);
            CHECK(normalized <= 1.00001);
            if (std::abs(normalized - 1.) <= 0.00001) {
                ++on_target;
                wire_on_target += wire < surface;
            } else {
                ++short_fallbacks;
            }
            // The saved correspondence still terminates on the unchanged input complex.
            const Vector3d parent(pair[3], pair[4], pair[5]);
            const Vector3d foot(
                0.25,
                std::clamp(parent[1], -0.5, sheet_y_max),
                std::clamp(parent[2], -0.5, -0.25));
            CHECK(
                std::min(
                    {grid_polyline_distance(parent, rod),
                     box_distance(parent, box),
                     (parent - foot).norm()}) < 1e-12);
        }
        CHECK(on_target > 0);
        CHECK(wire_on_target > 0);
        if (narrow_layer)
            CHECK(short_fallbacks > 0);
        else
            CHECK(short_fallbacks == 0);
        const auto& cells = out.cells.at(CellType::Tetrahedron).connectivity;
        for (Eigen::Index t = 0; t < cells.rows(); ++t) {
            const Vector3d a = out.V.row(cells(t, 0));
            const Vector3d b = out.V.row(cells(t, 1));
            const Vector3d c = out.V.row(cells(t, 2));
            const Vector3d d = out.V.row(cells(t, 3));
            CHECK((b - a).dot((c - a).cross(d - a)) > 0.);
        }
        std::set<std::array<double, 3>> points;
        for (Eigen::Index v = 0; v < out.V.rows(); ++v)
            points.insert({out.V(v, 0), out.V(v, 1), out.V(v, 2)});
        for (Eigen::Index v = 0; v < input.V.rows(); ++v)
            CHECK(points.count({input.V(v, 0), input.V(v, 1), input.V(v, 2)}) == 1);
    }
}

TEST_CASE("several-offsets-solid-and-curve-optimize", "[offset][3d]" + release_only)
{
    // The same two entries through the optimization: each piece its own engine, field and
    // integral, so the curve's band is not read against the solid's triangles. Both bands at
    // their targets: their front vertices within 10% of 0.1 from their own input.
    const GridPolyline rod = {{{1, 6, 6}}, {{2, 6, 6}}, {{3, 6, 6}}, {{4, 6, 6}}, {{5, 6, 6}}};
    MeshData m = curve_grid({{"rod", rod}});
    m.cells.at(CellType::Tetrahedron).attributes["tags"] = box_grid({{"a", {{1, 2, 1, 2, 1, 2}}}})
                                                               .cells.at(CellType::Tetrahedron)
                                                               .attributes.at("tags");
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets",
         nlohmann::json::array(
             {{{"selection", "a"}, {"output_tags", {"a_band"}}, {"target_distance", 0.1}},
              {{"selection", "rod"}, {"output_tags", {"rod_band"}}, {"target_distance", 0.1}}})},
        {"max_rounds", 5},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", m}}));
    const MeshData& out = res.first.at("mesh");
    for (const double d : front_distances(out, "a_band", {{1, 2, 1, 2, 1, 2}})) {
        CHECK(d >= 0.09);
        CHECK(d <= 0.11);
    }
    // the rod: x in [-0.75, 0.25] at y = z = 0.5
    const auto rod_distance = [](const std::array<double, 3>& q) {
        const double x = std::clamp(q[0], -0.75, 0.25);
        return (Vector3d(q[0], q[1], q[2]) - Vector3d(x, 0.5, 0.5)).norm();
    };
    std::set<std::array<double, 3>> ambient;
    for (const CellCorners& c : cells_tagged(out, "ambient")) ambient.insert(c.begin(), c.end());
    size_t n = 0;
    for (const CellCorners& c : cells_tagged(out, "rod_band")) {
        for (const auto& q : c) {
            if (!ambient.count(q)) continue;
            ++n;
            CHECK(rod_distance(q) >= 0.09);
            CHECK(rod_distance(q) <= 0.11);
        }
    }
    CHECK(n > 0);
}

namespace {
/// A rod welded to the solid a: the rod's first vertex is on a's face x = -0.25. The rod runs
/// along x from -0.25 to 0.5 at y = z = -0.5; a is x, y, z in [-0.75, -0.25].
const std::array<int, 6> touch_box = {{1, 2, 1, 2, 1, 2}};
const GridPolyline touch_rod = {{{3, 2, 2}}, {{6, 2, 2}}};
MeshData rod_on_solid()
{
    MeshData m = curve_grid({{"rod", touch_rod}});
    m.cells.at(CellType::Tetrahedron).attributes["tags"] =
        box_grid({{"a", touch_box}}).cells.at(CellType::Tetrahedron).attributes.at("tags");
    return m;
}
nlohmann::json rod_on_solid_offsets(const double da, const double dr)
{
    return nlohmann::json::array(
        {{{"selection", "a"}, {"output_tags", {"a_band"}}, {"target_distance", da}},
         {{"selection", "rod"}, {"output_tags", {"rod_band"}}, {"target_distance", dr}}});
}
/// The corners of `out`'s band cells (tags) that are also corners of an ambient cell: the front.
std::set<std::array<double, 3>> front_corners(
    const MeshData& out,
    const std::vector<std::string>& tags)
{
    std::set<std::array<double, 3>> ambient, front;
    for (const CellCorners& c : cells_tagged(out, "ambient")) ambient.insert(c.begin(), c.end());
    for (const std::string& tag : tags)
        for (const CellCorners& c : cells_tagged(out, tag))
            for (const auto& q : c)
                if (ambient.count(q)) front.insert(q);
    return front;
}
} // namespace

TEST_CASE("several-offsets-touch-rod-on-solid", "[offset][3d]")
{
    // Two Out entries that touch (2026-12-03; until then refused): a solid at 0.1 and a rod at
    // 0.05 welded to it. Each grows from its own complex, each with its own copy of the shared
    // vertex; an edge out of that vertex is the entry's whose level set reaches furthest along
    // it (edge_entry()), whichever comes first in the list. Every front vertex the march makes
    // is on one entry's level set: on a's at 0.1 or on the rod's at 0.05.
    const double da = 0.1, dr = 0.05;
    const MeshData m = rod_on_solid();
    std::array<std::set<CellCorners>, 2> a_cells, rod_cells;
    for (const bool swapped : {false, true}) {
        INFO("rod listed first: " << swapped);
        nlohmann::json offsets = rod_on_solid_offsets(da, dr);
        if (swapped) std::swap(offsets[0], offsets[1]);
        MeshData out;
        REQUIRE_NOTHROW(out = construct_offsets(m, offsets));
        a_cells[swapped] = cells_tagged(out, "a_band");
        rod_cells[swapped] = cells_tagged(out, "rod_band");
        CHECK(!a_cells[swapped].empty());
        CHECK(!rod_cells[swapped].empty());
        size_t on_a = 0, on_rod = 0;
        for (const auto& q : front_corners(out, {"a_band", "rod_band"})) {
            const Vector3d p(q[0], q[1], q[2]);
            // the trace's tolerance, sphere_trace_target_rel_tol (0.01) x the target
            const bool a_level = std::abs(box_distance(p, touch_box) - da) <= 0.0101 * da;
            const bool rod_level =
                std::abs(grid_polyline_distance(p, touch_rod) - dr) <= 0.0101 * dr;
            INFO("front corner " << p.transpose());
            CHECK((a_level || rod_level));
            on_a += a_level;
            on_rod += rod_level;
        }
        CHECK(on_a > 0);
        CHECK(on_rod > 0);
    }
    // the order of the list decides nothing
    CHECK(a_cells[0] == a_cells[1]);
    CHECK(rod_cells[0] == rod_cells[1]);
}

TEST_CASE("several-offsets-touch-inside-refused", "[offset][3d]")
{
    // A rod inside an 'in' body touches the body's selection off its complex (the body's
    // boundary): its band would have to grow into the body's cells. Refused.
    MeshData m = curve_grid({{"rod", {{{2, 3, 3}}, {{4, 3, 3}}}}});
    m.cells.at(CellType::Tetrahedron).attributes["tags"] = box_grid({{"a", {{1, 4, 1, 4, 1, 4}}}})
                                                               .cells.at(CellType::Tetrahedron)
                                                               .attributes.at("tags");
    REQUIRE_THROWS_WITH(
        construct_offsets(
            m,
            nlohmann::json::array(
                {{{"selection", "a"}, {"direction", "in"}, {"target_distance", 0.1}},
                 {{"selection", "rod"}, {"target_distance", 0.05}}})),
        Catch::Matchers::ContainsSubstring("reaches inside"));
}

TEST_CASE("several-offsets-touch-rod-on-solid-optimize", "[offset][3d][.]")
{
    // The same two entries through the optimization: each band at its own target, read by the
    // pieces where the bands meet (assign_band_regions(), place_piece()), where their fronts meet
    // in a crease. Cases where the loop has work: a beyond the maximum marchable distance (0.125:
    // the march falls back, growth and the loop carry the front), and a tight bar
    // (front_conv_rel 0.005: the march's front, within 1% of the targets, does not pass it).
    // Hidden, and failing until the crease has a rule: the record of the case. MEASURED
    // (2026-12-03, 15 turns, both list orders alike): a at 0.2 does not converge -- the exit test
    // passes in turns 10 to 15, and 5 to 10 folds at the crease hold it (the worst vertex where
    // d_a = 0.2 and d_rod = 0.05); a alone, the rod alone and the two apart converge at turn 0
    // with no fold. The tight bar ends with no fold and 55 of 9428 front vertices over it (not
    // compared with a alone at that bar). A front vertex reads its own band's piece and solves
    // onto that piece's level set alone, which near the crease may lie inside the other band.
    struct Case
    {
        double da, dr;
        double front_conv_rel; // 0: the default
        bool rod_first;
    };
    const Case c = GENERATE(
        Case{0.2, 0.05, 0., false},
        Case{0.2, 0.05, 0., true},
        Case{0.1, 0.05, 0.005, false},
        Case{0.1, 0.05, 0.005, true});
    INFO(
        "a " << c.da << ", rod " << c.dr << ", front_conv_rel " << c.front_conv_rel
             << ", rod first " << c.rod_first);
    nlohmann::json offsets = rod_on_solid_offsets(c.da, c.dr);
    if (c.rod_first) std::swap(offsets[0], offsets[1]);
    nlohmann::json j = {
        {"input", "m"},
        {"offsets", offsets},
        {"max_rounds", 15},
        {"num_threads", 1},
        {"throw_on_nonconvergence", false}};
    if (c.front_conv_rel > 0) {
        j["front_conv_rel"] = c.front_conv_rel;
        j["envelope_size_rel"] =
            5e-5; // within the bar, 0.005 x the rod's 0.05 (Parameters::init())
    }
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(j, {{"m", rod_on_solid()}}));
    const bool converged = res.second.value("converged", false);
    const MeshData& out = res.first.at("mesh");
    // Each front vertex's normalized distance to the union, min(d_a / da, d_rod / dr): 1 on the
    // front of the union of the two bands.
    std::vector<double> s;
    for (const auto& q : front_corners(out, {"a_band", "rod_band"})) {
        const Vector3d p(q[0], q[1], q[2]);
        s.push_back(
            std::min(
                box_distance(p, touch_box) / c.da,
                grid_polyline_distance(p, touch_rod) / c.dr));
    }
    REQUIRE(!s.empty());
    std::sort(s.begin(), s.end());
    std::cout << "[touch] a " << c.da << ", rod " << c.dr << ", front_conv_rel " << c.front_conv_rel
              << ", rod first " << c.rod_first << ": converged " << converged << ", "
              << res.second.value("loop_turns", -1) << " turns | " << s.size()
              << " front vertices, min(d_a/da, d_rod/dr) " << s.front() << " .. " << s.back()
              << ", median " << s[s.size() / 2] << std::endl;
    CHECK(converged);
    CHECK(s.front() >= 0.9);
    CHECK(s.back() <= 1.1);
}

TEST_CASE("several-offsets-place-readers", "[offset][3d]")
{
    // Several entries: every reader of a distance or a bar at a place reads its piece's
    // (place_piece()): the piece's entry (m_region_offset), its target (region_delta(),
    // vertex_delta()), its field (potential_for()), its bar (front_conv_of(): front_conv_rel of the
    // entry's target_distance; front_conv_frac_of(): that over the target), the vertex measure
    // (front_vertex_conv_ratio()), the vertex error (band_vertex_distance_error(), from its own
    // piece) and the face measure (face_offset_term()). The 3D twin of
    // several-offsets-place-readers-2d. Since 2026-11-12 the optimization tests check only that a
    // run converged by its exit criterion, so this is the direct check that each entry's front is
    // read at its own target and bar. Two boxes 0.5 apart, a at 0.1, b at 0.3 (constructed at
    // 0.125), before the loop.
    const std::array<int, 6> a = {{1, 2, 1, 2, 1, 2}}, b = {{5, 6, 1, 2, 1, 2}};
    // The mesh as the driver builds it before the loop (topological_offset(), 3D, no reference).
    const components::simwild::InputData in =
        components::simwild::read_mesh_data(box_grid({{"a", a}, {"b", b}}));
    Parameters param = construction_params(
        {{"offsets",
          nlohmann::json::array(
              {{{"selection", "a"}, {"output_tags", {"a_band"}}, {"target_distance", 0.1}},
               {{"selection", "b"}, {"output_tags", {"b_band"}}, {"target_distance", 0.3}}})},
         {"num_threads", 0}},
        in.V_input);
    auto mesh = std::make_unique<TopoOffsetTetMesh>(param, 0);
    mesh->init_from_image(
        in.V_input,
        in.T_input,
        in.T_input_tag,
        in.V_envelope,
        in.F_envelope,
        in.tag_names,
        in.envelope_name,
        in.F_tagged,
        in.F_tags,
        in.face_tag_names,
        in.F_orientation,
        in.feature_edge_names,
        &in.features,
        &in.features_placed);
    for (Parameters::Offset& o : mesh->m_offset_params.offsets)
        o.expression = parse(o.selection, mesh->m_tag_name_to_id);
    mesh->m_offset_params.parse_protected_tags(mesh->m_tag_name_to_id);
    mesh->label_input_complex();
    mesh->init_input_complex_bvh();
    mesh->consolidate_mesh();
    mesh->construct_offset(std::filesystem::temp_directory_path() / "wmtk_offset_place_readers");
    mesh->init_offset_potential();
    mesh->label_offset_boundary(); // as optimize_offset() does before the loop
    mesh->assign_band_regions();
    const double rel = mesh->m_offset_params.front_conv_rel;
    REQUIRE(mesh->m_offset_params.target_distance == 0.1); // the run's: the smallest entry's
    REQUIRE(mesh->m_region_offset.size() == 2);
    // the front vertices of each band, by their distance to its box
    std::array<std::vector<size_t>, 2> front;
    for (const auto& v : mesh->get_vertices()) {
        const size_t vid = v.vid(*mesh);
        if (!mesh->m_vertex_extra[vid].m_is_on_offset) continue;
        const Vector3d& p = mesh->m_vertex_attribute[vid].m_posf;
        front[box_distance(p, a) < box_distance(p, b) ? 0 : 1].push_back(vid);
    }
    REQUIRE(!front[0].empty());
    REQUIRE(!front[1].empty());
    for (int e = 0; e < 2; ++e) {
        const double target = e == 0 ? 0.1 : 0.3;
        const std::array<int, 6>& box = e == 0 ? a : b;
        INFO("entry " << e);
        for (const size_t v : front[size_t(e)]) {
            const int r = mesh->place_piece(&v, 1);
            REQUIRE(r >= 0);
            CHECK(mesh->m_region_offset[size_t(r)] == e);
            CHECK(mesh->vertex_delta(v) == target);
            CHECK(mesh->front_conv_of(r) == rel * target);
            CHECK(mesh->front_conv_frac_of(r) == Catch::Approx(rel));
            const Vector3d& p = mesh->m_vertex_attribute[v].m_posf;
            CHECK(mesh->potential_for(v).delta() == target); // the fields stay built
            CHECK(
                mesh->front_vertex_conv_ratio(v) ==
                Catch::Approx(std::abs(mesh->potential_for(v).relative_residual(p)) / rel));
            CHECK(
                mesh->band_vertex_distance_error(v) ==
                Catch::Approx(std::abs(box_distance(p, box) - target)).margin(1e-12));
        }
    }
    // A face of b's front: its measure in b's bar, the piece-less form in the run's.
    size_t b_faces = 0;
    for (const auto& f : mesh->offset_surface_faces()) {
        const int r = mesh->place_piece(f.data(), 3);
        if (r < 0 || mesh->m_region_offset[size_t(r)] != 1) continue;
        ++b_faces;
        const auto& VA = mesh->m_vertex_attribute;
        const OffsetPotential3D& pot = mesh->potential_for_edge(f[0], f[1]);
        const Vector3d &pa = VA[f[0]].m_posf, &pb = VA[f[1]].m_posf, &pc = VA[f[2]].m_posf;
        const double in_piece = mesh->face_offset_term(pot, pa, pb, pc, r);
        const double in_run = mesh->face_offset_term(pot, pa, pb, pc);
        CHECK(mesh->face_offset_term(f[0], f[1], f[2]) == in_piece);
        CHECK(in_piece == Catch::Approx(in_run));
    }
    CHECK(b_faces > 0);
}

namespace {
/// A box of squares (i, j) of point_grid_2d()'s grid, i, j in [lo, hi] of its {i_lo, i_hi, j_lo,
/// j_hi}: the 2D twin of box_grid()'s boxes.
using Box2d = std::array<int, 4>;

/// The input of box_grid_2d(): the grid, the faces' tags (one column per box), the curve group.
struct BoxGrid2d
{
    Eigen::MatrixXd V;
    Eigen::MatrixXi F;
    MatrixSi tags;
    std::vector<std::string> names;
    Eigen::MatrixXd CV = Eigen::MatrixXd(0, 2);
    Eigen::MatrixXi CE = Eigen::MatrixXi(0, 2);
};

/// The 2D twin of box_grid(): [-1, 1]^2 in 8^2 squares of edge 0.25 (point_grid_2d()'s grid,
/// each square split along its diagonal from (i, j) to (i + 1, j + 1)), the squares of each named
/// box tagged by its name, every other square ambient; a curve group along `curve` (none if
/// empty), registered as the tag "curve". Boxes do not overlap.
BoxGrid2d box_grid_2d(
    const std::vector<std::pair<std::string, Box2d>>& boxes,
    const GridPolyline2d& curve = {})
{
    const int n = 8;
    const auto vid = [&](const int i, const int j) { return i + (n + 1) * j; };
    BoxGrid2d g;
    g.V.resize((n + 1) * (n + 1), 2);
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) g.V.row(vid(i, j)) = grid_point_2d({{i, j}}).transpose();
    }
    g.F.resize(2 * n * n, 3);
    g.tags.resize(2 * n * n, Eigen::Index(std::max<size_t>(1, boxes.size())));
    for (const auto& [name, box] : boxes) g.names.push_back(name);
    int r = 0;
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            for (size_t b = 0; b < boxes.size(); ++b) {
                const Box2d& q = boxes[b].second;
                if (i < q[0] || i > q[1] || j < q[2] || j > q[3]) continue;
                g.tags.coeffRef(r, Eigen::Index(b)) = 1;
                g.tags.coeffRef(r + 1, Eigen::Index(b)) = 1;
            }
            g.F.row(r++) << vid(i, j), vid(i + 1, j), vid(i + 1, j + 1);
            g.F.row(r++) << vid(i, j), vid(i + 1, j + 1), vid(i, j + 1);
        }
    }
    if (!curve.empty()) {
        g.CV.resize(Eigen::Index(curve.size()), 2);
        g.CE.resize(Eigen::Index(curve.size() - 1), 2);
        for (size_t k = 0; k < curve.size(); ++k) {
            g.CV.row(Eigen::Index(k)) = grid_point_2d(curve[k]).transpose();
            if (k + 1 < curve.size()) g.CE.row(Eigen::Index(k)) << int(k), int(k + 1);
        }
    }
    return g;
}

/// The distance from p to box_grid_2d()'s box `b`: the twin of box_distance().
double box_distance_2d(const Vector2d& p, const Box2d& b)
{
    double s = 0.;
    for (int a = 0; a < 2; ++a) {
        const double lo = b[size_t(2 * a)] * 0.25 - 1., hi = (b[size_t(2 * a + 1)] + 1) * 0.25 - 1.;
        const double e = std::max({lo - p[a], 0., p[a] - hi});
        s += e * e;
    }
    return std::sqrt(s);
}

/// Captures the log while it lives, the sink removed on every way out.
struct LogCapture2d
{
    std::ostringstream log;
    std::shared_ptr<spdlog::sinks::ostream_sink_mt> sink =
        std::make_shared<spdlog::sinks::ostream_sink_mt>(log);
    LogCapture2d() { wmtk::logger().sinks().push_back(sink); }
    ~LogCapture2d()
    {
        auto& s = wmtk::logger().sinks();
        s.erase(std::remove(s.begin(), s.end(), sink), s.end());
    }
};

/// The steps the 2D branch of topological_offset() runs, driven directly to read the mesh, on
/// box_grid_2d(): `j`'s keys (its offsets among them), each entry's selection parsed as the
/// driver parses it, the construction, the field, and with `optimize` the loop
/// (optimize_offset()), optimize_offset `optimize` unless `j` sets it. The 2D twin of
/// construct_offsets() and of topological_offset() on box_grid(). `log`, when given, receives
/// the run's log.
std::unique_ptr<TopoOffsetTriMesh> run_offsets_2d(
    const BoxGrid2d& g,
    const nlohmann::json& j,
    const bool optimize,
    std::string* log = nullptr)
{
    Eigen::MatrixXd box(2, 2);
    box << -1., -1., 1., 1.;
    nlohmann::json k = j;
    if (!k.contains("num_threads")) k["num_threads"] = 0;
    if (!k.contains("throw_on_nonconvergence")) k["throw_on_nonconvergence"] = false;
    if (!k.contains("optimize_offset")) k["optimize_offset"] = optimize;
    // the mesh holds a reference to its parameters: keep them alive with it
    static std::vector<std::unique_ptr<Parameters>> params;
    params.push_back(std::make_unique<Parameters>(construction_params(k, box)));
    auto mesh = std::make_unique<TopoOffsetTriMesh>(*params.back(), 0);
    LogCapture2d capture;
    const auto keep_log = [&]() {
        if (log) *log = capture.log.str();
    };
    try {
        mesh->init_from_image(g.V, g.F, g.tags, g.CV, g.CE, g.names, "curve");
        for (Parameters::Offset& o : mesh->m_offset_params.offsets)
            o.expression = parse(o.selection, mesh->m_tag_name_to_id);
        mesh->m_offset_params.parse_protected_tags(mesh->m_tag_name_to_id);
        mesh->label_input_complex();
        mesh->init_input_complex_bvh();
        mesh->consolidate_mesh();
        const std::filesystem::path out =
            std::filesystem::temp_directory_path() / "wmtk_offset_several_2d";
        mesh->construct_offset(out);
        mesh->init_offset_potential();
        if (optimize) mesh->optimize_offset(out);
    } catch (...) {
        keep_log();
        throw;
    }
    keep_log();
    return mesh;
}

/// The faces of a 2D mesh carrying `tag`, each as its corners' positions in sorted order: a
/// face's identity across two runs that number the vertices differently. The twin of
/// cells_tagged().
using FaceCorners2d = std::array<std::array<double, 2>, 3>;
std::set<FaceCorners2d> faces_tagged_2d(const TopoOffsetTriMesh& m, const std::string& tag)
{
    const auto it = m.m_tag_name_to_id.find(tag);
    REQUIRE(it != m.m_tag_name_to_id.end());
    std::set<FaceCorners2d> out;
    for (const auto& f : m.get_faces()) {
        const size_t fid = f.fid(m);
        if (!m.m_face_attribute[fid].tags.count(it->second)) continue;
        FaceCorners2d c;
        const auto vs = m.oriented_tri_vids(fid);
        for (int k = 0; k < 3; ++k) {
            const Vector2d& p = m.m_vertex_attribute[vs[size_t(k)]].m_posf;
            c[size_t(k)] = {{p[0], p[1]}};
        }
        std::sort(c.begin(), c.end());
        out.insert(c);
    }
    return out;
}

/// The front of `tag`'s band: the corners its faces share with ambient faces, off the box `b`, as
/// distances to it. The twin of front_distances().
std::vector<double>
front_distances_2d(const TopoOffsetTriMesh& m, const std::string& tag, const Box2d& b)
{
    std::set<std::array<double, 2>> ambient;
    for (const auto& f : m.get_faces()) {
        const size_t fid = f.fid(m);
        if (!m.m_face_attribute[fid].tags.count(0)) continue;
        for (const size_t v : m.oriented_tri_vids(fid)) {
            const Vector2d& p = m.m_vertex_attribute[v].m_posf;
            ambient.insert({{p[0], p[1]}});
        }
    }
    std::set<std::array<double, 2>> front;
    for (const FaceCorners2d& c : faces_tagged_2d(m, tag)) {
        for (const auto& q : c) {
            if (ambient.count(q)) front.insert(q);
        }
    }
    std::vector<double> d;
    for (const auto& q : front) {
        const double x = box_distance_2d(Vector2d(q[0], q[1]), b);
        if (x > 0.) d.push_back(x);
    }
    return d;
}

/// One entry of offsets as the json gives it.
nlohmann::json offset_entry_2d(const std::string& selection, const double target)
{
    return {
        {"selection", selection},
        {"output_tags", {selection + "_band"}},
        {"target_distance", target}};
}

} // namespace

TEST_CASE("several-offsets-as-alone-2d", "[offset][2d]")
{
    // The 2D twin of several-offsets-as-alone, on the construction (driven directly): three
    // bodies, each two squares from the next, offset in one march; each entry's band is the one a
    // run of that entry alone makes -- the same faces at the same positions -- and takes its own
    // output tags. Each entry decides its fallback itself (marching_tris()): every outer end is a
    // grid edge (0.25) or more from its body, so a at 0.1 and c at 0.2 are traced to, and b at
    // 0.3 falls back to half of 0.25.
    const std::vector<std::pair<std::string, Box2d>> boxes = {
        {"a", {{1, 2, 1, 2}}},
        {"b", {{5, 6, 1, 2}}},
        {"c", {{1, 2, 5, 6}}}};
    const BoxGrid2d g = box_grid_2d(boxes);
    const std::vector<double> D = {0.1, 0.3, 0.2};
    nlohmann::json all = nlohmann::json::array();
    for (size_t k = 0; k < boxes.size(); ++k) all.push_back(offset_entry_2d(boxes[k].first, D[k]));
    std::string log;
    const auto joint = run_offsets_2d(g, {{"offsets", all}}, false, &log);
    // Each entry's own construction line, and its own trace.
    CHECK(log.find("[construction] offsets[0]: construction_mode") != std::string::npos);
    CHECK(log.find("[construction] offsets[2]: construction_mode") != std::string::npos);
    CHECK(log.find("D = each entry's, above") != std::string::npos);
    for (size_t k = 0; k < boxes.size(); ++k) {
        const std::string band = boxes[k].first + "_band";
        INFO("offsets[" << k << "] " << boxes[k].first << " at " << D[k]);
        CHECK(joint->m_construction_distances[k] == (D[k] < 0.25 ? D[k] : 0.125));
        const auto faces = faces_tagged_2d(*joint, band);
        CHECK(!faces.empty());
        const auto alone = run_offsets_2d(g, {{"offsets", nlohmann::json::array({all[k]})}}, false);
        CHECK(faces == faces_tagged_2d(*alone, band));
        const double traced = D[k] < 0.25 ? D[k] : 0.125;
        size_t n_outer = 0;
        for (const FaceCorners2d& c : faces) {
            for (const auto& q : c) {
                const double d = box_distance_2d(Vector2d(q[0], q[1]), boxes[k].second);
                if (d == 0.) continue; // on the body
                ++n_outer;
                CHECK(std::abs(d - traced) <= 0.01 * traced);
            }
        }
        CHECK(n_outer > 0);
        // No band face of this entry carries another entry's output tag.
        for (size_t o = 0; o < boxes.size(); ++o) {
            if (o == k) continue;
            for (const FaceCorners2d& c : faces_tagged_2d(*joint, boxes[o].first + "_band")) {
                CHECK(faces.count(c) == 0);
            }
        }
    }
    // The comparison tells positions apart: a alone at c's distance is not a's band.
    nlohmann::json a_at_c = all[0];
    a_at_c["target_distance"] = D[2];
    CHECK(
        faces_tagged_2d(*joint, "a_band") !=
        faces_tagged_2d(
            *run_offsets_2d(g, {{"offsets", nlohmann::json::array({a_at_c})}}, false),
            "a_band"));
}

TEST_CASE("several-offsets-touch-2d", "[offset][2d]")
{
    // The 2D twin of several-offsets-touch: entries that share faces are refused
    // (label_input_complex()); b's squares next to a's share only their vertices, and the two
    // touch (refused until 2026-12-03). One square apart,
    // a's and b's vertices are joined by grid edges; the simplicial embedding splits them, and
    // the two bands come out apart -- no vertex in both -- each within half of such an edge
    // (0.125 from both), so a target of 0.1 is still traced to.
    const auto run = [](const Box2d& b) {
        return run_offsets_2d(
            box_grid_2d({{"a", {{1, 2, 1, 2}}}, {"b", b}}),
            {{"offsets",
              nlohmann::json::array({offset_entry_2d("a", 0.1), offset_entry_2d("b", 0.1)})}},
            false);
    };
    REQUIRE_NOTHROW(run({{3, 4, 1, 2}}));
    const Box2d b = {{4, 5, 1, 2}};
    std::unique_ptr<TopoOffsetTriMesh> out;
    REQUIRE_NOTHROW(out = run(b));
    std::set<std::array<double, 2>> corners_a;
    for (const FaceCorners2d& c : faces_tagged_2d(*out, "a_band"))
        corners_a.insert(c.begin(), c.end());
    size_t n_b = 0, n_b_outer = 0;
    for (const FaceCorners2d& c : faces_tagged_2d(*out, "b_band")) {
        ++n_b;
        for (const auto& q : c) {
            CHECK(corners_a.count(q) == 0);
            const double d = box_distance_2d(Vector2d(q[0], q[1]), b);
            if (d > 0.) {
                ++n_b_outer;
                CHECK(std::abs(d - 0.1) <= 0.01 * 0.1);
            }
        }
    }
    CHECK(!corners_a.empty());
    CHECK(n_b > 0);
    CHECK(n_b_outer > 0);
}

TEST_CASE("several-offsets-own-band-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of several-offsets-own-band: a band face is read at its own band's piece
    // (face_piece(): the entry its tags name), and a face the clean-up would take into a band at
    // that band's. Boxes a and b 0.5 apart, both outward, their level sets overlapping: through
    // the loop every corner of a's band within its target + front_conv of a, of b's of b, and no
    // vertex in both.
    const auto [delta_a, delta_b] =
        GENERATE(std::pair<double, double>{0.3, 0.3}, std::pair<double, double>{0.1, 0.45});
    INFO("a at " << delta_a << ", b at " << delta_b);
    const double conv_a = 0.1 * delta_a, conv_b = 0.1 * delta_b; // front_conv_rel's default
    const Box2d a = {{2, 2, 3, 4}}, b = {{5, 5, 3, 4}};
    const BoxGrid2d g = box_grid_2d({{"a", a}, {"b", b}});
    const auto mesh = run_offsets_2d(
        g,
        {{"offsets",
          nlohmann::json::array({offset_entry_2d("a", delta_a), offset_entry_2d("b", delta_b)})},
         {"max_rounds", 8},
         {"num_threads", 1}},
        true);
    std::set<std::array<double, 2>> corners_a;
    for (const FaceCorners2d& f : faces_tagged_2d(*mesh, "a_band")) {
        for (const auto& q : f) {
            corners_a.insert(q);
            CHECK(box_distance_2d(Vector2d(q[0], q[1]), a) <= delta_a + conv_a);
        }
    }
    size_t n_b = 0;
    for (const FaceCorners2d& f : faces_tagged_2d(*mesh, "b_band")) {
        ++n_b;
        for (const auto& q : f) {
            CHECK(corners_a.count(q) == 0);
            CHECK(box_distance_2d(Vector2d(q[0], q[1]), b) <= delta_b + conv_b);
        }
    }
    CHECK(!corners_a.empty());
    CHECK(n_b > 0);
}

TEST_CASE("label-growth-two-bands-2d", "[offset][2d]")
{
    // The 2D twin of label-growth-two-bands-3d: two offsets whose level sets overlap, squares a
    // and b 0.5 apart, each offset to delta by label growth alone (no loop). Each band is a
    // region of its own, so growth keeps them apart as the march made them: no vertex in both
    // bands, and every corner of a band within its own level set, up to the march's placement
    // tolerance (1%). Since 2026-12-01 an edge between two band triangles of different entries
    // is released as in 3D (edge_bounds_regions(): a band triangle's regions are its protected
    // tags alone); this checks the bands stay apart under that rule.
    const double delta = GENERATE(0.2, 0.3, 0.4);
    INFO("delta " << delta);
    const Box2d a = {{2, 2, 3, 4}}, b = {{5, 5, 3, 4}};
    const auto mesh = run_offsets_2d(
        box_grid_2d({{"a", a}, {"b", b}}),
        {{"offsets",
          nlohmann::json::array({offset_entry_2d("a", delta), offset_entry_2d("b", delta)})},
         {"label_growth", true},
         {"num_threads", 1}},
        false);
    std::set<std::array<double, 2>> corners_a;
    for (const FaceCorners2d& f : faces_tagged_2d(*mesh, "a_band")) {
        for (const auto& q : f) {
            corners_a.insert(q);
            CHECK(box_distance_2d(Vector2d(q[0], q[1]), a) < 1.01 * delta);
        }
    }
    size_t n_b = 0;
    for (const FaceCorners2d& f : faces_tagged_2d(*mesh, "b_band")) {
        ++n_b;
        for (const auto& q : f) {
            CHECK(corners_a.count(q) == 0);
            CHECK(box_distance_2d(Vector2d(q[0], q[1]), b) < 1.01 * delta);
        }
    }
    CHECK(!corners_a.empty());
    CHECK(n_b > 0);
}

TEST_CASE("several-offsets-absolute-front-conv-2d", "[offset][2d]")
{
    // The 2D twin of several-offsets-absolute-front-conv, on a 2D box: an absolute front_conv is
    // one length for every piece; entries of different distances take front_conv_rel, each bar
    // its own distance's fraction (Parameters::init(), shared). Equal distances keep it; the
    // range of the second entry's distance, below, at and above the first's.
    Eigen::MatrixXd V(2, 2);
    V << 0, 0, 3, 4;
    const auto with = [&](const double d1, const nlohmann::json& conv) {
        nlohmann::json j = {
            {"offsets",
             nlohmann::json::array(
                 {{{"selection", "a"}, {"target_distance", 0.5}},
                  {{"selection", "b"}, {"target_distance", d1}}})}};
        j.update(conv);
        return construction_params(j, V);
    };
    for (const double d1 : {0.25, 0.6, 2.}) {
        INFO("second entry at " << d1);
        CHECK_THROWS(with(d1, {{"front_conv", 0.05}}));
        const Parameters rel = with(d1, {{"front_conv_rel", 0.1}});
        CHECK(rel.target_distance == std::min(0.5, d1)); // the run's: the smallest entry's
        CHECK(rel.front_conv == Catch::Approx(0.1 * std::min(0.5, d1)));
    }
    const Parameters same = with(0.5, {{"front_conv", 0.05}});
    CHECK(same.front_conv == 0.05);
}

TEST_CASE("several-offsets-solid-and-curve-2d", "[offset][2d]")
{
    // The 2D twin of several-offsets-solid-and-curve: entries of different kinds in one run, a
    // solid (a face tag, entering as its boundary segments, with a side) and the curve group (a
    // curve: segments, no side), each entry its own distance engine (init_input_complex_bvh(),
    // offset_distance()). Each band is the one its entry makes alone. 3D also refuses one entry
    // mixing the kinds ("a | rod"); 2D refuses no mix (its primitives are all segments and
    // points), and the curve group in an expression selects no face, so 2D has no twin of that
    // half.
    const GridPolyline2d curve = {{{1, 6}}, {{2, 6}}, {{3, 6}}, {{4, 6}}, {{5, 6}}};
    const BoxGrid2d g = box_grid_2d({{"a", {{1, 2, 1, 2}}}}, curve);
    const nlohmann::json a = offset_entry_2d("a", 0.1);
    const nlohmann::json r = offset_entry_2d("curve", 0.1);
    const auto joint = run_offsets_2d(g, {{"offsets", nlohmann::json::array({a, r})}}, false);
    CHECK(joint->m_offset_curves.size() == 2);
    CHECK_FALSE(joint->offset_curves(0)); // the solid
    CHECK(joint->offset_curves(1)); // the curve
    CHECK(!faces_tagged_2d(*joint, "a_band").empty());
    CHECK(!faces_tagged_2d(*joint, "curve_band").empty());
    CHECK(
        faces_tagged_2d(*joint, "a_band") ==
        faces_tagged_2d(
            *run_offsets_2d(g, {{"offsets", nlohmann::json::array({a})}}, false),
            "a_band"));
    CHECK(
        faces_tagged_2d(*joint, "curve_band") ==
        faces_tagged_2d(
            *run_offsets_2d(g, {{"offsets", nlohmann::json::array({r})}}, false),
            "curve_band"));
}

TEST_CASE("several-offsets-optimize-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of several-offsets-optimize: several entries run the optimization, an input
    // complex of several connected pieces, each its entry's.
    const auto mesh = run_offsets_2d(
        box_grid_2d({{"a", {{1, 2, 1, 2}}}, {"b", {{5, 6, 1, 2}}}}),
        {{"offsets", nlohmann::json::array({offset_entry_2d("a", 0.1), offset_entry_2d("b", 0.1)})},
         {"max_rounds", 1}},
        true);
    CHECK(mesh->m_region_offset == std::vector<int>{0, 1});
    CHECK(!faces_tagged_2d(*mesh, "a_band").empty());
    CHECK(!faces_tagged_2d(*mesh, "b_band").empty());
}

TEST_CASE("several-offsets-optimize-distances-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of several-offsets-optimize-distances: each piece its own target distance in
    // the optimization -- its field, the band term's distance and integral, the settle tests' bar
    // (front_conv_rel of its distance): place_piece(). Two boxes 0.5 apart, a at 0.1, b at 0.2:
    // both fronts at their own targets and converged; then b one square at 0.3, above the
    // maximum marchable distance (constructed at 0.125), a 0.5 away, whose band over the whole
    // complex 3D measured reaching around a (each piece's own integral, init_band_exact()).
    // Under EXPERIMENTAL_band_volume_rule "exact_swept", the default, each piece's swept change
    // (TopoOffsetTriMesh, EXACT SWEPT CHANGE, several entries): read at the moving vertex's piece,
    // b's front ended at 0.278 (3D's at 0.252 from 455ab9ba66). Under the settle test, whose
    // tests read each piece's integral.
    const auto run = [&](const Box2d& a, const Box2d& b, const double db) {
        return run_offsets_2d(
            box_grid_2d({{"a", a}, {"b", b}}),
            {{"offsets",
              nlohmann::json::array({offset_entry_2d("a", 0.1), offset_entry_2d("b", db)})},
             {"max_rounds", 5}},
            true);
    };
    {
        const Box2d a = {{1, 2, 1, 2}}, b = {{5, 6, 1, 2}};
        const auto mesh = run(a, b, 0.2);
        CHECK(mesh->m_converged);
    }
    {
        const Box2d a1 = {{1, 2, 3, 3}}, b1 = {{5, 5, 3, 3}};
        const auto mesh = run(a1, b1, 0.3);
        CHECK(mesh->m_converged);
    }
}

TEST_CASE("several-offsets-solid-and-curve-optimize-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of several-offsets-solid-and-curve-optimize: the same two entries through the
    // optimization, each piece its own field and integral, so the curve's band is not read
    // against the solid's segments. Both bands at their targets: their front vertices within 10%
    // of 0.1 from their own input.
    const GridPolyline2d curve = {{{1, 6}}, {{2, 6}}, {{3, 6}}, {{4, 6}}, {{5, 6}}};
    const auto mesh = run_offsets_2d(
        box_grid_2d({{"a", {{1, 2, 1, 2}}}}, curve),
        {{"offsets",
          nlohmann::json::array({offset_entry_2d("a", 0.1), offset_entry_2d("curve", 0.1)})},
         {"max_rounds", 5}},
        true);
    const std::vector<double> da = front_distances_2d(*mesh, "a_band", {{1, 2, 1, 2}});
    REQUIRE(!da.empty());
    for (const double d : da) {
        CHECK(d >= 0.09);
        CHECK(d <= 0.11);
    }
    // the curve: x in [-0.75, 0.25] at y = 0.5
    const auto curve_distance = [](const std::array<double, 2>& q) {
        const double x = std::clamp(q[0], -0.75, 0.25);
        return (Vector2d(q[0], q[1]) - Vector2d(x, 0.5)).norm();
    };
    std::set<std::array<double, 2>> ambient;
    for (const auto& f : mesh->get_faces()) {
        const size_t fid = f.fid(*mesh);
        if (!mesh->m_face_attribute[fid].tags.count(0)) continue;
        for (const size_t v : mesh->oriented_tri_vids(fid)) {
            const Vector2d& p = mesh->m_vertex_attribute[v].m_posf;
            ambient.insert({{p[0], p[1]}});
        }
    }
    size_t n = 0;
    for (const FaceCorners2d& c : faces_tagged_2d(*mesh, "curve_band")) {
        for (const auto& q : c) {
            if (!ambient.count(q)) continue;
            ++n;
            CHECK(curve_distance(q) >= 0.09);
            CHECK(curve_distance(q) <= 0.11);
        }
    }
    CHECK(n > 0);
}

TEST_CASE("several-offsets-place-readers-2d", "[offset][2d]")
{
    // Several entries: every reader of a distance or a bar at a place reads its piece's
    // (place_piece()): the piece's entry (m_region_offset), its target (region_delta(),
    // vertex_delta()), its field (potential_for()), its bar (front_conv_of(): front_conv_rel of the
    // entry's target_distance; front_conv_frac_of(): that over the target), the vertex measure
    // (front_vertex_conv_ratio()), the vertex error (band_vertex_distance_error(), from its own
    // piece) and the chord measure (edge_offset_term()). As in 3D. Two squares 0.5 apart, a at 0.1,
    // b at 0.3 (constructed at 0.125), before the loop.
    const Box2d a = {{1, 2, 1, 2}}, b = {{5, 6, 1, 2}};
    auto mesh = run_offsets_2d(
        box_grid_2d({{"a", a}, {"b", b}}),
        {{"offsets",
          nlohmann::json::array({offset_entry_2d("a", 0.1), offset_entry_2d("b", 0.3)})}},
        false);
    mesh->label_offset_boundary(); // as optimize_offset() does before the loop
    mesh->assign_band_regions();
    const double rel = mesh->m_offset_params.front_conv_rel;
    REQUIRE(mesh->m_offset_params.target_distance == 0.1); // the run's: the smallest entry's
    REQUIRE(mesh->m_region_offset.size() == 2);
    // the front vertices of each band, by their distance to its box
    std::array<std::vector<size_t>, 2> front;
    for (const auto& v : mesh->get_vertices()) {
        const size_t vid = v.vid(*mesh);
        if (!mesh->m_vertex_extra[vid].m_is_on_offset) continue;
        const Vector2d& p = mesh->m_vertex_attribute[vid].m_posf;
        front[box_distance_2d(p, a) < box_distance_2d(p, b) ? 0 : 1].push_back(vid);
    }
    REQUIRE(!front[0].empty());
    REQUIRE(!front[1].empty());
    for (int e = 0; e < 2; ++e) {
        const double target = e == 0 ? 0.1 : 0.3;
        const Box2d& box = e == 0 ? a : b;
        INFO("entry " << e);
        for (const size_t v : front[size_t(e)]) {
            const int r = mesh->place_piece(&v, 1);
            REQUIRE(r >= 0);
            CHECK(mesh->m_region_offset[size_t(r)] == e);
            CHECK(mesh->vertex_delta(v) == target);
            CHECK(mesh->front_conv_of(r) == rel * target);
            CHECK(mesh->front_conv_frac_of(r) == Catch::Approx(rel));
            const Vector2d& p = mesh->m_vertex_attribute[v].m_posf;
            CHECK(mesh->potential_for(v).delta() == target); // the fields stay built
            CHECK(
                mesh->front_vertex_conv_ratio(v) ==
                Catch::Approx(std::abs(mesh->potential_for(v).relative_residual(p)) / rel));
            CHECK(
                mesh->band_vertex_distance_error(v) ==
                Catch::Approx(std::abs(box_distance_2d(p, box) - target)).margin(1e-12));
        }
    }
    // A chord of b's front: its measure in b's bar, the piece-less form in the run's.
    for (const auto& c : mesh->offset_surface_edges()) {
        const int r = mesh->place_piece(c.data(), 2);
        if (r < 0 || mesh->m_region_offset[size_t(r)] != 1) continue;
        const auto& VA = mesh->m_vertex_attribute;
        const OffsetPotential2D& pot = mesh->potential_for_edge(c[0], c[1]);
        const double in_piece = mesh->edge_offset_term(pot, VA[c[0]].m_posf, VA[c[1]].m_posf, r);
        const double in_run = mesh->edge_offset_term(pot, VA[c[0]].m_posf, VA[c[1]].m_posf);
        CHECK(mesh->edge_offset_term(c[0], c[1]) == in_piece);
        CHECK(in_piece == Catch::Approx(in_run));
    }
}

TEST_CASE("several-offsets-isolated-point-2d", "[offset][2d]")
{
    // hold_curves_and_points() per entry of offsets: the isolated points of every entry without
    // faces (offset_curves()) are anchored at an input point's radius (feature_envelope_ratio x
    // envelope_size), whatever the other entries hold. As in 3D. A point entry: "a & b", where
    // the squares a and b touch at one corner, selects that vertex alone (label_offset()), beside
    // a solid entry c. The corner is also a junction of the tracked region boundaries, anchored
    // at the order-2 radius; the point keeps the smaller radius (anchor_feature_point()), so it
    // is the feature radius when that is the smaller. The two ratios each against the other, and
    // the point entry alone. Before the per-entry rule, an input complex with faces (c's)
    // anchored no isolated point: the corner kept the order-2 radius.
    struct Case
    {
        double feature, order2;
    };
    const Case c = GENERATE(Case{0.01, 1.}, Case{1., 0.01}, Case{1., 1.});
    const bool with_solid = GENERATE(true, false);
    INFO(
        "feature_envelope_ratio " << c.feature << ", order2_envelope_ratio " << c.order2
                                  << (with_solid ? ", beside the solid c" : ", alone"));
    nlohmann::json offsets = nlohmann::json::array();
    if (with_solid) offsets.push_back(offset_entry_2d("c", 0.1));
    offsets.push_back(
        {{"selection", "a & b"}, {"output_tags", {"p_band"}}, {"target_distance", 0.1}});
    const auto mesh = run_offsets_2d(
        box_grid_2d({{"a", {{2, 2, 2, 2}}}, {"b", {{3, 3, 3, 3}}}, {"c", {{6, 6, 6, 6}}}}),
        {{"offsets", offsets},
         {"feature_envelope_ratio", c.feature},
         {"order2_envelope_ratio", c.order2}},
        false);
    const size_t p = vertex_at_2d(*mesh, grid_point_2d({{3, 3}}));
    CHECK(mesh->m_vertex_extra[p].label == 1);
    CHECK(mesh->offset_of(p) == (with_solid ? 1 : 0));
    CHECK(mesh->offset_curves(mesh->offset_of(p)));
    REQUIRE(anchored_2d(*mesh, p));
    const size_t f = mesh->m_feature_point_attribute[p].m_feature_point_id;
    const double eps = mesh->m_offset_params.envelope_size;
    CHECK(mesh->m_feature_point_radius[f] == std::min(c.feature, c.order2) * eps);
    CHECK(!faces_tagged_2d(*mesh, "p_band").empty());
    // c's corners are on its edges: no isolated point, and no junction either.
    if (with_solid) {
        CHECK_FALSE(mesh->offset_curves(0));
        CHECK_FALSE(anchored_2d(*mesh, vertex_at_2d(*mesh, grid_point_2d({{6, 6}}))));
    }
}

TEST_CASE("offsets-curve-in-expression-2d", "[offset][2d]")
{
    // The 2D twin of offsets-face-tags-in-expression: the curve group in an expression means what
    // it means alone (label_offset()). "a | curve" is the solid a and the curve, one input -- a's
    // faces and the curve's edges -- and its band the band of both; "a & curve" the curve's edges
    // that bound a's faces. Until 2026-11 the curve group in an expression selected nothing,
    // silently: no face carries it. An empty list makes no offset (Parameters, shared).
    const auto label_1 = [](const TopoOffsetTriMesh& m) {
        std::set<std::array<double, 2>> out;
        for (const auto& v : m.get_vertices()) {
            if (m.m_vertex_extra[v.vid(m)].label != 1) continue;
            const Vector2d& p = m.m_vertex_attribute[v.vid(m)].m_posf;
            out.insert({{p[0], p[1]}});
        }
        return out;
    };
    const auto at = [](const int i, const int j) {
        const Vector2d p = grid_point_2d({{i, j}});
        return std::array<double, 2>{{p[0], p[1]}};
    };
    const auto entry = [](const std::string& selection) {
        return nlohmann::json::array(
            {{{"selection", selection}, {"output_tags", {"band"}}, {"target_distance", 0.1}}});
    };
    {
        // the curve 0.75 above a, x in [-0.75, 0.25] at y = 0.5
        const BoxGrid2d g = box_grid_2d(
            {{"a", {{1, 2, 1, 2}}}},
            {{{1, 6}}, {{2, 6}}, {{3, 6}}, {{4, 6}}, {{5, 6}}});
        const auto out = run_offsets_2d(g, {{"offsets", entry("a | curve")}}, false);
        std::set<std::array<double, 2>> want;
        for (int i = 1; i <= 3; ++i)
            for (int j = 1; j <= 3; ++j) want.insert(at(i, j)); // a's 3 x 3 vertices
        for (int i = 1; i <= 5; ++i) want.insert(at(i, 6)); // the curve's 5
        CHECK(label_1(*out) == want);
        // The band of the union: the bands each makes alone, together.
        std::set<FaceCorners2d> both =
            faces_tagged_2d(*run_offsets_2d(g, {{"offsets", entry("a")}}, false), "band");
        for (const FaceCorners2d& c :
             faces_tagged_2d(*run_offsets_2d(g, {{"offsets", entry("curve")}}, false), "band"))
            both.insert(c);
        CHECK(faces_tagged_2d(*out, "band") == both);
    }
    {
        // the curve along a's top side and on past it, x in [-0.75, 0.25] at y = -0.25
        const BoxGrid2d g = box_grid_2d(
            {{"a", {{1, 2, 1, 2}}}},
            {{{1, 3}}, {{2, 3}}, {{3, 3}}, {{4, 3}}, {{5, 3}}});
        const auto out = run_offsets_2d(g, {{"offsets", entry("a & curve")}}, false);
        CHECK(label_1(*out) == std::set<std::array<double, 2>>{at(1, 3), at(2, 3), at(3, 3)});
    }
    Eigen::MatrixXd box(2, 2);
    box << -1., -1., 1., 1.;
    REQUIRE_THROWS_WITH(
        construction_params({{"offsets", nlohmann::json::array()}}, box),
        Catch::Matchers::ContainsSubstring("at least one offset"));
}

namespace {
/// box_grid_2d()'s grid as the driver reads it (grid_2d()): the squares of each named box tagged
/// by its name, every other square ambient, and a curve group along `curve` (none if empty),
/// selected as "EnvelopeSurface" on the memory route. The input of the -run-2d twins.
MeshData box_mesh_2d(
    const std::vector<std::pair<std::string, Box2d>>& boxes,
    const GridPolyline2d& curve = {})
{
    return grid_2d(
        {},
        curve.empty() ? std::vector<GridPolyline2d>() : std::vector<GridPolyline2d>{curve},
        [boxes](const Vector2d& c) -> std::string {
            const int i = int(std::floor((c[0] + 1.) / 0.25)),
                      j = int(std::floor((c[1] + 1.) / 0.25));
            for (const auto& [name, b] : boxes) {
                if (i >= b[0] && i <= b[1] && j >= b[2] && j <= b[3]) return name;
            }
            return "";
        });
}

/// The triangles of a 2D result carrying `tag`, each as its corners' positions in sorted order:
/// the twin of cells_tagged().
std::set<FaceCorners2d> result_faces_tagged_2d(const MeshData& m, const std::string& tag)
{
    const auto& block = m.cells.at(CellType::Triangle);
    const auto& tags = block.attributes.at("tags");
    const auto it = std::find(tags.labels.begin(), tags.labels.end(), tag);
    REQUIRE(it != tags.labels.end());
    const Eigen::Index col = Eigen::Index(it - tags.labels.begin());
    const auto member = tags.integers();
    std::set<FaceCorners2d> out;
    for (Eigen::Index r = 0; r < block.connectivity.rows(); ++r) {
        if (member(r, col) == 0) continue;
        FaceCorners2d c;
        for (int k = 0; k < 3; ++k) {
            const auto p = m.V.row(block.connectivity(r, k));
            c[size_t(k)] = {{p(0), p(1)}};
        }
        std::sort(c.begin(), c.end());
        out.insert(c);
    }
    return out;
}

/// The corners of a 2D result's ambient triangles.
std::set<std::array<double, 2>> result_ambient_corners_2d(const MeshData& out)
{
    std::set<std::array<double, 2>> ambient;
    for (const FaceCorners2d& c : result_faces_tagged_2d(out, "ambient"))
        ambient.insert(c.begin(), c.end());
    return ambient;
}

/// The front of `tag`'s band in a 2D result: the corners its triangles share with ambient ones,
/// off the box `b`, as distances to it. The twin of front_distances().
std::vector<double>
result_front_distances_2d(const MeshData& out, const std::string& tag, const Box2d& b)
{
    const std::set<std::array<double, 2>> ambient = result_ambient_corners_2d(out);
    std::set<std::array<double, 2>> front;
    for (const FaceCorners2d& c : result_faces_tagged_2d(out, tag)) {
        for (const auto& q : c) {
            if (ambient.count(q)) front.insert(q);
        }
    }
    std::vector<double> d;
    for (const auto& q : front) {
        const double x = box_distance_2d(Vector2d(q[0], q[1]), b);
        if (x > 0.) d.push_back(x);
    }
    return d;
}

/// One construction-only 2D run through the driver with these offsets: the twin of
/// construct_offsets().
MeshData construct_offsets_2d(const MeshData& m, const nlohmann::json& offsets)
{
    return components::topological_offset::topological_offset(
               {{"input", "m"},
                {"offsets", offsets},
                {"label_growth", false}, // the march alone (growth is on by default)
                {"optimize_offset", false},
                {"num_threads", 1}},
               {{"m", m}})
        .first.at("mesh");
}

/// One optimized 2D run through the driver with these offsets and keys `j`.
ComponentResult run_offsets_driver_2d(const MeshData& m, nlohmann::json j)
{
    j["input"] = "m";
    j["num_threads"] = 1;
    j["throw_on_nonconvergence"] = false;
    return components::topological_offset::topological_offset(j, {{"m", m}});
}
} // namespace

TEST_CASE("several-offsets-as-alone-run-2d", "[offset][2d]")
{
    // The 2D twin of several-offsets-as-alone, through the driver (several-offsets-as-alone-2d
    // drives the mesh): three bodies, each two squares from the next, offset in one march; each
    // entry's band in the result is the one a run of that entry alone makes -- the same triangles
    // at the same positions -- under its own output tag and no other entry's. Every outer end is a
    // grid edge (0.25) or more from its body, so a at 0.1 and c at 0.2 are traced to, and b at
    // 0.3 falls back to half of 0.25.
    const std::vector<std::pair<std::string, Box2d>> boxes = {
        {"a", {{1, 2, 1, 2}}},
        {"b", {{5, 6, 1, 2}}},
        {"c", {{1, 2, 5, 6}}}};
    const MeshData m = box_mesh_2d(boxes);
    const std::vector<double> D = {0.1, 0.3, 0.2};
    nlohmann::json all = nlohmann::json::array();
    for (size_t k = 0; k < boxes.size(); ++k) all.push_back(offset_entry_2d(boxes[k].first, D[k]));
    const MeshData joint = construct_offsets_2d(m, all);
    for (size_t k = 0; k < boxes.size(); ++k) {
        const std::string band = boxes[k].first + "_band";
        INFO("offsets[" << k << "] " << boxes[k].first << " at " << D[k]);
        const auto faces = result_faces_tagged_2d(joint, band);
        CHECK(!faces.empty());
        CHECK(
            faces ==
            result_faces_tagged_2d(construct_offsets_2d(m, nlohmann::json::array({all[k]})), band));
        const double traced = D[k] < 0.25 ? D[k] : 0.125;
        size_t n_outer = 0;
        for (const FaceCorners2d& c : faces) {
            for (const auto& q : c) {
                const double d = box_distance_2d(Vector2d(q[0], q[1]), boxes[k].second);
                if (d == 0.) continue; // on the body
                ++n_outer;
                CHECK(std::abs(d - traced) <= 0.01 * traced);
            }
        }
        CHECK(n_outer > 0);
        for (size_t o = 0; o < boxes.size(); ++o) {
            if (o == k) continue;
            for (const FaceCorners2d& c : result_faces_tagged_2d(joint, boxes[o].first + "_band"))
                CHECK(faces.count(c) == 0);
        }
    }
    // The comparison tells positions apart: a alone at c's distance is not a's band.
    nlohmann::json a_at_c = all[0];
    a_at_c["target_distance"] = D[2];
    CHECK(
        result_faces_tagged_2d(joint, "a_band") !=
        result_faces_tagged_2d(construct_offsets_2d(m, nlohmann::json::array({a_at_c})), "a_band"));
}

TEST_CASE("growth-cut-points", "[offset][growth]")
{
    // A point nearer than l is found in the cubes around too.
    CutPoints points(1);
    for (const double x : {-.1, 5.}) points.push_back(Vector3d(x, 0, 0));
    CHECK(points.has_near(Vector3d(.5, 0, 0)));
    CHECK(points.has_near(Vector3d(-.1, .6, -.6)));
    CHECK(!points.has_near(Vector3d(1.5, 0, 0)));
    CHECK(!points.has_near(Vector3d(4, 0, 0))); // l away
    points.clear();
    CHECK(!points.has_near(Vector3d(.5, 0, 0)));
}

TEST_CASE("growth-limit-of-the-cuts-at-a-vertex-2d", "[offset][2d][growth]")
{
    // The input is the segment (4, 5) and the vertex 6; the level set f = 1 is the line y = 1 up to
    // (1, 1) and there turns up along the circle around vertex 6. The edge (7, 8) between two
    // vertices of the level set runs just above that corner, and vertex 6, opposite to it, is as
    // high as the corner: each cut at the farthest point of the edge, with the root cut after it,
    // leaves an edge that is hardly lower. The cuts at vertex 6 stopped the run with an error.
    const double r = 0.01; // how much higher vertex 8 is than the corner
    Eigen::MatrixXd V(9, 2);
    V << -4, -3, 5, -3, 5, 4, -4, 4, -2, 0, 1.2, 0, 2, 1, -1, 1, 2 - std::sqrt(1 - r * r), 1 + r;
    Eigen::MatrixXi F(12, 3);
    F << 4, 5, 7, 5, 6, 7, 7, 6, 8, 0, 1, 5, 0, 5, 4, 1, 6, 5, 1, 2, 6, 2, 8, 6, 2, 3, 8, 3, 7, 8,
        3, 4, 7, 3, 0, 4;
    MeshData m = io::geometry_data(V, F, CellType::Triangle);
    const DataMatrix<uint8_t> all = DataMatrix<uint8_t>::Ones(12, 1), one = all.topRows(1);
    m.cells.at(CellType::Triangle).attributes["tags"] = {all, std::vector<std::string>{"ambient"}};
    auto& edges = m.cells[CellType::Edge];
    edges.connectivity.resize(1, 2);
    edges.connectivity << 4, 5;
    edges.attributes["tags"] = {one, std::vector<std::string>{"a"}};
    auto& points = m.cells[CellType::Point];
    points.connectivity.resize(1, 1);
    points.connectivity << 6;
    points.attributes["tags"] = {one, std::vector<std::string>{"a"}};
    const nlohmann::json offset = {
        {"selection", "a"},
        {"output_tags", {"new"}},
        {"target_distance", 1}};
    const MeshData out = grow_offsets(
        m,
        nlohmann::json::array({offset}),
        {{"EXPERIMENTAL_t_ops_grow_tau", 1e-4},
         {"EXPERIMENTAL_t_ops_grow_max_tol", 4e-4},
         {"EXPERIMENTAL_t_ops_allow_contact",
          nlohmann::json::array({nlohmann::json::array({"new", "new"})})},
         {"length_rel", 0.05}});
    CHECK(!result_faces_tagged_2d(out, "new").empty());
}

TEST_CASE("growth-settings-2d", "[offset][2d][growth]")
{
    // The 2D twin of growth-settings.
    check_growth_settings(box_mesh_2d({{"a", {{2, 4, 2, 4}}}}), result_faces_tagged_2d);
}

TEST_CASE("growth-partial-takes-2d", "[offset][2d][growth]")
{
    // The 2D twin of growth-partial-takes.
    check_growth_partial_takes(2, result_faces_tagged_2d);
}

TEST_CASE("growth-several-offsets-2d", "[offset][2d][growth]")
{
    // The 2D twin of growth-several-offsets.
    const Box2d a = {{1, 2, 3, 4}};
    const std::map<std::string, Box2d> b = {
        {"apart", {{5, 6, 3, 4}}},
        {"touching", {{3, 4, 3, 4}}},
        {"deep", {{3, 6, 2, 5}}}};
    check_growth_several_offsets(
        [&](const std::string& where) { return box_mesh_2d({{"a", a}, {"b", b.at(where)}}); },
        result_faces_tagged_2d,
        [&](const FaceCorners2d& c, const std::string& where) {
            Vector2d x = Vector2d::Zero();
            for (const auto& q : c) x += Vector2d(q[0], q[1]) / 3.;
            return box_distance_2d(x, a) <= box_distance_2d(x, b.at(where));
        });
}

TEST_CASE("growth-input-envelope-with-a-tagged-curve-2d", "[offset][2d][growth]")
{
    // The input is a without b, two overlapping regions. A part of its boundary has only the label
    // of b, which edges off the input have too, so it gets an envelope of its own
    // (add_input_envelope()). A tagged curve far away changes no cell of the input. An edge stores
    // the curves' names before its envelopes' labels: read as they are stored, the labels gave
    // these edges the envelopes of other tags, and one label was past the last envelope.
    const auto name = [](const Vector2d& c) -> std::string {
        if (std::abs(c[0]) > 0.75 || std::abs(c[1]) > 0.5) return "";
        return c[0] > 0.25 ? "b" : c[0] < -0.25 ? "a" : "both";
    };
    // The input's cells after a remeshing.
    const auto input = [&](const std::vector<std::pair<std::string, GridPolyline2d>>& curves) {
        MeshData m = grid_2d({}, {}, name, curves);
        auto& x = m.cells.at(CellType::Triangle).attributes.at("tags");
        const auto of = x.integers();
        const auto column = [&](const std::string& n) {
            return std::find(x.labels.begin(), x.labels.end(), n) - x.labels.begin();
        };
        DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(of.rows(), 3);
        for (Eigen::Index f = 0; f < of.rows(); ++f) {
            const bool both = of(f, column("both")) != 0;
            tags(f, 0) = of(f, column("ambient")) != 0;
            tags(f, 1) = both || of(f, column("a")) != 0;
            tags(f, 2) = both || of(f, column("b")) != 0;
        }
        x = {tags, std::vector<std::string>{"ambient", "a", "b"}};
        const nlohmann::json offset = {
            {"selection", "a & !b"},
            {"output_tags", {"new"}},
            {"target_distance", 0.1}};
        const MeshData out =
            grow_offsets(m, nlohmann::json::array({offset}), {{"stop_energy", 0.1}});
        std::set<FaceCorners2d> cells = result_faces_tagged_2d(out, "a");
        for (const FaceCorners2d& c : result_faces_tagged_2d(out, "b")) cells.erase(c);
        return cells;
    };
    const auto alone = input({});
    CHECK(!alone.empty());
    CHECK(alone == input({{"curve", {{{5, 7}}, {{7, 7}}}}}));
}

TEST_CASE("several-offsets-touch-run-2d", "[offset][2d]")
{
    // The 2D twin of several-offsets-touch, through the driver: entries that share faces are
    // refused (label_input_complex()); b's squares next to a's share only their vertices, and the
    // two touch (refused until 2026-12-03). One square apart,
    // the simplicial embedding splits the grid edges between them, and the two bands come out
    // apart -- no vertex in both -- each within 0.125 of its body, so a target of 0.1 is still
    // traced to.
    const auto run = [](const Box2d& b) {
        return construct_offsets_2d(
            box_mesh_2d({{"a", {{1, 2, 1, 2}}}, {"b", b}}),
            nlohmann::json::array({offset_entry_2d("a", 0.1), offset_entry_2d("b", 0.1)}));
    };
    REQUIRE_NOTHROW(run({{3, 4, 1, 2}}));
    const Box2d b = {{4, 5, 1, 2}};
    MeshData out;
    REQUIRE_NOTHROW(out = run(b));
    std::set<std::array<double, 2>> corners_a;
    for (const FaceCorners2d& c : result_faces_tagged_2d(out, "a_band"))
        corners_a.insert(c.begin(), c.end());
    size_t n_b = 0, n_b_outer = 0;
    for (const FaceCorners2d& c : result_faces_tagged_2d(out, "b_band")) {
        ++n_b;
        for (const auto& q : c) {
            CHECK(corners_a.count(q) == 0);
            const double d = box_distance_2d(Vector2d(q[0], q[1]), b);
            if (d > 0.) {
                ++n_b_outer;
                CHECK(std::abs(d - 0.1) <= 0.01 * 0.1);
            }
        }
    }
    CHECK(!corners_a.empty());
    CHECK(n_b > 0);
    CHECK(n_b_outer > 0);
}

TEST_CASE("growth-gap-cut-due-after-the-cuts-2d", "[offset][2d][growth]")
{
    // The region b, the input, touches the forbidden region a in vertex 20. Where the boundary of a
    // leaves the input, a root cut on it leaves an edge that is forbidden to the offset, which its
    // whole was not, being past the level set. In round 2 a gap cut was due for that after the
    // cuts at a vertex, which stopped the run with an error.
    Eigen::MatrixXd V(21, 2);
    V << 0, 0, 0, 0.5, 0, 1, 0.5, 0, 0.5, 1, 1, 0, 1, 0.5, 1, 1, 0.805, 0.296, 0.506, 0.202, 0.089,
        0.922, 0.195, 0.82, 0.219, 0.52, 0.5, 0.728, 0.882, 0.826, 0.255, 0.061, 0.366, 0.099,
        0.372, 0.401, 0.534, 0.623, 0.297, 0.323, 0.415, 0.336;
    Eigen::MatrixXi F(32, 3);
    F << 11, 13, 4, 14, 6, 7, 6, 14, 18, 14, 13, 18, 4, 14, 7, 13, 14, 4, 8, 6, 18, 6, 8, 5, 8, 3,
        5, 10, 4, 2, 10, 11, 4, 1, 10, 2, 11, 10, 1, 3, 15, 0, 20, 8, 18, 12, 13, 11, 12, 11, 1, 13,
        12, 18, 16, 3, 9, 16, 15, 3, 20, 16, 9, 12, 19, 17, 19, 20, 17, 16, 19, 15, 19, 16, 20, 19,
        1, 0, 15, 19, 0, 3, 8, 9, 8, 20, 9, 17, 20, 18, 12, 17, 18, 19, 12, 1;
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(32, 3);
    for (int f = 0; f < 32; ++f) tags(f, f < 27 ? 0 : f < 29 ? 1 : 2) = 1;
    MeshData m = io::geometry_data(V, F, CellType::Triangle);
    m.cells.at(CellType::Triangle).attributes["tags"] = {
        tags,
        std::vector<std::string>{"ambient", "b", "a"}};
    const nlohmann::json offset = {
        {"selection", "b"},
        {"output_tags", {"new"}},
        {"target_distance", 0.06}};
    const MeshData out = grow_offsets(
        m,
        nlohmann::json::array({offset}),
        {{"EXPERIMENTAL_t_ops_grow_tau", 6e-5},
         {"EXPERIMENTAL_t_ops_grow_max_tol", 2.4e-4},
         {"EXPERIMENTAL_t_ops_allow_contact",
          {{"new", "region a", "forbid"},
           {"new", "curve a | ambient", "forbid"},
           {"new", "point at a, ambient", "forbid"},
           {"new", "point at a, ambient, outside", "forbid"}}},
         {"length_rel", 0.05},
         {"max_rounds", 3}});
    CHECK(!result_faces_tagged_2d(out, "new").empty());
}

TEST_CASE("several-offsets-optimize-run-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of several-offsets-optimize, through the driver: several entries run the
    // optimization, an input complex of several connected pieces, each its entry's; the result
    // json reports the one turn.
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = run_offsets_driver_2d(
            box_mesh_2d({{"a", {{1, 2, 1, 2}}}, {"b", {{5, 6, 1, 2}}}}),
            {{"offsets",
              nlohmann::json::array({offset_entry_2d("a", 0.1), offset_entry_2d("b", 0.1)})},
             {"max_rounds", 1}}));
    CHECK(!result_faces_tagged_2d(res.first.at("mesh"), "a_band").empty());
    CHECK(!result_faces_tagged_2d(res.first.at("mesh"), "b_band").empty());
    CHECK(res.second.at("optimization_metrics").at("max_grad").size() == 1);
}

TEST_CASE("several-offsets-optimize-distances-run-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of several-offsets-optimize-distances, through the driver: each piece its own
    // target distance in the optimization (place_piece()). Two boxes 0.5 apart, a at 0.1, b at
    // 0.2: both fronts at their own targets and converged; then b one square at 0.3, above the
    // maximum marchable distance (constructed at 0.125), a 0.5 away (each piece its own
    // integral). Under EXPERIMENTAL_band_volume_rule "exact_swept", the default, each piece's
    // swept change, as several-offsets-optimize-distances-2d.
    const auto run = [](const Box2d& a, const Box2d& b, const double db) {
        return run_offsets_driver_2d(
            box_mesh_2d({{"a", a}, {"b", b}}),
            {{"offsets",
              nlohmann::json::array({offset_entry_2d("a", 0.1), offset_entry_2d("b", db)})},
             {"max_rounds", 5}});
    };
    {
        const Box2d a = {{1, 2, 1, 2}}, b = {{5, 6, 1, 2}};
        const ComponentResult res = run(a, b, 0.2);
        CHECK(res.second.value("converged", false));
    }
    {
        const Box2d a1 = {{1, 2, 3, 3}}, b1 = {{5, 5, 3, 3}};
        const ComponentResult res = run(a1, b1, 0.3);
        CHECK(res.second.value("converged", false));
    }
}

namespace {
/// The keys of a run of Growth from the boxes a and c on the mesh itself (run_offsets_2d(),
/// run_offsets_3d(), then t_ops_grow()): tau and l as in grow_offsets(), max_tol off.
nlohmann::json growth_keys(const double delta)
{
    return {
        {"offsets",
         nlohmann::json::array(
             {{{"selection", "a | c"}, {"output_tags", {"new"}}, {"target_distance", delta}}})},
        {"EXPERIMENTAL_t_ops_grow", true},
        {"EXPERIMENTAL_t_ops_grow_tau", 0.01 * delta},
        {"EXPERIMENTAL_t_ops_grow_max_tol", 1e6},
        {"EXPERIMENTAL_t_ops_growth_termination_len", 0.02 * delta},
        {"label_growth", false},
        {"num_threads", 0}};
}

/// Puts the triangles of the square box `b` in O, with their edges and vertices.
void claim_box(TopoOffsetTriMesh& m, const Box2d& b)
{
    const auto claim = [](int& label) {
        if (label == 0) label = 2;
    };
    for (const auto& t : m.get_faces()) {
        const size_t fid = t.fid(m);
        const auto vs = m.oriented_tri_vids(fid);
        Vector2d c = Vector2d::Zero();
        for (const size_t v : vs) c += m.m_vertex_attribute[v].m_posf / 3.;
        if (box_distance_2d(c, b) > 0.) continue;
        claim(m.m_face_extra[fid].label);
        for (int i = 0; i < 3; ++i) claim(m.m_edge_extra[m.tuple_from_edge(fid, i).eid(m)].label);
        for (const size_t v : vs) claim(m.m_vertex_extra[v].label);
    }
}
void claim_box(TopoOffsetTetMesh& m, const std::array<int, 6>& b)
{
    const auto claim = [](int& label) {
        if (label == 0) label = 2;
    };
    for (const auto& t : m.get_tets()) {
        const size_t tid = t.tid(m);
        const auto vs = m.oriented_tet_vids(tid);
        Vector3d c = Vector3d::Zero();
        for (const size_t v : vs) c += m.m_vertex_attribute[v].m_posf / 4.;
        if (box_distance(c, b) > 0.) continue;
        claim(m.m_tet_attribute[tid].label);
        for (int i = 0; i < 4; ++i) claim(m.m_face_extra[m.tuple_from_face(tid, i).fid(m)].label);
        for (int i = 0; i < 6; ++i)
            claim(m.m_edge_attribute[m.tuple_from_edge(tid, i).eid(m)].label);
        for (const size_t v : vs) claim(m.m_vertex_extra[v].label);
    }
}

/// Whether x lies on the segment from p to q, off its ends.
bool strictly_between(const Vector3d& x, const Vector3d& p, const Vector3d& q)
{
    const double t = (x - p).dot(q - p) / (q - p).squaredNorm();
    return 0.01 < t && t < 0.99 && (x - p - t * (q - p)).norm() < 1e-6;
}

/// Whether a vertex lies strictly between p and q: the edge between them was cut.
bool vertex_between(const MeshData& m, const Vector3d& p, const Vector3d& q)
{
    for (Eigen::Index r = 0; r < m.V.rows(); ++r)
        if (strictly_between(m.V.row(r), p, q)) return true;
    return false;
}
template <class Mesh>
bool vertex_between(const Mesh& m, const Vector3d& p, const Vector3d& q)
{
    for (const auto& t : m.get_vertices()) {
        const auto& y = m.m_vertex_attribute[t.vid(m)].m_posf;
        Vector3d x = Vector3d::Zero(); // z = 0 in 2D
        x.head(y.size()) = y;
        if (strictly_between(x, p, q)) return true;
    }
    return false;
}

/// Runs Growth on `mesh` from the box `o`, put in O by hand, and the input, two boxes with the edge
/// from p to q over the gap between them: neither end is beyond the level set, its middle is.
template <class Growth, class Mesh, class Box>
void check_growth_give_up_cuts(Mesh& mesh, const Box& o, const Vector3d& p, const Vector3d& q)
{
    Growth growth(mesh);
    claim_box(mesh, o);
    REQUIRE(!vertex_between(mesh, p, q));
    growth.run();
    CHECK(mesh.m_converged);
    CHECK(vertex_between(mesh, p, q));
}
nlohmann::json give_up_keys()
{
    nlohmann::json j = growth_keys(0.4);
    j["EXPERIMENTAL_t_ops_allow_contact"] =
        nlohmann::json::array({nlohmann::json::array({"new", "new"})});
    j["remeshing_during_optim"] = false;
    return j;
}
} // namespace

TEST_CASE("growth-give-up-cuts", "[offset][3d][growth]")
{
    // At a front vertex beyond the level set O gives up its cells. The cuts at the level set before
    // it leave cells of O without a vertex beyond, which O keeps. An edge of them that runs beyond
    // the level set between its ends is cut there. In a run the front gets vertices beyond from the
    // remeshing; here O is made with them, over the gap between the boxes.
    const std::array<int, 6> a = {{1, 1, 2, 2, 3, 4}}, c = {{5, 5, 2, 2, 3, 4}};
    const auto mesh = run_offsets_3d(box_grid({{"a", a}, {"c", c}}), give_up_keys(), false);
    const std::array<int, 6> o = {{2, 4, 3, 4, 3, 4}};
    // From (0, 0, 0), inside the level set, to the root cut of the edge from (-0.25, 0, 0) to
    // (0, 0.25, 0), which is s from (-0.25, 0, 0) in x and y, and 0.25 + s in both from a.
    const double s = 0.4 / std::sqrt(2.) - 0.25;
    check_growth_give_up_cuts<Growth3d>(*mesh, o, Vector3d(0., 0., 0.), Vector3d(s - 0.25, s, 0.));
}

TEST_CASE("growth-give-up-cuts-2d", "[offset][2d][growth]")
{
    // The 2D twin of growth-give-up-cuts.
    const Box2d a = {{1, 1, 2, 2}}, c = {{5, 5, 2, 2}};
    const auto mesh = run_offsets_2d(box_grid_2d({{"a", a}, {"c", c}}), give_up_keys(), false);
    const Box2d o = {{2, 4, 3, 4}};
    check_growth_give_up_cuts<Growth2d>(*mesh, o, Vector3d(-0.25, 0., 0.), Vector3d(0., 0., 0.));
}

namespace {
/// The input is the points (-0.8, 0) and (0.8, 0), delta is 1. A triangle has two vertices inside
/// the level set and w = (0, 0.9) beyond it. The root cuts of its edges at w are at (-0.2, 0.8) and
/// (0.2, 0.8), and the edge between them runs past the level set by 0.13 at its middle. That is
/// 0.1 from w, and l is 0.15. In 3D this is the middle plane of the box [-4, 4]^3, joined with the
/// walls to the middle of the top and of the bottom.
void check_growth_rise_cut_near_a_vertex(const int dim)
{
    Eigen::MatrixXd V = Eigen::MatrixXd::Zero(dim == 2 ? 9 : 19, dim);
    V.topLeftCorner(9, 2) << -4, -4, 4, -4, 4, 4, -4, 4, -0.8, 0, 0.8, 0, -0.7, 0.55, 0.7, 0.55, 0,
        0.9;
    Eigen::MatrixXi F(12, 3);
    F << 4, 5, 7, 4, 7, 6, 6, 7, 8, 8, 2, 3, 3, 6, 8, 7, 2, 8, 3, 4, 6, 5, 2, 7, 0, 4, 3, 1, 2, 5,
        0, 1, 5, 0, 5, 4;
    Eigen::MatrixXi C = F;
    if (dim == 3) {
        C.resize(40, 4);
        for (const int up : {0, 1}) {
            const int n = 9 + 5 * up, t = 20 * up; // the middle, then the corners
            V.row(n) << 0, 0, 8 * up - 4;
            C.block(t, 0, 12, 4) << F, Eigen::VectorXi::Constant(12, n);
            for (int i = 0; i < 4; ++i) {
                const int j = (i + 1) % 4;
                V.row(n + 1 + i) << V(i, 0), V(i, 1), 8 * up - 4;
                C.row(t + 12 + i) << j, i, n + 1 + j, n;
                C.row(t + 16 + i) << i, n + 1 + i, n + 1 + j, n;
            }
        }
        C.topRows(20).col(0).swap(C.topRows(20).col(1)); // below the plane the other way round
    }
    const CellType cell = dim == 2 ? CellType::Triangle : CellType::Tetrahedron;
    MeshData m = io::geometry_data(V, C, cell);
    const DataMatrix<uint8_t> all = DataMatrix<uint8_t>::Ones(C.rows(), 1);
    m.cells.at(cell).attributes["tags"] = {all, std::vector<std::string>{"ambient"}};
    auto& points = m.cells[CellType::Point];
    points.connectivity.resize(2, 1);
    points.connectivity << 4, 5;
    points.attributes["tags"] = {
        DataMatrix<uint8_t>(all.topRows(2)),
        std::vector<std::string>{"a"}};
    const nlohmann::json offset = {
        {"selection", "a"},
        {"output_tags", {"new"}},
        {"target_distance", 1}};
    const MeshData out = grow_offsets(
        m,
        nlohmann::json::array({offset}),
        {{"EXPERIMENTAL_t_ops_grow_max_tol", 0.1},
         {"EXPERIMENTAL_t_ops_growth_termination_len", 0.15},
         {"EXPERIMENTAL_t_ops_allow_contact",
          nlohmann::json::array({nlohmann::json::array({"new", "new"})})},
         {"remeshing_during_optim", false},
         {"max_rounds", 1}});
    CHECK(vertex_between(out, Vector3d(-0.2, 0.8, 0), Vector3d(0.2, 0.8, 0)));
}
} // namespace

TEST_CASE("growth-rise-cut-near-a-vertex", "[offset][3d][growth]")
{
    // A rise cut is left out only near an earlier rise or give-up cut of the same pass or trial,
    // not near a vertex that the mesh had before.
    check_growth_rise_cut_near_a_vertex(3);
}

TEST_CASE("growth-rise-cut-near-a-vertex-2d", "[offset][2d][growth]")
{
    // The 2D twin of growth-rise-cut-near-a-vertex.
    check_growth_rise_cut_near_a_vertex(2);
}

namespace {
/// The start cuts of Growth on a grid of cubes or squares of edge h, across a gap of 2 h in x
/// between the boxes a and c, both input, where the box b under a is forbidden: from `contact`, a
/// vertex of a on b, and from `free`, one off it. `side`: what the boundary of b is.
void check_growth_start_cuts(MeshData mesh, const std::string& side, const double h)
{
    const double tau = 0.01, l = 0.02;
    // The grid has one plane in the gap. Moved off the middle, its vertices are nearer than h to
    // the input, and the edges to them from a run over the middle, which is h from it.
    for (Eigen::Index r = 0; r < mesh.V.rows(); ++r)
        if (mesh.V(r, 0) == 0.) mesh.V(r, 0) = 0.5 * h;
    const Vector3d contact(-h, -h, 0.), free(-h, 0., 0.), over(1.5 * h, 0., 0.);
    for (const double past : {0.03, 0.015}) { // of the middle, off the level set
        INFO("past the level set by " << past);
        const MeshData out = grow_offsets(
            mesh,
            nlohmann::json::array(
                {{{"selection", "a | c"},
                  {"output_tags", {"new"}},
                  {"target_distance", h - past}}}),
            {{"EXPERIMENTAL_t_ops_grow_tau", tau},
             {"EXPERIMENTAL_t_ops_growth_termination_len", l},
             {"EXPERIMENTAL_t_ops_allow_contact",
              nlohmann::json::array(
                  {nlohmann::json::array({"new", "region b", "forbid"}),
                   nlohmann::json::array({"new", side + " ambient | b", "forbid"}),
                   nlohmann::json::array({"new", "new"})})},
             {"remeshing_during_optim", false},
             {"max_rounds", 1}});
        CHECK(vertex_between(out, free, free + over));
        CHECK(vertex_between(out, contact, contact + over) == (past > l));
    }
}
} // namespace

TEST_CASE("growth-start-cuts-at-a-contact", "[offset][3d][growth]")
{
    // An edge with no end beyond the level set is cut before the pass from the input where it runs
    // beyond the level set by more than tau; from a contact of the input with the forbidden set by
    // more than l, as the front may be that far off there: a cut nearer only made cells smaller
    // than l, and folds. b is under a, and touches it along the lower edge of the gap.
    check_growth_start_cuts(
        box_grid(
            {{"a", {{0, 0, 1, 1, 1, 2}}}, {"c", {{3, 3, 1, 1, 1, 2}}}, {"b", {{0, 0, 0, 0, 1, 2}}}},
            4),
        "surface",
        0.5);
}

TEST_CASE("growth-start-cuts-at-a-contact-2d", "[offset][2d][growth]")
{
    // The 2D twin of growth-start-cuts-at-a-contact.
    check_growth_start_cuts(
        box_mesh_2d({{"a", {{2, 2, 3, 3}}}, {"c", {{5, 5, 3, 3}}}, {"b", {{2, 2, 2, 2}}}}),
        "curve",
        0.25);
}

namespace {
/// A round of Growth as the log lists it: whether it undid its pass from the input, the engine's
/// passes in their order (the swaps of 3D, several in a row, as one), and how often the stall
/// refinement made the sizing finer.
struct GrowthRound
{
    bool undone = false;
    std::string passes;
    int refined = 0;
};
template <class Mesh>
std::vector<GrowthRound> growth_rounds(Mesh& mesh)
{
    LogCapture2d capture;
    mesh.t_ops_grow();
    std::istringstream log(capture.log.str());
    std::vector<GrowthRound> rounds;
    GrowthRound r;
    for (std::string line; std::getline(log, line);) {
        const auto has = [&](const std::string& x) { return line.find(x) != std::string::npos; };
        for (const std::string pass : {"split", "collapse", "swap", "smoothing"})
            if (has(pass) && has(" prepare time") && !r.passes.ends_with(pass))
                r.passes += " " + pass;
        if (has("[stuck-refine A]")) ++r.refined;
        if (!has("[grow] round") || !has(": front ")) continue;
        r.undone = has("first pass undone");
        rounds.push_back(r);
        r = GrowthRound();
    }
    return rounds;
}

/// Two squares (cubes) whose offset cannot be grown from the input before the mesh is finer: the
/// pass from the input is undone more than once. No cell is as good as this stop energy asks, so
/// every round ends with a remeshing.
std::vector<GrowthRound> undone_growth_rounds_2d()
{
    nlohmann::json j = growth_keys(0.2);
    j["stop_energy"] = 1;
    j["max_rounds"] = 6;
    const auto mesh =
        run_offsets_2d(box_grid_2d({{"a", {{2, 2, 2, 2}}}, {"c", {{4, 4, 3, 3}}}}), j, false);
    return growth_rounds(*mesh);
}
std::vector<GrowthRound> undone_growth_rounds()
{
    nlohmann::json j = growth_keys(0.5);
    j["EXPERIMENTAL_t_ops_grow_tau"] = 0.05; // coarser than in 2D, to be fast
    j["EXPERIMENTAL_t_ops_growth_termination_len"] = 0.1;
    j["length_rel"] = 2;
    j["stop_energy"] = 1;
    j["max_rounds"] = 6;
    const auto mesh = run_offsets_3d(
        box_grid({{"a", {{0, 0, 0, 0, 0, 0}}}, {"c", {{2, 2, 1, 1, 0, 0}}}}, 4),
        j,
        false);
    return growth_rounds(*mesh);
}

void check_remeshing_order(const std::vector<GrowthRound>& rounds)
{
    size_t kept = 0;
    for (const GrowthRound& r : rounds) {
        if (r.undone)
            CHECK(r.passes == " split swap");
        else if (++kept == 1)
            CHECK(r.passes == " collapse swap split smoothing collapse smoothing swap smoothing");
        else
            CHECK(r.passes == " split smoothing collapse smoothing swap smoothing");
    }
    CHECK(kept >= 2);
    CHECK(kept < rounds.size());
}

void check_stall_rounds(const std::vector<GrowthRound>& rounds)
{
    size_t undone = 0, kept = 0;
    int refined = 0;
    for (const GrowthRound& r : rounds) {
        ++(r.undone ? undone : kept);
        if (kept < 2)
            CHECK(r.refined == 0);
        else
            refined += r.refined;
    }
    CHECK(undone >= 2); // so many readings that they would make a stall
    CHECK(refined > 0);
}
} // namespace

TEST_CASE("growth-remeshing-order", "[offset][3d][growth]")
{
    // The remeshing of a round makes the engine's passes in the order of mesh_improvement() with
    // interleaved_smoothing: splits, collapses and swaps, a smoothing pass after each; the first
    // time, collapses and swaps before them. After an undone pass from the input only the mesh gets
    // finer: splits and swaps.
    check_remeshing_order(undone_growth_rounds());
}

TEST_CASE("growth-remeshing-order-2d", "[offset][2d][growth]")
{
    // The 2D twin of growth-remeshing-order.
    check_remeshing_order(undone_growth_rounds_2d());
}

TEST_CASE("growth-stall-of-undone-rounds", "[offset][3d][growth]")
{
    // Where the worst energy does not fall from one round to the next, the sizing around the worst
    // cells is made finer. A round whose pass from the input is undone does not count, as the
    // offset is the input alone then and nothing can improve: the first refinement comes in the
    // second round that is kept, or later.
    check_stall_rounds(undone_growth_rounds());
}

TEST_CASE("growth-stall-of-undone-rounds-2d", "[offset][2d][growth]")
{
    // The 2D twin of growth-stall-of-undone-rounds.
    check_stall_rounds(undone_growth_rounds_2d());
}

TEST_CASE("several-offsets-solid-and-curve-run-2d", "[offset][2d]")
{
    // The 2D twin of several-offsets-solid-and-curve, through the driver: entries of different
    // kinds in one run, a solid (a face tag) and the curve group (the envelope, "EnvelopeSurface"
    // on the memory route), each entry its own distance engine. Each band is the one its entry
    // makes alone. 2D refuses no mix of kinds within one entry (see
    // several-offsets-solid-and-curve-2d).
    const MeshData m = box_mesh_2d({{"a", {{1, 2, 1, 2}}}}, {{{1, 6}}, {{5, 6}}});
    const nlohmann::json a = offset_entry_2d("a", 0.1);
    const nlohmann::json r = {
        {"selection", "EnvelopeSurface"},
        {"output_tags", {"curve_band"}},
        {"target_distance", 0.1}};
    const MeshData joint = construct_offsets_2d(m, nlohmann::json::array({a, r}));
    CHECK(!result_faces_tagged_2d(joint, "a_band").empty());
    CHECK(!result_faces_tagged_2d(joint, "curve_band").empty());
    CHECK(
        result_faces_tagged_2d(joint, "a_band") ==
        result_faces_tagged_2d(construct_offsets_2d(m, nlohmann::json::array({a})), "a_band"));
    CHECK(
        result_faces_tagged_2d(joint, "curve_band") ==
        result_faces_tagged_2d(construct_offsets_2d(m, nlohmann::json::array({r})), "curve_band"));
}

TEST_CASE("several-offsets-solid-and-curve-optimize-run-2d", "[offset][2d]" + release_only)
{
    // The 2D twin of several-offsets-solid-and-curve-optimize, through the driver: the same two
    // entries through the optimization, each piece its own field and integral. Both bands at
    // their targets: their front vertices within 10% of 0.1 from their own input.
    const ComponentResult res = run_offsets_driver_2d(
        box_mesh_2d({{"a", {{1, 2, 1, 2}}}}, {{{1, 6}}, {{5, 6}}}),
        {{"offsets",
          nlohmann::json::array(
              {offset_entry_2d("a", 0.1),
               {{"selection", "EnvelopeSurface"},
                {"output_tags", {"curve_band"}},
                {"target_distance", 0.1}}})},
         {"max_rounds", 5}});
    const MeshData& out = res.first.at("mesh");
    const std::vector<double> da = result_front_distances_2d(out, "a_band", {{1, 2, 1, 2}});
    REQUIRE(!da.empty());
    for (const double d : da) {
        CHECK(d >= 0.09);
        CHECK(d <= 0.11);
    }
    // the curve: x in [-0.75, 0.25] at y = 0.5
    const auto curve_distance = [](const std::array<double, 2>& q) {
        const double x = std::clamp(q[0], -0.75, 0.25);
        return (Vector2d(q[0], q[1]) - Vector2d(x, 0.5)).norm();
    };
    const std::set<std::array<double, 2>> ambient = result_ambient_corners_2d(out);
    size_t n = 0;
    for (const FaceCorners2d& c : result_faces_tagged_2d(out, "curve_band")) {
        for (const auto& q : c) {
            if (!ambient.count(q)) continue;
            ++n;
            CHECK(curve_distance(q) >= 0.09);
            CHECK(curve_distance(q) <= 0.11);
        }
    }
    CHECK(n > 0);
}

namespace {
/// The signed distance from p to the boundary of box_grid_2d()'s box b: positive inside the box
/// (its distance to the nearest side), minus the distance to the box outside it. The twin of
/// box_signed_distance().
double box_signed_distance_2d(const Vector2d& p, const Box2d& b)
{
    const double out = box_distance_2d(p, b);
    if (out > 0.) return -out;
    double in = std::numeric_limits<double>::infinity();
    for (int a = 0; a < 2; ++a) {
        const double lo = b[size_t(2 * a)] * 0.25 - 1., hi = (b[size_t(2 * a + 1)] + 1) * 0.25 - 1.;
        in = std::min({in, p[a] - lo, hi - p[a]});
    }
    return in;
}

/// The band faces of `tag` sorted by side of box b: entirely inside (every corner in the box),
/// entirely outside (no corner strictly inside), and every corner off the boundary within 1% of
/// `traced` from it. The twin of band_sides().
struct BandSides2d
{
    size_t inside = 0, outside = 0, corners_off = 0;
    bool corners_traced = true;
};
BandSides2d band_sides_2d(const std::set<FaceCorners2d>& faces, const Box2d& b, const double traced)
{
    BandSides2d s;
    for (const FaceCorners2d& c : faces) {
        bool all_in = true, any_strictly_in = false;
        for (const auto& q : c) {
            const double d = box_signed_distance_2d(Vector2d(q[0], q[1]), b);
            all_in = all_in && d >= 0.;
            any_strictly_in = any_strictly_in || d > 0.;
            if (d == 0.) continue; // on the boundary
            ++s.corners_off;
            s.corners_traced = s.corners_traced && std::abs(std::abs(d) - traced) <= 0.01 * traced;
        }
        if (all_in) ++s.inside;
        if (!any_strictly_in) ++s.outside;
    }
    return s;
}

/// One entry of offsets with a direction, its band tagged `band`.
nlohmann::json direction_entry_2d(
    const std::string& selection,
    const std::string& direction,
    const std::string& band,
    const double target)
{
    return {
        {"selection", selection},
        {"direction", direction},
        {"output_tags", {band}},
        {"target_distance", target}};
}

/// The band faces of `band` after the construction of `entries` on box_grid_2d(boxes).
std::set<FaceCorners2d> construct_band_2d(
    const std::vector<std::pair<std::string, Box2d>>& boxes,
    const nlohmann::json& entries,
    const std::string& band)
{
    return faces_tagged_2d(
        *run_offsets_2d(box_grid_2d(boxes), {{"offsets", entries}}, false),
        band);
}
} // namespace

TEST_CASE("offset-direction-in-out-both-2d", "[offset][2d]")
{
    // The 2D twin of offset-direction-in-out-both: one box, each direction. out: every band face
    // outside the box, in: inside it, from its boundary, both: on either side; every new corner
    // at the traced distance, 0.1 here (below the grid edge 0.25, so traced to).
    const Box2d a = {{2, 5, 2, 5}};
    const auto run = [&](const std::string& direction) {
        return construct_band_2d(
            {{"a", a}},
            nlohmann::json::array({direction_entry_2d("a", direction, "band", 0.1)}),
            "band");
    };
    const BandSides2d out = band_sides_2d(run("out"), a, 0.1);
    const BandSides2d in = band_sides_2d(run("in"), a, 0.1);
    const BandSides2d both = band_sides_2d(run("both"), a, 0.1);
    CHECK(out.outside > 0);
    CHECK(out.inside == 0);
    CHECK(in.inside > 0);
    CHECK(in.outside == 0);
    CHECK(both.inside > 0);
    CHECK(both.outside > 0);
    for (const BandSides2d& s : {out, in, both}) {
        CHECK(s.corners_off > 0);
        CHECK(s.corners_traced);
    }
    // The default is out.
    CHECK(
        construct_band_2d(
            {{"a", a}},
            nlohmann::json::array({offset_entry_2d("a", 0.1)}),
            "a_band") == run("out"));
}

TEST_CASE("offset-direction-in-pinched-body-2d", "[offset][2d]")
{
    // The 2D twin of offset-direction-in-pinched-body: one tag over two grid squares that share one
    // corner (a non-manifold input boundary, four of its edges at that corner). The band lines each
    // square and the two linings meet at the shared corner, the input's; the front is two separate
    // closed curves. MEASURED (2026-11-26) in 3D: the check refused this while it tested the band's
    // whole region. Outward, and one square alone inward, pass either way.
    const auto in_square = [](const Vector2d& c, const double x0, const double y0) {
        return c.x() > x0 && c.x() < x0 + 0.5 && c.y() > y0 && c.y() < y0 + 0.5;
    };
    const MeshData two = grid_2d({}, {}, [&](const Vector2d& c) {
        return in_square(c, -0.75, -0.75) || in_square(c, -0.25, -0.25) ? "a" : "";
    });
    const MeshData one =
        grid_2d({}, {}, [&](const Vector2d& c) { return in_square(c, -0.75, -0.75) ? "a" : ""; });
    const auto band_faces = [](const MeshData& out) {
        const auto& block = out.cells.at(CellType::Triangle);
        const auto& tags = block.attributes.at("tags");
        const auto it = std::find(tags.labels.begin(), tags.labels.end(), "band");
        REQUIRE(it != tags.labels.end());
        const auto member = tags.integers();
        const Eigen::Index col = Eigen::Index(it - tags.labels.begin());
        size_t n = 0;
        for (Eigen::Index r = 0; r < member.rows(); ++r) n += member(r, col) != 0;
        return n;
    };
    const auto run = [&](const MeshData& m, const std::string& direction) {
        return construct_offsets_2d(
            m,
            nlohmann::json::array({direction_entry_2d("a", direction, "band", 0.1)}));
    };
    MeshData in;
    REQUIRE_NOTHROW(in = run(two, "in"));
    CHECK(band_faces(in) > 0);
    CHECK_NOTHROW(run(two, "out"));
    CHECK_NOTHROW(run(one, "in"));
}

TEST_CASE("offset-direction-several-in-2d", "[offset][2d]")
{
    // The 2D twin of offset-direction-several-in: two inward offsets of separate bodies, and an
    // inward one beside an outward one, each as alone. Until 2026-11 an inward offset's complex
    // was every face outside its body, so two of them always shared vertices.
    const Box2d a = {{1, 2, 1, 2}}, b = {{5, 6, 1, 2}};
    const std::vector<std::pair<std::string, Box2d>> boxes = {{"a", a}, {"b", b}};
    for (const std::string b_direction : {"in", "out"}) {
        INFO("b " << b_direction);
        const nlohmann::json ea = direction_entry_2d("a", "in", "a_band", 0.1);
        const nlohmann::json eb = direction_entry_2d("b", b_direction, "b_band", 0.1);
        std::unique_ptr<TopoOffsetTriMesh> joint;
        REQUIRE_NOTHROW(
            joint = run_offsets_2d(
                box_grid_2d(boxes),
                {{"offsets", nlohmann::json::array({ea, eb})}},
                false));
        const auto fa = faces_tagged_2d(*joint, "a_band"), fb = faces_tagged_2d(*joint, "b_band");
        CHECK(fa == construct_band_2d(boxes, nlohmann::json::array({ea}), "a_band"));
        CHECK(fb == construct_band_2d(boxes, nlohmann::json::array({eb}), "b_band"));
        const BandSides2d sa = band_sides_2d(fa, a, 0.1);
        CHECK(sa.inside > 0);
        CHECK(sa.outside == 0);
        const BandSides2d sb = band_sides_2d(fb, b, 0.1);
        CHECK((b_direction == "in" ? sb.inside : sb.outside) > 0);
        CHECK((b_direction == "in" ? sb.outside : sb.inside) == 0);
    }
}

TEST_CASE("offset-direction-permissible-pairs-2d", "[offset][2d]")
{
    // The 2D twin of offset-direction-permissible-pairs: two selections may share no face.
    const std::vector<std::pair<std::string, Box2d>> boxes = {
        {"a", {{1, 2, 1, 2}}},
        {"b", {{3, 4, 1, 2}}}};
    const auto run = [&](const std::string& sa,
                         const std::string& da,
                         const std::string& sb,
                         const std::string& db) {
        return run_offsets_2d(
            box_grid_2d(boxes),
            {{"offsets",
              nlohmann::json::array(
                  {direction_entry_2d(sa, da, "a_band", 0.1),
                   direction_entry_2d(sb, db, "b_band", 0.1)})}},
            false);
    };
    using Catch::Matchers::ContainsSubstring;
    REQUIRE_THROWS_WITH(run("a", "out", "a | b", "out"), ContainsSubstring("share no cell"));
    REQUIRE_NOTHROW(run("a", "in", "b", "in"));
    // An inward offset with no faces -- the edges between a and b -- is dropped before the
    // check, so it does not touch a.
    std::unique_ptr<TopoOffsetTriMesh> out;
    REQUIRE_NOTHROW(out = run("a & b", "in", "a", "out"));
    CHECK(!faces_tagged_2d(*out, "b_band").empty());
    // a and b share the wall: they touch, whatever their directions (2026-12-03; until then
    // refused unless both were in). As in 3D.
    const Box2d ba = boxes[0].second, bb = boxes[1].second;
    const auto inside = [](const FaceCorners2d& c, const Box2d& r) {
        Vector2d p = Vector2d::Zero();
        for (const auto& q : c) p += Vector2d(q[0], q[1]) / 3.;
        return box_distance_2d(p, r) == 0.;
    };
    for (const auto& [da, db] : std::vector<std::pair<std::string, std::string>>{
             {"in", "out"},
             {"both", "in"},
             {"out", "out"},
             {"out", "both"}}) {
        INFO("a " << da << ", b " << db);
        REQUIRE_NOTHROW(out = run("a", da, "b", db));
        const auto A = faces_tagged_2d(*out, "a_band"), B = faces_tagged_2d(*out, "b_band");
        CHECK(!A.empty());
        CHECK(!B.empty());
        for (const FaceCorners2d& c : A) {
            CHECK(!inside(c, bb));
            if (da == "in") CHECK(inside(c, ba));
            if (da == "out") CHECK(!inside(c, ba));
        }
        for (const FaceCorners2d& c : B) {
            CHECK(!inside(c, ba));
            if (db == "in") CHECK(inside(c, bb));
            if (db == "out") CHECK(!inside(c, bb));
        }
        // An In band's front, against the rest of its selection, at 0.1 from all its boundary,
        // the shared wall included. As in 3D.
        const auto in_front = [&](const std::string& sel, const std::string& band, const Box2d& r) {
            std::set<std::array<double, 2>> rest;
            for (const FaceCorners2d& c : faces_tagged_2d(*out, sel))
                rest.insert(c.begin(), c.end());
            size_t n = 0;
            for (const FaceCorners2d& c : faces_tagged_2d(*out, band)) {
                for (const auto& q : c) {
                    if (!rest.count(q)) continue;
                    double d = std::numeric_limits<double>::infinity();
                    for (int a = 0; a < 2; ++a)
                        d = std::min(
                            {d,
                             q[a] - (r[size_t(2 * a)] * 0.25 - 1.),
                             (r[size_t(2 * a + 1)] + 1) * 0.25 - 1. - q[a]});
                    if (d < 1e-12) continue; // on the boundary
                    ++n;
                    INFO(band << " front corner " << q[0] << " " << q[1]);
                    CHECK(std::abs(d - 0.1) <= 0.0101 * 0.1);
                }
            }
            CHECK(n > 0);
        };
        if (da == "in") in_front("a", "a_band", ba);
        if (db == "in") in_front("b", "b_band", bb);
    }
}

TEST_CASE("per-edge-target-2d", "[offset][2d]")
{
    // construction_mode per_edge_target in 2D (2026-12-03; 3D only until then): every marched edge
    // traced to the target, an edge with no root on it split at its midpoint. The square a at 0.3:
    // its marched edges ending 0.25 from it have no root and are split at their midpoints, 0.125
    // from it; the diagonals out of its corners end about 0.354 from it and are traced to 0.3.
    // The default traces every edge to half of 0.25.
    const Box2d a = {{1, 2, 1, 2}};
    const auto mesh = run_offsets_2d(
        box_grid_2d({{"a", a}}),
        {{"offsets", nlohmann::json::array({offset_entry_2d("a", 0.3)})},
         {"construction_mode", "per_edge_target"},
         {"label_growth", false}},
        false);
    std::set<std::array<double, 2>> ambient, front;
    for (const FaceCorners2d& c : faces_tagged_2d(*mesh, "ambient"))
        ambient.insert(c.begin(), c.end());
    for (const FaceCorners2d& c : faces_tagged_2d(*mesh, "a_band"))
        for (const auto& q : c)
            if (ambient.count(q)) front.insert(q);
    size_t on_target = 0, midpoints = 0;
    for (const auto& q : front) {
        const double d = box_distance_2d(Vector2d(q[0], q[1]), a);
        if (d == 0.) continue; // on the input
        INFO("front corner " << q[0] << " " << q[1] << ", distance " << d);
        const bool traced = std::abs(d - 0.3) <= 0.0101 * 0.3;
        CHECK((traced || std::abs(d - 0.125) <= 1e-9));
        on_target += traced;
        midpoints += !traced;
    }
    CHECK(on_target > 0);
    CHECK(midpoints > 0);
}

TEST_CASE("offset-direction-in-optimized-2d", "[offset][2d]")
{
    // The 2D twin of offset-direction-in-optimized: one box inward through the optimization:
    // every band face stays in the box and every input vertex on its boundary. An In entry's
    // complex is its selection's boundary, with no face beyond it to read its labels from; the
    // split carries them (split_adjust_position(), OptSplitCache2d::on_in_complex), as 3D's
    // close_labels() restores them. front_conv_rel 0.005, so that the loop runs its turn: at 0.2
    // the front passes the exit test at the loop's entry (exit-test-at-entry-2d) and no turn runs;
    // and envelope_size_rel 1e-4, the envelope no wider than that bar (Parameters::init()).
    const Box2d a = {{1, 3, 1, 3}};
    std::unique_ptr<TopoOffsetTriMesh> out;
    REQUIRE_NOTHROW(
        out = run_offsets_2d(
            box_grid_2d({{"a", a}}),
            {{"offsets", nlohmann::json::array({direction_entry_2d("a", "in", "a_band", 0.1)})},
             {"front_conv_rel", 0.005},
             {"envelope_size_rel", 1e-4},
             {"max_rounds", 1}},
            true));
    REQUIRE(out->m_loop_turns == 1);
    const auto faces = faces_tagged_2d(*out, "a_band");
    CHECK(!faces.empty());
    for (const FaceCorners2d& c : faces) {
        Vector2d x = Vector2d::Zero();
        for (const auto& q : c) x += Vector2d(q[0], q[1]) / 3.;
        CHECK(box_signed_distance_2d(x, a) > 0.);
    }
    size_t n_input = 0;
    for (const auto& v : out->get_vertices()) {
        if (out->m_vertex_extra[v.vid(*out)].label != 1) continue;
        ++n_input;
        CHECK(
            std::abs(box_signed_distance_2d(out->m_vertex_attribute[v.vid(*out)].m_posf, a)) <=
            1e-2);
    }
    CHECK(n_input > 0);
}

TEST_CASE("exit-test-at-entry-2d", "[offset][2d]")
{
    // The loop runs its exit test at its entry, before turn 1 (optimize_offset_loop()), reported as
    // turn 0: the test every turn ends with -- the settle test on a turn of length zero (its fall
    // 0, settled), the marks, the folds -- with nothing halved. A front that passes leaves by a
    // passed turn's exit path with no turn run; one that fails runs the loop. The box inward at
    // 0.1 (offset-direction-in-optimized-2d's box, at front_conv_rel 0.2) passes: MEASURED, the
    // march's sphere trace leaves every front vertex within 0.04 front_conv of the level set and no
    // fold. p at 0.3 (settle-exit-2d's run) fails: MEASURED, all 6 front vertices short of the
    // level set, the worst by 2.92 front_conv.
    const auto line_of = [](const std::string& log, const std::string& head) {
        const size_t at = log.find(head);
        return at == std::string::npos ? std::string()
                                       : log.substr(at, log.find_first_of("\r\n", at) - at);
    };
    {
        std::string log;
        const Box2d a = {{1, 3, 1, 3}};
        std::unique_ptr<TopoOffsetTriMesh> in;
        REQUIRE_NOTHROW(
            in = run_offsets_2d(
                box_grid_2d({{"a", a}}),
                {{"offsets", nlohmann::json::array({direction_entry_2d("a", "in", "a_band", 0.1)})},
                 {"front_conv_rel", 0.2},
                 {"max_rounds", 1}},
                true,
                &log));
        INFO(log.substr(log.size() > 6000 ? log.size() - 6000 : 0));
        const std::string settle0 = line_of(log, "[settle] turn 0: ");
        REQUIRE(!settle0.empty());
        CHECK(settle0.find(", its fall 0, ") != std::string::npos);
        CHECK(settle0.find("settled yes") != std::string::npos);
        CHECK(settle0.find("marked 0 vertices") != std::string::npos);
        CHECK(settle0.find("no halving (the exit test at entry)") != std::string::npos);
        CHECK(line_of(log, "[exit folds] turn 0: ") == "[exit folds] turn 0: folds 0");
        CHECK(log.find("The front is resolved after 0 iteration(s)") != std::string::npos);
        CHECK(log.find("[energy step] turn 1 start") == std::string::npos);
        CHECK(in->m_loop_turns == 0);
        CHECK(in->m_converged);
    }
    {
        std::string log;
        std::unique_ptr<TopoOffsetTriMesh> p;
        REQUIRE(run_loop_2d(
                    0.3,
                    {{"max_rounds", 8}, {"front_conv_rel", 0.2}},
                    log,
                    {{4, 4}},
                    {},
                    false,
                    {},
                    &p)
                    .empty());
        INFO(log.substr(log.size() > 6000 ? log.size() - 6000 : 0));
        const std::string settle0 = line_of(log, "[settle] turn 0: ");
        REQUIRE(!settle0.empty());
        CHECK(settle0.find("no halving (the exit test at entry)") != std::string::npos);
        CHECK(log.find("The front is resolved after 0 iteration(s)") == std::string::npos);
        CHECK(log.find("[energy step] turn 1 start") != std::string::npos);
        CHECK(p->m_loop_turns >= 1);
        CHECK(p->m_converged);
    }
}

TEST_CASE("offset-direction-touching-in-2d", "[offset][2d]")
{
    // The 2D twin of offset-direction-touching-in: two bodies that share a side of squares, both
    // inward, at different distances: each band grows into its own body from all its boundary,
    // the shared side included, and is the band a run of that entry alone makes. The shared
    // edges are in both complexes, each entry's own copy (init_input_complex_bvh()), so each is
    // traced on its own distance and to its own target.
    const Box2d a = {{1, 3, 1, 3}}, b = {{4, 6, 1, 3}};
    const std::vector<std::pair<std::string, Box2d>> boxes = {{"a", a}, {"b", b}};
    const nlohmann::json ea = direction_entry_2d("a", "in", "a_band", 0.1);
    const nlohmann::json eb = direction_entry_2d("b", "in", "b_band", 0.05);
    std::unique_ptr<TopoOffsetTriMesh> joint;
    REQUIRE_NOTHROW(
        joint = run_offsets_2d(
            box_grid_2d(boxes),
            {{"offsets", nlohmann::json::array({ea, eb})}},
            false));
    const auto fa = faces_tagged_2d(*joint, "a_band"), fb = faces_tagged_2d(*joint, "b_band");
    CHECK(fa == construct_band_2d(boxes, nlohmann::json::array({ea}), "a_band"));
    CHECK(fb == construct_band_2d(boxes, nlohmann::json::array({eb}), "b_band"));
    const BandSides2d sa = band_sides_2d(fa, a, 0.1), sb = band_sides_2d(fb, b, 0.05);
    CHECK(sa.inside > 0);
    CHECK(sa.outside == 0);
    CHECK(sa.corners_traced);
    CHECK(sb.inside > 0);
    CHECK(sb.outside == 0);
    CHECK(sb.corners_traced);
    for (const FaceCorners2d& c : fa) CHECK(fb.count(c) == 0);
    // Both bands reach the shared side x = 0 (square index 4 starts there).
    const auto touches_shared_side = [](const std::set<FaceCorners2d>& faces) {
        for (const FaceCorners2d& c : faces) {
            for (const auto& q : c) {
                if (q[0] == 0.) return true;
            }
        }
        return false;
    };
    CHECK(touches_shared_side(fa));
    CHECK(touches_shared_side(fb));
}

TEST_CASE("offset-direction-touching-in-optimized-2d", "[offset][2d]")
{
    // The 2D twin of offset-direction-touching-in-optimized: the same two touching bodies through
    // the optimization: each band stays in its own body, its places reading its own piece
    // (assign_band_regions() seeds a band face with its entry's piece and does not cross the
    // shared side; place_piece()). front_conv_rel 0.005, so that the loop runs: at 0.2 the front
    // passes the exit test at the loop's entry and no turn runs (MEASURED: every front vertex
    // within 0.037 front_conv); and envelope_size_rel 5e-5, the envelope no wider than the smaller
    // bar, b's (Parameters::init()).
    const Box2d a = {{1, 3, 1, 3}}, b = {{4, 6, 1, 3}};
    std::unique_ptr<TopoOffsetTriMesh> out;
    REQUIRE_NOTHROW(
        out = run_offsets_2d(
            box_grid_2d({{"a", a}, {"b", b}}),
            {{"offsets",
              nlohmann::json::array(
                  {direction_entry_2d("a", "in", "a_band", 0.1),
                   direction_entry_2d("b", "in", "b_band", 0.05)})},
             {"front_conv_rel", 0.005},
             {"envelope_size_rel", 5e-5},
             {"max_rounds", 3}},
            true));
    REQUIRE(out->m_loop_turns >= 1);
    const auto centroid = [](const FaceCorners2d& c) {
        Vector2d x = Vector2d::Zero();
        for (const auto& q : c) x += Vector2d(q[0], q[1]) / 3.;
        return x;
    };
    const auto fa = faces_tagged_2d(*out, "a_band"), fb = faces_tagged_2d(*out, "b_band");
    CHECK(!fa.empty());
    CHECK(!fb.empty());
    for (const FaceCorners2d& c : fa) CHECK(box_signed_distance_2d(centroid(c), a) > 0.);
    for (const FaceCorners2d& c : fb) CHECK(box_signed_distance_2d(centroid(c), b) > 0.);
}

namespace {
/// A segment of a 2D input complex: the line where coordinate `axis` is `value`, the other
/// coordinate in [lo, hi].
struct ComplexSegment2d
{
    int axis;
    double value, lo, hi;
};

/// The four sides of box_grid_2d()'s box of squares r.
std::vector<ComplexSegment2d> box_sides_2d(const Box2d& r)
{
    const double x0 = r[0] * 0.25 - 1., x1 = (r[1] + 1) * 0.25 - 1.;
    const double y0 = r[2] * 0.25 - 1., y1 = (r[3] + 1) * 0.25 - 1.;
    return {{0, x0, y0, y1}, {0, x1, y0, y1}, {1, y0, x0, x1}, {1, y1, x0, x1}};
}

/// What 2D keeps of the input complex through the optimization, which is not its edges' and
/// vertices' construction labels (2D's operations do not carry them, see held_object_edge()) but
/// the hold: on each segment, the edges lying on it (both corners within the envelope of it),
/// whose lengths along it must cover it but for the envelope at its two ends, so that an edge
/// with a corner pulled off the complex drops out of the sum; and among them the edges not held
/// (held_object_edge()) and the corners not m_is_on_input.
struct ComplexHold2d
{
    double length_missing = 0., length_bound = 0.;
    size_t edges = 0, edges_free = 0, corners_off = 0;
};
ComplexHold2d complex_hold_2d(
    const TopoOffsetTriMesh& m,
    const std::vector<ComplexSegment2d>& segments)
{
    ComplexHold2d out;
    std::set<size_t> corners_off;
    const double tol = m.m_offset_params.envelope_size;
    for (const ComplexSegment2d& s : segments) {
        const int o = 1 - s.axis;
        const auto on = [&](const Vector2d& p) {
            return std::abs(p[s.axis] - s.value) <= tol && p[o] >= s.lo - tol && p[o] <= s.hi + tol;
        };
        double length = 0.;
        for (const auto& e : m.get_edges()) {
            const size_t v0 = e.vid(m), v1 = e.switch_vertex(m).vid(m);
            const Vector2d& p0 = m.m_vertex_attribute[v0].m_posf;
            const Vector2d& p1 = m.m_vertex_attribute[v1].m_posf;
            if (!on(p0) || !on(p1)) continue;
            ++out.edges;
            length += std::abs(p1[o] - p0[o]);
            if (!m.held_object_edge(e)) ++out.edges_free;
            for (const size_t v : {v0, v1}) {
                if (!m.m_vertex_extra[v].m_is_on_input) corners_off.insert(v);
            }
        }
        out.length_missing += (s.hi - s.lo) - length;
        out.length_bound += 2. * tol;
    }
    out.corners_off = corners_off.size();
    return out;
}
} // namespace

TEST_CASE("offset-complex-keeps-its-hold-2d", "[offset][2d]")
{
    // The 2D twin of offset-complex-keeps-its-label: the input complex stays held through the
    // optimization -- every edge of it held, every corner on the input -- on every kind of
    // complex: a box's boundary inward and both ways, two inward boxes' shared side, an open
    // curve, and the outward box, whose own faces carry the 1. 2D's operations carry the face
    // labels, m_is_on_input and the edge tracking, which is what held_object_edge() and
    // held_object_vertex() read; a swap never takes a held edge. Each case splits or collapses
    // the complex (its edge count changes from the input's), the operations that remake it in 2D.
    const Box2d a = {{1, 3, 1, 3}}, b = {{4, 6, 1, 3}};
    const GridPolyline2d curve = {{{1, 6}}, {{2, 6}}, {{3, 6}}, {{4, 6}}, {{5, 6}}};
    std::vector<ComplexSegment2d> both_boxes = box_sides_2d(a);
    for (const ComplexSegment2d& s : box_sides_2d(b)) both_boxes.push_back(s);
    struct Case
    {
        std::string name;
        BoxGrid2d g;
        // a vector: MSVC reads a json from {one json} as that json, not an array of it
        std::vector<nlohmann::json> offsets;
        std::vector<ComplexSegment2d> segments;
    };
    const std::vector<Case> cases = {
        {"a box inward",
         box_grid_2d({{"a", a}}),
         {direction_entry_2d("a", "in", "a_band", 0.15)},
         box_sides_2d(a)},
        {"two boxes inward, sharing a side",
         box_grid_2d({{"a", a}, {"b", b}}),
         {direction_entry_2d("a", "in", "a_band", 0.1),
          direction_entry_2d("b", "in", "b_band", 0.05)},
         both_boxes},
        {"a box both ways",
         box_grid_2d({{"a", a}}),
         {direction_entry_2d("a", "both", "a_band", 0.1)},
         box_sides_2d(a)},
        {"a box outward",
         box_grid_2d({{"a", a}}),
         {direction_entry_2d("a", "out", "a_band", 0.1)},
         box_sides_2d(a)},
        {"an open curve",
         box_grid_2d({{"a", {{1, 2, 1, 2}}}}, curve),
         {direction_entry_2d("curve", "out", "curve_band", 0.1)},
         {{1, 0.5, -0.75, 0.25}}},
    };
    for (const Case& c : cases) {
        INFO(c.name);
        size_t input_edges = 0;
        for (const ComplexSegment2d& s : c.segments)
            input_edges += size_t(std::lround((s.hi - s.lo) / 0.25));
        const auto mesh = run_offsets_2d(
            c.g,
            {{"offsets", c.offsets},
             {"front_conv_rel", 0.005},
             {"envelope_size_rel", 5e-5},
             {"max_rounds", 3}},
            true);
        const ComplexHold2d h = complex_hold_2d(*mesh, c.segments);
        INFO(h.edges << " edges on the complex, " << input_edges << " in the input");
        CHECK(h.edges != input_edges);
        CHECK(std::abs(h.length_missing) <= h.length_bound);
        CHECK(h.edges_free == 0);
        CHECK(h.corners_off == 0);
    }
}

TEST_CASE("offset-direction-in-thin-slab-2d", "[offset][2d]")
{
    // The 2D twin of offset-direction-in-thin-slab: a strip one square thick: every vertex of its
    // faces is on its boundary, so the march has no edge into it unless the embedding, with
    // respect to the boundary for 'in', gives its faces a vertex off it. Inward at 0.05, under
    // half its thickness.
    const Box2d s = {{1, 6, 3, 3}};
    const BandSides2d b = band_sides_2d(
        construct_band_2d(
            {{"s", s}},
            nlohmann::json::array({direction_entry_2d("s", "in", "band", 0.05)}),
            "band"),
        s,
        0.05);
    CHECK(b.inside > 0);
    CHECK(b.outside == 0);
}

TEST_CASE("offset-direction-complement-out-is-in-2d", "[offset][2d]")
{
    // The 2D twin of offset-direction-complement-out-is-in: '!a' is every face but a's, closed:
    // its edges on a carry a and do not satisfy '!a', but they are edges of faces that do. Its
    // boundary is a's plus the mesh's, and out of it, into a, is a's inward offset: the same band.
    const std::vector<std::pair<std::string, Box2d>> boxes = {{"a", {{2, 5, 2, 5}}}};
    const auto run = [&](const std::string& selection, const std::string& direction) {
        return construct_band_2d(
            boxes,
            nlohmann::json::array({direction_entry_2d(selection, direction, "band", 0.1)}),
            "band");
    };
    const auto in = run("a", "in");
    CHECK(!in.empty());
    CHECK(run("!a", "out") == in);
}

TEST_CASE("label-growth-2d", "[offset][2d]")
{
    // label_growth (2026-11-20), growth alone (optimize_offset false): p, the grid's centre,
    // offset to delta past the march's reach (the march traces to half its maximum marchable
    // distance, within the grid's 0.25 one-ring). Over front_conv_rel's whole range: every front
    // vertex inside or on the level set and within front_conv of it -- the corner rule flips a
    // triangle in only with every corner inside or on it, and a split puts its vertex in
    // [delta - the march's tolerance, delta] -- and the run's own checks (the components, the
    // inversion check) hold.
    const double delta = GENERATE(0.3, 0.5);
    const double rel = GENERATE(0.01, 0.1, 0.5, 1.0);
    INFO("delta " << delta << ", front_conv_rel " << rel);
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", delta}}})},
        {"label_growth", true},
        {"optimize_offset", false},
        {"front_conv_rel", rel},
        {"envelope_size", 1e-4}, // under front_conv at every rel (startup refuses a wider one)
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", grid_2d({{"p", {{4, 4}}}})}}));
    const auto front = result_front_2d(res.first.at("mesh"));
    REQUIRE(!front.empty());
    const Vector2d p = grid_point_2d({{4, 4}});
    for (const auto& e : front) {
        for (const Vector2d& x : e) {
            CHECK((x - p).norm() <= delta);
            CHECK((x - p).norm() > delta - rel * delta);
        }
    }
}

TEST_CASE("label-growth-held-point-2d", "[offset][2d]")
{
    // A held point inside the level set keeps the status the construction gave it: q, 0.25 from
    // p, the outer end of a marched edge and untouched by the band as constructed, stays
    // untouched under label_growth at delta 0.3 and 0.5 (growth flips no triangle at an input
    // point: the region test cannot see a point), and no front vertex is beyond the level set.
    const double delta = GENERATE(0.3, 0.5);
    INFO("delta " << delta);
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", delta}}})},
        {"label_growth", true},
        {"optimize_offset", false},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", grid_2d({{"p", {{4, 4}}}, {"q", {{5, 4}}}})}}));
    const MeshData& out = res.first.at("mesh");
    const auto touched = band_touched_2d(out);
    const Vector2d q = result_points_2d(out).at("q").at(0);
    Eigen::Index qv = 0;
    for (Eigen::Index v = 1; v < out.V.rows(); ++v) {
        if ((out.V.row(v).head<2>().transpose() - q).norm() <
            (out.V.row(qv).head<2>().transpose() - q).norm())
            qv = v;
    }
    REQUIRE((out.V.row(qv).head<2>().transpose() - q).norm() == 0.);
    CHECK(touched[size_t(qv)] == 0);
    const Vector2d p = grid_point_2d({{4, 4}});
    for (const auto& e : result_front_2d(out)) {
        for (const Vector2d& x : e) CHECK((x - p).norm() <= delta);
    }
}

TEST_CASE("label-growth-held-crossing-2d", "[offset][2d]")
{
    // 3D's label-growth-held-crossing-3d one dimension down: p, the grid's centre, on the line
    // x = 0 between regions A (x < 0) and B (x > 0), offset to delta by label growth alone, B held
    // or protected. The band crosses the line as constructed, and the crossings move along it as
    // the front grows (the region test, 2026-11-20; until then the clean-up's tests and its
    // crossing slide). Every front vertex inside or on the level set and within 10% of it, on both
    // sides of the line and at the crossings. With an edge tag on the line as well: the flips'
    // own, as 3D's face tag on the plane.
    const double delta = GENERATE(0.3, 0.5);
    const bool protect = GENERATE(false, true);
    const bool sheet = GENERATE(false, true);
    INFO(
        "delta " << delta << (protect ? ", B protected" : "")
                 << (sheet ? ", an edge tag on the line" : ""));
    MeshData input = grid_2d(
        {{"p", {{4, 4}}}},
        {},
        GridRegion2d(),
        sheet ? std::vector<std::pair<std::string, GridPolyline2d>>{{"S", {{{4, 0}}, {{4, 8}}}}}
              : std::vector<std::pair<std::string, GridPolyline2d>>{});
    auto& tris = input.cells.at(CellType::Triangle);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(tris.connectivity.rows(), 2);
    for (Eigen::Index r = 0; r < tris.connectivity.rows(); ++r) {
        double x = 0.;
        for (int c = 0; c < 3; ++c) x += input.V(tris.connectivity(r, c), 0) / 3.;
        tags(r, x > 0. ? 1 : 0) = 1;
    }
    tris.attributes["tags"] = {tags, {"A", "B"}};
    nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", delta}}})},
        {"label_growth", true},
        {"optimize_offset", false},
        {"num_threads", 1}};
    if (protect) j["protected_tags"] = "B";
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const auto front = result_front_2d(res.first.at("mesh"));
    REQUIRE(!front.empty());
    const Vector2d p = grid_point_2d({{4, 4}});
    size_t on_line = 0;
    for (const auto& e : front) {
        for (const Vector2d& x : e) {
            CHECK((x - p).norm() <= delta);
            CHECK((x - p).norm() > 0.9 * delta);
            on_line += std::abs(x[0]) < 1e-12 ? 1 : 0;
        }
    }
    CHECK(on_line > 0); // the front still crosses the line
}

TEST_CASE("crossed-held-boundary-is-not-out-of-reach-2d", "[offset][2d]")
{
    // The reachability check (check_level_set_reachable()) on a boundary the band crosses as
    // constructed: label-growth-held-crossing-2d's input, B protected, offset to 0.3 through the
    // loop with label growth off, so the label-change test holds the line x = 0 and refuses every
    // triangle at a crossing vertex. Such a refusal is no sign the level set is out of reach: the
    // crossing moves along the line, and the loop converges. The check leaves a held corner the
    // front passes through out of its count (label_cleanup(), held_depth). MEASURED (2026-12-02)
    // with it counted: the run threw at turn 2; with the throw off, it converged, every front
    // vertex within 0.79 front_conv of the level set.
    const double delta = 0.3;
    MeshData input = grid_2d({{"p", {{4, 4}}}});
    auto& tris = input.cells.at(CellType::Triangle);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(tris.connectivity.rows(), 2);
    for (Eigen::Index r = 0; r < tris.connectivity.rows(); ++r) {
        double x = 0.;
        for (int c = 0; c < 3; ++c) x += input.V(tris.connectivity(r, c), 0) / 3.;
        tags(r, x > 0. ? 1 : 0) = 1;
    }
    tris.attributes["tags"] = {tags, {"A", "B"}};
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", delta}}})},
        {"label_growth", false},
        {"protected_tags", "B"},
        {"max_rounds", 10},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const auto front = result_front_2d(res.first.at("mesh"));
    REQUIRE(!front.empty());
    const Vector2d p = grid_point_2d({{4, 4}});
    size_t on_line = 0;
    for (const auto& e : front) {
        for (const Vector2d& x : e) {
            CHECK(std::abs((x - p).norm() - delta) <= 0.1 * delta);
            on_line += std::abs(x[0]) < 1e-12 ? 1 : 0;
        }
    }
    CHECK(on_line > 0); // the front still crosses the line
}

TEST_CASE("label-growth-split-edge-labels-2d", "[offset][2d]")
{
    // label-growth-held-crossing-2d's input, target 0.15, label growth alone: the run completes,
    // so its components checks hold (flood_fill() walks edges labelled 1 or 2, before and after
    // growth). Until 2026-11-23 the 2D optimization split -- the one growth's splits use -- left
    // its new edges' construction labels unset (the halves and the edges to the apexes), and here
    // a band vertex had every edge at 0: "CONNECTED COMPONENTS MISMATCH: 1 before, 2 after", B
    // held and protected alike (first MEASURED on the double disk, tag_1 a region, target 0.05).
    const bool protect = GENERATE(false, true);
    INFO((protect ? "B protected" : "B held"));
    MeshData input = grid_2d({{"p", {{4, 4}}}});
    auto& tris = input.cells.at(CellType::Triangle);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(tris.connectivity.rows(), 2);
    for (Eigen::Index r = 0; r < tris.connectivity.rows(); ++r) {
        double x = 0.;
        for (int c = 0; c < 3; ++c) x += input.V(tris.connectivity(r, c), 0) / 3.;
        tags(r, x > 0. ? 1 : 0) = 1;
    }
    tris.attributes["tags"] = {tags, {"A", "B"}};
    nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.15}}})},
        {"label_growth", true},
        {"optimize_offset", false},
        {"num_threads", 1}};
    if (protect) j["protected_tags"] = "B";
    REQUIRE_NOTHROW(components::topological_offset::topological_offset(j, {{"m", input}}));
}

namespace {
/// The result's front as vertex positions: every corner of a triangle shared by a band tet and a
/// tet outside the band. The 3D twin of result_front_2d()'s ends.
std::vector<Vector3d> result_front_vertices_3d(
    const MeshData& out,
    const std::string& band_tag = "newtag")
{
    const auto& tets = out.cells.at(CellType::Tetrahedron);
    const auto& tags = tets.attributes.at("tags");
    const auto it = std::find(tags.labels.begin(), tags.labels.end(), band_tag);
    REQUIRE(it != tags.labels.end());
    const Eigen::Index col = Eigen::Index(it - tags.labels.begin());
    const auto member = tags.integers();
    std::map<std::array<int64_t, 3>, std::vector<bool>> sides;
    for (Eigen::Index r = 0; r < tets.connectivity.rows(); ++r) {
        for (int skip = 0; skip < 4; ++skip) {
            std::array<int64_t, 3> f;
            int k = 0;
            for (int c = 0; c < 4; ++c) {
                if (c != skip) f[size_t(k++)] = tets.connectivity(r, c);
            }
            std::sort(f.begin(), f.end());
            sides[f].push_back(member(r, col) != 0);
        }
    }
    std::set<int64_t> vs;
    for (const auto& [f, s] : sides) {
        if (s.size() == 2 && s[0] != s[1]) vs.insert(f.begin(), f.end());
    }
    std::vector<Vector3d> x;
    for (const int64_t v : vs) x.push_back(out.V.row(Eigen::Index(v)).head<3>().transpose());
    return x;
}
} // namespace

TEST_CASE("label-growth-keeps-the-crossing-on-a-held-curve-2d", "[offset][2d]")
{
    // Growth never covers a held curve (Uday 2026-11-27): covering it takes a piece out of the
    // held object, which no homeomorphism mapping the held object onto itself gives. p offset to
    // 0.3 by growth alone with an edge-tag curve through it (the x axis, x in [-0.75, 0.75]), which
    // the band crosses as constructed (the march traces to 0.125). The construction releases the
    // band's covered curve edges, so the curve's piece on each side ends at the crossing, and the
    // crossing stays where the construction put it: on each side the band touches a run of the
    // curve from p out to 0.125 and nothing beyond it. (From 2026-11-25 to 11-27 growth's crossing
    // slide covered the piece's next edge pair by pair, out to the level set; MEASURED before it,
    // the double disk with tag_1 an edge tag at delta 0.1: the front up to 390 front_conv short
    // at the crossing -- the level set out of reach there, for the stall report to name.)
    const MeshData input =
        grid_2d({{"p", {{4, 4}}}}, {}, GridRegion2d(), {{"e", {{{1, 4}}, {{7, 4}}}}});
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
        {"label_growth", true},
        {"optimize_offset", false},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const MeshData& out = res.first.at("mesh");
    const auto touched = band_touched_2d(out);
    for (const int side : {-1, 1}) {
        INFO("side " << side);
        std::vector<std::pair<double, bool>> vs; // the curve's vertices on this side, nearest first
        for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
            const double x = out.V(v, 0), y = out.V(v, 1);
            if (y == 0. && x * side > 0. && std::abs(x) <= 0.75)
                vs.emplace_back(std::abs(x), touched[size_t(v)] != 0);
        }
        std::sort(vs.begin(), vs.end());
        REQUIRE(!vs.empty());
        size_t n_touched = 0;
        while (n_touched < vs.size() && vs[n_touched].second) ++n_touched;
        for (size_t k = n_touched; k < vs.size(); ++k) CHECK(!vs[k].second);
        REQUIRE(n_touched > 0);
        CHECK(vs[n_touched - 1].first <= 0.125 * (1. + 0.01)); // the trace's tolerance
    }
}

TEST_CASE("label-growth-keeps-held-contact-2d", "[offset][2d]")
{
    // The 2D twin of label-growth-keeps-held-contact-3d: p offset to 0.3 by growth alone with a
    // held object 0.25 from it, which the band never touches -- a held point q; a curve of the
    // curve group and one of an edge tag (y = 0.25, x in [-0.5, 0.5]); the boundary between
    // regions A (x < 0.25) and B, none, B or A protected; the box (p at x = -0.75). Before
    // 2026-11-25 2D growth asked no test of the curve group. And growth acts: some band corner
    // more than 0.2 from p.
    const std::string held = GENERATE(
        "point",
        "curve",
        "edge tag",
        "region",
        "region, B protected",
        "region, A protected",
        "box");
    INFO("held: " << held);
    const bool box = held == "box";
    const std::array<int, 2> pc = box ? std::array<int, 2>{{1, 4}} : std::array<int, 2>{{4, 4}};
    GridPoints2d points{{"p", pc}};
    if (held == "point") points.push_back({"q", {{5, 4}}});
    std::vector<GridPolyline2d> curves;
    if (held == "curve") curves.push_back({{{2, 5}}, {{6, 5}}});
    std::vector<std::pair<std::string, GridPolyline2d>> edge_tags;
    if (held == "edge tag") edge_tags.push_back({"e", {{{2, 5}}, {{6, 5}}}});
    const bool region = held.rfind("region", 0) == 0;
    const MeshData input = grid_2d(
        points,
        curves,
        region ? GridRegion2d([](const Vector2d& c) { return c.x() < 0.25 ? "A" : "B"; })
               : GridRegion2d(),
        edge_tags);
    nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
        {"label_growth", true},
        {"optimize_offset", false},
        {"num_threads", 1}};
    if (held == "region, B protected") j["protected_tags"] = "B";
    if (held == "region, A protected") j["protected_tags"] = "A";
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const MeshData& out = res.first.at("mesh");
    const auto touched = band_touched_2d(out);
    const Vector2d p = grid_point_2d(pc);
    size_t n_far = 0;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        if (touched[size_t(v)] && (out.V.row(v).head<2>().transpose() - p).norm() > 0.2) ++n_far;
    }
    CHECK(n_far > 0);
    const std::vector<char> in_b = region ? band_touched_2d(out, "B") : std::vector<char>{};
    size_t n_held = 0;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        const double x = out.V(v, 0), y = out.V(v, 1);
        bool on = false;
        if (held == "point") on = x == 0.25 && y == 0.;
        if (held == "curve" || held == "edge tag") on = y == 0.25 && std::abs(x) <= 0.5;
        if (region) on = in_b[size_t(v)] != 0;
        if (box) on = x == -1.;
        if (!on) continue;
        ++n_held;
        CHECK(touched[size_t(v)] == 0);
    }
    CHECK(n_held > 0);
}

TEST_CASE("label-growth-band-takes-the-tag-across-a-wall-2d", "[offset][2d]")
{
    // The 2D twin of label-growth-band-takes-the-tag-across-a-wall-3d: squares a and b sharing a
    // side, their interface offset both ways by growth alone, the band given the tag of c, the
    // region across the boxes' wall x = -0.5 (box_grid_2d() has no ambient tag). A triangle
    // inside the wall turns band while the one across stays c: the wall edge is front and held,
    // between a band triangle and a c triangle of one tag set under two labels.
    const Box2d a = {{2, 5, 2, 3}}, b = {{2, 5, 4, 5}}, c = {{0, 1, 2, 5}};
    const BoxGrid2d g = box_grid_2d({{"a", a}, {"b", b}, {"c", c}});
    const auto run = [&](const std::string& band) {
        auto mesh = run_offsets_2d(
            g,
            {{"offsets", nlohmann::json::array({direction_entry_2d("a & b", "both", band, 0.3)})},
             {"label_growth", true},
             {"num_threads", 1}},
            false);
        mesh->label_growth();
        return mesh;
    };
    std::unique_ptr<TopoOffsetTriMesh> own, shared;
    REQUIRE_NOTHROW(own = run("gap"));
    std::string log;
    {
        LogCapture2d capture;
        REQUIRE_NOTHROW(shared = run("c"));
        log = capture.log.str();
    }
    const std::string key = "flips making a region boundary edge front ";
    size_t made_front = 0;
    for (size_t at = log.find(key); at != std::string::npos; at = log.find(key, at + 1))
        made_front += std::stoul(log.substr(at + key.size()));
    CHECK(made_front > 0);
    const std::set<FaceCorners2d> band = faces_tagged_2d(*own, "gap");
    std::set<FaceCorners2d> across = faces_tagged_2d(*own, "c");
    across.insert(band.begin(), band.end());
    CHECK(faces_tagged_2d(*shared, "c") == across);
    CHECK(faces_tagged_2d(*shared, "a") == faces_tagged_2d(*own, "a"));
    CHECK(faces_tagged_2d(*shared, "b") == faces_tagged_2d(*own, "b"));
}

TEST_CASE("label-growth-3d", "[offset][3d]")
{
    // The 3D twin of label-growth-2d: p, the grid's centre, offset to delta past the march's
    // reach, growth alone; over front_conv_rel's whole range every front vertex inside or on the
    // level set and within front_conv of it, and the run's own checks hold.
    const double delta = GENERATE(0.3, 0.5);
    const double rel = GENERATE(0.01, 0.1, 0.5, 1.0);
    INFO("delta " << delta << ", front_conv_rel " << rel);
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", delta}}})},
        {"label_growth", true},
        {"optimize_offset", false},
        {"front_conv_rel", rel},
        {"envelope_size", 1e-4}, // under front_conv at every rel (startup refuses a wider one)
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", point_grid({{"p", {{4, 4, 4}}}})}}));
    const auto front = result_front_vertices_3d(res.first.at("mesh"));
    REQUIRE(!front.empty());
    const Vector3d p = grid_point({{4, 4, 4}});
    for (const Vector3d& x : front) {
        CHECK((x - p).norm() <= delta);
        CHECK((x - p).norm() > delta - rel * delta);
    }
}

TEST_CASE("label-growth-held-point-3d", "[offset][3d]")
{
    // The 3D twin of label-growth-held-point-2d: q, 0.25 from p, untouched by the band as
    // constructed, stays untouched under label_growth at delta 0.3 and 0.5, and no front vertex
    // is beyond the level set.
    const double delta = GENERATE(0.3, 0.5);
    INFO("delta " << delta);
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", delta}}})},
        {"label_growth", true},
        {"optimize_offset", false},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(
        res = components::topological_offset::topological_offset(
            j,
            {{"m", point_grid({{"p", {{4, 4, 4}}}, {"q", {{5, 4, 4}}}})}}));
    const MeshData& out = res.first.at("mesh");
    const auto touched = band_touched(out);
    const Vector3d q = result_points(out).at("q").at(0);
    Eigen::Index qv = 0;
    for (Eigen::Index v = 1; v < out.V.rows(); ++v) {
        if ((out.V.row(v).head<3>().transpose() - q).norm() <
            (out.V.row(qv).head<3>().transpose() - q).norm())
            qv = v;
    }
    REQUIRE((out.V.row(qv).head<3>().transpose() - q).norm() == 0.);
    CHECK(touched[size_t(qv)] == 0);
    const Vector3d p = grid_point({{4, 4, 4}});
    for (const Vector3d& x : result_front_vertices_3d(out)) CHECK((x - p).norm() <= delta);
}

TEST_CASE("label-growth-held-crossing-3d", "[offset][3d]")
{
    // A front that crosses a held surface (the double_sphere's crossing, on the grid): p, the
    // grid's centre, on the plane x = 0 between regions A (x < 0) and B (x > 0), offset to delta
    // by label growth alone. The band crosses the plane as constructed, and the crossing has to
    // move along it as the front grows. MEASURED before the region test (with the clean-up's
    // topology test, held objects' test and eligibility): on the double_sphere the front stayed
    // at the march's distance along the crossing. Every front vertex inside or on the level set and
    // within front_conv of it, on both sides of the plane and at the crossing.
    // With B protected (since 2026-11-20 the band takes its cells and they keep B), B's surface
    // stays held inside the band, and each side of it has to follow the other along it. With a
    // face tag on the plane as well (the double_sphere's sheet lies on tag_1's surface), the
    // face is the flips' own as the boundary is (LABEL GROWTH'S HELD OBJECTS). MEASURED
    // (2026-11-25, double_sphere out 0.15) with such a face taken as fixed: growth refused 142
    // flips at it and left the front 83 front_conv short.
    const double delta = GENERATE(0.3, 0.5);
    const bool protect = GENERATE(false, true);
    const bool sheet = GENERATE(false, true);
    INFO(
        "delta " << delta << (protect ? ", B protected" : "")
                 << (sheet ? ", a face tag on the plane" : ""));
    MeshData input = point_grid({{"p", {{4, 4, 4}}}});
    auto& tets = input.cells.at(CellType::Tetrahedron);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(tets.connectivity.rows(), 2);
    std::set<std::array<int, 3>> on_plane_faces;
    for (Eigen::Index r = 0; r < tets.connectivity.rows(); ++r) {
        double x = 0.;
        for (int c = 0; c < 4; ++c) x += input.V(tets.connectivity(r, c), 0) / 4.;
        tags(r, x > 0. ? 1 : 0) = 1;
        for (int s = 0; s < 4; ++s) {
            std::array<int, 3> f;
            for (int c = 0, m = 0; c < 4; ++c) {
                if (c != s) f[size_t(m++)] = int(tets.connectivity(r, c));
            }
            std::sort(f.begin(), f.end());
            if (input.V(f[0], 0) == 0. && input.V(f[1], 0) == 0. && input.V(f[2], 0) == 0.)
                on_plane_faces.insert(f);
        }
    }
    tets.attributes["tags"] = {tags, {"A", "B"}};
    if (sheet) {
        auto& faces = input.cells[CellType::Triangle];
        faces.connectivity.resize(Eigen::Index(on_plane_faces.size()), 3);
        DataMatrix<uint8_t> member = DataMatrix<uint8_t>::Ones(faces.connectivity.rows(), 1);
        Eigen::Index r = 0;
        for (const auto& f : on_plane_faces) {
            for (int c = 0; c < 3; ++c) faces.connectivity(r, c) = f[size_t(c)];
            ++r;
        }
        faces.attributes["tags"] = {member, {"S"}};
    }
    nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", delta}}})},
        {"label_growth", true},
        {"optimize_offset", false},
        {"num_threads", 1}};
    if (protect) j["protected_tags"] = "B";
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const auto front = result_front_vertices_3d(res.first.at("mesh"));
    REQUIRE(!front.empty());
    const Vector3d p = grid_point({{4, 4, 4}});
    size_t on_plane = 0;
    for (const Vector3d& x : front) {
        CHECK((x - p).norm() <= delta);
        CHECK((x - p).norm() > 0.9 * delta);
        on_plane += std::abs(x[0]) < 1e-12 ? 1 : 0;
    }
    CHECK(on_plane > 0); // the front still crosses the plane
}

TEST_CASE("crossed-held-boundary-is-not-out-of-reach-3d", "[offset][3d]" + release_only)
{
    // crossed-held-boundary-is-not-out-of-reach-2d's 3D twin, on label-growth-held-crossing-3d's
    // input: B protected, offset to 0.3 through the loop with label growth off. MEASURED
    // (2026-12-02): with the loop's clean-up free at crossing vertices (ELIGIBILITY) and a held
    // corner on the front counted, the run threw at turn 3 (one cell, its crossing vertex 0.094
    // inside the level set against front_conv 0.03); with the throw off, it converged, every front
    // vertex within 0.54 front_conv. Before, the clean-up skipped those cells and none was counted.
    const double delta = 0.3;
    MeshData input = point_grid({{"p", {{4, 4, 4}}}});
    auto& tets = input.cells.at(CellType::Tetrahedron);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(tets.connectivity.rows(), 2);
    for (Eigen::Index r = 0; r < tets.connectivity.rows(); ++r) {
        double x = 0.;
        for (int c = 0; c < 4; ++c) x += input.V(tets.connectivity(r, c), 0) / 4.;
        tags(r, x > 0. ? 1 : 0) = 1;
    }
    tets.attributes["tags"] = {tags, {"A", "B"}};
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", delta}}})},
        {"label_growth", false},
        {"protected_tags", "B"},
        {"max_rounds", 10},
        {"num_threads", 1}};
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const auto front = result_front_vertices_3d(res.first.at("mesh"));
    REQUIRE(!front.empty());
    const Vector3d p = grid_point({{4, 4, 4}});
    size_t on_plane = 0;
    for (const Vector3d& x : front) {
        CHECK(std::abs((x - p).norm() - delta) <= 0.1 * delta);
        on_plane += std::abs(x[0]) < 1e-12 ? 1 : 0;
    }
    CHECK(on_plane > 0); // the front still crosses the plane
}

TEST_CASE("collapse-keeps-the-region-flag-exact", "[offset][3d]" + release_only)
{
    // m_is_on_region is exactly vertex_has_region_face() through the loop: a collapse re-derives
    // it for the survivor and the dead edge's link (collapse_after_vertex()), so a vertex whose
    // last region face dies with the edge loses it. vertex_is_on_surface() reads the flag, and
    // compute_vertex_order() throws for a vertex it admits without a tracked face.
    // perform_sanity_checks compares the two and throws on a difference. Here p is offset to 0.6
    // by label growth across the held plane x = 0.25 between A and B
    // (crossed-held-boundary-is-not-out-of-reach-3d's input, the plane moved). MEASURED
    // (2026-12-09), with the survivor's flag the OR of the two ends and the link's left as it
    // was: two region faces that were also front, each the last region face of its third corner
    // ((0, 0.5, 0) and (0, 0, 0.5)), died in collapses of the remesh pass after growth, and the
    // check after that pass threw (2 vertices flagged with no region face) -- as on
    // image-simulation's aeropress `separate`, where the loop's clean-up then threw at turn 1.
    MeshData input = point_grid({{"p", {{4, 4, 4}}}});
    auto& tets = input.cells.at(CellType::Tetrahedron);
    DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(tets.connectivity.rows(), 2);
    for (Eigen::Index r = 0; r < tets.connectivity.rows(); ++r) {
        double x = 0.;
        for (int c = 0; c < 4; ++c) x += input.V(tets.connectivity(r, c), 0) / 4.;
        tags(r, x > 0.15 ? 1 : 0) = 1;
    }
    tets.attributes["tags"] = {tags, {"A", "B"}};
    const nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.6}}})},
        {"max_rounds", 1},
        {"perform_sanity_checks", true},
        {"throw_on_unreachable_level_set", false},
        {"throw_on_nonconvergence", false},
        {"num_threads", 1}};
    REQUIRE_NOTHROW(components::topological_offset::topological_offset(j, {{"m", input}}));
}

TEST_CASE("label-growth-two-bands-3d", "[offset][3d]")
{
    // Two offsets whose level sets overlap: boxes a and b 0.5 apart, each offset to delta by label
    // growth alone. Each band is a region of its own, so the region test keeps them apart as the
    // march made them (a cell touching both has no single tag to join): no vertex in both bands,
    // and every corner of a band within its own level set, up to the march's placement tolerance
    // (sphere_trace_target_rel_tol, 1%) where the march traced to delta itself (delta 0.2: the
    // level sets do not meet; 0.3 and 0.4: they overlap). MEASURED: where they overlap each front
    // stops a cell short of the other band (66 and 96 front vertices more than front_conv short
    // at 0.3 and 0.4, every refused cell there touching both bands), not asserted here.
    const double delta = GENERATE(0.2, 0.3, 0.4);
    INFO("delta " << delta);
    const std::array<int, 6> a = {{2, 2, 3, 4, 3, 4}}, b = {{5, 5, 3, 4, 3, 4}};
    MeshData out;
    REQUIRE_NOTHROW(
        out = components::topological_offset::topological_offset(
                  {{"input", "m"},
                   {"offsets",
                    nlohmann::json::array(
                        {{{"selection", "a"},
                          {"output_tags", {"a_band"}},
                          {"target_distance", delta}},
                         {{"selection", "b"},
                          {"output_tags", {"b_band"}},
                          {"target_distance", delta}}})},
                   {"label_growth", true},
                   {"optimize_offset", false},
                   {"num_threads", 1}},
                  {{"m", box_grid({{"a", a}, {"b", b}})}})
                  .first.at("mesh"));
    std::set<std::array<double, 3>> corners_a;
    for (const CellCorners& c : cells_tagged(out, "a_band")) {
        for (const auto& q : c) {
            corners_a.insert(q);
            CHECK(box_distance(Vector3d(q[0], q[1], q[2]), a) < 1.01 * delta);
        }
    }
    size_t n_b = 0;
    for (const CellCorners& c : cells_tagged(out, "b_band")) {
        ++n_b;
        for (const auto& q : c) {
            CHECK(corners_a.count(q) == 0);
            CHECK(box_distance(Vector3d(q[0], q[1], q[2]), b) < 1.01 * delta);
        }
    }
    CHECK(!corners_a.empty());
    CHECK(n_b > 0);
}

TEST_CASE("label-growth-keeps-held-contact-3d", "[offset][3d]")
{
    // Label growth keeps the construction's topology (LABEL GROWTH'S HELD OBJECTS and the region
    // test): a held object the band did not touch as constructed, the band never touches. p
    // offset to 0.3 by growth alone (the march traces to 0.125), with a held object 0.25 from p,
    // inside the level set: a held point q; a held curve (y = 0.25, x in [-0.5, 0.5]); the
    // boundary between regions A (x < 0.25) and B, with no tag protected, B protected, or A
    // protected (the band's cells in A keep A, so a flip moves no cell out of a tag and the
    // region test cannot see B); the box (p at x = -0.75). MEASURED before (2026-11-25): growth
    // flipped a cell at the curve's nearest point (0, 0.25, 0) into the band in its first round.
    // A curve through p (the x axis), which the band crosses as constructed: the band's cells
    // touch a run of it from p outward on each side and nothing beyond. And growth acts: some
    // band corner more than 0.2 from p.
    const std::string held = GENERATE(
        "point",
        "curve",
        "region",
        "region, B protected",
        "region, A protected",
        "box",
        "curve through p");
    INFO("held: " << held);
    const bool box = held == "box";
    const std::array<int, 3> pc =
        box ? std::array<int, 3>{{1, 4, 4}} : std::array<int, 3>{{4, 4, 4}};
    std::vector<std::pair<std::string, std::array<int, 3>>> points{{"p", pc}};
    if (held == "point") points.push_back({"q", {{5, 4, 4}}});
    std::vector<std::pair<std::string, GridPolyline>> curves;
    if (held == "curve") curves.push_back({"curve", {{{2, 5, 4}}, {{6, 5, 4}}}});
    if (held == "curve through p") curves.push_back({"curve", {{{1, 4, 4}}, {{7, 4, 4}}}});
    MeshData input = point_grid(points, curves);
    const bool region = held.rfind("region", 0) == 0;
    if (region) {
        auto& tets = input.cells.at(CellType::Tetrahedron);
        DataMatrix<uint8_t> tags = DataMatrix<uint8_t>::Zero(tets.connectivity.rows(), 2);
        for (Eigen::Index r = 0; r < tets.connectivity.rows(); ++r) {
            double x = 0.;
            for (int c = 0; c < 4; ++c) x += input.V(tets.connectivity(r, c), 0) / 4.;
            tags(r, x > 0.25 ? 1 : 0) = 1;
        }
        tets.attributes["tags"] = {tags, {"A", "B"}};
    }
    nlohmann::json j = {
        {"input", "m"},
        {"offsets", nlohmann::json::array({{{"selection", "p"}, {"target_distance", 0.3}}})},
        {"label_growth", true},
        {"optimize_offset", false},
        {"num_threads", 1}};
    if (held == "region, B protected") j["protected_tags"] = "B";
    if (held == "region, A protected") j["protected_tags"] = "A";
    ComponentResult res;
    REQUIRE_NOTHROW(res = components::topological_offset::topological_offset(j, {{"m", input}}));
    const MeshData& out = res.first.at("mesh");
    const auto touched = band_touched(out);
    const Vector3d p = grid_point(pc);
    size_t n_far = 0;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        if (touched[size_t(v)] && (out.V.row(v).transpose() - p).norm() > 0.2) ++n_far;
    }
    CHECK(n_far > 0);
    if (held == "curve through p") {
        for (const int side : {-1, 1}) {
            INFO("side " << side);
            const auto vs = curve_side(out, touched, side);
            REQUIRE(!vs.empty());
            size_t n_touched = 0;
            while (n_touched < vs.size() && vs[n_touched].second) ++n_touched;
            CHECK(n_touched > 0);
            for (size_t k = n_touched; k < vs.size(); ++k) CHECK(!vs[k].second);
        }
        return;
    }
    const std::vector<char> in_b = region ? band_touched(out, "B") : std::vector<char>{};
    size_t n_held = 0;
    for (Eigen::Index v = 0; v < out.V.rows(); ++v) {
        const double x = out.V(v, 0), y = out.V(v, 1), z = out.V(v, 2);
        bool on = false;
        if (held == "point") on = x == 0.25 && y == 0. && z == 0.;
        if (held == "curve") on = y == 0.25 && z == 0. && std::abs(x) <= 0.5;
        if (region) on = in_b[size_t(v)] != 0;
        if (box) on = x == -1.;
        if (!on) continue;
        ++n_held;
        CHECK(touched[size_t(v)] == 0);
    }
    CHECK(n_held > 0);
}

TEST_CASE("label-growth-band-takes-the-tag-across-a-wall-3d", "[offset][3d]")
{
    // Two boxes sharing a face, their interface offset both ways by growth alone, the band given
    // the tag of the region outside the boxes (the gaussian model's "separate" stage, 2026-12-08).
    // Growth takes a cell inside a wall while the cell outside it is still out of the band, so the
    // wall face turns front and stays held: it still bounds the region outside, as a band cell's
    // regions are its protected tags alone (face_bounds_regions()). Its two cells then carry one
    // tag set, the band's and the outside's, under two labels. The label-change test's held faces
    // read the labels too: until 2026-12-08 they read the tags alone, so after the flip the wall
    // face read as a sheet, and the check that a flip makes no face front that the test held threw
    // ("cell N makes held face M front, which the label-change test forbids"). With the outside's
    // tag the run is the run with a tag of its own, the band renamed.
    const std::array<int, 6> a = {{2, 5, 2, 5, 2, 3}}, b = {{2, 5, 2, 5, 4, 5}};
    const auto run = [&](const std::string& band) {
        return run_offsets_3d(
            box_grid({{"a", a}, {"b", b}}),
            {{"offsets",
              nlohmann::json::array(
                  {{{"selection", "a & b"},
                    {"direction", "both"},
                    {"output_tags", {band}},
                    {"target_distance", 0.3}}})},
             {"label_growth", true}},
            false);
    };
    // The cells carrying `tag`, each as its corners' positions in sorted order (cells_tagged()).
    const auto tagged = [](const TopoOffsetTetMesh& m, const std::string& tag) {
        const auto it = m.m_tag_name_to_id.find(tag);
        REQUIRE(it != m.m_tag_name_to_id.end());
        std::set<CellCorners> out;
        for (const auto& t : m.get_tets()) {
            const size_t tid = t.tid(m);
            if (!m.m_tet_attribute[tid].tag.count(it->second)) continue;
            CellCorners c;
            const auto vs = m.oriented_tet_vids(tid);
            for (int k = 0; k < 4; ++k) {
                const Vector3d& q = m.m_vertex_attribute[vs[size_t(k)]].m_posf;
                c[size_t(k)] = {{q[0], q[1], q[2]}};
            }
            std::sort(c.begin(), c.end());
            out.insert(c);
        }
        return out;
    };
    std::unique_ptr<TopoOffsetTetMesh> own, shared;
    REQUIRE_NOTHROW(own = run("gap"));
    std::string log;
    {
        LogCapture2d capture;
        REQUIRE_NOTHROW(shared = run("ambient"));
        log = capture.log.str();
    }
    // The case: growth's flips turned held faces front (the walls'), each a throw before.
    const std::string key = "flips making a region boundary face front ";
    size_t made_front = 0;
    for (size_t at = log.find(key); at != std::string::npos; at = log.find(key, at + 1))
        made_front += std::stoul(log.substr(at + key.size()));
    CHECK(made_front > 0);
    const std::set<CellCorners> band = tagged(*own, "gap");
    std::set<CellCorners> outside = tagged(*own, "ambient");
    outside.insert(band.begin(), band.end());
    CHECK(tagged(*shared, "ambient") == outside);
    CHECK(tagged(*shared, "a") == tagged(*own, "a"));
    CHECK(tagged(*shared, "b") == tagged(*own, "b"));
}

TEST_CASE("held-patch-out-of-reach-3d", "[offset][3d]")
{
    // The level set out of reach on a held surface's patch (check_held_patches_reachable(),
    // 2026-11-26): box a (x, y, z in [-0.25, 0.25]) offset outward, with region s one cube thick
    // against a's face x = 0.25 (x in [0.25, 0.5]). s's boundary off a is one patch, its far face
    // and the four sides that end on a. At target 0.7 the patch lies wholly more than front_conv
    // (0.07) inside the level set even by the check's bound (on a far-face triangle the least
    // corner distance, 0.25, plus the longest edge, 0.354); the march (to 0.125) and growth leave
    // a piece of the far face uncovered, which cannot vanish without changing the band's topology
    // on s's boundary: the run throws right after construction. At target 0.2 the far face lies
    // beyond the level set (d = 0.25): not this condition. MEASURED before it (prism_out_0.05D
    // with one held sphere over it, 2026-11-26): the sphere's cap left one uncovered face after
    // growth, and the run went 30 turns unresolved without check_level_set_reachable() firing.
    // The range: d's max over the patch is 0.25 (the far face), which min_max_corner_distance()
    // bounds exactly here, so the condition holds iff 0.9 target > 0.25, target > 0.278.
    // Where the check fires, the driver throws before its loop; where it does not, only the
    // steps before the loop run (run_offsets_3d(), loop false): the loop is not what is tested.
    // MEASURED (CI, 2026-12-01) with the driver's loop for those targets: 1498-1500 s on Windows
    // Debug against its 1500 s limit, 55-109 s on the other Debug jobs.
    const double target = GENERATE(0.2, 0.25, 0.27, 0.29, 0.35, 0.5, 0.7);
    INFO("target " << target);
    const MeshData input = box_grid({{"a", {{3, 4, 3, 4, 3, 4}}}, {"s", {{5, 5, 3, 4, 3, 4}}}});
    const nlohmann::json offsets =
        nlohmann::json::array({{{"selection", "a"}, {"target_distance", target}}});
    if (0.9 * target > 0.25) {
        const nlohmann::json j = {
            {"input", "m"},
            {"offsets", offsets},
            {"max_rounds", 1},
            {"num_threads", 1},
            {"throw_on_nonconvergence", false}};
        REQUIRE_THROWS_WITH(
            components::topological_offset::topological_offset(j, {{"m", input}}),
            Catch::Matchers::ContainsSubstring(
                "after construction: the level set is out of reach"));
    } else {
        REQUIRE_NOTHROW(run_offsets_3d(input, {{"offsets", offsets}}, false));
    }
}

TEST_CASE("held-patch-out-of-reach-2d", "[offset][2d]")
{
    // The 2D twin of held-patch-out-of-reach-3d: square a (x, y in [-0.25, 0.25]) offset outward,
    // with region s one square thick against a's side x = 0.25. s's boundary off a is one patch,
    // its far side and the two short sides that end on a. At target 0.6 it lies wholly more than
    // front_conv (0.06) inside the level set: the run throws right after construction. At target
    // 0.2 the far side is beyond it. The range: d's max over the patch is 0.25, which
    // ExactBandIntegral2D::distance_bound() bounds exactly here, so the condition holds iff 0.9
    // target > 0.25, target > 0.278.
    const double target = GENERATE(0.2, 0.25, 0.27, 0.29, 0.35, 0.6);
    INFO("target " << target);
    const MeshData input = box_mesh_2d({{"a", {{3, 4, 3, 4}}}, {"s", {{5, 5, 3, 4}}}});
    const nlohmann::json j = {
        {"offsets", nlohmann::json::array({{{"selection", "a"}, {"target_distance", target}}})},
        {"max_rounds", 1}};
    if (0.9 * target > 0.25) {
        REQUIRE_THROWS_WITH(
            run_offsets_driver_2d(input, j),
            Catch::Matchers::ContainsSubstring(
                "after construction: the level set is out of reach"));
    } else {
        REQUIRE_NOTHROW(run_offsets_driver_2d(input, j));
    }
}

namespace {
/// y of P = (1, y), 2^-80 above the edge from A = (0, 0) to B = (3, 1): its rounding is below that
/// edge, so the sliver (A, B, P) is inverted with P's double and not with P exact.
Rational sliver_p_y()
{
    return Rational(1.) / Rational(3.) + Rational(std::ldexp(1., -80));
}
/// The one vertex of `mesh` whose id is not below `n`, the vertex count before a split: its new
/// vertex.
template <typename Mesh>
size_t new_vertex(const Mesh& mesh, const size_t n)
{
    std::vector<size_t> found;
    for (const auto& v : mesh.get_vertices())
        if (v.vid(mesh) >= n) found.push_back(v.vid(mesh));
    REQUIRE(found.size() == 1);
    return found[0];
}
} // namespace

// The simplicial embedding's face split, next to a vertex handed on exactly (V_rational): the
// double centroid of the corners' m_posf inverts a child, so the new vertex goes to the face's
// exact centroid, un-rounded (place_split_vertex()); before, invariants() refused the split and the
// embedding threw. A face of rounded corners still gets the double centroid.
TEST_CASE("face_split_2d_exact_centroid", "[split_op][2d][rational]")
{
    const auto load = [](TopoOffsetTriMesh& mesh) {
        Eigen::MatrixXd V(3, 2);
        V << 0, 0, 3, 1, 1, 0.5; // P at (1, 0.5) for the load
        Eigen::MatrixXi F(1, 3);
        F << 0, 1, 2;
        MatrixSi Tags(1, 1);
        Tags.coeffRef(0, 0) = 0;
        MatrixXd V_env_dummy;
        MatrixXi F_env_dummy;
        mesh.init_from_image(V, F, Tags, V_env_dummy, F_env_dummy, {"a"});
    };
    Parameters param;
    param.envelope_size = 1e-3; // tests skip Parameters::init(); give the build a real eps
    std::vector<TriMesh::Tuple> new_t;

    // rounded corners: the double centroid, as before
    {
        TopoOffsetTriMesh mesh(param, 0);
        load(mesh);
        REQUIRE(mesh.split_face(mesh.tuple_from_simplex(simplex::Face(0, 1, 2)), new_t));
        const auto& va = mesh.m_vertex_attribute[new_vertex(mesh, 3)];
        CHECK(va.m_is_rounded);
        CHECK(va.m_posf == Vector2d((Vector2d(0, 0) + Vector2d(3, 1) + Vector2d(1, 0.5)) / 3));
    }
    // P exact
    TopoOffsetTriMesh mesh(param, 0);
    load(mesh);
    const Vector2r P(Rational(1.), sliver_p_y());
    mesh.set_exact_vertex_position(2, P);
    REQUIRE_FALSE(mesh.m_vertex_attribute[2].m_is_rounded);
    REQUIRE_FALSE(mesh.is_inverted(size_t(0)));
    REQUIRE(mesh.split_face(mesh.tuple_from_simplex(simplex::Face(0, 1, 2)), new_t));
    const auto& va = mesh.m_vertex_attribute[new_vertex(mesh, 3)];
    CHECK_FALSE(va.m_is_rounded);
    const Vector2r centroid =
        (Vector2r(Rational(0.), Rational(0.)) + Vector2r(Rational(3.), Rational(1.)) + P) / 3;
    CHECK(va.pos()[0] == centroid[0]);
    CHECK(va.pos()[1] == centroid[1]);
    for (const auto& f : mesh.get_faces()) CHECK_FALSE(mesh.is_inverted(f.fid(mesh)));
}

// As face_split_2d_exact_centroid, in 3D: the sliver face (A, B, P) shared by two tets, and the tet
// (A, B, P, D) split at its centroid.
TEST_CASE("face_and_tet_split_3d_exact_centroid", "[split_op][3d][rational]")
{
    // A, B, P (for the load at (1, 0.5, 0)), D above the plane z = 0, E below
    Eigen::MatrixXd V(5, 3);
    V << 0, 0, 0, 3, 1, 0, 1, 0.5, 0, 1, 1, 1, 1, 1, -1;
    const Vector3r P(Rational(1.), sliver_p_y(), Rational(0.));
    const auto load = [&](TopoOffsetTetMesh& mesh, const Eigen::MatrixXi& T) {
        MatrixSi Tags(T.rows(), 1);
        for (int i = 0; i < T.rows(); ++i) Tags.coeffRef(i, 0) = 0;
        MatrixXd V_env_dummy;
        MatrixXi F_env_dummy;
        mesh.init_from_image(V, T, Tags, V_env_dummy, F_env_dummy, {"a"});
        mesh.set_exact_vertex_position(2, P);
        REQUIRE_FALSE(mesh.m_vertex_attribute[2].m_is_rounded);
        for (const auto& t : mesh.get_tets()) REQUIRE_FALSE(mesh.is_inverted(t));
    };
    const auto check_children =
        [](const TopoOffsetTetMesh& mesh, const size_t v, const Vector3r& centroid) {
            const auto& va = mesh.m_vertex_attribute[v];
            CHECK_FALSE(va.m_is_rounded);
            for (int k = 0; k < 3; ++k) CHECK(va.pos()[k] == centroid[k]);
            for (const auto& t : mesh.get_tets()) CHECK_FALSE(mesh.is_inverted(t));
        };
    const Vector3r A(Rational(0.), Rational(0.), Rational(0.));
    const Vector3r B(Rational(3.), Rational(1.), Rational(0.));
    const Vector3r D(Rational(1.), Rational(1.), Rational(1.));
    Parameters param;
    std::vector<TetMesh::Tuple> new_t;

    SECTION("face split")
    {
        Eigen::MatrixXi T(2, 4);
        T << 0, 1, 2, 3, 0, 2, 1, 4;
        TopoOffsetTetMesh mesh(param, 0);
        load(mesh, T);
        const size_t n = mesh.get_vertices().size();
        REQUIRE(mesh.split_face(std::get<0>(mesh.tuple_from_face({{0, 1, 2}})), new_t));
        check_children(mesh, new_vertex(mesh, n), Vector3r((A + B + P) / 3));
    }
    SECTION("tet split")
    {
        Eigen::MatrixXi T(1, 4);
        T << 0, 1, 2, 3;
        TopoOffsetTetMesh mesh(param, 0);
        load(mesh, T);
        const size_t n = mesh.get_vertices().size();
        REQUIRE(mesh.split_tet(mesh.get_tets()[0], new_t));
        check_children(mesh, new_vertex(mesh, n), Vector3r((A + B + P + D) / 4));
    }
}
