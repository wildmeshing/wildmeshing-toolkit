// check_extrusion_directions: what the veto refuses and keeps, and what the whole-surface check
// finds, on a mesh small enough to see.

#include <wmtk/components/tetwild/TetWildMesh.h>
#include <wmtk/envelope/Envelope.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>

using namespace wmtk;
using namespace wmtk::components::tetwild;

namespace {

/// The vertex at (i, j, k) of a 2 x 2 x 1 block of unit cubes.
size_t block_vid(size_t i, size_t j, size_t k)
{
    return (k * 3 + j) * 3 + i;
}

Vector3d block_pos(size_t v)
{
    return Vector3d(double(v % 3), double((v / 3) % 3), double(v / 9));
}

/// A 2 x 2 x 1 block of unit cubes, six tets each, whose top (z = 1) is the tracked surface,
/// facing up (test_surface_folds.cpp's).
void build_block(TetWildMesh& mesh)
{
    static const std::array<std::array<int, 4>, 6> KUHN = {{
        {{0, 1, 3, 7}},
        {{0, 1, 5, 7}},
        {{0, 4, 5, 7}},
        {{0, 2, 3, 7}},
        {{0, 2, 6, 7}},
        {{0, 4, 6, 7}},
    }};
    std::vector<std::array<size_t, 4>> tets;
    for (size_t j = 0; j < 2; ++j) {
        for (size_t i = 0; i < 2; ++i) {
            for (const auto& t : KUHN) {
                std::array<size_t, 4> vs;
                for (int c = 0; c < 4; ++c) {
                    vs[c] = block_vid(i + (t[c] & 1), j + ((t[c] >> 1) & 1), (t[c] >> 2) & 1);
                }
                const Vector3d a = block_pos(vs[0]), b = block_pos(vs[1]), c = block_pos(vs[2]),
                               d = block_pos(vs[3]);
                if ((b - a).cross(c - a).dot(d - a) < 0) std::swap(vs[1], vs[2]);
                tets.push_back(vs);
            }
        }
    }
    mesh.init(18, tets);
    std::vector<VertexAttributes> va(18);
    for (size_t v = 0; v < 18; ++v) {
        va[v].m_posf = block_pos(v);
        va[v].set_pos_to_posf();
        va[v].m_is_rounded = true;
        va[v].m_is_on_surface = v >= 9;
        va[v].m_sizing_scalar = 1.0;
    }
    std::vector<TetAttributes> ta(tets.size());
    mesh.create_mesh_attributes(va, ta);
    for (const auto& t : tets) {
        for (const auto& f : std::array<std::array<size_t, 3>, 4>{
                 {{{t[0], t[1], t[2]}},
                  {{t[0], t[1], t[3]}},
                  {{t[0], t[2], t[3]}},
                  {{t[1], t[2], t[3]}}}}) {
            if (f[0] < 9 || f[1] < 9 || f[2] < 9) continue;
            const auto [_, fid] = mesh.tuple_from_face(f);
            auto& fa = mesh.m_face_attribute[fid];
            fa.m_is_surface_fs = true;
            const Vector3d n =
                (block_pos(f[1]) - block_pos(f[0])).cross(block_pos(f[2]) - block_pos(f[0]));
            fa.set_orientation_along(LabelIds{0}, f, n.z() > 0 ? 1 : -1);
        }
    }
}

struct Block
{
    Parameters params;
    std::unique_ptr<TetWildMesh> mesh;
    explicit Block(double epsilon = 0.5, bool folds = false)
    {
        params.init(Vector3d(-1, -1, -1), Vector3d(3, 3, 2));
        params.check_extrusion_directions = true;
        params.extrusion_direction_epsilon = epsilon;
        params.check_surface_folds = folds;
        // An envelope around the top, which a split of a top edge is held to.
        auto env = std::make_shared<Envelope>();
        env->init(
            std::vector<Vector3d>{
                Vector3d(0, 0, 1),
                Vector3d(2, 0, 1),
                Vector3d(2, 2, 1),
                Vector3d(0, 2, 1)},
            std::vector<Eigen::Vector3i>{Eigen::Vector3i(0, 1, 2), Eigen::Vector3i(0, 2, 3)},
            0.1);
        mesh = std::make_unique<TetWildMesh>(params, env, 0);
        build_block(*mesh);
    }
};

} // namespace

TEST_CASE("tetwild-extrusion-veto", "[tetwild][extrusion]")
{
    // epsilon 0.5: a direction within 60 degrees of every face normal.
    Block b;
    TetWildMesh& mesh = *b.mesh;
    REQUIRE(mesh.checks_tracked_surface());

    // The centre of the top: its star is six faces, the hexagon (0,0) (1,0) (2,1) (2,2) (1,2)
    // (0,1) around it.
    const size_t c = block_vid(1, 1, 1);
    Vector3d& p = mesh.m_vertex_attribute[c].m_posf;
    const Vector3d home = p;
    CHECK(mesh.extrusion_feasible_at(c));

    // Lifted a little, it keeps a direction, and so do its neighbours.
    mesh.tracked_surface_before({c}, false);
    p = home + Vector3d(0.1, 0, 0.5);
    CHECK(mesh.tracked_surface_after({c}, false));
    CHECK(mesh.m_extrusion_refusals == 0);

    // Lifted into a spike, its faces are too steep for any direction to clear them all by 0.5.
    p = home;
    mesh.tracked_surface_before({c}, false);
    p = home + Vector3d(0, 0, 3);
    CHECK_FALSE(mesh.extrusion_feasible_at(c));
    CHECK_FALSE(mesh.tracked_surface_after({c}, false));
    CHECK(mesh.m_extrusion_refusals == 1);

    // Past the hexagon's edge, two faces turn over.
    p = home;
    mesh.tracked_surface_before({c}, false);
    p = home + Vector3d(1.5, 0, 0);
    CHECK_FALSE(mesh.tracked_surface_after({c}, false));
    CHECK(mesh.m_extrusion_refusals == 2);

    // A vertex already without a direction may stay without one, and may get one back.
    mesh.tracked_surface_before({c}, false);
    p = home + Vector3d(0, 0, 4);
    CHECK(mesh.tracked_surface_after({c}, false));
    mesh.tracked_surface_before({c}, false);
    p = home;
    CHECK(mesh.tracked_surface_after({c}, false));
    CHECK(mesh.m_extrusion_refusals == 2);

    // The vertices around count too. Spiked, c has no direction, and (2, 1) still has one;
    // moved past (2, 1), c turns two of that vertex's faces over, and the move is refused for it.
    const size_t right = block_vid(2, 1, 1);
    p = home + Vector3d(0, 0, 3);
    CHECK_FALSE(mesh.extrusion_feasible_at(c));
    REQUIRE(mesh.extrusion_feasible_at(right));
    mesh.tracked_surface_before({c}, false);
    p = home + Vector3d(1.5, 0, 0);
    CHECK_FALSE(mesh.extrusion_feasible_at(right));
    CHECK_FALSE(mesh.tracked_surface_after({c}, false));
    CHECK(mesh.m_extrusion_refusals == 3);
    p = home;

    // Away from the surface, nothing is checked.
    const size_t below = block_vid(1, 1, 0);
    mesh.tracked_surface_before({below}, false);
    mesh.m_vertex_attribute[below].m_posf += Vector3d(0, 0, 5);
    CHECK(mesh.tracked_surface_after({below}, false));
    mesh.m_vertex_attribute[below].m_posf = block_pos(below);
}

TEST_CASE("tetwild-extrusion-veto-options", "[tetwild][extrusion]")
{
    // With both checks off the hooks are not called; with the fold check on alone, nothing of the
    // extrusion check runs.
    Parameters params;
    params.init(Vector3d(-1, -1, -1), Vector3d(3, 3, 2));
    TetWildMesh off(params, std::make_shared<Envelope>(), 0);
    CHECK_FALSE(off.checks_tracked_surface());
    params.check_surface_folds = true;
    CHECK(off.checks_tracked_surface());

    Block folds_only(0.5, true);
    folds_only.params.check_extrusion_directions = false;
    TetWildMesh& mesh = *folds_only.mesh;
    const size_t c = block_vid(1, 1, 1);
    Vector3d& p = mesh.m_vertex_attribute[c].m_posf;
    const Vector3d home = p;
    mesh.tracked_surface_before({c}, false);
    p = home + Vector3d(0, 0, 3); // steep, but no fold
    CHECK(mesh.tracked_surface_after({c}, false));
    CHECK(mesh.m_extrusion_refusals == 0);
    CHECK(mesh.m_surface_fold_refusals == 0);
}

TEST_CASE("tetwild-extrusion-whole-surface", "[tetwild][extrusion]")
{
    Block b(1e-3);
    TetWildMesh& mesh = *b.mesh;
    // Every failure in exactly one class.
    const auto classes_add_up = [](const TetOptimizerMesh::ExtrusionDirections& e) {
        return e.n_non_manifold_failures + e.n_non_orientable_failures + e.n_degenerate_failures +
                   e.manifold_failures.size() ==
               e.n_failures;
    };

    SECTION("a flat top")
    {
        const auto e = mesh.extrusion_directions();
        CHECK(e.faces.size() == 8);
        REQUIRE(e.vertices.size() == 9);
        CHECK(e.n_failures == 0);
        CHECK(classes_add_up(e));
        CHECK(e.n_non_manifold_edges == 0);
        CHECK(e.n_pinched_vertices == 0);
        CHECK(e.n_turned_faces == 0);
        CHECK(e.n_degenerate_faces == 0);
        for (size_t k = 0; k < e.vertices.size(); ++k) {
            CHECK(e.vertices[k] == 9 + k);
            CHECK((e.directions[k] - Vector3d::UnitZ()).norm() < 1e-15);
            CHECK(e.margins[k] == 1);
            CHECK(e.feasible[k] == 1);
        }
        // Oriented as the tracked faces are: up.
        for (const auto& f : e.faces) {
            const Vector3d n =
                (block_pos(f[1]) - block_pos(f[0])).cross(block_pos(f[2]) - block_pos(f[0]));
            CHECK(n.z() > 0);
        }
    }
    SECTION("a face oriented against its neighbours")
    {
        // Turned back by the majority, and the vertices keep their directions; locally, its
        // corners have none (their stars do not meet consistently).
        const std::array<size_t, 3> f = {
            {block_vid(0, 0, 1), block_vid(1, 0, 1), block_vid(1, 1, 1)}};
        const auto [_, fid] = mesh.tuple_from_face(f);
        auto& fa = mesh.m_face_attribute[fid];
        fa.set_orientation_along(LabelIds{0}, f, -fa.orientation_along(f));
        CHECK_FALSE(mesh.extrusion_feasible_at(block_vid(1, 1, 1)));
        const auto e = mesh.extrusion_directions();
        CHECK(e.n_turned_faces == 1);
        CHECK(e.n_failures == 0);
        for (const auto& g : e.faces) {
            const Vector3d n =
                (block_pos(g[1]) - block_pos(g[0])).cross(block_pos(g[2]) - block_pos(g[0]));
            CHECK(n.z() > 0);
        }
    }
    SECTION("a non-manifold edge")
    {
        // A wall under the top's middle row, x = 1, tracked too: the top's edges along it have
        // three faces each.
        size_t n_wall = 0;
        for (const auto& t : mesh.get_tets()) {
            for (int j = 0; j < 4; ++j) {
                const TetMesh::Tuple face = mesh.tuple_from_face(t.tid(mesh), j);
                const auto vs = mesh.get_face_vids(face);
                if (std::all_of(vs.begin(), vs.end(), [](size_t v) { return v % 3 == 1; })) {
                    auto& fa = mesh.m_face_attribute[face.fid(mesh)];
                    if (fa.m_is_surface_fs) continue;
                    fa.m_is_surface_fs = true;
                    fa.set_orientation_along(LabelIds{0}, vs, 1);
                    ++n_wall;
                }
            }
        }
        REQUIRE(n_wall == 4);
        const auto e = mesh.extrusion_directions();
        CHECK(e.n_non_manifold_edges == 2);
        CHECK(e.n_non_manifold_vertices == 3);
        CHECK(e.n_failures >= 3);
        CHECK(e.n_non_manifold_failures >= 3);
        CHECK(classes_add_up(e));
        for (size_t k = 0; k < e.vertices.size(); ++k) {
            if (e.vertices[k] >= 9 && e.vertices[k] % 3 == 1) CHECK(e.feasible[k] == 0);
        }
        CHECK_FALSE(mesh.extrusion_feasible_at(block_vid(1, 1, 1)));
    }
    SECTION("a face of zero area")
    {
        // The centre on the edge (0,0)-(1,0): the face (0,0) (1,0) c has no normal.
        mesh.m_vertex_attribute[block_vid(1, 1, 1)].m_posf = Vector3d(0.5, 0, 1);
        const auto e = mesh.extrusion_directions();
        CHECK(e.n_degenerate_faces == 1);
        CHECK(e.n_degenerate_vertices == 3);
        CHECK(e.n_failures >= 3);
        CHECK(e.n_degenerate_failures == 3);
        CHECK(classes_add_up(e));
        CHECK_FALSE(mesh.extrusion_feasible_at(block_vid(0, 0, 1)));
    }
    SECTION("two fans meeting at a vertex")
    {
        // Only the top squares (0,0) and (1,1) stay tracked: their faces meet at the centre
        // alone. Every normal there points up, but the centre joins two fans: pinched.
        for (const auto& t : mesh.get_tets()) {
            for (int j = 0; j < 4; ++j) {
                const TetMesh::Tuple face = mesh.tuple_from_face(t.tid(mesh), j);
                const auto vs = mesh.get_face_vids(face);
                if (!std::all_of(vs.begin(), vs.end(), [](size_t v) { return v >= 9; })) continue;
                const size_t x = std::min({vs[0] % 3, vs[1] % 3, vs[2] % 3});
                const size_t y = std::min({(vs[0] / 3) % 3, (vs[1] / 3) % 3, (vs[2] / 3) % 3});
                if (x != y) mesh.m_face_attribute[face.fid(mesh)].m_is_surface_fs = false;
            }
        }
        const size_t centre = block_vid(1, 1, 1);
        CHECK_FALSE(mesh.extrusion_feasible_at(centre));
        CHECK(mesh.extrusion_feasible_at(block_vid(0, 0, 1)));
        CHECK(mesh.extrusion_feasible_at(block_vid(2, 2, 1)));
        const auto e = mesh.extrusion_directions();
        CHECK(e.faces.size() == 4);
        REQUIRE(e.vertices.size() == 7);
        CHECK(e.n_non_manifold_edges == 0);
        CHECK(e.n_pinched_vertices == 1);
        CHECK(e.n_failures == 1);
        CHECK(e.n_non_manifold_failures == 1);
        CHECK(e.manifold_failures.empty());
        CHECK(classes_add_up(e));
        for (size_t k = 0; k < e.vertices.size(); ++k) {
            CHECK(e.feasible[k] == (e.vertices[k] != centre ? 1 : 0));
            // Its normals alone would do.
            if (e.vertices[k] == centre) CHECK(e.margins[k] == 1);
        }
    }
}

TEST_CASE("tetwild-extrusion-split", "[tetwild][extrusion]")
{
    // A split of a top edge halves its faces in place: allowed, and every vertex, the new one
    // too, keeps its direction.
    Block b(0.5);
    TetWildMesh& mesh = *b.mesh;
    const TetMesh::Tuple e = mesh.tuple_from_edge({{block_vid(1, 1, 1), block_vid(2, 2, 1)}});
    std::vector<TetMesh::Tuple> new_edges;
    REQUIRE(mesh.split_edge(e, new_edges));
    CHECK(mesh.m_extrusion_refusals == 0);
    const auto d = mesh.extrusion_directions();
    CHECK(d.vertices.size() == 10);
    CHECK(d.n_failures == 0);
}
