#include <Eigen/Geometry>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <wmtk/components/prismatic_mesh/junction_protection.hpp>
#include <wmtk/components/prismatic_mesh/quality_improvement.hpp>

using namespace wmtk::components::prismatic_mesh;
namespace {
using Tri = std::array<size_t, 3>;
using Tet = std::array<size_t, 4>;

PrismaticMeshInput surface_fixture(const std::vector<Tri>& faces, bool rod = false)
{
    PrismaticMeshInput input;
    constexpr size_t nv = 8;
    input.vertices.resize(nv + faces.size() + (rod ? 2 : 0), 3);
    input.vertices.topRows(nv) << 0, 0, 0, 1, 0, 0, 0, 1, 0, -1, 0, 0, 0, -1, 0, 0, 0, 1, 0, 0, -1,
        1, 0, 1;
    const size_t n = input.vertices.rows();
    input.vertex_tags.assign(n, 1);
    input.source_vertex_ids.resize(n);
    input.corr_input_vid.assign(n, -1);
    input.corr_input_vertex.assign(n, -1);
    input.input_to_offset_vertices.resize(n);
    std::vector<Tet> tets;
    for (size_t i = 0; i < faces.size(); ++i) {
        const auto f = faces[i];
        const wmtk::Vector3d a = input.vertices.row(f[0]);
        const wmtk::Vector3d b = input.vertices.row(f[1]);
        const wmtk::Vector3d c = input.vertices.row(f[2]);
        input.vertices.row(nv + i) =
            ((a + b + c) / 3 + .25 * (b - a).cross(c - a).normalized()).transpose();
        input.vertex_tags[nv + i] = 2;
        input.corr_input_vertex[nv + i] = 0;
        tets.push_back({f[0], f[1], f[2], nv + i});
    }
    if (rod) {
        input.vertices.row(n - 2) << .2, .1, .25;
        input.vertices.row(n - 1) << -.1, .2, .75;
        input.vertex_tags[n - 2] = input.vertex_tags[n - 1] = 2;
        input.corr_input_vertex[n - 2] = 0;
        input.corr_input_vertex[n - 1] = 5;
        tets.push_back({0, 5, n - 2, n - 1});
    }
    input.tetrahedra.resize(tets.size(), 4);
    for (size_t i = 0; i < tets.size(); ++i) {
        if (!tet_volume_above_threshold(input.vertices, tets[i], 0))
            std::swap(tets[i][0], tets[i][1]);
        REQUIRE(tet_volume_above_threshold(input.vertices, tets[i], 0));
        for (size_t j = 0; j < 4; ++j) input.tetrahedra(i, j) = tets[i][j];
    }
    for (size_t v = 0; v < n; ++v) {
        input.source_vertex_ids[v] = 100 + v;
        if (input.vertex_tags[v] == 1)
            input.input_vertices.push_back(v);
        else {
            input.offset_vertices.push_back(v);
            input.corr_input_vid[v] = 100 + input.corr_input_vertex[v];
            input.input_to_offset_vertices[input.corr_input_vertex[v]].push_back(v);
        }
    }
    input.input_cells.assign(tets.size(), 0);
    input.offset_tet_tags.assign(tets.size(), 1);
    input.mesh = std::make_unique<wmtk::TetMesh>();
    input.mesh->init_with_isolated_vertices(n, tets);
    return input;
}

std::vector<Tri> interior_disk()
{
    return {{0, 1, 2}, {0, 2, 3}, {0, 3, 4}, {0, 4, 1}};
}

void reconstruction_tets(PrismaticMeshInput& input, std::vector<Tet> tets)
{
    input.tetrahedra.resize(tets.size(), 4);
    for (size_t i = 0; i < tets.size(); ++i) {
        if (!tet_volume_above_threshold(input.vertices, tets[i], 0))
            std::swap(tets[i][0], tets[i][1]);
        REQUIRE(tet_volume_above_threshold(input.vertices, tets[i], 0));
        for (size_t j = 0; j < 4; ++j) input.tetrahedra(i, j) = tets[i][j];
    }
    input.input_cells.assign(tets.size(), 0);
    input.offset_tet_tags.assign(tets.size(), 1);
    input.mesh = std::make_unique<wmtk::TetMesh>();
    input.mesh->init_with_isolated_vertices(input.vertices.rows(), tets);
    REQUIRE(input.mesh->check_mesh_connectivity_validity());
}

PrismaticMeshInput reconstruction_fixture()
{
    PrismaticMeshInput input;
    input.vertices.resize(5, 3);
    input.vertices << 0, 0, 0, 1, 0, 0, 0, 1, 0, .2, .2, 1, .2, .2, -1;
    input.source_vertex_ids = {100, 101, 102, 103, 104};
    input.vertex_tags = {1, 2, 2, 2, 2};
    input.input_vertices = {0};
    input.offset_vertices = {1, 2, 3, 4};
    input.corr_input_vertex = {-1, 0, 0, 0, 0};
    input.corr_input_vid = {-1, 100, 100, 100, 100};
    input.input_to_offset_vertices.resize(5);
    input.input_to_offset_vertices[0] = input.offset_vertices;
    reconstruction_tets(input, {{0, 1, 2, 3}, {0, 2, 1, 4}});
    input.junction_protection = std::make_shared<JunctionProtection>();
    auto& protection = *input.junction_protection;
    protection.centers.insert(0);
    for (size_t i = 0; i < 2; ++i) {
        Tet tet;
        for (size_t j = 0; j < 4; ++j) tet[j] = input.tetrahedra(i, j);
        std::sort(tet.begin(), tet.end());
        protection.original_band_cells.push_back(tet);
    }
    for (size_t v : input.offset_vertices) {
        protection.offset_vertices.insert(v);
        protection.offset_positions.emplace(v, input.vertices.row(v));
    }
    return input;
}
} // namespace

TEST_CASE(
    "validated joint retriangulation updates the frozen reference without relaxing collapse checks",
    "[junction][reconstruction]")
{
    auto before = reconstruction_fixture();
    auto after = reconstruction_fixture();
    after.junction_protection = before.junction_protection;
    reconstruction_tets(after, {{3, 4, 0, 1}, {3, 4, 1, 2}, {3, 4, 2, 0}});
    REQUIRE_THROWS(verify_junction_one_rings(after));
    REQUIRE_NOTHROW(update_junction_protection_after_reconstruction(before, after));
    REQUIRE_NOTHROW(verify_junction_one_rings(after));
    REQUIRE_NOTHROW(verify_junction_one_rings(before));
    CHECK(after.junction_protection != before.junction_protection);
    CHECK(before.junction_protection->reconstruction_updates == 0);
    CHECK(after.junction_protection->reconstruction_updates == 1);
    CHECK(junction_protection_report(after)["validated_reconstruction_updates"] == 1);
    reconstruction_tets(after, {{0, 1, 2, 3}, {0, 2, 1, 4}});
    CHECK_THROWS(verify_junction_one_rings(after));
}

TEST_CASE(
    "validated joint subdivision protects the inserted offset vertex",
    "[junction][reconstruction]")
{
    auto before = reconstruction_fixture();
    auto after = reconstruction_fixture();
    after.junction_protection = before.junction_protection;
    const wmtk::Vector3d midpoint = after.vertices.topRows(4).colwise().mean();
    after.vertices.conservativeResize(6, 3);
    after.vertices.row(5) = midpoint;
    after.source_vertex_ids.push_back(105);
    after.vertex_tags.push_back(2);
    after.corr_input_vertex.push_back(0);
    after.corr_input_vid.push_back(100);
    after.offset_vertices.push_back(5);
    after.input_to_offset_vertices.resize(6);
    after.input_to_offset_vertices[0].push_back(5);
    reconstruction_tets(
        after,
        {{5, 1, 2, 3}, {0, 5, 2, 3}, {0, 1, 5, 3}, {0, 1, 2, 5}, {0, 2, 1, 4}});
    REQUIRE_NOTHROW(update_junction_protection_after_reconstruction(before, after));
    CHECK_NOTHROW(verify_junction_one_rings(after));
    CHECK_FALSE(junction_collapse_allowed(after, 5));
    CHECK(after.junction_protection->offset_positions.count(5) == 1);
    CHECK(before.junction_protection->offset_positions.count(5) == 0);
    // A later validated reference may retire the inserted vertex from this star.
    auto coarsened = reconstruction_fixture();
    coarsened.vertices = after.vertices;
    coarsened.source_vertex_ids = after.source_vertex_ids;
    coarsened.vertex_tags = after.vertex_tags;
    coarsened.corr_input_vertex = after.corr_input_vertex;
    coarsened.corr_input_vid = after.corr_input_vid;
    coarsened.offset_vertices = after.offset_vertices;
    coarsened.input_to_offset_vertices = after.input_to_offset_vertices;
    reconstruction_tets(coarsened, {{0, 1, 2, 3}, {0, 2, 1, 4}});
    REQUIRE_NOTHROW(update_junction_protection_after_reconstruction(after, coarsened));
    CHECK_NOTHROW(verify_junction_one_rings(coarsened));
    CHECK(junction_collapse_allowed(coarsened, 5));
}

TEST_CASE(
    "joint reference refresh rejects lost volume, material changes and protected geometry changes",
    "[junction][reconstruction]")
{
    auto before = reconstruction_fixture();
    auto after = reconstruction_fixture();
    after.junction_protection = before.junction_protection;
    SECTION("lost volume")
    {
        reconstruction_tets(after, {{0, 1, 2, 3}});
        CHECK_THROWS_WITH(
            update_junction_protection_after_reconstruction(before, after),
            "Domain volume changed during junction reconstruction");
    }
    SECTION("changed material incidence")
    {
        after.offset_tet_tags[0] = -1;
        CHECK_THROWS_WITH(
            update_junction_protection_after_reconstruction(before, after),
            "Connection-point material incidence changed during reconstruction");
    }
    SECTION("moved protected offset")
    {
        after.vertices(1, 0) += .01;
        CHECK_THROWS_WITH(
            update_junction_protection_after_reconstruction(before, after),
            "Protected connection offset changed during reconstruction");
    }
    SECTION("changed source connections")
    {
        after.source_edges.push_back({0, 1});
        CHECK_THROWS_WITH(
            update_junction_protection_after_reconstruction(before, after),
            "Source connections changed during junction reconstruction");
    }
    SECTION("an earlier illegal operation cannot be accepted retroactively")
    {
        reconstruction_tets(before, {{3, 4, 0, 1}, {3, 4, 1, 2}, {3, 4, 2, 0}});
        CHECK_THROWS_WITH(
            update_junction_protection_after_reconstruction(before, after),
            "Connection-point one-ring changed during collapse/unlock");
    }
    CHECK(after.junction_protection == before.junction_protection);
    CHECK(before.junction_protection->reconstruction_updates == 0);
}

TEST_CASE(
    "joint reference refresh rejects a disconnected star even with unchanged total volume",
    "[junction][reconstruction]")
{
    auto before = reconstruction_fixture();
    auto after = reconstruction_fixture();
    after.junction_protection = before.junction_protection;
    after.vertices.conservativeResize(8, 3);
    after.vertices.bottomRows(3) << -1, 0, 0, 0, -1, 0, -.2, -.2, 1;
    for (size_t v = 5; v < 8; ++v) {
        after.source_vertex_ids.push_back(100 + v);
        after.vertex_tags.push_back(2);
        after.corr_input_vertex.push_back(0);
        after.corr_input_vid.push_back(100);
        after.offset_vertices.push_back(v);
    }
    reconstruction_tets(after, {{0, 5, 6, 7}, {0, 2, 1, 4}});
    CHECK_THROWS_WITH(
        update_junction_protection_after_reconstruction(before, after),
        "Connection-point material-link topology changed during reconstruction");
    CHECK(after.junction_protection == before.junction_protection);
}

TEST_CASE(
    "shell handoff accepts a new joint tet partition before rod geometry verification",
    "[junction][reconstruction][handoff]")
{
    auto input = reconstruction_fixture();
    auto partition = reconstruction_fixture();
    reconstruction_tets(partition, {{3, 4, 0, 1}, {3, 4, 1, 2}, {3, 4, 2, 0}});
    ImprovedHybridMesh handoff;
    handoff.vertices = input.vertices;
    handoff.source_vertex_ids = input.source_vertex_ids;
    handoff.vertex_tags = input.vertex_tags;
    handoff.correspondence = input.corr_input_vertex;
    handoff.reference_normals = wmtk::MatrixXd::Zero(input.vertices.rows(), 3);
    for (Eigen::Index i = 0; i < partition.tetrahedra.rows(); ++i) {
        std::vector<size_t> vertices;
        for (int j = 0; j < 4; ++j) vertices.push_back(partition.tetrahedra(i, j));
        handoff.cells.push_back({HybridCellType::Tetrahedron, vertices, 2, 3});
    }
    const auto hybrid = adopt_improved_shell_mesh(input, handoff);
    CHECK(hybrid.cells.size() == 3);
    CHECK_NOTHROW(verify_junction_one_rings(input));
    CHECK(input.junction_protection->reconstruction_updates == 1);
}

TEST_CASE(
    "shell handoff preserves nonplanar exterior diagonals when selecting joint reference tets",
    "[junction][reconstruction][handoff]")
{
    PrismaticMeshInput input;
    input.vertices.resize(6, 3);
    input.vertices << 0, 0, 0, 1, 0, 0, 0, 1, 0, .1, .05, 1, 1, .1, 1, 0, 1, 1.2;
    input.source_vertex_ids = {100, 101, 102, 103, 104, 105};
    input.vertex_tags = {1, 1, 1, 2, 2, 2};
    input.input_vertices = {0, 1, 2};
    input.offset_vertices = {3, 4, 5};
    input.corr_input_vertex = {-1, -1, -1, 0, 1, 2};
    input.corr_input_vid = {-1, -1, -1, 100, 101, 102};
    input.input_to_offset_vertices = {{3}, {4}, {5}, {}, {}, {}};
    input.source_faces = {{0, 1, 2}};
    reconstruction_tets(input, {{0, 1, 2, 5}, {0, 1, 5, 4}, {0, 3, 4, 5}});
    input.junction_protection = std::make_shared<JunctionProtection>();
    auto& protection = *input.junction_protection;
    protection.centers.insert(0);
    std::set<Tet> original;
    for (Eigen::Index i = 0; i < input.tetrahedra.rows(); ++i) {
        Tet tet;
        for (int j = 0; j < 4; ++j) tet[j] = input.tetrahedra(i, j);
        std::sort(tet.begin(), tet.end());
        protection.original_band_cells.push_back(tet);
        original.insert(tet);
    }
    for (size_t v : input.offset_vertices) {
        protection.offset_vertices.insert(v);
        protection.offset_positions.emplace(v, input.vertices.row(v));
    }
    ImprovedHybridMesh handoff;
    handoff.vertices = input.vertices;
    handoff.source_vertex_ids = input.source_vertex_ids;
    handoff.vertex_tags = input.vertex_tags;
    handoff.correspondence = input.corr_input_vertex;
    handoff.reference_normals = wmtk::MatrixXd::Zero(input.vertices.rows(), 3);
    // Cyclically rotate both caps, then convert to the improved mesh's VTK order.
    // Its default reference split differs from the source exterior diagonals.
    handoff.cells.push_back({HybridCellType::Prism, {1, 0, 2, 4, 3, 5}, 2, 3});
    const auto hybrid = adopt_improved_shell_mesh(input, handoff);
    CHECK(hybrid.cells.size() == 1);
    CHECK_NOTHROW(verify_junction_one_rings(input));
    std::set<Tet> retained;
    for (Eigen::Index i = 0; i < input.tetrahedra.rows(); ++i) {
        Tet tet;
        for (int j = 0; j < 4; ++j) tet[j] = input.tetrahedra(i, j);
        std::sort(tet.begin(), tet.end());
        retained.insert(tet);
    }
    CHECK(retained == original);
}

TEST_CASE("an ordinary X intersection is not a protected terminal connection")
{
    auto faces = interior_disk();
    for (Tri f : {Tri{0, 1, 5}, Tri{0, 5, 3}, Tri{0, 3, 6}, Tri{0, 6, 1}}) faces.push_back(f);
    auto input = surface_fixture(faces);
    initialize_junction_protection(input);
    REQUIRE(input.junction_protection->centers.empty());
    REQUIRE(input.junction_protection->offset_vertices.empty());
    for (size_t v : input.offset_vertices) REQUIRE(junction_collapse_allowed(input, v));
}

TEST_CASE(
    "an explicit degree-two surface joint preserves the original rod graph",
    "[junction][rod]")
{
    const std::vector<Tri> faces =
        {{0, 1, 2}, {0, 2, 5}, {0, 5, 1}, {0, 3, 4}, {0, 4, 6}, {0, 6, 3}};
    auto input = surface_fixture(faces);
    input.source_faces = faces;
    input.source_edges = {{1, 0}, {0, 3}};
    const auto source_edges = input.source_edges;
    const auto positions = input.vertices;
    initialize_junction_protection(input, {0});
    CHECK(input.source_edges == source_edges);
    CHECK(input.vertices == positions);
    REQUIRE(input.junction_protection->rod_joint_vertices == std::set<size_t>{0});
    REQUIRE(input.junction_protection->centers == std::set<size_t>{0});
    CHECK(input.junction_protection->original_band_cells.size() == faces.size());
    for (size_t v : input.offset_vertices) CHECK_FALSE(junction_collapse_allowed(input, v));
    REQUIRE_NOTHROW(verify_junction_one_rings(input));
    CHECK(
        junction_protection_report(input)["rod_joint_source_vids"] == nlohmann::json::array({100}));
    REQUIRE_NOTHROW(initialize_junction_protection(input, {0}));
    CHECK_THROWS(initialize_junction_protection(input, {1}));
}

TEST_CASE("fixed surface directions do not turn every offset into a joint", "[junction][rod]")
{
    auto input = surface_fixture(interior_disk());
    input.source_faces = interior_disk();
    input.source_edges = {{1, 0}, {0, 3}};
    input.layered_junction_vertices = {8, 9, 10, 11};
    initialize_junction_protection(input, {0}, {8, 9, 10, 11});
    CHECK(input.junction_protection->layered_centers.empty());
    CHECK(input.junction_protection->centers == std::set<size_t>{0});
    CHECK(input.junction_protection->rod_joint_vertices == std::set<size_t>{0});
    CHECK(input.source_edges == std::vector<std::array<size_t, 2>>{{1, 0}, {0, 3}});
}

TEST_CASE("shell curve ends on open boundary do not protect the intersection line")
{
    auto faces = interior_disk();
    faces.push_back({0, 1, 5});
    auto input = surface_fixture(faces);
    initialize_junction_protection(input);
    REQUIRE(input.junction_protection->shell_curve_end_vertices == std::set<size_t>{0, 1});
    REQUIRE(input.junction_protection->open_boundary_vertices.count(0));
    REQUIRE(input.junction_protection->open_boundary_vertices.count(1));
    REQUIRE(input.junction_protection->shell_terminal_vertices.empty());
    REQUIRE(input.junction_protection->centers.empty());
    for (size_t v : input.offset_vertices) REQUIRE(junction_collapse_allowed(input, v));
}

TEST_CASE("only a shell curve endpoint off open boundary protects its one-ring")
{
    // Two triangular cone fans share edge (0,5). The intersection ends at 0
    // and 5, but only 5 belongs to the fans' outer open-boundary loops.
    auto input =
        surface_fixture({{0, 5, 1}, {0, 1, 2}, {0, 2, 5}, {0, 5, 3}, {0, 3, 4}, {0, 4, 5}});
    initialize_junction_protection(input);
    REQUIRE(input.junction_protection->shell_curve_end_vertices == std::set<size_t>{0, 5});
    REQUIRE_FALSE(input.junction_protection->open_boundary_vertices.count(0));
    REQUIRE(input.junction_protection->open_boundary_vertices.count(5));
    REQUIRE(input.junction_protection->shell_terminal_vertices == std::set<size_t>{0});
    REQUIRE(input.junction_protection->original_band_cells.size() == 6);
    for (size_t v : input.offset_vertices) REQUIRE_FALSE(junction_collapse_allowed(input, v));
    REQUIRE_NOTHROW(verify_junction_one_rings(input));
    input.vertex_component_ids.assign(input.vertices.rows(), 0);
    input.singular_vertex_tags.assign(input.vertices.rows(), 0);
    input.target_positions = wmtk::MatrixXd::Zero(input.vertices.rows(), 3);
    apply_junction_targets(input);
    for (size_t v : input.junction_protection->offset_vertices) {
        REQUIRE(input.target_positions.row(v) == input.vertices.row(v));
        REQUIRE(input.singular_vertex_tags[v] == 1);
    }
    input.tetrahedra.conservativeResize(input.tetrahedra.rows() - 1, 4);
    REQUIRE_THROWS(verify_junction_one_rings(input));
}

TEST_CASE("two shell boundaries meeting at their corners do not create an interior attachment")
{
    auto input = surface_fixture({{0, 1, 2}, {0, 5, 7}});
    initialize_junction_protection(input);
    REQUIRE(input.junction_protection->centers.empty());
}

TEST_CASE("a free rod attached to a shell protects the shared point one-ring")
{
    auto faces = interior_disk();
    SECTION("attachment in the shell interior") {}
    SECTION("attachment on shell open boundary")
    {
        faces = {{0, 1, 2}};
    }
    auto input = surface_fixture(faces, true);
    initialize_junction_protection(input);
    REQUIRE(input.junction_protection->rod_shell_vertices == std::set<size_t>{0});
    REQUIRE(input.junction_protection->shell_terminal_vertices.empty());
    REQUIRE(input.junction_protection->rod_end_vertices == std::set<size_t>{0, 5});
    REQUIRE(input.junction_protection->centers == std::set<size_t>{0});
    REQUIRE(input.junction_protection->rod_free_end_vertices == std::set<size_t>{5});
    for (size_t v : input.offset_vertices) REQUIRE_FALSE(junction_collapse_allowed(input, v));
    REQUIRE_NOTHROW(verify_junction_one_rings(input));
}

TEST_CASE("free rod endpoints do not protect one-rings")
{
    auto input = surface_fixture({}, true);
    initialize_junction_protection(input);
    REQUIRE(input.junction_protection->rod_shell_vertices.empty());
    REQUIRE(input.junction_protection->rod_end_vertices == std::set<size_t>{0, 5});
    REQUIRE(input.junction_protection->rod_free_end_vertices == std::set<size_t>{0, 5});
    REQUIRE(input.junction_protection->centers.empty());
    REQUIRE(input.junction_protection->original_band_cells.empty());
    for (size_t v : input.offset_vertices) REQUIRE(junction_collapse_allowed(input, v));
    REQUIRE_NOTHROW(verify_junction_one_rings(input));
}

TEST_CASE("branching rod joints retain one-ring protection while their free ends do not")
{
    auto input = surface_fixture({}, true);
    const size_t n = input.vertices.rows();
    input.tetrahedra.conservativeResize(3, 4);
    for (int i = 1; i < 3; ++i) {
        Tet t{0, static_cast<size_t>(i), n - 2, n - 1};
        if (!tet_volume_above_threshold(input.vertices, t, 0)) std::swap(t[0], t[1]);
        REQUIRE(tet_volume_above_threshold(input.vertices, t, 0));
        for (int j = 0; j < 4; ++j) input.tetrahedra(i, j) = t[j];
    }
    input.input_cells.resize(3, 0);
    input.offset_tet_tags.resize(3, 1);
    initialize_junction_protection(input);
    REQUIRE(input.junction_protection->rod_joint_vertices == std::set<size_t>{0});
    REQUIRE(input.junction_protection->rod_free_end_vertices == std::set<size_t>{1, 2, 5});
    REQUIRE(input.junction_protection->centers == std::set<size_t>{0});
    REQUIRE(input.junction_protection->original_band_cells.size() == 3);
}

TEST_CASE("transition envelope smoothing fills a dent without changing protected topology")
{
    PrismaticMeshInput input;
    input.vertices.resize(8, 3);
    // A tetrahedral star of an octahedron, with one dented face-center vertex.
    input.vertices << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, -1, 0, 0, 0, -1, 0, 0, 0, -1, .2, .2, .2;
    const std::vector<Tri> surface = {
        {1, 2, 7},
        {2, 3, 7},
        {3, 1, 7},
        {1, 3, 5},
        {1, 5, 6},
        {1, 6, 2},
        {4, 3, 2},
        {4, 5, 3},
        {4, 6, 5},
        {4, 2, 6}};
    input.tetrahedra.resize(surface.size(), 4);
    input.vertex_tags.assign(8, 2);
    input.vertex_tags[0] = 1;
    input.source_vertex_ids = {100, 101, 102, 103, 104, 105, 106, 107};
    input.corr_input_vertex.assign(8, 0);
    input.corr_input_vertex[0] = -1;
    input.input_cells.assign(surface.size(), 0);
    input.offset_tet_tags.assign(surface.size(), 1);
    input.junction_protection = std::make_shared<JunctionProtection>();
    input.junction_protection->offset_vertices.insert(7);
    PrismDominantMesh hybrid;
    for (size_t i = 0; i < surface.size(); ++i) {
        Tet t = {0, surface[i][0], surface[i][1], surface[i][2]};
        if (!tet_volume_above_threshold(input.vertices, t, 0)) std::swap(t[1], t[2]);
        for (int j = 0; j < 4; ++j) input.tetrahedra(i, j) = t[j];
        hybrid.cells.push_back({HybridCellType::Tetrahedron, {t.begin(), t.end()}, {i}});
        hybrid.source_tet_to_cell.push_back(i);
    }
    const auto original = input.vertices.eval();
    const auto topology = input.tetrahedra.eval();
    SECTION("disabled stage leaves all coordinates untouched")
    {
        smooth_transition_regions(input, hybrid, 0, 0);
        REQUIRE(input.vertices == original);
    }
    SECTION("protected geometry may relax while connectivity stays protected")
    {
        smooth_transition_regions(input, hybrid, 0, 8);
        REQUIRE(input.tetrahedra == topology);
        REQUIRE(input.vertices.row(0) == original.row(0));
        REQUIRE(input.vertices.middleRows(4, 3) == original.middleRows(4, 3));
        for (int j = 0; j < 3; ++j) {
            REQUIRE(input.vertices(7, j) > .33);
            REQUIRE(input.vertices(7, j) < .34);
        }
        REQUIRE(
            hybrid.report["transition_smoothing"]["final_concavity_energy"].get<double>() <
            hybrid.report["transition_smoothing"]["initial_concavity_energy"].get<double>());
        REQUIRE_FALSE(junction_collapse_allowed(input, 7));
        REQUIRE(hybrid.report["transition_smoothing"]["protected_vertices_moved"] == 1);
        REQUIRE_NOTHROW(validate_prism_dominant_mesh(input, hybrid, 0));
    }
    SECTION("a volume floor prevents a geometrically invalid relaxation")
    {
        // Above the volume of every affected tet: no move is admissible.
        smooth_transition_regions(input, hybrid, 1, 8);
        REQUIRE(input.vertices == original);
        REQUIRE(hybrid.report["transition_smoothing"]["accepted_moves"] == 0);
        REQUIRE(hybrid.report["transition_smoothing"]["blocked_moves"].get<size_t>() > 0);
    }
}
