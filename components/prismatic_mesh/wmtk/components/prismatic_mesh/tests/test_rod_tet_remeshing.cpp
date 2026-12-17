#include <catch2/catch_test_macros.hpp>
#include <wmtk/components/prismatic_mesh/quality/common.hpp>
#include <wmtk/components/prismatic_mesh/quality/rod_tet_backend.hpp>
#include <wmtk/components/prismatic_mesh/quality/rod_tet_remeshing.hpp>

#include <limits>

namespace pm = wmtk::components::prismatic_mesh;
namespace q = pm::quality;
namespace n = q::native;

namespace {
size_t grid_id(int x, int y, int z)
{
    return size_t(16 * x + 4 * y + z);
}

pm::ImprovedHybridMesh rod_patch(bool bad = true)
{
    pm::ImprovedHybridMesh result;
    std::vector<n::V> points;
    for (int x = 0; x <= 3; ++x)
        for (int y = 0; y <= 3; ++y)
            for (int z = 0; z <= 3; ++z) points.emplace_back(x, y, z);
    if (bad) points[grid_id(2, 1, 1)][0] = 1 + 1e-7;
    auto append = [&](int type, int region, std::vector<size_t> vertices, int construction) {
        if (type == 4 && n::determinant(points, vertices) < 0) std::swap(vertices[0], vertices[1]);
        n::Cell cell{type, region, vertices};
        const double energy = n::quality(points, cell);
        REQUIRE(std::isfinite(energy));
        if (type == 6) {
            std::swap(vertices[1], vertices[2]);
            std::swap(vertices[4], vertices[5]);
        }
        result.cells.push_back(
            {type == 4   ? pm::HybridCellType::Tetrahedron
             : type == 6 ? pm::HybridCellType::Prism
                         : pm::HybridCellType::Pyramid,
             std::move(vertices),
             region,
             energy});
        result.construction_regions.push_back(construction);
        result.rod_regions.push_back(construction == 2 ? 2 : 0);
        result.joint_one_ring.push_back(0);
    };
    for (int x = 0; x < 3; ++x)
        for (int y = 0; y < 3; ++y)
            for (int z = 0; z < 3; ++z) {
                std::array<int, 3> permutation{0, 1, 2};
                do {
                    std::array<int, 3> position{x, y, z};
                    std::vector<size_t> vertices{grid_id(x, y, z)};
                    for (int axis : permutation) {
                        ++position[axis];
                        vertices.push_back(grid_id(position[0], position[1], position[2]));
                    }
                    append(4, x < 2 ? 2 : 3, vertices, x < 2 ? 2 : 0);
                } while (std::next_permutation(permutation.begin(), permutation.end()));
            }
    // The prism cap is an actual cube boundary triangle. A pyramid shares its side quad.
    const size_t a = points.size();
    points.insert(points.end(), {{-1, 0, 0}, {-1, 0, 1}, {-1, 1, 1}, {-.5, -1, .5}});
    append(6, 2, {grid_id(0, 0, 0), grid_id(0, 0, 1), grid_id(0, 1, 1), a, a + 1, a + 2}, 1);
    append(7, 3, {grid_id(0, 0, 0), grid_id(0, 0, 1), a + 1, a, a + 3}, 0);
    // A completed shell tet can itself be bad: the rod stage must leave it intact.
    const size_t shell = points.size();
    points.insert(points.end(), {{5, 0, 0}, {6, 0, 0}, {5, 1, 0}, {5, 0, 1e-7}});
    append(4, 2, {shell, shell + 1, shell + 2, shell + 3}, 1);
    const size_t nv = points.size();
    result.vertices.resize(nv, 3);
    for (size_t v = 0; v < nv; ++v) result.vertices.row(v) = points[v];
    result.reference_base = result.open_boundary_target = result.vertices;
    result.reference_normals = wmtk::MatrixXd::Zero(nv, 3);
    result.vertex_tags.assign(nv, 0);
    for (int y = 0; y <= 3; ++y)
        for (int z = 0; z <= 3; ++z) result.vertex_tags[grid_id(2, y, z)] = 2;
    result.vertex_tags[grid_id(1, 1, 1)] = result.vertex_tags[grid_id(1, 1, 2)] = 1;
    result.correspondence.assign(nv, -1);
    result.target_heights.assign(nv, 0);
    result.target_edge_lengths.assign(nv, 1);
    result.open_boundary_side.assign(nv, 0);
    result.open_boundary_error.assign(nv, 0);
    for (size_t v = 0; v < nv; ++v) {
        result.source_vertex_ids.push_back(int64_t(100 + 7 * v));
        result.original_vertex_rows.push_back(int64_t(v));
    }
    return result;
}

n::Mesh native_mesh(const pm::ImprovedHybridMesh& source)
{
    n::Mesh result;
    for (Eigen::Index v = 0; v < source.vertices.rows(); ++v)
        result.p.push_back(source.vertices.row(v));
    for (const auto& c : source.cells) {
        n::Cell cell{
            c.type == pm::HybridCellType::Tetrahedron ? 4
            : c.type == pm::HybridCellType::Prism     ? 6
                                                      : 7,
            c.region,
            c.vertices};
        if (cell.type == 6) {
            std::swap(cell.v[1], cell.v[2]);
            std::swap(cell.v[4], cell.v[5]);
        }
        REQUIRE(std::isfinite(n::quality(result.p, cell)));
        result.cells.push_back(std::move(cell));
    }
    result.rebuild();
    return result;
}

struct CoupledRodBackgroundPatch
{
    wmtk::OptimizerParameters params;
    std::vector<n::V> points;
    std::vector<q::Tet> cells;
    std::vector<int> regions;
    std::vector<uint8_t> fixed = std::vector<uint8_t>(64, false);
    std::shared_ptr<q::RodTetGeometry> geometry;

    CoupledRodBackgroundPatch()
    {
        const auto source = native_mesh(rod_patch(false));
        points.assign(source.p.begin(), source.p.begin() + 64);
        for (size_t i = 0; i < 162; ++i) {
            const auto& c = source.cells[i];
            cells.push_back({c.v[0], c.v[1], c.v[2], c.v[3]});
            double minimum_x = 3;
            for (size_t v : c.v) minimum_x = std::min(minimum_x, points[v][0]);
            regions.push_back(minimum_x < 1 ? 2 : 3);
        }
        // A pinched rod boundary and a displaced, movable BG-only interior.
        points[grid_id(1, 1, 1)][0] = 1e-6;
        points[grid_id(2, 1, 1)][0] = 1.1;
        fixed[grid_id(1, 2, 2)] = true;
        const std::vector<std::array<n::V, 2>> curve{{n::V(.5, 1.5, -1), n::V(.5, 1.5, 4)}};
        geometry = std::make_shared<q::RodTetGeometry>(
            points,
            std::vector<Eigen::Vector3i>{
                {int(grid_id(1, 0, 0)), int(grid_id(1, 0, 3)), int(grid_id(1, 3, 3))}},
            std::vector<uint8_t>{0},
            1,
            .01,
            curve,
            true,
            100);
        params.l = .25;
        params.l_min = .00025;
        params.diag_l = std::sqrt(27.);
        params.splitting_l2 = .375 * .375;
        params.collapsing_l2 = 1. / 36;
        params.w_envelope = 0;
        params.skip_good_regions = false;
        params.preserve_topology = true;
    }

    std::unique_ptr<q::TaggedTetPatch> backend(bool smooth)
    {
        return std::make_unique<q::TaggedTetPatch>(
            params,
            points,
            cells,
            fixed,
            std::vector<std::array<size_t, 2>>{},
            regions,
            std::vector<double>(points.size(), 1),
            smooth,
            std::vector<int64_t>{},
            geometry);
    }
};
} // namespace

TEST_CASE(
    "rod tet remeshing options validate and round trip",
    "[prismatic_quality][rod_tet_remeshing]")
{
    const auto defaults = pm::QualityImprovementOptions::from_json(nlohmann::json::object());
    REQUIRE(defaults.rod_tet_remeshing.enabled);
    REQUIRE(defaults.rod_tet_remeshing.topology_enabled);
    REQUIRE_FALSE(defaults.rod_tet_remeshing.preserve_offset_surface);
    REQUIRE(defaults.rod_tet_remeshing.radius_weight == 100);
    REQUIRE_FALSE(defaults.rod_tet_remeshing.face_fitting);
    REQUIRE(defaults.rod_tet_remeshing.face_distance_tolerance_ratio == .1);
    REQUIRE(defaults.rod_tet_remeshing.split_budget == 6000);
    REQUIRE(defaults.rod_tet_remeshing.split_batch_size == 256);
    REQUIRE(defaults.rod_tet_remeshing.surface_tolerance_ratio == .01);
    REQUIRE(defaults.rod_tet_remeshing.target_length_ratio == .25);
    REQUIRE(pm::QualityImprovementOptions::from_json(defaults.json()).json() == defaults.json());
    auto json = defaults.json();
    json["rod_tet_remeshing"]["enabled"] = false;
    REQUIRE_FALSE(pm::QualityImprovementOptions::from_json(json).rod_tet_remeshing.enabled);
    for (const auto& invalid : std::vector<nlohmann::json>{
             {{"split_budget", -1}},
             {{"split_batch_size", -1}},
             {{"split_batch_size", 0}},
             {{"surface_tolerance_ratio", 0}},
             {{"surface_tolerance_ratio", -0.1}},
             {{"face_distance_tolerance_ratio", 0}},
             {{"face_distance_tolerance_ratio", -0.1}},
             {{"passes", -1}},
             {{"passes", 101}},
             {{"background_rings", 0}},
             {{"background_rings", 11}},
             {{"smoothing_sweeps", -1}},
             {{"target_length_ratio", 0}},
             {{"bad_quality_threshold", 3}},
             {{"time_limit", 0}}})
        REQUIRE_THROWS_AS(pm::RodTetRemeshingOptions::from_json(invalid), std::invalid_argument);
}

TEST_CASE(
    "tagged tet splits retain material labels in preallocated slots",
    "[prismatic_quality][rod_tet_remeshing]")
{
    const auto source = native_mesh(rod_patch(false));
    std::vector<n::V> points(source.p.begin(), source.p.begin() + 64);
    std::vector<q::Tet> cells;
    std::vector<int> regions;
    for (size_t i = 0; i < 162; ++i) {
        const auto& c = source.cells[i];
        cells.push_back({c.v[0], c.v[1], c.v[2], c.v[3]});
        regions.push_back(c.region);
    }
    wmtk::OptimizerParameters params;
    params.l = .25;
    params.l_min = .00025;
    params.diag_l = std::sqrt(27.);
    params.splitting_l2 = .375 * .375;
    params.collapsing_l2 = 1. / 36;
    params.w_envelope = 0;
    params.skip_good_regions = false;
    params.preserve_topology = true;
    q::TaggedTetPatch backend(
        params,
        points,
        cells,
        std::vector<uint8_t>(64, false),
        {},
        regions,
        std::vector<double>(64, 1),
        false);
    backend.set_budget(8, [] { return false; });
    backend.local_operations({1, 0, 0, 0});
    const auto result = backend.snapshot();
    REQUIRE(result.cells.size() > cells.size());
    REQUIRE(result.regions.size() == result.cells.size());
    REQUIRE(backend.operation_report()["splits_committed"] == 8);
    for (size_t i = 0; i < result.cells.size(); ++i) {
        REQUIRE((result.regions[i] == 2 || result.regions[i] == 3));
        for (size_t v : result.cells[i]) {
            if (result.regions[i] == 2)
                CHECK(result.points[v][0] <= 2);
            else
                CHECK(result.points[v][0] >= 2);
        }
    }
    for (size_t v = 0; v < result.points.size(); ++v)
        if (result.original[v] >= 0) CHECK(result.points[v] == points[size_t(result.original[v])]);
}

TEST_CASE(
    "local rod BG remeshing releases the interface and preserves native shell cells",
    "[prismatic_quality][rod_tet_remeshing]")
{
    auto result = rod_patch();
    const auto original = result;
    const auto before = native_mesh(result);
    const auto topology = q::topology(before, q::faces_of(before.cells));
    const double volume = n::volume(before);
    const size_t bad_vertex = grid_id(2, 1, 1);
    pm::RodTetRemeshingOptions options;
    options.preserve_offset_surface = true;
    options.passes = 3;
    options.smoothing_sweeps = 2;
    options.split_budget = 64;
    options.time_limit = 15;
    const auto report = q::remesh_rod_tet_regions(result, 2, options, {grid_id(1, 1, 1)});
    INFO(report.dump(2));
    REQUIRE(report["applied"] == true);
    REQUIRE(report["initial"]["maximum_AMIPS"].get<double>() > 100);
    REQUIRE(
        report["final_patch_quality"]["maximum_AMIPS"].get<double>() <
        report["initial"]["maximum_AMIPS"].get<double>());
    REQUIRE(report["backend"]["splits_committed"].get<size_t>() <= options.split_budget);
    REQUIRE(report.contains("quality_target_reached"));
    REQUIRE(report.contains("remaining_bad_rod_tets"));
    REQUIRE(std::any_of(report["history"].begin(), report["history"].end(), [](const auto& stage) {
        return stage["phase"] == "warmup_smoothing";
    }));
    REQUIRE(report["selected_rod_tets"].get<size_t>() > 0);
    REQUIRE(report["selected_background_tets"].get<size_t>() > 0);
    REQUIRE(report["geometry_preservation"]["forward_triangle_envelope"] == true);
    REQUIRE(report["geometry_preservation"]["reverse_triangle_envelope"] == true);
    REQUIRE(report["rod_background_interface_fixed"] == false);
    const auto after = native_mesh(result);
    CHECK(q::topology(after, q::faces_of(after.cells)) == topology);
    CHECK(std::abs(n::volume(after) - volume) < 1e-9 * volume);
    for (size_t v = 0; v < original.vertex_tags.size(); ++v)
        if (original.vertex_tags[v] == 1) CHECK(result.vertices.row(v) == original.vertices.row(v));
    bool bad_point_changed = result.vertices.row(bad_vertex) != original.vertices.row(bad_vertex);
    const bool bad_point_removed =
        std::none_of(result.cells.begin(), result.cells.end(), [&](const auto& cell) {
            return std::find(cell.vertices.begin(), cell.vertices.end(), bad_vertex) !=
                   cell.vertices.end();
        });
    CHECK((bad_point_changed || bad_point_removed));
    for (size_t i = 0; i < original.cells.size(); ++i) {
        const auto& c = original.cells[i];
        if (c.type == pm::HybridCellType::Tetrahedron && original.construction_regions[i] != 1)
            continue;
        const auto found =
            std::find_if(result.cells.begin(), result.cells.end(), [&](const auto& x) {
                return x.type == c.type && x.region == c.region && x.vertices == c.vertices;
            });
        REQUIRE(found != result.cells.end());
        for (size_t v : c.vertices) CHECK(result.vertices.row(v) == original.vertices.row(v));
    }
    std::set<int64_t> ids(result.source_vertex_ids.begin(), result.source_vertex_ids.end());
    CHECK(ids.size() == result.source_vertex_ids.size());
    CHECK(result.target_edge_lengths.size() == size_t(result.vertices.rows()));
    CHECK(result.construction_regions.size() == result.cells.size());
    CHECK(result.rod_regions.size() == result.cells.size());
    CHECK(result.joint_one_ring.size() == result.cells.size());
    for (const auto& c : result.cells) CHECK(std::isfinite(c.amips));
}

TEST_CASE(
    "projected rod relocation improves a sliver without sizing or topology operations",
    "[prismatic_quality][rod_tet_remeshing]")
{
    const std::vector<n::V> points{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {.3, .3, 1e-12}};
    std::vector<q::Tet> tets{{4, 1, 2, 3}, {4, 0, 3, 2}, {4, 0, 1, 3}, {4, 0, 2, 1}};
    const std::vector<int> regions{2, 3, 3, 2};
    for (auto& t : tets)
        if (n::determinant(points, std::vector<size_t>(t.begin(), t.end())) < 0)
            std::swap(t[0], t[1]);
    n::Mesh mesh;
    mesh.p = points;
    for (size_t i = 0; i < tets.size(); ++i)
        mesh.cells.push_back({4, regions[i], {tets[i].begin(), tets[i].end()}});
    const auto faces = q::faces_of(mesh.cells);
    std::vector<Eigen::Vector3i> surface;
    for (const auto& [key, f] : faces)
        if (f.b != size_t(-1) && regions[f.a] != regions[f.b])
            surface.emplace_back(int(f.v[0]), int(f.v[1]), int(f.v[2]));
    auto geometry = std::make_shared<q::RodTetGeometry>(
        points,
        surface,
        std::vector<uint8_t>(surface.size(), 1),
        1,
        .02);
    wmtk::OptimizerParameters params;
    params.l = .25;
    params.w_amips = 1;
    params.w_envelope = 0;
    params.skip_good_regions = false;
    q::TaggedTetPatch backend(
        params,
        points,
        tets,
        {1, 1, 1, 1, 0},
        {},
        regions,
        std::vector<double>(points.size(), 1),
        true,
        {},
        geometry);
    const auto before = backend.snapshot();
    backend.m_check_smoothing_stays_in_star = true;
    backend.relocate_projected(100, 4);
    const auto after = backend.snapshot();
    INFO(backend.operation_report().dump(2));
    CHECK(after.cells == before.cells);
    CHECK(after.regions == before.regions);
    CHECK(
        after.quality["maximum_AMIPS"].get<double>() <
        before.quality["maximum_AMIPS"].get<double>());
    CHECK(
        after.quality["average_AMIPS"].get<double>() <
        before.quality["average_AMIPS"].get<double>());
    CHECK(backend.operation_report()["projected_gradient_accepted"].get<size_t>() > 0);
    CHECK((after.points[4] - points[4]).norm() <= .5 * geometry->tolerance);
    for (size_t v = 0; v < 4; ++v) CHECK(after.points[v] == points[v]);
    CHECK(geometry->covers_reference(after.points, surface));
}

TEST_CASE(
    "relocation only preserves rod topology and native cells",
    "[prismatic_quality][rod_tet_remeshing]")
{
    auto result = rod_patch();
    const auto original = result;
    pm::RodTetRemeshingOptions options;
    options.preserve_offset_surface = true;
    options.topology_enabled = false;
    options.time_limit = 15;
    const auto report = q::remesh_rod_tet_regions(result, 2, options);
    INFO(report.dump(2));
    REQUIRE(report["applied"] == true);
    REQUIRE(report["projected_relocation"]["accepted_moves"].get<size_t>() > 0);
    CHECK(report["trials"].empty());
    CHECK(report["inserted_vertices"] == 0);
    CHECK(result.vertices.rows() == original.vertices.rows());
    std::set<std::pair<int, std::vector<size_t>>> before, after;
    for (const auto& c : original.cells) before.insert({int(c.type), c.vertices});
    for (const auto& c : result.cells) after.insert({int(c.type), c.vertices});
    CHECK(before == after);
    CHECK(report["geometry_preservation"]["reverse_triangle_envelope"] == true);
    for (const auto& h : report["history"])
        if (h["accepted"].get<bool>()) CHECK(h["reverse_surface_coverage"] == true);
}

TEST_CASE(
    "radius geometry allows remeshing away from a pinched old surface",
    "[prismatic_quality][rod_tet_remeshing]")
{
    const std::vector<n::V> points{{.25, -.1, -1}, {.25, .1, -1}, {.25, 0, 1}};
    const std::vector<std::array<n::V, 2>> curve{{n::V(0, 0, -2), n::V(0, 0, 2)}};
    q::RodTetGeometry geometry(points, {{0, 1, 2}}, {0}, 1, .01, curve, true, 100);
    CHECK_FALSE(bool(geometry.surface));
    CHECK(geometry.point_allowed(n::V(1, 0, 0)));
    CHECK_FALSE(geometry.point_allowed(n::V(2.1, 0, 0)));
    const auto sample = geometry.radius_sample(n::V(.5, 0, 0));
    CHECK(std::abs(sample.residual + .5) < 1e-12);
    CHECK((sample.gradient - n::V(1, 0, 0)).norm() < 1e-12);
    CHECK_THROWS(geometry.covers_reference(points, {{0, 1, 2}}));
}

TEST_CASE(
    "radius geometry initializes bounds from the complete face samples",
    "[prismatic_quality][rod_tet_remeshing]")
{
    std::vector<n::V> points;
    std::vector<std::array<n::V, 2>> curve;
    SECTION("an edge midpoint is farther than the reference vertices")
    {
        points = {{-1, 0, .05}, {0, 1, .05}, {-.9, 0, .05}};
        curve = {{n::V(-1, 0, 0), n::V(0, 0, 0)}, {n::V(0, 0, 0), n::V(0, 1, 0)}};
    }
    SECTION("the face centroid is farther than its edges")
    {
        points = {{0, 0, 0}, {1, 0, 0}, {.5, std::sqrt(3.) / 2, 0}};
        curve = {{points[0], points[1]}, {points[1], points[2]}, {points[2], points[0]}};
    }
    const q::RodTetGeometry geometry(points, {{0, 1, 2}}, {0}, .1, .001, curve, true, 100);
    REQUIRE(geometry.radius_limit > .2);
    CHECK(geometry.triangle_allowed({points[0], points[1], points[2]}));
    const double initial_limit = geometry.radius_limit;
    CHECK_FALSE(geometry.triangle_allowed(
        {points[0] + n::V(0, 0, 1), points[1] + n::V(0, 0, 1), points[2] + n::V(0, 0, 1)}));
    CHECK(geometry.radius_limit == initial_limit);
}

TEST_CASE(
    "rod face distance energy has the complete area and sample gradient",
    "[prismatic_quality][rod_tet_remeshing]")
{
    const std::vector<n::V> points{{1.1, .2, 0}, {.5, 1.2, .1}, {.9, .6, 1}};
    const std::vector<std::array<n::V, 2>> curve{{n::V(0, 0, -2), n::V(0, 0, 2)}};
    const q::RodTetGeometry geometry(points, {{0, 1, 2}}, {0}, 1, .01, curve, true, 100, true);
    const q::RodTetGeometry::Triangle triangle{points[0], points[1], points[2]};
    const auto sample = geometry.face_radius_sample(triangle);
    REQUIRE(sample.energy > 0);
    REQUIRE(sample.area > 0);
    for (int v = 0; v < 3; ++v)
        for (int axis = 0; axis < 3; ++axis) {
            auto plus = triangle, minus = triangle;
            plus[v][axis] += 1e-6;
            minus[v][axis] -= 1e-6;
            const double numerical = (geometry.face_radius_sample(plus).energy -
                                      geometry.face_radius_sample(minus).energy) /
                                     2e-6;
            CHECK(std::abs(sample.gradient[v][axis] - numerical) < 1e-7);
        }
}

TEST_CASE(
    "rod face distance refines the interface even when AMIPS is below target",
    "[prismatic_quality][rod_tet_remeshing]")
{
    CoupledRodBackgroundPatch fixture;
    fixture.geometry->face_fitting = true;
    fixture.geometry->face_distance_tolerance_ratio = .05;
    auto backend = fixture.backend(false);
    const auto before = backend->snapshot(1e9);
    const auto sizing = backend->prepare_quality_refinement(1e9, 1, 0, 2);
    INFO(sizing.dump(2));
    CHECK(sizing["bad_tets"] == 0);
    CHECK(sizing["bad_distance_faces"].get<size_t>() > 0);
    CHECK(before.quality["face_over_tolerance"].get<size_t>() > 0);
    backend->set_budget(1, [] { return false; });
    const auto splits = backend->split_sizing_neighborhood(1);
    INFO(splits.dump(2));
    CHECK(splits["committed"] == 1);
    CHECK(splits["face_distance_splits"] == 1);
    const auto after = backend->snapshot(1e9);
    CHECK(after.points.size() == before.points.size() + 1);
}

TEST_CASE(
    "rod neighborhood smoothing moves free BG vertices and preserves pinned interfaces",
    "[prismatic_quality][rod_tet_remeshing]")
{
    CoupledRodBackgroundPatch fixture;
    auto backend = fixture.backend(true);
    const auto before = backend->snapshot();
    const auto changes = backend->relax_rod_background_neighborhoods(100, 1);
    INFO(changes.dump(2));
    const auto after = backend->snapshot();
    CHECK(changes["background_interior_attempts"].get<size_t>() > 0);
    CHECK(changes["background_interior_moves"].get<size_t>() > 0);
    CHECK(changes["interface_moves"].get<size_t>() > 0);
    CHECK(after.points[grid_id(2, 1, 1)] != before.points[grid_id(2, 1, 1)]);
    CHECK(after.points[grid_id(1, 2, 2)] == before.points[grid_id(1, 2, 2)]);
    CHECK(after.cells == before.cells);
    CHECK(after.regions == before.regions);
    CHECK(
        after.quality["optimization_energy"].get<double>() <
        before.quality["optimization_energy"].get<double>());
}

TEST_CASE(
    "a small split budget serves a bad rod neighborhood before longer healthy BG edges",
    "[prismatic_quality][rod_tet_remeshing]")
{
    CoupledRodBackgroundPatch fixture;
    auto backend = fixture.backend(false);
    const auto before = backend->snapshot();
    backend->set_budget(1, [] { return false; });
    backend->prepare_quality_refinement(100, 1, 0);
    const auto priority = backend->split_bad_rod_background_neighborhoods(100, 1);
    INFO(priority.dump(2));
    REQUIRE(priority["committed"] == 1);
    REQUIRE_FALSE(priority["samples"].empty());
    const auto first = priority["samples"][0];
    CHECK(first["accepted"] == true);
    CHECK(first["source_region"] == 2);
    CHECK(
        std::abs(
            first["source_AMIPS"].get<double>() - before.quality["maximum_AMIPS"].get<double>()) <
        1e-8 * before.quality["maximum_AMIPS"].get<double>());
    backend->local_operations({1, 0, 0, 0});
    CHECK(backend->operation_report()["splits_committed"] == 1);
    const auto after = backend->snapshot();
    CHECK(after.points.size() == before.points.size() + 1);
}

TEST_CASE(
    "healthy BG rings receive the rod sizing and split without bad quality seeds",
    "[prismatic_quality][rod_tet_remeshing]")
{
    CoupledRodBackgroundPatch fixture;
    fixture.points[grid_id(1, 1, 1)][0] = 1;
    for (int y = 0; y <= 3; ++y)
        for (int z = 0; z <= 3; ++z) fixture.points[grid_id(2, y, z)][0] = 2.7;
    auto backend = fixture.backend(false);
    // An existing coarse BG field and coarse immutable exterior must not
    // erase the requested fine sizes at mutable BG interior vertices.
    for (const auto& v : backend->get_vertices())
        backend->m_vertex_attribute[v.vid(*backend)].m_sizing_scalar = 20;
    const auto one_ring = backend->prepare_quality_refinement(1e9, 1, 0, 1);
    const auto two_rings = backend->prepare_quality_refinement(1e9, 1, 0, 2);
    INFO(two_rings.dump(2));
    CHECK(two_rings["bad_tets"] == 0);
    CHECK(one_ring["sizing_core_background_cells"] == 54);
    CHECK(two_rings["sizing_core_background_cells"] == 108);
    CHECK(two_rings["free_core_background_vertices"].get<size_t>() > 0);
    CHECK(
        two_rings["free_core_background_maximum_target_length"].get<double>() <= fixture.params.l);
    CHECK(backend->m_vertex_attribute[grid_id(2, 1, 1)].m_sizing_scalar <= 1);
    backend->set_budget(1, [] { return false; });
    const auto splits = backend->split_sizing_neighborhood(1);
    INFO(splits.dump(2));
    CHECK(splits["committed"] == 1);
    CHECK(splits["with_background_cofaces"] == 1);
    CHECK(backend->remaining_split_budget() == 0);
    const auto after = backend->snapshot();
    CHECK(after.points.size() == fixture.points.size() + 1);
}

TEST_CASE(
    "radius bounds reject an interface face during the local operation",
    "[prismatic_quality][rod_tet_remeshing]")
{
    const std::vector<n::V> points{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, -1}};
    const std::vector<q::Tet> cells{{0, 1, 2, 3}, {0, 2, 1, 4}};
    const std::vector<std::array<n::V, 2>> curve{
        {n::V(0, 0, -1), n::V(0, 0, 1)},
        {n::V(1, 0, -1), n::V(1, 0, 1)},
        {n::V(0, 1, -1), n::V(0, 1, 1)}};
    auto geometry = std::make_shared<q::RodTetGeometry>(
        std::vector<n::V>{{0, 0, -.1}, {0, 0, .1}, {.05, 0, 0}},
        std::vector<Eigen::Vector3i>{{0, 1, 2}},
        std::vector<uint8_t>{0},
        .1,
        .001,
        curve,
        true,
        100);
    // A new face can cross the gap even when its vertices fit the fixed
    // reference bound. Initializing from full face samples must not bypass it.
    for (size_t v : {0, 1, 2}) REQUIRE(geometry->point_allowed(points[v]));
    REQUIRE_FALSE(geometry->triangle_allowed({points[0], points[1], points[2]}));
    wmtk::OptimizerParameters params;
    params.l = .1;
    params.l_min = .0001;
    params.diag_l = 3;
    q::TaggedTetPatch backend(
        params,
        points,
        cells,
        std::vector<uint8_t>(5, true),
        {},
        {2, 3},
        std::vector<double>(5, 1),
        false,
        {},
        geometry);
    CHECK_FALSE(backend.invariants(backend.get_tets()));
    CHECK(backend.operation_report()["rejected_geometry_invariants"] == 1);
}

TEST_CASE(
    "radius remeshing selects every rod tet even without bad seeds",
    "[prismatic_quality][rod_tet_remeshing]")
{
    auto result = rod_patch(false);
    const auto original = result;
    pm::RodTetRemeshingOptions options;
    options.topology_enabled = false;
    options.passes = 2;
    const std::vector<std::array<n::V, 2>> curve{{n::V(1, 1.5, -1), n::V(1, 1.5, 4)}};
    const auto report = q::remesh_rod_tet_regions(result, 2, options, {}, curve);
    INFO(report.dump(2));
    CHECK(report["seed_tets"] == 0);
    REQUIRE(report["selected_rod_tets"] == 108);
    REQUIRE(report["applied"] == true);
    CHECK(report["geometry_preservation"]["old_surface_projection"] == false);
    CHECK(report["geometry_preservation"]["old_surface_envelope"] == false);
    CHECK(report["geometry_preservation"]["reverse_surface_coverage_required"] == false);
    CHECK(report["material_topology_preserved"] == true);
    CHECK(result.vertices.row(grid_id(1, 1, 1)) == original.vertices.row(grid_id(1, 1, 1)));
    CHECK(
        report["final_patch_quality"]["optimization_energy"].get<double>() <
        report["initial"]["optimization_energy"].get<double>());
}

TEST_CASE(
    "radius remeshing permits topology operations without a triangle reference",
    "[prismatic_quality][rod_tet_remeshing]")
{
    auto result = rod_patch();
    pm::RodTetRemeshingOptions options;
    options.passes = 2;
    options.split_budget = 8;
    options.split_batch_size = 4;
    const std::vector<std::array<n::V, 2>> curve{{n::V(1, 1.5, -1), n::V(1, 1.5, 4)}};
    const auto report = q::remesh_rod_tet_regions(result, 2, options, {}, curve);
    INFO(report.dump(2));
    REQUIRE(report["status"] == "complete");
    CHECK(report["material_topology_preserved"] == true);
    REQUIRE(report.contains("trials"));
    CHECK_FALSE(report["trials"].empty());
    for (const auto& h : report["history"])
        if (h["accepted"].get<bool>()) CHECK(h["material_topology_preserved"] == true);
}

TEST_CASE(
    "rod geometry uses an immutable surface envelope and a separate ordinary radius veto",
    "[prismatic_quality][rod_tet_remeshing]")
{
    const std::vector<n::V> points{{1, -1, -1}, {1, 1, -1}, {1, 0, 1}};
    const std::vector<Eigen::Vector3i> faces{{0, 1, 2}};
    const std::vector<std::array<n::V, 2>> curve{{n::V(0, 0, -2), n::V(0, 0, 2)}};
    const q::RodTetGeometry ordinary(points, faces, {0}, 1, .01, curve);
    const q::RodTetGeometry joint(points, faces, {1}, 1, .01, curve);
    CHECK(ordinary.point_allowed(n::V(1, .2, 0)));
    CHECK(ordinary.point_allowed(n::V(.995, .2, 0)));
    // Both are inside the surface envelope; only the ordinary-face move
    // acquires radial error beyond the entry surface's existing error.
    CHECK_FALSE(ordinary.surface->is_outside(n::V(1.005, .2, 0)));
    CHECK_FALSE(ordinary.point_allowed(n::V(1.005, .2, 0)));
    CHECK(joint.point_allowed(n::V(1.005, .2, 0)));
    CHECK(joint.point_allowed(n::V(1.004, .2, 0)));
    CHECK_FALSE(joint.point_allowed(n::V(1.015, .2, 0)));
    CHECK_FALSE(joint.point_allowed(n::V(1.02, .2, 0)));
    CHECK(joint.surface->eps() == .01);
}

TEST_CASE(
    "rod geometry reverse envelope rejects lost reference coverage",
    "[prismatic_quality][rod_tet_remeshing]")
{
    const std::vector<n::V> points{{1, 0, 0}, {1, 1, 0}, {1, 0, 1}, {1, 1, 1}};
    const std::vector<Eigen::Vector3i> faces{{0, 1, 2}, {1, 3, 2}};
    const q::RodTetGeometry reference(points, faces, {1, 1}, 1, .01);
    CHECK(reference.covers_reference(points, faces));
    // The retained half lies entirely on the old surface, yet loses half the
    // surface: a forward-only envelope check would accept it.
    CHECK(reference.triangle_allowed({points[0], points[1], points[2]}));
    CHECK_FALSE(reference.covers_reference(points, {{0, 1, 2}}));
    auto displaced = points;
    for (auto& p : displaced) p[0] += .02;
    CHECK_FALSE(reference.covers_reference(displaced, faces));
}

TEST_CASE(
    "rod checkpoint restore retains inserted origins fixed points and feature edges",
    "[prismatic_quality][rod_tet_remeshing]")
{
    const auto source = native_mesh(rod_patch(false));
    std::vector<n::V> points(source.p.begin(), source.p.begin() + 64);
    std::vector<q::Tet> cells;
    std::vector<int> regions;
    for (size_t i = 0; i < 162; ++i) {
        const auto& c = source.cells[i];
        cells.push_back({c.v[0], c.v[1], c.v[2], c.v[3]});
        regions.push_back(c.region);
    }
    wmtk::OptimizerParameters params;
    params.l = .25;
    params.l_min = .00025;
    params.diag_l = std::sqrt(27.);
    params.splitting_l2 = .375 * .375;
    params.collapsing_l2 = 1. / 36;
    params.w_envelope = 0;
    params.skip_good_regions = false;
    params.preserve_topology = true;
    const std::vector<std::array<size_t, 2>> features{{grid_id(1, 1, 1), grid_id(1, 1, 2)}};
    q::TaggedTetPatch backend(
        params,
        points,
        cells,
        std::vector<uint8_t>(64, false),
        features,
        regions,
        std::vector<double>(64, 1),
        false);
    backend.set_budget(8, [] { return false; });
    backend.local_operations({1, 0, 0, 0});
    const auto split = backend.snapshot();
    REQUIRE(std::count(split.original.begin(), split.original.end(), int64_t(-1)) > 0);
    q::TaggedTetPatch restored(
        params,
        split.points,
        split.cells,
        split.fixed,
        split.features,
        split.regions,
        split.sizing,
        false,
        split.original);
    const auto again = restored.snapshot();
    CHECK(again.points == split.points);
    CHECK(again.original == split.original);
    CHECK(again.fixed == split.fixed);
    CHECK(again.cells == split.cells);
    CHECK(again.regions == split.regions);
    auto features0 = split.features, features1 = again.features;
    std::sort(features0.begin(), features0.end());
    std::sort(features1.begin(), features1.end());
    CHECK(features0 == features1);

    // A collapse can lower an immutable endpoint's sizing; rebuilding the
    // current graph must restore both the length floor and its grading.
    for (const auto& v : restored.get_vertices())
        restored.m_vertex_attribute[v.vid(restored)].m_sizing_scalar = 1e-8;
    const auto refinement = restored.prepare_quality_refinement(3.01, 1, 1);
    CHECK(refinement["bad_tets"].get<size_t>() > 0);
    for (const auto& e : restored.get_edges()) {
        const size_t a = e.vid(restored), b = e.switch_vertex(restored).vid(restored);
        const double length =
            (restored.m_vertex_attribute[a].m_posf - restored.m_vertex_attribute[b].m_posf).norm();
        const double ha = params.l * restored.m_vertex_attribute[a].m_sizing_scalar;
        const double hb = params.l * restored.m_vertex_attribute[b].m_sizing_scalar;
        CHECK(std::abs(ha - hb) <= length + 1e-12);
        if (e.is_boundary_edge(restored) ||
            restored.m_feature_edge_attribute[e.eid(restored)].is_tagged())
            CHECK(length <= 1.5 * .5 * (ha + hb) + 1e-12);
    }
    std::vector<n::V> allowed_midpoints;
    for (const auto& e : restored.get_edges()) {
        const auto a = e.vid(restored), b = e.switch_vertex(restored).vid(restored);
        allowed_midpoints.push_back(
            (restored.m_vertex_attribute[a].m_posf + restored.m_vertex_attribute[b].m_posf) / 2.);
    }
    restored.set_budget(512, [] { return false; });
    restored.local_operations({1, 0, 0, 0});
    CHECK(restored.operation_report()["splits_committed"].get<size_t>() > 0);
    CHECK(
        restored.operation_report()["splits_committed"].get<size_t>() <= allowed_midpoints.size());
    const auto refined = restored.snapshot();
    for (const auto& position : refined.points) {
        if (std::find(split.points.begin(), split.points.end(), position) != split.points.end())
            continue;
        CHECK(
            std::find(allowed_midpoints.begin(), allowed_midpoints.end(), position) !=
            allowed_midpoints.end());
    }
    for (size_t i = 0; i < refined.points.size(); ++i)
        if (refined.original[i] >= 0)
            CHECK(refined.points[i] == points.at(size_t(refined.original[i])));
}

TEST_CASE(
    "rod quality refinement leaves healthy cells alone despite a small size target",
    "[prismatic_quality][rod_tet_remeshing]")
{
    wmtk::OptimizerParameters params;
    params.l = .001;
    params.l_min = .000001;
    params.diag_l = 2;
    params.splitting_l2 = .0015 * .0015;
    params.collapsing_l2 = 0;
    const auto source = native_mesh(rod_patch(false));
    const std::vector<n::V> points(source.p.begin(), source.p.begin() + 64);
    std::vector<q::Tet> cells;
    std::vector<int> regions;
    for (size_t i = 0; i < 162; ++i) {
        const auto& c = source.cells[i];
        cells.push_back({c.v[0], c.v[1], c.v[2], c.v[3]});
        regions.push_back(c.region);
    }
    q::TaggedTetPatch backend(
        params,
        points,
        cells,
        std::vector<uint8_t>(64, false),
        {},
        regions,
        std::vector<double>(64, 1),
        false);
    const auto before = backend.snapshot();
    const auto selection = backend.prepare_quality_refinement(100, 1, 0);
    CHECK(selection["bad_tets"] == 0);
    backend.set_budget(32, [] { return false; });
    backend.local_operations({1, 0, 0, 0});
    const auto after = backend.snapshot();
    CHECK(after.cells == before.cells);
    CHECK(after.points == before.points);
    CHECK(backend.operation_report()["splits_committed"] == 0);
}

TEST_CASE(
    "rod tet cleanup skips disabled and good cases and rolls back atomically",
    "[prismatic_quality][rod_tet_remeshing]")
{
    auto result = rod_patch();
    const auto original = result;
    pm::RodTetRemeshingOptions options;
    options.preserve_offset_surface = true;
    options.enabled = false;
    CHECK(q::remesh_rod_tet_regions(result, 2, options)["status"] == "disabled");
    CHECK(result.vertices == original.vertices);
    CHECK(result.cells.size() == original.cells.size());
    auto good = rod_patch(false);
    options.enabled = true;
    CHECK(q::remesh_rod_tet_regions(good, 2, options)["status"] == "no_bad_rod_tets");
    // ID exhaustion is detected after a candidate has been optimized. No partial
    // coordinate, connectivity or metadata update may leak into the original mesh.
    result.source_vertex_ids[0] = std::numeric_limits<int64_t>::max();
    options.passes = 1;
    options.split_budget = 8;
    const auto failed = q::remesh_rod_tet_regions(result, 2, options);
    INFO(failed.dump(2));
    REQUIRE(failed["status"] == "rolled_back");
    CHECK(result.vertices == original.vertices);
    REQUIRE(result.cells.size() == original.cells.size());
    for (size_t i = 0; i < result.cells.size(); ++i)
        CHECK(result.cells[i].vertices == original.cells[i].vertices);
    CHECK(result.construction_regions == original.construction_regions);
    CHECK(result.rod_regions == original.rod_regions);
}

TEST_CASE(
    "rod quality batches share their budget and report unmet targets separately from adoption",
    "[prismatic_quality][rod_tet_remeshing]")
{
    auto result = rod_patch(false);
    const auto original = result;
    pm::RodTetRemeshingOptions options;
    options.preserve_offset_surface = true;
    // Fixed cube/native boundaries prevent this near-equilateral target from
    // making every tet good in three small batches, exercising retries.
    options.bad_quality_threshold = 3.01;
    options.passes = 3;
    options.split_budget = 10;
    options.split_batch_size = 4;
    options.time_limit = 15;
    const auto report = q::remesh_rod_tet_regions(result, 2, options);
    INFO(report.dump(2));
    REQUIRE(report.contains("trials"));
    REQUIRE_FALSE(report["trials"].empty());
    size_t used = 0;
    for (const auto& trial : report["trials"]) {
        CHECK(trial["split_budget"].get<size_t>() <= options.split_batch_size);
        CHECK(trial["splits_used"].get<size_t>() <= trial["split_budget"].get<size_t>());
        CHECK(trial["immutable_sizing_refreshed"] == true);
        if (!trial["accepted"].get<bool>()) CHECK(trial["restored_best_after_rejection"] == true);
        used += trial["splits_used"].get<size_t>();
    }
    CHECK(used > 0);
    CHECK(used <= options.split_budget);
    CHECK(report["backend"]["splits_committed"] == used);
    CHECK(report["backend"]["final"] == report["final_patch_quality"]);
    CHECK_FALSE(report["quality_target_reached"].get<bool>());
    CHECK(report["remaining_bad_rod_tets"].get<size_t>() > 0);
    const auto before = native_mesh(original), after = native_mesh(result);
    CHECK(
        q::topology(before, q::faces_of(before.cells)) ==
        q::topology(after, q::faces_of(after.cells)));
    CHECK(std::abs(n::volume(before) - n::volume(after)) < 1e-9 * n::volume(before));
    std::set<int64_t> unique(result.source_vertex_ids.begin(), result.source_vertex_ids.end());
    CHECK(unique.size() == result.source_vertex_ids.size());
}

TEST_CASE(
    "fully constrained rod repair rejects trials without losing the source checkpoint",
    "[prismatic_quality][rod_tet_remeshing]")
{
    pm::ImprovedHybridMesh result;
    result.vertices.resize(5, 3);
    result.vertices << 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1e-7, 0, 0, -1;
    result.cells = {
        {pm::HybridCellType::Tetrahedron, {0, 1, 2, 3}, 2, 0},
        {pm::HybridCellType::Tetrahedron, {0, 2, 1, 4}, 3, 0}};
    result.reference_base = result.open_boundary_target = result.vertices;
    result.reference_normals = wmtk::MatrixXd::Zero(5, 3);
    result.vertex_tags.assign(5, 0);
    result.correspondence.assign(5, -1);
    result.target_heights.assign(5, 0);
    result.target_edge_lengths.assign(5, 1);
    result.open_boundary_side.assign(5, 0);
    result.open_boundary_error.assign(5, 0);
    result.source_vertex_ids = {10, 20, 30, 40, 50};
    result.original_vertex_rows = {0, 1, 2, 3, 4};
    result.construction_regions = {2, 0};
    result.rod_regions = {2, 0};
    result.joint_one_ring = {0, 0};
    const auto original = result;
    pm::RodTetRemeshingOptions options;
    options.preserve_offset_surface = true;
    options.passes = 2;
    options.split_budget = 2;
    options.split_batch_size = 1;
    options.time_limit = 5;
    const auto report = q::remesh_rod_tet_regions(result, .01, options);
    INFO(report.dump(2));
    REQUIRE(report["status"] == "no_improving_checkpoint");
    REQUIRE(report["trials"].size() == 2);
    for (const auto& trial : report["trials"]) {
        CHECK_FALSE(trial["accepted"].get<bool>());
        CHECK(trial["restored_best_after_rejection"] == true);
    }
    CHECK(report["remaining_bad_rod_tets"] == 1);
    CHECK_FALSE(report["quality_target_reached"].get<bool>());
    CHECK(result.vertices == original.vertices);
    CHECK(result.source_vertex_ids == original.source_vertex_ids);
    CHECK(result.construction_regions == original.construction_regions);
    CHECK(result.cells[0].vertices == original.cells[0].vertices);
    CHECK(result.cells[1].vertices == original.cells[1].vertices);
}
