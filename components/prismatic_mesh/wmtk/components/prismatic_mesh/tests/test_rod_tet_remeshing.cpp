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
} // namespace

TEST_CASE(
    "rod tet remeshing options validate and round trip",
    "[prismatic_quality][rod_tet_remeshing]")
{
    const auto defaults = pm::QualityImprovementOptions::from_json(nlohmann::json::object());
    REQUIRE(defaults.rod_tet_remeshing.enabled);
    REQUIRE(defaults.rod_tet_remeshing.split_budget == 6000);
    REQUIRE(defaults.rod_tet_remeshing.target_length_ratio == .25);
    REQUIRE(pm::QualityImprovementOptions::from_json(defaults.json()).json() == defaults.json());
    auto json = defaults.json();
    json["rod_tet_remeshing"]["enabled"] = false;
    REQUIRE_FALSE(pm::QualityImprovementOptions::from_json(json).rod_tet_remeshing.enabled);
    for (const auto& invalid : std::vector<nlohmann::json>{
             {{"split_budget", -1}},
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
    REQUIRE(report["backend"]["splits_committed"].get<size_t>() > 0);
    REQUIRE(report["selected_rod_tets"].get<size_t>() > 0);
    REQUIRE(report["selected_background_tets"].get<size_t>() > 0);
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
    "rod tet cleanup skips disabled and good cases and rolls back atomically",
    "[prismatic_quality][rod_tet_remeshing]")
{
    auto result = rod_patch();
    const auto original = result;
    pm::RodTetRemeshingOptions options;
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
