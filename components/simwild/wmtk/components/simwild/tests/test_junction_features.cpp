// The junctions simwild holds besides the curves' ends and the meetings of three or more: where
// one input's surface or curve ends against another's, with only two tracked simplices there,
// and (3D) where sheets of tracked faces touch at a vertex with no tagged edge.
//
// One rule for every application (TetOptimizerMesh::holds_order2_edge(),
// TriOptimizerMesh::holds_order2_vertex() say which): a simplex is held where some input -- a
// label of the tracked faces (3D) or edges (2D) there -- ends, that is where exactly one of them
// carries it. With two tracked faces at an edge, or two tracked edges at a vertex, that is where
// their labels differ. Until 2026-12 simwild held only by the count (1, or 3 and more), and a
// face-tagged patch lying in a region interface had its rim free: two tracked faces there, as
// everywhere inside the interface.
//
// Each case on a tagged grid, init_from_image() as for a tagged .msh, read right after init: the
// tags and the anchors, before any operation. Each has its twin with the labels equal, where
// nothing may be held.

#include <catch2/catch_test_macros.hpp>

#include <wmtk/components/simwild/Parameters.h>
#include <wmtk/components/simwild/SimWildMesh.h>
#include <wmtk/components/simwild/SimWildMeshTri.hpp>
#include <wmtk/history/History.hpp>
#include <wmtk/history/InputHistory.hpp>
#include <wmtk/io/ReadProvenance.hpp>
#include <wmtk/utils/EmbedTriangles.hpp>
#include <wmtk/utils/FeatureInputs.hpp>

#include <Eigen/Sparse>

#include <array>
#include <functional>
#include <set>
#include <string>
#include <vector>

using namespace wmtk;
using namespace wmtk::components::simwild;

namespace {

/// [0, 1]^3 in n^3 boxes, each split into six tets along its diagonal (Kuhn's split, which
/// conforms across boxes, as tagged_slab() in test_simplify_boundary.cpp), box (i, j, k) tagged
/// with column region(i, j, k) of n_tags.
struct Grid3
{
    int n = 0;
    MatrixXd V;
    MatrixXi T;
    MatrixSi T_tags;
    size_t vid(int i, int j, int k) const { return (size_t(k) * (n + 1) + j) * (n + 1) + i; }
};

Grid3 kuhn_grid(const int n, const int n_tags, const std::function<int(int, int, int)>& region)
{
    Grid3 g;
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
                    const Vector3d a = g.V.row(t[0]).transpose(), b = g.V.row(t[1]).transpose(),
                                   p = g.V.row(t[2]).transpose(), q = g.V.row(t[3]).transpose();
                    if ((b - a).cross(p - a).dot(q - a) < 0) std::swap(t[2], t[3]);
                    tags.emplace_back(int(tets.size()), region(i, j, k), 1);
                    tets.push_back(t);
                } while (std::next_permutation(axes.begin(), axes.end()));
            }
        }
    }
    g.T.resize(tets.size(), 4);
    for (size_t r = 0; r < tets.size(); ++r)
        g.T.row(r) << tets[r][0], tets[r][1], tets[r][2], tets[r][3];
    g.T_tags.resize(tets.size(), n_tags);
    g.T_tags.setFromTriplets(tags.begin(), tags.end());
    return g;
}

/// The grid's triangles whose three vertices satisfy `in`, as rows of vertex ids.
MatrixXi faces_where(const Grid3& g, const std::function<bool(const Vector3d&)>& in)
{
    std::set<std::array<int, 3>> faces;
    for (Eigen::Index t = 0; t < g.T.rows(); ++t) {
        for (int skip = 0; skip < 4; ++skip) {
            std::array<int, 3> f;
            for (int s = 0, r = 0; s < 4; ++s)
                if (s != skip) f[r++] = g.T(t, s);
            bool all = true;
            for (const int v : f) all = all && in(g.V.row(v).transpose());
            if (!all) continue;
            std::sort(f.begin(), f.end());
            faces.insert(f);
        }
    }
    MatrixXi F(faces.size(), 3);
    Eigen::Index r = 0;
    for (const auto& f : faces) F.row(r++) << f[0], f[1], f[2];
    return F;
}

/// Every row of F in column 0.
MatrixSi one_column(const Eigen::Index rows)
{
    std::vector<Eigen::Triplet<int>> t;
    for (Eigen::Index r = 0; r < rows; ++r) t.emplace_back(int(r), 0, 1);
    MatrixSi m(rows, 1);
    m.setFromTriplets(t.begin(), t.end());
    return m;
}

template <typename Mesh>
bool anchored(const Mesh& m, const size_t vid)
{
    return vid < m.m_feature_point_attribute.size() &&
           m.m_feature_point_attribute[vid].m_feature_point_id != Mesh::NO_FEATURE_POINT;
}

bool order2(const SimWildMesh& m, const size_t a, const size_t b)
{
    const auto e = m.tuple_from_edge({{a, b}});
    REQUIRE(e.is_valid(m));
    const size_t eid = e.eid(m);
    return eid < m.m_feature_edge_attribute.size() &&
           m.m_feature_edge_attribute[eid].has(SimWildMesh::FeatureEdgeAttributes::order2);
}

} // namespace

TEST_CASE("simwild-holds-a-face-tag-rim-in-a-region-interface", "[simwild][junctions]")
{
    // The interface z = 1/2 between two regions, face tag W on its half x <= 1/2. Along the line
    // x = 1/2 of the interface every edge has two tracked faces, one in W and one not: W ends
    // there, so the line is an order-2 curve. W on the whole interface: one surface, no curve.
    const int n = 4;
    const Grid3 g = kuhn_grid(n, 2, [&](int, int, int k) { return 2 * k < n ? 0 : 1; });
    for (const bool half : {true, false}) {
        CAPTURE(half);
        const MatrixXi F = faces_where(g, [half](const Vector3d& p) {
            return p[2] == 0.5 && (!half || p[0] <= 0.5);
        });
        Parameters params;
        params.init(Vector3d(0, 0, 0), Vector3d(1, 1, 1));
        SimWildMesh mesh(params, params.eps, 0);
        mesh.init_from_image(
            g.V,
            g.T,
            g.T_tags,
            {"lower", "upper"},
            F,
            one_column(F.rows()),
            {"W"});
        for (int j = 0; j < n; ++j) {
            CAPTURE(j);
            CHECK(order2(mesh, g.vid(n / 2, j, n / 2), g.vid(n / 2, j + 1, n / 2)) == half);
        }
    }
}

TEST_CASE("simwild-anchors-where-two-input-curves-meet", "[simwild][junctions]")
{
    // Two feature curves inside the lower region, end to end along y = 1/2, z = 1/4: from
    // x = 1/4 to 1/2 and from 1/2 to 3/4. Their common vertex has two
    // tagged edges, one of each input curve: both end there, so it is anchored. One input
    // curve through it: no anchor. The far ends are anchored either way (one tagged edge).
    const int n = 4;
    const Grid3 g = kuhn_grid(n, 2, [&](int, int, int k) { return 2 * k < n ? 0 : 1; });
    for (const bool two_curves : {true, false}) {
        CAPTURE(two_curves);
        utils::FeatureInputs features;
        features.edge_vertices = {
            Vector3d(0.25, 0.5, 0.25),
            Vector3d(0.5, 0.5, 0.25),
            Vector3d(0.75, 0.5, 0.25)};
        features.edges = {{{0, 1}}, {{1, 2}}};
        features.edge_input = {0, two_curves ? 1 : 0};
        utils::EmbedFeaturesResult placed;
        placed.edge_tiling = {
            {{{g.vid(1, 2, 1), g.vid(2, 2, 1)}}},
            {{{g.vid(2, 2, 1), g.vid(3, 2, 1)}}}};
        Parameters params;
        params.init(Vector3d(0, 0, 0), Vector3d(1, 1, 1));
        SimWildMesh mesh(params, params.eps, 0);
        mesh.init_from_image(
            g.V,
            g.T,
            g.T_tags,
            {"lower", "upper"},
            MatrixXi(),
            MatrixSi(),
            {},
            &features,
            &placed);
        CHECK(anchored(mesh, g.vid(1, 2, 1)));
        CHECK(anchored(mesh, g.vid(3, 2, 1)));
        CHECK(anchored(mesh, g.vid(2, 2, 1)) == two_curves);
    }
}

TEST_CASE("simwild-anchors-where-sheets-touch", "[simwild][junctions]")
{
    // Region B the boxes [0, 1/2]^3 and [1/2, 1]^3, A the rest: B's boundary touches itself at
    // the centre, two sheets of tracked faces with no edge in common and no tagged edge there
    // (every edge at the centre has 0 or 2 tracked faces, of one surface). Anchored. B the first
    // box alone: the centre is a corner of one sheet, not anchored.
    const int n = 2;
    for (const bool touching : {true, false}) {
        CAPTURE(touching);
        const Grid3 g = kuhn_grid(n, 2, [touching](int i, int j, int k) {
            const bool first = i == 0 && j == 0 && k == 0, last = i == 1 && j == 1 && k == 1;
            return first || (touching && last) ? 1 : 0;
        });
        Parameters params;
        params.init(Vector3d(0, 0, 0), Vector3d(1, 1, 1));
        SimWildMesh mesh(params, params.eps, 0);
        mesh.init_from_image(g.V, g.T, g.T_tags, {"A", "B"});
        CHECK(anchored(mesh, g.vid(1, 1, 1)) == touching);
    }
}

TEST_CASE("simwild-2d-anchors-an-edge-tag-end-in-a-region-interface", "[simwild][junctions]")
{
    // The 2D twin of the first case: the interface y = 1/2 between two regions, edge tag W on its
    // half x <= 1/2. The vertex (1/2, 1/2) has two tracked edges, one in W and one not: W ends
    // there, so it is anchored. W on the whole interface: no anchor.
    using Mesh = tri::SimWildMeshTri;
    const int n = 4;
    const auto vid = [&](int i, int j) { return j * (n + 1) + i; };
    MatrixXd V((n + 1) * (n + 1), 2);
    for (int j = 0; j <= n; ++j)
        for (int i = 0; i <= n; ++i) V.row(vid(i, j)) << double(i) / n, double(j) / n;
    MatrixXi T(2 * n * n, 3);
    std::vector<Eigen::Triplet<int>> tags;
    for (int j = 0, r = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const int region = 2 * j < n ? 0 : 1;
            tags.emplace_back(r, region, 1);
            T.row(r++) << vid(i, j), vid(i + 1, j), vid(i + 1, j + 1);
            tags.emplace_back(r, region, 1);
            T.row(r++) << vid(i, j), vid(i + 1, j + 1), vid(i, j + 1);
        }
    }
    MatrixSi T_tags(T.rows(), 2);
    T_tags.setFromTriplets(tags.begin(), tags.end());
    for (const bool half : {true, false}) {
        CAPTURE(half);
        const int n_tagged = half ? n / 2 : n;
        MatrixXi E(n_tagged, 2);
        for (int i = 0; i < n_tagged; ++i) E.row(i) << vid(i, n / 2), vid(i + 1, n / 2);
        Parameters params;
        params.init(Vector2d(0, 0), Vector2d(1, 1));
        Mesh mesh(params, params.eps, 0);
        mesh.init_from_image(V, T, T_tags, {"lower", "upper"}, E, one_column(E.rows()), {"W"});
        CHECK(anchored(mesh, size_t(vid(n / 2, n / 2))) == half);
    }
}

TEST_CASE("simwild-input-curve-points-where-one-input-ends", "[simwild][junctions]")
{
    // The same rules on the input's own curves (TetOptimizerMesh::InputCurves), where the anchors'
    // balls are centred after a simplification. Two feature curves end to end: their common
    // vertex is a curve point when they are two inputs, not when they are one. Two closed
    // surfaces (tetrahedra) touching at a vertex, no curve there: a curve point; one alone: none.
    const auto has = [](const std::vector<Vector3d>& points, const Vector3d& p) {
        return std::find(points.begin(), points.end(), p) != points.end();
    };
    Parameters params;
    params.init(Vector3d(-1, -1, -1), Vector3d(1, 1, 1));
    for (const bool two : {true, false}) {
        CAPTURE(two);
        utils::FeatureInputs features;
        features.edge_vertices = {Vector3d(0, 0, 0), Vector3d(0.5, 0, 0), Vector3d(1, 0, 0)};
        features.edges = {{{0, 1}}, {{1, 2}}};
        features.edge_input = {0, two ? 1 : 0};
        SimWildMesh mesh(params, params.eps, 0);
        mesh.set_input_curves({}, {}, {}, &features);
        REQUIRE(mesh.m_input_curves);
        CHECK(has(mesh.m_input_curves->points, Vector3d(0, 0, 0)));
        CHECK(has(mesh.m_input_curves->points, Vector3d(1, 0, 0)));
        CHECK(has(mesh.m_input_curves->points, Vector3d(0.5, 0, 0)) == two);

        // Tetrahedron 0, 1, 2, 3, and 0, 4, 5, 6 on the other side of 0.
        const std::vector<Vector3d> V = {
            {0, 0, 0},
            {0.5, 0, 0},
            {0, 0.5, 0},
            {0, 0, 0.5},
            {-0.5, 0, 0},
            {0, -0.5, 0},
            {0, 0, -0.5}};
        std::vector<std::array<size_t, 3>> F;
        for (const size_t o : {size_t(0), size_t(3)}) {
            if (o == 3 && !two) break;
            const size_t a = 1 + o, b = 2 + o, c = 3 + o;
            F.push_back({{0, a, b}});
            F.push_back({{0, b, c}});
            F.push_back({{0, c, a}});
            F.push_back({{a, c, b}});
        }
        SimWildMesh sheets(params, params.eps, 0);
        sheets.set_input_curves(V, F, std::vector<LabelIds>(F.size(), LabelIds{0}), nullptr);
        REQUIRE(sheets.m_input_curves);
        CHECK(sheets.m_input_curves->order2.empty());
        CHECK(has(sheets.m_input_curves->points, Vector3d(0, 0, 0)) == two);
    }
}

TEST_CASE("simwild-2d-input-curve-points-where-one-input-ends", "[simwild][junctions]")
{
    // The 2D twin: two segments end to end, of two inputs or one.
    for (const bool two : {true, false}) {
        CAPTURE(two);
        Parameters params;
        params.init(Vector2d(0, -1), Vector2d(2, 1));
        tri::SimWildMeshTri mesh(params, params.eps, 0);
        MatrixXd V(3, 2);
        V << 0, 0, 1, 0, 2, 0;
        MatrixXi E(2, 2);
        E << 0, 1, 1, 2;
        mesh.set_input_curve_points(V, E, {LabelIds{0}, LabelIds{LabelId(two ? 1 : 0)}});
        REQUIRE(mesh.m_input_curve_points);
        const auto& points = *mesh.m_input_curve_points;
        CHECK(std::find(points.begin(), points.end(), Vector2d(0, 0)) != points.end());
        CHECK(std::find(points.begin(), points.end(), Vector2d(2, 0)) != points.end());
        CHECK((std::find(points.begin(), points.end(), Vector2d(1, 0)) != points.end()) == two);
    }
}

TEST_CASE("curve-history-feature-points-where-one-input-ends", "[simwild][junctions][history]")
{
    // The curve history's feature points follow the anchors (history::curves_from_input()): two
    // feature curves end to end, of two inputs, make their common vertex one; of one input, not.
    for (const bool two : {true, false}) {
        CAPTURE(two);
        io::ReadProvenance read;
        read.V.resize(3, 3);
        read.V << 0, 0, 0, 0.5, 0, 0, 1, 0, 0;
        read.cells.resize(2, 2);
        read.cells << 0, 1, 1, 2;
        read.vertex_map = {0, 1, 2};
        read.cell_map = {0, 1};
        utils::FeatureInputs features;
        features.edge_vertices = {Vector3d(0, 0, 0), Vector3d(0.5, 0, 0), Vector3d(1, 0, 0)};
        features.edges = {{{0, 1}}, {{1, 2}}};
        features.edge_input = {0, two ? 1 : 0};
        const history::CurveHistory h = history::curves_from_features(read, features);
        std::vector<uint64_t> points;
        for (const auto& p : h.features) points.push_back(p[0]);
        CHECK(std::find(points.begin(), points.end(), 0) != points.end());
        CHECK(std::find(points.begin(), points.end(), 2) != points.end());
        CHECK((std::find(points.begin(), points.end(), 1) != points.end()) == two);
    }
}
