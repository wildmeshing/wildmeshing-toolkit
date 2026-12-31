#include <catch2/catch_test_macros.hpp>

#include <jse/jse.h>
#include <simwild_spec.hpp>
#include <wmtk/components/simwild/read_image_msh.hpp>
#include <wmtk/components/simwild/simwild.hpp>
#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/io/ComponentIO.hpp>
#include <wmtk/io/tagged_mesh_data.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <string>
#include <utility>
#include <vector>

// The tags of an arrangement whose inputs were simplified before the insertion (preserve_topology
// off): keep_tags_in_envelopes().

using namespace wmtk;
using namespace wmtk::components::simwild;

namespace {

/// One closed input: a polyline in 2D, a triangle surface in 3D.
struct Shape
{
    std::vector<Vector3d> V;
    std::vector<std::vector<int>> F;
};

/// The closed polyline through `corners`, cut at about h.
Shape loop(const std::vector<Vector2d>& corners, const double h)
{
    Shape s;
    for (size_t c = 0; c < corners.size(); ++c) {
        const Vector2d a = corners[c], b = corners[(c + 1) % corners.size()];
        const int n = std::max(1, int(std::lround((b - a).norm() / h)));
        for (int k = 0; k < n; ++k) {
            const Vector2d p = a + (b - a) * k / n;
            s.V.emplace_back(p[0], p[1], 0);
        }
    }
    const int n = int(s.V.size());
    for (int k = 0; k < n; ++k) s.F.push_back({k, (k + 1) % n});
    return s;
}

/// The box [lo, hi], each side cut n x n.
Shape box(const Vector3d& lo, const Vector3d& hi, const int n)
{
    Shape s;
    std::map<std::array<int, 3>, int> ids;
    const auto id = [&](const std::array<int, 3>& g) {
        const auto [it, added] = ids.try_emplace(g, int(s.V.size()));
        if (added) s.V.push_back(lo + (hi - lo).cwiseProduct(Vector3d(g[0], g[1], g[2])) / n);
        return it->second;
    };
    for (int axis = 0; axis < 3; ++axis) {
        for (const int side : {0, n}) {
            for (int u = 0; u < n; ++u) {
                for (int v = 0; v < n; ++v) {
                    std::array<int, 4> q;
                    const std::array<std::array<int, 2>, 4> d{
                        {{{0, 0}}, {{1, 0}}, {{1, 1}}, {{0, 1}}}};
                    for (int k = 0; k < 4; ++k) {
                        std::array<int, 3> g{};
                        g[axis] = side;
                        g[(axis + 1) % 3] = u + d[k][0];
                        g[(axis + 2) % 3] = v + d[k][1];
                        // The same diagonal on both sides: two boxes meeting there share it.
                        q[k] = id(g);
                    }
                    if (side == n) {
                        s.F.push_back({q[0], q[1], q[2]});
                        s.F.push_back({q[0], q[2], q[3]});
                    } else {
                        s.F.push_back({q[0], q[2], q[1]});
                        s.F.push_back({q[0], q[3], q[2]});
                    }
                }
            }
        }
    }
    return s;
}

/// A bigger region and one half an eps thick on its side.
std::vector<Shape> thin_region(const int dim, const double eps)
{
    const double h = 0.5 * eps;
    if (dim == 2) {
        return {
            loop({{0, 0}, {10, 0}, {10, 10}, {0, 10}}, 0.5),
            loop({{1, 10}, {9, 10}, {9, 10 + h}, {1, 10 + h}}, 0.4)};
    }
    // In 3D inside it, and wavy, so that the simplification moves it.
    Shape plate = box({0.5, 0.5, 2}, {3.5, 3.5, 2 + h}, 10);
    for (Vector3d& p : plate.V) p[2] += 0.4 * std::sin(1.5 * p[0]) * std::sin(1.5 * p[1]);
    return {box({0, 0, 0}, {4, 4, 4}, 4), plate};
}

/// Two regions with one wavy interface at x = 5 (3D: 2), the same vertices and cells in both.
std::vector<Shape> shared_interface(const int dim)
{
    if (dim == 2) {
        std::vector<Vector2d> wave;
        const int n = 200;
        for (int k = 0; k <= n; ++k) {
            const double y = 10. * k / n;
            wave.emplace_back(5 + 0.3 * std::sin(2.5 * y), y);
        }
        std::vector<Vector2d> a{{0, 10}, {0, 0}}, b{{10, 0}, {10, 10}};
        a.insert(a.end(), wave.begin(), wave.end());
        b.insert(b.end(), wave.rbegin(), wave.rend());
        return {loop(a, 0.5), loop(b, 0.5)};
    }
    std::vector<Shape> s{box({0, 0, 0}, {2, 4, 4}, 8), box({2, 0, 0}, {4, 4, 4}, 8)};
    for (Shape& r : s) {
        for (Vector3d& p : r.V) {
            if (p[0] == 2) p[0] += 0.2 * std::sin(1.5 * p[1]) * std::sin(1.5 * p[2]);
        }
    }
    return s;
}

/// The shapes as the inputs s0, s1, ... of a run on the memory route, and its options: simplified
/// before the insertion, by nine tenths of eps.
std::pair<MeshMap, nlohmann::json> as_inputs(const std::vector<Shape>& shapes, const double eps)
{
    MeshMap meshes;
    nlohmann::json j = {
        {"application", "simwild"},
        {"preserve_topology", false},
        {"eps", eps},
        {"eps_simplify", 0.9 * eps}};
    for (size_t i = 0; i < shapes.size(); ++i) {
        const Shape& s = shapes[i];
        MatrixXd V(s.V.size(), 3);
        for (size_t v = 0; v < s.V.size(); ++v) V.row(v) = s.V[v];
        MatrixXi F(s.F.size(), s.F[0].size());
        for (size_t f = 0; f < s.F.size(); ++f) {
            for (size_t k = 0; k < s.F[f].size(); ++k) F(f, k) = s.F[f][k];
        }
        const std::string name = "s" + std::to_string(i);
        meshes[name] = io::geometry_data(V, F, F.cols() == 2 ? CellType::Edge : CellType::Triangle);
        j["input"].push_back(name);
        j["input_names"].push_back(name);
    }
    return {meshes, j};
}

/// The tagged arrangement of the shapes, as the optimizer starts from it.
InputData arrangement(const std::vector<Shape>& shapes, const double eps)
{
    auto [meshes, j] = as_inputs(shapes, eps);
    const auto spec = jse::embed::wmtk_simwild_spec::simwild_spec::spec();
    jse::JSE engine;
    REQUIRE(engine.verify_json(j, spec));
    j = engine.inject_defaults(j, spec);
    const std::vector<std::string> names = j["input"];
    const io::ComponentIO io(&meshes);
    return shapes[0].F[0].size() == 2 ? read_curves(names, "", j, &io)
                                      : read_mesh(names, "", j, &io);
}

/// How many sides between a cell in input i's region and one outside it leave the envelope of
/// width eps around the input.
template <int DIM>
size_t sides_outside(const InputData& in, const int i, const Shape& input, const double eps)
{
    using Point = Eigen::Matrix<double, DIM, 1>;
    std::vector<Point> V;
    std::vector<Eigen::Matrix<int, DIM, 1>> F;
    for (const Vector3d& p : input.V) V.push_back(p.head<DIM>());
    for (const auto& f : input.F)
        F.push_back(Eigen::Map<const Eigen::Matrix<int, DIM, 1>>(f.data()));
    Envelope envelope(true);
    envelope.init(V, F, eps);

    std::map<std::array<int, DIM>, int> sides; // of the region's cells: how many of them have it
    size_t n_cells = 0;
    for (Eigen::Index c = 0; c < in.T_input.rows(); ++c) {
        if (in.T_input_tag.coeff(c, i) == 0) continue;
        ++n_cells;
        for (int j = 0; j <= DIM; ++j) {
            std::array<int, DIM> s;
            for (int k = 0; k < DIM; ++k) s[k] = in.T_input(c, (j + 1 + k) % (DIM + 1));
            std::sort(s.begin(), s.end());
            ++sides[s];
        }
    }
    CHECK(n_cells > 0);
    size_t n = 0;
    for (const auto& [s, count] : sides) {
        if (count != 1) continue;
        std::array<Point, DIM> p;
        for (int k = 0; k < DIM; ++k) p[k] = in.V_input.row(s[k]).transpose();
        n += envelope.is_outside(p);
    }
    return n;
}

} // namespace

TEST_CASE("simwild-region-boundary-starts-in-its-envelope", "[simwild][embed][envelope]")
{
    // The simplification moves a region half an eps thick by about its own thickness. Its cells
    // were tagged by the input as read alone, so the boundary of the tagged cells ran where
    // nothing had been inserted, and out of the envelope. Until 2026-12 the run then stopped at
    // the first split of such an edge ("containment was broken before this split"), or held the
    // mesh to an envelope rebuilt around that boundary.
    for (const int dim : {2, 3}) {
        CAPTURE(dim);
        const double eps = 0.03;
        const std::vector<Shape> shapes = thin_region(dim, eps);
        const InputData in = arrangement(shapes, eps);
        for (int i = 0; i < 2; ++i) {
            CAPTURE(i);
            CHECK(
                (dim == 2 ? sides_outside<2>(in, i, shapes[i], eps)
                          : sides_outside<3>(in, i, shapes[i], eps)) == 0);
        }
    }
}

TEST_CASE("simwild-thin-region-runs-to-the-end", "[simwild][envelope]")
{
    auto [meshes, j] = as_inputs(thin_region(2, 0.03), 0.03);
    j["max_iterations"] = 2;
    CHECK_NOTHROW(simwild(j, meshes));
}

TEST_CASE("simwild-shared-interface-leaves-no-gap", "[simwild][embed][envelope]")
{
    // Each region is simplified with its own copy of the interface, and the copies part. The
    // cells between them are told by the inputs as read, which share it: by the simplified
    // inputs they would be in neither region, or in both.
    for (const int dim : {2, 3}) {
        CAPTURE(dim);
        const double size = dim == 2 ? 10 : 4;
        const InputData in = arrangement(shared_interface(dim), 0.07);
        size_t in_neither = 0, in_both = 0;
        for (Eigen::Index c = 0; c < in.T_input.rows(); ++c) {
            VectorXd p = VectorXd::Zero(dim);
            for (int k = 0; k <= dim; ++k) p += in.V_input.row(in.T_input(c, k)) / (dim + 1);
            const bool inside = (p.array() > 0.1).all() && (p.array() < size - 0.1).all();
            const int n = in.T_input_tag.coeff(c, 0) + in.T_input_tag.coeff(c, 1);
            in_neither += inside && n == 0;
            in_both += n == 2;
        }
        CHECK(in_neither == 0);
        CHECK(in_both == 0);
    }
}
