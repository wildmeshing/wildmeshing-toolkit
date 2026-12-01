// The precision table of the double-double plan (docs/tracking.md, "Precision"): inputs whose
// insertion leaves facets narrower than a double can describe, through tetwild with a surface
// history; then 28 points of every tracked face of the output mapped to the input and back. A
// point that comes back more than 1e-6 of the diagonal off is counted. Also the time to build the
// map and to map, and the size of the history.
//
// Hidden ([.precision-table]): run by hand, `wmtk_test_tetwild "[.precision-table]"`. Environment:
// PRECISION_TABLE_ONLY=k runs case k alone; PRECISION_TABLE_VERBOSE=1 prints the map's warnings
// and each point off by more than PRECISION_TABLE_THRESHOLD (default 1e-6) of the diagonal.

#include <wmtk/components/tetwild/tetwild.hpp>
#include <wmtk/components/tracking/tracking.hpp>
#include <wmtk/utils/dd.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <tuple>
#include <map>
#include <random>
#include <string>
#include <vector>

using namespace wmtk;
using namespace wmtk::components;
using tracking::OutputPoint;
using tracking::Tracking;

namespace {

/// A unit cube, each face a K x K grid of quads split in two, every coordinate moved by up to
/// `noise`; with its 12 edges as a curve input if `with_curve`.
std::map<std::string, MeshData> grid_cube(const int K, const double noise, const bool with_curve)
{
    std::map<std::array<int, 3>, int> ids;
    std::vector<std::array<int, 3>> lattice;
    const auto vid = [&](const std::array<int, 3>& p) {
        const auto [it, added] = ids.emplace(p, int(lattice.size()));
        if (added) lattice.push_back(p);
        return it->second;
    };
    std::vector<std::array<int, 3>> tris;
    for (int axis = 0; axis < 3; ++axis) {
        for (const int side : {0, K}) {
            for (int a = 0; a < K; ++a) {
                for (int b = 0; b < K; ++b) {
                    std::array<int, 4> q;
                    const int da[4] = {0, 1, 1, 0}, db[4] = {0, 0, 1, 1};
                    for (int c = 0; c < 4; ++c) {
                        std::array<int, 3> p;
                        p[axis] = side;
                        p[(axis + 1) % 3] = a + da[c];
                        p[(axis + 2) % 3] = b + db[c];
                        q[c] = vid(p);
                    }
                    if (side == 0) std::reverse(q.begin(), q.end()); // outward
                    tris.push_back({{q[0], q[1], q[2]}});
                    tris.push_back({{q[0], q[2], q[3]}});
                }
            }
        }
    }
    MeshData cube;
    cube.V.resize(Eigen::Index(lattice.size()), 3);
    std::mt19937 rng(0);
    for (size_t v = 0; v < lattice.size(); ++v) {
        for (int d = 0; d < 3; ++d) {
            const double u = 2. * double(rng()) / 4294967296. - 1.;
            cube.V(Eigen::Index(v), d) = double(lattice[v][d]) / K + noise * u;
        }
    }
    auto& F = cube.cells[CellType::Triangle].connectivity;
    F.resize(Eigen::Index(tris.size()), 3);
    for (size_t f = 0; f < tris.size(); ++f) {
        for (int k = 0; k < 3; ++k) F(Eigen::Index(f), k) = tris[f][k];
    }
    std::map<std::string, MeshData> meshes = {{"surface", cube}};
    if (with_curve) {
        MeshData edges;
        edges.V = cube.V;
        std::vector<std::array<int, 2>> segs;
        for (const auto& [p, i] : ids) {
            for (int d = 0; d < 3; ++d) {
                std::array<int, 3> q = p;
                ++q[d];
                const auto it = ids.find(q);
                const int a = p[(d + 1) % 3], b = p[(d + 2) % 3];
                if (it != ids.end() && (a == 0 || a == K) && (b == 0 || b == K)) {
                    segs.push_back({{i, it->second}});
                }
            }
        }
        auto& E = edges.cells[CellType::Edge].connectivity;
        E.resize(Eigen::Index(segs.size()), 2);
        for (size_t e = 0; e < segs.size(); ++e) {
            E(Eigen::Index(e), 0) = segs[e][0];
            E(Eigen::Index(e), 1) = segs[e][1];
        }
        meshes["edges"] = edges;
    }
    return meshes;
}

/// A latitude-longitude sphere of radius 1/2 about (1/2, 1/2, 1/2): `rings` rings of `segments`
/// vertices between the poles.
std::map<std::string, MeshData> lat_long_sphere(const int rings, const int segments)
{
    const double pi = 3.14159265358979323846;
    MeshData s;
    const int n = 2 + rings * segments;
    s.V.resize(n, 3);
    s.V.row(0) << 0.5, 0.5, 1.0;
    s.V.row(n - 1) << 0.5, 0.5, 0.0;
    for (int r = 0; r < rings; ++r) {
        const double theta = pi * (r + 1) / (rings + 1);
        for (int k = 0; k < segments; ++k) {
            const double phi = 2 * pi * k / segments;
            s.V.row(1 + r * segments + k) << 0.5 + 0.5 * std::sin(theta) * std::cos(phi),
                0.5 + 0.5 * std::sin(theta) * std::sin(phi), 0.5 + 0.5 * std::cos(theta);
        }
    }
    std::vector<std::array<int, 3>> tris;
    const auto at = [&](int r, int k) { return 1 + r * segments + (k % segments); };
    for (int k = 0; k < segments; ++k) tris.push_back({{0, at(0, k), at(0, k + 1)}});
    for (int r = 0; r + 1 < rings; ++r) {
        for (int k = 0; k < segments; ++k) {
            tris.push_back({{at(r, k), at(r + 1, k), at(r + 1, k + 1)}});
            tris.push_back({{at(r, k), at(r + 1, k + 1), at(r, k + 1)}});
        }
    }
    for (int k = 0; k < segments; ++k) {
        tris.push_back({{n - 1, at(rings - 1, k + 1), at(rings - 1, k)}});
    }
    auto& F = s.cells[CellType::Triangle].connectivity;
    F.resize(Eigen::Index(tris.size()), 3);
    for (size_t f = 0; f < tris.size(); ++f) {
        for (int k = 0; k < 3; ++k) F(Eigen::Index(f), k) = tris[f][k];
    }
    return {{"surface", s}};
}

/// The embed's narrowest face, in double-double from the positions with their low parts: its
/// height over its longest edge, relative to the mean edge; and how many faces have no area once
/// rounded to doubles.
std::pair<double, size_t> narrowest_face(const history::SurfaceHistory& h)
{
    for (const auto& e : h.edits) {
        if (e.kind != history::EditKind::embed) continue;
        std::map<uint64_t, std::pair<Eigen::Vector3d, Eigen::Vector3d>> P;
        for (const auto& m : e.moves) P[m.vid] = {m.pos, m.lo};
        const size_t nf = e.v.size() / 3;
        double mean = 0;
        std::vector<std::array<Vector3dd, 3>> T(nf);
        for (size_t f = 0; f < nf; ++f) {
            for (int k = 0; k < 3; ++k) {
                const auto& [hi, lo] = P.at(e.v[3 * f + k]);
                T[f][k] = to_dd(hi, lo);
            }
            for (int k = 0; k < 3; ++k) {
                mean += to_double(Vector3dd(T[f][(k + 1) % 3] - T[f][k])).norm();
            }
        }
        mean /= double(3 * nf);
        double narrowest = std::numeric_limits<double>::infinity();
        size_t flat_in_doubles = 0;
        for (size_t f = 0; f < nf; ++f) {
            const Vector3dd n = (T[f][1] - T[f][0]).cross(T[f][2] - T[f][0]);
            dd longest(0.);
            for (int k = 0; k < 3; ++k) {
                const Vector3dd d = T[f][(k + 1) % 3] - T[f][k];
                longest = wmtk::max(longest, sqrt(d.dot(d)));
            }
            const double height = (sqrt(n.dot(n)) / longest).to_double();
            narrowest = std::min(narrowest, height / mean);
            const Eigen::Vector3d a = to_double(T[f][0]), b = to_double(T[f][1]),
                                  c = to_double(T[f][2]);
            flat_in_doubles += (b - a).cross(c - a).squaredNorm() == 0;
        }
        return {narrowest, flat_in_doubles};
    }
    return {std::numeric_limits<double>::quiet_NaN(), 0};
}

struct Row
{
    size_t points = 0, off = 0;
    double worst = 0;
    double narrowest = 0;
    size_t flat = 0;
    double build_s = 0, map_s = 0;
    size_t history_bytes = 0;
};

Row round_trip(const std::map<std::string, MeshData>& meshes, const bool lattice_jitter)
{
    nlohmann::json options = {
        {"eps_rel", 1e-3},
        {"length_rel", 0.05},
        {"simplify", false},
        {"preserve_topology", true},
        {"check_surface_folds", true},
        {"filter", "tracked"},
        {"num_threads", 1},
        {"write_vtu", false},
        {"lattice_jitter", lattice_jitter},
        {"history_output", "recorded"}};
    options["input"] = {"surface"};
    if (meshes.count("edges")) options["input"].push_back("edges");
    const auto [outputs, report] = tetwild::tetwild(options, meshes);
    const Eigen::MatrixXd& V = outputs.at("mesh").V;
    const auto& bytes = report.at("history").get_binary();
    Row out;
    out.history_bytes = bytes.size();
    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    const auto history = history::SurfaceHistory::from_bytes(bytes);
    std::tie(out.narrowest, out.flat) = narrowest_face(history);
    const Tracking tracking(history);
    const auto t1 = clock::now();
    std::vector<OutputPoint> pts;
    const int n = 9;
    for (const auto& t : tracking.output_triangles()) {
        for (int i = 1; i < n; ++i) {
            for (int j = 1; j < n - i; ++j) {
                pts.push_back({tracking::kNoId, t, Eigen::Vector3d(i, j, n - i - j) / n});
            }
        }
    }
    const auto position = [&V](const OutputPoint& p) {
        Eigen::Vector3d x = Eigen::Vector3d::Zero();
        for (int k = 0; k < 3; ++k) x += p.bary[k] * V.row(Eigen::Index(p.vertices[k])).transpose();
        return x;
    };
    tracking::MapWarnings w_in, w_out;
    const std::vector<OutputPoint> back =
        tracking.to_output(tracking.to_input(pts, &w_in), &w_out);
    if (std::getenv("PRECISION_TABLE_VERBOSE") != nullptr) {
        std::printf(
            "  warnings to input %s, back %s\n",
            tracking::warnings_report(w_in).dump().c_str(),
            tracking::warnings_report(w_out).dump().c_str());
    }
    const auto t2 = clock::now();
    const double diagonal = (V.colwise().maxCoeff() - V.colwise().minCoeff()).norm();
    out.points = pts.size();
    const bool verbose = std::getenv("PRECISION_TABLE_VERBOSE") != nullptr;
    const char* threshold_text = std::getenv("PRECISION_TABLE_THRESHOLD");
    const double threshold = threshold_text ? std::atof(threshold_text) : 1e-6;
    for (size_t i = 0; i < pts.size(); ++i) {
        const double d = back[i].vertices[0] == tracking::kNoId
                             ? 1.
                             : (position(back[i]) - position(pts[i])).norm() / diagonal;
        out.off += d > 1e-6;
        if (verbose && d > threshold) {
            std::printf("  off: point %zu by %.3g of the diagonal\n", i, d);
        }
        out.worst = std::max(out.worst, d);
    }
    out.build_s = std::chrono::duration<double>(t1 - t0).count();
    out.map_s = std::chrono::duration<double>(t2 - t1).count();
    return out;
}

} // namespace

TEST_CASE("tetwild-precision-table", "[.precision-table]")
{
    struct Case
    {
        std::string name;
        std::map<std::string, MeshData> meshes;
        bool jitter;
    };
    const std::vector<Case> cases = {
        {"unit cube", grid_cube(1, 0., false), true},
        {"unit cube, no jitter", grid_cube(1, 0., false), false},
        {"lat-long sphere", lat_long_sphere(16, 32), true},
        {"lat-long sphere, no jitter", lat_long_sphere(16, 32), false},
        {"cube 1e-15 noise, 4x4", grid_cube(4, 1e-15, false), true},
        {"cube 1e-15 noise, 8x8", grid_cube(8, 1e-15, false), true},
        {"cube 1e-15 noise, 8x8, edges as curve", grid_cube(8, 1e-15, true), true},
    };
    std::printf(
        "%-40s %8s %6s %10s %9s %9s %12s %10s %6s\n",
        "input",
        "points",
        "off",
        "worst",
        "build s",
        "map s",
        "history B",
        "narrowest",
        "flat");
    const char* only = std::getenv("PRECISION_TABLE_ONLY");
    for (size_t k = 0; k < cases.size(); ++k) {
        if (only && std::atoi(only) != int(k)) continue;
        const Case& c = cases[k];
        const Row r = round_trip(c.meshes, c.jitter);
        std::printf(
            "%-40s %8zu %6zu %10.2e %9.3f %9.3f %12zu %10.2e %6zu\n",
            c.name.c_str(),
            r.points,
            r.off,
            r.worst,
            r.build_s,
            r.map_s,
            r.history_bytes,
            r.narrowest,
            r.flat);
        std::fflush(stdout);
    }
}
