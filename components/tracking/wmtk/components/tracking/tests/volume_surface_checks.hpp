#pragma once
// Checks of surfaces mapped through a volume map (VolumeMap::surfaces_to_output): planes through a
// box, and what a mapped arrangement of them must satisfy. Shared by the tracking, tetwild and
// simwild tests.

#include <cstdio>
#include <wmtk/components/tracking/VolumeMap.hpp>
#include <wmtk/utils/Rational.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <thread>
#include <vector>

namespace volume_surface_checks {

using namespace wmtk::components::tracking;

using Q = wmtk::Rational;

/// A plane, n.x = c, n axis-aligned: axis and value.
struct Plane
{
    int axis;
    double value;
};

/// The exact point of a vertex (VolumePoint::exact, else position and further terms).
std::array<Q, 3> exact_point(const VolumePoint& p)
{
    if (p.exact) return *p.exact;
    std::array<Q, 3> x = {{Q(p.position[0]), Q(p.position[1]), Q(p.position[2])}};
    for (const auto& t : p.tail) {
        for (int d = 0; d < 3; ++d) x[d] = x[d] + Q(t[d]);
    }
    return x;
}

/// An exact point as doubles and further terms (VolumePoint::tail), up to 8 of them.
VolumePoint volume_point_of(std::array<Q, 3> r)
{
    VolumePoint p;
    for (int k = 0; k <= 8; ++k) {
        const Eigen::Vector3d t(r[0].to_double(), r[1].to_double(), r[2].to_double());
        if (k == 0)
            p.position = t;
        else if ((t.array() == 0.0).all())
            break;
        else
            p.tail.push_back(t);
        for (int d = 0; d < 3; ++d) r[d] = r[d] - Q(t[d]);
    }
    return p;
}

/// Planes through a box [lo, hi]^3: each a rectangle, triangulated. `conforming`: the planes cut
/// one another along their lines, which their triangles share (and the triple points), so the
/// arrangement is one complex; else each sheet stands alone.
VolumeSurfaceMesh planes_in_box(
    const std::vector<Plane>& planes,
    const double lo,
    const double hi,
    const bool conforming)
{
    VolumeSurfaceMesh s;
    std::map<std::array<double, 3>, uint32_t> ids;
    const auto vertex = [&](const Eigen::Vector3d& x, const uint32_t sheet) {
        std::array<double, 3> k = {{x[0], x[1], x[2]}};
        if (!conforming) k[0] += 1e3 * (sheet + 1); // a key of its own per sheet
        const auto [it, fresh] = ids.emplace(k, uint32_t(s.vertices.size()));
        if (fresh) {
            VolumePoint p;
            p.position = x;
            s.vertices.push_back(p);
        }
        return it->second;
    };
    for (uint32_t i = 0; i < planes.size(); ++i) {
        const int a = planes[i].axis, u = (a + 1) % 3, v = (a + 2) % 3;
        // the cuts along u and v: the box's sides, and the other planes' values
        std::vector<double> cu = {lo, hi}, cv = {lo, hi};
        if (conforming) {
            for (const Plane& p : planes) {
                if (p.axis == u) cu.push_back(p.value);
                if (p.axis == v) cv.push_back(p.value);
            }
        }
        std::sort(cu.begin(), cu.end());
        std::sort(cv.begin(), cv.end());
        cu.erase(std::unique(cu.begin(), cu.end()), cu.end());
        cv.erase(std::unique(cv.begin(), cv.end()), cv.end());
        for (size_t x = 0; x + 1 < cu.size(); ++x) {
            for (size_t y = 0; y + 1 < cv.size(); ++y) {
                std::array<uint32_t, 4> c;
                for (int k = 0; k < 4; ++k) {
                    Eigen::Vector3d p;
                    p[a] = planes[i].value;
                    p[u] = cu[x + (k == 1 || k == 2)];
                    p[v] = cv[y + (k >= 2)];
                    c[k] = vertex(p, i);
                }
                s.triangles.push_back({{{c[0], c[1], c[2]}}, i, VolumePoint::kAnyRegion});
                s.triangles.push_back({{{c[0], c[2], c[3]}}, i, VolumePoint::kAnyRegion});
            }
        }
    }
    return s;
}

Q tri_area2(const std::array<std::array<Q, 3>, 3>& t, const int axis)
{
    // twice the area of the triangle projected along `axis`, signed
    const int u = (axis + 1) % 3, v = (axis + 2) % 3;
    return (t[1][u] - t[0][u]) * (t[2][v] - t[0][v]) - (t[1][v] - t[0][v]) * (t[2][u] - t[0][u]);
}

struct SurfaceCheck
{
    size_t non_manifold = 0, open_inside = 0, t_junctions = 0, seam_edges = 0, bad_seam = 0;
    double vertex_off_plane = 0, centroid_off_plane = 0, point_map_gap = 0;
    size_t wrong_way = 0;
    double area_error = 0;
};

/// The options of a map that judges surfaces: points certified to 2^-60 of the diagonal (the
/// default, 2^-50, lets a point mapped back sit that far, times the tet's conditioning, from
/// where it came from: too loose a judge of exact images).
inline VolumeMapOptions judge_options()
{
    VolumeMapOptions o;
    o.source_accuracy = 0x1p-60;
    return o;
}

inline std::vector<VolumePoint>
map_points_parallel(const VolumeMap& map, const std::vector<VolumePoint>& pts, const bool to_output)
{
    const size_t n = pts.size();
    const size_t nt =
        n >= 2000 ? std::min<size_t>(4, std::max<size_t>(1, std::thread::hardware_concurrency()))
                  : 1;
    if (nt <= 1) return to_output ? map.to_output(pts) : map.to_input(pts);
    std::vector<VolumePoint> out(n);
    std::vector<std::thread> threads;
    threads.reserve(nt);
    for (size_t t = 0; t < nt; ++t) {
        const size_t b = (n * t) / nt;
        const size_t e = (n * (t + 1)) / nt;
        threads.emplace_back([&, b, e] {
            std::vector<VolumePoint> slice(pts.begin() + b, pts.begin() + e);
            auto res = to_output ? map.to_output(slice) : map.to_input(slice);
            for (size_t i = 0; i < res.size(); ++i) out[b + i] = std::move(res[i]);
        });
    }
    for (auto& th : threads) th.join();
    return out;
}

/// The checks of one mapped surface `out` of `in` (planes `planes` in [lo, hi]^3).
SurfaceCheck check_surface(
    const VolumeMap& map,
    const VolumeSurfaceMesh& in,
    const VolumeSurfaceMesh& out,
    const std::vector<Plane>& planes,
    const double lo,
    const double hi)
{
    SurfaceCheck c;
    // topology: per sheet, every edge on one or two triangles, one only on the box's sides
    std::map<std::pair<uint32_t, uint32_t>, std::map<uint32_t, int>> edges;
    for (const auto& t : out.triangles) {
        for (int k = 0; k < 3; ++k) {
            uint32_t a = t.v[k], b = t.v[(k + 1) % 3];
            if (a > b) std::swap(a, b);
            ++edges[{a, b}][t.sheet];
        }
    }
    // the output's vertices mapped back by the point map: where they came from
    std::vector<VolumePoint> back = map_points_parallel(map, out.vertices, false);
    const auto on_box = [&](const Eigen::Vector3d& x) {
        for (int d = 0; d < 3; ++d) {
            if (std::abs(x[d] - lo) < 1e-9 || std::abs(x[d] - hi) < 1e-9) return true;
        }
        return false;
    };
    for (const auto& [e, per] : edges) {
        for (const auto& [sheet, n] : per) {
            if (n > 2) ++c.non_manifold;
            if (n == 1 && !(on_box(back[e.first].position) && on_box(back[e.second].position))) {
                if (c.open_inside < 6) {
                    WARN(
                        "OPEN " << e.first << " " << out.vertices[e.first].position.transpose()
                                << " back " << back[e.first].position.transpose() << " -- "
                                << e.second << " " << out.vertices[e.second].position.transpose()
                                << " back " << back[e.second].position.transpose());
                }
                ++c.open_inside;
            }
        }
        if (per.size() > 1) {
            ++c.seam_edges;
            for (const auto& [sheet, n] : per)
                c.bad_seam +=
                    n != 2 && !(on_box(back[e.first].position) && on_box(back[e.second].position));
        }
    }
    // no vertex inside an edge, exactly
    std::vector<std::array<Q, 3>> X;
    for (const auto& p : out.vertices) X.push_back(exact_point(p));
    {
        Eigen::Vector3d vlo = Eigen::Vector3d::Constant(lo), vhi = Eigen::Vector3d::Constant(hi);
        if (!out.vertices.empty()) {
            vlo = vhi = out.vertices[0].position;
            for (const auto& p : out.vertices) {
                vlo = vlo.cwiseMin(p.position);
                vhi = vhi.cwiseMax(p.position);
            }
        }
        const double div =
            std::clamp(std::cbrt(double(std::max<size_t>(out.vertices.size(), 1))), 16.0, 128.0);
        const double cell = std::max((vhi - vlo).maxCoeff() / div, 1e-12);
        std::map<std::array<int64_t, 3>, std::vector<uint32_t>> grid;
        const auto key = [&](const Eigen::Vector3d& x) {
            return std::array<int64_t, 3>{
                {int64_t(std::floor(x[0] / cell)),
                 int64_t(std::floor(x[1] / cell)),
                 int64_t(std::floor(x[2] / cell))}};
        };
        for (uint32_t v = 0; v < out.vertices.size(); ++v)
            grid[key(out.vertices[v].position)].push_back(v);
        for (const auto& [e, per] : edges) {
            const Eigen::Vector3d pa = out.vertices[e.first].position,
                                  pb = out.vertices[e.second].position;
            const auto ka = key(pa.cwiseMin(pb) - Eigen::Vector3d::Constant(1e-9));
            const auto kb = key(pa.cwiseMax(pb) + Eigen::Vector3d::Constant(1e-9));
            const double ncells =
                double(kb[0] - ka[0] + 1) * double(kb[1] - ka[1] + 1) * double(kb[2] - ka[2] + 1);
            std::vector<const std::vector<uint32_t>*> buckets;
            if (ncells <= 64.0) {
                for (int64_t x = ka[0]; x <= kb[0]; ++x) {
                    for (int64_t y = ka[1]; y <= kb[1]; ++y) {
                        for (int64_t z = ka[2]; z <= kb[2]; ++z) {
                            const auto it = grid.find({{x, y, z}});
                            if (it != grid.end()) buckets.push_back(&it->second);
                        }
                    }
                }
            } else {
                const Eigen::Vector3d dab = pb - pa;
                const int64_t nsteps = std::max<int64_t>(
                    1,
                    std::min<int64_t>(256, int64_t(std::ceil(dab.cwiseAbs().maxCoeff() / cell))));
                std::set<std::array<int64_t, 3>> seen;
                for (int64_t s = 0; s <= nsteps; ++s) {
                    const double t0 = double(s) / double(nsteps);
                    const double t1 = double(std::min(s + 1, nsteps)) / double(nsteps);
                    const Eigen::Vector3d p0 = pa + t0 * dab, p1 = pa + t1 * dab;
                    const auto sa = key(p0.cwiseMin(p1) - Eigen::Vector3d::Constant(1e-9));
                    const auto sb = key(p0.cwiseMax(p1) + Eigen::Vector3d::Constant(1e-9));
                    for (int64_t x = sa[0]; x <= sb[0]; ++x) {
                        for (int64_t y = sa[1]; y <= sb[1]; ++y) {
                            for (int64_t z = sa[2]; z <= sb[2]; ++z) {
                                const std::array<int64_t, 3> ck = {{x, y, z}};
                                if (!seen.insert(ck).second) continue;
                                const auto it = grid.find(ck);
                                if (it != grid.end()) buckets.push_back(&it->second);
                            }
                        }
                    }
                }
            }
            for (const auto* bucket : buckets) {
                for (const uint32_t w : *bucket) {
                    if (w == e.first || w == e.second) continue;
                    // outside the edge's box (padded past the doubles' rounding): not on it
                    const Eigen::Vector3d& pw = out.vertices[w].position;
                    if ((pw.array() < pa.cwiseMin(pb).array() - 1e-9).any() ||
                        (pw.array() > pa.cwiseMax(pb).array() + 1e-9).any()) {
                        continue;
                    }
                    const Eigen::Vector3d dab = pb - pa, daw = pw - pa;
                    const double abn = dab.norm(), awn = daw.norm();
                    const double M = std::max(
                        {pa.cwiseAbs().maxCoeff(),
                         pb.cwiseAbs().maxCoeff(),
                         pw.cwiseAbs().maxCoeff()});
                    const double cerr = 32 * std::numeric_limits<double>::epsilon() *
                                            (abn * awn + M * (abn + awn)) +
                                        1e-290;
                    if (dab.cross(daw).cwiseAbs().maxCoeff() > cerr) continue;
                    const auto& A = X[e.first];
                    const auto& B = X[e.second];
                    const auto& W = X[w];
                    std::array<Q, 3> ab, aw;
                    for (int d = 0; d < 3; ++d) {
                        ab[d] = B[d] - A[d];
                        aw[d] = W[d] - A[d];
                    }
                    if ((ab[1] * aw[2] - ab[2] * aw[1]).get_sign() ||
                        (ab[2] * aw[0] - ab[0] * aw[2]).get_sign() ||
                        (ab[0] * aw[1] - ab[1] * aw[0]).get_sign()) {
                        continue;
                    }
                    const Q dot = ab[0] * aw[0] + ab[1] * aw[1] + ab[2] * aw[2];
                    const Q len = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
                    if (dot.get_sign() > 0 && dot < len) {
                        if (c.t_junctions < 4) {
                            int deg_w = 0, deg_e = 0;
                            for (const auto& t : out.triangles) {
                                deg_w += t.v[0] == w || t.v[1] == w || t.v[2] == w;
                            }
                            for (const auto& [ee, pp] : edges) {
                                if (ee.first == w || ee.second == w) ++deg_e;
                            }
                            WARN(
                                "TJ vertex " << w << " at " << out.vertices[w].position.transpose()
                                             << " tail " << out.vertices[w].tail.size() << " (tris "
                                             << deg_w << ", edges " << deg_e << ") on edge "
                                             << e.first << "-" << e.second << " " << pa.transpose()
                                             << " | " << pb.transpose() << " edge tris "
                                             << per.begin()->second);
                        }
                        ++c.t_junctions;
                    }
                }
            }
        }
    }
    // corners and centroids back on their planes, the point map there and back agreeing
    {
        // a vertex on several sheets (a seam) is on each of their planes: the nearest counts
        std::vector<double> best(out.vertices.size(), std::numeric_limits<double>::infinity());
        for (const auto& t : out.triangles) {
            const Plane& p = planes[t.sheet];
            for (const uint32_t v : t.v)
                best[v] = std::min(best[v], std::abs(back[v].position[p.axis] - p.value));
        }
        for (const double b : best) {
            if (std::isfinite(b)) c.vertex_off_plane = std::max(c.vertex_off_plane, b);
        }
    }
    {
        const auto again = map_points_parallel(map, back, true);
        for (size_t v = 0; v < out.vertices.size(); ++v) {
            c.point_map_gap =
                std::max(c.point_map_gap, (again[v].position - out.vertices[v].position).norm());
        }
    }
    std::vector<VolumePoint> cent;
    for (const auto& t : out.triangles) {
        // the exact centroid of the exact corners, as doubles and further terms: a sliver's
        // centroid from its corners' doubles alone can be outside it
        std::array<Q, 3> x = {{Q(0.), Q(0.), Q(0.)}};
        for (const uint32_t v : t.v) {
            const auto e = exact_point(out.vertices[v]);
            for (int d = 0; d < 3; ++d) x[d] = x[d] + e[d];
        }
        for (int d = 0; d < 3; ++d) x[d] = x[d] / Q(3.);
        cent.push_back(volume_point_of(x));
    }
    const auto cb = map_points_parallel(map, cent, false);
    for (size_t i = 0; i < out.triangles.size(); ++i) {
        const Plane& p = planes[out.triangles[i].sheet];
        c.centroid_off_plane =
            std::max(c.centroid_off_plane, std::abs(cb[i].position[p.axis] - p.value));
    }
    // the triangles mapped back tile each input plane once, the same way round
    std::vector<Q> area_in(planes.size(), Q(0.)), area_back(planes.size(), Q(0.));
    std::vector<int> way(planes.size(), 0);
    for (const auto& t : in.triangles) {
        std::array<std::array<Q, 3>, 3> x;
        for (int k = 0; k < 3; ++k) x[k] = exact_point(in.vertices[t.v[k]]);
        const Q a = tri_area2(x, planes[t.sheet].axis);
        area_in[t.sheet] = area_in[t.sheet] + a;
        way[t.sheet] = a.get_sign();
    }
    for (const auto& t : out.triangles) {
        std::array<std::array<Q, 3>, 3> x;
        for (int k = 0; k < 3; ++k) x[k] = exact_point(back[t.v[k]]);
        const Q a = tri_area2(x, planes[t.sheet].axis);
        // a triangle whose image is nearly degenerate may round to no area: only a turn counts
        if (a.get_sign() * way[t.sheet] < 0 && std::abs(a.to_double()) > 1e-12) ++c.wrong_way;
        area_back[t.sheet] = area_back[t.sheet] + a;
    }
    for (size_t i = 0; i < planes.size(); ++i) {
        c.area_error = std::max(c.area_error, std::abs((area_back[i] - area_in[i]).to_double()));
    }
    return c;
}

void require_clean(const SurfaceCheck& c, const VolumeSurfaceStats& st)
{
    CAPTURE(
        st.vertices_out,
        st.triangles_out,
        st.polygons_out,
        st.ops_touched,
        st.inserted_on_edges);
    char off[160];
    std::snprintf(
        off,
        sizeof off,
        "vertex %.3g centroid %.3g gap %.3g area %.3g",
        c.vertex_off_plane,
        c.centroid_off_plane,
        c.point_map_gap,
        c.area_error);
    CAPTURE(std::string(off));
    CHECK(st.ops_failed == 0);
    CHECK(st.skipped_flat_ops == 0);
    CHECK(st.inconsistent_vertices == 0);
    CHECK(st.stage0_unresolved == 0);
    CHECK(c.non_manifold == 0);
    CHECK(c.open_inside == 0);
    CHECK(c.t_junctions == 0);
    CHECK(c.bad_seam == 0);
    CHECK(c.vertex_off_plane < 1e-14);
    CHECK(c.centroid_off_plane < 1e-14);
    CHECK(c.point_map_gap < 1e-14);
    CHECK(c.wrong_way == 0);
    CHECK(c.area_error < 1e-12);
}

/// The surface mapped there and back lies on its input planes.
double round_trip_off(const VolumeSurfaceMesh& back, const std::vector<Plane>& planes)
{
    double worst = 0;
    for (const auto& t : back.triangles) {
        for (const uint32_t v : t.v) {
            const Plane& p = planes[t.sheet];
            worst = std::max(worst, std::abs(back.vertices[v].position[p.axis] - p.value));
        }
    }
    return worst;
}


} // namespace volume_surface_checks
