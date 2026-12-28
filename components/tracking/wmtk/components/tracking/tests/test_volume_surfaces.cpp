// Surfaces through volume maps (VolumeMap::surfaces_to_output / surfaces_to_input): planes and
// arrangements of planes cut by the random operations of test_volume_ops.cpp's scenes. Every
// output triangle must be the exact image of a piece of the input: its corners and its centroid
// go back, by the point map, onto the plane they came from; the pieces of a sheet tile its input
// once, the same way round; the sheets are watertight, no corner inside another triangle's edge;
// and mapping the output back returns the input planes.

#include <string>

#ifdef NDEBUG
const std::string release_only = "";
#else
const std::string release_only = "[.]";
#endif

#include "volume_scene.hpp"
#include "volume_surface_checks.hpp"

#include <wmtk/components/tracking/VolumeMap.hpp>
#include <wmtk/components/tracking/volume_app.hpp>
#include <wmtk/utils/Rational.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
#include <thread>
#include <unordered_map>
#include <vector>

using namespace volume_surface_checks;


TEST_CASE("volume-surfaces-plane-one-op", "[volume_surfaces]")
{
    // A short run on a small grid, a plane through it: its pieces are the exact images.
    Scene sc = Scene::grid(3, 1, 3);
    sc.start();
    const auto done = random_run(sc, 3, 60);
    REQUIRE(done[0] + done[1] + done[2] > 0);
    const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());
    for (const Plane& p : {Plane{2, 0.75}, Plane{0, 1.5}, Plane{1, 1.25}}) {
        const std::vector<Plane> planes = {p};
        const auto in = planes_in_box(planes, 0, 3, false);
        VolumeSurfaceStats st;
        const auto out = map.surfaces_to_output(in, &st);
        CAPTURE(p.axis, p.value);
        require_clean(check_surface(map, in, out, planes, 0, 3), st);
        VolumeSurfaceStats sb;
        const auto back = map.surfaces_to_input(out, &sb);
        const auto vback = map.to_input(out.vertices);
        double v_worst = 0;
        for (const auto& t : out.triangles) {
            for (const uint32_t v : t.v) {
                v_worst = std::max(
                    v_worst,
                    std::abs(vback[v].position[planes[t.sheet].axis] - planes[t.sheet].value));
            }
        }
        CAPTURE(sb.ops_failed, sb.inconsistent_vertices, sb.ops_touched, v_worst);
        CHECK(round_trip_off(back, planes) < 1e-13);
    }
}

TEST_CASE("volume-surfaces-random-ops", "[volume_surfaces]" + release_only)
{
    // Random operations (collapses with chords, 4-4 swaps, moves) on a grid cut by z = 2, one
    // region and two; one plane and three orthogonal planes as one conforming arrangement
    // (shared seam edges and triple point). Kept compact for CI; see [.slow] for the full sweep.
    for (const bool one_region : {false, true}) {
        const uint32_t seed = 1u;
        Scene sc = Scene::grid(4, 2, seed);
        sc.one_region = one_region;
        sc.start();
        random_run(sc, seed, 120);
        const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());
        const std::vector<std::pair<std::vector<Plane>, bool>> cases = {
            {{{2, 2.375}}, false},
            {{{0, 1.625}, {1, 2.125}, {2, 1.875}}, true},
        };
        for (const auto& [planes, conforming] : cases) {
            CAPTURE(one_region, seed, planes.size(), conforming);
            const auto in = planes_in_box(planes, 0, 4, conforming);
            VolumeSurfaceStats st;
            const auto out = map.surfaces_to_output(in, &st, true);
            const auto c = check_surface(map, in, out, planes, 0, 4);
            require_clean(c, st);
            if (conforming) CHECK(c.seam_edges > 0);
            // Bit-length capping still rounds (nearly) every vertex it means to: the guard
            // against intersections refuses few, and those are rounded more finely instead.
            CAPTURE(st.capping_candidates, st.capping_rounded, st.capping_refused_meeting);
            CHECK(st.capping_rounded * 10 >= st.capping_candidates * 9);
            VolumeSurfaceStats sb;
            const auto back = map.surfaces_to_input(out, &sb);
            CHECK(sb.ops_failed == 0);
            CHECK(sb.inconsistent_vertices == 0);
            CHECK(sb.triangulate_degenerate == 0);
            CHECK(sb.triangulate_fan_fallback == 0);
            CHECK(round_trip_off(back, planes) < 1e-13);
        }
    }
}

TEST_CASE("volume-surfaces-random-ops-slow", "[.slow]")
{
    // Full sweep: two regions modes, two seeds, 400 random ops, 1-plane and 3-plane
    // non-conforming and conforming arrangements.
    for (const bool one_region : {false, true}) {
        for (const uint32_t seed : {1u, 2u}) {
            Scene sc = Scene::grid(4, 2, seed);
            sc.one_region = one_region;
            sc.start();
            random_run(sc, seed, 400);
            const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());
            const std::vector<std::vector<Plane>> cases = {
                {{2, 2.375}},
                {{0, 1.625}, {1, 2.125}, {2, 1.875}},
            };
            for (const auto& planes : cases) {
                for (const bool conforming : {false, true}) {
                    if (planes.size() == 1 && conforming) continue;
                    CAPTURE(one_region, seed, planes.size(), conforming);
                    const auto in = planes_in_box(planes, 0, 4, conforming);
                    VolumeSurfaceStats st;
                    const auto out = map.surfaces_to_output(in, &st, true);
                    const auto c = check_surface(map, in, out, planes, 0, 4);
                    require_clean(c, st);
                    if (conforming) CHECK(c.seam_edges > 0);
                    VolumeSurfaceStats sb;
                    const auto back = map.surfaces_to_input(out, &sb, true);
                    CHECK(sb.ops_failed == 0);
                    CHECK(sb.warnings() == 0);
                    CHECK(round_trip_off(back, planes) < 1e-13);
                }
            }
        }
    }
}

TEST_CASE("volume-surfaces-random-one", "[.volume-surfaces-one]")
{
    // For diagnosis: one case of volume-surfaces-random-ops (env: VS_SEED, VS_ONE_REGION, VS_OPS).
    const uint32_t seed = std::getenv("VS_SEED") ? uint32_t(std::atoi(std::getenv("VS_SEED"))) : 1u;
    const bool one_region = std::getenv("VS_ONE_REGION") != nullptr;
    const int ops = std::getenv("VS_OPS") ? std::atoi(std::getenv("VS_OPS")) : 600;
    Scene sc = Scene::grid(4, 2, seed);
    sc.one_region = one_region;
    sc.start();
    random_run(sc, seed, ops);
    const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());
    const std::vector<Plane> planes = {{2, 2.375}};
    const auto in = planes_in_box(planes, 0, 4, false);
    VolumeSurfaceStats st;
    const auto out = map.surfaces_to_output(in, &st);
    WARN(
        "map seconds " << st.seconds << " polygons " << st.polygons_out << " vertices "
                       << st.vertices_out);
    if (const char* dump = std::getenv("VS_DUMP")) {
        std::ofstream f(dump);
        f.precision(17);
        for (const auto& p : out.vertices) {
            f << "v " << p.position[0] << " " << p.position[1] << " " << p.position[2];
            for (const auto& t : p.tail) f << " " << t[0] << " " << t[1] << " " << t[2];
            f << "\n";
        }
        for (const auto& t : out.triangles)
            f << "f " << t.v[0] << " " << t.v[1] << " " << t.v[2] << " " << t.sheet << " -1\n";
    }
    require_clean(check_surface(map, in, out, planes, 0, 4), st);
}

namespace {

using Q3 = std::array<Q, 3>;

int orient3_q(const Q3& a, const Q3& b, const Q3& c, const Q3& d)
{
    Q ab[3], ac[3], ad[3];
    for (int k = 0; k < 3; ++k) {
        ab[k] = b[k] - a[k];
        ac[k] = c[k] - a[k];
        ad[k] = d[k] - a[k];
    }
    const Q det = ab[0] * (ac[1] * ad[2] - ac[2] * ad[1]) -
                  ab[1] * (ac[0] * ad[2] - ac[2] * ad[0]) + ab[2] * (ac[0] * ad[1] - ac[1] * ad[0]);
    return det.get_sign();
}

int orient2_q(const Q3& a, const Q3& b, const Q3& c, const int u, const int v)
{
    return ((b[u] - a[u]) * (c[v] - a[v]) - (b[v] - a[v]) * (c[u] - a[u])).get_sign();
}

bool point_in_seg2_q(const Q3& p, const Q3& a, const Q3& b, const int u, const int v)
{
    if (orient2_q(a, b, p, u, v) != 0) return false;
    const Q du = (p[u] - a[u]) * (p[u] - b[u]);
    const Q dv = (p[v] - a[v]) * (p[v] - b[v]);
    return du.get_sign() <= 0 && dv.get_sign() <= 0;
}

bool point_in_tri2_q(const Q3& p, const Q3& a, const Q3& b, const Q3& c, const int u, const int v)
{
    const int s0 = orient2_q(a, b, p, u, v);
    const int s1 = orient2_q(b, c, p, u, v);
    const int s2 = orient2_q(c, a, p, u, v);
    const bool has_neg = (s0 < 0) || (s1 < 0) || (s2 < 0);
    const bool has_pos = (s0 > 0) || (s1 > 0) || (s2 > 0);
    return !(has_neg && has_pos);
}

bool seg_meet2_nonshared_q(
    const Q3& a0,
    const Q3& a1,
    const uint32_t ia0,
    const uint32_t ia1,
    const Q3& b0,
    const Q3& b1,
    const uint32_t ib0,
    const uint32_t ib1,
    const int u,
    const int v)
{
    if ((ia0 == ib0 && ia1 == ib1) || (ia0 == ib1 && ia1 == ib0)) return false;
    if (ia0 == ib0 || ia0 == ib1 || ia1 == ib0 || ia1 == ib1) {
        const Q3& p_other_a = (ia0 == ib0 || ia0 == ib1) ? a1 : a0;
        const Q3& p_other_b = (ib0 == ia0 || ib0 == ia1) ? b1 : b0;
        if (orient2_q(a0, a1, p_other_b, u, v) != 0) return false;
        return point_in_seg2_q(p_other_a, b0, b1, u, v) || point_in_seg2_q(p_other_b, a0, a1, u, v);
    }
    const int d1 = orient2_q(a0, a1, b0, u, v);
    const int d2 = orient2_q(a0, a1, b1, u, v);
    const int d3 = orient2_q(b0, b1, a0, u, v);
    const int d4 = orient2_q(b0, b1, a1, u, v);
    if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) {
        return true;
    }
    return (d1 == 0 && point_in_seg2_q(b0, a0, a1, u, v)) ||
           (d2 == 0 && point_in_seg2_q(b1, a0, a1, u, v)) ||
           (d3 == 0 && point_in_seg2_q(a0, b0, b1, u, v)) ||
           (d4 == 0 && point_in_seg2_q(a1, b0, b1, u, v));
}

int proj_axis_q(const Q3& a, const Q3& b, const Q3& c)
{
    Q ab[3], ac[3];
    for (int k = 0; k < 3; ++k) {
        ab[k] = b[k] - a[k];
        ac[k] = c[k] - a[k];
    }
    const Q nx = ab[1] * ac[2] - ab[2] * ac[1];
    const Q ny = ab[2] * ac[0] - ab[0] * ac[2];
    const Q nz = ab[0] * ac[1] - ab[1] * ac[0];
    if (nx.get_sign() != 0) return 0;
    if (ny.get_sign() != 0) return 1;
    if (nz.get_sign() != 0) return 2;
    return -1;
}

size_t count_exact_intersections(const VolumeSurfaceMesh& m)
{
    const size_t nt = m.triangles.size();
    std::vector<Q3> X(m.vertices.size());
    for (size_t i = 0; i < m.vertices.size(); ++i) X[i] = exact_point(m.vertices[i]);
    std::vector<Eigen::Vector3d> lo(nt), hi(nt);
    for (size_t i = 0; i < nt; ++i) {
        const auto& tv = m.triangles[i].v;
        lo[i] = m.vertices[tv[0]]
                    .position.cwiseMin(m.vertices[tv[1]].position)
                    .cwiseMin(m.vertices[tv[2]].position)
                    .array() -
                1e-9;
        hi[i] = m.vertices[tv[0]]
                    .position.cwiseMax(m.vertices[tv[1]].position)
                    .cwiseMax(m.vertices[tv[2]].position)
                    .array() +
                1e-9;
    }

    const auto edge_pierces_tri = [&](const std::array<uint32_t, 3>& B,
                                      const std::array<int, 3>& sb,
                                      const std::array<uint32_t, 3>& A) {
        const int ax = proj_axis_q(X[A[0]], X[A[1]], X[A[2]]);
        if (ax < 0) return false;
        const int u = (ax + 1) % 3, v = (ax + 2) % 3;
        const auto in_A = [&](const uint32_t w) { return w == A[0] || w == A[1] || w == A[2]; };
        for (int e = 0; e < 3; ++e) {
            const int i0 = e, i1 = (e + 1) % 3;
            const uint32_t b0 = B[i0], b1 = B[i1];
            const bool sh0 = in_A(b0), sh1 = in_A(b1);
            if (sh0 && sh1) continue;
            if (sb[i0] == 0 && sb[i1] == 0) {
                if (!sh0 && point_in_tri2_q(X[b0], X[A[0]], X[A[1]], X[A[2]], u, v)) return true;
                if (!sh1 && point_in_tri2_q(X[b1], X[A[0]], X[A[1]], X[A[2]], u, v)) return true;
                for (int ea = 0; ea < 3; ++ea) {
                    const uint32_t a0 = A[ea], a1 = A[(ea + 1) % 3];
                    if (seg_meet2_nonshared_q(X[b0], X[b1], b0, b1, X[a0], X[a1], a0, a1, u, v)) {
                        return true;
                    }
                }
            } else if (sb[i0] == 0) {
                if (!sh0 && point_in_tri2_q(X[b0], X[A[0]], X[A[1]], X[A[2]], u, v)) return true;
            } else if (sb[i1] == 0) {
                if (!sh1 && point_in_tri2_q(X[b1], X[A[0]], X[A[1]], X[A[2]], u, v)) return true;
            } else if ((sb[i0] > 0 && sb[i1] < 0) || (sb[i0] < 0 && sb[i1] > 0)) {
                Q ab[3], ac[3], d0[3], d1[3];
                for (int k = 0; k < 3; ++k) {
                    ab[k] = X[A[1]][k] - X[A[0]][k];
                    ac[k] = X[A[2]][k] - X[A[0]][k];
                    d0[k] = X[b0][k] - X[A[0]][k];
                    d1[k] = X[b1][k] - X[A[0]][k];
                }
                const Q det0 = ab[0] * (ac[1] * d0[2] - ac[2] * d0[1]) -
                               ab[1] * (ac[0] * d0[2] - ac[2] * d0[0]) +
                               ab[2] * (ac[0] * d0[1] - ac[1] * d0[0]);
                const Q det1 = ab[0] * (ac[1] * d1[2] - ac[2] * d1[1]) -
                               ab[1] * (ac[0] * d1[2] - ac[2] * d1[0]) +
                               ab[2] * (ac[0] * d1[1] - ac[1] * d1[0]);
                const Q denom = det0 - det1;
                Q3 p;
                for (int k = 0; k < 3; ++k) {
                    p[k] = (det0 * X[b1][k] - det1 * X[b0][k]) / denom;
                }
                if (point_in_tri2_q(p, X[A[0]], X[A[1]], X[A[2]], u, v)) return true;
            }
        }
        return false;
    };

    size_t hits = 0;
    for (size_t i = 0; i < nt; ++i) {
        const auto& A = m.triangles[i].v;
        for (size_t j = i + 1; j < nt; ++j) {
            if ((hi[i].array() < lo[j].array()).any() || (hi[j].array() < lo[i].array()).any()) {
                continue;
            }
            const auto& B = m.triangles[j].v;
            int shared = 0;
            for (int a = 0; a < 3; ++a) {
                for (int b = 0; b < 3; ++b) shared += (A[a] == B[b]);
            }
            if (shared == 3) {
                ++hits;
                continue;
            }
            std::array<int, 3> sb, sa;
            int pos_b = 0, neg_b = 0, zero_nonsh_b = 0;
            for (int b = 0; b < 3; ++b) {
                const bool is_sh = (B[b] == A[0] || B[b] == A[1] || B[b] == A[2]);
                sb[b] = is_sh ? 0 : orient3_q(X[A[0]], X[A[1]], X[A[2]], X[B[b]]);
                pos_b += (sb[b] > 0);
                neg_b += (sb[b] < 0);
                zero_nonsh_b += (!is_sh && sb[b] == 0);
            }
            if ((pos_b == 0 || neg_b == 0) && zero_nonsh_b == 0) continue;

            int pos_a = 0, neg_a = 0, zero_nonsh_a = 0;
            for (int a = 0; a < 3; ++a) {
                const bool is_sh = (A[a] == B[0] || A[a] == B[1] || A[a] == B[2]);
                sa[a] = is_sh ? 0 : orient3_q(X[B[0]], X[B[1]], X[B[2]], X[A[a]]);
                pos_a += (sa[a] > 0);
                neg_a += (sa[a] < 0);
                zero_nonsh_a += (!is_sh && sa[a] == 0);
            }
            if ((pos_a == 0 || neg_a == 0) && zero_nonsh_a == 0) continue;

            if (pos_b == 0 && neg_b == 0 && pos_a == 0 && neg_a == 0) {
                const int ax = proj_axis_q(X[A[0]], X[A[1]], X[A[2]]);
                if (ax < 0) continue;
                const int u = (ax + 1) % 3, v = (ax + 2) % 3;
                bool coplanar_hit = false;
                for (int b = 0; b < 3 && !coplanar_hit; ++b) {
                    if (B[b] != A[0] && B[b] != A[1] && B[b] != A[2] &&
                        point_in_tri2_q(X[B[b]], X[A[0]], X[A[1]], X[A[2]], u, v)) {
                        coplanar_hit = true;
                    }
                }
                for (int a = 0; a < 3 && !coplanar_hit; ++a) {
                    if (A[a] != B[0] && A[a] != B[1] && A[a] != B[2] &&
                        point_in_tri2_q(X[A[a]], X[B[0]], X[B[1]], X[B[2]], u, v)) {
                        coplanar_hit = true;
                    }
                }
                for (int ea = 0; ea < 3 && !coplanar_hit; ++ea) {
                    for (int eb = 0; eb < 3 && !coplanar_hit; ++eb) {
                        if (seg_meet2_nonshared_q(
                                X[A[ea]],
                                X[A[(ea + 1) % 3]],
                                A[ea],
                                A[(ea + 1) % 3],
                                X[B[eb]],
                                X[B[(eb + 1) % 3]],
                                B[eb],
                                B[(eb + 1) % 3],
                                u,
                                v)) {
                            coplanar_hit = true;
                        }
                    }
                }
                if (coplanar_hit) ++hits;
            } else if (edge_pierces_tri(B, sb, A) || edge_pierces_tri(A, sa, B)) {
                ++hits;
            }
        }
    }
    return hits;
}

} // namespace

TEST_CASE("volume-surfaces-two-star-boundary-collapse", "[volume_surfaces]")
{
    // Regression test for two-star boundary collapses (!star_cells) where:
    // 1. A branched tracked half-sheet splits St(j) on one side of the main sheet into two j-sides,
    //    one of which contains zero tets of St(i) yet bounds tracked faces reparameterized by the
    //    two-star surface map; and
    // 2. Another half-sheet splits St(j) on the opposite side across the collapsed edge (i, j) so
    //    one i-side meets two distinct j-sides.
    const int n = 4, c = 2;
    const auto coord_idx = [](const size_t v, const int k) {
        const size_t m = 5;
        return int(k == 0 ? v / (m * m) : k == 1 ? (v / m) % m : v % m);
    };
    bool collapsed = false;
    for (uint32_t seed = 1; seed <= 16 && !collapsed; ++seed) {
        Scene sc = Scene::grid(n, c, seed);
        sc.one_region = true;
        sc.envelope = 2;
        for (const MTet& t : sc.s.T) {
            for (const MFace& f : faces_of(t)) {
                // Upper half-sheet x = 2, z >= 2: splits St(j) above z = 2 into x <= 2 and x >= 2
                if (coord_idx(f[0], 0) == c && coord_idx(f[1], 0) == c && coord_idx(f[2], 0) == c &&
                    coord_idx(f[0], 2) >= c && coord_idx(f[1], 2) >= c && coord_idx(f[2], 2) >= c) {
                    sc.tracked.insert(f);
                }
                // Lower half-sheet y = 2, z <= 2: splits St(j) below z = 2 across (i, j)
                if (coord_idx(f[0], 1) == c && coord_idx(f[1], 1) == c && coord_idx(f[2], 1) == c &&
                    coord_idx(f[0], 2) <= c && coord_idx(f[1], 2) <= c && coord_idx(f[2], 2) <= c &&
                    coord_idx(f[0], 0) >= c && coord_idx(f[1], 0) >= c && coord_idx(f[2], 0) >= c) {
                    sc.tracked.insert(f);
                }
            }
        }
        sc.start();
        const size_t vi = sc.vertex(c - 1, c, c);
        const size_t vj = sc.vertex(c, c, c);
        if (!sc.collapse(vi, vj)) continue;
        collapsed = true;

        const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());
        map.build_all();
        CHECK(map.stats().failed == 0);
        CHECK(map.stats().surface_not_kept == 0);

        const std::vector<Plane> planes = {{0, 2.25}, {1, 1.875}, {2, 2.0625}};
        const auto in = planes_in_box(planes, 0, n, true);
        VolumeSurfaceStats st, sb;
        const auto out = map.surfaces_to_output(in, &st);
        const auto chk = check_surface(map, in, out, planes, 0, n);
        require_clean(chk, st);
        CHECK(count_exact_intersections(out) == 0);

        const auto back = map.surfaces_to_input(out, &sb);
        CHECK(sb.ops_failed == 0);
        CHECK(sb.inconsistent_vertices == 0);
        CHECK(sb.warnings() == 0);
        CHECK(round_trip_off(back, planes) < 1e-13);
        CHECK(count_exact_intersections(back) == 0);
    }
    REQUIRE(collapsed);
}

TEST_CASE("volume-surfaces-sliver-emission-certification", "[volume_surfaces]" + release_only)
{
    // Regression test for output expansion certification: a sequence of collapses and near-flat
    // interior vertex moves creates extreme aspect-ratio sliver triangles where naive single-term
    // tail truncation tilts adjacent sheets across one another unless output BVH certification
    // escalates tail precision on the affected vertices.
    for (const bool one_region : {false, true}) {
        Scene sc = Scene::grid(3, 1, 7);
        sc.one_region = one_region;
        // Perturb an interior vertex near a link face before recording to exercise thin-sliver
        // stars
        const size_t v_int = sc.vertex(1, 1, 2);
        for (const MTet& t : sc.s.T) {
            if (!has(t, v_int)) continue;
            Eigen::Vector3d face_c = Eigen::Vector3d::Zero();
            for (const size_t u : t) {
                if (u != v_int) face_c += sc.s.P[u] / 3.0;
            }
            const Eigen::Vector3d old_p = sc.s.P[v_int];
            sc.s.P[v_int] = old_p * 1e-4 + face_c * (1.0 - 1e-4);
            bool all_pos = true;
            for (const MTet& q : sc.s.T) {
                if (has(q, v_int) && sc.orient(q) <= 0) all_pos = false;
            }
            if (!all_pos) sc.s.P[v_int] = old_p;
            break;
        }
        sc.start();
        random_run(sc, 7, 80);

        const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());
        const std::vector<Plane> planes = {{0, 1.375}, {1, 1.625}, {2, 1.03125}};
        const auto in = planes_in_box(planes, 0, 3, true);
        VolumeSurfaceStats st, sb;
        const auto out = map.surfaces_to_output(in, &st);
        const auto chk = check_surface(map, in, out, planes, 0, 3);
        require_clean(chk, st);
        CHECK(count_exact_intersections(out) == 0);

        const auto back = map.surfaces_to_input(out, &sb);
        CHECK(sb.ops_failed == 0);
        CHECK(sb.inconsistent_vertices == 0);
        CHECK(sb.warnings() == 0);
        CHECK(round_trip_off(back, planes) < 1e-13);
        CHECK(count_exact_intersections(back) == 0);

        // the checks of the further terms on several threads: the same output, term for term
        for (const bool forward : {true, false}) {
            CAPTURE(forward);
            const auto& one = forward ? out : back;
            const auto par = forward ? map.surfaces_to_output(in, nullptr, false, 4)
                                     : map.surfaces_to_input(out, nullptr, false, 4);
            REQUIRE(par.vertices.size() == one.vertices.size());
            REQUIRE(par.triangles.size() == one.triangles.size());
            size_t differ = 0;
            for (size_t i = 0; i < one.vertices.size(); ++i) {
                differ += par.vertices[i].position != one.vertices[i].position ||
                          par.vertices[i].tail != one.vertices[i].tail;
            }
            for (size_t i = 0; i < one.triangles.size(); ++i) {
                differ += par.triangles[i].v != one.triangles[i].v ||
                          par.triangles[i].sheet != one.triangles[i].sheet ||
                          par.triangles[i].region != one.triangles[i].region;
            }
            CHECK(differ == 0);
        }
    }
}

TEST_CASE("volume-surfaces-exact-vertices", "[volume_surfaces]")
{
    // A vertex that no sum of doubles keeps apart from another, or the right way round, is
    // written exactly (VolumePoint::exact), and the output stays the exact image. Small square
    // fans on a plane, each centre three vertices on a line: the second 2^-1074 past the first
    // (its further term), the third 2^-1100 (given exactly), thin triangles between them. An
    // operation that moves a fan puts their images closer together than any sum of doubles
    // says, as a map back of a forward map's output can, cutting near its own cuts. There and
    // back: no warnings, no two vertices on one point, no triangle flat or lost, every centre
    // still three vertices.
    Scene sc = Scene::grid(3, 1, 3);
    sc.start();
    const auto done = random_run(sc, 3, 60);
    REQUIRE(done[0] + done[1] + done[2] > 0);
    const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());
    VolumeSurfaceMesh in;
    std::vector<VolumePoint> centres;
    const auto add = [&](const double x, const double y) {
        VolumePoint p;
        p.position = Eigen::Vector3d(x, y, 0.75);
        in.vertices.push_back(p);
        return uint32_t(in.vertices.size() - 1);
    };
    Q tiny; // 2^-1100
    mpq_set_ui(tiny.value, 1, 1);
    mpq_div_2exp(tiny.value, tiny.value, 1100);
    size_t fans = 0;
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 5; ++j) {
            // small enough that no operation cuts through a fan: each is moved whole
            const double cx = 0.3 + 0.6 * i, cy = 0.3 + 0.6 * j, h = 0x1p-20;
            const uint32_t p0 = add(cx - h, cy - h), p1 = add(cx + h, cy - h);
            const uint32_t p2 = add(cx + h, cy + h), p3 = add(cx - h, cy + h);
            const uint32_t c = add(cx, cy), c2 = add(cx, cy), c3 = add(cx, cy);
            in.vertices[c2].tail.push_back(Eigen::Vector3d(0x1p-1074, 0, 0));
            in.vertices[c3].exact = std::make_shared<const wmtk::history::ExactPoint>(
                wmtk::history::ExactPoint{{Q(cx) + tiny, Q(cy), Q(0.75)}});
            for (const std::array<uint32_t, 3>& t : std::vector<std::array<uint32_t, 3>>{
                     {{p0, p1, c}},
                     {{p1, p2, c2}},
                     {{p2, p3, c2}},
                     {{p3, p0, c}},
                     {{p1, c2, c3}},
                     {{p1, c3, c}},
                     {{p3, c, c3}},
                     {{p3, c3, c2}}}) {
                in.triangles.push_back({t, 0, VolumePoint::kAnyRegion});
            }
            centres.push_back(in.vertices[c]);
            ++fans;
        }
    }
    const auto centre_images = map.to_output(centres);
    size_t moved = 0;
    for (size_t f = 0; f < fans; ++f) {
        moved += centre_images[f].position != centres[f].position;
    }
    REQUIRE(moved > 0);
    // what a surface must be: its vertices apart, its triangles not flat, none lost, each
    // centre three vertices
    const auto check = [&](const VolumeSurfaceMesh& m, const std::vector<VolumePoint>& at) {
        std::set<std::array<Q, 3>> seen;
        size_t same = 0;
        for (const auto& p : m.vertices) same += !seen.insert(exact_point(p)).second;
        CHECK(same == 0);
        size_t flat = 0;
        for (const auto& t : m.triangles) {
            const auto a = exact_point(m.vertices[t.v[0]]);
            const auto b = exact_point(m.vertices[t.v[1]]);
            const auto c = exact_point(m.vertices[t.v[2]]);
            const Q u0 = b[0] - a[0], u1 = b[1] - a[1], u2 = b[2] - a[2];
            const Q v0 = c[0] - a[0], v1 = c[1] - a[1], v2 = c[2] - a[2];
            flat += (u1 * v2 - u2 * v1).get_sign() == 0 && (u2 * v0 - u0 * v2).get_sign() == 0 &&
                    (u0 * v1 - u1 * v0).get_sign() == 0;
        }
        CHECK(flat == 0);
        CHECK(m.triangles.size() >= in.triangles.size());
        CHECK(count_exact_intersections(m) == 0);
        size_t short_centres = 0;
        for (const auto& x : at) {
            size_t near = 0;
            for (const auto& p : m.vertices) near += (p.position - x.position).norm() < 1e-12;
            short_centres += near < 3;
        }
        CHECK(short_centres == 0);
    };
    VolumeSurfaceStats st, sb;
    const auto out = map.surfaces_to_output(in, &st, false);
    CAPTURE(moved, st.ops_touched, st.exact_vertices, st.warnings());
    CHECK(st.warnings() == 0);
    CHECK(st.exact_vertices >= fans); // the third centre of each, at least
    check(out, centre_images);
    const auto back = map.surfaces_to_input(out, &sb, false);
    CAPTURE(sb.exact_vertices, sb.warnings());
    CHECK(sb.warnings() == 0);
    check(back, centres);
    // the exact points through a file
    const auto path =
        (std::filesystem::temp_directory_path() / "wmtk-volume-surfaces-exact.vsurf").string();
    write_volume_surface(out, path);
    const VolumeSurfaceMesh read = read_volume_surface(path);
    REQUIRE(read.vertices.size() == out.vertices.size());
    size_t differ = 0;
    for (size_t v = 0; v < out.vertices.size(); ++v) {
        differ += (read.vertices[v].exact != nullptr) != (out.vertices[v].exact != nullptr) ||
                  exact_point(read.vertices[v]) != exact_point(out.vertices[v]);
    }
    CHECK(differ == 0);
}

TEST_CASE("volume-surfaces-threads", "[volume_surfaces]")
{
    // Surfaces through one map from several threads at once, each also checking its further
    // terms on threads of its own: the same output as one thread alone, term for term. The map
    // starts with no operation's map built, so the threads build and share them.
    Scene sc = Scene::grid(3, 1, 3);
    sc.start();
    random_run(sc, 3, 40);
    const std::vector<Plane> planes = {{0, 1.3}, {1, 1.7}, {2, 1.1}};
    const auto in = planes_in_box(planes, 0, 3, true);
    VolumeSurfaceMesh one_out, one_back;
    {
        const VolumeMap alone(sc.surface_history(), sc.volume_history(), judge_options());
        one_out = alone.surfaces_to_output(in, nullptr, true);
        one_back = alone.surfaces_to_input(one_out, nullptr, true);
    }
    const auto same = [](const VolumeSurfaceMesh& a, const VolumeSurfaceMesh& b) {
        if (a.vertices.size() != b.vertices.size() || a.triangles.size() != b.triangles.size()) {
            return false;
        }
        for (size_t i = 0; i < a.vertices.size(); ++i) {
            if (a.vertices[i].position != b.vertices[i].position ||
                a.vertices[i].tail != b.vertices[i].tail) {
                return false;
            }
        }
        for (size_t i = 0; i < a.triangles.size(); ++i) {
            if (a.triangles[i].v != b.triangles[i].v ||
                a.triangles[i].sheet != b.triangles[i].sheet ||
                a.triangles[i].region != b.triangles[i].region) {
                return false;
            }
        }
        return true;
    };
    const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());
    std::vector<std::thread> threads;
    std::atomic<int> differ{0};
    for (int t = 0; t < 4; ++t) {
        threads.emplace_back([&, t]() {
            const bool forward = t % 2 == 0;
            const auto got = forward ? map.surfaces_to_output(in, nullptr, true, 2)
                                     : map.surfaces_to_input(one_out, nullptr, true, 2);
            differ += !same(got, forward ? one_out : one_back);
        });
    }
    for (auto& th : threads) th.join();
    CHECK(differ == 0);
}

TEST_CASE("volume-surfaces-far-and-large-polygon-costs", "[volume_surfaces]")
{
    // What a polygon costs depends on where it meets the operations, not on how far it reaches:
    // a triangle across the mesh with one corner far off searches about as many grid cells for
    // vertices inside its edges as one with that corner near; and a large triangle whose box
    // holds the mesh but whose plane misses it builds no operation's map.
    Scene sc = Scene::grid(3, 1, 3);
    sc.start();
    const auto done = random_run(sc, 3, 40);
    REQUIRE(done[0] + done[1] + done[2] > 0);
    const auto triangle =
        [](const Eigen::Vector3d& a, const Eigen::Vector3d& b, const Eigen::Vector3d& c) {
            VolumeSurfaceMesh m;
            m.vertices.resize(3);
            m.vertices[0].position = a;
            m.vertices[1].position = b;
            m.vertices[2].position = c;
            m.triangles.push_back({{{0, 1, 2}}, 0, VolumePoint::kAnyRegion});
            return m;
        };
    {
        const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());
        std::vector<size_t> cells;
        for (const double far : {1e2, 1e8, 1e14, 1e300}) {
            CAPTURE(far);
            VolumeSurfaceStats st;
            map.surfaces_to_output(
                triangle({0.25, 0.5, 1.25}, {2.75, 0.5, 1.375}, {far, far, 1.25}),
                &st,
                true);
            CHECK(st.ops_touched > 0);
            CHECK(st.edge_cells > 0);
            cells.push_back(st.edge_cells);
        }
        // (the corner at 1e300 puts every operation's box in the triangle's, and the triangle is
        // cut into more pieces; a pad as wide as the far corner's roundings had every step of
        // every edge search the whole grid: 228 cells at 1e14 and 454 at 1e300 here)
        CAPTURE(cells);
        for (const size_t c : cells) CHECK(c <= 3 * cells[0]);
    }
    {
        // the plane x + y + z = 20 misses [0, 3]^3; the triangle's box holds it
        const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());
        VolumeSurfaceStats st;
        const auto out = map.surfaces_to_output(
            triangle({60, -20, -20}, {-20, 60, -20}, {-20, -20, 60}),
            &st,
            true);
        CHECK(st.ops_touched == 0);
        CHECK(out.triangles.size() == 1);
        CHECK(map.stats().built == 0);
        // the same box, the plane x + y + z = 4.5 through the mesh: the operations it meets are
        // built and map it
        VolumeSurfaceStats sm;
        map.surfaces_to_output(
            triangle({44.5, -20, -20}, {-20, 44.5, -20}, {-20, -20, 44.5}),
            &sm,
            true);
        CHECK(sm.ops_touched > 0);
        CHECK(map.stats().built > 0);
    }
}

TEST_CASE("volume-surfaces-stage0-checks-every-vertex", "[volume_surfaces]")
{
    // Stage 0 checks every output vertex its terms do not hold exactly (not only those the
    // polygons' estimates call ill-conditioned), each by the double-double bounds or exactly --
    // what the bounds pass, checked exactly too here (check_fast_bounds); and a vertex whose
    // check cannot map it back (an operation's map failed) is unresolved, not passed.
    Scene sc = Scene::grid(3, 1, 3);
    sc.start();
    const auto done = random_run(sc, 3, 40);
    REQUIRE(done[0] + done[1] + done[2] > 0);
    const std::vector<Plane> planes = {{0, 1.3}, {1, 1.7}, {2, 1.1}};
    const auto in = planes_in_box(planes, 0, 3, true);
    {
        VolumeMapOptions o = judge_options();
        o.check_fast_bounds = true;
        const VolumeMap map(sc.surface_history(), sc.volume_history(), o);
        VolumeSurfaceStats st, sb;
        const auto out = map.surfaces_to_output(in, &st, true);
        const auto back = map.surfaces_to_input(out, &sb, true);
        for (const auto* s : {&st, &sb}) {
            const auto& mesh = s == &st ? out : back;
            // a vertex of more than one further term had a residual past its first
            size_t two_terms = 0;
            for (const auto& v : mesh.vertices) two_terms += v.tail.size() >= 2;
            CAPTURE(s == &st, s->stage0_checked, s->stage0_exact, s->tailed, two_terms);
            CHECK(s->stage0_checked > 0);
            CHECK(s->stage0_checked >= two_terms);
            CHECK(s->stage0_checked <= s->tailed);
            CHECK(s->stage0_exact <= s->stage0_checked);
            CHECK(s->stage0_exact < s->stage0_checked); // the bounds pass some
            CHECK(s->stage0_fast_wrong == 0);
            CHECK(s->stage0_unresolved == 0);
            CHECK(s->warnings() == 0);
        }
        CHECK(round_trip_off(back, planes) < 1e-13);
    }
    {
        // the later half of the operations' maps cannot be built: the vertices the earlier ones
        // moved into them do not go back through them
        history::VolumeHistory vh = sc.volume_history();
        for (size_t k = vh.edits.size() / 2; k < vh.edits.size(); ++k) {
            auto& e = vh.edits[k];
            if (!e.tets.empty()) {
                e.removed = {0};
                e.added.clear();
                e.added_regions.clear();
            }
        }
        const VolumeMap bad_map(sc.surface_history(), vh, judge_options());
        VolumeSurfaceStats st;
        bad_map.surfaces_to_output(in, &st, false);
        CAPTURE(st.ops_failed, st.stage0_checked, st.stage0_exact);
        CHECK(st.stage0_unresolved > 0);
        CHECK(st.stage0_unresolved <= st.stage0_exact);
        CHECK(st.warnings() >= st.ops_failed + st.stage0_unresolved);
    }
}

TEST_CASE("volume-surfaces-grid-bounds-and-validation", "[volume_surfaces]")
{
    // 1. Rational throws std::runtime_error on NaN/inf and division by zero instead of SIGFPE.
    CHECK_THROWS_AS(wmtk::Rational(std::numeric_limits<double>::quiet_NaN()), std::runtime_error);
    CHECK_THROWS_AS(wmtk::Rational(std::numeric_limits<double>::infinity()), std::runtime_error);
    CHECK_THROWS_AS(wmtk::Rational(-std::numeric_limits<double>::infinity()), std::runtime_error);
    {
        wmtk::Rational r(1.0);
        CHECK_THROWS_AS(r = std::numeric_limits<double>::quiet_NaN(), std::runtime_error);
        CHECK_THROWS_AS(r = std::numeric_limits<double>::infinity(), std::runtime_error);
        CHECK_THROWS_AS(r / wmtk::Rational(0.0), std::runtime_error);
    }

    // Small recorded volume map on [0, 3]^3.
    Scene sc = Scene::grid(3, 1, 3);
    sc.start();
    const auto done = random_run(sc, 3, 40);
    REQUIRE(done[0] + done[1] + done[2] > 0);
    const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());

    // 2. Large tilted triangle far outside the operations' box: must finish quickly with 0 ops.
    {
        VolumeSurfaceMesh big;
        big.vertices.resize(3);
        big.vertices[0].position = Eigen::Vector3d(-20.0, -20.0, 10.0);
        big.vertices[1].position = Eigen::Vector3d(20.0, -10.0, 12.0);
        big.vertices[2].position = Eigen::Vector3d(0.0, 20.0, 15.0);
        big.triangles.push_back({{{0, 1, 2}}, 0, VolumePoint::kAnyRegion});
        VolumeSurfaceStats st;
        const auto out = map.surfaces_to_output(big, &st, true);
        CHECK(st.ops_touched == 0);
        CHECK(st.warnings() == 0);
        CHECK(st.seconds < 2.0);
        CHECK(out.triangles.size() == 1);
    }

    // 3. Large tilted triangle crossing the operations' box and far 1e300 vertex: bounded grid,
    // no UB, no memory blowup.
    {
        VolumeSurfaceMesh huge;
        huge.vertices.resize(4);
        huge.vertices[0].position = Eigen::Vector3d(-20.0, -20.0, 1.25);
        huge.vertices[1].position = Eigen::Vector3d(20.0, -15.0, 1.5);
        huge.vertices[2].position = Eigen::Vector3d(0.0, 20.0, 1.375);
        huge.vertices[3].position = Eigen::Vector3d(1e300, -1e300, 1e300);
        huge.triangles.push_back({{{0, 1, 2}}, 0, VolumePoint::kAnyRegion});
        huge.triangles.push_back({{{0, 1, 3}}, 1, VolumePoint::kAnyRegion});
        VolumeSurfaceStats st;
        const auto out = map.surfaces_to_output(huge, &st, true);
        CHECK(st.warnings() == 0);
        CHECK(st.seconds < 5.0);
        CHECK(out.triangles.size() >= 2);
    }

    // 4. C++ input validation: non-finite vertex, non-finite tail, bad vertex index, bad region.
    {
        VolumeSurfaceMesh bad;
        bad.vertices.resize(3);
        bad.vertices[0].position = Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0, 0);
        bad.vertices[1].position = Eigen::Vector3d(1, 0, 0);
        bad.vertices[2].position = Eigen::Vector3d(0, 1, 0);
        CHECK_THROWS_AS(map.surfaces_to_output(bad), std::runtime_error);

        bad.vertices[0].position = Eigen::Vector3d(0, 0, 0);
        bad.vertices[0].tail.push_back(
            Eigen::Vector3d(0, std::numeric_limits<double>::infinity(), 0));
        CHECK_THROWS_AS(map.surfaces_to_output(bad), std::runtime_error);

        bad.vertices[0].tail.clear();
        bad.triangles.push_back({{{0, 1, 99}}, 0, VolumePoint::kAnyRegion});
        CHECK_THROWS_AS(map.surfaces_to_output(bad), std::runtime_error);

        bad.triangles[0].v = {{0, 1, 2}};
        bad.triangles[0].region = uint32_t(map.history().regions.size());
        CHECK_THROWS_AS(map.surfaces_to_output(bad), std::runtime_error);
    }

    // 5. File reader validation: non-finite vertex, index > UINT32_MAX, negative sheet.
    {
        const auto tmp =
            std::filesystem::temp_directory_path() / "wmtk_test_vsurf_validation.vsurf";
        auto write_and_expect_throw = [&](const std::string& text) {
            {
                std::ofstream f(tmp);
                f << text;
            }
            CHECK_THROWS_AS(read_volume_surface(tmp.string()), std::runtime_error);
        };
        write_and_expect_throw("v nan 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2 0\n");
        write_and_expect_throw("v inf 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2 0\n");
        write_and_expect_throw("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 4294967297 2 0\n");
        write_and_expect_throw("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2 -1\n");
        std::filesystem::remove(tmp);
    }

    // 6. Strict mode throws when an operation's map fails (ops_failed > 0).
    {
        history::VolumeHistory vh = sc.volume_history();
        REQUIRE(!vh.edits.empty());
        // Corrupt every edit's added tets so any touched edit fails to build its local map.
        for (auto& e : vh.edits) {
            if (!e.tets.empty()) {
                e.removed = {0};
                e.added.clear();
                e.added_regions.clear();
            }
        }
        const VolumeMap bad_map(sc.surface_history(), vh, judge_options());
        const auto in = planes_in_box({{2, 1.0}, {0, 1.5}, {1, 1.5}}, 0, 3, false);
        VolumeSurfaceStats st;
        const auto out = bad_map.surfaces_to_output(in, &st, false);
        CHECK(st.ops_failed > 0);
        CHECK(st.warnings() >= st.ops_failed);
        CHECK(out.triangles.size() > 0);
        CHECK_THROWS_AS(bad_map.surfaces_to_output(in, nullptr, true), std::runtime_error);
    }

    // 7. An operation whose tets are flat at the positions of a history without exact ones is
    // left out, and counted apart from the maps that failed; strict mode throws on it too.
    {
        history::VolumeHistory vh = sc.volume_history();
        REQUIRE(!vh.edits.empty());
        for (auto& e : vh.edits) {
            REQUIRE(!e.has_exact());
            if (!e.tets.empty()) e.positions[e.tets[0][3]] = e.positions[e.tets[0][0]];
        }
        const VolumeMap flat_map(sc.surface_history(), vh, judge_options());
        const auto in = planes_in_box({{2, 1.0}, {0, 1.5}, {1, 1.5}}, 0, 3, false);
        VolumeSurfaceStats st;
        const auto out = flat_map.surfaces_to_output(in, &st, false);
        CHECK(st.skipped_flat_ops > 0);
        CHECK(st.ops_failed == 0);
        CHECK(st.warnings() >= st.skipped_flat_ops);
        CHECK(out.triangles.size() > 0);
        CHECK_THROWS_AS(flat_map.surfaces_to_output(in, nullptr, true), std::runtime_error);
    }

    // 8. Fan of thin sliver triangles around one shared apex: Stage 1B must extend only the
    // failing corner(s) minimally (not +3 on all 3 corners per triangle), keeping tails short
    // enough that strict forward + backward round-trips never underflow IEEE-754 subnormals.
    {
        const auto& vh = sc.volume_history();
        REQUIRE(!vh.edits.empty());
        Eigen::Vector3d apex = Eigen::Vector3d::Zero();
        bool got_apex = false;
        for (const auto& e : vh.edits) {
            for (const auto& t : e.tets) {
                Eigen::Vector3d c = Eigen::Vector3d::Zero();
                for (const uint32_t v : t) c += 0.25 * e.positions[v];
                VolumePoint vp;
                vp.position = c;
                const auto img = map.to_output({vp});
                if (!img.empty() && (img[0].position - c).norm() > 1e-4) {
                    apex = c;
                    got_apex = true;
                    break;
                }
            }
            if (got_apex) break;
        }
        REQUIRE(got_apex);
        VolumeSurfaceMesh fan;
        fan.vertices.resize(10);
        fan.vertices[0].position = apex;
        const double dy = std::ldexp(1.0, -115);
        for (int k = 0; k < 9; ++k) {
            fan.vertices[size_t(k + 1)].position = apex + Eigen::Vector3d(0.05, 0.0, 0.0);
            if (k != 4) {
                fan.vertices[size_t(k + 1)].tail.emplace_back(0.0, double(k - 4) * dy, 0.0);
            }
        }
        for (uint32_t k = 0; k < 8; ++k) {
            fan.triangles.push_back({{{0, k + 1, k + 2}}, k, VolumePoint::kAnyRegion});
        }
        VolumeSurfaceStats st, sb;
        const auto out = map.surfaces_to_output(fan, &st, true);
        CHECK(st.ops_touched > 0);
        CHECK(st.warnings() == 0);
        size_t max_tail_out = 0;
        for (const auto& v : out.vertices) max_tail_out = std::max(max_tail_out, v.tail.size());
        CHECK(max_tail_out >= 2);
        CHECK(max_tail_out <= 6);
        const auto back = map.surfaces_to_input(out, &sb, true);
        CHECK(sb.warnings() == 0);
        size_t max_tail_back = 0;
        for (const auto& v : back.vertices) max_tail_back = std::max(max_tail_back, v.tail.size());
        CHECK(max_tail_back <= 12);
        for (const auto& v : back.vertices) {
            CHECK(std::abs(v.position[2] - apex[2]) < 1e-13);
        }
    }
}

TEST_CASE("volume-surfaces-bit-length-capping-no-self-intersection", "[volume_surfaces]")
{
    // Regression test for the intermediate bit-length capping bug (found on #50740 and #856325
    // backward): when a vertex's exact coordinate exceeds kLimbs=20 machine words and sits
    // closer to a non-incident sheet than the 4/8/12-term rounding perturbation (~2^-212..2^-636),
    // rounding without checking non-incident intersections punches the vertex across the nearby
    // sheet. A >20-limb sheet sandwiched between two parallel sheets `gap` away must come out
    // with no exact triangle-pair intersection, every candidate the guard refuses kept exact or
    // rounded more finely. At 2^-745 some keep their exact coordinates; at 2^-300 the 4-term
    // rounding (~2^-212) would cross the sheets but the 8-term one (~2^-424) does not, so every
    // candidate is rounded. The sheets are 106-bit identical, so only the guard's exact check
    // can tell a safe rounding from one that crosses.
    Scene sc = Scene::grid(3, 1, 3);
    sc.start();
    const auto done = random_run(sc, 3, 25);
    REQUIRE(done[0] + done[1] + done[2] > 0);
    const VolumeMap map(sc.surface_history(), sc.volume_history(), judge_options());

    auto make_sheet = [](VolumeSurfaceMesh& mesh,
                         const uint32_t sheet_id,
                         const double base_z,
                         const double dz_offset) {
        const uint32_t v0 = uint32_t(mesh.vertices.size());
        const double xs[2] = {0.25, 2.75};
        const double ys[2] = {0.25, 2.75};
        for (int iy = 0; iy < 2; ++iy) {
            for (int ix = 0; ix < 2; ++ix) {
                VolumePoint vp;
                vp.position = Eigen::Vector3d(xs[ix], ys[iy], base_z);
                // 14 expansion terms (down to 2^-742) push exact coordinate bit-length past 24
                // limbs (> kLimbs = 20) while staying well above double subnormals (2^-1022).
                for (int k = 1; k <= 14; ++k) {
                    const double term = std::ldexp((k & 1) ? 1.0 : -1.0, -53 * k);
                    vp.tail.emplace_back(0.0, 0.0, term);
                }
                if (dz_offset != 0.0) {
                    vp.tail.emplace_back(0.0, 0.0, dz_offset);
                }
                mesh.vertices.push_back(std::move(vp));
            }
        }
        mesh.triangles.push_back({{{v0 + 0, v0 + 1, v0 + 3}}, sheet_id, VolumePoint::kAnyRegion});
        mesh.triangles.push_back({{{v0 + 0, v0 + 3, v0 + 2}}, sheet_id, VolumePoint::kAnyRegion});
    };

    for (const int gap_exp : {-745, -300}) {
        CAPTURE(gap_exp);
        VolumeSurfaceMesh in;
        const double base_z = 1.05;
        const double gap = std::ldexp(1.0, gap_exp);
        make_sheet(in, 0, base_z, 0.0);
        make_sheet(in, 1, base_z, gap);
        make_sheet(in, 2, base_z, -gap);
        REQUIRE(count_exact_intersections(in) == 0);

        VolumeSurfaceStats st;
        const auto out = map.surfaces_to_output(in, &st, true);
        CHECK(st.ops_touched > 0);
        CHECK(st.warnings() == 0);
        CHECK(out.triangles.size() >= in.triangles.size());
        CHECK(count_exact_intersections(out) == 0);
        // The guard refused roundings, yet capping went on.
        CHECK(st.capping_refused_meeting > 0);
        CHECK(st.capping_rounded > 0);
        if (gap_exp == -300) CHECK(st.capping_rounded == st.capping_candidates);
    }
}

TEST_CASE("volume-surfaces-capping-extreme-scales", "[volume_surfaces]")
{
    // End-to-end VolumeMap::map_surfaces across tiny, far-from-origin, and large scales. Scaled,
    // a model's surfaces must touch the operations they touch unscaled, at about the cost: pads
    // that do not scale with the coordinates are wider than a tiny model. The spatial grid's
    // (grid_pad) dropped every polygon at 2^-60, silently, and the capping guard's made every
    // triangle near every other.
    // - 2^-60 (~1e-18) comes first: with absolute pads it fails at once, 2^-45 takes minutes.
    // - a 3e-6-wide box at 1e6 is narrower than its grid_pad: the grid's cells are no finer.
    // - 2^-200 and 2^+200 test wide power-of-two scaling of both geometry and capping guard.
    // - 2^-700 (with exact edit positions so tet orientations stay exact) puts grid_k ~= 1084
    //   (> 1074), the subnormal regime of fixed::difference, end-to-end.
    Scene sc = Scene::grid(3, 1, 3);
    sc.start();
    const auto done = random_run(sc, 3, 25);
    REQUIRE(done[0] + done[1] + done[2] > 0);
    const auto sh0 = sc.surface_history();
    const auto vh0 = sc.volume_history();

    struct ScaleCase
    {
        int scale_exp;
        double offset;
        bool use_exact;
        bool back;
    };
    const ScaleCase cases[] = {
        {0, 0.0, false, false}, // the others are compared to it
        {-60, 0.0, false, true},
        {-20, 1e6, false, false},
        {-200, 0.0, false, false},
        {200, 0.0, false, false},
        {-700, 0.0, true, false},
    };
    VolumeSurfaceStats unscaled;
    for (const auto& cs : cases) {
        CAPTURE(cs.scale_exp, cs.offset, cs.use_exact);
        const double s = std::ldexp(1.0, cs.scale_exp);
        const Eigen::Vector3d off = Eigen::Vector3d::Constant(cs.offset);
        auto sh = sh0;
        for (auto& v : sh.vertices) v = v * s + off;
        for (auto& v : sh.vertices_lo) v *= s;
        for (auto& e : sh.edits) {
            for (auto& m : e.moves) {
                m.pos = m.pos * s + off;
                m.lo *= s;
            }
        }
        auto vh = vh0;
        for (auto& e : vh.edits) {
            for (auto& p : e.positions) p = p * s + off;
            for (auto& p : e.positions_lo) p *= s;
            for (auto& mv : e.moved) mv.second = mv.second * s + off;
            for (auto& p : e.moved_lo) p *= s;
            if (cs.use_exact) {
                for (uint32_t v = 0; v < uint32_t(e.positions.size()); ++v) {
                    const auto& p = e.positions[v];
                    e.exact.emplace(
                        v,
                        history::ExactPoint{{Rational(p[0]), Rational(p[1]), Rational(p[2])}});
                }
                for (const auto& [v, p] : e.moved) {
                    e.moved_exact.emplace(
                        v,
                        history::ExactPoint{{Rational(p[0]), Rational(p[1]), Rational(p[2])}});
                }
            }
        }
        vh.surface = history::surface_key(sh);

        const VolumeMap map(sh, vh, judge_options());

        VolumeSurfaceMesh in;
        const double xs[2] = {0.25 * s + cs.offset, 2.75 * s + cs.offset};
        const double ys[2] = {0.25 * s + cs.offset, 2.75 * s + cs.offset};
        const double base_z = 1.05 * s + cs.offset;
        const auto add_sheet = [&](const uint32_t sid, const double dz_scale) {
            const uint32_t v0 = uint32_t(in.vertices.size());
            for (int iy = 0; iy < 2; ++iy) {
                for (int ix = 0; ix < 2; ++ix) {
                    VolumePoint vp;
                    vp.position = Eigen::Vector3d(xs[ix], ys[iy], base_z);
                    for (int k = 1; k <= 14; ++k) {
                        const double term = std::ldexp((k & 1) ? 1.0 : -1.0, cs.scale_exp - 53 * k);
                        if (term != 0.0) vp.tail.emplace_back(0.0, 0.0, term);
                    }
                    if (dz_scale != 0.0) {
                        vp.tail.emplace_back(0.0, 0.0, dz_scale);
                    }
                    in.vertices.push_back(std::move(vp));
                }
            }
            in.triangles.push_back({{{v0 + 0, v0 + 1, v0 + 3}}, sid, VolumePoint::kAnyRegion});
            in.triangles.push_back({{{v0 + 0, v0 + 3, v0 + 2}}, sid, VolumePoint::kAnyRegion});
        };
        const double gap =
            (cs.scale_exp <= -700) ? std::ldexp(1.0, -1070) : std::ldexp(1.0, cs.scale_exp - 300);
        add_sheet(0, 0.0);
        add_sheet(1, gap);
        add_sheet(2, -gap);
        REQUIRE(count_exact_intersections(in) == 0);

        VolumeSurfaceStats st;
        const auto out = map.surfaces_to_output(in, &st, true);
        CAPTURE(
            st.ops_touched,
            st.ops_failed,
            st.warnings(),
            st.capping_candidates,
            st.capping_rounded,
            st.capping_refused_meeting,
            st.capping_pairs,
            st.edge_cells,
            st.exact_vertices,
            out.triangles.size());
        if (cs.scale_exp == 0) unscaled = st;
        REQUIRE(st.ops_touched > 0);
        CHECK(st.ops_touched == unscaled.ops_touched);
        // the costs: the grid's cells searched, and the guard's pairs for each vertex to round
        // (far off, pads as wide as the box take in more)
        const size_t most = cs.offset == 0.0 ? 2 : 10;
        CHECK(st.edge_cells < most * unscaled.edge_cells);
        CHECK(
            st.capping_pairs * unscaled.capping_candidates <
            most * unscaled.capping_pairs * st.capping_candidates);
        CHECK(st.warnings() == 0);
        CHECK(st.capping_refused_meeting > 0);
        CHECK(st.capping_rounded > 0);
        CHECK(out.triangles.size() >= in.triangles.size());
        CHECK(count_exact_intersections(out) == 0);

        if (cs.back) {
            VolumeSurfaceStats sb;
            const auto back = map.surfaces_to_input(out, &sb, true);
            CAPTURE(
                sb.ops_touched,
                sb.warnings(),
                sb.capping_candidates,
                sb.capping_rounded,
                sb.capping_refused_meeting,
                sb.exact_vertices);
            CHECK(sb.ops_touched == st.ops_touched);
            CHECK(sb.warnings() == 0);
            CHECK(back.triangles.size() >= out.triangles.size());
        }
    }
}

TEST_CASE("volume-surfaces-shared-star-patch-side-check", "[volume_surfaces]")
{
    // A boundary vertex smooth whose pre-move star is not star-shaped while its post-move star is:
    // VolumeMap::add() shares one StarPatch between Sb and Sa (p->Sb = p->Sa). The identity-region
    // check in map_surfaces must still compare S2 against the second side's positions, rather than
    // aliasing both sides to s1 via pointer equality and leaving moving triangles unmapped.
    using namespace wmtk::history;

    const std::vector<Eigen::Vector3d> vol_pos = {
        {59.610534641455288, 11.150524861581856, 2.8932568787132995},
        {60.316855940867171, 8.59793528713179, 3.5300106502405475},
        {62.607780962516493, 6.2845609448164188, 4.0725495520606882},
        {63.625697522587451, 9.5422586803431013, 4.9514566889430194},
        {63.896516335657083, 7.5519258318365683, 4.367485505181433},
        {65.166269900398035, 9.9706759859620853, 4.8846383129048085},
        {63.254345592440622, 10.004707247502896, 2.9029127405855384},
        {63.171701288610336, 14.028948612187829, 2.6617221065566739},
        {62.309772478162408, 10.282114763979109, -0.095863266121927332},
        {62.612850546262592, 10.069894943843149, 4.9270254258099078},
        {63.132228279819678, 6.8639768008070101, 2.2841257181604711},
        {62.473454042884768, 13.973091672012265, -0.080906376614366088},
    };
    const Eigen::Vector3d moved_pos(63.238451571600343, 10.033132594579877, 3.009713073211588);
    const std::vector<uint64_t> vol_to_surf = {0, kNoVertex, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10};

    SurfaceHistory sh;
    sh.vertices = {
        vol_pos[0],
        vol_pos[2],
        vol_pos[3],
        vol_pos[4],
        vol_pos[5],
        vol_pos[6],
        vol_pos[7],
        vol_pos[8],
        vol_pos[9],
        vol_pos[10],
        vol_pos[11],
    };
    sh.faces = {
        {0, 5, 6},
        {5, 0, 8},
        {1, 3, 2},
        {1, 2, 5},
        {1, 9, 3},
        {1, 5, 8},
        {2, 4, 5},
        {4, 3, 5},
        {3, 9, 5},
        {5, 10, 6},
        {9, 7, 5},
        {5, 7, 10},
    };
    sh.vertex_alive.assign(sh.vertices.size(), 1);
    sh.face_alive.assign(sh.faces.size(), 1);
    Edit se;
    se.kind = EditKind::move_vertices;
    se.moves.push_back(VertexMove{5, moved_pos, Eigen::Vector3d::Zero()});
    sh.edits.push_back(se);

    VolumeHistory vh;
    vh.regions = {{0}};
    vh.surface = surface_key(sh);
    VolumeEdit ve;
    ve.op = VolumeOp::smooth;
    ve.first_edit = 0;
    ve.n_edits = 1;
    ve.vertices = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
    ve.positions = vol_pos;
    ve.surface_before = vol_to_surf;
    ve.surface_after = vol_to_surf;
    ve.moved = {{6, moved_pos}};
    ve.tets = {
        {{3, 5, 4, 6}},
        {{2, 6, 3, 4}},
        {{1, 6, 0, 9}},
        {{2, 6, 1, 9}},
        {{10, 6, 1, 2}},
        {{2, 4, 10, 6}},
        {{6, 0, 8, 1}},
        {{0, 6, 11, 7}},
        {{0, 6, 8, 11}},
        {{1, 10, 8, 6}},
    };
    ve.regions.assign(ve.tets.size(), 0);
    ve.op_vertices = {6};
    vh.edits.push_back(ve);

    VolumeMap vm(sh, vh);
    vm.build_all();
    const auto st_map = vm.stats();
    REQUIRE(st_map.built == 1);
    REQUIRE(st_map.failed == 0);
    REQUIRE(st_map.real_pairs == 1);

    // Triangle inside the moving star (outside the cap cones) that must move under
    // surfaces_to_input.
    VolumePoint p0, p1, p2;
    p0.position = Eigen::Vector3d(63.188771628426352, 8.1526540313793543, 4.5657646384409745);
    p1.position = Eigen::Vector3d(63.191172374106806, 8.156028246278364, 4.5719219658699899);
    p2.position = Eigen::Vector3d(63.188763807794281, 8.1526512926356567, 4.5657401986127431);
    const auto ref = vm.to_input({p0, p1, p2});
    REQUIRE((ref[0].position - p0.position).norm() > 1e-4);

    VolumeSurfaceMesh in;
    in.vertices = {p0, p1, p2};
    in.triangles.push_back({{{0, 1, 2}}, 0, VolumePoint::kAnyRegion});
    VolumeSurfaceStats st;
    const auto out = vm.surfaces_to_input(in, &st, true);
    CHECK(st.ops_touched == 1);
    CHECK(st.warnings() == 0);
    REQUIRE(out.vertices.size() >= 3);
    for (int i = 0; i < 3; ++i) {
        double best = 1e30;
        for (const auto& v : out.vertices) {
            best = std::min(best, (v.position - ref[i].position).norm());
        }
        CHECK(best < 1e-12);
    }
}

TEST_CASE("volume-surfaces-tilted-outer-boundary-exactness", "[volume_surfaces]")
{
    // A closed mesh with a tilted outer boundary on x + y + z = 1 (slanted_histories).
    using namespace wmtk::history;
    const auto [sh, vh] = slanted_histories();
    VolumeMap vm(sh, vh);
    vm.build_all();
    REQUIRE(vm.stats().built == 1);
    REQUIRE(vm.stats().failed == 0);

    const auto check_tilted_coplanar = [](const VolumeSurfaceMesh& out, const size_t min_expected) {
        size_t checked = 0;
        for (const auto& v_out : out.vertices) {
            if (v_out.position[2] < 0.245) continue;
            ++checked;
            ExactPoint q_out;
            if (v_out.exact) {
                q_out = *v_out.exact;
            } else {
                for (int d = 0; d < 3; ++d) {
                    wmtk::Rational s(v_out.position[d]);
                    for (const auto& t : v_out.tail) s = s + wmtk::Rational(t[d]);
                    q_out[d] = s;
                }
            }
            const wmtk::Rational residual = q_out[0] + q_out[1] + q_out[2] - wmtk::Rational(1);
            CHECK(residual.get_sign() == 0);
        }
        CHECK(checked >= min_expected);
    };

    SECTION("capping keeps exact coordinates outside T2 on a tilted boundary")
    {
        // Exact point p1 on x+y+z = 1 (x < y, z > 0) with > 20 GMP limbs so clipping against
        // Tet B's face plane x = y creates a > 20 limb cut vertex outside Tet B.
        wmtk::Rational p_pow(1);
        for (int i = 0; i < 500; ++i) p_pow = p_pow * wmtk::Rational(3);
        wmtk::Rational q_pow(1);
        for (int i = 0; i < 350; ++i) q_pow = q_pow * wmtk::Rational(5);
        const wmtk::Rational x1 = wmtk::Rational(1) / wmtk::Rational(8) + wmtk::Rational(1) / p_pow;
        const wmtk::Rational y1 = wmtk::Rational(5) / wmtk::Rational(8) + wmtk::Rational(1) / q_pow;
        const wmtk::Rational z1 = wmtk::Rational(1) - x1 - y1;
        REQUIRE(x1 + y1 + z1 == wmtk::Rational(1));
        REQUIRE(mpz_size(mpq_numref(z1.value)) + mpz_size(mpq_denref(z1.value)) > 20);

        VolumePoint p0, p1, p2;
        p0.position = Eigen::Vector3d(0.55, 0.05, -0.05);
        p1.exact = std::make_shared<ExactPoint>(ExactPoint{{x1, y1, z1}});
        p1.position = Eigen::Vector3d(x1.to_double(), y1.to_double(), z1.to_double());
        p2.position = Eigen::Vector3d(0.625, 0.125, 0.25);

        VolumeSurfaceMesh in;
        in.vertices = {p0, p1, p2};
        in.triangles.push_back({{{0, 1, 2}}, 0, VolumePoint::kAnyRegion});

        VolumeSurfaceStats st;
        const auto out = vm.surfaces_to_output(in, &st, true);
        CHECK(st.ops_touched == 1);
        CHECK(st.capping_candidates >= 1);
        CHECK(st.warnings() == 0);
        check_tilted_coplanar(out, 3);
    }

    SECTION("emission keeps exact coordinates on a tilted boundary without capping")
    {
        // Short-limb non-dyadic point on x+y+z = 1: bit-length capping does not fire, so only
        // output emission is tested.
        const wmtk::Rational x1 = wmtk::Rational(1) / wmtk::Rational(6);
        const wmtk::Rational y1 = wmtk::Rational(1) / wmtk::Rational(2);
        const wmtk::Rational z1 = wmtk::Rational(1) / wmtk::Rational(3);

        VolumePoint p0, p1, p2;
        p0.position = Eigen::Vector3d(0.55, 0.05, -0.05);
        p1.exact = std::make_shared<ExactPoint>(ExactPoint{{x1, y1, z1}});
        p1.position = Eigen::Vector3d(x1.to_double(), y1.to_double(), z1.to_double());
        p2.position = Eigen::Vector3d(0.625, 0.125, 0.25);

        VolumeSurfaceMesh in;
        in.vertices = {p0, p1, p2};
        in.triangles.push_back({{{0, 1, 2}}, 0, VolumePoint::kAnyRegion});

        VolumeSurfaceStats st;
        const auto out = vm.surfaces_to_output(in, &st, true);
        CHECK(st.ops_touched == 1);
        CHECK(st.capping_candidates == 0);
        CHECK(st.warnings() == 0);
        check_tilted_coplanar(out, 2);
    }
}

TEST_CASE("volume-surfaces-vertices-on-outer-faces", "[volume_surfaces]")
{
    // Which vertices are written exactly to stay on a slanted face: any on an outer face, on the
    // border of its sheet or not, whatever low parts the face's corners have; not those where a
    // sheet crosses an inner face.
    using wmtk::history::ExactPoint;
    const auto exactly = [](const double x, const double y, const double z) {
        return ExactPoint{{Q(x), Q(y), Q(z)}};
    };
    const auto combination = [](const std::array<int, 3>& w, const std::array<ExactPoint, 3>& c) {
        ExactPoint x{{Q(0), Q(0), Q(0)}};
        for (int k = 0; k < 3; ++k) {
            for (int d = 0; d < 3; ++d) x[d] = x[d] + Q(w[k]) / Q(w[0] + w[1] + w[2]) * c[k][d];
        }
        VolumePoint p;
        p.exact = std::make_shared<const ExactPoint>(x);
        p.position = Eigen::Vector3d(x[0].to_double(), x[1].to_double(), x[2].to_double());
        return p;
    };
    // the vertices of `s` by the plane of the face c: within 1e-9 of it, and exactly on it
    const auto on_plane = [](const VolumeSurfaceMesh& s, const std::array<ExactPoint, 3>& c) {
        std::pair<size_t, size_t> n = {0, 0};
        for (const auto& p : s.vertices) {
            const Q det = volume::qdet(c[0], c[1], c[2], exact_point(p));
            n.first += std::abs(det.to_double()) < 1e-9;
            n.second += det.get_sign() == 0;
        }
        return n;
    };

    SECTION("a sheet's border on a face whose corner has a low part")
    {
        for (const bool has_low : {false, true}) {
            CAPTURE(has_low);
            const double low = has_low ? 0x1p-60 : 0.;
            const auto [sh, vh] = slanted_histories(low);
            const VolumeMap vm(sh, vh);
            const std::array<ExactPoint, 3> face = {
                {exactly(0.5, 0.5, 0), {{Q(0), Q(1) + Q(low), Q(0)}}, exactly(0, 0, 1)}};
            VolumeSurfaceMesh in;
            in.vertices.resize(3);
            in.vertices[0].position = Eigen::Vector3d(0.55, 0.05, -0.05);
            in.vertices[1] = combination({{1, 1, 1}}, face);
            in.vertices[2] = combination({{1, 2, 2}}, face);
            in.triangles.push_back({{{0, 1, 2}}, 0, VolumePoint::kAnyRegion});
            for (const bool forward : {true, false}) {
                CAPTURE(forward);
                VolumeSurfaceStats st;
                const auto out = forward ? vm.surfaces_to_output(in, &st, true)
                                         : vm.surfaces_to_input(in, &st, true);
                CHECK(st.ops_touched == 1);
                const auto [near, on] = on_plane(out, face);
                CHECK(near == 2);
                CHECK(on == 2);
            }
        }
    }

    SECTION("a sheet lying in the face")
    {
        const auto [sh, vh] = slanted_histories();
        const VolumeMap vm(sh, vh);
        const std::array<ExactPoint, 3> face = {
            {exactly(0.5, 0.5, 0), exactly(0, 1, 0), exactly(0, 0, 1)}};
        VolumeSurfaceMesh in;
        in.vertices = {
            combination({{1, 0, 0}}, face),
            combination({{0, 1, 0}}, face),
            combination({{0, 0, 1}}, face),
            combination({{1, 2, 4}}, face)};
        for (uint32_t k = 0; k < 3; ++k) {
            in.triangles.push_back({{{k, (k + 1) % 3, 3}}, 0, VolumePoint::kAnyRegion});
        }
        VolumeSurfaceStats st;
        const auto out = vm.surfaces_to_output(in, &st, true);
        const auto [near, on] = on_plane(out, face);
        CHECK(near == 4);
        CHECK(on == 4);
        CHECK(st.exact_vertices == 1);
    }

    SECTION("a sheet crossing an inner face")
    {
        const std::array<Eigen::Vector3d, 3> inner = {{{4, 4, 4}, {5, 4, 3}, {4, 5, 3}}};
        const std::array<ExactPoint, 3> face = {
            {exactly(4, 4, 4), exactly(5, 4, 3), exactly(4, 5, 3)}};
        const auto [sh, vh] = slanted_histories(0, {inner});
        const VolumeMap vm(sh, vh);
        VolumeSurfaceMesh in;
        in.vertices.resize(4);
        in.vertices[0].position = Eigen::Vector3d(5, 4.3, 4);
        in.vertices[1].position = Eigen::Vector3d(4, 4.3, 5);
        in.vertices[2].position = Eigen::Vector3d(3.5, 4.3, 3.5);
        in.vertices[3].position = Eigen::Vector3d(5, 4.3, 2.5);
        in.vertices.push_back(combination({{1, 1, 1}}, face));
        for (uint32_t k = 0; k < 4; ++k) {
            in.triangles.push_back({{{k, (k + 1) % 4, 4}}, 0, VolumePoint::kAnyRegion});
        }
        VolumeSurfaceStats st;
        const auto out = vm.surfaces_to_output(in, &st, true);
        CHECK(on_plane(out, face).first == 1);
        CHECK(st.exact_vertices == 0);
    }
}
