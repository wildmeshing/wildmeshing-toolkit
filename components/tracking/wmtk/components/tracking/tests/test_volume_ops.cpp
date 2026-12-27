// Volume maps of single operations. A small tet mesh goes through them by hand, recorded as
// TetMesh records its own (TetMesh.cpp): at each one the tracked faces around it, before and
// after, to a TrackedSurfaceRecorder, and the tets at its vertices to a VolumeRecorder. The
// map of the two histories must then take every point into its own region, orientation kept
// (det J > 0), and back.

#include <wmtk/components/tracking/VolumeMap.hpp>
#include <wmtk/components/tracking/volume_complex.hpp>
#include <wmtk/components/tracking/volume_geometry.hpp>
#include <wmtk/history/TrackedRecorder.hpp>
#include <wmtk/history/VolumeHistory.hpp>
#include <wmtk/utils/Rational.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <vector>

// Cases too slow for the Debug CI jobs, Windows Debug above all: Release builds only.
#ifdef NDEBUG
const std::string release_only = "";
#else
const std::string release_only = "[.]";
#endif

#include "volume_scene.hpp"


TEST_CASE("volume-ops", "[volume_map]" + release_only)
{
    // Runs of random operations on a grid of 4^3 cubes split by the plane z = 2, the tracked
    // surface between two regions, all of whose operations map and keep the surface. Together
    // they take every kind of local map (VolumeMap::op_kinds): direct collapses ("small", a side
    // alone, "single", both ends' stars), vertex moves ("move"), 4-4 swaps on the surface ("swap
    // side"), a surface vertex collapsed into one off the surface, mapped the other way round
    // ("interior j->i", "move i"), a side whose tets all hold the survivor ("vanishing side"),
    // and a side with a chord, through the decomposition ("split", "refined-a", "unsplit"),
    // which with one region all round, as in tetwild, takes the whole collapse through it. The
    // rarer kinds come in one run in a hundred: the seeds are those runs. A scene decides on
    // exact shapes (Scene::Shape), so a seed's run is the same on every platform; the kinds are
    // checked over the runs together all the same, which a rounding in the map's own choices
    // could only move from one run to another.
    struct Run
    {
        uint32_t seed;
        bool one_region;
    };
    const std::vector<Run> runs = {{3, false}, {24, false}, {105, false}, {105, true}};
    // the kinds the runs take, of two regions and of one
    std::array<std::multiset<std::string>, 2> got;
    for (const Run& run : runs) {
        const bool one_region = run.one_region;
        CAPTURE(one_region, run.seed);
        Scene sc = Scene::grid(4, 2, run.seed);
        sc.one_region = one_region;
        sc.start();
        const auto done = random_run(sc, run.seed, 3000);
        CHECK(done[0] > 0);
        CHECK(done[1] > 0);
        CHECK(done[2] > 0);
        const VolumeMap map(sc.surface_history(), sc.volume_history());
        map.build_all();
        CHECK(map.stats().failed == 0);
        CHECK(map.stats().surface_not_kept == 0);
        const std::multiset<std::string> k = kinds(map);
        got[one_region].insert(k.begin(), k.end());
        check_all_points(sc, map, 500);
        CHECK(map.stats().region_changed == 0);
    }
    const std::array<std::vector<std::string>, 2> want = {
        {{"move",
          "single",
          "small",
          "swap side",
          "interior j->i",
          "move i",
          "vanishing side",
          "split",
          "refined-a",
          "unsplit"},
         {"split", "refined-a", "unsplit"}}};
    for (const bool one_region : {false, true}) {
        for (const std::string& k : want[one_region]) {
            CAPTURE(one_region, k);
            CHECK(got[one_region].count(k) > 0);
        }
    }
}

TEST_CASE("volume-ops-exact-positions", "[volume_map]" + release_only)
{
    // The same runs with every odd vertex at an exact position 2^-70 off its double, as an
    // application's vertices not rounded yet are. A point then goes through tets of corners all
    // at their doubles, where it is placed as an exact sum of doubles, and tets with a corner off
    // its double, where it is placed exactly: each placing must stand for the point from then on
    // (an earlier sum of doubles left standing for it kept it where it was before; seen on a
    // three-sphere simwild history, points left in another region).
    using R = wmtk::Rational;
    const R off(0x1p-70);
    const auto exact = [&](const Eigen::Vector3d& p) {
        return history::ExactPoint{{R(p[0]) + off, R(p[1]) + off, R(p[2]) + off}};
    };
    for (const uint32_t seed : {3u, 24u}) {
        CAPTURE(seed);
        Scene sc = Scene::grid(4, 2, seed);
        sc.start();
        random_run(sc, seed, 1000);
        history::VolumeHistory vh = sc.volume_history();
        size_t off_double = 0;
        for (auto& e : vh.edits) {
            for (size_t v = 0; v < e.positions.size(); ++v) {
                if (e.vertices[v] % 2 == 0) continue;
                e.exact[uint32_t(v)] = exact(e.positions[v]);
                ++off_double;
            }
            for (const auto& [v, p] : e.moved) {
                if (e.vertices[v] % 2) e.moved_exact[v] = exact(p);
            }
        }
        REQUIRE(off_double > 0);
        // as doubles (where every placing is the one that stands for the point), and certified
        for (const bool certify : {false, true}) {
            CAPTURE(certify);
            VolumeMapOptions o;
            o.certify = certify;
            const VolumeMap map(sc.surface_history(), vh, o);
            check_all_points(sc, map, 500);
            CHECK(map.stats().region_changed == 0);
        }
    }
}

TEST_CASE("volume-ops-exact-shapes", "[volume_map]")
{
    // A scene's operations compare tet shapes exactly: where doubles cannot tell two apart --
    // congruent tets, at another vertex order -- the exact comparison decides, as it would on
    // any platform; where they can, they agree with it.
    Scene sc = Scene::grid(1, 0);
    const MTet a = sc.s.T[0];
    const MTet b = {{a[1], a[2], a[3], a[0]}};
    const MTet c = {{a[0], a[1], a[3], a[2]}};
    REQUIRE(sc.orient(a) > 0);
    // b is a turned the other way round twice: the same tet, the same shape, never below
    const int ob = sc.orient(b);
    const MTet b_pos = ob > 0 ? b : MTet{{b[0], b[1], b[3], b[2]}};
    CHECK_FALSE(Scene::below(sc.shape(a), sc.shape(b_pos)));
    CHECK_FALSE(Scene::below(sc.shape(b_pos), sc.shape(a)));
    CHECK(sc.orient(c) < 0);
    // A Kuhn tet of the unit cube: d = 1, l = 1 + 1 + 1 + 2 + 2 + 3 = 10 -- 1080000 > 1000, so
    // not below 2/100 -- and a flatter one is below it, and below the first.
    const Scene::Shape s = sc.shape(a);
    CHECK(s.d == 1);
    CHECK(s.l == 10);
    CHECK_FALSE(Scene::worse(s, s));
    Scene flat = Scene::grid(1, 0);
    flat.s.P[a[3]] = flat.s.P[a[3]] * 0.001 + flat.s.P[a[2]] * 0.999;
    REQUIRE(flat.orient(a) > 0);
    CHECK(Scene::below(flat.shape(a), s));
    CHECK(Scene::worse(flat.shape(a), s));
    CHECK_FALSE(Scene::worse(flat.shape(a), flat.shape(a)));
}

TEST_CASE("volume-ops-volume-only", "[volume_map]" + release_only)
{
    // Surface vertices collapsed far, onto the box where the sheet's boundary is, which no pair
    // keeping the surface maps: each such operation is mapped as a bijection of the volume
    // alone ("volume only"). A point may change region there -- and is in its new region for
    // the operations after -- but does not leave the volume nor lose its orientation, and comes
    // back.
    Scene sc = Scene::grid(4, 2, 1);
    sc.envelope = std::numeric_limits<double>::infinity();
    sc.start();
    random_run(sc, 1, 3000, true);
    const VolumeMap map(sc.surface_history(), sc.volume_history());
    map.build_all();
    CHECK(map.stats().failed == 0);
    CHECK(map.stats().surface_not_kept > 0);
    CHECK(kinds(map).count("volume only") > 0);
    std::vector<size_t> all(sc.first().P.size());
    for (size_t i = 0; i < all.size(); ++i) all[i] = i;
    const Checked c = check_map(sc, map, all, 500);
    CHECK(c.located == c.points);
    CHECK(c.det_positive == c.points);
    CHECK(c.moved > 0);
    CHECK(c.round_trip < 1e-9);
    CHECK(map.stats().region_changed > 0);
}

TEST_CASE("volume-ops-collapse-off-surface-no-cells", "[volume_map]")
{
    // The vertex where three tracked planes cross, collapsed into a vertex off them, one region
    // all round as in tetwild. The survivor takes its place on the surface: the surface history
    // records a move, which the surface map keeps barycentric -- a vertex on more than one curve
    // has no cell -- so the tracked faces at it are in no cell. The volume map maps the collapse
    // the other way round ("interior j->i", "move i") and leaves a point on such a face where it
    // is in it, as the surface map does. It threw "cap point on a face no cell holds" there, and
    // the points through the operation had no map (tetwild on Thingi10K 111388: 92 of 100000).
    const int n = 4, c = 2;
    const auto coord_idx = [n](const size_t v, const int k) {
        const size_t m = size_t(n + 1);
        return int(k == 0 ? v / (m * m) : k == 1 ? (v / m) % m : v % m);
    };
    bool found = false;
    for (uint32_t seed = 1; seed <= 20 && !found; ++seed) {
        CAPTURE(seed);
        Scene sc = Scene::grid(n, c, seed);
        sc.one_region = true;
        sc.envelope = 2;
        for (const MTet& t : sc.s.T) {
            for (const MFace& f : faces_of(t)) {
                for (const int k : {0, 1}) {
                    if (coord_idx(f[0], k) == c && coord_idx(f[1], k) == c &&
                        coord_idx(f[2], k) == c) {
                        sc.tracked.insert(f);
                    }
                }
            }
        }
        sc.start();
        const size_t v = sc.vertex(c, c, c);
        std::set<size_t> ring;
        for (const MTet& t : sc.s.T) {
            if (has(t, v)) ring.insert(t.begin(), t.end());
        }
        for (const size_t j : ring) {
            if (j != v && !sc.on_surface(j) && sc.collapse(v, j)) {
                found = true;
                break;
            }
        }
        if (!found) continue;
        const VolumeMap map(sc.surface_history(), sc.volume_history());
        map.build_all();
        CHECK(map.stats().failed == 0);
        CHECK(kinds(map).count("move i") > 0);
        check_all_points(sc, map, 500);
        CHECK(map.stats().through_failed == 0);
    }
    REQUIRE(found);
}

TEST_CASE("volume-surface-link-condition", "[volume_map]")
{
    // Whether a collapse keeps the tracked surface's topology (volume::surface_link_condition()),
    // which decides whether its map may keep the surface. The fan of 0 over the hexagon 1..6 is a
    // disk; without its face (0, 6, 1), an open sheet whose boundary runs through 0.
    using volume::Faces;
    using volume::surface_link_condition;
    using volume::Vid;
    Faces disk, open;
    for (Vid k = 1; k <= 6; ++k) {
        const volume::Tri f = volume::sorted(volume::Tri{{0, k, Vid(k % 6 + 1)}});
        disk.insert(f);
        if (k < 6) open.insert(f);
    }
    CHECK(surface_link_condition(disk, 0, 1)); // an edge inside the disk
    CHECK(surface_link_condition(disk, 1, 7)); // into a vertex off the surface: a move there
    CHECK(surface_link_condition(open, 0, 1)); // along the boundary
    CHECK(!surface_link_condition(open, 0, 3)); // inside, between two boundary vertices: a pinch
    // A second sheet over the edge (2, 3): collapsing 0 into 1 makes (0, 2, 3) and (1, 2, 3) one
    // face, a weld.
    Faces two = disk;
    two.insert(volume::sorted(volume::Tri{{1, 2, 3}}));
    two.insert(volume::sorted(volume::Tri{{1, 3, 8}}));
    CHECK(!surface_link_condition(two, 0, 1));
}

TEST_CASE("volume-ops-swap-decomposition", "[volume_map]")
{
    // tetwild's 3-2 flip of a sliver on the surface, one region all round: the tracked faces
    // (a,b,c) and (a,b,d) of the sliver (a,b,c,d) become (a,c,d) and (b,c,d), and the two sides
    // of the surface the swap's tets make before are one after, so the swap is mapped as an
    // exact split of (a,b) and a collapse ("swap split", then the collapse's steps).
    State st;
    st.P = {{0, 0, 0}, {1, 1, 0}, {1, 0, -0.1}, {0, 1, -0.1}, {0.5, 0.5, 1}, {0.5, 0.5, -1}};
    enum { a, b, c, d, e, f };
    st.T = {{{a, b, c, d}}, {{a, b, d, e}}, {{a, b, e, c}}, {{a, c, d, f}}, {{b, c, d, f}}};
    st.side = {0, 1, 1, 0, 0};
    for (MTet& t : st.T) {
        if (volume::orient(st.P[t[0]], st.P[t[1]], st.P[t[2]], st.P[t[3]]) < 0) {
            std::swap(t[2], t[3]);
        }
    }
    Scene sc = Scene::of(st, {{{a, b, c}}, {{a, b, d}}}, true);
    sc.start();
    const std::vector<MFace> after = {{{a, c, d}}, {{b, c, d}}};
    REQUIRE(
        sc.swap({0, 1, 2}, {{{c, d, e, a}}, {{c, d, e, b}}}, history::VolumeOp::swap_32, &after));
    const auto h = sc.surface_history();
    REQUIRE(h.edits.size() == 1);
    CHECK(h.edits[0].kind == history::EditKind::swap_edge);
    const VolumeMap map(h, sc.volume_history());
    map.build_all();
    CHECK(map.stats().failed == 0);
    CHECK(map.stats().decompositions == 1);
    const auto got = kinds(map);
    CHECK(got.count("swap split") == 1);
    const std::vector<size_t> near = {a, b, c, d};
    const Checked ck = check_map(sc, map, near, 500);
    CHECK(ck.located == ck.points);
    CHECK(ck.det_positive == ck.points);
    CHECK(ck.moved > 0);
    CHECK(ck.round_trip < 1e-9);
}

TEST_CASE("volume-map-keeps-every-given-term", "[volume_map]")
{
    // A point given with more further terms than a certified map adds by itself (8) is mapped with
    // all of them, there and back.
    const auto [sh, vh] = slanted_histories();
    const auto exact = [](const VolumePoint& p) {
        std::array<Rational, 3> x;
        for (int d = 0; d < 3; ++d) {
            x[d] = Rational(p.position[d]);
            for (const auto& t : p.tail) x[d] = x[d] + Rational(t[d]);
        }
        return x;
    };
    VolumePoint p;
    p.position = Eigen::Vector3d(0.4, 0.1, -0.3);
    for (int k = 1; k <= 12; ++k) p.tail.emplace_back(std::ldexp(1., -60 * k), 0, 0);
    for (const bool certify : {true, false}) {
        CAPTURE(certify);
        VolumeMapOptions options;
        options.certify = certify;
        const VolumeMap vm(sh, vh, options);
        const auto there = vm.to_output({p});
        REQUIRE(there.size() == 1);
        CHECK(there[0].position != p.position);
        CHECK(there[0].tail.size() == 12);
        const auto back = vm.to_input(there);
        REQUIRE(back.size() == 1);
        const auto x = exact(p), y = exact(back[0]);
        for (int d = 0; d < 3; ++d) {
            CHECK(std::abs((x[d] - y[d]).to_double()) < std::ldexp(1., -600));
        }
        CHECK(vm.stats().uncertified == 0);
    }
}
