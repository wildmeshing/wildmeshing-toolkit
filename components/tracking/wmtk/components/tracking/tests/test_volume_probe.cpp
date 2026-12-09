// For diagnosis: every operation of a recorded volume history probed alone (VolumeMap::probe),
// the points grouped by the kinds of pair that mapped them. Hidden: [.volume-probe].
//
//   VOLPROBE_SURFACE=out.wmtkhist VOLPROBE_VOLUME=out.wmtkvol VOLPROBE_OUT=probe.jsonl \
//   [VOLPROBE_SAMPLES=8] wmtk_test_tracking "[.volume-probe]"
//
// Writes one JSON line per point: op, kinds, fallback, conformal, det, roundtrip.
#include <wmtk/components/tracking/VolumeMap.hpp>
#include <wmtk/components/tracking/volume_geometry.hpp>
#include <wmtk/history/History.hpp>
#include <wmtk/history/VolumeHistory.hpp>

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

using namespace wmtk;
using namespace wmtk::components::tracking;

TEST_CASE("volume-probe", "[.volume-probe]")
{
    const char* sp = std::getenv("VOLPROBE_SURFACE");
    const char* vp = std::getenv("VOLPROBE_VOLUME");
    const char* op = std::getenv("VOLPROBE_OUT");
    REQUIRE(sp);
    REQUIRE(vp);
    REQUIRE(op);
    const size_t samples =
        std::getenv("VOLPROBE_SAMPLES") ? std::stoul(std::getenv("VOLPROBE_SAMPLES")) : 8;
    const auto t0 = std::chrono::steady_clock::now();
    // VOLPROBE_ATLAS=never|fallback|first: VolumeMapOptions::collapse_atlas
    VolumeMapOptions options;
    if (const char* a = std::getenv("VOLPROBE_ATLAS")) {
        const std::string m = a;
        options.collapse_atlas = m == "first"      ? VolumeMapOptions::Atlas::first
                                 : m == "fallback" ? VolumeMapOptions::Atlas::fallback
                                                   : VolumeMapOptions::Atlas::never;
    }
    const VolumeMap map(
        history::SurfaceHistory::load(sp),
        history::VolumeHistory::load(vp),
        options);
    std::ofstream of(op);
    of.precision(6);
    size_t points = 0;
    const size_t n = map.history().edits.size();
    // an operation with a tet flat, or turned against the others, at the positions the history
    // holds (before or after)
    auto degenerate = [](const auto& T, const auto& P) {
        int pos = 0, neg = 0, flat = 0;
        for (const auto& t : T) {
            const int o = volume::orient(P[t[0]], P[t[1]], P[t[2]], P[t[3]]);
            pos += o > 0;
            neg += o < 0;
            flat += o == 0;
        }
        return flat > 0 || (pos > 0 && neg > 0);
    };
    for (size_t k = 0; k < n; ++k) {
        const auto& e = map.history().edits[k];
        const bool deg =
            degenerate(e.tets, e.positions) || degenerate(e.tets_after(), e.positions_after());
        for (const auto& p : map.probe(k, samples, unsigned(k) * 2654435761u)) {
            of << "{\"op\":" << k << ",\"kinds\":\"" << p.kinds
               << "\",\"fallback\":" << (p.fallback ? 1 : 0) << ",\"conformal\":" << p.conformal
               << ",\"det\":" << p.det << ",\"roundtrip\":" << p.roundtrip
               << ",\"degenerate\":" << (deg ? 1 : 0) << "}\n";
            ++points;
        }
    }
    // collapses whose survivor moves (positions after != before at j)
    size_t collapses = 0, j_moves = 0;
    for (const auto& e : map.history().edits) {
        if (e.op != history::VolumeOp::collapse || e.op_vertices.size() != 2) continue;
        ++collapses;
        const auto Pa = e.positions_after();
        j_moves += Pa[e.op_vertices[1]] != e.positions[e.op_vertices[1]];
    }
    std::fprintf(stderr, "%zu collapses, %zu move the survivor\n", collapses, j_moves);
    const auto s = map.stats();
    std::fprintf(
        stderr,
        "%zu operations, %zu maps built, %zu failed, %zu points probed, %.1fs\n",
        n,
        s.built,
        s.failed,
        points,
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
}
