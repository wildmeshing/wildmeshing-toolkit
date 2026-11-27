// The label-change test (LabelChangeTest.hpp) on small meshes with known answers.
// 3D cases: one cell t of type a (0) changing to b (1) in the boundary complex of the 4D
// cross-polytope (every corner of t has an octahedral link) or with one extra vertex (5 cells
// around an edge of t), the box's outside removed. The verdicts come from the exhaustive check
// against the whole stratification (session 83bcc8e3, 2026-11-26): "accept" cases keep every
// invariant; the first kind of "refuse" case is accepted by the two-way-split rule yet changes the
// topology; the second is a refusal whose invariants happen to stay equal (the rule is not
// necessary, only sufficient).
#include <wmtk/TetMesh.h>
#include <wmtk/TriMesh.h>
#include <catch2/catch_test_macros.hpp>
#include <wmtk/components/topological_offset/LabelChangeMeshes.hpp>
#include <wmtk/components/topological_offset/LabelChangeTest.hpp>

#include <algorithm>
#include <array>
#include <set>
#include <string>
#include <vector>

namespace lc = wmtk::components::topological_offset::label_change;

namespace {

struct Case3
{
    std::string name;
    size_t n_vertices;
    std::vector<std::array<size_t, 4>> cells;
    size_t t;
    std::vector<int> types;
    bool accept;
};

const std::vector<Case3>& cases_3d()
{
    static const std::vector<Case3> c = {
        {"B0: rule (D) accepts, the stratification changes",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 2, 1, 1, 1, 1, 1, 2, 0, 0, 1, 0, 1, 0, 0},
         false},
        {"B0: refused by (L); invariants unchanged (conservative refusal)",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0},
         false},
        {"B1: rule (D) accepts, the stratification changes",
         9,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 8},
          {0, 1, 7, 8},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 8},
          {0, 5, 7, 8},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 8},
          {1, 4, 7, 8},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 2, 0, 2, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0},
         false},
        {"B1: refused by (L); invariants unchanged (conservative refusal)",
         9,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 8},
          {0, 1, 7, 8},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 8},
          {0, 5, 7, 8},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 8},
          {1, 4, 7, 8},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 0, 1, 0, 0, 0, 0, 2, 2, 2, 0, 1, 1, 1, 0, 0, 0, 0},
         false},
        {"B0f: refused by (L); invariants unchanged (conservative refusal)",
         8,
         {{0, 1, 2, 3},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6},
          {4, 5, 6, 7}},
         0,
         {0, 1, 1, 2, 0, 2, 2, 0, 0, 2, 2, 2, 2, 0, 0},
         false},
        {"B0e: rule (D) accepts, the stratification changes",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6},
          {4, 5, 6, 7}},
         0,
         {0, 0, 1, 2, 0, 1, 0, 0, 0, 2, 1, 0, 2, 1, 0},
         false},
        {"B0e: refused by (L); invariants unchanged (conservative refusal)",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6},
          {4, 5, 6, 7}},
         0,
         {0, 2, 1, 0, 2, 0, 2, 1, 2, 1, 1, 0, 2, 1, 0},
         false},
        {"B0v: rule (D) accepts, the stratification changes",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6},
          {4, 5, 6, 7}},
         0,
         {0, 2, 1, 2, 0, 2, 1, 2, 2, 2, 1, 0, 2, 0, 0},
         false},
        {"B0v: refused by (L); invariants unchanged (conservative refusal)",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6},
          {4, 5, 6, 7}},
         0,
         {0, 0, 1, 2, 1, 0, 1, 2, 2, 2, 1, 0, 2, 0, 0},
         false},
        {"B0: face pattern abbc",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 0, 1, 1, 2, 2, 1, 3, 1, 2, 1, 3, 2, 3, 1},
         true},
        {"B0: face pattern aabc",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 0, 1, 3, 2, 0, 1, 3, 0, 0, 3, 0, 0, 0, 0},
         true},
        {"B0: face pattern aabb",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 1, 0, 0, 0, 0, 0, 1, 1, 1, 2, 1, 2, 3, 3},
         true},
        {"B0: face pattern abbb",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 2, 0, 1, 3},
         true},
        {"B0: face pattern aabd",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 0, 1, 3, 0, 0, 2, 2, 3, 3, 3, 0, 3, 0, 0},
         true},
        {"B0: face pattern abbd",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 1, 3, 3, 0, 0, 0, 3, 1, 1, 3, 3, 1, 3, 2},
         true},
        {"B0: face pattern aaab",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 2, 3, 0, 1},
         true},
        {"B0: face pattern abcd",
         8,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 3, 2, 2, 1, 1, 1, 1, 0, 3, 0, 0, 0, 1, 3},
         true},
        {"B1: face pattern aabb",
         9,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 8},
          {0, 1, 7, 8},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 8},
          {0, 5, 7, 8},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 8},
          {1, 4, 7, 8},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 1, 1, 1, 1, 0, 1, 0, 0, 1, 0, 3, 1, 2, 0, 0, 1, 3},
         true},
        {"B1: face pattern aabc",
         9,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 8},
          {0, 1, 7, 8},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 8},
          {0, 5, 7, 8},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 8},
          {1, 4, 7, 8},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 0, 1, 0, 1, 0, 0, 1, 0, 2, 2, 0, 2, 2, 3, 2, 0, 2},
         true},
        {"B1: face pattern abbc",
         9,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 8},
          {0, 1, 7, 8},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 8},
          {0, 5, 7, 8},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 8},
          {1, 4, 7, 8},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 1, 0, 2, 3, 2, 1, 0, 3, 1, 1, 1, 0, 1, 0, 2, 1, 2},
         true},
        {"B1: face pattern aabd",
         9,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 8},
          {0, 1, 7, 8},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 8},
          {0, 5, 7, 8},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 8},
          {1, 4, 7, 8},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 1, 0, 1, 3, 3, 1, 0, 0, 0, 0, 0, 0, 1, 1, 0, 2, 0},
         true},
        {"B1: face pattern aaab",
         9,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 8},
          {0, 1, 7, 8},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 8},
          {0, 5, 7, 8},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 8},
          {1, 4, 7, 8},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 1, 0, 1, 3, 0, 0, 0, 0, 1, 0, 1, 0, 1, 0, 0, 2, 0},
         true},
        {"B1: face pattern abbb",
         9,
         {{0, 1, 2, 3},
          {0, 1, 2, 7},
          {0, 1, 3, 6},
          {0, 1, 6, 8},
          {0, 1, 7, 8},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 8},
          {0, 5, 7, 8},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 8},
          {1, 4, 7, 8},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6}},
         0,
         {0, 0, 1, 0, 2, 1, 2, 1, 0, 0, 1, 3, 1, 2, 0, 1, 3, 1},
         true},
        {"B0f: face pattern abbo",
         8,
         {{0, 1, 2, 3},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6},
          {4, 5, 6, 7}},
         0,
         {0, 1, 1, 1, 1, 1, 1, 0, 0, 1, 1, 1, 0, 2, 2},
         true},
        {"B0f: face pattern abco",
         8,
         {{0, 1, 2, 3},
          {0, 1, 3, 6},
          {0, 1, 6, 7},
          {0, 2, 3, 5},
          {0, 2, 5, 7},
          {0, 3, 5, 6},
          {0, 5, 6, 7},
          {1, 2, 3, 4},
          {1, 2, 4, 7},
          {1, 3, 4, 6},
          {1, 4, 6, 7},
          {2, 3, 4, 5},
          {2, 4, 5, 7},
          {3, 4, 5, 6},
          {4, 5, 6, 7}},
         0,
         {0, 0, 0, 2, 2, 0, 0, 1, 1, 0, 2, 2, 1, 3, 1},
         true},
    };
    return c;
}

const auto no_face = [](const std::array<size_t, 3>&) { return false; };
const auto no_edge = [](size_t, size_t) { return false; };
const auto no_vertex = [](size_t) { return false; };

} // namespace

TEST_CASE("label-change-test-3d-cases", "[topological_offset][label_change]")
{
    for (const Case3& c : cases_3d()) {
        INFO(c.name);
        wmtk::TetMesh m;
        m.init(c.n_vertices, c.cells);
        const lc::TetView view{m};
        const auto type_of = [&](size_t tid) { return c.types[tid]; };
        CHECK(
            lc::keeps_topology_3d(view, c.t, 1, type_of, no_face, no_edge, no_vertex) == c.accept);
    }
}

// Rule M in 3D: on an accepted case, a held object at a changing (moved) simplex of t refuses the
// change, one at a simplex where a and b already meet (fixed) does not.
TEST_CASE("label-change-test-3d-held", "[topological_offset][label_change]")
{
    for (const Case3& c : cases_3d()) {
        if (!c.accept) continue;
        INFO(c.name);
        wmtk::TetMesh m;
        m.init(c.n_vertices, c.cells);
        const lc::TetView view{m};
        const auto type_of = [&](size_t tid) { return c.types[tid]; };
        const std::array<size_t, 4> tv = view.cell_vertices(c.t);
        // the types across t's faces at each corner
        for (int i = 0; i < 4; ++i) {
            std::set<int> P;
            for (int k = 0; k < 4; ++k) {
                if (k == i) continue;
                std::array<size_t, 3> f;
                int q = 0;
                for (int j = 0; j < 4; ++j) {
                    if (j != k) f[q++] = tv[j];
                }
                std::sort(f.begin(), f.end());
                const auto o = view.cell_across(c.t, f);
                P.insert(o ? c.types[*o] : -1);
            }
            const bool moved = !(P.count(0) && P.count(1));
            const size_t v = tv[i];
            const auto mark_v = [v](size_t x) { return x == v; };
            CHECK(lc::keeps_topology_3d(view, c.t, 1, type_of, no_face, no_edge, mark_v) == !moved);
        }
        // every face of t changes: a held face of t always refuses
        std::array<size_t, 3> f0 = {tv[1], tv[2], tv[3]};
        std::sort(f0.begin(), f0.end());
        const auto mark_f = [f0](const std::array<size_t, 3>& f) { return f == f0; };
        CHECK_FALSE(lc::keeps_topology_3d(view, c.t, 1, type_of, mark_f, no_edge, no_vertex));
    }
}

// 2D, the three pictures of 2026-11-26: t = (u, v, w) is non-band (0) with its edge uv on the band
// (1); the cells around w are non-band. A held curve through w (the band would reach it): refused.
// A held curve leaving u (where the band already is): allowed. A held curve along vw (the band
// would slide along it): refused.
TEST_CASE("label-change-test-2d", "[topological_offset][label_change]")
{
    // u = 0, v = 1, w = 2, p = 3 (left of w), q = 4 (right of w), s = 5 (above uv), x = 6, y = 7, z
    // = 8 (below w)
    const std::vector<std::array<size_t, 3>> tris = {
        {0, 1, 2}, // t
        {0, 1, 5},
        {0, 5, 6},
        {1, 7, 5}, // band
        {0, 2, 3},
        {0, 3, 6},
        {1, 4, 2},
        {1, 7, 4},
        {2, 8, 3},
        {2, 4, 8}}; // non-band
    const std::vector<int> types = {0, 1, 1, 1, 0, 0, 0, 0, 0, 0};
    wmtk::TriMesh m;
    m.init(9, tris);
    const lc::TriView view{m};
    const auto type_of = [&](size_t fid) { return types[fid]; };
    const auto edge_is = [](size_t a, size_t b) {
        return [a, b](size_t p, size_t q) {
            return std::min(p, q) == std::min(a, b) && std::max(p, q) == std::max(a, b);
        };
    };
    const auto vertex_in = [](std::set<size_t> s) {
        return [s](size_t v) { return s.count(v) > 0; };
    };

    CHECK(lc::keeps_topology_2d(view, 0, 1, type_of, no_edge, no_vertex));
    // 1: a held curve p - w - q through the far corner w
    CHECK_FALSE(
        lc::keeps_topology_2d(
            view,
            0,
            1,
            type_of,
            [](size_t p, size_t q) {
                return (std::min(p, q) == 2 && std::max(p, q) == 3) ||
                       (std::min(p, q) == 2 && std::max(p, q) == 4);
            },
            vertex_in({2, 3, 4})));
    // 2: a held curve u - p leaving u, where the band already is
    CHECK(lc::keeps_topology_2d(view, 0, 1, type_of, edge_is(0, 3), vertex_in({0, 3})));
    // 3: a held curve along v - w
    CHECK_FALSE(lc::keeps_topology_2d(view, 0, 1, type_of, edge_is(1, 2), vertex_in({1, 2})));
    // held points away from t (p, q) do not matter
    CHECK(lc::keeps_topology_2d(view, 0, 1, type_of, no_edge, vertex_in({3, 4})));
}
