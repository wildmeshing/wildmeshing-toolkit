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

// THE SLIDES (LabelChangeSlides.hpp). 3D meshes: the suspension (apexes 0 and 4) of a triangulated
// 2-sphere S, a closed 3-sphere. Face pair: H = 0123 + 4123 beside the held face 123; the cases of
// the fourth verifier (A0 and B0 keep the topology, A1 -- the held fan at a moved corner through a
// boundary edge of H -- and B1 -- the held fan along a type interface at a two-type corner --
// change it).
#include <wmtk/components/topological_offset/LabelChangeSlides.hpp>

namespace {
std::vector<std::array<size_t, 4>> suspension(const std::vector<std::array<size_t, 3>>& S)
{
    std::vector<std::array<size_t, 4>> c;
    for (const auto& t : S) {
        c.push_back({0, t[0], t[1], t[2]});
        c.push_back({4, t[0], t[1], t[2]});
    }
    return c;
}
size_t cell_of(const std::vector<std::array<size_t, 4>>& cells, std::array<size_t, 4> x)
{
    std::sort(x.begin(), x.end());
    for (size_t j = 0; j < cells.size(); ++j) {
        auto y = cells[j];
        std::sort(y.begin(), y.end());
        if (x == y) return j;
    }
    return size_t(-1);
}
std::set<std::array<size_t, 3>> face_set(std::vector<std::array<size_t, 3>> fs)
{
    std::set<std::array<size_t, 3>> r;
    for (auto f : fs) {
        std::sort(f.begin(), f.end());
        r.insert(f);
    }
    return r;
}
} // namespace

TEST_CASE("label-change-slides-3d", "[topological_offset][label_change]")
{
    const int a = 0, b = 1, c = 2;
    const auto run_face = [&](const std::vector<std::array<size_t, 4>>& cells,
                              const std::vector<int>& ty,
                              const std::set<std::array<size_t, 3>>& held) {
        wmtk::TetMesh m;
        m.init(9, cells);
        const lc::TetView view{m};
        const auto type_of = [&](size_t s) { return ty[s]; };
        const auto hf = [&](const std::array<size_t, 3>& f) {
            auto g = f;
            std::sort(g.begin(), g.end());
            return held.count(g) > 0;
        };
        return lc::face_pair_3d(
            view,
            cell_of(cells, {0, 1, 2, 3}),
            {1, 2, 3},
            b,
            type_of,
            hf,
            no_edge,
            no_vertex);
    };
    // A: the octahedron (1 and 5 opposite; equator 2, 3, 6, 7), pattern a a b | a a b
    const auto A = suspension(
        {{1, 2, 3}, {1, 3, 6}, {1, 6, 7}, {1, 7, 2}, {5, 2, 3}, {5, 3, 6}, {5, 6, 7}, {5, 7, 2}});
    std::vector<int> tyA(A.size(), b);
    for (const auto& x :
         std::vector<std::array<size_t, 3>>{{1, 2, 7}, {1, 3, 6}, {1, 6, 7}, {1, 2, 3}}) {
        for (const size_t ap : {size_t(0), size_t(4)}) tyA[cell_of(A, {ap, x[0], x[1], x[2]})] = a;
    }
    CHECK(run_face(A, tyA, face_set({{1, 2, 3}, {1, 2, 7}, {1, 6, 7}, {1, 3, 6}, {2, 3, 5}})));
    CHECK_FALSE(run_face(
        A,
        tyA,
        face_set({{1, 2, 3}, {1, 2, 7}, {0, 1, 7}, {0, 1, 6}, {1, 3, 6}, {2, 3, 5}})));
    CHECK_FALSE(run_face(
        A,
        tyA,
        face_set({{1, 2, 3}, {1, 2, 7}, {1, 6, 7}, {1, 3, 6}}))); // the surface ends at 23
    // B: the bipyramid over the 5-cycle 1, 5, 6, 7, 3 (apexes 2, 8), pattern a b c | a b c
    const auto B = suspension(
        {{2, 1, 5},
         {2, 5, 6},
         {2, 6, 7},
         {2, 7, 3},
         {2, 3, 1},
         {8, 1, 5},
         {8, 5, 6},
         {8, 6, 7},
         {8, 7, 3},
         {8, 3, 1}});
    const auto tyB = [&](bool overlap) {
        std::vector<int> ty(B.size(), a);
        for (const size_t ap : {size_t(0), size_t(4)}) {
            ty[cell_of(B, {ap, 1, 3, 8})] = b;
            ty[cell_of(B, {ap, 2, 3, 7})] = c;
            ty[cell_of(B, {ap, 2, 6, 7})] = c;
            ty[cell_of(B, {ap, 3, 7, 8})] = b;
            ty[cell_of(B, {ap, 6, 7, 8})] = c;
        }
        if (overlap) ty[cell_of(B, {4, 2, 5, 6})] = c;
        return ty;
    };
    const auto heldB =
        face_set({{1, 2, 3}, {1, 2, 5}, {2, 5, 6}, {2, 6, 7}, {2, 3, 7}, {1, 3, 8}, {3, 7, 8}});
    CHECK(run_face(B, tyB(false), heldB));
    CHECK_FALSE(run_face(B, tyB(true), heldB));

    // C: a moved corner P where a and c meet. P's link is a 16-triangle sphere (vertices 1-10), the
    // mesh its suspension (apexes P = 0, P' = 11); the pair P A q1 q2 + P N q1 q2 beside the held
    // face P q1 q2. Around the edge P q1 outside the pair a, around P q2 c, around q1 q2 b. C0: the
    // held surface crosses the a|c interface once, along the edge P z: keeps the topology. C2: plus
    // the held face P w2 z, which lies on the a|c interface: the held surface branches along P z
    // and the move changes the topology (the fourth verifier's case; a face held AND between two
    // types was counted as one separator).
    {
        const size_t P = 0, A1 = 1, N = 2, q1 = 3, q2 = 4, z = 5, u1 = 6, u2 = 7, w1 = 8, w2 = 9,
                     m1 = 10, P2 = 11;
        using Tri = std::array<size_t, 3>;
        const std::vector<Tri> upper = {
            {A1, w1, q1},
            {w1, w2, q1},
            {w2, u1, q1},
            {w2, z, u1},
            {m1, q1, u1},
            {m1, u1, z},
            {N, q1, m1}};
        const std::vector<Tri> lower = {
            {A1, w1, q2},
            {w1, w2, q2},
            {w2, u2, q2},
            {w2, z, u2},
            {N, m1, q2},
            {m1, u2, q2},
            {m1, z, u2}};
        const std::vector<Tri> pair = {{A1, q1, q2}, {N, q1, q2}};
        std::vector<std::array<size_t, 4>> C;
        std::vector<int> tyC;
        for (const auto& [ts, x] : {std::pair{upper, a}, std::pair{lower, c}, std::pair{pair, a}}) {
            for (const Tri& T : ts) {
                C.push_back({P, T[0], T[1], T[2]});
                tyC.push_back(x);
                C.push_back({P2, T[0], T[1], T[2]});
                tyC.push_back(b);
            }
        }
        const auto run_c = [&](const std::set<Tri>& held) {
            wmtk::TetMesh m;
            m.init(12, C);
            const lc::TetView view{m};
            const auto type_of = [&](size_t s) { return tyC[s]; };
            const auto hf = [&](const Tri& f) {
                auto g = f;
                std::sort(g.begin(), g.end());
                return held.count(g) > 0;
            };
            return lc::face_pair_3d(
                view,
                cell_of(C, {P, A1, q1, q2}),
                {P, q1, q2},
                b,
                type_of,
                hf,
                no_edge,
                no_vertex);
        };
        const std::vector<Tri> base = {
            {P, q1, q2},
            {P, q1, u1},
            {P, u1, z},
            {P, z, u2},
            {P, u2, q2},
            {P2, q1, q2},
            {P2, u2, q2}};
        CHECK(run_c(face_set(base)));
        auto c2 = base;
        c2.push_back({P, w2, z});
        CHECK_FALSE(run_c(face_set(c2)));
    }

    // Edge star: the four cells around the held edge 01 of the octahedron's suspension; around 0
    // outside them a, around 1 outside them b; the held curve 5-0-1-4.
    const auto run_edge = [&](const std::vector<int>& ty,
                              std::set<std::pair<size_t, size_t>> curve) {
        wmtk::TetMesh m;
        m.init(9, A);
        const lc::TetView view{m};
        const auto type_of = [&](size_t s) { return ty[s]; };
        const auto hc = [&](size_t x, size_t y) {
            return curve.count({std::min(x, y), std::max(x, y)}) > 0;
        };
        const auto nf = [](const std::array<size_t, 3>&) { return false; };
        return lc::edge_star_3d(view, 0, 1, b, type_of, nf, hc, no_vertex);
    };
    std::vector<int> tyE(A.size(), b);
    for (size_t s = 0; s < A.size(); ++s) {
        const auto& x = A[s];
        const bool has0 = std::find(x.begin(), x.end(), size_t(0)) != x.end();
        const bool has1 = std::find(x.begin(), x.end(), size_t(1)) != x.end();
        if (has0) tyE[s] = a; // the group (0 and 1) and the cells around 0
        if (!has0 && has1) tyE[s] = b;
    }
    CHECK(run_edge(tyE, {{0, 1}, {0, 5}, {1, 4}}));
    CHECK_FALSE(run_edge(tyE, {{0, 1}, {1, 4}})); // the curve ends at 0
    // the curve 5-2-0-1-4 goes on past 0 along the edge 02 of the group's boundary, which moves
    // (the fourth verifier's case E1)
    CHECK_FALSE(run_edge(tyE, {{0, 1}, {0, 2}, {2, 5}, {1, 4}}));
    auto tyE2 = tyE;
    tyE2[cell_of(A, {0, 5, 2, 3})] = c; // a third type around 0
    CHECK_FALSE(run_edge(tyE2, {{0, 1}, {0, 5}, {1, 4}}));
}

// 2D pair: the octahedron's surface (0 = +z, 5 = -z, 1 = +x, 2 = +y, 3 = -x, 4 = -y); t = 012 and n
// = 041 beside the held edge 01; around 0 outside them b, around 1 a; the held curve 3-0-1-5.
TEST_CASE("label-change-slides-2d", "[topological_offset][label_change]")
{
    const std::vector<std::array<size_t, 3>> tris =
        {{0, 1, 2}, {0, 2, 3}, {0, 3, 4}, {0, 4, 1}, {5, 1, 2}, {5, 2, 3}, {5, 3, 4}, {5, 4, 1}};
    std::vector<int> ty = {0, 1, 1, 0, 0, 0, 0, 0};
    wmtk::TriMesh m;
    m.init(6, tris);
    const lc::TriView view{m};
    const auto type_of = [&](size_t s) { return ty[s]; };
    const auto curve = [](std::set<std::pair<size_t, size_t>> c) {
        return [c](size_t x, size_t y) { return c.count({std::min(x, y), std::max(x, y)}) > 0; };
    };
    CHECK(lc::pair_2d(view, 0, 0, 1, 1, type_of, curve({{0, 1}, {0, 3}, {1, 5}}), no_vertex));
    CHECK_FALSE(
        lc::pair_2d(view, 0, 0, 1, 1, type_of, curve({{0, 1}, {1, 5}}), no_vertex)); // ends at 0
    ty[1] = 2; // a third type around 0
    CHECK_FALSE(lc::pair_2d(view, 0, 0, 1, 1, type_of, curve({{0, 1}, {0, 3}, {1, 5}}), no_vertex));
}
