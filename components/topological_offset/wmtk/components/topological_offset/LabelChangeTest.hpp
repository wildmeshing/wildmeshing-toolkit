#pragma once

// THE LABEL-CHANGE TEST (2026-11-26). The one test every operation that changes a cell's type asks:
// the label clean-up, label growth and the whole-star retreat. A cell's TYPE is what the topology
// is made of: its label and its tag set (the caller decides; the box's outside is a type of its
// own, never equal to a cell's). The STRATA are the sets of points whose incident cells have one
// given set of types: regions, the surfaces between two types, the curves and points where three or
// more meet.
//
// The invariant: if the test passes, changing cell t from its type a to type b is a homeomorphism
// of the domain that maps every stratum onto the stratum of the same types, is isotopic to the
// identity, and is the identity on every held object the caller marks (rule M). Proof: label-change
// rule, Theorem 2 (one cell), independently verified; exhaustive check: 0 false accepts over 4e8
// type assignments around one cell (3 and 4 types, 4-6 cells around an edge, the box at a face,
// edge or vertex, Delaunay stars).
//
// Why not a test per region: checking each region alone (or each two-way split of the types) misses
// the order of the types around an edge or vertex of t. MEASURED: up to 82% of what a
// one-region-at-a-time test accepts changes the topology (4 types around one cell); the
// two-way-split rule still accepts 19% wrongly with 5 cells around an edge, e.g. cells b, c, b, c
// around an edge whose face-neighbours are b and c: after the move the edge has four b|c sheets.
//
// THE RULE. A simplex of t is FIXED if the cells across t's faces through it include both a and b,
// MOVED otherwise (every face of t is moved). The move changes the strata only at t and its moved
// simplices.
//   L1  some face-neighbour of t has type a and some has type b;
//   L2  around every moved edge of t, the cells other than t change type at most once (from one
//   face-neighbour's
//       type to the other's);
//   L3  around every moved vertex v of t, the cells other than t carry only the face-neighbours'
//   types, each type's
//       cells are connected through faces at v, and no edge vx (x not a corner of t) has the type
//       change three or more times around it -- except exactly one with exactly three changes when
//       the three face-neighbours at v have three different types (the cells around v form a cone
//       over the boundary);
//   M   no moved simplex of t is marked (held curves, points and faces: a label change must never
//   change how the
//       types meet a held object -- Uday 2026-11-26: "only the construction decides the topology").
// Fixed simplices need nothing: the homeomorphism is the identity there. Neither direction is
// "close enough": a refused move may keep the topology (MEASURED: 0.04% of the correct accepts of
// the two-way-split rule, one case type, a junction sliding along an edge); that costs a step, not
// correctness.
//
// MESH CONCEPT (3D), the only queries made:
//   std::array<size_t, 4> cell_vertices(size_t c) const;
//   std::optional<size_t> cell_across(size_t c, const std::array<size_t, 3>& face) const; // nullopt: the box
//   std::vector<size_t> cells_around_vertex(size_t v) const;
//   std::vector<size_t> cells_around_edge(size_t a, size_t b) const;   // any order
// MESH CONCEPT (2D): cell_vertices -> std::array<size_t, 3>; cell_across(c, std::array<size_t, 2>
// edge);
//   cells_around_vertex(v).
// type_of(c) -> Type (equality-comparable). Marks: mark_face(std::array<size_t,3>) (3D),
// mark_edge(a, b), mark_vertex(v) -> bool, each already closed under faces (a corner of a held edge
// is marked, and so on).

#include <algorithm>
#include <array>
#include <cstddef>
#include <map>
#include <optional>
#include <vector>

namespace wmtk::components::topological_offset::label_change {

// Which part of the rule refused (for the counts and for the reason a stall reports).
enum class Refusal {
    None,
    Sides, // L1: no face-neighbour of the old type, or none of the new one
    Edge, // L2: around a moved edge (2D: corner) the type changes more than once
    Vertex, // L3: the cells around a moved vertex are not a cone
    Held // M: a held object touches a moved simplex
};

namespace detail {

inline bool refuse(Refusal* why, Refusal r)
{
    if (why) *why = r;
    return false;
}


template <typename T>
bool has(const std::vector<std::optional<T>>& s, const std::optional<T>& x)
{
    return std::find(s.begin(), s.end(), x) != s.end();
}

template <typename T>
void add(std::vector<std::optional<T>>& s, const std::optional<T>& x)
{
    if (!has(s, x)) s.push_back(x);
}

template <typename T>
bool same_set(const std::vector<std::optional<T>>& p, const std::vector<std::optional<T>>& q)
{
    if (p.size() != q.size()) return false;
    for (const auto& x : p) {
        if (!has(q, x)) return false;
    }
    return true;
}

template <size_t N>
std::array<size_t, N> sorted(std::array<size_t, N> a)
{
    std::sort(a.begin(), a.end());
    return a;
}

struct UnionFind
{
    std::vector<size_t> p;
    explicit UnionFind(size_t n)
        : p(n)
    {
        for (size_t i = 0; i < n; ++i) p[i] = i;
    }
    size_t find(size_t x)
    {
        while (p[x] != x) x = p[x] = p[p[x]];
        return x;
    }
    void join(size_t a, size_t b) { p[find(a)] = find(b); }
};

// Type changes across the faces around edge (p, q), skipping the faces of `skip` (t, or none). A
// face on the box counts as a change (a cell is never of the outside's type). Each inner face is
// seen from both of its cells and counted once.
template <typename Mesh, typename TypeOf>
int changes_around_edge_3d(
    const Mesh& m,
    size_t p,
    size_t q,
    std::optional<size_t> skip,
    TypeOf type_of)
{
    int n = 0;
    for (const size_t c : m.cells_around_edge(p, q)) {
        if (skip && c == *skip) continue;
        for (const size_t w : m.cell_vertices(c)) {
            if (w == p || w == q) continue;
            const std::optional<size_t> o = m.cell_across(c, sorted<3>({p, q, w}));
            if (!o) {
                ++n;
            } else if (!(skip && *o == *skip) && c < *o && !(type_of(c) == type_of(*o))) {
                ++n;
            }
        }
    }
    return n;
}

} // namespace detail

template <
    typename Mesh,
    typename Type,
    typename TypeOf,
    typename MarkFace,
    typename MarkEdge,
    typename MarkVertex>
bool keeps_topology_3d(
    const Mesh& m,
    const size_t t,
    const Type& b,
    TypeOf type_of,
    MarkFace mark_face,
    MarkEdge mark_edge,
    MarkVertex mark_vertex,
    Refusal* why = nullptr)
{
    using OT = std::optional<Type>;
    if (why) *why = Refusal::None;
    const Type a = type_of(t);
    if (a == b) return true;
    const std::array<size_t, 4> tv = m.cell_vertices(t);
    // phi[i]: the type across t's face opposite tv[i] (nullopt: the box)
    std::array<OT, 4> phi;
    std::array<std::array<size_t, 3>, 4> face;
    for (int i = 0; i < 4; ++i) {
        int k = 0;
        for (int j = 0; j < 4; ++j) {
            if (j != i) face[i][k++] = tv[j];
        }
        face[i] = detail::sorted<3>(face[i]);
        const std::optional<size_t> o = m.cell_across(t, face[i]);
        phi[i] = o ? OT(type_of(*o)) : OT();
    }
    // L1
    bool has_a = false, has_b = false;
    for (const OT& x : phi) {
        has_a |= x == OT(a);
        has_b |= x == OT(b);
    }
    if (!has_a || !has_b) return detail::refuse(why, Refusal::Sides);
    // M on the faces (all moved)
    for (int i = 0; i < 4; ++i) {
        if (mark_face(face[i])) return detail::refuse(why, Refusal::Held);
    }
    const auto fixed = [&](const std::vector<OT>& P) {
        return detail::has(P, OT(a)) && detail::has(P, OT(b));
    };
    // edges: the faces through edge (i, j) are those opposite the other two corners
    for (int i = 0; i < 4; ++i) {
        for (int j = i + 1; j < 4; ++j) {
            std::vector<OT> P;
            for (int k = 0; k < 4; ++k) {
                if (k != i && k != j) detail::add(P, phi[k]);
            }
            if (fixed(P)) continue;
            if (mark_edge(tv[i], tv[j])) return detail::refuse(why, Refusal::Held);
            // L2: runs along the open ring = 1 + changes
            if (detail::changes_around_edge_3d(m, tv[i], tv[j], std::optional<size_t>(t), type_of) >
                1)
                return detail::refuse(why, Refusal::Edge);
        }
    }
    // vertices
    for (int i = 0; i < 4; ++i) {
        std::vector<OT> P;
        for (int k = 0; k < 4; ++k) {
            if (k != i) detail::add(P, phi[k]);
        }
        if (fixed(P)) continue;
        const size_t v = tv[i];
        if (mark_vertex(v)) return detail::refuse(why, Refusal::Held);
        // L3(i): the types at v other than t's, the box included, are exactly P
        std::vector<size_t> cs;
        for (const size_t c : m.cells_around_vertex(v)) {
            if (c != t) cs.push_back(c);
        }
        std::map<size_t, size_t> idx;
        for (size_t q = 0; q < cs.size(); ++q) idx[cs[q]] = q;
        std::vector<OT> T0;
        bool on_box = false; // the outside touches v: through a face of t or of another cell
        for (int k = 0; k < 4; ++k) {
            if (k != i && !phi[k]) on_box = true;
        }
        detail::UnionFind uf(cs.size());
        for (const size_t c : cs) {
            detail::add(T0, OT(type_of(c)));
            const std::array<size_t, 4> cv = m.cell_vertices(c);
            for (int s = 0; s < 4; ++s) {
                if (cv[s] == v) continue;
                std::array<size_t, 3> f;
                int k = 0;
                for (int r = 0; r < 4; ++r) {
                    if (r != s) f[k++] = cv[r];
                }
                const std::optional<size_t> o = m.cell_across(c, detail::sorted<3>(f));
                if (!o) {
                    on_box = true;
                } else if (*o != t && type_of(c) == type_of(*o)) {
                    uf.join(idx.at(c), idx.at(*o));
                }
            }
        }
        if (on_box) detail::add(T0, OT());
        if (!detail::same_set(T0, P)) return detail::refuse(why, Refusal::Vertex);
        // L3(ii): one region per type (the outside, when present, is one region)
        size_t regions = on_box ? 1 : 0;
        for (size_t q = 0; q < cs.size(); ++q) {
            if (uf.find(q) == q) ++regions;
        }
        if (regions != P.size()) return detail::refuse(why, Refusal::Vertex);
        // L3(iii): junctions at the edges vx, x not a corner of t
        std::vector<size_t> xs;
        for (const size_t c : cs) {
            for (const size_t x : m.cell_vertices(c)) {
                if (x != v && std::find(tv.begin(), tv.end(), x) == tv.end() &&
                    std::find(xs.begin(), xs.end(), x) == xs.end())
                    xs.push_back(x);
            }
        }
        int junctions = 0, junctions3 = 0;
        for (const size_t x : xs) {
            const int ch = detail::changes_around_edge_3d(m, v, x, std::nullopt, type_of);
            if (ch >= 3) {
                ++junctions;
                junctions3 += ch == 3 ? 1 : 0;
            }
        }
        if (P.size() <= 2 && junctions != 0) return detail::refuse(why, Refusal::Vertex);
        if (P.size() == 3 && !(junctions == 1 && junctions3 == 1))
            return detail::refuse(why, Refusal::Vertex);
    }
    return true;
}

// 2D twin: t a triangle; faces become edges, edges become vertices; there is no L3.
template <typename Mesh, typename Type, typename TypeOf, typename MarkEdge, typename MarkVertex>
bool keeps_topology_2d(
    const Mesh& m,
    const size_t t,
    const Type& b,
    TypeOf type_of,
    MarkEdge mark_edge,
    MarkVertex mark_vertex,
    Refusal* why = nullptr)
{
    using OT = std::optional<Type>;
    if (why) *why = Refusal::None;
    const Type a = type_of(t);
    if (a == b) return true;
    const std::array<size_t, 3> tv = m.cell_vertices(t);
    std::array<OT, 3> phi;
    std::array<std::array<size_t, 2>, 3> edge;
    for (int i = 0; i < 3; ++i) {
        int k = 0;
        for (int j = 0; j < 3; ++j) {
            if (j != i) edge[i][k++] = tv[j];
        }
        edge[i] = detail::sorted<2>(edge[i]);
        const std::optional<size_t> o = m.cell_across(t, edge[i]);
        phi[i] = o ? OT(type_of(*o)) : OT();
    }
    bool has_a = false, has_b = false;
    for (const OT& x : phi) {
        has_a |= x == OT(a);
        has_b |= x == OT(b);
    }
    if (!has_a || !has_b) return detail::refuse(why, Refusal::Sides);
    for (int i = 0; i < 3; ++i) {
        if (mark_edge(edge[i][0], edge[i][1])) return detail::refuse(why, Refusal::Held);
    }
    for (int i = 0; i < 3; ++i) {
        std::vector<OT> P;
        for (int k = 0; k < 3; ++k) {
            if (k != i) detail::add(P, phi[k]);
        }
        if (detail::has(P, OT(a)) && detail::has(P, OT(b))) continue;
        const size_t v = tv[i];
        if (mark_vertex(v)) return detail::refuse(why, Refusal::Held);
        // L2: the triangles around v other than t change type at most once
        int changes = 0;
        for (const size_t c : m.cells_around_vertex(v)) {
            if (c == t) continue;
            for (const size_t w : m.cell_vertices(c)) {
                if (w == v) continue;
                const std::optional<size_t> o = m.cell_across(c, detail::sorted<2>({v, w}));
                if (!o) {
                    ++changes;
                } else if (*o != t && c < *o && !(type_of(c) == type_of(*o))) {
                    ++changes;
                }
            }
        }
        if (changes > 1) return detail::refuse(why, Refusal::Edge);
    }
    return true;
}

} // namespace wmtk::components::topological_offset::label_change
