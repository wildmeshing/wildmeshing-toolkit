#pragma once

// THE LABEL-CHANGE TEST FOR A BALL OF CELLS (2026-11-27). The whole-star retreat changes a group H
// of cells in one step: every cell of H has one type a and all of them change to type b. The test
// is the one-cell test of LabelChangeTest.hpp with the cell t replaced by the ball H.
//
// The invariant: if the test passes, changing H from a to b is a homeomorphism of the domain that
// maps every stratum onto the stratum of the same types, is isotopic to the identity, and is the
// identity on every held object the caller marks. Proof: label-change rule, Theorem 3
// (proof_theorem3_ball.md), independently verified: 0 false accepts over ~5e8 type assignments
// (balls of 1 to 10 cells in five small 3-spheres, 3 and 4 types), and the proof's construction
// built end to end on ~930 accepted cases.
//
// MEASURED against the verified checker's rule (ballcheck.cpp, BallRules: S, L2, L3) on its 12
// test 3-spheres: 0 disagreements in 9.6e6 random cases (1.5e6 accepted; H the cells around a
// vertex or an edge, or 1 to 12 face-connected cells), and in 3.1e6 more with the box removed as
// here. Rule M against the topology of types and held objects computed from scratch: 0 changes in
// 1.59e6 accepted moves with 1 to 4 held simplices near H (1.52e6 of them with a held simplex on a
// fixed boundary simplex); without the inside-H part of M, 11,550 accepted moves changed it.
//
// SETTING. The BOUNDARY FACES of H are the faces with a cell of H on exactly one side; phi(f) is
// the type of the cell across boundary face f, outside H. For a simplex s of the boundary, Phi(s)
// is the set of phi(f) over the boundary faces f through s. s is FIXED if Phi(s) contains both a
// and b, MOVED otherwise; every boundary face is moved. A, B and O are the closed unions of the
// boundary faces with phi = a, phi = b, and phi = any other type.
//
// THE RULE (L-ball).
//   Ball  the boundary faces form a connected closed 2-manifold of Euler characteristic 2 (a
//         2-sphere, so H is a 3-ball), and no face of H lies on the box: the box counts as held;
//   S     the boundary faces border a, b and at most one other type c; A and B are disks; either O
//         is empty, or O is a disk and A^B, A^O, B^O are arcs (one edge or more) with the same two
//         ends and no other common point. For one cell, S holds whenever L1 does. For a ball the
//         proof uses it twice (Theorem 3, Step 1): every fixed vertex lies on a fixed edge, and
//         around a moved vertex the boundary types switch 0 or 2 times;
//   L2    around every moved boundary edge, the cells outside H change type at most once;
//   L3    around every moved boundary vertex v, the cells outside H carry exactly the types of
//         Phi(v), each type's cells are connected through faces at v, and no edge vx with no cell
//         of H around it has the type change three or more times around it (Phi(v) holds at most
//         two types, so the one-cell exception for a junction never applies);
//   M     the held objects meet H only in fixed boundary simplices: no boundary face, no moved
//         boundary edge or vertex, and no simplex inside H (a face between two cells of H, an edge
//         or vertex of H off the boundary) is marked. The inside matters (third verifier,
//         2026-11-26: M first stated without it was false): a held point at the centre of a vertex
//         star, or a held face between two cells of H, has the type set {a} before and {b} after,
//         so no homeomorphism keeps it fixed.
// Fixed boundary simplices need nothing: the homeomorphism is the identity there. For H = one cell
// the rule is the one-cell rule, except that a face on the box refuses here.
//
// MESH CONCEPT, type_of and the marks: as LabelChangeTest.hpp (3D); the marks are closed under
// faces. Type needs only ==.

#include "LabelChangeTest.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <vector>

namespace wmtk::components::topological_offset::label_change {

namespace detail {

// Type changes around edge (p, q) among the cells outside H: across a face between two cells
// outside H whose types differ, and across a face on the box (no cell has the outside's type).
// Faces with a cell of H on either side are skipped: around a boundary edge this counts the changes
// along the open fan of outer cells, around an edge with no cell of H the changes around the full
// cycle. Each inner face is seen from both of its cells and counted once.
template <typename Mesh, typename InH, typename TypeOf>
int changes_outside_around_edge_3d(const Mesh& m, size_t p, size_t q, InH in_h, TypeOf type_of)
{
    int n = 0;
    for (const size_t c : m.cells_around_edge(p, q)) {
        if (in_h(c)) continue;
        for (const size_t w : m.cell_vertices(c)) {
            if (w == p || w == q) continue;
            const std::optional<size_t> o = m.cell_across(c, sorted<3>({p, q, w}));
            if (!o) {
                ++n;
            } else if (!in_h(*o) && c < *o && !(type_of(c) == type_of(*o))) {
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
bool keeps_topology_ball_3d(
    const Mesh& m,
    const std::vector<size_t>& H_in,
    const Type& b,
    TypeOf type_of,
    MarkFace mark_face,
    MarkEdge mark_edge,
    MarkVertex mark_vertex,
    Refusal* why = nullptr)
{
    using OT = std::optional<Type>;
    using Edge = std::array<size_t, 2>;
    using Face = std::array<size_t, 3>;
    if (why) *why = Refusal::None;
    if (H_in.empty()) return true;
    std::vector<size_t> H = H_in;
    std::sort(H.begin(), H.end());
    H.erase(std::unique(H.begin(), H.end()), H.end());
    const auto in_h = [&](size_t c) { return std::binary_search(H.begin(), H.end(), c); };
    // The rule is stated for one old type a.
    const Type a = type_of(H[0]);
    for (const size_t c : H) {
        if (!(type_of(c) == a)) return detail::refuse(why, Refusal::Sides);
    }
    if (a == b) return true;

    // The boundary faces with the type across each, and the faces between two cells of H.
    std::vector<Face> bf, inner_faces;
    std::vector<Type> phi;
    for (const size_t c : H) {
        const std::array<size_t, 4> cv = m.cell_vertices(c);
        for (int s = 0; s < 4; ++s) {
            Face f;
            int k = 0;
            for (int r = 0; r < 4; ++r) {
                if (r != s) f[k++] = cv[r];
            }
            f = detail::sorted<3>(f);
            const std::optional<size_t> o = m.cell_across(c, f);
            if (!o) return detail::refuse(why, Refusal::Held); // the box is held
            if (in_h(*o)) {
                if (c < *o) inner_faces.push_back(f);
                continue;
            }
            bf.push_back(f);
            phi.push_back(type_of(*o));
        }
    }

    // Ball: every boundary edge in exactly two boundary faces, one cycle of boundary faces around
    // every boundary vertex (a closed 2-manifold), connected, V - E + F = 2: a 2-sphere, which
    // bounds a 3-ball on the side away from the box (Alexander).
    std::map<Edge, std::vector<size_t>> edge_faces; // boundary edge -> its boundary faces
    std::map<size_t, std::vector<size_t>> vertex_faces; // boundary vertex -> its boundary faces
    for (size_t i = 0; i < bf.size(); ++i) {
        for (int r = 0; r < 3; ++r) {
            vertex_faces[bf[i][r]].push_back(i);
            for (int s = r + 1; s < 3; ++s) edge_faces[{{bf[i][r], bf[i][s]}}].push_back(i);
        }
    }
    for (const auto& ef : edge_faces) {
        if (ef.second.size() != 2) return detail::refuse(why, Refusal::Sides);
    }
    if (long(vertex_faces.size()) - long(edge_faces.size()) + long(bf.size()) != 2)
        return detail::refuse(why, Refusal::Sides);
    detail::UnionFind connected(bf.size());
    for (const auto& ef : edge_faces) connected.join(ef.second[0], ef.second[1]);
    for (size_t i = 0; i < bf.size(); ++i) {
        if (connected.find(i) != connected.find(0)) return detail::refuse(why, Refusal::Sides);
    }
    for (const auto& vf : vertex_faces) {
        const size_t v = vf.first;
        const std::vector<size_t>& fs = vf.second;
        detail::UnionFind cycle(fs.size());
        for (size_t k = 0; k < fs.size(); ++k) {
            for (const size_t x : bf[fs[k]]) {
                if (x == v) continue;
                const std::vector<size_t>& two = edge_faces.at(detail::sorted<2>({v, x}));
                const size_t other = two[0] == fs[k] ? two[1] : two[0];
                cycle.join(k, size_t(std::find(fs.begin(), fs.end(), other) - fs.begin()));
            }
        }
        for (size_t k = 0; k < fs.size(); ++k) {
            if (cycle.find(k) != cycle.find(0)) return detail::refuse(why, Refusal::Sides);
        }
    }

    // S: the faces bordering a, b and the other type.
    std::vector<size_t> A, B, O;
    OT c;
    for (size_t i = 0; i < bf.size(); ++i) {
        if (phi[i] == a) {
            A.push_back(i);
        } else if (phi[i] == b) {
            B.push_back(i);
        } else {
            if (!c) c = phi[i];
            if (!(*c == phi[i])) return detail::refuse(why, Refusal::Sides); // a fourth type
            O.push_back(i);
        }
    }
    const auto closure =
        [&](const std::vector<size_t>& F, std::set<size_t>& vs, std::set<Edge>& es) {
            for (const size_t i : F) {
                for (int r = 0; r < 3; ++r) {
                    vs.insert(bf[i][r]);
                    for (int s = r + 1; s < 3; ++s) es.insert({{bf[i][r], bf[i][s]}});
                }
            }
        };
    // A disk: on the 2-sphere a nonempty union F of faces is a disk iff it is connected through
    // edges and V - E + F = 1. (Cut F apart at the vertices where it touches itself: the pieces
    // form one connected planar surface with h >= 1 boundary circles, so V - E + F = 2 - h -
    // (number of cuts), which is 1 only for h = 1 and no cuts. The checker's extra test, a boundary
    // that is one cycle of degree-2 vertices, follows.)
    const auto disk = [&](const std::vector<size_t>& F) {
        if (F.empty()) return false;
        std::set<size_t> vs;
        std::set<Edge> es;
        closure(F, vs, es);
        if (long(vs.size()) - long(es.size()) + long(F.size()) != 1) return false;
        detail::UnionFind u(F.size());
        std::map<Edge, size_t> first;
        for (size_t k = 0; k < F.size(); ++k) {
            for (int r = 0; r < 3; ++r) {
                for (int s = r + 1; s < 3; ++s) {
                    const auto it = first.emplace(Edge{{bf[F[k]][r], bf[F[k]][s]}}, k).first;
                    u.join(k, it->second);
                }
            }
        }
        for (size_t k = 0; k < F.size(); ++k) {
            if (u.find(k) != u.find(0)) return false;
        }
        return true;
    };
    // An arc: the common part of the closures of F1 and F2 is one path of one edge or more, with no
    // common vertex off it. Returns its vertices and its two ends (sorted).
    const auto arc = [&](const std::vector<size_t>& F1,
                         const std::vector<size_t>& F2,
                         std::set<size_t>& vs,
                         Edge& ends) {
        std::set<size_t> v1, v2;
        std::set<Edge> e1, e2;
        closure(F1, v1, e1);
        closure(F2, v2, e2);
        std::vector<Edge> es;
        std::set_intersection(
            v1.begin(),
            v1.end(),
            v2.begin(),
            v2.end(),
            std::inserter(vs, vs.end()));
        std::set_intersection(e1.begin(), e1.end(), e2.begin(), e2.end(), std::back_inserter(es));
        if (es.empty() || vs.size() != es.size() + 1) return false;
        std::map<size_t, std::vector<size_t>> nb;
        for (const Edge& e : es) {
            nb[e[0]].push_back(e[1]);
            nb[e[1]].push_back(e[0]);
        }
        if (nb.size() != vs.size()) return false; // a common vertex on no common edge
        std::vector<size_t> one;
        for (const auto& x : nb) {
            if (x.second.size() > 2) return false;
            if (x.second.size() == 1) one.push_back(x.first);
        }
        if (one.size() != 2) return false;
        // walk the path from one end: it must reach every common vertex (no separate cycle)
        size_t prev = one[0], cur = one[0], seen = 1;
        while (true) {
            const std::vector<size_t>& n = nb.at(cur);
            const size_t next = n[0] != prev ? n[0] : (n.size() > 1 ? n[1] : prev);
            if (next == prev) break;
            prev = cur;
            cur = next;
            ++seen;
        }
        if (seen != vs.size()) return false;
        ends = Edge{{one[0], one[1]}};
        return true;
    };
    if (A.empty() || B.empty() || !disk(A) || !disk(B)) return detail::refuse(why, Refusal::Sides);
    if (!O.empty()) {
        if (!disk(O)) return detail::refuse(why, Refusal::Sides);
        std::set<size_t> vab, vao, vbo;
        Edge g1, g2, g3;
        if (!arc(A, B, vab, g1) || !arc(A, O, vao, g2) || !arc(B, O, vbo, g3) || g1 != g2 ||
            g1 != g3)
            return detail::refuse(why, Refusal::Sides);
        const auto end = [&](size_t v) { return v == g1[0] || v == g1[1]; };
        for (const size_t v : vab) {
            if (!end(v) && (vao.count(v) || vbo.count(v)))
                return detail::refuse(why, Refusal::Sides);
        }
        for (const size_t v : vao) {
            if (!end(v) && vbo.count(v)) return detail::refuse(why, Refusal::Sides);
        }
    }

    // M on the boundary faces (all moved) and inside H.
    for (const Face& f : bf) {
        if (mark_face(f)) return detail::refuse(why, Refusal::Held);
    }
    for (const Face& f : inner_faces) {
        if (mark_face(f)) return detail::refuse(why, Refusal::Held);
    }
    for (const size_t cell : H) {
        const std::array<size_t, 4> cv = m.cell_vertices(cell);
        for (int r = 0; r < 4; ++r) {
            if (!vertex_faces.count(cv[r]) && mark_vertex(cv[r]))
                return detail::refuse(why, Refusal::Held);
            for (int s = r + 1; s < 4; ++s) {
                const Edge e = detail::sorted<2>({cv[r], cv[s]});
                if (!edge_faces.count(e) && mark_edge(e[0], e[1]))
                    return detail::refuse(why, Refusal::Held);
            }
        }
    }

    // boundary edges: fixed when their two faces border a and b
    for (const auto& ef : edge_faces) {
        const Type& x = phi[ef.second[0]];
        const Type& y = phi[ef.second[1]];
        if ((x == a && y == b) || (x == b && y == a)) continue;
        if (mark_edge(ef.first[0], ef.first[1])) return detail::refuse(why, Refusal::Held);
        // L2: runs along the open fan of outer cells = 1 + changes
        if (detail::changes_outside_around_edge_3d(m, ef.first[0], ef.first[1], in_h, type_of) > 1)
            return detail::refuse(why, Refusal::Edge);
    }

    // boundary vertices
    for (const auto& vf : vertex_faces) {
        const size_t v = vf.first;
        std::vector<OT> P;
        for (const size_t i : vf.second) detail::add(P, OT(phi[i]));
        if (detail::has(P, OT(a)) && detail::has(P, OT(b))) continue;
        if (mark_vertex(v)) return detail::refuse(why, Refusal::Held);
        // L3(i): the types at v outside H, the box included, are exactly P (P never holds the box:
        // a face of H on the box refused above)
        std::vector<size_t> cs;
        for (const size_t cell : m.cells_around_vertex(v)) {
            if (!in_h(cell)) cs.push_back(cell);
        }
        std::map<size_t, size_t> idx;
        for (size_t q = 0; q < cs.size(); ++q) idx[cs[q]] = q;
        std::vector<OT> T0;
        bool on_box = false;
        detail::UnionFind uf(cs.size());
        for (const size_t cell : cs) {
            detail::add(T0, OT(type_of(cell)));
            const std::array<size_t, 4> cv = m.cell_vertices(cell);
            for (int s = 0; s < 4; ++s) {
                if (cv[s] == v) continue;
                Face f;
                int k = 0;
                for (int r = 0; r < 4; ++r) {
                    if (r != s) f[k++] = cv[r];
                }
                const std::optional<size_t> o = m.cell_across(cell, detail::sorted<3>(f));
                if (!o) {
                    on_box = true;
                } else if (!in_h(*o) && type_of(cell) == type_of(*o)) {
                    uf.join(idx.at(cell), idx.at(*o));
                }
            }
        }
        if (on_box) detail::add(T0, OT());
        if (!detail::same_set(T0, P)) return detail::refuse(why, Refusal::Vertex);
        // L3(ii): one region per type
        size_t regions = 0;
        for (size_t q = 0; q < cs.size(); ++q) {
            if (uf.find(q) == q) ++regions;
        }
        if (regions != P.size()) return detail::refuse(why, Refusal::Vertex);
        // L3(iii): no edge vx outside H (no cell of H at it) with 3+ type changes around it
        std::vector<size_t> xs;
        for (const size_t cell : cs) {
            for (const size_t x : m.cell_vertices(cell)) {
                if (x != v && std::find(xs.begin(), xs.end(), x) == xs.end()) xs.push_back(x);
            }
        }
        for (const size_t x : xs) {
            bool any_h = false;
            for (const size_t cell : m.cells_around_edge(v, x)) any_h |= in_h(cell);
            if (any_h) continue;
            if (detail::changes_outside_around_edge_3d(m, v, x, in_h, type_of) >= 3)
                return detail::refuse(why, Refusal::Vertex);
        }
    }
    return true;
}

} // namespace wmtk::components::topological_offset::label_change
