#pragma once

// SLIDES (2026-11-26): the crossing of the front with a held object moves only by a group move. A
// held object that meets the front at a point (a curve) or along a curve (a surface) keeps that
// contact's shape: no homeomorphism maps a point onto a segment, so the front may never run along a
// held object (Uday 2026-11-26). One cell next to the held object can therefore never change alone
// (rule M of LabelChangeTest.hpp refuses it); the cells on both sides of the held object change
// together, and the crossing jumps across them in one step. Three group moves, each proven to map
// every stratum of types and held objects onto itself (Theorem 4, slides; the model method, exact
// enumeration):
//   pair_2d       the two triangles beside a held edge e = vw (2D held curve);
//   face_pair_3d  the two cells beside a held face f (3D held surface);
//   edge_star_3d  all the cells around a held edge e = vw (3D held curve).
// MEASURED (model enumeration): of 200 2D patterns 2 keep the topology, of 472 face-pair classes 3
// (used here), of 260 (1,890) edge-star classes with 3 (4) cells around e 1 each -- exactly the
// patterns these functions accept: around each end (edge) of the held simplex the cells outside the
// group have one type, the old and the new type both occur, and the held object goes on past every
// end. Everything else is refused.
//
// HELD KINDS. held_face(f) (3D) / held_edge(a, b) (2D): the held objects of codimension 1 (surfaces / curves);
// held_curve_edge(a, b) (3D): an edge held by itself (a held curve), not only as an edge of a held
// face; held_point(v): a vertex held by itself (an anchor), not only as a corner of a held edge or
// face. Mesh concept: as LabelChangeTest.hpp.

#include "LabelChangeTest.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <set>
#include <vector>

namespace wmtk::components::topological_offset::label_change {

namespace detail {

template <typename Mesh>
std::optional<size_t> across(const Mesh& m, size_t c, std::array<size_t, 3> f)
{
    return m.cell_across(c, sorted<3>(f));
}

template <typename Mesh>
std::optional<size_t> across2(const Mesh& m, size_t c, std::array<size_t, 2> e)
{
    return m.cell_across(c, sorted<2>(e));
}

// The held faces around edge (p, q) other than those in `skip`; -1 if a face around it is on the
// box.
template <typename Mesh, typename HeldFace>
int held_faces_around_edge(
    const Mesh& m,
    size_t p,
    size_t q,
    const std::vector<std::array<size_t, 3>>& skip,
    HeldFace held_face)
{
    std::set<std::array<size_t, 3>> seen;
    for (const size_t c : m.cells_around_edge(p, q)) {
        for (const size_t w : m.cell_vertices(c)) {
            if (w == p || w == q) continue;
            const std::array<size_t, 3> f = sorted<3>({p, q, w});
            if (!m.cell_across(c, f)) return -1;
            if (std::find(skip.begin(), skip.end(), f) == skip.end()) seen.insert(f);
        }
    }
    int n = 0;
    for (const auto& f : seen) n += held_face(f) ? 1 : 0;
    return n;
}

// The decorated cone at a boundary vertex v of a group H (3D): the cells around v outside H, with
// held faces counted as separators like a change of type. Lemma 2 of the one-cell proof, read with
// the held surface's trace: one region per run of the boundary circle (runs end at a change of type
// or where the held surface goes on), and inside, no point where three or more separators meet --
// except exactly one, where all k of them meet, when k >= 3.
template <typename Mesh, typename TypeOf, typename InH, typename HeldFace>
bool decorated_cone_3d(const Mesh& m, size_t v, InH in_h, TypeOf type_of, HeldFace held_face)
{
    using Type = decltype(type_of(size_t(0)));
    std::vector<size_t> cs;
    for (const size_t c : m.cells_around_vertex(v)) {
        if (!in_h(c)) cs.push_back(c);
    }
    std::vector<std::optional<Type>> T0, Phi;
    std::map<size_t, size_t> idx;
    for (size_t q = 0; q < cs.size(); ++q) idx[cs[q]] = q;
    UnionFind uf(cs.size());
    int k = 0; // separators on the boundary circle
    std::set<size_t> boundary_x; // vertices x with vx on the group's boundary
    for (const size_t c : cs) {
        add(T0, std::optional<Type>(type_of(c)));
        const std::array<size_t, 4> cv = m.cell_vertices(c);
        for (int s = 0; s < 4; ++s) {
            if (cv[s] == v) continue;
            std::array<size_t, 3> f;
            int j = 0;
            for (int r = 0; r < 4; ++r) {
                if (r != s) f[j++] = cv[r];
            }
            f = sorted<3>(f);
            const std::optional<size_t> o = m.cell_across(c, f);
            if (!o) return false; // the box: not modelled here
            if (in_h(*o)) {
                add(Phi, std::optional<Type>(type_of(c)));
                continue;
            }
            // Every arm of the cone carries the label of its boundary mark, and a boundary mark is
            // either a change of type or the held surface going on (between cells of one type),
            // never both: a face that is held AND between two types lies on no arm. Counted as one
            // separator it passed the counts below (fourth verifier, 2026-11-26: a held face on the
            // type interface at a moved corner, 775 false accepts in 43,000 random trials).
            if (!(type_of(c) == type_of(*o)) && held_face(f)) return false;
            if (!(type_of(c) == type_of(*o)) || held_face(f)) continue;
            uf.join(idx.at(c), idx.at(*o));
        }
    }
    if (!same_set(T0, Phi)) return false;
    // the boundary points: edges vx between a cell of H and a cell outside
    std::set<size_t> xs;
    for (const size_t c : cs) {
        for (const size_t x : m.cell_vertices(c)) {
            if (x != v) xs.insert(x);
        }
    }
    int junctions = 0, junction_k = 0;
    for (const size_t x : xs) {
        bool any_h = false, any_out = false;
        for (const size_t c : m.cells_around_edge(v, x)) {
            (in_h(c) ? any_h : any_out) = true;
        }
        // separators around vx: changes of type or held faces, between two cells outside H
        int sep = 0;
        std::optional<Type> first_h_type[2];
        int nh = 0;
        for (const size_t c : m.cells_around_edge(v, x)) {
            for (const size_t w : m.cell_vertices(c)) {
                if (w == v || w == x) continue;
                const std::array<size_t, 3> f = sorted<3>({v, x, w});
                const std::optional<size_t> o = m.cell_across(c, f);
                if (!o) return false;
                if (in_h(c) && !in_h(*o)) {
                    if (nh < 2) first_h_type[nh] = type_of(*o);
                    ++nh;
                }
                if (in_h(c) || in_h(*o) || !(c < *o)) continue;
                if (!(type_of(c) == type_of(*o)) || held_face(f)) ++sep;
            }
        }
        if (any_h && any_out) {
            // a boundary point: a separator if the two faces of the group at vx border different
            // types, plus the separators along its outer fan (at most one: L2 read with held faces)
            if (sep > 1) return false;
            if (nh == 2 && !(first_h_type[0] == first_h_type[1])) {
                if (sep != 1) return false; // the type switch is the fan's one separator
                ++k;
            } else {
                k += sep;
            }
        } else if (!any_h) {
            if (sep == 1) return false; // a held surface ending inside: not a cone
            if (sep >= 3) {
                ++junctions;
                junction_k = sep;
            }
        }
    }
    // every region reaches the group (no island enclosed by separators), and one region per run
    std::set<size_t> roots, reaching;
    for (size_t q = 0; q < cs.size(); ++q) {
        roots.insert(uf.find(q));
        const std::array<size_t, 4> cv = m.cell_vertices(cs[q]);
        for (int s = 0; s < 4; ++s) {
            if (cv[s] == v) continue;
            std::array<size_t, 3> f;
            int j = 0;
            for (int r = 0; r < 4; ++r) {
                if (r != s) f[j++] = cv[r];
            }
            const std::optional<size_t> o = m.cell_across(cs[q], sorted<3>(f));
            if (o && in_h(*o)) reaching.insert(uf.find(q));
        }
    }
    if (reaching != roots) return false;
    const size_t regions = roots.size();
    if (regions != size_t(std::max(k, 1))) return false;
    if (k <= 2) return junctions == 0;
    return junctions == 1 && junction_k == k;
}

} // namespace detail

// (F3) cells t and n, the cell across t's held face f, both of type a, change to type b together.
template <
    typename Mesh,
    typename Type,
    typename TypeOf,
    typename HeldFace,
    typename HeldCurveEdge,
    typename HeldPoint>
bool face_pair_3d(
    const Mesh& m,
    const size_t t,
    const std::array<size_t, 3>& f_in,
    const Type& b,
    TypeOf type_of,
    HeldFace held_face,
    HeldCurveEdge held_curve_edge,
    HeldPoint held_point)
{
    const std::array<size_t, 3> f = detail::sorted<3>(f_in);
    if (!held_face(f)) return false;
    const std::optional<size_t> on = m.cell_across(t, f);
    if (!on) return false;
    const size_t n = *on;
    const Type a = type_of(t);
    if (!(type_of(n) == a) || a == b) return false;
    const auto in_h = [&](size_t c) { return c == t || c == n; };
    const auto apex = [&](size_t c) {
        for (const size_t x : m.cell_vertices(c)) {
            if (std::find(f.begin(), f.end(), x) == f.end()) return x;
        }
        return size_t(-1);
    };
    const size_t at = apex(t), an = apex(n);
    // The pair must be full (no simplex of the mesh on its vertices outside it): an edge joining
    // the two apexes would add pieces the proof's gluing does not have (Theorem 4, Step 1).
    for (const size_t c : m.cells_around_vertex(at)) {
        const std::array<size_t, 4> cv = m.cell_vertices(c);
        if (std::find(cv.begin(), cv.end(), an) != cv.end()) return false;
    }
    // the types across the boundary faces; through each edge of f the two must agree
    std::array<std::optional<Type>, 3> x;
    for (int i = 0; i < 3; ++i) {
        const size_t p = f[i], q = f[(i + 1) % 3];
        const std::array<size_t, 3> ft = detail::sorted<3>({at, p, q}),
                                    fn = detail::sorted<3>({an, p, q});
        if (held_face(ft) || held_face(fn)) return false;
        const std::optional<size_t> ot = m.cell_across(t, ft), on2 = m.cell_across(n, fn);
        if (!ot || !on2) return false;
        if (!(type_of(*ot) == type_of(*on2))) return false;
        x[i] = type_of(*ot);
    }
    bool has_a = false, has_b = false;
    for (const auto& y : x) {
        has_a |= *y == a;
        has_b |= *y == b;
    }
    if (!has_a || !has_b) return false;
    // each edge of f: the cells around it outside the pair of its one type, one held face going on,
    // not a held curve
    for (int i = 0; i < 3; ++i) {
        const size_t p = f[i], q = f[(i + 1) % 3];
        if (held_curve_edge(p, q)) return false;
        for (const size_t c : m.cells_around_edge(p, q)) {
            if (!in_h(c) && !(type_of(c) == *x[i])) return false;
        }
        const std::array<size_t, 3> ft = detail::sorted<3>({at, p, q}),
                                    fn = detail::sorted<3>({an, p, q});
        if (detail::held_faces_around_edge(m, p, q, {f, ft, fn}, held_face) != 1) return false;
    }
    // the corners of f: where the two edges' types differ by a and b, fixed (nothing asked);
    // otherwise the decorated cone, no held point, no held curve through it
    for (int i = 0; i < 3; ++i) {
        const size_t p = f[i];
        const std::optional<Type> x1 = x[(i + 2) % 3],
                                  x2 = x[i]; // edges (f[i-1], p) and (p, f[i+1])
        if ((*x1 == a && *x2 == b) || (*x1 == b && *x2 == a)) continue;
        if (held_point(p)) return false;
        for (const size_t c : m.cells_around_vertex(p)) {
            for (const size_t y : m.cell_vertices(c)) {
                if (y != p && held_curve_edge(p, y)) return false;
            }
        }
        if (!detail::decorated_cone_3d(m, p, in_h, type_of, held_face)) return false;
    }
    // the other boundary simplices: the edges (apex, corner) where the two faces differ by a and b
    // are fixed; otherwise the one-cell rule's L2 and M; the apexes see all three types, a and b
    // among them: fixed
    for (const size_t ap : {at, an}) {
        for (int i = 0; i < 3; ++i) {
            const size_t p = f[i];
            const std::optional<Type> x1 = x[(i + 2) % 3], x2 = x[i];
            if ((*x1 == a && *x2 == b) || (*x1 == b && *x2 == a)) continue;
            if (held_curve_edge(ap, p)) return false;
            const std::array<size_t, 3> f1 = detail::sorted<3>({ap, f[(i + 2) % 3], p});
            const std::array<size_t, 3> f2 = detail::sorted<3>({ap, p, f[(i + 1) % 3]});
            if (detail::held_faces_around_edge(m, ap, p, {f1, f2}, held_face) != 0) return false;
            // L2: around the edge, the cells outside the pair change type at most once
            int changes = 0;
            for (const size_t c : m.cells_around_edge(ap, p)) {
                if (in_h(c)) continue;
                for (const size_t w : m.cell_vertices(c)) {
                    if (w == ap || w == p) continue;
                    const std::optional<size_t> o = m.cell_across(c, detail::sorted<3>({ap, p, w}));
                    if (!o) return false;
                    if (!in_h(*o) && c < *o && !(type_of(c) == type_of(*o))) ++changes;
                }
            }
            if (changes > 1) return false;
        }
    }
    return true;
}

// (E3) all the cells around the held edge e = vw, all of type a, change to type b together.
template <
    typename Mesh,
    typename Type,
    typename TypeOf,
    typename HeldFace,
    typename HeldCurveEdge,
    typename HeldPoint>
bool edge_star_3d(
    const Mesh& m,
    const size_t v,
    const size_t w,
    const Type& b,
    TypeOf type_of,
    HeldFace held_face,
    HeldCurveEdge held_curve_edge,
    HeldPoint held_point)
{
    if (!held_curve_edge(v, w)) return false;
    const std::vector<size_t> H = m.cells_around_edge(v, w);
    if (H.size() < 3) return false;
    const Type a = type_of(H[0]);
    if (a == b) return false;
    for (const size_t c : H) {
        if (!(type_of(c) == a)) return false;
    }
    const auto in_h = [&](size_t c) { return std::find(H.begin(), H.end(), c) != H.end(); };
    // The group must be full near its ends: a cell outside it holding an end and two ring vertices
    // that are not neighbours on the ring (a chord) would add pieces the proof's gluing does not
    // have (Theorem 4, Step 1). Ring neighbours: the two other vertices of a cell of the group.
    std::set<std::pair<size_t, size_t>> ring_edges;
    std::set<size_t> ring;
    for (const size_t c : H) {
        std::vector<size_t> r;
        for (const size_t y : m.cell_vertices(c)) {
            if (y != v && y != w) r.push_back(y);
        }
        ring_edges.insert({std::min(r[0], r[1]), std::max(r[0], r[1])});
        ring.insert(r.begin(), r.end());
    }
    for (const size_t end : {v, w}) {
        for (const size_t c : m.cells_around_vertex(end)) {
            if (in_h(c)) continue;
            std::vector<size_t> r;
            for (const size_t y : m.cell_vertices(c)) {
                if (ring.count(y)) r.push_back(y);
            }
            for (size_t i = 0; i < r.size(); ++i) {
                for (size_t j = i + 1; j < r.size(); ++j) {
                    if (!ring_edges.count({std::min(r[i], r[j]), std::max(r[i], r[j])}))
                        return false;
                }
            }
        }
    }
    // the caps: the boundary faces at v (at w) all border one type, x_v (x_w)
    std::optional<Type> xv, xw;
    for (const size_t c : H) {
        for (const size_t end : {v, w}) {
            const size_t other = end == v ? w : v;
            std::array<size_t, 3> f;
            int j = 0;
            for (const size_t y : m.cell_vertices(c)) {
                if (y != other) f[j++] = y;
            }
            f = detail::sorted<3>(f);
            if (held_face(f)) return false;
            const std::optional<size_t> o = m.cell_across(c, f);
            if (!o) return false;
            std::optional<Type>& xe = end == v ? xv : xw;
            if (!xe) xe = type_of(*o);
            if (!(*xe == type_of(*o))) return false;
        }
    }
    if (!((*xv == a && *xw == b) || (*xv == b && *xw == a))) return false;
    // each end: every other cell around it of that type, no held face and no held point there, the
    // held curve going on past it along exactly one more held edge
    for (const size_t end : {v, w}) {
        const Type xe = end == v ? *xv : *xw;
        if (held_point(end)) return false;
        std::set<size_t> nb;
        for (const size_t c : m.cells_around_vertex(end)) {
            if (!in_h(c) && !(type_of(c) == xe)) return false;
            const std::array<size_t, 4> cv = m.cell_vertices(c);
            for (int s = 0; s < 4; ++s) {
                if (cv[s] == end) continue;
                std::array<size_t, 3> f;
                int j = 0;
                for (int r = 0; r < 4; ++r) {
                    if (r != s) f[j++] = cv[r];
                }
                f = detail::sorted<3>(f);
                if (!m.cell_across(c, f)) return false; // the box
                if (held_face(f)) return false;
            }
            for (const size_t y : cv) {
                if (y != end) nb.insert(y);
            }
        }
        // the continuation leaves the group: an edge (end, ring vertex) is a boundary edge of the
        // group and moves (rule M; pair_2d refuses the same). Fourth verifier, 2026-11-26: the
        // curve 5-2-0-1-4 on the octahedron's suspension was accepted and changed the topology.
        for (const size_t r : ring) {
            if (held_curve_edge(end, r)) return false;
        }
        int curve_edges = 0;
        for (const size_t y : nb) curve_edges += held_curve_edge(end, y) ? 1 : 0;
        if (curve_edges != 2) return false; // e and its continuation
    }
    return true;
}

// (P2) the triangles t and n beside the held edge e = vw, both of type a, change to type b
// together.
template <typename Mesh, typename Type, typename TypeOf, typename HeldEdge, typename HeldPoint>
bool pair_2d(
    const Mesh& m,
    const size_t t,
    const size_t v,
    const size_t w,
    const Type& b,
    TypeOf type_of,
    HeldEdge held_edge,
    HeldPoint held_point)
{
    if (!held_edge(v, w)) return false;
    const std::optional<size_t> on = m.cell_across(t, detail::sorted<2>({v, w}));
    if (!on) return false;
    const size_t n = *on;
    const Type a = type_of(t);
    if (!(type_of(n) == a) || a == b) return false;
    const auto third = [&](size_t c) {
        for (const size_t y : m.cell_vertices(c)) {
            if (y != v && y != w) return y;
        }
        return size_t(-1);
    };
    const size_t u = third(t), x = third(n);
    std::array<std::optional<Type>, 2> xe; // the types across the boundary edges at v, at w
    for (int i = 0; i < 2; ++i) {
        const size_t end = i == 0 ? v : w;
        for (const auto& [c, o3] :
             {std::pair<size_t, size_t>{t, u}, std::pair<size_t, size_t>{n, x}}) {
            if (held_edge(end, o3)) return false;
            const std::optional<size_t> o = m.cell_across(c, detail::sorted<2>({end, o3}));
            if (!o) return false;
            if (!xe[i]) xe[i] = type_of(*o);
            if (!(*xe[i] == type_of(*o))) return false;
        }
    }
    if (!((*xe[0] == a && *xe[1] == b) || (*xe[0] == b && *xe[1] == a))) return false;
    for (int i = 0; i < 2; ++i) {
        const size_t end = i == 0 ? v : w;
        if (held_point(end)) return false;
        std::set<size_t> nb;
        for (const size_t c : m.cells_around_vertex(end)) {
            if (c != t && c != n && !(type_of(c) == *xe[i])) return false;
            for (const size_t y : m.cell_vertices(c)) {
                if (y == end) continue;
                if (!m.cell_across(c, detail::sorted<2>({end, y}))) return false; // the box
                nb.insert(y);
            }
        }
        int curve_edges = 0;
        for (const size_t y : nb) curve_edges += held_edge(end, y) ? 1 : 0;
        if (curve_edges != 2) return false;
    }
    return true;
}

} // namespace wmtk::components::topological_offset::label_change
