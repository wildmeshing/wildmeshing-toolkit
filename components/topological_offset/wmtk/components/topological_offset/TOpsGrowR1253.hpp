#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <functional>
#include <utility>
#include <vector>

/**
 * CANDU_REMESH_1253=1 (diagnostic, d = 2 and d = 3; unset: today's remeshing, bit for bit; Uday
 * 12-26: "a remeshing flag in ours which when turned on we have 1253's remeshing", then "but let's
 * not mirror code please"): the rules of PR 1253's remeshing (commit 4ce4603ec9, TOpsGrow2d.cpp and
 * TOpsGrow3d.cpp, remesh_r3()) written once, for both dimensions. A simplex is a list of vertex ids
 * (an edge in 2D, a face in 3D for the front; a triangle in 2D, a tet in 3D for a cell); what reads
 * the mesh (f at a vertex, the least and greatest f on a simplex, O's labels, the take's own test)
 * is handed in by the caller, so nothing here reads a mesh. TOpsGrow2d.cpp and TOpsGrow3d.cpp call
 * these from their hooks; each rule's comment is 1253's, kept at its first use in TOpsGrow2d.cpp.
 * The arithmetic is 1253's: its band, level-set and side tests are in doubles (min_distance(),
 * max_distance(), distance()), as in 1253.
 */
namespace wmtk::components::topological_offset::grow_r1253 {

using Simplex = std::vector<size_t>;

/// The switch, read once per run by each dimension's loop.
inline bool switch_on()
{
    const char* e = std::getenv("CANDU_REMESH_1253");
    return e && *e && std::atoi(e) == 1;
}

/// 1253's on_level_set(): |f - delta| <= tol.
inline bool on_level_set(const double f, const double delta, const double tol)
{
    return std::abs(f - delta) <= tol;
}

/// 1253's band test (2D o_rules_sub(), 3D in_band()): delta - tol <= f on all of the simplex and
/// f <= delta + tol on all of it; lo and hi give the least and the greatest f on it, asked in this
/// order, hi only if lo passes.
template <class Lo, class Hi>
inline bool in_band(const Lo& lo, const Hi& hi, const double delta, const double tol)
{
    return lo() >= delta - tol && hi() <= delta + tol;
}

/// 1253's collapse rule at a front simplex of a (2D: the front edge (a, c), its new edge (b, c);
/// 3D: the front face at a, its new face with b for a): whether the old front simplex has a vertex
/// off the level set where a is not a failing vertex of 1253's exit check (contact_e / contact_f).
template <class OnLS>
inline bool front_contact(const Simplex& old_front, const OnLS& on_ls, const bool a_failing)
{
    if (a_failing) return false;
    for (const size_t v : old_front) {
        if (!on_ls(v)) return true;
    }
    return false;
}

/// 1253's band rule on the new front simplex of a collapse: with contact, only f <= delta + tol on
/// all of it; else in the band. True: accepted.
template <class Lo, class Hi>
inline bool collapse_band_ok(
    const bool contact,
    const Lo& lo,
    const Hi& hi,
    const double delta,
    const double tol)
{
    return contact ? !(hi() > delta + tol) : in_band(lo, hi, delta, tol);
}

/// 1253's join rule (o_rules_front(), 3.): a collapse that puts b on the front needs b on the
/// level set. True: refused.
inline bool join_refused(const bool b_front_after, const bool front_b, const bool on_ls_b)
{
    return b_front_after && !front_b && !on_ls_b;
}

/// 1253's nearness rule (Rule V), b off the level set: refused if a front vertex nearer the level
/// set than b (on it, or less far off it) leaves the front for b: a, or a vertex c of Lk(a, b)
/// whose star loses its last simplex off O (front_after(c) false). f(v) gives f at v.
template <class F, class OnLS, class Front, class FrontAfter, class Opp>
inline bool rule_v_refused(
    const size_t a,
    const size_t b,
    const Opp& opp,
    const F& f,
    const OnLS& on_ls,
    const Front& front_lbl,
    const FrontAfter& front_after,
    const double delta)
{
    const double gap_b = std::abs(f(b) - delta);
    const auto nearer = [&](const size_t v) { return on_ls(v) || std::abs(f(v) - delta) < gap_b; };
    bool sinks = front_lbl(a) && nearer(a);
    for (const size_t c : opp) {
        sinks = sinks || (front_lbl(c) && nearer(c) && !front_after(c));
    }
    return sinks;
}

/// 1253's after-check, (C) kept by every remeshing operation: a front vertex whose star the
/// operation changed may break (C) after it only if it did before (brk_c, each vertex's state as
/// the remeshing has left it so far; a vertex the operation makes did not). vs: the vertices of
/// the cells the operation made; breaks(v): the take's own test at v. False: refused (brk_c kept);
/// true: brk_c updated at vs.
template <class Vs, class Breaks>
inline bool c_after_check(const Vs& vs, const Breaks& breaks, std::vector<char>& brk_c)
{
    std::vector<std::pair<size_t, char>> now;
    for (const size_t v : vs) {
        const char b = breaks(v) ? 1 : 0;
        if (b && (v >= brk_c.size() || !brk_c[v])) return false;
        now.push_back({v, b});
    }
    for (const auto& [v, b] : now) {
        if (v >= brk_c.size()) brk_c.resize(v + 1, 0);
        brk_c[v] = b;
    }
    return true;
}

/// 1253's side rule in its smoothing (R3d): a vertex of O, or a front vertex off the level set,
/// may not end with f above max(delta + tol, f where it started).
inline bool side_ok(const double f, const double f0, const double delta, const double tol)
{
    return f <= std::max(delta + tol, f0);
}

/// 1253's out_F: max(0, d_F - l_k), d_F the distance to the forbidden set (d_sq its square).
inline double out_f(const double d_sq, const double l_k)
{
    return std::max(0., std::sqrt(d_sq) - l_k);
}

/// 1253's front rule on a move of v from x to q, per front simplex at v (change G' and the F
/// zone, EXPERIMENTAL step 8, sixth try): lo0/hi0 and lo1/hi1 the least and greatest f on the
/// simplex before and after, of0/of1 out_F at v before and after. Where out_F < out_LS after
/// the move, the simplex may end no further outside the union of the zones than before; elsewhere
/// G'. fz_n, fz_ok: simplices the F zone decided, of them accepted (log only).
inline bool front_move_ok(
    const double lo0,
    const double hi0,
    const double lo1,
    const double hi1,
    const double of0,
    const double of1,
    const double delta,
    const double tol,
    size_t& fz_n,
    size_t& fz_ok)
{
    const double ol0 = std::max({0., delta - tol - lo0, hi0 - delta - tol});
    const double ol1 = std::max({0., delta - tol - lo1, hi1 - delta - tol});
    bool ok;
    if (of1 < ol1) {
        ++fz_n;
        ok = of1 <= std::min(ol0, of0);
        fz_ok += ok;
    } else {
        ok = lo1 >= std::min(delta - tol, lo0) && hi1 <= std::max(delta + tol, hi0);
    }
    return ok;
}

/// 1253's roles at the start of its smoothing pass (R3d), in its order. d: the dimension; fd: the
/// vertex's feature dimension (d minus its stored order: 0 a tracked point, d off every tracked
/// feature).
enum class Role {
    Wall, // the domain wall: frozen
    Point, // a tracked point with no anchor, or on the front: frozen
    Contact, // a failing front vertex of 1253's exit check: its contact slide (role 3)
    FrontFeature, // a front vertex on a tracked curve (2D) or curve or surface (3D): frozen
    FrontOff, // a front vertex more than tol off the level set: moves as a vertex of O (role 1)
    Slide, // a front vertex within tol: slides on the level set (role 2)
    Other // any other vertex: role 1, the side rule at a vertex of O
};
inline Role smooth_role(
    const int d,
    const bool wall,
    const int fd,
    const bool anchored,
    const bool front,
    const bool contact,
    const bool on_ls)
{
    if (wall) return Role::Wall;
    if (fd == 0 && !(anchored && !front)) return Role::Point;
    if (front) {
        if (contact) return Role::Contact;
        if (fd < d) return Role::FrontFeature;
        if (!on_ls) return Role::FrontOff;
        return Role::Slide;
    }
    return Role::Other;
}

/// 1253's quality step (r3q_ops()), per cell above stop_energy, worst first (the caller sorts):
/// a collapse of one of its edges, shortest first, both directions (try_collapse(a, b), with the
/// edge's ends still there and the edge too, else the next edge); else a swap (try_swaps(), the
/// dimension's: 2D an edge, longest first; 3D an edge of 3 to 5 tets, longest first, then a face);
/// else, the cell still there, the split of its longest edge (try_split(a, b)). Returns how the cell
/// ended.
enum class QOutcome { Collapse, Swap, Split, SplitRefused, Gone };
template <class Alive, class EdgeOk, class TryCollapse, class TrySwaps, class TrySplit>
inline QOutcome quality_cell(
    const std::vector<std::pair<double, std::array<size_t, 2>>>& es, // sorted, shortest first
    const Alive& alive,
    const EdgeOk& edge_ok,
    const TryCollapse& try_collapse,
    const TrySwaps& try_swaps,
    const TrySplit& try_split)
{
    bool done = false;
    for (const auto& [l2, e] : es) {
        for (int dir = 0; dir < 2 && !done; ++dir) {
            const size_t a = e[size_t(dir)], b = e[size_t(1 - dir)];
            if (!edge_ok(a, b)) break;
            done = try_collapse(a, b);
        }
        if (done) break;
    }
    if (done) return QOutcome::Collapse;
    if (try_swaps()) return QOutcome::Swap;
    if (!alive()) return QOutcome::Gone;
    return try_split(es.back().second[0], es.back().second[1]) ? QOutcome::Split
                                                               : QOutcome::SplitRefused;
}

/// The cells above stop_energy, worst first, ties by their sorted vertices (1253's order).
template <class Cell>
inline void sort_worst_first(std::vector<std::pair<double, Cell>>& bad)
{
    std::sort(bad.begin(), bad.end(), [](const auto& x, const auto& y) {
        return x.first != y.first ? x.first > y.first : x.second < y.second;
    });
}

/// 1253's order of the operations of one remeshing (remesh_r3()): R3a split, R3b collapse, the
/// quality step, R3c swap, R3d smoothing, then the end (the (C) state read again, the orientation
/// check). Its after-R3 splits with the sizing halved are not here: they split at the failing
/// vertices of 1253's exit check, which ours does not run.
struct Order
{
    std::function<void()> split, collapse, quality, swap, smooth, end;
};
inline void run_order(const Order& o)
{
    o.split();
    o.collapse();
    o.quality();
    o.swap();
    o.smooth();
    o.end();
}

} // namespace wmtk::components::topological_offset::grow_r1253
