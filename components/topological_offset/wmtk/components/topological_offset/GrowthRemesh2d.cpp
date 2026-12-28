#include "Growth2d.hpp"

#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <numeric>
#include <tuple>

namespace wmtk::components::topological_offset {

// The remeshing runs the engine's passes under its rules for the tracked features (tubes, point
// ball), with the loop's own rules (O, the level set, (C)) as hooks, as 3D's; 2D swaps no tracked
// edge, and a region edge under the front keeps its tubes.

// s of an edge: the mean of its ends' sizing scalars, as the engine's gates read it.
double Growth2d::sizing(const size_t a, const size_t b)
{
    return 0.5 * (m_mesh.m_vertex_attribute[a].m_sizing_scalar +
                  m_mesh.m_vertex_attribute[b].m_sizing_scalar);
}

bool Growth2d::in_c(const bool of_i, const int label)
{
    return of_i ? label == 1 : label != 0;
}

bool Growth2d::sub_edge(const bool of_i, const size_t a, const size_t b)
{
    if (!in_c(of_i, m_mesh.m_edge_extra[eid_of(a, b)].label)) return false;
    size_t n = 0;
    for (const size_t f : m_mesh.get_incident_fids_for_edge(a, b))
        n += in_c(of_i, m_mesh.m_face_extra[f].label);
    return n <= 1;
}

// The engine's substructure link condition (TriMesh::substructure_link_condition()) with the
// substructure given by in_sub(x, y) on edges, not the engine's tracked edges. For the collapse
// of (u, v): refused if the edge is in the substructure less than both ends are (order: 0 on no
// edge of it, 1 on two, 2 otherwise); else Lk(u) ∩ Lk(v) = Lk(u, v) in the mesh coned at a dummy
// vertex over the substructure, and Lk(u) ∩ Lk(v) empty in the substructure.
template <class InSub>
bool Growth2d::sub_link_ok(const size_t u, const size_t v, const InSub& in_sub)
{
    const auto sub_of = [&](const size_t x) {
        std::vector<size_t> n;
        for (const size_t y : link(x)) {
            if (in_sub(x, y)) n.push_back(y);
        }
        return n; // sorted, as link() is
    };
    const auto order = [](const size_t n) { return n == 0 ? 0 : n == 2 ? 1 : 2; };
    const std::vector<size_t> nu = sub_of(u), nv = sub_of(v);
    const int eo = in_sub(u, v) ? 1 : 0;
    if (eo < order(nu.size()) && eo < order(nv.size())) return false;
    // The substructure's links, also the coned mesh's edges (w, x).
    for (const size_t x : nu) {
        if (std::binary_search(nv.begin(), nv.end(), x)) return false;
    }
    // The mesh's link edges.
    const auto opposite = [&](const size_t f, const size_t x) {
        std::array<size_t, 2> e{{0, 0}};
        int j = 0;
        for (const size_t y : m_mesh.oriented_tri_vids(f)) {
            if (y != x) e[size_t(j++)] = y;
        }
        return sorted<2>({{e[0], e[1]}});
    };
    std::set<std::array<size_t, 2>> link_u;
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(u)) link_u.insert(opposite(f, u));
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v)) {
        if (link_u.count(opposite(f, v))) return false;
    }
    // The link vertices: w is in both links iff both ends are on the substructure, and in
    // Lk(u, v) iff the edge is in it.
    if (!nu.empty() && !nv.empty() && eo == 0) return false;
    const std::vector<size_t> lu = link(u), lv = link(v);
    std::vector<size_t> common, link_ends;
    std::set_intersection(lu.begin(), lu.end(), lv.begin(), lv.end(), std::back_inserter(common));
    for (const size_t f : m_mesh.get_incident_fids_for_edge(u, v)) {
        for (const size_t x : m_mesh.oriented_tri_vids(f)) {
            if (x != u && x != v) link_ends.push_back(x);
        }
    }
    std::sort(link_ends.begin(), link_ends.end());
    return common == link_ends;
}

// A simplex made of two (a collapse's merged vertex or edge) is in I if either was, else in O
// if either was: the collapse's image of I and of O, each a complex again.
int Growth2d::merge_label(const int x, const int y)
{
    return x == 1 || y == 1 ? 1 : x != 0 || y != 0 ? 2 : 0;
}

// The hooks' state, for the pass under way (hook_rs, swap_hook_rs: R3b's and R3c's engine
// passes set them around the pass; null elsewhere). hook_refused: a hook
// refused it (counted there, not as the engine's).
void Growth2d::set_remesh_hooks()
{
    // The rules above run inside the engine's collapse through its hooks
    // (m_t_ops_grow_collapse_vertex first, with the flat-triangle test, AMIPS >= MAX_ENERGY;
    // m_t_ops_grow_collapse_last: the link conditions); the vertex hook sets
    // the label writes (label_fixup). The hooks keep state: the loop runs at num_threads 0 only. A
    // front vertex is removed only under the rule on the front; a swap removes no front edge.
    m_mesh.m_t_ops_grow_collapse_vertex = [&](const size_t a, const size_t b) {
        if (!m_collapsing) return true;
        m_c_pending = false;
        m_removed_cells.clear();
        for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(a)) {
            std::array<size_t, 3> ws = m_mesh.oriented_tri_vids(f);
            if (std::find(ws.begin(), ws.end(), b) != ws.end()) continue;
            for (size_t& w : ws) {
                if (w == a) w = b;
            }
            if (m_mesh.get_quality(ws) >= m_mesh.MAX_ENERGY) return false;
        }
        // The rule on f: after a smoothing move or a collapse, a vertex of O may have f > delta +
        // tau only if it was a vertex of O with f > delta + tau before and the operation did not
        // raise f there. A collapse of (a, b) into b moves no vertex, and only b can change
        // membership: it is in O after exactly when a or b was before.
        if (inO_v(a) && !inO_v(b) && beyond(b)) return false;
        if (!rules_sub(true, a, b) || (on_front(a) && !front_collapse_ok(a, b))) return false;
        collapse_fixup(a, b); // the label writes, for the (C) check
        // the feature memo's entries it makes untrue, for the (C) check
        m_collapse_images.clear();
        for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(a)) {
            m_removed_cells.push_back(sorted<3>(m_mesh.oriented_tri_vids(f)));
            std::array<size_t, 3> t = m_removed_cells.back();
            if (std::find(t.begin(), t.end(), b) != t.end()) continue;
            for (size_t& w : t) {
                if (w == a) w = b;
            }
            std::sort(t.begin(), t.end());
            m_collapse_images.push_back(t);
        }
        m_c_pending = true;
        return true;
    };
    m_mesh.m_t_ops_grow_collapse_last = [&](const size_t a, const size_t b) {
        if (!m_collapsing) return true;
        return rules_link(false, a, b) && rules_link(true, a, b);
    };
    m_fx_cd = std::array<size_t, 2>{{0, 0}};
    m_mesh.m_t_ops_grow_swap_hook = [&](const Tuple& t) {
        if (!m_swapping) return true;
        const auto opps = t.switch_faces(m_mesh);
        if (opps.size() != 1) return true; // the engine's (TriMesh::swap_edge())
        const size_t v1 = t.vid(m_mesh), v2 = t.switch_vertex(m_mesh).vid(m_mesh);
        // An edge of O's boundary or one-dimensional part (sub_edge()) is exactly a front edge, so
        // no swap removes one; and a swap makes none: its two triangles have one label, which the
        // new edge takes (fx_made), and the rim edges keep their triangles' labels.
        if (sub_edge(false, v1, v2)) return false;
        // A swap removes no simplex of the substructure of I.
        if (sub_edge(true, v1, v2)) return false;
        const size_t g1 = t.fid(m_mesh), g2 = opps[0].fid(m_mesh);
        if (m_mesh.m_face_attribute[g1].tags != m_mesh.m_face_attribute[g2].tags) return false;
        if (m_mesh.m_face_extra[g1].label != m_mesh.m_face_extra[g2].label) return false;
        // The new triangles: g1 swaps v2 for v3, g2 swaps v1 for v4.
        const size_t v3 = opps[0].switch_edge(m_mesh).switch_vertex(m_mesh).vid(m_mesh);
        const size_t v4 = t.switch_edge(m_mesh).switch_vertex(m_mesh).vid(m_mesh);
        std::array<size_t, 3> n1 = m_mesh.oriented_tri_vids(g1), n2 = m_mesh.oriented_tri_vids(g2);
        for (size_t& w : n1) {
            if (w == v2) w = v3;
        }
        for (size_t& w : n2) {
            if (w == v1) w = v4;
        }
        if (m_mesh.get_quality(n1) >= m_mesh.MAX_ENERGY ||
            m_mesh.get_quality(n2) >= m_mesh.MAX_ENERGY)
            return false;
        m_fx_rim.clear();
        for (const auto& [x, y] :
             std::array<std::array<size_t, 2>, 4>{{{{v1, v3}}, {{v2, v3}}, {{v1, v4}}, {{v2, v4}}}})
            m_fx_rim.push_back({{{x, y}}, m_mesh.m_edge_extra[eid_of(x, y)]});
        m_fx_made = EdgeExtra2d();
        m_fx_made.label = m_mesh.m_face_extra[g1].label;
        m_fx_cd = {{v3, v4}};
        m_label_fixup = [&]() {
            for (const auto& [xy, x] : m_fx_rim) m_mesh.m_edge_extra[eid_of(xy[0], xy[1])] = x;
            m_mesh.m_edge_extra[eid_of(m_fx_cd[0], m_fx_cd[1])] = m_fx_made;
        };
        return true;
    };
}

void Growth2d::memo_forget(const std::vector<std::array<size_t, 3>>& ts)
{
    for (const auto& t : ts) {
        m_tfs.of_f.erase(t);
        m_tfs.of_e.erase({{t[0], t[1]}});
        m_tfs.of_e.erase({{t[1], t[2]}});
        m_tfs.of_e.erase({{t[0], t[2]}});
        for (const size_t v : t) m_tfs.of_v.erase(v);
    }
}

void Growth2d::remesh_begin()
{
    std::vector<size_t> all;
    for (const Tuple& t : m_mesh.get_vertices()) all.push_back(t.vid(m_mesh));
    m_folds_now = folds_among(all);
    std::vector<FrontSeg> front;
    for (const auto& [a, b] : all_edges())
        if (front_edge(a, b)) front.push_back({{P(a), P(b)}});
    m_front_F = front_envelope(front, m_l_term);

    m_mesh.m_t_ops_grow_check = [&](const std::vector<Tuple>& tris) {
        if (m_label_fixup) m_label_fixup();
        const bool forget = !m_smoothing;
        std::vector<std::array<size_t, 3>> made_now;
        if (forget && !m_c_pending) {
            for (const Tuple& t : tris) made_now.push_back(sorted<3>(m_mesh.oriented_tri_vids(t)));
        }
        const std::vector<std::array<size_t, 3>>& made_cells =
            m_c_pending ? m_collapse_images : made_now;
        if (forget) {
            memo_forget(m_removed_cells);
            memo_forget(made_cells);
        }
        // The remeshing keeps the operation's rule (claimed_forbidden()): an operation that leaves
        // a claimed triangle with a face the tags forbid is refused. As 3D's.
        for (const Tuple& t : tris) {
            if (!claimed_forbidden(t.fid(m_mesh))) continue;
            if (forget) {
                memo_forget(m_removed_cells);
                memo_forget(made_cells);
            }
            return false;
        }
        // no new fold (folds_now)
        std::set<size_t> vs;
        for (const Tuple& t : tris)
            for (const size_t v : m_mesh.oriented_tri_vids(t)) vs.insert(v);
        const std::set<size_t> now = folds_among(std::vector<size_t>(vs.begin(), vs.end()));
        for (const size_t v : now) {
            if (m_folds_now.count(v)) continue;
            if (forget) {
                memo_forget(m_removed_cells);
                memo_forget(made_cells);
            }
            return false;
        }
        for (const size_t v : vs) m_folds_now.erase(v);
        m_folds_now.insert(now.begin(), now.end());

        return true;
    };
}

void Growth2d::remesh_end()
{
    m_mesh.m_t_ops_grow_check = nullptr;
    m_front_F.reset();
}

// R3a, length splits: the engine's pass (split_all_edges()), longest first until no edge has
// length >= 4/3 l s, through the engine's split (EdgeSplitMode::Optimization), which keeps the
// stored state the remeshing reads; the labels and EdgeExtra2d as the marching split leaves them.
// Its containment check on a tracked edge's halves throws. Unlike 3D, no
// longest-edge wait: the serial pass's order is the marching one's.
void Growth2d::split_long_edges()
{
    m_mesh.m_edge_split_mode = EdgeSplitMode::Optimization;
    m_mesh.split_all_edges();
}

bool Growth2d::front_edge(const size_t x, const size_t y)
{
    size_t n = 0;
    for (const size_t f : m_mesh.get_incident_fids_for_edge(x, y)) n += inO_f(f);
    return n == 1;
}

// The loop's rules for a collapse a -> b on O and on I (rules_sub(), rules_link()), which the
// collapse hooks ask inside the engine's collapse.
bool Growth2d::rules_sub(const bool of_i, const size_t a, const size_t b)
{
    // The rules on a collapse of (a, b) into b, for O and, with I in place of O, for I (of_i): it
    // removes no vertex a of O on no edge of O; if a is in the substructure, (a,b) is an edge of
    // it, and the curve edges at a are none, or two in the same number of its triangles. In 2D the
    // substructure has no triangle, so all its edges are curve edges (sub_edge()). For O read only
    // where a is a front vertex: elsewhere they cannot refuse. The link condition is rules_link().
    if (!in_c(of_i, m_mesh.m_vertex_extra[a].label)) return true;
    bool on_edge = false;
    std::vector<size_t> sub; // the curve edges at a
    for (const size_t y : link(a)) {
        if (!in_c(of_i, m_mesh.m_edge_extra[eid_of(a, y)].label)) continue;
        on_edge = true;
        if (sub_edge(of_i, a, y)) sub.push_back(y);
    }
    if (!on_edge) return false;
    if (!sub.empty() && !sub_edge(of_i, a, b)) return false;
    if (!sub.empty() && sub.size() != 2) return false;
    return true;
}

bool Growth2d::rules_link(const bool of_i, const size_t a, const size_t b)
{
    return sub_link_ok(a, b, [&](const size_t x, const size_t y) { return sub_edge(of_i, x, y); });
}

// The front edges at v, with v at p.
std::vector<Growth2d::FrontSeg> Growth2d::front_at(const size_t v, const Vector2d& p)
{
    std::vector<FrontSeg> g;
    for (const size_t y : link(v))
        if (front_edge(v, y)) g.push_back({{p, P(y)}});
    return g;
}

std::unique_ptr<Envelope> Growth2d::front_envelope(const std::vector<FrontSeg>& g, const double eps)
{
    std::unique_ptr<Envelope> env;
    if (g.empty()) return env;
    std::vector<Eigen::Vector2d> V;
    std::vector<Eigen::Vector2i> E;
    for (const FrontSeg& s : g) {
        V.push_back(s[0]);
        V.push_back(s[1]);
        E.emplace_back(int(V.size() - 2), int(V.size() - 1));
    }
    env = std::make_unique<Envelope>(/*exact=*/true);
    env->init(V, E, eps);
    return env;
}

bool Growth2d::in_envelope(const Envelope* env, const std::vector<FrontSeg>& g)
{
    for (const FrontSeg& s : g)
        if (env == nullptr || env->empty() || env->is_outside(s)) return false;
    return true;
}

// (a) and (b) for the front edges made or moved, given those at the vertex before.
bool Growth2d::front_within(const std::vector<FrontSeg>& made, const std::vector<FrontSeg>& before)
{
    return in_envelope(m_front_F.get(), made) &&
           in_envelope(front_envelope(before, m_l_term).get(), made);
}

// A collapse a -> b, a a front vertex: the front edges it makes are (b, y) for each front edge
// (a, y), y != b (envelope_rule.tex, Lemma 1).
bool Growth2d::front_collapse_ok(const size_t a, const size_t b)
{
    if (!front_edge(a, b) || !rules_sub(false, a, b)) return false;
    std::vector<FrontSeg> made;
    for (const size_t y : link(a))
        if (y != b && front_edge(a, y)) made.push_back({{P(b), P(y)}});
    return made.empty() || front_within(made, front_at(a, P(a)));
}

void Growth2d::collapse_fixup(const size_t a, const size_t b)
{
    const std::vector<size_t> la = link(a), lb = link(b);
    m_fx_ex.clear();
    for (const size_t y : la) {
        if (y != b) m_fx_ex[y] = m_mesh.m_edge_extra[eid_of(a, y)];
    }
    for (const size_t y : lb) {
        if (y == a) continue;
        const EdgeExtra2d& e = m_mesh.m_edge_extra[eid_of(b, y)];
        const auto it = m_fx_ex.find(y);
        if (it == m_fx_ex.end()) {
            m_fx_ex[y] = e;
        } else {
            it->second.label = merge_label(it->second.label, e.label);
            it->second.on_curve = it->second.on_curve || e.on_curve;
        }
    }
    m_fx_b = b;
    m_fx_label_b = merge_label(m_mesh.m_vertex_extra[a].label, m_mesh.m_vertex_extra[b].label);
    m_fx_opp.clear();
    for (const size_t f : m_mesh.get_incident_fids_for_edge(a, b)) {
        for (const size_t u : m_mesh.oriented_tri_vids(f)) {
            if (u != a && u != b) m_fx_opp.push_back({u, m_mesh.m_vertex_extra[u].label});
        }
    }
    m_label_fixup = [&]() {
        m_mesh.m_vertex_extra[m_fx_b].label = m_fx_label_b;
        for (const auto& [c, l] : m_fx_opp) m_mesh.m_vertex_extra[c].label = l;
        for (const auto& [y, x] : m_fx_ex) m_mesh.m_edge_extra[eid_of(m_fx_b, y)] = x;
    };
}

// R3b, length collapses: the engine's pass (collapse_all_edges(true)) as TriWild calls it, edges
// shorter than 4/5 l s, under TriWild's rules and limit_collapse_length, the loop's rules as
// hooks, the labels the hooks do not carry written in the after-check (label_fixup). AMIPS rule:
// each new triangle <= max(stop_energy, the worst of a's star before); else short edges stayed.
// The tracked features by the engine's rules (point ball, tubes, box, the curves' link condition).
void Growth2d::collapse_short_edges()
{
    m_collapsing = true;
    const bool t_ops_was = m_mesh.m_t_ops;
    const OpRules rules_was = m_mesh.m_op_rules;
    const bool limit_was = m_mesh.m_params.limit_collapse_length;
    m_mesh.m_t_ops = false;
    m_mesh.m_op_rules = OpRules::TriWild;
    // The collapses run with TriWild's limit_collapse_length: the engine refuses a collapse that
    // leaves an edge longer than 4/3 of its target (collapse_leaves_long_edge()). Why: else such
    // edges were split again by the next round and each round claimed a few more simplices.
    m_mesh.m_params.limit_collapse_length = true;
    m_mesh.collapse_all_edges(true);
    m_mesh.m_t_ops = t_ops_was;
    m_mesh.m_op_rules = rules_was;
    m_mesh.m_params.limit_collapse_length = limit_was;
    m_collapsing = false;
    m_label_fixup = nullptr;
    m_c_pending = false;
    m_removed_cells.clear();
}

// R3c, swaps: the engine's swap pass (swap_all_edges()) as TriWild calls it, on the refreshed
// stored quality under TriWild's rules, to convergence, longest first, with the swap hook.
void Growth2d::swap_edges()
{
    refresh_quality();
    m_swapping = true;
    const OpRules saved_rules = m_mesh.m_op_rules;
    m_mesh.m_op_rules = OpRules::TriWild;
    m_mesh.swap_all_edges();
    m_mesh.m_op_rules = saved_rules;
    m_swapping = false;
    m_label_fixup = nullptr;
}

void Growth2d::smooth_vertices()
{
    const size_t nv = m_mesh.vert_capacity();
    std::vector<char> role(nv, 0), side(nv, 0);
    std::vector<Rational> f2_was(nv); // f^2 before the pass, at a vertex of O
    std::vector<Vector2d> was(nv);
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        was[v] = P(v);
        const bool wall = !m_mesh.m_vertex_attribute[v].on_bbox_faces.empty();
        if (!wall) {
            // A smoothing move answers to the rule on f, the forbidden-face rule and the inversion
            // test in the after-check, and the engine's tubes and anchors; on a tracked curve by
            // the engine's constrained move.
            role[v] = 1;
            side[v] = on_front(v) ? 2 : inO_v(v) ? 1 : 0;
            if (side[v]) f2_was[v] = vf(v).f2;
        }
    }
    m_mesh.m_t_ops_grow_smooth_role = [&](const size_t v) { // called where the move of v starts
        if (v >= nv || role[v] == 0) return 0;
        return 1;
    };
    // The rule on f: after a move a vertex of O may have f > delta + tau only if it had before and
    // f did not rise (side 1 off the front, 2 at a front vertex). At a front vertex also its lower
    // side: a front vertex not in I that is inside after the move was inside before and f did not
    // fall, so one within tau stays within tau. Then the rule on the front for the front edges at
    // it, (b) read with v where the pass found it. Neither rule implies the other.
    m_mesh.m_t_ops_grow_side_ok = [&](const size_t v, const Vector2d& p) {
        if (v >= nv || side[v] == 0) return true;
        const Rational q = m_I0.sq_dist(Vector2r(Rational(p[0]), Rational(p[1])));
        if (side[v] == 2) {
            bool ok = true;
            if (grow_exact::f_gt(q, m_cp.delta + m_cp.tau))
                ok = grow_exact::f_gt(f2_was[v], m_cp.delta + m_cp.tau) && q <= f2_was[v];
            else if (
                grow_exact::f_lt(q, m_cp.delta - m_cp.tau) && m_mesh.m_vertex_extra[v].label != 1)
                ok = grow_exact::f_lt(f2_was[v], m_cp.delta - m_cp.tau) && q >= f2_was[v];
            return ok && front_within(front_at(v, p), front_at(v, was[v]));
        }
        return grow_exact::f_le(q, m_cp.delta + m_cp.tau) || q <= f2_was[v];
    };
    refresh_quality();
    const OpRules saved_rules = m_mesh.m_op_rules;
    const bool t_ops_was = m_mesh.m_t_ops, frames = m_mesh.m_params.debug_output;
    m_mesh.m_op_rules = OpRules::TriWild;
    m_mesh.m_t_ops = true;
    m_mesh.m_params.debug_output = false;
    // R3d's moves of vertices off the tracked curves take tries (Optimize2d.cpp
    // smooth_after()). As 3D's.
    m_smoothing = true;
    m_mesh.smooth_all_vertices(1);
    m_smoothing = false;
    // The engine's rounding sweep (round_all_vertices()) after the smoothing pass, as TriWild does.
    // A rounding moves no double position and is refused if a triangle inverts. As 3D's.
    m_mesh.round_all_vertices();
    m_mesh.m_params.debug_output = frames;
    m_mesh.m_t_ops = t_ops_was;
    m_mesh.m_op_rules = saved_rules;
    m_mesh.m_t_ops_grow_smooth_role = nullptr;
    m_mesh.m_t_ops_grow_side_ok = nullptr;
}

// The stored AMIPS that the engine's passes read, from the mesh as it is.
void Growth2d::refresh_quality()
{
    for (const Tuple& f : m_mesh.get_faces())
        m_mesh.m_face_attribute[f.fid(m_mesh)].m_quality = m_mesh.get_quality(f);
}

void Growth2d::remesh()
{
    remesh_begin();
    split_long_edges();
    if (!m_redo_vs.empty()) { // the splits and the swaps alone, as 3D's
        swap_edges();
        remesh_end();
        return;
    }
    refresh_quality();
    collapse_short_edges();
    swap_edges();
    smooth_vertices();
    remesh_end();
    m_oriented_from = 0;
    if (!positively_oriented()) m_stopped = true;
}

// As 3D's: the sizing field starts from the input mesh.
void Growth2d::init_sizing()
{
    for (const auto& [a, b] : all_edges()) {
        const double x =
            1.000001 * std::sqrt((P(a) - P(b)).squaredNorm() / m_mesh.m_params.splitting_l2);
        for (const size_t v : {a, b})
            m_mesh.m_vertex_attribute[v].m_sizing_scalar =
                std::max(m_mesh.m_vertex_attribute[v].m_sizing_scalar, x);
    }
}

} // namespace wmtk::components::topological_offset
