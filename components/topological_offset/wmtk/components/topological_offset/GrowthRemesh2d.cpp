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

// R3 runs on the engine's passes under the engine's rules for the tracked features (the
// tubes, the point ball), with the loop's own rules (O, the level set, (C)) as the passes'
// hooks, as 3D's (TOpsGrow3d.cpp, which says what measured each in 3D); each rule below says
// what measured it in 2D (the 65 2D cases at max_rounds 100, each rule on the ones before it).
// 2D has no counterpart of 3D's hold of every tracked face: MEASURED, at no R3 phase a tracked
// edge with no envelope in the loop or outside its labels' envelopes (up to 1111 tracked
// edges a case): a region edge the front lies along keeps its class and its tubes
// (surface_envelope_for_edge()). Nor of 3D's surface flip (2D swaps no tracked edge).
// A triangle's AMIPS (2 when equilateral), MAX_ENERGY when flat or inverted in doubles.
double Growth2d::amips_q(const std::array<size_t, 3>& vs)
{
    return m_mesh.get_quality(vs);
}

// s of an edge: the mean of its ends' sizing scalars, as the engine's gates read it.
double Growth2d::sizing(const size_t a, const size_t b)
{
    return 0.5 * (m_mesh.m_vertex_attribute[a].m_sizing_scalar +
                  m_mesh.m_vertex_attribute[b].m_sizing_scalar);
}

// The edges of the tracked curves (the envelope check, below), and R3's substructure for O and
// for I ("the substructure of I, defined as that of O with I in place of O", main.tex,
// Implementation): the edges of the complex in at most one of its triangles (its boundary, the
// domain wall included, and its one-dimensional parts). of_i: I, the label 1, else O, any
// label.
bool Growth2d::curve_e(const size_t a, const size_t b)
{
    return m_tfs.dims[size_t(feature_e(a, b))] == 1;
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

// The engine's substructure link condition (TriMesh::substructure_link_condition(), after
// Vivodtzev et al.) with the substructure given by in_sub(x, y) on edges. The engine's own
// reads its tracked edges (edge_is_on_surface(): the stored tracking of the input
// partition), which are neither the tracked curves (the domain wall, an edge with
// one triangle, is a curve here and is untracked there) nor O. For the collapse of (u, v):
// refused if the edge is in the substructure less than both ends are (order: 0 on no edge of
// it, 1 on two, 2 otherwise); else it needs Lk(u) ∩ Lk(v) = Lk(u, v) in the mesh coned at a
// dummy vertex w over the substructure, and Lk(u) ∩ Lk(v) empty in the substructure.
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
        return ekey(e[0], e[1]);
    };
    std::set<std::array<size_t, 2>> lk_u;
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(u)) lk_u.insert(opposite(f, u));
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v)) {
        if (lk_u.count(opposite(f, v))) return false;
    }
    // The link vertices: w is in both links iff both ends are on the substructure, and in
    // Lk(u, v) iff the edge is in it.
    if (!nu.empty() && !nv.empty() && eo == 0) return false;
    const std::vector<size_t> lu = link(u), lv = link(v);
    std::vector<size_t> common, lk_e;
    std::set_intersection(lu.begin(), lu.end(), lv.begin(), lv.end(), std::back_inserter(common));
    for (const size_t f : m_mesh.get_incident_fids_for_edge(u, v)) {
        for (const size_t x : m_mesh.oriented_tri_vids(f)) {
            if (x != u && x != v) lk_e.push_back(x);
        }
    }
    std::sort(lk_e.begin(), lk_e.end());
    return common == lk_e;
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
    RemeshStats* hook_rs = nullptr;
    // The rules above run inside the engine's collapse, through its application hooks
    // (m_t_ops_grow_collapse_vertex: the first of the component's rules in collapse_edge_before(),
    // after the base's; it starts with the test for a new triangle flat, amips_q() >= MAX_ENERGY,
    // which the engine's AMIPS rule admits where a is un-rounded; m_t_ops_grow_collapse_last: O's
    // and I's link conditions, last in collapse_edge_before()), counting into hook_rs. The vertex
    // hook also sets the collapse's label writes (r3_fixup, collapse_fixup()), which 2D's
    // operations do not carry, from a and b. The hooks keep state and the engine screens with dry
    // runs only in its parallel passes: the loop runs at num_threads 0 only (thrown where it
    // starts). Each rule only reads the mesh, so where it runs decides only which guard counts a
    // refusal. As 3D's. MEASURED: outputs byte-identical to the same rules ahead of the engine's
    // call in all 65.
    //
    // The front moves in the remeshing only under the rule on the front (front_collapse_ok(),
    // above): a collapse that removes a front vertex (on_front(), the exit test's) is admitted
    // only by it; a swap neither removes nor makes a front edge (the swap hook); splits as
    // before, so a split of a front edge adds a front vertex. A collapse a -> b with a off the
    // front, onto any b, changes no front edge and moves no vertex. The Growth phase is not
    // restricted. As 3D's.
    m_mesh.m_t_ops_grow_collapse_vertex = [&](const size_t a, const size_t b) {
        if (m_hook_rs == nullptr) return true;
        m_c_pending = false;
        m_r3_removed.clear();
        for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(a)) {
            std::array<size_t, 3> ws = m_mesh.oriented_tri_vids(f);
            if (std::find(ws.begin(), ws.end(), b) != ws.end()) continue;
            for (size_t& w : ws) {
                if (w == a) w = b;
            }
            if (amips_q(ws) >= m_mesh.MAX_ENERGY) {
                ++m_hook_rs->c_flat;
                m_hook_refused = true;
                return false;
            }
        }
        m_hook_refused =
            !(rules_sub(true, a, b, *m_hook_rs) && o_rules_front(a, b, *m_hook_rs) &&
              (!on_front(a) || front_collapse_ok(a, b, *m_hook_rs)));
        if (!m_hook_refused) collapse_fixup(a, b); // the label writes, for the (C) check
        if (!m_hook_refused) { // the feature memo's entries it makes untrue, for the (C) check
            m_r3_images.clear();
            for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(a)) {
                m_r3_removed.push_back(fkey(f));
                std::array<size_t, 3> t = m_r3_removed.back();
                if (std::find(t.begin(), t.end(), b) != t.end()) continue;
                for (size_t& w : t) {
                    if (w == a) w = b;
                }
                std::sort(t.begin(), t.end());
                m_r3_images.push_back(t);
            }
            m_c_pending = true;
        }
        return !m_hook_refused;
    };
    m_mesh.m_t_ops_grow_collapse_last = [&](const size_t a, const size_t b) {
        if (m_hook_rs == nullptr) return true;
        m_hook_refused =
            !(rules_link(false, a, b, *m_hook_rs) && rules_link(true, a, b, *m_hook_rs));
        return !m_hook_refused;
    };
    m_fx_cd = std::array<size_t, 2>{{0, 0}};
    m_mesh.m_t_ops_grow_swap_hook = [&](const Tuple& t) {
        if (m_swap_hook_rs == nullptr) return true;
        const auto opps = t.switch_faces(m_mesh);
        if (opps.size() != 1) return true; // the engine's (TriMesh::swap_edge())
        const size_t v1 = t.vid(m_mesh), v2 = t.switch_vertex(m_mesh).vid(m_mesh);
        // An edge of O's boundary or one-dimensional part (sub_edge()) is exactly a front edge (an
        // edge of O in a triangle not in O, or on dOmega: exit_front()'s), so no swap removes a
        // front edge (m_t_ops_grow_collapse_vertex). A swap makes no front edge: its two triangles
        // have one label, which the new edge takes (fx_made), and the rim edges keep their
        // triangles' labels. MEASURED (remesh_minimal, 407 remeshings of 18 runs, 2D and 3D, the
        // front fixed in the remeshing): no swap made a front simplex.
        if (sub_edge(false, v1, v2)) {
            ++m_swap_hook_rs->s_o;
            return false;
        }
        // "A swap removes no simplex of the substructure of I" (main.tex, Implementation).
        if (sub_edge(true, v1, v2)) {
            ++m_swap_hook_rs->s_i;
            return false;
        }
        const size_t g1 = t.fid(m_mesh), g2 = opps[0].fid(m_mesh);
        if (m_mesh.m_face_attribute[g1].tags != m_mesh.m_face_attribute[g2].tags) {
            ++m_swap_hook_rs->s_feature;
            return false;
        }
        if (m_mesh.m_face_extra[g1].label != m_mesh.m_face_extra[g2].label) {
            ++m_swap_hook_rs->s_label;
            return false;
        }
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
        if (amips_q(n1) >= m_mesh.MAX_ENERGY || amips_q(n2) >= m_mesh.MAX_ENERGY) {
            ++m_swap_hook_rs->s_flat;
            return false;
        }
        m_fx_rim.clear();
        for (const auto& [x, y] :
             std::array<std::array<size_t, 2>, 4>{{{{v1, v3}}, {{v2, v3}}, {{v1, v4}}, {{v2, v4}}}})
            m_fx_rim.push_back({{{x, y}}, m_mesh.m_edge_extra[eid_of(x, y)]});
        m_fx_made = EdgeExtra2d();
        m_fx_made.label = m_mesh.m_face_extra[g1].label;
        m_fx_cd = {{v3, v4}};
        m_r3_fixup = [&]() {
            for (const auto& [xy, x] : m_fx_rim) m_mesh.m_edge_extra[eid_of(xy[0], xy[1])] = x;
            m_mesh.m_edge_extra[eid_of(m_fx_cd[0], m_fx_cd[1])] = m_fx_made;
        };
        return true;
    };
}

void Growth2d::memo_forget(const std::vector<std::array<size_t, 3>>& ts)
{
    for (const auto& t : ts) {
        m_memo_f.erase(t);
        m_memo_e.erase(std::array<size_t, 2>{{t[0], t[1]}});
        m_memo_e.erase(std::array<size_t, 2>{{t[1], t[2]}});
        m_memo_e.erase(std::array<size_t, 2>{{t[0], t[2]}});
        for (const size_t v : t) m_memo_v.erase(v);
    }
}

void Growth2d::r3_begin()
{
    std::vector<size_t> all;
    for (const Tuple& t : m_mesh.get_vertices()) all.push_back(t.vid(m_mesh));
    m_nfr_now = nf_folds(all);
    m_nfr_refused = 0, m_nfr_start = m_nfr_now.size();

    m_mesh.m_t_ops_grow_check = [&](const std::vector<Tuple>& tris) {
        if (m_r3_fixup) m_r3_fixup();
        const bool forget = !m_r3_moves;
        std::vector<std::array<size_t, 3>> r3_made;
        if (forget && !m_c_pending) {
            for (const Tuple& t : tris) r3_made.push_back(fkey(t.fid(m_mesh)));
        }
        const std::vector<std::array<size_t, 3>>& r3_new = m_c_pending ? m_r3_images : r3_made;
        if (forget) {
            memo_forget(m_r3_removed);
            memo_forget(r3_new);
        }
        // Uday 12-17: R3 keeps the take's rule (claimed_forbidden() says it): an operation that
        // leaves a claimed triangle with a face its band forbids is refused. As 3D's. MEASURED
        // (log only, dd_c and dd_c_in, checkpoint 8 settings): no R3 operation made one.
        for (const Tuple& t : tris) {
            if (!claimed_forbidden(t.fid(m_mesh))) continue;
            ++m_r3_forb_refused;
            if (forget) {
                memo_forget(m_r3_removed);
                memo_forget(r3_new);
            }
            return false;
        }
        // the comment at nfr_on
        std::set<size_t> vs;
        for (const Tuple& t : tris)
            for (const size_t v : m_mesh.oriented_tri_vids(t)) vs.insert(v);
        const std::set<size_t> now = nf_folds(std::vector<size_t>(vs.begin(), vs.end()));
        for (const size_t v : now) {
            if (m_nfr_now.count(v)) continue;
            ++m_nfr_refused;
            if (forget) {
                memo_forget(m_r3_removed);
                memo_forget(r3_new);
            }
            return false;
        }
        for (const size_t v : vs) m_nfr_now.erase(v);
        m_nfr_now.insert(now.begin(), now.end());

        return true;
    };
}

// The end of R3: the hook off.
void Growth2d::r3_end()
{
    m_mesh.m_t_ops_grow_check = nullptr;
    logger().info(
        "\t[grow] round {} (R3): operations refused for leaving a claimed triangle with a face "
        "its band forbids {}",
        m_round,
        m_r3_forb_refused);
    m_r3_forb_refused = 0;
    logger().info(
        "\t[grow] round {} (R3) NF_REMESH: fold vertices at the start {}, operations "
        "refused for a new fold {}",
        m_round,
        m_nfr_start,
        m_nfr_refused);
}

// R3a, length splits: the engine's pass
// (split_all_edges()), longest first until no edge has length >= 4/3 l s (split_edge_is_due()),
// through the engine's split (EdgeSplitMode::Optimization,
// TriOptimizerMesh::split_edge_before() / _after()), which keeps the stored state R3 reads:
// the surface flag, the box sides, the tags; the labels and EdgeExtra2d as the marching split
// leaves them (split_adjust_position()). It brings the engine's containment check on a
// tracked edge's halves, which throws. Returns the splits. Where 2D differs from 3D: 2D's
// Optimization branch has no longest-edge wait (TopoOffsetTriMesh::split_edge_before(); the
// engine's waits in a parallel pass only), so the serial pass's order is the marching one's.
unsigned long Growth2d::r3a_split()
{
    m_mesh.m_edge_split_mode = EdgeSplitMode::Optimization;
    const size_t before = m_mesh.get_vertices().size();
    m_mesh.split_all_edges();
    return m_mesh.get_vertices().size() - before;
}

bool Growth2d::o_rules_front(const size_t a, const size_t b, RemeshStats& rs)
{
    // The rule on f: "After a smoothing or a collapse, a vertex of O may have f > delta + tau
    // only if it was already a vertex of O with f > delta + tau before the operation, and the
    // operation did not raise f at it" (main.tex, Implementation). A collapse of (a, b) into b
    // moves no vertex, and the only vertex whose membership in O it can change is b, which
    // is in O after it exactly when a or b was before.
    if (inO_v(a) && !inO_v(b) && beyond(b)) {
        ++rs.c_join;
        return false;
    }
    return true;
}

bool Growth2d::front_edge(const size_t x, const size_t y)
{
    size_t n = 0;
    for (const size_t f : m_mesh.get_incident_fids_for_edge(x, y)) n += inO_f(f);
    return n == 1;
}

// The loop's rules for a collapse a -> b on O and on I (rules_sub(), rules_link()) and the
// rule on f (o_rules_front()), which the collapse hooks ask inside the engine's collapse;
// each refusal counted in rs.
bool Growth2d::rules_sub(const bool of_i, const size_t a, const size_t b, RemeshStats& rs)
{
    // The rules on a collapse of (a, b) into b (main.tex, Implementation): it "does not remove
    // a vertex a of O that lies on no edge of O"; "If a is in the substructure, then (a,b) is
    // an edge of the substructure, and a curve edge if a lies on one; the curve edges at a are
    // none, or two that lie in the same number of triangles of the substructure". For d = 2
    // the substructure of O is its edges in at most one triangle of O and its simplices in no
    // triangle of O, with their faces; it has no triangle, so all its edges are curve edges
    // (sub_edge()). "A collapse also satisfies the rules above on a collapse with I in place
    // of O" (of_i). For O they are read only where a is a front vertex
    // (m_t_ops_grow_collapse_vertex): a vertex of O off the front is off dOmega with every
    // edge and triangle at it in O, so it lies on edges of O and on no edge of O's
    // substructure, and they cannot refuse. The substructure link condition is rules_link().
    // As 3D's.
    const auto refuse = [&](size_t& n) {
        ++(of_i ? rs.c_i : n);
        return false;
    };
    if (!in_c(of_i, m_mesh.m_vertex_extra[a].label)) return true;
    bool on_edge = false;
    std::vector<size_t> sub; // the curve edges at a
    for (const size_t y : link(a)) {
        if (!in_c(of_i, m_mesh.m_edge_extra[eid_of(a, y)].label)) continue;
        on_edge = true;
        if (sub_edge(of_i, a, y)) sub.push_back(y);
    }
    if (!on_edge) return refuse(rs.c_o_alone);
    if (!sub.empty() && !sub_edge(of_i, a, b)) return refuse(rs.c_off_o);
    if (!sub.empty() && sub.size() != 2) return refuse(rs.c_o_branch);
    return true;
}

bool Growth2d::rules_link(const bool of_i, const size_t a, const size_t b, RemeshStats& rs)
{
    const auto in_sub = [&](const size_t x, const size_t y) { return sub_edge(of_i, x, y); };
    if (sub_link_ok(a, b, in_sub)) return true;
    ++(of_i ? rs.c_i : rs.c_o_link);
    return false;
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
bool Growth2d::front_within(
    const std::vector<FrontSeg>& made,
    const std::vector<FrontSeg>& before,
    size_t& n_a,
    size_t& n_b)
{
    if (!in_envelope(m_front_F.get(), made)) {
        ++n_a;
        return false;
    }
    if (!in_envelope(front_envelope(before, m_l_term).get(), made)) {
        ++n_b;
        return false;
    }
    return true;
}

// A collapse a -> b, a a front vertex: the front edges it makes are (b, y) for each front edge
// (a, y), y != b (envelope_rule.tex, Lemma 1).
bool Growth2d::front_collapse_ok(const size_t a, const size_t b, RemeshStats& rs)
{
    if (!front_edge(a, b)) {
        ++rs.c_front;
        return false;
    }
    if (!rules_sub(false, a, b, rs)) return false;
    std::vector<FrontSeg> made;
    for (const size_t y : link(a))
        if (y != b && front_edge(a, y)) made.push_back({{P(b), P(y)}});
    if (!made.empty() && !front_within(made, front_at(a, P(a)), rs.c_env_a, rs.c_env_b))
        return false;
    ++rs.c_env_ok;
    return true;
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
    m_r3_fixup = [&]() {
        m_mesh.m_vertex_extra[m_fx_b].label = m_fx_label_b;
        for (const auto& [c, l] : m_fx_opp) m_mesh.m_vertex_extra[c].label = l;
        for (const auto& [y, x] : m_fx_ex) m_mesh.m_edge_extra[eid_of(m_fx_b, y)] = x;
    };
}

// R3b, length collapses: the engine's collapse pass (collapse_all_edges(true)), as TriWild's
// loop calls it: the edges shorter than 4/5 l s (collapsing_l2), shortest first, both
// directions, the new triangles' edges queued again, a refused try retried where the mesh
// changed. Its rules are TriWild's: m_t_ops off (the component's collapse hooks run their
// rules, not the bookkeeping alone), TriWild's rules (m_op_rules), limit_collapse_length on
// (step 9, below), the engine's after-check on the tracked edges; the loop's own
// rules run as the collapse hooks (above). Face labels and tags keep their slots; the edge
// labels (EdgeExtra2d, with on_curve, which edge_own_tags_held() reads) and the vertex labels
// the hooks do not carry or rewrite from the faces are written in its after-check (r3_fixup)
// from merge_label(), read before it, and (C) is read after them.
//
// The AMIPS rule is TriWild's (TriOptimizerMesh::collapse_quality_allowed()), on the stored
// quality, refreshed where R3b starts (the operations keep it after that; MEASURED, stale
// where R3 starts in 158616 triangles summed over round 1's starts, 145 over the later
// rounds', before the split hooks kept it, EdgeSplittingTri.cpp): each new triangle
// with AMIPS <= max(stop_energy, the worst of a's star before), and no test where a is
// un-rounded. Why (Uday: "Use TriWild's rule"): MEASURED (runs_12-15/nfbis64/dd_d, round 3,
// last pass, under "no higher than the worst before"): 3711 edges shorter than 4/5 l s left,
// almost all in the F-bisection strip along the forbidden curve; 3633 of the 7418 directions
// passed every other guard and were refused only by the worst AMIPS rising. stop_energy still
// bounds every triangle a collapse makes. The engine's rule in place of the same bound ahead
// of its call: MEASURED, outputs byte-identical in all 65, no collapse admitted by the
// exemption (no vertex is un-rounded).
//
// The tracked features are held by the engine's rules, as 3D's: the point ball
// (collapse_breaks_feature_point()), every tracked edge left at b in the tubes of the
// boundaries it lies on (the per-tag tubes of build_boundary_envelopes() at load, eps =
// envelope_size_rel x the bbox diagonal), the collapsing edge in them, a rounded vertex on a
// tracked edge never onto one off them, the component's class rules
// (collapse_edge_before()), the box rule (every side of a a side of b, the wall being the
// box) and the link condition of the curves (the component's unconditional call,
// TopoOffsetTriMesh::collapse_edge_before(); 2D's collapse runs no classical link condition,
// and with the box rule the wall's cone has nothing to refuse). Why the curves are held (Uday
// 12-13: "that region cannot shrink, it has to be held"): MEASURED (runs_12-13/remesh, a
// curve vertex collapsing along its curve at any angle), the forbidden region R3, a closed
// curve with no point, lost 4.8% to 61% of its area, and O grew over part of where it had
// been; with every curve held exactly (runs_12-13/remesh2) the curve vertices that could not
// go left worse triangles. The engine's rules in place of the same tests ahead of its call
// (the box rule, an inverted triangle, an edge left long, the link condition of the curves):
// MEASURED, outputs byte-identical in all 65; the engine's refusals of R3b's tries, summed
// over the passes and rounds: an edge left long 106295, the box 4242, any other rule 21834.
// The engine's tracked-feature rules in place of the order rule (a tracked point never
// removed; a curve vertex only along a tracked edge): MEASURED, outputs byte-identical in
// all 65, the engine's rules refusing what the order rule did: the point ball 7442, a on the
// input complex 8893, a on a region boundary 11757.
//
// The engine's pass in place of R3b's own passes (each short edge tried a -> b, then b -> a,
// passes until one collapses none): MEASURED, all 65 converge; rounds summed 153 -> 162, the
// largest final worst AMIPS 83.96 -> 96.8, wall time summed 33.9 -> 41.7 s, 60 outputs
// changed; collapses 60055 -> 60023, in one pass a round (359 passes before). The rounds and
// the wall time are m6's (3 -> 12 rounds, 5.8 -> 13.7 s): R3 of round 1 leaves 3 triangles
// above stop_energy (worst 630.3; with R3b's own passes 1, worst 139.2), the children of the
// quality step's split of edge 2961-2956, made alike in both runs. With R3b's own passes,
// R3d's move of vertex 2991 takes the first two below stop_energy (to 90.27 and 30.15); with
// the engine's pass (C) refuses that move: near 2991 the pass collapsed 2817 -> 2220, 2818 ->
// 2220 and 2821 -> 2991, where R3b's own passes collapsed 2818 -> 2817 and 2821 -> 2223 and
// kept 2817. In rounds 2 to 10 the quality step splits the triangles above stop_energy, and
// R3d moves no corner of those it leaves: (C) at 2961 and 2991, the side of the level set at
// the new vertices, front vertices off the level set frozen; none is left after round 11
// (worst 96.8). dd_d_in ends at worst 94.71 (66.8). Called once: the pass retries a refused
// try only where an end of it changed, and some of the rules read further (the link
// conditions, O's order, (C)), but MEASURED (the pass called again while the last call
// collapsed an edge): all converge; rounds summed 162 and the largest final worst AMIPS 96.8
// (m6), as with one call; 41 outputs changed; collapses 60023 -> 60101 in 377 calls (162);
// wall time summed 41.6 -> 45.8 s; m6 12 rounds, as with one call.
void Growth2d::r3b_collapse(RemeshStats& rs)
{
    m_hook_rs = &rs;
    const bool t_ops_was = m_mesh.m_t_ops;
    const OpRules rules_was = m_mesh.m_op_rules;
    const bool limit_was = m_mesh.m_params.limit_collapse_length;
    m_mesh.m_t_ops = false;
    m_mesh.m_op_rules = OpRules::TriWild;
    // Step 9 (Uday 12-15 night: "Add TriWild's length limit"; the only path since step 9,
    // before it env WMTK_GROW_COLLAPSE_LIMIT_LEN=1): the collapses run with TriWild's
    // limit_collapse_length: the engine refuses a collapse that leaves an edge longer than 4/3
    // of its target (TriOptimizerMesh::collapse_leaves_long_edge(), the R3a split test's
    // bound). MEASURED (runs_12-15/lgm/dd_d, TriWild's AMIPS rule, without the limit): edges
    // >= 4/3 l s after R3a 0 every round, after R3b 110-185 (15-43 under the old AMIPS rule),
    // split again by the next round's R3a: about 120 splits and 120 collapses a round from
    // round 3, each such round claiming 1-4 simplices, 4 -> 7 rounds.
    m_mesh.m_params.limit_collapse_length = true;
    const size_t nv0 = m_mesh.get_vertices().size();
    m_mesh.collapse_all_edges(true);
    rs.collapses += nv0 - m_mesh.get_vertices().size();
    m_mesh.m_t_ops = t_ops_was;
    m_mesh.m_op_rules = rules_was;
    m_mesh.m_params.limit_collapse_length = limit_was;
    m_hook_rs = nullptr;
    m_r3_fixup = nullptr;
    m_c_pending = false;
    m_r3_removed.clear();
    for (const auto& [a, b] : all_edges()) {
        const double sr = sizing(a, b), l2 = (P(a) - P(b)).squaredNorm();
        if (l2 < m_mesh.m_params.collapsing_l2 * sr * sr) ++rs.short_left;
    }
}

// R3c, swaps: the engine's swap pass (swap_all_edges()), as TriWild's loop calls it, on the
// refreshed stored quality, under TriWild's rules, to convergence, longest first, with the
// swap hook (above). MEASURED (against R3c's own pass over the edges, longest first): all 65
// converge; rounds summed 162 -> 160 (dd_c_in and two_points one fewer), the largest final
// worst AMIPS 96.8 (m6, unchanged), wall time summed 41.5 -> 42.9 s, 62 outputs changed;
// swaps 8279 -> 9163. The hook runs before the engine's refusal of a tracked edge, so it
// counts those edges as two tracked features (21155) or as O's.
void Growth2d::r3c_swap(RemeshStats& rs)
{
    for (const Tuple& f : m_mesh.get_faces()) {
        m_mesh.m_face_attribute[f.fid(m_mesh)].m_quality = m_mesh.get_quality(f);
    }
    m_swap_hook_rs = &rs;
    const OpRules saved_rules = m_mesh.m_op_rules;
    m_mesh.m_op_rules = OpRules::TriWild;
    rs.swaps = m_mesh.swap_all_edges();
    m_mesh.m_op_rules = saved_rules;
    m_swap_hook_rs = nullptr;
    m_r3_fixup = nullptr;
}

// R3d, one smoothing pass (Uday 12-13): the engine's pass (smooth_all_vertices(1)) under
// TriWild's rules, AMIPS, the stored quality refreshed first (its veto reads it), the frames
// off, m_t_ops on (the tubes read the tags as stored). The vertex rules read the grow loop's O
// (on_front(), the labels) through m_t_ops_grow_smooth_role and m_t_ops_grow_side_ok, not
// face-label sides, which miss O's one- and zero-dimensional parts:
//  - the domain wall frozen; a tracked point moves inside its anchor's ball; a vertex of a
//    tracked curve moves by the engine's held move, inside its tube (the per-tag tubes,
//    eps);
//  - every other vertex moves as one vertex: the rule on f at a vertex of O (side[v] 1;
//    main.tex, Implementation), a vertex off O has no such rule; a front vertex moves under
//    the rule on f at a front vertex and the rule on the front (front_within());
//  - every move refused if a triangle inverts, by the engine's quality veto, or by the
//    after-check (invariants(), m_t_ops_grow_check: the forbidden-face rule); a move off the
//    tracked curves whose full step is refused tries shorter steps. As 3D's.
// Its moves are not changes for convergence (of R3's changes the exit test reads only the
// quality). R3 reads the engine's stored state: a vertex's feature dimension is 2 minus its
// stored order (TriOptimizerMesh::substructure_order_of_vertex(); 3D's 3 minus), and the wall
// is the box rule's sides (on_bbox_faces; smooth_before() refuses those vertices too). As 3D's.
int Growth2d::feature_dim_v(const size_t v)
{
    return 2 - int(m_mesh.substructure_order_of_vertex(v));
}

// Log only: vert_capacity() where the last R3 started and ended (new vertices since).
void Growth2d::r3d_smooth(RemeshStats& rs)
{
    const double t0 = elapsed();
    const auto front_off = [&]() {
        size_t n = 0;
        for (const Tuple& t : m_mesh.get_vertices()) {
            const size_t v = t.vid(m_mesh);
            n += on_front(v) && std::abs(dist(v) - m_delta) > m_tol;
        }
        return n;
    };
    rs.d_off_before = front_off();
    // Per vertex at the pass's start (labels and connectivity do not change in it, and a
    // vertex's own f only by its own move): its role, its side (1 O off the front, else 0),
    // f and position.
    const size_t nv = m_mesh.vert_capacity();
    std::vector<char> role(nv, 0), side(nv, 0);
    std::vector<Rational> f2_was(nv); // f^2 before the pass, at a vertex of O
    std::vector<Vector2d> was(nv);
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        was[v] = P(v);
        const bool wall = !m_mesh.m_vertex_attribute[v].on_bbox_faces.empty();
        if (wall) {
            ++rs.d_wall;
        } else {
            // A smoothing move answers to the rules on smoothing moves of main.tex,
            // Implementation (the rule on f below, the forbidden-face rule and the inversion
            // test in the after-check, the engine's tubes and anchors); on a tracked curve by
            // the engine's held move.
            role[v] = 1;
            side[v] = on_front(v) ? 2 : inO_v(v) ? 1 : 0;
            if (side[v]) f2_was[v] = f2(v);
            rs.d_ball += feature_dim_v(v) == 0; // a tracked point, held in its anchor's ball
        }
    }
    m_mesh.m_t_ops_grow_smooth_role = [&](const size_t v) { // called where the move of v starts
        if (v >= nv || role[v] == 0) return 0;
        return 1;
    };
    // The rule on f: "After a smoothing or a collapse, a vertex of O may have f > delta + tau
    // only if it was already a vertex of O with f > delta + tau before the operation, and the
    // operation did not raise f at it" (main.tex, Implementation); side[v] 1 at a vertex of O
    // off the front, 2 at a front vertex. At a front vertex with its lower side
    // (envelope_rule.tex): a front vertex not in I that is inside after the move was inside
    // before, and f did not fall; so a front vertex within tau of delta stays within tau, and
    // the others get no further from it. Then the rule on the front for the front edges at
    // it, (b) read with v where the pass found it (it moves once in the pass; its neighbours
    // where they are now). The rule on the front does not imply the rule on f at the vertex
    // (a move along a straight part of the front changes no front edge as a set and can take
    // a front vertex off the level set), nor the reverse (envelope_rule.tex, Proposition 4).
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
            if (!ok) {
                ++rs.d_env_f;
                return false;
            }
            return front_within(front_at(v, p), front_at(v, was[v]), rs.d_env_a, rs.d_env_b);
        }
        const bool ok = grow_exact::f_le(q, m_cp.delta + m_cp.tau) || q <= f2_was[v];
        rs.d_side += ok ? 0 : 1;
        return ok;
    };
    for (const Tuple& f : m_mesh.get_faces()) {
        m_mesh.m_face_attribute[f.fid(m_mesh)].m_quality = m_mesh.get_quality(f);
    }
    const OpRules saved_rules = m_mesh.m_op_rules;
    const bool t_ops_was = m_mesh.m_t_ops, frames = m_mesh.m_params.debug_output;
    m_mesh.m_op_rules = OpRules::TriWild;
    m_mesh.m_t_ops = true;
    m_mesh.m_params.debug_output = false;
    // R3d's moves of vertices off the tracked curves take tries (Optimize2d.cpp
    // smooth_after()). As 3D's.
    m_r3_moves = true;
    m_mesh.smooth_all_vertices(1);
    m_r3_moves = false;
    // The engine's rounding sweep (round_all_vertices()), as TriWild's local_operations()
    // follows every smoothing pass with it. A rounding moves no double position (it sets the
    // exact position to it) and is refused if a triangle at the vertex inverts; it asks no
    // invariants(). As 3D's. MEASURED: it rounded no
    // vertex in any round, outputs byte-identical to the loop without it; in 2D R3d's
    // smoothing pass leaves no vertex un-rounded, and none is un-rounded where R3b starts.
    rs.d_rounded = m_mesh.round_all_vertices();
    rs.ur_left = m_mesh.count_unrounded();
    m_mesh.m_params.debug_output = frames;
    m_mesh.m_t_ops = t_ops_was;
    m_mesh.m_op_rules = saved_rules;
    m_mesh.m_t_ops_grow_smooth_role = nullptr;
    m_mesh.m_t_ops_grow_side_ok = nullptr;
    rs.d_accepted = m_mesh.m_smooth_rejects.accepted.load();
    rs.d_pre_inverted = m_mesh.m_smooth_rejects.already_inverted.load();
    rs.d_envelope = m_mesh.m_smooth_rejects.envelope.load();
    rs.d_inverted = m_mesh.m_smooth_rejects.inverted.load();
    rs.d_quality = m_mesh.m_smooth_rejects.quality.load();
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (v >= nv || P(v) == was[v]) continue;
        ++rs.d_moved;
        rs.d_moved_front += side[v] == 2;
        const int fd = feature_dim_v(v);
        rs.d_moved_curve += fd == 1;
        rs.d_moved_point += fd == 0;
    }
    rs.d_off_after = front_off();
    rs.t_smooth = elapsed() - t0;
    logger().info(
        "\t[grow] round {} (R3d): one smoothing pass, vertices moved {}, of "
        "them on the front {}, on a tracked curve {}, tracked points {}; frozen: "
        "the domain wall {}, front vertices on a curve 0; refused: the "
        "side of the level set {}, a "
        "front vertex newly breaking (C) 0, a front edge further outside delta +- tol than "
        "before the slide (change G') 0 positions (of them AMIPS moves of front vertices off "
        "the level set 0), the sliding vertices it left in place 0 (of them with a front "
        "edge outside delta +- tol where the pass started 0; such sliding vertices 0); the "
        "engine "
        "(its counts include "
        "the level-set "
        "slide's inner solves): accepted {}, pre-inverted {}, envelope {}, inverted {}, "
        "quality {}; front vertices off the level set by more than tol {} -> {}; R3d {:.3f} s",
        m_round,
        rs.d_moved,
        rs.d_moved_front,
        rs.d_moved_curve,
        rs.d_moved_point,
        rs.d_wall,
        rs.d_side,
        rs.d_accepted,
        rs.d_pre_inverted,
        rs.d_envelope,
        rs.d_inverted,
        rs.d_quality,
        rs.d_off_before,
        rs.d_off_after,
        rs.t_smooth);
    logger().info(
        "\t[grow] round {} (R3d): the rounding sweep rounded {} vertices, un-rounded left {}",
        m_round,
        rs.d_rounded,
        rs.ur_left);
    {
        double worst = 0.;
        const auto [kept, total] = m_mesh.feature_retention(&worst);
        logger().info(
            "\t[grow] round {} (R3d): anchored tracked points given a move {}, moved {}; "
            "anchors with a vertex within their radius {} of {} (feature_retention(); the "
            "others' worst distance / radius {:.4g})",
            m_round,
            rs.d_ball,
            rs.d_moved_point,
            kept,
            total,
            worst);
    }
}

void Growth2d::remesh_r3(RemeshStats& rs)
{
    r3_begin();
    {
        std::vector<FrontSeg> g;
        for (const auto& [a, b] : all_edges())
            if (front_edge(a, b)) g.push_back({{P(a), P(b)}});
        m_front_F = front_envelope(g, m_l_term);
    }
    const double t0 = elapsed();
    m_od_s = -1, m_od_op = 0;
    od_ev("end-of-growth");
    rs.splits = r3a_split();
    od_ev("remeshing-splits");
    if (!m_redo_vs.empty()) { // the splits and the swaps alone, as 3D's
        for (const Tuple& f : m_mesh.get_faces())
            m_mesh.m_face_attribute[f.fid(m_mesh)].m_quality = m_mesh.get_quality(f);
        r3c_swap(rs);
        od_ev("remeshing-swaps");
        r3_end();
        m_front_F.reset();
        return;
    }
    // The stored quality the engine's AMIPS rule reads, fresh (r3b_collapse()).
    for (const Tuple& f : m_mesh.get_faces()) {
        m_mesh.m_face_attribute[f.fid(m_mesh)].m_quality = m_mesh.get_quality(f);
    }
    r3b_collapse(rs);
    od_ev("remeshing-collapses");
    r3c_swap(rs);
    od_ev("remeshing-swaps");
    rs.t_passes += elapsed() - t0;
    r3d_smooth(rs);
    r3_end();
    od_ev("remeshing-smoothing");
    m_front_F.reset();
    logger().info(
        "\t[grow] round {} (R3): the rule on the front, eps = l = {:.6g}: collapses of "
        "front vertices admitted {}, refused off a front edge {}, by (a) {}, by (b) {}; "
        "smoothing moves of front vertices refused by the rule on f {}, by (a) {}, by (b) {}; "
        "front vertices smoothed {}",
        m_round,
        m_l_term,
        rs.c_env_ok,
        rs.c_front,
        rs.c_env_a,
        rs.c_env_b,
        rs.d_env_f,
        rs.d_env_a,
        rs.d_env_b,
        rs.d_moved_front);
    envelope_reach(rs);
    m_oriented_from = 0;
    if (!positively_oriented(m_round, 0)) m_stopped = true;
    rs.c_after = front_breaking_C();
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
    {
        double smin = std::numeric_limits<double>::infinity(), smax = 0;
        for (const Tuple& t : m_mesh.get_vertices()) {
            smin = std::min(smin, m_mesh.m_vertex_attribute[t.vid(m_mesh)].m_sizing_scalar);
            smax = std::max(smax, m_mesh.m_vertex_attribute[t.vid(m_mesh)].m_sizing_scalar);
        }
        logger().info(
            "\t[grow] R3: target length l {:.6g} ({:.4g} delta, {:.4g} l_k), sizing "
            "scalars s {:.4g} to {:.4g}; split at >= {:.4g} l s, collapse below {:.4g} l s",
            m_mesh.m_params.l,
            m_mesh.m_params.l / m_delta,
            m_mesh.m_params.l / m_l_term,
            smin,
            smax,
            std::sqrt(m_mesh.m_params.splitting_l2) / m_mesh.m_params.l,
            std::sqrt(m_mesh.m_params.collapsing_l2) / m_mesh.m_params.l);
    }
}

void Growth2d::remesh()
{
    // Log only: the front vertices R3's splits of front edges made, counted at the stop
    // as the front vertices with an index >= r3_first. In R3 only splits make
    // vertices, a split's vertex takes an index larger than that of every other vertex
    // of the mesh (main.tex, Implementation; the engine renumbers only in
    // consolidate_mesh(), which R3 does not call), and a front vertex is made only by a
    // split of a front edge. MEASURED: comparing positions instead also counted the
    // front vertices R3's smoothing moves (since 1fefe54e81): 493 against 12 over the
    // stops of the 9 3D cases.
    const size_t r3_first = m_mesh.vert_capacity();
    const double t0 = elapsed();
    if (m_eag_stop) { // no remeshing; the dump's picture
        m_od_s = -1, m_od_op = 0;
        od_ev("end-of-growth");
    } else {
        remesh_r3(m_rs);
    }
    m_t_r3 = elapsed() - t0;
    size_t q_bad = 0;
    double q_worst = 0;
    for (const size_t fid : all_fids()) {
        const double q = amips_q(m_mesh.oriented_tri_vids(fid));
        q_worst = std::max(q_worst, q);
        q_bad += q > m_mesh.m_params.stop_energy;
    }
    m_round_stop = m_eag_stop;
    logger().info(
        "\t[grow] round {} exit test: front conditions after Growth {}; triangles "
        "above stop_energy {} after Growth {} (worst {:.4g}), after R3 {} (worst "
        "{:.4g}); stall refinement: {}; exit {}",
        m_round,
        m_g_ok ? "pass" : "fail",
        m_mesh.m_params.stop_energy,
        m_n_bad,
        m_worst,
        q_bad,
        q_worst,
        m_sr_what,
        m_round_stop ? "yes" : "no");
    if (m_round_stop) {
        size_t made = 0, made_beyond = 0;
        for (const Tuple& t : m_mesh.get_vertices()) {
            const size_t v = t.vid(m_mesh);
            if (v < r3_first || !on_front(v)) continue;
            ++made;
            made_beyond += beyond(v);
        }
        logger().info(
            "\t[grow] round {} at the stop: front vertices made by R3's splits of "
            "front edges {}, of them beyond delta + tau {}",
            m_round,
            made,
            made_beyond);
    }
}

} // namespace wmtk::components::topological_offset
