// What the engine's remeshing passes need of the growth loop on triangle meshes: the substructures
// of O and I, the hooks, the labels after a collapse or a swap, the front's envelopes and the
// passes. The 3D twin is GrowthRemesh3d.cpp.
#include "Growth2d.hpp"

#include <algorithm>

namespace wmtk::components::topological_offset {

bool Growth2d::in_c(const bool of_i, const int label)
{
    return of_i ? label == 1 : label != 0;
}

bool Growth2d::sub_edge(const bool of_i, const size_t a, const size_t b)
{
    if (!in_c(of_i, m_mesh.m_edge_extra[eid_of({{a, b}})].label)) return false;
    size_t n = 0;
    for (const size_t f : m_mesh.get_incident_fids_for_edge(a, b))
        n += in_c(of_i, m_mesh.m_face_extra[f].label);
    return n <= 1;
}

// TriMesh::substructure_link_condition() for the collapse of (u, v), with the edges for which
// in_sub holds as the substructure: refused if (u, v) is in it less than both ends are (order: 0 on
// no edge of it, 1 on two, 2 otherwise), if the links of u and v in it meet, or if their links in
// the mesh, coned over it, meet in more than the link of (u, v).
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
    for (const size_t x : nu) {
        if (std::binary_search(nv.begin(), nv.end(), x)) return false;
    }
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
    // The cone's top is in both links iff both ends are on the substructure, and in that of (u, v)
    // iff the edge is.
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

// A simplex that a collapse makes of two is in I if either was, else in O if either was.
int Growth2d::merge_label(const int x, const int y)
{
    return x == 1 || y == 1 ? 1 : x != 0 || y != 0 ? 2 : 0;
}

void Growth2d::set_remesh_hooks()
{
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
        // A move or a collapse leaves no vertex of O beyond that was not one before, and does not
        // raise f at one that was. A collapse moves no vertex, and only b can join O.
        if (inO_v(a) && !inO_v(b) && beyond(b)) return false;
        if (!rules_sub(true, a, b) || (on_front(a) && !front_collapse_ok(a, b))) return false;
        collapse_fixup(a, b);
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
        if (opps.size() != 1) return true; // TriMesh::swap_edge() refuses it
        const size_t v1 = t.vid(m_mesh), v2 = t.switch_vertex(m_mesh).vid(m_mesh);
        // No swap removes an edge of the substructure of O, so none removes a front edge, or of I.
        // None makes a front edge: both triangles have one label, which the new edge takes.
        if (sub_edge(false, v1, v2) || sub_edge(true, v1, v2)) return false;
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
            m_fx_rim.push_back({{{x, y}}, m_mesh.m_edge_extra[eid_of({{x, y}})]});
        m_fx_made = EdgeExtra2d();
        m_fx_made.label = m_mesh.m_face_extra[g1].label;
        m_fx_cd = {{v3, v4}};
        m_label_fixup = [&]() {
            for (const auto& [xy, x] : m_fx_rim) m_mesh.m_edge_extra[eid_of(xy)] = x;
            m_mesh.m_edge_extra[eid_of(m_fx_cd)] = m_fx_made;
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
    m_folds_now = folds_among(all_vids());
    std::vector<FrontSeg> front;
    for (const auto& [a, b] : front_edges()) front.push_back({{position(a), position(b)}});
    m_front_F = front_envelope(front, m_l);

    // The engine calls this after every operation and rolls it back on false: no claimed triangle
    // has a forbidden face, and the front has no fold that was not there. The features kept hold
    // only while nothing but splits changes the mesh, so those of the triangles removed and made go
    // before the check reads the new mesh, and again after a refusal; a feature reads no position,
    // so a move leaves every one true.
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
        for (const Tuple& t : tris) {
            if (!claimed_forbidden(t.fid(m_mesh))) continue;
            if (forget) {
                memo_forget(m_removed_cells);
                memo_forget(made_cells);
            }
            return false;
        }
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

// The engine's pass, longest edge first.
void Growth2d::split_long_edges()
{
    m_mesh.m_edge_split_mode = EdgeSplitMode::Optimization;
    m_mesh.split_all_edges();
}

bool Growth2d::rules_sub(const bool of_i, const size_t a, const size_t b)
{
    // No vertex a of O on no edge of O is removed. If a is in the substructure, (a, b) is an edge
    // of it, and a is on two of its edges.
    if (!in_c(of_i, m_mesh.m_vertex_extra[a].label)) return true;
    bool on_edge = false;
    std::vector<size_t> sub; // the edges of the substructure at a, by their other end
    for (const size_t y : link(a)) {
        if (!in_c(of_i, m_mesh.m_edge_extra[eid_of({{a, y}})].label)) continue;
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

std::vector<Growth2d::FrontSeg> Growth2d::front_at(const size_t v, const Vector2d& p)
{
    std::vector<FrontSeg> g;
    for (const size_t y : link(v))
        if (front_edge({{v, y}})) g.push_back({{p, position(y)}});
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

bool Growth2d::front_within(const std::vector<FrontSeg>& made, const std::vector<FrontSeg>& before)
{
    return in_envelope(m_front_F.get(), made) &&
           in_envelope(front_envelope(before, m_l).get(), made);
}

// A collapse of a into b makes the front edges of a without (a, b), with b in place of a.
bool Growth2d::front_collapse_ok(const size_t a, const size_t b)
{
    if (!front_edge({{a, b}}) || !rules_sub(false, a, b)) return false;
    std::vector<FrontSeg> made;
    for (const size_t y : link(a))
        if (y != b && front_edge({{a, y}})) made.push_back({{position(b), position(y)}});
    return made.empty() || front_within(made, front_at(a, position(a)));
}

void Growth2d::collapse_fixup(const size_t a, const size_t b)
{
    const std::vector<size_t> la = link(a), lb = link(b);
    m_fx_ex.clear();
    for (const size_t y : la) {
        if (y != b) m_fx_ex[y] = m_mesh.m_edge_extra[eid_of({{a, y}})];
    }
    for (const size_t y : lb) {
        if (y == a) continue;
        const EdgeExtra2d& e = m_mesh.m_edge_extra[eid_of({{b, y}})];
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
        for (const auto& [y, x] : m_fx_ex) m_mesh.m_edge_extra[eid_of({{m_fx_b, y}})] = x;
    };
}

// The engine's pass as TriWild calls it, for the edges shorter than 4/5 of the target length. A new
// triangle may not be worse than the worst at a before, or than stop_energy.
void Growth2d::collapse_short_edges()
{
    m_collapsing = true;
    const OpRules rules_was = m_mesh.m_op_rules;
    const bool limit_was = m_mesh.m_params.limit_collapse_length;
    m_mesh.m_op_rules = OpRules::TriWild;
    m_mesh.m_params.limit_collapse_length = true;
    m_mesh.collapse_all_edges(true);
    m_mesh.m_op_rules = rules_was;
    m_mesh.m_params.limit_collapse_length = limit_was;
    m_collapsing = false;
    m_label_fixup = nullptr;
    m_c_pending = false;
    m_removed_cells.clear();
}

// The engine's pass, once, as TriWild calls it.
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
    for (const size_t v : all_vids()) {
        was[v] = position(v);
        const bool wall = !m_mesh.m_vertex_attribute[v].on_bbox_faces.empty();
        if (!wall) {
            role[v] = 1;
            side[v] = on_front(v) ? 2 : inO_v(v) ? 1 : 0;
            if (side[v]) f2_was[v] = f_at(v).f2;
        }
    }
    m_mesh.m_t_ops_grow_smooth_role = [&](const size_t v) {
        return v < nv && role[v] != 0 ? 1 : 0;
    };
    // A move leaves no vertex of O beyond that was not one before, and does not raise f at one that
    // was; at a front vertex not in I the same holds inside. The front edges it moves stay within
    // the envelopes.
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
    const bool frames = m_mesh.m_params.debug_output;
    m_mesh.m_op_rules = OpRules::TriWild;
    m_mesh.m_params.debug_output = false;
    m_smoothing = true;
    m_mesh.smooth_all_vertices(1);
    m_smoothing = false;
    // Else a vertex rounds only where its move starts, and one whose rounding inverted a triangle
    // then stays exact.
    m_mesh.round_all_vertices();
    m_mesh.m_params.debug_output = frames;
    m_mesh.m_op_rules = saved_rules;
    m_mesh.m_t_ops_grow_smooth_role = nullptr;
    m_mesh.m_t_ops_grow_side_ok = nullptr;
}

void Growth2d::refresh_quality()
{
    for (const Tuple& f : m_mesh.get_faces())
        m_mesh.m_face_attribute[f.fid(m_mesh)].m_quality = m_mesh.get_quality(f);
}

void Growth2d::remesh()
{
    remesh_begin();
    split_long_edges();
    // After an undone pass from I only the mesh gets finer. Not without the swaps: the next pass
    // would meet the same thin triangles, and fold there again.
    if (!m_redo_vs.empty()) {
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

} // namespace wmtk::components::topological_offset
