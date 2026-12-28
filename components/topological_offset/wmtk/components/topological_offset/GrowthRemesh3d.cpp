// What the engine's remeshing passes need of the growth loop on tet meshes: the substructures of O
// and I, the hooks, the front's envelopes and the passes. The 2D twin is GrowthRemesh2d.cpp.
#include "Growth3d.hpp"

#include <wmtk/utils/VectorUtils.h>

#include <algorithm>

namespace wmtk::components::topological_offset {

bool Growth3d::in_c(const bool of_i, const int label)
{
    return of_i ? label == 1 : label != 0;
}

bool Growth3d::sub_face(const bool of_i, const F3& f)
{
    if (!in_c(of_i, label_f(f))) return false;
    size_t n = 0;
    for (const size_t t : tids_at_face(f)) n += in_c(of_i, label_t(t));
    return n <= 1;
}

bool Growth3d::sub_edge1(const bool of_i, const size_t a, const size_t b)
{
    if (!in_c(of_i, m_mesh.m_edge_attribute[eid_of(a, b)].label)) return false;
    for (const F3& f : faces_at_edge(a, b)) {
        if (in_c(of_i, label_f(f))) return false;
    }
    return true;
}

size_t Growth3d::sub_order_e(const bool of_i, const size_t a, const size_t b)
{
    if (sub_edge1(of_i, a, b)) return 2;
    size_t n = 0;
    for (const F3& f : faces_at_edge(a, b)) n += sub_face(of_i, f);
    return n == 0 ? 0 : n == 2 ? 1 : 2;
}

size_t Growth3d::sub_order_v(const bool of_i, const size_t v)
{
    if (!in_c(of_i, m_mesh.m_vertex_extra[v].label)) return 0;
    bool on_edge = false;
    size_t n1 = 0;
    for (const size_t u : link(v)) {
        if (!in_c(of_i, m_mesh.m_edge_attribute[eid_of(v, u)].label)) continue;
        on_edge = true;
        n1 += sub_edge1(of_i, v, u);
    }
    if (!on_edge) return 3;
    size_t o = m_mesh.compute_vertex_order(v);
    if (n1 == 2) o = std::max<size_t>(o, 2);
    if (n1 == 1 || n1 >= 3) o = 3;
    return o;
}

size_t Growth3d::sub_order(const bool of_i, const int dim, const std::array<size_t, 3>& x)
{
    if (dim == 2) return sub_face(of_i, x) ? size_t(1) : size_t(0);
    return dim == 1 ? sub_order_e(of_i, x[0], x[1]) : sub_order_v(of_i, x[0]);
}

void Growth3d::sub_install(const SubFn& sub, SubKept& kept)
{
    m_mesh.m_t_ops_grow_sub = [&sub, &kept](const int dim, const std::array<size_t, 3>& x) {
        std::array<size_t, 3> k = x; // the simplex's dim + 1 vertices, sorted
        std::sort(k.begin(), k.begin() + (dim + 1));
        const auto it = kept.sub.find({dim, k});
        if (it != kept.sub.end()) return it->second;
        const size_t r = sub(dim, k);
        kept.sub.emplace(std::make_pair(dim, k), r);
        return r;
    };
    m_mesh.m_t_ops_grow_sub_on = [&](const size_t v) {
        const auto it = kept.on.find(v);
        if (it != kept.on.end()) return it->second;
        bool r = false;
        for (const F3& f : faces_at(v)) {
            if (m_mesh.m_t_ops_grow_sub(2, f) != 0) {
                r = true;
                break;
            }
        }
        kept.on.emplace(v, r);
        return r;
    };
}

// A collapse changes the answers of the simplices of the tets it removes and of those with b of the
// tets it makes. A refused one rolls back to what they read, so it drops none.
void Growth3d::kept_drop(Kept2& k, const std::vector<T4>& removed, const size_t a, const size_t b)
{
    std::vector<size_t> vs;
    std::vector<E2> es;
    std::vector<F3> fs;
    const auto put = [&](const T4& t) {
        for (const E2& e : edges_of_tet(t)) es.push_back(e);
        for (const F3& f : faces_of(t)) fs.push_back(f);
    };
    for (const T4& t : removed) {
        vs.insert(vs.end(), t.begin(), t.end());
        put(t);
        if (std::find(t.begin(), t.end(), b) != t.end()) continue;
        T4 m = t;
        for (size_t& x : m) {
            if (x == a) x = b;
        }
        put(sorted<4>(m));
    }
    const size_t none = size_t(-1);
    for (SubKept* s : {&k.o, &k.i}) {
        for (const size_t v : vs) {
            s->on.erase(v);
            s->sub.erase({0, {{v, none, none}}});
        }
        for (const E2& e : es) s->sub.erase({1, {{e[0], e[1], none}}});
        for (const F3& f : fs) s->sub.erase({2, f});
    }
}

void Growth3d::sub_clear()
{
    m_mesh.m_t_ops_grow_sub = nullptr;
    m_mesh.m_t_ops_grow_sub_on = nullptr;
}

bool Growth3d::link_ok_with(const size_t a, const size_t b, const SubFn& sub, SubKept& kept)
{
    sub_install(sub, kept);
    const bool ok = m_mesh.substructure_link_condition(m_mesh.tuple_from_edge({{a, b}}));
    sub_clear();
    return ok;
}

void Growth3d::set_remesh_hooks()
{
    // The engine keeps every tracked face within its labels' envelopes, also those under the front.
    m_mesh.m_t_ops_grow_hold_tracked = true;
    m_o_sub = [&](const int dim, const std::array<size_t, 3>& x) {
        return sub_order(false, dim, x);
    };
    m_i_sub = [&](const int dim, const std::array<size_t, 3>& x) {
        return sub_order(true, dim, x);
    };
    m_mesh.m_t_ops_grow_collapse_vertex = [&](const size_t a, const size_t b) {
        if (m_hook_kept == nullptr) return true;
        m_hook_pending = false;
        for (const size_t t : tids_at(a)) {
            T4 ws = m_mesh.oriented_tet_vids(t);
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
        m_removed_cells.clear();
        for (const size_t t : tids_at(a))
            m_removed_cells.push_back(sorted<4>(m_mesh.oriented_tet_vids(t)));
        m_collapse_images.clear();
        for (T4 t : m_removed_cells) {
            if (std::find(t.begin(), t.end(), b) != t.end()) continue;
            for (size_t& w : t) {
                if (w == a) w = b;
            }
            m_collapse_images.push_back(sorted<4>(t));
        }
        m_made_cells.clear();
        m_hook_a = a;
        m_hook_b = b;
        m_hook_pending = true;
        return true;
    };
    m_mesh.m_t_ops_grow_collapse_last = [&](const size_t a, const size_t b) {
        if (m_hook_kept == nullptr) return true;
        return rules_link(false, a, b, *m_hook_kept) && rules_link(true, a, b, *m_hook_kept);
    };
    // No swap removes a simplex of O's substructure, so none changes or makes a front face: the
    // tets of the ring are all in O or all not. An edge on a tracked surface is the engine's
    // surface flip.
    m_mesh.m_t_ops_grow_swap_hook = [&](const std::vector<size_t>& tids, const bool surface) {
        if (!m_swapping) return true;
        std::vector<size_t> common;
        for (const size_t v : m_mesh.oriented_tet_vids(tids[0])) {
            bool all = true;
            for (const size_t t : tids) {
                const T4 vs = m_mesh.oriented_tet_vids(t);
                all = all && std::find(vs.begin(), vs.end(), v) != vs.end();
            }
            if (all) common.push_back(v);
        }
        std::sort(common.begin(), common.end());
        if (common.size() == 2) {
            if (!surface && !edge_free(common[0], common[1])) return false;
            // A swap may replace two triangles of a tracked surface by the other two on their four
            // vertices, if both carry the same tags; swap_before_surface() reads the tets' tags and
            // I's label.
            if (surface) {
                std::vector<CellTag> own; // of the tracked triangles at the edge, the two replaced
                for (const F3& f : faces_at_edge(common[0], common[1])) {
                    const size_t fid = fid_of(f);
                    if (m_mesh.m_face_attribute[fid].m_is_surface_fs)
                        own.push_back(m_mesh.face_own_tags_held(fid));
                }
                if (own.size() != 2 || own[0] != own[1]) return false;
            }
            if (sub_order_e(false, common[0], common[1]) != 0) return false;
            // It removes no simplex of I's substructure, except the two triangles uvx, uvy so
            // replaced, with (u, v), if it removes nothing else of it and (x, y) is no edge of I.
            if (sub_order_e(true, common[0], common[1]) != 0) {
                std::vector<size_t> xy; // the apexes of the substructure's triangles at (u,v)
                bool replaced = surface; // each of them one of the two tracked triangles
                for (const F3& f : faces_at_edge(common[0], common[1])) {
                    if (!sub_face(true, f)) continue;
                    replaced = replaced && m_mesh.m_face_attribute[fid_of(f)].m_is_surface_fs;
                    for (const size_t v : f)
                        if (v != common[0] && v != common[1]) xy.push_back(v);
                }
                bool ok = replaced && xy.size() == 2;
                if (ok) {
                    const std::vector<size_t> lx = link(xy[0]);
                    ok = !std::binary_search(lx.begin(), lx.end(), xy[1]) ||
                         m_mesh.m_edge_attribute[eid_of(xy[0], xy[1])].label != 1;
                }
                if (!ok) return false;
            }
        } else if (common.size() == 3) {
            const F3 f{{common[0], common[1], common[2]}};
            if (sub_face(false, f) || sub_face(true, f)) return false;
        }
        m_removed_cells.clear();
        for (const size_t t : tids) m_removed_cells.push_back(sorted_tet(t));
        m_made_cells.clear();
        return true;
    };
}

void Growth3d::memo_forget(const std::vector<T4>& ts)
{
    for (const T4& t : ts) {
        m_tfs.of_t.erase(t);
        for (const F3& f : faces_of(t)) m_tfs.of_f.erase(f);
        for (const E2& e : edges_of_tet(t)) m_tfs.of_e.erase(e);
        for (const size_t v : t) m_tfs.of_v.erase(v);
    }
}

std::vector<E2> Growth3d::edges_of_cells(const std::vector<T4>& ts)
{
    std::vector<E2> es;
    for (const T4& t4 : ts)
        for (const F3& f : faces_of(t4))
            if (inO_f(f) && front_face(f))
                for (const E2& e : edges_of_face(f)) es.push_back(e);
    vector_unique(es);
    return es;
}

void Growth3d::remesh_begin()
{
    std::vector<T4> all;
    for (const size_t t : all_tids()) all.push_back(sorted_tet(t));
    m_folds_now = folds_among(edges_of_cells(all));
    std::vector<FrontTri> front;
    for (const F3& f : all_faces())
        if (front_face(f)) front.push_back(front_tri(f, f[0], position(f[0])));
    m_front_F = front_envelope(front, m_l);

    // The engine calls this after every operation and rolls it back on false: no claimed tet has a
    // forbidden face, and the front has no fold that was not there. The features kept hold only
    // while nothing but splits changes the mesh, so those of the tets removed and made go before
    // the check reads the new mesh, and again after a refusal.
    m_mesh.m_t_ops_grow_check = [&](const std::vector<Tuple>& tets) {
        m_made_cells.clear();
        for (const Tuple& t : tets) m_made_cells.push_back(sorted_tet(t.tid(m_mesh)));
        // A feature reads no position, so a move leaves every one true.
        const bool forget = m_fd_phase != 3;
        // Of a collapse the engine hands every tet at b, and only the images of those at a changed.
        const std::vector<T4>& made_cells = m_hook_pending ? m_collapse_images : m_made_cells;
        if (forget) {
            memo_forget(m_removed_cells);
            memo_forget(made_cells);
        }
        for (const T4& t4 : m_made_cells) {
            if (!claimed_forbidden(tid_of(t4))) continue;
            if (forget) {
                memo_forget(m_removed_cells);
                memo_forget(made_cells);
            }
            return false;
        }
        // A collapse of a into b carries a fold (a, x) to (b, x), a split one to the halves.
        const std::vector<E2> es = edges_of_cells(m_made_cells);
        const std::set<E2> now = folds_among(es);
        const bool col = m_hook_pending;
        for (const E2& e : now) {
            bool had = m_fd_phase == 0 || m_folds_now.count(e) > 0;
            if (!had && col && (e[0] == m_hook_b || e[1] == m_hook_b)) {
                const size_t x = e[0] == m_hook_b ? e[1] : e[0];
                had = m_folds_now.count(sorted<2>({{m_hook_a, x}})) > 0;
            }
            if (had) continue;
            if (forget) {
                memo_forget(m_removed_cells);
                memo_forget(made_cells);
            }
            return false;
        }
        for (const E2& e : es) m_folds_now.erase(e);
        m_folds_now.insert(now.begin(), now.end());
        if (m_hook_pending) {
            m_hook_pending = false;
            kept_drop(*m_hook_kept, m_removed_cells, m_hook_a, m_hook_b);
        }
        return true;
    };
}

void Growth3d::remesh_end()
{
    m_mesh.m_t_ops_grow_check = nullptr;
    m_front_F.reset();
}

// The engine's pass, longest edge first. A split waits while a tet at its edge has a longer edge to
// split (split_edge_before()).
void Growth3d::split_long_edges()
{
    m_mesh.m_edge_split_mode = EdgeSplitMode::Optimization;
    m_removed_cells.clear();
    m_mesh.split_all_edges();
}

bool Growth3d::rules_sub(const bool of_i, const size_t a, const size_t b)
{
    // No vertex a of O on no edge of O is removed. If a is in the substructure, (a, b) is an edge
    // of it, a curve edge if a is on one; the curve edges at a (in other than two of its triangles)
    // are none, or two in as many triangles; and its triangles at a are connected through their
    // edges at a.
    const auto in_e = [&](const size_t x, const size_t y) {
        return in_c(of_i, m_mesh.m_edge_attribute[eid_of(x, y)].label);
    };
    if (!in_c(of_i, m_mesh.m_vertex_extra[a].label)) return true;
    bool on_edge = false;
    for (const size_t y : link(a)) on_edge = on_edge || in_e(a, y);
    if (!on_edge) return false;
    const auto sub_tris = [&](const size_t x, const size_t y) {
        size_t n = 0;
        for (const F3& f : faces_at_edge(x, y)) n += sub_face(of_i, f);
        return n;
    };
    const auto in_sub_e = [&](const size_t x, const size_t y) {
        return in_e(x, y) && (sub_edge1(of_i, x, y) || sub_tris(x, y) > 0);
    };
    std::vector<std::pair<size_t, size_t>> curve; // (y, its number of substructure triangles)
    bool a_in_sub = false;
    for (const size_t y : link(a)) {
        if (!in_sub_e(a, y)) continue;
        a_in_sub = true;
        const size_t n = sub_tris(a, y);
        if (n != 2) curve.push_back({y, n});
    }
    if (!a_in_sub) return true;
    if (!in_sub_e(a, b)) return false;
    if (!curve.empty()) {
        bool ab_curve = false;
        for (const auto& [y, n] : curve) ab_curve = ab_curve || y == b;
        if (!ab_curve) return false;
        if (curve.size() != 2 || curve[0].second != curve[1].second) return false;
    }
    std::vector<F3> ts;
    for (const F3& f : faces_at(a))
        if (sub_face(of_i, f)) ts.push_back(f);
    if (ts.size() > 1) {
        const auto other = [&](const F3& f, const size_t y) {
            return std::find(f.begin(), f.end(), y) != f.end();
        };
        std::vector<char> seen(ts.size(), 0);
        std::vector<size_t> stack{0};
        seen[0] = 1;
        size_t reached = 1;
        while (!stack.empty()) {
            const F3 f = ts[stack.back()];
            stack.pop_back();
            for (size_t j = 0; j < ts.size(); ++j) {
                if (seen[j]) continue;
                bool shared = false; // an edge (a, y) of both
                for (const size_t y : f) shared = shared || (y != a && other(ts[j], y));
                if (!shared) continue;
                seen[j] = 1;
                ++reached;
                stack.push_back(j);
            }
        }
        if (reached != ts.size()) return false;
    }
    return true;
}

bool Growth3d::rules_link(const bool of_i, const size_t a, const size_t b, Kept2& kept)
{
    return !in_c(of_i, m_mesh.m_vertex_extra[a].label) ||
           link_ok_with(a, b, of_i ? m_i_sub : m_o_sub, of_i ? kept.i : kept.o);
}

Growth3d::FrontTri Growth3d::front_tri(const F3& f, const size_t x, const Vector3d& px)
{
    FrontTri g;
    for (size_t j = 0; j < 3; ++j) g[j] = f[j] == x ? px : position(f[j]);
    return g;
}

std::vector<Growth3d::FrontTri> Growth3d::front_at(const size_t v, const Vector3d& p)
{
    std::vector<FrontTri> g;
    for (const F3& f : front_faces_at(v)) g.push_back(front_tri(f, v, p));
    return g;
}

std::unique_ptr<Envelope> Growth3d::front_envelope(const std::vector<FrontTri>& g, const double eps)
{
    std::unique_ptr<Envelope> env;
    if (g.empty()) return env;
    std::vector<Eigen::Vector3d> V;
    std::vector<Eigen::Vector3i> T;
    for (const FrontTri& t : g) {
        for (const Vector3d& x : t) V.push_back(x);
        T.emplace_back(int(V.size() - 3), int(V.size() - 2), int(V.size() - 1));
    }
    env = std::make_unique<Envelope>(/*exact=*/true);
    env->init(V, T, eps);
    return env;
}

bool Growth3d::in_envelope(const Envelope* env, const std::vector<FrontTri>& g)
{
    for (const FrontTri& t : g)
        if (env == nullptr || env->empty() || env->is_outside(t)) return false;
    return true;
}

bool Growth3d::front_within(const std::vector<FrontTri>& made, const std::vector<FrontTri>& before)
{
    return in_envelope(m_front_F.get(), made) &&
           in_envelope(front_envelope(before, m_l).get(), made);
}

// A collapse of a into b makes the front faces of a without b, with b in place of a.
bool Growth3d::front_collapse_ok(const size_t a, const size_t b)
{
    const std::vector<F3> fa = front_faces_at(a);
    bool along = false;
    for (const F3& f : fa) along = along || std::find(f.begin(), f.end(), b) != f.end();
    if (!along || !rules_sub(false, a, b)) return false;
    std::vector<FrontTri> made, before;
    for (const F3& f : fa) {
        before.push_back(front_tri(f, a, position(a)));
        if (std::find(f.begin(), f.end(), b) == f.end())
            made.push_back(front_tri(f, a, position(b)));
    }
    return made.empty() || front_within(made, before);
}

// The engine's pass as TetWild calls it, for the edges shorter than 4/5 of the target length. A new
// tet may not be worse than the worst at a before.
void Growth3d::collapse_short_edges()
{
    Kept2 kept;
    m_hook_kept = &kept;
    const OpRules rules_was = m_mesh.m_op_rules;
    const bool limit_was = m_mesh.m_params.limit_collapse_length;
    m_mesh.m_op_rules = OpRules::TetWild;
    m_mesh.m_params.limit_collapse_length = true;
    m_mesh.collapse_all_edges(true);
    m_mesh.m_op_rules = rules_was;
    m_mesh.m_params.limit_collapse_length = limit_was;
    m_hook_kept = nullptr;
    m_hook_pending = false;
}

bool Growth3d::edge_free(const size_t a, const size_t b)
{
    return m_mesh.substructure_order_of_edge({{a, b}}) == 0 &&
           !m_mesh.is_edge_on_bbox(m_mesh.tuple_from_edge({{a, b}}));
}

// The engine's passes, once each, as TetWild calls them.
void Growth3d::swap_edges()
{
    refresh_quality();
    m_swapping = true;
    const OpRules saved_rules = m_mesh.m_op_rules;
    m_mesh.m_op_rules = OpRules::TetWild;
    m_mesh.swap_all_edges_all();
    m_mesh.swap_all_faces();
    m_mesh.m_op_rules = saved_rules;
    m_swapping = false;
}

void Growth3d::smooth_vertices()
{
    const size_t nv = m_mesh.vert_capacity();
    std::vector<char> role(nv, 0), side(nv, 0);
    std::vector<Rational> f2_was(nv); // f^2 before the pass, at a vertex of O
    std::vector<Vector3d> was(nv);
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
    // was; at a front vertex not in I the same holds inside. The front faces it moves stay within
    // the envelopes.
    m_mesh.m_t_ops_grow_side_ok = [&](const size_t v, const Vector3d& p) {
        if (v >= nv || side[v] == 0) return true;
        const Rational q = m_I0.sq_dist(Vector3r(Rational(p[0]), Rational(p[1]), Rational(p[2])));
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
    m_removed_cells.clear();
    refresh_quality();
    const OpRules saved_rules = m_mesh.m_op_rules;
    const bool frames_on = m_mesh.m_params.debug_output;
    m_mesh.m_op_rules = OpRules::TetWild;
    m_mesh.m_params.debug_output = false;
    m_mesh.smooth_all_vertices(1);
    // Else a vertex rounds only where its move starts, and one whose rounding inverted a tet then
    // stays exact.
    m_mesh.round_all_vertices();
    m_mesh.m_params.debug_output = frames_on;
    m_mesh.m_op_rules = saved_rules;
    m_mesh.m_t_ops_grow_smooth_role = nullptr;
    m_mesh.m_t_ops_grow_side_ok = nullptr;
}

void Growth3d::refresh_quality()
{
    for (const Tuple& t : m_mesh.get_tets())
        m_mesh.m_tet_attribute[t.tid(m_mesh)].m_quality = m_mesh.get_quality(t);
}

void Growth3d::remesh()
{
    remesh_begin();
    split_long_edges();
    // After an undone pass from I only the mesh gets finer. Not without the swaps: the next pass
    // would meet the same thin tets, and fold there again.
    if (!m_redo_vs.empty()) {
        swap_edges();
        remesh_end();
        return;
    }
    refresh_quality();
    m_fd_phase = 1;
    collapse_short_edges();
    m_fd_phase = 2;
    swap_edges();
    m_fd_phase = 3;
    smooth_vertices();
    m_fd_phase = 0;
    remesh_end();
    m_oriented_from = 0;
    if (!positively_oriented()) m_stopped = true;
}

} // namespace wmtk::components::topological_offset
