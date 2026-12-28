#include "Growth3d.hpp"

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

// s of an edge: the mean of its ends' sizing scalars, as the engine's gates read it.
double Growth3d::sizing(const size_t a, const size_t b)
{
    return 0.5 * (m_mesh.m_vertex_attribute[a].m_sizing_scalar +
                  m_mesh.m_vertex_attribute[b].m_sizing_scalar);
}

// The domain wall: the faces with one tet (untracked in the engine). The substructure of O, and
// of I with I in place of O (of_i: label 1, else any label): the faces of the complex in at most
// one of its tets (its boundary, the wall included, and its two-dimensional part) and its edges in
// no face of it (its one-dimensional part); 2D's sub_edge() one dimension up.
bool Growth3d::wall_f(const F3& f)
{
    return tids_at_face(f).size() == 1;
}

bool Growth3d::in_c(const bool of_i, const int label)
{
    return of_i ? label == 1 : label != 0;
}

bool Growth3d::sub_face(const bool of_i, const F3& f)
{
    if (!in_c(of_i, m_mesh.m_face_extra[fid_of(f)].label)) return false;
    size_t n = 0;
    for (const size_t t : tids_at_face(f)) n += in_c(of_i, m_mesh.m_tet_attribute[t].label);
    return n <= 1;
}

bool Growth3d::sub_edge1(const bool of_i, const size_t a, const size_t b)
{
    if (!in_c(of_i, m_mesh.m_edge_attribute[eid_of(a, b)].label)) return false;
    for (const F3& f : faces_at_edge(a, b)) {
        if (in_c(of_i, m_mesh.m_face_extra[fid_of(f)].label)) return false;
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

// The collapse pass keeps the answers through its pass, and a collapse a -> b drops only those it
// can change: of the simplices of the tets it removes, and those with b of the tets it makes. A
// refused collapse rolls back to what they read (keyed by sorted vertex ids), so it drops none.
// Why: the link conditions were 19 % of the pass and O's vertex order 16 %, mostly re-reading.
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

// The engine checks every remeshing operation after it (m_t_ops_grow_check, rolled back if
// refused): no d-simplex of O that is not in I is forbidden or has a forbidden face. The
// pre-condition at the front vertices is not read. The feature memo holds only while nothing but
// splits changes the mesh, so a collapse's or a swap's entries go (memo_forget()) before the check
// reads the new mesh, and again after a refusal, whose rollback brings the old stars back.
void Growth3d::set_remesh_hooks()
{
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
        // The rule on f: after a smoothing move or a collapse, a vertex of O may have f > delta +
        // tau only if it was a vertex of O with f > delta + tau before and the operation did not
        // raise f there. A collapse of (a, b) into b moves no vertex, and only b can change
        // membership: it is in O after exactly when a or b was before.
        if (inO_v(a) && !inO_v(b) && beyond(b)) return false;
        if (!rules_sub(true, a, b) || (on_front(a) && !front_collapse_ok(a, b))) return false;
        // The try, for the (C) check (removed_cells: the engine's hook forgets their entries,
        // memo_forget()) and its accept path (the kept answers).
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
    // The swap hook (m_t_ops_grow_swap_hook) runs the rule for O (nothing the swap removes is in
    // O's substructure) and the order-0 rule (no removed edge of stored order 0 off the box), and
    // records the swap for the check. So no swap changes a front face, and none makes one: the
    // ring's tets are all in O or all not. An edge on a tracked surface is left to the engine's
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
            // For d = 3 a swap may replace two triangles of a tracked surface, both in I or both
            // not, by the other two on their four vertices, in I exactly when the replaced ones
            // were; the same for every tracked complex. The engine gives both new triangles the
            // union of the old ones' tags, so the two must carry the same: the face tags here; I's
            // label and the tet tag sets on the two sides in swap_before_surface().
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
            // A swap removes no simplex of I's substructure, except that a replacement of two
            // triangles uvx, uvy of a tracked surface may remove them and (u,v) if it removes
            // nothing else of it and (x,y) is not an edge of I. A swap of (u,v) removes the edge
            // and the triangles at it.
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

bool Growth3d::front_face(const F3& f)
{
    size_t n = 0;
    for (const size_t t : tids_at_face(f)) n += m_mesh.m_tet_attribute[t].label != 0;
    return n == 1;
}

std::vector<Growth3d::E2> Growth3d::edges_of_cells(const std::vector<T4>& ts)
{ // the edges of the front faces of ts
    std::vector<E2> es;
    for (const T4& t4 : ts)
        for (const F3& f : faces_of(t4))
            if (inO_f(f) && front_face(f))
                for (const E2& e : edges_of_face(f)) es.push_back(e);
    std::sort(es.begin(), es.end());
    es.erase(std::unique(es.begin(), es.end()), es.end());
    return es;
}

void Growth3d::remesh_begin()
{
    std::vector<T4> all;
    for (const Tuple& t : m_mesh.get_tets()) all.push_back(sorted_tet(t.tid(m_mesh)));
    m_folds_now = folds_among(edges_of_cells(all));
    std::vector<FrontTri> front;
    for (const F3& f : all_faces())
        if (front_face(f)) front.push_back(front_tri(f, f[0], P(f[0])));
    m_front_F = front_envelope(front, m_l_term);

    m_mesh.m_t_ops_grow_check = [&](const std::vector<Tuple>& tets) {
        m_made_cells.clear();
        for (const Tuple& t : tets) m_made_cells.push_back(sorted_tet(t.tid(m_mesh)));
        // A move (fd_phase 3) changes positions only, and a feature reads tags and simplices, never
        // a position, so a move and its rollback leave every entry true. Why: dropping them took
        // R3d from 24.1 s to 38.7 s.
        const bool forget = m_fd_phase != 3;
        // A collapse changes the closed stars of the faces of the tets it removes (removed_cells)
        // and of those it makes (collapse_images) alone; the other tets of St(b) that the engine
        // hands here keep theirs, and so their entries. Other operations hand only the tets they
        // make. Why: 55 to 57 % of the memo's misses in the collapse checks were entries the
        // collapse did not change.
        const std::vector<T4>& made_cells = m_hook_pending ? m_collapse_images : m_made_cells;
        if (forget) {
            memo_forget(m_removed_cells);
            memo_forget(made_cells);
        }
        // The remeshing keeps the operation's rule (claimed_forbidden()): an operation that leaves
        // a claimed tet with a face the tags forbid is refused. Why: else round 1's collapses made
        // 560 such tets.
        for (const T4& t4 : m_made_cells) {
            if (!claimed_forbidden(tid_of(t4))) continue;
            if (forget) {
                memo_forget(m_removed_cells);
                memo_forget(made_cells);
            }
            return false;
        }
        // no new fold (folds_now)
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

        // The collapse is accepted (no check runs after this one), so the kept answers it changes
        // go.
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

// R3a, length splits: the engine's pass (split_all_edges()), longest first until no edge has
// length >= 4/3 l s, through the engine's split (EdgeSplitMode::Optimization), which keeps the
// stored state the remeshing reads; the labels as the marching split leaves them. A split waits
// while a tet at its edge has a strictly longer edge over the split gate (split_edge_before()).
// Why: else the longest edge was refused every time and the pass never ended.
void Growth3d::split_long_edges()
{
    m_mesh.m_edge_split_mode = EdgeSplitMode::Optimization;
    m_removed_cells.clear();
    m_mesh.split_all_edges();
}

bool Growth3d::rules_sub(const bool of_i, const size_t a, const size_t b)
{
    // The rules on a collapse of (a, b) into b, for O and for I (of_i): no vertex a of O on no edge
    // of O is removed; if a is in the substructure, (a,b) is an edge of it (a curve edge if a is on
    // one), the curve edges at a are none or two in as many of its triangles, and its triangles at
    // a are connected through their edges at a (curve edges: in other than two of its triangles).
    // For O read only at a front vertex a, elsewhere they cannot refuse. As 2D's.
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
    // The triangles of the substructure at a, connected through their edges at a.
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
    for (size_t j = 0; j < 3; ++j) g[j] = f[j] == x ? px : P(f[j]);
    return g;
}

std::vector<Growth3d::F3> Growth3d::front_faces_at(const size_t v)
{
    std::vector<F3> fs;
    for (const F3& f : faces_at(v))
        if (front_face(f)) fs.push_back(f);
    return fs;
}

// The front faces at v, with v at p.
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

// (a) and (b) for the front faces made or moved, given those at the vertex before.
bool Growth3d::front_within(const std::vector<FrontTri>& made, const std::vector<FrontTri>& before)
{
    return in_envelope(m_front_F.get(), made) &&
           in_envelope(front_envelope(before, m_l_term).get(), made);
}

// A collapse a -> b, a a front vertex: the front faces it makes are b sigma for each front
// face a sigma with b not in sigma (envelope_rule.tex, Lemma 1); one in whose plane b lies
// is tested too, as it can be new geometry.
bool Growth3d::front_collapse_ok(const size_t a, const size_t b)
{
    const std::vector<F3> fa = front_faces_at(a);
    bool along = false;
    for (const F3& f : fa) along = along || std::find(f.begin(), f.end(), b) != f.end();
    if (!along || !rules_sub(false, a, b)) return false;
    std::vector<FrontTri> made, before;
    for (const F3& f : fa) {
        before.push_back(front_tri(f, a, P(a)));
        if (std::find(f.begin(), f.end(), b) == f.end()) made.push_back(front_tri(f, a, P(b)));
    }
    return made.empty() || front_within(made, before);
}

// R3b, length collapses: the engine's pass (collapse_all_edges(true)) as TetWild calls it, edges
// shorter than 4/5 l s, under TetWild's rules and limit_collapse_length, the loop's rules as hooks.
// AMIPS rule: each new tet no worse than the worst at a before, on the stored quality refreshed
// where R3b starts. The tracked features by the engine's rules (point ball, tubes, envelopes,
// order-2 chord, link condition). Called once: a repeat collapsed 0 to 19 more edges.
void Growth3d::collapse_short_edges()
{
    Kept2 kept; // through the pass
    m_hook_kept = &kept;
    const bool t_ops_was = m_mesh.m_t_ops;
    const OpRules rules_was = m_mesh.m_op_rules;
    const bool limit_was = m_mesh.m_params.limit_collapse_length;
    m_mesh.m_t_ops = false;
    m_mesh.m_op_rules = OpRules::TetWild;
    m_mesh.m_params.limit_collapse_length = true;
    m_mesh.collapse_all_edges(true);
    m_mesh.m_t_ops = t_ops_was;
    m_mesh.m_op_rules = rules_was;
    m_mesh.m_params.limit_collapse_length = limit_was;
    m_hook_kept = nullptr;
    m_hook_pending = false;
}

// The swap hook's order-0 rule reads the engine's stored state: an interior edge may be
// removed if of stored order 0 (no tracked face, no feature tag) and off the box
// (is_edge_on_bbox()).
bool Growth3d::edge_free(const size_t a, const size_t b)
{
    return m_mesh.substructure_order_of_edge({{a, b}}) == 0 &&
           !m_mesh.is_edge_on_bbox(m_mesh.tuple_from_edge({{a, b}}));
}

// R3c, swaps: the engine's swap passes, once each, as TetWild calls them, on the refreshed
// stored quality under TetWild's rules: swap_all_edges_all(), then swap_all_faces(), each to
// convergence, longest first, with the swap hook. The ring of one tag set and one label is the
// engine's rule (swap_capture_tag()).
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
    // The front faces at v, each by its two other vertices.
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        was[v] = P(v);
        const bool wall = !m_mesh.m_vertex_attribute[v].on_bbox_faces.empty();
        if (!wall) {
            // A smoothing move answers to the rule on f, the forbidden-face rule and the inversion
            // test in the after-check, and the engine's envelopes and anchors; on a tracked curve
            // or surface by the engine's constrained move. As 2D's.
            role[v] = 1;
            side[v] = on_front(v) ? 2 : inO_v(v) ? 1 : 0;
            if (side[v]) f2_was[v] = vf(v).f2;
        }
    }
    m_mesh.m_t_ops_grow_smooth_role = [&](const size_t v) { // called where the move of v starts
        if (v >= nv || role[v] == 0) return 0;
        return 1;
    };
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
    const bool t_ops_was = m_mesh.m_t_ops, frames_on = m_mesh.m_params.debug_output;
    m_mesh.m_op_rules = OpRules::TetWild;
    m_mesh.m_t_ops = true;
    m_mesh.m_params.debug_output = false;
    // R3d's moves of vertices off the input take 2D's tries (Optimize3d.cpp smooth_after()).
    m_mesh.smooth_all_vertices(1);
    // The engine's rounding sweep (round_all_vertices()) after the smoothing pass, as TetWild does:
    // else a vertex rounds only where its move starts, and one whose rounding inverted a tet stays
    // exact although later moves may allow it. A rounding moves no double position and is refused
    // if a tet inverts.
    m_mesh.round_all_vertices();
    m_mesh.m_params.debug_output = frames_on;
    m_mesh.m_t_ops = t_ops_was;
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
    if (!m_redo_vs.empty()) { // the splits and the swaps alone
        // Why the swaps: with the splits alone the next pass from I met the same thin tets and
        // folded there again (v05_input1 in, max_tol off: 12 passes undone, 75 fold edges and
        // 44 vertices left; with the swaps 3 passes undone, no fold and no vertex left).
        swap_edges();
        remesh_end();
        return;
    }
    // The stored quality the engine's AMIPS rule reads, fresh (collapse_short_edges()).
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

// The sizing field starts from the input mesh: at every vertex, the scalar at which its longest
// edge is just not split. So the remeshing splits an edge for its length only where the front asked
// for a finer mesh. Why: clipped screw out, 2550 tets: the first remeshing split every edge longer
// than 4/3 l in the whole box, 6662 splits, 24966 tets, and every later pass went over all of them.
void Growth3d::init_sizing()
{
    for (const Tuple& t : m_mesh.get_edges()) {
        const size_t a = t.vid(m_mesh), b = t.switch_vertex(m_mesh).vid(m_mesh);
        const double x =
            1.000001 * std::sqrt((P(a) - P(b)).squaredNorm() / m_mesh.m_params.splitting_l2);
        for (const size_t v : {a, b})
            m_mesh.m_vertex_attribute[v].m_sizing_scalar =
                std::max(m_mesh.m_vertex_attribute[v].m_sizing_scalar, x);
    }
}

} // namespace wmtk::components::topological_offset
