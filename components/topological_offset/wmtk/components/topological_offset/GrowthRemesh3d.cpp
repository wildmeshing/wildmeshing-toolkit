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

// The domain wall: the faces with one tet (untracked in the engine, as 2D's wall edges; the
// envelope check, below). R3's substructure for O and for I ("the substructure of I, defined
// as that of O with I in place of O", main.tex, Implementation): the faces of the complex in at
// most one of its tets (its boundary, the wall included, and its two-dimensional part) and its
// edges in none of its faces (its one-dimensional part); 2D's sub_edge() (the edges in at most
// one triangle) one dimension up. of_i: I, the label 1, else O, any label.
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

// Exact (12-16 night): R3b keeps the answers through its pass
// (nothing but its collapses changes the mesh there), and a collapse a -> b drops only those
// it can change. Each answer reads the closed star of its simplex alone: a vertex's order and
// whether it is on a face of the substructure read the faces, edges and tets at it; an edge's
// order the faces at it and the tets at those; a face's the tets at it (O's labels). The
// collapse changes the stars of the vertices, edges and faces of the tets it removes, and of
// the edges and faces with b of the tets it makes (the removed ones with a renamed b, some
// there before it). A refused collapse rolls the mesh back to what the kept answers read
// (their keys are sorted vertex ids, not tet ids), so it drops none.
// MEASURED (macOS sample, n44 wall, round 1 R3b): the link conditions 19% of the pass, most
// of it reading again, after each collapse, answers far from it. It also keeps O's vertex
// order (sub_order_v(): St(v) alone; MEASURED, n42 wall, round 1 R3b: compute_vertex_order()
// 16% of the pass, inside O's link condition).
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
        put(tkey(m));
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

// The engine's after-check of every R3 operation (m_t_ops_grow_check, from invariants(),
// which rolls a refusal back): the band maps of the tets the operation made, and the rule "No
// remeshing operation leaves a d-simplex of O that is not in I and that its tags forbid or
// that has a face its tags forbid" (main.tex, Implementation). The pre-condition at the front
// vertices is not read (A18). As 2D's.
// The feature memo (feature_t() and the others, above) holds only while nothing but splits
// changes the mesh. A collapse or a swap changes the closed stars of the simplices of the tets
// it removes and of the tets it makes, and nothing else: their entries go (memo_forget())
// before (C) is read on the new mesh, and again after a refusal, whose rollback brings the old
// closed stars back (and may give a refused split's vertex id to a later one).
// The hooks' state (the collapse hooks and the swap hook, below), for the operation under
// way: the counts and kept answers of the running pass or try (null elsewhere: try_collapse()
// and try_swap() set them around their engine call, R3b's and R3c's engine passes around the
// pass); hook_refused / swap_hook_refused: a hook refused it (counted there, not as the
// engine's); the collapse the vertex hook let through (hook_a onto hook_b, hook_pending),
// whose kept answers the (C) check's accept path drops; flip_pending, a surface flip the hook
// let through, counted (n_flips) in the accept path.
void Growth3d::set_remesh_hooks()
{
    RemeshStats* hook_rs = nullptr;
    m_mesh.m_t_ops_grow_collapse_vertex = [&](const size_t a, const size_t b) {
        if (m_hook_rs == nullptr) return true;
        m_hook_pending = false;
        for (const size_t t : tids_at(a)) {
            T4 ws = m_mesh.oriented_tet_vids(t);
            if (std::find(ws.begin(), ws.end(), b) != ws.end()) continue;
            for (size_t& w : ws) {
                if (w == a) w = b;
            }
            if (m_mesh.get_quality(ws) >= m_mesh.MAX_ENERGY) {
                ++m_hook_rs->c_flat;
                m_hook_refused = true;
                return false;
            }
        }
        m_hook_refused =
            !(o_rules_front(a, b, *m_hook_rs) && rules_sub(true, a, b, *m_hook_rs) &&
              (!on_front(a) || front_collapse_ok(a, b, *m_hook_rs)));
        // The try, for the (C) check (r3_removed: the engine's hook forgets their entries,
        // memo_forget()) and its accept path (the kept answers).
        if (!m_hook_refused) {
            m_r3_removed.clear();
            for (const size_t t : tids_at(a))
                m_r3_removed.push_back(tkey(m_mesh.oriented_tet_vids(t)));
            m_r3_images.clear();
            for (T4 t : m_r3_removed) {
                if (std::find(t.begin(), t.end(), b) != t.end()) continue;
                for (size_t& w : t) {
                    if (w == a) w = b;
                }
                m_r3_images.push_back(tkey(t));
            }
            m_r3_made.clear();
            m_hook_a = a;
            m_hook_b = b;
            m_hook_pending = true;
        }
        return !m_hook_refused;
    };
    m_mesh.m_t_ops_grow_collapse_last = [&](const size_t a, const size_t b) {
        if (m_hook_rs == nullptr) return true;
        m_hook_refused =
            !(rules_link(false, a, b, *m_hook_rs, *m_hook_kept) &&
              rules_link(true, a, b, *m_hook_rs, *m_hook_kept));
        return !m_hook_refused;
    };
    // R3c's rule for O (nothing the swap removes in O's substructure: the
    // edge of O's order 0, the face not O's) and the order-0 rule (an edge removed of stored order
    // 0, off the box) run in the engine's swap through m_t_ops_grow_swap_hook (first in
    // swap_before_interior() and in swap_before_surface()), counting into swap_hook_rs. The hook
    // reads the removed edge (two common vertices) or face (three) from the ring, and records the
    // swap (r3_removed) for the (C) check. MEASURED (u8a against u8, the same rules ahead of the
    // engine's call, the 8 cases): outputs identical in all 8.
    //
    // No swap changes a front face (m_t_ops_grow_collapse_vertex): a front face (a face of O in a
    // tet not in O, or on dOmega: exit_front()'s) is a face of O's substructure, so a face swap
    // removing one is refused, and so is an edge swap at one (the edge's order is not 0). A swap
    // makes no front face: with no front face at the removed edge or face the ring's tets are all
    // in O or all not, and the new tets take the ring's label (swap_capture_tag()) or, in a
    // surface flip, the label of a ring vertex's tet (swap_capture_surface_sides()). MEASURED
    // (remesh_minimal, 407 remeshings of 18 runs, 2D and 3D, the front fixed in the remeshing): no
    // swap made a front simplex. As 2D's.
    //
    // An edge on a tracked surface is not refused in swap_before_surface(): the engine's surface
    // flip decides (prepare_surface_flip(), the component's swap_before_surface(), both new faces
    // in their envelopes); the rule for O still runs there. MEASURED in R3c's pass (u9 against
    // u8b, the hook refusing such an edge, the 8 cases): outputs identical in point, one_edge,
    // two_segments (no flip), different in the others; surface flips per round: wall 5/13/0,
    // double_sphere_through 58/12/5, r10_sphere_convex_a_in 11/3, r10_sphere_convex_d_in
    // 99/27/13/4, r2_sphere_convex_c 443/92/40/22. Each converges, in the same rounds but
    // double_sphere_through (4 -> 3); final worst AMIPS the same but double_sphere_through (86.44
    // -> 83.74) and r10_sphere_convex_a_in (36.84 -> 36.54); tracked faces outside their labels'
    // envelopes 0 after every R3 phase; every anchored tracked point keeps a vertex within its
    // radius (feature_retention()); the qclaim refusals of swaps 5498 -> 5525
    // (r10_sphere_convex_d_in), 7133 -> 7208 (r2_sphere_convex_c).
    m_mesh.m_t_ops_grow_swap_hook = [&](const std::vector<size_t>& tids, const bool surface) {
        if (m_swap_hook_rs == nullptr) return true;
        m_flip_pending = false;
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
            if (!surface && !edge_free(common[0], common[1])) {
                ++m_swap_hook_rs->s_tracked;
                return false;
            }
            // "for d = 3 a swap may instead replace two triangles of a tracked surface, both in I
            // or both not, by the other two triangles on their four vertices, which are in I
            // exactly when the replaced ones are"; "Membership in every tracked complex follows
            // these rules for I, with that complex in place of I" (main.tex, Implementation). The
            // engine gives both new triangles the union of the replaced ones' tags, so the two must
            // carry the same: the face tags here; I's own label, and the tag sets of the tets on
            // the two sides, in swap_before_surface().
            if (surface) {
                std::vector<CellTag> own; // of the tracked triangles at the edge, the two replaced
                for (const F3& f : faces_at_edge(common[0], common[1])) {
                    const size_t fid = fid_of(f);
                    if (m_mesh.m_face_attribute[fid].m_is_surface_fs)
                        own.push_back(m_mesh.face_own_tags_held(fid));
                }
                if (own.size() != 2 || own[0] != own[1]) {
                    ++m_swap_hook_rs->s_tracked;
                    return false;
                }
            }
            if (sub_order_e(false, common[0], common[1]) != 0) {
                ++m_swap_hook_rs->s_o;
                return false;
            }
            // "A swap removes no simplex of the substructure of I, except that, for d = 3, in a
            // replacement of two triangles of a tracked surface, it may remove two triangles uvx,
            // uvy of the substructure of I and their edge (u,v), if it removes no other simplex of
            // the substructure of I and (x,y) is not an edge of I before the swap" (main.tex,
            // Implementation). A swap of (u,v) removes the edge and the triangles at it.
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
                if (!ok) {
                    ++m_swap_hook_rs->s_i;
                    return false;
                }
            }
        } else if (common.size() == 3) {
            const F3 f{{common[0], common[1], common[2]}};
            if (sub_face(false, f)) {
                ++m_swap_hook_rs->s_o;
                return false;
            }
            if (sub_face(true, f)) {
                ++m_swap_hook_rs->s_i;
                return false;
            }
        }
        m_r3_removed.clear();
        for (const size_t t : tids) m_r3_removed.push_back(sorted_tet(t));
        m_r3_made.clear();
        m_flip_pending = surface;
        return true;
    };
}

void Growth3d::memo_forget(const std::vector<T4>& ts)
{
    for (const T4& t : ts) {
        m_memo_t.erase(t);
        for (const F3& f : faces_of(t)) m_memo_f.erase(f);
        for (const E2& e : edges_of_tet(t)) m_memo_e.erase(e);
        for (const size_t v : t) m_memo_v.erase(v);
    }
}

bool Growth3d::front_face(const F3& f)
{
    size_t n = 0;
    for (const size_t t : tids_at_face(f)) n += m_mesh.m_tet_attribute[t].label != 0;
    return n == 1;
}

std::vector<Growth3d::E2> Growth3d::nfr_edges(const std::vector<T4>& ts)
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

void Growth3d::r3_begin()
{
    std::vector<T4> all;
    for (const Tuple& t : m_mesh.get_tets()) all.push_back(sorted_tet(t.tid(m_mesh)));
    m_nfr_now = nf_folds(nfr_edges(all));
    m_nfr_refused = 0, m_nfr_split = 0, m_nfr_start = m_nfr_now.size();

    m_mesh.m_t_ops_grow_check = [&](const std::vector<Tuple>& tets) {
        m_r3_made.clear();
        for (const Tuple& t : tets) m_r3_made.push_back(sorted_tet(t.tid(m_mesh)));
        // Exact: R3d's moves (fd_phase 3) change positions only, and a feature reads the tags
        // and simplices of a closed star, never a position, so a move leaves every entry
        // true, its rollback too. Why: MEASURED (macOS sample, r10_sphere_convex_d, the run
        // sampled): tracked_feature_v() 6.2% of the run inside R3d, the entries each move
        // dropped read again. With the rule, side by side (step 7 off): R3d 38.7 -> 24.1 s
        // there, 30.4 -> 23.4 s summed over SUBSET9, every out.msh md5-identical. 2D's memo
        // keeps its entries through R3d's moves the same way (r3_moves, TOpsGrow2d.cpp).
        const bool forget = m_fd_phase != 3;
        // Exact: a collapse changes the closed stars of the faces of the tets it removes
        // (r3_removed) and of the tets it makes (r3_images) alone; the other tets the engine
        // hands here, St(b)'s, keep theirs, and a feature reads only its simplex's closed star
        // (tracked_feature_*()), so their entries stay. Other operations hand only the tets
        // they make. Why: MEASURED (log only, par_2026-12-18 runs/L3b: wall, two_segments,
        // r2_sphere_convex_c, checkpoint 10): 55-57% of the memo's misses in the collapse
        // checks were entries of closed stars the collapse did not change, and none of the
        // 6.6M entries so kept would have read differently. Side by side (checkpoint 11
        // candidate): SUBSET9 and the 2D 65 md5-identical; CPU time wall 47.1 -> 44.8 s,
        // two_segments 28.1 -> 27.4 s, r2_sphere_convex_c 3.8% less.
        const std::vector<T4>& r3_new = m_hook_pending ? m_r3_images : m_r3_made;
        if (forget) {
            memo_forget(m_r3_removed);
            memo_forget(r3_new);
        }
        // Uday 12-17: R3 keeps the take's rule (claimed_forbidden() says it): an operation that
        // leaves a claimed tet with a face its band forbids is refused. Why: MEASURED (log
        // only, r2_sphere_convex_c and r10_sphere_convex_c, checkpoint 8 settings) R3b's
        // collapses made 560 and 586 such tets in round 1 and R3c's swaps 35 each; R1, R2,
        // R3a, the quality step and R3d made none; 143 and 154 were left after round 1's R3.
        for (const T4& t4 : m_r3_made) {
            if (!claimed_forbidden(tid_of(t4))) continue;
            ++m_r3_forb_refused[size_t(m_fd_phase)];
            if (forget) {
                memo_forget(m_r3_removed);
                memo_forget(r3_new);
            }
            return false;
        }
        // the comment at nfr_on
        const std::vector<E2> es = nfr_edges(m_r3_made);
        const std::set<E2> now = nf_folds(es);
        const bool col = m_hook_pending;
        for (const E2& e : now) {
            bool had = m_fd_phase == 0 || m_nfr_now.count(e) > 0;
            if (!had && col && (e[0] == m_hook_b || e[1] == m_hook_b)) {
                const size_t x = e[0] == m_hook_b ? e[1] : e[0];
                had = m_nfr_now.count(ekey(m_hook_a, x)) > 0;
            }
            if (m_fd_phase == 0 && m_nfr_now.count(e) == 0) ++m_nfr_split; // log only
            if (had) continue;
            ++m_nfr_refused;
            if (forget) {
                memo_forget(m_r3_removed);
                memo_forget(r3_new);
            }
            return false;
        }
        for (const E2& e : es) m_nfr_now.erase(e);
        m_nfr_now.insert(now.begin(), now.end());

        // The collapse is accepted (no check runs after this one), so the kept answers it
        // changes go.
        if (m_hook_pending) {
            m_hook_pending = false;
            kept_drop(*m_hook_kept, m_r3_removed, m_hook_a, m_hook_b);
        }
        if (m_flip_pending) {
            m_flip_pending = false;
            ++m_n_flips;
        }
        return true;
    };
}

// The end of R3: the hook off; the band maps from the labels. As 2D's.
void Growth3d::r3_end()
{
    m_mesh.m_t_ops_grow_check = nullptr;
    logger().info(
        "\t[grow] round {} (R3): operations refused for leaving a claimed tet with a face its "
        "band forbids: splits {}, collapses {}, swaps {}, moves {}",
        m_round,
        m_r3_forb_refused[0],
        m_r3_forb_refused[1],
        m_r3_forb_refused[2],
        m_r3_forb_refused[3]);
    m_r3_forb_refused = {};
    logger().info(
        "\t[grow] round {} (R3) NF_REMESH: fold edges at the start {}, operations "
        "refused for a new fold {}, fold edges at the end {}, counted first after a split "
        "{}",
        m_round,
        m_nfr_start,
        m_nfr_refused,
        m_nfr_now.size(),
        m_nfr_split);
}

// R3a, length splits: the engine's pass
// (split_all_edges()), longest first until no edge has length >= 4/3 l s
// (split_edge_is_due()), through the engine's split (EdgeSplitMode::Optimization,
// TetOptimizerMesh::split_edge_before() / _after()), which keeps the stored state R3 reads:
// the vertex order (the split edge's), the surface flag, the box planes, the tags; the labels
// as the marching split leaves them where O is closed (split_after_cells(), close_labels()).
// It brings the component's longest-edge wait (TopoOffsetTetMesh::split_edge_before()): a
// split is refused while a tet at its edge has a strictly longer edge over the split gate.
// Why: MEASURED (double_sphere_through, stall refinement in every round, no quality step, at
// the midpoint without the wait), R3a never ended: its longest edge was refused every time,
// the shorter due edges of the same tets were split, their new vertices tended to the longest
// edge's points at 1/3 and 2/3, and the new edges, under the lowered sizing, stayed over the
// gate. It also brings the engine's containment check on a tracked face's halves, which
// throws. Returns the splits. As 2D's.
unsigned long Growth3d::r3a_split()
{
    m_mesh.m_edge_split_mode = EdgeSplitMode::Optimization;
    m_r3_removed.clear();
    const size_t before = m_mesh.get_vertices().size();
    const long waits0 = m_mesh.m_split_order_waits.load();
    m_mesh.split_all_edges();
    logger().info(
        "\t[grow] R3a: {} splits refused by the longest-edge order",
        m_mesh.m_split_order_waits.load() - waits0);
    return m_mesh.get_vertices().size() - before;
}

// The loop's rules for a collapse a -> b on O and on I (rules_sub(), rules_link()) and the
// rule on f (o_rules_front()), which the collapse hooks ask inside the engine's collapse. Each
// returns false and counts the rule that refused. As 2D's.
bool Growth3d::o_rules_front(const size_t a, const size_t b, RemeshStats& rs)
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

bool Growth3d::rules_sub(const bool of_i, const size_t a, const size_t b, RemeshStats& rs)
{
    // The rules on a collapse of (a, b) into b (main.tex, Implementation): it "does not remove
    // a vertex a of O that lies on no edge of O"; "If a is in the substructure, then (a,b) is
    // an edge of the substructure, and a curve edge if a lies on one; the curve edges at a are
    // none, or two that lie in the same number of triangles of the substructure; and the
    // triangles of the substructure at a are connected through their edges at a". The
    // substructure of O: its faces in at most one tet of O (sub_face()) and its simplices in
    // no tet of O, with their faces; an edge of O in no tet of O lies in a face of the
    // substructure or in no face of O (sub_edge1()). Its curve edges: its edges in a number of
    // its triangles other than two. Every curve edge at a is counted, those of O's
    // one-dimensional part and those on its faces alike. "A collapse also satisfies the rules
    // above on a collapse with I in place of O" (of_i). For O they are read only where a is a
    // front vertex (m_t_ops_grow_collapse_vertex): a vertex of O off the front is off dOmega
    // with every tet at it in O, so each face at it lies in two tets of O and each edge at it
    // in faces of O, and it is on no simplex of O's substructure, and they cannot refuse. The
    // substructure link condition is rules_link(). As 2D's.
    const auto refuse = [&](size_t& n) {
        ++(of_i ? rs.c_i : n);
        return false;
    };
    const auto in_e = [&](const size_t x, const size_t y) {
        return in_c(of_i, m_mesh.m_edge_attribute[eid_of(x, y)].label);
    };
    if (!in_c(of_i, m_mesh.m_vertex_extra[a].label)) return true;
    bool on_edge = false;
    for (const size_t y : link(a)) on_edge = on_edge || in_e(a, y);
    if (!on_edge) return refuse(rs.c_o_alone);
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
    if (!in_sub_e(a, b)) return refuse(rs.c_off_o);
    if (!curve.empty()) {
        bool ab_curve = false;
        for (const auto& [y, n] : curve) ab_curve = ab_curve || y == b;
        if (!ab_curve) return refuse(rs.c_off_o);
        if (curve.size() != 2 || curve[0].second != curve[1].second) return refuse(rs.c_o_branch);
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
        if (reached != ts.size()) return refuse(rs.c_o_bend);
    }
    return true;
}

bool Growth3d::rules_link(
    const bool of_i,
    const size_t a,
    const size_t b,
    RemeshStats& rs,
    Kept2& kept)
{
    if (!in_c(of_i, m_mesh.m_vertex_extra[a].label)) return true;
    if (link_ok_with(a, b, of_i ? m_i_sub : m_o_sub, of_i ? kept.i : kept.o)) return true;
    ++(of_i ? rs.c_i : rs.c_o_link);
    return false;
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
bool Growth3d::front_within(
    const std::vector<FrontTri>& made,
    const std::vector<FrontTri>& before,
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

// A collapse a -> b, a a front vertex: the front faces it makes are b sigma for each front
// face a sigma with b not in sigma (envelope_rule.tex, Lemma 1); one in whose plane b lies
// is tested too, as it can be new geometry.
bool Growth3d::front_collapse_ok(const size_t a, const size_t b, RemeshStats& rs)
{
    const std::vector<F3> fa = front_faces_at(a);
    bool along = false;
    for (const F3& f : fa) along = along || std::find(f.begin(), f.end(), b) != f.end();
    if (!along) {
        ++rs.c_front;
        return false;
    }
    if (!rules_sub(false, a, b, rs)) return false;
    std::vector<FrontTri> made, before;
    for (const F3& f : fa) {
        before.push_back(front_tri(f, a, P(a)));
        if (std::find(f.begin(), f.end(), b) == f.end()) made.push_back(front_tri(f, a, P(b)));
    }
    if (!made.empty() && !front_within(made, before, rs.c_env_a, rs.c_env_b)) return false;
    ++rs.c_env_ok;
    return true;
}

// R3b, length collapses: the engine's collapse pass (collapse_all_edges(true)), as TetWild's
// loop calls it: the edges shorter than 4/5 l s (collapsing_l2), shortest first, both
// directions, the new tets' edges queued again, a refused try retried where the mesh changed.
// Its rules are TetWild's: m_t_ops off (the component's collapse hooks run their rules, not
// the bookkeeping alone), TetWild's rules (m_op_rules), limit_collapse_length on
// (step 9), the engine's after-check on the tracked faces; the loop's own
// rules run as the collapse hooks (above).
//
// The AMIPS rule is TetWild's (TetOptimizerMesh::collapse_quality_allowed()): each new tet no
// worse than the worst tet at a before, on the stored quality, refreshed where R3b starts
// (the operations keep it after that), and no test where a is un-rounded.
// Why: decided (Uday, step 4), the AMIPS rule per dimension, each its engine's: 3D's has no
// stop_energy term, 2D's (TriWild's) has. MEASURED (s43 against s42, TriWild's allowance up to
// stop_energy^3, the 8 cases, every output changed): R3b's last pass refuses 10k-65k
// directions per round for the AMIPS rise (171-4137 before), and leaves 1.06x (point) to 2.9x
// (r10_sphere_convex_a_in) the short edges; rounds the same but two_segments 3 -> 4,
// r10_sphere_convex_a_in 8 -> 2; the final worst AMIPS lower in 7 cases (r2_sphere_convex_c
// 94.5 -> 60.2), higher in one_edge (38.1 -> 41.7); wall time within 10% but
// r10_sphere_convex_a_in 33.5 -> 15.0 s.
//
// The engine's rules in place of the same tests ahead of its call (the wall's planes, the
// curve tubes, an inverted tet, an edge left long, the link condition of the tracked
// features): MEASURED (s44 against s43, the 8 cases): outputs identical in 6, different in
// r10_sphere_convex_d_in and r2_sphere_convex_c (rounds and final worst AMIPS the same), from
// two engine-only refusals that read stale state: app_leaves_input (a vertex of I with
// m_is_on_input unset) and the AMIPS rule on a stale stored quality. The grow path's splits
// keep that state since (marching_split_edge_after(), which gives the counts): with it (u4
// against u3, the tests ahead of the call) outputs identical in all 8; the stored quality is
// stale only at round 1's R3 start, from the construction (21417-43032 tets), so the refresh
// where R3b starts matters in round 1 alone.
//
// No order rule holds the tracked features (a tracked point never removed; a vertex of order 1
// or 2 only along an edge of its order); the engine's rules for them decide: the point ball
// (collapse_breaks_feature_point()), the curves' tubes, every tracked face left at b in its
// labels' envelopes (the hold, above), the order-2 chord, the link condition of the tracked
// features, and the component's app_leaves_region and app_order2. Why: decided (Uday, step 4),
// the engine's tracked-feature rules in place of the order rule. MEASURED (u6 against u5, the
// order rule, the 8 cases): the order rule's refusals (R3b's last pass, summed over rounds:
// 33-1376 tracked point, 24-81955 off its feature) are 0, and the engine's rules refuse in
// their place (over R3b and the quality step: feature_point 39-43 in one_edge and
// double_sphere_through, surface_leaves_envelope 92-7108, app_order2 5-723, app_leaves_region
// 173-276, app_leaves_input 7-28, edge_leaves_envelope 11-102, feature_leaves_tube 10,
// substructure_link 8). Outputs identical in 7; double_sphere_through differs (rounds 5, final
// worst AMIPS 83.95, R3b's collapses per round the same). Every anchor kept within its radius
// (feature_retention()), the tracked curve edges and surface faces counted as with the order
// rule, the volume of I as with it (double_sphere_through 1.33764 -> 1.33710 against 1.33707,
// r2_sphere_convex_c 0.45633 -> 0.45584 both), the outside count 0 at every R3 start. Wall
// time within 5%.
//
// The engine's pass in place of R3b's own passes (each short edge tried a -> b, then b -> a,
// passes until one collapses none, a refused edge skipped until a collapse came within 3 edges
// of it): MEASURED (u8 against u7, the 8 cases, every one changed): each converges, in the
// same rounds but two_segments (4 -> 5); final worst AMIPS higher in wall (47.49 -> 53.01),
// two_segments (63.81 -> 72.62), r10_sphere_convex_d_in (73.34 -> 78.15), r2_sphere_convex_c
// (60.16 -> 70.3), lower in point, one_edge, r10_sphere_convex_a_in, the same in
// double_sphere_through. The edges still shorter than 4/5 l s after R3b within 1% of u7's
// (higher by 0.6-1.0% in every round of r10_sphere_convex_d_in and r2_sphere_convex_c, lower
// in the others); front vertices breaking (C) after R3 as u7. R3b slower in every round after
// the first (wall time 180.6 -> 225.5 s in r10_sphere_convex_d_in, 202.7 -> 236.4 s in
// r2_sphere_convex_c): the tries the geometry tests (flat, inverted, the AMIPS rule) refused
// ahead of the engine's call now reach the engine's rules that run before its AMIPS rule and
// the hooks, surface_leaves_envelope among them (r10_sphere_convex_d_in, round 2: 31339
// refusals against 985). Called once: the pass retries a refused try only where an end of it
// changed, and some of the rules read up to 3 edges away (the link conditions, O's order,
// (C)), but MEASURED (u8r against u8, the pass called again while the last call collapsed an
// edge, the 8 cases): in round 1 the later calls collapse 0-19 edges; rounds the same, final
// worst AMIPS the same but wall's (53.01 -> 52.98); the edges still shorter than 4/5 l s after
// R3b fewer by 0-0.2%; R3b 1.2-2.3 times slower (wall time 225.5 -> 305.2 s and 236.4 ->
// 309.7 s in the two largest). The localized retry misses little.
void Growth3d::r3b_collapse(RemeshStats& rs)
{
    Kept2 kept; // through the pass
    m_hook_rs = &rs;
    m_hook_kept = &kept;
    const bool t_ops_was = m_mesh.m_t_ops;
    const OpRules rules_was = m_mesh.m_op_rules;
    const bool limit_was = m_mesh.m_params.limit_collapse_length;
    m_mesh.m_t_ops = false;
    m_mesh.m_op_rules = OpRules::TetWild;
    m_mesh.m_params.limit_collapse_length = true;
    const size_t nv0 = m_mesh.get_vertices().size();
    m_mesh.collapse_all_edges(true);
    rs.collapses += nv0 - m_mesh.get_vertices().size();
    m_mesh.m_t_ops = t_ops_was;
    m_mesh.m_op_rules = rules_was;
    m_mesh.m_params.limit_collapse_length = limit_was;
    m_hook_rs = nullptr;
    m_hook_kept = nullptr;
    m_hook_pending = false;
    for (const E2& ab : all_edges()) {
        const double sr = sizing(ab[0], ab[1]), l2 = (P(ab[0]) - P(ab[1])).squaredNorm();
        if (l2 < m_mesh.m_params.collapsing_l2 * sr * sr) ++rs.short_left;
    }
}

// The swap hook's order-0 rule reads the engine's stored state: an interior edge may be
// removed if of stored order 0 (no tracked face, no feature tag) and off the box
// (is_edge_on_bbox()).
bool Growth3d::edge_free(const size_t a, const size_t b)
{
    return m_mesh.substructure_order_of_edge({{a, b}}) == 0 &&
           !m_mesh.is_edge_on_bbox(m_mesh.tuple_from_edge({{a, b}}));
}

// R3c, swaps: the engine's swap passes, once each, as TetWild's loop calls them, on the
// refreshed stored quality, under TetWild's rules: swap_all_edges_all(), then
// swap_all_faces(), each to convergence, longest first, with the swap hook (above). The ring
// of one tag set and one label is the engine's (swap_capture_tag()). MEASURED (u8b against
// u8, R3c's own pass over the edges, longest first, then one over the faces, each by its
// longest edge, the 8 cases, every one changed): each converges; rounds fewer in
// double_sphere_through (5 -> 4) and two_segments (5 -> 3), one more in r2_sphere_convex_c (3
// -> 4, its worst AMIPS 70.3 in each of the last three), the same in the others; final worst
// AMIPS 13.52-86.44 (u8: 14.2-83.95), higher in one_edge (32.8 -> 44.18), two_segments (72.62
// -> 79.45), r10_sphere_convex_d_in (78.15 -> 80.61). Round 1 makes more edge swaps (point
// 874 -> 1838, r10_sphere_convex_d_in 7269 -> 11580, r2_sphere_convex_c 12173 -> 19724) and
// fewer face swaps (30 -> 0, 470 -> 337, 749 -> 528). The swaps refused for (C) and the
// qclaim refusals of swaps rise, the latter over the run 484 -> 915 (wall), 3077 -> 5498
// (r10_sphere_convex_d_in), 3367 -> 7133 (r2_sphere_convex_c). R3c 1.2-1.7 times slower in
// round 1 (r10_sphere_convex_d_in 5.5 -> 7.3 s, r2_sphere_convex_c 7.9 -> 10.8 s), about as
// fast after it.
void Growth3d::r3c_swap(RemeshStats& rs)
{
    for (const Tuple& t : m_mesh.get_tets()) {
        m_mesh.m_tet_attribute[t.tid(m_mesh)].m_quality = m_mesh.get_quality(t);
    }
    m_swap_hook_rs = &rs;
    const OpRules saved_rules = m_mesh.m_op_rules;
    m_mesh.m_op_rules = OpRules::TetWild;
    const size_t f0 = m_n_flips;
    rs.swaps = m_mesh.swap_all_edges_all();
    rs.face_swaps = m_mesh.swap_all_faces();
    m_mesh.m_op_rules = saved_rules;
    m_swap_hook_rs = nullptr;
    m_flip_pending = false;
    logger().info(
        "\t[grow] round {} (R3c): edge swaps {}, face swaps {}, of them surface flips {}",
        m_round,
        rs.swaps,
        rs.face_swaps,
        m_n_flips - f0);
}

// R3d, one smoothing pass: the engine's pass
// (smooth_all_vertices(1)) under TetWild's rules, AMIPS, the stored quality refreshed first,
// the frames off, m_t_ops on. The vertex rules read the grow loop's O
// (on_front(), the labels) through m_t_ops_grow_smooth_role and m_t_ops_grow_side_ok, not
// cell-label sides, as 2D's (which says what measured each):
//  - the domain wall frozen; a tracked point moves inside its anchor's ball; a
//    vertex of a tracked curve or surface moves by the engine's held move, inside its tube or
//    envelope;
//  - a vertex of O off the front may not end with f above max(delta + tol, f where it
//    started) (side[v] 1); a front vertex moves under the rule on f at a front vertex, with
//    its lower side, and the rule on the front (side[v] 2, as 2D's). A vertex off O has no
//    such rule
//    (Uday 12-17): its rule (f not below min(delta - tol, f where it started)) existed only
//    to keep the next round's growth quiet, which the exit no longer asks. MEASURED (side by
//    side, the exit without quiet growth, no claim test, no quality step; with the rule and
//    without): rounds the same in all 9 of SUBSET9 and the 65 2D cases, outputs different in 4
//    and 5, worst AMIPS the same in SUBSET9 and lower in 3 2D cases (dd_d_in 60.3 -> 54.9);
//    R3d's side refusals over SUBSET9 2888 -> 1674 (the rest by the rule for O);
//  - every move refused if a tet inverts, by the engine's quality veto, or by the after-check
//    (invariants(), m_t_ops_grow_check: the forbidden-face rule); a move off the tracked
//    surfaces and curves whose full step is refused tries shorter steps.
// Its moves are not changes for convergence (of R3's changes the exit test reads only the
// quality). R3 reads the engine's stored state: a vertex's feature dimension is 3 minus its
// stored order (TetOptimizerMesh::substructure_order_of_vertex()), and the wall is the box
// rule's planes alone (on_bbox_faces; the engine's smooth_before() refuses those vertices too).
int Growth3d::feature_dim_v(const size_t v)
{
    return 3 - int(m_mesh.substructure_order_of_vertex(v));
}

// Log only: vert_capacity() where the last R3 started and ended (new vertices since).
void Growth3d::r3d_smooth(RemeshStats& rs)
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
    const size_t nv = m_mesh.vert_capacity();
    std::vector<char> role(nv, 0), side(nv, 0);
    std::vector<Rational> f2_was(nv); // f^2 before the pass, at a vertex of O
    std::vector<Vector3d> was(nv);
    // The front faces at v, each by its two other vertices.
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        was[v] = P(v);
        const bool wall = !m_mesh.m_vertex_attribute[v].on_bbox_faces.empty();
        if (wall) {
            ++rs.d_wall;
        } else {
            // A smoothing move answers to the rules on smoothing moves of main.tex,
            // Implementation (the rule on f below, the forbidden-face rule and the inversion
            // test in the after-check, the engine's envelopes and anchors); on a tracked curve
            // or surface by the engine's held move. As 2D's.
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
            if (!ok) {
                ++rs.d_env_f;
                return false;
            }
            return front_within(front_at(v, p), front_at(v, was[v]), rs.d_env_a, rs.d_env_b);
        }
        const bool up_ok = grow_exact::f_le(q, m_cp.delta + m_cp.tau) || q <= f2_was[v];
        rs.d_side += up_ok ? 0 : 1;
        return up_ok;
    };
    m_r3_removed.clear();
    for (const Tuple& t : m_mesh.get_tets()) {
        m_mesh.m_tet_attribute[t.tid(m_mesh)].m_quality = m_mesh.get_quality(t);
    }
    const OpRules saved_rules = m_mesh.m_op_rules;
    const bool t_ops_was = m_mesh.m_t_ops, frames_on = m_mesh.m_params.debug_output;
    m_mesh.m_op_rules = OpRules::TetWild;
    m_mesh.m_t_ops = true;
    m_mesh.m_params.debug_output = false;
    // R3d's moves of vertices off the input take 2D's tries (Optimize3d.cpp smooth_after()).
    m_mesh.smooth_all_vertices(1);
    // The engine's rounding sweep (round_all_vertices()), as TetWild's local_operations()
    // follows every smoothing pass with it (TetOptimizerMesh::mesh_improvement()). Without it
    // a vertex rounds only where smooth_before() visits it, before its move, so one whose
    // rounding inverted a tet there stays exact although the moves after it may have made its
    // rounding possible. A rounding moves no double position (it sets the exact position to
    // it) and is refused if a tet at the vertex inverts; it asks no invariants(). MEASURED (s41
    // against s40, the 8 cases, 30 rounds): the sweep rounded 0 vertices in every round, the
    // outputs byte-identical to the loop without it; every vertex was rounded where R3b starts
    // and after R3d's smoothing (s40).
    rs.d_rounded = m_mesh.round_all_vertices();
    rs.ur_left = m_mesh.count_unrounded();
    m_mesh.m_params.debug_output = frames_on;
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
        rs.d_moved_feature += fd == 1 || fd == 2;
        rs.d_moved_point += fd == 0;
    }
    rs.d_off_after = front_off();
    rs.t_smooth = elapsed() - t0;
    logger().info(
        "\t[grow] round {} (R3d): one smoothing pass, vertices moved {}, of "
        "them on the front {}, on a tracked curve or surface {}, tracked points {}; frozen: "
        "the domain wall {}, front vertices on a curve or a surface 0; "
        "refused: the side of the level set {}, a front vertex newly breaking (C) 0, a front "
        "face further outside delta +- tol than before the slide (change G') 0 positions (of "
        "them AMIPS moves of front vertices off the level set 0), the sliding vertices it "
        "left in place 0 (of them with a front face outside delta +- tol "
        "where the pass started 0; such sliding vertices 0); the engine (its counts include "
        "the level-set slide's inner solves): accepted {}, pre-inverted {}, envelope {}, "
        "inverted {}, quality {}; front vertices off the level set by more than tol {} -> {}; "
        "R3d {:.3f} s",
        m_round,
        rs.d_moved,
        rs.d_moved_front,
        rs.d_moved_feature,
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

// The worst AMIPS of the mesh. get_quality() is its cube (the engine's energy, which the
// collapse and swap rules compare); the log gives AMIPS itself (3 on a regular tet), as 2D's
// gives AMIPS2D_energy(). MEASURED (runs3d_grow_12-14/s4, plain_point): the logged 2827 was
// 14.14 cubed, AMIPS from the positions.
double Growth3d::worst_amips()
{
    double q = 0.;
    for (const size_t tid : all_tids())
        q = std::max(q, m_mesh.get_quality(m_mesh.oriented_tet_vids(tid)));
    return std::cbrt(q);
}

void Growth3d::remesh_r3(RemeshStats& rs)
{
    od_ev("-", 0, -1, "end-of-growth");
    r3_begin();
    {
        std::vector<FrontTri> g;
        for (const F3& f : all_faces())
            if (front_face(f)) g.push_back(front_tri(f, f[0], P(f[0])));
        m_front_F = front_envelope(g, m_l_term);
    }
    logger().info(
        "\t[grow] round {} (R3): the envelope of the front faces where the remeshing starts, "
        "and of those at the vertex before, width l = {:.6g}",
        m_round,
        m_l_term);
    rs.q_start = worst_amips();
    double t0 = elapsed();
    rs.splits = r3a_split();
    rs.t_a = elapsed() - t0;
    if (m_frames) m_mesh.write_debug_frame(fmt::format("r{}S1_split", m_round));
    rs.q_a = worst_amips();
    if (!m_redo_vs.empty()) { // the splits and the swaps alone
        // Why the swaps: with the splits alone the next pass from I met the same thin tets and
        // folded there again (v05_input1 in, max_tol off: 12 passes undone, 75 fold edges and
        // 44 vertices left; with the swaps 3 passes undone, no fold and no vertex left).
        for (const Tuple& t : m_mesh.get_tets())
            m_mesh.m_tet_attribute[t.tid(m_mesh)].m_quality = m_mesh.get_quality(t);
        r3c_swap(rs);
        r3_end();
        od_ev("-", 0, -1, "remeshing");
        m_front_F.reset();
        return;
    }
    // The stored quality the engine's AMIPS rule reads, fresh (r3b_collapse()); the engine's
    // collapse refusals in R3b, by reason.
    const auto refresh_quality = [&]() {
        for (const Tuple& t : m_mesh.get_tets()) {
            m_mesh.m_tet_attribute[t.tid(m_mesh)].m_quality = m_mesh.get_quality(t);
        }
    };
    std::array<long, size_t(CollapseReject::COUNT)> rej0{};
    refresh_quality();
    for (size_t i = 0; i < rej0.size(); ++i) rej0[i] = m_mesh.m_collapse_reject[i].load();
    t0 = elapsed();
    m_fd_phase = 1;
    r3b_collapse(rs);
    m_fd_phase = 0;
    if (m_frames) m_mesh.write_debug_frame(fmt::format("r{}S2_collapse", m_round));
    rs.t_b = elapsed() - t0;
    rs.q_b = worst_amips();
    {
        std::string by;
        for (size_t i = 0; i < rej0.size(); ++i) {
            const long d = m_mesh.m_collapse_reject[i].load() - rej0[i];
            if (d != 0)
                by += fmt::format(
                    "{}{} {}",
                    by.empty() ? "" : ", ",
                    m_mesh.collapse_reject_name(CollapseReject(i)),
                    d);
        }
        logger().info(
            "\t[grow] round {} (R3b): the engine's collapse refusals in R3b, by reason: {}",
            m_round,
            by.empty() ? "none" : by);
    }
    t0 = elapsed();
    m_fd_phase = 2;
    r3c_swap(rs);
    m_fd_phase = 0;
    if (m_frames) m_mesh.write_debug_frame(fmt::format("r{}S3_swap", m_round));
    rs.t_c = elapsed() - t0;
    rs.q_c = worst_amips();
    m_fd_phase = 3;
    r3d_smooth(rs);
    m_fd_phase = 0;
    if (m_frames) m_mesh.write_debug_frame(fmt::format("r{}S4_smooth", m_round));
    r3_end();
    od_ev("-", 0, -1, "remeshing");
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

// The sizing field starts from the input mesh: at every vertex, the scalar at which its longest
// edge is just not split. So the remeshing splits an edge for its length only where the front
// asked for a finer mesh. Why: clipped
// screw out, 2550 tets: the first remeshing split every edge longer than 4/3 l in the whole box, 6662
// splits, 24966 tets, and every later pass went over all of them.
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
    {
        double smin = std::numeric_limits<double>::infinity(), smax = 0;
        for (const Tuple& t : m_mesh.get_vertices()) {
            smin = std::min(smin, m_mesh.m_vertex_attribute[t.vid(m_mesh)].m_sizing_scalar);
            smax = std::max(smax, m_mesh.m_vertex_attribute[t.vid(m_mesh)].m_sizing_scalar);
        }
        logger().info(
            "\t[grow] R3: target length l {:.6g} ({:.4g} delta, {:.4g} l_k), sizing "
            "scalars s {:.4g} to {:.4g}; split at >= {:.4g} l s, collapse below {:.4g} l s; the "
            "feature tubes {}",
            m_mesh.m_params.l,
            m_mesh.m_params.l / m_delta,
            m_mesh.m_params.l / m_l_term,
            smin,
            smax,
            std::sqrt(m_mesh.m_params.splitting_l2) / m_mesh.m_params.l,
            std::sqrt(m_mesh.m_params.collapsing_l2) / m_mesh.m_params.l,
            m_mesh.m_track_feature_edges ? "on" : "off (no curve is held in a tube)");
    }
}

void Growth3d::remesh()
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
        od_ev("-", 0, -1, "end-of-growth");
    } else {
        remesh_r3(m_rs);
    }
    m_t_r3 = elapsed() - t0;
    size_t q_bad = 0;
    double q_worst = 0;
    for (const size_t tid : all_tids()) {
        const double q = std::cbrt(m_mesh.get_quality(m_mesh.oriented_tet_vids(tid)));
        q_worst = std::max(q_worst, q);
        q_bad += q > m_mesh.m_params.stop_energy;
    }
    m_round_stop = m_eag_stop;
    logger().info(
        "\t[grow] round {} exit test: front conditions after Growth {}; tets above "
        "stop_energy {} after Growth {} (worst {:.4g}), after R3 {} (worst {:.4g}); "
        "stall refinement: {}; exit {}",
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
