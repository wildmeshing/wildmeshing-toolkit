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

// Framework, restoring (C)'s splits: a tet at its centroid (split_tet), a face at its
// centroid (split_face), an edge at its midpoint (split_edge at EdgeSplitMode::Midpoint),
// never refused; the hooks place the vertex (split_mid()). Each new simplex takes the
// membership in O and the permission of the old open simplex it lies in. As 2D's, with tets.
// The curve tags through a face or tet split (PORT_3D_CHECK_12-13.md, the reliances table, "TO
// CHECK in code"): split_face_after() and split_tet_after() do not carry the engine's feature
// tags, which are kept by edge id, and an edge's id is its lowest tet's (Tuple::eid()), which
// a split can change; the edge split carries them (marching_split_edge_before() /
// _after(), feature_edges_cache() / feature_edges_restore_region()). So the old edges keep
// their tags here by the same two engine calls over the tets the split replaces and makes; a
// new edge, inside the split face or tet, is on no curve. Without it a split could change a
// simplex's permission, which Lemma P (PORT_3D_CHECK_12-13.md) rules out. 2D's face split
// hooks carry the curve tags themselves (EdgeSplittingTri.cpp).
size_t Growth3d::split_cells(const Tuple& t, const std::vector<size_t>& tids)
{
    std::map<std::array<size_t, 2>, FeatureEdgeAttributes> cache;
    if (m_mesh.m_track_feature_edges) m_mesh.feature_edges_cache(tids, cache);
    const size_t m = m_mesh.vert_capacity(); // as split_mid()'s
    m_mesh.reserve_free_slots(m_mesh.cell_slot_bound(t), 1);
    std::vector<Tuple> made;
    if (!m_mesh.split_face(t, made) || m_mesh.vert_capacity() != m + 1) return size_t(-1);
    if (m_mesh.m_track_feature_edges) m_mesh.feature_edges_restore_region(made, cache);
    return m;
}

void Growth3d::split_face_c(const F3& f3)
{
    const std::vector<size_t> ts = tids_at_face(f3);
    const size_t m = split_cells(std::get<0>(m_mesh.tuple_from_face(f3)), ts);
    if (m == size_t(-1)) {
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: the split of face ({}, {}, {}) failed",
            f3[0],
            f3[1],
            f3[2]);
    }
    keep_order(m);
}

// The split of edge (a, b) at a + from_a (b - a): the gap cut's midpoints and the cut rules'
// points. The hook places the new vertex as the engine's split does (place_split_vertex_at()):
// at the double position of that point, or, if a tet is inverted or flat there, at the exact
// point, un-rounded. So a piece lies in the simplex it is a piece of up to that rounding.
void Growth3d::split_mid(const size_t a, const size_t b, const Rational& from_a)
{
    if (m_od_o.is_open())
        m_od_cuts += fmt::format("E {} {} {} {}\n", m_od_why, a, b, m_mesh.vert_capacity());
    const Tuple t = m_mesh.tuple_from_edge({{a, b}});
    // "A vertex that a split makes ... takes an index larger than that of every other vertex of
    // the mesh" (main.tex, Implementation): m is the first index never used; a split that gave
    // another throws.
    const size_t m = m_mesh.vert_capacity();
    m_mesh.reserve_free_slots(m_mesh.cell_slot_bound(t), 1);
    m_mesh.m_edge_split_mode = EdgeSplitMode::TSplit;
    m_mesh.m_t_split.local().from = a;
    m_mesh.m_t_split.local().fraction = from_a;
    m_mesh.m_t_split.local().new_vertex = size_t(-1);
    std::vector<Tuple> made;
    if (!m_mesh.split_edge(t, made) || m_mesh.vert_capacity() != m + 1 ||
        m_mesh.m_t_split.local().new_vertex != m) {
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the split of edge ({}, {}) failed", a, b);
    }
    m_mesh.m_edge_split_mode = EdgeSplitMode::Midpoint;
    keep_order(m);
}

const Growth3d::CuCut& Growth3d::cu_edge(const E2& e, const bool hi)
{
    const VtxF &a = vf(e[0]), &b = vf(e[1]);
    CuEdge& k = m_cu_e_memo[e];
    const std::array<size_t, 2> at{{a.id, b.id}};
    if (k.at != at) k = {at, {}};
    std::optional<CuCut>& x = k.cut[hi ? 0 : 1];
    if (!x)
        x = hi ? grow_exact::rise_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp)
               : grow_exact::dip_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp);
    return *x;
}

// The root cut of edge e (sorted) with one end at a contact and the other beyond, t from e[0].
const Growth3d::CuCut& Growth3d::cu_contact(const E2& e)
{
    static const CuCut none;
    const VtxF &a = vf(e[0]), &b = vf(e[1]);
    if (a.contact == b.contact || (a.contact ? b : a).side != grow_exact::Side::Beyond) return none;
    CuEdge& k = m_cu_e_memo[e];
    const std::array<size_t, 2> at{{a.id, b.id}};
    if (k.at != at) k = {at, {}};
    std::optional<CuCut>& x = k.cut[2];
    if (!x) {
        const VtxF &from = a.contact ? a : b, &to = a.contact ? b : a;
        x = grow_exact::root_from_contact(m_I0, from.p, to.p, to.f2, m_cp);
        if (*x && b.contact) (*x)->t = Rational(1) - (*x)->t;
    }
    return *x;
}

// The rule that applies to edge e (sorted), 0 if none.
int Growth3d::cu_eclause(const E2& e)
{
    const grow_exact::Side a = vf(e[0]).side, b = vf(e[1]).side;
    if (a != b && a != grow_exact::Side::OnLevelSet && b != grow_exact::Side::OnLevelSet) return 1;
    if (cu_contact(e)) return 1;
    return cu_edge(e, true) ? 2 : (cu_edge(e, false) ? 3 : 0);
}

Growth3d::CuTri Growth3d::cu_tri_test(const F3& f)
{
    const VtxF &a = vf(f[0]), &b = vf(f[1]), &c = vf(f[2]);
    CuTri k{{{a.id, b.id, c.id}}, 0, Vector3r()};
    const auto none = [&](const grow_exact::Side bad, const bool hi) {
        if (a.side == bad || b.side == bad || c.side == bad) return false;
        for (const E2& e : edges_of_face(f))
            if (cu_edge(e, hi)) return false;
        return true;
    };
    std::optional<Vector3r> x;
    if (none(grow_exact::Side::Beyond, true) &&
        (x = grow_exact::rise_on_triangle(m_I0, a.p, b.p, c.p, a.f2, b.f2, c.f2, m_cp)))
        k.rule = 4;
    else if (
        none(grow_exact::Side::Inside, false) &&
        (x = grow_exact::dip_on_triangle(m_I0, a.p, b.p, c.p, a.f2, b.f2, c.f2, m_cp)))
        k.rule = 5;
    if (x) k.point = *x;
    return k;
}

const Growth3d::CuTri& Growth3d::cu_tri(const F3& f)
{
    CuTri& k = m_cu_t_memo[f];
    const std::array<size_t, 3> at{{vf(f[0]).id, vf(f[1]).id, vf(f[2]).id}};
    if (k.at != at) k = cu_tri_test(f);
    return k;
}

bool Growth3d::cu_tet(const size_t t)
{
    const T4 q = sorted_tet(t);
    const std::array<size_t, 4> at{{vf(q[0]).id, vf(q[1]).id, vf(q[2]).id, vf(q[3]).id}};
    if (t >= m_cu_q_memo.size()) m_cu_q_memo.resize(t + 1);
    if (m_cu_q_memo[t].at != at) {
        const auto es = edges_of_tet(q);
        const auto fs = faces_of(q);
        m_cu_q_memo[t] = {
            at,
            std::any_of(es.begin(), es.end(), [&](const E2& e) { return cu_eclause(e) != 0; }) ||
                std::any_of(fs.begin(), fs.end(), [&](const F3& f) {
                    return cu_tri(f).rule != 0;
                })};
    }
    return m_cu_q_memo[t].cut;
}

// The cuts by rule c: of an edge (split_mid()), of a triangle at a point of the open triangle,
// which inverts no child, rounded as split_mid()'s (place_split_vertex()). A tracked or box
// simplex is split as any: split_face_after() gives the pieces the face's tags with their
// orientation and the new vertex the corners' common box faces, keep_order() its vertex order.
// The point of the edge where f is largest, up to tau / 10, and f - delta there.
std::pair<double, double> Growth3d::kc_top(const std::array<size_t, 2>& e)
{
    const Vector3d a = P(e[0]), u = P(e[1]) - a;
    return grow_exact::farthest_on_edge(
        [&](const double t) { return dist_at(a + t * u) - m_delta; },
        m_I0.lipschitz() * u.norm(),
        .1 * m_tol);
}

size_t Growth3d::cu_split_e(const E2& e, const int c)
{
    const VtxF &a = vf(e[0]), &b = vf(e[1]);
    Rational from_a = c > 1 ? cu_edge(e, c == 2)->t
                      : cu_contact(e)
                          ? cu_contact(e)->t
                          : grow_exact::root_on_edge(m_I0, a.p, b.p, a.f2, b.f2, m_cp, true)->t;
    if (c == 2) { // at the largest f, if the rule allows that point
        const Rational y(kc_top(e).second);
        const Vector3r q = a.p + (b.p - a.p) * y;
        if (Rational(0) < y && y < Rational(1) &&
            grow_exact::f_ge(m_I0.sq_dist(q), m_cp.delta + m_cp.max_tol))
            from_a = y;
    }
    ++m_cus.split[size_t(c)];
    const size_t m = m_mesh.vert_capacity();
    split_mid(e[0], e[1], from_a);
    return m;
}

size_t Growth3d::cu_split_f(const F3& f, const int c)
{
    const Vector3r q = cu_tri(f).point;
    ++m_cus.split[size_t(c)];
    if (m_tfs.dims[size_t(feature_f(f))] != 3) ++m_cus.tracked;
    if (!wmtk::set_intersection(
             wmtk::set_intersection(
                 m_mesh.m_vertex_attribute[f[0]].on_bbox_faces,
                 m_mesh.m_vertex_attribute[f[1]].on_bbox_faces),
             m_mesh.m_vertex_attribute[f[2]].on_bbox_faces)
             .empty())
        ++m_cus.box;
    const size_t m = m_mesh.vert_capacity();
    if (m_od_o.is_open()) m_od_cuts += fmt::format("T {} {} {} {}\n", f[0], f[1], f[2], m);
    split_face_c(f);
    m_mesh.place_split_vertex(
        m,
        q,
        m_mesh.get_one_ring_tets_for_vertex(m_mesh.tuple_from_vertex(m)));
    return m;
}

// The cut of the offset growth operation at s; the cuts made. main.tex, sec:offset, Cut: "It
// cuts the faces of dimension 1 to d - 1 of the d-simplices at s and of the d-simplices at the
// vertices that its cuts made, whether in O or not, by the cut rules below, in passes: each
// pass lists, at its start and lower dimensions first, the faces to which a rule applies while
// the same rule applies to none of their faces, and cuts each that is still in the mesh; the
// passes repeat until no rule applies to such a face." cu_tri() applies a rule to a triangle
// only when the same rule applies to none of its edges. A face listed at a pass's start and
// still in the mesh is unchanged, so the rule still applies when it is cut. As 2D's cr_at().
// after(m) runs after each split; true ends the step (ended).
size_t Growth3d::cu_star(const size_t s, const std::function<bool(size_t)>& after, bool& ended)
{
    size_t made = 0;
    for (int pass = 1;; ++pass) {
        std::vector<E2> es;
        std::vector<F3> fs;
        for (const size_t t : tids_at(s)) {
            if (!cu_tet(t)) continue; // no rule applies to a face of it
            const T4 q = sorted_tet(t);
            for (const E2& e : edges_of_tet(q)) es.push_back(e);
            for (const F3& f : faces_of(q)) fs.push_back(f);
        }
        std::sort(es.begin(), es.end());
        es.erase(std::unique(es.begin(), es.end()), es.end());
        std::sort(fs.begin(), fs.end());
        fs.erase(std::unique(fs.begin(), fs.end()), fs.end());
        std::vector<std::pair<E2, int>> le; // the pass's list: edges, then triangles
        std::vector<std::pair<F3, int>> lf;
        for (const E2& e : es)
            if (const int c = cu_eclause(e); c == 1 || c == 2) le.emplace_back(e, c);
        for (const F3& f : fs)
            if (const int c = cu_tri(f).rule; c == 4) lf.emplace_back(f, c);
        if (le.empty() && lf.empty()) return made;
        const auto done = [&](const size_t m) {
            ++made;
            ended = after(m);
            return ended;
        };
        for (const auto& [e, c] : le) {
            if (!edge_exists(e[0], e[1])) continue;
            if (done(cu_split_e(e, c))) return made;
        }
        for (const auto& [f, c] : lf) {
            if (tids_at_face(f).empty()) continue;
            if (done(cu_split_f(f, c))) return made;
        }
        if (pass >= 1000)
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: the cut at {} made a cut in each of 1000 passes (a "
                "cycle)",
                s);
    }
}

void Growth3d::start_cut()
{
    std::vector<E2> es;
    for (const size_t t : all_tids())
        for (const E2& e : edges_of_tet(sorted_tet(t))) es.push_back(e);
    std::sort(es.begin(), es.end());
    es.erase(std::unique(es.begin(), es.end()), es.end());
    size_t n_c = 0;
    for (const E2& e : es) {
        if (inO_e(e[0], e[1]) || beyond(e[0]) || beyond(e[1])) continue;
        const double len = m_I0.lipschitz() * (P(e[0]) - P(e[1])).norm();
        if (0.5 * (dist(e[0]) + dist(e[1]) + len) < m_delta) continue; // f <= that on e
        const VtxF &a = vf(e[0]), &b = vf(e[1]);
        const auto t = grow_exact::edge_reaches(m_I0, a.p, b.p, m_cp.delta + m_cp.tau);
        if (!t) continue;
        // the farthest point from I, or t if that one is not beyond
        for (const Rational& x : {Rational(kc_top(e).second), *t}) {
            const Vector3r q = a.p + (b.p - a.p) * x;
            if (!(Rational(0) < x && x < Rational(1)) ||
                !grow_exact::f_gt(m_I0.sq_dist(q), m_cp.delta + m_cp.tau))
                continue;
            split_mid(e[0], e[1], x), ++n_c;
            break;
        }
    }
    logger().info("\t[grow] round {} START_CUT: edges {}, cut {}", m_round, es.size(), n_c);
    if (n_c > 0) kc_all(), kc_all_folds();
}

// The start cut's mirror image beside the forbidden set W: before a pass from
// I, an edge outside O with both ends beyond, one of them for W, and a point more
// than tau inside is cut at its deepest point. Why: with no vertex inside, the
// front has nothing to grow to on the other side of such an edge (pocket: edges
// from one side of W to the other; dd_d: from W to a vertex beyond the outer level
// set, 41 tau deep).
void Growth3d::start_cut_beside_forbidden()
{
    std::vector<E2> es;
    for (const size_t t : all_tids())
        for (const E2& e : edges_of_tet(sorted_tet(t))) es.push_back(e);
    std::sort(es.begin(), es.end());
    es.erase(std::unique(es.begin(), es.end()), es.end());
    size_t n_c = 0;
    for (const E2& e : es) {
        if (inO_e(e[0], e[1]) || !beyond(e[0]) || !beyond(e[1])) continue;
        const auto x = grow_exact::forbidden_dip_on_edge(m_I0, vf(e[0]).p, vf(e[1]).p, m_cp);
        if (x) split_mid(e[0], e[1], x->t), ++n_c;
    }
    logger().info(
        "\t[grow] round {} start cut beside the forbidden set: edges {}, cut {}",
        m_round,
        es.size(),
        n_c);
    if (n_c > 0) kc_all(), kc_all_folds();
}

// The crossing of the two level sets: before a pass from I, each triangle outside O
// of an allowed tet that the curve where the level sets of I and W cross passes
// through is split at a point of that curve, one per triangle; at the nearest point
// of an edge nearer than near to it, and not at all with a vertex that near. Why: a
// front that ends at that curve needs vertices on it; cuts beside it alone reach it
// only with cells of size l (wall 5 s -> 144 s, r2_sphere_convex_c more than 1500
// s).
void Growth3d::cut_level_set_crossings()
{
    const double near = .5 * std::min(m_tol, .5 * m_l_term);
    std::vector<F3> fs;
    for (const size_t t : all_tids())
        if (allowed_tet(t))
            for (const F3& f : faces_of(sorted_tet(t))) fs.push_back(f);
    std::sort(fs.begin(), fs.end());
    fs.erase(std::unique(fs.begin(), fs.end()), fs.end());
    size_t n_x = 0, n_c = 0;
    std::vector<char> on_x(m_mesh.vert_capacity(), 0); // the vertices on that curve
    for (const Tuple& v : m_mesh.get_vertices())
        on_x[v.vid(m_mesh)] = m_I0.on_crossing(P(v.vid(m_mesh)), m_delta, near);
    for (const F3& f : fs) {
        if (tids_at_face(f).empty() || inO_f(f)) continue;
        if (on_x[f[0]] || on_x[f[1]] || on_x[f[2]]) continue;
        const auto w = m_I0.crossing({{P(f[0]), P(f[1]), P(f[2])}}, m_delta, 1e-3 * m_tol);
        if (!w) continue;
        ++n_x;
        const Vector3d x = (*w)[0] * P(f[0]) + (*w)[1] * P(f[1]) + (*w)[2] * P(f[2]);
        bool on = false;
        for (int i = 0; i < 3; ++i) on = on || (x - P(f[size_t(i)])).norm() < near;
        if (on) continue;
        ++n_c;
        for (const E2& e : edges_of_face(f)) {
            const Vector3d a = P(e[0]), u = P(e[1]) - a;
            const double s = (x - a).dot(u) / u.squaredNorm();
            if (on || !(s > 0 && s < 1 && (a + s * u - x).norm() < near)) continue;
            split_mid(e[0], e[1], Rational(s)), on = true;
        }
        if (on) continue;
        const Vector3r &a = vf(f[0]).p, &b = vf(f[1]).p, &c = vf(f[2]).p;
        const Vector3r q = a + (b - a) * Rational((*w)[1]) + (c - a) * Rational((*w)[2]);
        const size_t m = m_mesh.vert_capacity();
        if (m_od_o.is_open()) m_od_cuts += fmt::format("T {} {} {} {}\n", f[0], f[1], f[2], m);
        split_face_c(f);
        m_mesh.place_split_vertex(
            m,
            q,
            m_mesh.get_one_ring_tets_for_vertex(m_mesh.tuple_from_vertex(m)));
    }
    logger().info(
        "\t[grow] round {} crossing of the two level sets: triangles crossed {}, "
        "vertices made {}",
        m_round,
        n_x,
        n_c);
    if (n_c > 0) kc_all(), kc_all_folds();
}

void Growth3d::max_tol_cuts()
{
    size_t kc_past = std::numeric_limits<size_t>::max(); // past max_tol after the sweep before
    for (int sw_k = 1; !m_stopped && m_redo_vs.empty(); ++sw_k) {
        const size_t kc_k0 = m_kc_kept, kc_u0 = m_kc_undone;
        std::vector<E2> es;
        std::vector<F3> fs;
        for (const Tuple& vt : m_mesh.get_vertices()) {
            const size_t v = vt.vid(m_mesh);
            if (!on_front(v)) continue;
            if (!qr_takes(v)) continue;
            for (const size_t t : tids_at(v)) {
                if (!cu_tet(t)) continue; // no rule applies to a face of it
                const T4 q = sorted_tet(t);
                for (const F3& g : faces_of(q))
                    if (front_face(g)) {
                        fs.push_back(g);
                        for (const E2& e : edges_of_face(g)) es.push_back(e);
                    }
            }
        }
        std::sort(es.begin(), es.end());
        es.erase(std::unique(es.begin(), es.end()), es.end());
        std::sort(fs.begin(), fs.end());
        fs.erase(std::unique(fs.begin(), fs.end()), fs.end());
        std::vector<std::pair<E2, int>> le;
        std::vector<std::pair<F3, int>> lf;
        for (const E2& e : es)
            if (const int c = cu_eclause(e); c > 1) le.emplace_back(e, c);
        for (const F3& g : fs)
            if (const int c = cu_tri(g).rule; c > 1) lf.emplace_back(g, c);
        std::vector<size_t> made;
        size_t n_rise = 0, n_dip = 0, n_put = 0, ops1 = 0;
        const auto due = [&](const std::vector<size_t>& ts) {
            for (const size_t t : ts)
                for (const size_t v : m_mesh.oriented_tet_vids(t))
                    if (on_front(v) && qr_takes(v)) return true;
            return false;
        };
        const auto finish = [&](const size_t m) { // Growth at the cut just made
            ++m_batches;
            m_stopped = !positively_oriented(m_round, m_batches);
            od_ev("SWEEP", size_t(sw_k), long(n_rise), fmt::format("{}", n_dip).c_str());
            if (m_stopped) return;
            if (on_front(m)) n_put += m_queue1.insert(key(m)).second;
            const size_t b0 = m_batches;
            swp_passes();
            ops1 += m_batches - b0;
        };
        const auto len = [this](const E2& e) { return kc_far(e); };
        std::sort(le.begin(), le.end(), [&](const auto& x, const auto& y) {
            const double a = len(x.first), b = len(y.first);
            return a != b ? a > b : x.first < y.first;
        });
        const auto waits = [&](const E2& e) { // for a farther edge of a front triangle at e
            const double l = len(e);
            for (const F3& f : faces_at_edge(e[0], e[1])) {
                if (!front_face(f)) continue;
                for (const E2& x : edges_of_face(f))
                    if (x != e && (len(x) > l || (len(x) == l && x < e)) && cu_eclause(x) > 1 &&
                        !kc_was_tried({x[0], x[1]}))
                        return true;
            }
            return false;
        };
        size_t n_wait = 0;
        for (const auto& [e, c] : le) {
            if (m_stopped) break;
            if (!edge_exists(e[0], e[1])) continue;
            if (waits(e)) {
                ++n_wait;
                continue;
            }
            if (!due(tids_at_edge(e[0], e[1]))) continue;
            if (kc_skip({e[0], e[1]})) continue;
            const VtxF a = vf(e[0]), b = vf(e[1]);
            Rational x = cu_edge(e, c == 2)->t;
            if (c == 2) { // the rise next to the largest f: kc_far()'s point,
                          // if the rule
                // allows it (read exactly), else the rule's own. Why: the exact largest
                // f was 35 % of the run (clipped screw in, max_tol 10 tau).
                kc_far(e);
                if (const auto it = m_kc_far_t.find(e); it != m_kc_far_t.end()) {
                    const Rational y(it->second);
                    const Vector3r q = a.p + (b.p - a.p) * y;
                    if (Rational(0) < y && y < Rational(1) &&
                        grow_exact::f_ge(m_I0.sq_dist(q), m_cp.delta + m_cp.max_tol))
                        x = y;
                }
            }
            ++m_cus.split[size_t(c)];
            kc_begin(tids_at_edge(e[0], e[1]), kc_far(e));
            const size_t m = m_mesh.vert_capacity();
            split_mid(e[0], e[1], x);
            made.push_back(m);
            ++(c == 2 ? n_rise : n_dip);
            finish(m);
            if (kc_end()) continue;
            made.pop_back(), --(c == 2 ? n_rise : n_dip);
            m_kc_tried[{e[0], e[1]}] = kc_around({e[0], e[1]});
        }
        for (const auto& [g, c] : lf) {
            if (m_stopped) break;
            if (tids_at_face(g).empty()) continue;
            if (!due(tids_at_face(g))) continue;
            if (kc_skip({g[0], g[1], g[2]})) continue;
            kc_begin(tids_at_face(g), kc_far_f(g));
            made.push_back(cu_split_f(g, c));
            ++(c == 4 ? n_rise : n_dip);
            finish(made.back());
            if (kc_end()) continue;
            made.pop_back(), --(c == 4 ? n_rise : n_dip);
            m_kc_tried[{g[0], g[1], g[2]}] = kc_around({g[0], g[1], g[2]});
        }
        logger().info(
            "\t[grow] round {} MT_SWEEP3: sweep {}, rise cuts {}, dip cuts {}, "
            "vertices queued {}, "
            "operations after it {}",
            m_round,
            sw_k,
            n_rise,
            n_dip,
            n_put,
            ops1);
        // the front edges and triangles still past max_tol, the farthest, in tau
        size_t p_e = 0, p_f = 0;
        double far = 0;
        std::set<E2> fe;
        std::set<F3> ff;
        for (const Tuple& vt : m_mesh.get_vertices())
            for (const F3& f : front_faces_at(vt.vid(m_mesh))) ff.insert(f);
        for (const F3& f : ff) {
            if (cu_tri(f).rule > 1) ++p_f, far = std::max(far, kc_far_f(f) / m_tol);
            for (const E2& e : edges_of_face(f)) fe.insert(e);
        }
        for (const E2& e : fe)
            if (const double d = kc_far(e); d > 0) ++p_e, far = std::max(far, d / m_tol);
        logger().info(
            "\t[grow] round {} KEEP_CUT: sweep {}, kept {}, "
            "undone tries {} (front vertices left {}, not nearer {}, shorter than "
            "l {}, fold {}), not tried again {}, waiting {}; front edges past "
            "max_tol {}, "
            "front triangles {}, farthest {:.3g} tol; front vertices off the level "
            "set {}",
            m_round,
            sw_k,
            m_kc_kept - kc_k0,
            m_kc_undone - kc_u0,
            std::exchange(m_kc_far_n, 0),
            std::exchange(m_kc_deep_n, 0),
            std::exchange(m_kc_short_n, 0),
            std::exchange(m_kc_fold_n, 0),
            std::exchange(m_kc_skipped, 0),
            n_wait,
            p_e,
            p_f,
            far,
            m_kc_off.size());
        if (p_e + p_f >= std::exchange(kc_past, p_e + p_f)) break;

        if (made.empty()) break;
        if (sw_k >= 100) {
            logger().info("\t[grow] round {} MT_SWEEP_GUARD: 100 sweeps, stop repeating", m_round);
            break;
        }
    }
}

} // namespace wmtk::components::topological_offset
