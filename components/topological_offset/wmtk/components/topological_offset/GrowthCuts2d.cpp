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

// The split of edge (a, b) at a + from_a (b - a): the gap cut's midpoints and the cut rules'
// points. The hook places the new vertex as the engine's split does (place_split_vertex_at()):
// at the double position of that point, or, if a triangle is inverted or flat there, at the
// exact point, un-rounded. So a piece lies in the simplex it is a piece of up to that rounding.
void Growth2d::split_mid(const size_t a, const size_t b, const Rational& from_a)
{
    const Tuple t = edge_tuple(a, b);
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
    od_ev(fmt::format("cut {} {} {} {} {:.9g}", m_od_why, a, b, m, from_a.to_double()));
}

std::optional<grow_exact::Cut> Growth2d::cr_contact(const VtxF& a, const VtxF& b)
{
    std::optional<grow_exact::Cut> x;
    if (a.contact == b.contact || (a.contact ? b : a).side != grow_exact::Side::Beyond) return x;
    const VtxF &from = a.contact ? a : b, &to = a.contact ? b : a;
    x = grow_exact::root_from_contact(
        m_I0,
        grow_exact::lift(from.p),
        grow_exact::lift(to.p),
        to.f2,
        m_cp);
    if (x && b.contact) x->t = Rational(1) - x->t;
    return x;
}

Growth2d::CrT Growth2d::cr_run(const VtxF& a, const VtxF& b)
{
    CrT t;
    const Vector3r pa = grow_exact::lift(a.p), pb = grow_exact::lift(b.p);
    if (a.side != b.side && a.side != grow_exact::Side::OnLevelSet &&
        b.side != grow_exact::Side::OnLevelSet) {
        t.rule = 1;
    } else if (const auto r = cr_contact(a, b)) {
        t = {1, *r, true};
    } else if (const auto x = grow_exact::rise_on_edge(m_I0, pa, pb, a.f2, b.f2, m_cp)) {
        t = {2, *x};
    } else if (const auto y = grow_exact::dip_on_edge(m_I0, pa, pb, a.f2, b.f2, m_cp)) {
        t = {3, *y};
    }
    return t;
}

const Growth2d::CrT& Growth2d::cr_test(const std::array<size_t, 2>& e)
{
    const VtxF &a = vf(e[0]), &b = vf(e[1]);
    CrKept& k = m_cr_memo[e];
    const std::array<size_t, 2> at{{a.id, b.id}};
    if (k.at != at) k = {at, cr_run(a, b)};
    return k.t;
}

bool Growth2d::cr_tri(const size_t f)
{
    const auto t = m_mesh.oriented_tri_vids(f);
    const std::array<size_t, 3> at{{vf(t[0]).id, vf(t[1]).id, vf(t[2]).id}};
    if (f >= m_cr_tri_memo.size()) m_cr_tri_memo.resize(f + 1);
    if (m_cr_tri_memo[f].at != at)
        m_cr_tri_memo[f] = {
            at,
            cr_test(ekey(t[0], t[1])).rule != 0 || cr_test(ekey(t[1], t[2])).rule != 0 ||
                cr_test(ekey(t[2], t[0])).rule != 0};
    return m_cr_tri_memo[f].cut;
}

// The point of the edge where f is largest, up to tau / 10, and f - delta there.
std::pair<double, double> Growth2d::kc_top(const std::array<size_t, 2>& e)
{
    const Vector2d a = P(e[0]), u = P(e[1]) - a;
    return grow_exact::farthest_on_edge(
        [&](const double t) { return dist_at(a + t * u) - m_delta; },
        m_I0.lipschitz() * u.norm(),
        .1 * m_tol);
}

// Cuts edge e, to which a rule applies.
// t_at: the cut point from e[0], in place of the rule's.
void Growth2d::cr_apply(const std::array<size_t, 2>& e, const Rational* t_at)
{
    const CrT t = cr_test(e);
    if (t.rule == 0)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: the cut of edge ({}, {}), to which no rule applies",
            e[0],
            e[1]);
    ++m_cr_r.cut[size_t(t.rule - 1)];
    if (m_tfs.dims[size_t(feature_e(e[0], e[1]))] == 1) {
        ++m_cr_r.tracked;
        m_cr_r.wall += m_mesh.get_incident_fids_for_edge(e[0], e[1]).size() == 1;
    }
    const VtxF &a = vf(e[0]), &b = vf(e[1]);
    const bool given = t.rule > 1 || t.contact; // the test gave the point
    Rational top = given ? t.cut.t : Rational(0);
    if (!t_at && t.rule == 2) { // at the largest f, if the rule allows that point
        const Rational y(kc_top(e).second);
        if (Rational(0) < y && y < Rational(1) &&
            grow_exact::f_ge(
                m_I0.sq_dist(Vector2r(a.p + (b.p - a.p) * y)),
                m_cp.delta + m_cp.max_tol))
            top = y;
    }
    const Rational from_a = t_at    ? *t_at
                            : given ? top
                                    : grow_exact::root_on_edge(
                                          m_I0,
                                          grow_exact::lift(a.p),
                                          grow_exact::lift(b.p),
                                          a.f2,
                                          b.f2,
                                          m_cp,
                                          true)
                                          ->t;
    m_od_why = t.rule == 1 ? "root" : t.rule == 2 ? "rise" : "dip";
    split_mid(e[0], e[1], from_a);
}

// The cut of the offset growth operation at s; the cuts made. main.tex, sec:offset, Cut: "It
// cuts the faces of dimension 1 to d - 1 of the d-simplices at s and of the d-simplices at the
// vertices that its cuts made, whether in O or not, by the cut rules below, in passes: each
// pass lists, at its start and lower dimensions first, the faces to which a rule applies while
// the same rule applies to none of their faces, and cuts each that is still in the mesh; the
// passes repeat until no rule applies to such a face." For d = 2 the faces are the edges, whose
// own faces are vertices, to which no rule applies. An edge listed at a pass's start and still
// in the mesh is unchanged, so the rule still applies when it is cut.
size_t Growth2d::cr_at(const size_t s)
{
    ++m_cr_r.calls;
    size_t n = 0;
    for (int pass = 1;; ++pass) {
        std::set<std::array<size_t, 2>> faces;
        for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(s)) {
            if (!cr_tri(f)) continue; // no rule applies to an edge of it
            const auto t = m_mesh.oriented_tri_vids(f);
            for (size_t j = 0; j < 3; ++j) faces.insert(ekey(t[j], t[(j + 1) % 3]));
        }
        std::vector<std::array<size_t, 2>> listed;
        for (const auto& e : faces) {
            const int r_ = cr_test(e).rule;
            if (r_ == 1 || r_ == 2) listed.push_back(e);
        }
        if (listed.empty()) break;
        size_t made = 0;
        for (const auto& e : listed) {
            if (!m_mesh.tuple_from_vertex(e[0]).is_valid(m_mesh) ||
                !m_mesh.tuple_from_vertex(e[1]).is_valid(m_mesh) ||
                !m_mesh.try_tuple_from_edge(e).has_value())
                continue;
            cr_apply(e);
            ++made;
        }
        n += made;
        if (made == 0) // a listed edge is cut unless a cut before it in the pass split it
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: the cut at {}: a pass listed edges and cut none",
                s);
        if (pass >= 1000)
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: the step at {} made a cut in "
                "each of 1000 passes (a cycle)",
                s);
    }
    return n;
}

void Growth2d::start_cut()
{
    size_t n_e = 0, n_c = 0;
    std::vector<E2> es;
    for (const auto& [a, b] : all_edges()) es.push_back(ekey(a, b));
    std::sort(es.begin(), es.end());
    for (const E2& e : es) {
        ++n_e;
        if (inO_e(e[0], e[1]) || beyond(e[0]) || beyond(e[1])) continue;
        const double len = m_I0.lipschitz() * (P(e[0]) - P(e[1])).norm();
        if (0.5 * (dist(e[0]) + dist(e[1]) + len) < m_delta) continue; // f <= that on e
        const VtxF &a = vf(e[0]), &b = vf(e[1]);
        const Vector3r pa = grow_exact::lift(a.p), pb = grow_exact::lift(b.p);
        const auto t = grow_exact::edge_reaches(m_I0, pa, pb, m_cp.delta + m_cp.tau);
        if (!t) continue;
        // the farthest point from I, or t if that one is not beyond
        for (const Rational& x : {Rational(kc_top(e).second), *t}) {
            const Vector2r q = a.p + (b.p - a.p) * x;
            if (!(Rational(0) < x && x < Rational(1)) ||
                !grow_exact::f_gt(m_I0.sq_dist(q), m_cp.delta + m_cp.tau))
                continue;
            m_od_why = "start", split_mid(e[0], e[1], x), ++n_c;
            break;
        }
    }
    logger().info("\t[grow] round {} START_CUT: edges {}, cut {}", m_round, n_e, n_c);
    if (n_c > 0) kc_all(), kc_all_folds();
}

// As 3D's.
void Growth2d::start_cut_beside_forbidden()
{
    std::vector<E2> es;
    for (const auto& [a, b] : all_edges()) es.push_back(ekey(a, b));
    std::sort(es.begin(), es.end());
    size_t n_c = 0;
    for (const E2& e : es) {
        if (inO_e(e[0], e[1]) || !beyond(e[0]) || !beyond(e[1])) continue;
        const auto x = grow_exact::forbidden_dip_on_edge(
            m_I0,
            grow_exact::lift(vf(e[0]).p),
            grow_exact::lift(vf(e[1]).p),
            m_cp);
        if (x) m_od_why = "start", split_mid(e[0], e[1], x->t), ++n_c;
    }
    logger().info(
        "\t[grow] round {} start cut beside the forbidden set: edges {}, cut {}",
        m_round,
        es.size(),
        n_c);
    if (n_c > 0) kc_all(), kc_all_folds();
}

// As 3D's.
void Growth2d::cut_level_set_crossings()
{
    const auto at3 = [](const Vector2d& x) { return Vector3d(x[0], x[1], 0); };
    const double near = .5 * std::min(m_tol, .5 * m_l_term);
    std::vector<Vector2d> xs;
    for (const size_t f : all_fids()) {
        if (inO_f(f) || !allowed_face(f)) continue;
        const auto t = m_mesh.oriented_tri_vids(f);
        if (std::any_of(t.begin(), t.end(), [&](const size_t v) {
                return m_I0.on_crossing(at3(P(v)), m_delta, near);
            }))
            continue;
        if (const auto w =
                m_I0.crossing({{at3(P(t[0])), at3(P(t[1])), at3(P(t[2]))}}, m_delta, 1e-3 * m_tol))
            xs.push_back((*w)[0] * P(t[0]) + (*w)[1] * P(t[1]) + (*w)[2] * P(t[2]));
    }
    size_t n_c = 0;
    for (const Vector2d& x : xs) { // the triangle that holds x now
        double best = -1e300;
        std::array<size_t, 3> t{};
        Eigen::Vector3d w;
        for (const size_t f : all_fids()) {
            const auto q = m_mesh.oriented_tri_vids(f);
            Eigen::Matrix2d M;
            for (int i = 0; i < 2; ++i) M.col(i) = P(q[size_t(i) + 1]) - P(q[0]);
            const Vector2d b = M.inverse() * (x - P(q[0]));
            const double m = std::min(b.minCoeff(), 1 - b.sum());
            if (m > best) best = m, t = {{q[0], q[1], q[2]}}, w = {1 - b.sum(), b[0], b[1]};
        }
        if ((x - P(t[0])).norm() < near || (x - P(t[1])).norm() < near ||
            (x - P(t[2])).norm() < near)
            continue;
        const auto edge = [&](const int i,
                              const double s) { // t[i + 1] + s (t[i + 2] - ..)
            m_od_why = "cross";
            split_mid(t[size_t(i + 1) % 3], t[size_t(i + 2) % 3], Rational(s));
        };
        int k = 0; // the corner whose line through x meets its opposite edge
                   // nearest to the middle
        bool on = false;
        double skew = 2;
        for (int i = 0; i < 3 && !on; ++i) {
            const Vector2d a = P(t[size_t(i + 1) % 3]), u = P(t[size_t(i + 2) % 3]) - a;
            const double s = (x - a).dot(u) / u.squaredNorm();
            if (s > 0 && s < 1 && (a + s * u - x).norm() < near) {
                edge(i, s), on = true;
                break;
            }
            const double y = w[(i + 2) % 3] / (w[(i + 1) % 3] + w[(i + 2) % 3]);
            if (std::abs(y - .5) < skew) skew = std::abs(y - .5), k = i;
        }
        ++n_c;
        if (on) continue;
        const size_t m = m_mesh.vert_capacity();
        edge(k, w[(k + 2) % 3] / (w[(k + 1) % 3] + w[(k + 2) % 3]));
        m_od_why = "cross";
        split_mid(t[size_t(k)], m, Rational(1 - w[k]));
    }
    logger().info(
        "\t[grow] round {} crossing of the two level sets: triangles crossed {}, "
        "vertices made {}",
        m_round,
        xs.size(),
        n_c);
    if (n_c > 0) kc_all(), kc_all_folds();
}

void Growth2d::max_tol_cuts()
{
    size_t kc_past = std::numeric_limits<size_t>::max(); // past max_tol after the sweep before
    for (int sw_k = 1; !m_stopped && m_redo_vs.empty(); ++sw_k) {
        const size_t kc_k0 = m_kc_kept, kc_u0 = m_kc_undone;
        std::set<std::array<size_t, 2>> sw_es;
        for (const Tuple& vt : m_mesh.get_vertices()) {
            const size_t v = vt.vid(m_mesh);
            if (!on_front(v)) continue;
            if (!qr_takes(v)) continue;
            for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v)) {
                const auto t = m_mesh.oriented_tri_vids(f);
                for (size_t j = 0; j < 3; ++j)
                    if (front_edge(t[j], t[(j + 1) % 3])) sw_es.insert(ekey(t[j], t[(j + 1) % 3]));
            }
        }
        std::vector<std::array<size_t, 2>> sw_L;
        for (const auto& e : sw_es)
            if (cr_test(e).rule > 1) sw_L.push_back(e);
        // the farthest from the level set first
        std::sort(sw_L.begin(), sw_L.end(), [&](const auto& x, const auto& y) {
            const double a = kc_far(x), b = kc_far(y);
            return a != b ? a > b : x < y;
        });
        size_t sw_n[2] = {0, 0}, sw_q = 0, sw_ops = 0;
        const int od_pass0 = m_od_pass;
        for (size_t k = 0; k < sw_L.size() && !m_stopped; ++k) {
            const auto& e = sw_L[k];
            if (!m_mesh.tuple_from_vertex(e[0]).is_valid(m_mesh) ||
                !m_mesh.tuple_from_vertex(e[1]).is_valid(m_mesh) ||
                !m_mesh.try_tuple_from_edge(e).has_value())
                continue;
            const CrT t = cr_test(e);
            if (t.rule < 2) continue;
            bool due = false; // still at a front vertex that Growth takes
            for (const size_t f : m_mesh.get_incident_fids_for_edge(e[0], e[1]))
                for (const size_t v : m_mesh.oriented_tri_vids(f))
                    due = due || (on_front(v) && qr_takes(v));
            if (!due) continue;
            if (kc_skip({e[0], e[1]})) continue;
            Rational tt = t.cut.t;
            if (t.rule == 2) { // the rise next to the largest f, as 3D's
                kc_far(e);
                if (const auto it = m_kc_far_t.find(e); it != m_kc_far_t.end()) {
                    const Rational y(it->second);
                    const Vector2r a = vf(e[0]).p, q = a + (vf(e[1]).p - a) * y;
                    if (Rational(0) < y && y < Rational(1) &&
                        grow_exact::f_ge(m_I0.sq_dist(q), m_cp.delta + m_cp.max_tol))
                        tt = y;
                }
            }
            m_od_queue = "SWEEP", m_od_pass = int(k + 1), m_od_op = sw_L.size(), m_od_s = -1;
            const int sw_c = t.rule - 2;
            kc_begin(m_mesh.get_incident_fids_for_edge(e[0], e[1]), kc_far(e));
            const size_t m = m_mesh.vert_capacity();
            cr_apply(e, &tt);
            ++sw_n[sw_c];
            if (on_front(m)) sw_q += m_queue1.insert(key(m)).second;
            const size_t b0 = m_batches; // Growth at the cut just made
            swp_passes();
            sw_ops += m_batches - b0;
            if (kc_end()) continue;
            --sw_n[sw_c];
            m_kc_tried[{e[0], e[1]}] = kc_around({e[0], e[1]});
        }
        m_od_pass = od_pass0;
        logger().info(
            "\t[grow] round {} MT_SWEEP: edges tested {}, listed {}, rise cuts {}, dip "
            "cuts {}, "
            "vertices queued {}, operations in the extra passes {}",
            m_round,
            sw_es.size(),
            sw_L.size(),
            sw_n[0],
            sw_n[1],
            sw_q,
            sw_ops);
        logger().info(
            "\t[grow] round {} MT_SWEEP3: sweep {}, edges tested {}, rise cuts {}, "
            "dip cuts {}, "
            "vertices queued {}, operations in the extra passes {}",
            m_round,
            sw_k,
            sw_es.size(),
            sw_n[0],
            sw_n[1],
            sw_q,
            sw_ops);
        // the front edges still past max_tol, the farthest, in tau
        size_t p_e = 0;
        double far = 0;
        for (const auto& [a, b] : all_edges())
            if (front_edge(a, b))
                if (const double d = kc_far(ekey(a, b)); d > 0)
                    ++p_e, far = std::max(far, d / m_tol);
        logger().info(
            "\t[grow] round {} KEEP_CUT: sweep {}, kept {}, undone tries {} (front "
            "vertices left {}, not nearer {}, shorter than l {}, fold {}), not "
            "tried again {}, waiting 0; front edges past max_tol {}, front "
            "triangles 0, farthest {:.3g} tol; front vertices off the level set "
            "{}",
            m_round,
            sw_k,
            m_kc_kept - kc_k0,
            m_kc_undone - kc_u0,
            std::exchange(m_kc_far_n, 0),
            std::exchange(m_kc_deep_n, 0),
            std::exchange(m_kc_short_n, 0),
            std::exchange(m_kc_fold_n, 0),
            std::exchange(m_kc_skipped, 0),
            p_e,
            far,
            m_kc_off.size());
        if (p_e >= std::exchange(kc_past, p_e)) break;

        if (m_stopped || sw_n[0] + sw_n[1] == 0) break;
        if (sw_k >= 100) {
            logger().info("\t[grow] round {} MT_SWEEP_GUARD: 100 sweeps, stop repeating", m_round);
            break;
        }
    }
}

} // namespace wmtk::components::topological_offset
