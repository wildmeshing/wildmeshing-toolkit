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

bool Growth2d::un_open(const size_t f)
{
    if (inO_f(f)) return false;
    for (const size_t v : m_mesh.oriented_tri_vids(f))
        if (vf(v).side == grow_exact::Side::Beyond) return false;
    return true;
}

unsigned long Growth2d::un_comp(const size_t v0)
{
    if (const auto it = m_un_c.find(v0); it != m_un_c.end()) return it->second;
    std::vector<size_t> q{v0};
    std::unordered_set<size_t> seen{v0};
    size_t c = v0;
    for (size_t i = 0; i < q.size(); ++i) {
        if (const auto it = m_un_c.find(q[i]); it != m_un_c.end()) {
            c = it->second;
            break;
        }
        for (const size_t w : link(q[i]))
            if (!seen.count(w) && inO_e(q[i], w)) seen.insert(w), q.push_back(w);
    }
    for (const size_t v : q) m_un_c.emplace(v, c);
    return c;
}

// a triangle that is not in O, and is forbidden by its tags or has a face that is
bool Growth2d::un_forb(const size_t f)
{
    if (inO_f(f)) return false;
    if (!allowed_face(f)) return true;
    const auto t = m_mesh.oriented_tri_vids(f);
    if (m_has_w && std::any_of(t.begin(), t.end(), [this](const size_t v) { return beyond(v); }))
        return false; // as 3D's
    for (size_t j = 0; j < 3; ++j)
        if (!allowed_edge(t[j], t[(j + 1) % 3]) || !allowed_vertex(t[j])) return true;
    return false;
}

// The gap at the open triangle f0: 0 nothing, 1 it touches two components, 2 it has a triangle
// of un_forb(). 1 also where V - E + F of its simplices not in O is not 0:
// to claim all of it changes O's topology (one part of O that faces itself around a hole). In
// 2D, for a gap that touches one component of O, this is exact: such a gap can be claimed whole
// without a change of topology if and only if the sum is 0. Why: c_shape, whose two arms are
// nearer than 2 delta: the pass from I was undone in all 12 tries, 248 vertices left at the
// middle of the opening.
char Growth2d::un_gap(const size_t f0)
{
    if (const auto it = m_un_t.find(f0); it != m_un_t.end()) return it->second;
    std::vector<size_t> q{f0};
    std::set<size_t> T{f0}, nv, comps;
    std::set<std::array<size_t, 2>> ne;
    const auto add = [&](const std::vector<size_t>& fs) {
        for (const size_t f : fs)
            if (!T.count(f) && un_open(f)) T.insert(f), q.push_back(f);
    };
    char g = 0;
    for (size_t i = 0; i < q.size() && g != 2; ++i) { // joined through a simplex not in O
        const auto it = m_un_t.find(q[i]);
        if ((it != m_un_t.end() && it->second == 2) || un_forb(q[i])) g = 2;
        const auto x = m_mesh.oriented_tri_vids(q[i]);
        for (size_t j = 0; j < 3; ++j) {
            if (inO_v(x[j]))
                comps.insert(un_comp(x[j]));
            else if (nv.insert(x[j]).second)
                add(m_mesh.get_one_ring_fids_for_vertex(x[j]));
            if (const auto e = ekey(x[j], x[(j + 1) % 3]);
                !inO_e(e[0], e[1]) && ne.insert(e).second)
                add(m_mesh.get_incident_fids_for_edge(e[0], e[1]));
        }
    }
    if (g == 0 && (comps.size() > 1 || nv.size() + T.size() != ne.size())) g = 1;
    for (const size_t f : T) m_un_t[f] = g;
    return g;
}

bool Growth2d::unreachable(const size_t v)
{
    bool any = false;
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v))
        any = any || (un_open(f) && un_gap(f) != 0);
    if (!any) return false;
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v)) {
        if (!un_open(f) || un_forb(f)) continue;
        const auto t = m_mesh.oriented_tri_vids(f);
        for (size_t j = 0; j < 3; ++j)
            if (grow_exact::edge_reaches(
                    m_I0,
                    grow_exact::lift(vf(t[j]).p),
                    grow_exact::lift(vf(t[(j + 1) % 3]).p),
                    m_cp.delta + m_cp.tau))
                return false;
    }
    return true;
}

bool Growth2d::breaks_c(const size_t v)
{
    TakeStats none;
    std::vector<size_t> none_vs;
    return on_front(v) && take(v, none, TAKE_CHECK, none_vs);
}

// Front vertices where the pre-condition fails (the take's own test, TAKE_CHECK).
size_t Growth2d::front_breaking_C()
{
    size_t n = 0;
    TakeStats none;
    std::vector<size_t> none_vs;
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (on_front(v) && take(v, none, TAKE_CHECK, none_vs)) ++n;
    }
    return n;
}

// R3: R3a, R3b, R3c, R3d, each operation keeping (C) (r3_begin(), r3_end()); then every
// triangle's orientation (a collapse, a swap or a move changes triangles without a new vertex,
// which the per-batch check reads), and the (C) count. The envelope's reach after R3: each
// tracked curve edge, the wall left out, and whether the held collapse's after-check would test
// it (TriOptimizerMesh::collapse_cache_edges() collects an edge at the removed vertex with
// stored tracking and both ends on the stored surface; surface_envelope_for_edge() must give it
// a tube). The stored tracking is the engine's, set at load from the tags and carried by the
// operations, not the tracked curves read here.
void Growth2d::envelope_reach(RemeshStats& rs)
{
    for (const auto& [a, b] : all_edges()) {
        if (!curve_e(a, b) || m_mesh.get_incident_fids_for_edge(a, b).size() < 2) continue;
        ++rs.env_edges;
        const EdgeAttributes& at = m_mesh.m_edge_attribute[eid_of(a, b)];
        if (!at.m_is_surface_fs || !m_mesh.m_vertex_attribute[a].m_is_on_surface ||
            !m_mesh.m_vertex_attribute[b].m_is_on_surface ||
            !m_mesh.surface_envelope_for_edge({{a, b}}, at))
            ++rs.env_untested[feature_e(a, b)];
    }
}

// The exit test's clauses on the front (main.tex, Implementation): "every front vertex lies
// within the vertex tolerance of the target level set, unless it lies inside the level set,
// no gap cut is due at it ..., and the local growth operation at it changes nothing (at the
// end of a round this follows from the previous condition, lem:queue, and need not be
// tested); no tested point of the front (the front vertices, and optionally the midpoints of
// the front edges or the centroids of the front faces) has f > delta + max_tol; and the round
// deferred no local growth operation to a later round, that is, no gap cut is due at a front
// vertex at the end of the round". A gap cut is due at v when a breaking simplex of St(v) is
// not smaller than l (breaks_c()). So a front vertex fails when it is beyond or a gap cut is
// due at it; a tested midpoint fails when f > delta + max_tol there. settle_mark "edge" tests
// the midpoints of the front edges, "face" the centroids of the front faces (for d = 2 the
// front has no faces), those of the edges of O on dOmega among them (the comment at I0). No
// excuse, no split, no change of the sizing.
Growth2d::ExitFront Growth2d::exit_front()
{
    ExitFront x;
    for (const auto& [a, b] : (m_settle_level == 1 ? all_edges() : decltype(all_edges()){})) {
        if (!inO_e(a, b)) continue;
        const std::vector<size_t> fs = m_mesh.get_incident_fids_for_edge(a, b);
        bool front = fs.size() == 1; // on dOmega
        for (const size_t f : fs) front = front || !inO_f(f);
        if (!front) continue;
        ++x.edges;
        const Vector2r pa = m_mesh.m_vertex_attribute[a].pos(),
                       pb = m_mesh.m_vertex_attribute[b].pos();
        const Vector2r mid((pa[0] + pb[0]) / Rational(2), (pa[1] + pb[1]) / Rational(2));
        x.e_fail += grow_exact::f_gt(m_I0.sq_dist(mid), m_cp.delta + m_cp.max_tol);
    }
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (!on_front(v)) continue;
        ++x.verts;
        const bool out = beyond(v) && !held_i(v);
        const bool fails = out || (!held_i(v) && breaks_c(v));
        x.v_beyond += out;
        x.v_fail += fails;
        if (out) x.beyond_vs.push_back(v);
        if (fails && !out) x.due.push_back(v);
        if (!m_mesh.vertex_is_on_domain_boundary(v)) continue;
        ++x.dom;
        x.dom_fail += fails;
        if (fails || vf(v).side != grow_exact::Side::Inside) continue;
        ++x.dom_exempt;
        bool full = true;
        for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v)) full = full && inO_f(f);
        x.dom_full += full;
    }
    return x;
}

void Growth2d::exit_test()
{
    m_g_ok = false; // G: the conditions on Growth's work passed
    m_n_bad = 0;
    m_worst = 0;
    for (const size_t fid : all_fids()) {
        const double q = amips_q(m_mesh.oriented_tri_vids(fid));
        m_worst = std::max(m_worst, q);
        m_n_bad += q > m_mesh.m_params.stop_energy;
    }
    m_sr_what = "not read";
    if (m_n_bad > 0) {
        m_sr_what = "cooldown";
        if (m_sr_cooldown > 0) {
            --m_sr_cooldown;
        } else if (m_sr_prev > 0. && m_mesh.optimization_stalled(m_sr_prev, m_worst)) {
            for (const Tuple& f : m_mesh.get_faces())
                m_mesh.m_face_attribute[f.fid(m_mesh)].m_quality = m_mesh.get_quality(f);
            const size_t r = m_mesh.refine_sizing_around_worst(m_worst);
            m_sr_cooldown = m_mesh.m_params.stuck_refine_cooldown;
            m_sr_what = fmt::format(
                "worst stalled (before {:.4g}): sizing lowered at {} vertices, {} "
                "longest edges queued for the next R3a",
                m_sr_prev,
                r,
                m_mesh.m_force_split_edges.size());
        } else {
            m_sr_what = m_sr_prev > 0. ? "not stalled" : "no earlier value";
        }
        m_sr_prev = m_worst;
    }
    {
        const double t0 = elapsed();
        const ExitFront x = exit_front();
        m_g_ok = x.e_fail == 0 && x.v_fail == 0;
        logger().info(
            "\t[grow] round {} exit check, front (settle_mark \"{}\"): edges {} "
            "failing "
            "{}, vertices {} failing {}, of them beyond {}; {:.3f} s",
            m_round,
            m_mark,
            x.edges,
            x.e_fail,
            x.verts,
            x.v_fail,
            x.v_beyond,
            elapsed() - t0);
        logger().info(
            "\t[grow] round {} exit check, front vertices on the boundary of the "
            "domain {}: failing {}, exempt (inside, no gap cut due) {}, of them with "
            "every triangle at them in O {}",
            m_round,
            x.dom,
            x.dom_fail,
            x.dom_exempt,
            x.dom_full);
        // Log only: every front vertex that fails the front part of the exit test,
        // one line per clause, each vertex with its id and position (double).
        for (const bool by_beyond : {true, false}) {
            const std::vector<size_t>& vs = by_beyond ? x.beyond_vs : x.due;
            std::string list;
            for (const size_t v : vs)
                list += fmt::format(
                    " [v{} at {:.17g} {:.17g}]",
                    v,
                    m_mesh.m_vertex_attribute[v].m_posf[0],
                    m_mesh.m_vertex_attribute[v].m_posf[1]);
            logger().info(
                "\t[grow] round {} exit check, front vertices that fail, clause \"{}\" "
                "{}:{}",
                m_round,
                by_beyond ? "beyond" : "a gap cut is due",
                vs.size(),
                list);
        }
    }
    // The exit test, read here only (Uday 12-25). Clause 1: every front vertex v
    // (exit_front()'s set) is on the level set (|f - delta| <= tau, vf(v).side, exact),
    // or no gap cut is due at it (breaks_c(v): the pre-condition of the offset growth
    // operation fails at v).
    // Clause 2: no cell above stop_energy, read on the same state (n_bad, above).
    // Both pass: the run stops here, this state is the output, no remeshing follows.
    // Otherwise the remeshing and the next round; nothing is tested after the
    // remeshing; the round cap stays. Log, complete lists: the front vertices that fail
    // clause 1, and those not on the level set that pass as the pre-condition fails.
    m_eag_stop = false;
    std::string l_fail, l_pre;
    size_t n_fail = 0, n_pre = 0;
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (!on_front(v)) continue;
        const auto sd = vf(v).side;
        if (sd == grow_exact::Side::OnLevelSet || held_i(v)) continue;
        const std::string item = fmt::format(
            " [v{} at {:.17g} {:.17g}: {}]",
            v,
            m_mesh.m_vertex_attribute[v].m_posf[0],
            m_mesh.m_vertex_attribute[v].m_posf[1],
            sd == grow_exact::Side::Inside ? "inside" : "beyond");
        if (!breaks_c(v)) {
            ++n_pre;
            l_pre += item;
        } else {
            ++n_fail;
            l_fail += item;
        }
    }
    m_eag_stop = n_fail == 0 && m_n_bad == 0;
    logger().info(
        "\t[grow] round {} exit test after Growth, clause 1, front vertices that "
        "fail "
        "({}) {}:{}",
        m_round,
        "not on the level set, a gap cut is due",
        n_fail,
        l_fail);
    logger().info(
        "\t[grow] round {} exit test after Growth, clause 1, front vertices not on "
        "the "
        "level set that pass ({}) {}:{}",
        m_round,
        "no gap cut is due",
        n_pre,
        l_pre);
    logger().info(
        "\t[grow] round {} exit test after Growth, clause 2 (no cell above "
        "stop_energy "
        "{}): {} (cells above {}); exit {}",
        m_round,
        m_mesh.m_params.stop_energy,
        m_n_bad == 0 ? "pass" : "fail",
        m_n_bad,
        m_eag_stop ? "yes" : "no");
}

void Growth2d::refine_sizing()
{
    m_un_t.clear(), m_un_c.clear();
    const double s_floor = std::max(
        m_mesh.m_offset_params.min_sizing_scalar,
        m_l_term / std::max(m_mesh.m_params.l, 1e-300));
    std::vector<std::vector<size_t>> past; // the triangles at each front edge past max_tol
    for (const auto& [a, b] : all_edges())
        if (front_edge(a, b) && cr_test(ekey(a, b)).rule > 1)
            past.push_back(m_mesh.get_incident_fids_for_edge(a, b));
    size_t n_past = past.size(), n_floor = 0;
    for (const Tuple& vt : m_mesh.get_vertices()) { // and at each front vertex off the level set
        const size_t v = vt.vid(m_mesh);
        if (!on_front(v) || vf(v).side == grow_exact::Side::OnLevelSet || held_i(v)) continue;
        if (unreachable(v) && !breaks_c(v)) continue;
        const std::vector<size_t> fs = m_mesh.get_one_ring_fids_for_vertex(v);
        if (std::any_of(fs.begin(), fs.end(), [&](const size_t f) { return !inO_f(f); }))
            past.push_back(fs);
    }
    if (!m_redo_vs.empty()) { // only at the vertices the pass from I left
        past.clear(), n_past = 0;
        for (const size_t v : m_redo_vs) past.push_back(m_mesh.get_one_ring_fids_for_vertex(v));
    }
    const size_t n_left = past.size() - n_past;
    std::set<size_t> lower;
    for (const auto& fs : past) {
        bool can = false;
        for (const size_t f : fs)
            for (const size_t v : m_mesh.oriented_tri_vids(f))
                if (m_mesh.m_vertex_attribute[v].m_sizing_scalar > s_floor)
                    can = true, lower.insert(v);
        n_floor += !can;
    }
    double s_min = 1;
    for (const size_t v : lower) {
        double& sc = m_mesh.m_vertex_attribute[v].m_sizing_scalar;
        sc = std::max(0.5 * sc, s_floor);
        s_min = std::min(s_min, sc);
    }
    // gradation_smooth_sizing() without its stop at 1
    std::deque<size_t> q(lower.begin(), lower.end());
    while (!q.empty()) {
        const double cap = m_mesh.m_offset_params.sizing_gradation *
                           m_mesh.m_vertex_attribute[q.front()].m_sizing_scalar;
        for (const size_t w : link(q.front()))
            if (double& sw = m_mesh.m_vertex_attribute[w].m_sizing_scalar; sw > cap)
                sw = cap, q.push_back(w);
        q.pop_front();
    }

    if (past.size() > n_floor) m_eag_stop = false;
    if (!m_redo_vs.empty()) m_eag_stop = false;
    logger().info(
        "\t[grow] round {} KEEP_SIZE: front edges and triangles past max_tol {}, "
        "front vertices off the level set {}, at the floor {}; sizing halved at {} "
        "vertices, smallest target length {:.4g} tau; exit {}",
        m_round,
        n_past,
        n_left,
        n_floor,
        lower.size(),
        s_min * m_mesh.m_params.l / m_tol,
        m_eag_stop ? "yes" : "no");
}

} // namespace wmtk::components::topological_offset
