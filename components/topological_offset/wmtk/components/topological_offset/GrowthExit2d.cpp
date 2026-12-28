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

bool Growth2d::open_cell(const size_t f)
{
    if (inO_f(f)) return false;
    for (const size_t v : m_mesh.oriented_tri_vids(f))
        if (vf(v).side == grow_exact::Side::Beyond) return false;
    return true;
}

unsigned long Growth2d::component(const size_t v0)
{
    if (const auto it = m_component_memo.find(v0); it != m_component_memo.end()) return it->second;
    std::vector<size_t> q{v0};
    std::unordered_set<size_t> seen{v0};
    size_t c = v0;
    for (size_t i = 0; i < q.size(); ++i) {
        if (const auto it = m_component_memo.find(q[i]); it != m_component_memo.end()) {
            c = it->second;
            break;
        }
        for (const size_t w : link(q[i]))
            if (!seen.count(w) && inO_e(q[i], w)) seen.insert(w), q.push_back(w);
    }
    for (const size_t v : q) m_component_memo.emplace(v, c);
    return c;
}

// a triangle that is not in O, and is forbidden by its tags or has a face that is
bool Growth2d::forbidden_in_gap(const size_t f)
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

// The gap at the open triangle f0: 0 nothing, 1 it touches two components of O, or V - E + F of
// its simplices off O is not 0 (claiming it whole changes O's topology, exact in 2D for a gap at
// one component), 2 it has a triangle of forbidden_in_gap(). Why: where two arms were nearer
// than 2 delta, the pass from I was undone in all 12 tries.
char Growth2d::gap_kind(const size_t f0)
{
    if (const auto it = m_gap_memo.find(f0); it != m_gap_memo.end()) return it->second;
    std::vector<size_t> q{f0};
    std::set<size_t> T{f0}, nv, comps;
    std::set<std::array<size_t, 2>> ne;
    const auto add = [&](const std::vector<size_t>& fs) {
        for (const size_t f : fs)
            if (!T.count(f) && open_cell(f)) T.insert(f), q.push_back(f);
    };
    char g = 0;
    for (size_t i = 0; i < q.size() && g != 2; ++i) { // joined through a simplex not in O
        const auto it = m_gap_memo.find(q[i]);
        if ((it != m_gap_memo.end() && it->second == 2) || forbidden_in_gap(q[i])) g = 2;
        const auto x = m_mesh.oriented_tri_vids(q[i]);
        for (size_t j = 0; j < 3; ++j) {
            if (inO_v(x[j]))
                comps.insert(component(x[j]));
            else if (nv.insert(x[j]).second)
                add(m_mesh.get_one_ring_fids_for_vertex(x[j]));
            if (const auto e = ekey(x[j], x[(j + 1) % 3]);
                !inO_e(e[0], e[1]) && ne.insert(e).second)
                add(m_mesh.get_incident_fids_for_edge(e[0], e[1]));
        }
    }
    if (g == 0 && (comps.size() > 1 || nv.size() + T.size() != ne.size())) g = 1;
    for (const size_t f : T) m_gap_memo[f] = g;
    return g;
}

bool Growth2d::unreachable(const size_t v)
{
    bool any = false;
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v))
        any = any || (open_cell(f) && gap_kind(f) != 0);
    if (!any) return false;
    for (const size_t f : m_mesh.get_one_ring_fids_for_vertex(v)) {
        if (!open_cell(f) || forbidden_in_gap(f)) continue;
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

// The envelopes' reach after the remeshing: each tracked curve edge, the wall left out, and
// whether the engine's collapse test reads it (TriOptimizerMesh::collapse_cache_edges(): stored
// tracking, both ends on the stored surface, and a tube from surface_envelope_for_edge()). The
// stored state is the engine's, set at load and carried by its operations.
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

// The exit test's front clauses, for the log (G): every front vertex is within tau of the level
// set, or inside with no gap cut due (a breaking simplex of St(v) not smaller than l,
// breaks_c()); no tested point has f > delta + max_tol (settle_mark "edge": the midpoints of the
// front edges, those on dOmega among them).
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
        const bool out = beyond(v) && !fixed_input_vertex(v);
        const bool fails = out || (!fixed_input_vertex(v) && breaks_c(v));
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
    m_stall_note = "not read";
    if (m_n_bad > 0) {
        m_stall_note = "cooldown";
        if (m_stall_cooldown > 0) {
            --m_stall_cooldown;
        } else if (m_stall_worst > 0. && m_mesh.optimization_stalled(m_stall_worst, m_worst)) {
            for (const Tuple& f : m_mesh.get_faces())
                m_mesh.m_face_attribute[f.fid(m_mesh)].m_quality = m_mesh.get_quality(f);
            const size_t r = m_mesh.refine_sizing_around_worst(m_worst);
            m_stall_cooldown = m_mesh.m_params.stuck_refine_cooldown;
            m_stall_note = fmt::format(
                "worst stalled (before {:.4g}): sizing lowered at {} vertices, {} "
                "longest edges queued for the next R3a",
                m_stall_worst,
                r,
                m_mesh.m_force_split_edges.size());
        } else {
            m_stall_note = m_stall_worst > 0. ? "not stalled" : "no earlier value";
        }
        m_stall_worst = m_worst;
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
    // The exit test, read here only. Clause 1: every front vertex v is on the level set or no gap
    // cut is due at it (breaks_c(v)). Clause 2: no cell above stop_energy, on the same state
    // (n_bad). If both pass (and refine_sizing() agrees), the run stops and this state is the
    // output, with no remeshing. The log lists the front vertices that fail clause 1, and those off
    // the level set that pass.
    m_eag_stop = false;
    std::string l_fail, l_pre;
    size_t n_fail = 0, n_pre = 0;
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (!on_front(v)) continue;
        const auto sd = vf(v).side;
        if (sd == grow_exact::Side::OnLevelSet || fixed_input_vertex(v)) continue;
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
    m_gap_memo.clear(), m_component_memo.clear();
    const double s_floor = std::max(
        m_mesh.m_offset_params.min_sizing_scalar,
        m_l_term / std::max(m_mesh.m_params.l, 1e-300));
    std::vector<std::vector<size_t>> past; // the triangles at each front edge past max_tol
    for (const auto& [a, b] : all_edges())
        if (front_edge(a, b) && edge_rule(ekey(a, b)).rule > 1)
            past.push_back(m_mesh.get_incident_fids_for_edge(a, b));
    size_t n_past = past.size(), n_floor = 0;
    for (const Tuple& vt : m_mesh.get_vertices()) { // and at each front vertex off the level set
        const size_t v = vt.vid(m_mesh);
        if (!on_front(v) || vf(v).side == grow_exact::Side::OnLevelSet || fixed_input_vertex(v))
            continue;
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
