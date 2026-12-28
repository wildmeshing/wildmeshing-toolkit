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
    std::vector<size_t> none;
    return on_front(v) && take(v, TAKE_CHECK, none);
}

// The exit test, on the state after Growth: no triangle has an AMIPS above stop_energy, and every
// front vertex is on the level set or has no gap cut due. Where the worst AMIPS has stalled, the
// sizing is lowered around it (the engine's stall refinement). refine_sizing() can still say no.
void Growth2d::exit_test()
{
    m_exit = false;
    if (m_stopped) return;
    size_t n_bad = 0;
    double worst = 0;
    for (const size_t fid : all_fids()) {
        const double q = m_mesh.get_quality(m_mesh.oriented_tri_vids(fid));
        worst = std::max(worst, q);
        n_bad += q > m_mesh.m_params.stop_energy;
    }
    if (n_bad > 0) {
        if (m_stall_cooldown > 0) {
            --m_stall_cooldown;
        } else if (m_stall_worst > 0. && m_mesh.optimization_stalled(m_stall_worst, worst)) {
            refresh_quality();
            m_mesh.refine_sizing_around_worst(worst);
            m_stall_cooldown = m_mesh.m_params.stuck_refine_cooldown;
        }
        m_stall_worst = worst;
        return;
    }
    m_exit = true;
    for (const Tuple& t : m_mesh.get_vertices()) {
        const size_t v = t.vid(m_mesh);
        if (vf(v).side != grow_exact::Side::OnLevelSet && !fixed_input_vertex(v) && breaks_c(v))
            m_exit = false;
    }
}

Growth2d::FrontCounts Growth2d::refine_sizing()
{
    m_gap_memo.clear(), m_component_memo.clear();
    const double s_floor = std::max(
        m_mesh.m_offset_params.min_sizing_scalar,
        m_l_term / std::max(m_mesh.m_params.l, 1e-300));
    std::vector<std::vector<size_t>> past; // the triangles at each front edge past max_tol
    for (const auto& [a, b] : all_edges())
        if (front_edge(a, b) && edge_rule(ekey(a, b)).rule > 1)
            past.push_back(m_mesh.get_incident_fids_for_edge(a, b));
    FrontCounts n;
    n.past = past.size();
    for (const Tuple& vt : m_mesh.get_vertices()) { // and at each front vertex off the level set
        const size_t v = vt.vid(m_mesh);
        if (!on_front(v)) continue;
        ++n.vertices;
        if (vf(v).side == grow_exact::Side::OnLevelSet || fixed_input_vertex(v)) continue;
        if (unreachable(v) && !breaks_c(v)) continue;
        const std::vector<size_t> fs = m_mesh.get_one_ring_fids_for_vertex(v);
        if (std::any_of(fs.begin(), fs.end(), [&](const size_t f) { return !inO_f(f); }))
            past.push_back(fs);
    }
    n.off = past.size() - n.past;
    if (!m_redo_vs.empty()) { // only at the vertices the pass from I left
        past.clear();
        for (const size_t v : m_redo_vs) past.push_back(m_mesh.get_one_ring_fids_for_vertex(v));
    }
    size_t n_floor = 0;
    std::set<size_t> lower;
    for (const auto& fs : past) {
        bool can = false;
        for (const size_t f : fs)
            for (const size_t v : m_mesh.oriented_tri_vids(f))
                if (m_mesh.m_vertex_attribute[v].m_sizing_scalar > s_floor)
                    can = true, lower.insert(v);
        n_floor += !can;
    }
    for (const size_t v : lower) {
        double& sc = m_mesh.m_vertex_attribute[v].m_sizing_scalar;
        sc = std::max(0.5 * sc, s_floor);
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

    if (past.size() > n_floor || !m_redo_vs.empty()) m_exit = false;
    return n;
}

} // namespace wmtk::components::topological_offset
