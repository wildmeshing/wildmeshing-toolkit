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

bool Growth3d::open_cell(const size_t t)
{
    if (inO_t(t)) return false;
    for (const size_t v : m_mesh.oriented_tet_vids(t))
        if (vf(v).side == grow_exact::Side::Beyond) return false;
    return true;
}

// a tet that is not in O, and is forbidden by its tags or has a face that is
bool Growth3d::forbidden_in_gap(const size_t t)
{
    if (inO_t(t)) return false;
    if (!allowed_tet(t)) return true;
    const T4 q = sorted_tet(t);
    if (m_has_w && std::any_of(q.begin(), q.end(), [this](const size_t v) { return beyond(v); }))
        return false; // the front has W's level set to reach there
    for (const F3& f : faces_of(q))
        if (!allowed_face(f)) return true;
    for (const E2& e : edges_of_tet(q))
        if (!allowed_edge(e[0], e[1])) return true;
    return std::any_of(q.begin(), q.end(), [&](const size_t v) { return !allowed_vertex(v); });
}

// The gap at the open tet t0, the open tets joined through simplices not in O: 0 claiming all of
// it keeps O's topology, 1 it does not, 2 it has a tet of forbidden_in_gap(). It keeps the
// topology iff the homology of its closure relative to O is 0. Why not V - E + F - T: it is 0
// too where two classes cancel, and those vertices were refined every round (418 s against 135).
char Growth3d::gap_kind(const size_t t0)
{
    if (const auto it = m_gap_memo.find(t0); it != m_gap_memo.end()) return it->second;
    std::vector<size_t> q{t0};
    std::set<size_t> T{t0};
    std::map<size_t, size_t> nv;
    std::map<E2, size_t> ne;
    std::map<F3, size_t> nf;
    const auto add = [&](const std::vector<size_t>& ts) {
        for (const size_t t : ts)
            if (!T.count(t) && open_cell(t)) T.insert(t), q.push_back(t);
    };
    char g = 0;
    for (size_t i = 0; i < q.size() && g != 2; ++i) { // joined through a simplex not in O
        const auto it = m_gap_memo.find(q[i]);
        if ((it != m_gap_memo.end() && it->second == 2) || forbidden_in_gap(q[i])) g = 2;
        const T4 x = sorted_tet(q[i]);
        for (const size_t w : x)
            if (!inO_v(w) && nv.emplace(w, nv.size()).second) add(tids_at(w));
        for (const E2& e : edges_of_tet(x))
            if (!inO_e(e[0], e[1]) && ne.emplace(e, ne.size()).second)
                add(tids_at_edge(e[0], e[1]));
        for (const F3& f : faces_of(x))
            if (!inO_f(f) && nf.emplace(f, nf.size()).second) add(tids_at_face(f));
    }
    if (g == 0) {
        std::array<std::vector<std::vector<size_t>>, 4> x;
        x[0].resize(nv.size()), x[1].resize(ne.size()), x[2].resize(nf.size());
        const auto put = [](std::vector<size_t>& c, const auto& m, const auto& k) {
            if (const auto it = m.find(k); it != m.end()) c.push_back(it->second);
        };
        for (const auto& [e, i] : ne)
            for (const size_t w : e) put(x[1][i], nv, w);
        for (const auto& [f, i] : nf)
            for (const E2& e : edges_of_face(f)) put(x[2][i], ne, e);
        for (const size_t t : q) {
            x[3].emplace_back();
            for (const F3& f : faces_of(sorted_tet(t))) put(x[3].back(), nf, f);
        }
        if (!grow_exact::acyclic(x)) g = 1;
    }
    for (const size_t t : T) m_gap_memo[t] = g;
    return g;
}

bool Growth3d::unreachable(const size_t v)
{
    bool any = false;
    for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
        any = any || (open_cell(t) && gap_kind(t) != 0);
    if (!any) return false;
    // An edge of those cells with a point beyond the level set: the mesh is too coarse there to
    // show it. Why: prism in, v510 at 0.96 delta, counted as unreachable without this line; the
    // finer mesh of round 3 gets it to the level set.
    for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
        if (open_cell(t) && !forbidden_in_gap(t))
            for (const E2& e : edges_of_tet(sorted_tet(t)))
                if (grow_exact::edge_reaches(m_I0, vf(e[0]).p, vf(e[1]).p, m_cp.delta + m_cp.tau))
                    return false;
    return true;
}

bool Growth3d::breaks_c(const size_t v)
{
    std::vector<size_t> none;
    return on_front(v) && take(v, TAKE_CHECK, none);
}

// The exit test, on the state after Growth: no tet has an AMIPS above stop_energy, and every front
// vertex is on the level set or has no gap cut due. Where the worst AMIPS has stalled, the sizing
// is lowered around it (the engine's stall refinement). refine_sizing() can still say no.
void Growth3d::exit_test()
{
    m_exit = false;
    if (m_stopped) return;
    size_t n_bad = 0;
    double worst = 0;
    for (const size_t tid : all_tids()) {
        const double q = std::cbrt(m_mesh.get_quality(m_mesh.oriented_tet_vids(tid)));
        worst = std::max(worst, q);
        n_bad += q > m_mesh.m_params.stop_energy;
    }
    if (n_bad > 0) {
        if (m_stall_cooldown > 0) {
            --m_stall_cooldown;
        } else if (m_stall_worst > 0. && m_mesh.optimization_stalled(m_stall_worst, worst)) {
            for (const size_t tid : all_tids())
                m_mesh.m_tet_attribute[tid].m_quality =
                    m_mesh.get_quality(m_mesh.oriented_tet_vids(tid));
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

Growth3d::FrontCounts Growth3d::refine_sizing()
{
    m_gap_memo.clear();
    const double s_floor = std::max(
        m_mesh.m_offset_params.min_sizing_scalar,
        m_l_term / std::max(m_mesh.m_params.l, 1e-300));
    std::set<E2> fe;
    std::set<F3> ff;
    for (const Tuple& vt : m_mesh.get_vertices())
        for (const F3& f : front_faces_at(vt.vid(m_mesh))) {
            ff.insert(f);
            for (const E2& e : edges_of_face(f)) fe.insert(e);
        }
    std::vector<std::vector<size_t>> past; // the tets at each front edge and triangle past max_tol
    for (const E2& e : fe)
        if (edge_cut(e, true) || edge_cut(e, false)) past.push_back(tids_at_edge(e[0], e[1]));
    for (const F3& f : ff)
        if (triangle_rule(f).rule > 1) past.push_back(tids_at_face(f));
    FrontCounts n;
    n.past = past.size();
    for (const Tuple& vt : m_mesh.get_vertices()) { // and at each front vertex off the level set
        const size_t v = vt.vid(m_mesh);
        if (!on_front(v)) continue;
        ++n.vertices;
        if (vf(v).side == grow_exact::Side::OnLevelSet || fixed_input_vertex(v)) continue;
        if (unreachable(v) && !breaks_c(v)) continue;
        const std::vector<size_t> ts = tids_at(v);
        if (std::any_of(ts.begin(), ts.end(), [&](const size_t t) { return !inO_t(t); }))
            past.push_back(ts);
    }
    n.off = past.size() - n.past;
    if (!m_redo_vs.empty()) { // only at the vertices the pass from I left
        past.clear();
        for (const size_t v : m_redo_vs) past.push_back(tids_at(v));
    }
    size_t n_floor = 0;
    std::set<size_t> lower;
    for (const auto& ts : past) {
        bool can = false;
        for (const size_t t : ts)
            for (const size_t v : m_mesh.oriented_tet_vids(t))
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
        for (const size_t w : m_mesh.get_one_ring_vids_for_vertex(q.front()))
            if (double& sw = m_mesh.m_vertex_attribute[w].m_sizing_scalar; sw > cap)
                sw = cap, q.push_back(w);
        q.pop_front();
    }

    if (past.size() > n_floor || !m_redo_vs.empty()) m_exit = false;
    return n;
}

} // namespace wmtk::components::topological_offset
