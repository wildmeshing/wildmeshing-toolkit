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

bool Growth3d::un_open(const size_t t)
{
    if (inO_t(t)) return false;
    for (const size_t v : m_mesh.oriented_tet_vids(t))
        if (vf(v).side == grow_exact::Side::Beyond) return false;
    return true;
}

// a tet that is not in O, and is forbidden by its tags or has a face that is
bool Growth3d::un_forb(const size_t t)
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

// The gap at the open tet t0, the open tets joined through simplices not in O: 0 to claim all
// of it keeps O's topology, 1 it does not, 2 it has a tet of un_forb(). To claim it keeps the
// topology iff the homology of its closure relative to O is 0: parts of O that face each other,
// two components or one, give a class. 2D's count decides the same. Why not the count
// V - E + F - T in 3D: it is 0 too where two classes cancel, and the vertices there were tried
// and refined in every round (v05_input1 in, max_tol 20 tau: 418 s, with the homology 135 s).
char Growth3d::un_gap(const size_t t0)
{
    if (const auto it = m_un_t.find(t0); it != m_un_t.end()) return it->second;
    std::vector<size_t> q{t0};
    std::set<size_t> T{t0};
    std::map<size_t, size_t> nv;
    std::map<E2, size_t> ne;
    std::map<F3, size_t> nf;
    const auto add = [&](const std::vector<size_t>& ts) {
        for (const size_t t : ts)
            if (!T.count(t) && un_open(t)) T.insert(t), q.push_back(t);
    };
    char g = 0;
    for (size_t i = 0; i < q.size() && g != 2; ++i) { // joined through a simplex not in O
        const auto it = m_un_t.find(q[i]);
        if ((it != m_un_t.end() && it->second == 2) || un_forb(q[i])) g = 2;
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
    for (const size_t t : T) m_un_t[t] = g;
    return g;
}

bool Growth3d::unreachable(const size_t v)
{
    bool any = false;
    for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
        any = any || (un_open(t) && un_gap(t) != 0);
    if (!any) return false;
    // An edge of those cells with a point beyond the level set: the mesh is too coarse there to
    // show it. Why: prism in, v510 at 0.96 delta, counted as unreachable without this line; the
    // finer mesh of round 3 gets it to the level set.
    for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
        if (un_open(t) && !un_forb(t))
            for (const E2& e : edges_of_tet(sorted_tet(t)))
                if (grow_exact::edge_reaches(m_I0, vf(e[0]).p, vf(e[1]).p, m_cp.delta + m_cp.tau))
                    return false;
    return true;
}

bool Growth3d::breaks_c(const size_t v)
{
    TakeStats none;
    std::vector<size_t> none_vs;
    return on_front(v) && take(v, none, TAKE_CHECK, none_vs);
}

// Front vertices where the pre-condition fails (the take's own test, TAKE_CHECK).
size_t Growth3d::front_breaking_C()
{
    size_t n = 0;
    for (const Tuple& t : m_mesh.get_vertices()) n += breaks_c(t.vid(m_mesh)) ? 1 : 0;
    return n;
}

// The envelopes' reach after R3: each tracked curve edge and tracked surface face, the wall
// left out, and whether the held collapse tests it: a curve edge with the engine's tags (its
// tube, tagged_edge_leaves_tube()); a surface face with the stored tracking (m_is_surface_fs,
// which the held collapse's after-check reads) and an envelope (surface_envelope_for_face()).
// As 2D's for its curves. The stored state is the engine's, set at load from the tags and
// carried by the operations, not the tracked features read here.
void Growth3d::envelope_reach(RemeshStats& rs)
{
    for (const E2& ab : all_edges()) {
        const int fe = feature_e(ab[0], ab[1]);
        if (m_tfs.dims[size_t(fe)] != 1) continue;
        bool on_wall = false;
        for (const F3& f : faces_at_edge(ab[0], ab[1])) on_wall = on_wall || wall_f(f);
        if (on_wall) continue;
        ++rs.env_edges;
        if (!m_mesh.m_track_feature_edges ||
            !m_mesh.m_feature_edge_attribute[eid_of(ab[0], ab[1])].is_tagged())
            ++rs.env_untested[fe];
    }
    for (const F3& f : all_faces()) {
        const int ff = feature_f(f);
        if (m_tfs.dims[size_t(ff)] != 2 || wall_f(f)) continue;
        ++rs.env_faces;
        const FaceAttributes& at = m_mesh.m_face_attribute[fid_of(f)];
        if (!at.m_is_surface_fs || !m_mesh.surface_envelope_for_face(f, at)) ++rs.env_untested[ff];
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
// due at it; a tested midpoint or centroid fails when f > delta + max_tol there. settle_mark
// "edge" tests the midpoints of the front edges, "face" the centroids of the front faces, those
// of the edges and faces of O on dOmega among them (the comment at I0). No excuse, no split, no
// change of the sizing.
Growth3d::ExitFront Growth3d::exit_front()
{
    ExitFront x;
    // f > delta + max_tol at the mean of the vertices of a front edge or face, exact.
    const auto past_max_tol = [&](const std::vector<size_t>& vs) {
        Vector3r m(Rational(0), Rational(0), Rational(0));
        for (const size_t v : vs) {
            const Vector3r p = m_mesh.m_vertex_attribute[v].pos();
            for (int i = 0; i < 3; ++i) m[i] = m[i] + p[i];
        }
        for (int i = 0; i < 3; ++i) m[i] = m[i] / Rational(double(vs.size()));
        return grow_exact::f_gt(m_I0.sq_dist(m), m_cp.delta + m_cp.max_tol);
    };
    const auto front_at = [&](const std::vector<size_t>& ts) {
        for (const size_t t : ts)
            if (!inO_t(t)) return true;
        return false;
    };
    for (const E2& e : (m_settle_level == 1 ? all_edges() : std::vector<E2>{})) {
        if (!inO_e(e[0], e[1])) continue;
        const std::vector<F3> fs = faces_at_edge(e[0], e[1]);
        if (!front_at(tids_at_edge(e[0], e[1])) &&
            std::none_of(fs.begin(), fs.end(), [this](const F3& f) { return wall_f(f); }))
            continue;
        ++x.edges;
        x.e_fail += past_max_tol({e[0], e[1]});
    }
    for (const F3& f : (m_settle_level == 2 ? all_faces() : std::vector<F3>{})) {
        if (!inO_f(f) || !(front_at(tids_at_face(f)) || wall_f(f))) continue;
        ++x.faces;
        x.f_fail += past_max_tol({f[0], f[1], f[2]});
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
        x.dom_full += !front_at(tids_at(v));
    }
    return x;
}

// The exit test's part after the Growth phase: G, and the quality there (log only,
// and the stall refinement's input).
void Growth3d::exit_test()
{
    m_g_ok = false; // G: the conditions on Growth's work passed
    m_n_bad = 0;
    m_worst = 0;
    m_sr_what = "not read";
    m_tl_grow = elapsed() - m_t_round;
    { // Log only: this round's cut rules (the comment at CuStats)
        logger().info(
            "\t[grow] CUTS1 round {}: tau {:.6g}, tau' {:.6g}, max_tol {:.6g}; cuts of "
            "edges root {}, rise {}, dip {}, of triangles rise {}, dip {}, of the "
            "triangles tracked {}, on the bounding box {}; most passes of a take {}",
            m_round,
            m_tol,
            m_mesh.m_offset_params.t_ops_grow_tau_prime,
            m_mesh.m_offset_params.t_ops_grow_max_tol,
            m_cus.split[1],
            m_cus.split[2],
            m_cus.split[3],
            m_cus.split[4],
            m_cus.split[5],
            m_cus.tracked,
            m_cus.box,
            m_cus.pass_max);
        m_cus = CuStats{};
    }
    exit_check();
    m_tl_exit = elapsed() - m_t_round - m_tl_grow;
    if (m_frames) m_mesh.write_debug_frame(fmt::format("r{}G_growth", m_round));
    // The exit test, read here only (Uday 12-25), as 2D's. Clause 1: every front vertex v
    // (exit_front()'s set) is on the level set (|f - delta| <= tau, vf(v).side, exact), or
    // no gap cut is due at it (breaks_c(v): the pre-condition of the offset growth
    // operation fails at v). Clause 2: no cell above stop_energy, read on the same state
    // (n_bad, exit_check()). Both pass: the run stops here, this state is the output, no
    // remeshing follows. Otherwise the remeshing and the next round; nothing is tested
    // after the remeshing; the round cap stays. Log, complete lists: the front vertices
    // that fail clause 1, and those not on the level set that pass.
    m_eag_stop = false;
    if (!m_stopped) {
        std::string l_fail, l_pre;
        size_t n_fail = 0, n_pre = 0;
        for (const Tuple& t : m_mesh.get_vertices()) {
            const size_t v = t.vid(m_mesh);
            if (!on_front(v)) continue;
            const auto sd = vf(v).side;
            if (sd == grow_exact::Side::OnLevelSet || held_i(v)) continue;
            const std::string item = fmt::format(
                " [v{} at {:.17g} {:.17g} {:.17g}: {}]",
                v,
                m_mesh.m_vertex_attribute[v].m_posf[0],
                m_mesh.m_vertex_attribute[v].m_posf[1],
                m_mesh.m_vertex_attribute[v].m_posf[2],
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
            "\t[grow] round {} exit test after Growth, clause 1, front vertices that fail "
            "({}) {}:{}",
            m_round,
            "not on the level set, a gap cut is due",
            n_fail,
            l_fail);
        logger().info(
            "\t[grow] round {} exit test after Growth, clause 1, front vertices not on the "
            "level set that pass ({}) {}:{}",
            m_round,
            "no gap cut is due",
            n_pre,
            l_pre);
        logger().info(
            "\t[grow] round {} exit test after Growth, clause 2 (no cell above stop_energy "
            "{}): {} (cells above {}); exit {}",
            m_round,
            m_mesh.m_params.stop_energy,
            m_n_bad == 0 ? "pass" : "fail",
            m_n_bad,
            m_eag_stop ? "yes" : "no");
    }
}

void Growth3d::exit_check()
{
    if (m_stopped) return;
    for (const size_t tid : all_tids()) {
        const double q = std::cbrt(m_mesh.get_quality(m_mesh.oriented_tet_vids(tid)));
        m_worst = std::max(m_worst, q);
        m_n_bad += q > m_mesh.m_params.stop_energy;
    }
    if (m_n_bad > 0) {
        m_sr_what = "cooldown";
        if (m_sr_cooldown > 0) {
            --m_sr_cooldown;
        } else if (m_sr_prev > 0. && m_mesh.optimization_stalled(m_sr_prev, m_worst)) {
            for (const size_t tid : all_tids())
                m_mesh.m_tet_attribute[tid].m_quality =
                    m_mesh.get_quality(m_mesh.oriented_tet_vids(tid));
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
        m_g_ok = x.e_fail == 0 && x.f_fail == 0 && x.v_fail == 0;
        logger().info(
            "\t[grow] round {} exit check, front (settle_mark \"{}\"): edges {} "
            "failing "
            "{}, faces {} failing {}, vertices {} failing {}, of them beyond {}; "
            "{:.3f} "
            "s",
            m_round,
            m_mark,
            x.edges,
            x.e_fail,
            x.faces,
            x.f_fail,
            x.verts,
            x.v_fail,
            x.v_beyond,
            elapsed() - t0);
        logger().info(
            "\t[grow] round {} exit check, front vertices on the boundary of the "
            "domain {}: failing {}, exempt (inside, no gap cut due) {}, of them with "
            "every tet at them in O {}",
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
                    " [v{} at {:.17g} {:.17g} {:.17g}]",
                    v,
                    m_mesh.m_vertex_attribute[v].m_posf[0],
                    m_mesh.m_vertex_attribute[v].m_posf[1],
                    m_mesh.m_vertex_attribute[v].m_posf[2]);
            logger().info(
                "\t[grow] round {} exit check, front vertices that fail, clause \"{}\" "
                "{}:{}",
                m_round,
                by_beyond ? "beyond" : "a gap cut is due",
                vs.size(),
                list);
        }
    }
}

void Growth3d::refine_sizing()
{
    m_un_t.clear();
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
        if (cu_edge(e, true) || cu_edge(e, false)) past.push_back(tids_at_edge(e[0], e[1]));
    for (const F3& f : ff)
        if (cu_tri(f).rule > 1) past.push_back(tids_at_face(f));
    size_t n_past = past.size(), n_floor = 0;
    for (const Tuple& vt : m_mesh.get_vertices()) { // and at each front vertex off the level set
        const size_t v = vt.vid(m_mesh);
        if (!on_front(v) || vf(v).side == grow_exact::Side::OnLevelSet || held_i(v)) continue;
        if (unreachable(v) && !breaks_c(v)) continue;
        const std::vector<size_t> ts = tids_at(v);
        if (std::any_of(ts.begin(), ts.end(), [&](const size_t t) { return !inO_t(t); }))
            past.push_back(ts);
    }
    if (!m_redo_vs.empty()) { // only at the vertices the pass from I left
        past.clear(), n_past = 0;
        for (const size_t v : m_redo_vs) past.push_back(tids_at(v));
    }
    const size_t n_left = past.size() - n_past;
    std::set<size_t> lower;
    for (const auto& ts : past) {
        bool can = false;
        for (const size_t t : ts)
            for (const size_t v : m_mesh.oriented_tet_vids(t))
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
        for (const size_t w : m_mesh.get_one_ring_vids_for_vertex(q.front()))
            if (double& sw = m_mesh.m_vertex_attribute[w].m_sizing_scalar; sw > cap)
                sw = cap, q.push_back(w);
        q.pop_front();
    }

    if (past.size() > n_floor) m_eag_stop = false;
    if (!m_redo_vs.empty()) m_eag_stop = false;
    logger().info(
        "\t[grow] round {} KEEP_SIZE: front edges and triangles past max_tol {}, front "
        "vertices off the level set {}, at the floor {}; sizing halved at {} vertices, "
        "smallest target length {:.4g} tau; exit {}",
        m_round,
        n_past,
        n_left,
        n_floor,
        lower.size(),
        s_min * m_mesh.m_params.l / m_tol,
        m_eag_stop ? "yes" : "no");
}

} // namespace wmtk::components::topological_offset
