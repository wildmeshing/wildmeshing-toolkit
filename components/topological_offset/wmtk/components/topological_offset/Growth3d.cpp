// The growth loop on tet meshes: the set-up, the rounds, the pass from I, the trials, the max_tol
// cuts, the exit test and the sizing. The 2D twin is Growth2d.cpp.
#include "Growth3d.hpp"

#include <igl/Timer.h>
#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
// A way round `private`: trial_end() writes back two private members of wmtk::TetMesh, which only
// an explicit instantiation may name from outside.
auto connectivity_3d();
template <auto V, auto T>
struct Connectivity3d
{
    friend auto connectivity_3d() { return std::make_pair(V, T); }
};
template struct Connectivity3d<
    &wmtk::TetMesh::m_vertex_connectivity,
    &wmtk::TetMesh::m_tet_connectivity>;

constexpr double inf = std::numeric_limits<double>::infinity();
} // namespace

namespace wmtk::components::topological_offset {

Growth3d::Growth3d(TopoOffsetTetMesh& mesh)
    : m_mesh(mesh)
    , m_scaffold(mesh)
    , m_operation(mesh, m_scaffold)
    , m_l(mesh.m_offset_params.t_ops_growth_termination_len)
{
    m_scaffold.label_input();
    m_scaffold.add_input_envelope();
    m_scaffold.read_features();
}

void Growth3d::init_sizing()
{
    for (const E2& e : m_scaffold.all_edges()) {
        const double x = not_split_margin *
                         std::sqrt(
                             (m_scaffold.position(e[0]) - m_scaffold.position(e[1])).squaredNorm() /
                             m_mesh.m_params.splitting_l2);
        for (const size_t v : e) {
            double& s = m_mesh.m_vertex_attribute[v].m_sizing_scalar;
            s = std::max(s, x);
        }
    }
}

void Growth3d::run()
{
    const Parameters& params = m_mesh.m_offset_params;
    if (params.debug_output) write_frame(params.output_path + "_grow_mesh_start.vtu");
    m_scaffold.check_input();
    init_sizing();
    const std::vector<size_t> vs = m_scaffold.all_vids();
    logger().info(
        "\t[grow] start (3D): delta {:.6g}, tol {:.3g}, l {:.3g}, max_tol {:.3g}, front vertices "
        "{}",
        m_operation.delta(),
        m_operation.tau(),
        m_l,
        params.t_ops_grow_max_tol,
        std::count_if(vs.begin(), vs.end(), [&](const size_t v) {
            return m_scaffold.on_front(v);
        }));

    igl::Timer total, timer;
    total.start();
    for (m_round = 1; m_round <= params.max_rounds; ++m_round) {
        RoundLog log;
        const bool from_input = m_redo_first;
        timer.start();
        grow();
        log.t_grow = timer.getElapsedTimeInSec();
        if (from_input) log.first_pass = m_redo_first ? "undone, " + m_redo_why : "kept";
        timer.start();
        if (!m_stopped) {
            const bool passed = exit_test();
            log.done = !refine_sizing() && passed;
            log.front = m_front;
        }
        log.t_exit = timer.getElapsedTimeInSec();
        log.folds = log.folds_after = m_mesh.count_folds(nullptr, true).folds;
        if (params.debug_output) m_mesh.write_debug_frame(fmt::format("r{}_growth", m_round));
        // After an undone pass from I in any case: the pass needs a finer start, and O is I.
        const bool remeshes = params.remeshing_during_optim || !m_redo_vs.empty();
        if (!m_stopped && !log.done && remeshes) {
            timer.start();
            remesh();
            if (m_redo_vs.empty()) stall_test_remeshed();
            log.t_remesh = timer.getElapsedTimeInSec();
            if (params.debug_output)
                m_mesh.write_debug_frame(fmt::format("r{}_remeshing", m_round));
            log.folds_after = m_mesh.count_folds(nullptr, true).folds;
        }
        log_round(m_round, log, 3);
        m_mesh.m_converged = log.done;
        m_mesh.m_loop_turns = m_round;
        if (m_stopped || log.done || !remeshes) break;
    }
    if (!m_mesh.m_converged) places_off(); // the front as the last remeshing left it
    const FoldCounts left = folds_left();
    logger().log(
        m_mesh.m_converged && m_front.off == 0 ? spdlog::level::info : spdlog::level::warn,
        "\t[grow] run summary: {} after {} rounds; total {:.3f} s; {}",
        m_mesh.m_converged ? "converged"
        : m_stopped        ? "stopped"
                           : "not converged",
        std::min(m_round, params.max_rounds),
        total.getElapsedTimeInSec(),
        faults_left(m_front, left, m_operation.tau(), m_mesh.m_converged));
    if (params.debug_output) write_frame(params.output_path + "_grow_mesh_end.vtu");
    warn_of_faults(m_front, left, tag_output(), 3);
    m_mesh.warn_if_offset_reaches_domain_boundary();
    if (!m_mesh.m_converged && params.throw_on_nonconvergence)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow did not converge and throw_on_nonconvergence is set; see the "
            "warnings above");
    m_mesh.m_edge_split_mode = EdgeSplitMode::Midpoint;
    m_mesh.consolidate_mesh();
}

void Growth3d::grow()
{
    if (!m_redo_first) m_operation.forget_gone();
    m_taken.assign(m_mesh.vert_capacity(), Taken());
    m_scaffold.forget_changes();
    m_undone_cuts.clear();
    m_queue1_taken = 0;
    m_taken_too_many = false;
    m_redo_vs.clear();
    if (m_redo_first) m_operation.cut_before_pass();
    copy_all();
    if (m_redo_first) first_pass();
    // Not in round 1, also if it keeps the pass from I.
    if (m_redo_vs.empty() && m_round > 1) trials();
    max_tol_cuts();
}

void Growth3d::keep_star(const size_t s)
{
    m_star = m_scaffold.link(s);
    m_star.push_back(s);
    m_star_vcap = m_mesh.vert_capacity();
    if (m_trial.on) m_trial.changed.insert(m_star.begin(), m_star.end());
}

void Growth3d::after_operation(const bool relabelled)
{
    m_stopped = !positively_oriented();
    if (!relabelled && m_mesh.vert_capacity() == m_star_vcap) return;
    std::vector<size_t> vs = m_star;
    for (size_t v = m_star_vcap; v < m_mesh.vert_capacity(); ++v)
        if (m_scaffold.is_live(v)) vs.push_back(v);
    for (size_t i = 0, n = vs.size(); i < n; ++i) {
        const std::vector<size_t> ring = m_scaffold.link(vs[i]);
        vs.insert(vs.end(), ring.begin(), ring.end());
    }
    vector_unique(vs);
    for (const size_t v : vs)
        if (!taken(v).queued && m_scaffold.on_front(v)) queue1(v);
}

Growth3d::Taken& Growth3d::taken(const size_t v)
{
    if (v >= m_taken.size()) m_taken.resize(m_mesh.vert_capacity());
    return m_taken[v];
}

void Growth3d::queue1(const size_t v)
{
    if (!std::exchange(taken(v).queued, true)) m_queue1.insert(m_operation.key(v));
}

bool Growth3d::may_take(const size_t s)
{
    const GrowthOperation3d::VertexF& f = m_operation.f_at(s);
    const bool on_level_set = f.side == grow_exact::Side::OnLevelSet;
    const bool others =
        m_trial.on && s < m_trial.first_vertex && !m_trial.around.count(s); // not the trial's own
    if (others && (!m_trial.takes_all || on_level_set)) return false;
    if (f.contact) return true; // it grows as every vertex of I
    if (m_operation.fixed_input_vertex(s)) return false;
    if (!on_level_set) {
        if (m_trial.on && m_trial.takes_all && s < m_trial.first_vertex) m_trial.taken.insert(s);
        return true;
    }
    // The pass from I brings the front to the level set first: a vertex on it taken for a dip would
    // get gap cuts and no cut of its own, and the slits they make close only through folds.
    if (m_from_input) return false;
    for (const F3& f3 : m_scaffold.front_simplices({s}).second) {
        if (m_operation.triangle_cut(f3)) return true;
        for (const E2& e : m_scaffold.edges_of_face(f3))
            if ((e[0] == s || e[1] == s) && past_max_tol(m_operation.edge_rule(e))) return true;
    }
    return false;
}

// Two parts of the front nearer than l to each other: every tet between them touches both, so the
// pre-condition allows no vertex off the level set to claim it, and a gap cut asks for a tet of
// size l. Only where the two parts meet can O enter the gap, tet by tet, and there all four
// vertices of a tet may be on the level set, which asks for no claim. A vertex claims here as
// everywhere, only while the pre-condition holds in its whole star. In a tooth of a jaw model, at
// 10 tau, 267 front vertices up to 53 tau inside stayed at such a gap of 288 tets. Each claim keeps
// O's topology, so O can still fill what is left of the gap. After a claim only the vertices around
// it are asked again: asking all of them, two runs of a small model spent over 40 minutes in one
// round, 90 % of it here.
bool Growth3d::partial_takes(const size_t s)
{
    if (!m_scaffold.on_front(s) || m_operation.beyond(s) || !m_operation.off_level_set(s) ||
        !may_take(s))
        return false;
    std::map<size_t, std::vector<size_t>> at; // the tets of the gaps at s, by their vertices
    for (const size_t t : m_scaffold.tids_at(s)) {
        const std::vector<size_t>& seen = at[s];
        if (!open_cell(t) || std::find(seen.begin(), seen.end(), t) != seen.end()) continue;
        std::vector<size_t> gap;
        if (gap_kind(t, false, &gap) != GapKind::Fillable) continue;
        for (const size_t t2 : gap)
            for (const size_t v : m_scaffold.sorted_tet(t2)) at[v].push_back(t2);
    }
    Queue vs, next; // next: those around the claims
    for (const auto& [v, ts] : at) {
        m_queue3.erase(m_operation.key(v)); // it would find the gap as this leaves it
        if (m_scaffold.inO_v(v)) vs.insert(m_operation.key(v));
    }
    bool claimed = false;
    for (; !vs.empty(); vs = std::exchange(next, {}))
        for (const auto& [f2, v] : vs)
            for (const size_t t : at[v]) {
                if (m_stopped || m_scaffold.inO_t(t) || !m_scaffold.claimable(v, t) ||
                    gap_cut_due(v).n > 0)
                    continue;
                keep_star(v);
                const bool done = m_scaffold.relabel({t}, true);
                after_operation(done);
                if (!done) continue;
                claimed = true;
                for (const size_t w : m_scaffold.sorted_tet(t))
                    for (const size_t t2 : m_scaffold.tids_at(w))
                        for (const size_t x : m_scaffold.sorted_tet(t2))
                            if (at.count(x) && m_scaffold.inO_v(x)) next.insert(m_operation.key(x));
            }
    return claimed;
}

void Growth3d::empty_queue1()
{
    while (!m_queue1.empty() && !m_stopped) {
        if (!m_taken_too_many && ++m_queue1_taken > max_taken_per_vertex * m_mesh.vert_capacity()) {
            m_taken_too_many = true;
            logger().warn(
                "\t[grow] round {}: {} vertices taken from queue 1; the round takes no more",
                m_round,
                m_queue1_taken);
        }
        if (m_taken_too_many) {
            m_queue1.clear();
            m_queue2.clear();
            m_queue3.clear();
            return;
        }
        const size_t s = m_queue1.begin()->second;
        m_queue1.erase(m_queue1.begin());
        taken(s).queued = false;
        if (!m_scaffold.on_front(s) || !may_take(s)) continue;
        keep_star(s);
        const Taken last = taken(s);
        const bool same = last.at > 0 && last.at >= m_scaffold.star_changed(s);
        if (same && !last.due &&
            (!last.claims || std::all_of(m_star.begin(), m_star.end(), [&](const size_t v) {
                return last.at >= m_scaffold.tets_changed(v);
            })))
            continue; // it changes nothing again
        if (same ? last.due : gap_cut_due(s).n > 0) {
            taken(s).at = m_scaffold.changes();
            taken(s).due = true;
            m_queue2.insert(m_operation.key(s));
        } else {
            after_operation(operate(s));
            if (!m_operation.beyond(s) && m_operation.off_level_set(s))
                m_queue3.insert(m_operation.key(s));
        }
    }
}

// A vertex may be taken from queue 2 more than once: after a gap cut it goes to queue 1, and back
// while one is due there, so at most 1 + log2(longest edge at it / l) times.
void Growth3d::grow_front()
{
    empty_queue1();
    bool changed = true; // since m_gap_memo was read
    while (!m_stopped && (!m_queue2.empty() || !m_queue3.empty())) {
        if (m_queue2.empty()) {
            const size_t s = m_queue3.begin()->second;
            m_queue3.erase(m_queue3.begin());
            if (changed) m_gap_memo.clear();
            changed = partial_takes(s);
            if (changed) empty_queue1();
            continue;
        }
        changed = true;
        const size_t s = m_queue2.begin()->second;
        m_queue2.erase(m_queue2.begin());
        if (!m_scaffold.on_front(s) || !may_take(s)) continue;
        keep_star(s);
        const bool due = gap_cut(s) && gap_cut_due(s).n > 0; // another one
        after_operation(!due && operate(s));
        if (!due && m_scaffold.is_live(s) && !m_operation.beyond(s) && m_operation.off_level_set(s))
            m_queue3.insert(m_operation.key(s));
        empty_queue1();
    }
}

void Growth3d::first_pass()
{
    trial_begin(m_scaffold.all_tids(), inf);
    m_trial.on = false; // every front vertex may be taken
    std::vector<size_t> ahead; // the tets that O may claim
    for (const size_t t : m_scaffold.all_tids()) {
        const T4 q = m_mesh.oriented_tet_vids(t);
        if (m_scaffold.allowed_t(t) && std::any_of(q.begin(), q.end(), [&](const size_t v) {
                return m_operation.f_is_read(v) &&
                       m_operation.f_at(v).side == grow_exact::Side::Inside;
            }))
            ahead.push_back(t);
    }
    m_operation.read_ahead(ahead);
    for (const size_t v : m_scaffold.all_vids())
        if (m_scaffold.on_front(v)) queue1(v);
    m_from_input = true;
    grow_front();
    m_from_input = false;
    m_gap_memo.clear();
    std::vector<Vector3d> folds; // the midpoints of the fold edges it made
    if (!m_stopped) {
        const std::vector<size_t> vs = m_scaffold.all_vids();
        // A vertex that the pass made does not count: the undo removes it, and with it the place to
        // refine.
        for (const size_t v : vs)
            if (v < m_trial.first_vertex && m_operation.off_level_set(v) && !unreachable(v))
                m_redo_vs.push_back(v);
        for (const E2& e : reachable_folds(m_scaffold.front_simplices(vs).first))
            if (!m_folds_before.count(e))
                folds.push_back(0.5 * (m_scaffold.position(e[0]) + m_scaffold.position(e[1])));
    }
    m_redo_why =
        fmt::format("{} vertices off the level set, {} folds", m_redo_vs.size(), folds.size());
    const bool ok = m_redo_vs.empty() && folds.empty();
    if (ok || m_redo_n >= max_undone_passes) {
        if (!ok)
            logger().warn(
                "\t[grow] round {}: the pass from the input is kept with {}, after {} undone ones",
                m_round,
                m_redo_why,
                m_redo_n);
        m_redo_vs.clear();
        m_redo_first = false;
        m_operation.clear_start_cuts();
        copy_all();
        return;
    }
    ++m_redo_n;
    trial_end(TrialEnd::Undo);
    for (const T4& t : m_scaffold.tets_at(folds))
        m_redo_vs.insert(m_redo_vs.end(), t.begin(), t.end());
}

SlotPool<TetMesh::VertexConnectivity>& Growth3d::vertex_connectivity()
{
    return m_mesh.*connectivity_3d().first;
}

SlotPool<TetMesh::TetrahedronConnectivity>& Growth3d::cell_connectivity()
{
    return m_mesh.*connectivity_3d().second;
}

void Growth3d::copy_cell(const size_t t, const bool back)
{
    copy_entry(cell_connectivity(), m_before.t, t, back);
    copy_entry(m_mesh.m_tet_attribute.m_attributes, m_before.ta, t, back);
    for (size_t i = 0; i < 4; ++i) {
        copy_entry(m_mesh.m_face_attribute.m_attributes, m_before.fa, 4 * t + i, back);
        copy_entry(m_mesh.m_face_extra.m_attributes, m_before.fx, 4 * t + i, back);
    }
    for (size_t i = 0; i < 6; ++i) {
        copy_entry(m_mesh.m_edge_attribute.m_attributes, m_before.ea, 6 * t + i, back);
        if (m_mesh.m_track_feature_edges)
            copy_entry(m_mesh.m_feature_edge_attribute.m_attributes, m_before.ef, 6 * t + i, back);
    }
}

void Growth3d::copy_vertex(const size_t v, const bool back)
{
    copy_entry(vertex_connectivity(), m_before.v, v, back);
    copy_entry(m_mesh.m_vertex_attribute.m_attributes, m_before.va, v, back);
    copy_entry(m_mesh.m_vertex_extra.m_attributes, m_before.vx, v, back);
}

void Growth3d::copy_all()
{
    const std::vector<size_t> vs = m_scaffold.all_vids(), ts = m_scaffold.all_tids();
    std::vector<size_t> in_O;
    std::copy_if(vs.begin(), vs.end(), std::back_inserter(in_O), [&](const size_t v) {
        return m_scaffold.inO_v(v);
    });
    m_operation.read_f(in_O);
    m_off_before.clear();
    for (const size_t v : in_O)
        if (m_operation.off_level_set(v)) m_off_before.insert(v);
    copy_vertex(vs.back(), false); // makes room for all
    copy_cell(ts.back(), false);
    const size_t chunk = TopoOffsetTetMesh::kDiagnosticChunk;
    m_mesh.diagnostic_parallel_for(vs.size(), chunk, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i) copy_vertex(vs[i], false);
    });
    m_mesh.diagnostic_parallel_for(ts.size(), chunk, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i) copy_cell(ts[i], false);
    });
    m_gap_memo.clear();
    m_folds_before = reachable_folds(m_scaffold.front_simplices(vs).first);
}

void Growth3d::trial_begin(const std::vector<size_t>& ts, const double distance_off)
{
    m_trial = Trial();
    m_trial.on = true;
    m_trial.distance_off = distance_off;
    m_trial.first_vertex = m_mesh.vert_capacity();
    m_operation.clear_cut_points();
    m_trial.first_cell = m_mesh.tet_capacity();
    for (const size_t t : ts)
        for (const size_t v : m_mesh.oriented_tet_vids(t)) m_trial.around.insert(v);
    m_trial.changed = m_trial.around;
}

template <size_t N>
bool Growth3d::was_on_front(const std::array<size_t, N>& x)
{
    if (std::any_of(x.begin(), x.end(), [&](const size_t v) { return v >= m_trial.first_vertex; }))
        return false;
    bool in = false, out = false;
    for (const size_t t : m_before.v[x[0]].m_conn_tets) {
        const T4& q = m_before.t[t].m_indices;
        if (std::all_of(x.begin(), x.end(), [&](const size_t v) {
                return std::find(q.begin(), q.end(), v) != q.end();
            }))
            (m_before.ta[t].label != 0 ? in : out) = true;
    }
    return in && out;
}

bool Growth3d::trial_ok()
{
    std::vector<size_t> vs; // the vertices it may have changed
    for (const size_t v : m_trial.changed)
        if (m_scaffold.is_live(v)) vs.push_back(v);
    const auto left = [&](const size_t v) {
        return m_operation.off_level_set(v) && !unreachable(v);
    };
    for (const size_t v : vs) {
        if (m_off_before.count(v) || !left(v)) continue;
        if (m_trial.vertex < 0 ||
            m_operation.distance_off_v(v) > m_trial.vertex_off - min_trial_gain * m_operation.tau())
            return false;
        m_trial.left_off.push_back(v);
    }
    if (m_trial.vertex >= 0 && m_scaffold.is_live(size_t(m_trial.vertex)) &&
        left(size_t(m_trial.vertex)))
        return false;
    const auto [es, fs] = m_scaffold.front_simplices(vs);
    m_operation.read_ahead(es, fs, true);
    // A cut of max_tol makes no front simplex as far past max_tol as the one cut, and no edge from
    // a front vertex it had shorter than l: so only finitely many are kept, as f is 1-Lipschitz.
    for (const E2& e : es) {
        if (m_operation.distance_off_e(e) >= m_trial.distance_off && !was_on_front(e)) return false;
        if (m_trial.vertex < 0 && e[0] < m_trial.first_vertex && e[1] >= m_trial.first_vertex &&
            (m_scaffold.position(e[0]) - m_scaffold.position(e[1])).norm() < m_l)
            return false;
    }
    for (const F3& f : fs)
        if (m_operation.distance_off_f(f) >= m_trial.distance_off && !was_on_front(f)) return false;
    const std::set<E2> folds = reachable_folds(es);
    if (!set_includes(m_folds_before, folds)) return false;
    for (const E2& e : es) m_folds_before.erase(e);
    m_folds_before.insert(folds.begin(), folds.end());
    return true;
}

void Growth3d::grow_trial()
{
    grow_front();
    while (!m_stopped && cut_at_new_folds()) grow_front();
}

// Two long front edges from one vertex, almost in line, both past max_tol: the cut of either alone
// folds the front at the other. In the aeropress model at 10 tau two such edges, 0.03 tau apart
// where both are 17 tau inside, stayed uncut in every round, and the vertices that the remeshing
// then made on them stayed off the level set: 4,303 of them after 17 rounds. Only edges that the
// front had before the trial: with its own too, a trial of the first round made 83 cuts and more.
// In 2D no two cuts wait for each other so: at a front vertex both turn its two front edges towards
// each other, or both away.
bool Growth3d::cut_at_new_folds()
{
    for (size_t v = m_trial.first_vertex; v < m_mesh.vert_capacity(); ++v)
        m_trial.changed.insert(v);
    std::vector<size_t> vs;
    for (const size_t v : m_trial.changed)
        if (m_scaffold.is_live(v)) vs.push_back(v);
    m_gap_memo.clear();
    std::vector<E2> due;
    for (const E2& fold : reachable_folds(m_scaffold.front_simplices(vs).first)) {
        if (m_folds_before.count(fold)) continue;
        for (const F3& f : m_scaffold.faces_at_edge(fold[0], fold[1]))
            if (m_scaffold.front_face(f))
                for (const E2& e : m_scaffold.edges_of_face(f))
                    if (past_max_tol(m_operation.edge_rule(e)) && was_on_front(e)) due.push_back(e);
    }
    m_gap_memo.clear();
    vector_unique(due);
    for (const E2& e : due) {
        for (const size_t t : m_scaffold.tids_at_edge(e[0], e[1]))
            for (const size_t v : m_mesh.oriented_tet_vids(t)) {
                m_trial.changed.insert(v);
                m_trial.around.insert(v);
            }
        const size_t m = m_operation.cut_edge(e);
        if (m_scaffold.on_front(m)) queue1(m);
    }
    m_stopped = !positively_oriented();
    return !due.empty();
}

std::vector<size_t> Growth3d::trial_tets(const std::vector<size_t>& vs)
{
    std::vector<size_t> ts;
    for (const size_t v : vs) {
        const auto& now = vertex_connectivity()[v].m_conn_tets;
        ts.insert(ts.end(), now.begin(), now.end());
        if (v >= m_trial.first_vertex) continue;
        const auto& before = m_before.v[v].m_conn_tets;
        ts.insert(ts.end(), before.begin(), before.end());
    }
    vector_unique(ts);
    return ts;
}

bool Growth3d::trial_end(const TrialEnd how)
{
    m_trial.on = false;
    const size_t v_end = m_mesh.vert_capacity(), t_end = m_mesh.tet_capacity();
    for (size_t v = m_trial.first_vertex; v < v_end; ++v) m_trial.changed.insert(v);
    m_gap_memo.clear();
    const bool keep = how == TrialEnd::Keep || (how == TrialEnd::Test && trial_ok());
    // The tets at the vertices of the tets at the changed vertices, before and after: the record of
    // an edge and of a face is at its lowest tet, which may be one ring further out.
    std::vector<size_t> vs(m_trial.changed.begin(), m_trial.changed.end());
    for (const size_t t : trial_tets(vs)) {
        for (size_t i = 0; i < 4; ++i) vs.push_back(cell_connectivity()[t][i]);
        if (t < m_trial.first_cell)
            for (size_t i = 0; i < 4; ++i) vs.push_back(m_before.t[t][i]);
    }
    vector_unique(vs);
    const std::vector<size_t> ts = trial_tets(vs);
    if (keep) {
        for (const size_t v : vs) {
            copy_vertex(v, false);
            const bool off = m_scaffold.is_live(v) && m_operation.off_level_set(v);
            if (!off) m_off_before.erase(v);
            if (off && how == TrialEnd::Keep) m_off_before.insert(v);
        }
        m_off_before.insert(m_trial.left_off.begin(), m_trial.left_off.end());
        for (const size_t t : ts) copy_cell(t, false); // a tet made is at a vertex made
        return true;
    }
    m_gap_memo.clear();
    m_scaffold.changed_at(vs);
    for (const size_t v : vs)
        if (v < m_trial.first_vertex) copy_vertex(v, true);
    for (const size_t t : ts)
        if (t < m_trial.first_cell) copy_cell(t, true);
    // The trial's own vertices and tets stay removed: their ids are never used again.
    for (size_t v = m_trial.first_vertex; v < v_end; ++v) {
        vertex_connectivity()[v].m_conn_tets.clear();
        vertex_connectivity()[v].m_is_removed = true;
    }
    for (size_t t = m_trial.first_cell; t < t_end; ++t) cell_connectivity()[t].m_is_removed = true;
    return false;
}

bool Growth3d::try_vertex(const size_t v, const bool all)
{
    const auto id = [&](const size_t w) { return std::vector<size_t>(all ? 2 : 1, w); };
    if (was_undone(id(v))) return false;
    trial_begin(m_scaffold.tids_at(v), inf);
    m_trial.vertex = long(v);
    m_trial.vertex_off = m_operation.distance_off_v(v);
    m_trial.takes_all = all;
    m_trial.taken = {v};
    queue1(v);
    grow_trial();
    if (trial_end()) return true;
    for (const size_t w : m_trial.taken) m_undone_cuts[id(w)] = cells_around(id(w));
    return false;
}

void Growth3d::trials()
{
    for (bool again = true; again && !m_stopped;) {
        again = false;
        std::vector<std::pair<double, size_t>> farthest_first;
        for (const size_t v : m_off_before)
            farthest_first.emplace_back(-m_operation.distance_off_v(v), v);
        std::sort(farthest_first.begin(), farthest_first.end());
        for (const auto& [d, v] : farthest_first) {
            if (m_stopped) return;
            if (!m_off_before.count(v)) continue; // a trial before took it to the level set
            const bool reach = !unreachable(v);
            if (!reach && gap_cut_due(v).n == 0) continue;
            bool kept = false;
            for (const bool all : {false, true}) // it alone, then with the others off
                kept = kept || (reach && !m_stopped && try_vertex(v, all));
            if (kept) {
                again = true;
                continue;
            }
            // The gap cut is kept in any case: it changes no label. It can put a vertex on a front
            // edge.
            trial_begin(m_scaffold.tids_at(v), inf);
            keep_star(v);
            again = gap_cut(v) || again;
            trial_end(TrialEnd::Keep);
        }
    }
}

bool Growth3d::was_undone(const std::vector<size_t>& x)
{
    const auto it = m_undone_cuts.find(x);
    return it != m_undone_cuts.end() && it->second == cells_around(x);
}

std::vector<size_t> Growth3d::cells_around(const std::vector<size_t>& x)
{
    std::vector<size_t> cells; // 2 t + 1 for a tet t of O, 2 t for any other
    for (const size_t v : x)
        for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
            cells.push_back(2 * t + size_t(m_scaffold.inO_t(t)));
    return cells;
}

bool Growth3d::grows_at(const std::vector<size_t>& ts)
{
    return std::any_of(ts.begin(), ts.end(), [&](const size_t t) {
        const T4 q = m_mesh.oriented_tet_vids(t);
        return std::any_of(q.begin(), q.end(), [&](const size_t v) {
            return m_scaffold.on_front(v) && may_take(v);
        });
    });
}

bool Growth3d::max_tol_cut(const std::vector<size_t>& x)
{
    const bool edge = x.size() == 2;
    const std::vector<size_t> ts =
        edge ? m_scaffold.tids_at_edge(x[0], x[1]) : m_scaffold.tids_at_face({{x[0], x[1], x[2]}});
    if (!grows_at(ts) || was_undone(x)) return false;
    trial_begin(
        ts,
        edge ? m_operation.distance_off_e({{x[0], x[1]}})
             : m_operation.distance_off_f({{x[0], x[1], x[2]}}));
    const size_t m = edge ? m_operation.cut_edge({{x[0], x[1]}})
                          : m_operation.cut_triangle({{x[0], x[1], x[2]}});
    m_stopped = !positively_oriented();
    if (!m_stopped) {
        if (m_scaffold.on_front(m)) queue1(m);
        grow_trial();
    }
    if (trial_end()) return true;
    m_undone_cuts[x] = cells_around(x);
    return false;
}

bool Growth3d::max_tol_sweep()
{
    std::vector<E2> es;
    std::vector<F3> fs;
    for (const F3& f : front().second) {
        const size_t n = es.size();
        for (const E2& e : m_scaffold.edges_of_face(f))
            if (past_max_tol(m_operation.edge_rule(e))) es.push_back(e);
        const bool past = m_operation.triangle_cut(f).has_value();
        if ((past || es.size() > n) && !grows_at(m_scaffold.tids_at_face(f)))
            es.resize(n);
        else if (past)
            fs.push_back(f);
    }
    vector_unique(es);
    const auto farther = [&](const E2& x, const E2& y) {
        const double a = m_operation.distance_off_e(x), b = m_operation.distance_off_e(y);
        return a != b ? a > b : x < y;
    };
    std::sort(es.begin(), es.end(), farther);
    // An edge waits for a farther one of a front triangle at it; the front in 2D has no triangles.
    const auto waits = [&](const E2& e) {
        for (const F3& f : m_scaffold.faces_at_edge(e[0], e[1])) {
            if (!m_scaffold.front_face(f)) continue;
            for (const E2& x : m_scaffold.edges_of_face(f))
                if (x != e && farther(x, e) && past_max_tol(m_operation.edge_rule(x)) &&
                    !was_undone({x[0], x[1]}))
                    return true;
        }
        return false;
    };
    bool kept = false;
    for (const E2& e : es)
        if (!m_stopped && !waits(e) && max_tol_cut({e[0], e[1]})) kept = true;
    for (const F3& f : fs)
        if (!m_stopped && max_tol_cut({f[0], f[1], f[2]})) kept = true;
    return kept;
}

void Growth3d::max_tol_cuts()
{
    size_t past_before = std::numeric_limits<size_t>::max();
    for (int sweep = 1; !m_stopped && m_redo_vs.empty(); ++sweep) {
        const bool kept = max_tol_sweep();
        const auto [es, fs] = front();
        size_t past = 0;
        for (const F3& f : fs) past += m_operation.triangle_cut(f).has_value();
        for (const E2& e : es) past += past_max_tol(m_operation.edge_rule(e));
        if (past >= std::exchange(past_before, past) || !kept) break;
        if (sweep >= max_sweeps) {
            logger().warn("\t[grow] round {}: {} sweeps of max_tol cuts, no more", m_round, sweep);
            break;
        }
    }
}

bool Growth3d::open_cell(const size_t t)
{
    if (m_scaffold.inO_t(t)) return false;
    const T4 q = m_mesh.oriented_tet_vids(t);
    if (!m_scaffold.allowed_t(t) && std::any_of(q.begin(), q.end(), [&](const size_t v) {
            return m_operation.f_at(v).side == grow_exact::Side::Inside;
        }))
        return true;
    return std::none_of(q.begin(), q.end(), [&](const size_t v) { return m_operation.beyond(v); });
}

bool Growth3d::forbidden_in_gap(const size_t t)
{
    if (m_scaffold.inO_t(t)) return false;
    if (!m_scaffold.allowed_t(t)) return true;
    // with a forbidden set, the front has its level set to reach in a tet with a beyond vertex
    const T4 q = m_mesh.oriented_tet_vids(t);
    if (m_operation.has_forbidden() &&
        std::any_of(q.begin(), q.end(), [&](const size_t v) { return m_operation.beyond(v); }))
        return false;
    return m_scaffold.has_forbidden_face(t);
}

// O's topology is kept iff the homology of the gap relative to O is 0. V - E + F - T is not enough:
// it is 0 too where two classes cancel.
GapKind Growth3d::gap_kind(const size_t t0, const bool only_allowed, std::vector<size_t>* const gap)
{
    const auto key = [&](const size_t t) { return 2 * t + size_t(only_allowed); };
    if (const auto it = m_gap_memo.find(key(t0));
        it != m_gap_memo.end() && (!gap || it->second != GapKind::Fillable))
        return it->second;
    std::vector<size_t> q{t0};
    std::set<size_t> T{t0};
    std::map<size_t, size_t> nv;
    std::map<E2, size_t> ne;
    std::map<F3, size_t> nf;
    const auto add = [&](const std::vector<size_t>& ts) {
        for (const size_t t : ts)
            if (!T.count(t) && open_cell(t) && (!only_allowed || m_scaffold.allowed_t(t))) {
                T.insert(t);
                q.push_back(t);
            }
    };
    GapKind kind = GapKind::Fillable;
    for (size_t i = 0; i < q.size() && kind != GapKind::Forbidden; ++i) {
        const auto it = m_gap_memo.find(key(q[i]));
        if ((it != m_gap_memo.end() && it->second == GapKind::Forbidden) || forbidden_in_gap(q[i]))
            kind = GapKind::Forbidden;
        const T4 x = m_scaffold.sorted_tet(q[i]);
        for (const size_t v : x)
            if (!m_scaffold.inO_v(v) && nv.emplace(v, nv.size()).second) add(m_scaffold.tids_at(v));
        for (const E2& e : m_scaffold.edges_of_tet(x))
            if (!m_scaffold.inO_e(e[0], e[1]) && ne.emplace(e, ne.size()).second)
                add(m_scaffold.tids_at_edge(e[0], e[1]));
        for (const F3& f : m_scaffold.faces_of(x))
            if (!m_scaffold.inO_f(f) && nf.emplace(f, nf.size()).second)
                add(m_scaffold.tids_at_face(f));
    }
    if (kind == GapKind::Fillable && !m_scaffold.acyclic(nv, ne, nf, q))
        kind = GapKind::ChangesTopology;
    for (const size_t t : T) m_gap_memo[key(t)] = kind;
    if (gap) *gap = q;
    return kind;
}

bool Growth3d::leads_out(const size_t s, const size_t t)
{
    if (m_scaffold.inO_t(t) || !m_scaffold.allowed_t(t)) return false;
    if (open_cell(t)) { // no second walk over a gap with no forbidden tet: it is the same one
        const GapKind kind = gap_kind(t);
        return kind == GapKind::Fillable ||
               (kind == GapKind::Forbidden && gap_kind(t, true) == GapKind::Fillable);
    }
    // The cut at the level set parts s from the faces off s with a beyond vertex.
    const auto stays = [&](const auto& x) {
        return std::find(x.begin(), x.end(), s) != x.end() ||
               std::none_of(x.begin(), x.end(), [&](const size_t v) {
                   return m_operation.beyond(v);
               });
    };
    const T4 q = m_scaffold.sorted_tet(t);
    for (const size_t v : q)
        if (stays(std::array<size_t, 1>{{v}}) &&
            (!m_scaffold.allowed_v(v) || m_scaffold.touched_v(s, v)))
            return false;
    for (const E2& e : m_scaffold.edges_of_tet(q))
        if (stays(e) && (!m_scaffold.allowed_e(e) || m_scaffold.touched_e(s, e))) return false;
    for (const F3& f : m_scaffold.faces_of(q))
        if (stays(f) && !m_scaffold.allowed_f(f)) return false;
    return true;
}

// The tets of a forbidden region behind the front are at a gap that O cannot fill, but they do not
// block the allowed ones beside them: only leads_out() tells. Without it 35 front vertices on the
// surface of such a region, in a piece of a jaw model, stayed up to 9.7 tau inside the level set
// and the run ended as converged.
bool Growth3d::unreachable(const size_t v)
{
    if (m_operation.beyond(v)) return false; // O can give up the tets at it
    const std::vector<size_t>& ts = m_mesh.get_one_ring_tids_for_vertex(v);
    if (std::none_of(ts.begin(), ts.end(), [&](const size_t t) {
            return open_cell(t) && gap_kind(t) != GapKind::Fillable;
        }))
        return false;
    if (std::any_of(ts.begin(), ts.end(), [&](const size_t t) { return leads_out(v, t); }))
        return false;
    // An edge with a point beyond the level set: the mesh is too coarse to show it, and a finer one
    // lets v reach it.
    for (const size_t t : ts)
        if (open_cell(t) && !forbidden_in_gap(t))
            for (const E2& e : m_scaffold.edges_of_tet(m_scaffold.sorted_tet(t)))
                if (m_operation.reaches_beyond(e)) return false;
    return true;
}

double Growth3d::worst_energy()
{
    double worst = 0; // the engine's energy of a tet is AMIPS cubed
    const std::vector<size_t> ts = m_scaffold.all_tids();
    m_mesh.diagnostic_parallel_for(
        ts.size(),
        TopoOffsetTetMesh::kDiagnosticChunk,
        [&](const size_t begin, const size_t end) {
            for (size_t i = begin; i < end; ++i)
                m_mesh.m_tet_attribute[ts[i]].m_quality =
                    m_mesh.get_quality(m_mesh.oriented_tet_vids(ts[i]));
        });
    for (const size_t t : ts)
        worst = std::max(worst, std::cbrt(m_mesh.m_tet_attribute[t].m_quality));
    return worst;
}

bool Growth3d::exit_test()
{
    const double worst = worst_energy();
    // Without the remeshing no tet gets a better shape, so none is asked for.
    if (m_mesh.m_offset_params.remeshing_during_optim && worst > m_mesh.m_params.stop_energy) {
        if (m_remeshed_good) stall_test(m_stall_grown, worst);
        return false;
    }
    const std::vector<size_t> vs = m_scaffold.all_vids();
    return std::none_of(vs.begin(), vs.end(), [&](const size_t v) {
        return m_scaffold.on_front(v) && m_operation.f_at(v).side != grow_exact::Side::OnLevelSet &&
               !m_operation.fixed_input_vertex(v) && gap_cut_due(v).n > 0;
    });
}

void Growth3d::stall_test(Stall& s, const double worst)
{
    if (s.cooldown > 0) {
        --s.cooldown;
    } else if (s.worst > 0. && m_mesh.optimization_stalled(s.worst, worst)) {
        m_mesh.refine_sizing_around_worst(worst);
        s.cooldown = m_mesh.m_params.stuck_refine_cooldown;
    }
    s.worst = worst;
}

// The stall test reads the worst tet that the remeshing leaves: one that Growth just made may be
// gone after it and says nothing of a stall, nor does any before the pass from I is kept. If the
// remeshing leaves none above stop_energy, the next exit_test() reads the worst one that Growth
// makes: on a piece of a jaw model Growth made three such tets in every round, the remeshing
// removed them, and nothing was refined in 60 rounds; with it the run converged after 16. The
// readings of the two meshes are not compared with each other.
void Growth3d::stall_test_remeshed()
{
    const double worst = worst_energy();
    m_remeshed_good = worst <= m_mesh.m_params.stop_energy;
    if (m_remeshed_good) return;
    m_stall_grown.worst = 0.;
    stall_test(m_stall_remeshed, worst);
}

void Growth3d::leave_out(const size_t v)
{
    std::vector<size_t> ts = m_scaffold.tids_at(v);
    std::erase_if(ts, [&](const size_t t) {
        return m_scaffold.inO_t(t) || !m_scaffold.allowed_t(t);
    });
    if (ts.empty() && m_scaffold.label_v(v) == 1) return;
    const bool touching = std::any_of(ts.begin(), ts.end(), [&](const size_t t) {
        return m_scaffold.touched(v, t) ||
               (open_cell(t) && gap_kind(t, true) == GapKind::ChangesTopology);
    });
    FrontCounts::LeftOut& x = ts.empty()                   ? m_front.no_cell
                              : m_scaffold.label_v(v) == 1 ? m_front.of_input
                              : touching                   ? m_front.touching
                                                           : m_front.at_forbidden;
    ++x.n;
    x.farthest = std::max(x.farthest, m_operation.distance_off_v(v));
}

std::vector<std::vector<size_t>> Growth3d::places_off()
{
    m_gap_memo.clear();
    const auto [es, fs] = front();
    std::vector<std::vector<size_t>> places;
    for (const E2& e : es)
        if (past_max_tol(m_operation.edge_rule(e)))
            places.push_back(m_scaffold.tids_at_edge(e[0], e[1]));
    for (const F3& f : fs)
        if (m_operation.triangle_cut(f)) places.push_back(m_scaffold.tids_at_face(f));
    m_front = FrontCounts();
    m_front.past = places.size();
    for (const size_t v : m_scaffold.all_vids()) {
        if (!m_scaffold.on_front(v)) continue;
        ++m_front.vertices;
        if (m_operation.off_level_set(v) && (!unreachable(v) || gap_cut_due(v).n > 0)) {
            places.push_back(m_scaffold.tids_at(v));
            m_front.farthest_off = std::max(m_front.farthest_off, m_operation.distance_off_v(v));
        } else if (m_operation.f_at(v).side != grow_exact::Side::OnLevelSet) {
            leave_out(v);
        }
    }
    m_front.off = places.size() - m_front.past;
    return places;
}

bool Growth3d::refine_sizing()
{
    std::vector<std::vector<size_t>> places;
    for (const size_t v : m_redo_vs) places.push_back(m_scaffold.tids_at(v));
    if (places.empty()) {
        places = places_off();
        // Without the remeshing nothing reads the sizing: no place off is excused by it.
        if (!m_mesh.m_offset_params.remeshing_during_optim) return !places.empty();
    }
    const double floor = m_l / m_mesh.m_params.l; // the target length l
    std::set<size_t> lower;
    for (const auto& ts : places)
        for (const size_t t : ts)
            for (const size_t v : m_mesh.oriented_tet_vids(t))
                if (m_mesh.m_vertex_attribute[v].m_sizing_scalar > floor) lower.insert(v);
    for (const size_t v : lower) {
        double& s = m_mesh.m_vertex_attribute[v].m_sizing_scalar;
        s = std::max(sizing_factor * s, floor);
    }
    grade_sizing(lower);
    return !m_redo_vs.empty() || !lower.empty();
}

// utils::gradation_smooth_sizing() without its stop at 1: init_sizing() sets larger scalars.
void Growth3d::grade_sizing(const std::set<size_t>& from)
{
    if (m_mesh.m_offset_params.sizing_gradation <= 1.) return; // no gradation, as the engine
    std::deque<size_t> q(from.begin(), from.end());
    while (!q.empty()) {
        const double cap = m_mesh.m_offset_params.sizing_gradation *
                           m_mesh.m_vertex_attribute[q.front()].m_sizing_scalar;
        for (const size_t v : m_scaffold.link(q.front())) {
            double& s = m_mesh.m_vertex_attribute[v].m_sizing_scalar;
            if (s <= cap) continue;
            s = cap;
            q.push_back(v);
        }
        q.pop_front();
    }
}

// band_cell_entry() reads the entry from a tet's own vertices on I; after the cuts and the
// remeshing most tets of O have none. With several entries in a piece of O, as their inputs touch,
// the nearest input decides; of two as near the first entry.
size_t Growth3d::tag_output()
{
    std::vector<size_t> piece;
    std::vector<std::set<size_t>> groups(m_mesh.flood_fill(&piece)); // of the I in each piece of O
    for (const size_t v : m_scaffold.all_vids())
        if (m_scaffold.label_v(v) == 1)
            groups[piece[v]].insert(size_t(m_mesh.m_vertex_extra[v].offset));
    std::vector<size_t> entries(m_mesh.tet_capacity(), 0);
    size_t n = 0;
    for (const size_t t : m_scaffold.all_tids()) {
        if (m_scaffold.label_t(t) != 2) continue;
        ++n;
        if (m_scaffold.group().size() == 1) continue;
        const T4 q = m_mesh.oriented_tet_vids(t);
        Vector3d c = Vector3d::Zero();
        for (const size_t v : q) c += m_scaffold.position(v) / 4;
        double least = inf;
        for (size_t k = 0; k < m_scaffold.group().size(); ++k) {
            if (!groups[piece[q[0]]].count(m_scaffold.group()[k])) continue;
            const double d = m_mesh.side_distance(k, c);
            if (d < least) entries[t] = k;
            least = std::min(d, least);
        }
    }
    m_mesh.set_offset_tet_tags(entries);
    m_mesh.untrack_covered_boundaries();
    return n;
}

void TopoOffsetTetMesh::t_ops_grow()
{
    if (!m_band_exact)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the band integral is not built");
    Growth3d(*this).run();
}

bool Growth3d::operate(const size_t s)
{
    // As in 2D, a root cut of a forbidden edge can make a gap cut due.
    if (m_operation.cut_star(s) && gap_cut_due(s).n > 0) {
        taken(s).at = 0; // it is taken again
        return false;
    }
    const bool claim = !m_operation.beyond(s);
    const std::vector<size_t> T = m_operation.cells_to_relabel(s, claim);
    taken(s).at = m_scaffold.changes(); // of no use if this changes a label
    taken(s).due = false;
    taken(s).claims = !T.empty();
    return !T.empty() && m_scaffold.relabel(T, claim);
}

// A tet inverted in its rounded positions only is no failure. After a failure the run stops at
// once; the mesh is written if undoing the trial under way removes the tet, else the check at the
// end of the component throws.
bool Growth3d::positively_oriented()
{
    std::set<size_t> ts;
    for (size_t v = m_oriented_from; v < m_mesh.vert_capacity(); ++v)
        if (m_scaffold.is_live(v))
            for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v)) ts.insert(t);
    m_oriented_from = m_mesh.vert_capacity();
    std::vector<size_t> inverted;
    for (const size_t t : ts)
        if (m_mesh.is_inverted(m_mesh.tuple_from_tet(t))) inverted.push_back(t);
    if (inverted.empty()) return true;
    logger().error(
        "\t[grow] round {}: {} tets not positively oriented, e.g. {}; the run stops",
        m_round,
        inverted.size(),
        fmt::join(m_mesh.oriented_tet_vids(inverted[0]), " "));
    return false;
}

GapCut Growth3d::gap_cut_due(const size_t s)
{
    if (!m_scaffold.may_need_gap_cut(s)) return {};
    return m_scaffold.gap_cut_due(s, m_operation.beyond_in_star(s));
}

bool Growth3d::gap_cut(const size_t s)
{
    if (!m_scaffold.may_need_gap_cut(s)) return false;
    return m_scaffold.gap_cut(s, m_operation.beyond_in_star(s));
}

void Growth3d::write_frame(const std::string& path)
{
    const std::vector<size_t> vs = m_scaffold.all_vids();
    Eigen::VectorXd f(vs.size());
    for (size_t i = 0; i < vs.size(); ++i) f[i] = m_operation.dist(vs[i]);
    m_scaffold.write_frame(path, f);
}

std::pair<std::vector<E2>, std::vector<Growth3d::F3>> Growth3d::front()
{
    auto x = m_scaffold.front_simplices(m_scaffold.all_vids());
    m_operation.read_ahead(x.first, x.second, true);
    return x;
}

std::set<E2> Growth3d::reachable_folds(const std::vector<E2>& es)
{
    std::set<E2> folds = m_scaffold.folds_among(es);
    for (auto it = folds.begin(); it != folds.end();) {
        bool out = false;
        for (const size_t v : *it)
            for (const size_t t : m_mesh.get_one_ring_tids_for_vertex(v))
                out = out || forbidden_in_gap(t) ||
                      (open_cell(t) && gap_kind(t) == GapKind::Forbidden);
        it = out ? folds.erase(it) : std::next(it);
    }
    return folds;
}

FoldCounts Growth3d::folds_left()
{
    const auto [es, fs] = m_scaffold.front_simplices(m_scaffold.all_vids());
    const std::set<E2> all = m_scaffold.folds_among(es);
    std::set<E2> made; // the edges of the front triangles that are on no surface of the input
    for (const F3& f : fs)
        if (!m_mesh.face_is_region(m_scaffold.fid_of(f)))
            for (const E2& e : m_scaffold.edges_of_face(f)) made.insert(e);
    const std::set<E2> counted = reachable_folds({all.begin(), all.end()});
    FoldCounts n;
    for (const E2& e : all) {
        if (!made.count(e))
            ++n.on_input;
        else if (counted.count(e))
            ++n.others;
        else
            ++n.at_forbidden;
    }
    return n;
}

} // namespace wmtk::components::topological_offset
