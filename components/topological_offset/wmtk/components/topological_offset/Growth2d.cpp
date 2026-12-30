// The growth loop on triangle meshes: the set-up, the rounds, the pass from I, the trials, the
// max_tol cuts, the exit test and the sizing. The 3D twin is Growth3d.cpp.
#include "Growth2d.hpp"

#include <igl/Timer.h>
#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
// A way round `private`: trial_end() writes back two private members of wmtk::TriMesh, which only
// an explicit instantiation may name from outside.
auto connectivity_2d();
template <auto V, auto T>
struct Connectivity2d
{
    friend auto connectivity_2d() { return std::make_pair(V, T); }
};
template struct Connectivity2d<
    &wmtk::TriMesh::m_vertex_connectivity,
    &wmtk::TriMesh::m_tri_connectivity>;

constexpr double inf = std::numeric_limits<double>::infinity();
} // namespace

namespace wmtk::components::topological_offset {

Growth2d::Growth2d(TopoOffsetTriMesh& mesh)
    : m_mesh(mesh)
    , m_scaffold(mesh)
    , m_operation(mesh, m_scaffold)
    , m_l(mesh.m_offset_params.t_ops_growth_termination_len)
{
    m_scaffold.label_input();
    m_scaffold.add_input_envelope();
    m_scaffold.read_features();
}

void Growth2d::init_sizing()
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

void Growth2d::run()
{
    const Parameters& params = m_mesh.m_offset_params;
    if (params.debug_output) write_frame(params.output_path + "_grow_mesh_start.vtu");
    m_scaffold.check_input();
    init_sizing();
    const std::vector<size_t> vs = m_scaffold.all_vids();
    logger().info(
        "\t[grow] start: delta {:.6g}, tol {:.3g}, l {:.3g}, max_tol {:.3g}, front vertices "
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
        log_round(m_round, log, 2);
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
    warn_of_faults(m_front, left, tag_output(), 2);
    m_mesh.warn_if_offset_reaches_domain_boundary();
    if (!m_mesh.m_converged && params.throw_on_nonconvergence)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow did not converge and throw_on_nonconvergence is set; see the "
            "warnings above");
    m_mesh.m_edge_split_mode = EdgeSplitMode::Midpoint;
    m_mesh.consolidate_mesh();
}

void Growth2d::grow()
{
    m_operation.forget_gone();
    m_component_memo.clear();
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

void Growth2d::keep_star(const size_t s)
{
    m_star = m_scaffold.link(s);
    m_star.push_back(s);
    m_star_vcap = m_mesh.vert_capacity();
    if (m_trial.on) m_trial.changed.insert(m_star.begin(), m_star.end());
}

void Growth2d::after_operation(const bool relabelled)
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
        if (m_scaffold.on_front(v)) m_queue1.insert(m_operation.key(v));
}

bool Growth2d::may_take(const size_t s)
{
    const GrowthOperation2d::VertexF& f = m_operation.f_at(s);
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
    const std::vector<E2> es = m_scaffold.front_edges_at({s});
    return std::any_of(es.begin(), es.end(), [&](const E2& e) {
        return past_max_tol(m_operation.edge_rule(e));
    });
}

// See Growth3d::partial_takes(). A gap is a strip of triangles, each with vertices on both of its
// sides: only the one at its closed end can be claimed, then the next one.
bool Growth2d::partial_takes(const size_t s)
{
    if (!m_scaffold.on_front(s) || m_operation.beyond(s) || !m_operation.off_level_set(s) ||
        !may_take(s))
        return false;
    std::map<size_t, std::vector<size_t>> at; // the triangles of the gaps at s, by their vertices
    for (const size_t f : m_scaffold.fids_at(s)) {
        const std::vector<size_t>& seen = at[s];
        if (!open_cell(f) || std::find(seen.begin(), seen.end(), f) != seen.end()) continue;
        std::vector<size_t> gap;
        if (gap_kind(f, false, &gap) != GapKind::Fillable) continue;
        for (const size_t f2 : gap)
            for (const size_t v : m_scaffold.sorted_tri(f2)) at[v].push_back(f2);
    }
    Queue vs, next; // next: those around the claims
    for (const auto& [v, fs] : at) {
        m_queue3.erase(m_operation.key(v)); // it would find the gap as this leaves it
        if (m_scaffold.inO_v(v)) vs.insert(m_operation.key(v));
    }
    bool claimed = false;
    for (; !vs.empty(); vs = std::exchange(next, {}))
        for (const auto& [f2, v] : vs)
            for (const size_t f : at[v]) {
                if (m_stopped || m_scaffold.inO_f(f) || !m_scaffold.claimable(v, f) ||
                    gap_cut_due(v).n > 0)
                    continue;
                keep_star(v);
                const bool done = m_scaffold.relabel({f}, true);
                after_operation(done);
                if (!done) continue;
                claimed = true;
                for (const size_t w : m_scaffold.sorted_tri(f))
                    for (const size_t f3 : m_scaffold.fids_at(w))
                        for (const size_t x : m_scaffold.sorted_tri(f3))
                            if (at.count(x) && m_scaffold.inO_v(x)) next.insert(m_operation.key(x));
            }
    return claimed;
}

void Growth2d::empty_queue1()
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
        if (!m_scaffold.on_front(s) || !may_take(s)) continue;
        keep_star(s);
        if (gap_cut_due(s).n > 0) {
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
void Growth2d::grow_front()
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
        if (!due && !m_operation.beyond(s) && m_operation.off_level_set(s))
            m_queue3.insert(m_operation.key(s));
        empty_queue1();
    }
}

void Growth2d::first_pass()
{
    trial_begin(m_scaffold.all_fids(), inf);
    m_trial.on = false; // every front vertex may be taken
    for (const size_t v : m_scaffold.all_vids())
        if (m_scaffold.on_front(v)) m_queue1.insert(m_operation.key(v));
    m_from_input = true;
    grow_front();
    m_from_input = false;
    m_gap_memo.clear();
    std::vector<Vector2d> folds; // the fold vertices it made
    if (!m_stopped) {
        const std::vector<size_t> vs = m_scaffold.all_vids();
        // A vertex that the pass made does not count: the undo removes it, and with it the place to
        // refine.
        for (const size_t v : vs)
            if (v < m_trial.first_vertex && m_operation.off_level_set(v) && !unreachable(v))
                m_redo_vs.push_back(v);
        for (const size_t v : reachable_folds(vs))
            if (!m_folds_before.count(v)) folds.push_back(m_scaffold.position(v));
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
    for (const auto& [f, w] : m_scaffold.triangles_at(folds))
        m_redo_vs.insert(m_redo_vs.end(), f.begin(), f.end());
}

SlotPool<TriMesh::VertexConnectivity>& Growth2d::vertex_connectivity()
{
    return m_mesh.*connectivity_2d().first;
}

SlotPool<TriMesh::TriangleConnectivity>& Growth2d::cell_connectivity()
{
    return m_mesh.*connectivity_2d().second;
}

void Growth2d::copy_cell(const size_t f, const bool back)
{
    copy_entry(cell_connectivity(), m_before.f, f, back);
    copy_entry(m_mesh.m_face_attribute.m_attributes, m_before.fa, f, back);
    copy_entry(m_mesh.m_face_extra.m_attributes, m_before.fx, f, back);
    for (size_t i = 0; i < 3; ++i) {
        copy_entry(m_mesh.m_edge_attribute.m_attributes, m_before.ea, 3 * f + i, back);
        copy_entry(m_mesh.m_edge_extra.m_attributes, m_before.ex, 3 * f + i, back);
    }
}

void Growth2d::copy_vertex(const size_t v, const bool back)
{
    copy_entry(vertex_connectivity(), m_before.v, v, back);
    copy_entry(m_mesh.m_vertex_attribute.m_attributes, m_before.va, v, back);
    copy_entry(m_mesh.m_vertex_extra.m_attributes, m_before.vx, v, back);
}

void Growth2d::copy_all()
{
    const std::vector<size_t> vs = m_scaffold.all_vids();
    m_off_before.clear();
    for (const size_t v : vs) {
        copy_vertex(v, false);
        if (m_operation.off_level_set(v)) m_off_before.insert(v);
    }
    for (const size_t f : m_scaffold.all_fids()) copy_cell(f, false);
    m_gap_memo.clear();
    m_folds_before = reachable_folds(vs);
}

void Growth2d::trial_begin(const std::vector<size_t>& fs, const double distance_off)
{
    m_trial = Trial();
    m_trial.on = true;
    m_trial.distance_off = distance_off;
    m_trial.first_vertex = m_mesh.vert_capacity();
    m_operation.clear_cut_points();
    m_trial.first_cell = m_mesh.tri_capacity();
    for (const size_t f : fs)
        for (const size_t v : m_mesh.oriented_tri_vids(f)) m_trial.around.insert(v);
    m_trial.changed = m_trial.around;
}

bool Growth2d::was_on_front(const E2& e)
{
    if (e[0] >= m_trial.first_vertex || e[1] >= m_trial.first_vertex) return false;
    size_t n = 0; // its triangles of O then
    for (const size_t f : m_before.v[e[0]].m_conn_tris)
        n += m_before.f[f].find(e[1]) >= 0 && m_before.fx[f].label != 0;
    return n == 1;
}

bool Growth2d::trial_ok()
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
    const std::vector<E2> es = m_scaffold.front_edges_at(vs);
    // A cut of max_tol makes no front edge as far past max_tol as the one cut, and none from a
    // vertex it had shorter than l: so only finitely many are kept, as f is 1-Lipschitz.
    for (const E2& e : es) {
        if (m_operation.distance_off_e(e) >= m_trial.distance_off && !was_on_front(e)) return false;
        if (m_trial.vertex < 0 && e[0] < m_trial.first_vertex && e[1] >= m_trial.first_vertex &&
            (m_scaffold.position(e[0]) - m_scaffold.position(e[1])).norm() < m_l)
            return false;
    }
    for (const E2& e : es) vs.insert(vs.end(), e.begin(), e.end());
    const std::set<size_t> folds = reachable_folds(vs);
    if (!set_includes(m_folds_before, folds)) return false;
    for (const size_t v : vs) m_folds_before.erase(v);
    m_folds_before.insert(folds.begin(), folds.end());
    return true;
}

std::set<size_t> Growth2d::trial_triangles(const std::set<size_t>& vs)
{
    std::set<size_t> fs;
    for (const size_t v : vs) {
        const auto& now = vertex_connectivity()[v].m_conn_tris;
        fs.insert(now.begin(), now.end());
        if (v >= m_trial.first_vertex) continue;
        const auto& before = m_before.v[v].m_conn_tris;
        fs.insert(before.begin(), before.end());
    }
    return fs;
}

bool Growth2d::trial_end(const TrialEnd how)
{
    m_trial.on = false;
    const size_t v_end = m_mesh.vert_capacity(), f_end = m_mesh.tri_capacity();
    for (size_t v = m_trial.first_vertex; v < v_end; ++v) m_trial.changed.insert(v);
    m_gap_memo.clear();
    const bool keep = how == TrialEnd::Keep || (how == TrialEnd::Test && trial_ok());
    // The triangles at the vertices of the triangles at the changed vertices, before and after: the
    // record of an edge is at its lowest triangle, which may be one ring further out.
    std::set<size_t> vs = m_trial.changed;
    for (const size_t f : trial_triangles(m_trial.changed)) {
        for (size_t i = 0; i < 3; ++i) vs.insert(cell_connectivity()[f][i]);
        if (f < m_trial.first_cell)
            for (size_t i = 0; i < 3; ++i) vs.insert(m_before.f[f][i]);
    }
    const std::set<size_t> fs = trial_triangles(vs);
    if (keep) {
        for (const size_t v : vs) {
            copy_vertex(v, false);
            const bool off = m_scaffold.is_live(v) && m_operation.off_level_set(v);
            if (!off) m_off_before.erase(v);
            if (off && how == TrialEnd::Keep) m_off_before.insert(v);
        }
        m_off_before.insert(m_trial.left_off.begin(), m_trial.left_off.end());
        for (const size_t f : fs) copy_cell(f, false); // a triangle made is at a vertex made
        return true;
    }
    m_gap_memo.clear();
    for (const size_t v : vs)
        if (v < m_trial.first_vertex) copy_vertex(v, true);
    for (const size_t f : fs)
        if (f < m_trial.first_cell) copy_cell(f, true);
    // The trial's own vertices and triangles stay removed: their ids are never used again.
    for (size_t v = m_trial.first_vertex; v < v_end; ++v) {
        m_component_memo.erase(v);
        vertex_connectivity()[v].m_conn_tris.clear();
        vertex_connectivity()[v].m_is_removed = true;
    }
    for (size_t f = m_trial.first_cell; f < f_end; ++f) cell_connectivity()[f].m_is_removed = true;
    return false;
}

bool Growth2d::try_vertex(const size_t v, const bool all)
{
    const auto id = [&](const size_t w) { return std::vector<size_t>(all ? 2 : 1, w); };
    if (was_undone(id(v))) return false;
    trial_begin(m_scaffold.fids_at(v), inf);
    m_trial.vertex = long(v);
    m_trial.vertex_off = m_operation.distance_off_v(v);
    m_trial.takes_all = all;
    m_trial.taken = {v};
    m_queue1.insert(m_operation.key(v));
    grow_front();
    if (trial_end()) return true;
    for (const size_t w : m_trial.taken) m_undone_cuts[id(w)] = cells_around(id(w));
    return false;
}

void Growth2d::trials()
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
            trial_begin(m_scaffold.fids_at(v), inf);
            keep_star(v);
            again = gap_cut(v) || again;
            trial_end(TrialEnd::Keep);
        }
    }
}

bool Growth2d::was_undone(const std::vector<size_t>& x)
{
    const auto it = m_undone_cuts.find(x);
    return it != m_undone_cuts.end() && it->second == cells_around(x);
}

std::vector<size_t> Growth2d::cells_around(const std::vector<size_t>& x)
{
    std::vector<size_t> cells; // 2 f + 1 for a triangle f of O, 2 f for any other
    for (const size_t v : x)
        for (const size_t f : m_scaffold.fids_at(v))
            cells.push_back(2 * f + size_t(m_scaffold.inO_f(f)));
    return cells;
}

bool Growth2d::grows_at(const std::vector<size_t>& fs)
{
    return std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
        const F3 q = m_mesh.oriented_tri_vids(f);
        return std::any_of(q.begin(), q.end(), [&](const size_t v) {
            return m_scaffold.on_front(v) && may_take(v);
        });
    });
}

bool Growth2d::max_tol_cut(const E2& e)
{
    const std::vector<size_t> fs = m_scaffold.fids_at(e);
    const std::vector<size_t> id{e[0], e[1]};
    if (!grows_at(fs) || was_undone(id)) return false;
    trial_begin(fs, m_operation.distance_off_e(e));
    const size_t m = m_operation.cut_edge(e);
    m_stopped = !positively_oriented();
    if (!m_stopped) {
        if (m_scaffold.on_front(m)) m_queue1.insert(m_operation.key(m));
        grow_front();
    }
    if (trial_end()) return true;
    m_undone_cuts[id] = cells_around(id);
    return false;
}

bool Growth2d::max_tol_sweep()
{
    std::vector<E2> es = m_scaffold.front_edges();
    std::erase_if(es, [&](const E2& e) {
        return !past_max_tol(m_operation.edge_rule(e)) || !grows_at(m_scaffold.fids_at(e));
    });
    std::sort(es.begin(), es.end(), [&](const E2& x, const E2& y) {
        const double a = m_operation.distance_off_e(x), b = m_operation.distance_off_e(y);
        return a != b ? a > b : x < y;
    });
    bool kept = false;
    for (const E2& e : es)
        if (!m_stopped && max_tol_cut(e)) kept = true;
    return kept;
}

void Growth2d::max_tol_cuts()
{
    size_t past_before = std::numeric_limits<size_t>::max();
    for (int sweep = 1; !m_stopped && m_redo_vs.empty(); ++sweep) {
        const bool kept = max_tol_sweep();
        size_t past = 0;
        for (const E2& e : m_scaffold.front_edges()) past += past_max_tol(m_operation.edge_rule(e));
        if (past >= std::exchange(past_before, past) || !kept) break;
        if (sweep >= max_sweeps) {
            logger().warn("\t[grow] round {}: {} sweeps of max_tol cuts, no more", m_round, sweep);
            break;
        }
    }
}

bool Growth2d::open_cell(const size_t f)
{
    if (m_scaffold.inO_f(f)) return false;
    const F3 q = m_mesh.oriented_tri_vids(f);
    if (!m_scaffold.allowed_f(f) && std::any_of(q.begin(), q.end(), [&](const size_t v) {
            return m_operation.f_at(v).side == grow_exact::Side::Inside;
        }))
        return true;
    return std::none_of(q.begin(), q.end(), [&](const size_t v) { return m_operation.beyond(v); });
}

bool Growth2d::forbidden_in_gap(const size_t f)
{
    if (m_scaffold.inO_f(f)) return false;
    if (!m_scaffold.allowed_f(f)) return true;
    // with a forbidden set, the front has its level set to reach in a triangle with a beyond vertex
    const F3 q = m_mesh.oriented_tri_vids(f);
    if (m_operation.has_forbidden() &&
        std::any_of(q.begin(), q.end(), [&](const size_t v) { return m_operation.beyond(v); }))
        return false;
    return m_scaffold.has_forbidden_face(f);
}

size_t Growth2d::component(const size_t v0)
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
        for (const size_t v : m_scaffold.link(q[i]))
            if (m_scaffold.inO_e({{q[i], v}}) && seen.insert(v).second) q.push_back(v);
    }
    for (const size_t v : q) m_component_memo.emplace(v, c);
    return c;
}

// O's topology is kept iff the gap is at one component of O and V - E + F of its simplices off O is
// 0.
GapKind Growth2d::gap_kind(const size_t f0, const bool only_allowed, std::vector<size_t>* const gap)
{
    const auto key = [&](const size_t f) { return 2 * f + size_t(only_allowed); };
    if (const auto it = m_gap_memo.find(key(f0));
        it != m_gap_memo.end() && (!gap || it->second != GapKind::Fillable))
        return it->second;
    std::vector<size_t> q{f0};
    std::set<size_t> T{f0}, vs, components;
    std::set<E2> es;
    const auto add = [&](const std::vector<size_t>& fs) {
        for (const size_t f : fs)
            if (!T.count(f) && open_cell(f) && (!only_allowed || m_scaffold.allowed_f(f))) {
                T.insert(f);
                q.push_back(f);
            }
    };
    GapKind kind = GapKind::Fillable;
    for (size_t i = 0; i < q.size() && kind != GapKind::Forbidden; ++i) {
        const auto it = m_gap_memo.find(key(q[i]));
        if ((it != m_gap_memo.end() && it->second == GapKind::Forbidden) || forbidden_in_gap(q[i]))
            kind = GapKind::Forbidden;
        const F3 x = m_scaffold.sorted_tri(q[i]);
        for (const size_t v : x)
            if (m_scaffold.inO_v(v))
                components.insert(component(v));
            else if (vs.insert(v).second)
                add(m_scaffold.fids_at(v));
        for (const E2& e : m_scaffold.edges_of(x))
            if (!m_scaffold.inO_e(e) && es.insert(e).second) add(m_scaffold.fids_at(e));
    }
    if (kind == GapKind::Fillable && (components.size() > 1 || vs.size() + T.size() != es.size()))
        kind = GapKind::ChangesTopology;
    for (const size_t f : T) m_gap_memo[key(f)] = kind;
    if (gap) *gap = q;
    return kind;
}

bool Growth2d::leads_out(const size_t s, const size_t f)
{
    if (m_scaffold.inO_f(f) || !m_scaffold.allowed_f(f)) return false;
    if (open_cell(f)) { // no second walk over a gap with no forbidden triangle: it is the same one
        const GapKind kind = gap_kind(f);
        return kind == GapKind::Fillable ||
               (kind == GapKind::Forbidden && gap_kind(f, true) == GapKind::Fillable);
    }
    // The cut at the level set parts s from the faces off s with a beyond vertex.
    const auto stays = [&](const auto& x) {
        return std::find(x.begin(), x.end(), s) != x.end() ||
               std::none_of(x.begin(), x.end(), [&](const size_t v) {
                   return m_operation.beyond(v);
               });
    };
    const F3 q = m_scaffold.sorted_tri(f);
    for (const size_t v : q)
        if (stays(std::array<size_t, 1>{{v}}) &&
            (!m_scaffold.allowed_v(v) || m_scaffold.touched_v(s, v)))
            return false;
    for (const E2& e : m_scaffold.edges_of(q))
        if (stays(e) && (!m_scaffold.allowed_e(e) || m_scaffold.touched_e(s, e))) return false;
    return true;
}

// See Growth3d::unreachable().
bool Growth2d::unreachable(const size_t v)
{
    if (m_operation.beyond(v)) return false; // O can give up the triangles at it
    const std::vector<size_t> fs = m_scaffold.fids_at(v);
    if (std::none_of(fs.begin(), fs.end(), [&](const size_t f) {
            return open_cell(f) && gap_kind(f) != GapKind::Fillable;
        }))
        return false;
    if (std::any_of(fs.begin(), fs.end(), [&](const size_t f) { return leads_out(v, f); }))
        return false;
    // An edge with a point beyond the level set: the mesh is too coarse to show it, and a finer one
    // lets v reach it.
    for (const size_t f : fs)
        if (open_cell(f) && !forbidden_in_gap(f))
            for (const E2& e : m_scaffold.edges_of(m_scaffold.sorted_tri(f)))
                if (m_operation.reaches_beyond(e)) return false;
    return true;
}

double Growth2d::worst_energy()
{
    double worst = 0;
    for (const size_t f : m_scaffold.all_fids()) {
        double& q = m_mesh.m_face_attribute[f].m_quality;
        q = m_mesh.get_quality(m_mesh.oriented_tri_vids(f));
        worst = std::max(worst, q);
    }
    return worst;
}

bool Growth2d::exit_test()
{
    const double worst = worst_energy();
    // Without the remeshing no triangle gets a better shape, so none is asked for.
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

void Growth2d::stall_test(Stall& s, const double worst)
{
    if (s.cooldown > 0) {
        --s.cooldown;
    } else if (s.worst > 0. && m_mesh.optimization_stalled(s.worst, worst)) {
        m_mesh.refine_sizing_around_worst(worst);
        s.cooldown = m_mesh.m_params.stuck_refine_cooldown;
    }
    s.worst = worst;
}

// As in 3D.
void Growth2d::stall_test_remeshed()
{
    const double worst = worst_energy();
    m_remeshed_good = worst <= m_mesh.m_params.stop_energy;
    if (m_remeshed_good) return;
    m_stall_grown.worst = 0.;
    stall_test(m_stall_remeshed, worst);
}

void Growth2d::leave_out(const size_t v)
{
    std::vector<size_t> fs = m_scaffold.fids_at(v);
    std::erase_if(fs, [&](const size_t f) {
        return m_scaffold.inO_f(f) || !m_scaffold.allowed_f(f);
    });
    if (fs.empty() && m_scaffold.label_v(v) == 1) return;
    const bool touching = std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
        return m_scaffold.touched(v, f) ||
               (open_cell(f) && gap_kind(f, true) == GapKind::ChangesTopology);
    });
    FrontCounts::LeftOut& x = fs.empty()                   ? m_front.no_cell
                              : m_scaffold.label_v(v) == 1 ? m_front.of_input
                              : touching                   ? m_front.touching
                                                           : m_front.at_forbidden;
    ++x.n;
    x.farthest = std::max(x.farthest, m_operation.distance_off_v(v));
}

std::vector<std::vector<size_t>> Growth2d::places_off()
{
    m_gap_memo.clear();
    m_component_memo.clear();
    std::vector<std::vector<size_t>> places;
    for (const E2& e : m_scaffold.front_edges())
        if (past_max_tol(m_operation.edge_rule(e))) places.push_back(m_scaffold.fids_at(e));
    m_front = FrontCounts();
    m_front.past = places.size();
    for (const size_t v : m_scaffold.all_vids()) {
        if (!m_scaffold.on_front(v)) continue;
        ++m_front.vertices;
        if (m_operation.off_level_set(v) && (!unreachable(v) || gap_cut_due(v).n > 0)) {
            places.push_back(m_scaffold.fids_at(v));
            m_front.farthest_off = std::max(m_front.farthest_off, m_operation.distance_off_v(v));
        } else if (m_operation.f_at(v).side != grow_exact::Side::OnLevelSet) {
            leave_out(v);
        }
    }
    m_front.off = places.size() - m_front.past;
    return places;
}

bool Growth2d::refine_sizing()
{
    std::vector<std::vector<size_t>> places;
    for (const size_t v : m_redo_vs) places.push_back(m_scaffold.fids_at(v));
    if (places.empty()) {
        places = places_off();
        // Without the remeshing nothing reads the sizing: no place off is excused by it.
        if (!m_mesh.m_offset_params.remeshing_during_optim) return !places.empty();
    }
    const double floor = m_l / m_mesh.m_params.l; // the target length l
    std::set<size_t> lower;
    for (const auto& fs : places)
        for (const size_t f : fs)
            for (const size_t v : m_mesh.oriented_tri_vids(f))
                if (m_mesh.m_vertex_attribute[v].m_sizing_scalar > floor) lower.insert(v);
    for (const size_t v : lower) {
        double& s = m_mesh.m_vertex_attribute[v].m_sizing_scalar;
        s = std::max(sizing_factor * s, floor);
    }
    grade_sizing(lower);
    return !m_redo_vs.empty() || !lower.empty();
}

// utils::gradation_smooth_sizing() without its stop at 1: init_sizing() sets larger scalars.
void Growth2d::grade_sizing(const std::set<size_t>& from)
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

// As in 3D.
size_t Growth2d::tag_output()
{
    std::vector<size_t> piece;
    std::vector<std::set<size_t>> groups(m_mesh.flood_fill(&piece)); // of the I in each piece of O
    for (const size_t v : m_scaffold.all_vids())
        if (m_scaffold.label_v(v) == 1)
            groups[piece[v]].insert(size_t(m_mesh.m_vertex_extra[v].offset));
    std::vector<size_t> entries(m_mesh.tri_capacity(), 0);
    size_t n = 0;
    for (const size_t f : m_scaffold.all_fids()) {
        if (m_scaffold.label_f(f) != 2) continue;
        ++n;
        if (m_scaffold.group().size() == 1) continue;
        const auto q = m_mesh.oriented_tri_vids(f);
        Vector2d c = Vector2d::Zero();
        for (const size_t v : q) c += m_scaffold.position(v) / 3;
        double least = inf;
        for (size_t k = 0; k < m_scaffold.group().size(); ++k) {
            if (!groups[piece[q[0]]].count(m_scaffold.group()[k])) continue;
            const double d = m_mesh.side_distance(k, c);
            if (d < least) entries[f] = k;
            least = std::min(d, least);
        }
    }
    m_mesh.set_offset_tri_tags(entries);
    m_mesh.release_covered_edge_tags();
    m_mesh.untrack_covered_boundaries();
    return n;
}

void TopoOffsetTriMesh::t_ops_grow()
{
    if (!m_band_exact)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the band integral is not built");
    Growth2d(*this).run();
}

bool Growth2d::operate(const size_t s)
{
    // A new simplex takes the permission of the one it lies in. But a forbidden edge with a beyond
    // end does not count (permission_counts()), and the part of it that its root cut leaves on this
    // side of the level set does, so a gap cut can be due now. Then s claims nothing yet:
    // after_operation() queues it again, and it is taken for the gap cut.
    if (m_operation.cut_star(s) && gap_cut_due(s).n > 0) return false;
    const bool claim = !m_operation.beyond(s);
    const std::vector<size_t> T = m_operation.cells_to_relabel(s, claim);
    return !T.empty() && m_scaffold.relabel(T, claim);
}

// A triangle inverted in its rounded positions only is no failure. After a failure the run stops at
// once; the mesh is written if undoing the trial under way removes the triangle, else the check at
// the end of the component throws.
bool Growth2d::positively_oriented()
{
    std::set<size_t> fs;
    for (size_t v = m_oriented_from; v < m_mesh.vert_capacity(); ++v)
        if (m_scaffold.is_live(v))
            for (const size_t f : m_scaffold.fids_at(v)) fs.insert(f);
    m_oriented_from = m_mesh.vert_capacity();
    std::vector<size_t> inverted;
    for (const size_t f : fs)
        if (m_mesh.is_inverted(f)) inverted.push_back(f);
    if (inverted.empty()) return true;
    logger().error(
        "\t[grow] round {}: {} triangles not positively oriented, e.g. {}; the run stops",
        m_round,
        inverted.size(),
        fmt::join(m_mesh.oriented_tri_vids(inverted[0]), " "));
    return false;
}

GapCut Growth2d::gap_cut_due(const size_t s)
{
    return m_scaffold.gap_cut_due(s, m_operation.beyond_in_star(s));
}

bool Growth2d::gap_cut(const size_t s)
{
    return m_scaffold.gap_cut(s, m_operation.beyond_in_star(s));
}

void Growth2d::write_frame(const std::string& path)
{
    const std::vector<size_t> vs = m_scaffold.all_vids();
    Eigen::VectorXd f(vs.size());
    for (size_t i = 0; i < vs.size(); ++i) f[i] = m_operation.dist(vs[i]);
    m_scaffold.write_frame(path, f);
}

std::set<size_t> Growth2d::reachable_folds(const std::vector<size_t>& vs)
{
    std::set<size_t> folds = m_scaffold.folds_among(vs);
    std::erase_if(folds, [&](const size_t v) {
        const std::vector<size_t> fs = m_scaffold.fids_at(v);
        return std::any_of(fs.begin(), fs.end(), [&](const size_t f) {
            return forbidden_in_gap(f) || (open_cell(f) && gap_kind(f) == GapKind::Forbidden);
        });
    });
    return folds;
}

FoldCounts Growth2d::folds_left()
{
    const std::set<size_t> all = m_scaffold.folds_among(m_scaffold.all_vids());
    std::set<size_t> made; // the vertices of the front edges that are on no boundary of the input
    for (const E2& e : m_scaffold.front_edges())
        if (!m_mesh.edge_is_region(m_scaffold.eid_of(e))) made.insert(e.begin(), e.end());
    const std::set<size_t> counted = reachable_folds({all.begin(), all.end()});
    FoldCounts n;
    for (const size_t v : all) {
        if (!made.count(v))
            ++n.on_input;
        else if (counted.count(v))
            ++n.others;
        else
            ++n.at_forbidden;
    }
    return n;
}

} // namespace wmtk::components::topological_offset
