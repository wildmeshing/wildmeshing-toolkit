#include "Growth.hpp"

#include <igl/Timer.h>
#include <wmtk/utils/VectorUtils.h>
#include <wmtk/utils/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>

namespace {
constexpr double inf = std::numeric_limits<double>::infinity();
} // namespace

namespace wmtk::components::topological_growth {

template <int D>
Growth<D>::Growth(Mesh& mesh)
    : m_mesh(mesh)
    , m_scaffold(mesh)
    , m_operation(mesh, m_scaffold)
    , m_l(mesh.m_offset_params.min_edge_length)
{
    m_mesh.m_growth = &m_operation;
    m_scaffold.label_input();
    m_scaffold.add_input_envelope();
    m_scaffold.read_features();
}

template <int D>
void Growth<D>::init_sizing()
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

template <int D>
void Growth<D>::run()
{
    const Parameters& params = m_mesh.m_offset_params;
    write_frame("start");
    m_scaffold.check_input();
    init_sizing();
    const std::vector<size_t> vs = m_scaffold.all_vids();
    logger().info(
        "\t[grow] start ({}D): delta {:.6g}, tol {:.3g}, l {:.3g}, max_tol {}, front vertices {}",
        D,
        m_operation.delta(),
        m_operation.tau(),
        m_l,
        params.use_max_tol ? fmt::format("{:.3g}", params.max_tol) : "off",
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
        write_frame(fmt::format("r{}_growth", m_round));
        log.folds = log.folds_after = m_mesh.count_folds();
        // After an undone pass from I in any case: the pass needs a finer start, and O is I.
        const bool remeshes = params.remeshing_during_optim || !m_redo_vs.empty();
        if (!m_stopped && !log.done && remeshes) {
            timer.start();
            remesh();
            if (m_redo_vs.empty()) stall_test_remeshed();
            log.t_remesh = timer.getElapsedTimeInSec();
            write_frame(fmt::format("r{}_remeshing", m_round));
            log.folds_after = m_mesh.count_folds();
        }
        log_round(m_round, log, D);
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
    write_frame("end");
    warn_of_faults(m_front, left, tag_output(), D);
    m_mesh.warn_if_offset_reaches_domain_boundary();
    if (!m_mesh.m_converged && params.throw_on_nonconvergence)
        log_and_throw_error(
            "The offset did not converge and throw_on_nonconvergence is set; see the "
            "warnings above");
    m_mesh.consolidate_mesh();
}

template <int D>
void Growth<D>::grow()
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
    if (m_redo_vs.empty() && m_round > 1) trials();
    max_tol_cuts();
}

template <int D>
void Growth<D>::keep_star(const size_t s)
{
    m_star = m_scaffold.link(s);
    m_star.push_back(s);
    m_star_vcap = m_mesh.vert_capacity();
    if (m_trial.on) m_trial.changed.insert(m_star.begin(), m_star.end());
}

template <int D>
void Growth<D>::after_operation(const bool relabelled)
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

template <int D>
typename Growth<D>::Taken& Growth<D>::taken(const size_t v)
{
    if (v >= m_taken.size()) m_taken.resize(m_mesh.vert_capacity());
    return m_taken[v];
}

template <int D>
void Growth<D>::queue1(const size_t v)
{
    if (!std::exchange(taken(v).queued, true)) m_queue1.insert(m_operation.key(v));
}

template <int D>
bool Growth<D>::may_take(const size_t s)
{
    const auto& f = m_operation.f_at(s);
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
    const auto [es, fs] = m_scaffold.front_simplices({s});
    return std::any_of(
               es.begin(),
               es.end(),
               [&](const E2& e) { return (e[0] == s || e[1] == s) && m_operation.past(e); }) ||
           std::any_of(fs.begin(), fs.end(), [&](const Facet& x) { return m_operation.past(x); });
}

// Where two parts of the front are nearer than l, no vertex can claim the gap as a whole: O enters
// it cell by cell from where the parts meet. Only the vertices around a claim are asked again.
template <int D>
bool Growth<D>::partial_takes(const size_t s)
{
    if (!m_scaffold.on_front(s) || m_operation.beyond(s) || !m_operation.off_level_set(s) ||
        !may_take(s))
        return false;
    std::map<size_t, std::vector<size_t>> at; // the cells of the gaps at s, by their vertices
    for (const size_t c : m_scaffold.cells_at(s)) {
        const std::vector<size_t>& seen = at[s];
        if (!open_cell(c) || std::find(seen.begin(), seen.end(), c) != seen.end()) continue;
        std::vector<size_t> gap;
        if (gap_kind(c, false, &gap) != GapKind::Fillable) continue;
        for (const size_t c2 : gap)
            for (const size_t v : m_scaffold.sorted_cell(c2)) at[v].push_back(c2);
    }
    Queue vs, next;
    for (const auto& [v, cells] : at) {
        m_queue3.erase(m_operation.key(v)); // it would find the gap as this leaves it
        if (m_scaffold.inO_v(v)) vs.insert(m_operation.key(v));
    }
    bool claimed = false;
    for (; !vs.empty(); vs = std::exchange(next, {}))
        for (const auto& [f2, v] : vs)
            for (const size_t c : at[v]) {
                if (m_stopped || m_scaffold.inO_cell(c) || !m_scaffold.claimable(v, c) ||
                    gap_cut_due(v).n > 0)
                    continue;
                keep_star(v);
                const bool done = m_scaffold.relabel({c}, true);
                after_operation(done);
                if (!done) continue;
                claimed = true;
                for (const size_t w : m_scaffold.sorted_cell(c))
                    for (const size_t c2 : m_scaffold.cells_at(w))
                        for (const size_t x : m_scaffold.sorted_cell(c2))
                            if (at.count(x) && m_scaffold.inO_v(x)) next.insert(m_operation.key(x));
            }
    return claimed;
}

template <int D>
void Growth<D>::empty_queue1()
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
                return last.at >= m_scaffold.cells_changed(v);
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

template <int D>
void Growth<D>::grow_front()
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

template <int D>
void Growth<D>::first_pass()
{
    trial_begin(m_scaffold.all_cells(), inf);
    m_trial.on = false; // every front vertex may be taken
    m_operation.read_ahead_of_pass();
    for (const size_t v : m_scaffold.all_vids())
        if (m_scaffold.on_front(v)) queue1(v);
    m_from_input = true;
    grow_front();
    m_from_input = false;
    m_gap_memo.clear();
    std::vector<Vector> folds; // the middles of the folds it made
    if (!m_stopped) {
        const std::vector<size_t> vs = m_scaffold.all_vids();
        // A vertex the pass made does not count: the undo removes it and its place to refine.
        for (const size_t v : vs)
            if (v < m_trial.first_vertex && m_operation.off_level_set(v) && !unreachable(v))
                m_redo_vs.push_back(v);
        for (const FoldPlace& x :
             reachable_folds(m_scaffold.fold_places(vs, m_scaffold.front_simplices(vs)))) {
            if (m_folds_before.count(x)) continue;
            folds.push_back(Vector::Zero());
            for (const size_t v : x) folds.back() += m_scaffold.position(v) / (D - 1);
        }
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
    for (const Cell& c : m_scaffold.cells_at_points(folds))
        m_redo_vs.insert(m_redo_vs.end(), c.begin(), c.end());
}

template <int D>
void Growth<D>::copy_all()
{
    const std::vector<size_t> vs = m_scaffold.all_vids(), cs = m_scaffold.all_cells();
    const std::vector<size_t> off = m_operation.all_off_level_set();
    m_off_before = {off.begin(), off.end()};
    m_mesh.copy_vertex(m_before, vs.back(), false); // makes room for all
    m_mesh.copy_cell(m_before, cs.back(), false);
    const size_t chunk = Mesh::kDiagnosticChunk;
    m_mesh.diagnostic_parallel_for(vs.size(), chunk, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i) m_mesh.copy_vertex(m_before, vs[i], false);
    });
    m_mesh.diagnostic_parallel_for(cs.size(), chunk, [&](const size_t begin, const size_t end) {
        for (size_t i = begin; i < end; ++i) m_mesh.copy_cell(m_before, cs[i], false);
    });
    m_gap_memo.clear();
    m_folds_before = reachable_folds(m_scaffold.fold_places(vs, m_scaffold.front_simplices(vs)));
}

template <int D>
void Growth<D>::trial_begin(const std::vector<size_t>& cells, const double distance_off)
{
    m_trial = Trial();
    m_trial.on = true;
    m_trial.distance_off = distance_off;
    m_trial.first_vertex = m_mesh.vert_capacity();
    m_operation.clear_cut_points();
    m_trial.first_cell = m_scaffold.cell_capacity();
    for (const size_t c : cells)
        for (const size_t v : m_scaffold.vids(c)) m_trial.around.insert(v);
    m_trial.changed = m_trial.around;
}

template <int D>
template <size_t N>
bool Growth<D>::was_on_front(const std::array<size_t, N>& x)
{
    if (std::any_of(x.begin(), x.end(), [&](const size_t v) { return v >= m_trial.first_vertex; }))
        return false;
    size_t in = 0, off = 0; // its cells in O and off O then
    for (const size_t c : m_before.cells_at(x[0])) {
        const Cell& q = m_before.vids(c);
        if (std::all_of(x.begin(), x.end(), [&](const size_t v) {
                return std::find(q.begin(), q.end(), v) != q.end();
            }))
            ++(m_before.inO(c) ? in : off);
    }
    return Mesh::Copy::on_front(in, off);
}

template <int D>
bool Growth<D>::trial_ok()
{
    std::vector<size_t> vs;
    for (const size_t v : m_trial.changed)
        if (m_scaffold.is_live(v)) vs.push_back(v);
    const auto left = [&](const size_t v) {
        return m_operation.off_level_set(v) && !unreachable(v);
    };
    for (const size_t v : vs) {
        if (m_off_before.count(v) || !left(v)) continue;
        if (m_trial.vertex < 0 ||
            m_operation.distance_off(v) > m_trial.vertex_off - min_trial_gain * m_operation.tau())
            return false;
        m_trial.left_off.push_back(v);
    }
    if (m_trial.vertex >= 0 && m_scaffold.is_live(size_t(m_trial.vertex)) &&
        left(size_t(m_trial.vertex)))
        return false;
    const auto front = m_operation.front_simplices(vs);
    // A max_tol cut makes no front simplex as far off as the one cut, and no edge from an old front
    // vertex shorter than l: so only finitely many are kept.
    for (const E2& e : front.first) {
        if (m_operation.distance_off(e) >= m_trial.distance_off && !was_on_front(e)) return false;
        if (m_trial.vertex < 0 && e[0] < m_trial.first_vertex && e[1] >= m_trial.first_vertex &&
            (m_scaffold.position(e[0]) - m_scaffold.position(e[1])).norm() < m_l)
            return false;
    }
    for (const Facet& f : front.second)
        if (m_operation.distance_off(f) >= m_trial.distance_off && !was_on_front(f)) return false;
    const std::vector<FoldPlace> places = m_scaffold.fold_places(vs, front);
    const std::set<FoldPlace> folds = reachable_folds(places);
    if (!set_includes(m_folds_before, folds)) return false;
    for (const FoldPlace& x : places) m_folds_before.erase(x);
    m_folds_before.insert(folds.begin(), folds.end());
    return true;
}

template <int D>
void Growth<D>::grow_trial()
{
    grow_front();
    while (!m_stopped && cut_at_new_folds()) grow_front();
}

// Two front edges from one vertex, almost in line, both past max_tol: the cut of either alone folds
// the front at the other, so the trial cuts at the folds it made.
template <>
bool Growth<3>::cut_at_new_folds()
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
        for (const Facet& f : m_scaffold.facets_at(fold))
            if (m_scaffold.front_facet(f))
                for (const E2& e : m_scaffold.edges_of(f))
                    if (m_operation.past(e) && was_on_front(e)) due.push_back(e);
    }
    m_gap_memo.clear();
    vector_unique(due);
    for (const E2& e : due) {
        for (const size_t c : m_scaffold.cells_at(e))
            for (const size_t v : m_scaffold.vids(c)) {
                m_trial.changed.insert(v);
                m_trial.around.insert(v);
            }
        const size_t m = m_operation.cut(e);
        if (m_scaffold.on_front(m)) queue1(m);
    }
    m_stopped = !positively_oriented();
    return !due.empty();
}

// A front vertex of 2D has no two such edges.
template <>
bool Growth<2>::cut_at_new_folds()
{
    return false;
}

template <int D>
std::vector<size_t> Growth<D>::trial_cells(const std::vector<size_t>& vs)
{
    std::vector<size_t> cells;
    for (const size_t v : vs) {
        const std::vector<size_t> now = m_scaffold.cells_at(v);
        cells.insert(cells.end(), now.begin(), now.end());
        if (v >= m_trial.first_vertex) continue;
        const std::vector<size_t>& before = m_before.cells_at(v);
        cells.insert(cells.end(), before.begin(), before.end());
    }
    vector_unique(cells);
    return cells;
}

template <int D>
bool Growth<D>::trial_end(const TrialEnd how)
{
    m_trial.on = false;
    for (size_t v = m_trial.first_vertex; v < m_mesh.vert_capacity(); ++v)
        m_trial.changed.insert(v);
    m_gap_memo.clear();
    const bool keep = how == TrialEnd::Keep || (how == TrialEnd::Test && trial_ok());
    // The cells at the vertices of the cells at the changed vertices, before and after: the record
    // of a lower simplex is at its lowest cell, which may be one ring further out.
    std::vector<size_t> vs(m_trial.changed.begin(), m_trial.changed.end());
    for (const size_t c : trial_cells(vs)) {
        for (const size_t v : m_scaffold.vids(c)) vs.push_back(v);
        if (c < m_trial.first_cell)
            for (const size_t v : m_before.vids(c)) vs.push_back(v);
    }
    vector_unique(vs);
    const std::vector<size_t> cells = trial_cells(vs);
    if (keep) {
        for (const size_t v : vs) {
            m_mesh.copy_vertex(m_before, v, false);
            const bool off = m_scaffold.is_live(v) && m_operation.off_level_set(v);
            if (!off) m_off_before.erase(v);
            if (off && how == TrialEnd::Keep) m_off_before.insert(v);
        }
        m_off_before.insert(m_trial.left_off.begin(), m_trial.left_off.end());
        for (const size_t c : cells)
            m_mesh.copy_cell(m_before, c, false); // a cell made is at a vertex made
        return true;
    }
    m_gap_memo.clear();
    m_scaffold.changed_at(vs);
    for (const size_t v : vs)
        if (v < m_trial.first_vertex) m_mesh.copy_vertex(m_before, v, true);
    for (const size_t c : cells)
        if (c < m_trial.first_cell) m_mesh.copy_cell(m_before, c, true);
    m_mesh.remove_from(m_trial.first_vertex, m_trial.first_cell); // the trial's own
    return false;
}

template <int D>
bool Growth<D>::try_vertex(const size_t v, const bool all)
{
    const auto id = [&](const size_t w) { return std::vector<size_t>(all ? 2 : 1, w); };
    if (was_undone(id(v))) return false;
    trial_begin(m_scaffold.cells_at(v), inf);
    m_trial.vertex = long(v);
    m_trial.vertex_off = m_operation.distance_off(v);
    m_trial.takes_all = all;
    m_trial.taken = {v};
    queue1(v);
    grow_trial();
    if (trial_end()) return true;
    for (const size_t w : m_trial.taken) m_undone_cuts[id(w)] = cells_around(id(w));
    return false;
}

template <int D>
void Growth<D>::trials()
{
    for (bool again = true; again && !m_stopped;) {
        again = false;
        std::vector<std::pair<double, size_t>> farthest_first;
        for (const size_t v : m_off_before)
            farthest_first.emplace_back(-m_operation.distance_off(v), v);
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
            // The gap cut is kept in any case: it changes no label.
            trial_begin(m_scaffold.cells_at(v), inf);
            keep_star(v);
            again = gap_cut(v) || again;
            trial_end(TrialEnd::Keep);
        }
    }
}

template <int D>
bool Growth<D>::was_undone(const std::vector<size_t>& x)
{
    const auto it = m_undone_cuts.find(x);
    return it != m_undone_cuts.end() && it->second == cells_around(x);
}

template <int D>
std::vector<size_t> Growth<D>::cells_around(const std::vector<size_t>& x)
{
    std::vector<size_t> cells; // 2 c + 1 for a cell c of O, 2 c for any other
    for (const size_t v : x)
        for (const size_t c : m_scaffold.cells_at(v))
            cells.push_back(2 * c + size_t(m_scaffold.inO_cell(c)));
    return cells;
}

template <int D>
bool Growth<D>::grows_at(const std::vector<size_t>& cells)
{
    return std::any_of(cells.begin(), cells.end(), [&](const size_t c) {
        const Cell q = m_scaffold.vids(c);
        return std::any_of(q.begin(), q.end(), [&](const size_t v) {
            return m_scaffold.on_front(v) && may_take(v);
        });
    });
}

template <int D>
template <size_t N>
bool Growth<D>::max_tol_cut(const std::array<size_t, N>& x)
{
    const std::vector<size_t> cells = m_scaffold.cells_at(x), id(x.begin(), x.end());
    if (!grows_at(cells) || was_undone(id)) return false;
    trial_begin(cells, m_operation.distance_off(x));
    const size_t m = m_operation.cut(x);
    m_stopped = !positively_oriented();
    if (!m_stopped) {
        if (m_scaffold.on_front(m)) queue1(m);
        grow_trial();
    }
    if (trial_end()) return true;
    m_undone_cuts[id] = cells_around(id);
    return false;
}

template <int D>
bool Growth<D>::max_tol_sweep()
{
    const auto grows = [&](const Facet& f) {
        return m_scaffold.front_facet(f) && grows_at(m_scaffold.cells_at(f));
    };
    const auto farther = [&](const E2& x, const E2& y) {
        const double a = m_operation.distance_off(x), b = m_operation.distance_off(y);
        return a != b ? a > b : x < y;
    };
    // An edge waits for a farther one of a front facet at it: in 2D for none.
    const auto waits = [&](const E2& e) {
        for (const Facet& f : m_scaffold.facets_at(e)) {
            if (!m_scaffold.front_facet(f)) continue;
            for (const E2& x : m_scaffold.edges_of(f))
                if (x != e && farther(x, e) && m_operation.past(x) && !was_undone({x[0], x[1]}))
                    return true;
        }
        return false;
    };
    auto [es, fs] = m_operation.front_simplices(m_scaffold.all_vids());
    std::erase_if(es, [&](const E2& e) {
        if (!m_operation.past(e)) return true;
        const auto at = m_scaffold.facets_at(e);
        return std::none_of(at.begin(), at.end(), grows);
    });
    std::erase_if(fs, [&](const Facet& f) { return !m_operation.past(f) || !grows(f); });
    std::sort(es.begin(), es.end(), farther);
    bool kept = false;
    for (const E2& e : es)
        if (!m_stopped && !waits(e) && max_tol_cut(e)) kept = true;
    for (const Facet& f : fs)
        if (!m_stopped && max_tol_cut(f)) kept = true;
    return kept;
}

template <int D>
void Growth<D>::max_tol_cuts()
{
    size_t past_before = std::numeric_limits<size_t>::max();
    for (int sweep = 1; !m_stopped && m_redo_vs.empty(); ++sweep) {
        const bool kept = max_tol_sweep();
        const auto [es, fs] = m_operation.front_simplices(m_scaffold.all_vids());
        size_t past = 0;
        for (const Facet& f : fs) past += m_operation.past(f);
        for (const E2& e : es) past += m_operation.past(e);
        if (past >= std::exchange(past_before, past) || !kept) break;
        if (sweep >= max_sweeps) {
            logger().warn("\t[grow] round {}: {} sweeps of max_tol cuts, no more", m_round, sweep);
            break;
        }
    }
}

template <int D>
bool Growth<D>::open_cell(const size_t c)
{
    if (m_scaffold.inO_cell(c)) return false;
    const Cell q = m_scaffold.vids(c);
    if (!m_scaffold.allowed_cell(c) && std::any_of(q.begin(), q.end(), [&](const size_t v) {
            return m_operation.f_at(v).side == grow_exact::Side::Inside;
        }))
        return true;
    return std::none_of(q.begin(), q.end(), [&](const size_t v) { return m_operation.beyond(v); });
}

template <int D>
bool Growth<D>::forbidden_in_gap(const size_t c)
{
    if (m_scaffold.inO_cell(c)) return false;
    if (!m_scaffold.allowed_cell(c)) return true;
    const Cell q = m_scaffold.vids(c);
    if (m_operation.has_forbidden() &&
        std::any_of(q.begin(), q.end(), [&](const size_t v) { return m_operation.beyond(v); }))
        return false;
    return m_scaffold.has_forbidden_face(c);
}

template <int D>
GapKind
Growth<D>::gap_kind(const size_t c0, const bool only_allowed, std::vector<size_t>* const gap)
{
    const auto key = [&](const size_t c) { return 2 * c + size_t(only_allowed); };
    if (const auto it = m_gap_memo.find(key(c0));
        it != m_gap_memo.end() && (!gap || it->second != GapKind::Fillable))
        return it->second;
    std::vector<size_t> q{c0};
    std::set<size_t> in_gap{c0};
    typename Scaffold::Simplices off; // the gap's lower simplices, none of them in O
    GapKind kind = GapKind::Fillable;
    for (size_t i = 0; i < q.size() && kind != GapKind::Forbidden; ++i) {
        const auto it = m_gap_memo.find(key(q[i]));
        if ((it != m_gap_memo.end() && it->second == GapKind::Forbidden) || forbidden_in_gap(q[i]))
            kind = GapKind::Forbidden;
        for (const size_t c : m_scaffold.add_simplices_off(q[i], off))
            if (!in_gap.count(c) && open_cell(c) && (!only_allowed || m_scaffold.allowed_cell(c))) {
                in_gap.insert(c);
                q.push_back(c);
            }
    }
    if (kind == GapKind::Fillable && !m_scaffold.gap_keeps_topology(off, q))
        kind = GapKind::ChangesTopology;
    for (const size_t c : q) m_gap_memo[key(c)] = kind;
    if (gap) *gap = q;
    return kind;
}

template <int D>
bool Growth<D>::leads_out(const size_t s, const size_t c)
{
    if (m_scaffold.inO_cell(c) || !m_scaffold.allowed_cell(c)) return false;
    if (open_cell(c)) { // no second walk over a gap with no forbidden cell: it is the same one
        const GapKind kind = gap_kind(c);
        return kind == GapKind::Fillable ||
               (kind == GapKind::Forbidden && gap_kind(c, true) == GapKind::Fillable);
    }
    // The cut at the level set parts s from the faces off s with a beyond vertex.
    const auto stays = [&](const auto& x) {
        return std::find(x.begin(), x.end(), s) != x.end() ||
               std::none_of(x.begin(), x.end(), [&](const size_t v) {
                   return m_operation.beyond(v);
               });
    };
    const Cell q = m_scaffold.sorted_cell(c);
    for (const size_t v : q)
        if (stays(std::array<size_t, 1>{{v}}) &&
            (!m_scaffold.allowed_v(v) || m_scaffold.touched_v(s, v)))
            return false;
    for (const E2& e : m_scaffold.edges_of(q))
        if (stays(e) && (!m_scaffold.allowed_e(e) || m_scaffold.touched_e(s, e))) return false;
    for (const Facet& f : m_scaffold.facets_of(q))
        if (stays(f) && !m_scaffold.allowed_facet(f)) return false;
    return true;
}

// A forbidden region behind the front is a gap that O cannot fill, but it does not block the
// allowed cells beside it: only leads_out() tells.
template <int D>
bool Growth<D>::unreachable(const size_t v)
{
    if (m_operation.beyond(v)) return false; // O can give up the cells at it
    const std::vector<size_t> cells = m_scaffold.cells_at(v);
    if (std::none_of(cells.begin(), cells.end(), [&](const size_t c) {
            return open_cell(c) && gap_kind(c) != GapKind::Fillable;
        }))
        return false;
    if (std::any_of(cells.begin(), cells.end(), [&](const size_t c) { return leads_out(v, c); }))
        return false;
    // An edge with a point beyond the level set: a finer mesh lets v reach it.
    for (const size_t c : cells)
        if (open_cell(c) && !forbidden_in_gap(c))
            for (const E2& e : m_scaffold.edges_of(m_scaffold.sorted_cell(c)))
                if (m_operation.reaches_beyond(e)) return false;
    return true;
}

template <int D>
double Growth<D>::worst_energy()
{
    const std::vector<size_t> cells = m_scaffold.all_cells();
    std::vector<double> energies(cells.size());
    m_mesh.diagnostic_parallel_for(
        cells.size(),
        Mesh::kDiagnosticChunk,
        [&](const size_t begin, const size_t end) {
            for (size_t i = begin; i < end; ++i) energies[i] = m_mesh.read_energy(cells[i]);
        });
    double worst = 0;
    for (const double x : energies) worst = std::max(worst, x);
    return worst;
}

template <int D>
bool Growth<D>::exit_test()
{
    const double worst = worst_energy();
    // Without the remeshing no cell gets a better shape, so none is asked for.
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

template <int D>
void Growth<D>::stall_test(Stall& s, const double worst)
{
    if (s.cooldown > 0) {
        --s.cooldown;
    } else if (s.worst > 0. && m_mesh.optimization_stalled(s.worst, worst)) {
        m_mesh.refine_sizing_around_worst(worst);
        s.cooldown = m_mesh.m_params.stuck_refine_cooldown;
    }
    s.worst = worst;
}

// Reads the worst cell the remeshing leaves: one Growth just made may be gone after it. If none is
// above stop_energy, exit_test() reads Growth's. The two meshes' readings are never compared.
template <int D>
void Growth<D>::stall_test_remeshed()
{
    const double worst = worst_energy();
    m_remeshed_good = worst <= m_mesh.m_params.stop_energy;
    if (m_remeshed_good) return;
    m_stall_grown.worst = 0.;
    stall_test(m_stall_remeshed, worst);
}

template <int D>
void Growth<D>::leave_out(const size_t v)
{
    std::vector<size_t> cells = m_scaffold.cells_at(v);
    std::erase_if(cells, [&](const size_t c) {
        return m_scaffold.inO_cell(c) || !m_scaffold.allowed_cell(c);
    });
    if (cells.empty() && m_scaffold.label_v(v) == 1) return;
    const bool touching = std::any_of(cells.begin(), cells.end(), [&](const size_t c) {
        return m_scaffold.touched(v, c) ||
               (open_cell(c) && gap_kind(c, true) == GapKind::ChangesTopology);
    });
    FrontCounts::LeftOut& x = cells.empty()                ? m_front.no_cell
                              : m_scaffold.label_v(v) == 1 ? m_front.of_input
                              : touching                   ? m_front.touching
                                                           : m_front.at_forbidden;
    ++x.n;
    x.farthest = std::max(x.farthest, m_operation.distance_off(v));
}

template <int D>
std::vector<std::vector<size_t>> Growth<D>::places_off()
{
    m_gap_memo.clear();
    m_scaffold.forget_changes();
    const auto [es, fs] = m_operation.front_simplices(m_scaffold.all_vids());
    std::vector<std::vector<size_t>> places;
    for (const E2& e : es)
        if (m_operation.past(e)) places.push_back(m_scaffold.cells_at(e));
    for (const Facet& f : fs)
        if (m_operation.past(f)) places.push_back(m_scaffold.cells_at(f));
    m_front = FrontCounts();
    m_front.past = places.size();
    for (const size_t v : m_scaffold.all_vids()) {
        if (!m_scaffold.on_front(v)) continue;
        ++m_front.vertices;
        if (m_operation.off_level_set(v) && (!unreachable(v) || gap_cut_due(v).n > 0)) {
            places.push_back(m_scaffold.cells_at(v));
            m_front.farthest_off = std::max(m_front.farthest_off, m_operation.distance_off(v));
        } else if (m_operation.f_at(v).side != grow_exact::Side::OnLevelSet) {
            leave_out(v);
        }
    }
    m_front.off = places.size() - m_front.past;
    return places;
}

template <int D>
bool Growth<D>::refine_sizing()
{
    std::vector<std::vector<size_t>> places;
    for (const size_t v : m_redo_vs) places.push_back(m_scaffold.cells_at(v));
    if (places.empty()) {
        places = places_off();
        // Without the remeshing nothing reads the sizing: no place off is excused by it.
        if (!m_mesh.m_offset_params.remeshing_during_optim) return !places.empty();
    }
    const double floor = m_l / m_mesh.m_params.l; // the target length l
    std::set<size_t> lower;
    for (const std::vector<size_t>& cells : places)
        for (const size_t c : cells)
            for (const size_t v : m_scaffold.vids(c))
                if (m_mesh.m_vertex_attribute[v].m_sizing_scalar > floor) lower.insert(v);
    for (const size_t v : lower) {
        double& s = m_mesh.m_vertex_attribute[v].m_sizing_scalar;
        s = std::max(sizing_factor * s, floor);
    }
    grade_sizing(lower);
    return !m_redo_vs.empty() || !lower.empty();
}

// utils::gradation_smooth_sizing() without its stop at 1: init_sizing() sets larger scalars.
template <int D>
void Growth<D>::grade_sizing(const std::set<size_t>& from)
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

// With several entries in a piece of O, as their inputs touch, the nearest input decides; of two as
// near the first entry.
template <int D>
size_t Growth<D>::tag_output()
{
    std::vector<size_t> piece;
    std::vector<std::set<size_t>> groups(m_mesh.flood_fill(&piece)); // of the I in each piece of O
    for (const size_t v : m_scaffold.all_vids())
        if (m_scaffold.label_v(v) == 1)
            groups[piece[v]].insert(size_t(m_mesh.m_vertex_extra[v].offset));
    std::vector<size_t> entries(m_scaffold.cell_capacity(), 0);
    size_t n = 0;
    for (const size_t c : m_scaffold.all_cells()) {
        if (m_scaffold.label_cell(c) != 2) continue;
        ++n;
        if (m_scaffold.group().size() == 1) continue;
        const Cell q = m_scaffold.vids(c);
        Vector center = Vector::Zero();
        for (const size_t v : q) center += m_scaffold.position(v) / (D + 1);
        double least = inf;
        for (size_t k = 0; k < m_scaffold.group().size(); ++k) {
            if (!groups[piece[q[0]]].count(m_scaffold.group()[k])) continue;
            const double d = m_mesh.m_inputs[k](grow_exact::lift(center));
            if (d < least) entries[c] = k;
            least = std::min(d, least);
        }
    }
    m_mesh.set_offset_tags(entries);
    m_mesh.untrack_covered_boundaries();
    return n;
}

template <int D>
bool Growth<D>::operate(const size_t s)
{
    // A root cut of a forbidden edge can make a gap cut due: the part left inside the level set
    // counts (permission_counts()).
    if (m_operation.cut_star(s) && gap_cut_due(s).n > 0) {
        taken(s).at = 0; // it is taken again
        return false;
    }
    const bool claim = !m_operation.beyond(s);
    const std::vector<size_t> cells = m_operation.cells_to_relabel(s, claim);
    taken(s).at = m_scaffold.changes(); // of no use if this changes a label
    taken(s).due = false;
    taken(s).claims = !cells.empty();
    return !cells.empty() && m_scaffold.relabel(cells, claim);
}

// A cell inverted in its rounded positions only is no failure. After a failure the run stops; if
// undoing the trial does not remove the cell, the check at the end of the component throws.
template <int D>
bool Growth<D>::positively_oriented()
{
    std::set<size_t> cells;
    for (size_t v = m_oriented_from; v < m_mesh.vert_capacity(); ++v)
        if (m_scaffold.is_live(v))
            for (const size_t c : m_scaffold.cells_at(v)) cells.insert(c);
    m_oriented_from = m_mesh.vert_capacity();
    std::erase_if(cells, [&](const size_t c) { return !m_scaffold.is_inverted(c); });
    if (cells.empty()) return true;
    logger().error(
        "\t[grow] round {}: {} cells not positively oriented, e.g. {}; the run stops",
        m_round,
        cells.size(),
        fmt::join(m_scaffold.vids(*cells.begin()), " "));
    return false;
}

template <int D>
GapCut Growth<D>::gap_cut_due(const size_t s)
{
    if (!m_scaffold.may_need_gap_cut(s)) return {};
    return m_scaffold.gap_cut_due(s, m_operation.beyond_in_star(s));
}

template <int D>
bool Growth<D>::gap_cut(const size_t s)
{
    if (!m_scaffold.may_need_gap_cut(s)) return false;
    return m_scaffold.gap_cut(s, m_operation.beyond_in_star(s));
}

template <int D>
void Growth<D>::write_frame(const std::string& name)
{
    const Parameters& params = m_mesh.m_offset_params;
    if (!params.debug_output) return;
    const std::vector<size_t> vs = m_scaffold.all_vids();
    Eigen::VectorXd f(vs.size());
    for (size_t i = 0; i < vs.size(); ++i) f[i] = m_operation.dist(vs[i]);
    m_scaffold.write_frame(params.output_path + "_grow_mesh_" + name + ".vtu", f);
}

template <int D>
std::set<typename Growth<D>::FoldPlace> Growth<D>::reachable_folds(
    const std::vector<FoldPlace>& places)
{
    std::set<FoldPlace> folds = m_scaffold.folds_among(places);
    std::erase_if(folds, [&](const FoldPlace& x) {
        for (const size_t v : x)
            for (const size_t c : m_scaffold.cells_at(v))
                if (forbidden_in_gap(c) || (open_cell(c) && gap_kind(c) == GapKind::Forbidden))
                    return true;
        return false;
    });
    return folds;
}

template <int D>
FoldCounts Growth<D>::folds_left()
{
    const std::vector<size_t> vs = m_scaffold.all_vids();
    const auto front = m_scaffold.front_simplices(vs);
    const std::set<FoldPlace> all = m_scaffold.folds_among(m_scaffold.fold_places(vs, front));
    const std::set<FoldPlace> made = m_scaffold.places_off_input(front);
    const std::set<FoldPlace> counted = reachable_folds({all.begin(), all.end()});
    FoldCounts n;
    for (const FoldPlace& x : all) {
        if (!made.count(x))
            ++n.on_input;
        else if (counted.count(x))
            ++n.others;
        else
            ++n.at_forbidden;
    }
    return n;
}

// ---- the remeshing

template <int D>
void Growth<D>::remesh()
{
    // After an undone pass, splits and swaps only: without the swaps the next pass folds at the
    // same thin cells. One thread: the order of the splits decides how often the pass is undone.
    const bool all = m_redo_vs.empty();
    const Parameters params = m_mesh.m_offset_params; // what is set from here on is undone below
    m_mesh.m_params.limit_collapse_length = true;
    m_mesh.m_params.debug_output = false; // the frames are Growth's
    if (!all) m_mesh.NUM_THREADS = 0;
    hold_front();
    if (all && !std::exchange(m_coarsened, true)) {
        m_mesh.collapse_all_edges(false);
        m_mesh.swap_all();
    }
    const size_t first = m_mesh.vert_capacity(); // the id of the first vertex the splits make
    m_mesh.split_all_edges();
    if (all) {
        place_split_vertices(first);
        smooth();
        m_mesh.collapse_all_edges(true);
        smooth();
    }
    m_mesh.swap_all();
    if (all) smooth();
    m_mesh.release_front();
    m_scaffold.forget_features(); // the passes changed what they came from
    m_mesh.m_offset_params = params;
    m_mesh.NUM_THREADS = params.NUM_THREADS;
    m_oriented_from = 0;
    if (!positively_oriented()) m_stopped = true;
}

template <int D>
void Growth<D>::smooth()
{
    // A front vertex is projected onto the front as it was after the splits.
    m_mesh.smooth_all_vertices(1);
    m_mesh.round_all_vertices();
}

template <int D>
void Growth<D>::hold_front()
{
    m_mesh.label_offset_boundary();
    m_mesh.build_offset_envelope(m_l);
    m_mesh.m_growth_remeshes = true;
    m_mesh.prepare_passes();
}

// A split puts its vertex mid-edge, off the curved level set by more than the tolerance. Left
// there, the next round cuts at it and leaves thin cells that the remeshing splits again.
template <int D>
void Growth<D>::place_split_vertices(const size_t first)
{
    bool moved = false;
    for (size_t v = first; v < m_mesh.vert_capacity(); ++v)
        if (m_scaffold.on_front(v) && m_operation.place_on_level_set(v)) moved = true;
    if (moved) m_mesh.build_offset_envelope(m_l);
}

template class Growth<2>;
template class Growth<3>;

} // namespace wmtk::components::topological_growth
