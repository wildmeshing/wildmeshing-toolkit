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

Growth2d::Growth2d(TopoOffsetTriMesh& mesh)
    : m_mesh(checked(mesh))
    , m_t_start(std::chrono::steady_clock::now())
    , m_delta(mesh.region_delta(-1))
    , m_bx(mesh.band_exact_for(-1))
    , m_tol(mesh.m_offset_params.t_ops_grow_tau)
    , m_I0(input_complex())
{
    // l: EXPERIMENTAL_t_ops_growth_termination_len, apart from the trace's tolerance. Why: with l
    // the tolerance, every front vertex facing allowed space ended in [0.90, 1.10] delta.
    m_l_term = read_termination_len(m_mesh.m_offset_params);
    m_l_exact = Rational(m_l_term); // the guard l of the pre-condition
    // max_tol > tau, the tolerance of the exit test and of the rise and dip cut rules, fixed for
    // the run: read by the cut rules (cut_star()) and by the exit test.
    m_max_tol = m_mesh.m_offset_params.t_ops_grow_max_tol;
    // f^2 at a vertex, exact: a vertex test compares the rational f^2 with the square of a
    // positive rational bound; a bound that is not positive decides alone. Kept with the exact
    // position it was read at, the side of the level set there, and an id that no other vertex or
    // position has, so what depends on some vertices' positions alone is kept with their ids. cp:
    // the tests' constants, exact. dist(), in doubles, is for the log and frames.
    m_cp = grow_exact::CutParams{
        Rational(m_delta),
        Rational(m_tol),
        Rational(m_max_tol),
        Rational(m_mesh.m_offset_params.t_ops_grow_tau_prime)};

    m_out_ids = read_output_tags(m_mesh.m_offset_params, m_mesh.m_tag_name_to_id);
    read_allow_contact(
        m_mesh.m_offset_params,
        m_mesh.m_tag_name_to_id,
        m_out_ids,
        m_self_touch,
        m_forbid_names);
    m_tfs.skip = m_out_ids;

    // The forbidden set W gets a level set of its own at distance l, as 3D's. W: the forbidden
    // vertices and edges of the allowed triangles.
    m_has_w = [&]() {
        std::map<std::array<size_t, 2>, bool> se; // with whether it is in I
        std::set<size_t> sv;
        for (const Tuple& t : m_mesh.get_faces()) {
            if (!allowed_face(t.fid(m_mesh))) continue;
            Tuple e = t;
            for (int j = 0; j < 3; ++j) {
                const size_t a = e.vid(m_mesh), b = e.switch_vertex(m_mesh).vid(m_mesh);
                if (!allowed_edge(a, b))
                    se[{{std::min(a, b), std::max(a, b)}}] =
                        m_mesh.m_edge_extra[e.eid(m_mesh)].label == 1;
                if (!allowed_vertex(a)) sv.insert(a);
                e = e.switch_vertex(m_mesh).switch_edge(m_mesh);
            }
        }
        const auto on_i = [&](const size_t v) { return m_mesh.m_vertex_extra[v].label == 1; };
        std::vector<grow_exact::ForbiddenSimplex> W;
        for (const auto& [e, in_i] : se) W.push_back({{e[0], e[1]}, in_i});
        for (const size_t v : sv) W.push_back({{v}, on_i(v)});
        logger().info("\t[grow] forbidden set: vertices {}, edges {}", sv.size(), se.size());
        if (W.empty()) return false;
        m_I0.add_forbidden(
            W,
            [&](const size_t v) { return grow_exact::lift(m_mesh.m_vertex_attribute[v].pos()); },
            on_i,
            m_l_term,
            m_cp);
        m_f_w = &m_I0;
        m_vf_memo.clear();
        m_mesh.m_t_ops_grow_toward_forbidden = [i = m_I0](const Vector2d& x, Vector2d& g) {
            Vector3d h(g[0], g[1], 0);
            i.toward_forbidden(Vector3d(x[0], x[1], 0), h);
            g = h.head<2>();
        };
        return true;
    }();


    // The cuts are made in passes per offset growth operation (cut_star(), before the take), an
    // order that is fair, so the cuts end.

    if (std::getenv("WMTK_GROW_OP_DUMP") != nullptr)
        m_dump.open(m_mesh.m_offset_params.output_path + "_operations.txt");


    m_frames = m_mesh.m_offset_params.debug_output;
    m_out = m_mesh.m_offset_params.output_path;

    // ---- Setup: O = I (labels 1 from label_input_complex(), as the construction left them).
    for (const Tuple& t : m_mesh.get_vertices()) {
        int& l = m_mesh.m_vertex_extra[t.vid(m_mesh)].label;
        if (l != 0) l = 1;
    }
    for (const auto& [a, b] : all_edges()) {
        int& l = m_mesh.m_edge_extra[eid_of(a, b)].label;
        if (l != 0) l = 1;
    }
    for (const size_t fid : all_fids()) {
        if (m_mesh.m_face_extra[fid].label != 0) m_mesh.m_face_extra[fid].label = 1;
    }
    // After a collapse, a swap or a smoothing move every point of |I| is within env of |I_0|. The
    // engine holds a tracked edge to the envelopes of the start boundaries whose labels it carries,
    // so this holds at an edge of I with a label no tracked edge off I carries, and between two
    // triangles of I, where f = 0. Any other edge of I (I an intersection or a difference of tags)
    // gets one more label, whose envelope is around the tracked edges of I_0. As 3D's.
    {
        const LabelId l_I = LabelId(m_mesh.m_tag_label_envelopes.size());
        std::vector<char> off(l_I, 0); // per label: a tracked edge off I carries it
        std::vector<Eigen::Vector2i> tube;
        std::vector<Tuple> open;
        for (const bool in_I : {false, true}) {
            for (const Tuple& e : m_mesh.get_edges()) {
                const size_t eid = e.eid(m_mesh);
                if (!m_mesh.m_edge_attribute[eid].m_is_surface_fs || m_mesh.edge_is_offset(eid))
                    continue;
                if ((m_mesh.m_edge_extra[eid].label == 1) != in_I) continue;
                const LabelIds& ls = m_mesh.m_edge_attribute[eid].labels();
                if (!in_I) {
                    for (const LabelId l : ls) off[l] = 1;
                    continue;
                }
                tube.emplace_back(int(e.vid(m_mesh)), int(e.switch_vertex(m_mesh).vid(m_mesh)));
                const auto fs = m_mesh.get_incident_fids_for_edge(
                    e.vid(m_mesh),
                    e.switch_vertex(m_mesh).vid(m_mesh));
                if (std::any_of(ls.begin(), ls.end(), [&](const LabelId l) { return !off[l]; }) ||
                    std::all_of(fs.begin(), fs.end(), [&](const size_t f) {
                        return m_mesh.m_face_extra[f].label == 1;
                    }))
                    continue;
                open.push_back(e);
            }
        }
        if (!open.empty()) {
            for (const Tuple& e : open) {
                LabelIds ls = m_mesh.m_edge_attribute[e.eid(m_mesh)].labels();
                ls.insert(l_I);
                m_mesh.set_held_labels(m_mesh.m_edge_attribute[e.eid(m_mesh)], ls);
                for (const size_t v : {e.vid(m_mesh), e.switch_vertex(m_mesh).vid(m_mesh)})
                    m_mesh.m_vertex_extra[v].m_boundary_labels.insert(l_I);
            }
            std::vector<Eigen::Vector2d> V(m_mesh.vert_capacity());
            for (size_t i = 0; i < V.size(); ++i) V[i] = P(i);
            std::vector<std::shared_ptr<Envelope>> members;
            for (size_t l = 0; l < l_I; ++l)
                members.push_back(m_mesh.m_tag_label_envelopes.member(l));
            members.push_back(std::make_shared<Envelope>(/*exact=*/true));
            members.back()->init(V, tube, m_mesh.m_envelope_eps);
            m_mesh.m_tag_label_envelopes.set(std::move(members));
        }
        logger().info(
            "\t[grow] envelope of I: {} of its {} edges in a tube around I_0 of its own",
            open.size(),
            tube.size());
    }
    {
        const auto c = feature_counts();
        for (const std::string& name : m_forbid_names) {
            if (std::find(m_tfs.names.begin(), m_tfs.names.end(), name) == m_tfs.names.end()) {
                log_and_throw_error(
                    "EXPERIMENTAL_t_ops_allow_contact: no tracked feature is named '{}'; the "
                    "features: {}",
                    name,
                    fmt::join(m_tfs.names, "; "));
            }
        }
        for (size_t i = 0; i < m_tfs.names.size(); ++i) {
            const std::string by = m_forbidden[i] ? " forbidden" : " allowed";
            logger().info(
                "\t[grow] feature {}: {} ({} vertices, {} edges, {} faces):{}",
                i,
                m_tfs.names[i],
                c[i][0],
                c[i][1],
                c[i][2],
                by);
        }
        if (m_frames) std::ofstream(m_out + "_grow_features.json") << features_json(c);
    }
}

void Growth2d::run()
{
    m_forbidden_start = forbidden_in_O();
    logger().info(
        "\t[grow] start: delta {:.6g}, tol {:.3g}, l {:.3g}, max_rounds {}, the band may touch "
        "itself: {}; {}; topology {}; claimed triangles with a face their band forbids {} (must be "
        "0)",
        m_delta,
        m_tol,
        m_l_term,
        m_mesh.m_offset_params.max_rounds,
        m_self_touch ? "yes" : "no",
        counts_str(),
        topo_str(),
        m_forbidden_start);
    if (m_frames) frame(m_out + "_grow_mesh_start.vtu", true);
    band_frame(0);

    // ---- Rounds.
    m_max_rounds = m_mesh.m_offset_params.max_rounds;
    // Q1 starts with the front and holds the vertices where the operation runs if the pre-condition
    // holds, Q2 those where it does not; each is taken by the smallest f first (compared through
    // f^2), then by vertex id. Every operation that can run without a gap cut runs before any gap
    // cut. Why: a simplex that breaks (C) at s may lie in D(w) for a w that joins O later in the
    // round; a gap cut at s first left pieces no operation could claim, and a slit grew from them.
    logger().info(
        "\t[grow] tau {:.6g}, tau' {:.6g}, max_tol {:.6g}",
        m_tol,
        m_mesh.m_offset_params.t_ops_grow_tau_prime,
        m_max_tol);
    // settle_mark: the tested points of the exit test's max_tol clause: the front vertices, and
    // optionally the midpoints of the front edges ("edge"); in 2D the front has no faces. The
    // spec's default, "vertex_edge", is the offset loop's, so a growth config must set the key.
    m_mark = m_mesh.m_offset_params.settle_mark;
    m_settle_level = read_settle_level(m_mesh.m_offset_params);
    set_remesh_hooks();
    init_sizing();
    check_input();
    for (m_round = 1; m_round <= m_max_rounds; ++m_round) {
        grow();
        // A run that cannot get every triangle under stop_energy ends at max_rounds, not converged.
        // With triangles above stop_energy after growth, the engine's stall refinement lowers the
        // sizing at the worst ones once their AMIPS has stalled and the cooldown is over
        // (refine_sizing_around_worst()).
        if (!m_stopped) {
            exit_test();
            if (!m_stopped) { // the sizing at what is left, as 3D's
                refine_sizing();
            }
            remesh();
        }
        m_run_st.add(m_st);
        m_left_last = m_st.left;
        log_round();
        band_frame(m_round);
        log_folds(m_round, "at the round's end", false); // log only
        if (m_stopped) break;
        // Stop when the exit test passed.
        if (m_round_stop) {
            m_converged = true;
            break;
        }
    }
    logger().info(
        "\t[grow] {} after {} rounds; total {:.3f} s",
        m_converged ? "converged"
        : m_stopped ? "STOPPED (a triangle not positively oriented)"
                    : "NOT CONVERGED (round cap max_rounds)",
        m_converged || m_stopped ? m_round : m_max_rounds,
        elapsed());
    log_end();
    if (m_frames) frame(m_out + "_grow_mesh_end.vtu", true);

    // The output: the faces of O not in I carry the entry's output tags (the loop's add_band());
    // O's edges and vertices without a face are in the frames only.
    for (const size_t fid : all_fids()) {
        if (!inO_f(fid) || m_mesh.m_face_extra[fid].label == 1) continue;
        CellTag t = m_mesh.m_face_attribute[fid].tags;
        t.insert(m_out_ids.begin(), m_out_ids.end());
        if (m_mesh.has_body(t)) {
            t.erase(0);
        } else {
            t.insert(0);
        }
        m_mesh.m_face_attribute[fid].tags = t;
    }
    m_mesh.m_edge_split_mode = EdgeSplitMode::Midpoint;
    m_mesh.consolidate_mesh();
}

// One offset: O is the simplices with a label other than 0.
TopoOffsetTriMesh& Growth2d::checked(TopoOffsetTriMesh& mesh)
{
    if (mesh.m_offset_params.offsets.size() != 1)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the growth loop takes one entry only");
    if (mesh.m_offset_params.direction(0) != Direction::Out) {
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: no direction; select a region's boundary curves as "
            "tracked features and forbid the side not to grow into");
    }
    if (!mesh.m_band_exact)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the band integral is not built");
    // Batches are built and run serially, so the result does not depend on the thread count.
    if (mesh.NUM_THREADS != 0) log_and_throw_error("EXPERIMENTAL_t_ops_grow: num_threads 0 only");
    return mesh;
}

double Growth2d::elapsed()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - m_t_start).count();
}

const Vector2d& Growth2d::P(const size_t v)
{
    return m_mesh.m_vertex_attribute[v].m_posf;
}

double Growth2d::dist(const size_t v)
{
    return dist_at(P(v));
}

// I_0, the input complex at the start: the simplices of label 1 at their exact positions, read
// before Growth changes the mesh.
grow_exact::InputComplex Growth2d::input_complex()
{
    std::vector<Vector2r> V;
    std::vector<int64_t> at(m_mesh.vert_capacity(), -1);
    std::vector<std::vector<int64_t>> S;
    const auto add = [&](const auto& vs) {
        S.emplace_back();
        for (const size_t v : vs) {
            if (at[v] < 0) {
                at[v] = int64_t(V.size());
                V.push_back(m_mesh.m_vertex_attribute[v].pos());
            }
            S.back().push_back(at[v]);
        }
    };
    for (const Tuple& t : m_mesh.get_faces())
        if (m_mesh.m_face_extra[t.fid(m_mesh)].label == 1) add(m_mesh.oriented_tri_vids(t));
    for (const Tuple& t : m_mesh.get_edges())
        if (m_mesh.m_edge_extra[t.eid(m_mesh)].label == 1)
            add(std::array<size_t, 2>{{t.vid(m_mesh), t.switch_vertex(m_mesh).vid(m_mesh)}});
    for (const Tuple& t : m_mesh.get_vertices())
        if (m_mesh.m_vertex_extra[t.vid(m_mesh)].label == 1)
            add(std::array<size_t, 1>{{t.vid(m_mesh)}});
    return grow_exact::InputComplex(V, S);
}

double Growth2d::dist_at(const Vector2d& x)
{
    return m_f_w ? m_f_w->value(Vector3d(x[0], x[1], 0)) : m_bx->distance(x);
}

const Growth2d::VtxF& Growth2d::vf(const size_t v)
{
    if (v >= m_vf_memo.size()) m_vf_memo.resize(v + 1);
    VtxF& m = m_vf_memo[v];
    const VertexAttributes& at = m_mesh.m_vertex_attribute[v];
    // Two positions stored as doubles are equal exactly when their doubles are. Why: making the
    // rationals for this comparison alone took a third of the collapses in 3D.
    const bool in_d = !at.m_exact.stored();
    bool same = m.id != 0;
    if (same && in_d && m.in_d)
        same = at.m_posf == m.pd;
    else
        for (int i = 0; i < 2 && same; ++i) same = at.pos_coord_equals(i, m.p[i]);
    m.in_d = in_d;
    if (in_d) m.pd = at.m_posf;
    if (!same) {
        m.id = ++m_vf_ids;
        m.p = at.pos();
        m.f2 = m_I0.sq_dist(m.p);
        m.side = grow_exact::side(m.f2, m_cp);
        m.contact =
            m_mesh.m_vertex_extra[v].label == 1 && m_I0.on_touching_part(grow_exact::lift(m.p));
    }
    return m;
}

Rational Growth2d::f2(const size_t v)
{
    return vf(v).f2;
}

// Beyond if f > delta + tau, on the level set if |f - delta| <= tau, inside if f < delta - tau.
bool Growth2d::beyond(const size_t v)
{
    return vf(v).side == grow_exact::Side::Beyond;
}

Growth2d::Tuple Growth2d::edge_tuple(const size_t a, const size_t b)
{
    return m_mesh.get_tuple_from_edge(simplex::Edge(a, b));
}

std::array<size_t, 2> Growth2d::ekey(const size_t a, const size_t b)
{
    return std::array<size_t, 2>{{std::min(a, b), std::max(a, b)}};
}

std::array<size_t, 3> Growth2d::fkey(const size_t fid)
{
    const auto vs = m_mesh.oriented_tri_vids(fid);
    std::array<size_t, 3> k{{vs[0], vs[1], vs[2]}};
    std::sort(k.begin(), k.end());
    return k;
}

// Membership in O (the labels; the class comment).
size_t Growth2d::eid_of(const size_t a, const size_t b)
{
    return m_mesh.edge_id_from_simplex(simplex::Edge(a, b));
}

size_t Growth2d::fid_of(const size_t a, const size_t b, const size_t c)
{
    return m_mesh.tuple_from_simplex(simplex::Face(a, b, c)).fid(m_mesh);
}

std::vector<std::array<size_t, 2>> Growth2d::all_edges()
{
    std::vector<std::array<size_t, 2>> es;
    for (const Tuple& e : m_mesh.get_edges())
        es.push_back({{e.vid(m_mesh), e.switch_vertex(m_mesh).vid(m_mesh)}});
    return es;
}

std::vector<size_t> Growth2d::all_fids()
{
    std::vector<size_t> fs;
    for (const Tuple& f : m_mesh.get_faces()) fs.push_back(f.fid(m_mesh));
    return fs;
}

// As 3D's: a vertex of I nearer than l to W is beyond and stays; it is not off the target.
bool Growth2d::fixed_input_vertex(const size_t v)
{
    return m_has_w && m_mesh.m_vertex_extra[v].label == 1 && beyond(v);
}

bool Growth2d::inO_v(const size_t v)
{
    return m_mesh.m_vertex_extra[v].label != 0;
}

bool Growth2d::inO_e(const size_t a, const size_t b)
{
    return m_mesh.m_edge_extra[eid_of(a, b)].label != 0;
}

bool Growth2d::inO_f(const size_t fid)
{
    return m_mesh.m_face_extra[fid].label != 0;
}

// A front vertex: a vertex of O whose star holds a simplex not in O. A vertex of O on dOmega
// is one whatever its star, as the outside of the domain is forbidden (the class comment). The
// engine's box sides tell dOmega: the domain is a box (require_box_boundary()).
bool Growth2d::on_front(const size_t v)
{
    if (!inO_v(v)) return false;
    if (m_mesh.vertex_is_on_domain_boundary(v)) return true;
    for (const size_t fid : m_mesh.get_one_ring_fids_for_vertex(v)) {
        if (!inO_f(fid)) return true;
    }
    for (const size_t u : link(v)) {
        if (!inO_e(v, u)) return true;
    }
    return false;
}

void Growth2d::grow()
{
    m_t_round = elapsed();
    m_dump_round = m_round, m_dump_pass = 0, m_dump_vertex = -1, m_dump_op = 0;
    if (m_round == 1) dump_operation("start");
    // The round's R3 counts.
    m_rs = RemeshStats();
    m_round_stop = false;
    m_t_r3 = 0;
    // The cut tests kept from earlier rounds stay, and only those of edges with a vertex no
    // longer in the mesh are dropped, to bound the memory: a kept answer is read only where
    // both ends are where they were when the test ran. As 3D's (the comment there).
    for (auto it = m_edge_rule_memo.begin(); it != m_edge_rule_memo.end();) {
        const bool gone = std::any_of(it->first.begin(), it->first.end(), [&](const size_t v) {
            return v >= m_mesh.vert_capacity() || !m_mesh.tuple_from_vertex(v).is_valid(m_mesh);
        });
        it = gone ? m_edge_rule_memo.erase(it) : std::next(it);
    }
    m_F = std::vector<size_t>(); // the front vertices at the round's start
    for (const Tuple& t : m_mesh.get_vertices())
        if (on_front(t.vid(m_mesh))) m_F.push_back(t.vid(m_mesh));
    m_batches = 0;
    m_st = TakeStats();
    m_claimed_vs = std::vector<size_t>();
    // Claim-first counts: takes from queue1; of them after the round's first take from
    // queue2; vertices pushed to queue2; of them, vertices that later took without restoring
    // (from queue1, or at their turn in queue2); restoring takes; vertices breaking (C) again
    // after their own restoring take (they wait for the next round).
    m_q1_takes = 0, m_q1_after_q2 = 0, m_q2_takes = 0;
    m_q2_pushed = std::set<size_t>(), m_q2_no_restore = std::set<size_t>();
    m_queue1 = Queue(), m_queue2 = Queue();
    // The gap cuts made at each vertex taken from Q2 in the round, and the longest edge
    // at it when it was first taken (the log line after the round).
    m_gap_cuts_at = std::map<size_t, std::pair<size_t, double>>();
    for (const size_t v : m_F) m_queue1.insert(key(v));
    m_pre_ring = std::vector<size_t>();
    m_pre_vcap = 0;
    // Q1: for each s, if the pre-condition holds, make the offset growth operation and, if it
    // changed the mesh or O, insert the front vertices around it in Q1 (after_take()); if not,
    // insert s in Q2. Until Q1 is empty. Q1 is taken by the queue key, a vertex off the front
    // dropped. A round ends (d <= 3); more than 100 x the vertex slots taken from Q1 in one round
    // contradicts that and throws.
    m_q1_pops = 0;
    // A vertex of Q2 is checked again first: the operation if the pre-condition now holds, else the
    // gap cut and then the operation (none if it still fails). Every operation that can run without
    // a gap cut goes first.
    m_n_nothing = 0;
    {
        m_first = m_redo_first;
        m_redo_vs.clear();
        if (!m_first) first_pass();
        // trial_copy is the mesh and O as they were before the cut on trial, a copy
        // kept up to date over the stars that a kept cut changed. As 3D's.
        m_trial_copy = TrialCopy();
        m_off_before =
            std::unordered_set<size_t>(); // the front vertices off the level set before the cut
        m_trial_first_cell = 0, m_trials_kept = 0, m_trials_undone = 0, m_trials_skipped = 0,
        m_undone_past = 0;
        // The undone cuts: the edge, and the triangles (index, O or not) at its ends then.
        m_undone_cuts = std::map<std::vector<size_t>, std::vector<size_t>>();
        m_dump_cells_before = m_dump_cells;
        m_dump_vertices_before = m_dump_vertices;
        m_gap_memo.clear(), m_component_memo.clear();
        if (!m_stopped) copy_all();
        m_past_on_edge_memo = std::map<E2, double>(),
        m_rise_point = std::map<E2, double>(); // rise_point: where on the edge, the rise side
        m_trial_distance = 0; // of the edge cut
        m_trial_vertex = -1; // the front vertex a trial of the first part is for
        m_trial_vertex_off = 0; // |f - delta| there before the trial
        m_folds_before = std::set<size_t>(); // the fold vertices before the cut
        m_undone_fold = 0, m_undone_deeper = 0, m_undone_short = 0;
        read_folds();
        if (m_first) {
            if (m_has_w) {
                start_cut_beside_forbidden();
                cut_level_set_crossings();
            }
            start_cut();
            first_pass_from_input();
        }
        if (m_redo_vs.empty() && m_round > 1) { // the first part, from round 2 on
            trials();
        }
        max_tol_cuts();
    }
    // The largest number of gap cuts made at one vertex in the round, beside that vertex's
    // bound 1 + log2(longest edge at s / l), 1 if that edge is shorter than l, with the
    // longest edge read when s was first taken from Q2 in the round.
    {
        size_t v_max = 0, n_max = 0;
        double longest = 0;
        for (const auto& [v, x] : m_gap_cuts_at) {
            if (x.first <= n_max) continue;
            v_max = v;
            n_max = x.first;
            longest = x.second;
        }
        logger().info(
            "\t[grow] round {}: largest number of gap cuts at one vertex {} (vertex {}), "
            "its bound 1 + log2(longest edge at it / l) {:.3f}",
            m_round,
            n_max,
            v_max,
            longest < m_l_term ? 1. : 1. + std::log2(longest / m_l_term));
    }
    // st starts the round at 0: its claims and cuts are the round's.
    logger().info(
        "\t[grow] GD2D round {}: Rule 1 (purity): take candidates dropped, edges of "
        "tracked curves {}, vertices {}; removed by give-ups, edges 0, vertices 0",
        m_round,
        m_st.purity_drop_e,
        m_st.purity_drop_v);
    for (size_t j = 0; j < 2; ++j)
        logger().info(
            "\t[grow] LINKS round {} {}: tested {}, made {}, refused: by the manifold rule "
            "(links) at s {}, at another vertex only {}, by the meeting set only {}",
            m_round,
            j == 0 ? "claims" : "give-ups",
            m_st.refusals[j][0],
            m_st.refusals[j][1],
            m_st.refusals[j][2],
            m_st.refusals[j][3],
            m_st.refusals[j][4]);
    // Log only: this round's cut rules (cut_star()).
    logger().info(
        "\t[grow] CUTS1 round {}: tau {:.6g}, tau' {:.6g}, max_tol {:.6g}; steps that ran "
        "the cut rules {}; cuts root {}, rise {}, dip {}, of them of edges of tracked "
        "curves {} (of the domain wall {})",
        m_round,
        m_tol,
        m_mesh.m_offset_params.t_ops_grow_tau_prime,
        m_max_tol,
        m_cut_counts.calls,
        m_cut_counts.cut[0],
        m_cut_counts.cut[1],
        m_cut_counts.cut[2],
        m_cut_counts.tracked,
        m_cut_counts.wall);
    m_cut_counts = CutCounts();
    logger().info(
        "\t[grow] round {}: vertices taken from Q2 {} (changed nothing {})",
        m_round,
        m_q2_takes,
        m_n_nothing);
    m_queue1.clear();
    log_folds(m_round, "after Growth", true); // log only
    m_queue2.clear();
}

Key Growth2d::key(const size_t v)
{
    return Key{f2(v), v};
}

void Growth2d::note_pre(const size_t s)
{
    m_pre_ring = link(s);
    m_pre_ring.push_back(s);
    m_pre_vcap = m_mesh.vert_capacity();
    if (m_trial_on) m_trial_vertices.insert(m_pre_ring.begin(), m_pre_ring.end());
}

// After an operation (or a gap cut and an operation) at s that changed the mesh or O, insert
// in Q1 the front vertices in the closed stars of s, of the vertices of Lk(s) before it, and of
// the vertices it made; after a vertex of Q2, Lk(s) is read before the gap cut. pre_ring holds
// s and Lk(s) as note_pre() read them; the vertices made have ids from pre_vcap on. Q2 is left
// as it is; nothing is inserted after an operation that changed nothing.
void Growth2d::after_take(const size_t s, const size_t splits0)
{
    ++m_batches;
    m_stopped = !positively_oriented(m_round, m_batches);
    if (m_claimed_vs.empty() && m_st.splits() == splits0) return;
    std::vector<size_t> w = m_pre_ring;
    w.push_back(s);
    for (size_t v = m_pre_vcap; v < m_mesh.vert_capacity(); ++v)
        if (m_mesh.tuple_from_vertex(v).is_valid(m_mesh)) w.push_back(v);
    const auto put = [&](const size_t x) {
        if (on_front(x)) m_queue1.insert(key(x));
    };
    for (const size_t x : w) {
        put(x);
        for (const size_t y : link(x)) put(y);
    }
}

// The operation at s without a gap cut; false (nothing happens) if a simplex of St(s) breaks
// (C) with diameter >= l.
bool Growth2d::take_no_split(const size_t s)
{
    m_claimed_vs.clear();
    const size_t splits0 = m_st.splits();
    note_pre(s);
    m_dump_op = m_batches + 1, m_dump_vertex = long(s);
    if (!take(s, m_st, TAKE_NO_SPLIT, m_claimed_vs)) return false;
    if (m_q2_pushed.count(s)) m_q2_no_restore.insert(s);
    after_take(s, splits0);
    return true;
}

// Growth takes a front vertex, from either queue or in a sweep of max_tol cuts, only if
// it is not on the level set (within tau) or a front edge at it is past max_tol; during
// a trial, only one of the trial's. As 3D's.
bool Growth2d::may_take(const size_t s)
{
    if (m_trial_on && s < m_trial_first_vertex && !m_cut_zone.count(s) &&
        (!m_trial_takes_all || vf(s).side == grow_exact::Side::OnLevelSet))
        return false;
    if (vf(s).contact) return true; // as 3D's
    if (fixed_input_vertex(s)) return false;
    if (vf(s).side != grow_exact::Side::OnLevelSet) {
        if (m_trial_takes_all && s < m_trial_first_vertex) m_trial_took.insert(s);
        return true;
    }
    // The pass from I takes only vertices off the level set, as 3D's.
    if (m_dump_to_trial) return false;
    for (const size_t x : link(s))
        if (front_edge(s, x) && edge_rule(ekey(s, x)).rule > 1) return true;
    return false;
}

void Growth2d::drain()
{
    m_dump_queue = "Q1", ++m_dump_pass;
    while (!m_queue1.empty() && !m_stopped) {
        if (++m_q1_pops > 100 * m_mesh.vert_capacity())
            log_and_throw_error(
                "EXPERIMENTAL_t_ops_grow: round {}: queue1 popped {} times, more than "
                "100 x the {} vertices (thm:round-ends says a round ends)",
                m_round,
                m_q1_pops,
                m_mesh.vert_capacity());
        const size_t s = m_queue1.begin()->second;
        m_queue1.erase(m_queue1.begin());
        if (!on_front(s)) continue;
        if (!may_take(s)) continue;
        // A beyond front vertex is taken as every other: the offset growth operation at
        // it cuts, then gives up (take()).
        if (take_no_split(s)) {
            ++m_q1_takes;
            m_q1_after_q2 += m_q2_takes > 0;
            continue;
        }
        m_queue2.insert(key(s));
        m_q2_pushed.insert(s);
    }
}

// The Q1 / Q2 passes, until both queues are empty.
void Growth2d::swp_passes()
{
    drain();
    // While Q2 holds a front vertex, one is taken and Q1 is drained again. A vertex may be taken
    // from Q2 more than once: after a gap cut s goes to Q1 again and back to Q2 while the
    // pre-condition fails, until every simplex that breaks it at s is smaller than l, at most
    // 1 + log2(longest edge at s / l) times. Why no cap of one per round: three collapses can undo
    // a single gap cut every round, and no round would end with none due.
    logger().info(
        "\t[grow] round {} R1 pass 1: claims {}, cuts {}; queue2 {}",
        m_round,
        m_st.n_claimed,
        m_st.cuts,
        m_queue2.size());
    // Q2, one vertex at a time, the first by the queue key, only while Q1 is empty: so a gap cut
    // is made only where no front vertex can claim.
    while (!m_stopped && !m_queue2.empty()) {
        const size_t s = m_queue2.begin()->second;
        m_queue2.erase(m_queue2.begin());
        if (!on_front(s) || !may_take(s)) continue;
        ++m_q2_takes;
        m_claimed_vs.clear();
        const size_t splits0 = m_st.splits(), passes0 = m_st.passes;
        if (!m_gap_cuts_at.count(s)) {
            double longest = 0;
            for (const size_t x : link(s)) longest = std::max(longest, (P(x) - P(s)).norm());
            m_gap_cuts_at[s] = {0, longest};
        }
        note_pre(s);
        m_dump_queue = "Q2", m_dump_op = m_batches + 1, m_dump_vertex = long(s);
        take(s, m_st, TAKE_RESTORED, m_claimed_vs);
        m_gap_cuts_at[s].first += m_st.passes - passes0;
        m_n_nothing += m_claimed_vs.empty() && m_st.splits() == splits0;
        after_take(s, splits0);
        drain();
    }
}

void Growth2d::first_pass()
{
    if (!m_first) m_queue1.clear();
    swp_passes();
}

void Growth2d::first_pass_from_input()
{
    trial_begin(all_fids(), std::numeric_limits<double>::infinity());
    m_trial_on = false;
    m_dump_to_trial = true;
    first_pass();
    m_dump_to_trial = false;
    std::string l;
    m_gap_memo.clear();
    size_t n_unr = 0;
    if (!m_stopped)
        for (size_t v = 0; v < m_trial_first_vertex; ++v)
            if (!vertex_connectivity()[v].m_is_removed && off_level_set(v)) {
                if (unreachable(v)) {
                    ++n_unr;
                    continue;
                }
                m_redo_vs.push_back(v);
                l += fmt::format(
                    " v{} f/delta {:.3g} at {:.5g} {:.5g};",
                    v,
                    dist(v) / m_delta,
                    P(v)[0],
                    P(v)[1]);
            }
    std::vector<Vector2d> mid; // the fold vertices
    if (!m_stopped)
        for (const size_t v : folds_of(live_vertices()))
            if (!m_folds_before.count(v)) mid.push_back(P(v));
    if ((!m_redo_vs.empty() || !mid.empty()) && m_redo_n < 12) {
        ++m_redo_n;
        trial_end(false, true);
        for (const Vector2d& p : mid) { // the triangle with the largest smallest
                                        // barycentric coordinate
            double best = -std::numeric_limits<double>::infinity();
            std::array<size_t, 3> at{};
            for (const size_t f : all_fids()) {
                const auto q = m_mesh.oriented_tri_vids(f);
                Eigen::Matrix2d M;
                for (int i = 0; i < 2; ++i) M.col(i) = P(q[size_t(i) + 1]) - P(q[0]);
                const Vector2d b = M.inverse() * (p - P(q[0]));
                const double m = std::min(b.minCoeff(), 1 - b.sum());
                if (m > best) best = m, at = q;
            }
            l += fmt::format(" fold at {:.5g} {:.5g};", p[0], p[1]);
            m_redo_vs.insert(m_redo_vs.end(), at.begin(), at.end());
        }
    } else {
        m_redo_vs.clear();
        m_redo_first = false;
        if (m_dump.is_open()) m_dump << m_trial_dump;
        copy_all();
        read_folds();
    }
    logger().info(
        "\t[grow] round {} REDO: the pass from I {}, vertices where the level set "
        "cannot be reached {}, vertices it left {}",
        m_round,
        m_redo_first ? "undone" : "kept",
        n_unr,
        l);
}

// The growth loop on triangle meshes (Growth2d, which says the method).
void TopoOffsetTriMesh::t_ops_grow()
{
    Growth2d(*this).run();
}

} // namespace wmtk::components::topological_offset
