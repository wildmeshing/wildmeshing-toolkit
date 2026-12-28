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

Growth3d::Growth3d(TopoOffsetTetMesh& mesh)
    : m_mesh(checked(mesh))
    , m_t_start(std::chrono::steady_clock::now())
    , m_delta(mesh.region_delta(-1))
    , m_bx(mesh.band_exact_for(-1))
    , m_tol(mesh.m_offset_params.t_ops_grow_tau)
    , m_I0(input_complex())
{
    // l_k: EXPERIMENTAL_t_ops_growth_termination_len, explicit and separate from the trace's
    // tolerance. As 2D's.
    m_l_term = read_termination_len(m_mesh.m_offset_params);
    m_l_exact = Rational(m_l_term); // the guard l of the pre-condition
    // f^2 at a vertex, exact: "At a vertex they compare f^2, a rational number (lem:exact-edge),
    // with the square of the rational bound when the bound is positive; a bound that is not
    // positive decides alone" (main.tex, Implementation). Kept with the exact position it was read
    // at, the side of the level set there, and an id that no other vertex and no other position
    // has: what depends on the positions of some vertices alone is kept with their ids. cp: the
    // constants of the tests, exact values of the numbers given. dist() and dist_at(), in doubles,
    // are for the log and the pictures.
    m_cp = grow_exact::CutParams{
        Rational(m_delta),
        Rational(m_tol),
        Rational(m_mesh.m_offset_params.t_ops_grow_max_tol),
        Rational(m_mesh.m_offset_params.t_ops_grow_tau_prime)};

    m_out_ids = read_output_tags(m_mesh.m_offset_params, m_mesh.m_tag_name_to_id);


    read_allow_contact(
        m_mesh.m_offset_params,
        m_mesh.m_tag_name_to_id,
        m_out_ids,
        m_self_touch,
        m_forbid_names);
    m_tfs.skip = m_out_ids;
    set_feature_hooks();

    // The forbidden set W gets a level set of its own at distance l (TOpsGrowExact.hpp,
    // add_forbidden()): the band's target is f_I <= delta and d_W >= l. So the front lands there by
    // the root cuts, a simplex at W has a beyond vertex and is never claimed, and no gap cut is
    // made towards W. W: the forbidden vertices, edges and faces of the allowed tets; the band is
    // made of these tets, so it meets W only there. The inside of a forbidden region does not
    // count, nor does its surface where the tags allow it, as where that surface is I.
    m_has_w = [&]() {
        std::set<F3> sf;
        std::set<E2> se;
        std::set<size_t> sv;
        for (const Tuple& t : m_mesh.get_tets()) {
            if (!allowed_tet(t.tid(m_mesh))) continue;
            const T4 q = sorted_tet(t.tid(m_mesh));
            for (const F3& f : faces_of(q))
                if (!allowed_face(f)) sf.insert(f);
            for (const E2& e : edges_of_tet(q))
                if (!allowed_edge(e[0], e[1])) se.insert(e);
            for (const size_t v : q)
                if (!allowed_vertex(v)) sv.insert(v);
        }
        const auto on_i = [&](const size_t v) { return m_mesh.m_vertex_extra[v].label == 1; };
        std::vector<grow_exact::ForbiddenSimplex> W;
        for (const F3& f : sf)
            W.push_back({{f[0], f[1], f[2]}, m_mesh.m_face_extra[fid_of(f)].label == 1});
        for (const E2& e : se)
            W.push_back({{e[0], e[1]}, m_mesh.m_edge_attribute[eid_of(e[0], e[1])].label == 1});
        for (const size_t v : sv) W.push_back({{v}, on_i(v)});
        logger().info(
            "\t[grow] forbidden set: vertices {}, edges {}, faces {}",
            sv.size(),
            se.size(),
            sf.size());
        if (W.empty()) return false;
        m_I0.add_forbidden(
            W,
            [&](const size_t v) { return m_mesh.m_vertex_attribute[v].pos(); },
            on_i,
            m_l_term,
            m_cp);
        m_f_w = &m_I0;
        m_vf_memo.clear();
        m_mesh.m_t_ops_grow_toward_forbidden = [i = m_I0](const Vector3d& x, Vector3d& g) {
            i.toward_forbidden(x, g);
        };
        return true;
    }();


    if (std::getenv("WMTK_GROW_OP_DUMP") != nullptr)
        m_od_o.open(m_mesh.m_offset_params.output_path + "_operations.txt");
    m_od_why = "cut";


    m_frames = m_mesh.m_offset_params.debug_output;
    m_out = m_mesh.m_offset_params.output_path;

    // "Every point of a tracked complex is within env of the set that this complex covered at the
    // start" (main.tex, sec:brief): an envelope of its own for each, not one around all of them.
    if (!m_mesh.m_params.per_input_envelopes)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow needs per_input_envelopes");
    // ---- Setup: O = I (labels 1, as the construction left them). As 2D's.
    for (const Tuple& t : m_mesh.get_vertices()) {
        int& l = m_mesh.m_vertex_extra[t.vid(m_mesh)].label;
        if (l != 0) l = 1;
    }
    for (const auto& [a, b] : all_edges()) {
        int& l = m_mesh.m_edge_attribute[eid_of(a, b)].label;
        if (l != 0) l = 1;
    }
    for (const F3& f : all_faces()) {
        int& l = m_mesh.m_face_extra[fid_of(f)].label;
        if (l != 0) l = 1;
    }
    for (const size_t tid : all_tids()) {
        int& l = m_mesh.m_tet_attribute[tid].label;
        if (l != 0) l = 1;
    }
    // The rule on the envelope for I: "after a collapse, a swap or a smoothing move, every point of
    // |I| is within env of |I_0|" (main.tex, Implementation). The engine holds a tracked face in
    // the envelopes around the start of the boundaries whose labels it carries. So the rule holds
    // at a face of I with a label that no tracked face off I carries, as every point of that
    // boundary is in |I_0|, and at one between two tets of I, where f = 0. Any other face of I (I
    // an intersection or a difference of tags) gets one more label, whose envelope is around the
    // tracked faces of I_0. As 2D's.
    {
        const LabelId l_I = LabelId(m_mesh.m_input_envelopes.size());
        std::vector<char> off(l_I, 0); // per label: a tracked face off I carries it
        std::vector<Eigen::Vector3i> tube;
        std::vector<size_t> open;
        for (const bool in_I : {false, true}) {
            for (const F3& f : all_faces()) {
                const size_t fid = fid_of(f);
                if (!m_mesh.m_face_attribute[fid].m_is_surface_fs) continue;
                if ((m_mesh.m_face_extra[fid].label == 1) != in_I) continue;
                const LabelIds& ls = m_mesh.m_face_attribute[fid].labels();
                if (!in_I) {
                    for (const LabelId l : ls) off[l] = 1;
                    continue;
                }
                tube.emplace_back(int(f[0]), int(f[1]), int(f[2]));
                const auto ts = tids_at_face(f);
                if (std::any_of(ls.begin(), ls.end(), [&](const LabelId l) { return !off[l]; }) ||
                    std::all_of(ts.begin(), ts.end(), [&](const size_t t) {
                        return m_mesh.m_tet_attribute[t].label == 1;
                    }))
                    continue;
                open.push_back(fid);
            }
        }
        if (!open.empty()) {
            for (const size_t fid : open) m_mesh.m_face_attribute[fid].labels_mut().insert(l_I);
            std::vector<Eigen::Vector3d> V(m_mesh.vert_capacity());
            for (size_t i = 0; i < V.size(); ++i) V[i] = P(i);
            std::vector<std::shared_ptr<Envelope>> members;
            for (size_t l = 0; l < l_I; ++l) members.push_back(m_mesh.m_input_envelopes.member(l));
            members.push_back(std::make_shared<Envelope>(/*exact=*/true));
            members.back()->init(V, tube, m_mesh.m_envelope_eps);
            m_mesh.m_input_envelopes.set(std::move(members));
        }
        logger().info(
            "\t[grow] envelope of I: {} of its {} faces in an envelope around I_0 of its own",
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
                "\t[grow] feature {}: {} ({} vertices, {} edges, {} faces, {} tets):{}",
                i,
                m_tfs.names[i],
                c[i][0],
                c[i][1],
                c[i][2],
                c[i][3],
                by);
        }
        if (m_frames) std::ofstream(m_out + "_grow_features.json") << features_json(c);
    }
}

void Growth3d::run()
{
    m_forbidden_start = forbidden_in_O();
    logger().info(
        "\t[grow] start (3D): delta {:.6g}, tol {:.3g}, l {:.3g}, max_rounds {}, the band may "
        "touch itself: {}; {}; topology {}; claimed tets with a face their band forbids {} (must "
        "be 0)",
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
    check_input();
    // R3 runs on the engine's passes under the engine's rules for the tracked features (the
    // envelopes, the curve tubes, the point ball), with the loop's own rules (O, the level set,
    // (C)) as the passes' hooks (Uday, step 4). Each rule says, where it runs, what measured it.
    //
    // Every tracked face is held to its labels' envelopes from the start of the loop
    // (m_t_ops_grow_hold_tracked: face_is_held(), surface_envelope_for_face()), the faces where
    // O's front lies on a tracked surface included, which would otherwise have no envelope and
    // which no operation's containment check would read. Why: without it R3b's collapses along a
    // curved input surface leave chords outside the surface's envelope there, and nothing refuses
    // them (r10_sphere_convex_a_in 145 faces from round 1's R3b on, worst point 5.0 eps off the
    // surface; r10_sphere_convex_d_in 90). MEASURED (s45 against s44, the loop without the hold,
    // the 8 cases): the faces outside their labels' envelopes 0 at every R3 start and after every
    // phase, in every round of every case, and R3a's containment check never throws; outputs
    // identical in 6, different in r10_sphere_convex_a_in (rounds 2, final worst AMIPS 35.48 ->
    // 35.56) and r10_sphere_convex_d_in (rounds 4, 73.13 -> 73.34); wall within 3%. Again with
    // the grow path's splits keeping m_is_on_input and the stored quality (u5 against s45):
    // identical but r2_sphere_convex_c (rounds 3, final worst AMIPS 60.16, both unchanged), whose
    // 30 app_leaves_input and 2 AMIPS refusals on the stale state are gone; the outside count 0 at
    // every R3 start, no throw.
    m_mesh.m_t_ops_grow_hold_tracked = true;
    if (!m_mesh.envelope_for(-1))
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the growth loop needs the input's envelope");
    // settle_mark: the tested points of the exit test's max_tol clause, "the front vertices, and
    // optionally the midpoints of the front edges or the centroids of the front faces" (main.tex,
    // Implementation): "vertex", "edge" or "face". As 2D's.
    // The spec's default, "vertex_edge", is the offset loop's, so a growth config must set the key.
    m_mark = m_mesh.m_offset_params.settle_mark;
    m_settle_level = read_settle_level(m_mesh.m_offset_params);
    m_o_sub = [&](const int dim, const std::array<size_t, 3>& x) {
        return sub_order(false, dim, x);
    };
    m_i_sub = [&](const int dim, const std::array<size_t, 3>& x) {
        return sub_order(true, dim, x);
    };
    set_remesh_hooks();
    init_sizing();
    m_mesh.init_vertex_order();
    for (m_round = 1; m_round <= m_max_rounds; ++m_round) {
        grow();
        exit_test();
        if (!m_stopped) { // the sizing at what is left
            refine_sizing();
        }
        if (!m_stopped) {
            remesh();
        }
        m_run_st.add(m_st);
        m_left_last = m_st.left;
        log_round();
        band_frame(m_round);
        logger().info(
            "\t[grow] round {} sheet: at the round's end folds {}, R3d slides refused at tau "
            "0",
            m_round,
            m_mesh.count_folds(nullptr, true).folds);
        if (m_frames) m_mesh.write_debug_frame(fmt::format("r{}S_end", m_round));
        nf_tally(m_round, "at the round's end", false); // log only
        if (m_stopped) break;
        // Stop when the exit test passed (G after Growth, quality after R3).
        if (m_round_stop) {
            m_converged = true;
            break;
        }
    }
    logger().info(
        "\t[grow] {} after {} rounds; total {:.3f} s",
        m_converged ? "converged"
        : m_stopped ? "STOPPED (a tet not positively oriented)"
                    : "NOT CONVERGED (round cap max_rounds)",
        m_converged || m_stopped ? m_round : m_max_rounds,
        elapsed());
    log_end();
    if (m_frames) frame(m_out + "_grow_mesh_end.vtu", true);

    // The output: the tets of O not in I carry the entry's output tags (the loop's add_band());
    // O's faces, edges and vertices without a tet are in the frames only. As 2D's with tets for
    // faces.
    for (const size_t tid : all_tids()) {
        if (!inO_t(tid) || m_mesh.m_tet_attribute[tid].label == 1) continue;
        CellTag t = m_mesh.m_tet_attribute[tid].tag;
        t.insert(m_out_ids.begin(), m_out_ids.end());
        if (m_mesh.has_body(t)) {
            t.erase(0);
        } else {
            t.insert(0);
        }
        m_mesh.m_tet_attribute[tid].tag = t;
    }
    m_mesh.m_edge_split_mode = EdgeSplitMode::Midpoint;
    m_mesh.consolidate_mesh();
}

// One offset entry, as 2D's.
TopoOffsetTetMesh& Growth3d::checked(TopoOffsetTetMesh& mesh)
{
    if (mesh.m_offset_params.offsets.size() != 1)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the growth loop takes one entry only");
    if (mesh.m_offset_params.direction(0) != Direction::Out)
        log_and_throw_error(
            "EXPERIMENTAL_t_ops_grow: no direction; select a region's boundary as tracked "
            "features and forbid the side not to grow into");
    if (!mesh.m_band_exact)
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the band integral is not built");
    if (mesh.NUM_THREADS != 0) log_and_throw_error("EXPERIMENTAL_t_ops_grow: num_threads 0 only");
    return mesh;
}

double Growth3d::elapsed()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - m_t_start).count();
}

const Vector3d& Growth3d::P(const size_t v)
{
    return m_mesh.m_vertex_attribute[v].m_posf;
}

double Growth3d::dist(const size_t v)
{
    const Vector3d& p = P(v);
    if (m_f_w) return m_f_w->value(p);
    if (v >= m_dist_memo.size()) {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        m_dist_memo.resize(std::max(v + 1, 2 * m_dist_memo.size()), {{nan, nan, nan, nan}});
    }
    std::array<double, 4>& m = m_dist_memo[v];
    if (std::memcmp(m.data(), p.data(), 3 * sizeof(double)) == 0) return m[3];
    const double d = m_bx->distance(p);
    m = {{p[0], p[1], p[2], d}};
    return d;
}

// I_0, "the input complex at the start" (main.tex, sec:offset), read from the labels before
// Growth changes the mesh: the simplices of label 1, at their exact positions.
//
// The outside of the domain is forbidden: O may lie on the boundary of the domain, dOmega (the
// faces in exactly one tet, with their edges and vertices), and may not cross it, by the same
// rules as at any forbidden simplex. The mesh has no tet outside, so the places that read one
// say so themselves:
//  - a vertex, an edge or a face of O on dOmega is on the front whatever the tets at it are
//    (on_front(), exit_front(), count_folds());
//  - the link of a vertex of dOmega, a disc of the mesh, is closed to a sphere by triangles
//    outside, never in O (lk_shape()).
// Every other rule reads the mesh alone: a simplex outside breaks no pre-condition, as it is
// forbidden and a face of no allowed simplex, and it has no f, no size and no energy. As 2D's.
grow_exact::InputComplex Growth3d::input_complex()
{
    std::vector<Vector3r> V;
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
    for (const Tuple& t : m_mesh.get_tets())
        if (m_mesh.m_tet_attribute[t.tid(m_mesh)].label == 1) add(m_mesh.oriented_tet_vids(t));
    for (const Tuple& t : m_mesh.get_faces())
        if (m_mesh.m_face_extra[t.fid(m_mesh)].label == 1) add(m_mesh.get_face_vids(t));
    for (const Tuple& t : m_mesh.get_edges())
        if (m_mesh.m_edge_attribute[t.eid(m_mesh)].label == 1)
            add(std::array<size_t, 2>{{t.vid(m_mesh), t.switch_vertex(m_mesh).vid(m_mesh)}});
    for (const Tuple& t : m_mesh.get_vertices())
        if (m_mesh.m_vertex_extra[t.vid(m_mesh)].label == 1)
            add(std::array<size_t, 1>{{t.vid(m_mesh)}});
    return grow_exact::InputComplex(std::move(V), S);
}

// f at a point, in doubles, for the log and the order of the max_tol cuts.
double Growth3d::dist_at(const Vector3d& q)
{
    return m_f_w ? m_f_w->value(q) : m_bx->distance(q);
}

const Growth3d::VtxF& Growth3d::vf(const size_t v)
{
    if (v >= m_vf_memo.size()) m_vf_memo.resize(v + 1);
    VtxF& m = m_vf_memo[v];
    const VertexAttributes& at = m_mesh.m_vertex_attribute[v];
    // Two positions held as doubles are equal exactly when their doubles are. Why: the rational
    // of each coordinate, made for this comparison alone, was 19 to 30 % of Growth and 36 %
    // of the collapses (v05_input1_out, screw15_out).
    const bool in_d = !at.m_exact.stored();
    bool same = m.id != 0;
    if (same && in_d && m.in_d)
        same = at.m_posf == m.pd;
    else
        for (int i = 0; i < 3 && same; ++i) same = at.pos_coord_equals(i, m.p[i]);
    m.in_d = in_d;
    if (in_d) m.pd = at.m_posf;
    if (!same) {
        m.id = ++m_vf_ids;
        m.p = at.pos();
        m.f2 = m_I0.sq_dist(m.p);
        m.side = grow_exact::side(m.f2, m_cp);
        m.contact = m_mesh.m_vertex_extra[v].label == 1 && m_I0.on_touching_part(m.p);
    }
    return m;
}

Rational Growth3d::f2(const size_t v)
{
    return vf(v).f2;
}

// "A point is beyond if f > delta + tau, on the level set if |f - delta| <= tau, and inside if
// f < delta - tau" (main.tex, sec:offset).
bool Growth3d::beyond(const size_t v)
{
    return vf(v).side == grow_exact::Side::Beyond;
}

Growth3d::E2 Growth3d::ekey(const size_t a, const size_t b)
{
    return E2{{std::min(a, b), std::max(a, b)}};
}

Growth3d::F3 Growth3d::fkey(F3 f)
{
    std::sort(f.begin(), f.end());
    return f;
}

Growth3d::T4 Growth3d::tkey(T4 t)
{
    std::sort(t.begin(), t.end());
    return t;
}

// 12-16 night, exact: the engine's edge id, the lowest tet at both ends times 6 plus
// the edge's local index there (TetMesh::Tuple::eid()), read by merging the two ends' sorted
// tet lists, without tuple_from_edge()'s intersection, which builds the whole list first.
// MEASURED (macOS sample, n43 wall, round 1 R3b): tuple_from_edge() 13% of the pass, inO_e()'s
// reads mostly.
size_t Growth3d::eid_of(const size_t a, const size_t b)
{
    const std::vector<size_t>& ta = m_mesh.get_one_ring_tids_for_vertex(a);
    const std::vector<size_t>& tb = m_mesh.get_one_ring_tids_for_vertex(b);
    size_t i = 0, j = 0, r = std::numeric_limits<size_t>::max();
    while (i < ta.size() && j < tb.size()) {
        if (ta[i] < tb[j]) {
            ++i;
        } else if (tb[j] < ta[i]) {
            ++j;
        } else {
            const std::array<size_t, 4> vs = m_mesh.oriented_tet_vids(ta[i]);
            for (int le = 0; le < 6; ++le) {
                const size_t x = vs[size_t(m_mesh.m_local_edges[size_t(le)][0])];
                const size_t y = vs[size_t(m_mesh.m_local_edges[size_t(le)][1])];
                if ((x == a && y == b) || (x == b && y == a)) {
                    r = ta[i] * 6 + size_t(le);
                    break;
                }
            }
            break;
        }
    }
    if (r == std::numeric_limits<size_t>::max())
        return m_mesh.tuple_from_edge({{a, b}}).eid(m_mesh);
    return r;
}

size_t Growth3d::fid_of(const F3& f)
{
    return std::get<1>(m_mesh.tuple_from_face(f));
}

Growth3d::T4 Growth3d::sorted_tet(const size_t tid)
{
    return tkey(m_mesh.oriented_tet_vids(tid));
}

size_t Growth3d::tid_of(const T4& t)
{
    return m_mesh.tuple_from_vids(t[0], t[1], t[2], t[3]).tid(m_mesh);
}

std::array<Growth3d::F3, 4> Growth3d::faces_of(const T4& t)
{
    return std::array<F3, 4>{
        {{{t[0], t[1], t[2]}}, {{t[0], t[1], t[3]}}, {{t[0], t[2], t[3]}}, {{t[1], t[2], t[3]}}}};
}

std::array<Growth3d::E2, 6> Growth3d::edges_of_tet(const T4& t)
{
    return std::array<E2, 6>{
        {{{t[0], t[1]}},
         {{t[0], t[2]}},
         {{t[0], t[3]}},
         {{t[1], t[2]}},
         {{t[1], t[3]}},
         {{t[2], t[3]}}}};
}

std::array<Growth3d::E2, 3> Growth3d::edges_of_face(const F3& f)
{
    return std::array<E2, 3>{{{{f[0], f[1]}}, {{f[0], f[2]}}, {{f[1], f[2]}}}};
}

std::vector<size_t> Growth3d::tids_at(const size_t v)
{
    return std::vector<size_t>(m_mesh.get_one_ring_tids_for_vertex(v)); // a copy: splits change it
}

std::vector<size_t> Growth3d::tids_at_edge(const size_t a, const size_t b)
{
    return m_mesh.get_incident_tids_for_edge(a, b);
}

// The tets at face f (one on the mesh boundary, else two).
std::vector<size_t> Growth3d::tids_at_face(const F3& f)
{
    return m_mesh.tets_of_face(f);
}

// The faces at edge (a, b) and at vertex v, sorted.
std::vector<Growth3d::F3> Growth3d::faces_at_edge(const size_t a, const size_t b)
{
    std::set<F3> fs;
    for (const size_t t : tids_at_edge(a, b)) {
        for (const F3& f : faces_of(sorted_tet(t))) {
            if (std::find(f.begin(), f.end(), a) != f.end() &&
                std::find(f.begin(), f.end(), b) != f.end())
                fs.insert(f);
        }
    }
    return std::vector<F3>(fs.begin(), fs.end());
}

std::vector<Growth3d::F3> Growth3d::faces_at(const size_t v)
{
    std::vector<F3> fs;
    for (const VertexFace& f : m_mesh.faces_at_vertex(v)) fs.push_back(f.face);
    return fs;
}

std::vector<size_t> Growth3d::link(const size_t s)
{
    return m_mesh.get_one_ring_vids_for_vertex(s);
}

std::vector<Growth3d::E2> Growth3d::all_edges()
{
    std::vector<E2> es;
    for (const Tuple& e : m_mesh.get_edges())
        es.push_back(ekey(e.vid(m_mesh), e.switch_vertex(m_mesh).vid(m_mesh)));
    return es;
}

std::vector<Growth3d::F3> Growth3d::all_faces()
{
    std::vector<F3> fs;
    for (const Tuple& f : m_mesh.get_faces()) fs.push_back(fkey(m_mesh.get_face_vids(f)));
    return fs;
}

std::vector<size_t> Growth3d::all_tids()
{
    std::vector<size_t> ts;
    for (const Tuple& t : m_mesh.get_tets()) ts.push_back(t.tid(m_mesh));
    return ts;
}

// A vertex of I nearer than l to W is beyond for the cuts and the claims, and stays, as O holds
// I: it is not off the target.
bool Growth3d::held_i(const size_t v)
{
    return m_has_w && m_mesh.m_vertex_extra[v].label == 1 && beyond(v);
}

// Membership in O (labels, see the top).
bool Growth3d::inO_v(const size_t v)
{
    return m_mesh.m_vertex_extra[v].label != 0;
}

bool Growth3d::inO_e(const size_t a, const size_t b)
{
    return m_mesh.m_edge_attribute[eid_of(a, b)].label != 0;
}

bool Growth3d::inO_f(const F3& f)
{
    return m_mesh.m_face_extra[fid_of(f)].label != 0;
}

bool Growth3d::inO_t(const size_t tid)
{
    return m_mesh.m_tet_attribute[tid].label != 0;
}

// R3 reads the stored vertex order (m_order). The order of a vertex a split here makes without
// the engine's split (which writes it, split_edge_after()), by init_vertex_order()'s rule on
// the stored faces (compute_vertex_order()): the split edge's order, 1 inside a tracked face,
// 0 inside a tet, as the engine's split writes it. Swaps and moves change no vertex's order,
// and the engine's collapse keeps it (collapse_apply_cache()).
void Growth3d::keep_order(const size_t v)
{
    m_mesh.m_vertex_attribute[v].m_order = m_mesh.compute_vertex_order(v);
}

// A front vertex: a vertex of O whose star holds a simplex not in O. As 2D's, read from the
// tets at v alone (exact, 12-16 night): O is closed (a face of a simplex of O is in O; R3's
// end checks it, "simplices of O or of I with a face outside it 0 (must be 0)"), so when every
// tet at v is in O, so is every face and edge at v. MEASURED (macOS sample, n44 wall, round 1
// R3b): the reading of every face and edge at v was 8% of the pass, nearly all of it at
// vertices inside O. A vertex of O on dOmega is one whatever its star, as the outside of the
// domain is forbidden (the comment at I0). The engine's box planes tell dOmega: the domain is a
// box (require_box_boundary()).
bool Growth3d::on_front(const size_t v)
{
    if (!inO_v(v)) return false;
    if (m_mesh.vertex_is_on_domain_boundary(v)) return true;
    for (const size_t tid : m_mesh.get_one_ring_tids_for_vertex(v)) {
        if (!inO_t(tid)) return true;
    }
    return false;
}

void Growth3d::grow()
{
    m_t_round = elapsed();
    // The round's R3 counts.
    m_rs = RemeshStats();
    m_round_stop = false; // the exit test passed: G after Growth, quality after R3
    m_t_r3 = 0;
    // SCRATCH 12-19 night, measurement only: the growth and exit-check times.
    m_tl_grow = 0, m_tl_exit = 0;
    // The cut tests kept from earlier rounds stay: an answer is kept with the ids of its
    // simplex's vertices (vf()), and a vertex gets a new id whenever its position is not the
    // one the id was given for, so a kept answer is read only where every vertex of the
    // simplex is where it was when the test ran, and the test reads those positions, f^2
    // there and the constants cp alone. A simplex split or removed by the remeshing is not
    // asked again under its vertices unless they are again a simplex, at the same positions,
    // with the same answer. Only the answers of simplices with a vertex no longer in the mesh
    // are dropped, to bound the memory. Why: the remeshing leaves most front vertices where
    // they were, and each round's offset growth operations ask the same tests on their stars
    // again.
    const auto gone = [&](const auto& vs) {
        for (const size_t v : vs)
            if (v >= m_mesh.vert_capacity() || !m_mesh.tuple_from_vertex(v).is_valid(m_mesh))
                return true;
        return false;
    };
    for (auto it = m_cu_e_memo.begin(); it != m_cu_e_memo.end();)
        it = gone(it->first) ? m_cu_e_memo.erase(it) : std::next(it);
    for (auto it = m_cu_t_memo.begin(); it != m_cu_t_memo.end();)
        it = gone(it->first) ? m_cu_t_memo.erase(it) : std::next(it);
    m_F = std::vector<size_t>(); // the front vertices at the round's start
    for (const Tuple& t : m_mesh.get_vertices())
        if (on_front(t.vid(m_mesh))) m_F.push_back(t.vid(m_mesh));
    m_batches = 0;
    m_od_round = m_round;
    if (m_round == 1) od_ev("Q1", 0, -1, "start");
    m_st = TakeStats();
    m_claimed_vs = std::vector<size_t>();
    m_q1_takes = 0, m_q1_after_q2 = 0, m_q2_takes = 0;
    m_q2_pushed = std::set<size_t>(), m_q2_no_restore = std::set<size_t>();
    m_queue1 = Queue(), m_queue2 = Queue();
    // The gap cuts made at each vertex taken from Q2 in the round, and the longest edge
    // at it when it was first taken (the log line after the round).
    m_gap_cuts_at = std::map<size_t, std::pair<size_t, double>>();
    for (const size_t v : m_F) m_queue1.insert(key(v));
    m_pre_ring = std::vector<size_t>();
    m_pre_vcap = 0;
    // "For each s in Q1 ... check if the pre-condition is satisfied. If yes, perform the
    // local growth operation and, if it changed the mesh or O, insert in queue Q1 [the
    // three sets]. If not, insert the vertex s in queue Q2. Keep repeating until Q1 is
    // empty" (main.tex, Implementation). Q1 is taken by the queue key, a vertex off the
    // front dropped. thm:round-ends proves that a round ends (d <= 3); more than 100 x the
    // vertex slots taken from Q1 in one round contradicts it and throws.
    m_q1_pops = 0;
    m_n_nothing = 0;
    {
        m_first = m_redo_first;
        m_redo_vs.clear();
        if (!m_first) first_pass();
        // kc is the mesh and O as they were before the cut on trial, a copy
        // kept up to date over the stars that a kept cut changed. Vertex and tet indices of
        // an undone cut are not used again (they stay removed), as everything kept by index
        // relies on it.
        m_kc = KcCopy();
        m_kc_off =
            std::unordered_set<size_t>(); // the front vertices off the level set before the cut
        m_kc_t0 = 0, m_kc_kept = 0, m_kc_undone = 0, m_kc_skipped = 0, m_kc_far_n = 0;
        // The undone cuts: the edge or triangle, and the tets (index, O or not) at its
        // vertices then.
        m_kc_tried = std::map<std::vector<size_t>, std::vector<size_t>>();
        m_kc_od_t = m_od_t;
        m_kc_od_v = m_od_v;
        m_un_t.clear();
        if (!m_stopped) kc_all();
        // How far the farthest point of an edge or a triangle past max_tol is from the
        // level set, 0 for one that no rise or dip rule applies to. The rise side by
        // kc_top(). It orders the cuts and compares edges, and decides no cut: whether a
        // rule applies stays exact.
        m_kc_far_memo = std::map<E2, double>(),
        m_kc_far_t = std::map<E2, double>(); // kc_far_t: where on the edge, the rise side
        m_kc_d = 0; // of the edge or triangle cut
        m_kc_s = -1; // the front vertex a trial of the first part is for
        m_kc_s_off = 0; // |f - delta| there before the trial
        m_kc_folds = std::set<E2>(); // the folds before the cut
        m_kc_fold_n = 0, m_kc_deep_n = 0, m_kc_short_n = 0;
        kc_all_folds();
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
        "\t[grow] round {}: vertices taken from Q2 {} (changed nothing {})",
        m_round,
        m_q2_takes,
        m_n_nothing);
    m_queue1.clear();
    m_queue2.clear();
    nf_tally(m_round, "after Growth", true); // log only
}

Key Growth3d::key(const size_t v)
{
    return Key{f2(v), v};
}

void Growth3d::note_pre(const size_t s)
{
    m_pre_ring = link(s);
    m_pre_ring.push_back(s);
    m_pre_vcap = m_mesh.vert_capacity();
    if (m_kc_on) m_kc_vs.insert(m_pre_ring.begin(), m_pre_ring.end());
}

void Growth3d::after_take(const size_t s, const size_t splits0)
{
    ++m_batches;
    m_stopped = !positively_oriented(m_round, m_batches);
    // After an operation (or a gap cut and an operation) at s that changed the mesh
    // or O: "insert in queue Q1 the front vertices in the closed stars of s, of the
    // vertices of Lk(s) before the operation, and of the vertices that the
    // operation made"; after a vertex of Q2, Lk(s) is read before the gap cut
    // (main.tex, Implementation). pre_ring holds s and Lk(s) as note_pre() read
    // them; the vertices made have indices from pre_vcap on. Q2 is left as it is.
    // Nothing is inserted after an operation that changed nothing.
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
        for (const size_t y : m_mesh.get_one_ring_vids_for_vertex(x)) put(y);
    }
}

bool Growth3d::take_no_split(const size_t s)
{
    m_claimed_vs.clear();
    const size_t splits0 = m_st.splits();
    note_pre(s);
    const bool ft_took = take(s, m_st, TAKE_NO_SPLIT, m_claimed_vs);
    if (!ft_took) return false;
    if (m_q2_pushed.count(s)) m_q2_no_restore.insert(s);
    if (!m_claimed_vs.empty() || m_st.splits() != splits0)
        od_ev("Q1", m_batches + 1, long(s), "operation");
    after_take(s, splits0);
    return true;
}

// Growth takes a front vertex, from either queue or in a sweep of max_tol cuts, only if
// it is not on the level set (within tau) or a front edge or triangle at it is past
// max_tol; during a trial, only one of the trial's.
// Why: clipped screw out, from round 5 on no front triangle is past max_tol after the
// remeshing, then the first step of the next round claims the cells across the grooves
// again (75 triangles past max_tol, up to 44 tau) and the sweeps cut at the same 50
// places in every round.
bool Growth3d::qr_takes(const size_t s)
{
    if (m_kc_on && s < m_kc_v0 && !m_kc_zone.count(s) &&
        (!m_kc_wide || vf(s).side == grow_exact::Side::OnLevelSet))
        return false;
    if (vf(s).contact) return true; // it grows as every vertex of I
    if (held_i(s)) return false;
    if (vf(s).side != grow_exact::Side::OnLevelSet) {
        if (m_kc_wide && s < m_kc_v0) m_kc_took.insert(s);
        return true;
    }
    // The pass from I takes only vertices off the level set (Uday 12-26: "bring the
    // front to the tol ... and then handle max_tol"). Why: a vertex on the level set
    // taken for a dip past max_tol gets gap cuts and no cut of its own, and the slits
    // they make close only through folds (p025_piece07_in: 92 folds after the pass, 12
    // so).
    if (m_kc_buf) return false;
    for (const F3& f : front_faces_at(s)) {
        if (cu_tri(f).rule > 1) return true;
        for (const E2& e : edges_of_face(f))
            if ((e[0] == s || e[1] == s) && cu_eclause(e) > 1) return true;
    }
    return false;
}

void Growth3d::drain_q1()
{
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
        if (!qr_takes(s)) continue;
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
void Growth3d::swp_passes()
{
    drain_q1();
    // The round order (Uday 12-16, both dimensions): the drain above is the round's
    // first R1, over the whole front. While Q2 holds a front vertex, one is taken
    // and Q1 is emptied again. Then the exit test, read where each part is
    // certified (Uday 12-24): its conditions on Growth's work, settle_mark's tests
    // on the front (G: every front vertex within tau of delta or exempt, no tested
    // point past max_tol, no gap cut due), on the state after the Growth phase; its
    // quality clause (every tet has AMIPS <= stop_energy) on the mesh after R3,
    // which runs in every round. The loop stops after the first round with both.
    // The test does not ask that the round's growth was quiet (claimed, cut and
    // released nothing; Uday 12-17): after the drain no front vertex can claim or
    // cut, so a quiet round says only that the last R3 gave growth nothing to do.
    // MEASURED (side by side, quiet growth asked and not): SUBSET9 9 of 9 converge,
    // rounds 26 -> 22, wall 124 -> 105 s; the 65 2D cases 65 of 65, rounds 151 ->
    // 75, wall 32 -> 19 s, 56 of them ending in round 1 with no R3; worst AMIPS up
    // in 3 of 9 (point 19.1 -> 88.0) and 47 of 65, all within stop_energy
    // (largest 88.6 and 94.7). Why the quality after R3: Growth cuts to make its
    // claims, and R3 moves the front only under the rule on the front
    // (front_collapse_ok()), as 2D's: within eps = l of where R3 started, so what G
    // certifies at the front vertices holds after R3, except at the front vertices
    // R3's splits make; a tested midpoint or centroid (settle_mark "edge", "face")
    // can end up to eps above where G read it. The quality is the result's.
    // MEASURED (remesh_minimal, 18 runs, the front fixed in R3): 14 converge,
    // against 11 with the whole test read before R3 (and R3 skipped in the last
    // round, as from 12-17) and 13 with it read again after R3; none lost. Why
    // until Q2 holds no front vertex: MEASURED (r1a, Q2 left at the first claim),
    // R3 runs and the vertices the gap cut made wait a round: one halving per round
    // (wall 3 -> 26 rounds; r10_sphere_convex_d_in and r2_sphere_convex_c capped at
    // 30). A vertex may be taken from Q2 more than once in a round: after a gap cut
    // at s, s goes in Q1 again, and from there in Q2 if the pre-condition still
    // fails, so the gap cut is repeated at s until every simplex
    // that breaks the pre-condition at s is smaller than l. No cap: at one
    // vertex the gap cuts stop after at most
    // 1 + log2(longest edge at s / l), because each gap cut splits the edges at s before
    // the others. Why: with at most one gap cut per vertex in a round, a remeshing
    // without a rule on Psi can undo that gap cut in every round (a 2D example: one
    // gap cut at s, three collapses give back the same state), and no round ends
    // with no gap cut due. take(TAKE_RESTORED) checks again, makes the gap cut if
    // the pre-condition still fails, and the operation if it then holds.
    logger().info(
        "\t[grow] round {} R1 pass 1 over the whole front: "
        "claims {}, metric cuts {}; queue2 {}",
        m_round,
        m_st.n_claimed,
        m_st.cuts,
        m_queue2.size());
    // Q2, one vertex at a time, the first by the queue key, and only while Q1 is
    // empty (Uday 12-27): so a gap cut is made only where no front vertex can
    // claim.
    while (!m_stopped && !m_queue2.empty()) {
        const size_t s = m_queue2.begin()->second;
        m_queue2.erase(m_queue2.begin());
        if (!on_front(s) || !qr_takes(s)) continue;
        ++m_q2_takes;
        m_claimed_vs.clear();
        const size_t splits0 = m_st.splits(), passes0 = m_st.passes;
        if (!m_gap_cuts_at.count(s)) {
            double longest = 0;
            for (const size_t x : m_mesh.get_one_ring_vids_for_vertex(s))
                longest = std::max(longest, (P(x) - P(s)).norm());
            m_gap_cuts_at[s] = {0, longest};
        }
        note_pre(s);
        take(s, m_st, TAKE_RESTORED, m_claimed_vs);
        m_gap_cuts_at[s].first += m_st.passes - passes0;
        m_n_nothing += m_claimed_vs.empty() && m_st.splits() == splits0;
        if (!m_claimed_vs.empty() || m_st.splits() != splits0)
            od_ev("Q2", m_batches + 1, long(s), "operation");
        after_take(s, splits0);
        drain_q1();
    }
}

void Growth3d::first_pass()
{
    if (!m_first) m_queue1.clear();
    swp_passes();
}

void Growth3d::first_pass_from_input()
{
    kc_begin(all_tids(), std::numeric_limits<double>::infinity());
    m_kc_on = false;
    m_kc_buf = true;
    first_pass();
    m_kc_buf = false;
    std::string l;
    m_un_t.clear();
    size_t n_unr = 0;
    if (!m_stopped)
        for (size_t v = 0; v < m_kc_v0; ++v)
            if (!kc_V()[v].m_is_removed && kc_left(v)) {
                if (unreachable(v)) {
                    ++n_unr;
                    continue;
                }
                m_redo_vs.push_back(v);
                l += fmt::format(
                    " v{} f/delta {:.3g} at {:.5g} {:.5g} {:.5g};",
                    v,
                    dist(v) / m_delta,
                    P(v)[0],
                    P(v)[1],
                    P(v)[2]);
            }
    std::vector<Vector3d> mid; // of the fold edges
    if (!m_stopped) {
        std::vector<size_t> all(m_mesh.vert_capacity());
        std::iota(all.begin(), all.end(), size_t(0));
        for (const E2& e : kc_folds_of(kc_front_edges(all)))
            if (!m_kc_folds.count(e)) mid.push_back(0.5 * (P(e[0]) + P(e[1])));
    }
    if ((!m_redo_vs.empty() || !mid.empty()) && m_redo_n < 12) {
        ++m_redo_n;
        kc_end(false, true);
        for (const Vector3d& p : mid) { // the tet with the largest smallest barycentric coordinate
            double best = -std::numeric_limits<double>::infinity();
            T4 at{};
            for (const size_t t : all_tids()) {
                const T4 q = m_mesh.oriented_tet_vids(t);
                Eigen::Matrix3d M;
                for (int i = 0; i < 3; ++i) M.col(i) = P(q[size_t(i) + 1]) - P(q[0]);
                const Vector3d b = M.inverse() * (p - P(q[0]));
                const double m = std::min(b.minCoeff(), 1 - b.sum());
                if (m > best) best = m, at = q;
            }
            l += fmt::format(" fold at {:.5g} {:.5g} {:.5g};", p[0], p[1], p[2]);
            m_redo_vs.insert(m_redo_vs.end(), at.begin(), at.end());
        }
    } else {
        m_redo_vs.clear();
        m_redo_first = false;
        if (m_od_o.is_open()) m_od_o << m_kc_dump;
        kc_all();
        kc_all_folds();
    }
    logger().info(
        "\t[grow] round {} REDO: the pass from I {}, vertices where the level set "
        "cannot be reached {}, vertices it left {}",
        m_round,
        m_redo_first ? "undone" : "kept",
        n_unr,
        l);
}

// EXPERIMENTAL_t_ops_grow on tet meshes: the 3D twin of TopoOffsetTriMesh::t_ops_grow()
// (TOpsGrow2d.cpp), the growth loop of offset-runs/loop_v01_cpp_2026-12-06/vertex_take/DESIGN.md
// (D relative to the take at s; precondition (C), PRECONDITION_C.md; termination open). 2D says
// what each rule is, why, and what measured it; the comments here say where 3D differs and why
// (the checks of vertex_take/PORT_3D_CHECK_12-13.md). Cells are tets: a simplex is a vertex, an
// edge, a face or a tet, and Lk(s) is a triangulated surface, so (C) also reads faces (s, x, y)
// and tets (s, x, y, z).
//
// Membership in O is per simplex: the vertex, edge, face and tet labels (1 on I, 2 on the rest of
// O, 0 off O). The split hooks (EdgeSplittingTet.cpp, THE SPLIT RULE) carry a simplex's label and
// its region and face tags to its pieces; the edge tags (curves), held by edge id in the engine's
// feature tags once hold_curves_and_points() has run, are carried by the edge split's hooks and,
// for the face and tet splits, here (split_cells(), below).
void TopoOffsetTetMesh::t_ops_grow()
{
    Growth3d(*this).run();
}

} // namespace wmtk::components::topological_offset
