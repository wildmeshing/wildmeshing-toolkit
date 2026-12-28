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
    // l: EXPERIMENTAL_t_ops_growth_termination_len, explicit and separate from the trace's
    // tolerance. As 2D's.
    m_l_term = read_termination_len(m_mesh.m_offset_params);
    m_l_exact = Rational(m_l_term); // the guard l of the pre-condition
    // f^2 at a vertex, exact: a vertex test compares the rational f^2 with the square of a
    // positive rational bound; a bound that is not positive decides alone. Kept with the exact
    // position it was read at, the side of the level set there, and an id that no other vertex or
    // position has, so what depends on some vertices' positions alone is kept with their ids. cp:
    // the tests' constants, exact. dist() and dist_at(), in doubles, are for the log and frames.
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

    // The forbidden set W gets a level set of its own at distance l (add_forbidden()): O's target
    // is f_I <= delta and d_W >= l. So the root cuts land the front there, a simplex at W has a
    // beyond vertex and is never claimed, and no gap cut goes towards W. W: the forbidden vertices,
    // edges and faces of the allowed tets, the only place O can meet it. The inside of a forbidden
    // region does not count, nor its surface where the tags allow it, as where that surface is I.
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
        m_dump.open(m_mesh.m_offset_params.output_path + "_operations.txt");
    m_dump_why = "cut";


    m_frames = m_mesh.m_offset_params.debug_output;
    m_out = m_mesh.m_offset_params.output_path;

    // Every point of a tracked complex stays within env of the set it covered at the start: an
    // envelope of its own for each, not one around all of them.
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
    // After a collapse, a swap or a smoothing move every point of |I| is within env of |I_0|. The
    // engine holds a tracked face to the envelopes of the start boundaries whose labels it
    // carries, so this holds at a face of I with a label no tracked face off I carries, and between
    // two tets of I, where f = 0. Any other face of I (I an intersection or a difference of tags)
    // gets one more label, whose envelope is around the tracked faces of I_0. As 2D's.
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
    // The remeshing runs the engine's passes under its rules for the tracked features (envelopes,
    // curve tubes, point ball), with the loop's own rules (O, the level set, (C)) as hooks. Every
    // tracked face is kept to its labels' envelopes from the start, those under the front included.
    // Why: else collapses along a curved input surface left up to 145 faces outside its envelope.
    m_mesh.m_t_ops_grow_hold_tracked = true;
    if (!m_mesh.envelope_for(-1))
        log_and_throw_error("EXPERIMENTAL_t_ops_grow: the growth loop needs the input's envelope");
    // settle_mark: the tested points of the exit test's max_tol clause: the front vertices, and
    // optionally the midpoints of the front edges ("edge") or the centroids of the front faces
    // ("face"). The spec's default, "vertex_edge", is the offset loop's, so a growth config must
    // set the key. As 2D's.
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

// I_0, the input complex at the start: the simplices of label 1 at their exact positions, read
// before Growth changes the mesh.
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
    // Two positions stored as doubles are equal exactly when their doubles are. Why: making the
    // rationals for this comparison alone took 19 to 30 % of Growth.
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

// Beyond if f > delta + tau, on the level set if |f - delta| <= tau, inside if f < delta - tau.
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

// The engine's edge id: the lowest tet at both ends times 6 plus the edge's local index there
// (TetMesh::Tuple::eid()), read by merging the two ends' sorted tet lists. Why:
// tuple_from_edge() builds the whole list first and took 13 % of the collapse pass.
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
bool Growth3d::fixed_input_vertex(const size_t v)
{
    return m_has_w && m_mesh.m_vertex_extra[v].label == 1 && beyond(v);
}

// Membership in O (the labels; the class comment).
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

// A front vertex: a vertex of O whose star holds a simplex not in O, read from the tets at v
// alone: O is closed, so when every tet at v is in O, so is every face and edge at v. A vertex
// of O on dOmega is one whatever its star, as the outside of the domain is forbidden. The
// domain is a box (require_box_boundary()), so its planes tell dOmega.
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
    m_round_stop = false;
    m_t_r3 = 0;
    // The growth and exit-test times, for the log.
    m_time_grow = 0, m_time_exit = 0;
    // Kept cut tests stay from round to round: an answer is kept with its simplex's vertex ids
    // (vf()), and a vertex gets a new id whenever its position changes, so an answer is read only
    // where the simplex and its positions are unchanged; the test reads nothing else. Only answers
    // with a vertex no longer in the mesh go, to bound the memory. Why: the remeshing leaves most
    // front vertices in place, and each round asks the same tests on their stars again.
    const auto gone = [&](const auto& vs) {
        for (const size_t v : vs)
            if (v >= m_mesh.vert_capacity() || !m_mesh.tuple_from_vertex(v).is_valid(m_mesh))
                return true;
        return false;
    };
    for (auto it = m_edge_cut_memo.begin(); it != m_edge_cut_memo.end();)
        it = gone(it->first) ? m_edge_cut_memo.erase(it) : std::next(it);
    for (auto it = m_triangle_rule_memo.begin(); it != m_triangle_rule_memo.end();)
        it = gone(it->first) ? m_triangle_rule_memo.erase(it) : std::next(it);
    m_F = std::vector<size_t>(); // the front vertices at the round's start
    for (const Tuple& t : m_mesh.get_vertices())
        if (on_front(t.vid(m_mesh))) m_F.push_back(t.vid(m_mesh));
    m_batches = 0;
    m_dump_round = m_round;
    if (m_round == 1) dump_operation("Q1", 0, -1, "start");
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
    // Q1: for each s, if the pre-condition holds, make the offset growth operation and, if it
    // changed the mesh or O, insert the front vertices around it in Q1 (after_take()); if not,
    // insert s in Q2. Until Q1 is empty. Q1 is taken by the queue key, a vertex off the front
    // dropped. A round ends (d <= 3); more than 100 x the vertex slots taken from Q1 in one round
    // contradicts that and throws.
    m_q1_pops = 0;
    m_n_nothing = 0;
    {
        m_first = m_redo_first;
        m_redo_vs.clear();
        if (!m_first) first_pass();
        // trial_copy is the mesh and O as they were before the cut on trial, a copy
        // kept up to date over the stars that a kept cut changed. Vertex and tet indices of
        // an undone cut are not used again (they stay removed), as everything kept by index
        // relies on it.
        m_trial_copy = TrialCopy();
        m_off_before =
            std::unordered_set<size_t>(); // the front vertices off the level set before the cut
        m_trial_first_cell = 0, m_trials_kept = 0, m_trials_undone = 0, m_trials_skipped = 0,
        m_undone_past = 0;
        // The undone cuts: the edge or triangle, and the tets (index, O or not) at its
        // vertices then.
        m_undone_cuts = std::map<std::vector<size_t>, std::vector<size_t>>();
        m_dump_cells_before = m_dump_cells;
        m_dump_vertices_before = m_dump_vertices;
        m_gap_memo.clear();
        if (!m_stopped) copy_all();
        // How far the farthest point of an edge or a triangle past max_tol is from the
        // level set, 0 for one that no rise or dip rule applies to. The rise side by
        // farthest_point(). It orders the cuts and compares edges, and decides no cut: whether a
        // rule applies stays exact.
        m_past_on_edge_memo = std::map<E2, double>(),
        m_rise_point = std::map<E2, double>(); // rise_point: where on the edge, the rise side
        m_trial_distance = 0; // of the edge or triangle cut
        m_trial_vertex = -1; // the front vertex a trial of the first part is for
        m_trial_vertex_off = 0; // |f - delta| there before the trial
        m_folds_before = std::set<E2>(); // the folds before the cut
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
        "\t[grow] round {}: vertices taken from Q2 {} (changed nothing {})",
        m_round,
        m_q2_takes,
        m_n_nothing);
    m_queue1.clear();
    m_queue2.clear();
    log_folds(m_round, "after Growth", true); // log only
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
    if (m_trial_on) m_trial_vertices.insert(m_pre_ring.begin(), m_pre_ring.end());
}

void Growth3d::after_take(const size_t s, const size_t splits0)
{
    ++m_batches;
    m_stopped = !positively_oriented(m_round, m_batches);
    // After an operation (or a gap cut and an operation) at s that changed the mesh or O, insert
    // in Q1 the front vertices in the closed stars of s, of the vertices of Lk(s) before it, and of
    // the vertices it made; after a vertex of Q2, Lk(s) is read before the gap cut. pre_ring holds
    // s and Lk(s) as note_pre() read them; the vertices made have ids from pre_vcap on. Q2 is left
    // as it is; nothing is inserted after an operation that changed nothing.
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
        dump_operation("Q1", m_batches + 1, long(s), "operation");
    after_take(s, splits0);
    return true;
}

// A front vertex is taken, from either queue or by a max_tol cut, only if it is off the level
// set or a front edge or triangle at it is past max_tol; during a trial, only one of the
// trial's. Why: otherwise, once the remeshing leaves nothing past max_tol, each round claimed
// the cells across the grooves of a clipped screw again and cut at the same 50 places.
bool Growth3d::may_take(const size_t s)
{
    if (m_trial_on && s < m_trial_first_vertex && !m_cut_zone.count(s) &&
        (!m_trial_takes_all || vf(s).side == grow_exact::Side::OnLevelSet))
        return false;
    if (vf(s).contact) return true; // it grows as every vertex of I
    if (fixed_input_vertex(s)) return false;
    if (vf(s).side != grow_exact::Side::OnLevelSet) {
        if (m_trial_takes_all && s < m_trial_first_vertex) m_trial_took.insert(s);
        return true;
    }
    // The pass from I takes only vertices off the level set: the front is brought to the level set
    // first, max_tol after. Why: a vertex on the level set taken for a dip past max_tol gets gap
    // cuts and no cut of its own, and the slits they make close only through folds.
    if (m_dump_to_trial) return false;
    for (const F3& f : front_faces_at(s)) {
        if (triangle_rule(f).rule > 1) return true;
        for (const E2& e : edges_of_face(f))
            if ((e[0] == s || e[1] == s) && edge_rule(e) > 1) return true;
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
void Growth3d::swp_passes()
{
    drain_q1();
    // The drain above is the round's first pass over the whole front; while Q2 holds a front
    // vertex, one is taken and Q1 is drained again. s may return to Q2 after its gap cut until
    // every simplex that breaks the pre-condition at s is smaller than l, at most 1 + log2(longest
    // edge at s / l) times. With a cap of one per round, collapses could undo the gap cut every
    // round and no round would end with none due.
    logger().info(
        "\t[grow] round {} R1 pass 1 over the whole front: "
        "claims {}, metric cuts {}; queue2 {}",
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
            for (const size_t x : m_mesh.get_one_ring_vids_for_vertex(s))
                longest = std::max(longest, (P(x) - P(s)).norm());
            m_gap_cuts_at[s] = {0, longest};
        }
        note_pre(s);
        take(s, m_st, TAKE_RESTORED, m_claimed_vs);
        m_gap_cuts_at[s].first += m_st.passes - passes0;
        m_n_nothing += m_claimed_vs.empty() && m_st.splits() == splits0;
        if (!m_claimed_vs.empty() || m_st.splits() != splits0)
            dump_operation("Q2", m_batches + 1, long(s), "operation");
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
    trial_begin(all_tids(), std::numeric_limits<double>::infinity());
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
        for (const E2& e : folds_of(front_edges_at(all)))
            if (!m_folds_before.count(e)) mid.push_back(0.5 * (P(e[0]) + P(e[1])));
    }
    if ((!m_redo_vs.empty() || !mid.empty()) && m_redo_n < 12) {
        ++m_redo_n;
        trial_end(false, true);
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

// The growth loop on tet meshes (Growth3d, which says the method).
void TopoOffsetTetMesh::t_ops_grow()
{
    Growth3d(*this).run();
}

} // namespace wmtk::components::topological_offset
