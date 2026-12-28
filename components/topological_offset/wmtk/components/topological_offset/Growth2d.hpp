#pragma once

#include "GrowthShared.hpp"
#include "TOpsGrowExact.hpp"
#include "TopoOffsetTriMesh.h"
#include "TrackedFeatures.hpp"

#include <array>
#include <chrono>
#include <deque>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace wmtk::components::topological_offset {

// The growth loop of the topological offset on a triangle mesh (EXPERIMENTAL_t_ops_grow): the
// claimed region O grows from the input I to the level set f = delta of f, the exact distance to
// I, and the mesh is remeshed around it. O is kept in the vertex, edge and face labels (1 on I, 2
// on the rest of O, 0 off O); the split hooks carry labels and tags to the pieces.
//
// The method is Growth3d's one dimension down; its class comment gives each rule and why. Here
// only edges are cut (the root, rise and dip rules), a fold is at a vertex, and the link of a
// vertex is a circle.
//
// Terms, in both dimensions. St(s): the simplices that contain s; Cl St(s): those and their
// faces; Cl St_O(s): the simplices of O that contain s, and their faces. Forbidden or allowed:
// per simplex, by its tracked feature. D(s), D'(s): the largest subcomplexes of allowed and of
// forbidden simplices in Cl St(s). A simplex breaks (C), the pre-condition, if it is an allowed
// simplex of St(s) with a forbidden face; one smaller than l (its longest edge) need not satisfy
// it. A front vertex: a vertex of O with a simplex off O in its star.
//
// run() sets up and then, per round:
//  - grow(): the offset growth operations (take()) at front vertices, by two queues, Q1 (the
//    operation where the pre-condition holds) and Q2 (a gap cut first). Until a pass from I is
//    kept, a round starts from I: the start cut, then the pass, undone if it leaves a vertex of
//    the mesh it started from off the level set, or a fold (at most 12 times). After that, each
//    operation at a front vertex off the level set is a trial (trials()), then each max_tol cut
//    left (max_tol_cuts()), kept or undone by Growth3d's rules.
//  - exit_test(), on the state after growth: no gap cut is due at a front vertex off the level
//    set, and no triangle's AMIPS is above stop_energy; refine_sizing() halves the sizing where
//    the front is off, floored at l. The run stops only if every such place is at the floor and
//    no pass from I was undone; then the remeshing is skipped and this state is the output.
//  - remesh(): the engine's split, collapse, swap and smoothing passes, with the loop's rules on
//    O, I, the level set, folds and the front envelope as hooks.
//
// The outside of the domain is forbidden: O may lie on dOmega (the edges in one triangle), not
// cross it. A vertex or an edge of O on dOmega is on the front whatever its star, and the link of
// a vertex of dOmega is closed to a circle by two edges outside (closed_link()); no other rule
// reads the outside.
class Growth2d
{
public:
    explicit Growth2d(TopoOffsetTriMesh& mesh);
    void run();

private:
    using Tuple = TriMesh::Tuple;
    using EdgeSplitMode = TopoOffsetTriMesh::EdgeSplitMode;
    using OpRules = TopoOffsetTriMesh::OpRules;
    using FoldTest = TopoOffsetTriMesh::FoldTest;
    using VertexAttributes = TopoOffsetTriMesh::VertexAttributes;
    using EdgeAttributes = TopoOffsetTriMesh::EdgeAttributes;
    using FaceAttributes = TopoOffsetTriMesh::FaceAttributes;


    // I is what the selection names, a tag expression or tracked features; which side O grows into
    // is decided by the forbidden features alone. A region's boundary as I: select its curves, e.g.
    // "curve ambient | tag_0".
    using Direction = Parameters::Offset::Direction;
    struct VtxF
    {
        size_t id = 0; // 0: not read
        bool in_d = false; // the position is the doubles pd
        Vector2d pd;
        Vector2r p;
        Rational f2;
        grow_exact::Side side = grow_exact::Side::OnLevelSet;
        bool contact = false; // of I and on the forbidden set, where the tags allow it
    };
    // A set of simplices by membership tests (D(s)).
    struct SetDef
    {
        std::function<bool(size_t)> v;
        std::function<bool(size_t, size_t)> e;
        std::function<bool(size_t)> f; // by face id
    };
    // A take's counts, summed over a round's takes, and over the run.
    struct TakeStats
    {
        size_t n_claimed = 0, n_nothing = 0, simplices = 0;
        // Restoring (C): gap cuts, and their splits of edges (at the midpoint).
        size_t passes = 0, split_e = 0;
        // Breaking simplices not smaller than l left when the operation runs (after the gap cut),
        // summed over the takes.
        size_t left = 0;
        // Metric cuts, claimed simplices outside D(s) (must be 0).
        size_t cuts = 0, outside_D = 0;
        // Operations not run because the pre-condition still failed after the gap cut.
        size_t no_take = 0;
        // give-ups made
        size_t releases = 0;
        // Log only: the candidates purity dropped (edges of tracked curves, vertices that joined
        // only with them) and the edges and vertices give-ups removed.
        size_t purity_drop_e = 0, purity_drop_v = 0;
        // Log only, per side, [0] claims, [1] give-ups: operations tested; made; refused by the
        // manifold rule at s; at another vertex of the changed triangles only; by the meeting set
        // only.
        std::array<std::array<size_t, 5>, 2> refusals{};
        size_t rule_cuts = 0; // the cut rules' splits (cut_star())
        size_t splits() const { return split_e + cuts + rule_cuts; }
        void add(const TakeStats& o)
        {
            n_claimed += o.n_claimed;
            n_nothing += o.n_nothing;
            simplices += o.simplices;
            passes += o.passes;
            split_e += o.split_e;
            left += o.left;
            cuts += o.cuts;
            outside_D += o.outside_D;
            no_take += o.no_take;
            releases += o.releases;
            purity_drop_e += o.purity_drop_e;
            purity_drop_v += o.purity_drop_v;
            for (size_t j = 0; j < 2; ++j) {
                for (size_t i = 0; i < 5; ++i) refusals[j][i] += o.refusals[j][i];
            }
            rule_cuts += o.rule_cuts;
        }
    };
    // The pre-condition. Purity: every simplex of O is a face of a triangle of O, so an operation
    // claims triangles with their faces, and a give-up also removes what of label 2 no triangle of
    // O then holds. The manifold rule: after the operation Lk_O(s) is one arc or the whole link L,
    // a circle with one edge per triangle at s (closed_link()): X = L, or X and the rest of L are
    // non-empty and connected through shared vertices.
    using LinkEdge = std::array<size_t, 2>; // an edge of L, sorted
    using Link = std::map<size_t, LinkEdge>; // per triangle at s (by face id), its link edge
    struct LabelState
    {
        std::set<size_t> f_off, f_on, v_off, v_on;
        std::set<LinkEdge> e_off, e_on;
    };
    // The cut rules, on edges: root (an inside and a beyond end: cut at a point with |f - delta| <=
    // tau'), rise (no beyond end, a point with f >= delta + max_tol: cut there), dip (no inside
    // end, a point with f <= delta - max_tol: cut there; rise wins over dip). Exact, closed tests
    // (>=: else a fair order need not end), the point rational, then rounded (split_mid()).
    // edge_rule(): the rule at edge e, 0 if none, and its cut, kept with the ends' ids.
    struct EdgeRule
    {
        int rule = 0;
        grow_exact::Cut cut; // t from the edge's first end
        bool contact = false; // the root cut of an edge from a contact, as 3D's
    };
    struct EdgeRuleMemo
    {
        std::array<size_t, 2> at{};
        EdgeRule t;
    };
    // Whether a rule applies to an edge of triangle f, kept with its vertex ids (vf()). cut_star()
    // lists only the edges of such triangles, so every pass lists the same edges.
    struct CellCutMemo
    {
        std::array<size_t, 3> at{};
        bool cut = false;
    };
    // Per round (log): passes that ran the rules, cuts per rule, of them edges of tracked curves
    // and of them the domain wall (an edge in one triangle).
    struct CutCounts
    {
        size_t calls = 0, tracked = 0, wall = 0;
        std::array<size_t, 3> cut{};
    };
    // The take at front vertex s, reading and changing only Cl St(s): TAKE_NO_SPLIT (from Q1):
    // nothing if the pre-condition fails; TAKE_RESTORED (from Q2): the gap cut first, no operation
    // if it still fails; TAKE_CHECK: nothing happens, whether it fails; TAKE_GAP: the gap cut
    // alone, if one is due, whether it was made. claimed_vs gets the vertices of the claimed
    // simplices.
    enum TakeMode { TAKE_NO_SPLIT, TAKE_RESTORED, TAKE_CHECK, TAKE_GAP };
    struct RemeshStats
    {
        size_t splits = 0, collapses = 0, short_left = 0, swaps = 0;
        // R3b's refusals by the loop's rules, over its pass (the collapse hooks count them): O (a
        // vertex of O on no edge of O; a vertex of O's boundary or one-dimensional part off them;
        // with other than two of their edges; their link condition), the same rules read for I
        // (c_i), the level set (b newly on the front off the level set; Rule V), a new triangle
        // flat. The engine's own refusals are not counted here.
        size_t c_o_alone = 0, c_off_o = 0, c_o_branch = 0, c_o_link = 0, c_i = 0, c_join = 0,
               c_flat = 0;
        // The rule on the front (m_t_ops_grow_collapse_vertex), per try: collapses removing a
        // front vertex along an edge that is not a front edge (c_front), refused by (a), by (b),
        // admitted by both; smoothing moves of a front vertex refused by the rule on f, by (a), by
        // (b) (R3d).
        size_t c_front = 0, c_env_a = 0, c_env_b = 0, c_env_ok = 0, d_env_f = 0, d_env_a = 0,
               d_env_b = 0;
        // R3c's refusals by the loop's rules (the swap hook counts them): an edge of O's boundary
        // or one-dimensional part, that is, a front edge; of I's (s_i); two triangles of different
        // tracked features; of different labels; a new triangle flat.
        size_t s_o = 0, s_i = 0, s_feature = 0, s_label = 0, s_flat = 0;
        size_t c_after = 0; // front vertices where the pre-condition fails after R3
        // R3b, EXPERIMENTAL_t_ops_grow_collapse_front_band: a new front edge off the tolerance.
        size_t c_band = 0;
        // Tracked curve edges, the wall left out, after the remeshing, and per curve those the
        // engine's collapse test does not read (no stored tracking, an end off the stored surface,
        // or no tube).
        size_t env_edges = 0;
        std::map<int, size_t> env_untested;
        // Seconds: R3a, R3b and R3c alone (the (C) readings, the orientation check and the
        // counts after them left out).
        double t_passes = 0;
        // R3d, the smoothing pass: vertices moved, of them on the front, on a tracked curve, a
        // tracked point; frozen (the vertices on dOmega); refused by the side rule; the engine's
        // counts (smooth_vertex_2d()); front vertices off the level set by more than tol before
        // and after; seconds.
        size_t d_moved = 0, d_moved_front = 0, d_moved_curve = 0, d_moved_point = 0, d_wall = 0,
               d_side = 0, d_accepted = 0, d_pre_inverted = 0, d_envelope = 0, d_inverted = 0,
               d_quality = 0, d_off_before = 0, d_off_after = 0;
        double t_smooth = 0;
        // The vertices R3d's rounding sweep rounded, and the un-rounded left after it; anchored
        // tracked points R3d gave a move.
        size_t d_rounded = 0, ur_left = 0, d_ball = 0;
    };
    using FrontSeg = std::array<Vector2d, 2>;
    struct ExitFront
    {
        size_t edges = 0, verts = 0; // front simplices tested
        size_t e_fail = 0, v_fail = 0; // failing
        size_t v_beyond = 0; // log only: the front vertices that are beyond
        // Log only: every front vertex that fails the front part of the exit test, by its clause:
        // beyond (the v_beyond counted), or not beyond with a gap cut due (v_fail - v_beyond).
        // Complete, in vertex order; the log line after the test prints them all.
        std::vector<size_t> beyond_vs, due;
        // The front vertices on dOmega; of them, failing; exempt, that is, inside and not failing;
        // of the exempt, those with every triangle at them in O. A pass says nothing of f at the
        // exempt ones, so their number is reported.
        size_t dom = 0, dom_fail = 0, dom_exempt = 0, dom_full = 0;
    };
    using Queue = std::set<Key, QueueOrder>;
    // The mesh's simplices, each by its sorted vertices.
    using E2 = std::array<size_t, 2>;
    // The mesh and O as they were before the cut on trial (trial_begin()).
    struct TrialCopy
    {
        std::vector<TriMesh::VertexConnectivity> v;
        std::vector<TriMesh::TriangleConnectivity> t;
        std::decay_t<decltype(TopoOffsetTriMesh::m_vertex_attribute.m_attributes)> va;
        std::decay_t<decltype(TopoOffsetTriMesh::m_vertex_extra.m_attributes)> vx;
        std::decay_t<decltype(TopoOffsetTriMesh::m_edge_attribute.m_attributes)> ea;
        std::decay_t<decltype(TopoOffsetTriMesh::m_edge_extra.m_attributes)> ex;
        std::decay_t<decltype(TopoOffsetTriMesh::m_face_attribute.m_attributes)> fa;
        std::decay_t<decltype(TopoOffsetTriMesh::m_face_extra.m_attributes)> fx;
    };
    // The mesh's connectivity, private to TriMesh (GrowthTrial2d.cpp, by an explicit
    // instantiation).
    SlotPool<TriMesh::VertexConnectivity>& vertex_connectivity();
    SlotPool<TriMesh::TriangleConnectivity>& cell_connectivity();


    // Growth2d.cpp
    static TopoOffsetTriMesh& checked(TopoOffsetTriMesh& mesh);
    double elapsed();
    const Vector2d& P(const size_t v);
    double dist(const size_t v);
    grow_exact::InputComplex input_complex();
    double dist_at(const Vector2d& x);
    const VtxF& vf(const size_t v);
    Rational f2(const size_t v);
    bool beyond(const size_t v);
    Tuple edge_tuple(const size_t a, const size_t b);
    std::array<size_t, 2> ekey(const size_t a, const size_t b);
    std::array<size_t, 3> fkey(const size_t fid);
    size_t eid_of(const size_t a, const size_t b);
    size_t fid_of(const size_t a, const size_t b, const size_t c);
    std::vector<std::array<size_t, 2>> all_edges();
    std::vector<size_t> all_fids();
    bool fixed_input_vertex(const size_t v);
    bool inO_v(const size_t v);
    bool inO_e(const size_t a, const size_t b);
    bool inO_f(const size_t fid);
    bool on_front(const size_t v);
    void grow();
    Key key(const size_t v);
    void note_pre(const size_t s);
    void after_take(const size_t s, const size_t splits0);
    bool take_no_split(const size_t s);
    bool may_take(const size_t s);
    void drain();
    void swp_passes();
    void first_pass();
    void first_pass_from_input();

    // GrowthCondition2d.cpp
    std::vector<size_t> link(const size_t s);
    void sync();
    template <class M, class K, class R>
    int memo(M& m, const K& key, const R& read);
    int feature_f(const size_t fid);
    int feature_e(const size_t a, const size_t b);
    int feature_v(const size_t v);
    bool allowed_face(const size_t fid);
    bool allowed_edge(const size_t a, const size_t b);
    bool allowed_vertex(const size_t v);
    bool claimed_forbidden(const size_t fid);
    size_t forbidden_in_O();
    Link link_of(const size_t s);
    std::set<LinkEdge> closed_link(const Link& lk);
    bool connected(const std::vector<LinkEdge>& T);
    bool arc_test(const std::set<LinkEdge>& X, const std::set<LinkEdge>& A);
    bool low_e(const size_t a, const size_t b);
    bool low_v(const size_t v);
    LinkEdge link_edge_key(const size_t a, const size_t b);
    bool ov_f(const LabelState& o, const size_t f);
    bool ov_e(const LabelState& o, const size_t a, const size_t b);
    bool ov_v(const LabelState& o, const size_t v);
    int link_shape(const LabelState& o, const size_t v);
    bool links_ok(const LabelState& o, const size_t v);
    bool meeting_set_ok(const std::vector<size_t>& T, const LabelState& S);
    LabelState state_after(const size_t s, const std::vector<size_t>& T, const bool claim);
    bool pre_condition(
        const size_t s,
        const std::vector<size_t>& T,
        const bool claim,
        const bool self,
        TakeStats& st,
        LabelState& o);
    void check_input();
    bool large(const size_t fid);

    // GrowthCuts2d.cpp
    void split_mid(const size_t a, const size_t b, const Rational& from_a);
    std::optional<grow_exact::Cut> root_cut_at_contact(const VtxF& a, const VtxF& b);
    EdgeRule read_edge_rule(const VtxF& a, const VtxF& b);
    const EdgeRule& edge_rule(const std::array<size_t, 2>& e);
    bool cut_at_cell(const size_t f);
    std::pair<double, double> farthest_point(const std::array<size_t, 2>& e);
    void cut_edge(const std::array<size_t, 2>& e, const Rational* t_at = nullptr);
    size_t cut_star(const size_t s);
    void start_cut_beside_forbidden();
    void cut_level_set_crossings();
    void start_cut();
    void max_tol_cuts();

    // GrowthOperation2d.cpp
    bool positively_oriented(const int r, const size_t b);
    bool take(const size_t s, TakeStats& st, const TakeMode mode, std::vector<size_t>& claimed_vs);

    // GrowthTrial2d.cpp
    std::set<size_t> folds_among(const std::vector<size_t>& vs);
    std::vector<size_t> cells_around(const std::vector<size_t>& x);
    bool skip_undone(const std::vector<size_t>& x);
    bool off_level_set(const size_t v);
    template <class To, class From>
    void copy_entry(To& to, const From& from, const size_t i);
    void copy_cell(const size_t f, const bool back);
    void copy_vertex(const size_t v, const bool back);
    void copy_all();
    double past_on_edge(const E2& e);
    std::set<size_t> folds_of(const std::vector<size_t>& vs);
    std::vector<size_t> live_vertices();
    void read_folds();
    void trial_begin(const std::vector<size_t>& fs, const double d);
    bool trial_end(const bool gap = false, const bool undo = false);
    void trials();

    // GrowthRemesh2d.cpp
    double amips_q(const std::array<size_t, 3>& vs);
    double sizing(const size_t a, const size_t b);
    bool curve_e(const size_t a, const size_t b);
    bool in_c(const bool of_i, const int label);
    bool sub_edge(const bool of_i, const size_t a, const size_t b);
    template <class InSub>
    bool sub_link_ok(const size_t u, const size_t v, const InSub& in_sub);
    int merge_label(const int x, const int y);
    void set_remesh_hooks();
    void memo_forget(const std::vector<std::array<size_t, 3>>& ts);
    void remesh_begin();
    void remesh_end();
    unsigned long split_long_edges();
    bool o_rules_front(const size_t a, const size_t b, RemeshStats& rs);
    bool front_edge(const size_t x, const size_t y);
    bool rules_sub(const bool of_i, const size_t a, const size_t b, RemeshStats& rs);
    bool rules_link(const bool of_i, const size_t a, const size_t b, RemeshStats& rs);
    std::vector<FrontSeg> front_at(const size_t v, const Vector2d& p);
    std::unique_ptr<Envelope> front_envelope(const std::vector<FrontSeg>& g, const double eps);
    bool in_envelope(const Envelope* env, const std::vector<FrontSeg>& g);
    bool front_within(
        const std::vector<FrontSeg>& made,
        const std::vector<FrontSeg>& before,
        size_t& n_a,
        size_t& n_b);
    bool front_collapse_ok(const size_t a, const size_t b, RemeshStats& rs);
    void collapse_fixup(const size_t a, const size_t b);
    void collapse_short_edges(RemeshStats& rs);
    void swap_edges(RemeshStats& rs);
    int feature_dim_v(const size_t v);
    void smooth_vertices(RemeshStats& rs);
    void remesh_passes(RemeshStats& rs);
    void init_sizing();
    void remesh();

    // GrowthExit2d.cpp
    bool open_cell(const size_t f);
    unsigned long component(const size_t v0);
    bool forbidden_in_gap(const size_t f);
    char gap_kind(const size_t f0);
    bool unreachable(const size_t v);
    bool breaks_c(const size_t v);
    size_t front_breaking_C();
    void envelope_reach(RemeshStats& rs);
    ExitFront exit_front();
    void exit_test();
    void refine_sizing();

    // GrowthOutput2d.cpp
    void dump_operation(const std::string& what);
    std::pair<double, double> shortest_edges();
    std::pair<size_t, long long> topology(const std::function<bool(int)>& member);
    std::string topo_str();
    std::string counts_str();
    void write_cells(
        const std::string& path,
        const std::vector<std::pair<std::vector<size_t>, std::array<int, 4>>>& cells);
    void frame(const std::string& path, const bool whole);
    void band_frame(const int round);
    std::vector<std::array<size_t, 3>> feature_counts();
    std::string features_json(const std::vector<std::array<size_t, 3>>& c);
    std::string remesh_state();
    void log_folds(const size_t rnd, const char* when, const bool at_growth);
    void log_round();
    void log_end();

    // the mesh Growth works on, a friend
    TopoOffsetTriMesh& m_mesh;
    // the run's start, for elapsed()
    const std::chrono::steady_clock::time_point m_t_start;
    // delta, the offset distance
    const double m_delta;
    // f: the exact distance to I
    const std::shared_ptr<const ExactBandIntegral2D>& m_bx;
    // tau, the vertex tolerance: beyond if f > delta + tau, on the level set if |f - delta| <= tau,
    // inside if f < delta - tau. The set-up checked max_tol > tau and 0 < tau' < min(tau, max_tol -
    // tau) exactly.
    const double m_tol;
    // I_0 with the forbidden set added
    const grow_exact::InputComplex* m_f_w = nullptr;
    // I_0, the input complex at the start
    grow_exact::InputComplex m_I0;
    // l, the target length: the guard of the pre-condition, the sizing floor, 4 eps
    double m_l_term{};
    // l, exact
    Rational m_l_exact{};
    // the stall refinement: the worst AMIPS of the last check, the rounds still to wait
    double m_stall_worst = 0.;
    int m_stall_cooldown = 0;
    // max_tol
    double m_max_tol{};
    // the cut tests' constants, exact
    grow_exact::CutParams m_cp{};
    // vf()'s entries; a deque, so growing it keeps the references vf() gave
    std::deque<VtxF> m_vf_memo{};
    // the last id given to a vertex position
    size_t m_vf_ids = 0;
    // the output tags of the offset, left out of the features
    CellTag m_out_ids{};
    // The permission: every simplex lies in exactly one tracked feature (a region, a curve or a
    // point; tracked_feature_*), and its permission is that feature's, with no union: a tagged
    // curve in a forbidden region stays allowed. Everything is allowed but the features named in an
    // entry [t, name, "forbid"] of EXPERIMENTAL_t_ops_allow_contact. self_touch: O may touch
    // itself.
    bool m_self_touch = false;
    // the forbidden features' names
    std::set<std::string> m_forbid_names{};
    // the features met so far, with the output tags left out
    TrackedFeatures m_tfs{};
    // per feature, whether it is forbidden
    std::vector<char> m_forbidden{};
    // Each simplex's feature, kept by its sorted vertices. A feature reads only the tags and edge
    // records in the simplex's closed star, which a split carries to the pieces, so an entry stays
    // true while only splits change the mesh; collapses and swaps drop the entries they make untrue
    // (memo_forget()). Why: the features were 64 % of the run.
    std::unordered_map<size_t, int, SimplexHash> m_memo_v{};
    std::unordered_map<std::array<size_t, 2>, int, SimplexHash> m_memo_e{};
    std::unordered_map<std::array<size_t, 3>, int, SimplexHash> m_memo_f{};
    // the forbidden set W is not empty
    bool m_has_w{};
    // The operation dump (WMTK_GROW_OP_DUMP set): <output>_operations.txt gets the mesh and O after
    // every cut, claim, give-up and remeshing pass, as changes: "F round queue pass op s what"
    // heads an event; "+ f a b c label" a triangle new or changed (0 off O, 1 in I, 2 the rest of
    // O), "- f" one gone, "V v x y t" a vertex new or moved, t = (f - delta) / tau; at the start "I
    // a b" and "I v" are the edges and vertices of I in no triangle of I. It changes nothing.
    std::ofstream m_dump{};
    // the event's round, pass, operation, vertex, queue, and the kind of cut
    int m_dump_round = 0;
    int m_dump_pass = 0;
    size_t m_dump_op = 0;
    long m_dump_vertex = -1;
    std::string m_dump_queue = "Q1";
    std::string m_dump_why = "?";
    // by triangle: vertices, label; label -1: not in the mesh
    std::vector<std::array<long, 4>> m_dump_cells{};
    // by vertex: position and t
    std::vector<std::array<double, 2>> m_dump_vertices{};
    // a trial is under way; the dump goes to trial_dump (a pass from I that may be undone), written
    // out if it is kept
    bool m_trial_on = false;
    bool m_dump_to_trial = false;
    std::string m_trial_dump{};
    // DEBUG_output frames, small .vtu files: O per round (label, dim), and at the start and end the
    // whole mesh with each simplex's membership in O and its permission. Point data f.
    std::vector<std::string> m_band_frames{};
    // frames are written, to the output path out
    bool m_frames{};
    std::string m_out{};
    // forbidden simplices in O at the start, and the most after a round (the log)
    size_t m_forbidden_start{};
    size_t m_forbidden_max = 0;
    // the round cap
    int m_max_rounds{};
    // the exit test passed
    bool m_converged = false;
    // A check failed and the run stops: every triangle positively oriented in its exact positions
    // (zero is not positive), read at the vertices made since the last check (from oriented_from).
    // A triangle inverted only in its rounded positions is no failure.
    bool m_stopped = false;
    size_t m_oriented_from = 0;
    // the round, from 1
    int m_round = 0;
    // claims of a simplex already in O (must stay 0)
    size_t m_claimed_twice = 0;
    // the take counts over the run
    TakeStats m_run_st{};
    // the last round's TakeStats::left
    size_t m_left_last = 0;
    // the next round starts from I
    bool m_redo_first = true;
    // passes from I undone so far
    size_t m_redo_n = 0;
    // the vertices left off the level set by the pass just undone, and those of the triangles at
    // its folds
    std::vector<size_t> m_redo_vs{};
    // the vertices whose stars the trial may have changed
    std::set<size_t> m_trial_vertices{};
    // the vertices of the triangles at what is cut
    std::set<size_t> m_cut_zone{};
    // the trial also takes the other front vertices off the level set
    bool m_trial_takes_all = false;
    // the front vertices the trial took
    std::set<size_t> m_trial_took{};
    // the vertex and triangle capacities when the trial began: the ids from there on are new
    size_t m_trial_first_vertex = 0;
    // edge_rule()'s answers, by sorted vertices
    std::map<std::array<size_t, 2>, EdgeRuleMemo> m_edge_rule_memo{};
    // cut_at_cell()'s answers, by triangle
    std::vector<CellCutMemo> m_cell_cut_memo{};
    // the round's cut counts
    CutCounts m_cut_counts{};
    // settle_mark, the exit test's tested points, and its level
    std::string m_mark{};
    int m_settle_level{};
    // The engine checks every remeshing operation after it (m_t_ops_grow_check, rolled back if
    // refused): no d-simplex of O that is not in I is forbidden or has a forbidden face. The
    // operation's label writes, run before that check.
    std::function<void()> m_label_fixup;
    // The feature memo's entries an operation makes untrue: those of the faces of the triangles it
    // removes and makes. A collapse a -> b hands the check St(b); the vertex hook records St(a)
    // (removed_cells) and its images without b (collapse_images, c_pending). A move changes
    // positions only, which no feature reads (smoothing).
    std::vector<std::array<size_t, 3>> m_removed_cells{};
    std::vector<std::array<size_t, 3>> m_collapse_images{};
    bool m_c_pending = false;
    bool m_smoothing = false;
    // per triangle of a gap, gap_kind(), and per vertex its component off O (component()); cleared
    // when the mesh or O changes
    std::unordered_map<size_t, char> m_gap_memo{};
    std::unordered_map<size_t, size_t> m_component_memo{};
    // refusals of a forbidden face in the round's remeshing
    size_t m_forbidden_refused = 0;
    // The remeshing makes no fold: an operation after which the front has a fold at a vertex that
    // had none is refused. The fold vertices now; a split makes none.
    std::set<size_t> m_folds_now{};
    // operations refused for a fold, and folds at the start (the log)
    size_t m_fold_refused = 0;
    size_t m_folds_at_start = 0;
    // The rule on the front, in the remeshing alone: every front edge an operation makes or moves
    // lies within eps of F (the front at the start) and of the front edges at the removed or moved
    // vertex just before; a collapse removing a front vertex runs only along a front edge. Then a
    // point farther than 2 eps from F keeps its side; eps = l / 4, so a simplex larger than l keeps
    // its centre's side. The exact envelope admits segments within eps / sqrt(2), none past eps.
    std::unique_ptr<Envelope> m_front_F{};
    // The labels a collapse a -> b leaves, which the hooks do not carry: b's and the edges (b, y),
    // merged; the vertices of Lk(a, b) keep theirs. Read before it, written by label_fixup.
    std::map<size_t, EdgeExtra2d> m_fx_ex{};
    std::vector<std::pair<size_t, int>> m_fx_opp{};
    size_t m_fx_b = 0;
    int m_fx_label_b = 0;
    // The hooks' state during a pass: its counts (null elsewhere); hook_refused: a hook refused it.
    RemeshStats* m_hook_rs = nullptr;
    bool m_hook_refused = false;
    RemeshStats* m_swap_hook_rs = nullptr;
    // The swap's label writes (the swap hook runs the loop's swap rules: no edge of O's boundary or
    // one-dimensional part; both triangles of one tag set and one label; no new triangle flat): the
    // four rim edges keep their records, the new edge cd takes the triangles' label.
    std::vector<std::pair<std::array<size_t, 2>, EdgeExtra2d>> m_fx_rim{};
    EdgeExtra2d m_fx_made{};
    std::array<size_t, 2> m_fx_cd{};
    // the fold vertices after the round's growth (the log)
    std::set<size_t> m_folds_after_growth{};
    // the round's start time
    double m_t_round{};
    // the round's remeshing counts
    RemeshStats m_rs{};
    // the exit test passed: the run stops after this round
    bool m_round_stop{};
    // seconds of the round's remeshing, growth and exit test
    double m_t_r3{};
    // the front vertices at the round's start
    std::vector<size_t> m_F{};
    // operations made in the round, the dump's operation number
    size_t m_batches{};
    // the round's take counts and the vertices of the last take's claimed simplices
    TakeStats m_st{};
    std::vector<size_t> m_claimed_vs{};
    // takes from Q1, of them after a take from Q2, and takes from Q2; the vertices pushed to Q2 and
    // of them those taken again from Q1 (the log)
    size_t m_q1_takes{};
    size_t m_q1_after_q2{};
    size_t m_q2_takes{};
    std::set<size_t> m_q2_pushed{};
    std::set<size_t> m_q2_no_restore{};
    // Q1 and Q2, by Key
    Queue m_queue1;
    Queue m_queue2;
    // per vertex taken from Q2: the gap cuts made, and the longest edge at it when first taken
    std::map<size_t, std::pair<size_t, double>> m_gap_cuts_at{};
    // s and Lk(s) before the operation, and the vertex capacity then (after_take())
    std::vector<size_t> m_pre_ring{};
    size_t m_pre_vcap{};
    // vertices taken from Q1 in the round; more than 100 x the vertex capacity throws
    size_t m_q1_pops{};
    // takes from Q2 that changed nothing
    size_t m_n_nothing{};
    // this round starts from I
    bool m_first{};
    // the mesh and O before the trial
    TrialCopy m_trial_copy{};
    // the front vertices off the level set before the trial
    std::unordered_set<size_t> m_off_before{};
    size_t m_trial_first_cell{};
    // trials kept, undone, and skipped (undone before, nothing changed around it), per sweep
    size_t m_trials_kept{};
    size_t m_trials_undone{};
    size_t m_trials_skipped{};
    // trials undone: for a vertex off the level set, for an edge as far past max_tol, for a vertex
    // nearer than l, for a fold (the log)
    size_t m_undone_past{};
    // per edge whose cut was undone, by its vertices: the triangles around it then
    std::map<std::vector<size_t>, std::vector<size_t>> m_undone_cuts{};
    // the dump's state before the trial
    std::vector<std::array<long, 4>> m_dump_cells_before{};
    std::vector<std::array<double, 2>> m_dump_vertices_before{};
    // past_on_edge(), per edge, for the sweep
    std::map<E2, double> m_past_on_edge_memo{};
    // where on the edge the rise's farthest point is, per edge
    std::map<E2, double> m_rise_point{};
    // how far past max_tol the edge cut was
    double m_trial_distance{};
    // the front vertex a trial is for, -1 for a max_tol cut, and |f - delta| there before it
    long m_trial_vertex{};
    double m_trial_vertex_off{};
    // the fold vertices before the trial
    std::set<size_t> m_folds_before{};
    size_t m_undone_fold{};
    size_t m_undone_deeper{};
    size_t m_undone_short{};
    // the exit test: G passed, triangles above stop_energy, the worst AMIPS, the stall note, both
    // passed
    bool m_g_ok{};
    size_t m_n_bad{};
    double m_worst{};
    std::string m_stall_note{};
    bool m_eag_stop{};
};

} // namespace wmtk::components::topological_offset
