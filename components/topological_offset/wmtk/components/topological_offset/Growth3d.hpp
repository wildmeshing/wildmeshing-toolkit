#pragma once

#include "GrowthShared.hpp"
#include "TOpsGrowExact.hpp"
#include "TopoOffsetTetMesh.h"
#include "TrackedFeatures.hpp"

#include <array>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace wmtk::components::topological_offset {

// The growth loop of the topological offset on a tet mesh (EXPERIMENTAL_t_ops_grow): the claimed
// region O grows from the input I to the level set f = delta of f, the exact distance to I, and
// the mesh is remeshed around it. O is kept in the vertex, edge, face and tet labels (1 on I, 2 on
// the rest of O, 0 off O); the split hooks carry labels and tags to the pieces. Terms as in
// Growth2d.
//
// run() sets up and then, per round:
//  - grow(): the offset growth operations (take()) at front vertices, by two queues, Q1 (the
//    operation where the pre-condition holds) and Q2 (a gap cut first). Until a pass from I is
//    kept, a round starts from I: the start cut, then the pass, undone (the mesh and O as before)
//    if it leaves a vertex of the mesh it started from off the level set, or a fold; the sizing
//    is then halved there, the remeshing makes its splits and swaps alone (the others coarsen I),
//    and the next round starts from I again (at most 12 times). After that,
//    each operation at a front vertex off the level set is a trial (trials()), then each
//    max_tol cut left (max_tol_cuts()).
//  - exit_test(), on the state after growth: no gap cut is due at a front vertex off the level
//    set, and no tet's AMIPS is above stop_energy (beside it, the log reads G: every front
//    vertex within tau or exempt, no tested point past max_tol).
//  - refine_sizing(): the sizing is halved at the tets at every front edge and triangle past
//    max_tol and every front vertex off the level set, floored at l, and graded outward. The run
//    stops only if every such place is at the floor and no pass from I was undone; then the
//    remeshing is skipped and this state is the output.
//  - remesh(): the engine's split, collapse, swap and smoothing passes, with the loop's rules on
//    O, I, the level set, folds and the front envelope as hooks.
//
// Cuts. An operation at s cuts the faces of the tets at s, listed when a pass over them starts;
// every listed face still in the mesh is cut, even one an earlier cut took away from s (else a
// triangle was cut smaller at one point without end). Root cuts are at the root nearest the
// inside end (from a farther root of an edge that crosses two parts of I the next claim jumps
// the gap). Rise cuts are made by the operation too: without them a claim took cells between two
// facing parts of I with a point past max_tol between them (up to 157 vertices beyond). Dip cuts
// wait for the max_tol cuts: next to an advancing front they made the first folds.
//
// A front vertex is taken only if it is off the level set or a front edge or triangle at it is
// past max_tol; else each round claimed the same cells across a groove again.
//
// A trial is kept if it makes no fold and leaves no front vertex off the level set that was not
// off before; one that starts at a front vertex off the level set may leave others that are each
// at least tau nearer the level set than that vertex was (else a few vertices beside flat cells
// were never fixed and grew to 472 over the rounds). A trial takes the front vertices of its own
// tets only; undone, it is tried again taking the others off the level set too. If both are
// undone, the gap cuts due at the vertex are made and kept; they change neither O nor the front.
//
// A max_tol cut is also undone when it leaves a front edge or triangle past max_tol as far from
// the level set as the one cut, or farther, or a new vertex nearer than l to a front vertex it
// had: so only finitely many are kept (f is 1-Lipschitz). The farthest is cut first; what was
// undone is tried again once a tet at it changed. A sweep is repeated only while it lowers the
// number of front edges and triangles past max_tol (one case took 24 sweeps and grew).
//
// The start cut: before a pass from I, every edge off O with a point beyond the level set and no
// vertex beyond is cut at its farthest point. Why: where the body is barely 2 delta thick all
// vertices are within delta and the claims went through between the two sheets of the front.
//
// A front vertex off the level set, or a fold, counts in none of the above where the level set
// cannot be reached (unreachable()): in a gap that cannot be claimed whole without changing O's
// topology, or that holds a simplex the tags forbid (gap_kind()). A gap cut due there is made.
//
// The outside of the domain is forbidden: O may lie on dOmega, not cross it. A simplex of O on
// dOmega is on the front whatever its star, and the link of a vertex of dOmega is closed to a
// sphere outside (link_shape()); no other rule reads the outside.
class Growth3d
{
public:
    explicit Growth3d(TopoOffsetTetMesh& mesh);
    void run();

private:
    using Tuple = TetMesh::Tuple;
    using EdgeSplitMode = TopoOffsetTetMesh::EdgeSplitMode;
    using VertexFace = TopoOffsetTetMesh::VertexFace;
    using FeatureEdgeAttributes = TopoOffsetTetMesh::FeatureEdgeAttributes;
    using CollapseReject = TopoOffsetTetMesh::CollapseReject;
    using VertexAttributes = TopoOffsetTetMesh::VertexAttributes;
    using FaceAttributes = TopoOffsetTetMesh::FaceAttributes;
    using OpRules = TopoOffsetTetMesh::OpRules;
    using FoldTest = TopoOffsetTetMesh::FoldTest;


    // I is what the selection names, a tag expression or tracked features; which side O grows into
    // is decided by the forbidden features alone.
    using Direction = Parameters::Offset::Direction;
    struct VtxF
    {
        size_t id = 0; // 0: not read
        bool in_d = false; // the position is the doubles pd
        Vector3d pd;
        Vector3r p;
        Rational f2;
        grow_exact::Side side = grow_exact::Side::OnLevelSet;
        bool contact = false; // of I and on the forbidden set, where the tags allow it
    };
    // The mesh's simplices, each by its sorted vertices.
    using E2 = std::array<size_t, 2>;
    using F3 = std::array<size_t, 3>;
    using T4 = std::array<size_t, 4>;
    // The mesh and O as they were before the cut on trial (trial_begin()).
    struct TrialCopy
    {
        std::vector<TetMesh::VertexConnectivity> v;
        std::vector<TetMesh::TetrahedronConnectivity> t;
        std::decay_t<decltype(TopoOffsetTetMesh::m_vertex_attribute.m_attributes)> va;
        std::decay_t<decltype(TopoOffsetTetMesh::m_vertex_extra.m_attributes)> vx;
        std::decay_t<decltype(TopoOffsetTetMesh::m_face_attribute.m_attributes)> fa;
        std::decay_t<decltype(TopoOffsetTetMesh::m_face_extra.m_attributes)> fx;
        std::decay_t<decltype(TopoOffsetTetMesh::m_edge_attribute.m_attributes)> ea;
        std::decay_t<decltype(TopoOffsetTetMesh::m_feature_edge_attribute.m_attributes)> ef;
        std::decay_t<decltype(TopoOffsetTetMesh::m_tet_attribute.m_attributes)> ta;
    };
    // The mesh's connectivity, private to TetMesh (GrowthTrial3d.cpp, by an explicit
    // instantiation).
    SlotPool<TetMesh::VertexConnectivity>& vertex_connectivity();
    SlotPool<TetMesh::TetrahedronConnectivity>& cell_connectivity();
    // O as the operation would leave it: an overlay of the changed labels on the current ones; the
    // pre-condition reads both, nothing is written before it decides, and the write applies the
    // tested overlay. An operation is made only if O stays pure, the manifold rule holds at every
    // vertex of the changed tets before and after, and, unless O may touch itself, the meeting set
    // is contractible.
    struct LabelState
    {
        std::map<size_t, int> t; // tet id -> label
        std::map<F3, int> f; // sorted face -> label
        std::map<E2, int> e; // sorted edge -> label
        std::map<size_t, int> v; // vertex -> label
    };
    // The operation at s that claims or gives up the tets T, in full or not at all: whether the
    // manifold rule and the meeting set allow it, and the state after it.
    struct PreConditionResult
    {
        bool holds = false;
        LabelState after;
    };
    // The rise's (hi) or the dip's (!hi) cut of edge e, t from e[0], none if the rule does not
    // apply. It depends on the ends' positions alone, so it is kept with their ids (vf()).
    using OptionalCut = std::optional<grow_exact::Cut>;
    struct EdgeCuts
    {
        std::array<size_t, 2> at{};
        std::array<std::optional<OptionalCut>, 3>
            cut; // rise, dip, root from a contact; empty: not read
    };
    // The rule that applies to triangle f (sorted) and to none of its edges, 0 if none, and the
    // point where it cuts: a simplex is cut only when the same rule applies to none of its faces.
    // Kept as edge_cut().
    struct TriangleRule
    {
        std::array<size_t, 3> at{};
        int rule = 0;
        Vector3r point;
    };
    // Whether a rule applies to an edge or a triangle of tet t, kept with its vertex ids (vf()).
    // cut_star() lists only the faces of such tets, so every pass lists the same faces. Why:
    // sorting the edges and triangles of the tets at a vertex anew was 20 to 31 % of Growth.
    struct CellCutMemo
    {
        std::array<size_t, 4> at{};
        bool cut = false;
    };
    // The take at front vertex s: TAKE_NO_SPLIT (from Q1): nothing if the pre-condition fails;
    // TAKE_RESTORED (from Q2): the gap cut first; TAKE_CHECK: nothing happens, whether the
    // pre-condition fails; TAKE_GAP: the gap cut alone, if one is due, whether it was made.
    enum TakeMode { TAKE_NO_SPLIT, TAKE_RESTORED, TAKE_CHECK, TAKE_GAP };
    // The substructure order (0 off it, 1 on a surface, 2 on a curve, 3 a point) that the engine's
    // link condition reads, for O and, with of_i, for I: an edge of O's one-dimensional part is 2,
    // else by the substructure faces at it (TetMesh::get_order_of_edge()); a vertex on no edge of O
    // is 3, else the engine's order raised by the one-dimensional part's edges at it, as the engine
    // does for feature edges (TetOptimizerMesh::substructure_order_of_vertex()).
    using SubFn = std::function<size_t(int, const std::array<size_t, 3>&)>;
    // The answers of the substructure orders and of whether a vertex lies on it, kept while the
    // mesh does not change: over the collapse pass's tries, emptied when a try reaches the engine's
    // collapse. Why: the link condition asks them many times over; keeping them took the pass from
    // 207 s to 10.6 s on one case.
    struct SubKept
    {
        std::map<std::pair<int, std::array<size_t, 3>>, size_t> sub;
        std::map<size_t, bool> on;
    };
    struct Kept2 // O's answers and I's (R3b's tries)
    {
        SubKept o, i;
    };
    using FrontTri = std::array<Vector3d, 3>;
    // The front after the round's Growth, for the log: its vertices, those off the level set, and
    // its edges and triangles past max_tol.
    struct FrontCounts
    {
        size_t vertices = 0, off = 0, past = 0;
    };
    using Queue = std::set<Key, QueueOrder>;


    // Growth3d.cpp
    static TopoOffsetTetMesh& checked(TopoOffsetTetMesh& mesh);
    const Vector3d& P(const size_t v);
    double dist(const size_t v);
    grow_exact::InputComplex input_complex();
    double dist_at(const Vector3d& q);
    const VtxF& vf(const size_t v);
    Rational f2(const size_t v);
    bool beyond(const size_t v);
    E2 ekey(const size_t a, const size_t b);
    F3 fkey(F3 f);
    T4 tkey(T4 t);
    size_t eid_of(const size_t a, const size_t b);
    size_t fid_of(const F3& f);
    T4 sorted_tet(const size_t tid);
    size_t tid_of(const T4& t);
    std::array<F3, 4> faces_of(const T4& t);
    std::array<E2, 6> edges_of_tet(const T4& t);
    std::array<E2, 3> edges_of_face(const F3& f);
    std::vector<size_t> tids_at(const size_t v);
    std::vector<size_t> tids_at_edge(const size_t a, const size_t b);
    std::vector<size_t> tids_at_face(const F3& f);
    std::vector<F3> faces_at_edge(const size_t a, const size_t b);
    std::vector<F3> faces_at(const size_t v);
    std::vector<size_t> link(const size_t s);
    std::vector<E2> all_edges();
    std::vector<F3> all_faces();
    std::vector<size_t> all_tids();
    bool fixed_input_vertex(const size_t v);
    bool inO_v(const size_t v);
    bool inO_e(const size_t a, const size_t b);
    bool inO_f(const F3& f);
    bool inO_t(const size_t tid);
    void keep_order(const size_t v);
    bool on_front(const size_t v);
    void grow();
    Key key(const size_t v);
    void note_pre(const size_t s);
    void after_take(const size_t s);
    bool take_no_split(const size_t s);
    bool may_take(const size_t s);
    void drain_q1();
    void swp_passes();
    void first_pass();
    void first_pass_from_input();

    // GrowthCondition3d.cpp
    void sync();
    template <class M, class K, class R>
    int memo(M& m, const K& key, const R& read);
    int feature_t(const size_t tid);
    int feature_f(const F3& f);
    int feature_e(const size_t a, const size_t b);
    int feature_v(const size_t v);
    void set_feature_hooks();
    bool allowed_tet(const size_t tid);
    bool allowed_face(const F3& f);
    bool allowed_edge(const size_t a, const size_t b);
    bool allowed_vertex(const size_t v);
    bool claimed_forbidden(const size_t tid);
    int label_t(const size_t t);
    int label_f(const F3& f);
    int label_e(const E2& e);
    int label_v(const size_t v);
    int label_in_t(const size_t t, const LabelState& ov);
    int label_in_f(const F3& f, const LabelState& ov);
    int label_in_e(const E2& e, const LabelState& ov);
    int label_in_v(const size_t v, const LabelState& ov);
    bool low_f(const F3& f);
    bool low_e(const E2& e);
    bool low_v(const size_t v);
    int link_shape(const size_t v, const LabelState& ov);
    bool links_ok(const size_t v, const LabelState& ov);
    bool edge_link_ok(const E2& e, const LabelState& ov);
    size_t rank_z2(std::vector<std::vector<uint64_t>> m);
    std::array<long, 3> meeting_betti(const std::vector<size_t>& T, const LabelState& ov);
    LabelState state_after_claim(const std::vector<size_t>& T);
    LabelState state_after_give_up(const std::vector<size_t>& T);
    PreConditionResult pre_condition(
        const size_t s,
        const std::vector<size_t>& T,
        const bool is_claim,
        const bool self);
    void check_input();
    bool edge_exists(const size_t a, const size_t b);
    bool large(const size_t tid);

    // GrowthCuts3d.cpp
    size_t split_cells(const Tuple& t, const std::vector<size_t>& tids);
    void split_face_c(const F3& f3);
    void split_mid(const size_t a, const size_t b, const Rational& from_a);
    const OptionalCut& edge_cut(const E2& e, const bool hi);
    const OptionalCut& root_cut_at_contact(const E2& e);
    int edge_rule(const E2& e);
    TriangleRule read_triangle_rule(const F3& f);
    const TriangleRule& triangle_rule(const F3& f);
    bool cut_at_cell(const size_t t);
    std::pair<double, double> farthest_point(const std::array<size_t, 2>& e);
    size_t cut_edge(const E2& e, const int c);
    size_t cut_triangle(const F3& f);
    size_t cut_star(const size_t s, const std::function<bool(size_t)>& after, bool& ended);
    void start_cut_beside_forbidden();
    void cut_level_set_crossings();
    void start_cut();
    void max_tol_cuts();

    // GrowthOperation3d.cpp
    bool positively_oriented();
    bool take(const size_t s, const TakeMode mode, std::vector<size_t>& claimed_vs);

    // GrowthTrial3d.cpp
    std::set<E2> folds_among(const std::vector<E2>& es);
    std::vector<size_t> cells_around(const std::vector<size_t>& x);
    bool was_undone(const std::vector<size_t>& x);
    bool off_level_set(const size_t v);
    template <class To, class From>
    void copy_entry(To& to, const From& from, const size_t i);
    void copy_cell(const size_t t, const bool back);
    void copy_vertex(const size_t v, const bool back);
    void copy_all();
    double past_on_edge(const E2& e);
    double past_on_triangle(const F3& f);

    std::vector<E2> front_edges_at(const std::vector<size_t>& vs);
    std::set<E2> folds_of(const std::vector<E2>& es);
    void read_folds();
    void trial_begin(const std::vector<size_t>& ts, const double d);
    bool trial_end(const bool gap = false, const bool undo = false);
    void trials();

    // GrowthRemesh3d.cpp
    double sizing(const size_t a, const size_t b);
    bool wall_f(const F3& f);
    bool in_c(const bool of_i, const int label);
    bool sub_face(const bool of_i, const F3& f);
    bool sub_edge1(const bool of_i, const size_t a, const size_t b);
    size_t sub_order_e(const bool of_i, const size_t a, const size_t b);
    size_t sub_order_v(const bool of_i, const size_t v);
    size_t sub_order(const bool of_i, const int dim, const std::array<size_t, 3>& x);
    void sub_install(const SubFn& sub, SubKept& kept);
    void kept_drop(Kept2& k, const std::vector<T4>& removed, const size_t a, const size_t b);
    void sub_clear();
    bool link_ok_with(const size_t a, const size_t b, const SubFn& sub, SubKept& kept);
    void set_remesh_hooks();
    void memo_forget(const std::vector<T4>& ts);
    bool front_face(const F3& f);
    std::vector<E2> edges_of_cells(const std::vector<T4>& ts);
    void remesh_begin();
    void remesh_end();
    void refresh_quality();
    void split_long_edges();
    bool rules_sub(const bool of_i, const size_t a, const size_t b);
    bool rules_link(const bool of_i, const size_t a, const size_t b, Kept2& kept);
    FrontTri front_tri(const F3& f, const size_t x, const Vector3d& px);
    std::vector<F3> front_faces_at(const size_t v);
    std::vector<FrontTri> front_at(const size_t v, const Vector3d& p);
    std::unique_ptr<Envelope> front_envelope(const std::vector<FrontTri>& g, const double eps);
    bool in_envelope(const Envelope* env, const std::vector<FrontTri>& g);
    bool front_within(const std::vector<FrontTri>& made, const std::vector<FrontTri>& before);
    bool front_collapse_ok(const size_t a, const size_t b);
    void collapse_short_edges();
    bool edge_free(const size_t a, const size_t b);
    void swap_edges();
    void smooth_vertices();
    void init_sizing();
    void remesh();

    // GrowthExit3d.cpp
    bool open_cell(const size_t t);
    bool forbidden_in_gap(const size_t t);
    char gap_kind(const size_t t0);
    bool unreachable(const size_t v);
    bool breaks_c(const size_t v);
    void exit_test();
    FrontCounts refine_sizing();

    // GrowthOutput3d.cpp
    void write_frame(const std::string& path);
    std::vector<std::array<size_t, 4>> feature_counts();

    // the mesh Growth works on, a friend
    TopoOffsetTetMesh& m_mesh;
    // delta, the offset distance
    const double m_delta;
    // f: the exact distance to I
    const std::shared_ptr<const ExactBandIntegral>& m_bx;
    // tau, the vertex tolerance; the set-up checked max_tol > tau and 0 < tau' < min(tau, max_tol -
    // tau) exactly
    const double m_tol;
    // per vertex: the position the distance was read at, and the distance; read again when the
    // position differs in any bit. Why: 7 % of the collapse pass.
    std::vector<std::array<double, 4>> m_dist_memo{};
    // I_0 with the forbidden set added
    const grow_exact::InputComplex* m_f_w = nullptr;
    // I_0, the input complex at the start
    grow_exact::InputComplex m_I0;
    // l, the target length: the guard of the pre-condition, the sizing floor and the envelope size
    double m_l_term{};
    // l, exact
    Rational m_l_exact{};
    // the stall refinement: the worst AMIPS of the last check, the rounds still to wait
    double m_stall_worst = 0.;
    int m_stall_cooldown = 0;
    // the next round starts from I
    bool m_redo_first = true;
    // passes from I undone so far
    size_t m_redo_n = 0;
    // the vertices left off the level set by the pass just undone, and those of the tets at its
    // folds
    std::vector<size_t> m_redo_vs{};
    // a trial is under way
    bool m_trial_on = false;
    // the vertices whose stars the trial may have changed
    std::set<size_t> m_trial_vertices{};
    // the vertices of the tets at what is cut
    std::set<size_t> m_cut_zone{};
    // the trial also takes the other front vertices off the level set
    bool m_trial_takes_all = false;
    // the front vertices the trial took
    std::set<size_t> m_trial_took{};
    // the vertex and tet capacities when the trial began: the ids from there on are new
    size_t m_trial_first_vertex = 0;
    // a pass from I is under way
    bool m_from_input = false;
    // the cut tests' constants, exact
    grow_exact::CutParams m_cp{};
    // vf()'s entries; a deque, so growing it keeps the references vf() gave
    std::deque<VtxF> m_vf_memo{};
    // the last id given to a vertex position
    size_t m_vf_ids = 0;
    // the output tags of the offset, left out of the features
    CellTag m_out_ids{};
    // The permission: every simplex lies in exactly one tracked feature (tracked_feature_*), and
    // its permission is that feature's. Everything is allowed but the features named in an entry
    // [t, name, "forbid"] of EXPERIMENTAL_t_ops_allow_contact. self_touch: O may touch itself.
    bool m_self_touch = false;
    // the forbidden features' names
    std::set<std::string> m_forbid_names{};
    // the features met so far, with the output tags left out
    TrackedFeatures m_tfs{};
    // per feature, whether it is forbidden
    std::vector<char> m_forbidden{};
    // Each simplex's feature, kept by its sorted vertices. A feature reads only the tags in the
    // simplex's closed star, which a split carries to the pieces, so an entry stays true while only
    // splits change the mesh; collapses and swaps drop the entries they make untrue
    // (memo_forget()). Why: one case went from 330 s to 4.0 s.
    std::unordered_map<size_t, int, SimplexHash> m_memo_v{};
    std::unordered_map<E2, int, SimplexHash> m_memo_e{};
    std::unordered_map<F3, int, SimplexHash> m_memo_f{};
    std::unordered_map<T4, int, SimplexHash> m_memo_t{};
    // the edge and face feature readers the mesh calls (set_feature_hooks())
    std::function<int(size_t, size_t)> m_fe_hook{};
    std::function<int(const F3&)> m_ff_hook{};
    // the forbidden set W is not empty
    bool m_has_w{};
    // A check failed and the run stops: every tet positively oriented in its exact positions, read
    // at the vertices made since the last check (from oriented_from). A tet inverted only in its
    // rounded positions is no failure.
    bool m_stopped = false;
    size_t m_oriented_from = 0;
    // the round, from 1
    int m_round = 0;
    // the remeshing operation under way: 1 collapse, 2 swap, 3 move, 0 split
    int m_fd_phase = 0;
    // edge_cut()'s and triangle_rule()'s answers, by sorted vertices
    std::unordered_map<E2, EdgeCuts, SimplexHash> m_edge_cut_memo{};
    std::unordered_map<F3, TriangleRule, SimplexHash> m_triangle_rule_memo{};
    // cut_at_cell()'s answers, by tet
    std::vector<CellCutMemo> m_cell_cut_memo{};
    // the substructure orders of O and of I (sub_order())
    SubFn m_o_sub{};
    SubFn m_i_sub{};
    // The hooks' state during an operation: the kept answers of the collapse pass under way (null
    // elsewhere); the collapse hook_a onto hook_b that the vertex hook let through (hook_pending),
    // whose kept answers the accept path drops; the swap passes are under way.
    Kept2* m_hook_kept = nullptr;
    bool m_hook_pending = false;
    size_t m_hook_a = 0;
    size_t m_hook_b = 0;
    bool m_swapping = false;
    // the operation's removed and made tets, by sorted vertices
    std::vector<T4> m_removed_cells{};
    std::vector<T4> m_made_cells{};
    // The collapse's new tets: the images of the tets of St(a) without b. The engine hands the (C)
    // check every tet of St(b), and the others keep their closed stars, so their memo entries stay.
    std::vector<T4> m_collapse_images{};
    // per tet of a gap, gap_kind(); cleared when the mesh or O changes
    std::unordered_map<size_t, char> m_gap_memo{};
    // The remeshing makes no fold: an operation after which the front has a fold that was not there
    // is refused. The fold edges now; a collapse a -> b carries a fold (a, x) to (b, x) and a split
    // the fold of the edge it halves. Why: the front had none when the remeshing started, 9 to 13
    // after.
    std::set<E2> m_folds_now{};
    // The rule on the front, in the remeshing alone, eps = l: every front face an operation makes
    // or moves lies within eps of F (the front at the start) and of the front at the removed or
    // moved vertex just before; a collapse removing a front vertex runs only along an edge of a
    // front face at it. The engine's exact envelope, a prism of half-width eps / sqrt(3), admits
    // every triangle within eps / sqrt(3) and none farther than eps. front_F: none if F is empty.
    std::unique_ptr<Envelope> m_front_F{};
    // the vertices of the last take's claimed simplices
    std::vector<size_t> m_claimed_vs{};
    // Q1 and Q2, by Key
    Queue m_queue1;
    Queue m_queue2;
    // s and Lk(s) before the operation, and the vertex capacity then (after_take())
    std::vector<size_t> m_pre_ring{};
    size_t m_pre_vcap{};
    // vertices taken from Q1 in the round; more than 100 x the vertex capacity throws
    size_t m_q1_pops{};
    // this round starts from I
    bool m_first{};
    // the mesh and O before the trial
    TrialCopy m_trial_copy{};
    // the front vertices off the level set before the trial
    std::unordered_set<size_t> m_off_before{};
    size_t m_trial_first_cell{};
    // per simplex whose cut was undone, by its vertices: the tets around it then
    std::map<std::vector<size_t>, std::vector<size_t>> m_undone_cuts{};
    // past_on_edge(), per edge, for the sweep
    std::map<E2, double> m_past_on_edge_memo{};
    // where on the edge the rise's farthest point is, per edge
    std::map<E2, double> m_rise_point{};
    // how far past max_tol the edge or triangle cut was
    double m_trial_distance{};
    // the front vertex a trial is for, -1 for a max_tol cut, and |f - delta| there before it
    long m_trial_vertex{};
    double m_trial_vertex_off{};
    // the fold edges before the trial
    std::set<E2> m_folds_before{};
    // the exit test passed: the run stops after this round
    bool m_exit = false;
};

} // namespace wmtk::components::topological_offset
