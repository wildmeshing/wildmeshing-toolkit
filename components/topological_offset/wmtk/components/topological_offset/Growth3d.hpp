#pragma once

#include "GrowthShared.hpp"
#include "TOpsGrowExact.hpp"
#include "TopoOffsetTetMesh.h"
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


    // No direction, as 2D's: I is what the selection names, a tag expression or tracked features
    // (label_input_complex()), and the side the band grows into is the forbidden features' alone.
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
    // The mesh and O as they were before the cut on trial (kc_begin()).
    struct KcCopy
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
    SlotPool<TetMesh::VertexConnectivity>& kc_V();
    SlotPool<TetMesh::TetrahedronConnectivity>& kc_T();
    // Topology of a set of simplices that need not be closed: its order complex, (components,
    // Euler characteristic), as 2D's; chi = sum over the set of g(s), g(s) = 1 - sum of g over the
    // proper faces of s in the set (the chains reach length 4 with tets). In the plane b2 = 0, so
    // 2D's two numbers fix b1; in 3D they fix only b2 - b1 (a filled void and a closed tunnel
    // together keep chi; PORT_3D_CHECK_12-13.md, the reliances table), so 3D also logs b1 and b2
    // of a closed set: b2 by Alexander duality in the box, the components of the box minus the
    // set that reach no point of the mesh boundary outside the set (the open simplices off the
    // set, joined by face relations: two tets off a closed set are joined iff they share a simplex
    // off it), and b1 = b0 + b2 - chi (b3 = 0). member(label) of each simplex.
    struct Topo
    {
        size_t b0 = 0;
        int64_t chi = 0, b1 = -1, b2 = -1; // b1, b2 = -1: the set is not closed
        bool operator==(const Topo& o) const
        {
            return b0 == o.b0 && chi == o.chi && b1 == o.b1 && b2 == o.b2;
        }
    };
    // A take's counts. As 2D's.
    struct TakeStats
    {
        size_t n_claimed = 0, n_nothing = 0, simplices = 0;
        size_t passes = 0, split_e = 0;
        size_t left = 0;
        size_t cuts = 0, outside_D = 0;
        size_t no_take = 0;
        // Step 6 S4: releases, their edges split at a root, their edges leaving whole (no root).
        size_t releases = 0;
        size_t splits() const { return split_e + cuts; }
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
        }
    };
    // Task LK1 (12-22): the local growth operation of main.tex section 4.1 (growth in one
    // dimension, g = k = 3). S and L are O before and after the operation, S the smaller (claim: S
    // before; give-up: S after); C = the changed tets with their faces. An operation is made only
    // if Rule 1 (purity) holds after it, the manifold rule (links) holds at every vertex of C in S
    // and in L, and, unless O may touch itself, C n S is contractible (the meeting set, Theorem 3:
    // then S in L is a homotopy equivalence). The tests read two states: the current labels, and an
    // overlay of the changed labels on them (LkOver); nothing is written before the decision, and
    // the write applies the overlay that was tested. Why: the give-up of the base code tests the
    // open side W with "W outside its closed star at s is forbidden", the front clause removed from
    // main.tex on 12-22 (gk_mirror.review.txt); it accepts a give-up that leaves a point of I apart
    // from the rest of O (2D: I = {p}, O = (p,a,b) + (a,b,c), give up (p,a,b) at p), which the
    // meeting set refuses.
    struct LkOver
    {
        std::map<size_t, int> t; // tet id -> label
        std::map<F3, int> f; // sorted face -> label
        std::map<E2, int> e; // sorted edge -> label
        std::map<size_t, int> v; // vertex -> label
    };
    // The operation at s that claims or gives up the tets T, in full or not at all: why 0 made
    // (after: the state after it), 1 refused by the manifold rule at s, 2 by the manifold rule at
    // another vertex of C only, 3 by the meeting set. edge: the manifold rule refused at an edge
    // with both ends in I_{<k} (why 2).
    struct LkRes
    {
        int why = 0;
        bool edge = false;
        std::array<long, 3> betti{{0, 0, 0}};
        LkOver after;
    };
    // The cut rules (main.tex, sec:offset, "Cut rules"), one band:
    //   1 root: "an edge with an inside end and a beyond end is cut at a point r with
    //     |f(r) - delta| <= tau'";
    //   2 rise, on an edge, and 4, on a triangle: "a simplex with no beyond vertex and a point with
    //     f >= delta + max_tol is cut at such a point";
    //   3 dip, on an edge, and 5, on a triangle: "a simplex with no inside vertex and a point with
    //     f <= delta - max_tol is cut at such a point".
    // Where the rise and the dip rule both apply "either may cut it": the rise rule does. "The
    // tests of the cut rules are decided exactly, with no tolerance ... and when a rule applies it
    // cuts at a rational point (lem:exact-edge)" (Implementation): the tests read
    // the exact positions and f^2, the new vertex is at that point, rounded (split_mid()), and a
    // rule that applies and finds no point throws (TOpsGrowExact.hpp). The rise rule cuts a
    // triangle at a point with f >= delta + max_tol - tau', the others at a point where their bound
    // holds. The tests are closed: with > in place of >= a fair order need not end where the
    // largest f on an edge is exactly delta + max_tol (thm:cuts-finite). Every test reads the
    // simplex's vertices and f alone, nothing of the labels.
    // The counts of a round, for CUTS1.
    struct CuStats
    {
        std::array<size_t, 6> split{}; // by rule
        size_t tracked = 0, box = 0; // splits of tracked, bounding-box triangles
        size_t pass_max = 0; // the largest number of passes of a take
    };
    // The rise's (hi) or the dip's (!hi) cut of edge e (sorted), t from e[0]; none if the rule does
    // not apply. The answer depends on the ends' positions alone, so it is kept with their ids
    // (vf()); cu_star() reads the edges of a star again at every step near it.
    using CuCut = std::optional<grow_exact::Cut>;
    struct CuEdge
    {
        std::array<size_t, 2> at{};
        std::array<std::optional<CuCut>, 3> cut; // rise, dip, root from a contact; empty: not read
    };
    // The rule that applies to triangle f (sorted) and to none of its edges, 0 if none, and the
    // point where it cuts: "a simplex is cut only when the same rule applies to none of its faces".
    // Kept as cu_edge().
    struct CuTri
    {
        std::array<size_t, 3> at{};
        int rule = 0;
        Vector3r point;
    };
    // Whether a rule applies to an edge or a triangle of tet t, kept with the ids of its vertices
    // (vf()), which name their positions: the answer depends on nothing else. cu_star() lists only
    // the faces of tets for which it is true; a face to which a rule applies is in such a tet, so
    // every pass lists the same faces. Why: the tets at a vertex are read again at every offset
    // growth operation near it; sorting their edges and triangles anew was 20 to 31 % of Growth
    // (v05_input1_out, screw15_out, no point between vertices tested).
    struct CuTet
    {
        std::array<size_t, 4> at{};
        bool cut = false;
    };
    // The take at front vertex s of band k; modes as 2D's (TAKE_CHECK: nothing happens; whether
    // the pre-condition fails at s).
    // TAKE_GAP: the gap cut alone, if one is due; whether it was made.
    enum TakeMode { TAKE_NO_SPLIT, TAKE_RESTORED, TAKE_CHECK, TAKE_GAP };
    // The substructure orders (TetMesh's: 0 off it, 1 on a surface, 2 on a curve, 3 a point) the
    // engine's link condition reads (m_t_ops_grow_sub), for O, and for I the same way (of_i): an
    // edge is of order 2 on O's one-dimensional part, else by how many faces of O's substructure it
    // is in (0: 0, 2: 1, else 2, TetMesh::get_order_of_edge()); a vertex of order 3 on no edge of O
    // (O's zero-dimensional part), else the engine's order from O's substructure faces
    // (TetMesh::compute_vertex_order(), through the hook), raised by the edges of the
    // one-dimensional part at it as the engine raises it by its feature edges (two: at least 2; one
    // or three and more: 3; TetOptimizerMesh::substructure_order_of_vertex()).
    using SubFn = std::function<size_t(int, const std::array<size_t, 3>&)>;
    // The engine's substructure link condition (TetMesh::substructure_link_condition(), after
    // Vivodtzev et al.) on edge (a, b) with the substructure sub. Each answer of sub, and of
    // whether a vertex lies on a face of it (m_t_ops_grow_sub_on), is kept in kept while the mesh
    // does not change: over R3b's tries, emptied whenever a try reaches the engine's collapse
    // (applied or rolled back; the guards before it only read). The condition asks the order of a
    // link vertex once per substructure face at the edge's ends; O's vertex order
    // (TetMesh::compute_vertex_order()) asks whether a vertex is on the substructure of each of its
    // neighbours and of the two other vertices of each face at it, and each such answer walks every
    // face at that vertex. MEASURED (runs3d_grow_12-14, plain_point with remeshing, the same end
    // meshes byte for byte): R3b with no answer kept 207 s (s4), kept per condition call 108 s
    // (s4b), per try 36 s (s4e), over the tries until a collapse runs 10.6 s (s4g).
    struct SubKept
    {
        std::map<std::pair<int, std::array<size_t, 3>>, size_t> sub;
        std::map<size_t, bool> on;
    };
    struct Kept2 // O's answers and I's (R3b's tries)
    {
        SubKept o, i;
    };
    // Whether vertex w (b, or a vertex of Lk(a, b)) has a simplex off O in its star after the
    // collapse a -> b, read from the labels before it: the simplices at w (and, for w = b, at a)
    // that do not hold both a and b, with a renamed b; two that meet in one simplex (a face or an
    // edge) are merged, in O if either was (closed_label(), as the collapse's hooks write it). As
    // 2D's b_front_after and front_after_c(), with tets and merged faces.
    struct RemeshStats
    {
        size_t splits = 0, collapses = 0, short_left = 0, swaps = 0, face_swaps = 0;
        // R3b's refusals by the loop's own rules, over its pass (the collapse hooks count them):
        // O (a vertex of O on no edge of O; a vertex of O's substructure off it, of order 3 in it,
        // or where it is not kept (not straight, or a face neither kept in its plane nor of O's
        // boundary); a new front face off the tolerance band
        // (EXPERIMENTAL_t_ops_grow_collapse_front_band); the link condition of O), the same rules
        // read for I (c_i), the level set (b newly on the front off the level set; Rule V), a new
        // tet flat. The engine counts its own (m_collapse_reject).
        size_t c_o_alone = 0, c_off_o = 0, c_o_branch = 0, c_o_bend = 0, c_band = 0, c_o_link = 0,
               c_i = 0, c_join = 0, c_flat = 0;
        // The rule on the front (m_t_ops_grow_collapse_vertex), per try, as 2D's: collapses
        // removing a front vertex along an edge of no front face at it (c_front), refused by (a),
        // by (b), admitted by both; smoothing moves of a front vertex refused by the rule on f, by
        // (a), by (b) (R3d).
        size_t c_front = 0, c_env_a = 0, c_env_b = 0, c_env_ok = 0, d_env_f = 0, d_env_a = 0,
               d_env_b = 0;
        // R3c's and the quality step's swap refusals by the swap hook: the removed edge, off a
        // tracked surface, of stored order other than 0 or on the box, or on one, between two
        // tracked triangles of unlike tags; in O's substructure (every front face is); in I's
        // (s_i). The quality step's swaps also count the engine's refusals (its rules, its AMIPS
        // rule, an inverted tet, the new simplex already there).
        size_t s_tracked = 0, s_o = 0, s_i = 0;
        size_t c_after = 0; // front vertices where the pre-condition fails after R3
        // Tracked curve edges and tracked surface faces, the wall left out, after R3: all of
        // them, and those the held collapse does not test (a curve edge with no engine tags, so
        // no tube; a surface face without the stored tracking or an envelope), per feature.
        size_t env_edges = 0, env_faces = 0;
        std::map<int, size_t> env_untested;
        // The worst AMIPS of the mesh (get_quality()) where R3 starts and after R3a, R3b and R3c
        // (after R3d: remesh_state()), and the time of each of the three.
        double q_start = 0, q_a = 0, q_b = 0, q_c = 0, t_a = 0, t_b = 0, t_c = 0;
        // R3d, the smoothing pass, as 2D's: vertices moved, of them on the front, on a tracked
        // curve or surface, tracked points; frozen (the vertices on dOmega); refused by the side
        // rule; the engine's counts; front vertices off the level set by more than tol before and
        // after.
        size_t d_moved = 0, d_moved_front = 0, d_moved_feature = 0, d_moved_point = 0, d_wall = 0,
               d_side = 0, d_accepted = 0, d_pre_inverted = 0, d_envelope = 0, d_inverted = 0,
               d_quality = 0, d_off_before = 0, d_off_after = 0;
        double t_smooth = 0;
        // The vertices R3d's rounding sweep rounded, and the un-rounded left after it; anchored
        // tracked points R3d gave a move.
        size_t d_rounded = 0, ur_left = 0, d_ball = 0;
    };
    using FrontTri = std::array<Vector3d, 3>;
    struct ExitFront
    {
        size_t edges = 0, faces = 0, verts = 0; // front simplices tested
        size_t e_fail = 0, f_fail = 0, v_fail = 0; // failing
        size_t v_beyond = 0; // log only: the front vertices that are beyond
        // Log only: every front vertex that fails the front part of the exit test, by its clause:
        // beyond (the v_beyond counted), or not beyond with a gap cut due (v_fail - v_beyond).
        // Complete, in vertex order; the log line after the test prints them all.
        std::vector<size_t> beyond_vs, due;
        // The front vertices on dOmega; of them, failing; exempt, that is, inside and not failing;
        // of the exempt, those with every tet at them in O. A pass says nothing of f at the exempt
        // ones, so their number is reported.
        size_t dom = 0, dom_fail = 0, dom_exempt = 0, dom_full = 0;
    };
    using Queue = std::set<Key, QueueOrder>;


    // Growth3d.cpp
    static TopoOffsetTetMesh& checked(TopoOffsetTetMesh& mesh);
    double elapsed();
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
    bool held_i(const size_t v);
    bool inO_v(const size_t v);
    bool inO_e(const size_t a, const size_t b);
    bool inO_f(const F3& f);
    bool inO_t(const size_t tid);
    void keep_order(const size_t v);
    bool on_front(const size_t v);
    void grow();
    Key key(const size_t v);
    void note_pre(const size_t s);
    void after_take(const size_t s, const size_t splits0);
    bool take_no_split(const size_t s);
    bool qr_takes(const size_t s);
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
    size_t forbidden_in_O();
    int lk_cur_t(const size_t t);
    int lk_cur_f(const F3& f);
    int lk_cur_e(const E2& e);
    int lk_cur_v(const size_t v);
    int lk_t(const size_t t, const LkOver& ov);
    int lk_f(const F3& f, const LkOver& ov);
    int lk_e(const E2& e, const LkOver& ov);
    int lk_v(const size_t v, const LkOver& ov);
    bool lk_low_f(const F3& f);
    bool lk_low_e(const E2& e);
    bool lk_low_v(const size_t v);
    int lk_shape(const size_t v, const LkOver& ov);
    bool lk_links_ok(const size_t v, const LkOver& ov);
    bool lk_edge_ok(const E2& e, const LkOver& ov);
    size_t lk_rank2(std::vector<std::vector<uint64_t>> m);
    std::array<long, 3> lk_betti(const std::vector<size_t>& T, const LkOver& ov);
    LkOver lk_after_claim(const std::vector<size_t>& T);
    LkOver lk_after_giveup(const std::vector<size_t>& T);
    LkRes
    lk_decide(const size_t s, const std::vector<size_t>& T, const bool is_claim, const bool self);
    void check_input();
    void lk_note(const int side, const size_t s, const LkRes& w, const size_t n);
    bool edge_exists(const size_t a, const size_t b);
    bool large(const size_t tid);

    // GrowthCuts3d.cpp
    size_t split_cells(const Tuple& t, const std::vector<size_t>& tids);
    void split_face_c(const F3& f3);
    void split_mid(const size_t a, const size_t b, const Rational& from_a);
    const CuCut& cu_edge(const E2& e, const bool hi);
    const CuCut& cu_contact(const E2& e);
    int cu_eclause(const E2& e);
    CuTri cu_tri_test(const F3& f);
    const CuTri& cu_tri(const F3& f);
    bool cu_tet(const size_t t);
    std::pair<double, double> kc_top(const std::array<size_t, 2>& e);
    size_t cu_split_e(const E2& e, const int c);
    size_t cu_split_f(const F3& f, const int c);
    size_t cu_star(const size_t s, const std::function<bool(size_t)>& after, bool& ended);
    void start_cut_beside_forbidden();
    void cut_level_set_crossings();
    void start_cut();
    void max_tol_cuts();

    // GrowthOperation3d.cpp
    bool positively_oriented(const int r, const size_t b);
    bool take(const size_t s, TakeStats& st, const TakeMode mode, std::vector<size_t>& claimed_vs);

    // GrowthTrial3d.cpp
    std::set<E2> nf_folds(const std::vector<E2>& es);
    std::vector<size_t> kc_around(const std::vector<size_t>& x);
    bool kc_skip(const std::vector<size_t>& x);
    bool kc_was_tried(const std::vector<size_t>& x);
    bool kc_left(const size_t v);
    template <class To, class From>
    void kc_copy(To& to, const From& from, const size_t i);
    void kc_tet(const size_t t, const bool back);
    void kc_vtx(const size_t v, const bool back);
    void kc_all();
    double kc_far(const E2& e);
    double kc_far_f(const F3& f);

    std::vector<E2> kc_front_edges(const std::vector<size_t>& vs);
    std::set<E2> kc_folds_of(const std::vector<E2>& es);
    void kc_all_folds();
    void kc_begin(const std::vector<size_t>& ts, const double d);
    bool kc_end(const bool gap = false, const bool undo = false);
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
    std::vector<E2> nfr_edges(const std::vector<T4>& ts);
    void r3_begin();
    void r3_end();
    unsigned long r3a_split();
    bool o_rules_front(const size_t a, const size_t b, RemeshStats& rs);
    bool rules_sub(const bool of_i, const size_t a, const size_t b, RemeshStats& rs);
    bool rules_link(const bool of_i, const size_t a, const size_t b, RemeshStats& rs, Kept2& kept);
    FrontTri front_tri(const F3& f, const size_t x, const Vector3d& px);
    std::vector<F3> front_faces_at(const size_t v);
    std::vector<FrontTri> front_at(const size_t v, const Vector3d& p);
    std::unique_ptr<Envelope> front_envelope(const std::vector<FrontTri>& g, const double eps);
    bool in_envelope(const Envelope* env, const std::vector<FrontTri>& g);
    bool front_within(
        const std::vector<FrontTri>& made,
        const std::vector<FrontTri>& before,
        size_t& n_a,
        size_t& n_b);
    bool front_collapse_ok(const size_t a, const size_t b, RemeshStats& rs);
    void r3b_collapse(RemeshStats& rs);
    bool edge_free(const size_t a, const size_t b);
    void r3c_swap(RemeshStats& rs);
    int feature_dim_v(const size_t v);
    void r3d_smooth(RemeshStats& rs);
    double worst_amips();
    void remesh_r3(RemeshStats& rs);
    void init_sizing();
    void remesh();

    // GrowthExit3d.cpp
    bool un_open(const size_t t);
    bool un_forb(const size_t t);
    char un_gap(const size_t t0);
    bool unreachable(const size_t v);
    bool breaks_c(const size_t v);
    size_t front_breaking_C();
    void envelope_reach(RemeshStats& rs);
    ExitFront exit_front();
    void exit_test();
    void exit_check();
    void refine_sizing();

    // GrowthOutput3d.cpp
    void od_ev(const std::string& queue, const size_t op, const long s, const char* what);
    std::pair<double, double> shortest_edges();
    Topo topology(const std::function<bool(int)>& member);
    std::string topo_fmt(const Topo& t);
    std::string topo_str();
    std::string counts_str();
    void write_cells(
        const std::string& path,
        const std::vector<std::pair<std::vector<size_t>, std::array<int, 4>>>& cells);
    void frame(const std::string& path, const bool whole);
    void band_frame(const int round);
    std::vector<std::array<size_t, 4>> feature_counts();
    std::string features_json(const std::vector<std::array<size_t, 4>>& c);
    std::string remesh_state();
    void nf_tally(const size_t rnd, const char* when, const bool at_growth);
    void log_round();
    void log_end();

    TopoOffsetTetMesh& m_mesh;
    const std::chrono::steady_clock::time_point m_t_start;
    const double m_delta;
    const std::shared_ptr<const ExactBandIntegral>& m_bx;
    // Contract, the metric: f = the exact distance to I. tol is tau, the vertex tolerance, fixed
    // for the run (main.tex, sec:offset); init() checked max_tol > tau and 0 < tau' < min(tau,
    // max_tol - tau) exactly. As 2D's.
    const double m_tol;
    // 12-16 night, exact: bx->distance(P(v)) kept per vertex with the position it was
    // read at, and read again when the position differs in any bit (a move, a new vertex in a
    // freed slot). MEASURED (macOS sample, n40 wall, round 1 R3b): 7% of the pass in the
    // distances of the claim probe's within(x).
    std::vector<std::array<double, 4>> m_dist_memo{};
    // I_0 once the forbidden set is added to it
    const grow_exact::InputComplex* m_f_w = nullptr;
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
    grow_exact::InputComplex m_I0;
    double m_l_term{};
    // the guard l of the pre-condition
    Rational m_l_exact{};
    // The stall refinement's state and its log counts (the exit check, below).
    double m_sr_prev = 0.;
    int m_sr_cooldown = 0;
    // One round. (0) Before a pass from I: the start cut. (1) The offset growth operations, by the
    // two queues, bring the front to the level set; they start from I until such a pass is kept,
    // from then on each operation that starts at a front vertex off the level set is a trial. (2)
    // The max_tol cuts that are left, one at a time, each a trial. (3) The exit test. (4) The
    // remeshing. A pass from I and a trial are put back (the mesh and O as they were before) when
    // they break their conditions, below; what is put back is left to the remeshing.
    //
    // The cuts of an operation at s are of faces of the d-simplices at s: they are listed when a
    // pass over them starts, and every listed face still in the mesh is cut, also one that an
    // earlier cut of the pass took away from s. The vertices made add no d-simplices. Why listed:
    // screw_tip out, max_tol 5 tau: a triangle passed over for that reason was cut smaller at the
    // same point by the next operation, 28 operations at one point, without end.
    //
    // An operation makes root cuts, at the root nearest to the edge's inside end, and rise cuts, at
    // the point where f is largest. Why the nearest root: a long edge that leaves the band of one
    // part of I and passes through another part's has three roots; from the last one the next claim
    // jumps over the gap between the two (2D, m6: front vertices at 1.41 delta at the end). Why the
    // rise cuts here: with root cuts alone a claim takes a cell whose vertices are all within delta
    // + tau of I, but at two parts of I that face each other, with a point past max_tol between
    // them, and no operation gives it back (27 to 157 vertices beyond in the larger 3D models).
    // The dip cuts wait for (2): their vertices are inside, and next to a front that still advances
    // they are left there (screw_tip out, max_tol 5 tau: 144 of them, the first folds).
    //
    // A front vertex is taken only if it is off the level set or a front edge or triangle at it is
    // past max_tol. Why: clipped screw out, from round 5 on nothing is past max_tol after the
    // remeshing, and the next round claimed the cells across the grooves again.
    //
    // A trial is kept if it makes no fold and leaves no front vertex off the level set that was not
    // off before. One that starts at a front vertex off the level set (from round 2 on, the
    // farthest first) may leave others, if each is at least tau nearer to the level set than that
    // vertex was. Why: t100026 out, max_tol 20 tau: from 40 tau inside, 317 new vertices, 11 of
    // them at most 14 tau off beside flat cells; undone, the remeshing never got those cells, and
    // the vertices off the level set went 2, 18, 61, 124, 472 over the rounds. A trial takes the
    // front vertices of its own tets only; undone, it has a second try that takes the others off
    // the level set too. Where both are undone, the gap cuts due at the vertex are made and kept: a
    // gap cut changes neither O nor the shape of the front.
    //
    // A max_tol cut is also put back when it gives the front an edge or a triangle past max_tol
    // that is as far from the level set as the one cut, or farther, or a new vertex nearer than l,
    // the length the remeshing works to, to a front vertex it had: so only finitely many are kept.
    // Such a vertex is never needed: f is 1-Lipschitz, a point past max_tol is at least max_tol -
    // tau from both ends of its edge. The farthest is cut first, and an edge waits for a farther
    // one of its front triangles that is still to be tried. What was put back is tried again when a
    // tet at it has changed. A sweep over what is past max_tol is repeated only while it lowers the
    // number of front edges and triangles past max_tol. Why: t100033 in, max_tol 20 tau, round 4:
    // 24 sweeps, 100 s, 1326 -> 2319.
    //
    // A pass from I is put back if it leaves a vertex of the mesh it started from off the level
    // set, or a fold; the sizing is halved at the tets there, the splits of the remeshing follow,
    // and the next round starts from I again. Why: such a vertex stays on I with the front around
    // it at delta, and no operation gets it out without a fold (screw15: two out, two in). Why the
    // splits alone: the other steps coarsen the input around I before the first pass (screw15 out:
    // front vertices 4460 -> 2549).
    //
    // The start cut: before a pass from I, every edge outside O that has a point beyond the level
    // set and no vertex beyond is cut at its farthest point. Why: where the body is 1.0 to 1.2
    // times 2 delta thick (t126196, t100026, in) all mesh vertices are within delta, the claims go
    // through the gap between two sheets of the front, and the pass was put back 10 rounds and
    // more.
    //
    // A front vertex off the level set, or a fold, does not count in the above where the level set
    // cannot be reached (unreachable(), kc_folds_of()): the cells there that are not in O and have
    // no vertex beyond lie in a gap that cannot be claimed whole without a change of O's topology,
    // or that holds a cell its tags forbid or a cell with a face, an edge or a vertex they forbid
    // (un_gap()). Why:
    // two_segments (1.25 apart, delta 1): 76, 1051, 8702 vertices left at the plane between the two
    // parts, the mesh finer without end. A gap cut that is due there is still made.
    //
    // After (1) and (2), the sizing scalar is halved at the tets at every front edge and triangle
    // past max_tol and every front vertex off the level set, floored at l, and graded outward; the
    // run goes on while one of them has a vertex above the floor.
    // the next Growth phase starts from I
    bool m_redo_first = true;
    size_t m_redo_n = 0;
    // the vertices left by the pass just undone, and of the tets at its folds
    std::vector<size_t> m_redo_vs{};
    // a max_tol cut is on trial
    bool m_kc_on = false;
    // the vertices whose stars the trial may have changed
    std::set<size_t> m_kc_vs{};
    // the vertices of the tets at what is cut
    std::set<size_t> m_kc_zone{};
    // the trial also takes the other front vertices off the level set
    bool m_kc_wide = false;
    // those it took
    std::set<size_t> m_kc_took{};
    // the first vertex index of the trial
    size_t m_kc_v0 = 0;
    // the operation dump of the trial
    std::string m_kc_dump{};
    // the dump of a pass that may be put back goes there too
    bool m_kc_buf = false;
    grow_exact::CutParams m_cp{};
    // a deque: growing it keeps the references that vf() gave
    std::deque<VtxF> m_vf_memo{};
    size_t m_vf_ids = 0;
    // the entry's output tags
    CellTag m_out_ids{};
    // Framework, the permission, as 2D's (TOpsGrow2d.cpp, "an opt-out way, where everything is
    // allowed, and the user specifies the forbidden ones"): every simplex lies in exactly one
    // tracked feature (TopoOffsetTetMesh::tracked_feature_*, 2D's one dimension up: a tet in its
    // region; a face in its surface if tracked, else in its tets' region; an edge in its curve,
    // else in the surface of its two tracked faces, else in its tets' region; a vertex in its
    // point, else in the curve of its two curve edges, else in its one surface, else in its tets'
    // region), and a simplex's permission is its feature's, with no union of objects. An entry [t,
    // name, "forbid"] of EXPERIMENTAL_t_ops_allow_contact, t an output tag of the band, forbids the
    // feature with that name; the start log lists every feature by name. Two parts of O are told
    // apart by the self-contact rule, which is not a feature of the input.
    bool m_self_touch = false;
    std::set<std::string> m_forbid_names{};
    // The features, with the bands' output tags left out, and per feature whether it is
    // forbidden, kept in step as features are met. As 2D's.
    TrackedFeatures m_tfs{};
    // per feature
    std::vector<char> m_forbidden{};
    // Speed-up, exact (3D only): each simplex's feature is read once and kept by its sorted
    // vertices. A feature depends only on the tags in the simplex's closed star, which every split
    // carries to the pieces (THE SPLIT RULE; Lemma P, PORT_3D_CHECK_12-13.md: a split changes no
    // simplex's permission), so a kept entry stays true while only splits change the mesh;
    // R3's collapses and swaps drop the entries they make untrue (memo_forget(),
    // below). Why: a vertex's feature reads every face at every edge at it (about 70 faces), and a
    // take reads the permission of every simplex of Cl St(s) several times. MEASURED
    // (runs3d_grow_12-14, stage 2 against a build that never finds an entry, 7 cases): the end
    // meshes byte for byte the same; plain_point 2.6 -> 51 s, one_edge 4.0 -> 330 s, r2_cube 17 ->
    // 333 s.
    std::unordered_map<size_t, int, SimplexHash> m_memo_v{};
    std::unordered_map<E2, int, SimplexHash> m_memo_e{};
    std::unordered_map<F3, int, SimplexHash> m_memo_f{};
    std::unordered_map<T4, int, SimplexHash> m_memo_t{};
    std::function<int(size_t, size_t)> m_fe_hook{};
    std::function<int(const F3&)> m_ff_hook{};
    bool m_has_w{};
    // Diagnostic, off by default, as 2D's: with the environment variable WMTK_GROW_OP_DUMP set, the
    // file <output>_operations.txt gets the mesh and O after every operation that changed something
    // and after every remeshing, as changes from the state before: "F round queue operation s what"
    // heads an event; "E why a b m" and "T a b c m" are its cuts, of an edge and of a triangle, m
    // the new vertex; "+ t a b c d label" is a tet that is new or changed (label 0: not in O, 1: in
    // I, 2: the rest of O), "- t" one that is gone, "V v x y z t" a vertex that is new or moved,
    // with
    // t = (f - delta) / tau. It reads the mesh and changes nothing.
    std::ofstream m_od_o{};
    int m_od_round = 0;
    std::string m_od_why{};
    std::string m_od_cuts{};
    // by tet: vertices, label; label -1: not in the mesh
    std::vector<std::array<long, 5>> m_od_t{};
    std::vector<std::array<double, 3>> m_od_v{};
    // DEBUG_output: frames as small .vtu files of our own, as 2D's. 3D writes fewer simplices: a
    // round's frame holds O's tets and the simplices of O on no tet of O; the start and end
    // frames every tet, and the faces, edges and vertices that are forbidden or of O on no tet of
    // O (2D writes every simplex there; in 3D the faces and edges alone are ~3x the tets). Point
    // data f; cell data band (the label), forbidden, dim, band_id (1 in O, 0 off O).
    std::vector<std::string> m_band_frames{};
    bool m_frames{};
    std::string m_out{};
    size_t m_forbidden_start{};
    size_t m_forbidden_max = 0;
    int m_max_rounds{};
    bool m_converged = false;
    // Check: every tet positively oriented in its exact positions, at the vertices made since the
    // last check (every tet at the first); a failure stops the run. A tet inverted only in the
    // rounding of its corners is no failure. As 2D's.
    bool m_stopped = false;
    size_t m_oriented_from = 0;
    int m_round = 0;
    size_t m_in_two_bands = 0;
    TakeStats m_run_st{};
    size_t m_left_last = 0;
    // Step 6, the root rule (STEP6_PLAN.md; 2D's the same). A vertex is inside if f_k < delta_k -
    // tol_k, on the level set if |f_k - delta_k| <= tol_k, past if f_k > delta_k + tol_k. The take
    // says the metric cut's rule (S2) and the third-edge splits (S3); R1 skips a past front
    // vertex (the release, S4, removed 12-18: growth is root finding only, Uday). Per
    // round, the third-edge splits, those of an edge with one root found from both ends, and their
    // distance to the nearer end of the edge in l_k bins (near_bin()).
    // Task B1 (12-21; Uday 19:15: the manuscript's step plus
    // two rules for the
    // volumetric case; agents/rule_G_guard.txt, REVIEW 4 and REVIEW 5, both proved and reviewed).
    // Rule A (purity): when release_at() gives tets up, every face, edge and
    // vertex of them with label 2 that no solid tet (label 1 or 2) holds any more, and no simplex
    // of O one dimension up, leaves O, link simplices included. Simplices of label 1 and simplices
    // of the tracked complex (a feature of dimension <= 2) are never touched. Why: REVIEW 3 (F3)
    // and A2's record 5: a link face left in O by a release counts in Cl St_O of its vertices, so S
    // full can fail at a later take and a whole star can make the band touch itself (K3). Rule B,
    // (the disc condition, REVIEW 4 C* and REVIEW 5 E2, E3). L is the link of
    // s, a sphere, closed outside the domain at a vertex of dOmega (the comment at I0). The disc
    // test of a set X of triangles of L: X = L passes; else X must be non-empty, connected through
    // shared edges, one fan at each of its vertices, and the rest of L connected through shared
    // edges (REVIEW 4, point 4). Take: D u P must pass (D the link triangles of the solid tets at
    // s, P those of the tets to be claimed). Release: the mirror, with U (the link triangles of the
    // open tets at s) and the mirrored forbidden rule. MEASURED (Task A2, 26 runs): every place
    // where the band touches itself at the end was made by a change that fails this test. Rule 1
    // and the manifold rule as the manuscript states them (Uday 12-23): Rule A above (purity, Rule
    // 1), rule B (disc), the manifold rule (links, Task LK1 below, which replaces the disc test
    // wherever it decides), the manifold rule at the lower-dimensional part of I and the gap cut on
    // simplices of every dimension. "The topological offset does not use the option of partial
    // operations (Implementation): each claim and each give-up of the offset growth operation is
    // made in full or not at all" (main.tex, sec:offset): a refused set changes nothing. As 2D's.
    // Task LK1 (12-22): claims and give-ups decided by main.tex's Rule 1 (purity), its manifold
    // rule (links) and the meeting set (the comment at LkOver below), for any input I (the comment
    // at lk_low_f() below); the gap cut on simplices of every dimension (the comment at Breaking in
    // the take).
    // over the run, [0] claims, [1] give-ups: operations refused by the manifold rule at an edge
    // with both ends in I_{<k}
    std::array<size_t, 2> m_lk_edge_n{};
    // per round, [0] claims, [1] give-ups: refused by the manifold rule at s; by the manifold rule
    // at another vertex of C only; by the meeting set only
    std::array<size_t, 2> m_lk_r2s{};
    std::array<size_t, 2> m_lk_r2o{};
    std::array<size_t, 2> m_lk_meet{};
    // refusal lines printed this round (first 40)
    size_t m_lk_lines = 0;
    // The local form of the scan, on Cl St(s): the edges of the tets at s with more than two front
    // faces, the vertices of the tets at s whose front faces form more than one group. A label
    // change at s changes front faces only on faces of tets at s, so a place it makes is among
    // these. Read before and after each change.
    // R3's running operation, for the refusal counts by kind (r3_forb_refused): 1 collapses,
    // 2 swaps, 3 moves, 0 splits.
    int m_fd_phase = 0;
    // The cut rules (main.tex, sec:offset, "Cut rules"), one band:
    //   1 root: "an edge with an inside end and a beyond end is cut at a point r with
    //     |f(r) - delta| <= tau'";
    //   2 rise, on an edge, and 4, on a triangle: "a simplex with no beyond vertex and a point with
    //     f >= delta + max_tol is cut at such a point";
    //   3 dip, on an edge, and 5, on a triangle: "a simplex with no inside vertex and a point with
    //     f <= delta - max_tol is cut at such a point".
    // Where the rise and the dip rule both apply "either may cut it": the rise rule does. "The
    // tests of the cut rules are decided exactly, with no tolerance ... and when a rule applies it
    // cuts at a rational point (lem:exact-edge)" (Implementation): the tests read
    // the exact positions and f^2, the new vertex is at that point, rounded (split_mid()), and a
    // rule that applies and finds no point throws (TOpsGrowExact.hpp). The rise rule cuts a
    // triangle at a point with f >= delta + max_tol - tau', the others at a point where their bound
    // holds. The tests are closed: with > in place of >= a fair order need not end where the
    // largest f on an edge is exactly delta + max_tol (thm:cuts-finite). Every test reads the
    // simplex's vertices and f alone, nothing of the labels.
    // The counts of a round, for CUTS1.
    // by rule
    // splits of tracked, bounding-box triangles
    // the largest number of passes of a take
    CuStats m_cus{};
    std::unordered_map<E2, CuEdge, SimplexHash> m_cu_e_memo{};
    std::unordered_map<F3, CuTri, SimplexHash> m_cu_t_memo{};
    // by tet
    std::vector<CuTet> m_cu_q_memo{};
    std::string m_mark{};
    int m_settle_level{};
    SubFn m_o_sub{};
    SubFn m_i_sub{};
    // The engine's after-check of every R3 operation (m_t_ops_grow_check, from invariants(),
    // which rolls a refusal back): the band maps of the tets the operation made, and the rule "No
    // remeshing operation leaves a d-simplex of O that is not in I and that its tags forbid or
    // that has a face its tags forbid" (main.tex, Implementation). The pre-condition at the front
    // vertices is not read (A18). As 2D's.
    // The feature memo (feature_t() and the others, above) holds only while nothing but splits
    // changes the mesh. A collapse or a swap changes the closed stars of the simplices of the tets
    // it removes and of the tets it makes, and nothing else: their entries go (memo_forget())
    // before (C) is read on the new mesh, and again after a refusal, whose rollback brings the old
    // closed stars back (and may give a refused split's vertex id to a later one).
    // The hooks' state (the collapse hooks and the swap hook, below), for the operation under
    // way: the counts and kept answers of the running pass or try (null elsewhere: try_collapse()
    // and try_swap() set them around their engine call, R3b's and R3c's engine passes around the
    // pass); hook_refused / swap_hook_refused: a hook refused it (counted there, not as the
    // engine's); the collapse the vertex hook let through (hook_a onto hook_b, hook_pending),
    // whose kept answers the (C) check's accept path drops; flip_pending, a surface flip the hook
    // let through, counted (n_flips) in the accept path.
    RemeshStats* m_hook_rs = nullptr;
    Kept2* m_hook_kept = nullptr;
    bool m_hook_refused = false;
    bool m_hook_pending = false;
    size_t m_hook_a = 0;
    size_t m_hook_b = 0;
    RemeshStats* m_swap_hook_rs = nullptr;
    bool m_flip_pending = false;
    size_t m_n_flips = 0;
    // the running operation's tets, sorted vertices
    std::vector<T4> m_r3_removed{};
    // the running operation's tets, sorted vertices
    std::vector<T4> m_r3_made{};
    // The collapse's new tets (hook_a onto hook_b): the images of the tets of St(a) without b.
    // The engine hands the (C) check every tet of St(b), and those of St(b) the collapse did not
    // make keep their closed stars, so their entries stay (memo_forget(r3_new), the (C) check).
    std::vector<T4> m_r3_images{};
    // Where the level set cannot be reached. un_t: per tet of a gap, un_gap()'s value (cleared when
    // the mesh or O changes).
    std::unordered_map<size_t, char> m_un_t{};
    // R3 has no claim test (Uday 12-17): an R3 operation may leave a front vertex that would
    // claim or cut, and the next round's growth takes it. The test (an operation refused if a
    // vertex of its new tets newly would claim or cut; the quality step's operations refused for
    // a new metric cut only) existed only to make a round's growth quiet, which the exit no
    // longer asks (see the exit check). MEASURED (side by side, the exit without quiet growth,
    // with the test and without): SUBSET9 9 of 9 converge, rounds 22 -> 23, wall 105 -> 100 s,
    // worst AMIPS 88.6 -> 88.6; the most growth after an R3, two_segments' first R1 pass claims
    // 388, 161, 68 in rounds 2-4 (with the test 7, 0), decaying, no cycle.
    // the forbidden-face refusals, by fd_phase, per round
    std::array<size_t, 4> m_r3_forb_refused{};
    // The remeshing makes no fold: a collapse, a swap or a move after which the front has a fold
    // (nf_folds(), as Growth's test) that was not there before is refused. nfr_now: the fold edges
    // now. A collapse a -> b carries a fold at (a, x) to (b, x); a split carries the fold of the
    // edge it halves, so splits are not tested. Why: clipped screw out, the front has no fold when
    // the remeshing of round 1 starts and 9 to 13 when it ends.
    std::set<E2> m_nfr_now{};
    size_t m_nfr_split = 0;
    size_t m_nfr_refused = 0;
    size_t m_nfr_start = 0;
    // The rule on the front (lead_12-23/front_hold/envelope_rule.tex), in the remeshing alone, as
    // 2D's (TOpsGrow2d.cpp says what it keeps); eps = l.
    // F: the front faces (the faces in exactly one tet of O, those on dOmega among them) where
    // the round's remeshing starts (front_F, remesh_r3()). A collapse a -> b that removes a front
    // vertex runs only along an edge of a front face at a and under O's rules on a collapse
    // (rules_sub()); a smoothing move of a front vertex answers to the rule on f at a front
    // vertex (R3d). Then every front face the operation makes or moves lies (a) within eps of F
    // and (b) within eps of the front faces at the removed or moved vertex just before it;
    // otherwise it is refused. The test is the engine's exact envelope (fastEnvelope: doubles
    // in, exact predicates), a prism of half-width eps / sqrt(3) about each triangle: it admits
    // every triangle within eps / sqrt(3) and none farther than eps.
    // the envelope of F; none if F is empty
    std::unique_ptr<Envelope> m_front_F{};
    // Log only: the folds (count_folds(), domain boundary read), their distance to the forbidden
    // simplices (of band 1 by the tags: tets by their faces, faces, edges, vertices; midpoint of
    // the fold edge), the fold edges not there after this round's Growth phase, and the front
    // vertices that fail clause 1 of the exit test.
    std::set<E2> m_nf_growth_folds{};
    double m_t_round{};
    RemeshStats m_rs{};
    // the exit test passed: G after Growth, quality after R3
    bool m_round_stop{};
    double m_t_r3{};
    double m_tl_grow{};
    double m_tl_exit{};
    // the front vertices at the round's start
    std::vector<size_t> m_F{};
    size_t m_batches{};
    TakeStats m_st{};
    std::vector<size_t> m_claimed_vs{};
    size_t m_q1_takes{};
    size_t m_q1_after_q2{};
    size_t m_q2_takes{};
    std::set<size_t> m_q2_pushed{};
    std::set<size_t> m_q2_no_restore{};
    Queue m_queue1;
    Queue m_queue2;
    std::map<size_t, std::pair<size_t, double>> m_gap_cuts_at{};
    std::vector<size_t> m_pre_ring{};
    size_t m_pre_vcap{};
    size_t m_q1_pops{};
    size_t m_n_nothing{};
    bool m_first{};
    KcCopy m_kc{};
    // the front vertices off the level set before the cut
    std::unordered_set<size_t> m_kc_off{};
    size_t m_kc_t0{};
    size_t m_kc_kept{};
    size_t m_kc_undone{};
    size_t m_kc_skipped{};
    size_t m_kc_far_n{};
    std::map<std::vector<size_t>, std::vector<size_t>> m_kc_tried{};
    std::vector<std::array<long, 5>> m_kc_od_t{};
    std::vector<std::array<double, 3>> m_kc_od_v{};
    std::map<E2, double> m_kc_far_memo{};
    std::map<E2, double> m_kc_far_t{};
    // of the edge or triangle cut
    double m_kc_d{};
    // the front vertex a trial of the first part is for
    long m_kc_s{};
    // |f - delta| there before the trial
    double m_kc_s_off{};
    // the folds before the cut
    std::set<E2> m_kc_folds{};
    size_t m_kc_fold_n{};
    size_t m_kc_deep_n{};
    size_t m_kc_short_n{};
    // G: the conditions on Growth's work passed
    bool m_g_ok{};
    size_t m_n_bad{};
    double m_worst{};
    std::string m_sr_what{};
    bool m_eag_stop{};
};

} // namespace wmtk::components::topological_offset
