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


    // No direction (Uday 12-13: "inward, outward don't mean much too, it should all be decided by
    // contact conditions"): I is what the selection names, a tag expression or tracked features
    // (label_input_complex()), and the side the band grows into is the forbidden features' alone.
    // A region's boundary as I: select its curves, e.g. "curve ambient | tag_0".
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
        // Step 6 S4: releases, their edges split at a root, their edges leaving whole (no root).
        size_t releases = 0;
        // Task GD2D, log only: Rule 1 (purity), the take's
        // candidates dropped (edges of tracked curves, vertices that joined only with them) and
        // the edges and vertices give-ups removed.
        size_t gd_drop_e = 0, gd_drop_v = 0;
        // Task LINKS2D, log only: per side, [0] claims, [1] give-ups. lk_op:
        // operations tested; made; refused by the manifold rule (links) at s; by the manifold rule
        // at another vertex of C only; by the meeting set only.
        std::array<std::array<size_t, 5>, 2> lk_op{};
        size_t cr_cuts = 0; // Task A2: the cut rules' splits (cr_at())
        size_t splits() const { return split_e + cuts + cr_cuts; }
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
            gd_drop_e += o.gd_drop_e;
            gd_drop_v += o.gd_drop_v;
            for (size_t j = 0; j < 2; ++j) {
                for (size_t i = 0; i < 5; ++i) lk_op[j][i] += o.lk_op[j][i];
            }
            cr_cuts += o.cr_cuts;
        }
    };
    // Step 6, the root rule (STEP6_PLAN.md), as 3D's (TOpsGrow3d.cpp says each rule): the metric
    // cut's rule (S2) and the third-edge splits (S3) in the take; R1 skips a past front vertex
    // (the release, S4, removed 12-18 as in 3D); per
    // round, the third-edge splits as 3D's.
    // Task GD2D (12-22): the manuscript's two rules for growth dimension g = d (section "Rules by
    // growth dimension"), as 3D's (TOpsGrow3d.cpp, Task B1), one dimension down. Rule 1 (purity):
    // every simplex of O is a face of a triangle of O. The local growth operation claims triangles
    // only, with their faces; an edge of a tracked curve is not claimed on its own (the take,
    // below). A give-up (release_at()) that removes triangles from O also removes each of their
    // link edges and vertices with label 2 that no triangle of O then contains (a vertex: nor an
    // edge of O, as 3D's), tracked ones included: no skip by feature dimension (3D's committed skip
    // of feature_dim <= 2 is being removed there too). Label 1 (I) is never touched. Why: the claim
    // rule of 12-13 (DESIGN.md row 31) claims curve edges alone, so O contains edges that are faces
    // of no triangle of O, and the manifold rule below cannot hold at a front vertex on such an
    // edge (CONTEXT_growth_rules_for_codim.md, section 5).
    //
    // The manifold rule (ball): a local growth operation at s is made only if, after it,
    // Lk_O(s) is one arc or the whole link. L, the link of s: one edge per triangle at s, the edge
    // opposite s, a circle, closed outside the domain at a vertex of dOmega (gd_circle()). Lk_O(s):
    // the link edges of the triangles at s with label != 0 (as 3D's, which reads the tets with
    // label != 0). The arc test of a set X of edges of L: X = L passes; else X must be non-empty,
    // connected through shared vertices, and so must the rest of L. On a circle that is exactly "X
    // is one arc". 3D's test also asks one fan at each vertex of X; in 2D a vertex of L has at most
    // two edges of L, so that test is always passed and is left out. Take: D u P must pass (D:
    // Lk_O(s); P: the link edges of the triangles to claim). Give-up: the mirror, with U (the link
    // edges of the triangles with label 0 at s) in place of D.
    using GdE = std::array<size_t, 2>; // an edge of L, sorted
    using GdLink = std::map<size_t, GdE>; // per triangle at s (by face id), its link edge
    struct LkState
    {
        std::set<size_t> f_off, f_on, v_off, v_on;
        std::set<GdE> e_off, e_on;
    };
    // The cut rules (main.tex, sec:offset, "Cut rules"; for d = 2 on edges alone), one band:
    //   1 root: "an edge with an inside end and a beyond end is cut at a point r with
    //     |f(r) - delta| <= tau'";
    //   2 rise: "a simplex with no beyond vertex and a point with f >= delta + max_tol is cut at
    //     such a point";
    //   3 dip: "a simplex with no inside vertex and a point with f <= delta - max_tol is cut at
    //     such a point".
    // Where the rise and the dip rule both apply "either may cut it": the rise rule does. "The
    // tests of the cut rules are decided exactly, with no tolerance ... and when a rule applies it
    // cuts at a rational point (lem:exact-edge)" (Implementation): the tests read the exact
    // positions and f^2, the new vertex is at that point, rounded (split_mid()), and a rule that
    // applies and finds no point throws (TOpsGrowExact.hpp). The tests are closed: with > in place
    // of >= a fair order need not end where the largest f on an edge is exactly delta + max_tol
    // (thm:cuts-finite). The rules act on the edges of the triangles at s, in O or not, tracked or
    // not: a tracked edge's halves keep its tags and labels (split_mid()).
    // cr_test(): the rule that applies to edge e, 0 if none, and the rise's or the dip's cut. The
    // answer depends on the ends' positions alone, so it is kept with their ids (vf()); cr_at()
    // reads the edges of a star again at every step near it.
    struct CrT
    {
        int rule = 0;
        grow_exact::Cut cut; // t from the edge's first end
        bool contact = false; // the root cut of an edge from a contact, as 3D's
    };
    struct CrKept
    {
        std::array<size_t, 2> at{};
        CrT t;
    };
    // Whether a rule applies to an edge of triangle f, kept with the ids of its vertices (vf()),
    // which name their positions: the answer depends on nothing else. cr_at() lists only the edges
    // of triangles for which it is true; an edge to which a rule applies is in such a triangle, so
    // every pass lists the same edges. As 3D's cu_tet().
    struct CrTri
    {
        std::array<size_t, 3> at{};
        bool cut = false;
    };
    // Per round (log): steps that ran the rules, cuts per rule, of them edges of tracked curves and
    // of them the domain wall (an edge in one triangle).
    struct CrRound
    {
        size_t calls = 0, tracked = 0, wall = 0;
        std::array<size_t, 3> cut{};
    };
    // The take at front vertex s. It reads and changes only Cl St(s). mode:
    // TAKE_NO_SPLIT (s from Q1): if the pre-condition fails at s (breaking(), below), nothing
    // happens and it returns false; TAKE_RESTORED (s from Q2): the gap cut, then no operation if
    // the pre-condition still fails. claimed_vs gets the vertices of the claimed simplices.
    // TAKE_CHECK (the exit test and the log): nothing happens; it returns whether the pre-condition
    // fails at s. TAKE_GAP: the gap cut alone, if one is due; whether it was made.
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
        // R3b, EXPERIMENTAL_t_ops_grow_collapse_front_band: the new front edge off the tolerance
        // band.
        size_t c_band = 0;
        // Tracked curve edges, the wall left out, after R3: all of them, and those the held
        // collapse's after-check does not test (no stored tracking, an end off the stored surface,
        // or no tube), per curve.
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
    // How far the farthest point of an edge past max_tol is from the level set, 0 for
    // one that no rise or dip rule applies to; the rise side in floating point. It
    // orders the cuts and compares edges, and decides no cut. As 3D's.
    using E2 = std::array<size_t, 2>;
    // The mesh and O as they were before the cut on trial (kc_begin()).
    struct KcCopy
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
    SlotPool<TriMesh::VertexConnectivity>& kc_V();
    SlotPool<TriMesh::TriangleConnectivity>& kc_T();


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
    bool held_i(const size_t v);
    bool inO_v(const size_t v);
    bool inO_e(const size_t a, const size_t b);
    bool inO_f(const size_t fid);
    bool on_front(const size_t v);
    void grow();
    Key key(const size_t v);
    void note_pre(const size_t s);
    void after_take(const size_t s, const size_t splits0);
    bool take_no_split(const size_t s);
    bool qr_takes(const size_t s);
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
    GdLink gd_link(const size_t s);
    std::set<GdE> gd_circle(const GdLink& lk);
    bool gd_conn(const std::vector<GdE>& T);
    bool gd_arc(const std::set<GdE>& X, const std::set<GdE>& A);
    bool low_e(const size_t a, const size_t b);
    bool low_v(const size_t v);
    GdE lk_ekey(const size_t a, const size_t b);
    bool ov_f(const LkState& o, const size_t f);
    bool ov_e(const LkState& o, const size_t a, const size_t b);
    bool ov_v(const LkState& o, const size_t v);
    int lk_shape(const LkState& o, const size_t v);
    bool lk_rule2(const LkState& o, const size_t v);
    bool lk_meet(const std::vector<size_t>& T, const LkState& S);
    LkState lk_after(const size_t s, const std::vector<size_t>& T, const bool claim);
    bool lk_operation(
        const size_t s,
        const std::vector<size_t>& T,
        const bool claim,
        const bool self,
        TakeStats& st,
        LkState& o);
    void check_input();
    bool large(const size_t fid);

    // GrowthCuts2d.cpp
    void split_mid(const size_t a, const size_t b, const Rational& from_a);
    std::optional<grow_exact::Cut> cr_contact(const VtxF& a, const VtxF& b);
    CrT cr_run(const VtxF& a, const VtxF& b);
    const CrT& cr_test(const std::array<size_t, 2>& e);
    bool cr_tri(const size_t f);
    std::pair<double, double> kc_top(const std::array<size_t, 2>& e);
    void cr_apply(const std::array<size_t, 2>& e, const Rational* t_at = nullptr);
    size_t cr_at(const size_t s);
    void start_cut_beside_forbidden();
    void cut_level_set_crossings();
    void start_cut();
    void max_tol_cuts();

    // GrowthOperation2d.cpp
    bool positively_oriented(const int r, const size_t b);
    bool take(const size_t s, TakeStats& st, const TakeMode mode, std::vector<size_t>& claimed_vs);

    // GrowthTrial2d.cpp
    std::set<size_t> nf_folds(const std::vector<size_t>& vs);
    std::vector<size_t> kc_around(const std::vector<size_t>& x);
    bool kc_skip(const std::vector<size_t>& x);
    bool kc_left(const size_t v);
    template <class To, class From>
    void kc_copy(To& to, const From& from, const size_t i);
    void kc_tri(const size_t f, const bool back);
    void kc_vtx(const size_t v, const bool back);
    void kc_all();
    double kc_far(const E2& e);
    std::set<size_t> kc_folds_of(const std::vector<size_t>& vs);
    std::vector<size_t> kc_live();
    void kc_all_folds();
    void kc_begin(const std::vector<size_t>& fs, const double d);
    bool kc_end(const bool gap = false, const bool undo = false);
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
    void r3_begin();
    void r3_end();
    unsigned long r3a_split();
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
    void r3b_collapse(RemeshStats& rs);
    void r3c_swap(RemeshStats& rs);
    int feature_dim_v(const size_t v);
    void r3d_smooth(RemeshStats& rs);
    void remesh_r3(RemeshStats& rs);
    void init_sizing();
    void remesh();

    // GrowthExit2d.cpp
    bool un_open(const size_t f);
    unsigned long un_comp(const size_t v0);
    bool un_forb(const size_t f);
    char un_gap(const size_t f0);
    bool unreachable(const size_t v);
    bool breaks_c(const size_t v);
    size_t front_breaking_C();
    void envelope_reach(RemeshStats& rs);
    ExitFront exit_front();
    void exit_test();
    void refine_sizing();

    // GrowthOutput2d.cpp
    void od_ev(const std::string& what);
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
    void nf_tally(const size_t rnd, const char* when, const bool at_growth);
    void log_round();
    void log_end();

    TopoOffsetTriMesh& m_mesh;
    const std::chrono::steady_clock::time_point m_t_start;
    const double m_delta;
    const std::shared_ptr<const ExactBandIntegral2D>& m_bx;
    // Contract, the metric: f = the exact distance to I, read at vertices and traced along an
    // edge. tol is tau, the vertex tolerance, fixed for the run (main.tex, sec:offset: beyond if
    // f > delta + tau, on the level set if |f - delta| <= tau, inside if f < delta - tau); init()
    // checked max_tol > tau and 0 < tau' < min(tau, max_tol - tau) exactly.
    const double m_tol;
    // I_0 once the forbidden set is added to it
    const grow_exact::InputComplex* m_f_w = nullptr;
    // I_0, "the input complex at the start" (main.tex, sec:offset), read from the labels before
    // Growth changes the mesh: the simplices of label 1, at their exact positions.
    //
    // The outside of the domain is forbidden: O may lie on the boundary of the domain, dOmega (the
    // edges in exactly one triangle, with their vertices), and may not cross it, by the same rules
    // as at any forbidden simplex. The mesh has no triangle outside, so the places that read one
    // say so themselves:
    //  - a vertex or an edge of O on dOmega is on the front whatever the triangles at it are
    //    (on_front(), exit_front(), count_folds());
    //  - the link of a vertex of dOmega, an arc of the mesh, is closed to a circle by two edges
    //    outside (gd_circle()).
    // Every other rule reads the mesh alone: a simplex outside breaks no pre-condition, as it is
    // forbidden and a face of no allowed simplex, and it has no f, no size and no energy. As 3D's.
    grow_exact::InputComplex m_I0;
    double m_l_term{};
    // the guard l of the pre-condition
    Rational m_l_exact{};
    // The stall refinement's state (the exit check, below). As 3D's.
    double m_sr_prev = 0.;
    int m_sr_cooldown = 0;
    double m_max_tol{};
    grow_exact::CutParams m_cp{};
    // a deque: growing it keeps the references that vf() gave
    std::deque<VtxF> m_vf_memo{};
    size_t m_vf_ids = 0;
    // the entry's output tags
    CellTag m_out_ids{};
    // Framework, the permission (Uday 12-13: "the contact rules should just be a way to set allows
    // and forbidden ... per tracked feature ... an opt-out way, where everything is allowed, and
    // the user specifies the forbidden ones"). The tracked features are the ones simwild tracks
    // (SimWildMeshTri.cpp, TriOptimizerMesh.cpp): a region = the faces of one tag set; an edge is
    // tracked if it carries an edge tag or its two sides differ (faces of unlike tag sets, or one
    // face and the outside of the mesh), and a curve = the tracked edges with the same sides and
    // edge tags; a point = a vertex with a point tag, or with 1 or 3+ tracked edges (simwild's
    // anchors), or with two tracked edges of different curves. Every simplex lies in exactly one
    // feature: a face in its region; an edge in its curve if tracked, else in its faces' region; a
    // vertex in its point, else in the curve of its two tracked edges, else in its faces' region.
    // A simplex's permission is its feature's, with no union of objects: a tagged curve inside a
    // forbidden region stays allowed (the hair, 12-11), and a region's interior, its boundary
    // curves and their points are set apart (the double disk, 12-13: ∂B forbidden with B's
    // interior allowed, the points where A, B and the ambient meet allowed). Features are read from
    // the tags, which the loop never changes (O is kept in labels; split pieces keep their face's
    // tags), with the bands' output tags left out. An entry [t, name, "forbid"] of
    // EXPERIMENTAL_t_ops_allow_contact, t an output tag of the band, forbids the feature with that
    // name; the start log lists every feature by name. Two parts of O are told apart by the
    // self-contact rule, which is not a feature of the input.
    bool m_self_touch = false;
    std::set<std::string> m_forbid_names{};
    // The features (TopoOffsetTriMesh::tracked_feature_*), with the bands' output tags left out,
    // and per feature whether it is forbidden, kept in step as features are met.
    TrackedFeatures m_tfs{};
    // per feature
    std::vector<char> m_forbidden{};
    // Speed-up, exact, as 3D's: each simplex's feature is read once and kept by its sorted
    // vertices. A feature depends only on the tags and edge records in the simplex's closed star,
    // which every split carries to the pieces (THE SPLIT RULE: a split changes no simplex's
    // permission), so a kept entry stays true while only splits change the mesh; R3's collapses
    // and swaps drop the entries they make untrue (memo_forget(), the (C) check). Why: MEASURED
    // (macOS sample, m6, checkpoint 10): tracked_feature_*() 64% of the run, 80% of the (C)
    // check, which read a feature 152 times per collapse for 58 distinct simplices. With the memo
    // (checkpoint 11 candidate): the 65 and SUBSET9 md5-identical; the 65's run time summed
    // 26.3 -> 9.3 s; m6's CPU time 3.68 -> 1.38 s, tracked_feature_*() 67% -> 10% of it.
    std::unordered_map<size_t, int, SimplexHash> m_memo_v{};
    std::unordered_map<std::array<size_t, 2>, int, SimplexHash> m_memo_e{};
    std::unordered_map<std::array<size_t, 3>, int, SimplexHash> m_memo_f{};
    bool m_has_w{};
    // Framework, restoring (C)'s splits, with the operations of the shared simplicial_embedding()
    // (split_face, split_edge at EdgeSplitMode::Midpoint): a triangle at its centroid, an edge at
    // its midpoint, never refused; the hooks place the vertex (split_mid()). The split hooks carry
    // labels and tags (see the top), so each new simplex takes the membership in O and the
    // permission of the old open simplex it lies in: the new vertex is in O only if that simplex
    // is, and the pieces of a simplex of O stay in O.
    // Diagnostic, off by default: with the environment variable WMTK_GROW_OP_DUMP set, the file
    // <output>_operations.txt gets the mesh and O after every cut, claim, give-up and remeshing
    // pass, as changes from the state before: "F round queue pass operation s what" heads an
    // event; "+ f a b c label" is a triangle that is new or changed (label 0: not in O, 1: in I,
    // 2: the rest of O), "- f" one that is gone, "V v x y t" a vertex that is new or moved, with
    // t = (f - delta) / tau; at the start "I a b" and "I v" are the edges and vertices of I in no
    // triangle of I. It reads the mesh and changes nothing.
    std::ofstream m_od_o{};
    int m_od_round = 0;
    int m_od_pass = 0;
    size_t m_od_op = 0;
    long m_od_s = -1;
    std::string m_od_queue = "Q1";
    std::string m_od_why = "?";
    // by triangle: vertices, label; label -1: not in the mesh
    std::vector<std::array<long, 4>> m_od_f{};
    std::vector<std::array<double, 2>> m_od_v{};
    // a trial's dump goes to
    bool m_kc_on = false;
    bool m_kc_buf = false;
    // kc_dump first
    std::string m_kc_dump{};
    // DEBUG_output: frames as small .vtu files of our own (the loop's write_debug_frame() writes
    // the whole mesh each time): O per round (label 1 on I, 2 on the rest; dim), and at the start
    // and end the whole mesh with each simplex's membership in O and its tag permission. Point
    // data: f.
    std::vector<std::string> m_band_frames{};
    bool m_frames{};
    std::string m_out{};
    size_t m_forbidden_start{};
    // the most forbidden simplices in O after a round
    size_t m_forbidden_max = 0;
    int m_max_rounds{};
    bool m_converged = false;
    // Check: every triangle positively oriented in its exact positions, which are the mesh: "every
    // remeshing operation leaves a mesh" (main.tex, Implementation); zero counts as not positive (a
    // degenerate triangle). A triangle inverted only in the rounding of its corners is no failure:
    // a new vertex whose rounding inverts one keeps its exact point. Read at the vertices made
    // since the last check (every triangle at the first); a failure stops the run, logged with an
    // example.
    bool m_stopped = false;
    size_t m_oriented_from = 0;
    int m_round = 0;
    // claims of a simplex already in a band (must stay 0)
    size_t m_in_two_bands = 0;
    TakeStats m_run_st{};
    // the last round's TakeStats::left
    size_t m_left_last = 0;
    // The method is 3D's, one dimension down (TOpsGrow3d.cpp, the comment at redo_first, where its
    // rules and their reasons are). Where 2D differs: only edges are cut, and a fold is at a
    // vertex.
    // the next Growth phase starts from I
    bool m_redo_first = true;
    size_t m_redo_n = 0;
    // the vertices left by the pass just undone, and of the triangles at its folds
    std::vector<size_t> m_redo_vs{};
    // the vertices whose stars the trial may have changed
    std::set<size_t> m_kc_vs{};
    // the vertices of the triangles at what is cut
    std::set<size_t> m_kc_zone{};
    // the trial also takes the other front vertices off the level set
    bool m_kc_wide = false;
    // those it took
    std::set<size_t> m_kc_took{};
    // the first vertex index of the trial
    size_t m_kc_v0 = 0;
    std::map<std::array<size_t, 2>, CrKept> m_cr_memo{};
    // by triangle
    std::vector<CrTri> m_cr_tri_memo{};
    CrRound m_cr_r{};
    std::string m_mark{};
    int m_settle_level{};
    // The engine's after-check of every R3 operation (m_t_ops_grow_check, from invariants(),
    // which rolls a refusal back): the rule
    // "No remeshing operation leaves a d-simplex of O that is not in I and that its tags forbid or
    // that has a face its tags forbid" (main.tex, Implementation). The pre-condition at the front
    // vertices is not read (A18).
    // the operation's label writes, before (C) is read
    std::function<void()> m_r3_fixup;
    // The feature memo's entries an operation makes untrue (feature_v() and the others, above):
    // those of the faces of the triangles it removes and of the triangles it makes, as 3D's. A
    // collapse a -> b hands the (C) check every triangle of St(b); the vertex hook records St(a)
    // (r3_removed) and its new triangles, the images of St(a)'s triangles without b (r3_images,
    // c_pending). Other operations hand only the triangles they make, and a swap's or a split's
    // removed triangles leave only simplices that no longer exist, read again only once an
    // operation makes them, whose entries it drops. R3d's moves (r3_moves) change positions only,
    // which no feature reads.
    std::vector<std::array<size_t, 3>> m_r3_removed{};
    // The feature memo's entries an operation makes untrue (feature_v() and the others, above):
    // those of the faces of the triangles it removes and of the triangles it makes, as 3D's. A
    // collapse a -> b hands the (C) check every triangle of St(b); the vertex hook records St(a)
    // (r3_removed) and its new triangles, the images of St(a)'s triangles without b (r3_images,
    // c_pending). Other operations hand only the triangles they make, and a swap's or a split's
    // removed triangles leave only simplices that no longer exist, read again only once an
    // operation makes them, whose entries it drops. R3d's moves (r3_moves) change positions only,
    // which no feature reads.
    std::vector<std::array<size_t, 3>> m_r3_images{};
    bool m_c_pending = false;
    bool m_r3_moves = false;
    // Where the level set cannot be reached: as 3D's (TOpsGrow3d.cpp, the comments at redo_first
    // and un_t).
    std::unordered_map<size_t, char> m_un_t{};
    std::unordered_map<size_t, size_t> m_un_c{};
    // the forbidden-face refusals of the round's R3
    size_t m_r3_forb_refused = 0;
    // The remeshing makes no fold: a collapse, a swap or a move after which the front has a fold
    // (nf_folds(), as Growth's test) at a vertex that had none is refused. nfr_now: the fold
    // vertices now. As 3D's (TOpsGrow3d.cpp), where the reason is; in 2D a fold is at a vertex, so
    // a split makes none.
    std::set<size_t> m_nfr_now{};
    size_t m_nfr_refused = 0;
    size_t m_nfr_start = 0;
    // The rule on the front (lead_12-23/front_hold/envelope_rule.tex), in the remeshing alone.
    // F: the front edges (the edges in exactly one triangle of O, those on dOmega among them)
    // where the round's remeshing starts (front_F, remesh_r3()). A collapse a -> b that removes a
    // front vertex runs only along a front edge and under O's rules on a collapse (rules_sub());
    // a smoothing move of a front vertex answers to the rule on f at a front vertex (R3d). Then
    // every front edge the operation makes or moves lies (a) within eps of F and (b) within eps
    // of the front edges at the removed or moved vertex just before it; otherwise it is refused.
    // Splits and swaps change no front edge (the swap hook). What it keeps (envelope_rule.tex,
    // proved): by (a), f on the front changes by at most eps in one remeshing; by (a) and (b),
    // every point farther than 2 eps from F is in O after the remeshing exactly when it was
    // before. (a) alone does not: where another part of the front lies within eps, one collapse
    // can fill a concave place of any depth (its example: depth 0.4 delta, f = 1.16 delta there,
    // for every eps > 0). The test is the engine's exact envelope (FastEnvelope2D: doubles in,
    // exact predicates), the union of rectangles of half-width eps / sqrt(2) about the segments:
    // it admits every segment within eps / sqrt(2) and none farther than eps. It reads the double
    // positions, which a rounding does not change. As 3D's. Why: MEASURED (envelope_diag, 12
    // cases in 2D and 3D, one run each, (b) read at a and at b, against the front fixed in the
    // remeshing): converged 11 against 8, none lost; fold_vertex_only screw15_out round cap of 20
    // -> 16 rounds, p025_piece15_out cap of 20 -> 12, 3d double_sphere_through cap of 30 -> 14,
    // whose cells above stop_energy were short front edges and thin front faces that only a
    // collapse of a front vertex removes; largest sampled distance of the front from F after a
    // remeshing 0.80 eps.
    // eps = l / 4, l the guard of the pre-condition: by the 2 eps bound the centre of a simplex of
    // size above l, farther than l / 2 = 2 eps from every face of the mesh, keeps its side, so the
    // remeshing takes back no claim and fills no gap of the size the guard counts
    // (envelope_rule_check.txt, g). MEASURED (envelope_diag, the three cases above): at l / 8 two
    // of them reach the round cap again, at l / 2 all converge with fewer cells.
    // the envelope of F; none if F is empty
    std::unique_ptr<Envelope> m_front_F{};
    // The labels after a collapse a -> b, which 2D's hooks do not carry or rewrite from the
    // triangles (collapse_after_vertex()): b's, and the edges (b, y), merged; the vertices of
    // Lk(a, b) keep theirs. Read before it, written in its after-check (r3_fixup) before (C).
    std::map<size_t, EdgeExtra2d> m_fx_ex{};
    std::vector<std::pair<size_t, int>> m_fx_opp{};
    size_t m_fx_b = 0;
    int m_fx_label_b = 0;
    // The hooks' state, for the pass under way (hook_rs, swap_hook_rs: R3b's and R3c's engine
    // passes set them around the pass; null elsewhere). hook_refused: a hook
    // refused it (counted there, not as the engine's).
    RemeshStats* m_hook_rs = nullptr;
    bool m_hook_refused = false;
    RemeshStats* m_swap_hook_rs = nullptr;
    // R3c's rules for O and the labels (never an edge of O's boundary or one-dimensional part;
    // both triangles of one tag set and one label, so one membership in O, and the new
    // triangles, which take the old ones' slots, keep I; no new triangle flat) run in the
    // engine's swap through m_t_ops_grow_swap_hook (first in swap_edge_before()), counting into
    // swap_hook_rs. The hook also sets the swap's label writes (r3_fixup: the four rim edges keep
    // their records, the new edge takes the triangles' label). Where 2D differs from 3D: the
    // tag-and-label rule is not the engine's, and the component asks it only under m_t_ops
    // (swap_edge_before()), which R3c leaves off; the tracked and box edges are the engine's
    // (TriOptimizerMesh::swap_edge_before()), so the hook has no order-0 rule. The new edge already
    // there, an inverted triangle and the worst AMIPS not dropping are the engine's
    // (swap_edge_before(), swap_quality_allowed()). MEASURED: the rules in the hook, outputs
    // byte-identical to the same rules ahead of the engine's call in all 65.
    std::vector<std::pair<std::array<size_t, 2>, EdgeExtra2d>> m_fx_rim{};
    EdgeExtra2d m_fx_made{};
    std::array<size_t, 2> m_fx_cd{};
    // Log only: as 3D's, one dimension down (fold vertices; forbidden
    // triangles by their edges, edges, vertices).
    std::set<size_t> m_nf_growth_folds{};
    double m_t_round{};
    RemeshStats m_rs{};
    // the exit test passed: G after Growth, quality after R3
    bool m_round_stop{};
    double m_t_r3{};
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
    std::vector<std::array<long, 4>> m_kc_od_f{};
    std::vector<std::array<double, 2>> m_kc_od_v{};
    std::map<E2, double> m_kc_far_memo{};
    std::map<E2, double> m_kc_far_t{};
    // of the edge cut
    double m_kc_d{};
    // the front vertex a trial of the first part is for
    long m_kc_s{};
    // |f - delta| there before the trial
    double m_kc_s_off{};
    // the fold vertices before the cut
    std::set<size_t> m_kc_folds{};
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
