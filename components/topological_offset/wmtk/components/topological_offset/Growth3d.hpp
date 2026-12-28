// The 2D twin is Growth2d.hpp.
#pragma once

#include "GrowthShared.hpp"
#include "TOpsGrowExact.hpp"
#include "TopoOffsetTetMesh.h"

#include <array>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace wmtk::components::topological_offset {

/// The growth loop of the topological offset on a tet mesh (EXPERIMENTAL_t_ops_grow). The claimed
/// region O starts as the input I and grows to the level set f = delta, f the exact distance to I;
/// the mesh is remeshed around it. O is the set of simplices with a label other than 0: 1 on I, 2
/// on the rest of O. The labels are kept in the mesh, and its splits carry them to the pieces.
///
/// Terms. St(s): the simplices that contain s; Cl St(s): those and their faces; Lk(s): the
/// simplices of Cl St(s) without s. A vertex is on the level set if |f - delta| <= tau, beyond it if
/// f > delta + tau, inside it if f < delta - tau. The front: the boundary of O; a front vertex has
/// a tet off O at it or lies on the boundary of the domain, whose outside is forbidden. l: the
/// smallest target length, below which nothing is refined.
///
/// A round of run():
/// 1. grow(). A round starts from I until the pass from I is kept: the start cuts give the mesh
///    vertices on the far side of the level set, then swp_passes() grows O at every front vertex
///    off the level set. The pass is undone if it leaves a vertex off the level set or a fold; the
///    sizing is halved there and the next round tries again.
/// 2. Once it is kept, each later round grows at the front vertices that the remeshing left off the
///    level set (trials()), then cuts the front edges and triangles whose farthest point is past
///    max_tol (max_tol_cuts()). Each is a trial: the mesh and O are put back if it makes a fold or
///    leaves the front worse.
/// 3. exit_test() and refine_sizing(): the run ends when no tet is above stop_energy, no gap cut is
///    due at a vertex off the level set, and no place where the front is off can be refined further.
/// 4. remesh(): the engine's split, collapse, swap and smoothing passes under the rules on O.
///
/// The offset growth operation at a front vertex s:
/// - The pre-condition: no allowed simplex of St(s), smaller than l excepted, has a forbidden face.
///   Where it fails, a gap cut splits the edges between s and that face, and s waits (queue 2).
/// - The cuts: a root cut where an edge crosses the level set, a rise cut where an edge or a
///   triangle without a beyond vertex has a point farther than delta + max_tol. A dip cut (nearer
///   than delta - max_tol) is made by max_tol_cuts() only: beside an advancing front it folds it.
/// - The claim: every allowed tet at s without a beyond vertex joins O. If s is beyond, O gives up
///   the tets at s instead. Either is made in full, and only if O stays a manifold with the same
///   topology (pre_condition()).
///
/// Forbidden are the tracked features the config names and, unless O may touch itself, the
/// simplices of O that s does not reach. A front vertex off the level set, or a fold, is left out
/// of all tests where the level set cannot be reached: in a gap that O cannot fill without a change
/// of topology, or that holds a forbidden simplex (unreachable()).
class Growth3d
{
public:
    explicit Growth3d(TopoOffsetTetMesh& mesh);
    void run();

private:
    using Tuple = TetMesh::Tuple;
    using EdgeSplitMode = TopoOffsetTetMesh::EdgeSplitMode;
    using OpRules = TopoOffsetTetMesh::OpRules;
    using FoldTest = TopoOffsetTetMesh::FoldTest;
    using VertexAttributes = TopoOffsetTetMesh::VertexAttributes;
    using FeatureEdgeAttributes = TopoOffsetTetMesh::FeatureEdgeAttributes;

    /// An edge, a face and a tet by their sorted vertices.
    using E2 = std::array<size_t, 2>;
    using F3 = std::array<size_t, 3>;
    using T4 = std::array<size_t, 4>;

    /// What is kept of a vertex, read at the position p.
    struct VertexF
    {
        size_t id = 0; // new for every vertex and position; 0: not read
        bool in_d = false; // the position is the doubles pd
        Vector3d pd;
        Vector3r p;
        Rational f2; // f^2, exact
        grow_exact::Side side = grow_exact::Side::OnLevelSet;
        bool contact = false; // of I and on the forbidden set, where the tags allow it
    };
    /// Changed labels, over those of the mesh: O as an operation would leave it.
    struct LabelState
    {
        std::map<size_t, int> t;
        std::map<F3, int> f;
        std::map<E2, int> e;
        std::map<size_t, int> v;
    };
    struct PreConditionResult
    {
        bool holds = false;
        LabelState after;
    };
    /// The rise, dip and root cut of an edge from its first vertex, read when first asked, for the
    /// ends' ids `at`.
    using OptionalCut = std::optional<grow_exact::Cut>;
    struct EdgeCuts
    {
        std::array<size_t, 2> at{};
        std::array<std::optional<OptionalCut>, 3> cut;
    };
    /// The rule that applies to a triangle and to none of its edges, and its point.
    struct TriangleRule
    {
        std::array<size_t, 3> at{};
        CutRule rule = CutRule::None;
        Vector3r point;
    };
    /// Whether a rule applies to an edge or a triangle of a tet.
    struct CellCut
    {
        std::array<size_t, 4> at{};
        bool cut = false;
    };
    /// The simplices of St(s) that fail the pre-condition, and the edges their gap cut splits at
    /// the midpoint: (s, w) and `opposite`.
    struct GapCut
    {
        size_t n = 0;
        std::set<size_t> w;
        std::set<E2> opposite;
    };
    /// The mesh and O before the trial under way.
    struct MeshCopy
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
    /// The trial under way.
    struct Trial
    {
        bool on = false; // growth takes the trial's own vertices only
        long vertex = -1; // the front vertex it is for, -1 for a max_tol cut
        double vertex_off = 0; // |f - delta| there before
        double past = 0; // how far past max_tol the edge or triangle cut was
        bool takes_all = false; // it takes the other front vertices off the level set too
        std::set<size_t> took; // the front vertices off the level set it took
        std::set<size_t> zone; // the vertices of the tets at what is cut
        std::set<size_t> changed; // the vertices whose stars it may have changed
        std::vector<size_t> left_off; // the vertices it leaves off the level set
        size_t first_vertex = 0, first_cell = 0; // the ids from there on are its own
    };
    /// The front after the round's growth, for the log, and whether its sizing can still be refined.
    struct FrontCounts
    {
        size_t vertices = 0, off = 0, past = 0;
        bool refined = false;
    };
    using Queue = std::set<Key, QueueOrder>;

    /// The substructure order of a simplex (sub_order()).
    using SubFn = std::function<size_t(int, const std::array<size_t, 3>&)>;
    /// The answers of a substructure's orders and of whether a vertex lies on it, kept while the
    /// mesh does not change: the link condition asks each many times.
    struct SubKept
    {
        std::map<std::pair<int, std::array<size_t, 3>>, size_t> sub;
        std::map<size_t, bool> on;
    };
    struct Kept2 // O's answers and I's
    {
        SubKept o, i;
    };
    using FrontTri = std::array<Vector3d, 3>;

    // ---- Growth3d.cpp, the loop

    /// Adds the level set of the forbidden set W, at distance l from it, to f. W: the forbidden
    /// simplices of the allowed tets, the only place where O can meet it.
    void add_forbidden_level_set();
    /// O = I: label 1 on every labelled simplex.
    void label_input();
    /// Gives the faces of I that no envelope of the engine keeps near I one more label, whose
    /// envelope is around them.
    void add_input_envelope();
    /// Throws where the rules are not stated: a vertex of I_{<k} on the boundary of the domain.
    void check_input();
    /// Starts the sizing field at every vertex at the scalar with which its longest edge is just
    /// not split, so the remeshing refines only where the front asks for it.
    void init_sizing();
    /// The round's growth.
    void grow();
    Key key(size_t v);
    /// Keeps s and Lk(s) for after_operation().
    void note_star(size_t s);
    /// After an operation at s that changed the mesh or O (`relabelled`): queues the front vertices
    /// of the stars around it.
    void after_operation(size_t s, bool relabelled);
    /// Whether growth takes the front vertex s: only if it is off the level set or a front simplex
    /// at it is past max_tol, and only a vertex of the trial's while one is under way.
    bool may_take(size_t s);
    /// The operations at the vertices of queue 1; those that fail the pre-condition go to queue 2.
    void drain_q1();
    /// Both queues until they are empty: a vertex of queue 2, after its gap cut, only while queue 1
    /// is empty, so a gap is cut only where no front vertex can claim.
    void swp_passes();
    /// The pass from I, undone if it leaves a vertex off the level set or a fold.
    void first_pass();
    /// The tet that holds x, by its smallest barycentric coordinate.
    T4 tet_at(const Vector3d& x);

    /// The mesh's connectivity, private to TetMesh.
    SlotPool<TetMesh::VertexConnectivity>& vertex_connectivity();
    SlotPool<TetMesh::TetrahedronConnectivity>& cell_connectivity();
    /// Copies a tet or a vertex with its attributes to the kept mesh, or back.
    void copy_cell(size_t t, bool back);
    void copy_vertex(size_t v, bool back);
    /// Keeps the whole mesh, its front vertices off the level set and its folds.
    void copy_all();
    /// Starts a trial at the tets ts, `past` max_tol.
    void trial_begin(const std::vector<size_t>& ts, double past);
    /// Whether the trial is kept: it leaves no other vertex off the level set, one at a vertex
    /// accepting some at least tau nearer; it takes that vertex to the level set; it makes no fold;
    /// and it makes no front simplex as far past max_tol as the one cut, or edge shorter than l.
    bool trial_ok();
    /// Whether the edge or triangle x was a simplex of the front before the trial.
    template <size_t N>
    bool was_on_front(const std::array<size_t, N>& x);
    /// The tets at the vertices vs, now and before the trial.
    std::set<size_t> trial_tets(const std::set<size_t>& vs);
    /// Ends the trial: by trial_ok(), kept in any case, or undone in any case. Whether it is kept.
    enum class TrialEnd { Test, Keep, Undo };
    bool trial_end(TrialEnd how = TrialEnd::Test);
    /// One try to grow at v, off the level set; `all`: the other such vertices may be taken too.
    bool try_vertex(size_t v, bool all);
    void trials();
    /// Whether the cut or trial at the vertices x was undone, and no tet around them has changed.
    bool was_undone(const std::vector<size_t>& x);
    std::vector<size_t> cells_around(const std::vector<size_t>& x);
    /// How far past max_tol the farthest point of a front simplex is, 0 if no rule cuts it. It
    /// orders the cuts; whether a rule applies is decided exactly.
    double past_on_edge(const E2& e);
    double past_on_triangle(const F3& f);
    /// Cuts the edge or triangle x past max_tol, as a trial.
    bool max_tol_cut(const std::vector<size_t>& x);
    /// One pass over the front simplices past max_tol, the farthest first; whether a cut was kept.
    bool max_tol_sweep();
    /// Sweeps while they lower the number of front simplices past max_tol.
    void max_tol_cuts();

    /// A tet not in O with no beyond vertex.
    bool open_cell(size_t t);
    /// Whether tet t, not in O, is forbidden or has a forbidden face.
    bool forbidden_in_gap(size_t t);
    /// The open tets joined to t0 through simplices not in O: 0 if O can claim them all without a
    /// change of topology, 1 if not, 2 if one of them is forbidden_in_gap().
    char gap_kind(size_t t0);
    /// Whether the front vertex v cannot reach the level set: it is at a gap of kind 1 or 2, and no
    /// edge there has a point beyond the level set.
    bool unreachable(size_t v);
    /// Whether no tet is above stop_energy and no gap cut is due at a vertex off the level set.
    bool exit_test();
    /// Halves the sizing at the front simplices past max_tol and the front vertices off the level
    /// set, down to l, or, after a pass from I was undone, at the vertices it left.
    FrontCounts refine_sizing();
    /// Grades the sizing outward from the vertices `from`.
    void grade_sizing(const std::set<size_t>& from);

    /// Gives the tets of O that are not in I the output tags.
    void tag_output();
    /// The debug frame: every simplex with its label, permission and feature.
    void write_frame(const std::string& path);
    /// Per tracked feature its numbers of vertices, edges, faces and tets.
    std::vector<std::array<size_t, 4>> feature_counts();

    // ---- GrowthScaffold3d.cpp, the framework

    size_t eid_of(size_t a, size_t b);
    size_t fid_of(const F3& f);
    size_t tid_of(const T4& t);
    T4 sorted_tet(size_t tid);
    static std::array<F3, 4> faces_of(const T4& t);
    static std::array<E2, 6> edges_of_tet(const T4& t);
    static std::array<E2, 3> edges_of_face(const F3& f);
    /// A copy: the splits change the mesh's own.
    std::vector<size_t> tids_at(size_t v);
    std::vector<size_t> tids_at_edge(size_t a, size_t b);
    std::vector<size_t> tids_at_face(const F3& f);
    std::vector<F3> faces_at_edge(size_t a, size_t b);
    std::vector<F3> faces_at(size_t v);
    std::vector<size_t> link(size_t v);
    std::vector<size_t> all_vids();
    std::vector<E2> all_edges();
    std::vector<F3> all_faces();
    std::vector<size_t> all_tids();
    bool is_live(size_t v);

    int label_t(size_t t);
    int label_f(const F3& f);
    int label_e(const E2& e);
    int label_v(size_t v);
    int label_t(size_t t, const LabelState& s);
    int label_f(const F3& f, const LabelState& s);
    int label_e(const E2& e, const LabelState& s);
    int label_v(size_t v, const LabelState& s);
    void write_labels(const LabelState& s);
    bool inO_t(size_t t);
    bool inO_f(const F3& f);
    bool inO_e(size_t a, size_t b);
    bool inO_v(size_t v);
    bool on_front(size_t v);
    /// Whether f is a face of exactly one tet of O.
    bool front_face(const F3& f);
    std::vector<F3> front_faces_at(size_t v);
    /// The front's faces and their edges.
    void front_simplices(std::set<E2>& es, std::set<F3>& fs);
    /// The fold edges among es, read as TopoOffsetTetMesh::count_folds() reads the whole front.
    std::set<E2> folds_among(const std::vector<E2>& es);
    /// The edges of the front faces at the vertices vs, sorted.
    std::vector<E2> front_edges_at(const std::vector<size_t>& vs);
    /// The fold edges among es where the level set can be reached.
    std::set<E2> reachable_folds(const std::vector<E2>& es);

    /// The permission of a simplex: that of its tracked feature.
    bool allowed(int feature);
    bool allowed_t(size_t t);
    bool allowed_f(const F3& f);
    bool allowed_e(const E2& e);
    bool allowed_v(size_t v);
    bool has_forbidden_face(size_t t);
    /// Whether tet t is claimed (label 2) and has a forbidden face; the remeshing makes none.
    bool claimed_forbidden(size_t t);

    /// I_{<k}: whether the simplex is an edge or a triangle of I in no tet of I, or a face of one.
    bool low_f(const F3& f);
    bool low_e(const E2& e);
    bool low_v(size_t v);
    /// The manifold rule at v: O's link there is a disk, a sphere or empty; not asked in I_{<k}.
    bool links_ok(size_t v, const LabelState& s);
    /// Whether the numbered simplices and the tets have homology 0 over Z2, relative to their faces
    /// that are not numbered.
    bool acyclic(
        const std::map<size_t, size_t>& nv,
        const std::map<E2, size_t>& ne,
        const std::map<F3, size_t>& nf,
        const std::vector<size_t>& tets);
    /// Whether the faces of the tets T that are in O in the state s form a contractible set.
    bool meeting_set_ok(const std::vector<size_t>& T, const LabelState& s);
    LabelState state_after_claim(const std::vector<size_t>& T);
    LabelState state_after_give_up(const std::vector<size_t>& T);
    /// Whether O may claim or give up the tets T: O stays a manifold and, unless it may touch
    /// itself, T meets the rest of O in a contractible set. With the state after it.
    PreConditionResult pre_condition(const std::vector<size_t>& T, bool claim);

    // ---- GrowthOperation3d.cpp, the cut rules and the offset growth operation

    const Vector3d& P(size_t v);
    /// f in doubles, for the log, the frames and the order of the cuts.
    double dist(size_t v);
    double dist_at(const Vector3d& x);
    /// I at the start: the simplices of label 1 at their exact positions.
    grow_exact::InputComplex input_complex();
    const VertexF& vf(size_t v);
    bool beyond(size_t v);
    /// A vertex of I nearer than l to the forbidden set: beyond, but it stays, as O holds I.
    bool fixed_input_vertex(size_t v);
    /// A front vertex that is off the level set and not fixed.
    bool off_level_set(size_t v);

    /// Splits edge e at e[0] + t (e[1] - e[0]), rounded unless that inverts a tet; the new vertex.
    size_t split_edge(const E2& e, const Rational& t);
    /// Splits face f at the point x, rounded unless that inverts a tet; the new vertex.
    size_t split_face(const F3& f, const Vector3r& x);
    const OptionalCut& rise_or_dip(const E2& e, bool rise);
    /// The root cut of an edge from a contact to a beyond vertex.
    const OptionalCut& root_cut_at_contact(const E2& e);
    /// The rule that applies to edge e.
    CutRule edge_rule(const E2& e);
    /// The rise or dip rule, if it applies to triangle f and to none of its edges.
    const TriangleRule& triangle_rule(const F3& f);
    TriangleRule read_triangle_rule(const F3& f);
    bool cut_at_cell(size_t t);
    /// The largest f - delta on edge e, up to tau / 10, and where.
    std::pair<double, double> farthest_point(const E2& e);
    size_t cut_edge(const E2& e);
    size_t cut_triangle(const F3& f);
    /// Cuts the edges and triangles of the tets at s by the root and rise rules, until none
    /// applies; whether it cut any.
    bool cut_star(size_t s);

    /// The start cuts, before a pass from I: an edge with a point beyond the level set and no beyond
    /// vertex is cut there, or claims go through between two sheets of the front;
    void start_cut();
    /// an edge with both ends beyond, one for the forbidden set, and a point inside is cut there, or
    /// the front has no vertex to grow to;
    void start_cut_beside_forbidden();
    /// a triangle through which the level sets of I and of the forbidden set cross is split at the
    /// crossing, as the front ends there.
    void cut_level_set_crossings();

    /// Whether the simplex is in O and s does not reach it, where O may not touch itself.
    bool touched_v(size_t s, size_t v);
    bool touched_e(size_t s, const E2& e);
    bool touched_f(size_t s, const F3& f);
    /// Whether tet t at s is allowed with all its faces.
    bool claimable(size_t s, size_t t);
    /// Whether the permission of a simplex with the vertices x counts: with a forbidden set, only
    /// for one of an allowed tet with no beyond vertex, as any other is never claimed.
    template <size_t N>
    bool counts(const std::array<size_t, N>& x);
    /// Whether tet t is at least l large, by the diameter of its inscribed ball, exactly.
    bool large(size_t t);
    /// The gap cut due at s: n = 0 if the pre-condition holds there.
    GapCut gap_cut_due(size_t s);
    /// Makes it; whether one was due.
    bool gap_cut(size_t s);
    /// The operation at s, where the pre-condition holds; whether it changed a label.
    bool operate(size_t s);
    /// Whether the tets at the vertices made since the last check are positively oriented.
    bool positively_oriented();

    // ---- GrowthRemesh3d.cpp, what the engine's remeshing passes need of us

    /// The substructure of O, or of I (of_i): its faces in at most one of its tets and its edges in
    /// none of its faces.
    bool in_c(bool of_i, int label);
    bool sub_face(bool of_i, const F3& f);
    bool sub_edge1(bool of_i, size_t a, size_t b);
    /// The substructure order that the engine's link condition reads (0 off it, 1 on a surface, 2 on
    /// a curve, 3 a point), as TetMesh::get_order_of_edge() and
    /// TetOptimizerMesh::substructure_order_of_vertex() give it for the tracked features.
    size_t sub_order_e(bool of_i, size_t a, size_t b);
    size_t sub_order_v(bool of_i, size_t v);
    size_t sub_order(bool of_i, int dim, const std::array<size_t, 3>& x);
    void sub_install(const SubFn& sub, SubKept& kept);
    void sub_clear();
    /// Drops the answers that the collapse of a into b, which removed the tets `removed`, changed.
    void kept_drop(Kept2& k, const std::vector<T4>& removed, size_t a, size_t b);
    /// The engine's link condition on the substructure given by sub.
    bool link_ok_with(size_t a, size_t b, const SubFn& sub, SubKept& kept);
    void set_remesh_hooks();
    /// Drops the features kept of the faces of the tets ts.
    void memo_forget(const std::vector<T4>& ts);
    /// The edges of the front faces of the tets ts.
    std::vector<E2> edges_of_cells(const std::vector<T4>& ts);
    void remesh_begin();
    void remesh_end();
    /// The stored AMIPS that the engine's passes read, from the mesh as it is.
    void refresh_quality();
    void split_long_edges();
    /// The rules for a collapse of a into b on O, and on I (of_i): on the vertex removed, and the
    /// link condition.
    bool rules_sub(bool of_i, size_t a, size_t b);
    bool rules_link(bool of_i, size_t a, size_t b, Kept2& kept);
    /// The points of the front face f, with x at px.
    FrontTri front_tri(const F3& f, size_t x, const Vector3d& px);
    std::vector<FrontTri> front_at(size_t v, const Vector3d& p);
    std::unique_ptr<Envelope> front_envelope(const std::vector<FrontTri>& g, double eps);
    bool in_envelope(const Envelope* env, const std::vector<FrontTri>& g);
    /// Whether the front faces `made` lie within l of the front when the remeshing began and of
    /// those at the vertex just before.
    bool front_within(const std::vector<FrontTri>& made, const std::vector<FrontTri>& before);
    /// Whether the front vertex a may collapse into b: along a front face, within the envelopes.
    bool front_collapse_ok(size_t a, size_t b);
    void collapse_short_edges();
    /// An edge on no tracked feature and off the domain's box.
    bool edge_free(size_t a, size_t b);
    void swap_edges();
    void smooth_vertices();
    void remesh();

    // ---- the mesh, a friend, and the constants

    TopoOffsetTetMesh& m_mesh;
    const double m_delta; // the offset distance
    const double m_tau; // the tolerance on f at a vertex
    const double m_l; // the smallest target length
    const Rational m_l_exact;
    const grow_exact::CutParams m_cp; // delta, tau, max_tol and tau', exact
    const std::set<int64_t> m_out_ids; // the output tags

    // ---- f

    /// The exact distance to I, in doubles.
    const std::shared_ptr<const ExactBandIntegral>& m_exact_distance;
    /// I at the start, with the forbidden set's level set once that is added: f, exact.
    grow_exact::InputComplex m_I0;
    /// dist()'s answers, by vertex: the position and f there.
    std::vector<std::array<double, 4>> m_dist_memo;
    /// vf()'s; a deque, so that growing it keeps the references given.
    std::deque<VertexF> m_vf_memo;
    size_t m_vf_ids = 0;

    // ---- the permission

    bool m_self_touch = false; // O may touch itself
    std::set<std::string> m_forbid_names; // the forbidden features
    TrackedFeatures m_tfs; // the features met so far
    std::vector<char> m_forbidden; // per feature

    // ---- the rounds

    int m_round = 0;
    /// A tet is inverted in its exact positions: the run stops.
    bool m_stopped = false;
    size_t m_oriented_from = 0; // positively_oriented() reads the vertices from here on
    double m_stall_worst = 0.; // the worst AMIPS of the exit test before
    int m_stall_cooldown = 0; // the rounds the stall refinement still waits

    // ---- the pass from I

    bool m_redo_first = true; // the next round starts from I
    size_t m_redo_n = 0; // the passes undone
    /// Where the pass just undone failed: the vertices left, and those of the tets at its folds.
    std::vector<size_t> m_redo_vs;
    bool m_from_input = false; // the pass is under way

    // ---- the operations

    Queue m_queue1; // the front vertices to take
    Queue m_queue2; // those that failed the pre-condition
    size_t m_q1_pops = 0; // taken from queue 1 in the round
    std::vector<size_t> m_star; // note_star()'s s and Lk(s), and the vertex capacity then
    size_t m_star_vcap = 0;
    /// The cut rules' answers, by sorted vertices and by tet, for the vertex ids kept with them.
    std::unordered_map<E2, EdgeCuts, SimplexHash> m_edge_cut_memo;
    std::unordered_map<F3, TriangleRule, SimplexHash> m_triangle_rule_memo;
    std::vector<CellCut> m_cell_cut_memo;
    /// farthest_point()'s and past_on_edge()'s answers of the round.
    std::map<E2, std::pair<double, double>> m_farthest_memo;
    std::map<E2, double> m_past_on_edge_memo;

    // ---- the trials

    Trial m_trial;
    MeshCopy m_before; // the mesh and O before the trial
    std::unordered_set<size_t> m_off_before; // the front vertices off the level set then
    std::set<E2> m_folds_before; // the fold edges then
    /// Per cut or trial undone, by its vertices: the tets around them then.
    std::map<std::vector<size_t>, std::vector<size_t>> m_undone_cuts;
    std::unordered_map<size_t, char> m_gap_memo; // gap_kind(), until the mesh or O changes

    // ---- the remeshing

    int m_fd_phase = 0; // the pass under way: 1 collapse, 2 swap, 3 move, 0 split
    bool m_swapping = false;
    SubFn m_o_sub, m_i_sub; // sub_order() of O and of I
    /// The collapse m_hook_a into m_hook_b that the vertex hook let through (m_hook_pending), and
    /// the kept answers of the collapse pass, null outside it.
    Kept2* m_hook_kept = nullptr;
    bool m_hook_pending = false;
    size_t m_hook_a = 0, m_hook_b = 0;
    /// The tets the operation removes and makes; of a collapse, the images of those at a.
    std::vector<T4> m_removed_cells, m_made_cells, m_collapse_images;
    std::set<E2> m_folds_now; // the fold edges; the remeshing makes none
    std::unique_ptr<Envelope> m_front_F; // around the front when the remeshing began
};

} // namespace wmtk::components::topological_offset
