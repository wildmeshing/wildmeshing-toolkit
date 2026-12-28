// The 3D twin is Growth3d.hpp, whose class comment describes the method.
#pragma once

#include "GrowthShared.hpp"
#include "TOpsGrowExact.hpp"
#include "TopoOffsetTriMesh.h"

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

/// The growth loop of the topological offset on a triangle mesh (EXPERIMENTAL_t_ops_grow): the
/// claimed region O grows from the input I to the level set f = delta, f the exact distance to I, and
/// the mesh is remeshed around it. The method and the terms are Growth3d's, one dimension down:
/// - a cell is a triangle, and the front is made of edges; only edges are cut;
/// - a fold is at a vertex of the front, between its two front edges;
/// - the link of a vertex is a circle, so O's link there is an arc, the circle or empty; a set of
///   simplices off O is a graph or a surface, and Euler's formula decides what takes homology in 3D;
/// - points are lifted to the plane z = 0 where the exact tests read them.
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

    /// An edge and a triangle by their sorted vertices.
    using E2 = std::array<size_t, 2>;
    using F3 = std::array<size_t, 3>;

    /// What is kept of a vertex, read at the position p.
    struct VertexF
    {
        size_t id = 0; // new for every vertex and position; 0: not read
        bool in_d = false; // the position is the doubles pd
        Vector2d pd;
        Vector3r p;
        Rational f2; // f^2, exact
        grow_exact::Side side = grow_exact::Side::OnLevelSet;
        bool contact = false; // of I and on the forbidden set, where the tags allow it
    };
    /// Changed labels, over those of the mesh: O as an operation would leave it.
    struct LabelState
    {
        std::map<size_t, int> f;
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
    /// Whether a rule applies to an edge of a triangle.
    struct CellCut
    {
        std::array<size_t, 3> at{};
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
        std::vector<TriMesh::VertexConnectivity> v;
        std::vector<TriMesh::TriangleConnectivity> f;
        std::decay_t<decltype(TopoOffsetTriMesh::m_vertex_attribute.m_attributes)> va;
        std::decay_t<decltype(TopoOffsetTriMesh::m_vertex_extra.m_attributes)> vx;
        std::decay_t<decltype(TopoOffsetTriMesh::m_edge_attribute.m_attributes)> ea;
        std::decay_t<decltype(TopoOffsetTriMesh::m_edge_extra.m_attributes)> ex;
        std::decay_t<decltype(TopoOffsetTriMesh::m_face_attribute.m_attributes)> fa;
        std::decay_t<decltype(TopoOffsetTriMesh::m_face_extra.m_attributes)> fx;
    };
    /// The trial under way.
    struct Trial
    {
        bool on = false; // growth takes the trial's own vertices only
        long vertex = -1; // the front vertex it is for, -1 for a max_tol cut
        double vertex_off = 0; // |f - delta| there before
        double past = 0; // how far past max_tol the edge cut was
        bool takes_all = false; // it takes the other front vertices off the level set too
        std::set<size_t> took; // the front vertices off the level set it took
        std::set<size_t> zone; // the vertices of the triangles at what is cut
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

    using FrontSeg = std::array<Vector2d, 2>;

    // ---- Growth2d.cpp, the loop

    /// Adds the level set of the forbidden set W, at distance l from it, to f. W: the forbidden
    /// simplices of the allowed triangles, the only place where O can meet it.
    void add_forbidden_level_set();
    /// O = I: label 1 on every labelled simplex.
    void label_input();
    /// Gives the edges of I that no envelope of the engine keeps near I one more label, whose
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
    /// The triangle that holds x, by its smallest barycentric coordinate, and x's coordinates there.
    std::pair<F3, Vector3d> triangle_at(const Vector2d& x);

    /// The mesh's connectivity, private to TriMesh.
    SlotPool<TriMesh::VertexConnectivity>& vertex_connectivity();
    SlotPool<TriMesh::TriangleConnectivity>& cell_connectivity();
    /// Copies a triangle or a vertex with its attributes to the kept mesh, or back.
    void copy_cell(size_t f, bool back);
    void copy_vertex(size_t v, bool back);
    /// Keeps the whole mesh, its front vertices off the level set and its folds.
    void copy_all();
    /// Starts a trial at the triangles fs, `past` max_tol.
    void trial_begin(const std::vector<size_t>& fs, double past);
    /// Whether the trial is kept: it leaves no other vertex off the level set, one at a vertex
    /// accepting some at least tau nearer; it takes that vertex to the level set; it makes no fold;
    /// and it makes no front edge as far past max_tol as the one cut, or shorter than l.
    bool trial_ok();
    /// Whether e was a front edge before the trial.
    bool was_on_front(const E2& e);
    /// The triangles at the vertices vs, now and before the trial.
    std::set<size_t> trial_triangles(const std::set<size_t>& vs);
    /// Ends the trial: by trial_ok(), kept in any case, or undone in any case. Whether it is kept.
    enum class TrialEnd { Test, Keep, Undo };
    bool trial_end(TrialEnd how = TrialEnd::Test);
    /// One try to grow at v, off the level set; `all`: the other such vertices may be taken too.
    bool try_vertex(size_t v, bool all);
    void trials();
    /// Whether the cut or trial at the vertices x was undone, and no triangle around them has changed.
    bool was_undone(const std::vector<size_t>& x);
    std::vector<size_t> cells_around(const std::vector<size_t>& x);
    /// How far past max_tol the farthest point of a front edge is, 0 if no rule cuts it. It orders the
    /// cuts; whether a rule applies is decided exactly.
    double past_on_edge(const E2& e);
    /// Cuts edge e, past max_tol, as a trial.
    bool max_tol_cut(const E2& e);
    /// One pass over the front edges past max_tol, the farthest first; whether a cut was kept.
    bool max_tol_sweep();
    /// Sweeps while they lower the number of front edges past max_tol.
    void max_tol_cuts();

    /// A triangle not in O with no beyond vertex.
    bool open_cell(size_t f);
    /// Whether triangle f, not in O, is forbidden or has a forbidden face.
    bool forbidden_in_gap(size_t f);
    /// The component of O at its vertex v, by one of its vertices.
    size_t component(size_t v);
    /// The open triangles joined to f0 through simplices not in O: 0 if O can claim them all without
    /// a change of topology, 1 if not, 2 if one of them is forbidden_in_gap().
    char gap_kind(size_t f0);
    /// Whether the front vertex v cannot reach the level set: it is at a gap of kind 1 or 2, and no
    /// edge there has a point beyond the level set.
    bool unreachable(size_t v);
    /// Whether no triangle is above stop_energy and no gap cut is due at a vertex off the level set.
    bool exit_test();
    /// Halves the sizing at the front edges past max_tol and the front vertices off the level
    /// set, down to l, or, after a pass from I was undone, at the vertices it left.
    FrontCounts refine_sizing();
    /// Grades the sizing outward from the vertices `from`.
    void grade_sizing(const std::set<size_t>& from);

    /// Gives the triangles of O that are not in I the output tags.
    void tag_output();
    /// The debug frame: every simplex with its label, permission and feature.
    void write_frame(const std::string& path);
    /// Per tracked feature its numbers of vertices, edges and triangles.
    std::vector<std::array<size_t, 4>> feature_counts();

    // ---- GrowthScaffold2d.cpp, the framework

    size_t eid_of(const E2& e);
    F3 sorted_tri(size_t f);
    static std::array<E2, 3> edges_of(const F3& f);
    std::vector<size_t> fids_at(size_t v);
    std::vector<size_t> fids_at(const E2& e);
    std::vector<size_t> link(size_t v);
    std::vector<size_t> all_vids();
    std::vector<E2> all_edges();
    std::vector<size_t> all_fids();
    bool is_live(size_t v);

    int label_f(size_t f);
    int label_e(const E2& e);
    int label_v(size_t v);
    int label_f(size_t f, const LabelState& s);
    int label_e(const E2& e, const LabelState& s);
    int label_v(size_t v, const LabelState& s);
    void write_labels(const LabelState& s);
    bool inO_f(size_t f);
    bool inO_e(const E2& e);
    bool inO_v(size_t v);
    bool on_front(size_t v);
    /// Whether e is an edge of exactly one triangle of O.
    bool front_edge(const E2& e);
    std::vector<E2> front_edges();
    /// The front edges at the vertices vs, sorted.
    std::vector<E2> front_edges_at(const std::vector<size_t>& vs);
    /// The fold vertices among vs, read as TopoOffsetTriMesh::count_folds() reads the whole front.
    std::set<size_t> folds_among(const std::vector<size_t>& vs);
    /// The fold vertices among vs where the level set can be reached.
    std::set<size_t> reachable_folds(const std::vector<size_t>& vs);

    /// The permission of a simplex: that of its tracked feature.
    bool allowed(int feature);
    bool allowed_f(size_t f);
    bool allowed_e(const E2& e);
    bool allowed_v(size_t v);
    bool has_forbidden_face(size_t f);
    /// Whether triangle f is claimed (label 2) and has a forbidden face; the remeshing makes none.
    bool claimed_forbidden(size_t f);

    /// I_{<k}: whether the simplex is an edge of I in no triangle of I, or an end of one.
    bool low_e(const E2& e);
    bool low_v(size_t v);
    /// The manifold rule at v: O's link there is an arc, a circle or empty; not asked in I_{<k}.
    bool links_ok(size_t v, const LabelState& s);
    /// Whether the faces of the triangles T that are in O in the state s form a contractible set.
    bool meeting_set_ok(const std::vector<size_t>& T, const LabelState& s);
    LabelState state_after_claim(const std::vector<size_t>& T);
    LabelState state_after_give_up(const std::vector<size_t>& T);
    /// Whether O may claim or give up the triangles T: O stays a manifold and, unless it may touch
    /// itself, T meets the rest of O in a contractible set. With the state after it.
    PreConditionResult pre_condition(const std::vector<size_t>& T, bool claim);

    // ---- GrowthOperation2d.cpp, the cut rules and the offset growth operation

    const Vector2d& P(size_t v);
    /// f in doubles, for the log, the frames and the order of the cuts.
    double dist(size_t v);
    double dist_at(const Vector2d& x);
    /// I at the start: the simplices of label 1 at their exact positions.
    grow_exact::InputComplex input_complex();
    const VertexF& vf(size_t v);
    bool beyond(size_t v);
    /// A vertex of I nearer than l to the forbidden set: beyond, but it stays, as O holds I.
    bool fixed_input_vertex(size_t v);
    /// A front vertex that is off the level set and not fixed.
    bool off_level_set(size_t v);

    /// Splits edge e at e[0] + t (e[1] - e[0]), rounded unless that inverts a triangle; the new
    /// vertex.
    size_t split_edge(const E2& e, const Rational& t);
    const OptionalCut& rise_or_dip(const E2& e, bool rise);
    /// The root cut of an edge from a contact to a beyond vertex.
    const OptionalCut& root_cut_at_contact(const E2& e);
    /// The rule that applies to edge e.
    CutRule edge_rule(const E2& e);
    bool cut_at_cell(size_t f);
    /// The largest f - delta on edge e, up to tau / 10, and where.
    std::pair<double, double> farthest_point(const E2& e);
    size_t cut_edge(const E2& e);
    /// Cuts the edges of the triangles at s by the root and rise rules, until none applies; whether
    /// it cut any.
    bool cut_star(size_t s);

    /// The start cuts, before a pass from I: an edge with a point beyond the level set and no beyond
    /// vertex is cut there, or claims go through between two sheets of the front;
    void start_cut();
    /// an edge with both ends beyond, one for the forbidden set, and a point inside is cut there, or
    /// the front has no vertex to grow to;
    void start_cut_beside_forbidden();
    /// a triangle through which the level sets of I and of the forbidden set cross gets a vertex at
    /// the crossing, as the front ends there.
    void cut_level_set_crossings();

    /// Whether the simplex is in O and s does not reach it, where O may not touch itself.
    bool touched_v(size_t s, size_t v);
    bool touched_e(size_t s, const E2& e);
    /// Whether triangle f at s is allowed with all its faces.
    bool claimable(size_t s, size_t f);
    /// Whether the permission of a simplex with the vertices x counts: with a forbidden set, only
    /// for one of an allowed triangle with no beyond vertex, as any other is never claimed.
    template <size_t N>
    bool counts(const std::array<size_t, N>& x);
    /// Whether triangle f is at least l large, by the diameter of its inscribed circle, exactly.
    bool large(size_t f);
    /// The gap cut due at s: n = 0 if the pre-condition holds there.
    GapCut gap_cut_due(size_t s);
    /// Makes it; whether one was due.
    bool gap_cut(size_t s);
    /// The operation at s, where the pre-condition holds; whether it changed a label.
    bool operate(size_t s);
    /// Whether the triangles at the vertices made since the last check are positively oriented.
    bool positively_oriented();

    // ---- GrowthRemesh2d.cpp, what the engine's remeshing passes need of us

    /// The substructure of O, or of I (of_i): its edges in at most one of its triangles.
    bool in_c(bool of_i, int label);
    bool sub_edge(bool of_i, size_t a, size_t b);
    /// The engine's link condition on the substructure given by in_sub.
    template <class InSub>
    bool sub_link_ok(size_t u, size_t v, const InSub& in_sub);
    int merge_label(int x, int y);
    void set_remesh_hooks();
    /// Drops the features kept of the faces of the triangles ts.
    void memo_forget(const std::vector<F3>& ts);
    void remesh_begin();
    void remesh_end();
    /// The stored AMIPS that the engine's passes read, from the mesh as it is.
    void refresh_quality();
    void split_long_edges();
    /// The rules for a collapse of a into b on O, and on I (of_i): on the vertex removed, and the
    /// link condition.
    bool rules_sub(bool of_i, size_t a, size_t b);
    bool rules_link(bool of_i, size_t a, size_t b);
    /// The front edges at v, with v at p.
    std::vector<FrontSeg> front_at(size_t v, const Vector2d& p);
    std::unique_ptr<Envelope> front_envelope(const std::vector<FrontSeg>& g, double eps);
    bool in_envelope(const Envelope* env, const std::vector<FrontSeg>& g);
    /// Whether the front edges `made` lie within l of the front when the remeshing began and of those
    /// at the vertex just before.
    bool front_within(const std::vector<FrontSeg>& made, const std::vector<FrontSeg>& before);
    /// Whether the front vertex a may collapse into b: along a front edge, within the envelopes.
    bool front_collapse_ok(size_t a, size_t b);
    /// Sets m_label_fixup to the labels that a collapse of a into b leaves.
    void collapse_fixup(size_t a, size_t b);
    void collapse_short_edges();
    void swap_edges();
    void smooth_vertices();
    void remesh();

    // ---- the mesh, a friend, and the constants

    TopoOffsetTriMesh& m_mesh;
    const double m_delta; // the offset distance
    const double m_tau; // the tolerance on f at a vertex
    const double m_l; // the smallest target length
    const Rational m_l_exact;
    const grow_exact::CutParams m_cp; // delta, tau, max_tol and tau', exact
    const std::set<int64_t> m_out_ids; // the output tags

    // ---- f

    /// The exact distance to I, in doubles.
    const std::shared_ptr<const ExactBandIntegral2D>& m_exact_distance;
    /// I at the start, with the forbidden set's level set once that is added: f, exact.
    grow_exact::InputComplex m_I0;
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
    /// A triangle is inverted in its exact positions: the run stops.
    bool m_stopped = false;
    size_t m_oriented_from = 0; // positively_oriented() reads the vertices from here on
    double m_stall_worst = 0.; // the worst AMIPS of the exit test before
    int m_stall_cooldown = 0; // the rounds the stall refinement still waits

    // ---- the pass from I

    bool m_redo_first = true; // the next round starts from I
    size_t m_redo_n = 0; // the passes undone
    /// Where the pass just undone failed: the vertices left, and those of the triangles at its folds.
    std::vector<size_t> m_redo_vs;
    bool m_from_input = false; // the pass is under way

    // ---- the operations

    Queue m_queue1; // the front vertices to take
    Queue m_queue2; // those that failed the pre-condition
    size_t m_q1_pops = 0; // taken from queue 1 in the round
    std::vector<size_t> m_star; // note_star()'s s and Lk(s), and the vertex capacity then
    size_t m_star_vcap = 0;
    /// The cut rules' answers, by sorted vertices and by triangle, for the vertex ids kept with them.
    std::unordered_map<E2, EdgeCuts, SimplexHash> m_edge_cut_memo;
    std::vector<CellCut> m_cell_cut_memo;
    /// farthest_point()'s and past_on_edge()'s answers of the round.
    std::map<E2, std::pair<double, double>> m_farthest_memo;
    std::map<E2, double> m_past_on_edge_memo;

    // ---- the trials

    Trial m_trial;
    MeshCopy m_before; // the mesh and O before the trial
    std::unordered_set<size_t> m_off_before; // the front vertices off the level set then
    std::set<size_t> m_folds_before; // the fold vertices then
    /// Per cut or trial undone, by its vertices: the triangles around them then.
    std::map<std::vector<size_t>, std::vector<size_t>> m_undone_cuts;
    std::unordered_map<size_t, char> m_gap_memo; // gap_kind(), until the mesh or O changes
    std::unordered_map<size_t, size_t> m_component_memo; // component(), of the round

    // ---- the remeshing

    bool m_collapsing = false, m_swapping = false, m_smoothing = false; // the pass under way
    /// The labels that the operation under way leaves and the engine's hooks do not carry; the check
    /// after it writes them.
    std::function<void()> m_label_fixup;
    /// Of a collapse of a into b: b and its label, the edges (b, y) by y, and the vertices of
    /// Lk(a, b), which keep theirs.
    size_t m_fx_b = 0;
    int m_fx_label_b = 0;
    std::map<size_t, EdgeExtra2d> m_fx_ex;
    std::vector<std::pair<size_t, int>> m_fx_opp;
    /// Of a swap: the four edges around it, which keep theirs, and the edge it makes, with its label.
    std::vector<std::pair<E2, EdgeExtra2d>> m_fx_rim;
    E2 m_fx_cd{};
    EdgeExtra2d m_fx_made;
    /// The triangles a collapse removes and the images of those at a (m_c_pending: one is under
    /// way).
    std::vector<F3> m_removed_cells, m_collapse_images;
    bool m_c_pending = false;
    std::set<size_t> m_folds_now; // the fold vertices; the remeshing makes none
    std::unique_ptr<Envelope> m_front_F; // around the front when the remeshing began
};

} // namespace wmtk::components::topological_offset
