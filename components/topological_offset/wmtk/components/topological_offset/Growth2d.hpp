// The 3D twin is Growth3d.hpp, whose class comment describes the method.
#pragma once

#include "GrowthExact.hpp"
#include "GrowthShared.hpp"
#include "TopoOffsetTriMesh.h"

#include <array>
#include <deque>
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
/// claimed region O grows from the input I to the level set f = delta, f the distance to I, and
/// the mesh is remeshed around it. The method and the terms are Growth3d's, one dimension down:
/// - a cell is a triangle, and the front is made of edges; only edges are cut;
/// - a fold is at a vertex of the front, between its two front edges;
/// - the link of a vertex is a circle, so O's link there is an arc, the circle or empty; a set of
///   simplices off O is a graph or a surface, and Euler's formula decides what takes homology in
///   3D;
/// - no edge waits for another one, as the front has no triangles (max_tol_sweep());
/// - points are lifted to the plane z = 0 where the exact tests read them.
class Growth2d
{
public:
    explicit Growth2d(TopoOffsetTriMesh& mesh);
    void run();
    /// Whether the remeshing's smoothing may move v so. As 3D's.
    bool move_allowed(size_t v, const Vector2d& from, const Vector2d& to);

private:
    using Tuple = TriMesh::Tuple;
    using EdgeSplitMode = TopoOffsetTriMesh::EdgeSplitMode;
    using OpRules = TopoOffsetTriMesh::OpRules;
    using VertexAttributes = TopoOffsetTriMesh::VertexAttributes;

    /// A triangle by its sorted vertices.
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
    /// The rise, dip and root cut of an edge from its first vertex, read when first asked, for the
    /// ends' ids `at`.
    struct EdgeCuts
    {
        std::array<size_t, 2> at{};
        std::array<std::optional<OptionalCut>, 3> cut;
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

    // ---- Growth2d.cpp, the loop

    /// Adds the level set of the forbidden set W, at distance l from it, to f. W: the forbidden
    /// simplices of the allowed triangles, the only place where O can meet it.
    void add_forbidden_level_set();
    /// O = I: label 1 on every labelled simplex, and on each vertex its group (m_group).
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
    void keep_star(size_t s);
    /// After an operation at keep_star()'s s that changed the mesh or O (`relabelled`): queues the
    /// front vertices of the stars around it.
    void after_operation(bool relabelled);
    /// Whether growth takes the front vertex s: if it is off the level set or, but not in the pass
    /// from I, a front edge at it is past max_tol; always if it is a contact (VertexF), never if it
    /// is a fixed input vertex. In a trial only one of the trial's own vertices or, with takes_all,
    /// one off the level set, which it adds to m_trial.taken.
    bool may_take(size_t s);
    /// The gaps at s, a vertex that stayed inside the level set, are claimed triangle by triangle,
    /// if O can fill them (gap_kind()): each by any of its vertices in O that may claim it and where
    /// no gap cut is due. Whether one was. Reads m_gap_memo, which must be of the mesh and O as they
    /// are.
    bool partial_takes(size_t s);
    /// The operations at the vertices of queue 1; those where a gap cut is due go to queue 2.
    void empty_queue1();
    /// The operations until all queues are empty: a vertex of queue 2, after its gap cut, only
    /// while queue 1 is empty, so a gap is cut only where no front vertex can claim.
    void grow_front();
    /// The pass from I: kept, or undone if it left an old vertex off the level set or made a fold.
    void first_pass();
    /// Per point x the triangle that holds it: the one where its smallest barycentric coordinate, in
    /// doubles, is largest; and x's coordinates there. One walk over the triangles for all points.
    std::vector<std::pair<F3, Vector3d>> triangles_at(const std::vector<Vector2d>& xs);

    /// The mesh's connectivity, private to TriMesh.
    SlotPool<TriMesh::VertexConnectivity>& vertex_connectivity();
    SlotPool<TriMesh::TriangleConnectivity>& cell_connectivity();
    /// Copies a triangle or a vertex with its attributes to the kept mesh, or back.
    void copy_cell(size_t f, bool back);
    void copy_vertex(size_t v, bool back);
    /// Keeps the whole mesh, its front vertices off the level set and its folds.
    void copy_all();
    /// Starts a trial at the triangles fs; distance_off: of the edge it cuts, or infinite.
    void trial_begin(const std::vector<size_t>& fs, double distance_off);
    /// Whether the trial is kept; if so, updates m_folds_before and m_trial.left_off. It leaves no
    /// vertex off the level set that was not off before, unless that one cannot reach it
    /// (unreachable()) or, in a trial at a vertex, is nearer to it by min_trial_gain. It takes its
    /// own vertex to the level set and makes no fold. A max_tol cut makes no new front edge as far off
    /// as the one cut, and none from an old vertex to a new one that is shorter than l. The distances
    /// and lengths are in doubles.
    bool trial_ok();
    /// Whether e was a front edge before the trial.
    bool was_on_front(const E2& e);
    /// The triangles at the vertices vs, now and before the trial.
    std::set<size_t> trial_triangles(const std::set<size_t>& vs);
    /// Ends the trial; whether it was kept.
    bool trial_end(TrialEnd how = TrialEnd::Test);
    /// One try to grow at v, off the level set; `all`: the other such vertices may be taken too.
    bool try_vertex(size_t v, bool all);
    /// A try at every front vertex off the level set that can reach it, the farthest first, and its
    /// gap cut if the try is undone; again while a try is kept or a gap cut made.
    void trials();
    /// Whether the cut or trial at the vertices x was undone, and no triangle around them has
    /// changed.
    bool was_undone(const std::vector<size_t>& x);
    std::vector<size_t> cells_around(const std::vector<size_t>& x);
    /// The largest |f - delta| of a front edge past max_tol, 0 if no rise or dip rule applies to
    /// it. In doubles: it orders the cuts, and trial_ok() compares it.
    double distance_off_e(const E2& e);
    /// Whether one of the triangles fs has a front vertex that growth takes.
    bool grows_at(const std::vector<size_t>& fs);
    /// Cuts edge e, past max_tol, as a trial.
    bool max_tol_cut(const E2& e);
    /// One pass over the front edges past max_tol, the farthest first; whether a cut was kept.
    bool max_tol_sweep();
    /// Sweeps while they lower the number of front edges past max_tol; some can be left.
    void max_tol_cuts();

    /// A triangle not in O with no beyond vertex, or a forbidden one with an inside vertex: no cut
    /// at the level set shows that part of it.
    bool open_cell(size_t f);
    /// Whether triangle f, not in O, is forbidden or has a forbidden face; with a forbidden set,
    /// one with a beyond vertex only if it is forbidden itself.
    bool forbidden_in_gap(size_t f);
    /// The component of O at its vertex v, by one of its vertices.
    size_t component(size_t v);
    /// The gap of the open triangle f0: the open triangles joined to it through simplices not in O;
    /// with only_allowed the allowed ones only. gap: gets them if O can fill it.
    GapKind gap_kind(size_t f0, bool only_allowed = false, std::vector<size_t>* gap = nullptr);
    /// Whether the front can move on from its vertex s through the allowed triangle f: f is in a gap
    /// of allowed triangles that O can fill, or has a beyond vertex and O may claim the part of it at
    /// s that the cuts at the level set leave.
    bool leads_out(size_t s, size_t f);
    /// Whether the front vertex v cannot reach the level set: it is at a gap that O cannot fill, no
    /// triangle leads out of it, and no edge of an open triangle there that O may claim has a point
    /// beyond the level set. On a coarse mesh this can hold for a vertex that could reach it, where
    /// the far side of the gap has no vertex yet.
    bool unreachable(size_t v);
    /// The largest AMIPS energy of a triangle; reads all of them again.
    double worst_energy();
    /// Whether no triangle is above stop_energy (asked with remeshing_during_optim only) and no gap cut
    /// is due at a vertex off the level set. Makes the stall test too, see stall_test_remeshed().
    bool exit_test();
    /// The engine's stall refinement: a finer sizing around the worst triangles if the largest energy,
    /// `worst` now, has stalled since the last reading in s.
    void stall_test(Stall& s, double worst);
    /// The stall test after a remeshing with all passes.
    void stall_test_remeshed();
    /// Counts the front in m_front. The triangles at each place where it is off and can still
    /// improve: at an edge past max_tol, or at a vertex off the level set that can reach it or has
    /// a gap cut due.
    std::vector<std::vector<size_t>> places_off();
    /// Counts the front vertex v, off the level set, in m_front as left out, by the reason.
    void leave_out(size_t v);
    /// The last part of the exit test. Halves the sizing at places_off(), or, after an undone pass
    /// from I, at the vertices it left, down to l. Whether there was one to halve;
    /// after an undone pass true in any case, as the run must not end there. Without
    /// remeshing_during_optim it halves after an undone pass only, and any place off counts.
    bool refine_sizing();
    /// Grades the sizing outward from the vertices `from`; not if sizing_gradation <= 1.
    void grade_sizing(const std::set<size_t>& from);

    /// Gives the triangles of O that are not in I the output tags of their entry of offsets, that of the
    /// input in their piece of O; their number.
    size_t tag_output();
    /// The debug frame: every simplex with its label, permission and feature. In 3D only the tets
    /// and what they do not show.
    void write_frame(const std::string& path);
    /// Per tracked feature its numbers of vertices, edges and triangles.
    std::vector<std::array<size_t, 4>> feature_counts();

    // ---- GrowthScaffold2d.cpp, the framework

    const Vector2d& position(size_t v);
    /// f in doubles: for the log and the frames, the order of the cuts, the start cuts and
    /// trial_ok().
    double dist(size_t v);
    double dist_at(const Vector2d& x);
    /// I at the start: the simplices of label 1 at their exact positions.
    grow_exact::InputComplex input_complex();
    const VertexF& f_at(size_t v);
    bool beyond(size_t v);
    /// A vertex of I nearer than l to the forbidden set: beyond, but it stays, as O holds I.
    bool fixed_input_vertex(size_t v);
    /// A vertex of O off the level set, not fixed, with a triangle off O at it. One with all its
    /// triangles in O is none, also on the boundary of the domain, where it can grow no farther.
    bool off_level_set(size_t v);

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

    int& label_f(size_t f);
    int& label_e(const E2& e);
    int& label_v(size_t v);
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
    /// The fold vertices among vs, without those at a triangle off O that is forbidden, has a
    /// forbidden face, or is in a gap with such a triangle.
    std::set<size_t> reachable_folds(const std::vector<size_t>& vs);
    /// The folds of the whole front; right after places_off(), as it reads the kinds of the gaps.
    FoldCounts folds_left();

    /// The permission of a simplex: that of its tracked feature.
    bool allowed(int feature);
    bool allowed_f(size_t f);
    bool allowed_e(const E2& e);
    bool allowed_v(size_t v);
    bool has_forbidden_face(size_t f);

    /// I_{<k}: whether the simplex is an edge of I in no triangle of I, or an end of one.
    bool in_lower_input_e(const E2& e);
    bool in_lower_input_v(size_t v);
    /// The manifold rule at the vertices of the triangles T: O's link there is an arc, a circle or
    /// empty. Not asked in I_{<k}.
    bool links_ok(const std::vector<size_t>& T);
    /// Whether the triangles T, none of them in O, meet O in a contractible set; not asked if O may
    /// touch itself.
    bool meeting_set_ok(const std::vector<size_t>& T);
    /// O claims the triangles T, or gives them up, with their faces; whether it did. It does not if
    /// that changes O's topology: O stays a manifold (links_ok()) and T meets the rest of O in a
    /// contractible set (meeting_set_ok()). A refusal is not logged.
    bool relabel(const std::vector<size_t>& T, bool claim);

    // ---- GrowthOperation2d.cpp, the cut rules and the offset growth operation

    /// Splits edge e at e[0] + t (e[1] - e[0]), rounded unless that inverts a triangle; the new
    /// vertex.
    size_t split_edge(const E2& e, const Rational& t);
    const OptionalCut& rise_or_dip(const E2& e, bool rise);
    /// The root cut of an edge from a vertex of I on the forbidden set to a beyond vertex.
    const OptionalCut& root_cut_at_contact(const E2& e);
    /// The rule that applies to edge e; the dip rule only if `dip`.
    CutRule edge_rule(const E2& e, bool dip = true);
    /// The largest f - delta on edge e, up to farthest_point_accuracy, and where.
    std::pair<double, double> farthest_point(const E2& e);
    /// Where cut_edge() cuts edge e, to which a rule applies.
    Rational cut_at(const E2& e);
    size_t cut_edge(const E2& e);
    /// The farthest point of edge e from I, as a fraction, if f > delta + tol at a point of it.
    std::optional<Rational> cut_beyond(const E2& e, const Rational& tol);
    /// The edges of the triangles of O at the vertices vs, those of I left out, that run beyond the
    /// level set by more than tau from an inside vertex to one that is not beyond, and where to cut
    /// them.
    std::vector<std::pair<E2, Rational>> give_up_cuts(const std::vector<size_t>& vs);
    /// Whether one of m_cut_points is nearer than l to the point of edge e at the fraction t.
    bool near_cut(const E2& e, const Rational& t);
    /// Cuts the edges of the allowed triangles at s by the root and rise rules and, if s is beyond,
    /// those of give_up_cuts(), until none applies; whether it cut any. No rise or give-up cut is
    /// made nearer than l to an earlier one of the same pass from I or trial.
    bool cut_star(size_t s);

    /// The start cuts, before a pass from I; they stay if it is undone. An edge with a point beyond
    /// the level set and no beyond vertex is cut there, or claims go through between two sheets of
    /// the front;
    void start_cut();
    /// an edge with both ends beyond, one for the forbidden set, and a point inside is cut there,
    /// or the front has no vertex to grow to;
    void start_cut_beside_forbidden();
    /// a triangle through which the level sets of I and of the forbidden set cross gets a vertex at
    /// the crossing, as the front ends there.
    void cut_level_set_crossings();
    /// Where start_cut() cuts edge e, if it does.
    std::optional<Rational> start_cut_at(const E2& e);

    /// Whether the simplex is in O and s does not reach it, where O may not touch itself.
    bool touched_v(size_t s, size_t v);
    bool touched_e(size_t s, const E2& e);
    /// Whether that holds for a face of triangle f at s.
    bool touched(size_t s, size_t f);
    /// Whether triangle f at s is allowed with all its faces.
    bool claimable(size_t s, size_t f);
    /// Whether the permission of a simplex with the vertices x counts: always without a forbidden
    /// set; with one, only if it has no beyond vertex and is on an allowed triangle, as O claims no
    /// other.
    template <size_t N>
    bool permission_counts(const std::array<size_t, N>& x);
    /// Whether the simplex is forbidden relative to s: touched, or its feature is forbidden and its
    /// permission counts.
    bool forbidden_v(size_t s, size_t v);
    bool forbidden_e(size_t s, const E2& e);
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

    /// The engine's passes, on num_threads threads (the rest of Growth runs on one). After a kept
    /// pass from I: splits, collapses and swaps, one smoothing pass after each; the first time,
    /// collapses of edges of any length and swaps before them. After an undone pass: splits and
    /// swaps only. After the splits place_split_vertices() moves the vertices they made on the
    /// front. This is mesh_improvement()'s order with interleaved_smoothing on; that key and the
    /// two numbers of smoothing passes are not read. The rules are TriWild's and two of ours: no
    /// operation folds the front (TopoOffsetTriMesh::front_folds_after()), and move_allowed(). The
    /// boundary of the domain counts for the topology (TopoOffsetTriMesh::edge_is_on_surface()).
    void remesh();
    /// One smoothing pass, each vertex by move_allowed().
    void smooth();
    /// The settings of the passes, for remesh() alone: TriWild's rules, no collapse that leaves an
    /// edge longer than 4/3 of its target length, the front in an envelope of width l; one thread
    /// but for `all`.
    void set_remeshing(bool all);
    /// The front a tracked curve within l of where it is now, as the remesh pass of the offset
    /// without Growth has it (TopoOffsetTriMesh::optimize_construction_pass()).
    void hold_front();
    /// The front untracked again. The passes changed what the kept features were read from: they go.
    void release_front();
    /// place_on_level_set() for the front vertices made by the splits, whose ids start at `first`,
    /// in the order of their ids; then the envelope of the front is built around where they are.
    void place_split_vertices(size_t first);
    /// Moves v, off the level set, onto it, and returns whether it did; it stays as in 3D, for a
    /// triangle at v that is inverted, a fold vertex and an edge past max_tol.
    bool place_on_level_set(size_t v);

    // ---- the mesh, a friend, and the constants

    TopoOffsetTriMesh& m_mesh;
    const double m_delta; // the offset distance
    const double m_tau; // the tolerance on f at a vertex
    const double m_l; // the smallest target length
    const Rational m_l_exact;
    const grow_exact::CutParams m_cp; // delta, tau and max_tol, exact

    // ---- f

    /// The exact distance to I, in doubles: the least of these, as in 3D.
    std::vector<std::shared_ptr<const ExactBandIntegral2D>> m_exact_distances;
    /// I at the start, with the forbidden set's level set once that is added: f, exact without one.
    grow_exact::InputComplex m_I0;
    /// Per entry of offsets its group (entry_groups()); a vertex of I has its group in
    /// VertexExtra::offset.
    const std::vector<size_t> m_group;
    /// f_at()'s answers, an exact distance each; a deque: growing it keeps references valid.
    std::deque<VertexF> m_f_memo;
    size_t m_f_ids = 0;

    // ---- the permission

    const bool m_self_touch; // O may touch itself
    const std::set<std::string> m_forbid_names; // the forbidden features
    TrackedFeatures m_tfs; // the features met so far
    std::vector<char> m_forbidden; // per feature

    // ---- the rounds

    int m_round = 0;
    /// A triangle is inverted in its exact positions: the run stops.
    bool m_stopped = false;
    size_t m_oriented_from = 0; // positively_oriented() reads the vertices from here on
    FrontCounts m_front; // places_off()'s
    Stall m_stall_remeshed; // of the mesh that the remeshing leaves
    Stall m_stall_grown; // of the mesh that Growth leaves
    /// The last remeshing with all passes left no triangle above stop_energy.
    bool m_remeshed_good = false;
    bool m_coarsened = false; // remesh() has made its opening collapses

    // ---- the pass from I

    bool m_redo_first = true; // the next round starts from I
    size_t m_redo_n = 0; // the passes undone
    /// Where the pass just undone failed: the vertices left, and those of the triangles at its
    /// folds.
    std::vector<size_t> m_redo_vs;
    std::string m_redo_why; // the same as numbers, for the log
    bool m_from_input = false; // the pass is under way
    /// The edges and triangles, by their vertices, where a start cut was looked for and none is due.
    /// Kept until a pass from I is kept: until then remesh() moves no vertex and uses no id twice.
    std::set<std::vector<size_t>> m_no_start_cut;

    // ---- the operations. A table named _memo keeps answers; each saves what is said with it.

    Queue m_queue1; // the front vertices to take
    Queue m_queue2; // those where a gap cut is due
    Queue m_queue3; // those still off the level set after their operation, taken last
    size_t m_queue1_taken = 0; // taken from queue 1 in the round
    bool m_taken_too_many = false; // more than max_taken_per_vertex: the round takes no more
    std::vector<size_t> m_star; // keep_star()'s s and Lk(s)
    size_t m_star_vcap = 0; // the vertex capacity then
    /// The cut rules' answers, by sorted vertices, for the vertex ids kept with them, over the
    /// rounds: an exact root search each.
    std::unordered_map<E2, EdgeCuts, SimplexHash> m_edge_cut_memo;
    /// farthest_point()'s answers of the round: a search along the edge.
    std::map<E2, std::pair<double, double>> m_farthest_memo;

    // ---- the trials

    Trial m_trial;
    /// The points of the rise and give-up cuts that cut_star() made in the pass from I or the trial
    /// under way; trial_begin() empties them.
    CutPoints m_cut_points{m_l};
    MeshCopy m_before; // the mesh and O before the trial
    std::unordered_set<size_t> m_off_before; // the front vertices off the level set then
    std::set<size_t> m_folds_before; // the fold vertices then
    /// Per cut or trial undone, by its vertices: the triangles around them then.
    std::map<std::vector<size_t>, std::vector<size_t>> m_undone_cuts;
    /// gap_kind()'s answers, by 2 f + only_allowed, until the mesh or O changes: a walk over the
    /// gap.
    std::unordered_map<size_t, GapKind> m_gap_memo;
    /// component()'s answers of the round: a walk over the component.
    std::unordered_map<size_t, size_t> m_component_memo;
};

} // namespace wmtk::components::topological_offset
