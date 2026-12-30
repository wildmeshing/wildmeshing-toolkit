// The 3D twin is Growth3d.hpp, whose class comment describes the method.
#pragma once

#include "GrowthExact.hpp"
#include "GrowthOperation2d.hpp"
#include "GrowthScaffold2d.hpp"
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

private:
    using Tuple = TriMesh::Tuple;
    using EdgeSplitMode = TopoOffsetTriMesh::EdgeSplitMode;
    using OpRules = TopoOffsetTriMesh::OpRules;
    using VertexAttributes = TopoOffsetTriMesh::VertexAttributes;

    /// A triangle by its sorted vertices.
    using F3 = std::array<size_t, 3>;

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

    /// Starts the sizing field at every vertex at the scalar with which its longest edge is just
    /// not split, so the remeshing refines only where the front asks for it.
    void init_sizing();
    /// The round's growth.
    void grow();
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
    /// The debug frame (GrowthScaffold2d::write_frame()), with f.
    void write_frame(const std::string& path);

    /// The fold vertices among vs, without those at a triangle off O that is forbidden, has a
    /// forbidden face, or is in a gap with such a triangle.
    std::set<size_t> reachable_folds(const std::vector<size_t>& vs);
    /// The folds of the whole front; right after places_off(), as it reads the kinds of the gaps.
    FoldCounts folds_left();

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

    // ---- the mesh, a friend, and the constants

    TopoOffsetTriMesh& m_mesh;
    GrowthScaffold2d m_scaffold;
    GrowthOperation2d m_operation;
    const double m_l; // the smallest target length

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

    // ---- the operations. A table named _memo keeps answers; each saves what is said with it.

    Queue m_queue1; // the front vertices to take
    Queue m_queue2; // those where a gap cut is due
    Queue m_queue3; // those still off the level set after their operation, taken last
    size_t m_queue1_taken = 0; // taken from queue 1 in the round
    bool m_taken_too_many = false; // more than max_taken_per_vertex: the round takes no more
    std::vector<size_t> m_star; // keep_star()'s s and Lk(s)
    size_t m_star_vcap = 0; // the vertex capacity then

    // ---- the trials

    Trial m_trial;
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
