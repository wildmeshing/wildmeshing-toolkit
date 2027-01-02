// The 3D twin is Growth3d.hpp, whose class comment describes the method.
#pragma once

#include "GrowthExact.hpp"
#include "GrowthMesh2d.hpp"
#include "GrowthOperation2d.hpp"
#include "GrowthScaffold2d.hpp"
#include "GrowthShared.hpp"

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

namespace wmtk::components::topological_growth {

/// The growth loop on a triangle mesh, Growth3d one dimension down: a cell is a triangle, the front
/// is made of edges and only edges are cut, and a fold is at a front vertex between its two front
/// edges. A set of simplices off O is a graph or a surface: Euler's formula decides what takes
/// homology in 3D. Points are lifted to the plane z = 0 where the exact tests read them.
class Growth2d
{
public:
    explicit Growth2d(GrowthMesh2d& mesh);
    ~Growth2d() { m_mesh.m_growth = nullptr; }
    void run();

private:
    using Tuple = TriMesh::Tuple;
    using VertexAttributes = GrowthMesh2d::VertexAttributes;

    /// A triangle by its sorted vertices.
    using F3 = std::array<size_t, 3>;

    /// The mesh and O before the trial under way.
    struct MeshCopy
    {
        std::vector<TriMesh::VertexConnectivity> v;
        std::vector<TriMesh::TriangleConnectivity> f;
        std::decay_t<decltype(GrowthMesh2d::m_vertex_attribute.m_attributes)> va;
        std::decay_t<decltype(GrowthMesh2d::m_vertex_extra.m_attributes)> vx;
        std::decay_t<decltype(GrowthMesh2d::m_edge_attribute.m_attributes)> ea;
        std::decay_t<decltype(GrowthMesh2d::m_edge_extra.m_attributes)> ex;
        std::decay_t<decltype(GrowthMesh2d::m_face_attribute.m_attributes)> fa;
        std::decay_t<decltype(GrowthMesh2d::m_face_extra.m_attributes)> fx;
    };

    // ---- Growth2d.cpp, the loop

    /// Sizing scalars at which no edge is split: the remeshing refines only where the front asks.
    void init_sizing();
    void grow();
    /// Keeps s and its link for after_operation().
    void keep_star(size_t s);
    /// Queues the front vertices around keep_star()'s s if the operation changed the mesh or O.
    void after_operation(bool relabelled);
    /// Whether growth takes the front vertex s: if it is off the level set or, outside the pass
    /// from I, a front edge at it is past max_tol. In a trial see m_trial.takes_all.
    bool may_take(size_t s);
    /// Claims the fillable gaps at the inside vertex s triangle by triangle; whether it claimed
    /// one. m_gap_memo must be of the mesh and O as they are.
    bool partial_takes(size_t s);
    /// The operations at the vertices of queue 1; those where a gap cut is due go to queue 2.
    void empty_queue1();
    /// Queue 2 only while queue 1 is empty: a gap is cut only where no front vertex can claim.
    void grow_front();
    /// The pass from I: kept, or undone if it left an old vertex off the level set or made a fold.
    void first_pass();

    /// The mesh's connectivity, private to TriMesh.
    SlotPool<TriMesh::VertexConnectivity>& vertex_connectivity();
    SlotPool<TriMesh::TriangleConnectivity>& cell_connectivity();
    void copy_cell(size_t f, bool back);
    void copy_vertex(size_t v, bool back);
    void copy_all();
    /// distance_off: of the edge the trial cuts, or infinite.
    void trial_begin(const std::vector<size_t>& fs, double distance_off);
    /// Whether the trial is kept: it makes no fold, its vertex reaches the level set, and no other
    /// that can reach it is newly off (in a trial at a vertex: unless nearer by min_trial_gain).
    bool trial_ok();
    bool was_on_front(const E2& e);
    /// The triangles at the vertices vs, now and before the trial.
    std::set<size_t> trial_triangles(const std::set<size_t>& vs);
    bool trial_end(TrialEnd how = TrialEnd::Test);
    /// `all`: the other vertices off the level set may be taken too.
    bool try_vertex(size_t v, bool all);
    /// A try at each front vertex off the level set, the farthest first, and its gap cut if the try
    /// is undone; again while a try is kept or a gap cut made.
    void trials();
    /// Whether the cut or trial at the vertices x was undone and no triangle around them changed.
    bool was_undone(const std::vector<size_t>& x);
    std::vector<size_t> cells_around(const std::vector<size_t>& x);
    bool grows_at(const std::vector<size_t>& fs);
    bool max_tol_cut(const E2& e);
    bool max_tol_sweep();
    /// Sweeps while the front edges past max_tol get fewer. Dip cuts are made here only: beside an
    /// advancing front they fold it.
    void max_tol_cuts();

    /// A triangle not in O with no beyond vertex, or a forbidden one with an inside vertex.
    bool open_cell(size_t f);
    /// Whether triangle f, not in O, is forbidden or has a forbidden face; with a forbidden set,
    /// one with a beyond vertex only if it is forbidden itself.
    bool forbidden_in_gap(size_t f);
    /// The component of O at its vertex v, by one of its vertices.
    size_t component(size_t v);
    /// The gap of the open triangle f0: the open triangles joined to it through simplices not in O.
    GapKind gap_kind(size_t f0, bool only_allowed = false, std::vector<size_t>* gap = nullptr);
    /// Whether the front can move on from s through the allowed triangle f: f is in a fillable gap,
    /// or has a beyond vertex and O may claim the part of it at s.
    bool leads_out(size_t s, size_t f);
    /// On a coarse mesh this can hold for a vertex that could reach the level set, where the far
    /// side of the gap has no vertex yet.
    bool unreachable(size_t v);
    double worst_energy();
    /// Whether no triangle is above stop_energy (with remeshing_during_optim only) and no gap cut
    /// is due at a vertex off the level set. Makes the stall test too.
    bool exit_test();
    void stall_test(Stall& s, double worst);
    void stall_test_remeshed();
    /// Counts the front in m_front. The triangles at each place where it is off and can still
    /// improve.
    std::vector<std::vector<size_t>> places_off();
    void leave_out(size_t v);
    /// Halves the sizing at places_off(), or after an undone pass at the vertices it left, down to
    /// l. Whether there was one; true after an undone pass, as the run must not end there.
    bool refine_sizing();
    void grade_sizing(const std::set<size_t>& from);

    /// Gives the triangles of O not in I the output tags of the entry whose input is in their
    /// piece of O; their number.
    size_t tag_output();
    void write_frame(const std::string& name);

    /// The fold vertices among vs, without those at a triangle off O that is forbidden, has a
    /// forbidden face, or is in a gap with such a triangle.
    std::set<size_t> reachable_folds(const std::vector<size_t>& vs);
    /// Call right after places_off(): it reads the gap kinds.
    FoldCounts folds_left();

    /// n = 0 if the pre-condition holds: no allowed simplex of St(s), smaller than l excepted, has
    /// a face forbidden relative to s.
    GapCut gap_cut_due(size_t s);
    bool gap_cut(size_t s);
    /// The operation at s, where no gap cut is due: cut_star(), then the claim, or if s is beyond
    /// the give-up, in full and only if O keeps its topology. Whether it changed a label.
    bool operate(size_t s);
    /// Whether the triangles at the vertices made since the last check are positively oriented.
    bool positively_oriented();

    // ---- GrowthRemesh2d.cpp, what the engine's remeshing passes need of us

    /// The engine's passes, the front held; after an undone pass only splits and swaps. No
    /// operation folds the front. The rest of Growth runs on one thread.
    void remesh();
    void smooth();
    /// For remesh() alone; one thread but for `all`.
    void set_remeshing(bool all);
    /// Makes the front a tracked curve in an envelope of width l around where it is now.
    void hold_front();
    /// The kept features go too, as the passes changed what they came from.
    void release_front();
    /// place_on_level_set() for the front vertices the splits made, in id order; then the
    /// envelope of the front is built around them.
    void place_split_vertices(size_t first);

    // ---- the mesh, a friend, and the constants

    GrowthMesh2d& m_mesh;
    GrowthScaffold2d m_scaffold;
    GrowthOperation2d m_operation;
    const double m_l; // the smallest target length

    // ---- the rounds

    int m_round = 0;
    /// A triangle is inverted in its exact positions: the run stops.
    bool m_stopped = false;
    size_t m_oriented_from = 0;
    FrontCounts m_front;
    Stall m_stall_remeshed; // of the mesh that the remeshing leaves
    Stall m_stall_grown; // of the mesh that Growth leaves
    bool m_remeshed_good = false; // the last full remeshing left no triangle above stop_energy
    bool m_coarsened = false; // remesh() has made its opening collapses

    // ---- the pass from I

    bool m_redo_first = true; // the next round starts from I
    size_t m_redo_n = 0;
    /// Where the undone pass failed: the vertices left, and those of the triangles at its folds.
    std::vector<size_t> m_redo_vs;
    std::string m_redo_why;
    bool m_from_input = false;

    // ---- the operations. A table named _memo keeps answers; each saves what is said with it.

    Queue m_queue1; // the front vertices to take
    Queue m_queue2; // those where a gap cut is due
    Queue m_queue3; // those still off the level set after their operation, taken last
    size_t m_queue1_taken = 0;
    bool m_taken_too_many = false;
    std::vector<size_t> m_star; // keep_star()'s s and link
    size_t m_star_vcap = 0;

    // ---- the trials

    Trial m_trial;
    MeshCopy m_before;
    std::unordered_set<size_t> m_off_before; // front vertices off the level set before the trial
    std::set<size_t> m_folds_before;
    std::map<std::vector<size_t>, std::vector<size_t>> m_undone_cuts; // by vertices: cells around
    /// gap_kind()'s answers by 2 f + only_allowed, until the mesh or O changes.
    std::unordered_map<size_t, GapKind> m_gap_memo;
    /// component()'s answers of the round.
    std::unordered_map<size_t, size_t> m_component_memo;
};

} // namespace wmtk::components::topological_growth
