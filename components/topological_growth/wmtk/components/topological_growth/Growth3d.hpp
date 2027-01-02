// The 2D twin is Growth2d.hpp.
#pragma once

#include "GrowthExact.hpp"
#include "GrowthMesh3d.hpp"
#include "GrowthOperation3d.hpp"
#include "GrowthScaffold3d.hpp"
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

/// The growth loop on a tet mesh. O, the tets with a label other than 0 (1 on I, 2 elsewhere),
/// grows from I until the front lies on the level set f = delta, f the distance to I. A vertex is
/// beyond it if f > delta + tau, inside it if f < delta - tau. A round: grow() (a pass from I until
/// one is kept, then trials and max_tol cuts, each undone if it makes a fold or leaves the front
/// worse), exit_test() and refine_sizing(), then remesh(). Sides, cut rules and the topology of O
/// are exact; folds, trial_ok()'s distances and where a cut goes are in doubles.
///
/// The operation at a front vertex s: if an allowed simplex of St(s) has a face forbidden relative
/// to s (a forbidden feature, or a part of O that s does not reach), a gap cut splits the edges
/// between them, and s waits. Else root cuts where edges cross the level set and rise cuts where a
/// simplex has a point past delta + max_tol; then every allowed tet at s without a beyond vertex
/// joins O, or, if s is beyond, O gives up the tets at s: in full and only if O keeps its topology.
class Growth3d
{
public:
    explicit Growth3d(GrowthMesh3d& mesh);
    ~Growth3d() { m_mesh.m_growth = nullptr; }
    /// Without remeshing_during_optim the run ends with the round that keeps the pass from I.
    void run();

private:
    using Tuple = TetMesh::Tuple;
    using VertexAttributes = GrowthMesh3d::VertexAttributes;
    using FeatureEdgeAttributes = GrowthMesh3d::FeatureEdgeAttributes;

    /// A face and a tet by their sorted vertices.
    using F3 = std::array<size_t, 3>;
    using T4 = std::array<size_t, 4>;

    /// The mesh and O before the trial under way.
    struct MeshCopy
    {
        std::vector<TetMesh::VertexConnectivity> v;
        std::vector<TetMesh::TetrahedronConnectivity> t;
        std::decay_t<decltype(GrowthMesh3d::m_vertex_attribute.m_attributes)> va;
        std::decay_t<decltype(GrowthMesh3d::m_vertex_extra.m_attributes)> vx;
        std::decay_t<decltype(GrowthMesh3d::m_face_attribute.m_attributes)> fa;
        std::decay_t<decltype(GrowthMesh3d::m_face_extra.m_attributes)> fx;
        std::decay_t<decltype(GrowthMesh3d::m_edge_attribute.m_attributes)> ea;
        std::decay_t<decltype(GrowthMesh3d::m_feature_edge_attribute.m_attributes)> ef;
        std::decay_t<decltype(GrowthMesh3d::m_tet_attribute.m_attributes)> ta;
        std::decay_t<decltype(GrowthMesh3d::m_tet_extra.m_attributes)> tx;
    };

    // ---- Growth3d.cpp, the loop

    /// Sizing scalars at which no edge is split: the remeshing refines only where the front asks.
    void init_sizing();
    void grow();
    /// Keeps s and its link for after_operation().
    void keep_star(size_t s);
    /// Queues the front vertices around keep_star()'s s if the operation changed the mesh or O.
    void after_operation(bool relabelled);
    void queue1(size_t v);
    /// Whether growth takes the front vertex s: if it is off the level set or, outside the pass
    /// from I, a front simplex at it is past max_tol. In a trial see m_trial.takes_all.
    bool may_take(size_t s);
    /// Claims the fillable gaps at the inside vertex s tet by tet; whether it claimed one.
    /// m_gap_memo must be of the mesh and O as they are.
    bool partial_takes(size_t s);
    /// The operations at the vertices of queue 1; those where a gap cut is due go to queue 2.
    void empty_queue1();
    /// Queue 2 only while queue 1 is empty: a gap is cut only where no front vertex can claim.
    void grow_front();
    /// The pass from I: kept, or undone if it left an old vertex off the level set or made a fold.
    void first_pass();

    /// The mesh's connectivity, private to TetMesh.
    SlotPool<TetMesh::VertexConnectivity>& vertex_connectivity();
    SlotPool<TetMesh::TetrahedronConnectivity>& cell_connectivity();
    void copy_cell(size_t t, bool back);
    void copy_vertex(size_t v, bool back);
    void copy_all();
    /// distance_off: of the edge or triangle the trial cuts, or infinite.
    void trial_begin(const std::vector<size_t>& ts, double distance_off);
    /// Whether the trial is kept: it makes no fold, its vertex reaches the level set, and no other
    /// that can reach it is newly off (in a trial at a vertex: unless nearer by min_trial_gain).
    bool trial_ok();
    template <size_t N>
    bool was_on_front(const std::array<size_t, N>& x);
    void grow_trial();
    /// The max_tol cuts at the trial's new folds; whether there was one. Only edges the front had
    /// before the trial, so each is cut at most once.
    bool cut_at_new_folds();
    /// The tets at the vertices vs, now and before the trial.
    std::vector<size_t> trial_tets(const std::vector<size_t>& vs);
    bool trial_end(TrialEnd how = TrialEnd::Test);
    /// `all`: the other vertices off the level set may be taken too.
    bool try_vertex(size_t v, bool all);
    /// A try at each front vertex off the level set, the farthest first, and its gap cut if the try
    /// is undone; again while a try is kept or a gap cut made.
    void trials();
    /// Whether the cut or trial at the vertices x was undone and no tet around them has changed.
    bool was_undone(const std::vector<size_t>& x);
    std::vector<size_t> cells_around(const std::vector<size_t>& x);
    bool grows_at(const std::vector<size_t>& ts);
    bool max_tol_cut(const std::vector<size_t>& x);
    bool max_tol_sweep();
    /// Sweeps while the front simplices past max_tol get fewer. Dip cuts are made here only: beside
    /// an advancing front they fold it.
    void max_tol_cuts();

    /// A tet not in O with no beyond vertex, or a forbidden one with an inside vertex.
    bool open_cell(size_t t);
    /// Whether tet t, not in O, is forbidden or has a forbidden face; with a forbidden set, one
    /// with a beyond vertex only if it is forbidden itself.
    bool forbidden_in_gap(size_t t);
    /// The gap of the open tet t0: the open tets joined to it through simplices not in O.
    GapKind gap_kind(size_t t0, bool only_allowed = false, std::vector<size_t>* gap = nullptr);
    /// Whether the front can move on from s through the allowed tet t: t is in a fillable gap, or
    /// has a beyond vertex and O may claim the part of it at s.
    bool leads_out(size_t s, size_t t);
    /// On a coarse mesh this can hold for a vertex that could reach the level set, where the far
    /// side of the gap has no vertex yet.
    bool unreachable(size_t v);
    double worst_energy();
    /// Whether no tet is above stop_energy (with remeshing_during_optim only) and no gap cut is due
    /// at a vertex off the level set. Makes the stall test too.
    bool exit_test();
    void stall_test(Stall& s, double worst);
    void stall_test_remeshed();
    /// Counts the front in m_front. The tets at each place where it is off and can still improve.
    std::vector<std::vector<size_t>> places_off();
    void leave_out(size_t v);
    /// Halves the sizing at places_off(), or after an undone pass at the vertices it left, down to
    /// l. Whether there was one; true after an undone pass, as the run must not end there.
    bool refine_sizing();
    void grade_sizing(const std::set<size_t>& from);

    /// Gives the tets of O not in I the output tags of the entry whose input is in their piece of
    /// O; their number.
    size_t tag_output();
    void write_frame(const std::string& name);

    std::pair<std::vector<E2>, std::vector<F3>> front();
    /// The fold edges among es, without those at a tet off O that is forbidden, has a forbidden
    /// face, or is in a gap with such a tet.
    std::set<E2> reachable_folds(const std::vector<E2>& es);
    /// Call right after places_off(): it reads the gap kinds.
    FoldCounts folds_left();
    /// n = 0 if the pre-condition holds: no allowed simplex of St(s), smaller than l excepted, has
    /// a face forbidden relative to s.
    GapCut gap_cut_due(size_t s);
    bool gap_cut(size_t s);
    /// The operation at s, where no gap cut is due: cut_star(), then the claim, or if s is beyond
    /// the give-up, in full and only if O keeps its topology. Whether it changed a label.
    bool operate(size_t s);
    /// Whether the tets at the vertices made since the last check are positively oriented.
    bool positively_oriented();

    // ---- GrowthRemesh3d.cpp, what the engine's remeshing passes need of us

    /// The engine's passes, the front held; after an undone pass only splits and swaps. No
    /// operation folds the front, no swap changes it. Growth uses the threads only to read.
    void remesh();
    void smooth();
    /// For remesh() alone; one thread but for `all`.
    void set_remeshing(bool all);
    /// Makes the front a tracked surface in an envelope of width l around where it is now.
    void hold_front();
    /// The kept features go too, as the passes changed what they came from.
    void release_front();
    /// place_on_level_set() for the front vertices the splits made, in id order; then the
    /// envelope of the front is built around them.
    void place_split_vertices(size_t first);

    // ---- the mesh, a friend, and the constants

    GrowthMesh3d& m_mesh;
    GrowthScaffold3d m_scaffold;
    GrowthOperation3d m_operation;
    const double m_l; // the smallest target length

    // ---- the rounds

    int m_round = 0;
    /// A tet is inverted in its exact positions: the run stops.
    bool m_stopped = false;
    size_t m_oriented_from = 0;
    FrontCounts m_front;
    Stall m_stall_remeshed; // of the mesh that the remeshing leaves
    Stall m_stall_grown; // of the mesh that Growth leaves
    bool m_remeshed_good = false; // the last full remeshing left no tet above stop_energy
    bool m_coarsened = false; // remesh() has made its opening collapses

    // ---- the pass from I

    bool m_redo_first = true; // the next round starts from I
    size_t m_redo_n = 0;
    /// Where the undone pass failed: the vertices left, and those of the tets at its folds.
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
    /// What is known of s, by the count GrowthScaffold3d::changes(), so it is not asked again.
    struct Taken
    {
        size_t at = 0; // when s was last taken, 0: not in this round
        bool due = false; // a gap cut was
        bool claims = false; // else: there were tets to claim
        bool queued = false;
    };
    std::vector<Taken> m_taken;
    Taken& taken(size_t v);

    // ---- the trials

    Trial m_trial;
    MeshCopy m_before;
    std::unordered_set<size_t> m_off_before; // front vertices off the level set before the trial
    std::set<E2> m_folds_before;
    std::map<std::vector<size_t>, std::vector<size_t>> m_undone_cuts; // by vertices: tets around
    /// gap_kind()'s answers by 2 t + only_allowed, until the mesh or O changes.
    std::unordered_map<size_t, GapKind> m_gap_memo;
};

} // namespace wmtk::components::topological_growth
