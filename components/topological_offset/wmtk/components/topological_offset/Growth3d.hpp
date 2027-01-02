// The 2D twin is Growth2d.hpp.
#pragma once

#include "GrowthExact.hpp"
#include "GrowthOperation3d.hpp"
#include "GrowthScaffold3d.hpp"
#include "GrowthShared.hpp"
#include "TopoOffsetTetMesh.h"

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

/// The growth loop of the topological offset on a tet mesh (EXPERIMENTAL_t_ops_grow). The claimed
/// region O starts as the input I and grows to the level set f = delta, f the distance to I;
/// the mesh is remeshed around it. O is the set of simplices with a label other than 0: 1 on I, 2
/// on the rest of O. The labels are kept in the mesh, and its splits carry them to the pieces.
///
/// Terms. St(s): the simplices that contain s; Cl St(s): those and their faces; Lk(s): the
/// simplices of Cl St(s) without s. A vertex is on the level set if |f - delta| <= tau, beyond it
/// if f > delta + tau, inside it if f < delta - tau. The front: the boundary of O; a front vertex
/// has a tet off O at it or lies on the boundary of the domain, whose outside is forbidden. l: the
/// smallest target length that the front asks for; the engine's stall refinement at a bad tet
/// (stall_test()) can go below it, to 0.001 of the target length (stuck_refine_floor()).
///
/// A round of run():
/// 1. grow(). A round starts from I until a pass from I is kept: the start cuts give the mesh
///    vertices on the far side of the level set, then grow_front() grows O at every front vertex
///    off the level set. The pass is undone if it made a fold or left off the level set a vertex
///    that the mesh had before it; the start cuts stay, the sizing is halved there, and the next
///    round tries again. After max_undone_passes the next pass is kept with its faults, with a
///    warning.
/// 2. In the round that keeps the pass, unless it is round 1, and in every later one, trials()
///    grows at each front vertex off the level set. Then max_tol_cuts() cuts the front edges and
///    triangles with a point past max_tol. Each is a trial: the mesh and O are put back if it makes
///    a fold or leaves the front worse (trial_ok()).
/// 3. exit_test() and refine_sizing(): the run ends when no tet is above stop_energy, no gap cut is
///    due at a vertex off the level set, and no sizing can be halved where the front is off. So a
///    converged front can have folds, and vertices or simplices that are off where the sizing is at
///    its floor or the level set cannot be reached; the run warns of them.
/// 4. remesh(): the engine's split, collapse, swap and smoothing passes, the front held; after an
///    undone pass, when O is I, only split and swap.
/// With remeshing_during_optim false step 4 follows undone passes only, and the run ends with the
/// round that keeps the pass. Step 3 then asks neither for stop_energy, as no tet gets a better
/// shape, nor whether a sizing can be halved: the front must be off nowhere it can still improve.
///
/// The offset growth operation at a front vertex s:
/// - The pre-condition: no allowed simplex of St(s) on an allowed tet, smaller than l excepted, has
///   a face forbidden relative to s, that is, no gap cut is due. Where one is, it splits the edges
///   between s and that face, and s waits (queue 2).
/// - The cuts: a root cut where an edge crosses the level set, a rise cut where an edge or a
///   triangle without a beyond vertex has a point farther than delta + max_tol. A dip cut (nearer
///   than delta - max_tol) is made by max_tol_cuts() only: beside an advancing front it folds it.
///   Only the allowed tets at s ask for cuts: the claim reads no other tet, and a split changes only
///   the tets at its edge or triangle. If s is beyond, also cut are the edges of the tets of O at
///   s, and at the vertices of this operation's root cuts, that run beyond the level set from an
///   inside vertex to one that is not beyond (give_up_cuts()): O could not give such a tet up.
/// - The claim: every allowed tet at s without a beyond vertex joins O. If s is beyond, O gives up
///   the tets at s instead. Either is made in full, and only if O keeps its topology (relabel()).
/// - The partial takes, when no vertex is left to take and no gap cut is due: at a front vertex that
///   is still inside, the tets of a gap that O can fill (gap_kind()) are claimed one at a time, by
///   any vertex of O at which the pre-condition holds, the nearest to I first (partial_takes()).
///
/// Forbidden relative to s are the tracked features the config names and, unless O may touch
/// itself, the simplices of O that s does not reach. Left out of the tests are a front vertex that
/// cannot reach the level set (unreachable()) and a fold beside a forbidden gap
/// (reachable_folds()). With a forbidden set the front near it keeps the distance l from it
/// (add_forbidden_level_set()), and its tolerance between vertices there is min(max_tol, max(tau,
/// l)), also where max_tol is switched off.
///
/// Several entries of offsets grow at once, from the union of their inputs, with one distance and one
/// forbidden set. A part of O takes the output tags of the entry whose input it holds
/// (tag_output()).
///
/// Whether a cut rule applies, on which side of the level set a vertex lies and whether O keeps its
/// topology is decided exactly. In doubles are: folds, the distances and lengths that trial_ok()
/// compares, where in an edge or a triangle a cut goes, and, with a forbidden set, f itself: its
/// term for that set has square roots.
class Growth3d
{
public:
    explicit Growth3d(TopoOffsetTetMesh& mesh);
    void run();

private:
    using Tuple = TetMesh::Tuple;
    using EdgeSplitMode = TopoOffsetTetMesh::EdgeSplitMode;
    using OpRules = TopoOffsetTetMesh::OpRules;
    using VertexAttributes = TopoOffsetTetMesh::VertexAttributes;
    using FeatureEdgeAttributes = TopoOffsetTetMesh::FeatureEdgeAttributes;

    /// A face and a tet by their sorted vertices.
    using F3 = std::array<size_t, 3>;
    using T4 = std::array<size_t, 4>;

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

    // ---- Growth3d.cpp, the loop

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
    void queue1(size_t v); // puts v in it
    /// Whether growth takes the front vertex s: if it is off the level set or, but not in the pass
    /// from I, a front simplex at it is past max_tol; always if it is a contact (VertexF), never if
    /// it is a fixed input vertex. In a trial only one of the trial's own vertices or, with
    /// takes_all, one off the level set, which it adds to m_trial.taken.
    bool may_take(size_t s);
    /// The gaps at s, a vertex that stayed inside the level set, are claimed tet by tet, if O can
    /// fill them (gap_kind()): each tet by any of its vertices in O that may claim it and where no
    /// gap cut is due. Whether one was. Reads m_gap_memo, which must be of the mesh and O as they
    /// are.
    bool partial_takes(size_t s);
    /// The operations at the vertices of queue 1; those where a gap cut is due go to queue 2.
    void empty_queue1();
    /// The operations until all queues are empty: a vertex of queue 2, after its gap cut, only
    /// while queue 1 is empty, so a gap is cut only where no front vertex can claim.
    void grow_front();
    /// The pass from I: kept, or undone if it left an old vertex off the level set or made a fold.
    void first_pass();

    /// The mesh's connectivity, private to TetMesh.
    SlotPool<TetMesh::VertexConnectivity>& vertex_connectivity();
    SlotPool<TetMesh::TetrahedronConnectivity>& cell_connectivity();
    /// Copies a tet or a vertex with its attributes to the kept mesh, or back.
    void copy_cell(size_t t, bool back);
    void copy_vertex(size_t v, bool back);
    /// Keeps the whole mesh, its front vertices off the level set and its folds.
    void copy_all();
    /// Starts a trial at the tets ts; distance_off: of the edge or triangle it cuts, or infinite.
    void trial_begin(const std::vector<size_t>& ts, double distance_off);
    /// Whether the trial is kept; if so, updates m_folds_before and m_trial.left_off. It leaves no
    /// vertex off the level set that was not off before, unless that one cannot reach it
    /// (unreachable()) or, in a trial at a vertex, is nearer to it by min_trial_gain. It takes its
    /// own vertex to the level set and makes no fold. A max_tol cut makes no new front simplex as far
    /// off as the one cut, and no front edge from an old vertex to a new one that is shorter than l.
    /// The distances and lengths are in doubles.
    bool trial_ok();
    /// Whether the edge or triangle x was a simplex of the front before the trial.
    template <size_t N>
    bool was_on_front(const std::array<size_t, N>& x);
    /// grow_front() in a trial, then cut_at_new_folds() and grow_front() while there is such a cut.
    void grow_trial();
    /// Makes the max_tol cuts due on the edges of the front triangles at the folds that the trial
    /// made; whether there was one. Only edges that the front had before the trial, so each is cut
    /// at most once.
    bool cut_at_new_folds();
    /// The tets at the vertices vs, now and before the trial.
    std::vector<size_t> trial_tets(const std::vector<size_t>& vs);
    /// Ends the trial; whether it was kept.
    bool trial_end(TrialEnd how = TrialEnd::Test);
    /// One try to grow at v, off the level set; `all`: the other such vertices may be taken too.
    bool try_vertex(size_t v, bool all);
    /// A try at every front vertex off the level set that can reach it, the farthest first, and its
    /// gap cut if the try is undone; again while a try is kept or a gap cut made.
    void trials();
    /// Whether the cut or trial at the vertices x was undone, and no tet around them has changed.
    bool was_undone(const std::vector<size_t>& x);
    std::vector<size_t> cells_around(const std::vector<size_t>& x);
    /// Whether one of the tets ts has a front vertex that growth takes.
    bool grows_at(const std::vector<size_t>& ts);
    /// Cuts the edge or triangle x past max_tol, as a trial.
    bool max_tol_cut(const std::vector<size_t>& x);
    /// One pass over the front simplices past max_tol, the farthest first; whether a cut was kept.
    bool max_tol_sweep();
    /// Sweeps while they lower the number of front simplices past max_tol; some can be left.
    void max_tol_cuts();

    /// A tet not in O with no beyond vertex, or a forbidden one with an inside vertex: no cut at the
    /// level set shows that part of it.
    bool open_cell(size_t t);
    /// Whether tet t, not in O, is forbidden or has a forbidden face; with a forbidden set, one
    /// with a beyond vertex only if it is forbidden itself.
    bool forbidden_in_gap(size_t t);
    /// The gap of the open tet t0: the open tets joined to it through simplices not in O; with
    /// only_allowed the allowed ones only. gap: gets them if O can fill it.
    GapKind gap_kind(size_t t0, bool only_allowed = false, std::vector<size_t>* gap = nullptr);
    /// Whether the front can move on from its vertex s through the allowed tet t: t is in a gap of
    /// allowed tets that O can fill, or has a beyond vertex and O may claim the part of it at s that
    /// the cuts at the level set leave.
    bool leads_out(size_t s, size_t t);
    /// Whether the front vertex v cannot reach the level set: it is at a gap that O cannot fill, no
    /// tet leads out of it, and no edge of an open tet there that O may claim has a point beyond the
    /// level set. On a coarse mesh this can hold for a vertex that could reach it, where the far side
    /// of the gap has no vertex yet.
    bool unreachable(size_t v);
    /// The largest AMIPS energy of a tet; reads all of them again.
    double worst_energy();
    /// Whether no tet is above stop_energy (asked with remeshing_during_optim only) and no gap cut
    /// is due at a vertex off the level set. Makes the stall test too, see stall_test_remeshed().
    bool exit_test();
    /// The engine's stall refinement: a finer sizing around the worst tets if the largest energy,
    /// `worst` now, has stalled since the last reading in s.
    void stall_test(Stall& s, double worst);
    /// The stall test after a remeshing with all passes.
    void stall_test_remeshed();
    /// Counts the front in m_front. The tets at each place where it is off and can still improve:
    /// at a simplex past max_tol, or at a vertex off the level set that can reach it or has a gap
    /// cut due.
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

    /// Gives the tets of O that are not in I the output tags of their entry of offsets, that of the
    /// input in their piece of O; their number.
    size_t tag_output();
    /// The debug frame (GrowthScaffold3d::write_frame()), with f.
    void write_frame(const std::string& path);

    /// Those of the whole front, with what the cut rules say of them read ahead.
    std::pair<std::vector<E2>, std::vector<F3>> front();
    /// The fold edges among es, without those with an end at a tet off O that is forbidden, has a
    /// forbidden face, or is in a gap with such a tet.
    std::set<E2> reachable_folds(const std::vector<E2>& es);
    /// The folds of the whole front; right after places_off(), as it reads the kinds of the gaps.
    FoldCounts folds_left();
    /// The gap cut due at s: n = 0 if the pre-condition holds there.
    GapCut gap_cut_due(size_t s);
    /// Makes it; whether one was due.
    bool gap_cut(size_t s);
    /// The operation at s, where the pre-condition holds; whether it changed a label.
    bool operate(size_t s);
    /// Whether the tets at the vertices made since the last check are positively oriented.
    bool positively_oriented();

    // ---- GrowthRemesh3d.cpp, what the engine's remeshing passes need of us

    /// The engine's passes, on num_threads threads. After a kept pass from I: splits, collapses and
    /// swaps, one smoothing pass after each; the first time, collapses of edges of any length and
    /// swaps before them. After an undone pass: splits and swaps only. After the splits
    /// place_split_vertices() moves the vertices they made on the front. This is
    /// mesh_improvement()'s order with interleaved_smoothing on; that key and the two numbers of
    /// smoothing passes are not read. The rest of Growth uses those threads only to read
    /// (read_ahead(), read_f()), and what it does is the same on any number of them. The rules are
    /// TetWild's and three of ours: no operation folds the front
    /// (TopoOffsetTetMesh::tracked_surface_after()), no swap changes it (swap_before_surface()),
    /// and move_allowed(). The boundary of the domain counts for the topology
    /// (TopoOffsetTetMesh::face_is_on_surface()).
    void remesh();
    /// One smoothing pass, each vertex by move_allowed().
    void smooth();
    /// The settings of the passes, for remesh() alone: TetWild's rules, no collapse that leaves an
    /// edge longer than 4/3 of its target length, no fold of the front, the front in an envelope of
    /// width l; one thread but for `all`.
    void set_remeshing(bool all);
    /// The front a tracked surface within l of where it is now, as the remesh pass of the
    /// offset without Growth has it (TopoOffsetTetMesh::optimize_construction_pass()).
    void hold_front();
    /// The front untracked again. The passes changed what the kept features were read from: they go.
    void release_front();
    /// place_on_level_set() for the front vertices made by the splits, whose ids start at `first`,
    /// in the order of their ids; then the envelope of the front is built around where they are.
    void place_split_vertices(size_t first);

    // ---- the mesh, a friend, and the constants

    TopoOffsetTetMesh& m_mesh;
    GrowthScaffold3d m_scaffold;
    GrowthOperation3d m_operation;
    const double m_l; // the smallest target length

    // ---- the rounds

    int m_round = 0;
    /// A tet is inverted in its exact positions: the run stops.
    bool m_stopped = false;
    size_t m_oriented_from = 0; // positively_oriented() reads the vertices from here on
    FrontCounts m_front; // places_off()'s
    Stall m_stall_remeshed; // of the mesh that the remeshing leaves
    Stall m_stall_grown; // of the mesh that Growth leaves
    /// The last remeshing with all passes left no tet above stop_energy.
    bool m_remeshed_good = false;
    bool m_coarsened = false; // remesh() has made its opening collapses

    // ---- the pass from I

    bool m_redo_first = true; // the next round starts from I
    size_t m_redo_n = 0; // the passes undone
    /// Where the pass just undone failed: the vertices left, and those of the tets at its folds.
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
    /// What is known of a vertex s, by the count GrowthScaffold3d::changes(), so that it is not asked again: an
    /// operation queues every front vertex near it, and most have nothing new to do. Whether a gap
    /// cut is due at s, and the tets to claim, are read from Cl St(s) alone; whether O may claim them
    /// (relabel()) from the tets at the vertices of St(s). In a round whose trials cut a long gap
    /// down to l it left 154840 of 1.6 million operations and 242407 of as many gap cut tests.
    struct Taken
    {
        size_t at = 0; // when s was last taken, 0: not in this round
        bool due = false; // a gap cut was
        bool claims = false; // else: there were tets to claim
        bool queued = false; // s is in queue 1
    };
    std::vector<Taken> m_taken;
    /// m_taken[v], grown to the vertex capacity.
    Taken& taken(size_t v);

    // ---- the trials

    Trial m_trial;
    MeshCopy m_before; // the mesh and O before the trial
    std::unordered_set<size_t> m_off_before; // the front vertices off the level set then
    std::set<E2> m_folds_before; // the fold edges then
    /// Per cut or trial undone, by its vertices: the tets around them then.
    std::map<std::vector<size_t>, std::vector<size_t>> m_undone_cuts;
    /// gap_kind()'s answers, by 2 t + only_allowed, until the mesh or O changes: a walk over the
    /// gap.
    std::unordered_map<size_t, GapKind> m_gap_memo;
};

} // namespace wmtk::components::topological_offset
