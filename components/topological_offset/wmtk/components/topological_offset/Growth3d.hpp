// The 2D twin is Growth2d.hpp.
#pragma once

#include "GrowthExact.hpp"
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
    /// Whether the remeshing's smoothing may move v so: a vertex of O to beyond the level set, or a
    /// front vertex off I to inside it, only if no farther from it than before.
    bool move_allowed(size_t v, const Vector3d& from, const Vector3d& to);

private:
    using Tuple = TetMesh::Tuple;
    using EdgeSplitMode = TopoOffsetTetMesh::EdgeSplitMode;
    using OpRules = TopoOffsetTetMesh::OpRules;
    using VertexAttributes = TopoOffsetTetMesh::VertexAttributes;
    using FeatureEdgeAttributes = TopoOffsetTetMesh::FeatureEdgeAttributes;

    /// A face and a tet by their sorted vertices.
    using F3 = std::array<size_t, 3>;
    using T4 = std::array<size_t, 4>;

    /// A hash of a position; zero and negative zero have the same.
    struct PositionHash
    {
        size_t operator()(const std::array<double, 3>& x) const
        {
            const std::hash<double> h;
            return SimplexHash()(std::array<size_t, 3>{{h(x[0]), h(x[1]), h(x[2])}});
        }
    };
    /// What is kept of a vertex, read at the position p.
    struct VertexF
    {
        size_t id = 0; // of the position, see f_at(); 0: not read
        bool in_d = false; // the position is the doubles pd
        Vector3d pd;
        Vector3r p;
        Rational f2; // f^2, exact
        grow_exact::Side side = grow_exact::Side::OnLevelSet;
        bool contact = false; // of I and on the forbidden set, where the tags allow it
    };
    /// What the cut rules say of an edge, from its first vertex, each read when first asked.
    struct EdgeMemo
    {
        std::array<std::optional<OptionalCut>, 3> cut; // the rise, the dip, the root at a contact
        std::optional<std::pair<double, double>> farthest; // farthest_point()
        std::optional<Rational> at; // cut_at()
    };
    /// The points of the rise and of the dip of a triangle, none where the rule does not apply or
    /// applies to an edge of it; each read when first asked.
    using OptionalPoint = std::optional<Vector3r>;
    using TriangleCuts = std::array<std::optional<OptionalPoint>, 2>;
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

    /// Adds the level set of the forbidden set W, at distance l from it, to f. W: the forbidden
    /// simplices of the allowed tets, the only place where O can meet it.
    void add_forbidden_level_set();
    /// O = I: label 1 on every labelled simplex, and on each vertex its group (m_group).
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
    /// Drops the kept answers about positions with no vertex left: the remeshing leaves most front
    /// vertices in place. Not while the next pass starts from I, as it makes the same ones again.
    void forget_gone();
    Key key(size_t v);
    /// Keeps s and Lk(s) for after_operation().
    void keep_star(size_t s);
    /// Notes in m_taken that the tets at each of the vertices vs may have changed.
    void changed_at(const std::vector<size_t>& vs);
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
    /// The tet that holds x: the one where its smallest barycentric coordinate, in doubles, is
    /// largest.
    T4 tet_at(const Vector3d& x);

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
    /// The largest |f - delta| of a front simplex past max_tol, 0 if no rise or dip rule applies to
    /// it. In doubles: it orders the cuts, and trial_ok() compares it.
    double distance_off_e(const E2& e);
    double distance_off_f(const F3& f);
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
    /// The largest energy above stop_energy when it was last read, and the readings that the
    /// refinement still waits.
    struct Stall
    {
        double worst = 0.;
        int cooldown = 0;
    };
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
    /// The debug frame: every tet, and the faces, edges and vertices that are forbidden, or of O
    /// and on no tet of O, with their labels, permissions and features.
    void write_frame(const std::string& path);
    /// Per tracked feature its numbers of vertices, edges, faces and tets.
    std::vector<std::array<size_t, 4>> feature_counts();

    // ---- GrowthScaffold3d.cpp, the framework

    const Vector3d& position(size_t v);
    /// f in doubles: for the log and the frames, the order of the cuts, the start cuts and
    /// trial_ok().
    double dist(size_t v);
    double dist_at(const Vector3d& x);
    /// I at the start: the simplices of label 1 at their exact positions.
    grow_exact::InputComplex input_complex();
    /// f and the side of v. Two vertices at one position, stored as doubles, get the same id: the
    /// vertices of an undone pass or trial are made again at the same places by the next one.
    const VertexF& f_at(size_t v, const Rational* f2 = nullptr); // f2: its f^2, if known
    bool f_is_read(size_t v);
    /// f_at() at the vertices vs, the distances on the mesh's threads.
    void read_f(const std::vector<size_t>& vs);
    bool beyond(size_t v);
    /// A vertex of I nearer than l to the forbidden set: beyond, but it stays, as O holds I.
    bool fixed_input_vertex(size_t v);
    /// A vertex of O off the level set, not fixed, with a tet off O at it. One with all its tets in
    /// O is none, also on the boundary of the domain, where it can grow no farther.
    bool off_level_set(size_t v);

    size_t eid_of(size_t a, size_t b);
    size_t fid_of(const F3& f);
    T4 sorted_tet(size_t tid);
    /// f_at()'s ids of its vertices.
    T4 ids_of(const T4& t);
    F3 face_opposite(size_t v, size_t t);
    static std::array<F3, 4> faces_of(const T4& t);
    static std::array<E2, 6> edges_of_tet(const T4& t);
    static std::array<E2, 3> edges_of_face(const F3& f);
    /// A copy: the splits change the mesh's own.
    std::vector<size_t> tids_at(size_t v);
    std::vector<size_t> tids_at_edge(size_t a, size_t b);
    std::vector<size_t> tids_at_face(const F3& f);
    std::vector<F3> faces_at_edge(size_t a, size_t b);
    std::vector<size_t> link(size_t v);
    std::vector<size_t> all_vids();
    std::vector<E2> all_edges();
    std::vector<F3> all_faces();
    std::vector<size_t> all_tids();
    bool is_live(size_t v);

    int& label_t(size_t t);
    int& label_f(const F3& f);
    int& label_e(const E2& e);
    int& label_v(size_t v);
    bool inO_t(size_t t);
    bool inO_f(const F3& f);
    bool inO_e(size_t a, size_t b);
    bool inO_v(size_t v);
    bool on_front(size_t v);
    /// Whether f is a face of exactly one tet of O.
    bool front_face(const F3& f);
    std::vector<F3> front_faces_at(size_t v);
    /// The front faces at the vertices vs (sorted) and their edges, sorted.
    std::pair<std::vector<E2>, std::vector<F3>> front_simplices(const std::vector<size_t>& vs);
    /// Those of the whole front, with what the cut rules say of them read ahead.
    std::pair<std::vector<E2>, std::vector<F3>> front();
    /// The fold edges among es, read as TopoOffsetTetMesh::count_folds() reads the whole front.
    std::set<E2> folds_among(const std::vector<E2>& es);
    /// The fold edges among es, without those with an end at a tet off O that is forbidden, has a
    /// forbidden face, or is in a gap with such a tet.
    std::set<E2> reachable_folds(const std::vector<E2>& es);
    /// The folds of the whole front; right after places_off(), as it reads the kinds of the gaps.
    FoldCounts folds_left();

    /// The permission of a simplex: that of its tracked feature.
    bool allowed(int feature);
    bool allowed_t(size_t t);
    bool allowed_f(const F3& f);
    bool allowed_e(const E2& e);
    bool allowed_v(size_t v);
    bool has_forbidden_face(size_t t);

    /// I_{<k}: whether the simplex is an edge or a triangle of I in no tet of I, or a face of one.
    bool in_lower_input_f(const F3& f);
    bool in_lower_input_e(const E2& e);
    bool in_lower_input_v(size_t v);
    /// The manifold rule at the vertices of the tets T: O's link there is a disk, a sphere or
    /// empty. Not asked in I_{<k}, but at an edge off it between two of its vertices.
    bool links_ok(const std::vector<size_t>& T);
    /// Whether the numbered simplices and the tets have homology 0 over Z2, relative to their faces
    /// that are not numbered.
    bool acyclic(
        const std::map<size_t, size_t>& nv,
        const std::map<E2, size_t>& ne,
        const std::map<F3, size_t>& nf,
        const std::vector<size_t>& tets);
    /// Whether the tets T, none of them in O, meet O in a contractible set; not asked if O may
    /// touch itself.
    bool meeting_set_ok(const std::vector<size_t>& T);
    /// O claims the tets T, or gives them up, with their faces; whether it did. It does not if that
    /// changes O's topology: O stays a manifold (links_ok()) and T meets the rest of O in a
    /// contractible set (meeting_set_ok()). A refusal is not logged.
    bool relabel(const std::vector<size_t>& T, bool claim);

    // ---- GrowthOperation3d.cpp, the cut rules and the offset growth operation

    /// Splits edge e at e[0] + t (e[1] - e[0]), rounded unless that inverts a tet; the new vertex.
    size_t split_edge(const E2& e, const Rational& t);
    /// Splits face f at the point x, rounded unless that inverts a tet; the new vertex.
    size_t split_face(const F3& f, const Vector3r& x);
    /// The kept answers of the cut rules at an edge or a triangle.
    EdgeMemo& cuts_of(const E2& e);
    TriangleCuts& cuts_of(const F3& f);
    /// Reads on the mesh's threads what the cut rules will say of the edges es and the triangles fs,
    /// es with the edges of fs, or of the tets ts; the dip rule only if `dip`. The answers are kept
    /// and are the same whenever they are read, so this decides nothing. Does nothing on one thread.
    void read_ahead(std::vector<E2> es, std::vector<F3> fs, bool dip);
    void read_ahead(const std::vector<size_t>& ts);
    const OptionalCut& rise_or_dip(const E2& e, bool rise);
    const OptionalPoint& rise_or_dip(const F3& f, bool rise);
    /// The root cut of an edge from a vertex of I on the forbidden set to a beyond vertex.
    const OptionalCut& root_cut_at_contact(const E2& e);
    /// The rule that applies to edge e; the dip rule only if `dip`.
    CutRule edge_rule(const E2& e, bool dip = true);
    /// The rise's point of triangle f if there is one, else the dip's.
    const OptionalPoint& triangle_cut(const F3& f);
    /// The largest f - delta on edge e, up to farthest_point_accuracy, and where.
    std::pair<double, double> farthest_point(const E2& e);
    std::pair<double, double> find_farthest_point(const E2& e);
    /// Where cut_edge() cuts edge e, to which a rule applies.
    Rational cut_at(const E2& e);
    Rational find_cut_at(const E2& e);
    size_t cut_edge(const E2& e);
    size_t cut_triangle(const F3& f);
    /// The farthest point of edge e from I, as a fraction, if f > delta + tol at a point of it.
    std::optional<Rational> cut_beyond(const E2& e, const Rational& tol);
    /// The edges of the tets of O at the vertices vs, those of I left out, that run beyond the level
    /// set by more than tau from an inside vertex to one that is not beyond, and where to cut them.
    std::vector<std::pair<E2, Rational>> give_up_cuts(const std::vector<size_t>& vs);
    /// Whether one of m_cut_points is nearer than l to the point of edge e at the fraction t, or to
    /// where cut_edge() cuts e, or cut_triangle() f.
    bool near_cut(const E2& e, const Rational& t);
    bool near_cut(const E2& e);
    bool near_cut(const F3& f);
    /// Cuts the edges and triangles of the allowed tets at s by the root and rise rules and, if s is
    /// beyond, those of give_up_cuts(), until none applies; whether it cut any. No rise or give-up
    /// cut is made nearer than l to an earlier one of the same pass from I or trial.
    bool cut_star(size_t s);

    /// The start cuts, before a pass from I; they stay if it is undone. An edge with a point beyond
    /// the level set and no beyond vertex is cut there, or claims go through between two sheets of
    /// the front;
    void start_cut();
    /// an edge with both ends beyond, one for the forbidden set, and a point inside is cut there,
    /// or the front has no vertex to grow to;
    void start_cut_beside_forbidden();
    /// a triangle through which the level sets of I and of the forbidden set cross is split at the
    /// crossing, as the front ends there.
    void cut_level_set_crossings();
    /// Where the first two cut edge e, if they do.
    std::optional<Rational> start_cut_at(const E2& e);
    std::optional<Rational> forbidden_start_cut_at(const E2& e);
    /// Cuts the edges es where `at` says, which it asks on the mesh's threads.
    void start_cuts(std::vector<E2> es, std::optional<Rational> (Growth3d::*at)(const E2&));

    /// Whether the simplex is in O and s does not reach it, where O may not touch itself.
    bool touched_v(size_t s, size_t v);
    bool touched_e(size_t s, const E2& e);
    bool touched_f(size_t t, const F3& f); // f, the face opposite s of tet t
    /// Whether that holds for a face of tet t at s.
    bool touched(size_t s, size_t t);
    /// Whether tet t at s is allowed with all its faces.
    bool claimable(size_t s, size_t t);
    /// Whether the simplex with the vertices x is on a tet that O may claim.
    template <size_t N>
    bool on_allowed_tet(const std::array<size_t, N>& x);
    /// Whether the permission of a simplex with the vertices x counts: always without a forbidden
    /// set; with one, only if it has no beyond vertex and is on an allowed tet, as O claims no
    /// other.
    template <size_t N>
    bool permission_counts(const std::array<size_t, N>& x);
    /// Whether the simplex is forbidden relative to s: touched, or its feature is forbidden and its
    /// permission counts.
    bool forbidden_v(size_t s, size_t v);
    bool forbidden_e(size_t s, const E2& e);
    bool forbidden_f(const F3& f); // but for touched_f(), which needs the tet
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
    /// Moves v, off the level set, onto it: by delta - f along the gradient of f. It stays, and
    /// Growth cuts there in the next round, if
    /// - v is on I, on the boundary of a region or on the boundary of the domain,
    /// - the point is not on the level set: another part of I is nearer there, or f is not the
    ///   distance to I, beside the forbidden set,
    /// - a tet at v is inverted there,
    /// - the front gets a fold edge at v or at its neighbours, or
    /// - an edge or a triangle of the front at v is past max_tol there.
    /// Returns whether v moved.
    bool place_on_level_set(size_t v);

    // ---- the mesh, a friend, and the constants

    TopoOffsetTetMesh& m_mesh;
    const double m_delta; // the offset distance
    const double m_tau; // the tolerance on f at a vertex
    const double m_l; // the smallest target length
    const Rational m_l_exact;
    const grow_exact::CutParams m_cp; // delta, tau and max_tol, exact

    // ---- f

    /// The exact distance to I, in doubles: the least of these. With several entries of offsets one
    /// per connected part of I: the one over all of I leaves out segments if it has triangles.
    std::vector<std::shared_ptr<const ExactBandIntegral>> m_exact_distances;
    /// I at the start, with the forbidden set's level set once that is added: f, exact without one.
    grow_exact::InputComplex m_I0;
    /// Per entry of offsets its group (entry_groups()); a vertex of I has its group in
    /// VertexExtra::offset.
    const std::vector<size_t> m_group;
    /// f_at()'s answers, an exact distance each; a deque: growing it keeps references valid.
    std::deque<VertexF> m_f_memo;
    /// The same by position, for the positions stored as doubles.
    std::unordered_map<std::array<double, 3>, VertexF, PositionHash> m_position_memo;
    size_t m_f_ids = 0;

    // ---- the permission

    const bool m_self_touch; // O may touch itself
    const std::set<std::string> m_forbid_names; // the forbidden features
    TrackedFeatures m_tfs; // the features met so far
    std::vector<char> m_forbidden; // per feature
    /// has_forbidden_face()'s answers, by the tet's sorted vertices, as long as those of m_tfs.
    std::unordered_map<T4, bool, SimplexHash> m_forbidden_face_memo;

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
    /// The cut rules' answers, by the ids of f_at() of the sorted vertices: the rules read positions
    /// only, so an answer holds for every simplex at the same ones. An exact root search each.
    std::unordered_map<E2, EdgeMemo, SimplexHash> m_edge_cut_memo;
    std::unordered_map<F3, TriangleCuts, SimplexHash> m_triangle_cut_memo;
    /// The tets, by the same ids, where cut_star() found nothing to cut.
    std::unordered_set<T4, SimplexHash> m_not_cut_memo;
    /// large()'s answers, by the same ids.
    std::unordered_map<T4, bool, SimplexHash> m_large_memo;
    /// What is known of a vertex s, by the count m_changes, so that it is not asked again: an
    /// operation queues every front vertex near it, and most have nothing new to do. Whether a gap
    /// cut is due at s, and the tets to claim, are read from Cl St(s) alone; whether O may claim them
    /// (relabel()) from the tets at the vertices of St(s). In a round whose trials cut a long gap
    /// down to l it left 154840 of 1.6 million operations and 242407 of as many gap cut tests.
    struct Taken
    {
        size_t tets_changed = 0; // the last change of a tet at s, or of its label
        size_t star_changed = 0; // the last change of a simplex of Cl St(s), or of its label
        size_t at = 0; // when s was last taken, 0: not in this round
        bool due = false; // a gap cut was
        bool claims = false; // else: there were tets to claim
        bool queued = false; // s is in queue 1
        std::optional<bool> lower; // in_lower_input_v(), which growth does not change
    };
    std::vector<Taken> m_taken;
    size_t m_changes = 1;

    // ---- the trials

    Trial m_trial;
    /// The points of the rise and give-up cuts that cut_star() made in the pass from I or the trial
    /// under way; trial_begin() empties them.
    CutPoints m_cut_points{m_l};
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
