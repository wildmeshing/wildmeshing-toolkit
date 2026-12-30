// The objective of the growth loop on tet meshes, the level set of the offset. The 2D twin is
// GrowthOperation2d.hpp.
#pragma once

#include "GrowthExact.hpp"
#include "GrowthScaffold3d.hpp"
#include "GrowthShared.hpp"
#include "TopoOffsetTetMesh.h"

#include <array>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace wmtk::components::topological_offset {

/// The objective of the growth loop on a tet mesh (Growth3d.hpp): O grows to the level set
/// f = delta, f the distance to I. It decides on which side of the level set a vertex is (f_at()),
/// how far off a vertex, an edge or a triangle is (distance_off_v(), distance_off_e(),
/// distance_off_f()), where an edge or a triangle is cut (cut_star(), the start cuts), which tets
/// a front vertex claims or gives up (cells_to_relabel()), and where the remeshing may move a
/// vertex (move_allowed(), place_on_level_set()). It reads O and the permissions through the
/// growth type (GrowthScaffold3d.hpp) and changes the mesh only by its splits. A second objective
/// would change first f_at(), key(), cut_star(), cells_to_relabel(), edge_rule(), triangle_cut(),
/// distance_off_v(), distance_off_e(), distance_off_f(), move_allowed() and place_on_level_set().
class GrowthOperation3d
{
public:
    GrowthOperation3d(TopoOffsetTetMesh& mesh, GrowthScaffold3d& scaffold);

    using Tuple = TetMesh::Tuple;
    using F3 = GrowthScaffold3d::F3;
    using T4 = GrowthScaffold3d::T4;
    using EdgeSplitMode = TopoOffsetTetMesh::EdgeSplitMode;
    using VertexAttributes = TopoOffsetTetMesh::VertexAttributes;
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
    /// The start cuts before a pass from I.
    void cut_before_pass();
    void clear_start_cuts() { m_no_start_cut.clear(); }
    void clear_cut_points() { m_cut_points.clear(); }
    bool has_forbidden() const { return m_I0.has_forbidden(); }
    double delta() const { return m_delta; }
    double tau() const { return m_tau; }
    /// |f - delta| at v, in doubles.
    double distance_off_v(size_t v);
    /// Whether edge e has a point beyond the level set.
    bool reaches_beyond(const E2& e);
    /// The tets at the front vertex s that it claims (claim) or gives up and that O may
    /// (GrowthScaffold3d::claimable()).
    std::vector<size_t> cells_to_relabel(size_t s, bool claim);
    /// Whether the remeshing's smoothing may move v so: a vertex of O to beyond the level set, or a
    /// front vertex off I to inside it, only if no farther from it than before.
    bool move_allowed(size_t v, const Vector3d& from, const Vector3d& to);
    /// Adds the level set of the forbidden set W, at distance l from it, to f. W: the forbidden
    /// simplices of the allowed tets, the only place where O can meet it.
    void add_forbidden_level_set();
    /// Drops the kept answers about positions with no vertex left: the remeshing leaves most front
    /// vertices in place. Not while the next pass starts from I, as it makes the same ones again.
    void forget_gone();
    Key key(size_t v);
    /// The largest |f - delta| of a front simplex past max_tol, 0 if no rise or dip rule applies to
    /// it. In doubles: it orders the cuts, and trial_ok() compares it.
    double distance_off_e(const E2& e);
    double distance_off_f(const F3& f);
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
    /// f_at()'s ids of its vertices.
    T4 ids_of(const T4& t);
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
    void start_cuts(
        std::vector<E2> es,
        std::optional<Rational> (GrowthOperation3d::*at)(const E2&));
    /// The beyond vertices of Cl St(s), sorted, where the permission does not count
    /// (GrowthScaffold3d::permission_counts()); none without a forbidden set.
    std::optional<std::vector<size_t>> beyond_in_star(size_t s);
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

private:
    TopoOffsetTetMesh& m_mesh;
    GrowthScaffold3d& m_scaffold;
    const double m_l; // the smallest target length
    const double m_delta; // the offset distance
    const double m_tau; // the tolerance on f at a vertex
    const grow_exact::CutParams m_cp; // delta, tau and max_tol, exact
    /// The exact distance to I, in doubles: the least of these. With several entries of offsets one
    /// per connected part of I: the one over all of I leaves out segments if it has triangles.
    std::vector<std::shared_ptr<const ExactBandIntegral>> m_exact_distances;
    /// I at the start, with the forbidden set's level set once that is added: f, exact without one.
    grow_exact::InputComplex m_I0;
    /// f_at()'s answers, an exact distance each; a deque: growing it keeps references valid.
    std::deque<VertexF> m_f_memo;
    /// The same by position, for the positions stored as doubles.
    std::unordered_map<std::array<double, 3>, VertexF, PositionHash> m_position_memo;
    size_t m_f_ids = 0;
    /// The edges and triangles, by their vertices, where a start cut was looked for and none is due.
    /// Kept until a pass from I is kept: until then remesh() moves no vertex and uses no id twice.
    std::set<std::vector<size_t>> m_no_start_cut;
    /// The cut rules' answers, by the ids of f_at() of the sorted vertices: the rules read positions
    /// only, so an answer holds for every simplex at the same ones. An exact root search each.
    std::unordered_map<E2, EdgeMemo, SimplexHash> m_edge_cut_memo;
    std::unordered_map<F3, TriangleCuts, SimplexHash> m_triangle_cut_memo;
    /// The tets, by the same ids, where cut_star() found nothing to cut.
    std::unordered_set<T4, SimplexHash> m_not_cut_memo;
    /// The points of the rise and give-up cuts that cut_star() made in the pass from I or the trial
    /// under way; trial_begin() empties them.
    CutPoints m_cut_points{m_l};
};

} // namespace wmtk::components::topological_offset
