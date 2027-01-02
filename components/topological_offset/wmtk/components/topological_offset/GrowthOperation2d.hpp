// The objective of the growth loop on triangle meshes, the level set of the offset. The 3D twin is
// GrowthOperation3d.hpp.
#pragma once

#include "GrowthExact.hpp"
#include "GrowthScaffold2d.hpp"
#include "GrowthShared.hpp"
#include "TopoOffsetTriMesh.h"

#include <array>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

namespace wmtk::components::topological_offset {

/// The objective of the growth loop on a triangle mesh (Growth2d.hpp): O grows to the level set
/// f = delta, f the distance to I. It decides on which side of the level set a vertex is (f_at()),
/// how far off a vertex or an edge is (distance_off_v(), distance_off_e()), where an edge is cut
/// (cut_star(), the start cuts), which triangles a front vertex claims or gives up
/// (cells_to_relabel()), and where the remeshing may move a vertex (move_allowed(),
/// place_on_level_set()). It reads O and the permissions through the growth type
/// (GrowthScaffold2d.hpp) and changes the mesh only by its splits. A second objective would change
/// first f_at(), key(), cut_star(), cells_to_relabel(), edge_rule(), distance_off_v(),
/// distance_off_e(), move_allowed() and place_on_level_set().
class GrowthOperation2d
{
public:
    GrowthOperation2d(TopoOffsetTriMesh& mesh, GrowthScaffold2d& scaffold);

    using Tuple = TriMesh::Tuple;
    using F3 = GrowthScaffold2d::F3;
    using VertexAttributes = TopoOffsetTriMesh::VertexAttributes;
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
    /// After a remeshing: forgets the cuts of vertices that are gone, and the farthest points.
    void forget_gone();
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
    /// The triangles at the front vertex s that it claims (claim) or gives up and that O may
    /// (GrowthScaffold2d::claimable()).
    std::vector<size_t> cells_to_relabel(size_t s, bool claim);
    /// Whether the remeshing's smoothing may move v so. As 3D's.
    bool move_allowed(size_t v, const Vector2d& from, const Vector2d& to);
    /// Adds the level set of the forbidden set W, at distance l from it, to f. W: the forbidden
    /// simplices of the allowed triangles, the only place where O can meet it.
    void add_forbidden_level_set();
    Key key(size_t v);
    /// The largest |f - delta| of a front edge past max_tol, 0 if no rise or dip rule applies to
    /// it. In doubles: it orders the cuts, and trial_ok() compares it.
    double distance_off_e(const E2& e);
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
    /// The beyond vertices of Cl St(s), sorted, where the permission does not count
    /// (GrowthScaffold2d::permission_counts()); none without a forbidden set.
    std::optional<std::vector<size_t>> beyond_in_star(size_t s);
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
    /// Moves v, off the level set, onto it, and returns whether it did; it stays as in 3D, for a
    /// triangle at v that is inverted, a fold vertex and an edge past max_tol.
    bool place_on_level_set(size_t v);

private:
    TopoOffsetTriMesh& m_mesh;
    GrowthScaffold2d& m_scaffold;
    const double m_l; // the smallest target length
    const double m_delta; // the offset distance
    const double m_tau; // the tolerance on f at a vertex
    const grow_exact::CutParams m_cp; // delta, tau and max_tol, exact
    /// The exact distance to I, in doubles: the least of these, as in 3D.
    std::vector<std::shared_ptr<const ExactBandIntegral2D>> m_exact_distances;
    /// I at the start, with the forbidden set's level set once that is added: f, exact without one.
    grow_exact::InputComplex m_I0;
    /// f_at()'s answers, an exact distance each; a deque: growing it keeps references valid.
    std::deque<VertexF> m_f_memo;
    size_t m_f_ids = 0;
    /// The edges and triangles, by their vertices, where a start cut was looked for and none is due.
    /// Kept until a pass from I is kept: until then remesh() moves no vertex and uses no id twice.
    std::set<std::vector<size_t>> m_no_start_cut;
    /// The cut rules' answers, by sorted vertices, for the vertex ids kept with them, over the
    /// rounds: an exact root search each.
    std::unordered_map<E2, EdgeCuts, SimplexHash> m_edge_cut_memo;
    /// farthest_point()'s answers of the round: a search along the edge.
    std::map<E2, std::pair<double, double>> m_farthest_memo;
    /// The points of the rise and give-up cuts that cut_star() made in the pass from I or the trial
    /// under way; trial_begin() empties them.
    CutPoints m_cut_points{m_l};
};

} // namespace wmtk::components::topological_offset
