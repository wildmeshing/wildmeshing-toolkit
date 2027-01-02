// The objective of the growth loop on triangle meshes. The 3D twin is GrowthOperation3d.hpp.
#pragma once

#include "GrowthExact.hpp"
#include "GrowthMesh2d.hpp"
#include "GrowthScaffold2d.hpp"
#include "GrowthShared.hpp"

#include <array>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

namespace wmtk::components::topological_growth {

/// The objective of Growth<2>, the level set f = delta: the side of a vertex (f_at()), how far off
/// a vertex or an edge is, the edge cuts (cut_star(), the start cuts), the triangles a front vertex
/// claims or gives up (cells_to_relabel()) and where the remeshing may move a vertex
/// (move_allowed(), place_on_level_set()). It changes the mesh only by its splits. A second
/// objective would change these and key() and edge_rule().
class GrowthOperation2d
{
public:
    GrowthOperation2d(GrowthMesh2d& mesh, GrowthScaffold2d& scaffold);

    using Tuple = TriMesh::Tuple;
    using F3 = GrowthScaffold2d::F3;
    using VertexAttributes = GrowthMesh2d::VertexAttributes;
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
    /// The rise, dip and root cut of an edge, read when first asked, for the ends' ids `at`.
    struct EdgeCuts
    {
        std::array<size_t, 2> at{};
        std::array<std::optional<OptionalCut>, 3> cut;
    };
    /// Forgets the cuts of vertices that are gone, and the farthest points. Not while the next pass
    /// starts from I: until then no vertex moves and no id is used twice.
    void forget_gone();
    void cut_before_pass();
    /// The cuts are read when asked: 2D is fast on one thread.
    void read_ahead_of_pass() {}
    void clear_start_cuts() { m_no_start_cut.clear(); }
    void clear_cut_points() { m_cut_points.clear(); }
    bool has_forbidden() const { return m_I0.has_forbidden(); }
    double delta() const { return m_delta; }
    double tau() const { return m_tau; }
    /// |f - delta| at v, in doubles.
    double distance_off(size_t v);
    /// Whether a front edge is past max_tol.
    bool past(const E2& e) { return past_max_tol(edge_rule(e)); }
    GrowthScaffold2d::Front front_simplices(const std::vector<size_t>& vs)
    {
        return m_scaffold.front_simplices(vs);
    }
    bool reaches_beyond(const E2& e);
    /// The triangles at s that it claims or gives up and O may (GrowthScaffold2d::claimable()).
    std::vector<size_t> cells_to_relabel(size_t s, bool claim);
    /// The smoothing may move a vertex of O beyond the level set, or a front vertex off I inside
    /// it, only if no farther from it than before.
    bool move_allowed(size_t v, const Vector2d& from, const Vector2d& to);
    /// The direction in which f grows at x, in doubles, for GrowthMesh2d::is_fold().
    Vector2d gradient(const Vector2d& x) const;
    /// Adds to f the level set at distance l from the forbidden simplices of the allowed triangles.
    void add_forbidden_level_set();
    Key key(size_t v);
    /// The largest |f - delta| of a front edge past max_tol, 0 if no rise or dip rule applies.
    /// In doubles: it orders the cuts, and trial_ok() compares it.
    double distance_off(const E2& e);
    /// f in doubles: for the log, the frames, the order of the cuts, the start cuts and trial_ok().
    double dist(size_t v);
    double dist_at(const Vector2d& x);
    grow_exact::InputComplex input_complex();
    const VertexF& f_at(size_t v);
    bool beyond(size_t v);
    /// A vertex of I nearer than l to the forbidden set: beyond, but it stays, as O holds I.
    bool fixed_input_vertex(size_t v);
    /// A vertex of O off the level set, not fixed, with a triangle off O at it; not one on the
    /// boundary of the domain with all its triangles in O.
    bool off_level_set(size_t v);
    std::vector<size_t> all_off_level_set();
    /// The beyond vertices of Cl St(s) where the permission does not count; none without a
    /// forbidden set.
    std::optional<std::vector<size_t>> beyond_in_star(size_t s);
    const OptionalCut& rise_or_dip(const E2& e, bool rise);
    /// Of an edge from a vertex of I on the forbidden set to a beyond vertex.
    const OptionalCut& root_cut_at_contact(const E2& e);
    CutRule edge_rule(const E2& e, bool dip = true);
    /// The largest f - delta on edge e, up to farthest_point_accuracy, and where.
    std::pair<double, double> farthest_point(const E2& e);
    Rational cut_at(const E2& e);
    size_t cut(const E2& e);
    /// The farthest point of edge e from I, as a fraction, if f > delta + tol at a point of it.
    std::optional<Rational> cut_beyond(const E2& e, const Rational& tol);
    /// The edges of the triangles of O (not I) at vs that run more than tau beyond the level set
    /// from an inside vertex to one that is not beyond, and where to cut them.
    std::vector<std::pair<E2, Rational>> give_up_cuts(const std::vector<size_t>& vs);
    /// Whether one of m_cut_points is nearer than l to the point of edge e at the fraction t.
    bool near_cut(const E2& e, const Rational& t);
    /// Root, rise and, if s is beyond, give-up cuts at s until none applies; whether it cut. None
    /// within l of an earlier rise or give-up cut of the same pass from I or trial.
    bool cut_star(size_t s);
    /// The start cuts stay if the pass is undone. An edge with a point beyond the level set and no
    /// beyond vertex is cut there, or claims go through between two sheets of the front.
    void start_cut();
    /// An edge with both ends beyond, one for the forbidden set, and a point inside is cut there,
    /// or the front has no vertex to grow to.
    void start_cut_beside_forbidden();
    /// Puts a vertex where the level sets of I and of the forbidden set cross: the front ends.
    void cut_level_set_crossings();
    std::optional<Rational> start_cut_at(const E2& e);
    /// Moves v along the gradient of f onto the level set; whether it moved. Not if v is on I or on
    /// the boundary of a region or the domain, or if there the point is off the level set, a
    /// triangle is inverted, or the front folds or is past max_tol.
    bool place_on_level_set(size_t v);

private:
    GrowthMesh2d& m_mesh;
    GrowthScaffold2d& m_scaffold;
    const double m_l; // the smallest target length
    const double m_delta;
    const double m_tau;
    const grow_exact::CutParams m_cp; // delta, tau and max_tol, exact
    /// I at the start, and the forbidden set's level set once added. f is exact without one.
    grow_exact::InputComplex m_I0;
    /// f_at()'s answers; a deque, so growing it keeps references valid.
    std::deque<VertexF> m_f_memo;
    size_t m_f_ids = 0;
    /// Where a start cut was looked for and none is due. Kept until a pass from I is kept: until
    /// then remesh() moves no vertex and uses no id twice.
    std::set<std::vector<size_t>> m_no_start_cut;
    /// The cut rules' answers by sorted vertices, for the vertex ids kept with them.
    std::unordered_map<E2, EdgeCuts, SimplexHash> m_edge_cut_memo;
    /// farthest_point()'s answers of the round.
    std::map<E2, std::pair<double, double>> m_farthest_memo;
    /// The rise and give-up cut points of the pass from I or trial under way.
    CutPoints m_cut_points{m_l};
};

} // namespace wmtk::components::topological_growth
