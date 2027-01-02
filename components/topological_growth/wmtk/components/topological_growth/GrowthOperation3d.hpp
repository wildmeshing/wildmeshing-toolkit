// The objective of the growth loop on tet meshes. The 2D twin is GrowthOperation2d.hpp.
#pragma once

#include "GrowthExact.hpp"
#include "GrowthMesh3d.hpp"
#include "GrowthScaffold3d.hpp"
#include "GrowthShared.hpp"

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

namespace wmtk::components::topological_growth {

/// The objective of Growth<3>, the level set f = delta: the side of a vertex (f_at()), how far off
/// a simplex is (distance_off_*()), the cuts (cut_star(), the start cuts), the tets a front vertex
/// claims or gives up (cells_to_relabel()) and where the remeshing may move a vertex
/// (move_allowed(), place_on_level_set()). It changes the mesh only by its splits. A second
/// objective would change these and key(), edge_rule() and triangle_cut().
class GrowthOperation3d
{
public:
    GrowthOperation3d(GrowthMesh3d& mesh, GrowthScaffold3d& scaffold);

    using Tuple = TetMesh::Tuple;
    using F3 = GrowthScaffold3d::F3;
    using T4 = GrowthScaffold3d::T4;
    using VertexAttributes = GrowthMesh3d::VertexAttributes;
    /// Zero and negative zero have the same hash.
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
    /// What the cut rules say of an edge, each read when first asked.
    struct EdgeMemo
    {
        std::array<std::optional<OptionalCut>, 3> cut; // the rise, the dip, the root at a contact
        std::optional<std::pair<double, double>> farthest;
        std::optional<Rational> at;
    };
    /// The rise's and the dip's point of a triangle; none where the rule applies to an edge of it.
    using OptionalPoint = std::optional<Vector3r>;
    using TriangleCuts = std::array<std::optional<OptionalPoint>, 2>;
    void cut_before_pass();
    /// Reads ahead the cuts of the tets that O may claim first in a pass from I.
    void read_ahead_of_pass();
    void clear_start_cuts() { m_no_start_cut.clear(); }
    void clear_cut_points() { m_cut_points.clear(); }
    bool has_forbidden() const { return m_I0.has_forbidden(); }
    double delta() const { return m_delta; }
    double tau() const { return m_tau; }
    /// |f - delta| at v, in doubles.
    double distance_off(size_t v);
    /// Whether a front simplex is past max_tol.
    bool past(const E2& e) { return past_max_tol(edge_rule(e)); }
    bool past(const F3& f) { return triangle_cut(f).has_value(); }
    /// GrowthScaffold3d's, with their cuts read ahead.
    GrowthScaffold3d::Front front_simplices(const std::vector<size_t>& vs);
    bool reaches_beyond(const E2& e);
    /// The tets at s that it claims or gives up and that O may (GrowthScaffold3d::claimable()).
    std::vector<size_t> cells_to_relabel(size_t s, bool claim);
    /// The smoothing may move a vertex of O beyond the level set, or a front vertex off I inside
    /// it, only if no farther from it than before.
    bool move_allowed(size_t v, const Vector3d& from, const Vector3d& to);
    /// The direction in which f grows at x, in doubles, for GrowthMesh3d::is_fold().
    Vector3d gradient(const Vector3d& x) const;
    /// Adds to f the level set at distance l from the forbidden simplices of the allowed tets.
    void add_forbidden_level_set();
    /// Drops the answers at positions with no vertex left. Not while the next pass starts from I,
    /// as it makes the same ones again.
    void forget_gone();
    Key key(size_t v);
    /// The largest |f - delta| of a front simplex past max_tol, 0 if no rise or dip rule applies.
    /// In doubles: it orders the cuts, and trial_ok() compares it.
    double distance_off(const E2& e);
    double distance_off(const F3& f);
    /// f in doubles: for the log, the frames, the order of the cuts, the start cuts and trial_ok().
    double dist(size_t v);
    double dist_at(const Vector3d& x);
    grow_exact::InputComplex input_complex();
    /// Two vertices at one position stored as doubles get the same id: an undone pass or trial is
    /// made again at the same places by the next one. f2: its f^2, if known.
    const VertexF& f_at(size_t v, const Rational* f2 = nullptr);
    bool f_is_read(size_t v);
    /// On the mesh's threads.
    void read_f(const std::vector<size_t>& vs);
    bool beyond(size_t v);
    /// A vertex of I nearer than l to the forbidden set: beyond, but it stays, as O holds I.
    bool fixed_input_vertex(size_t v);
    /// A vertex of O off the level set, not fixed, with a tet off O at it; not one on the boundary
    /// of the domain with all its tets in O.
    bool off_level_set(size_t v);
    std::vector<size_t> all_off_level_set();
    T4 ids_of(const T4& t);
    EdgeMemo& cuts_of(const E2& e);
    TriangleCuts& cuts_of(const F3& f);
    /// Reads the cut rules' answers on the mesh's threads, the dip rule only if `dip`. The answers
    /// are the same whenever read, so this decides nothing. Does nothing on one thread.
    void read_ahead(std::vector<E2> es, std::vector<F3> fs, bool dip);
    void read_ahead(const std::vector<size_t>& ts);
    const OptionalCut& rise_or_dip(const E2& e, bool rise);
    const OptionalPoint& rise_or_dip(const F3& f, bool rise);
    /// Of an edge from a vertex of I on the forbidden set to a beyond vertex.
    const OptionalCut& root_cut_at_contact(const E2& e);
    CutRule edge_rule(const E2& e, bool dip = true);
    const OptionalPoint& triangle_cut(const F3& f);
    /// The largest f - delta on edge e, up to farthest_point_accuracy, and where.
    std::pair<double, double> farthest_point(const E2& e);
    std::pair<double, double> find_farthest_point(const E2& e);
    Rational cut_at(const E2& e);
    Rational find_cut_at(const E2& e);
    size_t cut(const E2& e);
    size_t cut(const F3& f);
    /// The farthest point of edge e from I, as a fraction, if f > delta + tol at a point of it.
    std::optional<Rational> cut_beyond(const E2& e, const Rational& tol);
    /// The edges of the tets of O (not I) at vs that run more than tau beyond the level set from an
    /// inside vertex to one that is not beyond, and where to cut them.
    std::vector<std::pair<E2, Rational>> give_up_cuts(const std::vector<size_t>& vs);
    /// Whether one of m_cut_points is nearer than l to the point of e at t, or to the cut.
    bool near_cut(const E2& e, const Rational& t);
    bool near_cut(const E2& e);
    bool near_cut(const F3& f);
    /// Root, rise and, if s is beyond, give-up cuts at s until none applies; whether it cut. None
    /// within l of an earlier rise or give-up cut of the same pass from I or trial.
    bool cut_star(size_t s);
    /// The start cuts stay if the pass is undone. An edge with a point beyond the level set and no
    /// beyond vertex is cut there, or claims go through between two sheets of the front.
    void start_cut();
    /// An edge with both ends beyond, one for the forbidden set, and a point inside is cut there,
    /// or the front has no vertex to grow to.
    void start_cut_beside_forbidden();
    /// Splits a triangle where the level sets of I and of the forbidden set cross: the front ends.
    void cut_level_set_crossings();
    std::optional<Rational> start_cut_at(const E2& e);
    std::optional<Rational> forbidden_start_cut_at(const E2& e);
    void start_cuts(
        std::vector<E2> es,
        std::optional<Rational> (GrowthOperation3d::*at)(const E2&));
    /// The beyond vertices of Cl St(s) where the permission does not count; none without a
    /// forbidden set.
    std::optional<std::vector<size_t>> beyond_in_star(size_t s);
    /// Moves v along the gradient of f onto the level set; whether it moved. Not if v is on I or on
    /// the boundary of a region or the domain, or if there the point is off the level set, a tet is
    /// inverted, or the front folds or is past max_tol.
    bool place_on_level_set(size_t v);

private:
    GrowthMesh3d& m_mesh;
    GrowthScaffold3d& m_scaffold;
    const double m_l; // the smallest target length
    const double m_delta;
    const double m_tau;
    const grow_exact::CutParams m_cp; // delta, tau and max_tol, exact
    /// I at the start, and the forbidden set's level set once added. f is exact without one.
    grow_exact::InputComplex m_I0;
    /// f_at()'s answers; a deque, so growing it keeps references valid.
    std::deque<VertexF> m_f_memo;
    std::unordered_map<std::array<double, 3>, VertexF, PositionHash> m_position_memo;
    size_t m_f_ids = 0;
    /// Where a start cut was looked for and none is due. Kept until a pass from I is kept: until
    /// then remesh() moves no vertex and uses no id twice.
    std::set<std::vector<size_t>> m_no_start_cut;
    /// The cut rules' answers by the f_at() ids of the sorted vertices: the rules read positions
    /// only, so an answer holds for every simplex at the same ones.
    std::unordered_map<E2, EdgeMemo, SimplexHash> m_edge_cut_memo;
    std::unordered_map<F3, TriangleCuts, SimplexHash> m_triangle_cut_memo;
    /// The tets, by the same ids, where cut_star() found nothing to cut.
    std::unordered_set<T4, SimplexHash> m_not_cut_memo;
    /// The rise and give-up cut points of the pass from I or trial under way.
    CutPoints m_cut_points{m_l};
};

} // namespace wmtk::components::topological_growth
