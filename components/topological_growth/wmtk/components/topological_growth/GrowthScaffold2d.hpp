// The 3D twin is GrowthScaffold3d.hpp.
#pragma once

#include "GrowthMesh2d.hpp"
#include "GrowthShared.hpp"

#include <array>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace wmtk::components::topological_growth {

/// The growth type on a triangle mesh: O grows by triangles and stays a manifold (g = k = d). It
/// decides what O may claim or give up (relabel()) and which gap cut is due (gap_cut_due()). It
/// reads no distance: the caller gives the side of the level set.
class GrowthScaffold2d
{
public:
    explicit GrowthScaffold2d(GrowthMesh2d& mesh);

    using Tuple = TriMesh::Tuple;
    using VertexAttributes = GrowthMesh2d::VertexAttributes;
    /// A triangle by its sorted vertices.
    using F3 = std::array<size_t, 3>;
    using Cell = F3;
    using Facet = E2;
    using FoldPlace = std::array<size_t, 1>;
    /// The front edges, and the front triangles of 3D: none.
    using Front = std::pair<std::vector<E2>, std::vector<E2>>;
    /// The vertices and edges of a gap that are not in O, and the components of O at it.
    struct Simplices
    {
        std::set<size_t> v;
        std::set<E2> e;
        std::set<size_t> components;
    };
    /// O = I: label 1 on every labelled simplex, and on each vertex its group (m_group).
    void label_input();
    /// Gives the edges of I that no envelope of the engine keeps near I one more label, whose
    /// envelope is around them.
    void add_input_envelope();
    /// Throws where the rules are not stated: a vertex of I_{<k} on the boundary of the domain.
    void check_input();
    void read_features();
    void forget_features();
    const std::vector<size_t>& group() const { return m_group; }
    /// Per point the triangle where its smallest barycentric coordinate, in doubles, is largest,
    /// and its coordinates there.
    std::vector<std::pair<F3, Vector3d>> triangles_at(const std::vector<Vector2d>& xs);
    /// These triangles alone.
    std::vector<F3> cells_at_points(const std::vector<Vector2d>& xs);
    void write_frame(const std::string& path, const Eigen::VectorXd& f);
    std::vector<std::array<size_t, 4>> feature_counts();
    const Vector2d& position(size_t v);
    size_t eid_of(const E2& e);
    F3 vids(size_t f);
    F3 sorted_cell(size_t f);
    static std::array<E2, 3> edges_of(const F3& f);
    static std::array<E2, 1> edges_of(const E2& e) { return {{e}}; }
    static std::array<E2, 3> facets_of(const F3& f) { return edges_of(f); }
    static std::array<E2, 1> facets_at(const E2& e) { return {{e}}; }
    std::vector<size_t> cells_at(size_t v);
    std::vector<size_t> cells_at(const E2& e);
    std::vector<size_t> link(size_t v);
    std::vector<size_t> all_vids();
    std::vector<E2> all_edges();
    std::vector<size_t> all_cells();
    size_t cell_capacity();
    bool is_live(size_t v);
    bool is_inverted(size_t f);
    int& label_cell(size_t f);
    int& label_e(const E2& e);
    int& label_v(size_t v);
    bool inO_cell(size_t f);
    bool inO_e(const E2& e);
    bool inO_v(size_t v);
    bool on_front(size_t v);
    /// Whether e is an edge of exactly one triangle of O.
    bool front_facet(const E2& e);
    /// The front edges at the vertices vs (sorted), sorted.
    Front front_simplices(const std::vector<size_t>& vs);
    /// Where a fold can be, and is forgotten if it is none, after a change at the vertices vs with
    /// the front there. 3D differs: only places on the front.
    static std::vector<FoldPlace> fold_places(std::vector<size_t> vs, const Front& front);
    /// The fold vertices among vs, read as GrowthMesh2d::count_folds() reads the whole front.
    std::set<FoldPlace> folds_among(const std::vector<FoldPlace>& vs);
    /// The vertices of the front edges that are on no boundary of the input.
    std::set<FoldPlace> places_off_input(const Front& front);
    bool allowed(int feature);
    bool allowed_cell(size_t f);
    bool allowed_e(const E2& e);
    bool allowed_v(size_t v);
    bool allowed_facet(const E2& e) { return allowed_e(e); }
    bool has_forbidden_face(size_t f);
    /// I_{<k}: whether the simplex is an edge of I in no triangle of I, or an end of one.
    bool in_lower_input_e(const E2& e);
    bool in_lower_input_v(size_t v);
    /// At the vertices of the triangles T, O's link is an arc, a circle or empty; not asked in
    /// I_{<k}.
    bool links_ok(const std::vector<size_t>& T);
    /// Whether the triangles T, none of them in O, meet O in a contractible set; not asked if O may
    /// touch itself.
    bool meeting_set_ok(const std::vector<size_t>& T);
    /// O claims the triangles T, or gives them up, with their faces, unless that changes O's
    /// topology (links_ok(), meeting_set_ok()); whether it did.
    bool relabel(const std::vector<size_t>& T, bool claim);
    /// Adds to `off` the simplices of triangle f that are not in O, but f, and the components of O
    /// at it; the triangles at the new ones.
    std::vector<size_t> add_simplices_off(size_t f, Simplices& off);
    /// Whether O keeps its topology if it claims the triangles of a gap, whose lower simplices off
    /// O are `off`: it is at one component of O, and V - E + F is 0. 3D needs homology.
    static bool gap_keeps_topology(const Simplices& off, const std::vector<size_t>& tris)
    {
        return off.components.size() <= 1 && off.v.size() + tris.size() == off.e.size();
    }
    /// Nothing is kept of what changed when, as 2D is fast without: to Growth all has changed.
    size_t changes() const { return 0; }
    size_t star_changed(size_t) const { return 0; }
    size_t cells_changed(size_t) const { return 0; }
    void forget_changes() { m_component_memo.clear(); }
    void changed_at(const std::vector<size_t>& vs)
    {
        for (const size_t v : vs) m_component_memo.erase(v);
    }
    /// Splits e at e[0] + t (e[1] - e[0]), rounded unless that inverts a triangle; the new vertex.
    size_t split_edge(const E2& e, const Rational& t);
    /// Whether the simplex is in O and s does not reach it, where O may not touch itself.
    bool touched_v(size_t s, size_t v);
    bool touched_e(size_t s, const E2& e);
    /// Whether that holds for a face of triangle f at s.
    bool touched(size_t s, size_t f);
    /// Whether gap_cut_due() can find a cut at s: a triangle at s has a forbidden face or is
    /// touched.
    bool may_need_gap_cut(size_t s);
    /// Whether triangle f at s is allowed with all its faces.
    bool claimable(size_t s, size_t f);
    /// Always without a forbidden set; with one, only if x has no beyond vertex and is on an
    /// allowed triangle, as O claims no other.
    template <size_t N>
    bool permission_counts(
        const std::array<size_t, N>& x,
        const std::optional<std::vector<size_t>>& beyond);
    /// Whether the simplex is forbidden relative to s: touched, or its feature is forbidden and its
    /// permission counts.
    bool forbidden_v(size_t s, size_t v, const std::optional<std::vector<size_t>>& beyond);
    bool forbidden_e(size_t s, const E2& e, const std::optional<std::vector<size_t>>& beyond);
    /// Whether triangle f is at least l large, by the diameter of its inscribed circle, exactly.
    bool large(size_t f);
    /// The gap cut due at s: n = 0 if the pre-condition holds there.
    GapCut gap_cut_due(size_t s, const std::optional<std::vector<size_t>>& beyond);
    /// Makes it; whether one was due.
    bool gap_cut(size_t s, const std::optional<std::vector<size_t>>& beyond);

private:
    /// The component of O at its vertex v, by one of its vertices.
    size_t component(size_t v);

    GrowthMesh2d& m_mesh;
    const Rational m_l_exact;
    /// Per entry of offsets its group; a vertex of I has its group in VertexExtra::offset.
    const std::vector<size_t> m_group;
    const bool m_self_touch;
    const std::set<std::string> m_forbid_names;
    TrackedFeatures m_tfs; // the features met so far
    std::vector<char> m_forbidden; // per feature
    std::unordered_map<size_t, size_t> m_component_memo; // component()'s answers of the round
};

} // namespace wmtk::components::topological_growth
