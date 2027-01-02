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
    void write_frame(const std::string& path, const Eigen::VectorXd& f);
    std::vector<std::array<size_t, 4>> feature_counts();
    const Vector2d& position(size_t v);
    size_t eid_of(const E2& e);
    F3 sorted_tri(size_t f);
    static std::array<E2, 3> edges_of(const F3& f);
    std::vector<size_t> fids_at(size_t v);
    std::vector<size_t> fids_at(const E2& e);
    std::vector<size_t> link(size_t v);
    std::vector<size_t> all_vids();
    std::vector<E2> all_edges();
    std::vector<size_t> all_fids();
    bool is_live(size_t v);
    int& label_f(size_t f);
    int& label_e(const E2& e);
    int& label_v(size_t v);
    bool inO_f(size_t f);
    bool inO_e(const E2& e);
    bool inO_v(size_t v);
    bool on_front(size_t v);
    /// Whether e is an edge of exactly one triangle of O.
    bool front_edge(const E2& e);
    std::vector<E2> front_edges();
    /// The front edges at the vertices vs, sorted.
    std::vector<E2> front_edges_at(const std::vector<size_t>& vs);
    /// The fold vertices among vs, read as GrowthMesh2d::count_folds() reads the whole front.
    std::set<size_t> folds_among(const std::vector<size_t>& vs);
    bool allowed(int feature);
    bool allowed_f(size_t f);
    bool allowed_e(const E2& e);
    bool allowed_v(size_t v);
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
    /// Splits e at e[0] + t (e[1] - e[0]), rounded unless that inverts a triangle; the new vertex.
    size_t split_edge(const E2& e, const Rational& t);
    /// Whether the simplex is in O and s does not reach it, where O may not touch itself.
    bool touched_v(size_t s, size_t v);
    bool touched_e(size_t s, const E2& e);
    /// Whether that holds for a face of triangle f at s.
    bool touched(size_t s, size_t f);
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
    GrowthMesh2d& m_mesh;
    const Rational m_l_exact;
    /// Per entry of offsets its group; a vertex of I has its group in VertexExtra::offset.
    const std::vector<size_t> m_group;
    const bool m_self_touch;
    const std::set<std::string> m_forbid_names;
    TrackedFeatures m_tfs; // the features met so far
    std::vector<char> m_forbidden; // per feature
};

} // namespace wmtk::components::topological_growth
