// The 2D twin is GrowthScaffold2d.hpp.
#pragma once

#include "GrowthShared.hpp"
#include "TopoOffsetTetMesh.h"

#include <array>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace wmtk::components::topological_offset {

/// The growth type of the growth loop on a tet mesh (Growth3d.hpp): O grows by tets and stays a
/// manifold (g = k = d). It decides which cells O may claim or give up and keep its topology
/// (relabel()), what is forbidden relative to a front vertex s and which gap cut clears it
/// (gap_cut_due()), the front, the links and the folds. It reads no distance: where the side of the
/// level set counts, the caller gives it. A growth type with k < d would change first on_front(),
/// front_simplices(), folds_among(), links_ok(), meeting_set_ok(), relabel(), claimable(),
/// touched(), gap_cut_due(), gap_cut(), label_input() and check_input().
class GrowthScaffold3d
{
public:
    explicit GrowthScaffold3d(TopoOffsetTetMesh& mesh);

    using Tuple = TetMesh::Tuple;
    using EdgeSplitMode = TopoOffsetTetMesh::EdgeSplitMode;
    using VertexAttributes = TopoOffsetTetMesh::VertexAttributes;
    using FeatureEdgeAttributes = TopoOffsetTetMesh::FeatureEdgeAttributes;
    /// A face and a tet by their sorted vertices.
    using F3 = std::array<size_t, 3>;
    using T4 = std::array<size_t, 4>;
    void read_features();
    void forget_features();
    const std::vector<size_t>& group() const { return m_group; }
    /// The debug frame: every tet, and the faces, edges and vertices that are forbidden, or of O
    /// and on no tet of O, with their labels, permissions and features; f per vertex of all_vids().
    void write_frame(const std::string& path, const Eigen::VectorXd& f);
    /// The changes of the round are counted again from 0.
    void forget_changes();
    size_t changes() const { return m_changes; }
    size_t tets_changed(size_t v) const
    {
        return v < m_changed.size() ? m_changed[v].tets_changed : 0;
    }
    size_t star_changed(size_t v) const
    {
        return v < m_changed.size() ? m_changed[v].star_changed : 0;
    }
    /// Whether gap_cut_due() can find a cut at s: a tet at s has a forbidden face or is touched.
    bool may_need_gap_cut(size_t s);
    /// O = I: label 1 on every labelled simplex, and on each vertex its group (m_group).
    void label_input();
    /// Gives the faces of I that no envelope of the engine keeps near I one more label, whose
    /// envelope is around them.
    void add_input_envelope();
    /// Throws where the rules are not stated: a vertex of I_{<k} on the boundary of the domain.
    void check_input();
    /// Notes in m_changed that the tets at each of the vertices vs may have changed.
    void changed_at(const std::vector<size_t>& vs);
    /// Per point x the tet that holds it: the one where its smallest barycentric coordinate, in
    /// doubles, is largest. One walk over the tets for all points.
    std::vector<T4> tets_at(const std::vector<Vector3d>& xs);
    /// Per tracked feature its numbers of vertices, edges, faces and tets.
    std::vector<std::array<size_t, 4>> feature_counts();
    const Vector3d& position(size_t v);
    size_t eid_of(size_t a, size_t b);
    size_t fid_of(const F3& f);
    T4 sorted_tet(size_t tid);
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
    /// The front faces at the vertices vs (sorted) and their edges, sorted.
    std::pair<std::vector<E2>, std::vector<F3>> front_simplices(const std::vector<size_t>& vs);
    /// The fold edges among es, read as TopoOffsetTetMesh::count_folds() reads the whole front.
    std::set<E2> folds_among(const std::vector<E2>& es);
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
    /// Splits edge e at e[0] + t (e[1] - e[0]), rounded unless that inverts a tet; the new vertex.
    size_t split_edge(const E2& e, const Rational& t);
    /// Splits face f at the point x, rounded unless that inverts a tet; the new vertex.
    size_t split_face(const F3& f, const Vector3r& x);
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
    bool permission_counts(
        const std::array<size_t, N>& x,
        const std::optional<std::vector<size_t>>& beyond);
    /// Whether the simplex is forbidden relative to s: touched, or its feature is forbidden and its
    /// permission counts.
    bool forbidden_v(size_t s, size_t v, const std::optional<std::vector<size_t>>& beyond);
    bool forbidden_e(size_t s, const E2& e, const std::optional<std::vector<size_t>>& beyond);
    bool forbidden_f(
        const F3& f,
        const std::optional<std::vector<size_t>>&
            beyond); // but for touched_f(), which needs the tet
    /// Whether tet t is at least l large, by the diameter of its inscribed ball, exactly.
    bool large(size_t t);
    /// The gap cut due at s: n = 0 if the pre-condition holds there.
    GapCut gap_cut_due(size_t s, const std::optional<std::vector<size_t>>& beyond);
    /// Makes it; whether one was due.
    bool gap_cut(size_t s, const std::optional<std::vector<size_t>>& beyond);

private:
    TopoOffsetTetMesh& m_mesh;
    const Rational m_l_exact;
    /// Per entry of offsets its group (entry_groups()); a vertex of I has its group in
    /// VertexExtra::offset.
    const std::vector<size_t> m_group;
    const bool m_self_touch; // O may touch itself
    const std::set<std::string> m_forbid_names; // the forbidden features
    TrackedFeatures m_tfs; // the features met so far
    std::vector<char> m_forbidden; // per feature
    /// has_forbidden_face()'s answers, by the tet's sorted vertices, as long as those of m_tfs.
    std::unordered_map<T4, bool, SimplexHash> m_forbidden_face_memo;
    /// large()'s answers, by the tet's sorted vertices, as long as those of m_tfs.
    std::unordered_map<T4, bool, SimplexHash> m_large_memo;
    /// Per vertex, by the count m_changes.
    struct Changed
    {
        size_t tets_changed = 0; // the last change of a tet at s, or of its label
        size_t star_changed = 0; // the last change of a simplex of Cl St(s), or of its label
        std::optional<bool> lower; // in_lower_input_v(), which growth does not change
    };
    std::vector<Changed> m_changed;
    size_t m_changes = 1;
};

} // namespace wmtk::components::topological_offset
