#pragma once
#include <wmtk/utils/PartitionMesh.h>
#include <wmtk/utils/VectorUtils.h>
#include <wmtk/AttributeCollection.hpp>

// clang-format off
#include <wmtk/utils/DisableWarnings.hpp>
#include <igl/write_triangle_mesh.h>
#include <wmtk/threading/enumerable_thread_specific.hpp>
#include <fastenvelope/FastEnvelope.h>
#include <wmtk/utils/EnableWarnings.hpp>
// clang-format on

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <atomic>
#include <map>
#include <memory>
#include <optional>
#include <queue>

#include <wmtk/envelope/BoundaryEnvelope.hpp>
#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/utils/InputCover.hpp>

namespace wmtk::components::shortest_edge_collapse {

struct VertexAttributes
{
    Eigen::Vector3d pos;
    size_t partition_id = 0;
    bool freeze = false;
    /// The vertex is, or was merged from, a vertex on a boundary edge of the input. Only set
    /// when create_mesh() gets a boundary_eps: it marks which boundary edges the boundary
    /// envelope judges. See wmtk::BoundaryEnvelope.
    bool input_boundary = false;
};

/// Which input a face came from, when the caller says (create_mesh's tri_input); -1 otherwise.
/// A collapse keeps every surviving face in its slot, renaming only a vertex, and
/// consolidate_mesh() moves the attribute with the face, so the simplified face still knows its
/// input: what tetwild needs to hold each tracked face to its own input's envelope.
struct FaceAttributes
{
    int input = -1;
};

class ShortestEdgeCollapse : public wmtk::TriMesh
{
public:
    wmtk::Envelope m_envelope;
    /// With faces of two or more inputs (create_mesh()'s tri_input), one envelope per input,
    /// around its own triangles alone at m_envelope's eps, and each face held to its own input's
    /// (FaceAttributes::input) instead of m_envelope, the union. Null for an input with no
    /// triangle; empty otherwise.
    ///
    /// The optimizer after the simplification holds each face to its own input, so a face the
    /// simplification lets drift onto another input starts there outside: tetwild, a wave sheet
    /// within 0.7 eps of a flat one (a simplification at 0.9 eps, simplify_envelope_ratio 0.9
    /// until 2026-11), held to the union, had 735 faces outside their own input's envelope at
    /// the optimizer's init and timed out at 1500 s; held to its own, 0, and 15 iterations in
    /// 129 s.
    std::vector<std::shared_ptr<wmtk::Envelope>> m_input_envelopes;
    bool m_has_envelope = false;
    /// Tube around the boundary edges of the mesh given to create_mesh(), used instead of
    /// freezing the boundary when create_mesh() gets a positive boundary_eps. See there.
    /// initialized() is false otherwise, and for a closed input.
    wmtk::BoundaryEnvelope m_boundary_envelope;
    wmtk::AttributeCollection<VertexAttributes> vertex_attrs;
    wmtk::AttributeCollection<FaceAttributes> face_attrs;
    /// With create_mesh()'s cover_eps: the edges of the mesh given to it, and per face what it
    /// holds of them, as TetOptimizerMesh::cover_input().
    using CoverList = std::vector<wmtk::utils::InputCover<3>::Piece>;
    std::optional<wmtk::utils::InputCover<3>> m_input_cover;
    wmtk::AttributeCollection<CoverList> face_covers;
    wmtk::AttributeContainerGroup m_face_attr_group;

    int retry_limit = 10;
    ShortestEdgeCollapse(
        std::vector<Eigen::Vector3d> _m_vertex_positions,
        int num_threads = 1,
        bool use_exact_envelope = true);

    void freeze_boundary();

    /**
     * @param eps          surface envelope thickness; 0 = no envelope
     * @param boundary_eps how the open boundary is kept in place.
     *   0 (default): every boundary vertex is frozen. The outline survives exactly, and
     *     everything enclosed by boundary loops too close together to leave a free vertex
     *     between them survives with it.
     *   > 0: no boundary vertex is frozen; instead every boundary edge a collapse leaves that
     *     descends from the input's boundary (touches an input_boundary vertex) must lie within
     *     boundary_eps of the boundary edges of this input. The outline can then coarsen, and
     *     holes and slits smaller than the tube close. Boundary that a collapse opens elsewhere
     *     is not judged, as with a frozen boundary: with the link condition off, simplifying a
     *     dense closed patch passes through such transient tears, and refusing them leaves it
     *     stuck as a non-manifold tangle (Thingi10K 55928, the second eye).
     * @param tri_input    optional, per triangle: the input it came from, into face_attrs. With
     *   two or more inputs and an envelope, each face is held to its own input's
     *   (m_input_envelopes).
     * @param per_input_envelopes  false: one envelope for all inputs whatever tri_input says,
     *   which then only goes into face_attrs (OptimizerParameters::per_input_envelopes).
     * @param cover_eps    > 0: hold these triangles near what is left too
     *   (OptimizerParameters::two_sided_envelope). A collapse that leaves a point of their edges
     *   farther than this from every face of its input around it is refused.
     */
    void create_mesh(
        size_t n_vertices,
        const std::vector<std::array<size_t, 3>>& tris,
        const std::vector<size_t>& frozen_verts = {},
        double eps = 0,
        double boundary_eps = 0,
        const std::vector<int>& tri_input = {},
        bool per_input_envelopes = true,
        double cover_eps = 0);

    ~ShortestEdgeCollapse() {}

    void partition_mesh();

    size_t get_partition_id(const Tuple& loc) const
    {
        return vertex_attrs[loc.vid(*this)].partition_id;
    }

    void write_vtu(const std::string& path);

public:
    bool collapse_edge_before(const Tuple& t) override;
    bool collapse_edge_after(const Tuple& t) override;
    bool collapse_shortest(int target_vertex_count);
    bool write_triangle_mesh(std::string path);
    bool invariants(const std::vector<Tuple>& new_tris) override;

private:
    struct PositionInfoCache
    {
        Eigen::Vector3d v1p;
        Eigen::Vector3d v2p;
        // v1 is the endpoint the collapse removes, v2 the one it keeps.
        bool v1_frozen = false;
        bool v2_frozen = false;
        bool v1_input_boundary = false;
        bool v2_input_boundary = false;
        // An input_boundary vertex that is still on the boundary. Only computed with a boundary
        // envelope; with a frozen boundary they stay false.
        bool v1_on_boundary = false;
        bool v2_on_boundary = false;
        /// What the faces at v1 and v2 hold, with cover_eps.
        std::vector<std::pair<size_t, CoverList>> covers;
    };
    wmtk::threading::enumerable_thread_specific<PositionInfoCache> position_cache;

    std::vector<TriMesh::Tuple> new_edges_after(const std::vector<TriMesh::Tuple>& t) const;
    /// Whether the faces a collapse leaves hold what those before it did, which they then do.
    bool cover_held(const std::vector<Tuple>& new_tris);
};

} // namespace wmtk::components::shortest_edge_collapse