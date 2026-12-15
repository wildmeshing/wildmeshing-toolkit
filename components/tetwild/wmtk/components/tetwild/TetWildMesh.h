#pragma once

#include <optional>

#include <wmtk/MeshData.hpp>

#include <igl/Timer.h>
#include <wmtk/SurfaceTagAttributes.h>
#include <wmtk/TetMesh.h>
#include <wmtk/TetOptimizerMesh.h>
#include <wmtk/utils/PartitionMesh.h>
#include <algorithm>
#include <wmtk/envelope/CompositeEnvelopes.hpp>
#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/optimization/SmoothVertex.hpp>
#include <wmtk/threading/concurrent_map.hpp>
#include <wmtk/threading/enumerable_thread_specific.hpp>
#include <wmtk/threading/parallel_for.hpp>

#include "Parameters.h"
#include "read_tagged_mesh.hpp"

// clang-format off
#include <wmtk/utils/DisableWarnings.hpp>
#include <fastenvelope/FastEnvelope.h>
#include <wmtk/utils/EnableWarnings.hpp>
// clang-format on

#include <igl/remove_unreferenced.h>
#include <memory>
#include <set>
#include <unordered_set>
#include <utility>
#include <wmtk/utils/EmbedTriangles.hpp>
#include <wmtk/utils/SurfaceTopology.hpp>
#include <wmtk/utils/partition_utils.hpp>

namespace wmtk::components::tetwild {

/// The shared attribute types live on the base; keep the unqualified names working.
using VertexAttributes = wmtk::TetOptimizerMesh::VertexAttributes;
using FaceAttributes = wmtk::TetOptimizerMesh::FaceAttributes;

/// What the optimizer keeps per tet.
class TetAttributes
{
public:
    double m_quality;
};

/**
 * @brief Per-tet data that only the finalization stage reads or writes: winding numbers, the
 * flood-fill part, and what the writers export from them.
 *
 * Kept out of TetAttributes and registered with the mesh only when that stage first touches
 * it (enable_finalize_attributes()). The optimizer never reads these fields, but as members of
 * TetAttributes they were 48 of each tet slot's 56 bytes for the whole run -- and the tet
 * storage is preallocated several times over.
 */
class TetFinalizeAttributes
{
public:
    double m_winding_number_input = 0; // winding number w.r.t. the input
    double m_winding_number_tracked = 0; // winding number w.r.t. the tracked surface
    std::vector<double> m_winding_number_per_input;
    int part_id = -1; // flood fill ID
};

class TetWildMesh : public wmtk::TetOptimizerMesh
{
public:
    // The feature curves are held by the base: tagged at init (tag_feature_edges()), in their
    // tube (init_feature_envelope()). The tags are the only state; a vertex is on a curve when
    // it has a feature edge (vertex_has_feature_edge()). tetwild's per-vertex flag, which only
    // tests read, is gone with the hooks that maintained it.

    // The 0-dimensional features -- the input points, and every vertex where a tagged curve
    // ends or three or more meet -- are anchored by the base (TetOptimizerMesh's feature-point
    // anchors, anchor_feature_points()), at the end of init_from_Volumeremesher.

    /// The base holds only wmtk::OptimizerParameters; this is the same object, typed, for the
    /// tetwild-only fields.
    Parameters& m_tet_params;

    // One envelope per input surface file, when there are several: the base's
    // m_input_envelopes, built by the driver around the same surface as m_envelope, at the same
    // eps and predicate. Empty with one input, and then every face is held to m_envelope as it
    // always was. The containment is the base's default.

    /// Optional per-input names (JSON "input_names"), used to label the per-input
    /// winding-number output fields (empty => the fields are numbered) and the face tags, tag_<i>
    /// without a name (io::input_labels()).
    std::vector<std::string> m_input_names;
    /// The label of bit `bit` of a tracked face's input set, for the reference checks: the
    /// input's name, tag_<i> without one, as the output's face tags name it.
    std::string label_name(size_t bit) const override
    {
        return bit < m_input_names.size() ? m_input_names[bit] : "tag_" + std::to_string(bit);
    }

    using TetAttCol = wmtk::AttributeCollection<TetAttributes>;
    TetAttCol m_tet_attribute;

    /**
     * @name Finalization attributes
     *
     * Empty until enable_finalize_attributes() registers the collection alongside
     * m_tet_attribute; from then on it is resized, moved and rolled back with the rest of the
     * tet storage. The const accessor does not register anything: before registration every
     * tet reads as default-constructed, which is exactly what the fields held until the
     * finalization stage wrote them.
     * @{
     */
    void enable_finalize_attributes()
    {
        if (m_tet_finalize_enabled) return;
        m_tet_finalize.resize(m_tet_attribute.size());
        m_tet_attr_group.add(&m_tet_finalize);
        m_tet_finalize_enabled = true;
    }
    TetFinalizeAttributes& tet_finalize(const size_t tid)
    {
        enable_finalize_attributes();
        return m_tet_finalize[tid];
    }
    const TetFinalizeAttributes& tet_finalize(const size_t tid) const
    {
        static const TetFinalizeAttributes defaults;
        return m_tet_finalize_enabled ? m_tet_finalize[tid] : defaults;
    }
    /** @} */

private:
    wmtk::AttributeCollection<TetFinalizeAttributes> m_tet_finalize;
    wmtk::AttributeContainerGroup m_tet_attr_group;
    bool m_tet_finalize_enabled = false;

public:
    double cell_quality(const size_t tid) const override { return m_tet_attribute[tid].m_quality; }
    void set_cell_quality(const size_t tid, const double q) override
    {
        m_tet_attribute[tid].m_quality = q;
    }
    bool allow_surface_swap() const override { return m_tet_params.allow_surface_swap; }
    bool check_surface_topology() const override { return m_tet_params.check_surface_topology; }
    /// The open boundaries only. tetwild's non-manifold edges are ones the input's own
    /// triangles need not have: Thingi10K 111388 is a closed STL whose triangles all meet in
    /// pairs, and after simplification and insertion 278 of its 329 order-2 edges are
    /// non-manifold. Holding them in the tube made that run stop at the 40-iteration cap with
    /// max energy 5.78 (stop 5), against 12 iterations and 4.85 without.
    bool holds_order2_edge(const size_t n_faces) const override { return n_faces == 1; }
    /// Free, as the non-manifold edges above: sheets touching at a vertex are, like them, ones
    /// the simplification can make of an input whose triangles have none.
    bool holds_touching_sheets() const override { return false; }
    // The open boundaries are held by the base: tagged at init (tag_order2_edges()), every
    // tagged edge a collapse keeps, or a smoothing move touches, must stay in
    // m_order2_edge_envelope, no swap removes one, and a collapse that leaves one with other
    // than one face drops its tag. tetwild's own open-boundary machinery is gone with it: the
    // per-vertex flags, their tube m_order2_envelope (the same tube as the base's), the
    // collapse's point test (a flagged vertex collapses only onto a flagged vertex or into the
    // tube, implied by the base's segment test whenever the vertex has a tagged edge) and
    // is_open_boundary_edge(), which classified edges by the flags and the tube.


    TetWildMesh(Parameters& _m_params, std::shared_ptr<Envelope> _m_envelope, int _num_threads = 1)
        : wmtk::TetOptimizerMesh(_m_params, std::move(_m_envelope))
        , m_tet_params(_m_params)
    {
        // Registered unconditionally, as the ids always were: the driver exports and audits
        // the anchors.
        enable_feature_point_tracking();
        NUM_THREADS = _num_threads;
        m_tet_attr_group.add(&m_tet_attribute);
        p_tet_attrs = &m_tet_attr_group;
        m_collapse_check_link_condition = false;
        m_collapse_check_manifold = false;

        optimization::deactivate_opt_logger();
        m_s_envelope = 1. / (m_params.eps * m_params.eps);
        m_params.w_envelope = 1. - m_params.w_amips;
    }

    ~TetWildMesh() {}

    // only used with unit tests
    void create_mesh_attributes(
        const std::vector<VertexAttributes>& _vertex_attribute,
        const std::vector<TetAttributes>& _tet_attribute)
    {
        const size_t n_tet = _tet_attribute.size();
        m_vertex_attribute.resize(_vertex_attribute.size());
        m_feature_point_attribute.resize(_vertex_attribute.size());
        m_face_attribute.resize(4 * n_tet);
        m_tet_attribute.resize(n_tet);

        // new for edge
        // m_edge_attribute.resize(6 * n_tet);

        for (size_t i = 0; i < _vertex_attribute.size(); i++)
            m_vertex_attribute[i] = _vertex_attribute[i];

        // Keep whatever init() reserved. AttributeCollection::resize only ever grows, so the
        // calls above cannot shrink a collection -- but assigning m_attributes directly does,
        // and it used to drop the tet attributes to exactly n_tet. The attributes have to stay
        // at least as large as the connectivity: an operation that creates a new element
        // indexes them by its id, and a 5->6 swap creates one. That left m_tet_attribute one
        // short of the tet the swap adds, and AttributeCollection::operator[] read past the end
        // of it -- ASan reports a heap-buffer-overflow reached from swap_edge_56_after, and
        // libstdc++ then aborts on the corrupted heap a few allocations later, while libc++
        // carries on and the tests pass.
        const size_t tcap = std::max(n_tet, m_tet_attribute.size());
        m_tet_attribute.m_attributes = std::vector<TetAttributes>(tcap);
        for (size_t i = 0; i < n_tet; i++) m_tet_attribute[i] = _tet_attribute[i];
        for (size_t i = 0; i < n_tet; i++)
            m_tet_attribute[i].m_quality = get_quality(tuple_from_tet(i));
    }

    ////// Attributes related

    /// The tets and their vertices -- consolidated first, a row per vertex at m_posf and a row per
    /// tet, oriented, in the output's order -- without the fields: the meshes a volume history
    /// starts and ends at, on both routes (<output>_history_input.msh and _history_output.msh on
    /// the file route, until 2026-11 written with the fields by the file route's own writer).
    MeshData tet_mesh_data();
    void init_from_delaunay_box_mesh(const std::vector<Eigen::Vector3d>& vertices);

public:
    /**
     * @brief Barycenter (row per tet) of each tet in `tets`. Computed once and
     * passed to the winding-number passes so they do not each rebuild it.
     */
    Eigen::MatrixXd tet_barycenters(const std::vector<Tuple>& tets) const;

    /**
     * @brief Compute the winding number.
     *
     * If `vertices` and `faces` are empty, compute the winding number for the tracked surface.
     * Otherwise, compute the winding number for the input surface given by `vertices` and `faces`.
     *
     * `bounding` (filter_inputs): the tracked surface of the faces whose input set meets it
     * only. All bits, the default: every tracked face, as before the key.
     */
    void compute_winding_number(
        const std::vector<Tuple>& tets,
        const Eigen::MatrixXd& barycenters,
        const std::vector<Vector3d>& vertices = {},
        const std::vector<std::array<size_t, 3>>& faces = {},
        const std::optional<LabelIds>& bounding = std::nullopt);

    /**
     * @brief The winding numbers of the input: with respect to each input surface
     * (m_winding_number_per_input) and to all of them together (m_winding_number_input).
     *
     * `face_input[f]` is the input in [0, n_inputs) that face f of the loaded input came from
     * (io::read_triangle_mesh's face_input). The whole input's winding number is the sum of the
     * per-input ones, so it costs nothing on top of them -- evaluated on its own it was the most
     * expensive step of the finalization.
     *
     * Each input is oriented on its own the way compute_winding_number orients the whole: when
     * none of the tets is inside it (winding number above 1/2) it is taken as inside out and its
     * winding number negated. The whole input's is the sum of the per-input ones AS GIVEN,
     * oriented as a whole the same way -- an input that is a cavity of another, oriented inward,
     * still subtracts.
     *
     * `bounding` (filter_inputs): the whole input's is the sum over the inputs of its bits only,
     * the inputs that bound the domain filter "input" keeps. All bits, the default: every input.
     */
    void compute_input_winding_numbers(
        const std::vector<Tuple>& tets,
        const Eigen::MatrixXd& barycenters,
        const std::vector<Vector3d>& vertices,
        const std::vector<std::array<size_t, 3>>& faces,
        const std::vector<int>& face_input,
        int n_inputs,
        const std::optional<LabelIds>& bounding = std::nullopt);

    /// Which of the finalization's per-tet fields were computed, so that the writers leave
    /// out the ones that were not rather than writing their defaults as if they were values.
    bool m_has_input_winding_number = false;
    bool m_has_tracked_winding_number = false;
    bool m_has_parts = false;

    void filter_with_input_surface_winding_number();
    void filter_with_tracked_surface_winding_number();
    void filter_with_flood_fill();


    // debug use
    std::atomic<int> cnt_split = 0, cnt_collapse = 0;

private:
    // tags: correspondence map from new tet-face node indices to in-triangle ids.
    // built up while triangles are inserted.
    wmtk::threading::concurrent_map<std::array<size_t, 3>, std::vector<int>> tet_face_tags;

    struct TriangleInsertionLocalInfoCache
    {
        // local info: for each face insertion
        int face_id;
        std::vector<std::array<size_t, 3>> old_face_vids;
    };
    wmtk::threading::enumerable_thread_specific<TriangleInsertionLocalInfoCache>
        triangle_insertion_local_cache;

    // for incremental tetwild
public:
    /**
     * @brief Conformally insert the input surface into a background tet mesh,
     * via the exact arrangement (vol_rem::embed_tri_in_poly_mesh).
     *
     * This is the insertion path. See the banner in VolumemesherInsertion.cpp.
     */
    /**
     * Optional feature inputs: `feature_edge_vertices`/`feature_edges` is an edge mesh to
     * force into the tetrahedralization as tet edges, `feature_points` are points to force
     * in as tet vertices. Where they ended up comes back in `features_out` (compacted
     * output ids, see utils::EmbedFeaturesResult), which is required when features are
     * passed. Features and their forcing-triangle apexes must lie inside the background
     * box; the caller grows the input bounding box over them (tetwild.cpp does).
     *
     * `face_input` (optional, per face of `faces`: the input it came from, -1 for none) asks
     * for `facet_input_set`: per facet of `facets_after`, the inputs it covers, one bit each --
     * the union over the coplanar groups of input triangles the facet tiles, of the inputs of
     * their triangles. Zero off the input surface.
     */
    void insertion_by_volumeremesher(
        const std::vector<Vector3d>& vertices,
        const std::vector<std::array<size_t, 3>>& faces,
        std::vector<Vector3r>& v_rational,
        std::vector<std::array<size_t, 3>>& facets_after,
        std::vector<bool>& is_v_on_input,
        std::vector<std::array<size_t, 4>>& tets_after,
        std::vector<bool>& tet_face_on_input_surface,
        std::vector<int8_t>* tet_face_orientation = nullptr,
        const std::vector<Vector3d>& feature_edge_vertices = {},
        const std::vector<std::array<size_t, 2>>& feature_edges = {},
        const std::vector<Vector3d>& feature_points = {},
        utils::EmbedFeaturesResult* features_out = nullptr,
        const std::vector<int>* face_input = nullptr,
        std::vector<LabelIds>* facet_input_set = nullptr,
        std::vector<std::vector<uint32_t>>* facet_sources = nullptr,
        std::vector<InputOrientations>* facet_input_orientation = nullptr);

    /**
     * `features` tags the feature-edge tilings on the initial mesh; passing it registers
     * m_feature_edge_attribute with the base's edge group. Null => no feature tracking,
     * nothing allocated.
     *
     * `facet_input_set` (from insertion_by_volumeremesher) gives each tracked face its input
     * set; null => one input, and every tracked face gets input 0.
     *
     * `facet_input_orientation` (from insertion_by_volumeremesher, per facet, against its
     * ascending vertex order) gives each tracked face its per-input orientation, in a build with
     * WMTK_PER_INPUT_ORIENTATION; null => each face's inputs take tet_face_orientation's count
     * (SurfaceTagAttributes::set_orientation()), which with one input is the input's own.
     */
    void init_from_Volumeremesher(
        const std::vector<Vector3r>& v_rational,
        const std::vector<std::array<size_t, 3>>& facets,
        const std::vector<bool>& is_v_on_input,
        const std::vector<std::array<size_t, 4>>& tets,
        const std::vector<bool>& tet_face_on_input_surface,
        const std::vector<int8_t>* tet_face_orientation = nullptr,
        const utils::EmbedFeaturesResult* features = nullptr,
        const std::vector<LabelIds>* facet_input_set = nullptr,
        const utils::FeatureInputs* feature_input = nullptr,
        const std::vector<InputOrientations>* facet_input_orientation = nullptr);

    /**
     * @brief The tagged route: initialize from a tagged tet mesh (read_tagged_mesh()), its tets
     * kept, instead of from an insertion.
     *
     * What init_from_Volumeremesher() does with the insertion's output, done with the mesh's:
     * every vertex a direct point (its double is exact), so rounded; the tagged faces tracked,
     * each with its labels as its input set and the orientation of its rows; the feature curves
     * and points tagged and anchored, the tubes around them as received. The wall: the box rule's
     * flags on the boundary faces, each in a plane of the mesh's own bounding box, the domain's
     * box (m_tet_params.box_min/box_max). Throws on a tagged face or edge the tets do not have, on
     * a tracked boundary face (a filtered mesh's boundary: the operations hold a tracked face from
     * the tet across it), and on an untracked boundary face in no plane of the box: such a face
     * would be held by nothing.
     */
    void init_from_tagged_mesh(const TaggedMesh& mesh);

    void init_from_file(std::string input_dir);


    /**
     * @brief Escape a stuck max energy by refining the sizing field around the
     * worst elements.
     *
     * Finds the m_params.stuck_refine_num_worst tets with the highest energy,
     * gathers all vertices within m_params.stuck_refine_rings graph rings of
     * them, and multiplies each such vertex's m_sizing_scalar by
     * m_params.stuck_refine_factor (clamped at m_params.stuck_refine_min_scalar).
     * Then runs gradation_smooth_sizing so the refined region blends smoothly
     * into the surrounding resolution. Replaces the old global
     * adjust_sizing_field mechanism. Returns the number of vertices refined.
     */
    size_t refine_sizing_around_worst(double max_energy) override;

    /// Tracked surface vertices with no unit extrusion direction meeting the bound.
    std::vector<size_t> extrusion_direction_failures() const;

    /// Consistently oriented surface and the section 3.3 field in exported mesh numbering.
    /// An empty result means the surface is empty or has an infeasible vertex.
    MeshData extrusion_direction_mesh() const;

protected:
    bool optimization_update_constraints(bool refine) override;

private:
    struct ExtrusionResult
    {
        std::vector<std::array<size_t, 3>> faces;
        std::map<size_t, Vector3d> directions;
        std::vector<size_t> failures;
    };

    std::vector<std::array<size_t, 3>> extrusion_faces() const;
    ExtrusionResult solve_extrusion_directions(bool maximize_margin) const;

    std::pair<size_t, size_t> refine_sizing_near_vertices(
        const std::vector<size_t>& seeds,
        int rings,
        double factor);

public:
    // substructure functions

    /**
     * @brief Compute the vertex order for every vertex.
     */
    void init_vertex_order();

public:
    // for boolean operations
    /// The parts the tracked faces separate. `bounding` (filter_inputs): only the faces whose
    /// input set meets it separate; the others are crossed. All bits, the default: every tracked
    /// face, as before the key.
    int flood_fill(const std::optional<LabelIds>& bounding = std::nullopt);

    void save_paraview(const std::string& path, const bool use_hdf5, MeshMap* output = nullptr);
    void write_optimization_debug_output(const std::string& path) override
    {
        save_paraview(path, false);
    }
    void optimization_sanity_checks_extra() override;

public:
    struct ExportStruct
    {
        // tet mesh
        MatrixXd V;
        MatrixXi T;
        // tracked surface
        MatrixXi F;
        // attributes; the ones the finalization did not compute (see m_has_parts and the
        // m_has_*_winding_number flags) hold their defaults: 0, and -1 for the part
        VectorXd t_amips;
        VectorXd t_winding_number_input;
        VectorXd t_winding_number_tracked;
        MatrixXd t_winding_number_per_input;
        VectorXi t_part;
    };
    // export functionality
    ExportStruct export_mesh_data() const;
};


} // namespace wmtk::components::tetwild
