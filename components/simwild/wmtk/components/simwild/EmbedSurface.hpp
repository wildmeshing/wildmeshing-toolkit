#pragma once

#include <wmtk/io/ComponentIO.hpp>

#include <set>
#include <wmtk/Types.hpp>
#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/history/History.hpp>
#include <wmtk/utils/Delaunay.hpp>
#include <wmtk/utils/FeatureInputs.hpp>

namespace wmtk::components::simwild {

using ImageData = std::vector<std::vector<std::vector<size_t>>>;

/// A face by its corners' positions, sorted (as TetOptimizerMesh::PositionKey).
using PositionKey = std::array<std::array<double, 3>, 3>;
/// Per surface facet of an embedding, by position key: the input triangles it lies on.
using FacetSources = std::vector<std::pair<PositionKey, std::vector<uint32_t>>>;

/**
 * @brief Generate the tet mesh that contains all input vertices.
 *
 * This method is used by tetwild to initialize the tet mesh.
 *
 * @param envelope The envelope around the input surface. Used for filtering additional points that
 * would be otherwise very close to the surface.
 * @param vertices The vertices on the input surface.
 * @param points The output points from the tetrahedralization.
 * @param tets The tets from the tetrahedralization.
 * @param box_min The box corner with the lowest coordinate values.
 * @param box_max The box corner with the largest coordinate values.
 * @param features Optional feature curves and points the box is grown over too, as tetwild grows
 * its input bbox over them (utils::FeatureInputs::extend_bbox()).
 * @param lattice_jitter Move the lattice off its regular grid (utils::delaunay_box_mesh()).
 */
void delaunay_box_mesh(
    const wmtk::Envelope& envelope,
    const MatrixXd& vertices,
    std::vector<wmtk::delaunay::Point3D>& points,
    std::vector<wmtk::delaunay::Tetrahedron>& tets,
    Vector3d& box_min,
    Vector3d& box_max,
    const utils::FeatureInputs* features = nullptr,
    bool lattice_jitter = true);

/**
 * @brief Embed a surface in the given volumetric mesh.
 *
 * @param V_surface Surface vertices.
 * @param F_surface Surface faces (triangles).
 * @param V_vol Tet vertices.
 * @param T_vol Tets.
 * @param[out] V_emb Vertices after embedding.
 * @param[out] T_emb Tets after embedding.
 * @param[out] F_on_surface Faces that are on the surface.
 * @param F_input Which input surface each row of F_surface came from, or SIZE_MAX for a row
 * that belongs to none. Pass empty to skip the provenance below.
 * @param[out] F_on_surface_inputs Parallel to F_on_surface: the input surfaces tiling each
 * output surface face: the inputs of the triangles it overlaps, from the arrangement's own
 * provenance. Usually one; more only where inputs overlap, which is exactly the case a
 * geometric look-up cannot tell apart.
 * @param[out] F_on_surface_orientations Parallel to F_on_surface_inputs: each listed input's
 * direction on the face, against the row's vertex order -- +1 along, -1 against, 0 where that
 * input's triangles there face both ways. Filled with F_on_surface_inputs.
 * @param features Optional feature edges and points to force into the embedding, exactly.
 * @param[out] features_out With features: where each ended up, in V_emb's numbering.
 */
void embed_surface(
    const MatrixXd& V_surface,
    const MatrixXi& F_surface,
    const MatrixXd& V_vol,
    const MatrixXi& T_vol,
    MatrixXr& V_emb,
    MatrixXi& T_emb,
    MatrixXi& F_on_surface,
    const bool perform_sanity_checks = false,
    const std::vector<size_t>& F_input = {},
    std::vector<std::vector<size_t>>* F_on_surface_inputs = nullptr,
    std::vector<std::vector<int>>* F_on_surface_orientations = nullptr,
    FacetSources* facet_sources = nullptr,
    const utils::EmbedFeaturesInput* features = nullptr,
    utils::EmbedFeaturesResult* features_out = nullptr);

/**
 * A class for reading an image and converting it into a tet mesh.
 */
class EmbedSurface
{
public:
    /**
     * @brief Input from meshes.
     *
     * @param split_connected_components Treat each connected component of an input file as an
     * input in its own right, rather than the file as a whole. What counts as "an input" is
     * what gets its own tag column and its own winding-number evaluation, so a file holding
     * several disjoint closed surfaces is tagged as one region with this off, and as one
     * region per component with it on. Off by default.
     *
     * Note that the inputs then outnumber the files, so `input_names` -- which is applied by
     * position -- no longer lines up with the filenames; components past the end of that list
     * fall back to the generic `tag_N` names.
     *
     * @param face_labels The name of a triangle attribute of each memory input holding, per
     * triangle, the two labels on either side of it (0 the background), as a multi-material
     * boundary extraction writes them (SurfaceNets' BoundaryLabels). Non-empty: the input
     * becomes one input per label, every triangle whose pair holds that label, ascending, and
     * input_labels() says which. A triangle between labels a and b is then in both inputs,
     * so the crossing walk (tag_from_provenance) moves from a to b across it. Empty (the
     * default): every input as it is.
     */
    EmbedSurface(
        const std::vector<std::string>& img_filenames,
        const std::vector<Matrix4d>& img_transform = {},
        const double tol_rel = -1,
        const double tol_abs = -1,
        const bool split_connected_components = false,
        const io::ComponentIO* component_io = nullptr,
        const bool record_history = false,
        const std::string& face_labels = "");

    /// With face_labels: the label of each input, in input order. Empty otherwise.
    const std::vector<int64_t>& input_labels() const { return m_input_labels; }

    /**
     * @brief With record_history: the files as read, concatenated, then what became of them on
     * the way to the arrangement -- the weld, the transform, the split into components and the
     * concatenation as one relabel, and the simplification's own edits.
     */
    const history::SurfaceHistory& input_history() const { return m_input_history; }
    /// With record_history, once embedded: the input triangles each surface facet lies on.
    FacetSources& facet_sources() { return m_facet_sources; }
    /// With features, once embedded: where each ended up, in V_emb()'s numbering (consolidate()
    /// renumbers it with the vertices).
    const utils::EmbedFeaturesResult& features_placed() const { return m_features_placed; }

    /**
     * @brief Simplify the input surface while staying within the eps envelope.
     *
     * @param eps The absolute envelope thickness.
     * @param use_exact Whether the envelope uses the exact predicate rather than the sampled
     *        one. The simwild application passes !simplify_use_sample_envelope.
     * @param boundary_eps How the open boundary is held: 0 freezes it; positive lets it move
     *        within a tube of this radius around the input's boundary edges. See
     *        ShortestEdgeCollapse::create_mesh.
     * @param per_input_envelopes With two or more inputs, each face is held to its own input's
     *        envelope; false: all to one (OptimizerParameters::per_input_envelopes).
     */
    void simplify_surface(
        const double eps,
        const bool use_exact,
        const int num_threads = 0,
        const double boundary_eps = 0,
        const bool per_input_envelopes = true);

    /**
     * @brief Merge vertices that are closer than eps.
     */
    void remove_duplicates(const double eps);

    /**
     * @brief Run the arrangement and tag the resulting cells.
     *
     * @param flood_fill Unify the tags of each region bounded by the surface.
     * @param tag_from_winding_number Decide each cell's tags by evaluating the winding
     * number of every input at its centroid (the default), rather than by propagating them
     * across the arrangement's own surface provenance. See tag_from_provenance.
     * @param provenance Also record which inputs tile each surface face (F_tags_surface()),
     * which the provenance tagging records anyway.
     * @param features Optional feature curves and points forced into the embedding with the
     * surface; the background box is grown over them. Where they went: features_placed().
     * @param is_volume Per input, whether it is declared a volume, which must enclose a material
     * (see tag_from_winding_number()); empty: every input is.
     * @param lattice_jitter Move the background lattice off its regular grid
     * (utils::delaunay_box_mesh()): simwild's lattice_jitter option.
     */
    bool embed_surface(
        const bool flood_fill = false,
        const bool tag_from_winding_number = true,
        const bool provenance = false,
        const utils::FeatureInputs* features = nullptr,
        const std::vector<bool>& is_volume = {},
        bool lattice_jitter = true);

    /**
     * @brief Remove unreferenced vertices.
     */
    void consolidate();

    const MatrixXd& V_emb() const { return m_V_emb; }
    const MatrixXr& V_emb_r() const { return m_V_emb_r; }
    const MatrixXd& V_surface() const { return m_V_surface; }
    const MatrixXi& T_emb() const { return m_T_emb; }
    const MatrixSi& T_tags() const { return m_T_tags; }
    const MatrixXi& F_on_surface() const { return m_F_on_surface; }
    /// Per row of F_on_surface(): the inputs tiling it. Empty unless embed_surface recorded it.
    const std::vector<std::vector<size_t>>& F_tags_surface() const { return m_F_tags_surface; }
    /// Parallel to F_tags_surface(): each input's direction on the row, +1 along its vertex
    /// order, -1 against, 0 where its triangles face both ways.
    const std::vector<std::vector<int>>& F_tags_surface_orientation() const
    {
        return m_F_tags_surface_orientation;
    }
    const MatrixXi& F_surface() const { return m_F_surface; }
    /// Per row of F_surface(): the input it came from, SIZE_MAX for none.
    const std::vector<size_t>& F_input() const { return m_F_input; }

private:
    bool m_record_history = false;
    history::SurfaceHistory m_input_history;
    FacetSources m_facet_sources;
    utils::EmbedFeaturesResult m_features_placed;

public:
    /**
     * @brief Write surface as read from image.
     *
     * The surface is all the contours in the image, i.e., the surface in between voxels with
     * different value.
     */
    void write_surf_off(const std::string& filename) const;
    /**
     * @brief Write embedded surface.
     *
     * This writes all the vertices that exist in the volume and all triangles that are representing
     * the embedded surface.
     */
    void write_emb_surf_off(const std::string& filename) const;

    void write_emb_msh(const std::string& filename) const;
    void write_emb_vtu(const std::string& filename) const;

    std::pair<Vector3d, Vector3d> bbox_minmax() const;
    std::pair<Vector3d, Vector3d> bbox_surf_minmax() const;

    std::vector<Eigen::Vector3d> V_surf_to_vector() const;
    std::vector<std::array<size_t, 3>> F_surf_to_vector() const;

private:
    void V_surf_from_vector(const std::vector<Eigen::Vector3d>& verts);
    void F_surf_from_vector(const std::vector<std::array<size_t, 3>>& tris);

    /**
     * @brief One binary tag column per input, set where that input's winding number at a tet
     * barycenter is at least 0.5. Auto-corrects an inside-out input and warns when an input
     * declared a volume (`is_volume`, as embed_surface()) claims nothing, as the 2D
     * EmbedCurves::tag_from_winding_number does.
     */
    void tag_from_winding_number(const std::vector<bool>& is_volume);

    /**
     * @brief Decide the cell tags from the arrangement's surface provenance.
     *
     * The exact alternative to tag_from_winding_number. m_F_tags_surface says which inputs
     * each surface face belongs to, so tags propagate combinatorially: start from a cell of
     * the padded box, which is outside everything, and walk the tet adjacency graph toggling
     * membership of input i whenever a face belonging to input i is crossed. Every input
     * surface is closed, so the parity along any two paths to the same cell agrees; if it
     * does not, the input was not closed and this throws rather than returning a tagging
     * that depends on the traversal order.
     */
    void tag_from_provenance();

    /**
     * @brief Count where the tagging and the arrangement's surface disagree.
     *
     * Everything downstream reads the surface off the tags -- SimWildMesh marks a face as
     * surface exactly when its two tets' tags differ -- so a tagging is only right if it
     * reproduces the surface the arrangement computed. Diagnostic, under DEBUG_sanity_checks.
     */
    void check_tag_surface_invariant(const std::string& how) const;

private:
    std::vector<std::string> m_img_filenames;
    std::vector<ImageData> m_img_datas;

    // the surface separating all tags
    MatrixXd m_V_surface;
    MatrixXi m_F_surface;

    // per row of m_F_surface: which input it came from, or SIZE_MAX for none
    std::vector<size_t> m_F_input;
    // with face_labels: the label of each input (input_labels())
    std::vector<int64_t> m_input_labels;

    // per row of m_F_on_surface: which inputs tile it, from the arrangement's provenance.
    // Only filled when the provenance tagging is asked for.
    std::vector<std::vector<size_t>> m_F_tags_surface;
    // parallel to m_F_tags_surface: each input's direction on the row (+1, -1, or 0).
    std::vector<std::vector<int>> m_F_tags_surface_orientation;

    std::vector<size_t> modified_nonmanifold_v;

    // the embedding
    MatrixXd m_V_emb;
    MatrixXr m_V_emb_r;
    MatrixXi m_T_emb;
    // triangles of the embedding representing the surface
    MatrixXi m_F_on_surface;
    // tags on the tets
    MatrixSi m_T_tags;
    std::vector<std::set<int64_t>> m_tags;

    // input from triangle meshes
    std::vector<MatrixXd> Vs;
    std::vector<MatrixXi> Fs;

public:
    bool m_smooth_surface = false;
    bool m_perform_sanity_checks = false;
    int m_num_threads = 0;
};

} // namespace wmtk::components::simwild