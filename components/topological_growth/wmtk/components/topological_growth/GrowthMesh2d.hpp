#pragma once

#include <wmtk/components/simwild/SimWildMeshTri.hpp>
#include <wmtk/components/simwild/TagSets.hpp>
#include <wmtk/components/simwild/read_image_msh.hpp>
#include <wmtk/envelope/Envelope.hpp>
#include <wmtk/threading/enumerable_thread_specific.hpp>
#include "GrowthShared.hpp"
#include "InputDistance.hpp"
#include "Parameters.h"
#include "TrackedFeatures.hpp"

#include <array>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <utility>
#include <vector>

namespace wmtk::components::topological_growth {

template <int D>
class Growth;
class GrowthOperation2d;

class VertexExtra2d
{
public:
    int label = 0; // closed_label()
    /// On I: the entry of Parameters::offsets whose input it is on; else -1.
    int offset = -1;
    bool m_is_on_input = false;
    bool m_is_on_offset = false; // on the front, while Growth remeshes
    bool m_is_on_region = false;
};

class EdgeExtra2d
{
public:
    int label = 0;
};

class FaceExtra2d
{
public:
    int label = 0;
};

/**
 * @brief The triangle mesh that Growth works on: simwild's mesh with the labels of O. The 3D twin
 * is GrowthMesh3d; what is not said here is said there.
 *
 * Tracked edges: region edges (class 0: a region's boundary or an edge tag, also under the front)
 * and, while Growth remeshes, front edges (OFFSET_SURFACE_CLASS). The domain wall is not tracked.
 */
class GrowthMesh2d : public simwild::tri::SimWildMeshTri
{
public:
    GrowthMesh2d(Parameters& params, int num_threads = 0)
        : simwild::tri::SimWildMeshTri(params, params.eps, num_threads)
        , m_offset_params(params)
    {
        // Growth's data is resized, protected and rolled back with the base's slots.
        m_vertex_attr_group.add(&m_vertex_extra);
        m_edge_attr_group.add(&m_edge_extra);
        m_face_attr_group.add(&m_face_extra);
    }

    /// The base holds only wmtk::OptimizerParameters; this is the same object, typed.
    Parameters& m_offset_params;

    wmtk::AttributeCollection<VertexExtra2d> m_vertex_extra;
    wmtk::AttributeCollection<EdgeExtra2d> m_edge_extra;
    wmtk::AttributeCollection<FaceExtra2d> m_face_extra;

    static constexpr int OFFSET_SURFACE_CLASS = 1;

    /**
     * @name From the input to Growth
     * @{
     */
    /// simwild's init_from_image(), then the output tags, the selection names and the region sides.
    void init_from_input(const simwild::InputData& in);
    /// Labels I and builds each input's distance. Refuses two inputs that share a triangle.
    void label_input_complex();
    bool empty_input_complex();
    /// Makes I simplicially embedded and holds what no tag of the input names.
    void construct_offset();
    void grow();
    bool offset_is_manifold();
    /// The number of connected components of O; in `piece`, if given, the component of each vertex.
    size_t flood_fill(std::vector<size_t>* piece = nullptr);
    /// @}

    std::vector<CellTag> m_output_tags;
    std::vector<InputDistance> m_inputs;
    /// A vertex on several inputs, and their entries, ascending; its offset is the first.
    std::map<size_t, std::vector<size_t>> m_shared_vertex_entries;

    /// The rounds Growth ran, and whether it converged, for the report.
    int m_loop_turns = 0;
    bool m_converged = false;

    /**
     * @name Names
     * By ids past m_tags_count a selection names edge tags and point labels. A name that a
     * triangle tag has too selects the region alone, as triwild gives all three one name.
     * @{
     */
    std::map<int64_t, int> m_edge_tag_bit; // -> simwild's m_edge_tag_names
    std::map<int64_t, int> m_point_tag_bit; // -> simwild's m_point_names
    /// The tags of a triangle as a selection reads them; kAmbient for one of the background.
    CellTag region_of(size_t fid) const;
    CellTag edge_own_tags_held(size_t eid) const;
    bool vertex_has_point(size_t vid, int bit) const;
    /// @}

    /**
     * @name The tracked features
     * Read from the input's tags before Growth writes the output tags; each simplex is in one.
     * @{
     */
    using TrackedFeatures = topological_growth::TrackedFeatures;
    int tracked_feature_f(TrackedFeatures& tf, size_t fid);
    int tracked_feature_e(TrackedFeatures& tf, size_t a, size_t b);
    int tracked_feature_v(TrackedFeatures& tf, size_t v);
    /// @}

    /**
     * @name The front
     * @{
     */
    bool face_is_offset_band(const size_t fid) const { return m_face_extra[fid].label == 2; }
    bool edge_is_offset(const size_t eid) const
    {
        return m_edge_attribute[eid].m_is_surface_fs &&
               m_edge_attribute[eid].m_surface_class == OFFSET_SURFACE_CLASS;
    }
    bool edge_is_region(const size_t eid) const
    {
        return m_edge_attribute[eid].m_is_surface_fs &&
               m_edge_attribute[eid].m_surface_class != OFFSET_SURFACE_CLASS;
    }

    /// The front is tracked and held in m_offset_envelope.
    bool m_growth_remeshes = false;
    std::shared_ptr<Envelope> m_offset_envelope;
    void build_offset_envelope(double eps);
    /// Tracks the front: class and flags. Also computes the quality of every triangle.
    void label_offset_boundary();
    /// Writes m_is_on_offset of one vertex from the labels: whether an edge at it is on the front.
    void refresh_offset_membership(size_t vid);

    /// A front edge and its normal out of O, as long as the edge.
    struct FrontEdge
    {
        std::array<size_t, 2> vids;
        Vector2d n;
    };
    /// The front edge `vids` of the band triangle `band`; none if it has no length.
    std::optional<FrontEdge> front_edge(const std::array<size_t, 2>& vids, size_t band) const;
    /// Degrees between a front edge's normal and the gradient of the distance at its midpoint; NaN
    /// with no gradient.
    double field_angle(const FrontEdge& e) const;
    /// Whether the vertex between two front edges is a fold, by the rule of 3D.
    bool is_fold(const FrontEdge& a, const FrontEdge& b) const;
    /// Whether vertex v, with exactly two front edges, is a fold. Reads the triangles at v alone.
    bool vertex_is_fold(size_t v) const;
    size_t count_folds() const;
    /// @}

    /**
     * @name The output tags
     * @{
     */
    /// Each band triangle takes the output tags of its entry (`entries` by fid) in place of its
    /// own; its overlays stay. An edge inside the band loses its edge tags, but one of I.
    void set_offset_tags(const std::vector<size_t>& entries);
    /// Then a region edge stays tracked only if it still bounds two regions or is of I.
    void untrack_covered_boundaries();
    void warn_if_offset_reaches_domain_boundary() const;
    /// @}

    /**
     * @name What the loop needs of the mesh
     * @{
     */
    /// The mesh and O before a trial, by the ids of then.
    struct Copy
    {
        std::vector<VertexConnectivity> vertices;
        std::vector<TriangleConnectivity> cells;
        std::decay_t<decltype(m_vertex_attribute.m_attributes)> vertex_attribute;
        std::decay_t<decltype(m_vertex_extra.m_attributes)> vertex_extra;
        std::decay_t<decltype(m_edge_attribute.m_attributes)> edge_attribute;
        std::decay_t<decltype(m_edge_extra.m_attributes)> edge_extra;
        std::decay_t<decltype(m_face_attribute.m_attributes)> face_attribute;
        std::decay_t<decltype(m_face_extra.m_attributes)> face_extra;
        const std::vector<size_t>& cells_at(const size_t v) const
        {
            return vertices[v].m_conn_tris;
        }
        const std::array<size_t, 3>& vids(const size_t c) const { return cells[c].m_indices; }
        bool inO(const size_t c) const { return face_extra[c].label != 0; }
        /// Whether a simplex with that many cells in O was on the front. 2D and 3D differ: in 3D
        /// one on the boundary of the domain was not.
        static bool on_front(const size_t in, size_t) { return in == 1; }
    };
    /// Copies the entries of a vertex or a triangle to `kept`, or back.
    void copy_vertex(Copy& kept, size_t v, bool back);
    void copy_cell(Copy& kept, size_t c, bool back);
    /// Removes the vertices and triangles with these ids and above. Their ids are never used again.
    void remove_from(size_t first_vertex, size_t first_cell);
    /// Computes the quality of a triangle anew; its AMIPS energy.
    double read_energy(size_t c);
    /// Runs fn(begin, end) over [0, n): 2D is fast on one thread.
    template <typename F>
    void diagnostic_parallel_for(const size_t n, size_t, F&& fn) const
    {
        fn(size_t(0), n);
    }
    static constexpr size_t kDiagnosticChunk = 64;
    void swap_all() { swap_all_edges(); }
    /// What the engine's passes need besides, set for the remeshing alone.
    void prepare_passes();
    void release_front();
    /// @}

    bool vertex_is_on_domain_boundary(const size_t vid) const
    {
        return !m_vertex_attribute[vid].on_bbox_faces.empty();
    }
    bool vertex_is_on_region(const size_t vid) const
    {
        return m_vertex_extra[vid].m_is_on_region || vertex_is_on_domain_boundary(vid);
    }
    /// Whether a tracked edge, or a region edge between two triangles, is at vid.
    bool vertex_has_tracked_edge(size_t vid) const;
    bool vertex_has_region_edge(size_t vid) const;

    /**
     * @name The engine's hooks
     * @{
     */
    bool vertex_is_on_surface(size_t vid) const override;
    bool edge_is_on_surface(const std::array<size_t, 2>& vids) const override;

    /// An untracked edge (only a collapse asks) is held in the envelopes of the labels its ends
    /// share, and in the front's where both ends are on it.
    std::shared_ptr<Envelope> surface_envelope_for_edge(
        const std::array<size_t, 2>& vids,
        const EdgeAttributes& attr) const override;
    /// What the smoother pulls a vertex to: one on a region's boundary to the envelopes of its
    /// edges' labels, one of the front alone to the front's.
    std::shared_ptr<Envelope> smoothing_energy_envelope(size_t vid) const override;
    /// Also: a move of a front vertex keeps it at the level set (GrowthOperation2d::move_allowed())
    /// and takes no triangle outside O further past its region (region_excess()).
    bool smoothing_position_is_allowed(size_t vid, const Vector2d& p) const override;
    bool smooth_before(const Tuple& t) override;
    bool smooth_after(const Tuple& t) override;

    /// simwild's is 1, for energies relative to its targets per tag; Growth's are not relative.
    double optimization_stop_metric() const override { return m_params.stop_energy; }
    /// TriWild's: ranked by the energy, not by simwild's targets per tag.
    size_t refine_sizing_around_worst(double max_metric) override;

    bool split_face_before(const Tuple& t) override;
    bool split_face_after(const Tuple& t) override;
    bool invariants(const std::vector<Tuple>& tris) override;

    bool split_edge_before(const Tuple& t) override;
    bool split_adjust_position(size_t v_new, const std::vector<Tuple>& children) override;

    bool collapse_edge_before(const Tuple& t) override;
    bool collapse_edge_after(const Tuple& t) override;
    void collapse_after_vertex(size_t v1, size_t v2) override;
    /// The 3D engine's rule: no collapse makes a triangle worse than the worst at v1. The 2D
    /// engine's admits any up to stop_energy.
    bool collapse_quality_allowed(size_t v1, size_t, double q, double ring_max) const override
    {
        return !m_vertex_attribute.at(v1).m_is_rounded || q <= ring_max;
    }

    /// The engine swaps no tracked edge, so no swap changes the front. Also refused: a flip onto an
    /// edge the mesh has, which joins the sides of a thin band, and one across a junction.
    bool swap_edge_before(const Tuple& t) override;
    bool swap_edge_after(const Tuple& t) override;
    /// @}

private:
    friend class Growth<2>; // it calls the engine's protected functions
    friend class GrowthScaffold2d;
    friend class GrowthOperation2d;
    /// Set while Growth runs: the smoothing and the folds ask it about the distance to I.
    GrowthOperation2d* m_growth = nullptr;

    /// Gives the border of the background a label and an envelope. Where two regions meet beside
    /// it, only this label refuses a swap that changes whether the edge joins two border points.
    void label_background_borders();
    /// Labels the input of entry k alone (label 1), on cleared labels.
    void label_offset(size_t k);
    /// Gives a triangle or an edge the label 1, and its edges and vertices with it.
    void label_tri(const Tuple& f);
    void label_edge(const Tuple& e);
    InputDistance input_distance() const;

    /// Whether an edge has an edge tag, or its two sides differ: a triangle's tags, of a band
    /// triangle its overlays alone, as the output tags replaced the rest.
    bool edge_bounds_regions(const Tuple& e) const;
    /// The labels of the region edges at a vertex, and those that both ends of an edge have.
    LabelIds vertex_boundary_labels(size_t vid) const;
    LabelIds edge_boundary_labels(const std::array<size_t, 2>& vids) const;

    /// The boundary of each tag's region at load, oriented out of it.
    struct RegionSide
    {
        int64_t tag = 0;
        std::shared_ptr<Envelope> env; // around the boundary's edges, for nearest points
        std::vector<Vector2d> edge_n; // per edge, unit, out of the region
        std::vector<Vector2d> vert_n; // per vertex, the sum of its edges' normals
    };
    std::vector<RegionSide> m_region_sides;
    void build_region_sides();
    double region_excess(size_t vid, const Vector2d& p) const;
    mutable wmtk::threading::enumerable_thread_specific<double> m_region_excess_pre; // smoothing
    wmtk::threading::enumerable_thread_specific<double> m_collapse_region_pre;
    mutable wmtk::threading::enumerable_thread_specific<Vector2d> m_smooth_from;

    /// The band triangle at the edge between fa and fb (-1: the wall) if on the front; else -1.
    size_t band_tri_at_front(size_t fa, size_t fb) const;
    /// The edges at a vertex, found from its triangles alone: another thread may hold the triangles
    /// of the other ends.
    struct VertexEdge
    {
        size_t other; // the edge is (v, other)
        size_t eid;
        std::array<size_t, 2> tris; // ascending; the second is -1 on the domain wall
    };
    std::vector<VertexEdge> edges_at_vertex(size_t v) const;

    /// The 2D engine has no hook to check the tracked curve. A collapse or a move of v is refused
    /// if it makes a fold of v or a neighbour that was none before.
    void front_folds_before(size_t v);
    bool front_folds_after();
    /// v and its neighbours that are no fold before the operation; empty if v is not on the front.
    wmtk::threading::enumerable_thread_specific<std::vector<size_t>> m_unfolded_before;

    /**
     * @name The labels through the engine's operations
     * Edge labels are carried by the vertices, then close_labels() closes them.
     * @{
     */
    using Labels = std::vector<std::pair<std::array<size_t, 2>, int>>;
    /// The labels of the edges of some triangles, by their sorted vertices, ascending. With `from`,
    /// that vertex is renamed `to`, as a collapse does.
    void capture_labels(
        const std::vector<size_t>& fids,
        Labels& out,
        size_t from = -1,
        size_t to = -1) const;
    void assign_labels(const std::vector<size_t>& fids, const Labels& captured);
    void close_labels(const std::vector<size_t>& fids);
    wmtk::threading::enumerable_thread_specific<Labels> m_labels_swap, m_labels_collapse;
    /// @}

    /// What a split carries, by the old simplices' sorted vertices.
    struct SplitCache
    {
        std::vector<size_t> split;
        bool on_region = false;
        std::vector<std::pair<std::array<size_t, 3>, int>> tris; // their labels
        Labels edges;
        // Of a triangle's split alone; the engine carries them through an edge's.
        FaceAttributes tri_tags;
        std::map<std::array<size_t, 2>, EdgeAttributes> edge_tags;
    };
    wmtk::threading::enumerable_thread_specific<SplitCache> m_split_cache;
    void split_before(std::vector<size_t> split, const std::vector<size_t>& fids);
    /// What the new vertex and the children take, but the tags.
    void split_after(size_t v_new);

    /// Growth's own rules for a collapse of v1 into v2, then what collapse_after_vertex() needs.
    bool collapse_rules_and_state(size_t v1, size_t v2);
    /// The link of the collapsing edge: only v2 and the link can leave the front or a region's
    /// boundary.
    wmtk::threading::enumerable_thread_specific<std::vector<size_t>> m_collapse_edge_link;
};

} // namespace wmtk::components::topological_growth
